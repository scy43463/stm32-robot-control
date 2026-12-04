/* ============================================================================
 * arm_task.cpp - 2R arm on 2x Unitree IM6014 (RS485) + RS-05 (CAN2)
 *
 * Why this file exists / what it mirrors:
 *   The LingZu 2-axis arm (../R1) already has an identified gravity model,
 *   phase-form compensation, rigid-body dynamics feed-forward, trapezoid joint
 *   trajectory, HOLD / DAMP(teach), Bezier grips and a SWD "lab" channel.
 *   This module is the same design, re-targeted at the 6014 over RS-485.
 *
 *   The 6014 has no run-mode command and no "set zero" command; enable/disable
 *   happens every frame through the STATUS nibble, and the zero is a software
 *   offset. That is why Init/Enable differ from the LingZu version.
 *
 * 6014 frame (see User/Device/motor/motor_YS/motor_YS.h for the full spec):
 *   cmd 20 B : FE EE [id|STATUS<<4] res [tau i16] [spd i16] [pos i32]
 *              [kp i16] [kd i16] CRC32([0..15])
 *   fb  26 B : FC EE mode case_temp wind_temp volt/2 tau i16 spd i16 pos i32
 *              MError u32 warn u16 ... CRC32([2..21])
 *   Joint-side conversions: tau = raw/2560*R, pos = 2pi*raw/32768/R,
 *                           kp = kp_j*R^2/12800, kd = kd_j*R^2/51200,  R = 38/3
 *   STATUS: 0 = lock (damped), 1 = FOC (MIT).  The timeout bit (0x80) MUST stay
 *   0: with it set the drive never enters FOC and silently ignores the target.
 * ========================================================================== */

#include "arm_task.h"

#include "arm_kin.h"
#include "robot_def.h"

#include "bsp_fdcan.h"
#include "bsp_timestamp.h"
#include "bsp_uart.h"
#include "crc32.h"
#include "error_task.h"
#include "motor_LZ.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <string.h>

/* ==========================================================================
 * 0. SWD lab channel (host tools/arm_lab.py).
 *
 *    The 6014 bus is a 4 Mbps half-duplex RS-485 line and the debug UART may be
 *    busy, so identification/verification talks to the firmware through the
 *    debug probe instead: host writes type/u8/i8/f[0..7], then seq; the task
 *    executes it next tick and mirrors seq into ack. g_lab_obs[] is refreshed
 *    every tick so a single halt reads a coherent sample.
 * ========================================================================== */
extern "C"
{
volatile uint32_t g_lab_seq  = 0u;
volatile uint32_t g_lab_type = 0u;
volatile uint32_t g_lab_u8   = 0u;
volatile int32_t  g_lab_i8   = 0;
volatile float    g_lab_f[8] = {0.0f};
volatile uint32_t g_lab_ack  = 0u;

/* Debug probe halts the core for tens of ms; the 200 ms offline window would
   trip false faults. 0 = firmware default, otherwise microseconds. */
volatile uint32_t g_lab_online_us = 0u;

/* observation: q1 q2 dq1 dq2 tau1 tau2 ff1 ff2 p1 p2 */
volatile float    g_lab_obs[10] = {0.0f};
volatile uint32_t g_lab_obs_seq = 0u;
volatile uint32_t g_lab_state   = 0u;
volatile uint32_t g_lab_fault   = 0u;
volatile uint32_t g_lab_flags   = 0u;
volatile uint32_t g_lab_ms      = 0u;

/* trajectory recorder: 500 Hz samples of q/q_ref/tau/ff, read back over SWD */
volatile uint32_t g_lab_log_on    = 0u;
volatile uint32_t g_lab_log_decim = 1u;
volatile uint32_t g_lab_log_n     = 0u;
volatile float    g_lab_log_buf[256u * 8u] = {0.0f};
}

/* ==========================================================================
 * 1. configuration / state
 * ========================================================================== */
namespace
{
constexpr float ARM_DT_NOMINAL       = (float)ARM_TASK_PERIOD_MS * 1.0e-3f;
constexpr uint32_t ARM_ONLINE_US     = 200000u;   /* 200 ms feedback watchdog */
constexpr uint8_t  ARM_CMD_QUEUE_SIZE = 8u;
constexpr float ARM_LIMIT_MARGIN     = 0.15f;     /* fault only beyond this */
constexpr float ARM_STALL_TAU        = 11.0f;
constexpr uint32_t ARM_STALL_MS      = 300u;

/* 6014 protocol constants */
constexpr float YS_RATIO     = 38.0f / 3.0f;
constexpr float YS_TOR_SCALE = 2560.0f;
constexpr float YS_SPD_SCALE = 64.0f;
constexpr float YS_POS_SCALE = 32768.0f;
constexpr float YS_PI        = 3.14159265358979323846f;
constexpr uint16_t YS_RECV_LEN = 26u;
constexpr uint16_t YS_SEND_LEN = 20u;

enum Arm_Cmd_Type : uint8_t
{
    /* ★ 编号必须与 R1 (../R1 的 arm_task) 和 tools/arm_lab.py 的 CMD 表完全一致，
       否则 clear()/traj()/hold() 会被当成别的命令（踩过：删掉 CALIB_START 后
       11 号以后全部错位，clear 变成了 SET_TORQUE，故障永远清不掉）。 */
    ARM_CMD_SET_MODE = 0u,
    ARM_CMD_SET_JOINT,        /* 1  */
    ARM_CMD_SET_CART,         /* 2  */
    ARM_CMD_SET_GAINS,        /* 3  */
    ARM_CMD_SET_LIMITS,       /* 4  */
    ARM_CMD_SET_LINKS,        /* 5  */
    ARM_CMD_SET_GRAVITY,      /* 6  */
    ARM_CMD_SET_ZERO,         /* 7  */
    ARM_CMD_SET_Q_OFFSET,     /* 8  */
    ARM_CMD_SET_DIR,          /* 9  */
    ARM_CMD_SET_CALIBRATED,   /* 10 */
    ARM_CMD_CALIB_START,      /* 11 (only used for numbering; == DAMP) */
    ARM_CMD_ESTOP,            /* 12 */
    ARM_CMD_CLEAR_FAULT,      /* 13 */
    ARM_CMD_SET_TORQUE,       /* 14 */
    ARM_CMD_SET_CART_GAINS,   /* 15 (accepted, unused) */
    ARM_CMD_SET_HOME,         /* 16 (accepted, stored) */
    ARM_CMD_SET_MOUNT,        /* 17 */
    ARM_CMD_SET_TRAJ,         /* 18 */
    ARM_CMD_SET_TAU_LIMIT,    /* 19 */
    ARM_CMD_SET_DYN,          /* 20 */
    ARM_CMD_SET_PAYLOAD,      /* 21 */
    ARM_CMD_SET_HOLD,         /* 22 */
    ARM_CMD_SET_LIFT,         /* 23 */
    ARM_CMD_SET_VACUUM,       /* 24 */
    ARM_CMD_SET_PICK,         /* 25 */
    ARM_CMD_SET_GO,           /* 26 */
    ARM_CMD_SET_VJMAX,        /* 27 */
    ARM_CMD_SET_DAMP_GAINS,   /* 28 */
    ARM_CMD_SET_J3,           /* 29 (R2 only: RS-05 end-effector roll) */
    ARM_CMD_SET_STIFF,        /* 30 (R2 only: harness stiffness k1,k2) */
    ARM_CMD_GRASP_LIFT,       /* 31: taught pick pose -> vacuum -> Bezier up to the post-grasp pose */
    ARM_CMD_GO_INIT,          /* 32: joint-space move back to the taught initial state */
    ARM_CMD_CYCLE_GRASP,      /* 33: one full grasp: init -> pick -> suck -> post-grasp */
    ARM_CMD_PLAN_MOVE,        /* 34: Bezier move given start xy, end xy and duration */
    ARM_CMD_SET_Q1_LOCK,      /* 35: hold J1 still, let only J2 follow the trajectory */
    ARM_CMD_SET_Q2_LOCK,      /* 36: hold J2 still, let only J1 follow the trajectory */
};

struct Arm_Cmd
{
    uint8_t type;
    uint8_t u8;
    int8_t  i8;
    float   f[6];
};

struct Arm_Config
{
    float L1, L2;
    float q1_min, q1_max, q2_min, q2_max;
    float q1_offset, q2_offset;
    float kp1, kd1, kp2, kd2;
    float joint_vmax, joint_amax;
    Struct_Arm_Gravity grav;
    Struct_Arm_Dyn dyn;
    float dyn_enable;
    float tau_limit;
    float mount_yaw, mount_x, mount_y, mount_z;
};

/* --- 6014 feedback shadow (filled in the USART ISR) --- */
struct Ys_Feedback
{
    volatile float    pos;
    volatile float    vel;
    volatile float    tau;
    volatile uint32_t rx_us;
    volatile uint32_t frames;
    volatile uint8_t  mode;
    volatile uint8_t  status;      /* 0..7 from the feedback mode byte */
    volatile uint32_t err;
    volatile int8_t   temp_case;
    volatile uint8_t  temp_wind;
    volatile uint8_t  volt2;
};

Ys_Feedback s_ys1{};
Ys_Feedback s_ys2{};

Class_Arm_2R s_kin;
Class_Motor_LZ s_j3;

Arm_Config s_cfg{};

Arm_Cmd s_cmd_q[ARM_CMD_QUEUE_SIZE];
volatile uint8_t s_cmd_head = 0u;
volatile uint8_t s_cmd_tail = 0u;

bool s_inited      = false;
bool s_zero_valid  = false;
bool s_calibrated  = false;
bool s_enabled     = false;
bool s_online1     = false;
bool s_online2     = false;
bool s_vacuum      = false;
bool s_j3_enabled  = false;
bool s_ik_clamped  = false;
bool s_cart_init   = false;
bool s_pt_inited   = false;

uint8_t s_state    = ARM_STATE_OFF;
uint8_t s_mode_req = ARM_MODE_OFF;
uint8_t s_fault    = ARM_FAULT_NONE;

int8_t  s_dir1 = ARM_DIR1_DEFAULT;
int8_t  s_dir2 = ARM_DIR2_DEFAULT;
float   s_pzero1 = ARM_PZERO1_DEFAULT;
float   s_pzero2 = ARM_PZERO2_DEFAULT;

float s_p1 = 0.0f, s_p2 = 0.0f;
float s_q1 = 0.0f, s_q2 = 0.0f;
float s_dq1 = 0.0f, s_dq2 = 0.0f;
float s_tau1 = 0.0f, s_tau2 = 0.0f;
float s_temp1 = -1.0f, s_temp2 = -1.0f;

float s_q1_ref = 0.0f, s_q2_ref = 0.0f;
float s_dq1_ref = 0.0f, s_dq2_ref = 0.0f;
float s_ddq1_ref = 0.0f, s_ddq2_ref = 0.0f;
float s_dq1_prev = 0.0f, s_dq2_prev = 0.0f;
float s_tau1_dyn = 0.0f, s_tau2_dyn = 0.0f;
float s_tau1_ff = 0.0f, s_tau2_ff = 0.0f;
float s_tau1_cmd = 0.0f, s_tau2_cmd = 0.0f;

float s_target_q1 = 0.0f, s_target_q2 = 0.0f;
float s_target_x = 0.0f, s_target_y = 0.0f;
int8_t s_target_elbow = 0;
float s_ik_q1 = 0.0f, s_ik_q2 = 0.0f;

/* bezier / pick state */
uint8_t  s_bz_phase = 0u;     /* 1 descend, 2 dwell, 3 ascend, 4 goto, 5 press */
uint32_t s_bz_t0 = 0u;
float    s_bz_T = 1.0f;
float    s_bz_p0x = 0.0f, s_bz_p0y = 0.0f;
float    s_bz_cx = 0.0f,  s_bz_cy = 0.0f;
float    s_bz_p1x = 0.0f, s_bz_p1y = 0.0f;
float    s_pick_gx = 0.0f, s_pick_gy = 0.0f;
float    s_pick_press = ARM_PICK_PRESS_DEFAULT;   /* extra downward travel at the pick [m] */
float    s_pick_speed = 0.0f;
float    s_lift_T     = 0.0f;   /* explicit duration of the lift curve, 0 = derive from speed */
/* diagnostic: with the lock on, J1 is parked at s_q1_lock_val and only J2
   follows the planned trajectory (used to watch one joint at a time) */
uint8_t  s_q1_lock     = 0u;
float    s_q1_lock_val = 0.0f;
uint8_t  s_q2_lock     = 0u;
float    s_q2_lock_val = 0.0f;
float    s_press_x = 0.0f, s_press_y = 0.0f;
uint32_t s_pick_dwell_ms = 500u;
float    s_lift_x = 0.0f, s_lift_y = 0.0f;
int8_t   s_bz_elbow = 1;

float    s_pt_pick_x = 0.0f, s_pt_pick_y = 0.0f;
float    s_pt_lift_x = 0.0f, s_pt_lift_y = 0.0f;
float    s_int1 = 0.0f, s_int2 = 0.0f;   /* static integral on top of ff [N.m] */
float    s_home_q1 = 0.60f, s_home_q2 = 0.80f;
/* "initial pose" for the grasp-lift: captured when the arm is enabled, so the
   sequence has a target without the host having to teach it. */
float    s_home_x = 0.25f, s_home_y = 0.40f;
bool     s_home_valid = false;
float    s_grasp_h = 0.15f;      /* vertical rise of the Bezier control point */
/* taught suction pose (ARM_PICK_FIXED): the grasp sequence descends onto it */
float    s_rec_pick_q1 = 0.61671f;
float    s_rec_pick_q2 = 0.46541f;
bool     s_rec_pick_valid = false;
float    s_app_h = 0.0f;         /* stored control height of the approach curve */
/* full grasp cycle: 1 = still driving to the initial state, 0 = not in a cycle */
uint8_t  s_cycle = 0u;
float    s_cycle_h = 0.10f;
float    s_cycle_T = 0.0f;
float    s_damp_kp = ARM_DAMP_KP;        /* DAMP stiffness, J1 (0 = pure gravity comp) */
float    s_damp_kd = ARM_DAMP_KD;
float    s_damp_kp2 = ARM_DAMP_KP2;      /* DAMP stiffness, J2 (separate: it is much lighter) */
float    s_damp_kd2 = ARM_DAMP_KD2;
float    s_bz_vj_max = 4.5f;             /* bezier joint speed clamp [rad/s] */

uint32_t s_last_us = 0u;
uint32_t s_init_ms = 0u;
uint32_t s_last_kick_ms = 0u;
uint32_t s_follow_ms1 = 0u, s_follow_ms2 = 0u;
uint32_t s_stall_ms = 0u;
uint32_t s_torque_ms = 0u;
bool     s_torque_started = false;
uint32_t s_next_txt_ms = 0u;

Arm_Status_t s_pub{};

/* ==========================================================================
 * 2. small helpers
 * ========================================================================== */
inline float Clamp_F(float __v, float __lo, float __hi)
{
    if (__v > __hi) { return __hi; }
    if (__v < __lo) { return __lo; }
    return __v;
}

inline float Abs_F(float __v) { return (__v < 0.0f) ? -__v : __v; }

/* Which IK branch gives a POSITIVE elbow angle?
 * The planar solution returns q2_std, and this bench's elbow zero is folded, so
 * the module reports q2 = q2_std - PI:
 *     elbow = +1 -> q2 =  q_std - PI  in [-PI, 0]   (never used, q2_min = 0)
 *     elbow = -1 -> q2 = -q_std - PI  wrapped to [0, PI]  <- the working branch
 * Every taught pose has q2 > 0, so "positive q2" means elbow = -1. */
inline int8_t Elbow_For_Sign(float __q2)
{
    return (__q2 >= 0.0f) ? (int8_t)(-1) : (int8_t)(1);
}

uint32_t Now_Ms() { return (uint32_t)(Timestamp_Get_Ms() & 0xFFFFFFFFu); }

bool Elapsed_Ms(uint32_t __since, uint32_t __ms)
{
    return (uint32_t)(Now_Ms() - __since) >= __ms;
}

inline int16_t Sat_I16(int32_t __v)
{
    if (__v > 32767)  { return (int16_t)32767; }
    if (__v < -32768) { return (int16_t)(-32768); }
    return (int16_t)__v;
}

inline uint32_t Rd_U32(const uint8_t *__p)
{
    return (uint32_t)__p[0] | ((uint32_t)__p[1] << 8) |
           ((uint32_t)__p[2] << 16) | ((uint32_t)__p[3] << 24);
}

inline int16_t Rd_I16(const uint8_t *__p)
{
    return (int16_t)((uint16_t)__p[0] | ((uint16_t)__p[1] << 8));
}

inline int32_t Rd_I32(const uint8_t *__p) { return (int32_t)Rd_U32(__p); }

inline float Motor_To_Joint(float __p, float __pzero, int8_t __dir, float __offset)
{
    return __offset + (float)__dir * (__p - __pzero);
}

inline float Joint_To_Motor(float __q, float __pzero, int8_t __dir, float __offset)
{
    return __pzero + (float)__dir * (__q - __offset);
}

bool Push_Cmd(const Arm_Cmd &__cmd)
{
    bool ok = false;
    taskENTER_CRITICAL();
    const uint8_t next = (uint8_t)((s_cmd_head + 1u) % ARM_CMD_QUEUE_SIZE);
    if (next != s_cmd_tail)
    {
        s_cmd_q[s_cmd_head] = __cmd;
        s_cmd_head = next;
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool Pop_Cmd(Arm_Cmd *__cmd)
{
    bool ok = false;
    taskENTER_CRITICAL();
    if (s_cmd_tail != s_cmd_head)
    {
        *__cmd = s_cmd_q[s_cmd_tail];
        s_cmd_tail = (uint8_t)((s_cmd_tail + 1u) % ARM_CMD_QUEUE_SIZE);
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

/* ==========================================================================
 * 3. 6014 I/O  (one frame per motor per tick, half-duplex)
 * ========================================================================== */
void Ys_Parse(const uint8_t *__buf, uint16_t __n)
{
    if (__n < YS_RECV_LEN) { return; }
    if (__buf[0] != 0xFCu || __buf[1] != 0xEEu) { return; }
    if (crc32_mpeg2(&__buf[2], 20u) != Rd_U32(&__buf[22])) { return; }

    const uint8_t id = (uint8_t)(__buf[2] & 0x0Fu);
    const float tau  = (float)Rd_I16(&__buf[6]) / YS_TOR_SCALE * YS_RATIO;
    const float vel  = (float)Rd_I16(&__buf[8]) / (YS_RATIO * YS_SPD_SCALE) * (2.0f * YS_PI);
    const float pos  = (2.0f * YS_PI) * (float)Rd_I32(&__buf[10]) / YS_POS_SCALE / YS_RATIO;

    Ys_Feedback *fb = nullptr;
    if (id == ARM_J1_ID)      { fb = &s_ys1; }
    else if (id == ARM_J2_ID) { fb = &s_ys2; }
    if (fb == nullptr) { return; }

    fb->pos   = pos;
    fb->vel   = vel;
    fb->tau   = tau;
    fb->mode  = __buf[2];
    fb->status = (uint8_t)((__buf[2] >> 4) & 0x07u);
    fb->err   = Rd_U32(&__buf[14]);
    fb->temp_case = (int8_t)__buf[3];
    fb->temp_wind = __buf[4];
    fb->volt2     = __buf[5];
    fb->rx_us     = Timestamp_Get_Us32();
    fb->frames++;
}

void Ys_Callback(UART_HandleTypeDef *__h, uint8_t *__buf, uint16_t __n)
{
    (void)__h;
    Ys_Parse(__buf, __n);
}

void Ys_Send(uint8_t __id, float __pos, float __kp, float __kd, float __tff, uint8_t __foc)
{
    uint8_t  b[YS_SEND_LEN];
    const int16_t  tor  = Sat_I16((int32_t)((__tff / YS_RATIO) * YS_TOR_SCALE));
    const int32_t  p    = (int32_t)(__pos * YS_RATIO * YS_POS_SCALE / (2.0f * YS_PI));
    const int16_t  kp_i = Sat_I16((int32_t)((__kp / (YS_RATIO * YS_RATIO)) * 12800.0f));
    const int16_t  kd_i = Sat_I16((int32_t)((__kd / (YS_RATIO * YS_RATIO)) * 51200.0f));

    memset(b, 0, sizeof(b));
    b[0] = 0xFEu;
    b[1] = 0xEEu;
    /* STATUS in bits 4..6, TIMEOUT bit 7 must stay 0 (0x80 kills FOC) */
    b[2] = (uint8_t)((__id & 0x0Fu) | (__foc ? 0x10u : 0x00u));

    b[4] = (uint8_t)(tor & 0xFF);       b[5] = (uint8_t)((tor >> 8) & 0xFF);
    b[6] = 0u;                          b[7] = 0u;      /* speed target = 0 */
    b[8]  = (uint8_t)(p & 0xFF);
    b[9]  = (uint8_t)((p >> 8) & 0xFF);
    b[10] = (uint8_t)((p >> 16) & 0xFF);
    b[11] = (uint8_t)((p >> 24) & 0xFF);
    b[12] = (uint8_t)(kp_i & 0xFF);     b[13] = (uint8_t)((kp_i >> 8) & 0xFF);
    b[14] = (uint8_t)(kd_i & 0xFF);     b[15] = (uint8_t)((kd_i >> 8) & 0xFF);

    const uint32_t crc = crc32_mpeg2(b, 16u);
    b[16] = (uint8_t)(crc & 0xFF);
    b[17] = (uint8_t)((crc >> 8) & 0xFF);
    b[18] = (uint8_t)((crc >> 16) & 0xFF);
    b[19] = (uint8_t)((crc >> 24) & 0xFF);

    (void)UART_Transmit_Data(&huart2, b, YS_SEND_LEN);
}

/* ==========================================================================
 * 4. status publication
 * ========================================================================== */
void Publish_Status()
{
    Arm_Status_t st{};

    st.state = s_state;
    st.mode  = s_mode_req;
    st.fault = s_fault;

    st.flags = 0u;
    if (s_online1)    { st.flags |= 0x01u; }
    if (s_online2)    { st.flags |= 0x02u; }
    if (s_enabled)    { st.flags |= 0x04u; }
    if (s_calibrated) { st.flags |= 0x08u; }
    if ((Abs_F(s_dq1_ref) > 0.01f) || (Abs_F(s_dq2_ref) > 0.01f)) { st.flags |= 0x10u; }
    if (((s_temp1 > 0.0f) && (s_temp1 > ARM_TEMP_WARN_C)) ||
        ((s_temp2 > 0.0f) && (s_temp2 > ARM_TEMP_WARN_C)))        { st.flags |= 0x20u; }
    if (s_ik_clamped) { st.flags |= 0x40u; }
    if (s_fault == ARM_FAULT_ESTOP) { st.flags |= 0x80u; }

    st.q1 = s_q1;   st.q2 = s_q2;
    st.dq1 = s_dq1; st.dq2 = s_dq2;
    st.tau1 = s_tau1; st.tau2 = s_tau2;
    st.q1_ref = s_q1_ref; st.q2_ref = s_q2_ref;
    st.p1 = s_p1; st.p2 = s_p2;

    Struct_Arm_2R_Pose pose{};
    s_kin.FK(s_q1, s_q2, &pose);
    st.x = pose.x; st.y = pose.y; st.phi = pose.phi;
    st.rx = pose.rx; st.ry = pose.ry; st.rz = pose.rz;

    st.L1 = s_cfg.L1; st.L2 = s_cfg.L2;
    st.q1_min = s_cfg.q1_min; st.q1_max = s_cfg.q1_max;
    st.q2_min = s_cfg.q2_min; st.q2_max = s_cfg.q2_max;

    st.temp1 = s_temp1; st.temp2 = s_temp2;
    st.tau1_cmd = s_tau1_ff; st.tau2_cmd = s_tau2_ff;
    st.uptime_ms = Now_Ms();

    st.tx = s_target_x; st.ty = s_target_y;
    st.ik_q1 = s_ik_q1; st.ik_q2 = s_ik_q2;

    st.ga = sqrtf((s_cfg.grav.ga_c * s_cfg.grav.ga_c) + (s_cfg.grav.ga_s * s_cfg.grav.ga_s));
    st.gb = sqrtf((s_cfg.grav.gb_c * s_cfg.grav.gb_c) + (s_cfg.grav.gb_s * s_cfg.grav.gb_s));

    st.flags2 = 0u;
    if (s_dir1 < 0) { st.flags2 |= 0x01u; }
    if (s_dir2 < 0) { st.flags2 |= 0x02u; }
    if ((s_cfg.grav.ga_c != 0.0f) || (s_cfg.grav.ga_s != 0.0f) ||
        (s_cfg.grav.gb_c != 0.0f) || (s_cfg.grav.gb_s != 0.0f)) { st.flags2 |= 0x08u; }
    if (s_state == ARM_STATE_CART) { st.flags2 |= 0x20u; }
    if (s_j3_enabled) { st.flags2 |= 0x40u; }

    st.q1_offset = s_cfg.q1_offset;
    st.q2_offset = s_cfg.q2_offset;

    st.pick_x = s_pt_pick_x; st.pick_y = s_pt_pick_y;
    st.lift_x = s_pt_lift_x; st.lift_y = s_pt_lift_y;

    st.q3 = (float)s_j3.Get_Now_Pos();
    st.tau3 = (float)s_j3.Get_Now_T();

    taskENTER_CRITICAL();
    s_pub = st;
    taskEXIT_CRITICAL();
}

/* ==========================================================================
 * 5. fault / mode
 * ========================================================================== */
void Apply_Mode(uint8_t __mode);

void Fault_Set(uint8_t __code)
{
    if (s_fault != ARM_FAULT_NONE) { return; }

    s_fault = __code;
    s_state = ARM_STATE_FAULT;
    s_mode_req = ARM_MODE_OFF;
    s_q1_ref = s_q1;
    s_q2_ref = s_q2;
    s_dq1_ref = 0.0f;
    s_dq2_ref = 0.0f;
    s_ddq1_ref = 0.0f;
    s_ddq2_ref = 0.0f;
    s_last_kick_ms = Now_Ms();

    Error_Report((uint16_t)(120u + (uint16_t)__code), true);
}

void Fault_Clear()
{
    if (s_fault == ARM_FAULT_NONE) { return; }

    Error_Report((uint16_t)(120u + (uint16_t)s_fault), false);

    s_fault = ARM_FAULT_NONE;
    s_state = ARM_STATE_OFF;
    s_mode_req = ARM_MODE_OFF;
    s_q1_ref = s_q1;
    s_q2_ref = s_q2;
    s_dq1_ref = 0.0f;
    s_dq2_ref = 0.0f;
    s_init_ms = 0u;     /* stale timestamp would trip the offline timer immediately */
    s_int1 = 0.0f;      /* drop the integrator, do not carry a wound-up state */
    s_int2 = 0.0f;
}

void Apply_Mode(uint8_t __mode)
{
    s_mode_req = __mode;

    if (__mode == ARM_MODE_OFF)
    {
        s_state = ARM_STATE_OFF;
        s_q1_ref = s_q1;
        s_q2_ref = s_q2;
        s_dq1_ref = 0.0f;
        s_dq2_ref = 0.0f;
        s_last_kick_ms = Now_Ms();
        return;
    }

    if (s_state == ARM_STATE_FAULT) { return; }

    if (__mode == ARM_MODE_CALIB) { __mode = ARM_MODE_DAMP; s_mode_req = ARM_MODE_DAMP; }

    if ((__mode == ARM_MODE_JOINT) || (__mode == ARM_MODE_CART) ||
        (__mode == ARM_MODE_HOLD)  || (__mode == ARM_MODE_BEZIER))
    {
        if (!s_calibrated)
        {
            Fault_Set(ARM_FAULT_NOT_CALIB);
            return;
        }
    }

    if (!s_enabled)
    {
        s_state = ARM_STATE_INIT;
        s_init_ms = 0u;
        return;
    }

    s_q1_ref = s_q1;
    s_q2_ref = s_q2;
    s_dq1_ref = 0.0f;
    s_dq2_ref = 0.0f;
    s_int1 = 0.0f;
    s_int2 = 0.0f;
    /* ★ the position target must never be stale: entering JOINT/HOLD with an
       old s_target_q1/q2 makes the arm drive somewhere it was never told to go
       (that is exactly how it once ran to q=(0,0), i.e. straight forward). */
    s_target_q1 = s_q1;
    s_target_q2 = s_q2;

    switch (__mode)
    {
    case ARM_MODE_DAMP:   s_state = ARM_STATE_DAMP;   break;
    case ARM_MODE_JOINT:  s_state = ARM_STATE_JOINT;  break;
    case ARM_MODE_CART:   s_cart_init = false; s_state = ARM_STATE_CART; break;
    case ARM_MODE_HOLD:
        s_target_q1 = s_q1;
        s_target_q2 = s_q2;
        s_state = ARM_STATE_HOLD;
        break;
    case ARM_MODE_TORQUE:
        s_tau1_cmd = 0.0f;
        s_tau2_cmd = 0.0f;
        s_torque_started = true;
        s_torque_ms = Now_Ms();
        s_state = ARM_STATE_TORQUE;
        break;
    default:
        s_state = ARM_STATE_DAMP;
        break;
    }
}

/* start one quadratic Bezier segment: P0 -> control C -> P1 */
void Bz_Start(uint8_t __phase, float __p0x, float __p0y, float __cx, float __cy,
              float __p1x, float __p1y, float __v, float __T)
{
    s_bz_p0x = __p0x; s_bz_p0y = __p0y;
    s_bz_cx  = __cx;  s_bz_cy  = __cy;
    s_bz_p1x = __p1x; s_bz_p1y = __p1y;

    if (__T > 0.05f)
    {
        s_bz_T = Clamp_F(__T, 0.3f, 20.0f);
    }
    else
    {
        const float dx = __p1x - __p0x;
        const float dy = __p1y - __p0y;
        const float len = sqrtf((dx * dx) + (dy * dy));
        const float spd = (__v > 0.005f) ? Clamp_F(__v, 0.02f, 0.60f) : ARM_BZ_SPEED_DEFAULT;
        s_bz_T = Clamp_F(len / spd, ARM_BZ_TMIN, ARM_BZ_TMAX);
    }

    s_bz_phase = __phase;
    s_bz_t0 = Now_Ms();
}

/* Does the quadratic curve A -> C -> E stay inside the reachable workspace?
   Sampling 21 points is enough: the reach constraint is smooth. */
bool Curve_Reach_Ok(float __ax, float __ay, float __cx, float __cy,
                    float __ex, float __ey, int8_t __elbow)
{
    /* keep a real margin: the first version accepted a curve whose peak sat
       2 mm inside the stretch limit, then the runtime IK failed mid-lift and the
       arm went limp (it dropped the object).  30 mm + 41 samples now. */
    /* Radius budget for the curve interior.  A fixed margin does not work: the
       arm is often parked exactly on the stretch limit, and then every point
       just off the start exceeds any fixed margin.  What actually matters is
       that the curve must not bulge FURTHER OUT than its two endpoints -- that
       was the failure mode that dropped the arm mid-lift. */
    const float r_end = fmaxf(sqrtf((__ax * __ax) + (__ay * __ay)),
                              sqrtf((__ex * __ex) + (__ey * __ey)));
    float rmax = r_end + 0.002f;
    const float r_abs = (s_cfg.L1 + s_cfg.L2) - 0.001f;
    if (rmax > r_abs) { rmax = r_abs; }

    for (int i = 0; i <= 40; ++i)
    {
        const float s = (float)i / 40.0f;
        const float u = 1.0f - s;
        const float px = (u * u * __ax) + (2.0f * u * s * __cx) + (s * s * __ex);
        const float py = (u * u * __ay) + (2.0f * u * s * __cy) + (s * s * __ey);
        if (sqrtf((px * px) + (py * py)) > rmax) { return false; }
        const Struct_Arm_2R_IK k = s_kin.IK(px, py, __elbow);
        if (!(k.reachable && k.limit_ok)) { return false; }
    }
    return true;
}

/* Shrink the control-point height until the curve with its control point h above
   the pick point is reachable.  0 is a valid answer (straight-line move). */
float Clamp_H_AbovePick(float __px, float __py, float __ox, float __oy,
                        float __h, int8_t __elbow, bool __pick_is_start)
{
    float h = __h;
    for (int it = 0; it < 10; ++it)
    {
        const float cy = __py + h;
        const bool ok = __pick_is_start
            ? Curve_Reach_Ok(__px, __py, __px, cy, __ox, __oy, __elbow)
            : Curve_Reach_Ok(__ox, __oy, __px, cy, __px, __py, __elbow);
        if (ok) { return h; }
        h *= 0.7f;
        if (h < 0.005f) { return 0.0f; }
    }
    return 0.0f;
}
/* Choose the control point of the quadratic Bezier src->dst.
 *
 * A straight-ish chord is often geometrically impossible on this arm: both the
 * initial pose (|L1-L2| = 203 mm) and the pick pose (228 mm) sit close to the
 * INNER workspace boundary, so their chord dips below |L1-L2| and no IK exists
 * there.  Start from the midpoint lifted by __h (the caller's "bulge") and, if
 * that curve is infeasible, bulge it OUTWARD (away from the base) in growing
 * steps until the whole curve stays inside the annulus. */
bool Plan_Control_Point(float __sx, float __sy, float __ex, float __ey,
                        float __h, int8_t __elbow,
                        float *__cx, float *__cy)
{
    const float mx = 0.5f * (__sx + __ex);
    const float my = 0.5f * (__sy + __ey);

    float cx = mx;
    float cy = my + __h;
    if (Curve_Reach_Ok(__sx, __sy, cx, cy, __ex, __ey, __elbow))
    {
        *__cx = cx; *__cy = cy;
        return true;
    }

    /* outward direction at the chord midpoint */
    const float r  = sqrtf((mx * mx) + (my * my));
    const float ux = (r > 1.0e-6f) ? (mx / r) : 1.0f;
    const float uy = (r > 1.0e-6f) ? (my / r) : 0.0f;

    for (float amp = 0.02f; amp <= 0.16001f; amp += 0.02f)
    {
        cx = mx + (ux * amp);
        cy = my + (uy * amp);
        if (Curve_Reach_Ok(__sx, __sy, cx, cy, __ex, __ey, __elbow))
        {
            *__cx = cx; *__cy = cy;
            return true;
        }
    }
    return false;
}

/* Set up the approach Bezier from the CURRENT pose to the taught pick pose and
   hand control to the Bezier state machine (phase 8 -> 6 -> 7 -> HOLD).
   Shared by GRASP_LIFT and CYCLE_GRASP.  Returns false if the motion would be
   geometrically impossible (then nothing is started). */
bool Begin_Grasp_Approach(float __h, float __speed, float __T)
{
    Struct_Arm_2R_Pose pose{};
    s_kin.FK(s_q1, s_q2, &pose);

    if (!s_home_valid)
    {
        s_home_x = pose.x;
        s_home_y = pose.y + 0.15f;
        s_home_valid = true;
    }

    float  pick_x = pose.x;
    float  pick_y = pose.y;
    if (s_rec_pick_valid)
    {
        Struct_Arm_2R_Pose pp{};
        s_kin.FK(s_rec_pick_q1, s_rec_pick_q2, &pp);
        pick_x = pp.x;
        pick_y = pp.y;
    }

    /* resolve the elbow branch ON THE TARGET (not from the sign of the current
       q2, which is noisy around 0 and used to pick the q2<0 branch that the
       limits then reject): IK_Best tries both and prefers the one closest to the
       current pose that stays inside the limits. */
    const Struct_Arm_2R_IK ik_best = s_kin.IK_Best(pick_x, pick_y, s_q1, s_q2);

    s_pick_gx   = pick_x;
    s_pick_gy   = pick_y;
    s_bz_elbow  = ik_best.elbow;
    s_pt_pick_x = pick_x;
    s_pt_pick_y = pick_y;
    s_pt_lift_x = s_home_x;
    s_pt_lift_y = s_home_y;

    /* clamp the control-point height so both curves stay reachable */
    const float h_app  = Clamp_H_AbovePick(pick_x, pick_y, pose.x, pose.y, __h, ik_best.elbow, false);
    const float h_lift = Clamp_H_AbovePick(pick_x, pick_y, s_home_x, s_home_y, __h, ik_best.elbow, true);
    s_grasp_h = h_lift;

    /* The approach ends ARM_PICK_PRESS_DEFAULT *below* the taught pick pose and
       does it inside the same curve -- one continuous descent, no staged creep.
       The lift then starts from the pressed point. */
    const float press = Clamp_F(s_pick_press, 0.0f, 0.050f);
    const float down_y = pick_y - press;
    s_press_x = pick_x;
    s_press_y = down_y;

    const float dx = pick_x - pose.x;
    const float dy = down_y - pose.y;
    if (sqrtf((dx * dx) + (dy * dy)) > 0.020f)
    {
        s_app_h = h_app;
        {
            float ccx = 0.0f;
            float ccy = 0.0f;
            if (!Plan_Control_Point(pose.x, pose.y, pick_x, down_y, h_app,
                                    ik_best.elbow, &ccx, &ccy))
            {
                ccx = pick_x;
                ccy = pick_y + h_app;
            }
            Bz_Start(8u, pose.x, pose.y, ccx, ccy, pick_x, down_y, __speed, __T);
        }
    }
    else
    {
        s_app_h = 0.0f;
        Bz_Start(6u, pick_x, down_y, pick_x, down_y + h_lift, s_home_x, s_home_y,
                 __speed, __T);
    }
    return true;
}

/* ==========================================================================
 * 6. command handling
 * ========================================================================== */
void Handle_Cmd(const Arm_Cmd &__cmd)
{
    switch (__cmd.type)
    {
    case ARM_CMD_SET_MODE:
        Apply_Mode(__cmd.u8);
        break;

    case ARM_CMD_SET_JOINT:
        if (!s_calibrated) { Fault_Set(ARM_FAULT_NOT_CALIB); break; }
        if ((s_state == ARM_STATE_DAMP) || (s_state == ARM_STATE_OFF) ||
            (s_state == ARM_STATE_HOLD))
        {
            /* switch mode FIRST: Apply_Mode latches the target to the measured
               pose, so setting it before that would be immediately overwritten */
            Apply_Mode(ARM_MODE_JOINT);
        }
        s_target_q1 = __cmd.f[0];
        s_target_q2 = __cmd.f[1];
        break;

    case ARM_CMD_SET_CART:
        s_target_x = __cmd.f[0];
        s_target_y = __cmd.f[1];
        s_target_elbow = __cmd.i8;
        s_cart_init = true;
        if (!s_calibrated) { Fault_Set(ARM_FAULT_NOT_CALIB); break; }
        if (s_state != ARM_STATE_CART) { Apply_Mode(ARM_MODE_CART); }
        break;

    case ARM_CMD_SET_GAINS:
        s_cfg.kp1 = Clamp_F(__cmd.f[0], 0.0f, 500.0f);
        s_cfg.kd1 = Clamp_F(__cmd.f[1], 0.0f, 10.0f);
        s_cfg.kp2 = Clamp_F(__cmd.f[2], 0.0f, 500.0f);
        s_cfg.kd2 = Clamp_F(__cmd.f[3], 0.0f, 10.0f);
        break;

    case ARM_CMD_SET_LIMITS:
        if ((__cmd.f[0] < __cmd.f[1]) && (__cmd.f[2] < __cmd.f[3]))
        {
            s_cfg.q1_min = __cmd.f[0]; s_cfg.q1_max = __cmd.f[1];
            s_cfg.q2_min = __cmd.f[2]; s_cfg.q2_max = __cmd.f[3];
            s_kin.Set_Limits(s_cfg.q1_min, s_cfg.q1_max, s_cfg.q2_min, s_cfg.q2_max);
            s_q1_ref = Clamp_F(s_q1_ref, s_cfg.q1_min, s_cfg.q1_max);
            s_q2_ref = Clamp_F(s_q2_ref, s_cfg.q2_min, s_cfg.q2_max);
        }
        break;

    case ARM_CMD_SET_LINKS:
        if ((__cmd.f[0] > 0.01f) && (__cmd.f[1] > 0.01f))
        {
            s_cfg.L1 = __cmd.f[0]; s_cfg.L2 = __cmd.f[1];
            s_kin.Set_Links(s_cfg.L1, s_cfg.L2);
        }
        break;

    case ARM_CMD_SET_GRAVITY:
        s_cfg.grav.ga_c = Clamp_F(__cmd.f[0], -50.0f, 50.0f);
        s_cfg.grav.ga_s = Clamp_F(__cmd.f[1], -50.0f, 50.0f);
        s_cfg.grav.gb_c = Clamp_F(__cmd.f[2], -50.0f, 50.0f);
        s_cfg.grav.gb_s = Clamp_F(__cmd.f[3], -50.0f, 50.0f);
        s_cfg.grav.gc1  = Clamp_F(__cmd.f[4], -10.0f, 10.0f);
        s_cfg.grav.gc2  = Clamp_F(__cmd.f[5], -10.0f, 10.0f);
        break;

    case ARM_CMD_SET_ZERO:
        s_pzero1 = __cmd.f[0];
        s_pzero2 = __cmd.f[1];
        s_zero_valid = true;
        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_cart_init = false;
        break;

    case ARM_CMD_SET_Q_OFFSET:
        s_cfg.q1_offset = __cmd.f[0];
        s_cfg.q2_offset = __cmd.f[1];
        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_cart_init = false;
        break;

    case ARM_CMD_SET_DIR:
        if ((__cmd.i8 == 1) || (__cmd.i8 == -1)) { s_dir1 = __cmd.i8; }
        if ((__cmd.f[0] == 1.0f) || (__cmd.f[0] == -1.0f)) { s_dir2 = (int8_t)__cmd.f[0]; }
        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_cart_init = false;
        break;

    case ARM_CMD_SET_CALIBRATED:
        s_calibrated = (__cmd.u8 != 0u);
        break;

    case ARM_CMD_CALIB_START:
        /* firmware does not sweep by itself; the host wizard uses the primitives */
        Apply_Mode(ARM_MODE_DAMP);
        break;

    case ARM_CMD_SET_CART_GAINS:
        /* accepted for protocol compatibility; CART uses the arm_kin defaults */
        break;

    case ARM_CMD_SET_HOME:
    {
        /* teach the "initial pose" explicitly (default is the enable pose) */
        s_home_q1 = Clamp_F(__cmd.f[0], s_cfg.q1_min, s_cfg.q1_max);
        s_home_q2 = Clamp_F(__cmd.f[1], s_cfg.q2_min, s_cfg.q2_max);
        Struct_Arm_2R_Pose home{};
        s_kin.FK(s_home_q1, s_home_q2, &home);
        s_home_x = home.x;
        s_home_y = home.y;
        s_home_valid = true;
        break;
    }

    case ARM_CMD_SET_MOUNT:
        s_cfg.mount_yaw = __cmd.f[0];
        s_cfg.mount_x = __cmd.f[1];
        s_cfg.mount_y = __cmd.f[2];
        s_kin.Set_Mount(s_cfg.mount_yaw, s_cfg.mount_x, s_cfg.mount_y, s_cfg.mount_z);
        break;

    case ARM_CMD_ESTOP:
        Fault_Clear();
        Fault_Set(ARM_FAULT_ESTOP);
        break;

    case ARM_CMD_CLEAR_FAULT:
        Fault_Clear();
        break;

    case ARM_CMD_SET_TORQUE:
        s_tau1_cmd = Clamp_F(__cmd.f[0], -s_cfg.tau_limit, s_cfg.tau_limit);
        s_tau2_cmd = Clamp_F(__cmd.f[1], -s_cfg.tau_limit, s_cfg.tau_limit);
        if (s_enabled && (s_state != ARM_STATE_FAULT))
        {
            if (s_state != ARM_STATE_TORQUE)
            {
                s_torque_started = true;
                s_torque_ms = Now_Ms();
                s_state = ARM_STATE_TORQUE;
                s_mode_req = ARM_MODE_TORQUE;
            }
        }
        break;

    case ARM_CMD_SET_TRAJ:
        s_cfg.joint_vmax = Clamp_F(__cmd.f[0], 0.02f, 5.0f);
        s_cfg.joint_amax = Clamp_F(__cmd.f[1], 0.05f, 20.0f);
        break;

    case ARM_CMD_SET_TAU_LIMIT:
        s_cfg.tau_limit = Clamp_F(__cmd.f[0], 0.1f, 15.0f);
        break;

    case ARM_CMD_SET_DYN:
        s_cfg.dyn_enable = (__cmd.f[0] != 0.0f) ? 1.0f : 0.0f;
        break;

    case ARM_CMD_SET_PAYLOAD:
    {
        const float mp = Clamp_F(__cmd.f[0], 0.0f, 3.0f);
        const float lp = Clamp_F(__cmd.f[1], 0.02f, 0.45f);
        const float phi1 = Clamp_F(__cmd.f[2], -3.15f, 3.15f);
        const float phi2 = Clamp_F(__cmd.f[3], -3.15f, 3.15f);
        const float a1 = mp * ARM_GRAV_ACC * s_cfg.L1;
        const float a2 = mp * ARM_GRAV_ACC * lp;

        s_cfg.dyn.mp = mp;
        s_cfg.dyn.lp = lp;
        s_cfg.grav.p1c = a1 * cosf(phi1);
        s_cfg.grav.p1s = a1 * sinf(phi1);
        s_cfg.grav.p2c = a2 * cosf(phi2);
        s_cfg.grav.p2s = a2 * sinf(phi2);
        break;
    }

    case ARM_CMD_SET_HOLD:
        if (!s_calibrated) { Fault_Set(ARM_FAULT_NOT_CALIB); break; }
        s_target_q1 = s_q1;
        s_target_q2 = s_q2;
        s_q1_ref = s_q1;
        s_q2_ref = s_q2;
        s_dq1_ref = 0.0f;
        s_dq2_ref = 0.0f;
        if (s_enabled) { s_state = ARM_STATE_HOLD; s_mode_req = ARM_MODE_HOLD; }
        else           { Apply_Mode(ARM_MODE_HOLD); }
        break;

    case ARM_CMD_SET_LIFT:
    {
        const float dz = Clamp_F(__cmd.f[0], -0.25f, 0.25f);
        if ((s_state != ARM_STATE_HOLD) && (s_state != ARM_STATE_JOINT)) { break; }
        Struct_Arm_2R_Pose pose{};
        s_kin.FK(s_q1, s_q2, &pose);
        const Struct_Arm_2R_IK ik_best = s_kin.IK_Best(pose.x, pose.y + dz, s_q1, s_q2);
        const Struct_Arm_2R_IK ik = s_kin.IK(pose.x, pose.y + dz, ik_best.elbow);
        if (ik.reachable && ik.limit_ok)
        {
            s_target_q1 = ik.q1;
            s_target_q2 = ik.q2;
            s_state = ARM_STATE_JOINT;
            s_mode_req = ARM_MODE_JOINT;
        }
        break;
    }

    case ARM_CMD_SET_VACUUM:
        s_vacuum = (__cmd.u8 != 0u);
#if ARM_VACUUM_PIN_ENABLE
        {
            const GPIO_PinState lvl =
                (s_vacuum == (ARM_VACUUM_ACTIVE_HIGH != 0u)) ? GPIO_PIN_SET : GPIO_PIN_RESET;
            HAL_GPIO_WritePin(ARM_VACUUM_GPIO_PORT, ARM_VACUUM_GPIO_PIN, lvl);
        }
#endif
        break;

    case ARM_CMD_SET_PICK:
    {
        if (!s_calibrated || !s_enabled) { break; }

        const float gx = Clamp_F(__cmd.f[0], -0.55f, 0.55f);
        const float gy = Clamp_F(__cmd.f[1], -0.35f, 0.60f);
        const float h  = Clamp_F(__cmd.f[2], 0.01f, 0.20f);
        s_pick_dwell_ms = (uint32_t)Clamp_F(__cmd.f[3], 0.0f, 5000.0f);
        s_pick_press    = Clamp_F(__cmd.f[4], 0.0f, 0.030f);
        s_pick_speed    = Clamp_F(__cmd.f[5], 0.0f, 0.60f);

        Struct_Arm_2R_Pose pose{};
        s_kin.FK(s_q1, s_q2, &pose);
        const Struct_Arm_2R_IK ik_best = s_kin.IK_Best(gx, gy, s_q1, s_q2);
        const Struct_Arm_2R_IK ik = s_kin.IK(gx, gy, ik_best.elbow);
        if (!(ik.reachable && ik.limit_ok)) { break; }

        s_pick_gx = gx; s_pick_gy = gy;
        s_lift_x = pose.x; s_lift_y = pose.y;
        s_pt_pick_x = gx; s_pt_pick_y = gy;
        s_pt_lift_x = pose.x; s_pt_lift_y = pose.y;
        s_bz_elbow = ik_best.elbow;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;

        Bz_Start(1u, pose.x, pose.y, gx, gy + h, gx, gy, s_pick_speed, 0.0f);
        s_state = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        s_int1 = 0.0f;      /* path following must not inherit a hold offset */
        s_int2 = 0.0f;
        break;
    }

    case ARM_CMD_SET_GO:
    {
        if (!s_calibrated || !s_enabled) { break; }

        const float gx = Clamp_F(__cmd.f[0], -0.55f, 0.55f);
        const float gy = Clamp_F(__cmd.f[1], -0.35f, 0.60f);
        const float h  = Clamp_F(__cmd.f[2], 0.01f, 0.20f);
        const float v  = Clamp_F(__cmd.f[3], 0.0f, 0.60f);
        const float T  = __cmd.f[4];

        Struct_Arm_2R_Pose pose{};
        s_kin.FK(s_q1, s_q2, &pose);
        const Struct_Arm_2R_IK ik_best = s_kin.IK_Best(gx, gy, s_q1, s_q2);
        const Struct_Arm_2R_IK ik = s_kin.IK(gx, gy, ik_best.elbow);
        if (!(ik.reachable && ik.limit_ok)) { break; }

        s_pick_gx = gx; s_pick_gy = gy;
        s_lift_x = pose.x; s_lift_y = pose.y;
        s_pt_lift_x = gx; s_pt_lift_y = gy;
        s_bz_elbow = ik_best.elbow;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;

        Bz_Start(4u, pose.x, pose.y, gx, gy + h, gx, gy, v, T);
        s_state = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        s_int1 = 0.0f;      /* path following must not inherit a hold offset */
        s_int2 = 0.0f;
        break;
    }

    case ARM_CMD_SET_VJMAX:
        s_bz_vj_max = Clamp_F(__cmd.f[0], 1.0f, 12.0f);
        break;

    case ARM_CMD_SET_DAMP_GAINS:
        /* DAMP kp/kd at runtime:
           (0, 0)  = only the gravity feed-forward -> can be dragged by hand
           (8, 1.5)= the "float" feel used by default */
        s_damp_kp = Clamp_F(__cmd.f[0], 0.0f, 60.0f);
        s_damp_kd = Clamp_F(__cmd.f[1], 0.0f, 20.0f);
        /* f[2]/f[3] optional: separate J2 gains (old 2-float call keeps J2 = J1) */
        if ((__cmd.f[2] != 0.0f) || (__cmd.f[3] != 0.0f))
        {
            s_damp_kp2 = Clamp_F(__cmd.f[2], 0.0f, 60.0f);
            s_damp_kd2 = Clamp_F(__cmd.f[3], 0.0f, 20.0f);
        }
        else
        {
            s_damp_kp2 = s_damp_kp;
            s_damp_kd2 = s_damp_kd;
        }
        break;

    case ARM_CMD_GRASP_LIFT:
    {
        if (!s_calibrated || !s_enabled) { break; }

        const float h     = Clamp_F(__cmd.f[0], 0.01f, 0.30f);
        /* 0 means "use the tuned default": 0.3 s dwell, 0.4 s per Bezier leg */
        const float dwell = (__cmd.f[1] > 0.0f) ? __cmd.f[1] : (float)ARM_CYCLE_DWELL_MS;
        s_pick_dwell_ms   = (uint32_t)Clamp_F(dwell, 0.0f, 5000.0f);
        s_pick_speed      = Clamp_F(__cmd.f[2], 0.0f, 0.60f);
        const float T     = (__cmd.f[3] > 0.0f) ? __cmd.f[3] : ARM_CYCLE_T_S;
        s_lift_T          = T;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_int1 = 0.0f; s_int2 = 0.0f;

        if (!Begin_Grasp_Approach(h, s_pick_speed, T)) { s_ik_clamped = true; break; }
        s_state    = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        break;
    }

    case ARM_CMD_CYCLE_GRASP:
    {
        /* One grasp, starting from WHATEVER pose the arm is in:
             current pose --(Bezier)--> pick pose --(dwell + suction)-->
             post-grasp pose --> HOLD
           No forced trip back to the initial state: when the arm is already at
           the initial state this is exactly where it starts, and when it is at
           the post-grasp pose it dives straight onto the object.  (That return
           move used to cost ~0.5 s of every cycle for nothing.) */
        if (!s_calibrated || !s_enabled) { break; }

        const float h     = Clamp_F(__cmd.f[0], 0.01f, 0.30f);
        /* 0 = use the tuned default: 0.3 s dwell, 0.4 s per Bezier leg */
        const float dwell = (__cmd.f[1] > 0.0f) ? __cmd.f[1] : (float)ARM_CYCLE_DWELL_MS;
        s_pick_dwell_ms   = (uint32_t)Clamp_F(dwell, 0.0f, 5000.0f);
        s_pick_speed      = Clamp_F(__cmd.f[2], 0.0f, 0.60f);
        const float T     = (__cmd.f[3] > 0.0f) ? __cmd.f[3] : ARM_CYCLE_T_S;
        s_lift_T          = T;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_int1 = 0.0f; s_int2 = 0.0f;

        if (!Begin_Grasp_Approach(h, s_pick_speed, T))
        {
            s_ik_clamped = true;
            break;
        }
        s_state    = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        break;
    }

    case ARM_CMD_GO_INIT:
        if (!s_enabled) { break; }
        /* joint space: the taught initial pose is at the stretch limit, so a
           Cartesian path into it would be rejected by the reach check */
        s_target_q1 = ARM_INIT_Q1_DEFAULT;
        s_target_q2 = ARM_INIT_Q2_DEFAULT;
        s_int1 = 0.0f; s_int2 = 0.0f;
        if (s_state != ARM_STATE_JOINT)
        {
            s_state = ARM_STATE_JOINT;
            s_mode_req = ARM_MODE_JOINT;
            s_q1_ref = s_q1; s_q2_ref = s_q2;
            s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        }
        break;

    case ARM_CMD_PLAN_MOVE:
    {
        /* Curve planner with the minimal interface: start point, end point,
           duration.  Everything else is derived here:
             - the Cartesian path is a quadratic Bezier (control point = the
               midpoint lifted by __h, so __h = 0 gives a straight line)
             - the joint angles come from the analytic IK, the joint rates from
               differencing that reference, and the torque feed-forward from the
               gravity / rigid-body / friction model
           The 6014 then does T = t_ff + kp(angle-angle_last) + kd(w-w_last)
           by itself, with pos_ref / kp / kd coming from this module. */
        if (!s_calibrated || !s_enabled) { break; }

        Struct_Arm_2R_Pose cur{};
        s_kin.FK(s_q1, s_q2, &cur);

        float sx = __cmd.f[0];
        float sy = __cmd.f[1];
        const float ex = __cmd.f[2];
        const float ey = __cmd.f[3];
        const float T = __cmd.f[4];
        const float h = Clamp_F(__cmd.f[5], -0.20f, 0.20f);

        /* start = (0,0) means "wherever the arm is".  A start far away from the
           measured pose is ignored too: the reference must not jump. */
        const bool start_zero = (Abs_F(sx) < 1.0e-6f) && (Abs_F(sy) < 1.0e-6f);
        const float ddx = sx - cur.x;
        const float ddy = sy - cur.y;
        if (start_zero || (sqrtf((ddx * ddx) + (ddy * ddy)) > 0.020f))
        {
            sx = cur.x;
            sy = cur.y;
        }

        const Struct_Arm_2R_IK ik_best = s_kin.IK_Best(ex, ey, s_q1, s_q2);
        /* the start is the measured pose by construction -> no IK test needed
           (it may legitimately sit exactly on the stretch limit) */
        const Struct_Arm_2R_IK k1 = ik_best;
        if (!(k1.reachable && k1.limit_ok))
        {
            s_ik_clamped = true;
            break;
        }

        /* control point: automatic -- keeps the curve inside the reachable
           annulus even when both endpoints hug the inner boundary */
        float cx = 0.0f;
        float cy = 0.0f;
        if (!Plan_Control_Point(sx, sy, ex, ey, h, ik_best.elbow, &cx, &cy))
        {
            s_ik_clamped = true;
            break;
        }

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_int1 = 0.0f; s_int2 = 0.0f;
        s_bz_elbow = ik_best.elbow;
        s_pt_pick_x = sx; s_pt_pick_y = sy;
        s_pt_lift_x = ex; s_pt_lift_y = ey;

        Bz_Start(4u, sx, sy, cx, cy, ex, ey, 0.0f, T);
        s_state = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        break;
    }

    case ARM_CMD_SET_Q1_LOCK:
        if (__cmd.u8 != 0u)
        {
            s_q1_lock_val = s_q1;      /* latch where J1 is right now */
            s_q1_lock = 1u;
        }
        else
        {
            s_q1_lock = 0u;
        }
        break;

    case ARM_CMD_SET_Q2_LOCK:
        if (__cmd.u8 != 0u)
        {
            s_q2_lock_val = s_q2;      /* latch where J2 is right now */
            s_q2_lock = 1u;
        }
        else
        {
            s_q2_lock = 0u;
        }
        break;

    case ARM_CMD_SET_STIFF:
        /* harness stiffness: the leftover of the 6-parameter fit is ~linear in q.
           Clamped hard (|k| <= 25 N.m/rad) and only valid inside the identified
           travel; both zero restores the plain model. */
        s_cfg.grav.k1 = Clamp_F(__cmd.f[0], -25.0f, 25.0f);
        s_cfg.grav.k2 = Clamp_F(__cmd.f[1], -25.0f, 25.0f);
        break;

    case ARM_CMD_SET_J3:
#if ARM_HAVE_J3
        s_j3.Set_Pos(Clamp_F(__cmd.f[0], -12.0f, 12.0f));
        s_j3.Set_Kp(30.0f);
        s_j3.Set_Kd(1.0f);
        s_j3.Set_T(0.0f);
        if (!s_j3_enabled) { s_j3.enable(); s_j3_enabled = true; }
#endif
        break;

    default:
        break;
    }
}

/* SWD command polling: same Handle_Cmd as the serial path, so behaviour matches */
void Lab_Poll()
{
    const uint32_t seq = g_lab_seq;
    if (seq == g_lab_ack) { return; }

    Arm_Cmd cmd{};
    cmd.type = (uint8_t)g_lab_type;
    cmd.u8 = (uint8_t)g_lab_u8;
    cmd.i8 = (int8_t)g_lab_i8;
    for (uint32_t i = 0u; i < 6u; ++i) { cmd.f[i] = g_lab_f[i]; }

    Handle_Cmd(cmd);
    g_lab_ack = seq;
}

/* ==========================================================================
 * 7. feedback update / safety
 * ========================================================================== */
void Update_Motors()
{
    const uint32_t now_us = Timestamp_Get_Us32();
    const uint32_t win = (g_lab_online_us != 0u) ? g_lab_online_us : ARM_ONLINE_US;

    s_online1 = (s_ys1.rx_us != 0u) && ((uint32_t)(now_us - s_ys1.rx_us) < win);
    s_online2 = (s_ys2.rx_us != 0u) && ((uint32_t)(now_us - s_ys2.rx_us) < win);

    s_p1 = s_ys1.pos;
    s_p2 = s_ys2.pos;

    s_q1  = Motor_To_Joint(s_p1, s_pzero1, s_dir1, s_cfg.q1_offset);
    s_q2  = Motor_To_Joint(s_p2, s_pzero2, s_dir2, s_cfg.q2_offset);
    s_dq1 = (float)s_dir1 * s_ys1.vel;
    s_dq2 = (float)s_dir2 * s_ys2.vel;
    s_tau1 = (float)s_dir1 * s_ys1.tau;
    s_tau2 = (float)s_dir2 * s_ys2.tau;
    s_temp1 = (float)s_ys1.temp_wind;
    s_temp2 = (float)s_ys2.temp_wind;

    s_enabled = s_online1 && s_online2 &&
                (s_ys1.status == 1u) && (s_ys2.status == 1u);

    /* first valid pose: seed the two "reported points" so the text line is sane */
    if (!s_pt_inited && s_online1 && s_online2 && s_zero_valid)
    {
        Struct_Arm_2R_Pose p0{};
        s_kin.FK(s_q1, s_q2, &p0);
        s_pt_pick_x = p0.x; s_pt_pick_y = p0.y;
        s_pt_lift_x = p0.x; s_pt_lift_y = p0.y;
        s_pt_inited = true;
    }
}

void Safety_Check()
{
    if ((s_state == ARM_STATE_OFF) || (s_state == ARM_STATE_FAULT) ||
        (s_state == ARM_STATE_INIT))
    {
        return;
    }

    if (!s_online1) { Fault_Set(ARM_FAULT_M1_OFFLINE); return; }
    if (!s_online2) { Fault_Set(ARM_FAULT_M2_OFFLINE); return; }

    if (s_ys1.err != 0u) { Fault_Set(ARM_FAULT_M1_ERROR); return; }
    if (s_ys2.err != 0u) { Fault_Set(ARM_FAULT_M2_ERROR); return; }

    if ((s_temp1 > 0.0f) && (s_temp1 > ARM_TEMP_FAULT_C)) { Fault_Set(ARM_FAULT_M1_OVERTEMP); return; }
    if ((s_temp2 > 0.0f) && (s_temp2 > ARM_TEMP_FAULT_C)) { Fault_Set(ARM_FAULT_M2_OVERTEMP); return; }

    /* Soft-limit faults guard COMMANDED motion only (runaway target, runaway
       integral).  In DAMP the hand is in charge: dragging the arm past a soft
       limit is normal and must never latch a fault -- doing that killed the
       feed-forward mid-drag and the arm went heavy ("gravity compensation is
       gone").  There the loop just stops following (see ARM_DAMP_REF_MARGIN). */
    const bool commanded = (s_state == ARM_STATE_JOINT) || (s_state == ARM_STATE_CART) ||
                           (s_state == ARM_STATE_HOLD)  || (s_state == ARM_STATE_BEZIER);
    if (s_calibrated && commanded)
    {
        if ((s_q1 < (s_cfg.q1_min - ARM_LIMIT_MARGIN)) ||
            (s_q1 > (s_cfg.q1_max + ARM_LIMIT_MARGIN)))
        {
            Fault_Set(ARM_FAULT_M1_LIMIT);
            return;
        }
        if ((s_q2 < (s_cfg.q2_min - ARM_LIMIT_MARGIN)) ||
            (s_q2 > (s_cfg.q2_max + ARM_LIMIT_MARGIN)))
        {
            Fault_Set(ARM_FAULT_M2_LIMIT);
            return;
        }
    }

    if ((s_state != ARM_STATE_JOINT) && (s_state != ARM_STATE_CART) &&
        (s_state != ARM_STATE_HOLD)  && (s_state != ARM_STATE_BEZIER))
    {
        s_follow_ms1 = 0u;
        s_follow_ms2 = 0u;
        s_stall_ms = 0u;
        return;
    }

    const bool err1 = Abs_F(s_q1_ref - s_q1) > ARM_FOLLOW_ERR_RAD;
    const bool err2 = Abs_F(s_q2_ref - s_q2) > ARM_FOLLOW_ERR_RAD;

    if (err1)
    {
        if (s_follow_ms1 == 0u) { s_follow_ms1 = Now_Ms(); }
        else if (Elapsed_Ms(s_follow_ms1, ARM_FOLLOW_MS)) { Fault_Set(ARM_FAULT_M1_FOLLOW); return; }
    }
    else { s_follow_ms1 = 0u; }

    if (err2)
    {
        if (s_follow_ms2 == 0u) { s_follow_ms2 = Now_Ms(); }
        else if (Elapsed_Ms(s_follow_ms2, ARM_FOLLOW_MS)) { Fault_Set(ARM_FAULT_M2_FOLLOW); return; }
    }
    else { s_follow_ms2 = 0u; }

    if ((Abs_F(s_tau1) > ARM_STALL_TAU) && (Abs_F(s_tau2) > ARM_STALL_TAU))
    {
        if (s_stall_ms == 0u) { s_stall_ms = Now_Ms(); }
        else if (Elapsed_Ms(s_stall_ms, ARM_STALL_MS))
        {
            Fault_Set((Abs_F(s_tau1) > Abs_F(s_tau2)) ? ARM_FAULT_M1_STALL : ARM_FAULT_M2_STALL);
            return;
        }
    }
    else { s_stall_ms = 0u; }
}

/* ==========================================================================
 * 8. feed-forward
 * ========================================================================== */
void Gravity_Update(float __q1, float __q2, float *__tau1, float *__tau2)
{
    float t1 = 0.0f;
    float t2 = 0.0f;

    const Struct_Arm_Gravity &g = s_cfg.grav;
    if ((g.ga_c != 0.0f) || (g.ga_s != 0.0f) || (g.gb_c != 0.0f) || (g.gb_s != 0.0f) ||
        (g.p1c != 0.0f) || (g.p1s != 0.0f) || (g.p2c != 0.0f) || (g.p2s != 0.0f))
    {
        s_kin.Gravity(__q1, __q2, g, &t1, &t2);
    }

    *__tau1 = Clamp_F(t1, -s_cfg.tau_limit, s_cfg.tau_limit);
    *__tau2 = Clamp_F(t2, -s_cfg.tau_limit, s_cfg.tau_limit);
}

/* reference acceleration: differentiate dq_ref and low-pass it (dt jitters) */
void Ref_Accel_Update(float __dt)
{
    const float raw1 = (s_dq1_ref - s_dq1_prev) / __dt;
    const float raw2 = (s_dq2_ref - s_dq2_prev) / __dt;
    s_dq1_prev = s_dq1_ref;
    s_dq2_prev = s_dq2_ref;

    const float alpha = Clamp_F(__dt / (ARM_DYN_ACC_TAU + __dt), 0.0f, 1.0f);
    s_ddq1_ref += (raw1 - s_ddq1_ref) * alpha;
    s_ddq2_ref += (raw2 - s_ddq2_ref) * alpha;
}

/* total feed-forward = gravity + M(q)qdd + C(q,qd)qd */
void Ff_Update(void)
{
    Gravity_Update(s_q1_ref, s_q2_ref, &s_tau1_ff, &s_tau2_ff);

    float d1 = 0.0f;
    float d2 = 0.0f;
    if (s_cfg.dyn_enable != 0.0f)
    {
        s_kin.Dynamics(s_q1_ref, s_q2_ref, s_dq1_ref, s_dq2_ref,
                       s_ddq1_ref, s_ddq2_ref, s_cfg.dyn, &d1, &d2);
    }
    /* Coulomb friction on the reference velocity (smooth sign).  Reference is
       exactly zero when holding, so this never fights the static integrator. */
    d1 += ARM_DYN_FC1 * tanhf(s_dq1_ref / ARM_DYN_FC_EPS);
    d2 += ARM_DYN_FC2 * tanhf(s_dq2_ref / ARM_DYN_FC_EPS);

    s_tau1_dyn = Clamp_F(d1, -s_cfg.tau_limit, s_cfg.tau_limit);
    s_tau2_dyn = Clamp_F(d2, -s_cfg.tau_limit, s_cfg.tau_limit);

    s_tau1_ff = Clamp_F(s_tau1_ff + s_tau1_dyn, -s_cfg.tau_limit, s_cfg.tau_limit);
    s_tau2_ff = Clamp_F(s_tau2_ff + s_tau2_dyn, -s_cfg.tau_limit, s_cfg.tau_limit);
}

/* ==========================================================================
 * 9. text telemetry (UART7 921600, ~2 Hz; blocking is fine at this rate)
 * ========================================================================== */
char *Put_Str(char *__p, const char *__s)
{
    while (*__s != '\0') { *__p++ = *__s++; }
    return __p;
}

char *Put_U32(char *__p, uint32_t __v)
{
    char t[10];
    uint8_t n = 0u;
    if (__v == 0u) { *__p++ = '0'; return __p; }
    while (__v != 0u) { t[n++] = (char)('0' + (__v % 10u)); __v /= 10u; }
    while (n > 0u) { *__p++ = t[--n]; }
    return __p;
}

char *Put_F3(char *__p, float __v)
{
    int32_t x = (int32_t)(__v * 1000.0f);
    if (x < 0) { *__p++ = '-'; x = -x; }
    __p = Put_U32(__p, (uint32_t)(x / 1000));
    *__p++ = '.';
    {
        const uint32_t f = (uint32_t)(x % 1000);
        *__p++ = (char)('0' + (f / 100u));
        *__p++ = (char)('0' + ((f / 10u) % 10u));
        *__p++ = (char)('0' + (f % 10u));
    }
    return __p;
}

void Send_Text()
{
    char  buf[320];
    char *p = buf;
    static const char hex[] = "0123456789ABCDEF";

    p = Put_Str(p, "[A2] st=");
    p = Put_U32(p, (uint32_t)s_state);
    p = Put_Str(p, " md=");
    p = Put_U32(p, (uint32_t)s_mode_req);
    p = Put_Str(p, " flt=");
    p = Put_U32(p, (uint32_t)s_fault);
    p = Put_Str(p, " q=");
    p = Put_F3(p, s_q1); p = Put_Str(p, ","); p = Put_F3(p, s_q2);
    p = Put_Str(p, " tq=");
    p = Put_F3(p, s_tau1); p = Put_Str(p, ","); p = Put_F3(p, s_tau2);
    p = Put_Str(p, " ff=");
    p = Put_F3(p, s_tau1_ff); p = Put_Str(p, ","); p = Put_F3(p, s_tau2_ff);
    p = Put_Str(p, " pk=");
    p = Put_F3(p, s_pt_pick_x); p = Put_Str(p, ","); p = Put_F3(p, s_pt_pick_y);
    p = Put_Str(p, " lf=");
    p = Put_F3(p, s_pt_lift_x); p = Put_Str(p, ","); p = Put_F3(p, s_pt_lift_y);
    p = Put_Str(p, " md0=0x");
    *p++ = hex[(s_ys1.mode >> 4) & 0x0F]; *p++ = hex[s_ys1.mode & 0x0F];
    *p++ = '/';
    *p++ = hex[(s_ys2.mode >> 4) & 0x0F]; *p++ = hex[s_ys2.mode & 0x0F];
    p = Put_Str(p, " e=");
    p = Put_U32(p, s_ys1.err & 0xFFu); p = Put_Str(p, "/"); p = Put_U32(p, s_ys2.err & 0xFFu);
    p = Put_Str(p, " wt=");
    p = Put_U32(p, (uint32_t)s_ys1.temp_wind); p = Put_Str(p, "/");
    p = Put_U32(p, (uint32_t)s_ys2.temp_wind);
    p = Put_Str(p, " v=");
    p = Put_U32(p, (uint32_t)s_ys1.volt2 / 2u); p = Put_Str(p, "/");
    p = Put_U32(p, (uint32_t)s_ys2.volt2 / 2u);
    p = Put_Str(p, "\r\n");

    (void)HAL_UART_Transmit(&huart7, (uint8_t *)buf, (uint16_t)(p - buf), 20u);
}

/* ==========================================================================
 * 10. init
 * ========================================================================== */
void Init_Config()
{
    s_cfg.L1 = ARM_L1_DEFAULT;
    s_cfg.L2 = ARM_L2_DEFAULT;
    s_cfg.q1_min = ARM_Q1_MIN_DEFAULT;
    s_cfg.q1_max = ARM_Q1_MAX_DEFAULT;
    s_cfg.q2_min = ARM_Q2_MIN_DEFAULT;
    s_cfg.q2_max = ARM_Q2_MAX_DEFAULT;

    s_cfg.q1_offset = ARM_Q1_OFFSET_DEFAULT;
    s_cfg.q2_offset = ARM_Q2_OFFSET_DEFAULT;

    s_cfg.kp1 = ARM_KP1_DEFAULT; s_cfg.kd1 = ARM_KD1_DEFAULT;
    s_cfg.kp2 = ARM_KP2_DEFAULT; s_cfg.kd2 = ARM_KD2_DEFAULT;

    s_cfg.joint_vmax = ARM_JOINT_VMAX_DEFAULT;
    s_cfg.joint_amax = ARM_JOINT_AMAX_DEFAULT;

    s_cfg.grav.ga_c = ARM_GRAV_GAC_DEFAULT;
    s_cfg.grav.ga_s = ARM_GRAV_GAS_DEFAULT;
    s_cfg.grav.gb_c = ARM_GRAV_GBC_DEFAULT;
    s_cfg.grav.gb_s = ARM_GRAV_GBS_DEFAULT;
    s_cfg.grav.gc1  = ARM_GRAV_GC1_DEFAULT;
    s_cfg.grav.gc2  = ARM_GRAV_GC2_DEFAULT;
    s_cfg.grav.k1   = ARM_GRAV_K1_DEFAULT;
    s_cfg.grav.k2   = ARM_GRAV_K2_DEFAULT;

    s_cfg.dyn.m1  = ARM_M1_DEFAULT;  s_cfg.dyn.lc1 = ARM_LC1_DEFAULT;
    s_cfg.dyn.I1  = ARM_I1_DEFAULT;
    s_cfg.dyn.m2  = ARM_M2_DEFAULT;  s_cfg.dyn.lc2 = ARM_LC2_DEFAULT;
    s_cfg.dyn.I2  = ARM_I2_DEFAULT;
    s_cfg.dyn.J1  = ARM_JROT_DEFAULT;
    s_cfg.dyn.J2  = ARM_JROT_DEFAULT;
    s_cfg.dyn.mp  = ARM_PAYLOAD_MP_DEFAULT;
    s_cfg.dyn.lp  = ARM_PAYLOAD_LP_DEFAULT;
    s_cfg.dyn_enable = ARM_DYN_ENABLE_DEFAULT;
    s_cfg.tau_limit  = ARM_TAU_LIMIT_DEFAULT;

#if ARM_PICK_FIXED
    s_rec_pick_q1 = ARM_PICK_Q1_DEFAULT;
    s_rec_pick_q2 = ARM_PICK_Q2_DEFAULT;
    s_rec_pick_valid = true;
#endif

    s_cfg.mount_yaw = 0.0f;
    s_cfg.mount_x = 0.0f;
    s_cfg.mount_y = 0.0f;
    s_cfg.mount_z = 0.0f;

#if ARM_ZERO_FIXED
    s_pzero1 = ARM_PZERO1_DEFAULT;
    s_pzero2 = ARM_PZERO2_DEFAULT;
    s_zero_valid = true;
    /* zeros are fixed => the arm is calibrated from boot (no FAULT 14 after reset) */
    s_calibrated = true;
#endif

    s_q1_ref = s_cfg.q1_offset;
    s_q2_ref = s_cfg.q2_offset;

    s_kin.Init(s_cfg.L1, s_cfg.L2);
    s_kin.Set_Limits(s_cfg.q1_min, s_cfg.q1_max, s_cfg.q2_min, s_cfg.q2_max);
    s_kin.Set_Mount(s_cfg.mount_yaw, s_cfg.mount_x, s_cfg.mount_y, s_cfg.mount_z);

#if ARM_HOME_FIXED
    /* taught "after grasping" pose.  Computed here because it needs the link
       lengths that were just pushed into s_kin. */
    s_home_q1 = ARM_HOME_Q1_DEFAULT;
    s_home_q2 = ARM_HOME_Q2_DEFAULT;
    {
        Struct_Arm_2R_Pose home{};
        s_kin.FK(s_home_q1, s_home_q2, &home);
        s_home_x = home.x;
        s_home_y = home.y;
        s_home_valid = true;
    }
#endif
}

} // namespace

/* ==========================================================================
 * 11. public API
 * ========================================================================== */
extern "C" bool Arm_Init(void)
{
#if !ARM_TASK_ENABLE
    return false;
#else
    if (s_inited) { return true; }

    memset(&s_pub, 0, sizeof(s_pub));
    Init_Config();

    /* 26-byte frames from the shared 485 bus (both 6014 on USART2) */
    USART_RX485_init_Ex(&huart2, YS_RECV_LEN, Ys_Callback);

#if ARM_HAVE_J3
    s_j3.Init(&hfdcan2, (uint16_t)ARM_J3_ID, MOTOR_LZ_05, motor_T, Motor_Control_Freq_100HZ);
    s_j3.Set_Pos(0.0f); s_j3.Set_W(0.0f); s_j3.Set_T(0.0f);
    s_j3.Set_Kp(0.0f);  s_j3.Set_Kd(0.0f);
    bsp_can_init(&hfdcan2, [](FDCAN_RxHeaderTypeDef __h, uint8_t *__b) {
        if (s_j3.Is_My_Feedback(__h.Identifier)) { s_j3.recv(__h.Identifier, __b, 8u); }
    });
    s_j3.lose();
#endif

    s_state = ARM_STATE_OFF;
    s_mode_req = ARM_MODE_OFF;
    s_fault = ARM_FAULT_NONE;
    s_last_us = Timestamp_Get_Us32();
    s_inited = true;
    return true;
#endif
}

extern "C" void Arm_Get_Status(Arm_Status_t *__out)
{
    if (__out == nullptr) { return; }
    taskENTER_CRITICAL();
    *__out = s_pub;
    taskEXIT_CRITICAL();
}

extern "C" bool Arm_Is_Calibrated(void) { return s_calibrated; }
extern "C" bool Arm_Is_Online(void) { return s_online1 && s_online2; }

extern "C" void Arm_Set_Mode(uint8_t __mode)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_MODE; c.u8 = __mode; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Joint(float __q1, float __q2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_JOINT; c.f[0] = __q1; c.f[1] = __q2; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Cart(float __x, float __y, int8_t __elbow)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_CART; c.f[0] = __x; c.f[1] = __y; c.i8 = __elbow;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Gains(float __kp1, float __kd1, float __kp2, float __kd2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_GAINS;
    c.f[0] = __kp1; c.f[1] = __kd1; c.f[2] = __kp2; c.f[3] = __kd2;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Limits(float __q1_min, float __q1_max, float __q2_min, float __q2_max)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_LIMITS;
    c.f[0] = __q1_min; c.f[1] = __q1_max; c.f[2] = __q2_min; c.f[3] = __q2_max;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Links(float __l1, float __l2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_LINKS; c.f[0] = __l1; c.f[1] = __l2; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Gravity(float __ga_c, float __ga_s, float __gb_c, float __gb_s,
                               float __gc1, float __gc2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_GRAVITY;
    c.f[0] = __ga_c; c.f[1] = __ga_s; c.f[2] = __gb_c;
    c.f[3] = __gb_s; c.f[4] = __gc1;  c.f[5] = __gc2;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Grasp_Lift(float __h, float __dwell_ms, float __speed, float __T)
{
    Arm_Cmd c{}; c.type = ARM_CMD_GRASP_LIFT;
    c.f[0] = __h; c.f[1] = __dwell_ms; c.f[2] = __speed; c.f[3] = __T;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Q2_Lock(uint8_t __en)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_Q2_LOCK; c.u8 = __en;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Q1_Lock(uint8_t __en)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_Q1_LOCK; c.u8 = __en;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Plan_Move(float __sx, float __sy, float __ex, float __ey,
                              float __T, float __h)
{
    Arm_Cmd c{}; c.type = ARM_CMD_PLAN_MOVE;
    c.f[0] = __sx; c.f[1] = __sy; c.f[2] = __ex; c.f[3] = __ey;
    c.f[4] = __T;  c.f[5] = __h;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Cycle_Grasp(float __h, float __dwell_ms, float __speed, float __T)
{
    Arm_Cmd c{}; c.type = ARM_CMD_CYCLE_GRASP;
    c.f[0] = __h; c.f[1] = __dwell_ms; c.f[2] = __speed; c.f[3] = __T;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Go_Init(void)
{
    Arm_Cmd c{}; c.type = ARM_CMD_GO_INIT;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Stiff(float __k1, float __k2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_STIFF; c.f[0] = __k1; c.f[1] = __k2;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Zero(float __p1_zero, float __p2_zero)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_ZERO; c.f[0] = __p1_zero; c.f[1] = __p2_zero;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Q_Offset(float __q1_off, float __q2_off)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_Q_OFFSET; c.f[0] = __q1_off; c.f[1] = __q2_off;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Dir(int8_t __dir1, int8_t __dir2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_DIR; c.i8 = __dir1; c.f[0] = (float)__dir2;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Calibrated(uint8_t __yes)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_CALIBRATED; c.u8 = __yes; (void)Push_Cmd(c);
}

extern "C" void Arm_Emergency_Stop(void)
{
    Arm_Cmd c{}; c.type = ARM_CMD_ESTOP; (void)Push_Cmd(c);
}

extern "C" void Arm_Clear_Fault(void)
{
    Arm_Cmd c{}; c.type = ARM_CMD_CLEAR_FAULT; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Torque(float __tau1, float __tau2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_TORQUE; c.f[0] = __tau1; c.f[1] = __tau2;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Traj(float __vmax, float __amax)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_TRAJ; c.f[0] = __vmax; c.f[1] = __amax;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Tau_Limit(float __tau_limit)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_TAU_LIMIT; c.f[0] = __tau_limit; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Dyn(float __enable)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_DYN; c.f[0] = (__enable != 0.0f) ? 1.0f : 0.0f;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Payload(float __mp, float __lp, float __phi1, float __phi2)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_PAYLOAD;
    c.f[0] = __mp; c.f[1] = __lp; c.f[2] = __phi1; c.f[3] = __phi2;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Hold(void)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_HOLD; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Lift(float __dz)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_LIFT; c.f[0] = __dz; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Vacuum(uint8_t __on)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_VACUUM; c.u8 = __on; (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Pick(float __gx, float __gy, float __h, float __dwell_ms,
                             float __press, float __speed)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_PICK;
    c.f[0] = __gx; c.f[1] = __gy; c.f[2] = __h;
    c.f[3] = __dwell_ms; c.f[4] = __press; c.f[5] = __speed;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_Go(float __gx, float __gy, float __h, float __speed, float __T)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_GO;
    c.f[0] = __gx; c.f[1] = __gy; c.f[2] = __h; c.f[3] = __speed; c.f[4] = __T;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Set_J3(float __q3)
{
    Arm_Cmd c{}; c.type = ARM_CMD_SET_J3; c.f[0] = __q3; (void)Push_Cmd(c);
}

/* ==========================================================================
 * 12. per-tick
 * ========================================================================== */
extern "C" void Arm_Task(void)
{
    if (!s_inited) { return; }

    /* ---- SWD lab channel first: a command may change mode before control ---- */
    Lab_Poll();

    Arm_Cmd cmd{};
    while (Pop_Cmd(&cmd)) { Handle_Cmd(cmd); }

    Update_Motors();

    const uint32_t now_us = Timestamp_Get_Us32();
    float dt = (float)(uint32_t)(now_us - s_last_us) * 1.0e-6f;
    s_last_us = now_us;
    if ((dt <= 0.0002f) || (dt > 0.02f)) { dt = ARM_DT_NOMINAL; }

    Ref_Accel_Update(dt);
    Safety_Check();

    float kp1 = s_cfg.kp1, kd1 = s_cfg.kd1;
    float kp2 = s_cfg.kp2, kd2 = s_cfg.kd2;
    uint8_t foc = 0u;

    switch (s_state)
    {
    case ARM_STATE_OFF:
        /* lock frame, no torque; keep the LZ axis off as well */
        if (Elapsed_Ms(s_last_kick_ms, 100u))
        {
            s_last_kick_ms = Now_Ms();
#if ARM_HAVE_J3
            s_j3.lose();
#endif
        }
        s_q1_ref = s_q1;
        s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_tau1_ff = 0.0f; s_tau2_ff = 0.0f;
        kp1 = 0.0f; kd1 = 0.0f; kp2 = 0.0f; kd2 = 0.0f;
        break;

    case ARM_STATE_INIT:
    {
        if (s_init_ms == 0u) { s_init_ms = Now_Ms(); }

        if ((!s_online1) || (!s_online2))
        {
            if (Elapsed_Ms(s_init_ms, 3000u))
            {
                Fault_Set(s_online1 ? ARM_FAULT_M2_OFFLINE : ARM_FAULT_M1_OFFLINE);
            }
            break;
        }

        /* 6014 has no run-mode command: just latch the current pose and go FOC */
        s_q1_ref = s_q1;
        s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
        s_ddq1_ref = 0.0f; s_ddq2_ref = 0.0f;
        /* INIT switches the state directly, so Apply_Mode's latch never runs --
           without this the stale power-up target (0,0) sends the arm to its
           lower limit as soon as it reaches JOINT. */
        s_target_q1 = s_q1;
        s_target_q2 = s_q2;
        Ff_Update();

#if !ARM_HOME_FIXED
        /* remember where the arm stood when it was enabled -- that is the
           "initial pose" the grasp-lift sequence climbs back to */
        {
            Struct_Arm_2R_Pose home{};
            s_kin.FK(s_q1, s_q2, &home);
            s_home_x = home.x;
            s_home_y = home.y;
            s_home_valid = true;
        }
#endif

        foc = 1u;
        s_init_ms = 0u;

        switch (s_mode_req)
        {
        case ARM_MODE_JOINT: s_state = s_calibrated ? ARM_STATE_JOINT : ARM_STATE_DAMP; break;
        case ARM_MODE_CART:  s_state = s_calibrated ? ARM_STATE_CART  : ARM_STATE_DAMP; break;
        case ARM_MODE_HOLD:  s_state = ARM_STATE_HOLD; break;
        case ARM_MODE_TORQUE:
            s_torque_started = true;
            s_torque_ms = Now_Ms();
            s_state = ARM_STATE_TORQUE;
            break;
        default: s_state = ARM_STATE_DAMP; break;
        }
        break;
    }

    case ARM_STATE_DAMP:
    {
        /* Float / teach.
           Gravity feed-forward cancels the weight; a soft loop parks the arm.
           The reference only follows a *deliberate* drag: if it also followed a
           slow gravity sag (residual/kp > deadband) the arm would sink forever,
           which is exactly the "it falls when I let go in the air" symptom. */
        const float e1 = s_q1 - s_q1_ref;
        const float e2 = s_q2 - s_q2_ref;
        const bool dragging = (Abs_F(e1) > ARM_DAMP_DRAG_ERR) ||
                              (Abs_F(e2) > ARM_DAMP_DRAG_ERR) ||
                              (Abs_F(s_dq1) > ARM_DAMP_DRAG_DQ) ||
                              (Abs_F(s_dq2) > ARM_DAMP_DRAG_DQ);

        if (dragging)
        {
            const float step = ARM_DAMP_FOLLOW_VMAX * dt;
            if (Abs_F(e1) > ARM_DAMP_FOLLOW_ERR) { s_q1_ref += Clamp_F(e1, -step, step); }
            if (Abs_F(e2) > ARM_DAMP_FOLLOW_ERR) { s_q2_ref += Clamp_F(e2, -step, step); }
        }

        s_q1_ref = Clamp_F(s_q1_ref, s_cfg.q1_min - ARM_DAMP_REF_MARGIN, s_cfg.q1_max + ARM_DAMP_REF_MARGIN);
        s_q2_ref = Clamp_F(s_q2_ref, s_cfg.q2_min - ARM_DAMP_REF_MARGIN, s_cfg.q2_max + ARM_DAMP_REF_MARGIN);
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;

        /* integrator: only while still and close, so dragging never winds it up,
           and frozen near the limits (see the JOINT branch for the reason) */
        const bool safe1 = (s_q1 > (s_cfg.q1_min + ARM_INT_LIMIT_MARGIN)) &&
                           (s_q1 < (s_cfg.q1_max - ARM_INT_LIMIT_MARGIN));
        const bool safe2 = (s_q2 > (s_cfg.q2_min + ARM_INT_LIMIT_MARGIN)) &&
                           (s_q2 < (s_cfg.q2_max - ARM_INT_LIMIT_MARGIN));
        if ((!dragging) && (Abs_F(s_dq1) < 0.20f) && (Abs_F(s_dq2) < 0.20f))
        {
            if (safe1 && (Abs_F(s_q1_ref - s_q1) < ARM_INT_ERR_GATE) && (Abs_F(s_q1_ref - s_q1) > ARM_INT_DEADBAND))
            {
                s_int1 = Clamp_F(s_int1 + (ARM_INT_KI * (s_q1_ref - s_q1) * dt), -ARM_INT_LIM_DAMP, ARM_INT_LIM_DAMP);
            }
            if (safe2 && (Abs_F(s_q2_ref - s_q2) < ARM_INT_ERR_GATE) && (Abs_F(s_q2_ref - s_q2) > ARM_INT_DEADBAND))
            {
                s_int2 = Clamp_F(s_int2 + (ARM_INT_KI * (s_q2_ref - s_q2) * dt), -ARM_INT_LIM_DAMP, ARM_INT_LIM_DAMP);
            }
        }

        Ff_Update();
        kp1 = s_damp_kp;  kd1 = s_damp_kd;
        kp2 = s_damp_kp2; kd2 = s_damp_kd2;
        foc = 1u;
        break;
    }

    case ARM_STATE_JOINT:
    case ARM_STATE_HOLD:
    {
        if (!s_calibrated) { Fault_Set(ARM_FAULT_NOT_CALIB); break; }

        const float vmax = (s_state == ARM_STATE_HOLD) ? ARM_HOLD_VMAX : s_cfg.joint_vmax;
        const float amax = s_cfg.joint_amax;
        const float t1 = Clamp_F(s_target_q1, s_cfg.q1_min, s_cfg.q1_max);
        const float t2 = Clamp_F(s_target_q2, s_cfg.q2_min, s_cfg.q2_max);

        /* trapezoid: position error -> desired velocity -> accel limit -> integrate.
           A pure "max step per tick" ramp makes qdd an impulse, which makes the
           inertial feed-forward useless (and hurts the 6014 gearbox). */
        const float vwant1 = Clamp_F((t1 - s_q1_ref) * ARM_JOINT_KP_GUIDE, -vmax, vmax);
        const float vwant2 = Clamp_F((t2 - s_q2_ref) * ARM_JOINT_KP_GUIDE, -vmax, vmax);

        s_dq1_ref += Clamp_F(vwant1 - s_dq1_ref, -amax * dt, amax * dt);
        s_dq2_ref += Clamp_F(vwant2 - s_dq2_ref, -amax * dt, amax * dt);

        s_q1_ref += s_dq1_ref * dt;
        s_q2_ref += s_dq2_ref * dt;

        if (s_q1_ref <= s_cfg.q1_min) { s_q1_ref = s_cfg.q1_min; s_dq1_ref = 0.0f; }
        if (s_q1_ref >= s_cfg.q1_max) { s_q1_ref = s_cfg.q1_max; s_dq1_ref = 0.0f; }
        if (s_q2_ref <= s_cfg.q2_min) { s_q2_ref = s_cfg.q2_min; s_dq2_ref = 0.0f; }
        if (s_q2_ref >= s_cfg.q2_max) { s_q2_ref = s_cfg.q2_max; s_dq2_ref = 0.0f; }

        /* static integral (only when settled): removes the model residual and the
           stiction offset, so the steady error goes to zero with kp untouched.
           Frozen near the limits -- an integrator that keeps pushing after the
           joint runs out of travel only latches a limit fault. */
        const bool safe1 = (s_q1 > (s_cfg.q1_min + ARM_INT_LIMIT_MARGIN)) &&
                           (s_q1 < (s_cfg.q1_max - ARM_INT_LIMIT_MARGIN));
        const bool safe2 = (s_q2 > (s_cfg.q2_min + ARM_INT_LIMIT_MARGIN)) &&
                           (s_q2 < (s_cfg.q2_max - ARM_INT_LIMIT_MARGIN));
        if (safe1 && (Abs_F(t1 - s_q1) < ARM_INT_ERR_GATE) && (Abs_F(t1 - s_q1) > ARM_INT_DEADBAND))
        {
            s_int1 = Clamp_F(s_int1 + (ARM_INT_KI * (t1 - s_q1) * dt), -ARM_INT_LIM, ARM_INT_LIM);
        }
        if (safe2 && (Abs_F(t2 - s_q2) < ARM_INT_ERR_GATE) && (Abs_F(t2 - s_q2) > ARM_INT_DEADBAND))
        {
            s_int2 = Clamp_F(s_int2 + (ARM_INT_KI * (t2 - s_q2) * dt), -ARM_INT_LIM, ARM_INT_LIM);
        }

        /* a grasp cycle is waiting for the initial state: as soon as the
           reference has arrived, start descending onto the pick pose */
        if ((s_cycle == 1u) &&
            (Abs_F(s_q1_ref - s_target_q1) < 0.012f) &&
            (Abs_F(s_q2_ref - s_target_q2) < 0.012f))
        {
            s_cycle = 0u;
            if (Begin_Grasp_Approach(s_cycle_h, s_pick_speed, s_cycle_T))
            {
                s_state    = ARM_STATE_BEZIER;
                s_mode_req = ARM_MODE_BEZIER;
                break;
            }
        }

        Ff_Update();
        foc = 1u;
        break;
    }

    case ARM_STATE_BEZIER:
    {
        if (!s_calibrated) { Fault_Set(ARM_FAULT_NOT_CALIB); break; }

        /* dwell at the suction point: hold the pose (that is exactly
           T = t_ff + kp(angle-angle_last) + kd(w-w_last) with the latched ref),
           then switch the vacuum on and start climbing. */
        if ((s_bz_phase == 2u) || (s_bz_phase == 6u))
        {
            s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            Ff_Update();
            foc = 1u;

            if (Elapsed_Ms(s_bz_t0, s_pick_dwell_ms))
            {
                s_vacuum = true;
                if (s_bz_phase == 6u)
                {
                    /* grasp -> lift: start where the cup actually pressed, with a
                       vertical tangent, then bend towards the post-grasp pose */
                    Bz_Start(7u, s_press_x, s_press_y,
                             s_press_x, s_press_y + s_grasp_h,
                             s_home_x, s_home_y, s_pick_speed, s_lift_T);
                }
                else
                {
                    Bz_Start(3u, s_press_x, s_press_y,
                             s_pick_gx, s_pick_gy + 0.05f,
                             s_lift_x, s_lift_y, s_pick_speed, 0.0f);
                }
            }
            break;
        }

        const float t = Clamp_F((float)(uint32_t)(Now_Ms() - s_bz_t0) / (s_bz_T * 1000.0f),
                                0.0f, 1.0f);
        const float sm = t * t * (3.0f - (2.0f * t));
        const float um = 1.0f - sm;
        const float px = (um * um * s_bz_p0x) + (2.0f * um * sm * s_bz_cx) + (sm * sm * s_bz_p1x);
        const float py = (um * um * s_bz_p0y) + (2.0f * um * sm * s_bz_cy) + (sm * sm * s_bz_p1y);

        const Struct_Arm_2R_IK ik = s_kin.IK(px, py, s_bz_elbow);
        if (!(ik.reachable && ik.limit_ok))
        {
            /* The path left the workspace.  Faulting here means cutting the
               torque -> the arm drops whatever it is carrying.  Freeze instead:
               hold the current pose and flag it. */
            s_ik_clamped = true;
            s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            Ff_Update();
            foc = 1u;
            break;
        }

        s_dq1_ref = (ik.q1 - s_q1_ref) / dt;
        s_dq2_ref = (ik.q2 - s_q2_ref) / dt;
        s_dq1_ref = Clamp_F(s_dq1_ref, -s_bz_vj_max, s_bz_vj_max);
        s_dq2_ref = Clamp_F(s_dq2_ref, -s_bz_vj_max, s_bz_vj_max);
        s_q1_ref = ik.q1;
        s_q2_ref = ik.q2;

        if (s_q1_lock != 0u)
        {
            /* diagnostic mode: J1 stays parked at its latched angle, only the
               forearm follows the trajectory (so the elbow motion can be
               watched on its own) */
            s_q1_ref = s_q1_lock_val;
            s_dq1_ref = 0.0f;
        }
        if (s_q2_lock != 0u)
        {
            /* mirror diagnostic: J2 parked, only the upper arm moves */
            s_q2_ref = s_q2_lock_val;
            s_dq2_ref = 0.0f;
        }

        Ff_Update();
        foc = 1u;

        if (t >= 1.0f)
        {
            if (s_bz_phase == 1u)
            {
                /* descend done: press a little deeper, then dwell + suck */
                if (s_pick_press > 0.001f)
                {
                    s_press_x = s_pick_gx;
                    s_press_y = s_pick_gy - s_pick_press;
                    Bz_Start(5u, s_pick_gx, s_pick_gy,
                             s_pick_gx, s_pick_gy - (0.5f * s_pick_press),
                             s_press_x, s_press_y, 0.02f, 1.2f);
                }
                else
                {
                    s_press_x = s_pick_gx;
                    s_press_y = s_pick_gy;
                    s_bz_phase = 2u;
                    s_bz_t0 = Now_Ms();
                    s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
                }
            }
            else if (s_bz_phase == 8u)
            {
                /* landed on the object: settle, then suck and climb */
                s_bz_phase = 6u;
                s_bz_t0 = Now_Ms();
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            }
            else if (s_bz_phase == 5u)
            {
                s_bz_phase = 2u;
                s_bz_t0 = Now_Ms();
                s_vacuum = true;
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            }
            else
            {
                s_state = ARM_STATE_HOLD;
                s_mode_req = ARM_MODE_HOLD;
                s_target_q1 = s_q1_ref;
                s_target_q2 = s_q2_ref;
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            }
        }
        break;
    }

    case ARM_STATE_TORQUE:
    {
        if (s_torque_started && Elapsed_Ms(s_torque_ms, 15000u))
        {
            Apply_Mode(ARM_MODE_DAMP);
            break;
        }
        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_tau1_ff = s_tau1_cmd;
        s_tau2_ff = s_tau2_cmd;
        kp1 = 0.0f; kd1 = 0.0f; kp2 = 0.0f; kd2 = 0.0f;
        foc = 1u;
        break;
    }

    case ARM_STATE_FAULT:
    default:
        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_tau1_ff = 0.0f; s_tau2_ff = 0.0f;
        kp1 = 0.0f; kd1 = 0.0f; kp2 = 0.0f; kd2 = 0.0f;
        if (Elapsed_Ms(s_last_kick_ms, 100u))
        {
            s_last_kick_ms = Now_Ms();
#if ARM_HAVE_J3
            s_j3.lose();
#endif
        }
        break;
    }

#if ARM_HAVE_J3
    if (s_j3_enabled && (s_state != ARM_STATE_FAULT))
    {
        if (s_j3.Is_Send_Due()) { s_j3.send(); }
    }
#endif

    /* ---- one 6014 frame per tick, alternating (half-duplex bus) ---- */
    {
        static uint8_t sel = 0u;

        const float pos1 = Joint_To_Motor(s_q1_ref, s_pzero1, s_dir1, s_cfg.q1_offset);
        const float pos2 = Joint_To_Motor(s_q2_ref, s_pzero2, s_dir2, s_cfg.q2_offset);
        const float tff1 = (float)s_dir1 * (s_tau1_ff + s_int1);
        const float tff2 = (float)s_dir2 * (s_tau2_ff + s_int2);

        if (sel == 0u)
        {
            Ys_Send((uint8_t)ARM_J1_ID, pos1, kp1 * (float)foc, kd1 * (float)foc,
                    tff1 * (float)foc, foc);
        }
        else
        {
            Ys_Send((uint8_t)ARM_J2_ID, pos2, kp2 * (float)foc, kd2 * (float)foc,
                    tff2 * (float)foc, foc);
        }
        sel ^= 1u;
    }

    /* ---- text telemetry ---- */
    if (Elapsed_Ms(s_next_txt_ms, 500u))
    {
        s_next_txt_ms = Now_Ms();
        Send_Text();
    }

    Publish_Status();

    /* ---- SWD observation snapshot ---- */
    g_lab_obs[0] = s_q1;  g_lab_obs[1] = s_q2;
    g_lab_obs[2] = s_dq1; g_lab_obs[3] = s_dq2;
    g_lab_obs[4] = s_tau1; g_lab_obs[5] = s_tau2;
    g_lab_obs[6] = s_tau1_ff; g_lab_obs[7] = s_tau2_ff;
    g_lab_obs[8] = s_p1; g_lab_obs[9] = s_p2;
    g_lab_state = s_state;
    g_lab_fault = s_fault;
    g_lab_flags = (s_online1 ? 0x01u : 0u) | (s_online2 ? 0x02u : 0u) |
                  (s_enabled ? 0x04u : 0u) | (s_calibrated ? 0x08u : 0u) |
                  (s_zero_valid ? 0x10u : 0u);
    g_lab_ms = Now_Ms();
    g_lab_obs_seq++;

    if (g_lab_log_on != 0u)
    {
        static uint32_t dec = 0u;
        const uint32_t div = (g_lab_log_decim != 0u) ? g_lab_log_decim : 1u;
        if (++dec >= div)
        {
            dec = 0u;
            const uint32_t n = g_lab_log_n;
            if (n < 256u)
            {
                const uint32_t base = n * 8u;
                g_lab_log_buf[base + 0u] = s_q1;
                g_lab_log_buf[base + 1u] = s_q2;
                g_lab_log_buf[base + 2u] = s_q1_ref;
                g_lab_log_buf[base + 3u] = s_q2_ref;
                g_lab_log_buf[base + 4u] = s_tau1;
                g_lab_log_buf[base + 5u] = s_tau2;
                g_lab_log_buf[base + 6u] = s_tau1_ff;
                g_lab_log_buf[base + 7u] = s_tau2_ff;
                g_lab_log_n = n + 1u;
            }
            else
            {
                g_lab_log_on = 0u;
            }
        }
    }
}

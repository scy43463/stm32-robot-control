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
#include "dev_remote.h"
#include "suck/suck_io.h"
#include "gantry/gantry_task.h"   /* 只为 Gantry_Coord_Feedback_t 类型; 数据走 msg_center 主题 */   /* PE2/PE3 吸盘继电器(原 USART10 引脚) */   /* 遥控器双拨杆组合: 一键抓/放 */
#include "robot_def.h"


#include "bsp_fdcan.h"
#include "bsp_timestamp.h"
#include "bsp_uart.h"
#include "crc32.h"
#include "crc_ccitt.h"
#include "error_task.h"
#include "motor_LZ.h"
#include "msg_center.h"
#include "relay/relay_task.h"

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
volatile uint32_t g_lab_scan_mask = 0u; /* bit i = 6014 ID i 回帧(bit16=USART2, bit17=USART3) */
volatile uint32_t g_lab_raw_rx    = 0u; /* Ys_Callback 累计触发次数 */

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
/* 吸盘/喷气输出同步(定义在本文件 6.55 节): 抓取->吸气, 放下到底->喷气 */
static void Sync_Suck_Output(void);
static uint8_t s_suck_manual = 0u;    /* 1 = 主机用 SET_SUCK 手动指定 PE2/PE3, 不让 s_vacuum 覆盖 */

/* ---- 【抓取方式 B：小箱子】专用状态 ----
 * 小箱子和大箱子只差"抓取位", 其余全相同.
 * 为了**不改大箱子任何一行**, 这里采用:
 *   进入小箱子流程时把 s_rec_pick_* 临时换成小箱子的值并保存原值,
 *   流程结束(相位 7 完成)名把原值还回去.
 * 大箱子流程不会触发这个标志, 行为完全不变. */
static float   s_small_save_q1 = 0.0f;
static float   s_small_save_q2 = 0.0f;
static uint8_t s_small_restore  = 0u;
/* 当前动作的底座目标(用于相位 20 的"到位判定");
   默认 = 大箱子的伸出距离, 小箱子流程临时改成它自己的, 结束后还原. */
static float   s_base_pick_target = ARM_BASE_X_PICK_M;

/* ---- 小箱子轨迹规划器(贝塞尔 + 弧长 S 曲线) ---- */
static float    s_vp_p0x = 0.0f, s_vp_p0y = 0.0f;   /* 起点 = 终点(抓取后位) */
static float    s_vp_cx  = 0.0f, s_vp_cy  = 0.0f;   /* 控制点(= 2*pick - P0) */
static float    s_vp_len = 0.0f;                    /* 路径总长 [m] */
static float    s_vp_T   = 2.0f;                    /* 总时长 [s] */
static uint32_t s_vp_t0_ms = 0u;
/* 小箱子预抬升(相位 33) */
/* 小箱子连续轨迹(相位 34): 4 个关节路点 + 累计归一化弧长 */
static float    s_cj_w[4][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}};
static float    s_cj_cum[4]  = {0.0f, 0.33f, 0.66f, 1.0f};
static uint8_t  s_cj_n       = 2u;
static uint8_t  s_cj_quad    = 0u;   /* 1 = 用二次贝塞尔(抬起段), 消掉拐角 */   /* 本段有几个路点(2=下探段, 3=抬升回位段) */
static float    s_cj_T       = 8.5f;
static uint32_t s_cj_t0_ms   = 0u;
static uint8_t  s_cj_relay_done = 0u;
static uint8_t  s_cj_holding     = 0u;   /* 1 = 正在抓取点停顿 */
static uint32_t s_cj_hold_until  = 0u;

/* 小箱子关节空间运动(旧) */
static float    s_js_a1 = 0.0f, s_js_a2 = 0.0f;   /* 起点关节 */
static float    s_js_b1 = 0.0f, s_js_b2 = 0.0f;   /* 终点关节 */
static float    s_js_T  = 2.0f;
static uint32_t s_js_t0_ms = 0u;

/* ★ 【抬起时 J2 单向限位】: q2 只能减小(末端上升), 不能增大.
   依据: 固定 q1 时 q2 -0.031 -> -0.30 使末端 y 从 104 升到 141 mm; q2 增大则下降. */
static uint8_t  s_j2_up_only  = 0u;   /* 1 = 已吸住物体, J2 只允许往上 */
static float    s_q2_up_floor = 0.0f; /* q2 不得大于这个值 */
static float    s_pre_x0 = 0.0f, s_pre_y0 = 0.0f;
static uint32_t s_pre_t0_ms = 0u;
static float    s_vp_tab[ARM_SMALL_VPLAN_N];        /* 累计弧长表 */

constexpr float ARM_DT_NOMINAL       = (float)ARM_TASK_PERIOD_MS * 1.0e-3f;
constexpr uint32_t ARM_ONLINE_US     = 200000u;   /* 200 ms feedback watchdog */
constexpr uint8_t  ARM_CMD_QUEUE_SIZE = 8u;
constexpr float ARM_LIMIT_MARGIN     = 0.15f;     /* fault only beyond this */
constexpr float ARM_STALL_TAU        = 8.5f;      /* 高敏防卡死: 原 11.0 -> 8.5 N·m */
constexpr uint32_t ARM_STALL_MS      = 120u;      /* 原 300 -> 120 ms 快速卸力 */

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
    ARM_CMD_CYCLE_PLACE,      /* 37: 放下: 底座先到抓取位 -> 下放(保持吸取) -> 到底切喷气 -> 抬起 -> 底座回位 */
    ARM_CMD_SET_SUCK,         /* 38: 直接设 PE2(吸气)/PE3(喷气), **不动 PE13**; u8: 0=停 1=吸 2=喷 */
    /* ---- 抓取方式注册 ----
     * 33 = CYCLE_GRASP      : **大箱子**(BIG) —— 当前唯一实现, 代码不再改动.
     * 39 = CYCLE_GRASP_SMALL: 小箱子(SMALL) —— 预留, 未实现(现在直接拒绝).
     * 两者完全隔离: 小箱子实现时新增一个 Arm_Cycle_Grasp_Small(), 不碰 BIG 的任何一行. */
    ARM_CMD_CYCLE_GRASP_SMALL,/* 39: 小箱子抓取 */
    ARM_CMD_CYCLE_PLACE_SMALL,/* 40: 小箱子放下 */
    ARM_CMD_CYCLE_PLACE_L2,   /* 41: 大箱子第 2 层放下 */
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
uint8_t s_boot_en_done = 0u;   /* 上电自动使能只做一次 */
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
uint32_t s_bz_t0_us = 0u;          /* 贝塞尔插值用 µs 起点: ms 计时在 2 ms 节拍下会让 dq_ref 抖 ±50% */
uint8_t  s_base_post_pending = 0u;
uint8_t  s_place_mode = 0u;
float    s_pick_h     = 0.10f;
uint32_t s_fb_seq     = 0u;      /* GANTRY_FB 主题的 seq */
float    s_fb_x_m     = 0.0f;    /* 上一次收到的底座 X 实际位置 [m] */
uint8_t  s_fb_valid   = 0u;
uint32_t s_fb_ms      = 0u;      /* 最近一次收到 FB 的时刻 */  /* 本次序列用的控制点抬高 */
/* 遥控器组合状态 */
uint8_t  s_rc_prev_l   = 0u;
uint8_t  s_rc_prev_r   = 0u;
uint32_t s_rc_since_ms = 0u;
uint8_t  s_rc_fired    = 0u;
uint8_t  s_rc_armed    = 0u;   /* 1 = 已武装(拨杆动过一下), 允许触发 */
uint8_t  s_rc_seen     = 0u;   /* 1 = 已经读到过第一帧拨杆 */   /* 1 = 当前这轮是"放下": 下放保持吸取, 到底切喷气, 抬起后停 */
uint32_t s_place_wait_ms = 0u;/* 等底座伸到抓取位的计时 */
uint32_t s_off1_ms = 0u;      /* 连续失联起点(0=在线) */
uint32_t s_off2_ms = 0u; /* 1 = 机械臂已到 POST, 等稳定后再发底座回缩 */
uint32_t s_base_post_ms = 0u;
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
float    s_bz_vj_max = 6.8f;             /* bezier joint speed clamp [rad/s] (raised for high-speed host control) */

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

/* 自动识别 485 端口(USART2 / USART3 均为 4 Mbps RS485):收到有效 6014 回帧即锁定该口 */
UART_HandleTypeDef *s_ys_uart = nullptr;

void Ys_Callback(UART_HandleTypeDef *__h, uint8_t *__buf, uint16_t __n)
{
    g_lab_raw_rx++;
    if ((__n >= YS_RECV_LEN) && (__buf[0] == 0xFCu) && (__buf[1] == 0xEEu) &&
        (crc32_mpeg2(&__buf[2], 20u) == Rd_U32(&__buf[22])))
    {
        const uint8_t rid = (uint8_t)(__buf[2] & 0x0Fu);
        g_lab_scan_mask |= (1u << rid);
        if (__h == &huart2)      { g_lab_scan_mask |= (1u << 16u); }
        else if (__h == &huart3) { g_lab_scan_mask |= (1u << 17u); }
    }
    const uint32_t f1_before = s_ys1.frames;
    const uint32_t f2_before = s_ys2.frames;
    Ys_Parse(__buf, __n);
    if ((s_ys_uart == nullptr) && ((s_ys1.frames != f1_before) || (s_ys2.frames != f2_before)))
    {
        s_ys_uart = __h;
    }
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

    if (s_ys_uart != nullptr)
    {
        (void)UART_Transmit_Data(s_ys_uart, b, YS_SEND_LEN);
    }
    else
    {
        /* 未锁定时只在 USART2 / USART3 上发纯净 IM6014 (20B CRC32) 询帧, 扫 ID 0..7 */
        static uint8_t s_scan_step = 0u;
        const uint8_t  step        = s_scan_step;
        s_scan_step                = (uint8_t)((s_scan_step + 1u) & 0x0Fu);

        const uint8_t scan_id      = (uint8_t)(step & 0x07u);
        UART_HandleTypeDef *h      = ((step >> 3u) & 1u) ? &huart3 : &huart2;
        b[2] = (uint8_t)(scan_id & 0x0Fu); /* IM6014: STATUS=0, TIMEOUT=0 */
        const uint32_t scrc = crc32_mpeg2(b, 16u);
        b[16] = (uint8_t)(scrc & 0xFF);
        b[17] = (uint8_t)((scrc >> 8) & 0xFF);
        b[18] = (uint8_t)((scrc >> 16) & 0xFF);
        b[19] = (uint8_t)((scrc >> 24) & 0xFF);
        (void)UART_Transmit_Data(h, b, YS_SEND_LEN);
    }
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
        const float spd = (__v > 0.005f) ? Clamp_F(__v, 0.02f, ARM_HOST_SPEED_MAX) : ARM_BZ_SPEED_DEFAULT;
        s_bz_T = Clamp_F(len / spd, ARM_BZ_TMIN, ARM_BZ_TMAX);
    }

    s_bz_phase = __phase;
    s_bz_t0 = Now_Ms();
    s_bz_t0_us = Timestamp_Get_Us32();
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

/* 通过 msg_center 仅联动底座 X 轴(flags=0x04),不跨层读写 gantry 全局变量 */
void Publish_Base_X(float __x_m)
{
    Gantry_Coord_Cmd_t cmd{};
    static_assert(sizeof(cmd) <= MSG_SLOT_SIZE, "Gantry_Coord_Cmd_t exceeds MSG_SLOT_SIZE");
    cmd.mode  = 1u;     /* HOLD */
    cmd.flags = 0x04u;  /* 仅更新底座 X 轴 */
    cmd.x_m   = __x_m;
    (void)Msg_Publish(MSG_TOPIC_GANTRY_CMD, &cmd, (uint16_t)sizeof(cmd));
}

/* 通过 msg_center 通知末端舵机翻转/归零, 不直接依赖任何具体舵机驱动(彻底解耦) */
void Publish_End_Servo(Enum_Msg_End_Servo_Action __action)
{
    Msg_End_Servo_Cmd_t cmd{};
    static_assert(sizeof(cmd) <= MSG_SLOT_SIZE, "Msg_End_Servo_Cmd_t exceeds MSG_SLOT_SIZE");
    cmd.action  = (uint8_t)__action;
    cmd.id      = 255u; /* 默认/广播 */
    cmd.time_ms = 0u;   /* 使用驱动默认极速 */
    (void)Msg_Publish(MSG_TOPIC_END_SERVO, &cmd, (uint16_t)sizeof(cmd));
}

/* Set up the approach Bezier from the CURRENT pose to the taught pick pose and
   hand control to the Bezier state machine (phase 8 -> 6 -> 7 -> HOLD).
   Shared by GRASP_LIFT and CYCLE_GRASP.  Returns false if the motion would be
   geometrically impossible (then nothing is started). */
bool Begin_Grasp_Approach(float __h, float __speed, float __T)
{
    s_base_post_pending = 0u;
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
    /* ★ 抓取路径的肘部分支必须跟"示教吸取点"同号, 不能按"离当前位姿最近"选:
       初始状态 q2 常常正好在 0 附近, 两个解一样近, IK_Best 会挑到 q2<0 的镜像分支,
       整条路径反向绕基座扫过去(实测扫到 y=-10 mm 然后卡死)。 */
    int8_t elbow = Elbow_For_Sign(s_rec_pick_valid ? s_rec_pick_q2 : s_q2);
    Struct_Arm_2R_IK ik_best = s_kin.IK(pick_x, pick_y, elbow);
    if (!(ik_best.reachable && ik_best.limit_ok))
    {
        /* 示教分支不可达(比如吸取点太靠边界)才退回"最近分支" */
        ik_best = s_kin.IK_Best(pick_x, pick_y, s_q1, s_q2);
    }

    s_pick_gx   = pick_x;
    s_pick_gy   = pick_y;
    s_bz_elbow  = ik_best.elbow;
    s_pt_pick_x = pick_x;
    s_pt_pick_y = pick_y;
    s_pt_lift_x = s_home_x;
    s_pt_lift_y = s_home_y;

    /* clamp the control-point height so both curves stay reachable */
    /* ★ 按起点到吸取点的距离算时长 (不给 T 时):
       保证不同起点都是同一个端速度 -> 同一个力矩水平. */
    float T_use = __T;
    if (T_use <= 0.0f)
    {
        const float d_app = sqrtf(((pick_x - pose.x) * (pick_x - pose.x)) +
                                  ((pick_y - pose.y) * (pick_y - pose.y)));
        const float v_nom = (__speed > 0.02f) ? Clamp_F(__speed, 0.05f, ARM_HOST_SPEED_MAX) : ARM_PATH_V_NOM;
        T_use = Clamp_F(d_app / v_nom, ARM_PATH_T_MIN, ARM_PATH_T_MAX);
        s_lift_T = T_use;                 /* 抬升段也用同一个时长 */
    }

    const float h_app  = Clamp_H_AbovePick(pick_x, pick_y, pose.x, pose.y, __h, ik_best.elbow, false);
    /* ★ 抬升段控制点取中位高度(>=__h, 仍经 Clamp_H_AbovePick 保证可达):
       原 __h=0.10m 时控制点距起点 0.10m 距终点 0.62m(6:1 不对称), 导致末段甩速 4.2 rad/s、
       J1 滞后 20° 并在 POST 位 -5.1 N·m 急刹回弹; 对称化后峰值速度减半、惯性冲击降为 1/4 */
    const float h_sym  = (s_home_y > pick_y) ? fmaxf(__h, 0.50f * (s_home_y - pick_y)) : __h;
    const float h_lift = Clamp_H_AbovePick(pick_x, pick_y, s_home_x, s_home_y, h_sym, ik_best.elbow, true);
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
            Bz_Start(8u, pose.x, pose.y, ccx, ccy, pick_x, down_y, __speed, T_use);
        }
    }
    else
    {
        s_app_h = 0.0f;
        if (s_place_mode == 0u) { s_vacuum = true; }   /* 已经贴住(距离<20mm)时: 抓取吸合, 放下不要再开 */
        Bz_Start(6u, pick_x, down_y, pick_x, down_y + h_lift, s_home_x, s_home_y,
                 __speed, __T);
    }
    /* 同步指令底座 X 轴前伸至抓取位 */
    Publish_Base_X(ARM_BASE_X_PICK_M);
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

    case ARM_CMD_SET_SUCK:
        /* 直接点 PE2/PE3 两路阀,  不碰 PE13(PE13 仍由 s_vacuum 控制) */
        s_suck_manual = 1u;
        Suck_Set_Mode(__cmd.u8);
        break;

    case ARM_CMD_SET_VACUUM:
        s_suck_manual = 0u;
        s_vacuum = (__cmd.u8 != 0u);
#if ARM_VACUUM_PIN_ENABLE
        Relay_Set(RELAY_OUT_PE13, s_vacuum);   /* PE13 吸盘(原有) */
        Sync_Suck_Output();               /* PE2/PE3 吸盘继电器(新, 同一状态) */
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
        s_pick_speed    = Clamp_F(__cmd.f[5], 0.0f, ARM_HOST_SPEED_MAX);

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
        const float v  = Clamp_F(__cmd.f[3], 0.0f, ARM_HOST_SPEED_MAX);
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

        /* ★ 不给 h 时用 0.10 m, 和"放下"保持一致.
           原来 Clamp_F(0, 0.01, 0.30) 会把遥控器触发 (f[0]=0) 钳成 0.01 m ——
           控制点只抬高 1 cm, 曲线几乎贴着水平面横扫进吸取点, 落点速度大,
           机械臂要出大力矩去跟/去停, 手感就是"抓取力矩很大". */
        const float h     = (__cmd.f[0] > 0.0f) ? Clamp_F(__cmd.f[0], 0.01f, 0.30f) : 0.10f;
        /* 0 means "use the tuned default": 0.3 s dwell, 0.4 s per Bezier leg */
        const float dwell = (__cmd.f[1] > 0.0f) ? __cmd.f[1] : (float)ARM_CYCLE_DWELL_MS;
        s_pick_dwell_ms   = (uint32_t)Clamp_F(dwell, 0.0f, 5000.0f);
        s_pick_speed      = Clamp_F(__cmd.f[2], 0.0f, ARM_HOST_SPEED_MAX);
        /* ★ 不给 T 时传 0 -> Begin_Grasp_Approach 里按行程自动定时(额定速度 ARM_PATH_V_NOM)
           (原来这里填 ARM_CYCLE_T_S=3.0, 导致自动定时永远不生效, 抬升段被拉得很长) */
        const float T     = (__cmd.f[3] > 0.0f) ? __cmd.f[3] : 0.0f;
        s_lift_T          = T;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_int1 = 0.0f; s_int2 = 0.0f;

        if (!Begin_Grasp_Approach(h, s_pick_speed, T)) { s_ik_clamped = true; break; }
        s_state    = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        break;
    }

    case ARM_CMD_CYCLE_PLACE:
    case ARM_CMD_CYCLE_PLACE_L2:
    {
        /* 放下(地面 / 第2层共用): ① 底座先伸到目标位并等它到位 ② 机械臂下放(保持吸取)
           ③ 到底先稳平 100ms 再断吸喷气 120ms ④ 机械臂抬起(继续喷气) ⑤ 抬到 POST 底座回位 -> HOLD */
        if (!s_calibrated || !s_enabled) { break; }

        const bool is_l2 = (__cmd.type == ARM_CMD_CYCLE_PLACE_L2);
        const float dwell = (__cmd.f[0] > 0.0f) ? __cmd.f[0] : (float)ARM_PLACE_DWELL_MS;
        s_pick_dwell_ms   = (uint32_t)Clamp_F(dwell, 0.0f, 5000.0f);
        s_pick_speed      = (__cmd.f[1] > 0.0f) ? Clamp_F(__cmd.f[1], 0.0f, ARM_HOST_SPEED_MAX) : 0.0f;
        /* ★ 同上: 0 = 按行程自动定时 */
        const float T     = (__cmd.f[2] > 0.0f) ? __cmd.f[2] : 0.0f;
        s_lift_T          = T;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_int1 = 0.0f; s_int2 = 0.0f;

        s_place_mode    = 1u;
        s_suck_manual   = 0u;
        /* 防小箱子中途异常未还原: 强制写定本次大箱子(地面或第2层)点位与参数 */
        s_small_restore    = 0u;
        s_rec_pick_q1      = is_l2 ? ARM_BIG_PLACE_L2_Q1       : ARM_PICK_Q1_DEFAULT;
        s_rec_pick_q2      = is_l2 ? ARM_BIG_PLACE_L2_Q2       : ARM_PICK_Q2_DEFAULT;
        s_pick_press       = ARM_PICK_PRESS_DEFAULT;
        s_base_pick_target = is_l2 ? ARM_BIG_PLACE_L2_BASE_X_M : ARM_BASE_X_PICK_M;
        s_pick_h        = 0.10f;
        s_place_wait_ms = Now_Ms();
        s_vacuum        = true;      /* 下放全程保持吸取 */
        s_base_post_pending = 0u;
        Publish_Base_X(s_base_pick_target);   /* 底座先伸出去 */

        s_state    = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        s_bz_phase = 20u;            /* 20 = 等底座到位 */
        s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
        break;
    }

    case ARM_CMD_CYCLE_GRASP_SMALL:
    {
        /* 【抓取方式 B：小箱子 (SMALL)】
         * 底座伸出距离、初始位、抬升后位姿全部与大箱子相同,
         * 只有抓取位不同(见 ARM_SMALL_PICK_Q1/Q2). */
        const float h     = (__cmd.f[0] > 0.0f) ? Clamp_F(__cmd.f[0], 0.01f, 0.30f) : ARM_SMALL_PICK_H;
        const float dwell = (__cmd.f[1] > 0.0f) ? __cmd.f[1] : (float)ARM_CYCLE_DWELL_MS;
        const float speed = Clamp_F(__cmd.f[2], 0.0f, ARM_HOST_SPEED_MAX);
        const float T     = (__cmd.f[3] > 0.0f) ? __cmd.f[3] : 0.0f;

        Arm_Cycle_Grasp_Small(h, dwell, speed, T);
        break;
    }

    case ARM_CMD_CYCLE_PLACE_SMALL:
    {
        /* 【抓取方式 B：小箱子】放下 */
        const float dwell = (__cmd.f[0] > 0.0f) ? __cmd.f[0] : (float)ARM_PLACE_DWELL_MS;
        const float speed = Clamp_F(__cmd.f[1], 0.0f, ARM_HOST_SPEED_MAX);
        const float T     = (__cmd.f[2] > 0.0f) ? __cmd.f[2] : 0.0f;
        Arm_Cycle_Place_Small(dwell, speed, T);
        break;
    }

    /* ==================================================================
     * 【抓取方式 A：大箱子 (BIG)】实现位置
     *   小箱子(SMALL)将来另写一个 case, 本块不动.
     *   对应命令: 33 (CYCLE_GRASP)
     * ================================================================== */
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

        /* ★ 不给 h 时用 0.10 m, 和「放下」一致.
           原来 Clamp_F(0, 0.01, 0.30) 会把遥控器触发 (f[0]=0) 钳成 0.01 m，
           控制点只抬高 1 cm → 曲线几乎贴着水平面横扫进吸取点，
           落点速度大、需要大力矩去跟去停。 */
        const float h     = (__cmd.f[0] > 0.0f) ? Clamp_F(__cmd.f[0], 0.01f, 0.30f) : 0.10f;
        /* 0 = use the tuned default: 0.3 s dwell, 0.4 s per Bezier leg */
        const float dwell = (__cmd.f[1] > 0.0f) ? __cmd.f[1] : (float)ARM_CYCLE_DWELL_MS;
        s_pick_dwell_ms   = (uint32_t)Clamp_F(dwell, 0.0f, 5000.0f);
        s_pick_speed      = Clamp_F(__cmd.f[2], 0.0f, ARM_HOST_SPEED_MAX);
        /* 0 = 按行程自动定时(与大箱子放下统一, 由 ARM_PATH_V_NOM/T_MIN/T_MAX 控制速度) */
        const float T     = (__cmd.f[3] > 0.0f) ? __cmd.f[3] : 0.0f;
        s_lift_T          = T;

        s_q1_ref = s_q1; s_q2_ref = s_q2;
        s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
        s_int1 = 0.0f; s_int2 = 0.0f;

        /* ★ 严格串行: 底座先伸到抓取位 -> 等它到位 -> 机械臂下探;
           抬升走完(相位 7)才让底座回缩。 */
        s_place_mode    = 0u;
        s_suck_manual   = 0u;
        /* 防小箱子中途异常未还原: 强制恢复大箱子点位与参数 */
        s_small_restore    = 0u;
        s_rec_pick_q1      = ARM_PICK_Q1_DEFAULT;
        s_rec_pick_q2      = ARM_PICK_Q2_DEFAULT;
        s_pick_press       = ARM_PICK_PRESS_DEFAULT;
        s_base_pick_target = ARM_BASE_X_PICK_M;
        s_vacuum        = true;      /* ★ 抓取: 从一开头就吸着, 全程不断(原来 false, 到 65% 才吸) */
        s_pick_h        = h;
        s_place_wait_ms = Now_Ms();
        s_base_post_pending = 0u;
        Publish_Base_X(ARM_BASE_X_PICK_M);

        s_state    = ARM_STATE_BEZIER;
        s_mode_req = ARM_MODE_BEZIER;
        s_bz_phase = 20u;                 /* 20 = 等底座到位 */
        s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
        break;
    }

    case ARM_CMD_GO_INIT:
        if (!s_enabled) { break; }
        s_base_post_pending = 0u;
        /* joint space: the taught initial pose is at the stretch limit, so a
           Cartesian path into it would be rejected by the reach check */
        s_target_q1 = ARM_INIT_Q1_DEFAULT;
        s_target_q2 = ARM_INIT_Q2_DEFAULT;
        s_int1 = 0.0f; s_int2 = 0.0f;
        Publish_Base_X(ARM_BASE_X_INIT_M);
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
 * 6.55 吸盘/喷气输出同步(PE2=吸气阀, PE3=喷气阀, 互斥)
 *
 *   抓取(s_vacuum=1)                  -> 吸气
 *   放下且已经到底/抬起(s_place_mode)  -> 喷气
 *   其它(待机/未动作)                  -> 两路都停
 * ========================================================================== */
static void Sync_Suck_Output(void)
{
#if ARM_SUCK_SYNC_ENABLE
    if (s_suck_manual != 0u) { return; }   /* 主机手动控制中 */

    /* 实车确认: 吸取 = PE13(Relay_Set, 由 s_vacuum 控制); 喷气 = PE2(本模块).
       放下时: 到底那一刻 s_vacuum 变 0 -> PE13 停止吸取, 同时这里马上开喷气;
       直到机械臂抬起完成(s_place_mode 清 0)才停喷气. */
    if ((s_vacuum == 0u) && (s_place_mode != 0u))
    {
        Suck_Set_Mode(SUCK_MODE_BLOW);   /* PE2 = 1 */
    }
    else
    {
        Suck_Set_Mode(SUCK_MODE_OFF);    /* PE2 = 0 */
    }
#endif
}

/* ==========================================================================
 * 6.6 遥控器双拨杆组合(一键抓取 / 一键放下)
 * ========================================================================== */
static void Arm_Process_Rc_Combo(uint32_t __now)
{
#if ARM_RC_COMBO_ENABLE
    const Remote_Data_t *rc = Remote_Get();
    uint8_t l = 0u;
    uint8_t r = 0u;

    /* 掉线时直接返回: 否则掉线那一帧拨杆读成 0, 会被当成"组合变化"→ 计时重置 →
       重新按满 800 ms → 同一个组合每隔一两秒又触发一次(实测会自己一直抓/放). */
    if ((rc == nullptr) || (!Remote_Is_Online()))
    {
        return;
    }
    r = rc->Switch[0];   /* 右拨杆 S1 */
    l = rc->Switch[1];   /* 左拨杆 S2 */

#if ARM_RC_ARM_NEED_CLEAR
    /* 第一帧只记录, 不参与判断(避免上电瞬间把当前位置当成"变化") */
    if (s_rc_seen == 0u)
    {
        s_rc_seen   = 1u;
        s_rc_prev_l = l;
        s_rc_prev_r = r;
        return;
    }

    /* 没使能/没标定 -> 解除武装 */
    if ((s_enabled == 0u) || (s_calibrated == 0u))
    {
        s_rc_armed  = 0u;
        s_rc_prev_l = l;
        s_rc_prev_r = r;
        return;
    }

    /* 武装: 上电/使能之后, 拨杆只要"动过一下"就放行.
       (原来要求必须先出现一个"非组合位", 如果拨杆一直停在组合位上就永远武装不了
        -> 无论怎么按都没反应.) */
    if (s_rc_armed == 0u)
    {
        if ((l != s_rc_prev_l) || (r != s_rc_prev_r))
        {
            s_rc_armed    = 1u;
            s_rc_prev_l   = l;
            s_rc_prev_r   = r;
            s_rc_since_ms = __now;
            s_rc_fired    = 1u;      /* 武装的这一拍不触发, 要再进一次组合位 */
        }
        return;
    }
#endif

    if ((l != s_rc_prev_l) || (r != s_rc_prev_r))
    {
        s_rc_prev_l   = l;
        s_rc_prev_r   = r;
        s_rc_since_ms = __now;
        s_rc_fired    = 0u;
    }

    if ((s_rc_fired == 0u) && (s_enabled != 0u) && (s_calibrated != 0u) &&
        (s_state != ARM_STATE_BEZIER) &&
        ((uint32_t)(__now - s_rc_since_ms) >= ARM_RC_HOLD_MS))
    {
        if ((l == ARM_RC_GRASP_L) && (r == ARM_RC_GRASP_R))
        {
            s_rc_fired = 1u;
            Arm_Cycle_Grasp(0.0f, 0.0f, 0.0f, 0.0f);      /* 大箱子抓取 */
        }
        else if ((l == ARM_RC_PLACE_L) && (r == ARM_RC_PLACE_R))
        {
            s_rc_fired = 1u;
            Arm_Cycle_Place(0.0f, 0.0f, 0.0f);             /* 大箱子放下 */
        }
        else if ((l == ARM_RC_SGRASP_L) && (r == ARM_RC_SGRASP_R))
        {
            s_rc_fired = 1u;
            Arm_Cycle_Grasp_Small(0.0f, 0.0f, 0.0f, 0.0f); /* 小箱子抓取 */
        }
        else if ((l == ARM_RC_SPLACE_L) && (r == ARM_RC_SPLACE_R))
        {
            s_rc_fired = 1u;
            Arm_Cycle_Place_Small(0.0f, 0.0f, 0.0f);       /* 小箱子放下 */
        }
    }
#else
    (void)__now;
#endif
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

    /* 掉线去抖: 连续失联超过 ARM_OFFLINE_DEBOUNCE_MS 才判死.
       不做去抖时, 一拍 s_online 变假就把手臂力矩清零 -> 自由下落. */
    if (!s_online1) { if (s_off1_ms == 0u) { s_off1_ms = Now_Ms(); } }
    else            { s_off1_ms = 0u; }
    if (!s_online2) { if (s_off2_ms == 0u) { s_off2_ms = Now_Ms(); } }
    else            { s_off2_ms = 0u; }

    if ((s_off1_ms != 0u) && Elapsed_Ms(s_off1_ms, ARM_OFFLINE_DEBOUNCE_MS))
    {
        Fault_Set(ARM_FAULT_M1_OFFLINE); return;
    }
    if ((s_off2_ms != 0u) && Elapsed_Ms(s_off2_ms, ARM_OFFLINE_DEBOUNCE_MS))
    {
        Fault_Set(ARM_FAULT_M2_OFFLINE); return;
    }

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
    p = Put_Str(p, " rx=");
    p = Put_U32(p, g_lab_raw_rx);
    p = Put_Str(p, " m=");
    p = Put_U32(p, g_lab_scan_mask);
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

    /* 26-byte frames from the shared 485 bus (自动兼容 USART2 / USART3 两路 485 口) */
    s_ys_uart = nullptr;
    USART_RX485_init_Ex(&huart2, YS_RECV_LEN, Ys_Callback);
    USART_RX485_init_Ex(&huart3, YS_RECV_LEN, Ys_Callback);

#if ARM_HAVE_J3 && (ROBOT_ARM_ONLY || ROBOT_UPPER_BODY_ONLY)
    /* 仅上装单测模式接管 CAN2;整机共存模式下 CAN2 归上楼梯四腿(stair_motor)使用 */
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

extern "C" void Arm_Cycle_Place(float __dwell_ms, float __speed, float __T)
{
    Arm_Cmd c{}; c.type = ARM_CMD_CYCLE_PLACE;
    c.f[0] = __dwell_ms; c.f[1] = __speed; c.f[2] = __T;
    (void)Push_Cmd(c);
}

extern "C" void Arm_Cycle_Place_L2(float __dwell_ms, float __speed, float __T)
{
    Arm_Cmd c{}; c.type = ARM_CMD_CYCLE_PLACE_L2;
    c.f[0] = __dwell_ms; c.f[1] = __speed; c.f[2] = __T;
    (void)Push_Cmd(c);
}

/* ============================================================================
 * 【抓取方式 B：小箱子 (SMALL)】实现
 *
 * 与大箱子(BIG)的差异：**只有抓取位不同**
 *   初始位  : ARM_INIT_Q1/Q2_DEFAULT   (同 BIG)
 *   抓取后位: ARM_HOME_Q1/Q2_DEFAULT   (同 BIG)
 *   底座      : ARM_BASE_X_PICK_M / POST_M (同 BIG)
 *   抓取位  : ARM_SMALL_PICK_Q1/Q2      (不同)
 *
 * 实现手法：
 *   1) 保存当前的 s_rec_pick_q1/q2(它们存的是大箱子的抓取位);
 *   2) 临时改成小箱子的抓取位, 设 s_small_restore=1;
 *   3) 直接复用现有的下探/抬升状态机(相位 20 -> 8 -> 7),
 *      它会读 s_rec_pick_*, 所以自动走小箱子的点;
 *   4) 相位 7 完成时把原值还回去(见相位7完成处的 s_small_restore 分支).
 *
 * 这样抓大箱子的 case **一行都没动**。
 * ========================================================================== */
/* ============================================================================
 * 小箱子轨迹规划器
 *
 *   几何 : P(t) = (1-t)^2*P0 + 2t(1-t)*C + t^2*P0      (P0 = 抓取后位)
 *          C    = 2*PICK - P0   ⇒ P(0.5) = PICK 恰好穿过吸取点
 *          t=0 下去, t=0.5 到吸取点, t=1 回到抓取后位
 *
 *   时间 : 对弧长 L 做五次 S 曲线:  L(τ) = LEN * (6τ^5 - 15τ^4 + 10τ^3)
 *          τ=0.5(吸取点)时速度最大 -> 底部不停顿
 * ========================================================================== */
static bool VPlan_Start(float __pick_x, float __pick_y, float __h, float __T)
{
    /* P0 = 当前位姿(归一化到"抓取后位"的关节角对应的末端点) */
    s_vp_p0x = 0.350f * cosf(ARM_HOME_Q1_DEFAULT) + 0.147f * cosf(ARM_HOME_Q1_DEFAULT + ARM_HOME_Q2_DEFAULT + 3.14159265f);
    s_vp_p0y = 0.350f * sinf(ARM_HOME_Q1_DEFAULT) + 0.147f * sinf(ARM_HOME_Q1_DEFAULT + ARM_HOME_Q2_DEFAULT + 3.14159265f);

    /* 控制点: 保证曲线穿过 (pick_x, pick_y - h*缩放)。
       用 h 把吸取点往下压一点(下压量), 不改几何形状太多 */
    float px = __pick_x;
    float py = __pick_y;

    /* ★ 避开内边界奇点: L1=0.350, L2=0.147 -> 最内圆 r_min=0.203 m.
       小箱子手挖的抓取位恰好在 r=0.203(大臂小臂完全折叠), 逆解在那里判不可达 ->
       机械臂冻结不动. 这里沿径向往外推 5 mm, 几何上几乎没区别. */
    {
        const float rmin = 0.203f + 0.005f;
        const float rr   = sqrtf((px * px) + (py * py));
        if ((rr > 1.0e-6f) && (rr < rmin))
        {
            const float s = rmin / rr;
            px *= s;
            py *= s;
        }
    }

    s_vp_cx = 2.0f * px - s_vp_p0x;
    s_vp_cy = 2.0f * py - s_vp_p0y;

    /* 预采样弧长表 */
    float cum = 0.0f;
    s_vp_tab[0] = 0.0f;
    float lx = s_vp_p0x, ly = s_vp_p0y;
    for (uint32_t k = 1u; k < ARM_SMALL_VPLAN_N; k++)
    {
        const float t  = (float)k / (float)(ARM_SMALL_VPLAN_N - 1u);
        const float um = 1.0f - t;
        const float x  = (um * um * s_vp_p0x) + (2.0f * um * t * s_vp_cx) + (t * t * s_vp_p0x);
        const float y  = (um * um * s_vp_p0y) + (2.0f * um * t * s_vp_cy) + (t * t * s_vp_p0y);
        cum += sqrtf(((x - lx) * (x - lx)) + ((y - ly) * (y - ly)));
        s_vp_tab[k] = cum;
        lx = x; ly = y;
    }
    s_vp_len = cum;
    if (s_vp_len < 0.01f) { return false; }

    /* 总时长: 按额定速度算(S 曲线峰值速度约为平均的 1.875 倍) */
    s_vp_T = (__T > 0.0f) ? __T : ((s_vp_len / ARM_SMALL_VPLAN_SPEED) * 1.875f);
    s_vp_T = Clamp_F(s_vp_T, 1.2f, 6.0f);
    s_vp_t0_ms = Now_Ms();
    return true;
}

extern "C" void Arm_Cycle_Grasp_Small(float __h, float __dwell_ms, float __speed, float __T)
{
    if ((!s_calibrated) || (!s_enabled)) { return; }

    /* 1) 保存大箱子的抓取位并换成小箱子的 */
    s_small_save_q1 = s_rec_pick_q1;
    s_small_save_q2 = s_rec_pick_q2;
    s_rec_pick_q1   = ARM_SMALL_PICK_Q1;
    s_rec_pick_q2   = ARM_SMALL_PICK_Q2;
    s_small_restore = 1u;

    s_pick_dwell_ms   = (uint32_t)Clamp_F((__dwell_ms > 0.0f) ? __dwell_ms : (float)ARM_CYCLE_DWELL_MS, 0.0f, 5000.0f);
    s_pick_speed      = Clamp_F(__speed, 0.0f, ARM_HOST_SPEED_MAX);
    /* ★ 小箱子: 动作时长放大 ARM_SMALL_T_SCALE 倍(慢一点 -> 跟随误差小 -> 不会报 M2 超差) */
    s_lift_T          = (__T > 0.0f) ? __T : 0.0f;   /* 0 = 和大箱子一样自动定时 */
    s_pick_press      = ARM_SMALL_PICK_PRESS;

    s_q1_ref = s_q1; s_q2_ref = s_q2;
    s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
    s_int1 = 0.0f; s_int2 = 0.0f;

    s_place_mode    = 0u;
    s_suck_manual   = 0u;
    s_vacuum        = true;                 /* 抓取全程吸合 */
    s_pick_h        = (__h > 0.0f) ? __h : ARM_SMALL_PICK_H;
    s_place_wait_ms = Now_Ms();
    /* ★ 底座回位延迟: 只有"臂先座后"(ARM_FIRST=1)时才等机械臂走完;
       "底座先伸出"(=0, 同大箱子)时必须清 0, 否则下面立刻发一条"回 8mm"
       把刚发的伸出目标覆盖掉 -> 底座压根不伸出/也回不到位. */
    s_base_post_pending = (ARM_SMALL_ARM_FIRST != 0u) ? 1u : 0u;
    s_base_post_ms  = Now_Ms();
    s_base_pick_target = ARM_SMALL_BASE_X_PICK_M;

    /* ★小箱子: **关节空间**下降(相位 34) -> 到位切吸 -> 只转肩关节抬起(相位 35) -> 贝塞尔回抓取后位
       这样全程不经过逆解, 彻底避开奇点冲过头。 */
    s_js_a1 = s_q1;  s_js_a2 = s_q2;
    s_js_b1 = ARM_SMALL_PICK_Q1;
    s_js_b2 = ARM_SMALL_PICK_Q2;
    s_js_T  = ARM_SMALL_DESCEND_T_S;
    s_js_t0_ms = Now_Ms();
    s_state    = ARM_STATE_BEZIER;
    s_mode_req = ARM_MODE_BEZIER;
    /* 底座先伸出, 相位 20 等到位, 然后和大箱子一样走贝塞尔下探 */
    Publish_Base_X(ARM_SMALL_BASE_X_PICK_M);
    s_state    = ARM_STATE_BEZIER;
    s_mode_req = ARM_MODE_BEZIER;
    s_bz_phase = 20u;
    s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
}

/* ============================================================================
 * 【抓取方式 B：小箱子】放下
 *
 * 与大箱子放下的区别:
 *   顺序: **机械臂先运动到位 -> 底座再动**(大箱子是底座先伸出)
 *   位置: 用 ARM_SMALL_PICK_Q1/Q2 与 ARM_SMALL_BASE_X_PICK_M
 *   其余(速度/力矩/吸喷时序)完全一样
 * ========================================================================== */
extern "C" void Arm_Cycle_Place_Small(float __dwell_ms, float __speed, float __T)
{
    if ((!s_calibrated) || (!s_enabled)) { return; }

    /* 换成小箱子的放下位(与抓取位独立, 保持原小箱子放下位置不变) */
    s_small_save_q1 = s_rec_pick_q1;
    s_small_save_q2 = s_rec_pick_q2;
    s_rec_pick_q1   = ARM_SMALL_PLACE_Q1;
    s_rec_pick_q2   = ARM_SMALL_PLACE_Q2;
    s_small_restore = 1u;

    s_pick_dwell_ms   = (uint32_t)Clamp_F((__dwell_ms > 0.0f) ? __dwell_ms : (float)ARM_PLACE_DWELL_MS, 0.0f, 5000.0f);
    s_pick_speed      = Clamp_F(__speed, 0.0f, ARM_HOST_SPEED_MAX);
    s_lift_T          = (__T > 0.0f) ? __T : ARM_SMALL_T_DEFAULT;
    s_pick_press      = ARM_SMALL_PICK_PRESS;

    s_q1_ref = s_q1; s_q2_ref = s_q2;
    s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
    s_int1 = 0.0f; s_int2 = 0.0f;

    s_place_mode    = 1u;                   /* 1 = 放下 */
    s_suck_manual   = 0u;
    s_vacuum        = true;                 /* 下降全程吸合, 到底切喷气 */
    s_pick_h        = ARM_SMALL_PICK_H;
    s_place_wait_ms = Now_Ms();
    s_base_post_pending = (ARM_SMALL_ARM_FIRST != 0u) ? 1u : 0u;   /* 同抓取: 底座先完成时必须为 0 */
    s_base_post_ms  = Now_Ms();
    s_base_pick_target = ARM_SMALL_BASE_X_PLACE_M;

    /* 同抓取: 关节空间下降 -> 到位切喷气 -> 只转肩关节抬起 -> 贝塞尔回位 */
    s_js_a1 = s_q1;  s_js_a2 = s_q2;
    s_js_b1 = ARM_SMALL_PLACE_Q1;
    s_js_b2 = ARM_SMALL_PLACE_Q2;
    s_js_T  = ARM_SMALL_DESCEND_T_S;
    s_js_t0_ms = Now_Ms();
    s_state    = ARM_STATE_BEZIER;
    s_mode_req = ARM_MODE_BEZIER;
    /* 底座先伸出, 进相位 20 等它到位; 到位后在相位20里启动关节空间下降(相位34) */
    Publish_Base_X(ARM_SMALL_BASE_X_PLACE_M);
    s_bz_phase = 20u;
#if 0
    if (!Begin_Grasp_Approach(ARM_SMALL_PICK_H, s_pick_speed, s_lift_T))
    {
        s_ik_clamped = true;
        return;
    }
    s_state    = ARM_STATE_BEZIER;
    s_mode_req = ARM_MODE_BEZIER;
    s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
#endif
#if 0
    Publish_Base_X(ARM_SMALL_BASE_X_PICK_M);
    s_state    = ARM_STATE_BEZIER;
    s_mode_req = ARM_MODE_BEZIER;
    s_bz_phase = 20u;
    s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
#endif
}

void Arm_Cycle_Grasp(float __h, float __dwell_ms, float __speed, float __T)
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
    const uint32_t now_combo = Now_Ms();
    Arm_Process_Rc_Combo(now_combo);

    if (!s_inited) { return; }

    /* ---- SWD lab channel first: a command may change mode before control ---- */
    Lab_Poll();

    Arm_Cmd cmd{};
    while (Pop_Cmd(&cmd)) { Handle_Cmd(cmd); }

    Update_Motors();

#if ARM_AUTO_ENABLE_AT_BOOT
    /* 上电自动标定 + 进 JOINT(锁住上电时的姿态, 不会动).
       只在两台电机都上线且无故障时做一次. */
    if ((s_boot_en_done == 0u) && (s_fault == ARM_FAULT_NONE) &&
        s_online1 && s_online2 && (s_state == ARM_STATE_OFF))
    {
        s_boot_en_done = 1u;
        s_calibrated   = true;
        Apply_Mode(ARM_MODE_JOINT);
    }
#endif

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

        /* 机械臂在 POST 稳住后再让底座回缩 */
        if ((s_base_post_pending != 0u) && (s_state == ARM_STATE_HOLD) &&
            Elapsed_Ms(s_base_post_ms, ARM_BASE_RETRACT_DELAY_MS))
        {
            s_base_post_pending = 0u;
            Publish_Base_X(ARM_BASE_X_POST_M);
        }

        Ff_Update();
        foc = 1u;
        break;
    }

    case ARM_STATE_BEZIER:
    {
        if (!s_calibrated) { Fault_Set(ARM_FAULT_NOT_CALIB); break; }

        /* 相位 20(仅放下): 底座先伸到抓取位, 等 ARM_PLACE_BASE_WAIT_MS 再开始下放 */
        if (s_bz_phase == 20u)
        {
            s_vacuum  = true;        /* 下放全程保持吸取 */
            /* 等底座期间把参考锁在实测位: 只给前馈会慢慢下沉, 起来时再被拉回 -> 看着"卡" */
            s_q1_ref  = s_q1;
            s_q2_ref  = s_q2;
            s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            Ff_Update();
            foc = 1u;

            /* ★ 底座到位就立即下探, 不再等固定时间.
               GANTRY_FB 主题里有底座实际位置 x_m 和目标 x_tgt_m; 这里只看"实际到位". */
            Gantry_Coord_Feedback_t fb;
            if (Msg_Is_New(MSG_TOPIC_GANTRY_FB, s_fb_seq) &&
                Msg_Latest(MSG_TOPIC_GANTRY_FB, &fb, sizeof(fb), &s_fb_seq))
            {
                s_fb_x_m   = fb.x_m;
                s_fb_valid = 1u;
                s_fb_ms    = Now_Ms();
            }

            /* 必须是本次动作之后的反馈, 否则拿到上一轮的旧值会误判"已到位" */
            const bool fb_fresh = (s_fb_valid != 0u) && (s_fb_ms >= s_place_wait_ms);
            const bool base_arrived = fb_fresh &&
                                      (fabsf(s_fb_x_m - s_base_pick_target) <= ARM_BASE_ARRIVE_M);

            if (base_arrived || Elapsed_Ms(s_place_wait_ms, ARM_PLACE_BASE_WAIT_MS))
            {
                if ((ARM_SMALL_JOINT_MODE != 0u) && (s_small_restore != 0u))
                {
                    /* ★ 小箱子(贴奇点)必须走关节空间: 不过逆解, 奇点不影响 */
                    /* ★ 四个路点: 当前(POST) -> 抓取位 -> 抬起位 -> POST,
                       全程只用一个五次时间律 -> 中间不停顿. */
                    s_cj_w[0][0] = s_q1;                    s_cj_w[0][1] = s_q2;
                    s_cj_w[1][0] = s_rec_pick_q1;           s_cj_w[1][1] = s_rec_pick_q2;
                    s_cj_n = 2u;
                    s_cj_quad = 0u;
                    s_cj_cum[0] = 0.0f;
                    s_cj_cum[1] = 1.0f;
                    /* ★ 速度规划与大箱子完全一致: T = 路径长度 / ARM_PATH_V_NOM,
                       不再手填秒数. 路径长度 = 四个关节路点换成末端点后的累加距离. */
                    {
                        /* 第一段只有两个路点: 当前 -> 抓取位 */
                        Struct_Arm_2R_Pose wp4[2]{};
                        float plen = 0.0f;
                        for (uint8_t k = 0u; k < 2u; k++)
                        {
                            s_kin.FK(s_cj_w[k][0], s_cj_w[k][1], &wp4[k]);
                            if (k > 0u)
                            {
                                const float ddx = wp4[k].x - wp4[k - 1u].x;
                                const float ddy = wp4[k].y - wp4[k - 1u].y;
                                plen += sqrtf((ddx * ddx) + (ddy * ddy));
                            }
                        }
                        /* 同时受末端速度与关节最大转角约束:
                           从 INIT(q2=-2.14) 到小箱子抓取位(q2=+0.13) 末端直线只有 24 cm,
                           但 J2 要甩 2.27 rad(130°); 只按 plen 定 0.70 s 会让 J2 峰值角速度飙到 6.1 rad/s
                           导致滞后 28.5° 末段抖动; 按关节角限速后从 POST 出发仍 0.70 s 不降速, 从 INIT 出发平滑无抖 */
                        const float v_nom   = (s_pick_speed > 0.02f) ? Clamp_F(s_pick_speed, 0.05f, ARM_HOST_SPEED_MAX) : ARM_PATH_V_NOM;
                        const float dq_max  = fmaxf(fabsf(s_cj_w[1][0] - s_cj_w[0][0]),
                                                    fabsf(s_cj_w[1][1] - s_cj_w[0][1]));
                        const float t_cart  = plen / (v_nom * ARM_SMALL_SPEED_SCALE);
                        const float t_joint = dq_max / (ARM_SMALL_JOINT_VMAX * (v_nom / ARM_PATH_V_NOM));
                        s_cj_T = Clamp_F(fmaxf(t_cart, t_joint), ARM_SMALL_T_MIN_S, ARM_SMALL_T_MAX_S);
                    }
                    s_cj_t0_ms = Timestamp_Get_Us32(); /* 复用为 us 起点, 消除 ms 量化导致 dq_ref 抖动 */
                    s_cj_relay_done = 0u;
                    s_bz_phase = 34u;
                }
                else
                {
                    /* 大箱子(安全区, r=266mm): 原来的贝塞尔路径不变 */
                    (void)Begin_Grasp_Approach(s_pick_h, s_pick_speed, s_lift_T);
                }
            }
            break;
        }

        /* ==================================================================
         * 相位 31: 【小箱子】整条轨迹(贝塞尔 + 弧长 S 曲线)
         *   几何: P(t)=(1-t)^2*P0 + 2t(1-t)*C + t^2*P0   (C = 2*PICK - P0)
         *   时间: L(τ) = LEN * (6τ^5 - 15τ^4 + 10τ^3)
         *   -> 吸取点(τ=0.5)速度最大, 底部不停顿
         * ================================================================== */
        if (s_bz_phase == 31u)
        {
            const float tau = (float)(uint32_t)(Now_Ms() - s_vp_t0_ms) / (1000.0f * s_vp_T);
            const float tt  = Clamp_F(tau, 0.0f, 1.0f);
            const float smv = tt * tt * tt * (10.0f + tt * ((6.0f * tt) - 15.0f));
            const float L   = smv * s_vp_len;

            /* 弧长 -> 路径参数 t(查表 + 线性插值) */
            uint32_t k = 0u;
            while (((k + 2u) < ARM_SMALL_VPLAN_N) && (s_vp_tab[k + 1u] < L)) { k++; }
            const float seg  = s_vp_tab[k + 1u] - s_vp_tab[k];
            const float frac = (seg > 1.0e-9f) ? ((L - s_vp_tab[k]) / seg) : 0.0f;
            const float tp   = ((float)k + frac) / (float)(ARM_SMALL_VPLAN_N - 1u);

            const float um = 1.0f - tp;
            const float px = (um * um * s_vp_p0x) + (2.0f * um * tp * s_vp_cx) + (tp * tp * s_vp_p0x);
            const float py = (um * um * s_vp_p0y) + (2.0f * um * tp * s_vp_cy) + (tp * tp * s_vp_p0y);

            /* 放下: 到吸取点前 ARM_PLACE_BLOW_LEAD_M 切喷气 */
            if ((s_place_mode != 0u) && (s_vacuum != 0u) &&
                (L >= ((0.5f * s_vp_len) - ARM_PLACE_BLOW_LEAD_M)))
            {
                s_vacuum = false;
            }

            const Struct_Arm_2R_IK ik31 = s_kin.IK(px, py, Elbow_For_Sign(s_rec_pick_q2));
            /* ★ 只要在可达圆环内就走(不再要求 limit_ok: 它是软限位余量判断,
               在折叠奇点附近会把本来能到的点误判成超限), 关节再单独钳一次. */
            if (ik31.reachable)
            {
                float q1c = ik31.q1, q2c = ik31.q2;
                s_kin.Clamp_To_Limits(&q1c, &q2c);
                s_dq1_ref = Clamp_F((q1c - s_q1_ref) / dt, -s_bz_vj_max, s_bz_vj_max);
                s_dq2_ref = Clamp_F((q2c - s_q2_ref) / dt, -s_bz_vj_max, s_bz_vj_max);
                s_q1_ref  = q1c;
                s_q2_ref  = q2c;
            }
            else
            {
                s_ik_clamped = true;
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            }

            Ff_Update();
            foc = 1u;

            if (tau >= 1.0f)
            {
                /* ---- 走完: 做和相位 7 完成一样的收尾 ---- */
                /* ★ 先记下本次是抓还是放(后面会清 0) */
                const uint8_t was_place = s_place_mode;

                if (s_small_restore != 0u)
                {
                    s_rec_pick_q1      = s_small_save_q1;
                    s_rec_pick_q2      = s_small_save_q2;
                    s_base_pick_target = ARM_BASE_X_PICK_M;
                    s_small_restore    = 0u;
                }
                if (was_place != 0u) { s_vacuum = false; }

                /* ★ 小箱子顺序: 机械臂已全部走完, 现在才让底座动.
                   抓取 -> 底座伸出到抓取位; 放下 -> 底座回位.
                   这里**不能**再置 s_base_post_pending(它会把目标又改回 8 mm, 底座就不动了). */
                Publish_Base_X((was_place != 0u) ? ARM_BASE_X_POST_M : ARM_SMALL_BASE_X_PICK_M);
                s_base_post_pending = 0u;
                s_place_mode = 0u;

                s_state    = ARM_STATE_HOLD;
                s_mode_req = ARM_MODE_HOLD;
                s_target_q1 = s_q1_ref;
                s_target_q2 = s_q2_ref;
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
                s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
                s_ddq1_ref = 0.0f; s_ddq2_ref = 0.0f;
            }
            break;
        }

        /* ==================================================================
         * 相位 34/35: 【小箱子】**关节空间**下降 / 抬升
         *   34: 关节直接插值到标定抓取位(不用逆解 -> 奇点不再影响)
         *   35: 只增大 q1(肘角不变) -> 抬起 ~13 mm, 吸盘只歪 ~4°
         * ================================================================== */
        /* ==================================================================
         * 相位 34: 【小箱子】**一条连续关节轨迹**(中间不停)
         *
         *   路径: POST -> 抓取位 -> 抬起位 -> POST  (四个路点, 全在关节空间)
         *   时间: 对**全程弧长**只用一个五次曲线 -> 只有起点/终点速度为 0,
         *         经过抓取点和抬起点时**速度不为 0** -> 底部不停顿、抬完不停顿。
         *   气路: 路径走过抓取点的那一帧切换(抓取->吸合, 放下->喷气)
         * ================================================================== */
        /* ==================================================================
         * 相位 34/35: 【小箱子】**两段独立关节轨迹**(和大箱子一样)
         *   34 下探 : POST -> 抓取位        (五次曲线, 两端速度归零)
         *   35 回位 : 抓取位 -> 抬起位 -> POST (同一段内连续, 两端归零)
         *   -> 两段之间自然停顿, 不用任何延时.
         * ================================================================== */
        if ((s_bz_phase == 34u) || (s_bz_phase == 35u))
        {
            const float tt = Clamp_F((float)(uint32_t)(now_us - s_cj_t0_ms) * 1.0e-6f / s_cj_T, 0.0f, 1.0f);
            const float sm = tt * tt * tt * (10.0f + tt * ((6.0f * tt) - 15.0f));   /* 0..1, 两端导数为 0 */

            float q1c;
            float q2c;
            if ((s_cj_quad != 0u) && (s_cj_n >= 3u))
            {
                /* 二次贝塞尔: P0 = 第1点, C = 第2点(抬起位), P2 = 第3点.
                   抬起点作为控制点 -> 转弯处变成圆滑过渡, 不再有折角冲击. */
                const float u = 1.0f - sm;
                q1c = (u * u * s_cj_w[0][0]) + (2.0f * u * sm * s_cj_w[1][0]) + (sm * sm * s_cj_w[2][0]);
                q2c = (u * u * s_cj_w[0][1]) + (2.0f * u * sm * s_cj_w[1][1]) + (sm * sm * s_cj_w[2][1]);
            }
            else
            {
                uint8_t seg = 0u;
                while ((seg + 1u < s_cj_n) && (sm > s_cj_cum[seg + 1u])) { seg++; }
                const float span = s_cj_cum[seg + 1u] - s_cj_cum[seg];
                const float f    = (span > 1.0e-6f) ? Clamp_F((sm - s_cj_cum[seg]) / span, 0.0f, 1.0f) : 0.0f;
                q1c = s_cj_w[seg][0] + ((s_cj_w[seg + 1u][0] - s_cj_w[seg][0]) * f);
                q2c = s_cj_w[seg][1] + ((s_cj_w[seg + 1u][1] - s_cj_w[seg][1]) * f);
            }

            s_dq1_ref = Clamp_F((q1c - s_q1_ref) / dt, -s_bz_vj_max, s_bz_vj_max);
            s_dq2_ref = Clamp_F((q2c - s_q2_ref) / dt, -s_bz_vj_max, s_bz_vj_max);
            s_q1_ref  = q1c;
            s_q2_ref  = q2c;

            Ff_Update();
            foc = 1u;

            /* 抬升至 65% 时间(五次曲线已完成 76% 高度, 箱子早已离地): 提前平滑启动底座回缩, 与臂收尾重叠无缝衔接 */
            if ((s_bz_phase == 35u) && (tt >= 0.65f) && (s_cj_relay_done == 0u))
            {
                s_cj_relay_done = 1u;
                Publish_Base_X(ARM_BASE_X_POST_M);
            }

            if (tt >= 1.0f)
            {
                if (s_bz_phase == 34u)
                {
                    /* 到底: 切气路(抓取->吸合, 放下->喷气), 然后进第二段 */
                    if (s_place_mode == 0u) { s_vacuum = true;  }
                    else                    { s_vacuum = false; }

                    /* 第二段: 抓取位 -> 抬起位(只动 q1) -> POST */
                    s_cj_w[0][0] = s_rec_pick_q1;                 s_cj_w[0][1] = s_rec_pick_q2;
                    s_cj_w[1][0] = s_rec_pick_q1 + ARM_SMALL_LIFT_DQ1; s_cj_w[1][1] = s_rec_pick_q2;
                    s_cj_w[2][0] = ARM_HOME_Q1_DEFAULT;               s_cj_w[2][1] = ARM_HOME_Q2_DEFAULT;
                    s_cj_n = 3u;
                    s_cj_quad = 1u;
                    {
                        Struct_Arm_2R_Pose wp3[3]{};
                        float plen = 0.0f;
                        for (uint8_t k = 0u; k < 3u; k++)
                        {
                            s_kin.FK(s_cj_w[k][0], s_cj_w[k][1], &wp3[k]);
                            if (k > 0u)
                            {
                                const float ddx = wp3[k].x - wp3[k - 1u].x;
                                const float ddy = wp3[k].y - wp3[k - 1u].y;
                                plen += sqrtf((ddx * ddx) + (ddy * ddy));
                            }
                        }
                        s_cj_cum[0] = 0.0f;
                        s_cj_cum[1] = (plen > 1.0e-6f) ? 0.06f : 0.5f;   /* 抬起段很短, 给一个小比例 */
                        s_cj_cum[2] = 1.0f;
                        const float v_nom   = (s_pick_speed > 0.02f) ? Clamp_F(s_pick_speed, 0.05f, ARM_HOST_SPEED_MAX) : ARM_PATH_V_NOM;
                        const float dq_max  = fmaxf(fabsf(s_cj_w[2][0] - s_cj_w[0][0]),
                                                    fabsf(s_cj_w[2][1] - s_cj_w[0][1]));
                        const float t_cart  = plen / (v_nom * ARM_SMALL_SPEED_SCALE);
                        const float t_joint = dq_max / (ARM_SMALL_JOINT_VMAX * (v_nom / ARM_PATH_V_NOM));
                        s_cj_T = Clamp_F(fmaxf(t_cart, t_joint), ARM_SMALL_T_MIN_S, ARM_SMALL_T_MAX_S);
                    }
                    s_cj_t0_ms = Timestamp_Get_Us32();
                    s_bz_phase = 35u;
                }
                else
                {
                    /* 两段都完成: 还原大箱子参数, 底座回位, 进 HOLD */
                    if (s_small_restore != 0u)
                    {
                        s_rec_pick_q1      = s_small_save_q1;
                        s_rec_pick_q2      = s_small_save_q2;
                        s_base_pick_target = ARM_BASE_X_PICK_M;
                        s_small_restore    = 0u;
                    }
                    /* 经 msg_center 通知末端舵机: 小箱子完全抓起到 POST -> 转 180°; 放下抬离 -> 回 0° */
                    if (s_place_mode != 0u)
                    {
                        s_vacuum = false;
                        Publish_End_Servo(MSG_END_SERVO_HOME);
                    }
                    else
                    {
                        Publish_End_Servo(MSG_END_SERVO_FLIP_180);
                    }
                    s_place_mode = 0u;
                    if (s_cj_relay_done == 0u) { Publish_Base_X(ARM_BASE_X_POST_M); }
                    s_cj_relay_done = 0u;
                    s_base_post_pending = 0u;
                    s_state    = ARM_STATE_HOLD;
                    s_mode_req = ARM_MODE_HOLD;
                    s_target_q1 = s_q1_ref;
                    s_target_q2 = s_q2_ref;
                    s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
                    s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
                    s_ddq1_ref = 0.0f; s_ddq2_ref = 0.0f;
                }
            }
            break;
        }

        /* ==================================================================
         * 相位 33: 【小箱子】预抬升 —— 竖直、慢、只抬 ARM_SMALL_PRELIFT_M
         *   目的: 底部吸盘保持尽量平贴得脱开箱面, 然后才转入曲线抬升
         * ================================================================== */
        if (s_bz_phase == 33u)
        {
            const float tt = Clamp_F((float)(uint32_t)(Now_Ms() - s_pre_t0_ms) / (ARM_SMALL_PRELIFT_T_S * 1000.0f),
                                     0.0f, 1.0f);
            const float sm = tt * tt * tt * (10.0f + tt * ((6.0f * tt) - 15.0f));
            const float px = s_pre_x0;
            const float py = s_pre_y0 + (ARM_SMALL_PRELIFT_M * sm);

            const Struct_Arm_2R_IK ikp = s_kin.IK(px, py, s_bz_elbow);
            if (ikp.reachable && ikp.limit_ok)
            {
                float q1c = ikp.q1, q2c = ikp.q2;
                s_kin.Clamp_To_Limits(&q1c, &q2c);
                s_dq1_ref = Clamp_F((q1c - s_q1_ref) / dt, -s_bz_vj_max, s_bz_vj_max);
                s_dq2_ref = Clamp_F((q2c - s_q2_ref) / dt, -s_bz_vj_max, s_bz_vj_max);
                s_q1_ref  = q1c;
                s_q2_ref  = q2c;
            }
            Ff_Update();
            foc = 1u;

            /* 抬升至 65% 时间(五次曲线已完成 76% 高度, 箱子早已离地): 提前平滑启动底座回缩, 与臂收尾重叠无缝衔接 */
            if ((s_bz_phase == 35u) && (tt >= 0.65f) && (s_cj_relay_done == 0u))
            {
                s_cj_relay_done = 1u;
                Publish_Base_X(ARM_BASE_X_POST_M);
            }

            if (tt >= 1.0f)
            {
                /* 预抬完成 -> 接着走原来的抬升曲线(从当前点出发) */
                Bz_Start(7u, s_pre_x0, s_pre_y0 + ARM_SMALL_PRELIFT_M,
                         s_pre_x0, s_pre_y0 + s_grasp_h,
                         s_home_x, s_home_y, s_pick_speed, s_lift_T);
            }
            break;
        }

        /* dwell at the suction point: hold the pose (that is exactly
           T = t_ff + kp(angle-angle_last) + kd(w-w_last) with the latched ref),
           then switch the vacuum on and start climbing. */
        if ((s_bz_phase == 2u) || (s_bz_phase == 6u))
        {
            /* ★ 放下模式: 先保持吸合 ARM_PLACE_SETTLE_MS 等 J1/J2 追平(箱底与地面完全平行落稳),
               再断开 PE13 并切 PE2 喷气平稳脱开, 绝不在空中歪着撒手 */
            if ((s_place_mode != 0u) && Elapsed_Ms(s_bz_t0, ARM_PLACE_SETTLE_MS))
            {
                s_vacuum = false;
            }
            s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            Ff_Update();
            foc = 1u;

            if (Elapsed_Ms(s_bz_t0, s_pick_dwell_ms))
            {
                if (s_place_mode == 0u) { s_vacuum = true; }   /* 抓取: 吸合; 放下: 保持喷气 */
                if (s_bz_phase == 6u)
                {
                    /* 吸盘已保压吸紧: 机械臂先沿贝塞尔抬升至抓取后位置, 底座等抬升走完再缩回 */
                    if (s_small_restore != 0u)
                    {
                        /* ★ 小箱子: 先竖直慢慢抬 ARM_SMALL_PRELIFT_M, 减小吸盘倾斜 */
                        s_pre_x0    = s_press_x;
                        s_pre_y0    = s_press_y;
                        s_pre_t0_ms = Now_Ms();
                        s_bz_phase  = 33u;
                    }
                    else
                    {
                        Bz_Start(7u, s_press_x, s_press_y,
                                 s_press_x, s_press_y + s_grasp_h,
                                 s_home_x, s_home_y, s_pick_speed, s_lift_T);
                    }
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

        const float t = Clamp_F((float)(uint32_t)(now_us - s_bz_t0_us) * 1.0e-6f / s_bz_T,
                                0.0f, 1.0f);
        /* 下探末段(t >= 0.65, 触碰前 ~210 ms)提前打开 PE13 吸盘建立负压，落点无需停顿直接起抬 */
        /* ★ 只有「抓取」才在下探 65% 提前吸合。
           1 = 把它改成 `((s_bz_phase == 8u) && (t >= 0.65f) && (s_place_mode == 0u))` 就不会在放下时反复打开. */
        if ((s_bz_phase == 8u) && (t >= 0.65f) && (s_place_mode == 0u))
        {
            s_vacuum = true;
        }
        /* 大箱子抬升至 65% 时间(高度已完成 76%, 箱子已高高离地): 提前启动底座回缩, 与臂收尾平滑重叠 */
        if ((s_bz_phase == 7u) && (t >= 0.65f) && (s_base_post_pending == 0u))
        {
            s_base_post_pending = 2u;   /* 2 = 已提前发过回缩 */
            Publish_Base_X(ARM_BASE_X_POST_M);
        }
        /* 五次最小加加速度时间尺度: 起点/终点速度和加速度都为 0.
           原来的 3t^2-2t^3 终点减速度为 -6/T^2, 到位瞬间力矩前馈阶跃 -> 弹一下 */
        const float sm = t * t * t * (10.0f + t * ((6.0f * t) - 15.0f));
        const float um = 1.0f - sm;
        const float px = (um * um * s_bz_p0x) + (2.0f * um * sm * s_bz_cx) + (sm * sm * s_bz_p1x);
        const float py = (um * um * s_bz_p0y) + (2.0f * um * sm * s_bz_cy) + (sm * sm * s_bz_p1y);

        /* ★ 放下: 下降快到位时提前切喷气(停吸取) —— 让工件在最后几毫米就泄压,
           不会“吸着硬墨”地压下去. 到位那一拍还会再设一次(幂等, 不影响). */
        if ((s_bz_phase == 8u) && (s_place_mode != 0u) && (s_vacuum != 0u))
        {
            const float dxb = px - s_press_x;
            const float dyb = py - s_press_y;
            if (((dxb * dxb) + (dyb * dyb)) <= (ARM_PLACE_BLOW_LEAD_M * ARM_PLACE_BLOW_LEAD_M))
            {
                s_vacuum = false;      /* 提前断开吸取 -> Sync_Suck_Output() 当拍就开喷气 */
            }
        }

        /* ★ 仅小箱子: 指令点贴到工作空间内死点(r=203mm 大臂小臂完全折叠)时,
           逆解在那里判不可达 -> 下去了回不来. 这里把指令点沿径向
           往外推 0.5 mm(仅数值保护, 实车位置影响 <1mm), **不改你标定的抓取位**.
           大箱子流程 s_small_restore=0, 不会进入这个分支. */
        /* (已取消奇点数值保护: 在折叠奇点附近推点会让 q2 跳变 -> 往下扎坑) */


        Struct_Arm_2R_IK ik = s_kin.IK(px, py, s_bz_elbow);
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
                /* 到达吸取点:
                   - 抓取: 确保吸盘吸合;
                   - 放下: **到底这一刻就断开继电器(喷气)**, 然后才起抬.
                     (原来只写在"驻留段"里, 但默认 dwell=0 会跳过驻留相位 ->
                      继电器一直吸到抬到顶上才断, 不是"到底就断".)
                   底座此时不动: 箱子必须先被机械臂抬离地面, 底座再回缩, 否则拖着箱子走吸不住 */
                if (s_place_mode == 0u) { s_vacuum = true; }
                else if (s_pick_dwell_ms == 0u) { s_vacuum = false; } /* 有驻留时先在 phase 6 吸住稳平 ARM_PLACE_SETTLE_MS 再切喷气 */
                if (s_pick_dwell_ms == 0u)
                {
                    if (s_small_restore != 0u)
                    {
                        /* ★ 小箱子: 先竖直慢慢抬 ARM_SMALL_PRELIFT_M, 减小吸盘倾斜 */
                        s_pre_x0    = s_press_x;
                        s_pre_y0    = s_press_y;
                        s_pre_t0_ms = Now_Ms();
                        s_bz_phase  = 33u;
                    }
                    else
                    {
                        Bz_Start(7u, s_press_x, s_press_y,
                                 s_press_x, s_press_y + s_grasp_h,
                                 s_home_x, s_home_y, s_pick_speed, s_lift_T);
                    }
                }
                else
                {
                    s_bz_phase = 6u;
                    s_bz_t0 = Now_Ms();
                    s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
                }
            }
            else if (s_bz_phase == 5u)
            {
                s_bz_phase = 2u;
                s_bz_t0 = Now_Ms();
                if (s_place_mode == 0u) { s_vacuum = true; }
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
            }
            else
            {
                /* 抓取后抬升段(phase 7)走完 = 箱子已抬到 POST 位.
                   底座不在这一拍立刻回缩, 等机械臂在 HOLD 里稳住 ARM_BASE_RETRACT_DELAY_MS
                   再发, 避免"臂刚刹停 + 底座起步"两个冲击叠在一起 */
                if (s_bz_phase == 7u)
                {
                    /* ★ 小箱子流程结束: 把大箱子的抓取位还回去.
                       大箱子流程 s_small_restore 始终为 0, 这个分支对它没有任何影响. */
                    if (s_small_restore != 0u)
                    {
                        s_rec_pick_q1      = s_small_save_q1;
                        s_rec_pick_q2      = s_small_save_q2;
                        s_base_pick_target = ARM_BASE_X_PICK_M;   /* 底座目标也还回大箱子的 */
                        s_small_restore    = 0u;
#if ARM_SMALL_ARM_FIRST
                        /* ★ 小箱子: 机械臂已经到位, 现在才让底座动(伸出去或回位) */
                        Publish_Base_X(s_place_mode != 0u ? ARM_BASE_X_POST_M : ARM_SMALL_BASE_X_PICK_M);
#endif
                    }
                    s_base_post_pending = 1u;
                    s_base_post_ms = Now_Ms();
                    /* 经 msg_center 通知末端舵机: 放下抬离 -> 回 0°; 物体完全抓起到 POST -> 转 180° */
                    if (s_place_mode != 0u)
                    {
                        s_vacuum = false;
                        Publish_End_Servo(MSG_END_SERVO_HOME);
                    }
                    else
                    {
                        Publish_End_Servo(MSG_END_SERVO_FLIP_180);
                    }
                    s_place_mode = 0u;
                }
                s_state = ARM_STATE_HOLD;
                s_mode_req = ARM_MODE_HOLD;
                s_target_q1 = s_q1_ref;
                s_target_q2 = s_q2_ref;
                s_dq1_ref = 0.0f; s_dq2_ref = 0.0f;
                /* 清掉加速度低通状态, 否则 HOLD 第一拍会多带一个反向惯性前馈脉冲 */
                s_dq1_prev = 0.0f; s_dq2_prev = 0.0f;
                s_ddq1_ref = 0.0f; s_ddq2_ref = 0.0f;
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

        /* 位置参考离实测位置太远时, 夹住 —— 6014 的 PD 是由 (pos_ref - q) 算的,
           kp 大时接触力会一路顶到几十牛。夹住误差等于从源头限力。 */
        float q1_cmd = s_q1_ref;
        float q2_cmd = s_q2_ref;
        {
            const float e1 = q1_cmd - s_q1;
            const float e2 = q2_cmd - s_q2;
            if (e1 > ARM_ERR_CLAMP_DEFAULT)  { q1_cmd = s_q1 + ARM_ERR_CLAMP_DEFAULT; }
            if (e1 < -ARM_ERR_CLAMP_DEFAULT) { q1_cmd = s_q1 - ARM_ERR_CLAMP_DEFAULT; }
            if (e2 > ARM_ERR_CLAMP_DEFAULT)  { q2_cmd = s_q2 + ARM_ERR_CLAMP_DEFAULT; }
            if (e2 < -ARM_ERR_CLAMP_DEFAULT) { q2_cmd = s_q2 - ARM_ERR_CLAMP_DEFAULT; }
        }

        const float pos1 = Joint_To_Motor(q1_cmd, s_pzero1, s_dir1, s_cfg.q1_offset);
        const float pos2 = Joint_To_Motor(q2_cmd, s_pzero2, s_dir2, s_cfg.q2_offset);
        /* 注意: 这里不再叠加 kd*dq_ref —— 6014 内部已经按 (dq_ref-dq) 做阻尼,
           再把它当前馈加进去, 抬升时会在起步/末端各多出好几 N.m 的"猛抬+猛刹",
           手感就是"力矩突然把臂往回抬"。 */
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
#if ARM_VACUUM_PIN_ENABLE
    Relay_Set(RELAY_OUT_PE13, s_vacuum);   /* PE13 吸盘(原有) */
    Sync_Suck_Output();               /* PE2/PE3 吸盘继电器(新, 同一状态) */
#endif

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

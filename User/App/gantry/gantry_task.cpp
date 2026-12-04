//
// gantry_task.cpp — 龙门架夹爪控制(FDCAN3: M1=Z轴升降 1:2, M2=夹爪翻转 2:1)
// 说明 / 用法 / 坑 见同目录 gantry_task.md
//

#include "gantry_task.h"

#include "bsp_fdcan.h"
#include "bsp_timestamp.h"
#include "motor_LZ.h"
#include "msg_center.h"
#include "usart.h"

#include <math.h>
#include <string.h>

static_assert(sizeof(Gantry_Coord_Cmd_t) <= MSG_SLOT_SIZE, "Gantry_Coord_Cmd_t exceeds MSG_SLOT_SIZE");
static_assert(sizeof(Gantry_Coord_Feedback_t) <= MSG_SLOT_SIZE, "Gantry_Coord_Feedback_t exceeds MSG_SLOT_SIZE");

/* ============================================================================
 * 一、内部状态(全静态分配,无 malloc)
 * ========================================================================== */

static Class_Motor_LZ s_lz[GANTRY_MOTOR_N];
static Gantry_Data_t  s_data;

static uint32_t s_rx_ms[GANTRY_MOTOR_N]       = { 0u };
static uint32_t s_rx_cnt[GANTRY_MOTOR_N]      = { 0u };
static uint32_t s_err_hold_ms[GANTRY_MOTOR_N] = { 0u };
static bool     s_zero_valid[GANTRY_MOTOR_N]  = { false };
static float    s_zero_pos[GANTRY_MOTOR_N]    = { 0.0f };

static uint32_t s_can3_rx_all     = 0u;
static uint32_t s_can3_rx_bad     = 0u;
static uint32_t s_can3_unknown_id = 0u;

/* 可在线标定的参数 */
static float s_z_dir       = GANTRY_Z_DIR_DEFAULT;
static float s_fl_dir      = GANTRY_FLIP_DIR_DEFAULT;
static float s_x_dir       = GANTRY_X_DIR_DEFAULT;
static float s_x_ratio     = GANTRY_X_RATIO_DEFAULT;
static float s_z_min       = GANTRY_Z_MIN_DEFAULT;
static float s_z_max       = GANTRY_Z_MAX_DEFAULT;
static float s_z_flip_safe = GANTRY_Z_FLIP_SAFE_DEFAULT;
static float s_fl_min      = GANTRY_FLIP_MIN_DEFAULT;
static float s_fl_max      = GANTRY_FLIP_MAX_DEFAULT;
static float s_x_min       = GANTRY_X_MIN_DEFAULT;
static float s_x_max       = GANTRY_X_MAX_DEFAULT;
static float s_z_kp        = GANTRY_Z_KP_DEFAULT;
static float s_z_kd        = GANTRY_Z_KD_DEFAULT;
static float s_fl_kp       = GANTRY_FLIP_KP_DEFAULT;
static float s_fl_kd       = GANTRY_FLIP_KD_DEFAULT;
static float s_x_kp        = GANTRY_X_KP_DEFAULT;
static float s_x_kd        = GANTRY_X_KD_DEFAULT;
static float s_vmax        = GANTRY_VMAX_DEFAULT;
static float s_amax        = GANTRY_AMAX_DEFAULT;
static float s_z_ff        = GANTRY_Z_FF_DEFAULT;
static float s_fl_gc       = GANTRY_FLIP_GC_DEFAULT;
static float s_fl_gs       = GANTRY_FLIP_GS_DEFAULT;
static float s_fl_g0       = GANTRY_FLIP_G0_DEFAULT;
static float s_damp_z_kd   = GANTRY_DAMP_Z_KD;
static float s_damp_fl_kd  = GANTRY_DAMP_FLIP_KD;
static float s_damp_x_kd   = GANTRY_DAMP_X_KD;

/* 动力补偿与 0~600g 负载参数(全静态) */
static float   s_payload_kg  = 0.0f;
static uint8_t s_dyn_ff_en   = 1u;
static uint8_t s_dob_en      = 1u;
static float   s_z_j0        = GANTRY_Z_J0_DEFAULT;
static float   s_z_b         = GANTRY_Z_B_DEFAULT;
static float   s_z_fc        = GANTRY_Z_FC_DEFAULT;
static float   s_fl_j0       = GANTRY_FLIP_J0_DEFAULT;
static float   s_fl_b        = GANTRY_FLIP_B_DEFAULT;
static float   s_fl_fc       = GANTRY_FLIP_FC_DEFAULT;
static float   s_x_j0        = GANTRY_X_J0_DEFAULT;
static float   s_x_b         = GANTRY_X_B_DEFAULT;
static float   s_x_fc        = GANTRY_X_FC_DEFAULT;

/* 状态机与轨迹规划状态(位置/速度/加速度,机构侧) */
static Gantry_State_e s_state       = GANTRY_ST_OFF;
static Gantry_Fault_e s_fault       = GANTRY_FLT_NONE;
static uint8_t        s_z_active    = 0u;
static uint8_t        s_fl_active   = 0u;
static uint8_t        s_x_active    = 0u;
static float          s_z_target    = 0.0f;
static float          s_z_ramp      = 0.0f;
static float          s_z_vel_ref   = 0.0f;
static float          s_z_acc_ref   = 0.0f;
static float          s_fl_target   = 0.0f;
static float          s_fl_ramp     = 0.0f;
static float          s_fl_vel_ref  = 0.0f;
static float          s_fl_acc_ref  = 0.0f;
static float          s_x_target    = 0.0f;
static float          s_x_ramp      = 0.0f;
static float          s_x_vel_ref   = 0.0f;
static float          s_x_acc_ref   = 0.0f;
static float          s_dob_z       = 0.0f;
static float          s_dob_fl      = 0.0f;
static float          s_last_ff_z   = 0.0f;
static float          s_last_ff_fl  = 0.0f;
static float          s_last_ff_x   = 0.0f;
static bool           s_raw_bypass  = false;    /* 仅标定单步时临时绕过软限位 */

/* 自动演示状态机 */
static uint8_t  s_demo_step    = 0u;
static float    s_demo_z_up    = 1.5f;
static float    s_demo_fl_ang  = 1.57f;
static uint32_t s_demo_hold_ms = 800u;
static uint32_t s_demo_t0_ms   = 0u;
static uint32_t s_inpos_ms     = 0u;

static uint32_t s_last_task_ms  = 0u;
static uint32_t s_last_ping_ms  = 0u;
static uint32_t s_last_print_ms = 0u;
static uint32_t s_last_rm_ms    = 0u;
static uint32_t s_msg_cmd_seq   = 0u;
static bool     s_inited        = false;

/* SWD 调试接口与诊断变量 */
volatile Gantry_Lab_Cmd_t g_gantry_lab;
volatile Gantry_Data_t    g_gantry_diag;
volatile uint32_t         gantry_task_overrun = 0u;

/* ============================================================================
 * 二、小工具
 * ========================================================================== */

static float Clamp_F(float __v, float __lo, float __hi)
{
    if (__v > __hi) { return __hi; }
    if (__v < __lo) { return __lo; }
    return __v;
}

static void Step_Trap_Profile(float *__q, float *__v, float *__a,
                              float __tgt, float __vmax, float __amax, float __dt)
{
    const float q   = *__q;
    const float v   = *__v;
    const float err = __tgt - q;
    const float ae  = fabsf(err);
    const float av  = fabsf(v);

    if (__dt <= 0.0f) { *__a = 0.0f; return; }

    /* 已极近目标且速度接近零:直接落点消除微抖 */
    if ((ae <= 0.0005f) && (av <= (__amax * __dt * 1.2f)))
    {
        *__q = __tgt;
        *__v = 0.0f;
        *__a = 0.0f;
        return;
    }

    const float dir    = (err >= 0.0f) ? 1.0f : -1.0f;
    const float d_stop = (v * v) / (2.0f * __amax);
    float       acc    = 0.0f;

    if (((v * err) > 0.0f) && (ae <= (d_stop + 0.5f * __amax * __dt * __dt)))
    {
        /* 进入制动段:按准确减速度刹停在目标点 */
        acc = (ae > 1e-4f) ? (-(v * v) / (2.0f * ae) * ((v >= 0.0f) ? 1.0f : -1.0f)) : (-dir * __amax);
        acc = Clamp_F(acc, -__amax * 1.25f, __amax * 1.25f);
    }
    else if ((v * err) < 0.0f)
    {
        /* 反向运动中:先全力刹回 */
        acc = dir * __amax;
    }
    else
    {
        /* 加速或匀速段 */
        const float v_des = dir * __vmax;
        const float dv    = v_des - v;
        const float max_dv = __amax * __dt;
        if (fabsf(dv) <= max_dv) { acc = dv / __dt; }
        else                     { acc = (dv > 0.0f) ? __amax : -__amax; }
    }

    float v_new = Clamp_F(v + acc * __dt, -__vmax, __vmax);
    float q_new = q + 0.5f * (v + v_new) * __dt;

    /* 防止一步跨过目标 */
    if (((__tgt - q) * (__tgt - q_new) <= 0.0f) && (fabsf(v_new) <= (__amax * __dt * 1.5f)))
    {
        q_new = __tgt;
        v_new = 0.0f;
        acc   = 0.0f;
    }

    *__q = q_new;
    *__v = v_new;
    *__a = acc;
}

static float Calc_Z_Grav_FF(void)
{
    return s_z_ff + GANTRY_Z_KG_LOAD * s_payload_kg;
}

static float Calc_Flip_Grav_FF(float __theta)
{
    const float base = s_fl_gc * cosf(__theta) + s_fl_gs * sinf(__theta);
    const float amp0 = sqrtf(s_fl_gc * s_fl_gc + s_fl_gs * s_fl_gs);
    float       gain = 1.0f;

    if ((s_payload_kg > 0.001f) && (amp0 > 0.05f))
    {
        gain = 1.0f + (GANTRY_FLIP_KG_LOAD * s_payload_kg) / amp0;
    }
    return base * gain + s_fl_g0;
}

static float Motor_To_Z(float __m2_pos)
{
    return s_z_dir * (__m2_pos - s_zero_pos[GANTRY_IDX_Z]) / GANTRY_Z_RATIO;
}

static float Z_To_Motor(float __z_rad)
{
    return s_zero_pos[GANTRY_IDX_Z] + s_z_dir * __z_rad * GANTRY_Z_RATIO;
}

static float Motor_To_Flip(float __m1_pos)
{
    return s_fl_dir * (__m1_pos - s_zero_pos[GANTRY_IDX_FLIP]) / GANTRY_FLIP_RATIO;
}

static float Flip_To_Motor(float __fl_rad)
{
    return s_zero_pos[GANTRY_IDX_FLIP] + s_fl_dir * __fl_rad * GANTRY_FLIP_RATIO;
}

static float Motor_To_X(float __m3_pos)
{
    return s_x_dir * (__m3_pos - s_zero_pos[GANTRY_IDX_X]) / s_x_ratio;
}

static float X_To_Motor(float __x_rad)
{
    return s_zero_pos[GANTRY_IDX_X] + s_x_dir * __x_rad * s_x_ratio;
}

static void Enter_Fault(Gantry_Fault_e __flt)
{
    uint8_t i;
    s_state     = GANTRY_ST_FAULT;
    s_fault     = __flt;
    s_demo_step = 0u;
    for (i = 0u; i < GANTRY_MOTOR_N; i++)
    {
        s_lz[i].lose();
    }
}

static void Latch_Targets_To_Current(void)
{
    s_z_target   = s_data.Z_Pos;
    s_z_ramp     = s_data.Z_Pos;
    s_z_vel_ref  = 0.0f;
    s_z_acc_ref  = 0.0f;
    s_fl_target  = s_data.Flip_Pos;
    s_fl_ramp    = s_data.Flip_Pos;
    s_fl_vel_ref = 0.0f;
    s_fl_acc_ref = 0.0f;
    s_x_target   = s_data.X_Pos;
    s_x_ramp     = s_data.X_Pos;
    s_x_vel_ref  = 0.0f;
    s_x_acc_ref  = 0.0f;
    s_dob_z      = 0.0f;
    s_dob_fl     = 0.0f;
    s_last_ff_z  = Calc_Z_Grav_FF();
    s_last_ff_fl = Calc_Flip_Grav_FF(s_data.Flip_Pos);
    s_last_ff_x  = 0.0f;
}

/* ============================================================================
 * 三、FDCAN3 接收回调(中断里只搬运 + 分发,不阻塞)
 * ========================================================================== */

static void Gantry_Can3_Callback(FDCAN_RxHeaderTypeDef Header, uint8_t *Buffer)
{
    const uint32_t id   = Header.Identifier;
    const uint8_t  type = (uint8_t)((id >> 24) & 0x1Fu);
    const uint8_t  lo   = (uint8_t)(id & 0xFFu);
    const uint8_t  hi   = (uint8_t)((id >> 8) & 0xFFu);
    uint8_t        mid  = 0u;
    uint8_t        idx;

    s_can3_rx_all++;

    /* 0x02 = 指令反馈,0x11 = 参数应答,0x18 = 主动上报 */
    if ((type != 0x02u) && (type != 0x11u) && (type != 0x18u))
    {
        s_can3_rx_bad++;
        s_can3_unknown_id = id;
        return;
    }

    if ((lo >= GANTRY_MOTOR_ID_BASE) && (lo < (GANTRY_MOTOR_ID_BASE + GANTRY_MOTOR_N)))
    {
        mid = lo;
    }
    else if ((hi >= GANTRY_MOTOR_ID_BASE) && (hi < (GANTRY_MOTOR_ID_BASE + GANTRY_MOTOR_N)))
    {
        mid = hi;
    }
    else
    {
        s_can3_rx_bad++;
        s_can3_unknown_id = id;
        return;
    }

    idx = (uint8_t)(mid - GANTRY_MOTOR_ID_BASE);
    s_rx_cnt[idx]++;
    s_lz[idx].recv(id, Buffer, 8u);
    s_rx_ms[idx] = (uint32_t)Timestamp_Get_Ms();
}

/* ============================================================================
 * 四、SWD 在线命令处理
 * ========================================================================== */

static void Process_Lab_Cmd(void)
{
    const uint32_t seq = g_gantry_lab.seq;
    uint32_t       cmd;
    float          p0, p1, p2, p3;
    uint32_t       rc = 0u;
    uint8_t        i;

    if (seq == g_gantry_lab.ack_seq)
    {
        return;
    }

    cmd = g_gantry_lab.cmd;
    p0  = g_gantry_lab.p0;
    p1  = g_gantry_lab.p1;
    p2  = g_gantry_lab.p2;
    p3  = g_gantry_lab.p3;

    switch ((Gantry_Cmd_e)cmd)
    {
        case GANTRY_CMD_ENABLE:
            if (s_state == GANTRY_ST_FAULT)
            {
                rc = 1u; /* 必须先 CLEAR_FLT */
            }
            else
            {
                s_z_active  = (s_data.Motor[GANTRY_IDX_Z].Online    && s_zero_valid[GANTRY_IDX_Z])    ? 1u : 0u;
                s_fl_active = (s_data.Motor[GANTRY_IDX_FLIP].Online && s_zero_valid[GANTRY_IDX_FLIP]) ? 1u : 0u;
                s_x_active  = (s_data.Motor[GANTRY_IDX_X].Online    && s_zero_valid[GANTRY_IDX_X])    ? 1u : 0u;

                if ((s_z_active == 0u) && (s_fl_active == 0u) && (s_x_active == 0u))
                {
                    rc = 2u; /* 无任何电机在线 */
                }
                else
                {
                    const uint8_t act[GANTRY_MOTOR_N] = { s_z_active, s_fl_active, s_x_active };
                    s_raw_bypass = false;
                    s_demo_step  = 0u;
                    Latch_Targets_To_Current();
                    for (i = 0u; i < GANTRY_MOTOR_N; i++)
                    {
                        if (act[i] == 0u) { continue; }
                        s_err_hold_ms[i] = 0u;
                        s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                        s_lz[i].enable();
                    }
                    s_state = GANTRY_ST_HOLD;
                }
            }
            break;

        case GANTRY_CMD_DISABLE:
            s_state      = GANTRY_ST_OFF;
            s_demo_step  = 0u;
            s_raw_bypass = false;
            for (i = 0u; i < GANTRY_MOTOR_N; i++)
            {
                s_lz[i].lose();
            }
            break;

        case GANTRY_CMD_CLEAR_FLT:
            s_fault      = GANTRY_FLT_NONE;
            s_state      = GANTRY_ST_OFF;
            s_demo_step  = 0u;
            s_raw_bypass = false;
            for (i = 0u; i < GANTRY_MOTOR_N; i++)
            {
                s_err_hold_ms[i] = 0u;
                s_lz[i].lose();
            }
            break;

        case GANTRY_CMD_SET_Z:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = false;
                s_demo_step  = 0u;
                s_z_target   = Clamp_F(p0, s_z_min, s_z_max);
            }
            break;

        case GANTRY_CMD_SET_FLIP:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = false;
                s_demo_step  = 0u;
                s_fl_target  = Clamp_F(p0, s_fl_min, s_fl_max);
            }
            break;

        case GANTRY_CMD_SET_DIR:
            s_z_dir  = (p0 >= 0.0f) ? 1.0f : -1.0f;
            s_fl_dir = (p1 >= 0.0f) ? 1.0f : -1.0f;
            /* 换方向后立即重算当前机构角并锁目标,防跳变 */
            s_data.Z_Pos    = Motor_To_Z(s_data.Motor[GANTRY_IDX_Z].Pos);
            s_data.Flip_Pos = Motor_To_Flip(s_data.Motor[GANTRY_IDX_FLIP].Pos);
            Latch_Targets_To_Current();
            break;

        case GANTRY_CMD_SET_GAINS:
            s_z_kp  = Clamp_F(p0, 0.0f, 120.0f);
            s_z_kd  = Clamp_F(p1, 0.0f, 5.0f);
            s_fl_kp = Clamp_F(p2, 0.0f, 120.0f);
            s_fl_kd = Clamp_F(p3, 0.0f, 5.0f);
            break;

        case GANTRY_CMD_SET_LIMITS:
            s_z_min       = p0;
            s_z_max       = p1;
            s_z_flip_safe = p2;
            s_fl_min      = -fabsf(p3);
            s_fl_max      =  fabsf(p3);
            break;

        case GANTRY_CMD_SET_FF:
            s_z_ff  = Clamp_F(p0, -6.0f, 6.0f);
            s_fl_gc = Clamp_F(p1, -4.0f, 4.0f);
            s_fl_gs = Clamp_F(p2, -4.0f, 4.0f);
            if (p3 > 0.05f) { s_vmax = Clamp_F(p3, 0.05f, 6.0f); }
            break;

        case GANTRY_CMD_REZERO:
            if (s_state != GANTRY_ST_OFF) { rc = 4u; }
            else
            {
                for (i = 0u; i < GANTRY_MOTOR_N; i++)
                {
                    if (s_data.Motor[i].Online)
                    {
#if GANTRY_FLIP_ZERO_FIXED
                        if (i == GANTRY_IDX_FLIP) { s_zero_pos[i] = 0.0f; }
                        else
#endif
#if GANTRY_X_ZERO_FIXED
                        if (i == GANTRY_IDX_X) { s_zero_pos[i] = GANTRY_X_ZERO_OFFSET_RAD; }
                        else
#endif
                        { s_zero_pos[i] = s_data.Motor[i].Pos; }
                        s_zero_valid[i] = true;
                    }
                }
                s_data.Z_Pos    = s_zero_valid[GANTRY_IDX_Z]    ? Motor_To_Z(s_data.Motor[GANTRY_IDX_Z].Pos)       : 0.0f;
                s_data.Flip_Pos = s_zero_valid[GANTRY_IDX_FLIP] ? Motor_To_Flip(s_data.Motor[GANTRY_IDX_FLIP].Pos) : 0.0f;
                s_data.X_Pos    = s_zero_valid[GANTRY_IDX_X]    ? Motor_To_X(s_data.Motor[GANTRY_IDX_X].Pos)       : 0.0f;
                Latch_Targets_To_Current();
            }
            break;

        case GANTRY_CMD_ZERO_MOTOR:
            if (s_state != GANTRY_ST_OFF) { rc = 4u; }
            else
            {
                const uint8_t idx = (p0 >= 1.5f) ? 2u : ((p0 >= 0.5f) ? 1u : 0u); /* 0=M1,1=M2,2=M3 */
                s_lz[idx].zero();
                s_zero_pos[idx]   = 0.0f;
                s_zero_valid[idx] = true;
            }
            break;

        case GANTRY_CMD_RUN_DEMO:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass   = false;
                s_demo_z_up    = Clamp_F(p0, s_z_flip_safe, s_z_max);
                s_demo_fl_ang  = Clamp_F(p1, s_fl_min, s_fl_max);
                s_demo_hold_ms = (p2 >= 100.0f) ? (uint32_t)p2 : 800u;
                s_demo_step    = 1u; /* 1:抬升 2:等稳 3:翻转 4:等稳 5:翻回0 6:等稳 7:下降回0 */
                s_inpos_ms     = 0u;
                s_z_target     = s_demo_z_up;
                s_fl_target    = 0.0f;
            }
            break;

        case GANTRY_CMD_SET_RAW_Z:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = true;
                s_demo_step  = 0u;
                s_z_target   = Clamp_F(p0 / GANTRY_Z_RATIO, -1.5f, 4.0f);
            }
            break;

        case GANTRY_CMD_SET_RAW_FL:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = true;
                s_demo_step  = 0u;
                s_fl_target  = Clamp_F(p0 / GANTRY_FLIP_RATIO, -6.3f, 6.3f);
            }
            break;

        case GANTRY_CMD_SET_DAMP:
            if (s_state == GANTRY_ST_FAULT) { rc = 1u; }
            else
            {
                s_z_active  = (s_data.Motor[GANTRY_IDX_Z].Online    && s_zero_valid[GANTRY_IDX_Z])    ? 1u : 0u;
                s_fl_active = (s_data.Motor[GANTRY_IDX_FLIP].Online && s_zero_valid[GANTRY_IDX_FLIP]) ? 1u : 0u;
                s_x_active  = (s_data.Motor[GANTRY_IDX_X].Online    && s_zero_valid[GANTRY_IDX_X])    ? 1u : 0u;

                if ((s_z_active == 0u) && (s_fl_active == 0u) && (s_x_active == 0u))
                {
                    rc = 2u;
                }
                else
                {
                    const uint8_t act[GANTRY_MOTOR_N] = { s_z_active, s_fl_active, s_x_active };
                    s_demo_step  = 0u;
                    s_raw_bypass = false;
                    s_damp_z_kd  = (p0 > 0.0f) ? Clamp_F(p0, 0.0f, 5.0f) : GANTRY_DAMP_Z_KD;
                    s_damp_fl_kd = (p1 > 0.0f) ? Clamp_F(p1, 0.0f, 5.0f) : GANTRY_DAMP_FLIP_KD;
                    Latch_Targets_To_Current();
                    for (i = 0u; i < GANTRY_MOTOR_N; i++)
                    {
                        if (act[i] == 0u) { continue; }
                        s_err_hold_ms[i] = 0u;
                        s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                        s_lz[i].enable();
                    }
                    s_state = GANTRY_ST_DAMP;
                }
            }
            break;

        case GANTRY_CMD_SET_FL_G0:
            s_fl_g0 = Clamp_F(p0, -4.0f, 4.0f);
            break;

        case GANTRY_CMD_SET_DYN:
            s_payload_kg = Clamp_F(p0, 0.0f, GANTRY_PAYLOAD_MAX_KG);
            if (p1 > 0.1f) { s_amax = Clamp_F(p1, 0.5f, 25.0f); }
            s_dyn_ff_en  = (p2 >= 0.5f) ? 1u : 0u;
            s_dob_en     = (p3 >= 0.5f) ? 1u : 0u;
            if (!s_dob_en) { s_dob_z = 0.0f; s_dob_fl = 0.0f; }
            break;

        case GANTRY_CMD_SET_DYN_PARAM:
            if (p0 < 0.5f)
            {
                s_z_j0 = Clamp_F(p1, 0.0f, 0.30f);
                s_z_b  = Clamp_F(p2, 0.0f, 0.50f);
                s_z_fc = Clamp_F(p3, 0.0f, 0.80f);
            }
            else if (p0 < 1.5f)
            {
                s_fl_j0 = Clamp_F(p1, 0.0f, 0.30f);
                s_fl_b  = Clamp_F(p2, 0.0f, 0.50f);
                s_fl_fc = Clamp_F(p3, 0.0f, 0.60f);
            }
            else
            {
                s_x_j0 = Clamp_F(p1, 0.0f, 0.30f);
                s_x_b  = Clamp_F(p2, 0.0f, 0.50f);
                s_x_fc = Clamp_F(p3, 0.0f, 0.80f);
            }
            break;

        case GANTRY_CMD_SET_X:
            if ((s_state != GANTRY_ST_HOLD) || (s_x_active == 0u)) { rc = 3u; }
            else
            {
                s_raw_bypass = false;
                s_x_target   = Clamp_F(p0, s_x_min, s_x_max);
            }
            break;

        case GANTRY_CMD_SET_X_CFG:
            s_x_dir = (p0 >= 0.0f) ? 1.0f : -1.0f;
            if (p2 > p1) { s_x_min = p1; s_x_max = p2; }
            if (p3 > 0.05f) { s_x_ratio = Clamp_F(p3, 0.1f, 20.0f); }
            s_data.X_Pos = s_zero_valid[GANTRY_IDX_X] ? Motor_To_X(s_data.Motor[GANTRY_IDX_X].Pos) : 0.0f;
            s_x_target   = s_data.X_Pos;
            s_x_ramp     = s_data.X_Pos;
            s_x_vel_ref  = 0.0f;
            s_x_acc_ref  = 0.0f;
            break;

        case GANTRY_CMD_SET_X_GAINS:
            s_x_kp      = Clamp_F(p0, 0.0f, 120.0f);
            s_x_kd      = Clamp_F(p1, 0.0f, 5.0f);
            s_damp_x_kd = Clamp_F(p2, 0.0f, 5.0f);
            break;

        case GANTRY_CMD_SCAN_ID:
            if (s_state != GANTRY_ST_OFF) { rc = 4u; }
            else
            {
                uint16_t id0 = (p0 >= 1.0f) ? (uint16_t)p0 : 1u;
                uint16_t id1 = (p1 >= id0)  ? (uint16_t)p1 : 12u;
                if (id1 > 32u) { id1 = 32u; }
                for (uint16_t cid = id0; cid <= id1; cid++)
                {
                    Class_Motor_LZ probe;
                    probe.Init(&hfdcan3, cid, MOTOR_LZ_05, motor_pos, Motor_Control_Freq_500HZ);
                    probe.active_recv(1u);
                }
            }
            break;

        case GANTRY_CMD_SET_POSE_M:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = false;
                s_demo_step  = 0u;
                if (s_z_active != 0u)  { s_z_target  = Clamp_F(p0 / GANTRY_Z_M_PER_RAD, s_z_min, s_z_max); }
                if (s_fl_active != 0u) { s_fl_target = Clamp_F(p1, s_fl_min, s_fl_max); }
                if (s_x_active != 0u)  { s_x_target  = Clamp_F(p2 / GANTRY_X_M_PER_RAD, s_x_min, s_x_max); }
                if (p3 >= 0.0f)        { s_payload_kg = Clamp_F(p3, 0.0f, GANTRY_PAYLOAD_MAX_KG); }
            }
            break;

        default:
            rc = 99u;
            break;
    }

    g_gantry_lab.last_rc = rc;
    g_gantry_lab.ack_seq = seq;
}

/* ============================================================================
 * 五、UART7 文本打印(不用 %f,避免 newlib-nano 坑)
 * ========================================================================== */

static char *Put_Str(char *__p, const char *__s)
{
    while (*__s != '\0') { *__p++ = *__s++; }
    return __p;
}

static char *Put_U32(char *__p, uint32_t __v)
{
    char    t[10];
    uint8_t n = 0u;
    if (__v == 0u) { *__p++ = '0'; return __p; }
    while (__v != 0u) { t[n++] = (char)('0' + (__v % 10u)); __v /= 10u; }
    while (n > 0u) { *__p++ = t[--n]; }
    return __p;
}

static char *Put_F3(char *__p, float __v)
{
    int32_t  x = (int32_t)(__v * 1000.0f);
    uint32_t f;
    if (x < 0) { *__p++ = '-'; x = -x; }
    __p    = Put_U32(__p, (uint32_t)(x / 1000));
    *__p++ = '.';
    f      = (uint32_t)(x % 1000);
    *__p++ = (char)('0' + (f / 100u));
    *__p++ = (char)('0' + ((f / 10u) % 10u));
    *__p++ = (char)('0' + (f % 10u));
    return __p;
}

static void Gantry_Send_Text(void)
{
    char  buf[320];
    char *p = buf;

    p = Put_Str(p, "[GANTRY] st=");
    p = Put_U32(p, (uint32_t)s_data.State);
    p = Put_Str(p, " flt=");
    p = Put_U32(p, (uint32_t)s_data.Fault);
    p = Put_Str(p, " dm=");
    p = Put_U32(p, (uint32_t)s_data.Demo_Step);
    p = Put_Str(p, " lk=");
    p = Put_U32(p, (uint32_t)s_data.Interlock_Flags);

    p = Put_Str(p, " | Z=");
    p = Put_F3(p, s_data.Z_Pos);
    p = Put_Str(p, "/");
    p = Put_F3(p, s_data.Z_Target);
    p = Put_Str(p, "(m=");
    p = Put_F3(p, s_data.Motor[GANTRY_IDX_Z].Pos);
    p = Put_Str(p, ",t=");
    p = Put_F3(p, s_data.Motor[GANTRY_IDX_Z].Torque);
    p = Put_Str(p, ",p=");
    p = Put_U32(p, s_data.Motor[GANTRY_IDX_Z].Pattern);
    p = Put_Str(p, ",e=");
    p = Put_U32(p, s_data.Motor[GANTRY_IDX_Z].MError);
    p = Put_Str(p, ")");

    p = Put_Str(p, " | FL=");
    p = Put_F3(p, s_data.Flip_Pos);
    p = Put_Str(p, "/");
    p = Put_F3(p, s_data.Flip_Target);
    p = Put_Str(p, "(m=");
    p = Put_F3(p, s_data.Motor[GANTRY_IDX_FLIP].Pos);
    p = Put_Str(p, ",t=");
    p = Put_F3(p, s_data.Motor[GANTRY_IDX_FLIP].Torque);
    p = Put_Str(p, ",p=");
    p = Put_U32(p, s_data.Motor[GANTRY_IDX_FLIP].Pattern);
    p = Put_Str(p, ",e=");
    p = Put_U32(p, s_data.Motor[GANTRY_IDX_FLIP].MError);
    p = Put_Str(p, ") on=");
    p = Put_U32(p, s_data.Motor[0].Online ? 1u : 0u);
    p = Put_Str(p, "/");
    p = Put_U32(p, s_data.Motor[1].Online ? 1u : 0u);
    p = Put_Str(p, "\r\n");

    (void)HAL_UART_Transmit(&huart7, (uint8_t *)buf, (uint16_t)(p - buf), 20u);
}

/* ============================================================================
 * 六、对外接口
 * ========================================================================== */

bool Gantry_Init(void)
{
    uint8_t i;

    memset(&s_data, 0, sizeof(s_data));
    memset((void *)&g_gantry_diag, 0, sizeof(g_gantry_diag));
    memset((void *)&g_gantry_lab, 0, sizeof(g_gantry_lab));

    s_can3_rx_all     = 0u;
    s_can3_rx_bad     = 0u;
    s_can3_unknown_id = 0u;
    s_state           = GANTRY_ST_OFF;
    s_fault           = GANTRY_FLT_NONE;
    s_demo_step       = 0u;
    s_raw_bypass      = false;

    bsp_can_init(&hfdcan3, Gantry_Can3_Callback);

    for (i = 0u; i < GANTRY_MOTOR_N; i++)
    {
        const uint16_t cid = (uint16_t)(GANTRY_MOTOR_ID_BASE + i);
        s_rx_ms[i]         = 0u;
        s_rx_cnt[i]        = 0u;
        s_err_hold_ms[i]   = 0u;
        s_zero_valid[i]    = false;
        s_zero_pos[i]      = 0.0f;
        s_data.Motor[i].Can_Id = (uint8_t)cid;

        s_lz[i].Init(&hfdcan3, cid, MOTOR_LZ_05, motor_pos, Motor_Control_Freq_500HZ);
        s_lz[i].lose();
        s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
        s_lz[i].active_recv(1u);
    }

    s_last_task_ms  = (uint32_t)Timestamp_Get_Ms();
    s_last_ping_ms  = s_last_task_ms;
    s_last_print_ms = s_last_task_ms;
    s_last_rm_ms    = s_last_task_ms;
    s_inited        = true;
    return true;
}

void Gantry_Task(void)
{
    const uint32_t now = (uint32_t)Timestamp_Get_Ms();
    uint32_t       dt_ms;
    float          dt_s;
    uint8_t        i;
    uint8_t        interlock = 0u;

    if (!s_inited) { return; }

    dt_ms = (uint32_t)(now - s_last_task_ms);
    if (dt_ms > 50u) { dt_ms = 50u; }
    s_last_task_ms = now;
    dt_s = (float)dt_ms * 0.001f;

    s_data.Seq++;
    s_data.Can3_Rx_All     = s_can3_rx_all;
    s_data.Can3_Rx_Bad     = s_can3_rx_bad;
    s_data.Can3_Unknown_Id = s_can3_unknown_id;

    /* ① 刷新两台电机反馈与上电零点抓取 */
    for (i = 0u; i < GANTRY_MOTOR_N; i++)
    {
        Gantry_Motor_State_t *m = &s_data.Motor[i];
        m->Rx_Count             = s_rx_cnt[i];
        m->Online               = (s_rx_cnt[i] > 0u) &&
                                  ((uint32_t)(now - s_rx_ms[i]) <= GANTRY_ONLINE_TIMEOUT_MS);
        m->Pos                  = s_lz[i].Get_Now_Pos();
        m->Vel                  = s_lz[i].Get_Now_W();
        m->Torque               = s_lz[i].Get_Now_T();
        m->Pattern              = s_lz[i].Get_Pattern();
        m->MError               = (uint8_t)(s_lz[i].Get_MError() & 0xFFu);
        m->Run_Mode             = s_lz[i].Get_RunMode();
        m->Run_Mode_Ok          = s_lz[i].Get_RunModeValid();

        if (!s_zero_valid[i] && m->Online)
        {
#if GANTRY_FLIP_ZERO_FIXED
            if (i == GANTRY_IDX_FLIP) { s_zero_pos[i] = 0.0f; }
            else
#endif
#if GANTRY_X_ZERO_FIXED
            if (i == GANTRY_IDX_X) { s_zero_pos[i] = GANTRY_X_ZERO_OFFSET_RAD; }
            else
#endif
            { s_zero_pos[i] = m->Pos; }
            s_zero_valid[i] = true;
        }
        m->Zero_Pos = s_zero_pos[i];
    }

    s_data.Z_Pos    = s_zero_valid[GANTRY_IDX_Z]    ? Motor_To_Z(s_data.Motor[GANTRY_IDX_Z].Pos)       : 0.0f;
    s_data.Flip_Pos = s_zero_valid[GANTRY_IDX_FLIP] ? Motor_To_Flip(s_data.Motor[GANTRY_IDX_FLIP].Pos) : 0.0f;
    s_data.X_Pos    = s_zero_valid[GANTRY_IDX_X]    ? Motor_To_X(s_data.Motor[GANTRY_IDX_X].Pos)       : 0.0f;

    /* ② 处理 SWD 在线命令 + msg_center 米制坐标话题 */
    Process_Lab_Cmd();

    if (Msg_Is_New(MSG_TOPIC_GANTRY_CMD, s_msg_cmd_seq))
    {
        Gantry_Coord_Cmd_t c;
        if (Msg_Latest(MSG_TOPIC_GANTRY_CMD, &c, sizeof(c), &s_msg_cmd_seq))
        {
            const uint8_t flg = (c.flags == 0u) ? 0x0Fu : c.flags;
            if (c.mode == 3u)
            {
                s_fault = GANTRY_FLT_NONE;
                s_state = GANTRY_ST_OFF;
                for (i = 0u; i < GANTRY_MOTOR_N; i++) { s_err_hold_ms[i] = 0u; s_lz[i].lose(); }
            }
            else if (c.mode == 0u)
            {
                s_state = GANTRY_ST_OFF;
                for (i = 0u; i < GANTRY_MOTOR_N; i++) { s_lz[i].lose(); }
            }
            else if ((c.mode == 1u || c.mode == 2u) && (s_state != GANTRY_ST_FAULT))
            {
                const Gantry_State_e want = (c.mode == 2u) ? GANTRY_ST_DAMP : GANTRY_ST_HOLD;
                if (s_state != want)
                {
                    s_z_active  = (s_data.Motor[GANTRY_IDX_Z].Online    && s_zero_valid[GANTRY_IDX_Z])    ? 1u : 0u;
                    s_fl_active = (s_data.Motor[GANTRY_IDX_FLIP].Online && s_zero_valid[GANTRY_IDX_FLIP]) ? 1u : 0u;
                    s_x_active  = (s_data.Motor[GANTRY_IDX_X].Online    && s_zero_valid[GANTRY_IDX_X])    ? 1u : 0u;
                    if ((s_z_active != 0u) || (s_fl_active != 0u) || (s_x_active != 0u))
                    {
                        const uint8_t act[GANTRY_MOTOR_N] = { s_z_active, s_fl_active, s_x_active };
                        Latch_Targets_To_Current();
                        for (i = 0u; i < GANTRY_MOTOR_N; i++)
                        {
                            if (act[i] == 0u) { continue; }
                            s_err_hold_ms[i] = 0u;
                            s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                            s_lz[i].enable();
                        }
                        s_state = want;
                    }
                }
                if (s_state == GANTRY_ST_HOLD)
                {
                    s_raw_bypass = false;
                    s_demo_step  = 0u;
                    if ((flg & 0x01u) && (s_z_active != 0u))  { s_z_target   = Clamp_F(c.z_m / GANTRY_Z_M_PER_RAD, s_z_min, s_z_max); }
                    if ((flg & 0x02u) && (s_fl_active != 0u)) { s_fl_target  = Clamp_F(c.flip_rad, s_fl_min, s_fl_max); }
                    if ((flg & 0x04u) && (s_x_active != 0u))  { s_x_target   = Clamp_F(c.x_m / GANTRY_X_M_PER_RAD, s_x_min, s_x_max); }
                    if ((flg & 0x08u) && (c.payload_kg >= 0.0f)) { s_payload_kg = Clamp_F(c.payload_kg, 0.0f, GANTRY_PAYLOAD_MAX_KG); }
                }
                else if (s_state == GANTRY_ST_DAMP)
                {
                    if ((flg & 0x08u) && (c.payload_kg >= 0.0f)) { s_payload_kg = Clamp_F(c.payload_kg, 0.0f, GANTRY_PAYLOAD_MAX_KG); }
                }
            }
        }
    }

    /* ③ 周期补发主动上报 / 运行模式自愈 */
    if ((uint32_t)(now - s_last_ping_ms) >= GANTRY_PING_PERIOD_MS)
    {
        s_last_ping_ms = now;
        for (i = 0u; i < GANTRY_MOTOR_N; i++)
        {
            if (!s_data.Motor[i].Online)
            {
                s_lz[i].active_recv(1u);
                s_lz[i].read_param(0x7005u);
            }
        }
    }

    if ((uint32_t)(now - s_last_rm_ms) >= 500u)
    {
        s_last_rm_ms = now;
        for (i = 0u; i < GANTRY_MOTOR_N; i++)
        {
            if (s_data.Motor[i].Online &&
                ((!s_data.Motor[i].Run_Mode_Ok) || (s_data.Motor[i].Run_Mode != (uint8_t)MOTOR_LZ_RUNMODE_MOTION)))
            {
                s_lz[i].Clear_RunModeValid();
                s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
            }
        }
    }

    /* ④ 运行态控制逻辑 + 安全联锁 + 故障保护 */
    if (s_state == GANTRY_ST_HOLD)
    {
        if ((s_fl_active != 0u) && !s_data.Motor[GANTRY_IDX_FLIP].Online)      { Enter_Fault(GANTRY_FLT_M2_OFF); }
        else if ((s_z_active != 0u) && !s_data.Motor[GANTRY_IDX_Z].Online)     { Enter_Fault(GANTRY_FLT_M1_OFF); }
        else if ((s_fl_active != 0u) && s_data.Motor[GANTRY_IDX_FLIP].MError)  { Enter_Fault(GANTRY_FLT_M2_ERR); }
        else if ((s_z_active != 0u) && s_data.Motor[GANTRY_IDX_Z].MError)      { Enter_Fault(GANTRY_FLT_M1_ERR); }
        else if ((s_x_active != 0u) && !s_data.Motor[GANTRY_IDX_X].Online)     { Enter_Fault(GANTRY_FLT_M3_OFF); }
        else if ((s_x_active != 0u) && s_data.Motor[GANTRY_IDX_X].MError)      { Enter_Fault(GANTRY_FLT_M3_ERR); }
        else
        {
            /* 自动演示推进(抬升 -> 翻转 -> 翻回 -> 下降) */
            if (s_demo_step > 0u)
            {
                const bool z_ok  = (fabsf(s_data.Z_Pos - s_z_target) <= GANTRY_INPOS_TOL_RAD) &&
                                   (fabsf(s_z_ramp - s_z_target) <= 0.002f);
                const bool fl_ok = (fabsf(s_data.Flip_Pos - s_fl_target) <= GANTRY_INPOS_TOL_RAD) &&
                                   (fabsf(s_fl_ramp - s_fl_target) <= 0.002f);

                if (s_demo_step == 1u || s_demo_step == 3u || s_demo_step == 5u || s_demo_step == 7u)
                {
                    if (z_ok && fl_ok)
                    {
                        s_inpos_ms += dt_ms;
                        if (s_inpos_ms >= GANTRY_INPOS_HOLD_MS)
                        {
                            s_inpos_ms   = 0u;
                            s_demo_t0_ms = now;
                            if (s_demo_step == 7u) { s_demo_step = 0u; }
                            else                   { s_demo_step++; }
                        }
                    }
                    else
                    {
                        s_inpos_ms = 0u;
                    }
                }
                else
                {
                    if ((uint32_t)(now - s_demo_t0_ms) >= s_demo_hold_ms)
                    {
                        if (s_demo_step == 2u)      { s_fl_target = s_demo_fl_ang; s_demo_step = 3u; }
                        else if (s_demo_step == 4u) { s_fl_target = 0.0f;          s_demo_step = 5u; }
                        else if (s_demo_step == 6u) { s_z_target  = 0.0f;          s_demo_step = 7u; }
                    }
                }
            }

            /* 双向机械干涉互锁(底部不许翻转;未回正不许降入底部) */
            float z_cmd  = s_z_target;
            float fl_cmd = s_fl_target;

            if (!s_raw_bypass)
            {
                z_cmd  = Clamp_F(z_cmd, s_z_min, s_z_max);
                fl_cmd = Clamp_F(fl_cmd, s_fl_min, s_fl_max);

                if (s_data.Z_Pos < s_z_flip_safe)
                {
                    if (fabsf(fl_cmd - s_fl_ramp) > 0.005f) { interlock |= 0x01u; }
                    fl_cmd = s_fl_ramp; /* 底部禁止翻转:保持当前角,不强行硬拽 */
                }
                if (fabsf(s_data.Flip_Pos) > GANTRY_FLIP_HOME_TOL)
                {
                    if (z_cmd < s_z_flip_safe)
                    {
                        interlock |= 0x02u;
                        z_cmd = s_z_flip_safe;
                    }
                }
            }

            /* 二阶梯形速度-加速度规划(按各自减速比折算到机构侧) */
            const float vmax_z  = s_vmax / GANTRY_Z_RATIO;
            const float amax_z  = s_amax / GANTRY_Z_RATIO;
            const float vmax_fl = s_vmax / GANTRY_FLIP_RATIO;
            const float amax_fl = s_amax / GANTRY_FLIP_RATIO;
            const float vmax_x  = s_vmax / s_x_ratio;
            const float amax_x  = s_amax / s_x_ratio;
            const float x_cmd   = Clamp_F(s_x_target, s_x_min, s_x_max);

            Step_Trap_Profile(&s_z_ramp,  &s_z_vel_ref,  &s_z_acc_ref,  z_cmd,  vmax_z,  amax_z,  dt_s);
            Step_Trap_Profile(&s_fl_ramp, &s_fl_vel_ref, &s_fl_acc_ref, fl_cmd, vmax_fl, amax_fl, dt_s);
            if (s_x_active != 0u)
            {
                Step_Trap_Profile(&s_x_ramp, &s_x_vel_ref, &s_x_acc_ref, x_cmd, vmax_x, amax_x, dt_s);
            }

            /* 换算到电机侧目标并检查灵足 ±12.57 rad 协议边界 */
            const float m2_tgt   = Z_To_Motor(s_z_ramp);
            const float m1_tgt   = Flip_To_Motor(s_fl_ramp);
            const float m3_tgt   = (s_x_active != 0u) ? X_To_Motor(s_x_ramp) : 0.0f;
            const float w_z_m    = s_z_dir  * s_z_vel_ref  * GANTRY_Z_RATIO;
            const float a_z_m    = s_z_dir  * s_z_acc_ref  * GANTRY_Z_RATIO;
            const float w_fl_m   = s_fl_dir * s_fl_vel_ref * GANTRY_FLIP_RATIO;
            const float a_fl_m   = s_fl_dir * s_fl_acc_ref * GANTRY_FLIP_RATIO;
            const float w_x_m    = s_x_dir  * s_x_vel_ref  * s_x_ratio;
            const float a_x_m    = s_x_dir  * s_x_acc_ref  * s_x_ratio;

            if (((s_z_active != 0u) && (fabsf(m2_tgt) > GANTRY_MOTOR_POS_BOUND)) ||
                ((s_fl_active != 0u) && (fabsf(m1_tgt) > GANTRY_MOTOR_POS_BOUND)) ||
                ((s_x_active != 0u) && (fabsf(m3_tgt) > GANTRY_MOTOR_POS_BOUND)))
            {
                Enter_Fault(GANTRY_FLT_POS_BOUND);
            }
            else
            {
                /* 跟随误差 + 力矩双保险堵转保护(高敏感度,绝不暴力硬顶) */
                const float e_z   = (s_z_active != 0u)  ? fabsf(m2_tgt - s_data.Motor[GANTRY_IDX_Z].Pos)    : 0.0f;
                const float e_fl  = (s_fl_active != 0u) ? fabsf(m1_tgt - s_data.Motor[GANTRY_IDX_FLIP].Pos) : 0.0f;
                const float e_x   = (s_x_active != 0u)  ? fabsf(m3_tgt - s_data.Motor[GANTRY_IDX_X].Pos)    : 0.0f;
                const bool  st_z  = (s_z_active != 0u) &&
                                    ((e_z  > GANTRY_ERR_LIMIT_RAD) ||
                                     ((fabsf(s_data.Motor[GANTRY_IDX_Z].Torque) > GANTRY_STALL_TAU_NM) &&
                                      (fabsf(s_data.Motor[GANTRY_IDX_Z].Vel)    < GANTRY_STALL_VEL_RAD_S)));
                const bool  st_fl = (s_fl_active != 0u) &&
                                    ((e_fl > GANTRY_ERR_LIMIT_RAD) ||
                                     ((fabsf(s_data.Motor[GANTRY_IDX_FLIP].Torque) > GANTRY_STALL_TAU_NM) &&
                                      (fabsf(s_data.Motor[GANTRY_IDX_FLIP].Vel)    < GANTRY_STALL_VEL_RAD_S)));
                const bool  st_x  = (s_x_active != 0u) &&
                                    ((e_x > GANTRY_ERR_LIMIT_RAD) ||
                                     ((fabsf(s_data.Motor[GANTRY_IDX_X].Torque) > GANTRY_STALL_TAU_NM) &&
                                      (fabsf(s_data.Motor[GANTRY_IDX_X].Vel)    < GANTRY_STALL_VEL_RAD_S)));

                if (st_z)  { s_err_hold_ms[GANTRY_IDX_Z]    += dt_ms; }
                else       { s_err_hold_ms[GANTRY_IDX_Z]     = 0u; }
                if (st_fl) { s_err_hold_ms[GANTRY_IDX_FLIP] += dt_ms; }
                else       { s_err_hold_ms[GANTRY_IDX_FLIP]  = 0u; }
                if (st_x)  { s_err_hold_ms[GANTRY_IDX_X]    += dt_ms; }
                else       { s_err_hold_ms[GANTRY_IDX_X]     = 0u; }

                if (s_err_hold_ms[0] >= GANTRY_STALL_HOLD_MS)      { Enter_Fault(GANTRY_FLT_M1_FOLLOW); }
                else if (s_err_hold_ms[1] >= GANTRY_STALL_HOLD_MS) { Enter_Fault(GANTRY_FLT_M2_FOLLOW); }
                else if (s_err_hold_ms[2] >= GANTRY_STALL_HOLD_MS) { Enter_Fault(GANTRY_FLT_M3_FOLLOW); }
                else
                {
                    /* 1) 重力补偿(本体 + 显式 0~600g 负载; X 轴水平无重力项) */
                    const float t_g_z  = Calc_Z_Grav_FF();
                    const float t_g_fl = Calc_Flip_Grav_FF(s_fl_ramp);

                    /* 2) 动力补偿(等效惯量加速度前馈 + 粘滞/库仑摩擦速度前馈) */
                    float t_dyn_z  = 0.0f;
                    float t_dyn_fl = 0.0f;
                    float t_dyn_x  = 0.0f;
                    float w_cmd_z  = 0.0f;
                    float w_cmd_fl = 0.0f;
                    float w_cmd_x  = 0.0f;

                    if (s_dyn_ff_en != 0u)
                    {
                        const float j_z  = s_z_j0  + GANTRY_Z_KJ_LOAD    * s_payload_kg;
                        const float j_fl = s_fl_j0 + GANTRY_FLIP_KJ_LOAD * s_payload_kg;

                        t_dyn_z  = j_z     * a_z_m  + s_z_b  * w_z_m  + s_z_fc  * tanhf(w_z_m  / GANTRY_FRIC_VEPS_RAD_S);
                        t_dyn_fl = j_fl    * a_fl_m + s_fl_b * w_fl_m + s_fl_fc * tanhf(w_fl_m / GANTRY_FRIC_VEPS_RAD_S);
                        t_dyn_x  = s_x_j0  * a_x_m  + s_x_b  * w_x_m  + s_x_fc  * tanhf(w_x_m  / GANTRY_FRIC_VEPS_RAD_S);
                        w_cmd_z  = w_z_m;
                        w_cmd_fl = w_fl_m;
                        w_cmd_x  = w_x_m;
                    }

                    /* 3) 有界未知负载观测器(0~600g 无需称重自动补平静差,仅在无堵转时更新) */
                    if ((s_dob_en != 0u) && (!st_z) && (!st_fl))
                    {
                        const float alpha = Clamp_F(dt_s / GANTRY_DOB_TAU_S, 0.0f, 0.2f);
                        s_dob_z  = Clamp_F(s_dob_z  + alpha * (s_data.Motor[GANTRY_IDX_Z].Torque    - s_last_ff_z),
                                           GANTRY_DOB_Z_MIN_NM, GANTRY_DOB_Z_MAX_NM);
                        s_dob_fl = Clamp_F(s_dob_fl + alpha * (s_data.Motor[GANTRY_IDX_FLIP].Torque - s_last_ff_fl),
                                           -GANTRY_DOB_FL_LIMIT_NM, GANTRY_DOB_FL_LIMIT_NM);
                    }

                    const float t_ff_z  = Clamp_F(t_g_z  + t_dyn_z  + s_dob_z,  -2.5f, 3.2f);
                    const float t_ff_fl = Clamp_F(t_g_fl + t_dyn_fl + s_dob_fl, -2.0f, 2.0f);
                    const float t_ff_x  = Clamp_F(t_dyn_x, -2.5f, 2.5f);
                    s_last_ff_z  = t_ff_z;
                    s_last_ff_fl = t_ff_fl;
                    s_last_ff_x  = t_ff_x;

                    if (s_z_active != 0u)
                    {
                        s_lz[GANTRY_IDX_Z].Set_Pos(m2_tgt);
                        s_lz[GANTRY_IDX_Z].Set_W(w_cmd_z);
                        s_lz[GANTRY_IDX_Z].Set_Kp(s_z_kp);
                        s_lz[GANTRY_IDX_Z].Set_Kd(s_z_kd);
                        s_lz[GANTRY_IDX_Z].Set_T(t_ff_z);
                        if (s_lz[GANTRY_IDX_Z].Is_Send_Due()) { s_lz[GANTRY_IDX_Z].send(); }
                    }

                    if (s_fl_active != 0u)
                    {
                        s_lz[GANTRY_IDX_FLIP].Set_Pos(m1_tgt);
                        s_lz[GANTRY_IDX_FLIP].Set_W(w_cmd_fl);
                        s_lz[GANTRY_IDX_FLIP].Set_Kp(s_fl_kp);
                        s_lz[GANTRY_IDX_FLIP].Set_Kd(s_fl_kd);
                        s_lz[GANTRY_IDX_FLIP].Set_T(t_ff_fl);
                        if (s_lz[GANTRY_IDX_FLIP].Is_Send_Due()) { s_lz[GANTRY_IDX_FLIP].send(); }
                    }

                    if (s_x_active != 0u)
                    {
                        s_lz[GANTRY_IDX_X].Set_Pos(m3_tgt);
                        s_lz[GANTRY_IDX_X].Set_W(w_cmd_x);
                        s_lz[GANTRY_IDX_X].Set_Kp(s_x_kp);
                        s_lz[GANTRY_IDX_X].Set_Kd(s_x_kd);
                        s_lz[GANTRY_IDX_X].Set_T(t_ff_x);
                        if (s_lz[GANTRY_IDX_X].Is_Send_Due()) { s_lz[GANTRY_IDX_X].send(); }
                    }
                }
            }
        }
    }
    else if (s_state == GANTRY_ST_DAMP)
    {
        /* 纯重力补偿浮空/示教模式:kp=0, 仅给轻阻尼 kd + 实时角度重力前馈 G(q_now) */
        if ((s_fl_active != 0u) && !s_data.Motor[GANTRY_IDX_FLIP].Online)      { Enter_Fault(GANTRY_FLT_M2_OFF); }
        else if ((s_z_active != 0u) && !s_data.Motor[GANTRY_IDX_Z].Online)     { Enter_Fault(GANTRY_FLT_M1_OFF); }
        else if ((s_fl_active != 0u) && s_data.Motor[GANTRY_IDX_FLIP].MError)  { Enter_Fault(GANTRY_FLT_M2_ERR); }
        else if ((s_z_active != 0u) && s_data.Motor[GANTRY_IDX_Z].MError)      { Enter_Fault(GANTRY_FLT_M1_ERR); }
        else if ((s_x_active != 0u) && !s_data.Motor[GANTRY_IDX_X].Online)     { Enter_Fault(GANTRY_FLT_M3_OFF); }
        else if ((s_x_active != 0u) && s_data.Motor[GANTRY_IDX_X].MError)      { Enter_Fault(GANTRY_FLT_M3_ERR); }
        else
        {
            const float t_ff_z  = Calc_Z_Grav_FF();
            const float t_ff_fl = Calc_Flip_Grav_FF(s_data.Flip_Pos);

            Latch_Targets_To_Current();
            s_last_ff_z  = t_ff_z;
            s_last_ff_fl = t_ff_fl;
            s_last_ff_x  = 0.0f;

            s_lz[GANTRY_IDX_Z].Set_Pos(s_data.Motor[GANTRY_IDX_Z].Pos);
            s_lz[GANTRY_IDX_Z].Set_W(0.0f);
            s_lz[GANTRY_IDX_Z].Set_Kp(0.0f);
            s_lz[GANTRY_IDX_Z].Set_Kd(s_damp_z_kd);
            s_lz[GANTRY_IDX_Z].Set_T(t_ff_z);

            s_lz[GANTRY_IDX_FLIP].Set_Pos(s_data.Motor[GANTRY_IDX_FLIP].Pos);
            s_lz[GANTRY_IDX_FLIP].Set_W(0.0f);
            s_lz[GANTRY_IDX_FLIP].Set_Kp(0.0f);
            s_lz[GANTRY_IDX_FLIP].Set_Kd(s_damp_fl_kd);
            s_lz[GANTRY_IDX_FLIP].Set_T(t_ff_fl);

            if (s_lz[GANTRY_IDX_Z].Is_Send_Due())    { s_lz[GANTRY_IDX_Z].send(); }
            if (s_lz[GANTRY_IDX_FLIP].Is_Send_Due()) { s_lz[GANTRY_IDX_FLIP].send(); }

            if (s_x_active != 0u)
            {
                s_lz[GANTRY_IDX_X].Set_Pos(s_data.Motor[GANTRY_IDX_X].Pos);
                s_lz[GANTRY_IDX_X].Set_W(0.0f);
                s_lz[GANTRY_IDX_X].Set_Kp(0.0f);
                s_lz[GANTRY_IDX_X].Set_Kd(s_damp_x_kd);
                s_lz[GANTRY_IDX_X].Set_T(0.0f);
                if (s_lz[GANTRY_IDX_X].Is_Send_Due()) { s_lz[GANTRY_IDX_X].send(); }
            }
        }
    }
    else
    {
        /* OFF / FAULT 态持续跟踪实际位置,确保下次使能无跳变 */
        Latch_Targets_To_Current();
    }

    s_data.State           = (uint8_t)s_state;
    s_data.Fault           = (uint8_t)s_fault;
    s_data.Demo_Step       = s_demo_step;
    s_data.Interlock_Flags = interlock;
    s_data.Z_Target        = s_z_target;
    s_data.Z_Ramp          = s_z_ramp;
    s_data.Flip_Target     = s_fl_target;
    s_data.Flip_Ramp       = s_fl_ramp;
    s_data.Payload_Kg      = s_payload_kg;
    s_data.Z_FF_Total      = s_last_ff_z;
    s_data.Flip_FF_Total   = s_last_ff_fl;
    s_data.Z_DOB_Est       = s_dob_z;
    s_data.Flip_DOB_Est    = s_dob_fl;
    s_data.Dyn_FF_En       = s_dyn_ff_en;
    s_data.DOB_En          = s_dob_en;
    s_data.X_Active        = s_x_active;
    s_data.X_Target        = s_x_target;
    s_data.X_Ramp          = s_x_ramp;
    s_data.X_FF_Total      = s_last_ff_x;
    s_data.Z_Pos_M         = s_data.Z_Pos * GANTRY_Z_M_PER_RAD;
    s_data.X_Pos_M         = s_data.X_Pos * GANTRY_X_M_PER_RAD;

    memcpy((void *)&g_gantry_diag, &s_data, sizeof(s_data));

    /* 发布米制坐标反馈到 msg_center(供 robot_task / 上位机转发使用) */
    {
        Gantry_Coord_Feedback_t fb;
        fb.state        = s_data.State;
        fb.fault        = s_data.Fault;
        fb.interlock    = s_data.Interlock_Flags;
        fb.online_mask  = (uint8_t)((s_data.Motor[0].Online ? 1u : 0u) |
                                    (s_data.Motor[1].Online ? 2u : 0u) |
                                    (s_data.Motor[2].Online ? 4u : 0u));
        fb.z_m          = s_data.Z_Pos_M;
        fb.flip_rad     = s_data.Flip_Pos;
        fb.x_m          = s_data.X_Pos_M;
        fb.z_tgt_m      = s_z_target * GANTRY_Z_M_PER_RAD;
        fb.flip_tgt_rad = s_fl_target;
        fb.x_tgt_m      = s_x_target * GANTRY_X_M_PER_RAD;
        fb.payload_kg   = s_payload_kg;
        fb.z_dob_nm     = s_dob_z;
        fb.flip_dob_nm  = s_dob_fl;
        Msg_Publish(MSG_TOPIC_GANTRY_FB, &fb, sizeof(fb));
    }

    /* ⑤ 2 Hz 向 UART7(921600) 输出诊断文本 */
    if ((uint32_t)(now - s_last_print_ms) >= GANTRY_PRINT_PERIOD_MS)
    {
        s_last_print_ms = now;
        Gantry_Send_Text();
    }
}

const Gantry_Data_t *Gantry_Get(void)
{
    return &s_data;
}

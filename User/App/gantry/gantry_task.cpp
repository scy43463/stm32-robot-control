//
// gantry_task.cpp — 龙门架夹爪控制(FDCAN3: M1=Z轴升降 1:2, M2=夹爪翻转 2:1)
// 说明 / 用法 / 坑 见同目录 gantry_task.md
//

#include "gantry_task.h"

#include "bsp_fdcan.h"
#include "bsp_timestamp.h"
#include "dev_remote.h"
#include "motor_LZ.h"
#include "msg_center.h"
#include "relay/relay_task.h"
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
static float    s_x_want    = 0.0f;   /* 最近一次要求去的 X 目标(机构侧 rad): 回零结束后恢复 */
static uint32_t s_x_home_start_ms = 0u;   /* 回零开始时刻(超时兜底用) */
static float    s_x_home_travel = 0.0f;   /* 回零以来累计位移(机构 rad) */
static uint8_t  s_x_homing  = 0u;   /* 0=未回零 1=正在回零 2=本次上电已回零 */
static uint32_t s_x_home_ms = 0u;
static float    s_x_home_last_pos = 0.0f;
static uint32_t s_x_home_done_ms = 0u;   /* 回零完成时刻(宽限期用) */   /* 上一拍的 X 电机位置(判"还动不动") */   /* 顶到限位的持续计时 */
static float    s_zero_pos[GANTRY_MOTOR_N]    = { 0.0f };

static uint32_t s_can3_rx_all     = 0u;
static uint32_t s_can3_heal_ms     = 0u;   /* CAN3 自愈检查计时 */
static uint32_t s_can3_rx_last     = 0u;   /* 上一轮检查时的收帧数 */
static uint32_t s_can3_rx_bad     = 0u;
static uint32_t s_can3_unknown_id = 0u;
static uint32_t s_can3_heal_cnt   = 0u;   /* CAN3 自愈重启次数(诊断) */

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
static float s_z_vmax      = GANTRY_Z_VMAX_DEFAULT;
static float s_z_amax      = GANTRY_Z_AMAX_DEFAULT;
static float s_x_vmax      = GANTRY_X_VMAX_DEFAULT;
static float s_x_amax      = GANTRY_X_AMAX_DEFAULT;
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

/* 底座 X 轴 S 曲线平滑: 梯形规划输出再做滑动平均(等效加加速度限制),
   起停加速度不再阶跃, 避免底座起步/刹停把机械臂和箱子顿弹 */
static float          s_xs_pos[GANTRY_X_SMOOTH_N];
static float          s_xs_vel[GANTRY_X_SMOOTH_N];
static float          s_xs_acc[GANTRY_X_SMOOTH_N];
static float          s_xs_sum_p    = 0.0f;
static float          s_xs_sum_v    = 0.0f;
static float          s_xs_sum_a    = 0.0f;
static uint16_t       s_xs_idx      = 0u;
static bool           s_xs_valid    = false;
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

/* 一键自动抓取/放下序列状态机 + 遥控器双拨杆组合识别 */
static uint8_t  s_auto_step    = 0u;    /* 0=空闲, 1~3=抓取(就位/夹紧/抬升), 10~11=放下(降落/松开) */
static uint32_t s_auto_t0_ms   = 0u;
static uint8_t  s_rc_prev_l    = 0u;
static uint8_t  s_rc_prev_r    = 0u;
static uint32_t s_rc_since_ms  = 0u;
static bool     s_rc_fired     = false;

static uint32_t s_last_task_ms  = 0u;
static uint32_t s_last_ping_ms  = 0u;
static uint32_t s_last_print_ms = 0u;
static uint32_t s_last_rm_ms    = 0u;
static uint8_t  s_cfg_done[GANTRY_MOTOR_N] = { 0u, 0u, 0u };  /* 电机上线后只配一次 */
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
                              float __tgt, float __vmax, float __amax, float __dt);

static void X_Smooth_Reset(float __x)
{
    uint16_t k;
    for (k = 0u; k < GANTRY_X_SMOOTH_N; k++)
    {
        s_xs_pos[k] = __x;
        s_xs_vel[k] = 0.0f;
        s_xs_acc[k] = 0.0f;
    }
    s_xs_sum_p = __x * (float)GANTRY_X_SMOOTH_N;
    s_xs_sum_v = 0.0f;
    s_xs_sum_a = 0.0f;
    s_xs_idx   = 0u;
    s_xs_valid = true;
}

static void X_Smooth_Push(float __x, float __v, float __a, float *__xo, float *__vo, float *__ao)
{
    uint16_t k;
    s_xs_sum_p += __x - s_xs_pos[s_xs_idx];
    s_xs_sum_v += __v - s_xs_vel[s_xs_idx];
    s_xs_sum_a += __a - s_xs_acc[s_xs_idx];
    s_xs_pos[s_xs_idx] = __x;
    s_xs_vel[s_xs_idx] = __v;
    s_xs_acc[s_xs_idx] = __a;
    s_xs_idx++;
    if (s_xs_idx >= GANTRY_X_SMOOTH_N)
    {
        /* 每绕一圈重算一次和, 防浮点增量累积漂移 */
        s_xs_idx   = 0u;
        s_xs_sum_p = 0.0f; s_xs_sum_v = 0.0f; s_xs_sum_a = 0.0f;
        for (k = 0u; k < GANTRY_X_SMOOTH_N; k++)
        {
            s_xs_sum_p += s_xs_pos[k];
            s_xs_sum_v += s_xs_vel[k];
            s_xs_sum_a += s_xs_acc[k];
        }
    }
    *__xo = s_xs_sum_p / (float)GANTRY_X_SMOOTH_N;
    *__vo = s_xs_sum_v / (float)GANTRY_X_SMOOTH_N;
    *__ao = s_xs_sum_a / (float)GANTRY_X_SMOOTH_N;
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
    s_auto_step = 0u;
    for (i = 0u; i < GANTRY_MOTOR_N; i++)
    {
        if (!s_data.Motor[i].Online) { continue; }   /* ★ 不给离线轴发帧: 无 ACK 会把总线 bus-off */
        s_lz[i].lose();
    }
}

static void Latch_Targets_To_Current(void);

static bool Ensure_Hold_For_Auto(void)
{
    uint8_t i;
    if (!s_data.Motor[GANTRY_IDX_Z].Online    || !s_zero_valid[GANTRY_IDX_Z] ||
        !s_data.Motor[GANTRY_IDX_FLIP].Online || !s_zero_valid[GANTRY_IDX_FLIP] ||
        (s_data.Motor[GANTRY_IDX_Z].MError != 0u) ||
        (s_data.Motor[GANTRY_IDX_FLIP].MError != 0u))
    {
        return false;
    }

    /* 实车遥控恢复:若之前因短暂断电/掉线锁存了 FAULT,但此刻 M1/M2 均已重新在线且无驱动器报错,允许双拨杆自动清故障恢复 */
    if (s_state == GANTRY_ST_FAULT)
    {
        s_fault = GANTRY_FLT_NONE;
        s_state = GANTRY_ST_OFF;
    }

    if ((s_state != GANTRY_ST_HOLD) || (s_z_active == 0u) || (s_fl_active == 0u))
    {
        const bool was_hold = (s_state == GANTRY_ST_HOLD);
        const uint8_t need[GANTRY_MOTOR_N] = {
            (uint8_t)((!was_hold || (s_z_active == 0u))  ? 1u : 0u),
            (uint8_t)((!was_hold || (s_fl_active == 0u)) ? 1u : 0u),
            (uint8_t)((!was_hold && s_data.Motor[GANTRY_IDX_X].Online && s_zero_valid[GANTRY_IDX_X]) ? 1u : 0u)
        };
        if (!was_hold)
        {
            Latch_Targets_To_Current();
        }
        else
        {
            /* 已在 HOLD(如机械臂先动了底座 X): 只锁新接入的 Z/Flip, 不打断 M3 底座当前目标 */
            if (need[GANTRY_IDX_Z] != 0u)
            {
                s_z_target = s_data.Z_Pos; s_z_ramp = s_data.Z_Pos;
                s_z_vel_ref = 0.0f; s_z_acc_ref = 0.0f; s_dob_z = 0.0f;
            }
            if (need[GANTRY_IDX_FLIP] != 0u)
            {
                s_fl_target = s_data.Flip_Pos; s_fl_ramp = s_data.Flip_Pos;
                s_fl_vel_ref = 0.0f; s_fl_acc_ref = 0.0f; s_dob_fl = 0.0f;
            }
        }
        s_z_active  = 1u;
        s_fl_active = 1u;
        if (need[GANTRY_IDX_X] != 0u) { s_x_active = 1u; }
        for (i = 0u; i < GANTRY_MOTOR_N; i++)
        {
            if ((need[i] == 0u) || (!s_data.Motor[i].Online)) { continue; }   /* ★ 未上线的轴绝不发单播帧(会把总线 bus-off) */
            s_err_hold_ms[i] = 0u;
            s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
            s_lz[i].enable();
        }
        s_state = GANTRY_ST_HOLD;
    }
    return true;
}

static bool Start_Auto_Pick(uint32_t __now)
{
    if (!Ensure_Hold_For_Auto()) { return false; }
    s_raw_bypass = false;
    s_demo_step  = 0u;
    s_payload_kg = GANTRY_PAYLOAD_MAX_KG;
    s_dyn_ff_en  = 1u;
    s_dob_en     = 1u;
    Relay_Set(RELAY_OUT_PE9, false);
    s_z_target   = Clamp_F(GANTRY_PICK_Z_RAD,  s_z_min,  s_z_max);
    s_fl_target  = Clamp_F(GANTRY_PICK_FL_RAD, s_fl_min, s_fl_max);
    s_auto_t0_ms = __now;
    s_auto_step  = 1u;
    return true;
}

static bool Start_Auto_Place(uint32_t __now)
{
    if (!Ensure_Hold_For_Auto()) { return false; }
    s_raw_bypass = false;
    s_demo_step  = 0u;
    s_z_target   = Clamp_F(GANTRY_DROP_Z_RAD,  s_z_min,  s_z_max);
    s_fl_target  = Clamp_F(GANTRY_PICK_FL_RAD, s_fl_min, s_fl_max);
    s_auto_t0_ms = __now;
    s_auto_step  = 10u;
    return true;
}

static void Process_Rc_Combo(uint32_t __now)
{
#if GANTRY_RC_COMBO_ENABLE
    const Remote_Data_t *rc = Remote_Get();
    uint8_t l = 0u;
    uint8_t r = 0u;

    /* 掉线时直接返回: 否则掉线一帧 l/r 变 0 会重置 s_rc_fired, 恢复后反复误触发抓/放 */
    if ((rc == nullptr) || (!Remote_Is_Online()))
    {
        return;
    }
    r = rc->Switch[0];  /* 右拨杆 S1 */
    l = rc->Switch[1];  /* 左拨杆 S2 */

    if ((l != s_rc_prev_l) || (r != s_rc_prev_r))
    {
        s_rc_prev_l   = l;
        s_rc_prev_r   = r;
        s_rc_since_ms = __now;
        s_rc_fired    = false;
    }

    if (!s_rc_fired && (s_auto_step == 0u) && ((uint32_t)(__now - s_rc_since_ms) >= GANTRY_RC_HOLD_MS))
    {
        if ((l == GANTRY_RC_PICK_L) && (r == GANTRY_RC_PICK_R))
        {
            s_rc_fired = true;
            (void)Start_Auto_Pick(__now);
        }
        else if ((l == GANTRY_RC_PLACE_L) && (r == GANTRY_RC_PLACE_R))
        {
            s_rc_fired = true;
            (void)Start_Auto_Place(__now);
        }
    }
#else
    (void)__now;
#endif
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
    s_xs_valid   = false;
    s_dob_z      = 0.0f;
    s_dob_fl     = 0.0f;
    s_last_ff_z  = Calc_Z_Grav_FF();
    s_last_ff_fl = Calc_Flip_Grav_FF(s_data.Flip_Pos);
    s_last_ff_x  = 0.0f;
}

/* ============================================================================
 * 三、FDCAN3 接收回调(中断里只搬运 + 分发,不阻塞)
 * ========================================================================== */

/* 关闭 CAN3 自动重发(DAR=1). 必须在 CCE=1 时写, 否则无效. */
static void Gantry_Can3_Disable_Retransmit(void)
{
    FDCAN_GlobalTypeDef *f = hfdcan3.Instance;
    uint32_t to = 0u;

    f->CCCR |= FDCAN_CCCR_INIT;                 /* 停止总线, 允许配置 */
    while (((f->CCCR & FDCAN_CCCR_INIT) == 0u) && (to++ < 10000u)) { }
    f->CCCR |= FDCAN_CCCR_CCE;                  /* 配置使能 */
    f->CCCR |= FDCAN_CCCR_DAR;                  /* ★ 关闭自动重发 */
    f->CCCR &= ~FDCAN_CCCR_CCE;
    f->CCCR &= ~FDCAN_CCCR_INIT;                /* 恢复运行 */
    while (((f->CCCR & FDCAN_CCCR_INIT) != 0u) && (to++ < 20000u)) { }
}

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
                /* ★ X 轴只要**在线**就算激活, 不要拿 zero_valid 当前提:
                       它是"回零完成"才置位的, 而回零又只在进 HOLD 后才启动 ->
                       上电后 X 永远激活不了、也就永远不会回零 -> 底座一动不动.
                       激活后下面的 GANTRY_X_HOME 分支会立刻把它拉去回零. */
                    s_x_active  = (s_data.Motor[GANTRY_IDX_X].Online) ? 1u : 0u;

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
#if GANTRY_X_HOME_ENABLE
                    /* 本次上电还没回过零 -> 进 HOLD 后先回零(撞车尾限位) */
                    if ((s_x_active != 0u) && (s_x_homing != 2u))
                    {
                        s_x_homing  = 1u;
                        s_x_home_ms = 0u;
                            s_x_home_last_pos = s_data.Motor[GANTRY_IDX_X].Pos;
                            s_x_target = s_data.X_Pos;
                    }
#endif
                    for (i = 0u; i < GANTRY_MOTOR_N; i++)
                    {
                        if ((act[i] == 0u) || (!s_data.Motor[i].Online)) { continue; }   /* ★ 未上线的轴绝不发单播帧(会把总线 bus-off) */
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
            /* 注意: 不清 s_x_homing —— 每上电只回零一次, 否则每次 ENABLE 都会
               把目标吃掉、底座原地重回零(实测抓取时底座走不到 289 mm) */
            s_x_home_ms  = 0u;
            s_demo_step  = 0u;
            s_auto_step  = 0u;
            s_raw_bypass = false;
            Latch_Targets_To_Current();
            for (i = 0u; i < GANTRY_MOTOR_N; i++)
            {
#if GANTRY_FLIP_NEVER_LIMP
                if (i == GANTRY_IDX_FLIP) { continue; } /* M2 翻转轴永不泄力,防夹爪下落卡住 */
#endif
                if (!s_data.Motor[i].Online) { continue; }   /* ★ 离线轴不发帧 */
                s_lz[i].lose();
            }
            break;

        case GANTRY_CMD_CLEAR_FLT:
            s_fault      = GANTRY_FLT_NONE;
            s_state      = GANTRY_ST_OFF;
            s_demo_step  = 0u;
            s_auto_step  = 0u;
            s_raw_bypass = false;
            for (i = 0u; i < GANTRY_MOTOR_N; i++)
            {
                s_err_hold_ms[i] = 0u;
                if (!s_data.Motor[i].Online) { continue; }   /* ★ 离线轴不发帧 */
                s_lz[i].lose();
            }
            break;

        case GANTRY_CMD_SET_Z:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = false;
                s_demo_step  = 0u;
                s_auto_step  = 0u;
                s_z_target   = Clamp_F(p0, s_z_min, s_z_max);
            }
            break;

        case GANTRY_CMD_SET_FLIP:
            if (s_state != GANTRY_ST_HOLD) { rc = 3u; }
            else
            {
                s_raw_bypass = false;
                s_demo_step  = 0u;
                s_auto_step  = 0u;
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
            if (p3 > 0.05f) { s_z_vmax = Clamp_F(p3, 0.05f, 30.0f); s_vmax = Clamp_F(p3, 0.05f, 16.0f); }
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
                /* ★ X 轴只要**在线**就算激活, 不要拿 zero_valid 当前提:
                       它是"回零完成"才置位的, 而回零又只在进 HOLD 后才启动 ->
                       上电后 X 永远激活不了、也就永远不会回零 -> 底座一动不动.
                       激活后下面的 GANTRY_X_HOME 分支会立刻把它拉去回零. */
                    s_x_active  = (s_data.Motor[GANTRY_IDX_X].Online) ? 1u : 0u;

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
                        if ((act[i] == 0u) || (!s_data.Motor[i].Online)) { continue; }   /* ★ 未上线的轴绝不发单播帧(会把总线 bus-off) */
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
            if (p1 > 0.1f) { s_z_amax = Clamp_F(p1, 0.5f, 150.0f); s_amax = Clamp_F(p1, 0.5f, 70.0f); }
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
                s_x_want     = Clamp_F(p0, s_x_min, s_x_max);
                if (s_x_homing == 2u) { s_x_target = s_x_want; }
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
            s_xs_valid   = false;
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
                /* ★ 不要向不存在的 ID 发帧: 无 ACK + AutoRetransmission 直接把总线打成 bus-off.
                   要扫描 ID 请在断开其它节点、或关掉 AutoRetransmission 的前提下进行. */
                (void)id0; (void)id1;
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

        case GANTRY_CMD_SET_GRIPPER:
            Relay_Set(RELAY_OUT_PE9, (p0 >= 0.5f));
            break;

        case GANTRY_CMD_AUTO_PICK:
            if (!Start_Auto_Pick((uint32_t)Timestamp_Get_Ms())) { rc = 2u; }
            break;

        case GANTRY_CMD_AUTO_PLACE:
            if (!Start_Auto_Place((uint32_t)Timestamp_Get_Ms())) { rc = 2u; }
            break;

        case GANTRY_CMD_STAIR_STOW:
            if (!Ensure_Hold_For_Auto()) { rc = 2u; }
            else
            {
                s_raw_bypass = false;
                s_demo_step  = 0u;
                s_auto_step  = 0u;
                s_z_target   = Clamp_F(GANTRY_STAIR_STOW_Z_RAD,  s_z_min,  s_z_max);
                s_fl_target  = Clamp_F(GANTRY_STAIR_STOW_FL_RAD, s_fl_min, s_fl_max);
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
    /* ★★ 关键: 把 FDCAN3 设为"单次发送, 不重发"(CCCR.DAR = 1).
       原因: fdcan.c 里 AutoRetransmission = ENABLE, 一帧没人 ACK 就被硬件无限重发,
       TEC 每次 +8, 累到 256 就把整条总线打进 bus-off(实测上电几百毫秒就挂).
       甄定不存在的 ID(如 Z 轴 ID1)时, 这会让一帧丢失而不是把总线拖死.
       代价: 丢帧不重发(控制帧 200 Hz 下可接受). 这里只改运行时寄存器,
       没有动 Core/Src/fdcan.c. */
    /* ★★ 修正: DAR 位只有在 CCCR.CCE=1(配置模式)时才能写入.
       之前直接 |= DAR 被硬件忽略(实测 CCCR 里 DAR 始终是 0) -> 自动重发一直开着,
       给不存在的电机发一帧就被无限重发 -> TEC 累加 -> bus-off -> 总线锁死.
       正确顺序: 进 INIT+CCE -> 改 DAR -> 退 CCE -> 退 INIT. */
    Gantry_Can3_Disable_Retransmit();

    for (i = 0u; i < GANTRY_MOTOR_N; i++)
    {
        const uint16_t cid = (uint16_t)(GANTRY_MOTOR_ID_BASE + i);
        s_rx_ms[i]         = 0u;
        s_rx_cnt[i]        = 0u;
        s_err_hold_ms[i]   = 0u;
        s_zero_valid[i]    = false;
        s_zero_pos[i]      = 0.0f;
        s_data.Motor[i].Can_Id = (uint8_t)cid;

        /* ★★ CAN3 总线上不能给"不存在的 ID"发任何帧 ★★
           LZ 的 make_frame_id() 最低字节就是**目标电机 ID**(不是广播),
           而 FDCAN3 开了 AutoRetransmission: 一帧没人 ACK 就被硬件无限重发,
           TEC 每次 +8, 累到 256 就把整条总线打进 bus-off.
           实测: 上电后收帧 633 就此停住, CCCR.INIT=1, 三轴全部离线
           (底座不动 / 夹爪不动 / Z 轴 RxCnt=0 都是这个原因).
           Z 轴(ID1) 现在就是"不存在", 所以初始化阶段一帧都不发:
           电机上电默认就自己上报, 等收到它的帧(Online)之后,
           再由下面的周期块发 active_recv / set_run_mode(那时它肯定会 ACK). */
        s_lz[i].Init(&hfdcan3, cid, MOTOR_LZ_05, motor_pos, Motor_Control_Freq_200HZ);
        /* ★ 发完 active_recv 再说: 这个帧必须发(电机收到才开始主动上报),
           但 Z 轴(ID1)现在可能不存在 -> 节点不 ACK. */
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

    /* ★ CAN3 自愈: 卡在 INIT(bus-off 或总线无应答)超过 1 秒就重新初始化一次,
       不再需要人工断电. 计数在 g_gantry_diag / s_can3_heal_cnt 里可看. */
    if ((hfdcan3.Instance->CCCR & FDCAN_CCCR_INIT) != 0u)
    {
        if (s_can3_heal_ms == 0u) { s_can3_heal_ms = now; }
        else if ((uint32_t)(now - s_can3_heal_ms) >= 1000u)
        {
            s_can3_heal_ms = 0u;
            s_can3_heal_cnt++;
            bsp_can_init(&hfdcan3, Gantry_Can3_Callback);
            Gantry_Can3_Disable_Retransmit();
        }
    }
    else
    {
        s_can3_heal_ms = 0u;
    }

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
            if (i == GANTRY_IDX_FLIP) { s_zero_pos[i] = 0.0f; s_zero_valid[i] = true; }
            else
#endif
#if GANTRY_X_ZERO_FIXED
            if (i == GANTRY_IDX_X) { s_zero_pos[i] = GANTRY_X_ZERO_OFFSET_RAD; s_zero_valid[i] = true; }
            else
#endif
            if (i == GANTRY_IDX_Z)
            {
                /* ★ M1(Z轴)只在 m->Pos > 1.20 rad(抬 21.36cm 会逼近 +12.20 边界)时置零,
                   且绝不盲写 s_zero_pos=0: 发 lose()+zero() 后等回帧确认, 始终按实测 m->Pos 锁零点,
                   防止零点偏负导致多走行程撞顶部机械死点 */
                static uint8_t  s_z_zero_sent = 0u;
                static uint32_t s_z_zero_ms   = 0u;
                if ((m->Pos > 1.20f) && (s_z_zero_sent == 0u))
                {
                    s_lz[GANTRY_IDX_Z].lose();
                    s_lz[GANTRY_IDX_Z].zero();
                    s_z_zero_sent = 1u;
                    s_z_zero_ms   = now;
                }
                else if ((s_z_zero_sent != 0u) && (fabsf(m->Pos) > 0.25f) && ((uint32_t)(now - s_z_zero_ms) < 200u))
                {
                    /* 等电机回帧刷新到 0 附近 */
                }
                else
                {
                    s_zero_pos[i]   = m->Pos;
                    s_zero_valid[i] = true;
                }
            }
            else
            {
                s_zero_pos[i]   = m->Pos;
                s_zero_valid[i] = true;
            }
        }
        m->Zero_Pos = s_zero_pos[i];
    }

    s_data.Z_Pos    = s_zero_valid[GANTRY_IDX_Z]    ? Motor_To_Z(s_data.Motor[GANTRY_IDX_Z].Pos)       : 0.0f;
    s_data.Flip_Pos = s_zero_valid[GANTRY_IDX_FLIP] ? Motor_To_Flip(s_data.Motor[GANTRY_IDX_FLIP].Pos) : 0.0f;
    s_data.X_Pos    = s_zero_valid[GANTRY_IDX_X]    ? Motor_To_X(s_data.Motor[GANTRY_IDX_X].Pos)       : 0.0f;

    /* ② 处理 SWD 在线命令 + 遥控器双拨杆组合 + msg_center 米制坐标话题 */
    Process_Lab_Cmd();
    Process_Rc_Combo(now);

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
                for (i = 0u; i < GANTRY_MOTOR_N; i++)
                {
                    s_err_hold_ms[i] = 0u;
                    if (!s_data.Motor[i].Online) { continue; }   /* ★ 离线轴不发帧 */
                    s_lz[i].lose();
                }
            }
            else if (c.mode == 0u)
            {
                s_state = GANTRY_ST_OFF;
                for (i = 0u; i < GANTRY_MOTOR_N; i++)
                {
                    if (!s_data.Motor[i].Online) { continue; }   /* ★ 离线轴不发帧 */
                    s_lz[i].lose();
                }
            }
            else if (c.mode == 1u || c.mode == 2u)
            {
                /* 若仅是底座 X 轴联动指令且 M3 正常在线，自动清除因 M1 掉线遗留的 FAULT */
                if ((s_state == GANTRY_ST_FAULT) && (flg == 0x04u) &&
                    s_data.Motor[GANTRY_IDX_X].Online && (s_data.Motor[GANTRY_IDX_X].MError == 0u))
                {
                    s_fault = GANTRY_FLT_NONE;
                    s_state = GANTRY_ST_OFF;
                }
                if (s_state != GANTRY_ST_FAULT)
                {
                const Gantry_State_e want = (c.mode == 2u) ? GANTRY_ST_DAMP : GANTRY_ST_HOLD;
                if (s_state != want)
                {
                    s_z_active  = (s_data.Motor[GANTRY_IDX_Z].Online    && s_zero_valid[GANTRY_IDX_Z])    ? 1u : 0u;
                    s_fl_active = (s_data.Motor[GANTRY_IDX_FLIP].Online && s_zero_valid[GANTRY_IDX_FLIP]) ? 1u : 0u;
                    /* ★ X 轴只要**在线**就算激活, 不要拿 zero_valid 当前提:
                       它是"回零完成"才置位的, 而回零又只在进 HOLD 后才启动 ->
                       上电后 X 永远激活不了、也就永远不会回零 -> 底座一动不动.
                       激活后下面的 GANTRY_X_HOME 分支会立刻把它拉去回零. */
                    s_x_active  = (s_data.Motor[GANTRY_IDX_X].Online) ? 1u : 0u;
                    if ((s_z_active != 0u) || (s_fl_active != 0u) || (s_x_active != 0u))
                    {
                        const uint8_t act[GANTRY_MOTOR_N] = { s_z_active, s_fl_active, s_x_active };
                        Latch_Targets_To_Current();
#if GANTRY_X_HOME_ENABLE
                        /* 每次进 HOLD 且本次上电还没回过零 -> 先回零, 再接受正常目标 */
                        if ((s_x_active != 0u) && (s_x_homing != 2u))
                        {
                            s_x_homing  = 1u;
                            s_x_home_ms = 0u;
                            s_x_home_travel = 0.0f;
                            s_x_home_start_ms = now;
                            s_x_home_last_pos = s_data.Motor[GANTRY_IDX_X].Pos;
                            s_x_target = s_data.X_Pos;
                        }
#endif
                        for (i = 0u; i < GANTRY_MOTOR_N; i++)
                        {
                            if ((act[i] == 0u) || (!s_data.Motor[i].Online)) { continue; }   /* ★ 未上线的轴绝不发单播帧(会把总线 bus-off) */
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
                    s_auto_step  = 0u;

                    /* 若之前仅由底座 X 进入 HOLD, 现收到 Z/Flip 目标(如上楼梯收起夹爪), 补激活 M1/M2 */
                    if ((flg & 0x01u) && (s_z_active == 0u) && s_data.Motor[GANTRY_IDX_Z].Online && s_zero_valid[GANTRY_IDX_Z])
                    {
                        s_z_active = 1u;
                        s_z_target = s_data.Z_Pos; s_z_ramp = s_data.Z_Pos;
                        s_z_vel_ref = 0.0f; s_z_acc_ref = 0.0f; s_dob_z = 0.0f;
                        s_err_hold_ms[GANTRY_IDX_Z] = 0u;
                        s_lz[GANTRY_IDX_Z].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                        s_lz[GANTRY_IDX_Z].enable();
                    }
                    if ((flg & 0x02u) && (s_fl_active == 0u) && s_data.Motor[GANTRY_IDX_FLIP].Online && s_zero_valid[GANTRY_IDX_FLIP])
                    {
                        s_fl_active = 1u;
                        s_fl_target = s_data.Flip_Pos; s_fl_ramp = s_data.Flip_Pos;
                        s_fl_vel_ref = 0.0f; s_fl_acc_ref = 0.0f; s_dob_fl = 0.0f;
                        s_err_hold_ms[GANTRY_IDX_FLIP] = 0u;
                        s_lz[GANTRY_IDX_FLIP].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                        s_lz[GANTRY_IDX_FLIP].enable();
                    }

                    /* ★ 补启动回零: 不靠"进 HOLD 那一瞬间", 只要在 HOLD 且还没回过零就启动.
                       (原来只在状态切换那一次启动; 若那时 X 还没上线,
                        回零永远不会开始 -> 目标永远不跟随 -> 底座不动。) */
#if GANTRY_X_HOME_ENABLE
                    if ((s_x_active != 0u) && (s_x_homing == 0u))
                    {
                        s_x_homing  = 1u;
                        s_x_home_ms = 0u;
                        s_x_home_travel = 0.0f;
                        s_x_home_last_pos = s_data.Motor[GANTRY_IDX_X].Pos;
                        s_x_target = s_data.X_Pos;
                    }
#endif
                    if ((flg & 0x01u) && (s_z_active != 0u))  { s_z_target   = Clamp_F(c.z_m / GANTRY_Z_M_PER_RAD, s_z_min, s_z_max); }
                    if ((flg & 0x02u) && (s_fl_active != 0u)) { s_fl_target  = Clamp_F(c.flip_rad, s_fl_min, s_fl_max); }
                    if ((flg & 0x04u) && (s_x_active != 0u))
                    {
                        s_x_want   = Clamp_F(c.x_m / GANTRY_X_M_PER_RAD, s_x_min, s_x_max);
                        if (s_x_homing == 2u) { s_x_target = s_x_want; }
                    }
                    if ((flg & 0x08u) && (c.payload_kg >= 0.0f)) { s_payload_kg = Clamp_F(c.payload_kg, 0.0f, GANTRY_PAYLOAD_MAX_KG); }
                }
                else if (s_state == GANTRY_ST_DAMP)
                {
                    if ((flg & 0x08u) && (c.payload_kg >= 0.0f)) { s_payload_kg = Clamp_F(c.payload_kg, 0.0f, GANTRY_PAYLOAD_MAX_KG); }
                }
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
            if (!s_data.Motor[i].Online) { continue; }   /* 没上线就不发任何单播帧 */

            /* ★ 首次上线: 补发"开主动上报" + 设运行模式 */
            if (s_cfg_done[i] == 0u)
            {
                s_cfg_done[i] = 1u;
                s_lz[i].active_recv(1u);
                s_lz[i].Clear_RunModeValid();
                s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
            }
            else if ((!s_data.Motor[i].Run_Mode_Ok) ||
                     (s_data.Motor[i].Run_Mode != (uint8_t)MOTOR_LZ_RUNMODE_MOTION))
            {
                s_lz[i].Clear_RunModeValid();
                s_lz[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
            }
        }
    }

#if GANTRY_X_HOME_ENABLE && GANTRY_X_AUTO_HOME_AT_BOOT
    /* 上电 M3 首次上线并完成模式配置后, 立即自动执行底座回零并停在待命位(8 mm),
       不等首次抓取命令才回零(避免首次抓取等待底座回零超时). 仅执行一次, 不影响手动 DISABLE 示教. */
    {
        static uint8_t s_x_boot_home_done = 0u;
        if ((s_x_boot_home_done == 0u) &&
            (s_state == GANTRY_ST_OFF) &&
            (s_x_homing == 0u) &&
            s_data.Motor[GANTRY_IDX_X].Online &&
            (s_cfg_done[GANTRY_IDX_X] != 0u))
        {
            s_x_boot_home_done = 1u;
            s_x_active         = 1u;
            Latch_Targets_To_Current();
            s_x_want           = Clamp_F(GANTRY_X_BOOT_PARK_M / GANTRY_X_M_PER_RAD, s_x_min, s_x_max);
            s_x_homing         = 1u;
            s_x_home_ms        = 0u;
            s_x_home_travel    = 0.0f;
            s_x_home_start_ms  = now;
            s_x_home_last_pos  = s_data.Motor[GANTRY_IDX_X].Pos;
            s_x_target         = s_data.X_Pos;
            s_err_hold_ms[GANTRY_IDX_X] = 0u;
            s_lz[GANTRY_IDX_X].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
            s_lz[GANTRY_IDX_X].enable();
            s_state            = GANTRY_ST_HOLD;
        }
    }
#endif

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
            /* 一键自动抓取/放下序列推进(与遥控器双拨杆组合共用) */
            if (s_auto_step > 0u)
            {
                const uint32_t elapsed = (uint32_t)(now - s_auto_t0_ms);
                const bool     at_tgt  = (fabsf(s_data.Z_Pos - s_z_target) <= 0.25f) &&
                                         (fabsf(s_data.Flip_Pos - s_fl_target) <= 0.06f);

                if (s_auto_step == 1u)       /* PICK_PREP: 到抓取位并等稳 */
                {
                    if ((at_tgt && (elapsed >= 60u)) || (elapsed >= 1000u))
                    {
                        Relay_Set(RELAY_OUT_PE9, true);
                        s_auto_t0_ms = now;
                        s_auto_step  = 2u;
                    }
                }
                else if (s_auto_step == 2u)  /* PICK_CLOSE: 等气缸充分夹紧 */
                {
                    if (elapsed >= GANTRY_GRIP_CLOSE_MS)
                    {
                        s_z_target   = Clamp_F(GANTRY_CARRY_Z_RAD,  s_z_min,  s_z_max);
                        s_fl_target  = Clamp_F(GANTRY_CARRY_FL_RAD, s_fl_min, s_fl_max);
                        s_auto_t0_ms = now;
                        s_auto_step  = 3u;
                    }
                }
                else if (s_auto_step == 3u)  /* PICK_LIFT: 抬升到搬运位并保持 HOLD */
                {
                    if ((at_tgt && (elapsed >= 80u)) || (elapsed >= 1400u))
                    {
                        s_auto_step = 0u;
                    }
                }
                else if (s_auto_step == 10u) /* PLACE_LOWER: 原路降到轻放位 */
                {
                    if ((at_tgt && (elapsed >= 60u)) || (elapsed >= 1400u))
                    {
                        Relay_Set(RELAY_OUT_PE9, false);
                        s_auto_t0_ms = now;
                        s_auto_step  = 11u;
                    }
                }
                else if (s_auto_step == 11u) /* PLACE_OPEN: 等气缸完全张开,留 HOLD 不泄力 */
                {
                    if (elapsed >= GANTRY_GRIP_OPEN_MS)
                    {
                        s_auto_step = 0u;
                    }
                }
                else
                {
                    s_auto_step = 0u;
                }
            }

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

            /* 二阶梯形速度-加速度规划(Z 轴独立高速,Flip/X 保持平滑防甩箱) */
            const float vmax_z  = s_z_vmax / GANTRY_Z_RATIO;
            const float amax_z  = s_z_amax / GANTRY_Z_RATIO;
            const float vmax_fl = s_vmax / GANTRY_FLIP_RATIO;
            const float amax_fl = s_amax / GANTRY_FLIP_RATIO;
            float       vmax_x  = s_x_vmax / s_x_ratio;
            if (s_x_homing == 1u) { vmax_x = GANTRY_X_HOME_VMAX; }
            const float amax_x  = s_x_amax / s_x_ratio;
            float       x_cmd   = Clamp_F(s_x_target, s_x_min, s_x_max);
            if ((s_x_homing == 1u) || (s_x_homing == 3u))
            {
                /* 回零: 直接跟随"爬行目标"(由下面的爬行逻辑推进), 不受软限位钳制 */
                x_cmd = s_x_target;
            }
            if ((s_x_active != 0u) && (s_x_ratio > 0.05f))
            {
                /* 防灵足 ±12.57 rad 协议边界:按当前零点把 X 目标钳在电机 ±12.0 rad 内 */
                const float m3_max_travel = (s_x_dir < 0.0f)
                    ? (s_zero_pos[GANTRY_IDX_X] + 12.00f) / s_x_ratio
                    : (12.00f - s_zero_pos[GANTRY_IDX_X]) / s_x_ratio;
                if (x_cmd > m3_max_travel) { x_cmd = m3_max_travel; }
            }

            if (s_x_homing == 1u)
            {
                /* ★ 爬行式回零: 目标只比"当前位置"超前一点点, 且**只在轴真的动的时候**才推进。
                   好处: 误差始终≈0 -> 顶到限位也没有冲击力; 一旦轴顶住不动 -> 目标不再推进 -> 2 判"到位"。
                   这样完全不需要知道"限位离零点有多远"(之前就是按注释猜 0.2 rad 猜错的)。 */
                const float pos_now = s_data.Motor[GANTRY_IDX_X].Pos;
                const float moved   = fabsf(pos_now - s_x_home_last_pos);
                s_x_home_last_pos   = pos_now;
                s_x_home_travel    += moved;      /* ★ 回零以来累计走过的距离 */

                const bool still_moving = (moved > GANTRY_X_HOME_MOVE_EPS) ||
                                          (fabsf(s_data.Motor[GANTRY_IDX_X].Vel) > GANTRY_X_HOME_VEL_EPS);
                /* 目标相对当前必须"超前"(更负)至少 KICK, 否则起步时目标=当前位置 -> 不动 -> 被误判到位 */
                const float lead = s_data.X_Pos - s_x_target;

                if (lead > GANTRY_X_HOME_LEAD_MAX)
                {
                    /* 目标跑太远 -> 拉回来, 保证顶到限位时力矩只有 kp x LEAD_MAX */
                    s_x_target = s_data.X_Pos - GANTRY_X_HOME_LEAD_MAX;
                }
                if (lead < GANTRY_X_HOME_KICK_RAD)
                {
                    /* 还没顶到位: 把目标踢到前面去, 保证有位移指令 */
                    s_x_target  = s_data.X_Pos - GANTRY_X_HOME_KICK_RAD;
                    s_x_home_ms = 0u;
                }
                else if (still_moving)
                {
                    s_x_target -= GANTRY_X_HOME_CRAWL_RAD_S * dt_s;   /* 朝车尾方向继续挪 */
                    s_x_home_ms = 0u;
                }
                else if (s_x_home_ms == 0u)
                {
                    s_x_home_ms = now;
                }
                /* 顶到死点判据: 位置几乎不动 且(已走够距离 或 扭矩已经顶上去了) */
                const bool at_stop = (s_x_home_travel >= GANTRY_X_HOME_MIN_TRAVEL) ||
                                     (fabsf(s_data.Motor[GANTRY_IDX_X].Torque) > GANTRY_X_HOME_TAU_NM);
                if (at_stop && (uint32_t)(now - s_x_home_ms) >= GANTRY_X_HOME_HOLD_MS)
                {
                    /* 顶到车尾机械限位 -> 先松力, 等回弹稳定再置零.
                       在有压力的位置直接置零的话, 松力后轴会弹回几 mm,
                       控制器又会把零位当目标顶回去 -> 反复触发堵转保护(实测 FAULT 10). */
                    s_x_target  = s_data.X_Pos;
                    s_x_ramp    = s_data.X_Pos;
                    s_x_vel_ref = 0.0f; s_x_acc_ref = 0.0f;
                    s_xs_valid  = false;
                    s_x_homing  = 3u;
                    s_x_home_ms = now;
                }
            }

            if (s_x_homing == 3u)
            {
                /* 松力中: 目标跟住当前位置(不给力矩); 稳定 RELAX_MS 后在此置零 */
                s_x_target = s_data.X_Pos;
                if ((uint32_t)(now - s_x_home_ms) >= GANTRY_X_HOME_RELAX_MS)
                {
                    s_zero_pos[GANTRY_IDX_X]   = s_data.Motor[GANTRY_IDX_X].Pos;
                    s_zero_valid[GANTRY_IDX_X] = true;
                    s_data.X_Pos = 0.0f;
                    /* 回零期间可能已经收到"去抓取位"的命令, 这里恢复它, 不要把目标吃掉 */
                    s_x_target = Clamp_F(s_x_want, s_x_min, s_x_max);
                    s_x_ramp   = 0.0f;
                    s_x_vel_ref = 0.0f; s_x_acc_ref = 0.0f;
                    s_xs_valid = false;
                    s_x_homing = 2u;
                    s_x_home_done_ms = now;
                    s_err_hold_ms[GANTRY_IDX_X] = 0u;
                }
            }

            Step_Trap_Profile(&s_z_ramp,  &s_z_vel_ref,  &s_z_acc_ref,  z_cmd,  vmax_z,  amax_z,  dt_s);
            Step_Trap_Profile(&s_fl_ramp, &s_fl_vel_ref, &s_fl_acc_ref, fl_cmd, vmax_fl, amax_fl, dt_s);
            if (s_x_active != 0u)
            {
                Step_Trap_Profile(&s_x_ramp, &s_x_vel_ref, &s_x_acc_ref, x_cmd, vmax_x, amax_x, dt_s);
            }
            float x_sm = s_x_ramp;
            float v_sm = s_x_vel_ref;
            float a_sm = s_x_acc_ref;
            if (s_x_active != 0u)
            {
                if (!s_xs_valid) { X_Smooth_Reset(s_x_ramp); }
                X_Smooth_Push(s_x_ramp, s_x_vel_ref, s_x_acc_ref, &x_sm, &v_sm, &a_sm);
            }

            /* 换算到电机侧目标并检查灵足 ±12.57 rad 协议边界 */
            const float m2_tgt   = Z_To_Motor(s_z_ramp);
            const float m1_tgt   = Flip_To_Motor(s_fl_ramp);
            const float m3_tgt   = (s_x_active != 0u) ? X_To_Motor(x_sm) : 0.0f;
            const float w_z_m    = s_z_dir  * s_z_vel_ref  * GANTRY_Z_RATIO;
            const float a_z_m    = s_z_dir  * s_z_acc_ref  * GANTRY_Z_RATIO;
            const float w_fl_m   = s_fl_dir * s_fl_vel_ref * GANTRY_FLIP_RATIO;
            const float a_fl_m   = s_fl_dir * s_fl_acc_ref * GANTRY_FLIP_RATIO;
            const float w_x_m    = s_x_dir  * v_sm  * s_x_ratio;
            const float a_x_m    = s_x_dir  * a_sm  * s_x_ratio;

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
                const bool  x_grace = (s_x_home_done_ms != 0u) &&
                                      ((uint32_t)(now - s_x_home_done_ms) < GANTRY_X_HOME_GRACE_MS);
                const bool  st_x  = (s_x_active != 0u) && (s_x_homing == 2u) && (!x_grace) &&
                                    ((e_x > GANTRY_X_ERR_LIMIT_RAD) ||
                                     ((fabsf(s_data.Motor[GANTRY_IDX_X].Torque) > GANTRY_X_STALL_TAU_NM) &&
                                      (fabsf(s_data.Motor[GANTRY_IDX_X].Vel)    < GANTRY_X_STALL_VEL_RAD_S)));

                if (st_z)  { s_err_hold_ms[GANTRY_IDX_Z]    += dt_ms; }
                else       { s_err_hold_ms[GANTRY_IDX_Z]     = 0u; }
                if (st_fl) { s_err_hold_ms[GANTRY_IDX_FLIP] += dt_ms; }
                else       { s_err_hold_ms[GANTRY_IDX_FLIP]  = 0u; }
                if (st_x)  { s_err_hold_ms[GANTRY_IDX_X]    += dt_ms; }
                else       { s_err_hold_ms[GANTRY_IDX_X]     = 0u; }

                if (s_err_hold_ms[0] >= GANTRY_STALL_HOLD_MS)        { Enter_Fault(GANTRY_FLT_M1_FOLLOW); }
                else if (s_err_hold_ms[1] >= GANTRY_STALL_HOLD_MS)   { Enter_Fault(GANTRY_FLT_M2_FOLLOW); }
                else if (s_err_hold_ms[2] >= GANTRY_X_STALL_HOLD_MS) { Enter_Fault(GANTRY_FLT_M3_FOLLOW); }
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
                        /* ★ 只给在线电机发帧: 灵足命令帧是按 ID 单播, 对手不在总线上就没有 ACK,
       每发一帧 TEC 涨 1, 累到 256 硬件就把整条 CAN 打进 bus-off —— 结果是
       一台掉线的电机把另外两台也一起拖死(实测 Z 轴 ID1 掉线后 2、3 号在 2 s 内全部失联). */
    if ((s_data.Motor[GANTRY_IDX_Z].Online) && s_lz[GANTRY_IDX_Z].Is_Send_Due()) { s_lz[GANTRY_IDX_Z].send(); }
                    }

                    if (s_fl_active != 0u)
                    {
                        s_lz[GANTRY_IDX_FLIP].Set_Pos(m1_tgt);
                        s_lz[GANTRY_IDX_FLIP].Set_W(w_cmd_fl);
                        s_lz[GANTRY_IDX_FLIP].Set_Kp(s_fl_kp);
                        s_lz[GANTRY_IDX_FLIP].Set_Kd(s_fl_kd);
                        s_lz[GANTRY_IDX_FLIP].Set_T(t_ff_fl);
                        if ((s_data.Motor[GANTRY_IDX_FLIP].Online) && s_lz[GANTRY_IDX_FLIP].Is_Send_Due()) { s_lz[GANTRY_IDX_FLIP].send(); }
                    }

                    if (s_x_active != 0u)
                    {
                        s_lz[GANTRY_IDX_X].Set_Pos(m3_tgt);
                        s_lz[GANTRY_IDX_X].Set_W(w_cmd_x);
                        s_lz[GANTRY_IDX_X].Set_Kp((s_x_homing == 1u) ? GANTRY_X_HOME_KP : s_x_kp);
                        s_lz[GANTRY_IDX_X].Set_Kd(s_x_kd);
                        s_lz[GANTRY_IDX_X].Set_T(t_ff_x);
                        if ((s_data.Motor[GANTRY_IDX_X].Online) && s_lz[GANTRY_IDX_X].Is_Send_Due()) { s_lz[GANTRY_IDX_X].send(); }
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

            if ((s_data.Motor[GANTRY_IDX_Z].Online) && s_lz[GANTRY_IDX_Z].Is_Send_Due())    { s_lz[GANTRY_IDX_Z].send(); }
            if ((s_data.Motor[GANTRY_IDX_FLIP].Online) && s_lz[GANTRY_IDX_FLIP].Is_Send_Due()) { s_lz[GANTRY_IDX_FLIP].send(); }

            if (s_x_active != 0u)
            {
                s_lz[GANTRY_IDX_X].Set_Pos(s_data.Motor[GANTRY_IDX_X].Pos);
                s_lz[GANTRY_IDX_X].Set_W(0.0f);
                s_lz[GANTRY_IDX_X].Set_Kp(0.0f);
                s_lz[GANTRY_IDX_X].Set_Kd(s_damp_x_kd);
                s_lz[GANTRY_IDX_X].Set_T(0.0f);
                if ((s_data.Motor[GANTRY_IDX_X].Online) && s_lz[GANTRY_IDX_X].Is_Send_Due()) { s_lz[GANTRY_IDX_X].send(); }
            }
        }
    }
    else
    {
#if GANTRY_FLIP_NEVER_LIMP
        /* OFF 待机态:M1(Z)/M3(X) 跟随实际位置保持失能,但 M2(翻转)保持轻力矩+重力前馈托住夹爪,绝不泄力下落卡死 */
        s_z_target  = s_data.Z_Pos;  s_z_ramp  = s_data.Z_Pos;  s_z_vel_ref = 0.0f; s_z_acc_ref = 0.0f;
        s_x_target  = s_data.X_Pos;  s_x_ramp  = s_data.X_Pos;  s_x_vel_ref = 0.0f; s_x_acc_ref = 0.0f;
        s_xs_valid  = false;
        if ((s_state == GANTRY_ST_OFF) &&
            s_data.Motor[GANTRY_IDX_FLIP].Online &&
            s_zero_valid[GANTRY_IDX_FLIP] &&
            (s_data.Motor[GANTRY_IDX_FLIP].MError == 0u))
        {
            static uint32_t s_fl_off_en_ms = 0u;
            if (s_data.Motor[GANTRY_IDX_FLIP].Online &&
                (s_data.Motor[GANTRY_IDX_FLIP].Pattern != 2u) &&
                ((uint32_t)(now - s_fl_off_en_ms) >= 500u))
            {
                s_fl_off_en_ms = now;
                s_fl_target    = s_data.Flip_Pos;
                s_fl_ramp      = s_data.Flip_Pos;
                s_lz[GANTRY_IDX_FLIP].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                s_lz[GANTRY_IDX_FLIP].enable();
            }
            const float m2_hold = Flip_To_Motor(Clamp_F(s_fl_target, s_fl_min, s_fl_max));
            const float t_ff_fl = Calc_Flip_Grav_FF(s_data.Flip_Pos);
            s_last_ff_fl = t_ff_fl;
            s_lz[GANTRY_IDX_FLIP].Set_Pos(m2_hold);
            s_lz[GANTRY_IDX_FLIP].Set_W(0.0f);
            s_lz[GANTRY_IDX_FLIP].Set_Kp(GANTRY_FLIP_OFF_HOLD_KP);
            s_lz[GANTRY_IDX_FLIP].Set_Kd(GANTRY_FLIP_OFF_HOLD_KD);
            s_lz[GANTRY_IDX_FLIP].Set_T(t_ff_fl);
            if ((s_data.Motor[GANTRY_IDX_FLIP].Online) && s_lz[GANTRY_IDX_FLIP].Is_Send_Due()) { s_lz[GANTRY_IDX_FLIP].send(); }
        }
        else
        {
            s_fl_target = s_data.Flip_Pos; s_fl_ramp = s_data.Flip_Pos; s_fl_vel_ref = 0.0f; s_fl_acc_ref = 0.0f;
        }
#else
        /* OFF / FAULT 态持续跟踪实际位置,确保下次使能无跳变 */
        Latch_Targets_To_Current();
#endif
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

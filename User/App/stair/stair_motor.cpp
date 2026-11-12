//
// stair_motor.cpp — 腿部 LZ(灵足 rs-05)上层 + 绝对位置环
//
// 说明 / API / 标定 / 坑 见同目录 stair_motor.md
//
// 设计要点:
//   · 位置环在电机内部(MIT 运控帧:Pos + Kp + Kd),App 只负责下发目标和判到位
//   · 目标一律是"上电姿态 = 0"的相对角 ⇒ 零点 = 第一次收到反馈时的绝对角
//   · 运控帧只在"运行模式 = 运控(0)"时被执行 ⇒ Init 写 0x7005,运行中再自愈补写
//   · 控制帧只在"已使能 + 已抓零点 + 该台在位"时才发
//

#include "stair/stair_motor.h"

#include "motor_LZ.h"          /* Class_Motor_LZ(FDCAN2 上的 4 台灵足) */
#include "bsp_fdcan.h"         /* bsp_can_init:CAN2 接收回调注册 */
#include "bsp_timestamp.h"     /* Timestamp_Get_Ms */

#include <math.h>       /* fabsf */
#include <string.h>

/* ============================================================================
 * 一、内部状态
 * ========================================================================== */

static Class_Motor_LZ   s_leg[STAIR_LEG_N];
static Stair_Leg_Data_t s_data[STAIR_LEG_N];

static float    s_zero[STAIR_LEG_N];        /* 上电 0 点的绝对角 [rad] */
static float    s_target[STAIR_LEG_N];      /* 目标:上电 0 点起算 [rad] */
static float    s_ramp[STAIR_LEG_N];        /* 斜坡后的实际下发目标 [rad] */
static uint32_t s_rx_ms[STAIR_LEG_N];       /* 最近一次收到反馈的时刻(在线判定) */
static uint32_t s_inpos_ms[STAIR_LEG_N];    /* 到位条件累计时间(去抖) */

static bool     s_inited = false;
static bool     s_enabled = false;
static uint8_t  s_gain_mode = 0u;           /* 0 = 平地,1 = 上台阶 */
static uint32_t s_last_task_ms = 0u;

static uint32_t s_rm_check_ms = 0u;         /* 上次检查运行模式的时刻 */
static uint32_t s_rm_fix_count = 0u;        /* 补写运行模式的累计次数(诊断) */

static uint32_t s_rx_frames = 0u;           /* 成功分发给电机的帧数(诊断) */
static uint32_t s_rx_all = 0u;              /* CAN2 收到的全部帧(诊断) */
static uint32_t s_rx_bad = 0u;              /* 类型/ID 不匹配被丢弃的帧(诊断) */
static uint32_t s_rx_cnt[STAIR_LEG_N] = {0u, 0u, 0u, 0u};  /* 每台收到的帧数 */
static uint32_t s_unknown_id = 0u;          /* 最近一帧分发失败的原始 id(诊断 ID 是否没改) */

static uint32_t s_ping_count = 0u;          /* 零点未抓时发的"零力矩询问帧"次数 */
static uint32_t s_ping_ms = 0u;
static uint32_t s_actrecv_ms = 0u;

/* 该台是否在位(见 STAIR_LEG_ACTIVE_MASK) */
static bool Leg_Active(uint8_t __idx)
{
    return (((STAIR_LEG_ACTIVE_MASK >> __idx) & 1u) != 0u);
}

/* ============================================================================
 * 二、CAN2 接收
 * ========================================================================== */

/* 灵足扩展帧:bits28-24 = 类型,bits15:8 或 bits7:0 = 电机 id
   0x02 = 反馈/应答,0x11 = 参数应答,0x18 = 主动上报 */
static void Stair_Can2_Callback(FDCAN_RxHeaderTypeDef Header, uint8_t *Buffer)
{
    const uint32_t id   = Header.Identifier;
    const uint8_t  type = (uint8_t)((id >> 24) & 0x1Fu);
    const uint8_t  lo   = (uint8_t)(id & 0xFFu);
    const uint8_t  hi   = (uint8_t)((id >> 8) & 0xFFu);
    uint8_t        mid  = 0u;
    uint8_t        idx;

    s_rx_all++;                             /* 诊断:总线上一共来了多少帧 */

    if ((type != 0x02u) && (type != 0x11u) && (type != 0x18u))
    {
        s_rx_bad++;
        s_unknown_id = id;
        return;
    }

    /* 电机号可能在 id 低字节,也可能在 bits15:8(不同固件不一致)⇒ 两边都试 */
    if ((lo >= (uint8_t)STAIR_LEG_ID_BASE) && (lo < (uint8_t)(STAIR_LEG_ID_BASE + STAIR_LEG_N)))
    {
        mid = lo;
    }
    else if ((hi >= (uint8_t)STAIR_LEG_ID_BASE) && (hi < (uint8_t)(STAIR_LEG_ID_BASE + STAIR_LEG_N)))
    {
        mid = hi;
    }
    else
    {
        s_rx_bad++;
        s_unknown_id = id;
        return;
    }

    s_rx_frames++;                          /* 诊断:成功分发给电机的帧数 */

    idx = (uint8_t)(mid - STAIR_LEG_ID_BASE);
    s_rx_cnt[idx]++;
    s_leg[idx].recv(id, Buffer, 8u);
    s_rx_ms[idx] = (uint32_t)Timestamp_Get_Ms();
}

/* ============================================================================
 * 三、小工具
 * ========================================================================== */

static float Clamp_Float(float __v, float __lo, float __hi)
{
    if (__v > __hi) { return __hi; }
    if (__v < __lo) { return __lo; }
    return __v;
}

static float Gain_Kp(void)
{
    if (s_gain_mode == 1u) { return STAIR_GAIN_STEP_KP; }    /* 上台阶 */
    if (s_gain_mode == 2u) { return STAIR_GAIN_HOLD_KP; }    /* 平地保持 */
    return STAIR_GAIN_GROUND_KP;
}

static float Gain_Kd(void)
{
    if (s_gain_mode == 1u) { return STAIR_GAIN_STEP_KD; }
    if (s_gain_mode == 2u) { return STAIR_GAIN_HOLD_KD; }
    return STAIR_GAIN_GROUND_KD;
}

/* ============================================================================
 * 四、台架自检(不依赖拨杆/状态机)
 * ========================================================================== */

#if STAIR_BENCH_MODE
static void Stair_Bench_Tick(uint32_t __now_ms)
{
    static bool     started = false;
    static uint32_t t0 = 0u;
    uint32_t        t;
    float           tgt;

    if (!started)
    {
        started = true;
        t0 = __now_ms;
        Stair_Motor_Enable(true);       /* 上电即使能(自检不经过状态机) */
    }

    t = (uint32_t)(__now_ms - t0);

    if (t < 3000u)
    {
        tgt = 0.0f;
    }
    else if (t < 6000u)
    {
        tgt = 1.5708f;                  /* 90 度 */
    }
    else if (t < 9000u)
    {
        tgt = 0.0f;
    }
    else
    {
#if STAIR_BENCH_STEP1
        tgt = STAIR_BENCH_STEP1_RAD;    /* 台阶高度:验证绝对目标可达 */
#else
        tgt = 0.0f;
#endif
    }

    s_target[STAIR_BENCH_IDX] = tgt;
}
#endif

/* ============================================================================
 * 五、初始化 / 任务
 * ========================================================================== */

void Stair_Motor_Init(void)
{
    uint8_t i;

    memset(s_data, 0, sizeof(s_data));
    memset(s_zero, 0, sizeof(s_zero));
    memset(s_target, 0, sizeof(s_target));
    memset(s_rx_ms, 0, sizeof(s_rx_ms));
    memset(s_inpos_ms, 0, sizeof(s_inpos_ms));
    memset(s_ramp, 0, sizeof(s_ramp));

    s_enabled = false;
    s_gain_mode = 0u;
    s_last_task_ms = (uint32_t)Timestamp_Get_Ms();

    /* FDCAN2(1 Mbps,extended):FDCAN1 已被 4 台 3508 占用 */
    bsp_can_init(&hfdcan2, Stair_Can2_Callback);

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        s_leg[i].Init(&hfdcan2,
                      (uint16_t)(STAIR_LEG_ID_BASE + i),
                      MOTOR_LZ_05,
                      motor_pos,
                      Motor_Control_Freq_500HZ);

        /* 运行模式(MIT 运控):电机只在运控模式下执行 Pos/Kp/Kd;
           否则 MIT 帧被静默忽略(表现为"有力矩但不跟目标")*/
        s_leg[i].set_run_mode(0u);

        /* 打开主动上报(10 ms 一帧),这样即使不发控制帧也能收到反馈 */
        s_leg[i].active_recv(1u);

        s_data[i].Target = 0.0f;
    }

    s_inited = true;

#if STAIR_HOLD_AT_BOOT
    /* 上电即"平地保持":目标 0(= 上电姿态)、保持档小力矩 ⇒
       底盘在平地跑或整机被架空时,腿都被架住不下垂;手仍掰得动。 */
    s_gain_mode = 2u;
    Stair_Motor_Enable(true);
#endif
}

void Stair_Motor_Task(void)
{
    const uint32_t now = (uint32_t)Timestamp_Get_Ms();
    const float    kp  = Gain_Kp();
    const float    kd  = Gain_Kd();
    uint32_t       dt_ms;
    uint8_t        i;

    if (!s_inited)
    {
        return;
    }

    dt_ms = (uint32_t)(now - s_last_task_ms);
    if (dt_ms > 50u)
    {
        dt_ms = 50u;            /* 卡顿保护:不要把 50 ms 以上的时间一次算进到位去抖 */
    }
    s_last_task_ms = now;

    /* ②.5 运行模式自愈:初始化那帧在 CAN 刚启动时很容易丢
       ⇒ 每 500 ms 检查一次,没回读到或不是运控就补写一次(带计数,便于诊断) */
    if ((uint32_t)(now - s_rm_check_ms) >= 500u)
    {
        s_rm_check_ms = now;

        for (i = 0u; i < STAIR_LEG_N; i++)
        {
            if (!Leg_Active(i))
            {
                continue;
            }
            if ((!s_leg[i].Get_RunModeValid()) ||
                (s_leg[i].Get_RunMode() != (uint8_t)MOTOR_LZ_RUNMODE_MOTION))
            {
                s_leg[i].Clear_RunModeValid();
                s_leg[i].set_run_mode((uint8_t)MOTOR_LZ_RUNMODE_MOTION);
                s_rm_fix_count++;
            }
        }
    }

#if STAIR_BENCH_MODE
    Stair_Bench_Tick(now);
#endif

    /* ②.6 打破"没反馈就不发帧、不发帧就没反馈"的死锁:
       已使能但还没全部就绪时,每 100 ms 给缺零点的电机发一帧**零力矩询问帧**
       (Pos/W/T/Kp/Kd 全 0 ⇒ 不产生力矩),以此触发它们回一帧反馈。
       同时每秒补一次 active_recv(1)。 */
    if (s_enabled && (!Stair_Motor_All_Ready()))
    {
        if ((uint32_t)(now - s_ping_ms) >= 100u)
        {
            s_ping_ms = now;
            s_ping_count++;

            for (i = 0u; i < STAIR_LEG_N; i++)
            {
                if (!Leg_Active(i))
                {
                    continue;
                }
                if (!s_data[i].Zero_Valid)
                {
                    s_leg[i].Set_Pos(0.0f);
                    s_leg[i].Set_W(0.0f);
                    s_leg[i].Set_T(0.0f);
                    s_leg[i].Set_Kp(0.0f);
                    s_leg[i].Set_Kd(0.0f);
                    s_leg[i].send();            /* 立刻发,换取反馈 */
                }
            }
        }

        if ((uint32_t)(now - s_actrecv_ms) >= 1000u)
        {
            s_actrecv_ms = now;
            for (i = 0u; i < STAIR_LEG_N; i++)
            {
                s_leg[i].active_recv(1u);       /* 补开主动上报 */
            }
        }
    }

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        Stair_Leg_Data_t *d = &s_data[i];
        bool  online;
        float pos_abs;
        float pos_rel;
        float tgt;

        /* ① 在线判定 */
        online = (s_rx_ms[i] != 0u) &&
                 ((uint32_t)(now - s_rx_ms[i]) <= STAIR_ONLINE_TIMEOUT_MS);

        pos_abs = s_leg[i].Get_Now_Pos();

        /* ② 抓零点:第一帧有效反馈(上电姿态 = 腿收回) */
        if (online && (!d->Zero_Valid))
        {
            s_zero[i] = pos_abs;
            d->Zero_Valid = true;
        }
        s_data[i].Zero_Valid = d->Zero_Valid;

        pos_rel = pos_abs - s_zero[i];

        /* ③ 目标限幅(软限幅 + 编码器量程) */
        tgt = Clamp_Float(s_target[i], -STAIR_POS_LIMIT_RAD, STAIR_POS_LIMIT_RAD);
        tgt = Clamp_Float(tgt, -STAIR_POS_DEVICE_LIMIT_RAD, STAIR_POS_DEVICE_LIMIT_RAD);

        /* ③.5 目标斜坡:按固定角速度逼近目标 ⇒ 起步/到位柔和,转速可控
           (STAIR_TARGET_RAMP_RAD_S = 0 时下面的 if 恒假,等于关闭) */
        if (STAIR_TARGET_RAMP_RAD_S > 0.0f)
        {
            const float step = STAIR_TARGET_RAMP_RAD_S * ((float)dt_ms / 1000.0f);

            if (s_ramp[i] < tgt)
            {
                s_ramp[i] += step;
                if (s_ramp[i] > tgt) { s_ramp[i] = tgt; }
            }
            else if (s_ramp[i] > tgt)
            {
                s_ramp[i] -= step;
                if (s_ramp[i] < tgt) { s_ramp[i] = tgt; }
            }
            tgt = s_ramp[i];
        }

        /* ④ 下发(必须已抓零点 + 该台在位;没使能时什么都不发) */
        if (s_enabled && d->Zero_Valid && Leg_Active(i))
        {
            s_leg[i].Set_Pos(s_zero[i] + tgt);
            s_leg[i].Set_Kp(kp);
            s_leg[i].Set_Kd(kd);

            if (s_leg[i].Is_Send_Due())
            {
                s_leg[i].send();
            }
        }

        /* ⑤ 到位判定(误差 + 速度 + 去抖) */
        if (online && d->Zero_Valid &&
            (fabsf(pos_rel - tgt) <= STAIR_INPOS_TOL_RAD) &&
            (fabsf(s_leg[i].Get_Now_W()) <= STAIR_INPOS_W_RAD_S))
        {
            s_inpos_ms[i] += dt_ms;
        }
        else
        {
            s_inpos_ms[i] = 0u;
        }

        /* ⑥ 对外快照 */
        d->Pos        = (d->Zero_Valid) ? pos_rel : 0.0f;
        d->W          = s_leg[i].Get_Now_W();
        d->Target     = tgt;
        d->Online     = online;
        d->Enabled    = s_enabled;
        d->In_Position = (s_inpos_ms[i] >= STAIR_INPOS_HOLD_MS);
        d->Error      = s_leg[i].Get_MError();
    }
}

const Stair_Leg_Data_t *Stair_Motor_Get(void)
{
    return s_data;
}

void Stair_Motor_Set_Target(uint8_t idx, float rad)
{
    if (idx >= STAIR_LEG_N)
    {
        return;
    }
    s_target[idx] = rad;
}

void Stair_Motor_Set_Targets(const float *pos)
{
    uint8_t i;

    if (pos == nullptr)
    {
        return;
    }
    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        s_target[i] = pos[i];
    }
}

void Stair_Motor_Enable(bool on)
{
    uint8_t i;

    if (!s_inited)
    {
        return;
    }

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        if (!Leg_Active(i))
        {
            continue;
        }

        if (on)
        {
            s_leg[i].enable();      /* 命令位置 ENABLE(实际状态看反馈 pattern) */
        }
        else
        {
            s_leg[i].lose();        /* 失能/停止,同时把命令位置 DISABLE */
        }
    }
    s_enabled = on;
}

bool Stair_Motor_Is_Enabled(void)
{
    return s_enabled;
}

void Stair_Motor_Set_Gain_Mode(uint8_t mode)
{
    s_gain_mode = (mode <= 2u) ? mode : 0u;     /* 0=平地 1=上台阶 2=平地保持 */
}

uint8_t Stair_Motor_Get_Gain_Mode(void)
{
    return s_gain_mode;
}

void Stair_Motor_Hold(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return;
    }
    s_target[idx] = s_data[idx].Pos;    /* 以当前相对角为目标持续 PID */
}

void Stair_Motor_Hold_All(void)
{
    uint8_t i;

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        Stair_Motor_Hold(i);
    }
}

bool Stair_Motor_All_In_Position(void)
{
    uint8_t i;

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        if (!s_data[i].In_Position)
        {
            return false;
        }
    }
    return true;
}

bool Stair_Motor_All_Ready(void)
{
    uint8_t i;

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        if ((!s_data[i].Online) || (!s_data[i].Zero_Valid))
        {
            return false;
        }
    }
    return true;
}

/* ============================================================================
 * 六、诊断接口
 * ========================================================================== */

uint8_t Stair_Motor_Get_RunMode(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return 0xFFu;
    }
    return s_leg[idx].Get_RunMode();
}

bool Stair_Motor_Is_RunMode_Valid(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return false;
    }
    return (s_leg[idx].Get_RunModeValid() != 0u);
}

uint32_t Stair_Motor_Get_RunMode_Fix_Count(void)
{
    return s_rm_fix_count;
}

uint32_t Stair_Motor_Get_Rx_Frames(void)
{
    return s_rx_frames;
}

uint32_t Stair_Motor_Get_Rx_All(void)
{
    return s_rx_all;
}

uint32_t Stair_Motor_Get_Rx_Bad(void)
{
    return s_rx_bad;
}

uint32_t Stair_Motor_Get_Rx_Count(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return 0u;
    }
    return s_rx_cnt[idx];
}

uint32_t Stair_Motor_Get_Unknown_Id(void)
{
    return s_unknown_id;
}

uint32_t Stair_Motor_Get_Ping_Count(void)
{
    return s_ping_count;
}

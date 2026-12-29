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
static float    s_ramp[STAIR_LEG_N];        /* 斜坡/二阶规划后的实际下发目标 [rad] */
static float    s_ramp_v[STAIR_LEG_N];      /* 二阶平滑规划速度状态 [rad/s] */
static float    s_trap_vmax = STAIR_TRAP_VMAX_DEFAULT;
static float    s_trap_amax = STAIR_TRAP_AMAX_DEFAULT;
static float    s_pitch_trim_rad = 0.0f;    /* 预留 IMU 俯仰微调 [rad](STAIR_IMU_PITCH_LEVEL_EN==0 时为 0) */
static uint32_t s_rx_ms[STAIR_LEG_N];       /* 最近一次收到反馈的时刻(在线判定) */
static uint32_t s_inpos_ms[STAIR_LEG_N];    /* 到位条件累计时间(去抖) */

static bool     s_inited = false;
static bool     s_enabled = false;
static uint8_t  s_gain_mode = 0u;           /* 0 = 平地,1 = 上台阶 */
static uint32_t s_last_task_ms = 0u;

static uint32_t s_rm_check_ms = 0u;         /* 上次检查运行模式的时刻 */
static uint32_t s_rm_fix_count = 0u;        /* 补写运行模式的累计次数(诊断) */
static uint32_t s_en_check_ms = 0u;         /* 上次检查使能状态的时刻 */
static uint32_t s_en_fix_count = 0u;        /* 补发使能帧的累计次数(诊断) */

/* 使能熔断(防止"越救越热"):每台单独统计窗口内的补使能次数 */
#define STAIR_EN_FIX_WINDOW_MS   10000u     /* 统计窗口 */
#define STAIR_EN_FIX_MAX         5u         /* 窗口内最多补几次(恢复正常值,测试时曾放大) */
#define STAIR_EN_DEBOUNCE_MS     2000u      /* 失能持续多久才补一次(避免抖动) */
static uint16_t s_en_fix_win[STAIR_LEG_N] = {0u, 0u, 0u, 0u};
static uint32_t s_en_win_ms[STAIR_LEG_N] = {0u, 0u, 0u, 0u};
static uint32_t s_dis_start_ms[STAIR_LEG_N] = {0u, 0u, 0u, 0u};  /* 开始失能的时刻 */
static uint32_t s_fault_clr_ms[STAIR_LEG_N] = {0u, 0u, 0u, 0u};  /* 上次清故障的时刻 */
static uint8_t  s_fault_clr_cnt[STAIR_LEG_N] = {0u, 0u, 0u, 0u}; /* 已清故障次数(防循环) */
static uint32_t s_run_ok_ms[STAIR_LEG_N] = {0u, 0u, 0u, 0u};      /* 连续正常使能计时 */
#define STAIR_FAULT_CLR_MS       10000u   /* 清故障最小间隔 */
#define STAIR_FAULT_CLR_MAX      2u       /* 每台最多清几次(之后不再强制失能) */
#define STAIR_FAULT_CLR_RECOVER_MS 5000u  /* 连续正常这么久 ⇒ 计数清零,重新允许清故障 */
static bool     s_quar[STAIR_LEG_N] = {false, false, false, false};  /* true = 已熔断 */

/* 堵转检测(只做标记,不改变下发力矩)
   误差大 + 不转 ⇒ 判定卡死 ⇒ 遥测 flags 的 bit3 置 1,方便现场判断。
   ★ 不在这里放开力矩:Kp/Kd/T 永远按当前档位给,不会把力矩置 0。 */
#define STAIR_STALL_ERR_RAD   0.30f    /* 误差超过它 */
#define STAIR_STALL_W_RAD_S   0.10f    /* 且角速度低于它 */
#define STAIR_STALL_HOLD_MS   1500u    /* 持续这么久 ⇒ 判定堵转 */
static uint32_t s_stall_ms[STAIR_LEG_N] = {0u, 0u, 0u, 0u};
static bool     s_stalled[STAIR_LEG_N] = {false, false, false, false};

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

#if STAIR_MOTOR_TRAP_EN
/* 二阶梯形平滑轨迹步进(速度 + 加速度双受限,抑制 RS-05 启停电流尖峰) */
static void Stair_Step_Trap_1D(float *__q, float *__v, float __tgt,
                               float __vmax, float __amax, float __dt_s)
{
    const float q   = *__q;
    const float v   = *__v;
    const float err = __tgt - q;
    const float ae  = fabsf(err);
    const float av  = fabsf(v);
    float d;
    float d_stop;
    float acc;
    float v_new;
    float q_new;

    if ((__dt_s <= 0.0f) || (__vmax <= 0.0f) || (__amax <= 0.0f))
    {
        return;
    }

    if ((ae <= 0.002f) && (av <= (__amax * __dt_s * 1.5f)))
    {
        *__q = __tgt;
        *__v = 0.0f;
        return;
    }

    d = (err >= 0.0f) ? 1.0f : -1.0f;
    d_stop = (v * v) / (2.0f * __amax);

    if (((v * err) > 0.0f) && (ae <= (d_stop + 0.5f * __amax * __dt_s * __dt_s)))
    {
        const float denom = (2.0f * ae > 1e-4f) ? (2.0f * ae) : 1e-4f;
        acc = -((v * v) / denom) * ((v >= 0.0f) ? 1.0f : -1.0f);
        acc = Clamp_Float(acc, -__amax * 1.2f, __amax * 1.2f);
    }
    else if ((v * err) < 0.0f)
    {
        acc = d * __amax;
    }
    else
    {
        const float v_des = d * __vmax;
        const float dv    = v_des - v;
        if (fabsf(dv) <= (__amax * __dt_s))
        {
            acc = dv / __dt_s;
        }
        else
        {
            acc = (dv > 0.0f) ? __amax : -__amax;
        }
    }

    v_new = Clamp_Float(v + acc * __dt_s, -__vmax, __vmax);
    q_new = q + 0.5f * (v + v_new) * __dt_s;

    if ((((__tgt - q) * (__tgt - q_new)) <= 0.0f) && (fabsf(v_new) <= (__amax * __dt_s * 1.6f)))
    {
        *__q = __tgt;
        *__v = 0.0f;
        return;
    }

    *__q = q_new;
    *__v = v_new;
}
#endif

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
    memset(s_ramp_v, 0, sizeof(s_ramp_v));

    s_trap_vmax = STAIR_TRAP_VMAX_DEFAULT;
    s_trap_amax = STAIR_TRAP_AMAX_DEFAULT;
    s_pitch_trim_rad = 0.0f;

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
    float          kp  = Gain_Kp();
    float          kd  = Gain_Kd();
    uint32_t       dt_ms;
    uint8_t        i;

#if STAIR_DIAG_MODE
    /* ★ 台架自动诊断(2026-11-15,仅测试用):
       每 3 s 一个阶段循环,只动 3 号腿,用来判断
       "哪个方向转不动" / "降低 Kp 能否避免 E10(过载)"。
       阶段: 0→+0.4(Kp20) 1→0 2→-0.4(Kp20) 3→-0.4(Kp40) 4→+0.4(Kp40) 5→0 */
    {
        static uint32_t diag_t0 = 0u;
        if (diag_t0 == 0u) { diag_t0 = now; }
        const uint32_t dt   = (uint32_t)(now - diag_t0);
        const uint8_t  ph   = (uint8_t)((dt / 3000u) % 6u);
        float tg[STAIR_LEG_N] = { 0.0f, 0.0f, 0.0f, 0.0f };

        switch (ph)
        {
            case 0u: tg[2] =  0.4f;  kp = 20.0f; break;
            case 1u: tg[2] =  0.0f;  kp = 20.0f; break;
            case 2u: tg[2] = -0.05f; kp = 20.0f; break;
            case 3u: tg[2] = -0.10f; kp = 20.0f; break;
            case 4u: tg[2] = -0.20f; kp = 20.0f; break;
            default: tg[2] = -0.40f; kp = 20.0f; break;
        }
        kd = (kp >= 40.0f) ? 2.0f : 1.0f;
        Stair_Motor_Set_Targets(tg);
    }
#endif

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

    /* ②.7 使能自愈 + 熔断(★ 解决"某台 0 力矩/不转",同时防止"越救越热"):
       上电时那条 enable 帧只发一次,若某台电机当时还没启动完/帧被丢,
       它就永远停在"未使能"状态(0 力矩,只回主动上报,不回控制帧应答)。
       这里每 1 s 检查一次回读状态:不是 ENABLE 就**补发 enable**。

       ★ 2026-11-14 修正:补使能时**不再调用 lose()**。
         以前"带故障就先 lose() 清故障再 enable",只要故障位没清,
         就会每秒 lose→enable 抖一次(现场看到"3 号不断使能/失能")。
         现在只补 enable:驱动器自己愿意接受就恢复,不接受就保持它自己的状态,
         我们不再主动把它打下去。

       ★ 熔断:同一台在 STAIR_EN_FIX_WINDOW_MS 内被补使能超过 STAIR_EN_FIX_MAX 次
         ⇒ 判定"救不回来"(典型:机械卡滞 → 大电流 → 过温保护 → 失能 → 再使能 → 更热)
         ⇒ 停用该台(不再 enable、不再发控制帧),让它保持失能自然冷却,避免烧电机。
         复位条件:调用 Stair_Motor_Enable(false) 后再 Enable(true)(相当于断电重启)。 */
    if ((uint32_t)(now - s_en_check_ms) >= 1000u)
    {
        s_en_check_ms = now;

        if (s_enabled)
        {
            for (i = 0u; i < STAIR_LEG_N; i++)
            {
                if (!Leg_Active(i) || s_quar[i])
                {
                    continue;
                }

                if (s_leg[i].Is_Enabled())
                {
                    s_dis_start_ms[i] = 0u;     /* 正常在使能 ⇒ 清"失能计时" */

                    /* 连续正常运行足够久 ⇒ 清故障名额恢复(下次真故障还能救) */
                    s_run_ok_ms[i] += 1000u;    /* 本块 1 s 执行一次 */
                    if (s_run_ok_ms[i] >= STAIR_FAULT_CLR_RECOVER_MS)
                    {
                        s_fault_clr_cnt[i] = 0u;
                    }
                    continue;
                }

                s_run_ok_ms[i] = 0u;

                /* 刚发现失能:先记时刻,给它 2 s 自己恢复(别急着补) */
                if (s_dis_start_ms[i] == 0u)
                {
                    s_dis_start_ms[i] = now;
                    continue;
                }

                /* 失能已持续 ≥ 2 s ⇒ 补一次 enable(不 lose,不主动失能) */
                if ((uint32_t)(now - s_dis_start_ms[i]) < STAIR_EN_DEBOUNCE_MS)
                {
                    continue;
                }

                /* 窗口统计:10 s 内补了 5 次还救不回来 ⇒ 熔断 */
                if ((uint32_t)(now - s_en_win_ms[i]) > STAIR_EN_FIX_WINDOW_MS)
                {
                    s_en_win_ms[i] = now;
                    s_en_fix_win[i] = 0u;
                }

                if (s_en_fix_win[i] >= STAIR_EN_FIX_MAX)
                {
                    s_quar[i] = true;           /* 熔断:停止自愈,保持失能 */
                    s_en_fix_count++;
                    continue;
                }

                /* ★ 2026-11-14(第二版):驱动器可能锁存故障,必须先清一次才肯使能。
                   ⚠️ 关键限制:if Has_Fault() 常真(故障位一直亮),无限清故障会变成
                      "每 10 s 把驱动器关一次" → 腿掉一截 → 拉回 → 再关,
                      现场表现就是"使能/失能循环 + 位置在 0 和 7 之间跳"。
                   所以:**每台最多清 STAIR_FAULT_CLR_MAX 次**,之后只补使能不再强制失能;
                   一旦该台连续正常运行 STAIR_FAULT_CLR_RECOVER_MS,计数清零重新允许。 */
                if (s_leg[i].Has_Fault() &&
                    (s_fault_clr_cnt[i] < STAIR_FAULT_CLR_MAX) &&
                    ((uint32_t)(now - s_fault_clr_ms[i]) > STAIR_FAULT_CLR_MS))
                {
                    s_fault_clr_ms[i] = now;
                    s_fault_clr_cnt[i]++;
                    s_leg[i].lose();            /* 清故障(限次数,不循环) */
                }

                s_leg[i].enable();              /* 0x03:补使能 */
                s_en_fix_win[i]++;
                s_en_fix_count++;
                s_dis_start_ms[i] = now;        /* 重新计时,避免 1 s 内连补 */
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
                    /* ★ 2026-11-14:不再用 Kp=Kd=T=0 的"零力矩帧"(那会让电机软掉,
                       用户实测"上台阶时力矩为 0 = 像死了一样")。
                       改成:以**当前绝对角**为目标 + 保持档小刚度 ⇒ 原地架住、仍有扭矩,
                       既能保住姿态,也能拿到反馈帧。 */
                    s_leg[i].Set_Pos(s_leg[i].Get_Now_Pos());
                    s_leg[i].Set_W(0.0f);
                    s_leg[i].Set_T(0.0f);
                    s_leg[i].Set_Kp(STAIR_GAIN_HOLD_KP);
                    s_leg[i].Set_Kd(STAIR_GAIN_HOLD_KD);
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

        /* ★ 表里的**最终目标**(未经过斜坡);到位判定必须用它,不能用斜坡值 */
        const float tgt_final = tgt;

        /* ③.2 防暴冲(2026-11-14):
           斜坡起点 s_ramp 和**实际位置**差太多时(典型:失能后腿掉了/被手掰过),
           说明两者已经脱节。这时先把斜坡同步到实际位置,
           再按 STAIR_TARGET_RAMP_RAD_S 匀速走向目标 —— 避免"一步跳 7 rad"
           导致驱动器过流保护(现象:一使能就猛冲、冲完就失能)。 */
        if ((d->Zero_Valid) && (fabsf(s_ramp[i] - pos_rel) > STAIR_RAMP_SYNC_RAD))
        {
            s_ramp[i]   = pos_rel;
            s_ramp_v[i] = 0.0f;
        }

        /* ③.5 目标平滑规划:
           STAIR_MOTOR_TRAP_EN == 1 → 二阶梯形规划(限速 + 限加速度);
           STAIR_MOTOR_TRAP_EN == 0 → 原版一阶固定斜坡 STAIR_TARGET_RAMP_RAD_S。 */
#if STAIR_MOTOR_TRAP_EN
        Stair_Step_Trap_1D(&s_ramp[i], &s_ramp_v[i], tgt,
                           s_trap_vmax, s_trap_amax, (float)dt_ms * 0.001f);
        tgt = s_ramp[i];
#else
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
#endif

#if STAIR_IMU_PITCH_LEVEL_EN
        /* 预留 IMU 俯仰闭环微调:ID1/2 后腿减、ID3/4 前腿加(按各腿正负方向叠加) */
        {
            const float leg_sign = ((i == 0u) || (i == 2u)) ? 1.0f : -1.0f;
            const float p_sign   = (i < 2u) ? -1.0f : 1.0f;
            tgt = Clamp_Float(tgt + leg_sign * p_sign * s_pitch_trim_rad,
                              -STAIR_POS_LIMIT_RAD, STAIR_POS_LIMIT_RAD);
        }
#endif

        /* ③.8 堵转检测(★ 解决"某台卡住 → 一直满电流 → 发热 → 过温保护"):
           判据:已使能 + 有零点 + 误差 > STAIR_STALL_ERR_RAD + 角速度 < STAIR_STALL_W_RAD_S,
                 持续 STAIR_STALL_HOLD_MS ⇒ 判定堵转。
           动作:该台立刻"放开"(Pos=当前, Kp=0, Kd=0, T=0) ⇒ 0 力矩,
                 不再硬顶、不再发热;误差回落到阈值以下自动解除。 */
        if (s_enabled && d->Zero_Valid && Leg_Active(i))
        {
            const float err_stall = fabsf(pos_rel - tgt);
            const float w_stall   = fabsf(s_leg[i].Get_Now_W());

            if ((err_stall > STAIR_STALL_ERR_RAD) && (w_stall < STAIR_STALL_W_RAD_S))
            {
                s_stall_ms[i] += dt_ms;
            }
            else
            {
                s_stall_ms[i] = 0u;
            }

            if (s_stall_ms[i] >= STAIR_STALL_HOLD_MS)
            {
                s_stalled[i] = true;
            }
            else if (err_stall < (STAIR_STALL_ERR_RAD * 0.5f))
            {
                s_stalled[i] = false;           /* 误差小了 ⇒ 解除堵转 */
                s_stall_ms[i] = 0u;
            }
        }

        /* ④ 下发(必须已抓零点 + 该台在位 + 未熔断;没使能时什么都不发)
           ★ 2026-11-14:不再因为堵转把 Kp/Kd/T 清零(用户要求"任何情况下都不许把力矩置 0"),
             堵转只做**标记 + 诊断**,力矩照常按 kp/kd 给。 */
        if (s_enabled && d->Zero_Valid && Leg_Active(i) && (!s_quar[i]))
        {
            s_leg[i].Set_Pos(s_zero[i] + tgt);
            s_leg[i].Set_Kp(kp);
            s_leg[i].Set_Kd(kd);

            if (s_leg[i].Is_Send_Due())
            {
                s_leg[i].send();
            }
        }

        /* ⑤ 到位判定(误差 + 速度 + 去抖)
           ★ 2026-11-15 修正:以前拿 pos_rel 和**斜坡值 tgt** 比,斜坡还在往最终角度爬时
             腿只要跟上斜坡就算"到位" ⇒ 状态提前跳走、实际没转到表里的角度。
             现在必须同时满足:
               ① 位置 == **表里的最终目标**(tgt_final,不是斜坡值)
               ② 斜坡已经爬到最终目标(ramp == tgt_final)
               ③ 角速度足够小 */
        if (online && d->Zero_Valid &&
            (fabsf(pos_rel - tgt_final) <= STAIR_INPOS_TOL_RAD) &&
            (fabsf(s_ramp[i] - tgt_final) <= 0.001f) &&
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

    /* ★ 失能 = 一次"干净的重置":同时清掉熔断与窗口计数
       ⇒ 现场处理完机械问题后,只要让状态机重新 Enable(true) 就能恢复 */
    if (!on)
    {
        for (i = 0u; i < STAIR_LEG_N; i++)
        {
            s_quar[i] = false;
            s_en_fix_win[i] = 0u;
            s_en_win_ms[i] = 0u;
        }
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

bool Stair_Motor_Is_Quarantined(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return false;
    }
    return s_quar[idx];
}

bool Stair_Motor_Is_Stalled(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return false;
    }
    return s_stalled[idx];
}

bool Stair_Motor_Is_Motor_Enabled(uint8_t idx)
{
    if (idx >= STAIR_LEG_N)
    {
        return false;
    }
    return s_leg[idx].Is_Enabled();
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

bool Stair_Motor_All_In_Position_Tol(float __pos_tol_rad, float __w_tol_rad_s)
{
    uint8_t i;

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        if ((!s_data[i].Online) || (!s_data[i].Zero_Valid))
        {
            return false;
        }
        if ((fabsf(s_data[i].Pos - s_target[i]) > __pos_tol_rad) ||
            (fabsf(s_ramp[i] - s_target[i]) > 0.05f) ||
            (fabsf(s_data[i].W) > __w_tol_rad_s))
        {
            return false;
        }
    }
    return true;
}

void Stair_Motor_Set_Trap_Limits(float __vmax_rad_s, float __amax_rad_s2)
{
    if (__vmax_rad_s > 0.5f)  { s_trap_vmax = __vmax_rad_s; }
    if (__amax_rad_s2 > 5.0f) { s_trap_amax = __amax_rad_s2; }
}

void Stair_Motor_Sync_Descent_Start(void)
{
    float   sum_mag = 0.0f;
    float   mean_mag;
    uint8_t i;

    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        sum_mag += fabsf(s_ramp[i]);
    }
    mean_mag = sum_mag * 0.25f;

    /* 保持 ID1(+)/ID2(-)/ID3(+)/ID4(-) 方向符号,四腿起点高度统一并清零初速 */
    for (i = 0u; i < STAIR_LEG_N; i++)
    {
        const float leg_sign = ((i == 0u) || (i == 2u)) ? 1.0f : -1.0f;
        s_ramp[i]   = leg_sign * mean_mag;
        s_ramp_v[i] = 0.0f;
    }
}

void Stair_Motor_Set_Pitch_Trim(float __trim_rad)
{
#if STAIR_IMU_PITCH_LEVEL_EN
    s_pitch_trim_rad = Clamp_Float(__trim_rad, -STAIR_IMU_PITCH_TRIM_MAX, STAIR_IMU_PITCH_TRIM_MAX);
#else
    (void)__trim_rad;
    s_pitch_trim_rad = 0.0f;
#endif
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

uint32_t Stair_Motor_Get_Enable_Fix_Count(void)
{
    return s_en_fix_count;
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

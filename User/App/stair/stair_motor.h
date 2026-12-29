/* ============================================================================
 * stair_motor.h — 腿部 LZ(灵足 rs-05)上层 + 绝对位置环
 *
 * 【定位】App 层;把 4 台 LZ 电机(1 台腿 1 个关节)封装成"绝对角接口":
 *   上电姿态 = 0 点(腿收回),之后所有目标/反馈都按"上电 0 点起算"的 rad 表达。
 *   位置环用电机内置的 MIT 运控帧(Pos + Kp + Kd),App 只负责下发与判到位。
 *
 * 【量程】rs-05 编码量程 ±12.57 rad(±4π);本模块软限位 ±7.2 rad
 *   (规格最大目标 7.083186 rad,留 0.117 rad 余量)。
 *
 * 【为什么要有这个文件】目标工程原本没有 LZ 的 App 层(motor_task 只接 DJ/485/DM),
 *   上楼梯状态机需要"写绝对角 / 判到位 / 保持",所以这里补一层。
 *   说明 / 用法 / 坑 / 台架自检 见同目录 stair_motor.md
 * ========================================================================== */

#ifndef STAIR_MOTOR_H
#define STAIR_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 一、配置(★ 按实车改的都在这里)
 * ========================================================================== */

#define STAIR_LEG_N                 4u      /* 腿关节数 = 电机台数 */
#define STAIR_LEG_ID_BASE           1u      /* CAN ID 从 1 开始(1/2/3/4) */

/* ★ 在位掩码:bit0=ID1, bit1=ID2, bit2=ID3, bit3=ID4
   只对"在位"的电机发帧 —— 对空节点发帧没有 ACK,会一直重发,严重时把总线拖进 bus-off。
   2026-11-08: 4 台已全部接上 ⇒ 0x0F(若只接部分电机,把对应位清掉)。 */
#define STAIR_LEG_ACTIVE_MASK       0x0Fu

/* 软限位:±7.2 rad。规格里的最大目标是 7.083186(约 406°),必须留余量。
   注意这是**上电 0 点起算的相对目标**的限幅,不是电机编码量程。 */
#define STAIR_POS_LIMIT_RAD         7.2f

/* rs-05 编码量程(±4π),仅用于兜底夹紧,正常碰不到 */
#define STAIR_POS_DEVICE_LIMIT_RAD  12.57f

/* 位置环:三套参数 ---------------------------------------------------------
   ★ 电机内置位置环,我们只下发 Kp/Kd(刚度/阻尼)。
     rs-05 上限:Kp ≤ 500、Kd ≤ 5 —— 超了会被电机量程夹紧(不是报错)。 */
#define STAIR_GAIN_GROUND_KP        60.0f   /* 平地(动作中):柔一点,防抖 */
#define STAIR_GAIN_GROUND_KD        1.0f
/* ★ "到位硬度"由 Kp 决定:2026-11-08 实测 120 太硬(砸到位)、70 仍偏硬
     ⇒ 降到 55,Kd 提到 2.2(多阻尼,少回弹)。还想更软就 55 → 45 → 35。 */
#define STAIR_GAIN_STEP_KP          55.0f   /* 上台阶:跟得上但不砸 */
#define STAIR_GAIN_STEP_KD          2.2f

/* ★ 平地保持(待机):上电/平地跑车时的小力矩,让腿"架住"不下垂
   太小 ⇒ 架空时腿会慢慢掉;太大 ⇒ 手掰不动、发热。
   30 大约能顶住腿自重(误差 ~0.1 rad);嫌掉就把 KP 加 10,嫌硬就减 10。 */
#define STAIR_GAIN_HOLD_KP          30.0f
#define STAIR_GAIN_HOLD_KD          1.0f

/* ★ 1 = 上电就进入"平地保持"(使能 + 保持档 + 目标 0)
      ⇒ 底盘在平地跑、或整机被架空时,腿都会被小力矩顶住不掉;
      0 = 上电失能(腿是软的),只有状态机进第一部分才使能。 */
#define STAIR_HOLD_AT_BOOT          1

/* ★ 台架自动诊断(2026-11-15,⚠️ 仅测试用,正式必须改回 0)
   1 = 每 3 s 一个阶段,只动 3 号腿:±0.4 rad × Kp(20/40),用来判断
       "哪个方向转不动" 和 "降 Kp 能否避免 E10 过载"。
   0 = 正常(由 stair_climb 状态机给目标)。
   ★ 2026-11-15 诊断完成:3 号负向只有约 -0.07 rad 行程,表中 -0.4 已改为 0.0。 */
#define STAIR_DIAG_MODE             0

/* ★ 目标斜坡(限速):目标不是一步跳过去,而是按这个角速度走
   ⇒ 起步/到位都变柔和,不会"砸"到位;同时把腿的转速钉死在这个值。
   0 = 关闭斜坡(直接跳变,原来的行为)。
   ★ 约束:必须 ≥ 最短槽需要的角速度。
     最短槽 431 ms 要跨 3.54 rad ⇒ 需 ≥ 8.21 rad/s;
     取 9.0 留余量(3.54 rad 用时 393 ms < 431 ms)。
     ★ 改 slot 时必须同步核对这个值,否则腿会"走不到位"。 */
/* ★ 2026-11-15 台架实测:9.0 rad/s 对 3.54 rad 的台阶步没有余量(电机跟得吃力 → E10),
   暂时降到 4.5(配合 slot 翻倍);确认能跑通后可逐步往回收(≤ 最短槽需要的角速度)。 */
#define STAIR_TARGET_RAMP_RAD_S     4.5f

/* ★ 二阶梯形平滑轨迹(2026-12-10 比赛提速档 8.82s MuJoCo 实测验证):
   1 = 启用速度+加速度受限的二阶平滑规划(抑制灵足 RS-05 启停电流尖峰,防 E10);
   0 = 回退到原版一阶固定斜坡 STAIR_TARGET_RAMP_RAD_S (4.5 rad/s)。 */
#define STAIR_MOTOR_TRAP_EN         1
#define STAIR_TRAP_VMAX_DEFAULT     15.50f  /* [rad/s] 爬梯丝滑提速档限速(峰值 8.81/17 Nm,缩短 S3/S6/S9/S12 抬腿等待) */
#define STAIR_TRAP_AMAX_DEFAULT     76.00f  /* [rad/s^2] 爬梯二阶规划限加速度 */
#define STAIR_TRAP_S14_VMAX         10.50f  /* [rad/s] S14 平台同步柔着陆降落限速 */
#define STAIR_TRAP_S14_AMAX         45.00f  /* [rad/s^2] S14 平台同步降落限加速度 */

/* ★ 预留 IMU 俯仰闭环调平开关(当前按用户要求关闭 = 0,以后接好 IMU 改 1 即可启用):
   启用后由上层每拍调用 Stair_Motor_Set_Pitch_Trim(trim_rad) 注入前后腿差动微调。 */
#define STAIR_IMU_PITCH_LEVEL_EN    0
#define STAIR_IMU_PITCH_TRIM_MAX    0.70f   /* [rad] 俯仰调平最大腿长微调(≈ ±32 mm) */

/* 防暴冲(2026-11-14):斜坡起点与**实际位置**差超过它 ⇒ 先把斜坡同步到实际位置。
   作用:①失能后腿掉了/被手掰过时不会"一步跳 7 rad"导致过流(E10);
        ②实测 1/2 号若目标瞬间跳到 7.08 会直接堵转过载,必须靠这个"慢慢喂"才跟得上。
   ⚠️ 2026-11-15 试验过改成 6.0(想让它更快跟上表),结果 1/2 号立刻 E10 堵转,
      故恢复 0.5。 */
#define STAIR_RAMP_SYNC_RAD         0.50f

/* 到位判据(|Δ角| 与 |角速度| 同时满足,持续 STAIR_INPOS_HOLD_MS) */
#define STAIR_INPOS_TOL_RAD         0.02f
#define STAIR_INPOS_W_RAD_S         0.2f
#define STAIR_INPOS_HOLD_MS         50u

/* 在线判定:超过这么久没收到反馈 = 掉线 */
#define STAIR_ONLINE_TIMEOUT_MS     100u

/* 控制频率:500Hz(与 ROBOT/CHASSIS 2ms 同拍,足够) */
#define STAIR_CONTROL_FREQ_HZ       500u

/* 台架自检(默认关) -------------------------------------------------------
   STAIR_BENCH_MODE = 1 时:上电自动使能 4 台,只让 1 台按时间线动:
        0~3s   目标 0
        3~6s   目标 1.5708 (90°)
        6~9s   目标 0
        之后保持 0(或按 STAIR_BENCH_STEP1 写第 1 步绝对目标)
   ⚠️ 台架必须架空/腿收起,确认不会撞到东西再打开。 */
#define STAIR_BENCH_MODE            0
#define STAIR_BENCH_IDX             0u      /* 动哪一台(0 ~ STAIR_LEG_N-1) */
#define STAIR_BENCH_STEP1           0       /* 1 = 自检末尾写状态1 目标 3.541593 */
#define STAIR_BENCH_STEP1_RAD       3.541593f

/* ============================================================================
 * 二、数据/接口
 * ========================================================================== */

typedef struct
{
    float   Pos;            /* 绝对角 [rad],上电 0 点起算 */
    float   W;              /* 角速度 [rad/s] */
    float   Target;         /* 当前目标 [rad],上电 0 点起算 */
    bool    Online;         /* 最近 STAIR_ONLINE_TIMEOUT_MS 内收到反馈 */
    bool    Enabled;        /* 命令位:已使能 */
    bool    In_Position;    /* 到位(带 50ms 去抖) */
    bool    Zero_Valid;     /* 上电 0 点已抓取 */
    uint8_t Error;          /* 电机反馈里的故障码(0 = 无) */
} Stair_Leg_Data_t;

/**
 * @brief 初始化:注册 FDCAN2 回调 + 4 台 LZ(rs-05)各 Init 一次
 *        内部会写一次运控模式(0x7005=0)并打开主动上报
 * @note 必须在 Timestamp_Init() 之后、Robot_Init() 里调用
 */
void Stair_Motor_Init(void);

/**
 * @brief 跑一拍(2ms):抓零点 → 限幅 → 下发 Pos/Kp/Kd → 判到位
 */
void Stair_Motor_Task(void);

/** @brief 读 4 台数据(只读) */
const Stair_Leg_Data_t *Stair_Motor_Get(void);

/**
 * @brief 写单台绝对目标(上电 0 点起算,rad;内部按软限位夹紧)
 */
void Stair_Motor_Set_Target(uint8_t idx, float rad);

/** @brief 一次写 4 台(顺序与 ID1..4 一致) */
void Stair_Motor_Set_Targets(const float *pos);

/** @brief 使能/失能(全部)。失能后不再发运控帧 */
void Stair_Motor_Enable(bool on);

/** @brief 当前使能状态 */
bool Stair_Motor_Is_Enabled(void);

/**
 * @brief 切换位置环参数:0 = 平地(柔),1 = 上台阶(紧)
 */
void Stair_Motor_Set_Gain_Mode(uint8_t mode);

/** @brief 当前参数档位 */
uint8_t Stair_Motor_Get_Gain_Mode(void);

/** @brief 保持:把该台目标设成当前角度(以当前绝对角持续 PID) */
void Stair_Motor_Hold(uint8_t idx);

/** @brief 4 台全部保持 */
void Stair_Motor_Hold_All(void);

/** @brief 4 台都到位? */
bool Stair_Motor_All_In_Position(void);

/**
 * @brief 按自定义容差判 4 台到位(且二阶规划已到终点);供优化版紧衔接切态使用
 */
bool Stair_Motor_All_In_Position_Tol(float __pos_tol_rad, float __w_tol_rad_s);

/**
 * @brief 动态设置二阶梯形规划的限速/限加速度(仅 STAIR_MOTOR_TRAP_EN == 1 生效)
 */
void Stair_Motor_Set_Trap_Limits(float __vmax_rad_s, float __amax_rad_s2);

/**
 * @brief S14 同步降落对齐:把四腿规划起点拉齐到当前四腿平均高度并清零初速,像电梯同步落地
 */
void Stair_Motor_Sync_Descent_Start(void);

/**
 * @brief 预留 IMU 俯仰调平微调量接口 [rad](后腿 -trim、前腿 +trim)
 * @note STAIR_IMU_PITCH_LEVEL_EN == 0 时固定忽略为 0;以后启用 IMU 时改宏为 1 即可生效
 */
void Stair_Motor_Set_Pitch_Trim(float __trim_rad);

/** @brief 4 台都在线且零点已抓? */
bool Stair_Motor_All_Ready(void);

/* ---------------- 诊断(排查"有力矩但不转"用) ---------------- */

/**
 * @brief 电机当前运行模式(0 = 运控 MIT,本工程必须为 0)
 * @note 1 = PP 位置,2 = 速度,3 = 电流,4 = 零位,5 = CSP
 */
uint8_t Stair_Motor_Get_RunMode(uint8_t idx);

/** @brief 运行模式是否已成功回读到(false = 写参数那帧没通) */
bool Stair_Motor_Is_RunMode_Valid(uint8_t idx);

/** @brief 累计补写运行模式的次数(>0 说明初始化那帧丢过) */
uint32_t Stair_Motor_Get_RunMode_Fix_Count(void);

/** @brief 累计补发使能帧的次数(>0 说明上电那条 enable 帧丢过/电机当时还没启动完) */
uint32_t Stair_Motor_Get_Enable_Fix_Count(void);

/**
 * @brief 该台是否已被"使能熔断"(10 s 内补使能超过 5 次 ⇒ 停用,避免越救越热)
 * @note 复位方式:Stair_Motor_Enable(false) 后再 Enable(true)
 */
bool Stair_Motor_Is_Quarantined(uint8_t idx);

/**
 * @brief 该台是否处于"堵转保护"(误差大且不转 ⇒ 已放开力矩,0 电流)
 * @note 遥测 flags 的 bit3 就是这个状态
 */
bool Stair_Motor_Is_Stalled(uint8_t idx);

/**
 * @brief 该台**驱动器自己报的**使能状态(pattern == 运行)
 * @note 与 Stair_Leg_Data_t::Enabled 不同:那个是"我们在命令它使能",这个是电机真实状态。
 *       遥测 flags 的 bit4 就是这个;为 0 且 bit2 为 1 ⇒ 驱动器已进入保护(过温/过流)。
 */
bool Stair_Motor_Is_Motor_Enabled(uint8_t idx);

/** @brief CAN2 上收到的合法帧总数(诊断:是不是一帧都没进来) */
uint32_t Stair_Motor_Get_Rx_Frames(void);

/** @brief CAN2 上收到的全部帧数(含类型/ID 不匹配的) */
uint32_t Stair_Motor_Get_Rx_All(void);

/** @brief 类型/ID 不匹配被丢弃的帧数 */
uint32_t Stair_Motor_Get_Rx_Bad(void);

/** @brief 第 idx 台收到的帧数(诊断:哪几台真的在回) */
uint32_t Stair_Motor_Get_Rx_Count(uint8_t idx);

/** @brief 最近一帧"分发失败"的原始 CAN id(0 = 没失败过;诊断 ID 是否没改) */
uint32_t Stair_Motor_Get_Unknown_Id(void);

/** @brief 零点未抓时发出的"零力矩询问帧"次数(诊断) */
uint32_t Stair_Motor_Get_Ping_Count(void);

#ifdef __cplusplus
}
#endif

#endif // STAIR_MOTOR_H

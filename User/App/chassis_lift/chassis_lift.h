/* ============================================================================
 * chassis_lift.h — 底盘四腿独立抬升/降落状态机(与爬楼梯解耦, 供上位机单独调用)
 *
 * 【定位】App 层; 订阅 msg_center 话题 MSG_TOPIC_CHASSIS_LIFT,
 *   提供两个独立状态供上位机分别触发:
 *     1) CHASSIS_LIFT_STATE_RAISE : 四腿同步平稳抬升至最大安全高度(≈ 31.6 cm)并持续保持(支持 10~20s+ 放箱)
 *     2) CHASSIS_LIFT_STATE_LOWER : 四腿同步平稳降回平地零位(0 rad), 到位后切回平地保持档并回归 IDLE
 *
 * 说明 / 调用方式 / 上板自检 见同目录 chassis_lift.md
 * ========================================================================== */

#ifndef CHASSIS_LIFT_H
#define CHASSIS_LIFT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 参数配置(按实车安全裕量标定: 中段高速 + 末端柔着陆缓冲) ---- */
#define CHASSIS_LIFT_MAX_RAD        7.0000f  /* 最大安全抬升角 [rad](≈ 31.6 cm, 距 7.2 rad 软限位留 0.2 rad 防堵转) */
#define CHASSIS_LIFT_M_PER_RAD      0.045177f/* 机构换算: 0.320 m / 7.083186 rad */
#define CHASSIS_LIFT_VMAX_RAD_S     20.00f   /* 中段极速抬升/降落限速 [rad/s](RS-05 24V 带载极限安全档, ~0.62 s 升顶) */
#define CHASSIS_LIFT_AMAX_RAD_S2    95.0f    /* 中段极速限加速度 [rad/s^2] */
#define CHASSIS_LIFT_SOFT_ZONE_RAD  0.75f    /* 末端柔着陆缓冲区间 [rad](≈ 3.4 cm, 进入后降速降加防砸到位) */
#define CHASSIS_LIFT_SOFT_VMAX      4.20f    /* 末端缓冲限速 [rad/s] */
#define CHASSIS_LIFT_SOFT_AMAX      24.0f    /* 末端缓冲限加速度 [rad/s^2] */
#define CHASSIS_LIFT_LOWER_TIMEOUT  2500u    /* 降落到位兜底超时 [ms] */

typedef enum
{
    CHASSIS_LIFT_STATE_IDLE  = 0u,  /* 平地待机(不占用四腿, 爬楼梯可用) */
    CHASSIS_LIFT_STATE_RAISE = 1u,  /* 状态 1: 抬升至最大安全高度并持续保持 */
    CHASSIS_LIFT_STATE_LOWER = 2u,  /* 状态 2: 平稳降回平地零位 */
    CHASSIS_LIFT_STATE_STOP  = 3u,  /* 急停锁当前角 */
} Enum_Chassis_Lift_State;

typedef struct
{
    uint8_t  State;                 /* Enum_Chassis_Lift_State */
    bool     In_Position;           /* 四腿是否已到达目标高度 */
    float    Target_Rad;            /* 当前目标高度(绝对值 rad, 0..7.0) */
    float    Current_Height_M;      /* 当前四腿平均高度 [m] */
    uint32_t State_Ms;              /* 当前状态已持续时间 [ms] */
    uint32_t Cmd_Count;             /* 累计执行指令次数 */
    uint32_t Rejected_Count;        /* 因爬楼梯占用而拒绝的指令次数 */
} Chassis_Lift_Data_t;

/* SWD 在线单测槽: 写 action(1=RAISE, 2=LOWER, 3=STOP) + height_m(0=最大安全高度), 最后递增 seq */
typedef struct
{
    uint32_t seq;
    uint32_t action;
    float    height_m;
    uint32_t ack_seq;
} Chassis_Lift_Lab_t;

extern volatile Chassis_Lift_Lab_t g_chassis_lift_lab;

/** @brief 初始化(回 IDLE, 清统计) */
void Chassis_Lift_Init(void);

/** @brief 跑一拍(500 Hz, 由 Robot_Task 调用): 订阅 MSG_TOPIC_CHASSIS_LIFT + 推进状态机 */
void Chassis_Lift_Task(void);

/** @brief 直调接口: 触发状态 1 (height_m <= 0 使用默认最大安全高度 ≈ 31.6 cm) */
bool Chassis_Lift_Raise(float __height_m);

/** @brief 直调接口: 触发状态 2 (平稳降回平地零位) */
bool Chassis_Lift_Lower(void);

/** @brief 直调接口: 急停锁当前高度 */
void Chassis_Lift_Stop(void);

/** @brief 是否正在占用四腿(RAISE / LOWER / STOP) */
bool Chassis_Lift_Is_Active(void);

/** @brief 只读状态快照(供遥测/上位机回传) */
const Chassis_Lift_Data_t *Chassis_Lift_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_LIFT_H */

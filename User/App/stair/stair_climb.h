/* ============================================================================
 * stair_climb.h — 上楼梯状态机(14 步 + 结束/中止)
 *
 * 【定位】App 层独立模块;只做"状态 + 输出":
 *     · 每台电机的绝对目标(上电 0 点起算,rad)
 *     · 两路继电器的期望电平
 *     · ch1 接管标志与值(PASS / AUTO / HOLD)
 *     · 位置环参数档(平地 / 上台阶)
 *   动作全部通过前几轮实现的接口下发:
 *     Stair_Motor_Set_Targets / Set_Gain_Mode / Hold_All / Enable
 *     Relay_Apply_Stair_State
 *     Stair_Ch1_Set_Mode
 *     Stair_Switch_Set_Part1_Active / Take_Event
 *
 * 【规格要点(全部按 docs/stair_spec.md)】
 *   · 14 步绝对目标表(不是增量);最大 ±7.083186 rad
 *   · 每步先切继电器,120 ms 后电机起调
 *   · 每步"到 slot 或四台都到位"即结束
 *   · 状态12 走完停 800 ms(不计入 slot)
 *   · 状态13 走完底盘再走 1000 ms,停止的同一拍进入状态14
 *   · 第二部分硬超时 26 s(只从进入第二部分起算)
 *   · 结束:锁状态14 目标、两路断开、ch1=0 保持接管,拨杆离开 (1,1) 才交还
 *   · 中止:锁当前绝对角、两路断开、ch1=0 保持接管,拨回 (2,2) 才恢复
 *   · 结束/中止后位置环自动回平地参数
 *
 * 说明 / 悬空验证步骤 见同目录 stair_climb.md
 * ========================================================================== */

#ifndef STAIR_CLIMB_H
#define STAIR_CLIMB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 一、配置
 * ========================================================================== */

#define STAIR_CLIMB_RELAY_LEAD_MS   120u     /* 先切继电器 → 120 ms 后电机起调 */
#define STAIR_CLIMB_PAUSE12_MS      355u     /* 状态12 走完停 355 ms(原 533,再缩 1/3) */
#define STAIR_CLIMB_POSTROLL_MS     445u     /* 状态13 走完底盘再走 445 ms(原 667,再缩 1/3) */
#define STAIR_CLIMB_TIMEOUT_MS      26000u   /* 第二部分硬超时(只算第二部分) */
#define STAIR_CLIMB_COMBO_LOST_MS   200u     /* 第二部分:拨杆离开 (1,1) 超过它 ⇒ 中止 */
#define STAIR_CLIMB_OFFLINE_MS      300u     /* 遥控掉线(帧中断)超过它 ⇒ 中止 */

/* ★ 无遥控自测(台架验证用)
   1 = 上电自动进状态1 → 第二部分 → 跑完 14 步后所有电机回上电姿态 → 循环;
       期间**忽略**掉线/拨杆/超时中止判定(台架复现用)。
   0 = **遥控控制**(拨杆 (2,2) 启动第一部分、(1,1) 确认第二部分)。
   ★ 2026-11-14:3 号电机失能问题已定位并修复(驱动器锁故障 → 限速清故障 + 补使能),
     台架自动测试结束,改回 0 = 遥控控制。 */
#define STAIR_CLIMB_AUTO_DEMO       0     /* ✅ 台架测试完成(2026-11-15 第四轮 184 s 无 E10),恢复遥控控制 */
#define STAIR_CLIMB_DEMO_START_MS   2000u
#define STAIR_CLIMB_DEMO_PART2_MS   3000u
#define STAIR_CLIMB_DEMO_END_MS     3000u

/* ============================================================================
 * 二、状态 / 数据
 * ========================================================================== */

typedef enum
{
    STAIR_CLIMB_IDLE  = 0u,     /* 非上楼梯(平地) */
    STAIR_CLIMB_S1    = 1u,     /* 第一部分:只跑状态1,不限时 */
    /* 2..13 = 第二部分各步 */
    STAIR_CLIMB_S14   = 14u,
    STAIR_CLIMB_END   = 15u,    /* 结束锁存:锁状态14 目标,等拨杆离开 (1,1) */
    STAIR_CLIMB_ABORT = 16u     /* 中止封锁:锁当前角,等拨回 (2,2) */
} Enum_Stair_Climb_State;

typedef enum
{
    STAIR_CLIMB_PHASE_RELAY = 0u,   /* 已切继电器,等 120 ms */
    STAIR_CLIMB_PHASE_RUN,          /* 电机已起调,按 slot/到位推进 */
    STAIR_CLIMB_PHASE_PAUSE,        /* 状态12 之后的 800 ms 停顿 */
    STAIR_CLIMB_PHASE_POSTROLL      /* 状态13 之后的 1000 ms 续走 */
} Enum_Stair_Climb_Phase;

typedef struct
{
    uint8_t  State;             /* Enum_Stair_Climb_State */
    uint8_t  Phase;             /* Enum_Stair_Climb_Phase */
    float    Target[4];         /* 当前下发的绝对目标(上电 0 点起算,rad) */
    bool     Relay_PA0;         /* 继电器期望电平(true = 吸合) */
    bool     Relay_PA2;
    uint8_t  Ch1_Mode;          /* Enum_Stair_Ch1_Mode */
    uint8_t  Gain_Mode;         /* 0 = 平地,1 = 上台阶 */
    uint32_t State_Ms;          /* 当前状态已过时间 */
    uint32_t Part2_Ms;          /* 第二部分已过时间(0 = 不在第二部分) */
    bool     Part2_Active;
} Stair_Climb_Data_t;

/* ============================================================================
 * 三、接口
 * ========================================================================== */

/** @brief 初始化:回 IDLE、两路断开、ch1 不接管、平地参数 */
void Stair_Climb_Init(void);

/** @brief 跑一拍(2 ms):组合事件 → 状态推进 → 下发目标/继电器/ch1/参数 */
void Stair_Climb_Task(void);

/** @brief 读当前状态与输出(只读) */
const Stair_Climb_Data_t *Stair_Climb_Get(void);

/** @brief 第一部分/第二部分是否正在进行(1..14) */
bool Stair_Climb_Is_Active(void);

/** @brief 当前状态号(0=IDLE,1..14,15=END,16=ABORT) */
uint8_t Stair_Climb_State(void);

#ifdef __cplusplus
}
#endif

#endif // STAIR_CLIMB_H

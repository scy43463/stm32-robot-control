/* ============================================================================
 * stair_ch1.h — 上楼梯"底盘前后通道(ch1)"接管
 *
 * 【定位】App 层;只负责"第二部分要不要覆盖底盘前后指令",不碰状态机/继电器/拨杆。
 *
 * 【规格(唯一标准)】
 *   第一部分        : **不接管** ⇒ 底盘完全用真实遥控值
 *   第二部分        : **接管**   ⇒ ch1 = 自动前进值(0.6 × 手动最大前进),
 *                     其余轴(Vy 横移 / W 自转)置 0
 *   状态14/结束/中止: **继续接管**,ch1 = 0(中位),直到上层显式解除
 *
 * 【本工程的"ch1"是什么】
 *   cmd_task.cpp:163  `Chassis_Vx = Remote_Get_Ch_Norm(1) * CMD_MAX_VX`
 *   ⇒ 这里 ch1 已经被换算成**速度量 m/s**,不是摇杆原始量。
 *   所以自动前进值按"速度量"给:STAIR_FORWARD_SPEED = 0.6 × CMD_MAX_VX(1.0 m/s) = 0.6 m/s。
 *   覆盖点就在 cmd_task 算出三轴之后、发布 CMD 之前(唯一读 ch1 的那一处下游)。
 *
 * 说明 / 标定方法 见同目录 stair_ch1.md
 * ========================================================================== */

#ifndef STAIR_CH1_H
#define STAIR_CH1_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 一、配置
 * ========================================================================== */

/* 自动前进速度 [m/s]
   = 0.6 × 手动最大前进(CMD_MAX_VX = 1.0 m/s) = 0.6 m/s
   ★ 若实测"手动推到底"不是 1.0 m/s,按实测值重算:0.6 × 实测值
   ★ 若方向反(车往后走),把本值取负 */
#define STAIR_FORWARD_SPEED     0.4f

/* 优化版(STAIR_CLIMB_OPT_V2)分段底盘速度斜坡 [m/s^2] */
#define STAIR_CH1_ACCEL_MPS2    6.5f    /* 起步加速斜坡(防 S2 翘头) */
#define STAIR_CH1_DECEL_MPS2    7.0f    /* 减速斜坡(进入抬升态柔和降速) */

/* 台架标定用:1 = 强制进入"接管-自动前进"(忽略上层设置的 mode),只用于标定,测完改 0 */
#define STAIR_CH1_BENCH_FORCE_AUTO  0

/* ============================================================================
 * 二、接口
 * ========================================================================== */

typedef enum
{
    STAIR_CH1_PASS = 0,     /* 不接管:真实遥控值原样通过(第一部分/平时) */
    STAIR_CH1_AUTO,         /* 接管:ch1 = +STAIR_FORWARD_SPEED,其余轴 0(第二部分) */
    STAIR_CH1_HOLD          /* 接管:ch1 = 0(中位),其余轴 0(状态14/结束/中止后) */
} Enum_Stair_Ch1_Mode;

/** @brief 初始化:默认 PASS(不接管) */
void Stair_Ch1_Init(void);

/** @brief 设置接管模式(状态机在进入第二部分/结束/中止时调) */
void Stair_Ch1_Set_Mode(Enum_Stair_Ch1_Mode __mode);

/**
 * @brief 设置 AUTO 模式下的目标前进速度 [m/s](用于分段调速:前进态快、抬升态柔和前推)
 * @note 默认 STAIR_FORWARD_SPEED;在 STAIR_CH1_APPLY 内按斜坡平滑逼近
 */
void Stair_Ch1_Set_Auto_Speed(float __vx_mps);

/** @brief 读当前设定的 AUTO 目标前进速度 [m/s] */
float Stair_Ch1_Get_Auto_Speed(void);

/** @brief 当前接管模式 */
Enum_Stair_Ch1_Mode Stair_Ch1_Get_Mode(void);

/** @brief 解除接管(= 恢复真实遥控);等价于 Set_Mode(STAIR_CH1_PASS) */
void Stair_Ch1_Release(void);

/** @brief 是否正在接管 */
bool Stair_Ch1_Is_Taking_Over(void);

/**
 * @brief 按当前模式覆盖底盘三轴 —— 在 cmd_task 里、发布 CMD 之前调用
 * @param __vx 前后 [m/s],__vy 横移 [m/s],__w 自转 [rad/s]
 * @note PASS 模式下**一个字节都不改**
 */
void Stair_Ch1_Apply(float *__vx, float *__vy, float *__w);

#ifdef __cplusplus
}
#endif

#endif // STAIR_CH1_H

/* ============================================================================
 * relay_task.h — 上楼梯两路继电器输出
 *
 * 【定位】App 层独立模块;只管"两路输出的期望电平",不关心上楼梯流程。
 *
 * 【本模块满足的 4 条要求】
 *   ① 两路输出                : RELAY_OUT_PA0 / RELAY_OUT_PA2
 *   ② 有效电平可配            : 每路一个 *_ACTIVE_LOW 宏(1=低电平吸合)
 *   ③ 上电默认断开            : Relay_Init() 立刻写"断开"
 *   ④ 每拍写期望电平、幂等    : Relay_Task() 每拍无条件重写(不判断"变没变")
 *
 * 【动作表(规格原文,由 Relay_Apply_Stair_State 实现)】
 *   PA0:状态 1~6、8~13 吸合;状态 7、14 断开;非上楼梯断开
 *   PA2:状态 2 起步 → 状态 13 结束全程吸合;状态 1、14、非上楼梯断开
 *
 * 说明 / 接线 / 坑 / 台架自检 见同目录 relay_task.md
 * ========================================================================== */

#ifndef RELAY_TASK_H
#define RELAY_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "main.h"               /* GPIOA / GPIO_PIN_x(CubeMX 生成) */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 一、配置(★ 按实车/CubeMX 改的都在这里)
 * ========================================================================== */

/* ---- 引脚映射:对应规格里的 PA0 / PA2,与 CubeMX 现有配置一致 ----
   ⚠️ CubeMX 里这两个脚目前只配成 GPIO_Output、**没有 User Label**,
      所以本模块直接写 GPIO;若以后补上 RELAY_1/RELAY_2 标签,
      把下面的 RELAY_USE_ELECTRIC 改成 1 即可切到 dev_electric(同一对引脚)。 */
#define RELAY_PA0_GPIO_Port     GPIOA
#define RELAY_PA0_Pin           GPIO_PIN_0

#define RELAY_PA2_GPIO_Port     GPIOA
#define RELAY_PA2_Pin           GPIO_PIN_2

/* 夹爪继电器:PE9(CubeMX 已配成 GPIO_Output 推挽、上电低电平 = 充气默认张开) */
#define RELAY_PE9_GPIO_Port     GPIOE
#define RELAY_PE9_Pin           GPIO_PIN_9

/* 机械臂吸盘继电器:PE3(2026-12-22 由 PE13 迁移至 PE3; CubeMX 已配成 GPIO_Output 推挽、上电低电平) */
#define RELAY_PE13_GPIO_Port    GPIOE
#define RELAY_PE13_Pin          GPIO_PIN_3

/* ---- 有效电平(每路独立可配)----
   1 = 低电平吸合;0 = 高电平吸合
   ★ 本车继电器模块是**高电平触发** ⇒ 填 0(吸合写高、断开写低)
   ★ 高电平触发的额外好处:CubeMX 里 PA0/PA2/PE9/PE13 初始电平是 Low ⇒ 上电即断开,没有毛刺 */
#define RELAY_PA0_ACTIVE_LOW    0
#define RELAY_PA2_ACTIVE_LOW    0
#define RELAY_PE9_ACTIVE_LOW    0
#define RELAY_PE13_ACTIVE_LOW   0

/* ---- 驱动方式 ----
   0 = 直接写 GPIO(当前:CubeMX 没打 RELAY_x 标签)
   1 = 走 dev_electric(需要 CubeMX 里 User Label = RELAY_1 / RELAY_2) */
#define RELAY_USE_ELECTRIC      0

/* ---- 台架自检(默认关)----
   1 = 上电后按 2 s 节拍自动演示:A 吸合 → A 断开 → B 吸合 → B 断开 → 循环
   用于台架确认"两路分别吸合/断开",不影响正式逻辑(正式逻辑用 Relay_Apply_Stair_State) */
#define RELAY_BENCH_MODE        0

/* ---- ★ 临时测试模式(2026-11-07 台架已验完,已关闭)----
   要再测:解开下面一行,并解开 relay_task.cpp 里"三、临时测试模式"的代码 + Relay_Task 里的调用 */
// #define RELAY_TEST_500MS        1

/* ============================================================================
 * 二、接口
 * ========================================================================== */

/* 四路输出(PA0/PA2 = 上楼梯支撑; PE9 = 夹爪张开/闭合; PE13 = 机械臂吸盘) */
typedef enum
{
    RELAY_OUT_PA0 = 0,      /* 规格 PA0:状态 1~6、8~13 吸合 */
    RELAY_OUT_PA2,          /* 规格 PA2:状态 2~13 全程吸合 */
    RELAY_OUT_PE9,          /* 夹爪 PE9:false=断开(充气默认张开), true=吸合(夹紧) */
    RELAY_OUT_PE13,         /* 机械臂吸盘 PE13:false=断开(释放), true=吸合(抽真空吸取) */
    RELAY_OUT_NUM
} Enum_Relay_Out;

/** @brief 初始化:两路都写"断开";在 Robot_Init() 里、MX_GPIO_Init() 之后调 */
void Relay_Init(void);

/** @brief 跑一拍:把期望电平无条件重写一遍(幂等) */
void Relay_Task(void);

/** @brief 写某一路(内部按该路的 *_ACTIVE_LOW 换算电平) */
void Relay_Set(Enum_Relay_Out __idx, bool __on);

/** @brief 读当前期望状态(true = 吸合) */
bool Relay_Get(Enum_Relay_Out __idx);

/** @brief 两路都断开 */
void Relay_All_Off(void);

/**
 * @brief 按"上楼梯状态号"刷新两路 —— 状态机只需要调这一个
 * @param __state 1~14 = 上楼梯状态;0 = 非上楼梯(平地/空闲/中止后)
 */
void Relay_Apply_Stair_State(uint8_t __state);

#ifdef __cplusplus
}
#endif

#endif // RELAY_TASK_H

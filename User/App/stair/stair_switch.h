/* ============================================================================
 * stair_switch.h — 拨杆读取 + 上楼梯两个组合识别
 *
 * 【定位】App 层;只做"把拨杆值变成事件",不碰状态机 / ch1 / 继电器。
 *
 * 【约定(规格)】
 *   左拨杆 = Switch[1] / S2      右拨杆 = Switch[0] / S1
 *   上 = 1    中 = 2    下 = 3
 *   组合写法 = (左值, 右值)
 *
 *   (2,2) 稳定按住 1000 ms  ⇒ 第一部分启动事件
 *   (1,1) 稳定按住 1000 ms  ⇒ 第二部分确认事件(**只在第一部分期间有效**,需先 Set_Part1_Active(true))
 *   过渡组合 (1,2)/(2,1)    ⇒ 直接忽略,不触发任何功能
 *   离开组合                ⇒ 计时清零,重新按住要重新满 1 s
 *
 * 说明 / 实测方法 见同目录 stair_switch.md
 * ========================================================================== */

#ifndef STAIR_SWITCH_H
#define STAIR_SWITCH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 拨杆档位(规格值) */
#define STAIR_SW_UP             1u
#define STAIR_SW_MID            2u
#define STAIR_SW_DOWN           3u

/* 组合保持时间(miss) */
#define STAIR_SW_HOLD_MS        1000u

/* 事件类型 */
typedef enum
{
    STAIR_SW_EVT_NONE = 0,
    STAIR_SW_EVT_PART1,         /* (2,2) 按住 1 s */
    STAIR_SW_EVT_PART2          /* (1,1) 按住 1 s(第一部分期间) */
} Enum_Stair_Sw_Event;

/**
 * @brief 初始化:清计时、清事件
 */
void Stair_Switch_Init(void);

/**
 * @brief 跑一拍(2 ms):读拨杆 → 组合变化检测 → 按住计时 → 产生事件
 */
void Stair_Switch_Task(void);

/** @brief 左拨杆原始值(1/2/3;0 = 遥控器离线/无效) */
uint8_t Stair_Switch_Left(void);

/** @brief 右拨杆原始值(1/2/3;0 = 遥控器离线/无效) */
uint8_t Stair_Switch_Right(void);

/** @brief 当前组合已稳定保持多久(ms) */
uint32_t Stair_Switch_Hold_Ms(void);

/**
 * @brief 告知"第一部分是否正在进行" —— (1,1) 确认事件只在这期间有效
 * @note 由状态机在进入/退出第一部分时调用;本轮没有状态机,默认 false
 */
void Stair_Switch_Set_Part1_Active(bool __on);

/** @brief 当前是否处于"第一部分进行中" */
bool Stair_Switch_Is_Part1_Active(void);

/**
 * @brief 取事件(一次性,取走即清)
 * @return Enum_Stair_Sw_Event
 */
Enum_Stair_Sw_Event Stair_Switch_Take_Event(void);

/** @brief 调试用:把 (l,r) 转成可读名字,如 "MID,MID" */
const char *Stair_Switch_Combo_Name(uint8_t __l, uint8_t __r);

#ifdef __cplusplus
}
#endif

#endif // STAIR_SWITCH_H

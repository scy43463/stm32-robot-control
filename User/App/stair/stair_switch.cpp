//
// stair_switch.cpp — 拨杆读取 + 上楼梯两个组合识别
//
// 只做三件事:
//   ① 读 左=Switch[1] / 右=Switch[0]
//   ② 组合变化 → 计时清零
//   ③ 稳定按住满 1 s → 产生一次性事件((2,2)=第一部分启动,(1,1)=第二部分确认)
//
// 不碰:状态机 / ch1 / 继电器
//

#include "stair/stair_switch.h"

#include "dev_remote.h"         /* Remote_Get() / Remote_Is_Online() */
#include "bsp_timestamp.h"      /* Timestamp_Get_Ms() */

/* ============================================================================
 * 一、内部状态
 * ========================================================================== */

static uint8_t  s_l = 0u;               /* 本拍左拨杆(1/2/3;0=无效) */
static uint8_t  s_r = 0u;               /* 本拍右拨杆 */
static uint8_t  s_prev_l = 0u;          /* 上拍(用于检测组合变化) */
static uint8_t  s_prev_r = 0u;

static uint32_t s_since_ms = 0u;        /* 当前组合开始时刻 */
static uint32_t s_hold_ms = 0u;         /* 当前组合已保持多久 */

static bool     s_part1_active = false; /* 状态机告知:第一部分进行中 */
static bool     s_p1_fired = false;     /* 本组合是否已触发过(防重复) */
static bool     s_p2_fired = false;

static Enum_Stair_Sw_Event s_event = STAIR_SW_EVT_NONE;   /* 待取事件(一次性) */
static bool     s_inited = false;

/* ============================================================================
 * 二、工具
 * ========================================================================== */

/* 组合是否匹配(左,右) */
static bool Combo_Is(uint8_t __l, uint8_t __r, uint8_t __want_l, uint8_t __want_r)
{
    return (__l == __want_l) && (__r == __want_r);
}

const char *Stair_Switch_Combo_Name(uint8_t __l, uint8_t __r)
{
    switch (__l)
    {
    case STAIR_SW_UP:   break;
    case STAIR_SW_MID:  break;
    case STAIR_SW_DOWN: break;
    default:            return "INVALID";
    }

    /* 只给调试用的粗粒度描述,避免额外静态字符串表 */
    if ((__l == STAIR_SW_MID) && (__r == STAIR_SW_MID))
    {
        return "MID,MID(part1)";
    }
    if ((__l == STAIR_SW_UP) && (__r == STAIR_SW_UP))
    {
        return "UP,UP(part2)";
    }
    if ((__l == STAIR_SW_DOWN) || (__r == STAIR_SW_DOWN))
    {
        return "has DOWN";
    }
    return "other";
}

/* ============================================================================
 * 三、对外接口
 * ========================================================================== */

void Stair_Switch_Init(void)
{
    s_l = 0u;
    s_r = 0u;
    s_prev_l = 0u;
    s_prev_r = 0u;
    s_since_ms = (uint32_t)Timestamp_Get_Ms();
    s_hold_ms = 0u;

    s_part1_active = false;
    s_p1_fired = false;
    s_p2_fired = false;
    s_event = STAIR_SW_EVT_NONE;

    s_inited = true;
}

void Stair_Switch_Task(void)
{
    const uint32_t now = (uint32_t)Timestamp_Get_Ms();
    const Remote_Data_t *rc;
    uint8_t l;
    uint8_t r;

    if (!s_inited)
    {
        return;
    }

    /* ① 读原始值:遥控器离线 ⇒ 记 0(视为无效组合,不触发任何东西) */
    rc = Remote_Get();
    if ((rc == nullptr) || (!Remote_Is_Online()))
    {
        l = 0u;
        r = 0u;
    }
    else
    {
        r = rc->Switch[0];      /* 右拨杆 S1 */
        l = rc->Switch[1];      /* 左拨杆 S2 */
    }

    /* ② 组合变化 ⇒ 计时清零 + 允许重新触发 */
    if ((l != s_prev_l) || (r != s_prev_r))
    {
        s_since_ms = now;
        s_p1_fired = false;
        s_p2_fired = false;
    }

    s_l = l;
    s_r = r;
    s_prev_l = l;
    s_prev_r = r;

    /* ③ 按住时长 */
    s_hold_ms = (uint32_t)(now - s_since_ms);

    /* ④ 事件判定(过渡组合天然不匹配,直接忽略) */
    if (Combo_Is(l, r, STAIR_SW_MID, STAIR_SW_MID))          /* (2,2) 第一部分启动 */
    {
        if ((s_hold_ms >= STAIR_SW_HOLD_MS) && (!s_p1_fired))
        {
            s_p1_fired = true;
            s_event = STAIR_SW_EVT_PART1;
        }
    }
    else if (Combo_Is(l, r, STAIR_SW_UP, STAIR_SW_UP))       /* (1,1) 第二部分确认 */
    {
        /* 规格:只在第一部分期间有效 */
        if (s_part1_active &&
            (s_hold_ms >= STAIR_SW_HOLD_MS) &&
            (!s_p2_fired))
        {
            s_p2_fired = true;
            s_event = STAIR_SW_EVT_PART2;
        }
    }
    /* 其它组合(含 (1,2)/(2,1) 过渡、(3,·) 等)一律不触发 */
}

uint8_t Stair_Switch_Left(void)
{
    return s_l;
}

uint8_t Stair_Switch_Right(void)
{
    return s_r;
}

uint32_t Stair_Switch_Hold_Ms(void)
{
    return s_hold_ms;
}

void Stair_Switch_Set_Part1_Active(bool __on)
{
    s_part1_active = __on;
}

bool Stair_Switch_Is_Part1_Active(void)
{
    return s_part1_active;
}

Enum_Stair_Sw_Event Stair_Switch_Take_Event(void)
{
    const Enum_Stair_Sw_Event evt = s_event;

    s_event = STAIR_SW_EVT_NONE;    /* 取走即清:一次性事件 */
    return evt;
}

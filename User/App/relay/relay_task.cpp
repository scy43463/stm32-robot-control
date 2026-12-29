//
// relay_task.cpp — 上楼梯两路继电器输出(PA0 / PA2)
// 说明 / 接线 / 坑 / 台架自检 见同目录 relay_task.md
//
// 配置(引脚 / 有效电平 / 驱动方式 / 台架模式)全部在 relay_task.h 顶部。
//

#include "relay/relay_task.h"

#include "bsp_timestamp.h"      /* Timestamp_Get_Ms():台架自检节拍 */

#if RELAY_USE_ELECTRIC
#include "dev_electric.h"       /* Electric_Set / Electric_Is_Configured */
#endif

/* ============================================================================
 * 一、内部状态
 * ========================================================================== */

static bool s_on[RELAY_OUT_NUM];    /* 期望状态:true = 吸合 */
static bool s_inited = false;

/* ============================================================================
 * 二、底层写(按每路的有效电平换算)
 * ========================================================================== */

static bool Relay_Is_Active_Low(Enum_Relay_Out __idx)
{
    if (__idx == RELAY_OUT_PA0)
    {
        return (RELAY_PA0_ACTIVE_LOW != 0);
    }
    if (__idx == RELAY_OUT_PA2)
    {
        return (RELAY_PA2_ACTIVE_LOW != 0);
    }
    if (__idx == RELAY_OUT_PE9)
    {
        return (RELAY_PE9_ACTIVE_LOW != 0);
    }
    return (RELAY_PE13_ACTIVE_LOW != 0);
}

static void Relay_Write_Pin(Enum_Relay_Out __idx, bool __on)
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    GPIO_PinState level;
    const bool    active_low = Relay_Is_Active_Low(__idx);

    if (__idx == RELAY_OUT_PA0)
    {
        port = RELAY_PA0_GPIO_Port;
        pin  = RELAY_PA0_Pin;
    }
    else if (__idx == RELAY_OUT_PA2)
    {
        port = RELAY_PA2_GPIO_Port;
        pin  = RELAY_PA2_Pin;
    }
    else if (__idx == RELAY_OUT_PE9)
    {
        port = RELAY_PE9_GPIO_Port;
        pin  = RELAY_PE9_Pin;
    }
    else
    {
        port = RELAY_PE13_GPIO_Port;
        pin  = RELAY_PE13_Pin;
    }

    /* 吸合 = (低有效 ? 低 : 高);断开反之 */
    level = (__on == active_low) ? GPIO_PIN_RESET : GPIO_PIN_SET;

    HAL_GPIO_WritePin(port, pin, level);
}

static void Relay_Apply(Enum_Relay_Out __idx, bool __on)
{
    if (__idx >= RELAY_OUT_NUM)
    {
        return;
    }

    s_on[__idx] = __on;

#if RELAY_USE_ELECTRIC
    {
        const Enum_Electric_Channel ch = (__idx == RELAY_OUT_PA0)
                                             ? ELECTRIC_CH_RELAY_1
                                             : ELECTRIC_CH_RELAY_2;

        if (Electric_Is_Configured(ch))
        {
            (void)Electric_Set(ch, __on);
            return;
        }
    }
#endif
    Relay_Write_Pin(__idx, __on);
}

/* ============================================================================
 * 三、临时测试模式(500 ms 高 / 500 ms 低,两路同时)
 *     ✅ 2026-11-07 台架已验完(两路同步吸合/断开正常) ⇒ 整段注释掉
 *     以后要再测:解开下面几行,并把 relay_task.h 的 RELAY_TEST_500MS 设回 1
 * ========================================================================== */
// #if RELAY_TEST_500MS
// static void Relay_Test_Tick(uint32_t __now_ms)
// {
//     /* 500 ms 一个半周期:奇数半周期=高,偶数=低 */
//     const bool on = (((__now_ms / 500u) & 1u) != 0u);
//
//     Relay_Apply(RELAY_OUT_PA0, on);
//     Relay_Apply(RELAY_OUT_PA2, on);
// }
// #endif

/* ============================================================================
 * 四、台架自检(编译期开关,默认关)
 * ========================================================================== */

#if RELAY_BENCH_MODE
static void Relay_Bench_Tick(uint32_t __now_ms)
{
    static bool     started = false;
    static uint32_t t0 = 0u;
    uint32_t        phase;

    if (!started)
    {
        started = true;
        t0 = __now_ms;
    }

    phase = (uint32_t)(((__now_ms - t0) / 2000u) % 4u);   /* 每 2 s 换一相 */

    switch (phase)
    {
    case 0u:    /* A 吸合 */
        Relay_Apply(RELAY_OUT_PA0, true);
        Relay_Apply(RELAY_OUT_PA2, false);
        break;
    case 1u:    /* A 断开 */
        Relay_Apply(RELAY_OUT_PA0, false);
        Relay_Apply(RELAY_OUT_PA2, false);
        break;
    case 2u:    /* B 吸合 */
        Relay_Apply(RELAY_OUT_PA0, false);
        Relay_Apply(RELAY_OUT_PA2, true);
        break;
    default:    /* B 断开 */
        Relay_Apply(RELAY_OUT_PA0, false);
        Relay_Apply(RELAY_OUT_PA2, false);
        break;
    }
}
#endif

/* ============================================================================
 * 四、对外接口
 * ========================================================================== */

void Relay_Init(void)
{
    s_on[RELAY_OUT_PA0]  = false;
    s_on[RELAY_OUT_PA2]  = false;
    s_on[RELAY_OUT_PE9]  = false;
    s_on[RELAY_OUT_PE13] = false;
    s_inited = true;

    /* 上电默认断开(PA0/PA2 非上楼梯断开; PE9 夹爪张开; PE13 吸盘关闭) */
    Relay_Apply(RELAY_OUT_PA0, false);
    Relay_Apply(RELAY_OUT_PA2, false);
    Relay_Apply(RELAY_OUT_PE9, false);
    Relay_Apply(RELAY_OUT_PE13, false);
}

void Relay_Task(void)
{
    if (!s_inited)
    {
        return;
    }

#if RELAY_BENCH_MODE
    Relay_Bench_Tick((uint32_t)Timestamp_Get_Ms());
#endif

    /* (临时测试模式的调用已注释,见文件上方"三、临时测试模式") */

    /* 每拍无条件重写期望电平:幂等,防被别处改掉/上电毛刺 */
    Relay_Write_Pin(RELAY_OUT_PA0,  s_on[RELAY_OUT_PA0]);
    Relay_Write_Pin(RELAY_OUT_PA2,  s_on[RELAY_OUT_PA2]);
    Relay_Write_Pin(RELAY_OUT_PE9,  s_on[RELAY_OUT_PE9]);
    Relay_Write_Pin(RELAY_OUT_PE13, s_on[RELAY_OUT_PE13]);
}

void Relay_Set(Enum_Relay_Out __idx, bool __on)
{
    Relay_Apply(__idx, __on);
}

bool Relay_Get(Enum_Relay_Out __idx)
{
    if (__idx >= RELAY_OUT_NUM)
    {
        return false;
    }
    return s_on[__idx];
}

void Relay_All_Off(void)
{
    Relay_Apply(RELAY_OUT_PA0, false);
    Relay_Apply(RELAY_OUT_PA2, false);
    Relay_Apply(RELAY_OUT_PE9, false);
    Relay_Apply(RELAY_OUT_PE13, false);
}

void Relay_Apply_Stair_State(uint8_t __state)
{
    bool pa0;
    bool pa2;

    /* 规格原文:
       PA0:状态 1~6、8~13 吸合;状态 7、14 断开;非上楼梯(state=0)断开
       PA2:状态 2 起步 → 状态 13 结束全程吸合;状态 1、14、非上楼梯断开
       (状态 12 的 800 ms 停顿、状态 13 后的 1 s 都还属于 12/13 ⇒ 保持吸合) */
    pa0 = ((__state >= 1u) && (__state <= 6u)) ||
          ((__state >= 8u) && (__state <= 13u));
    pa2 = (__state >= 2u) && (__state <= 13u);

    Relay_Apply(RELAY_OUT_PA0, pa0);
    Relay_Apply(RELAY_OUT_PA2, pa2);
}

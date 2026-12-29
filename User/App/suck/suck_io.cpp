/* ============================================================================
 * suck_io.cpp — 把 USART10 的 PE2/PE3 抢过来当普通 GPIO 输出
 *
 *   PE2 = 吸气阀     PE3 = 喷气阀   (互斥, 不会同时打开)
 *
 * 做法(全部是 HAL 公共 API, 不改任何底层文件):
 *   ① HAL_UART_DeInit(&huart10)   —— 让 USART10 释放 PE2/PE3 的复用功能
 *   ② HAL_GPIO_Init(GPIOE, ...)   —— 两个脚配成推挽输出
 *   ③ 之后用 HAL_GPIO_WritePin 写
 *
 * 改回串口: suck_io.h 的 SUCK_IO_ENABLE 改 0, laser_task.h 的 LASER_ENABLE 改 1。
 * ========================================================================== */

#include "suck_io.h"

#include "main.h"       /* GPIOE / GPIO_PIN_2 / GPIO_PIN_3 */
#if SUCK_IO_TAKEOVER_UART
#include "usart.h"      /* huart10:要在这里被 DeInit 掉(MX 里删掉 USART10 后本行不再需要) */
#endif

#if SUCK_IO_ENABLE

static uint8_t s_mode  = SUCK_MODE_OFF;
static uint8_t s_level = 0u;      /* bit0 = PE2, bit1 = PE3 */

#define SUCK_PIN_BLOW       GPIO_PIN_2      /* PE2 = 喷气(实车确认) */
#define SUCK_PIN_SPARE      GPIO_PIN_3      /* PE3 = 备用, 恒 0 */

static inline GPIO_PinState On_State(void)
{
#if SUCK_IO_ACTIVE_HIGH
    return GPIO_PIN_SET;
#else
    return GPIO_PIN_RESET;
#endif
}

static inline GPIO_PinState Off_State(void)
{
#if SUCK_IO_ACTIVE_HIGH
    return GPIO_PIN_RESET;
#else
    return GPIO_PIN_SET;
#endif
}

extern "C" void Suck_IO_Init(void)
{
#if SUCK_IO_TAKEOVER_UART
    /* ① 关掉 USART10(可能已启动 DMA/中断接收, 先彻底停掉再动引脚) */
    (void)HAL_UART_DeInit(&huart10);

    /* ② 引脚重配成推挽输出(运行时抢过来的情况才需要自己配) */
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef gpio = { 0 };
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = SUCK_PIN_BLOW;
    HAL_GPIO_Init(GPIOE, &gpio);
    gpio.Pin = SUCK_PIN_SPARE;
    HAL_GPIO_Init(GPIOE, &gpio);
#else
    /* CubeMX 已经把 PE2/PE3 配成 GPIO_Output(MX_GPIO_Init 里做过), 这里只保证初始电平 */
#endif

    /* ③ 上电默认: 两路都停(不吸也不喷) */
    Suck_Set_Mode(SUCK_MODE_OFF);
}

extern "C" void Suck_Set_Mode(uint8_t __mode)
{
    GPIO_PinState blow = Off_State();

    switch (__mode)
    {
    case SUCK_MODE_BLOW:   blow = On_State();  break;   /* PE2 = 1 喷气 */
    case SUCK_MODE_VACUUM: __mode = SUCK_MODE_OFF; break; /* 本模块不做吸气(PE3 经 relay_task 负责) */
    default:               __mode = SUCK_MODE_OFF; break;
    }

    HAL_GPIO_WritePin(GPIOE, SUCK_PIN_BLOW, blow);
    /* 注意: PE3 已交由 relay_task 驱动机械臂吸盘, 本模块不再写 PE3 */

    s_mode  = __mode;
    s_level = (uint8_t)((blow == GPIO_PIN_SET) ? 0x01u : 0x00u);   /* bit0 = PE2 */
}

extern "C" void Suck_Set(bool __on)
{
    Suck_Set_Mode(__on ? SUCK_MODE_BLOW : SUCK_MODE_OFF);   /* on = 喷气 */
}

extern "C" uint8_t Suck_Get_Mode(void)
{
    return s_mode;
}

extern "C" uint8_t Suck_Get_Level(void)
{
    return s_level;
}

#else /* SUCK_IO_ENABLE == 0: 完全不碰这两个脚 */

extern "C" void Suck_IO_Init(void) { }
extern "C" void Suck_Set_Mode(uint8_t __mode) { (void)__mode; }
extern "C" void Suck_Set(bool __on) { (void)__on; }
extern "C" uint8_t Suck_Get_Mode(void) { return SUCK_MODE_OFF; }
extern "C" uint8_t Suck_Get_Level(void) { return 0u; }

#endif /* SUCK_IO_ENABLE */

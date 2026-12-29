/* ============================================================================
 * suck_io.h — USART10 引脚(PE2/PE3)复用为普通 GPIO 输出, 驱动吸盘/喷气继电器
 *
 * 两路独立输出(互斥):
 *   PE2 = **喷气阀**   PE3 = 备用(恒 0)
 *   吸取由另一路继电器 PE13(relay_task)负责
 *
 *   吸气: PE2 = 有效, PE3 = 无效
 *   喷气: PE2 = 无效, PE3 = 有效
 *   停止: 两路都无效
 *
 * 【为什么要有这个文件】
 *   原设计 USART10(PE2=RX, PE3=TX) 接激光测距模块。现在这两个脚接吸盘/喷气继电器,
 *   但用户要求**保留串口代码**, 所以:
 *     - 不在 CubeMX 里改配置(不重新生成 Core/**);
 *     - 由本模块在运行时把 USART10 关掉(HAL_UART_DeInit), 再把 PE2/PE3 重配成推挽输出。
 *   把 SUCK_IO_ENABLE 置 0 就完全不碰这两个脚, USART10 原样可用。
 *
 * 说明 / 坑 / 上板自检 见同目录 suck_io.md
 * ========================================================================== */

#ifndef SUCK_IO_H
#define SUCK_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 1 = 接管 PE2/PE3 做 GPIO 输出; 0 = 完全不碰(激光/串口可用) */
#define SUCK_IO_ENABLE          1

/* ★ 这一位要跟着 CubeMX 的配置改:
 *   1 = **不改 MX**, 由本模块在运行时 HAL_UART_DeInit(&huart10) 把 PE2/PE3 抢过来
 *       (需要 usart.h 里还有 huart10; 现在就是这个状态)
 *   0 = **已在 CubeMX 里把 PE2/PE3 配成 GPIO_Output**(USART10 已删除)
 *       -> 不再引用 huart10, 只写电平; 否则 huart10 不存在会编译不过
 */
#define SUCK_IO_TAKEOVER_UART   0   /* CubeMX 已把 PE2/PE3 配成 GPIO_Output(USART10 已删除), 不再引用 huart10 */

/* 继电器极性: 1 = 高电平有效(吸合), 0 = 低电平有效 */
#define SUCK_IO_ACTIVE_HIGH     1

/* 输出模式
 *   实车确认: 吸取 = PE13(relay_task 的 RELAY_OUT_PE13), 喷气 = **PE2**(本模块)
 *   PE3 目前没接负载, 恒为 0(留着备用, 接线时不占用)
 */
#define SUCK_MODE_OFF           0u   /* 不喷气: PE2=0, PE3=0 */
#define SUCK_MODE_BLOW          1u   /* 喷气:   PE2=1, PE3=0 */
#define SUCK_MODE_VACUUM        2u   /* 兼容旧名: 本模块不做吸气, 等同 OFF(吸由 PE13 负责) */

/**
 * @brief 初始化: 关掉 USART10 → PE2/PE3 配推挽输出 → 两路都置"停止"
 */
void Suck_IO_Init(void);

/**
 * @brief 设置工作模式(吸气/喷气/停止)
 */
void Suck_Set_Mode(uint8_t __mode);

/**
 * @brief 兼容旧接口: on = 吸气, off = 停止
 */
void Suck_Set(bool __on);

/** @brief 当前模式 */
uint8_t Suck_Get_Mode(void);

/** @brief 最近一次实际写出的两路电平 (bit0=PE2, bit1=PE3) */
uint8_t Suck_Get_Level(void);

#ifdef __cplusplus
}
#endif

#endif // SUCK_IO_H

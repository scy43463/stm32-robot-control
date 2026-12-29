/* ============================================================================
 * laser_task.h — 激光测距模块(PLS-A60,USART10 @19200 8N1,二进制帧协议)
 * 说明 / 用法 / 坑 / 上板自检 见同目录 laser_task.md
 * ========================================================================== */

#ifndef LASER_TASK_H
#define LASER_TASK_H

/* ============================================================================
 * ★ LASER_ENABLE = 0 : 整个激光测距模块停用
 *   原因: PE2/PE3 (USART10 的 RX/TX) 要改配成普通 GPIO 输出去驱动继电器.
 *   CubeMX 重新生成后 huart10 / MX_USART10_UART_Init 会消失, 本文件里所有
 *   HAL_UART_xxx(&huart10) 都会编译不过, 所以用这个开关把实现整体关掉;
 *   对外的 API 保留(返回"无数据"), 这样 debug_task 等调用方不用改.
 *   要恢复激光: 把下面改成 1, 并在 CubeMX 里把 PE2/PE3 配回 USART10.
 * ========================================================================== */
#define LASER_ENABLE            0

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化:清状态 + 启动 USART10 的单字节中断接收
 * @note 在 Robot_Init() 里调;必须在 MX_USART10_UART_Init() 之后
 */
void Laser_Init(void);

/**
 * @brief 跑一拍(非阻塞):收二进制帧 → 校验 → 解析距离/信号质量
 * @note 由 ROBOT 任务(500 Hz)调;上电序列(0x55 → 开激光 → 连续测量)在内部自动分步
 */
void Laser_Task(void);

/**
 * @brief 最近一次有效测距
 * @return 距离 [mm];< 0 = 还没有有效数据
 */
int32_t Laser_Get_Mm(void);

/** @brief 当前数据是否有效(收到过至少一帧) */
bool Laser_Is_Valid(void);

/** @brief 成功解析次数 / 超时失败次数 / 累计收到的字节数(诊断用) */
uint32_t Laser_Get_Ok_Count(void);
uint32_t Laser_Get_Err_Count(void);
uint32_t Laser_Get_Rx_Bytes(void);

/** @brief 当前正在用的波特率(自动换波特率时会变;诊断用) */
uint32_t Laser_Get_Baud(void);

/** @brief 最近一次从模块收到的完整文本行(诊断用,只读) */
const char *Laser_Get_Last_Line(void);

#ifdef __cplusplus
}
#endif

#endif // LASER_TASK_H

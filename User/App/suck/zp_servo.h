/* ============================================================================
 * zp_servo.h — 众灵 ZP 系列串行总线舵机 App 层控制接口 (USART1 / PA9, 115200 8N1)
 *
 * 【协议】ASCII 文本协议 (见资料 众灵舵机使用手册):
 *   - 位置控制: #%03uP%04uT%04u!   (ID: 000~254, 255=广播; P: 0500~2500; T: 0000~9999 ms)
 *   - 停止:     #%03uPDST!
 *   - 释力:     #%03uPULK!
 *   - 恢复扭力: #%03uPULR!
 *
 * 说明 / 接线 / 上板自检 见同目录 zp_servo.md
 * ========================================================================== */

#ifndef ZP_SERVO_H
#define ZP_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZP_SERVO_ENABLE         1u
#define ZP_SERVO_UART_HANDLE    (&huart1) /* 移植时只需改此串口句柄(115200 8N1) */
#define ZP_SERVO_ID_DEFAULT     255u    /* 255 = 广播(适配任意出厂 ID) */
#define ZP_SERVO_POS_MIN        500u
#define ZP_SERVO_POS_MID        1500u
#define ZP_SERVO_POS_MAX        2500u

/* 末端 180° 翻转位姿与速度配置(270° 模式: 500=0°, 1833=+180°) */
#define ZP_SERVO_HOME_POS       500u    /* 0° 基准位(上电校准位 & 放下后回位) */
#define ZP_SERVO_FLIP_POS       1833u   /* +180° 翻转位(完全抓起物体后转到此位) */
#define ZP_SERVO_BOOT_HOME_MS   600u    /* 上电首次回 0° 校准耗时 [ms] */
#define ZP_SERVO_FAST_MS        350u    /* 抓起转 180° / 放下回 0° 极速耗时 [ms] */

typedef enum
{
    ZP_CMD_NONE    = 0u,
    ZP_CMD_MOVE    = 1u,    /* 转动到 pos, 耗时 time_ms */
    ZP_CMD_STOP    = 2u,    /* 停止 */
    ZP_CMD_RELEASE = 3u,    /* 释力 */
    ZP_CMD_RECOVER = 4u,    /* 恢复扭力 */
} Zp_Servo_Cmd_e;

/* SWD 在线测试命令槽 (先写 id/pos/time_ms/cmd, 最后递增 seq 触发) */
typedef struct
{
    uint32_t seq;
    uint32_t cmd;           /* Zp_Servo_Cmd_e */
    uint32_t id;            /* 0..255 (255 = 广播) */
    uint32_t pos;           /* 500..2500 */
    uint32_t time_ms;       /* 0..9999 */
    uint32_t ack_seq;
    uint32_t tx_count;      /* 累计发送帧数 */
    uint32_t last_err;      /* 0 = HAL_OK */
} Zp_Servo_Lab_t;

extern volatile Zp_Servo_Lab_t g_zp_lab;

void Zp_Servo_Init(void);
void Zp_Servo_Task(void);

bool Zp_Servo_Set_Pos(uint8_t __id, uint16_t __pos, uint16_t __time_ms);
bool Zp_Servo_Stop(uint8_t __id);
bool Zp_Servo_Release(uint8_t __id);
bool Zp_Servo_Recover(uint8_t __id);

/* 非阻塞联动接口(供 arm_task 500Hz 控制环直接调用, 实际串口发送在 Zp_Servo_Task 中执行):
 *   - Zp_Servo_Goto_180() : 物体完全抓起后极速转 180°, 同时锁死上电校准不再触发
 *   - Zp_Servo_Goto_Home(): 物体放下并抬离后按原路极速转回 0° */
void Zp_Servo_Goto_180(void);
void Zp_Servo_Goto_Home(void);

#ifdef __cplusplus
}
#endif

#endif /* ZP_SERVO_H */

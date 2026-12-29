/* ============================================================================
 * zp_servo.cpp — 众灵 ZP 系列串行总线舵机 App 层驱动 (USART1 / PA9, 115200)
 * ========================================================================== */

#include "suck/zp_servo.h"

#include "msg_center/msg_center.h" /* 订阅 MSG_TOPIC_END_SERVO, 与 arm_task 完全解耦 */
#include "usart.h"                 /* huart1: PA9=TX / PA10=RX, 115200 8N1 */

#include <stdio.h>
#include <string.h>

static_assert(sizeof(Msg_End_Servo_Cmd_t) <= MSG_SLOT_SIZE, "Msg_End_Servo_Cmd_t exceeds MSG_SLOT_SIZE");

volatile Zp_Servo_Lab_t g_zp_lab = { 0u, 0u, 255u, 500u, 350u, 0u, 0u, 0u };

#if ZP_SERVO_ENABLE

static volatile uint8_t  s_boot_home_done = 0u;   /* 1 = 已完成上电回 0° 校准(全周期仅一次) */
static volatile uint8_t  s_req_pending    = 0u;   /* 1 = 有异步转动请求 */
static volatile uint16_t s_req_pos        = ZP_SERVO_HOME_POS;
static volatile uint16_t s_req_ms         = ZP_SERVO_FAST_MS;
static uint32_t          s_msg_seq        = 0u;   /* MSG_TOPIC_END_SERVO 订阅序号 */
static uint8_t           s_tx_buf[24];            /* 静态中断发送缓冲, 供 HAL_UART_Transmit_IT 使用 */
static bool              s_use_it_tx      = false;/* Init 阶段用同步发, 调度器运行后改非阻塞 IT 发 */

static uint16_t Clamp_U16(uint32_t __v, uint16_t __lo, uint16_t __hi)
{
    if (__v < (uint32_t)__lo) { return __lo; }
    if (__v > (uint32_t)__hi) { return __hi; }
    return (uint16_t)__v;
}

static bool Zp_Send_Raw(const char *__str)
{
    if (__str == nullptr) { return false; }
    const uint16_t len = (uint16_t)strlen(__str);
    if ((len == 0u) || (len > sizeof(s_tx_buf))) { return false; }

    /* 运行期使用非阻塞 HAL_UART_Transmit_IT, 避免 1.3 ms 同步阻塞拖慢 500 Hz Robot_Task */
    HAL_StatusTypeDef st;
    if (s_use_it_tx)
    {
        if (ZP_SERVO_UART_HANDLE->gState != HAL_UART_STATE_READY)
        {
            g_zp_lab.last_err = (uint32_t)HAL_BUSY;
            return false;
        }
        memcpy(s_tx_buf, __str, len);
        st = HAL_UART_Transmit_IT(ZP_SERVO_UART_HANDLE, s_tx_buf, len);
    }
    else
    {
        st = HAL_UART_Transmit(ZP_SERVO_UART_HANDLE, (uint8_t *)__str, len, 10u);
    }
    g_zp_lab.last_err = (uint32_t)st;
    if (st == HAL_OK)
    {
        g_zp_lab.tx_count++;
        return true;
    }
    return false;
}

extern "C" void Zp_Servo_Init(void)
{
    g_zp_lab.ack_seq  = g_zp_lab.seq;
    g_zp_lab.tx_count = 0u;
    g_zp_lab.last_err = 0u;
    s_boot_home_done  = 0u;
    s_req_pending     = 0u;
    s_use_it_tx       = false;
    /* 上电立即执行一次回 0° 校准(之后由 s_boot_home_done=1 锁死, 抓取期间永不再校准) */
    (void)Zp_Servo_Set_Pos(ZP_SERVO_ID_DEFAULT, ZP_SERVO_HOME_POS, ZP_SERVO_BOOT_HOME_MS);
    s_boot_home_done  = 1u;
    s_use_it_tx       = true;   /* 初始化完成后切为非阻塞中断发送 */
}

extern "C" void Zp_Servo_Goto_180(void)
{
    s_boot_home_done = 1u;   /* 一旦开始抓取/翻转, 彻底禁止任何上电校准 */
    s_req_pos        = ZP_SERVO_FLIP_POS;
    s_req_ms         = ZP_SERVO_FAST_MS;
    s_req_pending    = 1u;
}

extern "C" void Zp_Servo_Goto_Home(void)
{
    s_boot_home_done = 1u;
    s_req_pos        = ZP_SERVO_HOME_POS;
    s_req_ms         = ZP_SERVO_FAST_MS;
    s_req_pending    = 1u;
}

extern "C" bool Zp_Servo_Set_Pos(uint8_t __id, uint16_t __pos, uint16_t __time_ms)
{
    char buf[24];
    const uint16_t p = Clamp_U16(__pos, ZP_SERVO_POS_MIN, ZP_SERVO_POS_MAX);
    const uint16_t t = Clamp_U16(__time_ms, 0u, 9999u);
    (void)snprintf(buf, sizeof(buf), "#%03uP%04uT%04u!", (unsigned)__id, (unsigned)p, (unsigned)t);
    return Zp_Send_Raw(buf);
}

extern "C" bool Zp_Servo_Stop(uint8_t __id)
{
    char buf[16];
    (void)snprintf(buf, sizeof(buf), "#%03uPDST!", (unsigned)__id);
    return Zp_Send_Raw(buf);
}

extern "C" bool Zp_Servo_Release(uint8_t __id)
{
    char buf[16];
    (void)snprintf(buf, sizeof(buf), "#%03uPULK!", (unsigned)__id);
    return Zp_Send_Raw(buf);
}

extern "C" bool Zp_Servo_Recover(uint8_t __id)
{
    char buf[16];
    (void)snprintf(buf, sizeof(buf), "#%03uPULR!", (unsigned)__id);
    return Zp_Send_Raw(buf);
}

extern "C" void Zp_Servo_Task(void)
{
    /* ① 订阅 msg_center 末端旋转话题(机械臂 / 上位机 / 遥控器均可发布, 完全解耦) */
    if (Msg_Is_New(MSG_TOPIC_END_SERVO, s_msg_seq))
    {
        Msg_End_Servo_Cmd_t mc;
        if (Msg_Latest(MSG_TOPIC_END_SERVO, &mc, (uint16_t)sizeof(mc), &s_msg_seq))
        {
            const uint8_t  id  = (mc.id == 255u) ? ZP_SERVO_ID_DEFAULT : mc.id;
            const uint16_t tms = (mc.time_ms > 0u) ? mc.time_ms : ZP_SERVO_FAST_MS;
            s_boot_home_done = 1u;
            switch ((Enum_Msg_End_Servo_Action)mc.action)
            {
            case MSG_END_SERVO_FLIP_180: (void)Zp_Servo_Set_Pos(id, ZP_SERVO_FLIP_POS, tms); break;
            case MSG_END_SERVO_HOME:     (void)Zp_Servo_Set_Pos(id, ZP_SERVO_HOME_POS, tms); break;
            case MSG_END_SERVO_MOVE:     (void)Zp_Servo_Set_Pos(id, mc.pos, tms);            break;
            case MSG_END_SERVO_STOP:     (void)Zp_Servo_Stop(id);                            break;
            case MSG_END_SERVO_RELEASE:  (void)Zp_Servo_Release(id);                         break;
            case MSG_END_SERVO_RECOVER:  (void)Zp_Servo_Recover(id);                         break;
            default: break;
            }
        }
    }

    /* ② 兼容直接异步接口(Zp_Servo_Goto_180 / Zp_Servo_Goto_Home) */
    if (s_req_pending != 0u)
    {
        const uint16_t pos = s_req_pos;
        const uint16_t tms = s_req_ms;
        s_req_pending = 0u;
        (void)Zp_Servo_Set_Pos(ZP_SERVO_ID_DEFAULT, pos, tms);
    }

    /* ② 处理 SWD 在线测试命令槽 */
    const uint32_t seq = g_zp_lab.seq;
    if (seq == g_zp_lab.ack_seq) { return; }

    const uint8_t  id  = (uint8_t)(g_zp_lab.id & 0xFFu);
    const uint16_t pos = Clamp_U16(g_zp_lab.pos, ZP_SERVO_POS_MIN, ZP_SERVO_POS_MAX);
    const uint16_t tms = Clamp_U16(g_zp_lab.time_ms, 0u, 9999u);

    switch ((Zp_Servo_Cmd_e)g_zp_lab.cmd)
    {
    case ZP_CMD_MOVE:    (void)Zp_Servo_Set_Pos(id, pos, tms); break;
    case ZP_CMD_STOP:    (void)Zp_Servo_Stop(id);              break;
    case ZP_CMD_RELEASE: (void)Zp_Servo_Release(id);           break;
    case ZP_CMD_RECOVER: (void)Zp_Servo_Recover(id);           break;
    default: break;
    }

    g_zp_lab.ack_seq = seq;
}

#else

extern "C" void Zp_Servo_Init(void) {}
extern "C" void Zp_Servo_Task(void) {}
extern "C" bool Zp_Servo_Set_Pos(uint8_t __id, uint16_t __pos, uint16_t __time_ms) { (void)__id; (void)__pos; (void)__time_ms; return false; }
extern "C" bool Zp_Servo_Stop(uint8_t __id) { (void)__id; return false; }
extern "C" bool Zp_Servo_Release(uint8_t __id) { (void)__id; return false; }
extern "C" bool Zp_Servo_Recover(uint8_t __id) { (void)__id; return false; }
extern "C" void Zp_Servo_Goto_180(void) {}
extern "C" void Zp_Servo_Goto_Home(void) {}

#endif /* ZP_SERVO_ENABLE */

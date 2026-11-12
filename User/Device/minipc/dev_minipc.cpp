//
// dev_minipc.cpp — miniPC 通信(USB CDC:字节流接收 + 帧解析 + 发布到 msg_center)
// 说明 / 用法 / 坑 见同目录 dev_minipc.md
//

#include "dev_minipc.h"

#include "bsp_timestamp.h"
#include "crc8.h"
#include "crc_ccitt.h"
#include "msg_center.h"
#include "usbd_cdc_if.h"        /* CDC_Transmit_HS */

#include "main.h"               /* __get_PRIMASK */

#include <string.h>

static_assert(sizeof(MiniPC_Data_t) <= MSG_SLOT_SIZE, "MiniPC_Data_t 超过 MSG_SLOT_SIZE");

/* ============================================================================
 * 接收缓存:USB CDC 是**字节流**(一次回调可能是半帧、也可能是好几帧)
 *   ⇒ ISR 只往这里搬字节;真正的组帧/校验放在 MiniPC_Task() 里做
 * ========================================================================== */

#define MINIPC_RX_BUF_SIZE    256u

static uint8_t s_rx[MINIPC_RX_BUF_SIZE];
static volatile uint16_t s_rx_len = 0u;
static volatile uint32_t s_rx_overflow = 0u;

static MiniPC_Data_t s_host;
static uint32_t s_published_seq = 0u;

/* ============================================================================
 * ISR 入口(只搬运,不解析、不打印、不阻塞)
 * ========================================================================== */

extern "C" void MiniPC_Rx_Callback(uint8_t *__buf, uint16_t __len)
{
    uint32_t primask;
    uint16_t i;

    if ((__buf == nullptr) || (__len == 0u))
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    for (i = 0u; i < __len; i++)
    {
        if (s_rx_len < MINIPC_RX_BUF_SIZE)
        {
            s_rx[s_rx_len] = __buf[i];
            s_rx_len++;
        }
        else
        {
            s_rx_overflow++;        /* 缓存满了:记一笔并从 0 重来(下次任务里会发现帧头对不上而丢掉) */
            s_rx_len = 0u;
            break;
        }
    }

    __set_PRIMASK(primask);
}

/* ============================================================================
 * 内部:丢掉缓存开头 n 个字节(临界区保护,因为 ISR 在尾部追加)
 * ========================================================================== */

static void MiniPC_Drop(uint16_t __n)
{
    uint32_t primask;
    uint16_t len;

    primask = __get_PRIMASK();
    __disable_irq();

    len = s_rx_len;
    if (__n >= len)
    {
        s_rx_len = 0u;
    }
    else
    {
        memmove(s_rx, &s_rx[__n], (size_t)(len - __n));
        s_rx_len = (uint16_t)(len - __n);
    }

    __set_PRIMASK(primask);
}

/* ============================================================================
 * 内部:按 cmd_id 解包
 * ========================================================================== */

static void MiniPC_Dispatch(uint16_t __cmd_id, const uint8_t *__data, uint16_t __len)
{
    switch (__cmd_id)
    {
    case MINIPC_ID_CMD:
        if (__len == sizeof(MiniPC_Cmd_Payload_t))
        {
            memcpy(&s_host.Cmd, __data, sizeof(MiniPC_Cmd_Payload_t));
        }
        else
        {
            s_host.Reject_Count++;
        }
        break;

    case MINIPC_ID_TARGET:
    default:
        break;      /* 预留:以后加 case */
    }
}

/* ============================================================================
 * 对外接口
 * ========================================================================== */

bool MiniPC_Init(void)
{
    memset(&s_host, 0, sizeof(s_host));
    memset(s_rx, 0, sizeof(s_rx));
    s_rx_len = 0u;
    s_rx_overflow = 0u;
    s_published_seq = 0u;
    s_host.Online = false;
    return true;
}

void MiniPC_Task(void)
{
    uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();
    uint16_t guard = 0u;

    /* ① 组帧解析:循环处理缓存里所有**完整**的帧(半帧就退出等下次) */
    while (guard++ < 8u)
    {
        uint16_t data_len;
        uint32_t total;
        uint16_t cmd_id;
        uint16_t crc16;

        if (s_rx_len < MINIPC_MIN_FRAME)
        {
            break;
        }

        /* 帧头不对:丢一个字节继续找 */
        if (s_rx[0] != MINIPC_SOF)
        {
            s_host.Reject_Count++;
            MiniPC_Drop(1u);
            continue;
        }

        data_len = (uint16_t)((uint16_t)s_rx[1] | ((uint16_t)s_rx[2] << 8));
        total = (uint32_t)data_len + 5u;
        if ((data_len < 4u) || (total > MINIPC_RX_BUF_SIZE))
        {
            s_host.Reject_Count++;      /* 长度非法:丢一个字节重新找头 */
            MiniPC_Drop(1u);
            continue;
        }
        if (s_rx_len < total)
        {
            break;                      /* 还没收齐 */
        }

        /* CRC8:字节 0~3 */
        if (crc8(s_rx, 4u) != s_rx[4])
        {
            s_host.Crc8_Errors++;
            MiniPC_Drop(1u);              /* 可能是"帧头撞上了数据",丢一个字节继续找 */
            continue;
        }

        cmd_id = (uint16_t)((uint16_t)s_rx[5] | ((uint16_t)s_rx[6] << 8));
        crc16 = (uint16_t)((uint16_t)s_rx[total - 2u] | ((uint16_t)s_rx[total - 1u] << 8));

        /* CRC16:字节 5 ~ total-3 */
        if (crc_ccitt(&s_rx[5], (size_t)(total - 7u)) != crc16)
        {
            s_host.Crc16_Errors++;
            MiniPC_Drop((uint16_t)total); /* 整帧丢掉 */
            continue;
        }

        MiniPC_Dispatch(cmd_id, &s_rx[7], (uint16_t)(data_len - 4u));
        s_host.Rx_Frames++;
        s_host.Last_Rx_Ms = now_ms;
        s_host.Online = true;
        s_host.Seq++;
        MiniPC_Drop((uint16_t)total);
    }

    /* ② 掉线判定 */
    if ((s_host.Rx_Frames == 0u) || ((uint32_t)(now_ms - s_host.Last_Rx_Ms) > MINIPC_LOST_TIMEOUT_MS))
    {
        if (s_host.Online)
        {
            s_host.Lost_Count++;
        }
        s_host.Online = false;
    }

    /* ③ 有新帧才发布(避免刷满环形数组) */
    if (s_host.Seq != s_published_seq)
    {
        s_published_seq = s_host.Seq;
        (void)Msg_Publish(MSG_TOPIC_MINIPC, &s_host, (uint16_t)sizeof(s_host));
    }
}

const MiniPC_Data_t *MiniPC_Get(void)
{
    return &s_host;
}

bool MiniPC_Is_Online(void)
{
    return s_host.Online;
}

bool MiniPC_Send(const void *__data, uint16_t __len)
{
    if ((__data == nullptr) || (__len == 0u))
    {
        return false;
    }
    /* USB 忙时返回 USBD_BUSY ⇒ 这里直接返回 false,调用方自己决定要不要重发 */
    return (CDC_Transmit_HS((uint8_t *)__data, __len) == USBD_OK);
}

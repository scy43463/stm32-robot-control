//
// laser_task.cpp — PLS-A60 激光测距模块驱动(USART10 @19200 8N1)
//
// 【协议:2026-11-09 按《PLS-A60 产品手册》重写】
//   帧格式(主/从通用):  0xAA | 地址 | 寄存器(2,大端) | 有效字数(2,大端) | 数据(2×N) | 校验
//     校验 = 除首字节 0xAA 外所有字节之和(丢溢出)
//   错误帧:首字节 0xEE(内容为状态码,见手册 5.6)
//
//   本驱动用到的命令:
//     自动波特率: 单字节 0x55(上电后主控发一次)
//     连续自动测量: AA 00 00 20 00 01 00 04 25
//     单次自动测量: AA 00 00 20 00 01 00 00 21
//     退出连续测量: 单字节 0x58('X')
//     打开激光:    AA 00 01 BE 00 01 00 01 C1
//     关闭激光:    AA 00 01 BE 00 01 00 00 C0
//
//   测量结果帧: AA 00 00 22 00 03 | d0 d1 d2 d3 | SQ(2) | sum
//     d0..d3 = 距离[mm],大端(如 00 00 04 D2 = 1234mm)
//     SQ     = 信号质量,越小越可靠
//
// 说明 / 坑 / 上板自检 见同目录 laser_task.md
//

#include "laser/laser_task.h"

#include "usart.h"              /* huart10:USART10,PE2=RX / PE3=TX,19200 8N1 */
#include "bsp_timestamp.h"      /* Timestamp_Get_Ms() */

#include <string.h>

/* ============================================================================
 * 一、配置
 * ========================================================================== */

#define LASER_BAUD              19200u
#define LASER_RX_RING_SIZE      256u
#define LASER_RETRY_MS          1000u   /* 这么久没数据 ⇒ 重新发命令 */
#define LASER_FRAME_MAX_PAYLOAD 16u     /* 最大有效字数(1 字 = 2 字节) */

/* 命令/寄存器 */
#define LASER_HDR_REQ           0xAAu
#define LASER_HDR_ERR           0xEEu
#define LASER_REG_MEA_RESULT    0x0022u
#define LASER_CMD_AUTOBAUD      0x55u
#define LASER_CMD_STOP_CONT     0x58u   /* 'X' 退出连续测量 */

static const uint8_t s_cmd_measure_cont[] =
{
    0xAAu, 0x00u, 0x00u, 0x20u, 0x00u, 0x01u, 0x00u, 0x04u, 0x25u   /* 连续自动 */
};

static const uint8_t s_cmd_measure_once[] =
{
    0xAAu, 0x00u, 0x00u, 0x20u, 0x00u, 0x01u, 0x00u, 0x00u, 0x21u   /* 单次自动 */
};

/* 打开激光器(手册 4.4.9:寄存器 0x01BE,0x01 = 开)
   手册没写默认是开还是关;这里显式打开一次,保证激光点亮 */
static const uint8_t s_cmd_laser_on[] =
{
    0xAAu, 0x00u, 0x01u, 0xBEu, 0x00u, 0x01u, 0x00u, 0x01u, 0xC1u
};

/* ============================================================================
 * 二、内部状态
 * ========================================================================== */

static volatile uint8_t  s_ring[LASER_RX_RING_SIZE];
static volatile uint16_t s_ring_w = 0u;
static volatile uint16_t s_ring_r = 0u;
static uint8_t  s_rx_byte = 0u;         /* HAL 单字节接收缓冲(中断写) */

/* 诊断:最近 64 个原始字节(环形),不管解析成功与否都记 —— 用 SWD 直接读 */
static uint8_t  s_hist[64];
static uint8_t  s_hist_w = 0u;

static volatile bool     s_line_ready = false;   /* 兼容旧接口:收到一帧就置位 */
static char              s_last_line[96];        /* 最近一帧的文本摘要(诊断) */

static int32_t  s_mm = -1;
static bool     s_valid = false;
static uint32_t s_ok_count = 0u;
static uint32_t s_err_count = 0u;
static uint32_t s_rx_bytes = 0u;
static uint32_t s_state_ms = 0u;
static uint16_t s_sq = 0xFFFFu;

/* 帧解析状态机 */
static uint8_t  s_frame[6u + (LASER_FRAME_MAX_PAYLOAD * 2u) + 1u];
static uint8_t  s_frame_len = 0u;       /* 已收字节数 */
static uint8_t  s_frame_need = 0u;      /* 还需要多少字节(0 = 还没确定) */
static uint8_t  s_frame_payload = 0u;   /* 有效字数 */

static bool     s_inited = false;
static uint8_t  s_boot_step = 0u;      /* 上电命令序列:0=待发 0x55,1=已发,2=已开激光,3=已启动测量 */
static uint32_t s_boot_ms = 0u;

/* ============================================================================
 * 三、底层收发
 * ========================================================================== */

#if LASER_ENABLE
extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart10)
    {
        const uint8_t  b = s_rx_byte;
        const uint16_t w = s_ring_w;

        s_rx_bytes++;
        s_ring[w] = b;
        s_ring_w = (uint16_t)((w + 1u) % LASER_RX_RING_SIZE);

        s_hist[s_hist_w] = b;
        s_hist_w = (uint8_t)((s_hist_w + 1u) % 64u);

        (void)HAL_UART_Receive_IT(&huart10, &s_rx_byte, 1u);
    }
}
#endif /* LASER_ENABLE */

#if LASER_ENABLE
static void Laser_Send_Buf(const uint8_t *__buf, uint16_t __len)
{
    (void)HAL_UART_Transmit(&huart10, (uint8_t *)__buf, __len, 10u);
}
#else
static void Laser_Send_Buf(const uint8_t *__buf, uint16_t __len)
{
    (void)__buf; (void)__len;   /* LASER_ENABLE=0: PE2/PE3 已改作 GPIO, huart10 不存在 */
}
#endif

static void Laser_Send_Autobaud(void)
{
    const uint8_t cmd = LASER_CMD_AUTOBAUD;
    Laser_Send_Buf(&cmd, 1u);
}

/* 把最近一帧写成 "22 d=1234 sq=0101" 这样的可读文本(供日志) */
static char Laser_Hex_Digit(uint8_t __v)
{
    return (__v < 10u) ? (char)('0' + __v) : (char)('A' + (__v - 10u));
}

static void Laser_Make_Summary(void)
{
    uint16_t n = 0u;

    s_last_line[n++] = 'A';
    s_last_line[n++] = 'A';
    s_last_line[n++] = ' ';
    s_last_line[n++] = 'd';
    s_last_line[n++] = '=';

    if (s_mm >= 0)
    {
        char tmp[12];
        uint8_t k = 0u;
        int32_t v = s_mm;

        if (v == 0) { tmp[k++] = '0'; }
        while ((v > 0) && (k < (uint8_t)(sizeof(tmp) - 1u)))
        {
            tmp[k++] = (char)('0' + (v % 10));
            v /= 10;
        }
        while (k > 0u) { s_last_line[n++] = tmp[--k]; }
    }
    else
    {
        s_last_line[n++] = '-';
        s_last_line[n++] = '1';
    }

    s_last_line[n++] = ' ';
    s_last_line[n++] = 's';
    s_last_line[n++] = 'q';
    s_last_line[n++] = '=';
    s_last_line[n++] = Laser_Hex_Digit((uint8_t)((s_sq >> 12) & 0xFu));
    s_last_line[n++] = Laser_Hex_Digit((uint8_t)((s_sq >> 8) & 0xFu));
    s_last_line[n++] = Laser_Hex_Digit((uint8_t)((s_sq >> 4) & 0xFu));
    s_last_line[n++] = Laser_Hex_Digit((uint8_t)(s_sq & 0xFu));
    s_last_line[n] = '\0';
}

/* ============================================================================
 * 四、帧解析
 * ========================================================================== */

/* 处理一个完整帧(校验已通过) */
static void Laser_Handle_Frame(void)
{
    const uint8_t  hdr = s_frame[0];
    const uint16_t reg = ((uint16_t)s_frame[2] << 8) | (uint16_t)s_frame[3];
    const uint8_t *pl  = &s_frame[6];

    if (hdr == LASER_HDR_ERR)
    {
        s_err_count++;                          /* 模块报错(状态码在 payload) */
        s_line_ready = true;
        return;
    }

    if ((hdr == LASER_HDR_REQ) && (reg == LASER_REG_MEA_RESULT) && (s_frame_payload >= 2u))
    {
        /* payload: d0 d1 d2 d3 | SQ0 SQ1 */
        const uint32_t d = ((uint32_t)pl[0] << 24) | ((uint32_t)pl[1] << 16) |
                           ((uint32_t)pl[2] << 8)  |  (uint32_t)pl[3];

        s_sq = (uint16_t)(((uint16_t)pl[4] << 8) | (uint16_t)pl[5]);
        s_mm = (int32_t)d;
        s_valid = true;
        s_ok_count++;
        s_state_ms = (uint32_t)Timestamp_Get_Ms();
        Laser_Make_Summary();
        s_line_ready = true;
    }
}

/* 逐字节推进帧解析 */
static void Laser_Parse_Byte(uint8_t __b, uint32_t __now)
{
    if (s_frame_len == 0u)
    {
        if ((__b == LASER_HDR_REQ) || (__b == LASER_HDR_ERR))
        {
            s_frame[0] = __b;
            s_frame_len = 1u;
            s_frame_need = 0u;
        }
        return;
    }

    s_frame[s_frame_len++] = __b;

    if (s_frame_len == 6u)
    {
        s_frame_payload = s_frame[5];           /* 有效字数(低字节;高字节恒 0) */
        if (s_frame_payload > LASER_FRAME_MAX_PAYLOAD)
        {
            s_frame_len = 0u;                   /* 非法长度 ⇒ 丢弃,重新找帧头 */
            s_err_count++;
            return;
        }
        s_frame_need = (uint8_t)(6u + (s_frame_payload * 2u) + 1u);
    }

    if ((s_frame_need != 0u) && (s_frame_len >= s_frame_need))
    {
        uint8_t  sum = 0u;
        uint8_t  i;
        const uint8_t len = s_frame_need;

        for (i = 1u; i < (uint8_t)(len - 1u); i++)
        {
            sum = (uint8_t)(sum + s_frame[i]);
        }
        if (sum == s_frame[len - 1u])
        {
            Laser_Handle_Frame();
        }
        else
        {
            s_err_count++;
        }

        s_frame_len = 0u;
        s_frame_need = 0u;
    }

    (void)__now;
}

/* ============================================================================
 * 五、对外接口
 * ========================================================================== */

void Laser_Init(void)
{
#if LASER_ENABLE
    s_ring_w = 0u;
    s_ring_r = 0u;
    s_line_ready = false;
    memset(s_last_line, 0, sizeof(s_last_line));
    memset((void *)s_frame, 0, sizeof(s_frame));
    s_frame_len = 0u;
    s_frame_need = 0u;

    s_mm = -1;
    s_sq = 0xFFFFu;
    s_valid = false;
    s_ok_count = 0u;
    s_err_count = 0u;
    s_rx_bytes = 0u;
    s_state_ms = (uint32_t)Timestamp_Get_Ms();

    /* PE2(RX) 加内部上拉:模块 TX 若为开漏/未驱动,避免悬空串扰 */
    {
        GPIO_InitTypeDef gpio = {0};

        gpio.Pin       = GPIO_PIN_2;
        gpio.Mode      = GPIO_MODE_AF_PP;
        gpio.Pull      = GPIO_PULLUP;
        gpio.Speed     = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = GPIO_AF4_USART10;
        HAL_GPIO_Init(GPIOE, &gpio);
    }

    (void)HAL_UART_Receive_IT(&huart10, &s_rx_byte, 1u);

    /* 上电命令序列(分步发,给模块留出自动波特率的时间):
       ① 0x55 自动波特率 → 等 100 ms
       ② 打开激光器      → 等 20 ms
       ③ 启动连续自动测量 */
    s_boot_step = 0u;
    s_boot_ms = (uint32_t)Timestamp_Get_Ms();
    Laser_Send_Autobaud();
    s_boot_step = 1u;

    s_inited = true;
#else
    /* LASER_ENABLE=0: PE2/PE3 改作 GPIO, 不初始化串口 */
#endif
}

void Laser_Task(void)
{
#if LASER_ENABLE
    const uint32_t now = (uint32_t)Timestamp_Get_Ms();

    if (!s_inited)
    {
        return;
    }

    /* ① 中断被 ORE 打断时自动重新武装 */
    if (huart10.RxState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Receive_IT(&huart10, &s_rx_byte, 1u);
    }

    /* ② 环形缓冲 → 帧解析 */
    while (s_ring_r != s_ring_w)
    {
        const uint8_t b = s_ring[s_ring_r];
        s_ring_r = (uint16_t)((s_ring_r + 1u) % LASER_RX_RING_SIZE);
        Laser_Parse_Byte(b, now);
    }

    /* ②.5 上电命令序列(分步,给模块留出应答/自动波特率的时间) */
    switch (s_boot_step)
    {
    case 1u:    /* 已发 0x55,等 100 ms 再开激光 */
        if ((uint32_t)(now - s_boot_ms) >= 100u)
        {
            Laser_Send_Buf(s_cmd_laser_on, (uint16_t)sizeof(s_cmd_laser_on));
            s_boot_ms = now;
            s_boot_step = 2u;
        }
        break;

    case 2u:    /* 已开激光,等 20 ms 再启动连续测量 */
        if ((uint32_t)(now - s_boot_ms) >= 20u)
        {
            Laser_Send_Buf(s_cmd_measure_cont, (uint16_t)sizeof(s_cmd_measure_cont));
            s_boot_ms = now;
            s_boot_step = 3u;
        }
        break;

    default:
        break;
    }

    /* ③ 超时无数据 ⇒ 重走一遍上电序列(0x55 → 开激光 → 连续测量) */
    if ((uint32_t)(now - s_state_ms) >= LASER_RETRY_MS)
    {
        s_state_ms = now;

        if (!s_valid)
        {
            s_err_count++;
            Laser_Send_Autobaud();
            s_boot_ms = now;
            s_boot_step = 1u;       /* 由 ②.5 接着发开激光 + 连续测量 */
        }
    }
#else
    /* LASER_ENABLE=0: 无动作 */
#endif
}

int32_t Laser_Get_Mm(void)
{
#if LASER_ENABLE
    return s_mm;
#else
    return -1;
#endif
}

bool Laser_Is_Valid(void)
{
#if LASER_ENABLE
    return s_valid;
#else
    return false;
#endif
}

uint32_t Laser_Get_Ok_Count(void)
{
#if LASER_ENABLE
    return s_ok_count;
#else
    return 0u;
#endif
}

uint32_t Laser_Get_Err_Count(void)
{
#if LASER_ENABLE
    return s_err_count;
#else
    return 0u;
#endif
}

uint32_t Laser_Get_Rx_Bytes(void)
{
#if LASER_ENABLE
    return s_rx_bytes;
#else
    return 0u;
#endif
}

uint32_t Laser_Get_Baud(void)
{
#if LASER_ENABLE
    return LASER_BAUD;
#else
    return 0u;
#endif
}

const char *Laser_Get_Last_Line(void)
{
#if LASER_ENABLE
    return s_last_line;
#else
    return "";
#endif
}

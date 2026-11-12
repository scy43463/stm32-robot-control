//
// dev_referee.cpp — 裁判系统(帧解析 + 校验 + 发布到 msg_center)
// 说明 / 用法 / 坑 见同目录 dev_referee.md
//

#include "dev_referee.h"

#include "bsp_timestamp.h"
#include "crc8.h"             /* CRC8(poly 0x31, init 0xFF):与上位机协议共用 */
#include "bsp_uart.h"
#include "crc_ccitt.h"          /* CRC16(协议用的就是 CRC-CCITT) */
#include "msg_center.h"

#include <string.h>

static_assert(sizeof(Referee_Data_t) <= MSG_SLOT_SIZE, "Referee_Data_t 超过 MSG_SLOT_SIZE,会被环形数组静默拒收");

/* ============================================================================
 * 内部状态
 * ========================================================================== */

static Referee_Data_t s_ref;
static uint32_t s_published_frames = 0u;

/* ============================================================================
 * 解析
 *   帧:SOF(1) | data_length(2) | seq(1) | CRC8(1) | cmd_id(2) | data(n) | CRC16(2)
 *   data_length = 从 seq 到 data 结束的字节数 = n + 4
 *   帧总长 = data_length + 5
 * ========================================================================== */

static void Referee_Dispatch(uint16_t __cmd_id, const uint8_t *__data, uint16_t __len)
{
    switch (__cmd_id)
    {
    case REFEREE_ID_GAME_STATUS:
        if (__len >= 4u)
        {
            s_ref.Game_Type = __data[0];
            s_ref.Game_Progress = __data[1];
            s_ref.Stage_Remain_S = (uint16_t)((uint16_t)__data[2] | ((uint16_t)__data[3] << 8));
        }
        break;

    case REFEREE_ID_ROBOT_STATUS:
        if (__len >= 13u)
        {
            s_ref.Robot_Id = __data[0];
            s_ref.Robot_Level = __data[1];
            s_ref.Hp = (uint16_t)((uint16_t)__data[2] | ((uint16_t)__data[3] << 8));
            s_ref.Max_Hp = (uint16_t)((uint16_t)__data[4] | ((uint16_t)__data[5] << 8));
            s_ref.Barrel_Cooling = (uint16_t)((uint16_t)__data[6] | ((uint16_t)__data[7] << 8));
            s_ref.Heat_Limit = (uint16_t)((uint16_t)__data[8] | ((uint16_t)__data[9] << 8));
            s_ref.Chassis_Power_Limit = (uint16_t)((uint16_t)__data[10] | ((uint16_t)__data[11] << 8));
            s_ref.Power_Gimbal_Out = __data[12];
            if (__len >= 15u)
            {
                s_ref.Power_Chassis_Out = __data[13];
                s_ref.Power_Shooter_Out = __data[14];
            }
        }
        break;

    case REFEREE_ID_ROBOT_HP:
        if (__len >= 2u)
        {
            s_ref.Hp = (uint16_t)((uint16_t)__data[0] | ((uint16_t)__data[1] << 8));
        }
        break;

    default:
        break;      /* 其它 ID 先不收:要哪个就在这里加一个 case */
    }
}

static void Referee_Uart_Callback(UART_HandleTypeDef *__huart, uint8_t *__buf, uint16_t __size)
{
    uint16_t data_len;
    uint16_t cmd_id;
    uint16_t crc16;

    (void)__huart;

    /* 最短帧 + 帧头 */
    if ((__buf == nullptr) || (__size < REFEREE_MIN_FRAME) || (__buf[0] != REFEREE_SOF))
    {
        s_ref.Reject_Count++;
        return;
    }

    /* data_length:从 seq 到 data 结束 */
    data_len = (uint16_t)((uint16_t)__buf[1] | ((uint16_t)__buf[2] << 8));
    if (((uint32_t)data_len + 5u) != (uint32_t)__size)
    {
        s_ref.Reject_Count++;           /* 帧长不符:丢 */
        return;
    }

    /* CRC8:SOF + data_length + seq(字节 0~3),存在字节 4 */
    if (crc8(__buf, 4u) != __buf[4])
    {
        s_ref.Crc8_Errors++;
        return;
    }

    cmd_id = (uint16_t)((uint16_t)__buf[5] | ((uint16_t)__buf[6] << 8));

    /* CRC16:cmd_id + data(字节 5 ~ size-3),存在最后 2 字节 */
    crc16 = (uint16_t)((uint16_t)__buf[__size - 2u] | ((uint16_t)__buf[__size - 1u] << 8));
    if (crc_ccitt(&__buf[5], (size_t)(__size - 7u)) != crc16)
    {
        s_ref.Crc16_Errors++;
        return;
    }

    /* 数据段长度 n = data_length - 4 */
    Referee_Dispatch(cmd_id, &__buf[7], (uint16_t)(data_len - 4u));

    s_ref.Rx_Frames++;
    s_ref.Last_Rx_Ms = (uint32_t)Timestamp_Get_Ms();
    s_ref.Online = true;
}

/* ============================================================================
 * 对外接口
 * ========================================================================== */

/**
 * @brief 初始化
 */
bool Referee_Init(UART_HandleTypeDef *__huart)
{
    memset(&s_ref, 0, sizeof(s_ref));
    s_published_frames = 0u;
    s_ref.Online = false;

    USART_init((__huart != nullptr) ? __huart : &huart1, Referee_Uart_Callback);
    return true;
}

/**
 * @brief 周期跑:掉线检测 + 有新数据就发布
 */
void Referee_Task(void)
{
    uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();

    if ((s_ref.Rx_Frames == 0u) || ((uint32_t)(now_ms - s_ref.Last_Rx_Ms) > REFEREE_LOST_TIMEOUT_MS))
    {
        if (s_ref.Online)
        {
            s_ref.Lost_Count++;
        }
        s_ref.Online = false;
    }

    if (s_ref.Rx_Frames != s_published_frames)
    {
        s_published_frames = s_ref.Rx_Frames;
        (void)Msg_Publish(MSG_TOPIC_REFEREE, &s_ref, (uint16_t)sizeof(s_ref));
    }
}

/**
 * @brief 读当前数据
 */
const Referee_Data_t *Referee_Get(void)
{
    return &s_ref;
}

/**
 * @brief 是否在线
 */
bool Referee_Is_Online(void)
{
    return s_ref.Online;
}

/**
 * @brief 比赛是否进行中
 */
bool Referee_Is_In_Match(void)
{
    return (s_ref.Game_Progress == 4u);
}

/**
 * @brief 当前阶段剩余时间
 */
uint16_t Referee_Get_Stage_Remain(void)
{
    return s_ref.Stage_Remain_S;
}

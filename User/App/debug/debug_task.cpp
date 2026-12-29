//
// debug_task.cpp — 调试遥测(USART3 / UART7 → 上位机:电机数据 + 姿态 + 故障现场)
// 说明 / 用法 / 坑 见同目录 debug_task.md
//

#include "debug_task.h"

#include "bsp_timestamp.h"      /* 限速用 TIM5 */
#include "bsp_uart.h"           /* USART_init:调试口收 0x5C 命令 */
#include "chassis_task.h"       /* Chassis_Data_t */
#include "crc_ccitt.h"          /* CRC16 */
#include "error_task.h"         /* 错误级别 / 错误码 */
#include "gimbal_task.h"        /* Gimbal_Data_t */
#include "imu_task.h"           /* Imu_Data_t */
#include "motor_task.h"         /* 逐台电机状态 */
#include "dev_log.h"            /* 日志上电链(Log_Get_*) */
#include "laser/laser_task.h"  /* 激光测距:距离/计数(USART10) */
#include "stair/stair_climb.h" /* 上楼梯状态机:诊断行 */
#include "stair/stair_motor.h" /* 腿部 LZ:运行模式/零点/目标 */
#include "dev_bmi088.h"        /* BMI088_Is_Online / Get_Error_Count / acc_conf */
#include "dev_electric.h"      /* PE2/PE3 两路光电输入 */
#include "dev_remote.h"        /* 遥控器/键鼠:在线 + 原始杆量/拨杆/鼠标/键盘 */
#include "bsp_flash.h"          /* FLASH_LOG_ADDR */
#include "math_support.h"       /* MATH_RPM_TO_RADPS */

#include "main.h"               /* g_fault_* + HAL 头 */

#include <stdio.h>   /* snprintf:每秒一行文本 */
#include <string.h>

/* RTOS 诊断量(定义在 User/App/robot/robot.cpp 的 RTOS_Update_Diagnostics 附近)✓ */
extern volatile uint32_t hwm_motor;
extern volatile uint32_t hwm_robot;
extern volatile uint32_t hwm_error;
extern volatile uint32_t hwm_cmd;
extern volatile uint32_t hwm_imu;
extern volatile uint32_t hwm_chassis;
extern volatile uint32_t hwm_gimbal;
extern volatile uint32_t hwm_highRise;
extern volatile uint32_t flash_jedec_id;
extern volatile bool flash_init_ok;
extern volatile bool bmi088_init_ok;
extern volatile bool ws2812_init_ok;
extern volatile bool buzzer_init_ok;
extern volatile uint32_t g_error_tick;
extern volatile uint32_t g_task_tick[DEBUG_TICK_NUM];
extern volatile uint32_t flash_diag_state;
extern volatile uint32_t flash_diag_err;
extern volatile uint32_t flash_diag_cmd;
extern volatile uint32_t flash_diag_rcv;
extern volatile uint32_t flash_diag_raw;   /* 8 个任务的心跳(robot_task.cpp 定义) */

/* ============================================================================
 * 配置
 * ========================================================================== */

/* 帧长:8 字节头 + payload(48 + 8×16 + 24 陀螺仪/加速度) + 2 字节 CRC = 210 */
#define DEBUG_PAYLOAD_SIZE      (DEBUG_PL_EXT + DEBUG_EXT_SIZE)   /* 220: external IMU at the end */
#define DEBUG_FRAME_SIZE        (8u + DEBUG_PAYLOAD_SIZE + 2u)

static_assert(DEBUG_FRAME_SIZE <= 256u, "帧太大:DMA 缓冲放不下(改 DEBUG_MAX_MOTORS)");

/* ============================================================================
 * 状态
 * ========================================================================== */

/* ★ 自己的 DMA 发送缓冲(必须放在 .AXI_SRAM:DMA 能访问 + 不受 D-Cache 影响)
   不要用 bsp_uart 的 UART_Transmit_Data() —— 它是共享 64B 缓冲,发大帧会互相踩 ✗ */
static uint8_t s_frame[256];        /* 组帧用(只在本任务里读写) */
static uint8_t s_tx7[256] __attribute__((section(".AXI_SRAM"), aligned(32)));   /* UART7 的 DMA 缓冲 */
static uint8_t s_tx10[256] __attribute__((section(".AXI_SRAM"), aligned(32)));  /* USART10 的 DMA 缓冲 */
static uint8_t s_txt7[160] __attribute__((section(".AXI_SRAM"), aligned(32)));   /* 文本行缓冲(UART7) */
static uint8_t s_txt10[160] __attribute__((section(".AXI_SRAM"), aligned(32)));  /* 文本行缓冲(USART10) */
static char s_txt[128];

/* PID 回读文本(0x5C 0x03/0x04)单独一组缓冲,避免和 boot 文本互相踩 */
static uint8_t s_pid_txt[192];
static uint8_t s_pid_txt7[192] __attribute__((section(".AXI_SRAM"), aligned(32)));
static uint8_t s_pid_txt10[192] __attribute__((section(".AXI_SRAM"), aligned(32)));

/* 自定义观测参数表([KV] 协议上报,无注册时零开销) */
typedef struct
{
    char    name[DEBUG_WATCH_NAME_MAX];
    float   fval;
    int32_t ival;
    uint8_t is_int;
    uint8_t used;
} Debug_Watch_Slot_t;

static Debug_Watch_Slot_t s_watch[DEBUG_WATCH_MAX];
static uint8_t            s_watch_count = 0u;
static uint32_t           s_next_watch_ms = 0u;
static char               s_kv_line[192];
static uint8_t            s_kv_tx7[192] __attribute__((section(".AXI_SRAM"), aligned(32)));

static uint32_t s_next_txt_ms = 0u;

static uint16_t s_seq = 0u;
static uint32_t s_tx_frames = 0u;
static uint32_t s_tx_skip = 0u;
static uint32_t s_next_us = 0u;
static bool s_inited = false;

/* ---- 0x5C 调试命令:ISR 只搬进环形缓冲,Debug_Task 里重新组帧 ----
   ★ 不能用“最后一次回调的整块”覆盖:USB-TTL/IDLE 会把 28 B 的 PID 帧拆成
      多块(如 8+20),旧实现只保留最后一块,0x03 永远解析不到。 */
#define DEBUG_CMD_RING_SIZE 128u
#define DEBUG_CMD_BUF_SIZE  32u
static volatile uint8_t s_cmd_ring[DEBUG_CMD_RING_SIZE];
static volatile uint16_t s_cmd_ring_head = 0u;
static volatile uint16_t s_cmd_ring_tail = 0u;
static uint8_t s_cmd_parse[DEBUG_CMD_BUF_SIZE];
static uint16_t s_cmd_parse_len = 0u;

/* 调试器直接看:收到并执行的 0x5C 命令数(验证串口 RX/命令解析是否通) */
volatile uint32_t g_debug_cmd_count = 0u;
/* 调试器直接看:调试口累计收到的原始字节数(0 ⇒ TX/RX 线没接/没数据) */
volatile uint32_t g_debug_rx_bytes = 0u;

/* ============================================================================
 * 小工具:按小端写进缓冲(用 memcpy,避免对齐/别名问题)
 * ========================================================================== */

static void Put_U16(uint8_t *__p, uint16_t __v)
{
    __p[0] = (uint8_t)(__v & 0xFFu);
    __p[1] = (uint8_t)((__v >> 8) & 0xFFu);
}

static void Put_U32(uint8_t *__p, uint32_t __v)
{
    __p[0] = (uint8_t)(__v & 0xFFu);
    __p[1] = (uint8_t)((__v >> 8) & 0xFFu);
    __p[2] = (uint8_t)((__v >> 16) & 0xFFu);
    __p[3] = (uint8_t)((__v >> 24) & 0xFFu);
}

static void Put_F32(uint8_t *__p, float __v)
{
    memcpy(__p, &__v, sizeof(float));
}

/* ---- 手写文本格式化(不用 snprintf:省栈、不碰 newlib)✓ ---- */

static uint16_t Text_Put_Str(uint8_t *__p, const char *__s)
{
    uint16_t n = 0u;

    while ((__s != nullptr) && (__s[n] != '\0'))
    {
        __p[n] = (uint8_t)__s[n];
        n++;
    }
    return n;
}

static uint16_t Text_Put_U32(uint8_t *__p, uint32_t __v)
{
    uint8_t tmp[10];
    uint16_t n = 0u;
    uint16_t i;

    if (__v == 0u)
    {
        __p[0] = (uint8_t)'0';
        return 1u;
    }
    while ((__v > 0u) && (n < sizeof(tmp)))
    {
        tmp[n++] = (uint8_t)('0' + (__v % 10u));
        __v /= 10u;
    }
    for (i = 0u; i < n; i++)
    {
        __p[i] = tmp[n - 1u - i];
    }
    return n;
}

static uint16_t Text_Put_Hex6(uint8_t *__p, uint32_t __v)
{
    static const char hex[] = "0123456789ABCDEF";
    uint16_t i;

    __p[0] = (uint8_t)'0';
    __p[1] = (uint8_t)'x';
    for (i = 0u; i < 6u; i++)
    {
        __p[2u + i] = (uint8_t)hex[(__v >> ((5u - i) * 4u)) & 0x0Fu];
    }
    return 8u;
}

/* 定点打印 3 位小数:不引入 newlib 的浮点 printf(省栈/省 flash) */
static uint16_t Text_Put_F32_3(uint8_t *__p, float __v)
{
    uint16_t n = 0u;

    if (__v < 0.0f)
    {
        __p[n++] = (uint8_t)'-';
        __v = -__v;
    }

    const uint32_t m = (uint32_t)(__v * 1000.0f + 0.5f);
    const uint32_t frac = m % 1000u;

    n += Text_Put_U32(&__p[n], m / 1000u);
    __p[n++] = (uint8_t)'.';
    __p[n++] = (uint8_t)('0' + (frac / 100u));
    __p[n++] = (uint8_t)('0' + ((frac / 10u) % 10u));
    __p[n++] = (uint8_t)('0' + (frac % 10u));

    return n;
}

/* 往一个口发**任意缓冲**(文本行用;和 Debug_Send_One 的区别是源不是 s_frame) */
static bool Debug_Send_Raw(UART_HandleTypeDef *__huart, uint8_t *__buf, const void *__src, uint16_t __len)
{
    if ((__huart == nullptr) || (__buf == nullptr) || (__src == nullptr))
    {
        return false;
    }
    if (HAL_UART_GetState(__huart) != HAL_UART_STATE_READY)
    {
        return false;                      /* 文本行不值得计数跳过 */
    }
    memcpy(__buf, __src, __len);
    return (HAL_UART_Transmit_DMA(__huart, __buf, __len) == HAL_OK);
}

/* 0x5C PID 回读:给 APP 发一行
   [LOG] PID set speed(Kp=1.500 Ki=0.200 Kd=0.010) pos(Kp=2.500 Ki=0.100 Kd=0.050)
   前缀用 [LOG],APP 的 FrameDecoder 会把它当文本行直接显示。 */
static void Debug_Send_Pid_Line(const char *__tag)
{
    float pid[6];
    uint16_t n = 0u;

    motor_task_debug_get_pid(pid);

    n += Text_Put_Str(&s_pid_txt[n], "[LOG] PID ");
    n += Text_Put_Str(&s_pid_txt[n], __tag);
    n += Text_Put_Str(&s_pid_txt[n], " speed(Kp=");
    n += Text_Put_F32_3(&s_pid_txt[n], pid[0]);
    n += Text_Put_Str(&s_pid_txt[n], " Ki=");
    n += Text_Put_F32_3(&s_pid_txt[n], pid[1]);
    n += Text_Put_Str(&s_pid_txt[n], " Kd=");
    n += Text_Put_F32_3(&s_pid_txt[n], pid[2]);
    n += Text_Put_Str(&s_pid_txt[n], ") pos(Kp=");
    n += Text_Put_F32_3(&s_pid_txt[n], pid[3]);
    n += Text_Put_Str(&s_pid_txt[n], " Ki=");
    n += Text_Put_F32_3(&s_pid_txt[n], pid[4]);
    n += Text_Put_Str(&s_pid_txt[n], " Kd=");
    n += Text_Put_F32_3(&s_pid_txt[n], pid[5]);
    n += Text_Put_Str(&s_pid_txt[n], ")\r\n");

    (void)Debug_Send_Raw(&huart7, s_pid_txt7, s_pid_txt, n);
#if DEBUG_USE_USART10
    (void)Debug_Send_Raw(&huart10, s_pid_txt10, s_pid_txt, n);
#endif
}

/* 往一个口发:空闲才发(忙就直接丢,绝不阻塞),返回是否发出 */
static bool Debug_Send_One(UART_HandleTypeDef *__huart, uint8_t *__buf, uint16_t __len)
{
    if (__huart == nullptr)
    {
        return false;
    }
    if (HAL_UART_GetState(__huart) != HAL_UART_STATE_READY)
    {
        s_tx_skip++;
        return false;
    }
    memcpy(__buf, s_frame, __len);
    if (HAL_UART_Transmit_DMA(__huart, __buf, __len) != HAL_OK)
    {
        s_tx_skip++;
        return false;
    }
    return true;
}

/* ============================================================================
 * 0x5C 调试命令
 *   帧:[0x5C][cmd][seq_h][seq_l][payload]
 *   0x01: int16 速度目标 [rpm]
 *   0x02: int32 位置目标 [0.001°]
 *   0x03: 6×f32 PID(速度 Kp/Ki/Kd,位置 Kp/Ki/Kd)
 *   0x05: 停止
 * ========================================================================== */
static void Debug_Rx_Callback(UART_HandleTypeDef *__huart, uint8_t *__buf, uint16_t __size)
{
    (void)__huart;

    if ((__buf == nullptr) || (__size == 0u))
    {
        return;
    }

    g_debug_rx_bytes += __size;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint16_t i = 0u; i < __size; i++)
    {
        const uint16_t next = (uint16_t)((s_cmd_ring_head + 1u) % DEBUG_CMD_RING_SIZE);
        if (next != s_cmd_ring_tail)
        {
            s_cmd_ring[s_cmd_ring_head] = __buf[i];
            s_cmd_ring_head = next;
        }
        /* 满就丢新字节,不覆盖未处理的旧命令 */
    }
    __set_PRIMASK(primask);
}

static void Debug_Handle_Cmd(const uint8_t *__buf, uint16_t __len)
{
    uint16_t off = 0u;

    while ((uint16_t)(off + 4u) <= __len)
    {
        if (__buf[off] != 0x5Cu)
        {
            off++;                      /* 找帧头 */
            continue;
        }

        switch (__buf[off + 1u])
        {
        case 0x01:  /* 速度 [rpm] */
        {
            if ((uint16_t)(off + 6u) > __len) { return; }
            int16_t rpm = 0;
            memcpy(&rpm, &__buf[off + 4u], sizeof(rpm));
            motor_task_debug_set_speed_rpm(rpm);
            g_debug_cmd_count++;
            off = (uint16_t)(off + 6u);
            break;
        }
        case 0x02:  /* 位置 [0.001°] */
        {
            if ((uint16_t)(off + 8u) > __len) { return; }
            int32_t mdeg = 0;
            memcpy(&mdeg, &__buf[off + 4u], sizeof(mdeg));
            motor_task_debug_set_pos_mdeg(mdeg);
            g_debug_cmd_count++;
            off = (uint16_t)(off + 8u);
            break;
        }
        case 0x03:  /* PID: 速度 Kp/Ki/Kd + 位置 Kp/Ki/Kd */
        {
            if ((uint16_t)(off + 28u) > __len) { return; }
            float p[6];
            memcpy(p, &__buf[off + 4u], sizeof(p));
            motor_task_debug_set_pid(p[0], p[1], p[2], p[3], p[4], p[5]);
            Debug_Send_Pid_Line("set");
            g_debug_cmd_count++;
            off = (uint16_t)(off + 28u);
            break;
        }
        case 0x04:  /* PID 回读:5C 04 00 01 */
        {
            if ((uint16_t)(off + 4u) > __len) { return; }
            Debug_Send_Pid_Line("now");
            g_debug_cmd_count++;
            off = (uint16_t)(off + 4u);
            break;
        }
        case 0x05:  /* 停止 */
        {
            if ((uint16_t)(off + 5u) > __len) { return; }
            motor_task_debug_stop();
            g_debug_cmd_count++;
            off = (uint16_t)(off + 5u);
            break;
        }
        default:
            off = (uint16_t)(off + 4u);
            break;
        }
    }
}

static uint16_t Debug_Cmd_Need(uint8_t __cmd)
{
    switch (__cmd)
    {
    case 0x01u: return 6u;
    case 0x02u: return 8u;
    case 0x03u: return 28u;
    case 0x04u: return 4u;
    case 0x05u: return 5u;
    default:    return 4u;
    }
}

/* 从环形缓冲逐字节重组 0x5C 帧,再交给 Debug_Handle_Cmd。
   这样 PID 帧被拆成多块也不会丢。 */
static void Debug_Process_Rx(void)
{
    while (s_cmd_ring_tail != s_cmd_ring_head)
    {
        const uint8_t b = s_cmd_ring[s_cmd_ring_tail];
        s_cmd_ring_tail = (uint16_t)((s_cmd_ring_tail + 1u) % DEBUG_CMD_RING_SIZE);

        if ((s_cmd_parse_len == 0u) && (b != 0x5Cu))
        {
            continue;   /* 帧头之前的噪声 */
        }

        if (s_cmd_parse_len >= sizeof(s_cmd_parse))
        {
            s_cmd_parse_len = 0u;
        }
        s_cmd_parse[s_cmd_parse_len++] = b;

        if (s_cmd_parse_len < 2u)
        {
            continue;
        }

        const uint16_t need = Debug_Cmd_Need(s_cmd_parse[1]);
        if (s_cmd_parse_len >= need)
        {
            Debug_Handle_Cmd(s_cmd_parse, s_cmd_parse_len);
            s_cmd_parse_len = 0u;
        }
    }
}

/* ============================================================================
 * 对外接口
 * ========================================================================== */

bool Debug_Init(void)
{
    memset(s_frame, 0, sizeof(s_frame));
    s_seq = 0u;
    s_tx_frames = 0u;
    s_tx_skip = 0u;
    s_next_us = Timestamp_Get_Us32();

    s_cmd_ring_head = 0u;
    s_cmd_ring_tail = 0u;
    s_cmd_parse_len = 0u;

    /* 调试口收 0x5C 命令(RX DMA 已在 CubeMX 配成 Circular) */
#if DEBUG_USE_UART7
    USART_init(&huart7, Debug_Rx_Callback);
#endif
#if DEBUG_USE_USART10
    USART_init(&huart10, Debug_Rx_Callback);
#endif

    s_inited = true;
    return true;
}

#if DEBUG_MOTOR_PID_ONLY
/* 极简帧:只留电机编码器速度 + 速度环目标/反馈。
   payload(30B):
     [0] u8  id
     [1] u8  flags(bit0 init / bit1 online / bit2 err)
     [2] f32 编码器关节 rpm
     [6] f32 编码器电机 rpm(=关节×4)
     [10] f32 PID 目标 rpm(关节侧)
     [14] f32 PID 反馈 rpm(关节侧)
     [18] f32 PID 误差 rpm
     [22] f32 PID 输出力矩(N·m)
     [26] f32 位置(rad,关节侧)
*/
static void Debug_Send_MotorPid(void)
{
    uint8_t *pl = &s_frame[8];
    const uint16_t len = DEBUG_MOTOR_PID_FRAME;
    uint8_t flags = 0u;

    if (motor_task_is_init_ok(0u)) { flags |= 0x01u; }
    if (motor_task_is_online(0u))  { flags |= 0x02u; }
    if (motor_task_get_m_error(0u) != 0u) { flags |= 0x04u; }

    const float joint_rpm = motor_task_get_now_w(0u) / MATH_RPM_TO_RADPS;
    const float motor_rpm = joint_rpm * DEBUG_MOTOR_GEAR;
    /* 速度环真正吃到的目标:速度模式=给定 rpm;位置模式=角度环输出 */
    const float target_rpm = motor_task_get_pid_target_rpm();
    const float feedback_rpm = joint_rpm;
    const float err_rpm = target_rpm - feedback_rpm;
    const float pos_fb = motor_task_get_now_pos(0u);
    const float pos_target = motor_task_get_target_rad();
    const float pos_err = pos_target - pos_fb;

    s_frame[0] = (uint8_t)DEBUG_SOF;
    s_frame[1] = (uint8_t)DEBUG_VERSION_PID;
    Put_U16(&s_frame[2], len);
    Put_U16(&s_frame[4], (uint16_t)DEBUG_ID_MOTOR_PID);
    Put_U16(&s_frame[6], s_seq);

    pl[0] = 0u;
    pl[1] = flags;
    Put_F32(&pl[2],  joint_rpm);
    Put_F32(&pl[6],  motor_rpm);
    Put_F32(&pl[10], target_rpm);
    Put_F32(&pl[14], feedback_rpm);
    Put_F32(&pl[18], err_rpm);
    Put_F32(&pl[22], motor_task_get_pid_out(0u));
    Put_F32(&pl[26], pos_fb);
    Put_F32(&pl[30], pos_target);
    Put_F32(&pl[34], pos_err);

#if DEBUG_LZ_HIJACK_POSFB
    /* 灵足电机(1 号,下标 0)借「位置反馈/位置目标」显示:
       位置反馈 = 绝对角[rad]  位置目标 = 目标[rad]  位置误差 = 目标-实际 */
    {
        const Stair_Leg_Data_t *lg = Stair_Motor_Get();

        Put_F32(&pl[26], lg[0].Pos);
        Put_F32(&pl[30], lg[0].Target);
        Put_F32(&pl[34], lg[0].Target - lg[0].Pos);
    }
#elif DEBUG_LASER_HIJACK_POSFB
    /* 临时:老上位机没有"激光距离"行 ⇒ 借「位置反馈/位置目标」显示距离(米) */
    {
        const int32_t hij_mm = Laser_Get_Mm();
        /* 无效时写 -1.0,这样表里显示 -1.0000(一眼区分"没测到"和"真的是 0 m") */
        const float   hij_m  = (hij_mm >= 0) ? ((float)hij_mm / 1000.0f) : -1.0f;

        Put_F32(&pl[26], hij_m);   /* 位置反馈 ← 激光距离 [m] */
        Put_F32(&pl[30], hij_m);   /* 位置目标 ← 同上,让"位置误差"显示 0 */
        Put_F32(&pl[34], 0.0f);
    }
#endif
#if CHASSIS_PHOTO_ENABLE
    pl[38] = Electric_Input_Get_Raw(ELECTRIC_IN_PHOTO_1);   /* PE2 原始电平 */
    pl[39] = Electric_Input_Get_Raw(ELECTRIC_IN_PHOTO_2);   /* PE3 原始电平 */
#else
    pl[38] = 0u;
    pl[39] = 0u;
#endif

    /* 故障诊断块(20B):错误级别/错误码/致命码/CFSR/PC/自定义标志位 */
    pl[40] = (uint8_t)Error_Get_Level();
    pl[41] = 0u;
    Put_U16(&pl[42], Error_Get_Code());
    Put_U32(&pl[44], g_fault_code);
    Put_U32(&pl[48], g_fault_cfsr);
    Put_U32(&pl[52], g_fault_pc_psp);
    Put_U32(&pl[56], Error_Get_Flags());

    /* IMU:欧拉角(rad)+ 角速度(rad/s),放在故障块之后,老字段偏移不变 */
    {
        const Imu_Data_t *imu = Imu_Get(IMU_CHANNEL_CHASSIS);
        Put_F32(&pl[DEBUG_PID_IMU_OFFSET + 0u],  imu->Euler[0]);   /* roll  */
        Put_F32(&pl[DEBUG_PID_IMU_OFFSET + 4u],  imu->Euler[1]);   /* pitch */
        Put_F32(&pl[DEBUG_PID_IMU_OFFSET + 8u],  imu->Euler[2]);   /* yaw   */
        Put_F32(&pl[DEBUG_PID_IMU_OFFSET + 12u], imu->Gyro[0]);    /* gx    */
        Put_F32(&pl[DEBUG_PID_IMU_OFFSET + 16u], imu->Gyro[1]);    /* gy    */
        Put_F32(&pl[DEBUG_PID_IMU_OFFSET + 20u], imu->Gyro[2]);    /* gz    */
    }

    /* 遥控器:在线/拨杆/鼠标/键盘/5 路原始杆量/收帧数(32B) */
    {
        const Remote_Data_t *rc = Remote_Get();
        uint8_t i;

        pl[DEBUG_PID_RC_OFFSET + 0u] = Remote_Is_Online() ? 1u : 0u;
        pl[DEBUG_PID_RC_OFFSET + 1u] = rc->Switch[0];
        pl[DEBUG_PID_RC_OFFSET + 2u] = rc->Switch[1];
        pl[DEBUG_PID_RC_OFFSET + 3u] = rc->Mouse_Press_L;
        pl[DEBUG_PID_RC_OFFSET + 4u] = rc->Mouse_Press_R;
        pl[DEBUG_PID_RC_OFFSET + 5u] = 0u;
        Put_U16(&pl[DEBUG_PID_RC_OFFSET + 6u], rc->Key);
        for (i = 0u; i < RC_CHANNEL_NUM; i++)
        {
            Put_U16(&pl[DEBUG_PID_RC_OFFSET + 8u + (i * 2u)], (uint16_t)rc->Ch[i]);
        }
        Put_U16(&pl[DEBUG_PID_RC_OFFSET + 18u], (uint16_t)rc->Mouse_X);
        Put_U16(&pl[DEBUG_PID_RC_OFFSET + 20u], (uint16_t)rc->Mouse_Y);
        Put_U16(&pl[DEBUG_PID_RC_OFFSET + 22u], (uint16_t)rc->Mouse_Z);
        Put_U16(&pl[DEBUG_PID_RC_OFFSET + 24u], (uint16_t)rc->Lost_Count);
        Put_U16(&pl[DEBUG_PID_RC_OFFSET + 26u], 0u);
        Put_U32(&pl[DEBUG_PID_RC_OFFSET + 28u], rc->Rx_Count);
    }

    /* 激光测距(4B):[116..117] u16 mm(0xFFFF=无效) [118] 状态位 [119] 保留 */
    {
        const int32_t las_mm = Laser_Get_Mm();
        uint8_t       las_st = 0u;

        if (las_mm >= 0)
        {
            las_st |= 0x01u;                        /* bit0:本帧有效 */
            Put_U16(&pl[DEBUG_PID_LASER_OFFSET + 0u], (uint16_t)las_mm);
        }
        else
        {
            Put_U16(&pl[DEBUG_PID_LASER_OFFSET + 0u], (uint16_t)DEBUG_PID_LASER_INVALID);
        }
        if (Laser_Get_Ok_Count() > 0u)
        {
            las_st |= 0x02u;                        /* bit1:曾经成功过 */
        }
        pl[DEBUG_PID_LASER_OFFSET + 2u] = las_st;
        pl[DEBUG_PID_LASER_OFFSET + 3u] = 0u;
    }

    /* 腿部 LZ(24B):4 台 × 6 字节
       [0..1] i16 绝对角 [0.001 rad,上电 0 点起算]
       [2..3] i16 目标   [0.001 rad]
       [4]    u8  状态位:bit0 在线, bit1 零点已抓, bit2 已使能
       [5]    u8  运行模式(0 = 运控) */
    {
        const Stair_Leg_Data_t *lg = Stair_Motor_Get();
        uint8_t k;

        for (k = 0u; k < 4u; k++)
        {
            const uint16_t o = (uint16_t)(DEBUG_PID_LEG_OFFSET + (k * 6u));
            uint8_t        st = 0u;
            int32_t        pos_m;
            int32_t        tgt_m;

            pos_m = (int32_t)(lg[k].Pos * 1000.0f);
            tgt_m = (int32_t)(lg[k].Target * 1000.0f);

            if (pos_m > 32767)  { pos_m = 32767; }
            if (pos_m < -32768) { pos_m = -32768; }
            if (tgt_m > 32767)  { tgt_m = 32767; }
            if (tgt_m < -32768) { tgt_m = -32768; }

            Put_U16(&pl[o + 0u], (uint16_t)(int16_t)pos_m);
            Put_U16(&pl[o + 2u], (uint16_t)(int16_t)tgt_m);

            if (lg[k].Online)     { st |= 0x01u; }
            if (lg[k].Zero_Valid) { st |= 0x02u; }
            if (lg[k].Enabled)    { st |= 0x04u; }
            if (Stair_Motor_Is_Stalled(k)) { st |= 0x08u; }   /* bit3:堵转标记(不改变力矩) */
            if (Stair_Motor_Is_Motor_Enabled(k)) { st |= 0x10u; }  /* bit4:驱动器真实使能状态 */

            pl[o + 4u] = st;
            pl[o + 5u] = Stair_Motor_Get_RunMode(k);
        }

        /* 灵足驱动器故障码(MError)1 字节/台,放在腿块之后
           ★ 2026-11-15:用来区分"电机本体故障 / 过流 / 欠压 / 过温",
             3 号反复失能时看这里就知道驱动器报的是什么。 */
        for (k = 0u; k < 4u; k++)
        {
            pl[DEBUG_PID_LEG_ERR_OFFSET + k] = (uint8_t)Stair_Motor_Get()[k].Error;
        }

        /* 楼梯状态机当前状态(0=IDLE,1~14) —— 排查"腿不走表"时最关键的一列 */
        pl[DEBUG_PID_STAIR_STATE_OFFSET] = Stair_Climb_State();
    }

    {
        const uint16_t crc = crc_ccitt(s_frame, (size_t)(len - 2u));
        Put_U16(&s_frame[len - 2u], crc);
    }

    {
        bool sent = false;
#if DEBUG_USE_UART7
        sent = Debug_Send_One(&huart7, s_tx7, len) || sent;
#endif
#if DEBUG_USE_USART10
        sent = Debug_Send_One(&huart10, s_tx10, len) || sent;
#endif
        if (sent)
        {
            s_tx_frames++;
            s_seq++;
        }
    }
}
#endif

static void Debug_Watch_Tick(void)
{
    if (s_watch_count == 0u)
    {
        return;
    }
    const uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();
    if ((uint32_t)(now_ms - s_next_watch_ms) < DEBUG_WATCH_PERIOD_MS)
    {
        return;
    }

    int pos = snprintf(s_kv_line, sizeof(s_kv_line), "[KV]");
    if (pos <= 0)
    {
        return;
    }
    for (uint8_t i = 0u; i < s_watch_count; i++)
    {
        if (!s_watch[i].used)
        {
            continue;
        }
        int rem = (int)sizeof(s_kv_line) - pos - 3;
        if (rem <= 8)
        {
            break;
        }
        int n = 0;
        if (s_watch[i].is_int)
        {
            n = snprintf(&s_kv_line[pos], (size_t)rem, "%s %s=%ld",
                         (i == 0u) ? "" : ",", s_watch[i].name, (long)s_watch[i].ival);
        }
        else
        {
            /* 避免 newlib-nano 禁 %f 时打印空:用手动定点 3 位小数拼装 */
            const float   v    = s_watch[i].fval;
            const int32_t m1000 = (int32_t)(v * 1000.0f + ((v >= 0.0f) ? 0.5f : -0.5f));
            const char   *sign  = (m1000 < 0) ? "-" : "";
            const uint32_t abs_m = (uint32_t)((m1000 < 0) ? -m1000 : m1000);
            n = snprintf(&s_kv_line[pos], (size_t)rem, "%s %s=%s%lu.%03lu",
                         (i == 0u) ? "" : ",", s_watch[i].name, sign,
                         (unsigned long)(abs_m / 1000u), (unsigned long)(abs_m % 1000u));
        }
        if ((n > 0) && (n < rem))
        {
            pos += n;
        }
    }
    s_kv_line[pos++] = '\n';
#if DEBUG_USE_UART7
    if (Debug_Send_Raw(&huart7, s_kv_tx7, s_kv_line, (uint16_t)pos))
    {
        s_next_watch_ms = now_ms;
    }
#endif
}

void Debug_Task(void)
{
    uint8_t *pl;
    uint16_t len = DEBUG_FRAME_SIZE;
    uint16_t crc;
    uint8_t i;
    uint8_t n;

    if (!s_inited)
    {
        return;
    }

    /* ⓪ 处理 0x5C 调试命令(ISR 只搬进环形缓冲,这里逐字节重组) */
    Debug_Process_Rx();

    /* ⓪.5 若注册了自定义观测参数,在两帧二进制遥测间隙发送 [KV] 文本行(不阻塞) */
    Debug_Watch_Tick();

#if DEBUG_MOTOR_PID_ONLY
    /* 只发极简 PID 帧:其他外设遥测/文本全部停发 */
    if ((int32_t)(Timestamp_Get_Us32() - s_next_us) < 0)
    {
        return;
    }
    s_next_us = Timestamp_Get_Us32() + (DEBUG_PERIOD_MS * 1000u);
    Debug_Send_MotorPid();
    return;
#endif

    /* ① 限速 */
    if ((int32_t)(Timestamp_Get_Us32() - s_next_us) < 0)
    {
        return;
    }
    /* ★ 落后太多(被高优先级任务挤了很久)⇒ 重新对齐,别"补发"一串帧 ✗ */
    if ((uint32_t)(Timestamp_Get_Us32() - s_next_us) > (DEBUG_PERIOD_MS * 2000u))
    {
        s_next_us = Timestamp_Get_Us32();
    }
    s_next_us += (DEBUG_PERIOD_MS * 1000u);


#if DEBUG_TEXT_ENABLE
    /* ② 1 Hz 文本状态行(给人看;[LOG] 开头 ⇒ 上位机按文本处理,不当成二进制帧)✓ */
    {
        uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();

        if ((uint32_t)(now_ms - s_next_txt_ms) >= DEBUG_TEXT_PERIOD_MS)
        {
            int n;
            uint32_t boot_start = Log_Get_Boot_Start();
            uint32_t prev_start = Log_Get_Prev_Start();
            uint32_t prev_stop = Log_Get_Prev_Offset();

            s_next_txt_ms = now_ms;

            /* 手写拼串:[LOG] boot=… cur=0x… prev=0x… stop=0x… wrap=… */
            {
                uint8_t *p = (uint8_t *)s_txt;
                uint16_t n = 0u;

                n += Text_Put_Str(&p[n], "[LOG] boot=");
                n += Text_Put_U32(&p[n], Log_Get_Boot_Id());
                n += Text_Put_Str(&p[n], " cur=");
                n += Text_Put_Hex6(&p[n], (FLASH_LOG_ADDR + 4096u + Log_Get_Boot_Start()) & 0xFFFFFFu);
                n += Text_Put_Str(&p[n], " prev=");
                n += Text_Put_Hex6(&p[n], (prev_start == 0xFFFFFFFFu) ? 0xFFFFFFu
                                                               : (FLASH_LOG_ADDR + 4096u + prev_start) & 0xFFFFFFu);
                n += Text_Put_Str(&p[n], " stop=");
                n += Text_Put_Hex6(&p[n], (prev_stop == 0xFFFFFFFFu) ? 0xFFFFFFu
                                                              : (FLASH_LOG_ADDR + 4096u + prev_stop) & 0xFFFFFFu);
                n += Text_Put_Str(&p[n], " wrap=");
                n += Text_Put_U32(&p[n], Log_Get_Wrap_Count());
                /* 激光测距(USART10):激光助手在文本区一眼能看到距离/成功失败计数 */
                n += Text_Put_Str(&p[n], " laser=");
                if (Laser_Get_Mm() >= 0)
                {
                    n += Text_Put_U32(&p[n], (uint32_t)Laser_Get_Mm());
                    n += Text_Put_Str(&p[n], "mm");
                }
                else
                {
                    n += Text_Put_Str(&p[n], "---");
                }
                n += Text_Put_Str(&p[n], " ok=");
                n += Text_Put_U32(&p[n], Laser_Get_Ok_Count());
                n += Text_Put_Str(&p[n], " err=");
                n += Text_Put_U32(&p[n], Laser_Get_Err_Count());
                p[n++] = (uint8_t)'\r';
                p[n++] = (uint8_t)'\n';

                (void)Debug_Send_Raw(&huart7, s_txt7, s_txt, n);
#if DEBUG_USE_USART10
                (void)Debug_Send_Raw(&huart10, s_txt10, s_txt, n);
#endif

                /* 激光没数据时,再补一行"原始诊断":当前波特率 / 收到字节 / 最近一行原文
                   —— 用来判断"线没通"还是"命令/波特率不对" */
                if (!Laser_Is_Valid())
                {
                    const char *raw = Laser_Get_Last_Line();
                    char        rbuf[56];
                    uint16_t    k = 0u;

                    while ((raw[k] != '\0') && (k < (uint16_t)(sizeof(rbuf) - 1u)))
                    {
                        const char ch = raw[k];
                        rbuf[k] = ((ch >= 32) && (ch < 127)) ? ch : (char)'.';
                        k++;
                    }
                    rbuf[k] = '\0';

                    n = 0u;
                    n += Text_Put_Str(&p[n], "[LOG] LASER baud=");
                    n += Text_Put_U32(&p[n], Laser_Get_Baud());
                    n += Text_Put_Str(&p[n], " rx=");
                    n += Text_Put_U32(&p[n], Laser_Get_Rx_Bytes());
                    n += Text_Put_Str(&p[n], " ok=");
                    n += Text_Put_U32(&p[n], Laser_Get_Ok_Count());
                    n += Text_Put_Str(&p[n], " err=");
                    n += Text_Put_U32(&p[n], Laser_Get_Err_Count());
                    n += Text_Put_Str(&p[n], " line=");
                    n += Text_Put_Str(&p[n], rbuf);
                    p[n++] = (uint8_t)'\r';
                    p[n++] = (uint8_t)'\n';

                    (void)Debug_Send_Raw(&huart7, s_txt7, s_txt, n);
                }

                /* 上楼梯诊断(1 Hz,仅在非 IDLE 时打):
                   st/phase/ch1/fix + 每台 on(在线)/z(零点)/rm(运行模式);
                   L1 额外打 pos/target —— 排查"有力矩但不转"用 */
                if (Stair_Climb_State() != 0u)
                {
                    const Stair_Climb_Data_t *sc = Stair_Climb_Get();
                    const Stair_Leg_Data_t   *lg = Stair_Motor_Get();
                    uint8_t k;

                    n = 0u;
                    n += Text_Put_Str(&p[n], "[LOG] STAIR s=");
                    n += Text_Put_U32(&p[n], Stair_Climb_State());
                    n += Text_Put_Str(&p[n], " p=");
                    n += Text_Put_U32(&p[n], sc->Phase);
                    n += Text_Put_Str(&p[n], " c=");
                    n += Text_Put_U32(&p[n], sc->Ch1_Mode);

                    /* L1 带角度/目标;L2~L4 只带 在线/零点 */
                    for (k = 0u; k < 4u; k++)
                    {
                        n += Text_Put_Str(&p[n], (k == 0u) ? " | L1:" : " L");
                        if (k != 0u)
                        {
                            n += Text_Put_U32(&p[n], (uint32_t)(k + 1u));
                            n += Text_Put_Str(&p[n], ":");
                        }
                        n += Text_Put_U32(&p[n], (lg[k].Online) ? 1u : 0u);
                        n += Text_Put_Str(&p[n], "/");
                        n += Text_Put_U32(&p[n], (lg[k].Zero_Valid) ? 1u : 0u);

                        if (k == 0u)
                        {
                            n += Text_Put_Str(&p[n], "/");
                            n += Text_Put_F32_3(&p[n], lg[k].Pos);
                            n += Text_Put_Str(&p[n], "/");
                            n += Text_Put_F32_3(&p[n], lg[k].Target);
                        }
                        n += Text_Put_Str(&p[n], " |");
                    }

                    /* 每台收到多少帧 + 最近一帧"不认识"的原始 id + 模式补写次数 */
                    n += Text_Put_Str(&p[n], " n=");
                    for (k = 0u; k < 4u; k++)
                    {
                        n += Text_Put_U32(&p[n], Stair_Motor_Get_Rx_Count(k));
                        if (k != 3u)
                        {
                            n += Text_Put_Str(&p[n], ",");
                        }
                    }
                    n += Text_Put_Str(&p[n], " u=");
                    n += Text_Put_Hex6(&p[n], Stair_Motor_Get_Unknown_Id());
                    n += Text_Put_Str(&p[n], " f=");
                    n += Text_Put_U32(&p[n], Stair_Motor_Get_RunMode_Fix_Count());

                    p[n++] = (uint8_t)'\r';
                    p[n++] = (uint8_t)'\n';

                    (void)Debug_Send_Raw(&huart7, s_txt7, s_txt, n);
                }
            }
        }
    }
#endif

    /* ③ 组帧头 */
    s_frame[0] = (uint8_t)DEBUG_SOF;
    s_frame[1] = (uint8_t)DEBUG_VERSION;
    Put_U16(&s_frame[2], len);
    Put_U16(&s_frame[4], (uint16_t)DEBUG_ID_TELEMETRY);
    Put_U16(&s_frame[6], s_seq);

    /* ④ payload */
    pl = &s_frame[8];

    pl[DEBUG_PL_ERR_LEVEL] = (uint8_t)Error_Get_Level();
    n = motor_task_get_count();
    if (n > DEBUG_MAX_MOTORS)
    {
        n = (uint8_t)DEBUG_MAX_MOTORS;
    }
    pl[DEBUG_PL_MOTOR_COUNT] = n;
    Put_U16(&pl[DEBUG_PL_ERR_CODE], Error_Get_Code());
    Put_U32(&pl[DEBUG_PL_FAULT_CODE], g_fault_code);
    Put_U32(&pl[DEBUG_PL_FAULT_CFSR], g_fault_cfsr);
    Put_U32(&pl[DEBUG_PL_FAULT_PC], g_fault_pc_psp);

    {
        const Imu_Data_t *imu = Imu_Get(IMU_CHANNEL_CHASSIS);
        Put_F32(&pl[DEBUG_PL_IMU + 0u], imu->Euler[0]);      /* roll  */
        Put_F32(&pl[DEBUG_PL_IMU + 4u], imu->Euler[1]);      /* pitch */
        Put_F32(&pl[DEBUG_PL_IMU + 8u], imu->Yaw_Total);     /* 连续 yaw */

        /* ★ 诊断块(12B):上位机直接显示,用来验证"初始化到底哪一步失败" ✓
             176: flash JEDEC ID      180: flags(见下)      181: ACC_CONF 回读
             182: BMI088 错误计数      184: 保留 */
        Put_U32(&pl[DEBUG_PL_DIAG + 0u], flash_jedec_id);
        {
            uint8_t flags = 0u;
            if (flash_init_ok)   { flags |= 0x01u; }
            if (bmi088_init_ok)  { flags |= 0x02u; }
            if (BMI088_Is_Online()) { flags |= 0x04u; }
            if (ws2812_init_ok)  { flags |= 0x08u; }
            if (buzzer_init_ok)  { flags |= 0x10u; }
            if (Log_Is_Ready())  { flags |= 0x20u; }
            if (Imu_Ext_Is_Online()) { flags |= 0x40u; }   /* bit6: external IMU online */
            pl[DEBUG_PL_DIAG + 4u] = flags;
        }
        pl[DEBUG_PL_DIAG + 5u] = bmi088_acc_conf;
        Put_U16(&pl[DEBUG_PL_DIAG + 6u], (uint16_t)(BMI088_Get_Error_Count() & 0xFFFFu));
        Put_U32(&pl[DEBUG_PL_DIAG + 8u], g_error_tick);   /* ★ error 任务心跳(不涨=它停了) */
        Put_F32(&pl[DEBUG_PL_ACCEL + 0u], imu->Accel[0]);
        Put_F32(&pl[DEBUG_PL_ACCEL + 4u], imu->Accel[1]);
        Put_F32(&pl[DEBUG_PL_ACCEL + 8u], imu->Accel[2]);

        /* ★ 各任务栈水位(单位:字=4B,越小越危险;<=1 就该加栈了 ✗)
           顺序和 motor/robot/error/cmd/imu/chassis/gimbal/highRise 一一对应 ✓ */
        {
            const uint32_t hwm[DEBUG_HWM_NUM] = {
                hwm_motor, hwm_robot, hwm_error, hwm_cmd,
                hwm_imu, hwm_chassis, hwm_gimbal, hwm_highRise
            };
            uint8_t k;

            for (k = 0u; k < DEBUG_HWM_NUM; k++)
            {
                uint16_t v = (hwm[k] > 0xFFFFu) ? 0xFFFFu : (uint16_t)hwm[k];
                Put_U16(&pl[DEBUG_PL_HWM + (k * 2u)], v);
            }
        }

        /* ★ 日志上电链(绝对 Flash 地址;0xFFFFFFFF = 没有上次记录) */
        {
            uint32_t prev_stop = Log_Get_Prev_Offset();
            uint32_t prev_start = Log_Get_Prev_Start();

            Put_U32(&pl[DEBUG_PL_LOG + 0u],  Log_Get_Boot_Id());
            Put_U32(&pl[DEBUG_PL_LOG + 4u],  FLASH_LOG_ADDR + 4096u + Log_Get_Boot_Start());
            Put_U32(&pl[DEBUG_PL_LOG + 8u],  (prev_start == 0xFFFFFFFFu) ? 0xFFFFFFFFu
                                                                        : (FLASH_LOG_ADDR + 4096u + prev_start));
            Put_U32(&pl[DEBUG_PL_LOG + 12u], (prev_stop == 0xFFFFFFFFu) ? 0xFFFFFFFFu
                                                                       : (FLASH_LOG_ADDR + 4096u + prev_stop));
            Put_U32(&pl[DEBUG_PL_LOG + 16u], Log_Get_Wrap_Count());
        }

        /* BMI088 温度(走加速度 die ⇒ 能判断加速度通路是否活着) */
        Put_F32(&pl[DEBUG_PL_TEMP], imu->Temp_C);

        /* ★ 8 个任务的心跳计数:数字不涨的那个任务就是卡住的 ✓ */
        {
            uint8_t k;
            for (k = 0u; k < DEBUG_TICK_NUM; k++)
            {
                Put_U32(&pl[DEBUG_PL_TICKS + (k * 4u)], g_task_tick[k]);
            }
        }

        /* ★ Flash 诊断(失败时才有意义):State / ErrorCode / Command / Receive / 原始 ID */
        Put_U32(&pl[DEBUG_PL_FLASH + 0u],  flash_diag_state);
        Put_U32(&pl[DEBUG_PL_FLASH + 4u],  flash_diag_err);
        Put_U32(&pl[DEBUG_PL_FLASH + 8u],  flash_diag_cmd);
        Put_U32(&pl[DEBUG_PL_FLASH + 12u], flash_diag_rcv);
        Put_U32(&pl[DEBUG_PL_FLASH + 16u], flash_diag_raw);
    }
    {
        const Chassis_Data_t *ch = Chassis_Get();
        Put_F32(&pl[DEBUG_PL_CHASSIS + 0u], ch->Vx);
        Put_F32(&pl[DEBUG_PL_CHASSIS + 4u], ch->Vy);
        Put_F32(&pl[DEBUG_PL_CHASSIS + 8u], ch->W);
    }
    {
        const Gimbal_Data_t *gi = Gimbal_Get();
        Put_F32(&pl[DEBUG_PL_GIMBAL + 0u], gi->Now[GIMBAL_AXIS_YAW]);
        Put_F32(&pl[DEBUG_PL_GIMBAL + 4u], gi->Now[GIMBAL_AXIS_PITCH]);
    }

    /* 每台电机 16B:下标 / 状态位 / 位置 / 转速 / 力矩(全是关节侧单位) */
    for (i = 0u; i < n; i++)
    {
        uint8_t *m = &pl[DEBUG_PL_MOTORS + (i * DEBUG_MOTOR_SIZE)];
        uint8_t flags = 0u;

        if (motor_task_is_init_ok(i))
        {
            flags |= 0x01u;
        }
        if (motor_task_is_online(i))
        {
            flags |= 0x02u;
        }
        if (motor_task_get_m_error(i) != 0u)
        {
            flags |= 0x04u;
        }

        m[DEBUG_M_ID] = i;
        m[DEBUG_M_FLAGS] = flags;
        Put_F32(&m[DEBUG_M_POS], motor_task_get_now_pos(i));
        Put_F32(&m[DEBUG_M_W], motor_task_get_now_w(i));       /* 关节侧 rad/s(motor_task 里已统一) */
        Put_F32(&m[DEBUG_M_T], motor_task_get_now_torque(i));
    }

    /* ⑤ CRC16(覆盖 [0..len-3]) + 发送 */
    crc = crc_ccitt(s_frame, (size_t)(len - 2u));
    Put_U16(&s_frame[len - 2u], crc);

    /* 两路同时发(内容完全一样;哪路忙就丢哪路,互不影响) */
    {
        bool sent = false;

#if DEBUG_USE_UART7
        sent = Debug_Send_One(&huart7, s_tx7, len) || sent;
#endif
#if DEBUG_USE_USART10
        sent = Debug_Send_One(&huart10, s_tx10, len) || sent;
#endif
        if (sent)
        {
            s_tx_frames++;
            s_seq++;
        }
    }
}

uint32_t Debug_Get_Tx_Frames(void)
{
    return s_tx_frames;
}

uint32_t Debug_Get_Tx_Skip(void)
{
    return s_tx_skip;
}

uint16_t Debug_Get_Frame_Size(void)
{
#if DEBUG_MOTOR_PID_ONLY
    return (uint16_t)DEBUG_MOTOR_PID_FRAME;
#else
    return (uint16_t)DEBUG_FRAME_SIZE;
#endif
}

static Debug_Watch_Slot_t *Debug_Watch_Find_Or_Alloc(const char *__name)
{
    if ((__name == NULL) || (__name[0] == '\0'))
    {
        return NULL;
    }
    for (uint8_t i = 0u; i < s_watch_count; i++)
    {
        if (s_watch[i].used && (strncmp(s_watch[i].name, __name, DEBUG_WATCH_NAME_MAX - 1u) == 0))
        {
            return &s_watch[i];
        }
    }
    if (s_watch_count >= DEBUG_WATCH_MAX)
    {
        return NULL;
    }
    Debug_Watch_Slot_t *slot = &s_watch[s_watch_count++];
    memset(slot, 0, sizeof(*slot));
    strncpy(slot->name, __name, DEBUG_WATCH_NAME_MAX - 1u);
    slot->name[DEBUG_WATCH_NAME_MAX - 1u] = '\0';
    slot->used = 1u;
    return slot;
}

void Debug_Watch_Set_Float(const char *__name, float __val)
{
    Debug_Watch_Slot_t *slot = Debug_Watch_Find_Or_Alloc(__name);
    if (slot != NULL)
    {
        slot->is_int = 0u;
        slot->fval   = __val;
    }
}

void Debug_Watch_Set_Int(const char *__name, int32_t __val)
{
    Debug_Watch_Slot_t *slot = Debug_Watch_Find_Or_Alloc(__name);
    if (slot != NULL)
    {
        slot->is_int = 1u;
        slot->ival   = __val;
    }
}

void Debug_Watch_Clear(void)
{
    memset(s_watch, 0, sizeof(s_watch));
    s_watch_count = 0u;
}

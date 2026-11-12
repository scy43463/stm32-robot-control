//
// motor_task.cpp — 电机子系统(C++):实例 + 初始化 + 接收分发 + “跑一拍”的 motor_task()
//
// 分层:
//   · 本文件:决定“有哪些电机 / 谁接收 / 何时发 / 单位换算”
//   · 驱动类:协议组帧、解析、PID(大疆的主机 PID 也在类里)
//   · 机器人层:创建 MOTOR 任务,按 robot_def.h 的周期调 motor_task()
//

#include "motor_task.h"

#include "robot_def.h"

/* ============================================================================
 * 一、配置
 * ========================================================================== */

/* ★ 电机总开关:0 = 系统里没有电机(不初始化、不驱动、不报电机错误码) */
#define MOTOR_TASK_ENABLE       1

/* ★ 现在装的是 **4 台 3508 麦轮**(一拖四:0x201~0x204 反馈,0x200 一帧发 4 台)。
   注册表下标 → 轮位(和 robot_def.h 的 CHASSIS_MOTOR_x 一一对应):
       0 = 右前(CAN 0x202)   1 = 左前(CAN 0x201)
       2 = 左后(CAN 0x204)   3 = 右后(CAN 0x203)
   ★ 下标按**轮位**排、不按 CAN ID 大小排 —— 底盘算法 s_m4_init 的轮序是固定的
     (右前/左前/左后/右后),这样 chassis_task 的 s_motor_index 保持 {0,1,2,3} 不用动。 */
#define MOTOR_DJ_N              4u

/* ★ 舵向位置环:麦轮不需要,0 = 关闭(只跑速度环)。
   关闭后:
     · motor_task() 强制 motor_speed,不再跑 PID_Angle;
     · motor_task_set_steer_rad() 返回 false;
     · 0x5C 的“发送角度”命令被忽略;
     · 0x5C 的 PID 只写速度环 Kp/Ki/Kd(位置环三个值忽略)。
   以后做舵轮要位置环,改回 1 即可。 */
#define MOTOR_POS_LOOP_ENABLE   0

/* 达妙(当前未接):反馈帧的 CAN id 是共用 Master ID,
   真正的电机身份在**数据第 1 字节的低 4 位**(高 4 位是 ERR) */
#define DM_MOTOR_N              0

#define MOTOR_DM_ENABLE_ON_INIT 0u      /* 0: 不发 DM 使能帧(总线上没有 DM ⇒ 会打成 BUS-OFF) */
#define MOTOR_DM_ENABLE_WAIT_MS 20u     /* 使能后等反馈的时长(反馈里带当前位置) */
#define MOTOR_DM_KP             30.0f   /* MIT 模式刚度:位置误差 → 力矩 */
#define MOTOR_DM_KD             1.0f    /* MIT 模式阻尼 */

/* 在线判定:100ms 没反馈 = 离线 */
#define MOTOR_ONLINE_TIMEOUT_US 100000u

/* 大疆 3508 标准版:**自带 19.2 减速箱**
   ⇒ 反馈(转速/位置)与目标都在**轮侧**,换算由 Class_Motor_DJ 内部按这个比值做。
   ★ 以后加一级外部减速,这里改成 19.2 × 外部比值(只改这一处)。 */
#define DJ_GEAR_RATIO           19.2f

/* 速度环 ★★ 台架首跑用保守值,按实车再调 ★★
   Target/Now 都是**轮侧 rad/s**,PID 输出是**轮侧 N·m**:
   · Kp = 0.40 ⇒ 12 rad/s(约 115 rpm)误差 ≈ 4.8 N·m:起步够力,又不至于一给就冲;
   · Ki 每 1 ms 累加一次,先给 0.002;抖就减小,或把积分限幅再压低;
   · Kd 速度环用不上,保持 0。 */
#define DJ_KP                   0.40f
#define DJ_KI                   0.002f
#define DJ_KD                   0.0f
/* M3508 + C620:轮侧输出力矩上限约 6 N·m(0.3 N·m × 19.2)。
   PID 的 max_out 必须是 N·m,不能写 16384(raw)—— 否则永远不饱和,积分会一直涨。 */
#define DJ_SPEED_MAX_OUT        6.0f
/* 积分限幅:0.5 N·m 足够消稳态误差,又不至于堵转时把电流顶死 */
#define DJ_SPEED_MAX_IOUT       0.50f
/* 位置环(舵向角度)默认参数 —— 先全部给 0,由串口逐个调 */
#define DJ_STEER_KP             0.0f
#define DJ_STEER_KD             0.0f
#define DJ_STEER_MAX_W          20.0f   /* 位置环输出 = 速度目标上限 [rad/s] */

/* ============================================================================
 * 二、依赖
 * ========================================================================== */

#include "math_support.h"       /* MATH_RPM_TO_RADPS:rpm ↔ rad/s 只在这里换算 */
#include "bsp_timestamp.h"      /* 反馈时刻 / 在线判定 */
#include "bsp_fdcan.h"          /* 每路 CAN 注册一个接收回调 */

#if MOTOR_485_ENABLE
#include "bsp_uart.h"
#include "motor_YS.h"
#endif

#include "motor_DJ.h"
#if (DM_MOTOR_N > 0)
#include "motor_DM.h"
#endif

/* ============================================================================
 * 三、实例
 * ========================================================================== */

#if (DM_MOTOR_N > 0)
static Class_Motor_DM dm_motor[DM_MOTOR_N];    /* 下标 i ↔ 电机 id (i+1) */
#endif

/* 4 台 3508 麦轮:整组一个对象 —— 一次 Init、一起算 PID、**一帧 0x200** 发出去。
   ★ ids 的顺序 = **注册表下标**(轮位),不是 CAN ID 大小:
       下标 0 右前 = 0x202 | 1 左前 = 0x201 | 2 左后 = 0x204 | 3 右后 = 0x203 */
static Class_Motor_DJ_Group dj_group;
static const uint16_t s_dj_ids[MOTOR_DJ_UNIT_MAX] = {CAN_M2_ID, CAN_M1_ID, CAN_M4_ID, CAN_M3_ID};
static_assert(MOTOR_DJ_N == MOTOR_DJ_UNIT_MAX, "MOTOR_DJ_N 必须等于大疆一拖四的台数(4)");

static volatile float    g_dj_target_rpm[MOTOR_DJ_N] = {0.0f};  /* 速度目标 [rpm,轮侧] */
static volatile float    g_dj_target_rad[MOTOR_DJ_N] = {0.0f};  /* 位置目标 [rad](舵向才用) */
static volatile uint32_t dj_rx_us[MOTOR_DJ_N] = {0u};           /* 最近一次反馈时刻 [us] */
static volatile bool     s_manual_override = false;             /* 串口调试接管:底盘不许再写电机 */

/* 名字(顺序 = 注册表下标):error_task / 调试显示用 */
static const char *const s_dj_name[MOTOR_DJ_N] = {
    "CAN1-DJ3508-RF", "CAN1-DJ3508-LF", "CAN1-DJ3508-LR", "CAN1-DJ3508-RR"
};

volatile uint8_t dbg_init_step = 0u;               /* 初始化进度:1~6,6=完成;0xE1=整组 Init 失败 */

/* ============================================================================
 * 四、RS485 电机(宇树 YS)
 * ========================================================================== */
#if MOTOR_485_ENABLE
extern volatile bool motor_485_init_ok;     /* 定义在 robot.cpp */

struct Motor485Cfg
{
    UART_HandleTypeDef     *uart;
    uint8_t                 id;
    motor_YS_Model          model;
    motor_Control_mode      mode;
    Enum_Motor_Control_Freq freq;
};

static const Motor485Cfg s_485_cfg[] = {
    { &huart3, 0u, MOTOR_YS_M8010, motor_speed, Motor_Control_Freq_1000HZ },
};

#define MOTOR_485_NUM   ((uint8_t)(sizeof(s_485_cfg) / sizeof(s_485_cfg[0])))

static Class_Motor_YS s_ys[MOTOR_485_NUM];
static uint8_t s_485_inited = 0u;
static bool    s_485_port_done[2] = { false, false };   /* 0 = huart2, 1 = huart3 */

static uint8_t Motor485_Port_Slot(UART_HandleTypeDef *__h)
{
    if (__h == &huart2) { return 0u; }
    if (__h == &huart3) { return 1u; }
    return 0xFFu;
}

/* ISR 上下文:同一串口的电机都喂一遍(recv 自己按帧长校验) */
static void Motor485_Rx_Callback(UART_HandleTypeDef *__huart, uint8_t *__buf, uint16_t __size)
{
    if ((__buf == nullptr) || (__size == 0u))
    {
        return;
    }

    for (uint8_t i = 0u; i < s_485_inited; i++)
    {
        if (s_485_cfg[i].uart == __huart)
        {
            s_ys[i].recv(0u, __buf, (uint8_t)__size);
        }
    }
}
#endif /* MOTOR_485_ENABLE */

/* ============================================================================
 * 五、接收:每条 CAN 一个回调
 *   ★ 一条总线只挂一个品牌;回调在 ISR 上下文,只解析、不阻塞
 * ========================================================================== */
static void CAN1_Callback(FDCAN_RxHeaderTypeDef Header, uint8_t *Buffer)
{
    /* 大疆反馈 id 就是电机身份(0x201~0x20B):按 id 找到注册表下标再分发 */
    if ((Header.Identifier >= CAN_M1_ID) && (Header.Identifier <= CAN_MB_ID))
    {
        for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
        {
            if (!dj_group.Is_Used(i))
            {
                continue;
            }

            if (dj_group[i].Get_CAN_Id() == Header.Identifier)
            {
                dj_group[i].recv(Header.Identifier, Buffer, 8u);
                dj_rx_us[i] = Timestamp_Get_Us32();
                break;
            }
        }
        return;
    }

#if (DM_MOTOR_N > 0)
    if (Buffer == nullptr)
    {
        return;
    }

    const uint8_t motor_id = Buffer[0] & 0x0Fu;
    if ((motor_id >= 1u) && (motor_id <= DM_MOTOR_N))
    {
        dm_motor[motor_id - 1u].recv(Header.Identifier, Buffer, 8u);
    }
#endif
}

/* ============================================================================
 * 六、跑一拍
 * ========================================================================== */
extern "C" void motor_task(void)
{
#if MOTOR_TASK_ENABLE
    /* ① 逐台写目标:模式以电机类里的 Motor_Control_mode 为唯一真源
       (位置模式用 rad,速度模式用 rpm → rad/s) */
    for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
    {
        if (!dj_group.Is_Used(i))
        {
            continue;
        }

        /* 反馈掉了还继续积分 ⇒ 一恢复就猛冲;直接 lose,等重新给命令再 enable */
        if (!motor_task_is_online(i))
        {
            g_dj_target_rpm[i] = 0.0f;
            if (dj_group[i].Get_Send_Status() == Motor_Status_ENABLE)
            {
                dj_group[i].lose();
            }
            continue;
        }

#if MOTOR_POS_LOOP_ENABLE
        if (dj_group[i].Get_Motor_Control_mode() == motor_pos)
        {
            dj_group[i].Set_Pos(g_dj_target_rad[i]);
        }
        else
        {
            dj_group[i].Set_W(g_dj_target_rpm[i] * MATH_RPM_TO_RADPS);
        }
#else
        /* 只调速度环:任何 API 误切到 motor_pos 都强制拉回 motor_speed */
        if (dj_group[i].Get_Motor_Control_mode() != motor_speed)
        {
            dj_group[i].Set_Motor_Control_mode(motor_speed);
            dj_group[i].PID_speed.Clear();
        }
        dj_group[i].Set_W(g_dj_target_rpm[i] * MATH_RPM_TO_RADPS);
#endif
    }

    /* ② 到点:**整组**一起算 PID → **一帧** 0x200 发出去
       ⚠️ 大疆一拖四:逐台 send() 会把同一帧发 4 次(TX 白占 + 相位乱) */
    if (dj_group.Is_Send_Due())
    {
        dj_group.PID_Calculate_All();
        dj_group.Send();
    }
#endif

#if MOTOR_485_ENABLE
    /* 485 是半双工一问一答:到点才发 */
    for (uint8_t i = 0u; i < s_485_inited; i++)
    {
        if (s_ys[i].Is_Send_Due())
        {
            s_ys[i].send();
        }
    }
#endif

#if (DM_MOTOR_N > 0)
    for (uint8_t i = 0u; i < DM_MOTOR_N; i++)
    {
        if (dm_motor[i].Is_Send_Due())
        {
            dm_motor[i].send();
        }
    }
#endif
}

/* ============================================================================
 * 七、初始化(只初始化 + 注册接收,不建任务)
 * ========================================================================== */
extern "C" void motor_task_init(void)
{
#if MOTOR_TASK_ENABLE
    /* ★ 先 Init 电机,再启动总线/开中断:
       否则第一帧反馈可能在对象配置好之前进回调。
       4 台同一组(0x201~0x204)⇒ 一个组对象、一帧 0x200 发出去 */
    if (!dj_group.Init(&hfdcan1, s_dj_ids, MOTOR_DJ_M3508, motor_speed, Motor_Control_Freq_1000HZ))
    {
        /* 4 个 id 有非法/不同组时整组不动:停在 0xE1,调试器一眼看出是 id/组配置错 */
        dbg_init_step = 0xE1u;
    }
    else
    {
        dbg_init_step = 1u;

        for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
        {
            /* 3508 标准版自带 19.2 减速箱:反馈/力矩都在轮侧换算 */
            dj_group[i].Set_Gearbox_Rate(DJ_GEAR_RATIO);
        }
        dbg_init_step = 2u;

        for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
        {
            dj_group[i].PID_speed.Init(DJ_KP, DJ_KI, DJ_KD, 0.0f,
                                       DJ_SPEED_MAX_OUT, DJ_SPEED_MAX_IOUT);
        }
        dbg_init_step = 3u;

#if MOTOR_POS_LOOP_ENABLE
        /* 位置环默认参数;不用位置模式也不会影响速度模式 */
        for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
        {
            dj_group[i].PID_Angle.Init_PD(DJ_STEER_KP, DJ_STEER_KD, DJ_STEER_MAX_W);
            dj_group[i].PID_Angle.Set_Angle_Mode(true);
        }
#endif
        dbg_init_step = 4u;

        /* 注册回调 + 启动总线 + 开 RX FIFO0 中断(由 bsp_fdcan 统一分发) */
        bsp_can_init(&hfdcan1, CAN1_Callback);
        dbg_init_step = 5u;

        /* 大疆没有失能帧:enable() 只置命令位;之后每拍持续发帧 */
        for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
        {
            dj_group[i].enable();
        }
        dbg_init_step = 6u;
    }
#endif

#if MOTOR_485_ENABLE
    {
        bool ok485 = true;

        for (uint8_t i = 0u; i < MOTOR_485_NUM; i++)
        {
            const Motor485Cfg *cfg = &s_485_cfg[i];
            uint8_t slot = Motor485_Port_Slot(cfg->uart);

            if (slot == 0xFFu)
            {
                ok485 = false;
                continue;
            }

            s_ys[i].Init(cfg->uart, cfg->id, cfg->model, cfg->mode, cfg->freq, true);

            if (!s_485_port_done[slot])
            {
                USART_RX485_init_Ex(cfg->uart, s_ys[i].Get_Recv_Len(), Motor485_Rx_Callback);
                s_485_port_done[slot] = true;
            }

            s_485_inited = (uint8_t)(i + 1u);
        }

#if MOTOR_485_AUTO_ENABLE
        for (uint8_t i = 0u; i < s_485_inited; i++)
        {
            s_ys[i].enable();
        }
#endif

        motor_485_init_ok = ok485;
    }
#endif

#if (DM_MOTOR_N > 0) && MOTOR_DM_ENABLE_ON_INIT
    /* 达妙:先发 0xFC 使能,等第一帧反馈,再把目标填成当前位置 ⇒ 上电不冲 */
    for (uint8_t i = 0u; i < DM_MOTOR_N; i++)
    {
        dm_motor[i].Set_Kp(MOTOR_DM_KP);
        dm_motor[i].Set_Kd(MOTOR_DM_KD);
        dm_motor[i].enable();
    }

    HAL_Delay(MOTOR_DM_ENABLE_WAIT_MS);

    for (uint8_t i = 0u; i < DM_MOTOR_N; i++)
    {
        dm_motor[i].Set_Pos(dm_motor[i].Get_Now_Pos());
        dm_motor[i].Set_W(0.0f);
        dm_motor[i].Set_T(0.0f);
    }
#endif

    /* 任务不在这里建 —— 见 robot_task.cpp::OSTaskInit() */
}

/* ============================================================================
 * 八、逐台状态(给 error_task 用)
 * ========================================================================== */

extern "C" uint8_t motor_task_get_count(void)
{
#if MOTOR_TASK_ENABLE
    return (uint8_t)MOTOR_DJ_N;     /* 4 台麦轮(下标 = 轮位,见本文件顶部) */
#else
    return 0u;
#endif
}

extern "C" bool motor_task_is_init_ok(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return false;
    }
#if MOTOR_TASK_ENABLE
    /* 大疆的 Motor_Status 只镜像命令值 ⇒ 用“是否收到过反馈”判断;
       dj_rx_us 只在 CAN1_Callback 解析成功后更新 */
    return (dj_rx_us[__index] != 0u);
#else
    return false;
#endif
}

extern "C" bool motor_task_is_online(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return false;
    }
#if MOTOR_TASK_ENABLE
    if (dj_rx_us[__index] == 0u)
    {
        return false;
    }
    return ((uint32_t)(Timestamp_Get_Us32() - dj_rx_us[__index]) < MOTOR_ONLINE_TIMEOUT_US);
#else
    return false;
#endif
}

extern "C" uint8_t motor_task_get_m_error(uint8_t __index)
{
    (void)__index;
    return 0u;      /* 大疆反馈里没有故障码字段 */
}

extern "C" const char *motor_task_get_name(uint8_t __index)
{
#if MOTOR_TASK_ENABLE
    if (__index >= motor_task_get_count())
    {
        return "N/A";
    }
    return s_dj_name[__index];
#else
    (void)__index;
    return "N/A";
#endif
}

/* ============================================================================
 * 九、给上层写目标 / 读反馈
 *   对外:底盘用 rpm;电机接口用关节侧 rad / rad·s⁻¹ / N·m
 *   换算只在本文件做一次
 * ========================================================================== */

extern "C" bool motor_task_set_mit(uint8_t __index, float __pos, float __w, float __t, float __kp, float __kd)
{
    (void)__t; (void)__kp; (void)__kd;      /* 大疆没有 MIT 帧;PD 在类内 PID 里 */

    if (__index >= motor_task_get_count())
    {
        return false;
    }

    /* 速度模式用 __w;位置模式用 __pos。当前模式由 set_steer_rad/set_wheel_rpm 决定。
       ⚠️ 这里只更新目标缓存,真正 Set_Pos/Set_W 由 motor_task() 每拍统一做,
          否则会被 motor_task() 里的目标覆盖 */
    g_dj_target_rad[__index] = __pos;
    g_dj_target_rpm[__index] = __w / MATH_RPM_TO_RADPS;   /* rad/s → rpm */
    return true;
}

extern "C" bool motor_task_set_wheel_rpm(uint8_t __index, float __rpm, float __kd)
{
    (void)__kd;

    if (__index >= motor_task_get_count())
    {
        return false;
    }

    /* 串口调试接管后,底盘的 500Hz 写入一律忽略,避免把调试目标覆盖掉 */
    if (s_manual_override)
    {
        return false;
    }

    /* 模式切换时才清 PID,避免底盘 500Hz 反复调本函数把积分清掉 */
    if (dj_group[__index].Get_Motor_Control_mode() != motor_speed)
    {
        dj_group[__index].Set_Motor_Control_mode(motor_speed);
        dj_group[__index].PID_speed.Clear();
    }

    /* 从有速度切到 0:把积分清掉,别让 Iout 残留在零速时继续顶力矩 */
    if ((__rpm == 0.0f) && (g_dj_target_rpm[__index] != 0.0f))
    {
        dj_group[__index].PID_speed.Clear();
    }

    g_dj_target_rpm[__index] = __rpm;

    /* 之前因离线被 lose 过:有非零目标且已恢复在线时重新使能 */
    if ((__rpm != 0.0f) && motor_task_is_online(__index) &&
        (dj_group[__index].Get_Send_Status() != Motor_Status_ENABLE))
    {
        dj_group[__index].enable();
    }
    return true;
}

extern "C" float motor_task_get_wheel_rpm(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return 0.0f;
    }

    return dj_group[__index].Get_Now_W() / MATH_RPM_TO_RADPS;   /* rad/s → rpm */
}

extern "C" float motor_task_get_now_torque(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return 0.0f;
    }
    return dj_group[__index].Get_Now_T();       /* 轮侧 N·m / 关节侧 */
}

extern "C" float motor_task_get_now_pos(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return 0.0f;
    }
    return dj_group[__index].Get_Now_pos();     /* 轮侧 rad / 关节侧 */
}

extern "C" float motor_task_get_now_w(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return 0.0f;
    }
    return dj_group[__index].Get_Now_W();       /* 轮侧 rad/s / 关节侧 */
}

extern "C" float motor_task_get_pid_out(uint8_t __index)
{
    if (__index >= motor_task_get_count())
    {
        return 0.0f;
    }
    return dj_group[__index].Get_Send_Data().T;   /* 速度环 PID 输出(轮侧力矩) */
}

extern "C" bool motor_task_set_steer_rad(float __rad)
{
#if !MOTOR_POS_LOOP_ENABLE
    (void)__rad;
    return false;   /* 位置环关闭:舵向角度接口不可用 */
#else
    if (motor_task_get_count() == 0u)
    {
        return false;
    }

    if (dj_group[0].Get_Motor_Control_mode() != motor_pos)
    {
        dj_group[0].Set_Motor_Control_mode(motor_pos);
        dj_group[0].PID_Angle.Clear();
        dj_group[0].PID_speed.Clear();
    }

    g_dj_target_rad[0] = __rad;
    dj_group[0].Set_Pos(__rad);
    return true;
#endif
}

extern "C" float motor_task_get_steer_rad(void)
{
    if (motor_task_get_count() == 0u)
    {
        return 0.0f;
    }
    return dj_group[0].Get_Now_pos();
}

extern "C" void motor_task_set_target_rpm(float __rpm)
{
#if MOTOR_TASK_ENABLE
    /* 只改 0 号(右前)的目标:台架单轮测试用;整车走底盘 → set_wheel_rpm */
    g_dj_target_rpm[0] = __rpm;
#else
    (void)__rpm;
#endif
}

extern "C" float motor_task_get_target_rpm(void)
{
#if MOTOR_TASK_ENABLE
    return g_dj_target_rpm[0];
#else
    return 0.0f;
#endif
}

extern "C" float motor_task_get_pid_target_rpm(void)
{
#if MOTOR_TASK_ENABLE
    /* send_data.W 才是速度环真正吃到的目标:
       速度模式 = g_dj_target_rpm;位置模式 = PID_Angle 的输出 */
    return dj_group[0].Get_Send_Data().W / MATH_RPM_TO_RADPS;
#else
    return 0.0f;
#endif
}

extern "C" float motor_task_get_target_rad(void)
{
#if MOTOR_TASK_ENABLE
    return g_dj_target_rad[0];
#else
    return 0.0f;
#endif
}

/* ============================================================================
 * 十、串口调试(上位机“电机调试”窗口,0x5C 帧)
 *   命令一旦生效就锁住底盘写入,直到复位。
 * ========================================================================== */
extern "C" void motor_task_debug_set_speed_rpm(int16_t __rpm)
{
#if MOTOR_TASK_ENABLE
    if (motor_task_get_count() == 0u)
    {
        return;
    }

    /* ★ 没有反馈时不许给速度:否则 PID 看不到实际转速,会开环输出力矩 */
    if (!motor_task_is_online(0u))
    {
        g_dj_target_rpm[0] = 0.0f;
        return;
    }

    if (dj_group[0].Get_Motor_Control_mode() != motor_speed)
    {
        dj_group[0].Set_Motor_Control_mode(motor_speed);
        dj_group[0].PID_speed.Clear();
        dj_group[0].PID_Angle.Clear();
        g_dj_target_rad[0] = dj_group[0].Get_Now_pos();   /* 防止以后切位置模式时用旧目标 */
    }

    /* 从有速度切到 0:清积分,别让 Iout 在零速时残留成顶力矩 */
    if ((__rpm == 0) && (g_dj_target_rpm[0] != 0.0f))
    {
        dj_group[0].PID_speed.Clear();
    }

    g_dj_target_rpm[0] = (float)__rpm;

    if (dj_group[0].Get_Send_Status() != Motor_Status_ENABLE)
    {
        dj_group[0].enable();                          /* 从 stop 状态恢复 */
    }

    s_manual_override = true;
#else
    (void)__rpm;
#endif
}

extern "C" void motor_task_debug_set_pos_mdeg(int32_t __mdeg)
{
#if (MOTOR_TASK_ENABLE && MOTOR_POS_LOOP_ENABLE)
    if (motor_task_get_count() == 0u)
    {
        return;
    }

    /* 没有反馈时位置环同样没有意义 */
    if (!motor_task_is_online(0u))
    {
        return;
    }

    const fp32 rad = (fp32)__mdeg * 0.001f * (PI / 180.0f);   /* 0.001° → rad */

    if (dj_group[0].Get_Motor_Control_mode() != motor_pos)
    {
        dj_group[0].Set_Motor_Control_mode(motor_pos);
        dj_group[0].PID_Angle.Clear();
        dj_group[0].PID_speed.Clear();
    }

    g_dj_target_rad[0] = rad;

    if (dj_group[0].Get_Send_Status() != Motor_Status_ENABLE)
    {
        dj_group[0].enable();
    }

    s_manual_override = true;
#else
    (void)__mdeg;   /* 位置环关闭:0x5C 角度命令直接忽略 */
#endif
}

extern "C" void motor_task_debug_set_pid(float __skp, float __ski, float __skd,
                                         float __pkp, float __pki, float __pkd)
{
#if MOTOR_TASK_ENABLE
    /* 速度环:输出 = 轮侧力矩;限幅沿用当前整定值。
       ★ 调试只对 0 号(右前)生效:4 台各有自己的 PID,整车调参请走底盘 */
    dj_group[0].PID_speed.Init(__skp, __ski, __skd, 0.0f, DJ_SPEED_MAX_OUT, DJ_SPEED_MAX_IOUT);

    /* 位置环参数也保存下来,方便回读;MOTOR_POS_LOOP_ENABLE=0 时它不参与控制 */
    dj_group[0].PID_Angle.Init(__pkp, __pki, __pkd, 0.0f, DJ_STEER_MAX_W, 0.0f);
    dj_group[0].PID_Angle.Set_Angle_Mode(true);

    s_manual_override = true;
#else
    (void)__skp; (void)__ski; (void)__skd;
    (void)__pkp; (void)__pki; (void)__pkd;
#endif
}

extern "C" void motor_task_debug_get_pid(float *__pid6)
{
    if (__pid6 == nullptr)
    {
        return;
    }

    __pid6[0] = dj_group[0].PID_speed.Get_KP();
    __pid6[1] = dj_group[0].PID_speed.Get_KI();
    __pid6[2] = dj_group[0].PID_speed.Get_KD();
    __pid6[3] = dj_group[0].PID_Angle.Get_KP();
    __pid6[4] = dj_group[0].PID_Angle.Get_KI();
    __pid6[5] = dj_group[0].PID_Angle.Get_KD();
}

extern "C" void motor_task_debug_stop(void)
{
#if MOTOR_TASK_ENABLE
    s_manual_override = true;

    for (uint8_t i = 0u; i < MOTOR_DJ_N; i++)
    {
        g_dj_target_rpm[i] = 0.0f;
        g_dj_target_rad[i] = dj_group[i].Get_Now_pos();
        dj_group[i].lose();   /* 发一帧 0 电流 + 命令位 DISABLE;后续 send() 继续发 0 */
    }
#endif
}

/* ============================================================================
 * chassis_lift.cpp — 底盘四腿独立抬升/降落状态机(与爬楼梯解耦, 供上位机单独调用)
 * 说明 / 调用方式 / 上板自检 见同目录 chassis_lift.md
 * ========================================================================== */

#include "chassis_lift/chassis_lift.h"

#include "bsp_timestamp.h"
#include "msg_center/msg_center.h"
#include "platform_30cm/platform_30cm.h"
#include "stair/stair_climb.h"
#include "stair/stair_motor.h"

#include <math.h>
#include <string.h>

static_assert(sizeof(Msg_Chassis_Lift_Cmd_t) <= MSG_SLOT_SIZE,
              "Msg_Chassis_Lift_Cmd_t exceeds MSG_SLOT_SIZE");

volatile Chassis_Lift_Lab_t g_chassis_lift_lab = { 0u, 0u, 0.0f, 0u };

static Chassis_Lift_Data_t s_data;
static uint32_t            s_t0_ms      = 0u;
static uint32_t            s_msg_seq    = 0u;
static bool                s_inited     = false;
static bool                s_soft_zone  = false;   /* 1 = 已进入末端柔着陆缓冲区间 */

static float Clamp_Rad(float __rad)
{
    if (__rad < 0.0f) { return 0.0f; }
    if (__rad > CHASSIS_LIFT_MAX_RAD) { return CHASSIS_LIFT_MAX_RAD; }
    return __rad;
}

static void Apply_Symmetric_Target(float __mag_rad)
{
    /* 与 stair_climb.cpp 四腿方向约定一致: ID1(+), ID2(-), ID3(+), ID4(-) */
    const float tgt[4] = { +__mag_rad, -__mag_rad, +__mag_rad, -__mag_rad };
    Stair_Motor_Set_Targets(tgt);
}

static bool Execute_Action(uint8_t __action, float __height_m, uint32_t __now_ms)
{
    if (__action == (uint8_t)MSG_CHASSIS_LIFT_NONE)
    {
        return false;
    }

    /* 安全互锁: 正在执行 14 步爬楼梯或上/下 30cm 高台时绝不抢占四腿电机 */
    if (Stair_Climb_Is_Active() || Platform_30cm_Is_Active())
    {
        s_data.Rejected_Count++;
        return false;
    }

    switch ((Enum_Msg_Chassis_Lift_Action)__action)
    {
    case MSG_CHASSIS_LIFT_RAISE:
    {
        const float mag = (__height_m > 0.001f)
                            ? Clamp_Rad(__height_m / CHASSIS_LIFT_M_PER_RAD)
                            : CHASSIS_LIFT_MAX_RAD;
        Stair_Motor_Enable(true);
        Stair_Motor_Set_Pitch_Trim(0.0f);
        Stair_Motor_Set_Trap_Limits(CHASSIS_LIFT_VMAX_RAD_S, CHASSIS_LIFT_AMAX_RAD_S2);
        Stair_Motor_Set_Gain_Mode(1u);          /* 抬升保持刚度(Kp=55, Kd=2.2), 稳撑 10~20 s 不下垂 */
        Apply_Symmetric_Target(mag);

        s_data.State      = (uint8_t)CHASSIS_LIFT_STATE_RAISE;
        s_data.Target_Rad = mag;
        s_data.In_Position = false;
        s_soft_zone       = false;
        s_t0_ms           = __now_ms;
        s_data.Cmd_Count++;
        return true;
    }

    case MSG_CHASSIS_LIFT_LOWER:
    {
        Stair_Motor_Enable(true);
        Stair_Motor_Set_Pitch_Trim(0.0f);
        Stair_Motor_Set_Trap_Limits(CHASSIS_LIFT_VMAX_RAD_S, CHASSIS_LIFT_AMAX_RAD_S2);
        Stair_Motor_Set_Gain_Mode(1u);          /* 同步平稳降落, 到位后在 Task 中切回平地保持档(2) */
        Apply_Symmetric_Target(0.0f);

        s_data.State      = (uint8_t)CHASSIS_LIFT_STATE_LOWER;
        s_data.Target_Rad = 0.0f;
        s_data.In_Position = false;
        s_soft_zone       = false;
        s_t0_ms           = __now_ms;
        s_data.Cmd_Count++;
        return true;
    }

    case MSG_CHASSIS_LIFT_STOP:
    {
        Stair_Motor_Set_Pitch_Trim(0.0f);
        Stair_Motor_Hold_All();
        Stair_Motor_Set_Gain_Mode(1u);

        s_data.State      = (uint8_t)CHASSIS_LIFT_STATE_STOP;
        s_data.In_Position = true;
        s_t0_ms           = __now_ms;
        s_data.Cmd_Count++;
        return true;
    }

    default:
        return false;
    }
}

extern "C" void Chassis_Lift_Init(void)
{
    memset(&s_data, 0, sizeof(s_data));
    s_data.State      = (uint8_t)CHASSIS_LIFT_STATE_IDLE;
    s_t0_ms           = (uint32_t)Timestamp_Get_Ms();
    s_msg_seq         = Msg_Get_Seq(MSG_TOPIC_CHASSIS_LIFT);
    g_chassis_lift_lab.ack_seq = g_chassis_lift_lab.seq;
    s_inited          = true;
}

extern "C" bool Chassis_Lift_Raise(float __height_m)
{
    Msg_Chassis_Lift_Cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.action   = (uint8_t)MSG_CHASSIS_LIFT_RAISE;
    cmd.height_m = __height_m;
    return Msg_Publish(MSG_TOPIC_CHASSIS_LIFT, &cmd, (uint16_t)sizeof(cmd));
}

extern "C" bool Chassis_Lift_Lower(void)
{
    Msg_Chassis_Lift_Cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.action = (uint8_t)MSG_CHASSIS_LIFT_LOWER;
    return Msg_Publish(MSG_TOPIC_CHASSIS_LIFT, &cmd, (uint16_t)sizeof(cmd));
}

extern "C" void Chassis_Lift_Stop(void)
{
    Msg_Chassis_Lift_Cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.action = (uint8_t)MSG_CHASSIS_LIFT_STOP;
    (void)Msg_Publish(MSG_TOPIC_CHASSIS_LIFT, &cmd, (uint16_t)sizeof(cmd));
}

extern "C" bool Chassis_Lift_Is_Active(void)
{
    return (s_data.State != (uint8_t)CHASSIS_LIFT_STATE_IDLE);
}

extern "C" const Chassis_Lift_Data_t *Chassis_Lift_Get(void)
{
    return &s_data;
}

extern "C" void Chassis_Lift_Task(void)
{
    if (!s_inited)
    {
        return;
    }

    const uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();

    /* ① 订阅 msg_center 独立抬升话题(上位机 / 其他 App 模块完全解耦调用) */
    if (Msg_Is_New(MSG_TOPIC_CHASSIS_LIFT, s_msg_seq))
    {
        Msg_Chassis_Lift_Cmd_t cmd;
        if (Msg_Latest(MSG_TOPIC_CHASSIS_LIFT, &cmd, (uint16_t)sizeof(cmd), &s_msg_seq))
        {
            (void)Execute_Action(cmd.action, cmd.height_m, now_ms);
        }
    }

    /* ② 处理 SWD 在线单测命令槽 */
    const uint32_t lab_seq = g_chassis_lift_lab.seq;
    if (lab_seq != g_chassis_lift_lab.ack_seq)
    {
        (void)Execute_Action((uint8_t)g_chassis_lift_lab.action, g_chassis_lift_lab.height_m, now_ms);
        g_chassis_lift_lab.ack_seq = lab_seq;
    }

    /* ③ 刷新高度反馈与状态流转 */
    const Stair_Leg_Data_t *legs = Stair_Motor_Get();
    const float avg_rad = 0.25f * (fabsf(legs[0].Pos) + fabsf(legs[1].Pos) +
                                   fabsf(legs[2].Pos) + fabsf(legs[3].Pos));
    s_data.Current_Height_M = avg_rad * CHASSIS_LIFT_M_PER_RAD;
    s_data.State_Ms         = (uint32_t)(now_ms - s_t0_ms);

    if (s_data.State == (uint8_t)CHASSIS_LIFT_STATE_RAISE)
    {
        /* 末端柔着陆: 距目标最后 0.80 rad (≈3.6 cm) 切入缓冲限速, 到位柔和不硬砸 */
        if (!s_soft_zone && (fabsf(s_data.Target_Rad - avg_rad) <= CHASSIS_LIFT_SOFT_ZONE_RAD))
        {
            s_soft_zone = true;
            Stair_Motor_Set_Trap_Limits(CHASSIS_LIFT_SOFT_VMAX, CHASSIS_LIFT_SOFT_AMAX);
        }
        /* 状态 1: 持续保持在目标高度(无超时自动下落, 直到收到 LOWER 或 STOP) */
        s_data.In_Position = Stair_Motor_All_In_Position();
    }
    else if (s_data.State == (uint8_t)CHASSIS_LIFT_STATE_LOWER)
    {
        /* 末端柔着陆: 离地最后 0.80 rad (≈3.6 cm) 切入缓冲限速, 轻落不砸地 */
        if (!s_soft_zone && (avg_rad <= CHASSIS_LIFT_SOFT_ZONE_RAD))
        {
            s_soft_zone = true;
            Stair_Motor_Set_Trap_Limits(CHASSIS_LIFT_SOFT_VMAX, CHASSIS_LIFT_SOFT_AMAX);
        }
        /* 状态 2: 四腿平稳降回 0 rad, 到位后切回平地保持档并释放回 IDLE */
        const bool arrived = Stair_Motor_All_In_Position() && (avg_rad < 0.25f);
        if (arrived || (s_data.State_Ms >= CHASSIS_LIFT_LOWER_TIMEOUT))
        {
            Stair_Motor_Set_Trap_Limits(STAIR_TRAP_VMAX_DEFAULT, STAIR_TRAP_AMAX_DEFAULT);
            Stair_Motor_Set_Gain_Mode(2u);      /* 回平地保持档(小力矩架住腿) */
            s_data.In_Position = arrived;
            s_data.State       = (uint8_t)CHASSIS_LIFT_STATE_IDLE;
            s_soft_zone        = false;
            s_t0_ms            = now_ms;
        }
    }
}

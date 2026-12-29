/* ============================================================================
 * platform_30cm.cpp — 上/下 30cm 高台独立解耦状态机(供上位机单独调用)
 * 说明 / 时序 / 上板自检 见同目录 platform_30cm.md
 * ========================================================================== */

#include "platform_30cm/platform_30cm.h"

#include "bsp_timestamp.h"
#include "chassis_lift/chassis_lift.h"
#include "gantry/gantry_task.h"
#include "msg_center/msg_center.h"
#include "relay/relay_task.h"
#include "stair/stair_ch1.h"
#include "stair/stair_climb.h"
#include "stair/stair_motor.h"

#include <math.h>
#include <string.h>

static_assert(sizeof(Msg_Platform_30cm_Cmd_t) <= MSG_SLOT_SIZE,
              "Msg_Platform_30cm_Cmd_t exceeds MSG_SLOT_SIZE");

volatile Platform_30cm_Lab_t g_platform_30cm_lab = { 0u, 0u, 0u };

static Platform_30cm_Data_t s_data;
static uint32_t             s_t0_ms     = 0u;
static uint32_t             s_start_ms  = 0u;
static uint32_t             s_msg_seq   = 0u;
static bool                 s_soft_zone = false;
static bool                 s_inited    = false;

static void Set_Legs(float __rl, float __rr, float __fl, float __fr)
{
    /* 与 stair_motor 方向一致: ID1(+), ID2(-), ID3(+), ID4(-) */
    const float tgt[4] = { +__rl, -__rr, +__fl, -__fr };
    Stair_Motor_Set_Targets(tgt);
}

static void Request_Gripper_Stow(void)
{
    Gantry_Coord_Cmd_t gcmd;
    memset(&gcmd, 0, sizeof(gcmd));
    gcmd.mode     = 1u;
    gcmd.flags    = 0x03u;
    gcmd.z_m      = GANTRY_STAIR_STOW_Z_RAD * GANTRY_Z_M_PER_RAD;
    gcmd.flip_rad = GANTRY_STAIR_STOW_FL_RAD;
    (void)Msg_Publish(MSG_TOPIC_GANTRY_CMD, &gcmd, (uint16_t)sizeof(gcmd));
}

static void Enter_Idle(uint32_t __now_ms)
{
    s_data.State     = (uint8_t)PLAT30_STATE_IDLE;
    s_data.Relay_PA0 = false;
    s_data.Relay_PA2 = false;
    s_t0_ms          = __now_ms;

    Relay_Set(RELAY_OUT_PA0, false);
    Relay_Set(RELAY_OUT_PA2, false);
    Stair_Motor_Set_Pitch_Trim(0.0f);
    Stair_Motor_Set_Trap_Limits(STAIR_TRAP_VMAX_DEFAULT, STAIR_TRAP_AMAX_DEFAULT);
    Stair_Motor_Set_Gain_Mode(2u);
    Stair_Ch1_Set_Mode(STAIR_CH1_PASS);
}

static bool Execute_Action(uint8_t __action, uint32_t __now_ms)
{
    if (__action == (uint8_t)MSG_PLATFORM_30CM_NONE)
    {
        return false;
    }

    if (__action == (uint8_t)MSG_PLATFORM_30CM_STOP)
    {
        s_data.State     = (uint8_t)PLAT30_STATE_STOP;
        s_data.Relay_PA0 = false;
        s_data.Relay_PA2 = false;
        s_t0_ms          = __now_ms;
        Relay_Set(RELAY_OUT_PA0, false);
        Relay_Set(RELAY_OUT_PA2, false);
        Stair_Motor_Set_Pitch_Trim(0.0f);
        Stair_Motor_Hold_All();
        Stair_Motor_Set_Gain_Mode(1u);
        Stair_Ch1_Set_Mode(STAIR_CH1_HOLD);
        s_data.Cmd_Count++;
        return true;
    }

    /* 安全互锁: 爬楼梯或原地抬升占用四腿时拒绝接管 */
    if (Stair_Climb_Is_Active() || Chassis_Lift_Is_Active())
    {
        s_data.Rejected_Count++;
        return false;
    }

    if (__action == (uint8_t)MSG_PLATFORM_30CM_UP)
    {
        Request_Gripper_Stow();
        Stair_Motor_Enable(true);
        Stair_Motor_Set_Pitch_Trim(0.0f);
        Stair_Motor_Set_Trap_Limits(PLAT30_LEG_VMAX, PLAT30_LEG_AMAX);
        Stair_Motor_Set_Gain_Mode(1u);
        Relay_Set(RELAY_OUT_PA0, false);
        Relay_Set(RELAY_OUT_PA2, false);
        Set_Legs(PLAT30_LIFT_RAD, PLAT30_LIFT_RAD, PLAT30_LIFT_RAD, PLAT30_LIFT_RAD);
        Stair_Ch1_Set_Mode(STAIR_CH1_HOLD);

        s_data.State     = (uint8_t)PLAT30_STATE_UP_U1;
        s_data.Relay_PA0 = false;
        s_data.Relay_PA2 = false;
        s_soft_zone      = false;
        s_t0_ms          = __now_ms;
        s_start_ms       = __now_ms;
        s_data.Cmd_Count++;
        return true;
    }

    if (__action == (uint8_t)MSG_PLATFORM_30CM_DOWN)
    {
        Request_Gripper_Stow();
        Stair_Motor_Enable(true);
        Stair_Motor_Set_Pitch_Trim(0.0f);
        Stair_Motor_Set_Trap_Limits(PLAT30_LEG_VMAX, PLAT30_LEG_AMAX);
        Stair_Motor_Set_Gain_Mode(1u);
        Relay_Set(RELAY_OUT_PA0, false);    /* D1 550ms 弹出 PA0 搭在 L2 托车头防摔 */
        Relay_Set(RELAY_OUT_PA2, false);
        Set_Legs(0.0f, 0.0f, 0.0f, 0.0f);
        Stair_Ch1_Set_Auto_Speed(PLAT30_DN_VX_REV);
        Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);

        s_data.State     = (uint8_t)PLAT30_STATE_DN_D1;
        s_data.Relay_PA0 = false;
        s_data.Relay_PA2 = false;
        s_soft_zone      = false;
        s_t0_ms          = __now_ms;
        s_start_ms       = __now_ms;
        s_data.Cmd_Count++;
        return true;
    }

    return false;
}

extern "C" void Platform_30cm_Init(void)
{
    memset(&s_data, 0, sizeof(s_data));
    s_data.State = (uint8_t)PLAT30_STATE_IDLE;
    s_t0_ms      = (uint32_t)Timestamp_Get_Ms();
    s_start_ms   = s_t0_ms;
    s_msg_seq    = Msg_Get_Seq(MSG_TOPIC_PLATFORM_30CM);
    g_platform_30cm_lab.ack_seq = g_platform_30cm_lab.seq;
    s_inited     = true;
}

extern "C" bool Platform_30cm_Up(void)
{
    Msg_Platform_30cm_Cmd_t cmd = { (uint8_t)MSG_PLATFORM_30CM_UP, { 0u, 0u, 0u } };
    return Msg_Publish(MSG_TOPIC_PLATFORM_30CM, &cmd, (uint16_t)sizeof(cmd));
}

extern "C" bool Platform_30cm_Down(void)
{
    Msg_Platform_30cm_Cmd_t cmd = { (uint8_t)MSG_PLATFORM_30CM_DOWN, { 0u, 0u, 0u } };
    return Msg_Publish(MSG_TOPIC_PLATFORM_30CM, &cmd, (uint16_t)sizeof(cmd));
}

extern "C" void Platform_30cm_Stop(void)
{
    Msg_Platform_30cm_Cmd_t cmd = { (uint8_t)MSG_PLATFORM_30CM_STOP, { 0u, 0u, 0u } };
    (void)Msg_Publish(MSG_TOPIC_PLATFORM_30CM, &cmd, (uint16_t)sizeof(cmd));
}

extern "C" bool Platform_30cm_Is_Active(void)
{
    return (s_data.State != (uint8_t)PLAT30_STATE_IDLE);
}

extern "C" const Platform_30cm_Data_t *Platform_30cm_Get(void)
{
    return &s_data;
}

extern "C" void Platform_30cm_Task(void)
{
    if (!s_inited)
    {
        return;
    }

    const uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();

    /* ① 订阅 msg_center 独立上/下高台话题 */
    if (Msg_Is_New(MSG_TOPIC_PLATFORM_30CM, s_msg_seq))
    {
        Msg_Platform_30cm_Cmd_t cmd;
        if (Msg_Latest(MSG_TOPIC_PLATFORM_30CM, &cmd, (uint16_t)sizeof(cmd), &s_msg_seq))
        {
            (void)Execute_Action(cmd.action, now_ms);
        }
    }

    /* ② 处理 SWD 在线单测槽 */
    const uint32_t lab_seq = g_platform_30cm_lab.seq;
    if (lab_seq != g_platform_30cm_lab.ack_seq)
    {
        (void)Execute_Action((uint8_t)g_platform_30cm_lab.action, now_ms);
        g_platform_30cm_lab.ack_seq = lab_seq;
    }

    if (s_data.State == (uint8_t)PLAT30_STATE_IDLE)
    {
        return;
    }

    const uint32_t          el   = (uint32_t)(now_ms - s_t0_ms);
    const Stair_Leg_Data_t *legs = Stair_Motor_Get();
    const float rl_max = fmaxf(fabsf(legs[0].Pos), fabsf(legs[1].Pos));
    const float fl_min = fminf(fabsf(legs[2].Pos), fabsf(legs[3].Pos));
    const float rl_min = fminf(fabsf(legs[0].Pos), fabsf(legs[1].Pos));
    const float all_max = fmaxf(rl_max, fmaxf(fabsf(legs[2].Pos), fabsf(legs[3].Pos)));

    s_data.State_Ms = el;
    s_data.Total_Ms = (uint32_t)(now_ms - s_start_ms);

    switch ((Enum_Platform_30cm_State)s_data.State)
    {
    /* ==================== 上 30cm 高台 (L1 -> L2) ==================== */
    case PLAT30_STATE_UP_U1:
    {
        /* 末端柔着陆: 距目标最后 0.75 rad (≈3.4cm) 切入缓冲限速, 消除顶起到位抖动 */
        const float avg_rad = 0.25f * (fabsf(legs[0].Pos) + fabsf(legs[1].Pos) +
                                       fabsf(legs[2].Pos) + fabsf(legs[3].Pos));
        if (!s_soft_zone && (fabsf(PLAT30_LIFT_RAD - avg_rad) <= PLAT30_SOFT_ZONE_RAD))
        {
            s_soft_zone = true;
            Stair_Motor_Set_Trap_Limits(PLAT30_SOFT_VMAX, PLAT30_SOFT_AMAX);
        }
        if (!s_data.Relay_PA0 && (el >= PLAT30_UP_PA0_DELAY_MS))
        {
            s_data.Relay_PA0 = true;
            Relay_Set(RELAY_OUT_PA0, true);
        }
        if (el >= (PLAT30_UP_U1_MS - 100u))
        {
            Stair_Ch1_Set_Auto_Speed(PLAT30_UP_VX_ADV);
            Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);
        }
        if (el >= PLAT30_UP_U1_MS)
        {
            /* 进 U2: 恢复主段限速, PA0 压在 L2 托车头, 收前腿 FL/FR 上高台 */
            s_soft_zone = false;
            Stair_Motor_Set_Trap_Limits(PLAT30_LEG_VMAX, PLAT30_LEG_AMAX);
            Set_Legs(PLAT30_LIFT_RAD, PLAT30_LIFT_RAD, 0.0f, 0.0f);
            Stair_Ch1_Set_Auto_Speed(PLAT30_UP_VX_ADV);
            Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);
            s_data.State = (uint8_t)PLAT30_STATE_UP_U2;
            s_t0_ms      = now_ms;
        }
        break;
    }

    case PLAT30_STATE_UP_U2:
        if (el >= PLAT30_UP_U2_MS)
        {
            /* 进 U3: 前轮与重心已过沿 -> 收 PA0 防拖曳, 前腿微撑 0.30rad, 收后腿 RL/RR 上高台 */
            s_data.Relay_PA0 = false;
            Relay_Set(RELAY_OUT_PA0, false);
            Set_Legs(0.0f, 0.0f, PLAT30_UP_U3_FL_CLR_RAD, PLAT30_UP_U3_FL_CLR_RAD);
            Stair_Ch1_Set_Auto_Speed(PLAT30_UP_VX_U3_FAST);
            s_data.State = (uint8_t)PLAT30_STATE_UP_U3;
            s_t0_ms      = now_ms;
        }
        break;

    case PLAT30_STATE_UP_U3:
        if (el >= PLAT30_UP_U3_MS)
        {
            /* 进 U4: 四轮全在 L2 上, 四腿归 0 稳停 */
            Set_Legs(0.0f, 0.0f, 0.0f, 0.0f);
            Stair_Ch1_Set_Auto_Speed(PLAT30_UP_VX_U4);
            s_data.State = (uint8_t)PLAT30_STATE_UP_U4;
            s_t0_ms      = now_ms;
        }
        break;

    case PLAT30_STATE_UP_U4:
        if (el >= PLAT30_UP_U4_ROLL_MS)
        {
            Enter_Idle(now_ms);
        }
        break;

    /* ==================== 下 30cm 高台 (L2 -> L1, 倒车 + PA0 托头防摔) ==================== */
    case PLAT30_STATE_DN_D1:
        /* 后轮离沿后: 弹出 PA0 搭住 L2 托车头 + 伸后腿 RL/RR 踩 L1, 期间停轮防擦墙 */
        if (el >= PLAT30_DN_D1_EXT_MS)
        {
            if (!s_data.Relay_PA0)
            {
                s_data.Relay_PA0 = true;
                Relay_Set(RELAY_OUT_PA0, true);
            }
            Set_Legs(PLAT30_LIFT_RAD, PLAT30_LIFT_RAD, 0.0f, 0.0f);
            if (!s_soft_zone && (fabsf(PLAT30_LIFT_RAD - rl_min) <= PLAT30_SOFT_ZONE_RAD))
            {
                s_soft_zone = true;
                Stair_Motor_Set_Trap_Limits(PLAT30_SOFT_VMAX, PLAT30_SOFT_AMAX);
            }
        }
        if ((el >= PLAT30_DN_D1_BRAKE_MS) && (el < (PLAT30_DN_D1_MS - 150u)))
        {
            Stair_Ch1_Set_Mode(STAIR_CH1_HOLD);
        }
        else
        {
            Stair_Ch1_Set_Auto_Speed(PLAT30_DN_VX_REV);
            Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);
        }
        if (((el >= PLAT30_DN_D1_MS) && (rl_min >= 6.40f)) || (el >= 1900u))
        {
            s_soft_zone = false;
            Stair_Motor_Set_Trap_Limits(PLAT30_LEG_VMAX, PLAT30_LEG_AMAX);
            Stair_Ch1_Set_Auto_Speed(PLAT30_DN_VX_REV);
            Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);
            s_data.State = (uint8_t)PLAT30_STATE_DN_D2;
            s_t0_ms      = now_ms;
        }
        break;

    case PLAT30_STATE_DN_D2:
        /* PA0 压在 L2 上托住车头 -> 前轮离沿后停轮, 从容伸出前腿 FL/FR 至 31.7cm 触地(绝不摔头) */
        if (el < PLAT30_DN_D2_EXT_MS)
        {
            Stair_Ch1_Set_Auto_Speed(PLAT30_DN_VX_REV);
            Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);
        }
        else
        {
            Stair_Ch1_Set_Mode(STAIR_CH1_HOLD);
            Set_Legs(PLAT30_LIFT_RAD, PLAT30_LIFT_RAD, PLAT30_LIFT_RAD, PLAT30_LIFT_RAD);
            if (!s_soft_zone && (fabsf(PLAT30_LIFT_RAD - fl_min) <= PLAT30_SOFT_ZONE_RAD))
            {
                s_soft_zone = true;
                Stair_Motor_Set_Trap_Limits(PLAT30_SOFT_VMAX, PLAT30_SOFT_AMAX);
            }
        }
        if (s_data.Relay_PA0 && (el >= PLAT30_DN_D2_PA0_OFF_MS))
        {
            /* 四轮已全部稳踩 L1 -> 收回 PA0 */
            s_data.Relay_PA0 = false;
            Relay_Set(RELAY_OUT_PA0, false);
        }
        if (((el >= PLAT30_DN_D2_MS) && (fl_min >= 6.40f)) || (el >= 2400u))
        {
            /* 进 D3: 先倒离高台沿 400ms, 再四腿同步柔着陆降回 0 rad */
            s_data.Relay_PA0 = false;
            Relay_Set(RELAY_OUT_PA0, false);
            s_soft_zone = false;
            Stair_Motor_Set_Trap_Limits(PLAT30_LEG_VMAX, PLAT30_LEG_AMAX);
            Stair_Ch1_Set_Auto_Speed(PLAT30_DN_VX_CLEAR);
            Stair_Ch1_Set_Mode(STAIR_CH1_AUTO);
            s_data.State = (uint8_t)PLAT30_STATE_DN_D3;
            s_t0_ms      = now_ms;
        }
        break;

    case PLAT30_STATE_DN_D3:
        if (el >= PLAT30_DN_D3_CLEAR_MS)
        {
            Stair_Ch1_Set_Mode(STAIR_CH1_HOLD);
            Set_Legs(0.0f, 0.0f, 0.0f, 0.0f);
            if (!s_soft_zone && (all_max <= PLAT30_SOFT_ZONE_RAD))
            {
                s_soft_zone = true;
                Stair_Motor_Set_Trap_Limits(PLAT30_SOFT_VMAX, PLAT30_SOFT_AMAX);
            }
        }
        if (((el >= (PLAT30_DN_D3_CLEAR_MS + 500u)) && (all_max <= 0.25f) && Stair_Motor_All_In_Position()) ||
            (el >= PLAT30_DN_D3_TIMEOUT_MS))
        {
            Enter_Idle(now_ms);
        }
        break;

    case PLAT30_STATE_STOP:
    default:
        break;
    }
}

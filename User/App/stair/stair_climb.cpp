//
// stair_climb.cpp — 上楼梯状态机(14 步 + 结束/中止)
//
// 只做"状态 + 输出":绝对目标 / 继电器期望电平 / ch1 接管 / 位置环参数
// 动作全部经前几轮实现的接口下发,不直接碰 HAL / Device。
//
// 说明 / 悬空验证步骤 见同目录 stair_climb.md
//

#include "stair/stair_climb.h"
#include "chassis_lift/chassis_lift.h"
#include "platform_30cm/platform_30cm.h"

#include "stair/stair_motor.h"     /* 绝对目标 / 参数档 / 保持 / 使能 */
#include "relay/relay_task.h"      /* Relay_Apply_Stair_State(按状态号) */
#include "stair/stair_switch.h"    /* 组合事件 + 当前拨杆值 */
#include "stair/stair_ch1.h"       /* ch1 接管 */
#include "msg_center/msg_center.h" /* 进入上楼梯时经 MSG_TOPIC_GANTRY_CMD 通知夹爪自动收起 */
#include "gantry/gantry_task.h"    /* 仅取 Gantry_Coord_Cmd_t 类型与 GANTRY_STAIR_STOW_* 常量 */
#include "bsp_timestamp.h"         /* Timestamp_Get_Ms */

#include <string.h>

/* ============================================================================
 * 一、规格数据表
 * ========================================================================== */

#if STAIR_CLIMB_OPT_V2
/* V2 优化版:每步超时兜底 [ms](紧衔接,不再挂死 2500 ms) */
static const uint16_t s_slot_ms[15] =
{
    0u, 0u,
    STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS,
    STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS,
    STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS, STAIR_OPT_SLOT_MS,
    STAIR_OPT_SLOT_MS
};

/* V2 优化版:每步最小走台时间 [ms](抬升态 0 ms 立即切,前进态匹配台阶深度) */
static const uint16_t s_min_ms[15] =
{
    0u,
    0u,                                                     /* 1: 第一部分等遥控确认 */
    STAIR_OPT_T_FRONT_MS,                                   /* 2: 前腿上第 1 级 */
    0u,                                                     /* 3: 抬升 */
    STAIR_OPT_T_FRONT_MS,                                   /* 4: 前腿上第 2 级 */
    STAIR_OPT_T_REAR_MS,                                    /* 5: 后腿上第 1 级 */
    0u,                                                     /* 6: 抬升 */
    STAIR_OPT_T_FRONT_MS,                                   /* 7: 前腿上第 3 级 */
    STAIR_OPT_T_REAR_MS,                                    /* 8: 后腿上第 2 级 */
    0u,                                                     /* 9: 抬升 */
    (uint16_t)((STAIR_OPT_T_FRONT_MS * 85u) / 100u),        /* 10: 前腿上 L1 平台 */
    (uint16_t)((STAIR_OPT_T_REAR_MS  * 82u) / 100u),        /* 11: 后腿上第 3 级 */
    0u,                                                     /* 12: 最终抬升 */
    220u,                                                   /* 13: 后腿上 L1 平台 */
    180u                                                    /* 14: 四腿同步降落 */
};

/* V2 优化版绝对目标表 [rad](对称 L1/L2,确保跨级不蹭沿) */
static const float s_target[15][4] =
{
    {  0.0f,             0.0f,             0.0f,             0.0f            },  /* 0: 未用 */
    {  STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD, STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD }, /* 1 */
    {  STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD, 0.0f,             0.0f            }, /* 2 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD }, /* 3 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, 0.0f,             0.0f            }, /* 4 */
    {  STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD, 0.0f,             0.0f            }, /* 5 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD }, /* 6 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, 0.0f,             0.0f            }, /* 7 */
    {  STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD, 0.0f,             0.0f            }, /* 8 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD }, /* 9 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, 0.0f,             0.0f            }, /* 10 */
    {  STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD, 0.0f,             0.0f            }, /* 11 */
    {  STAIR_OPT_L2_RAD, -STAIR_OPT_L2_RAD, STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD }, /* 12 */
    {  STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD, STAIR_OPT_L1_RAD, -STAIR_OPT_L1_RAD }, /* 13 */
    {  0.0f,             0.0f,             0.0f,             0.0f            }   /* 14 */
};
#else
/* 原版每步 slot 时长 [ms];下标 = 状态号。状态1 不限时(0 = 无限) */
static const uint16_t s_slot_ms[15] =
{
    0u,      /* 0: 未用 */
    0u,      /* 1: 不限时 */
    2500u,   /* 2 */
    2500u,   /* 3 */
    2500u,   /* 4 */
    2500u,   /* 5 */
    2500u,   /* 6 */
    2500u,   /* 7 */
    2500u,   /* 8 */
    2500u,   /* 9 */
    2500u,   /* 10 */
    2500u,   /* 11 */
    2500u,   /* 12 */
    2500u,   /* 13 */
    2500u    /* 14 */
};

/* 原版绝对目标表 [rad],上电 0 点起算;下标 = 状态号 */
static const float s_target[15][4] =
{
    {  0.0f,       0.0f,       0.0f,       0.0f      },  /* 0: 未用 */
    {  3.541593f, -3.541593f,  3.541593f, -3.541593f },  /* 1 */
    {  3.541593f, -3.541593f,  0.0f,       0.0f      },  /* 2 */
    {  7.083186f, -7.083186f,  3.141593f, -3.541593f },  /* 3 */
    {  7.083186f, -7.083186f,  0.0f,       0.0f      },  /* 4 */
    {  3.541593f, -3.541593f,  0.0f,       0.0f      },  /* 5 */
    {  7.083186f, -7.083186f,  3.141593f, -3.541593f },  /* 6 */
    {  7.083186f, -7.083186f,  0.0f,       0.0f      },  /* 7 */
    {  3.541593f, -3.541593f,  0.0f,       0.0f      },  /* 8 */
    {  7.083186f, -7.083186f,  3.141593f, -3.541593f },  /* 9 */
    {  7.083186f, -7.083186f,  0.0f,       0.0f      },  /* 10 */
    {  3.541593f, -3.541593f,  0.0f,       0.0f      },  /* 11 */
    {  7.083186f, -7.083186f,  3.141593f, -3.541593f },  /* 12 */
    {  3.541593f, -3.541593f,  3.141593f, -3.541593f },  /* 13 */
    {  0.0f,       0.0f,       0.0f,       0.0f      }   /* 14 */
};
#endif

/* ============================================================================
 * 二、内部状态
 * ========================================================================== */

static Stair_Climb_Data_t s_data;
static uint8_t  s_state = STAIR_CLIMB_IDLE;
static uint8_t  s_phase = STAIR_CLIMB_PHASE_RELAY;

static uint32_t s_t0_ms = 0u;           /* 当前 状态/相位 开始时刻 */
static uint32_t s_last_tick_ms = 0u;
static uint32_t s_boot_ms = 0u;         /* 上电时刻(自测用) */
static uint32_t s_part2_start_ms = 0u;
static uint32_t s_offline_ms = 0u;      /* 遥控无效累计(掉线判定) */
static uint32_t s_combo_lost_ms = 0u;   /* 第二部分 (1,1) 丢失累计 */
static bool     s_part2 = false;

static bool     s_inited = false;

/* ============================================================================
 * 三、内部工具
 * ========================================================================== */

static void Climb_Set_Ch1(uint8_t __mode)
{
    Stair_Ch1_Set_Mode((Enum_Stair_Ch1_Mode)__mode);
}

#if STAIR_CLIMB_OPT_V2
/* V2:按状态设置分段底盘速度(全程不断动力防倒滑,抬升态柔和前推) */
static void Climb_Apply_Opt_Speed(uint8_t __state)
{
    if ((__state == 3u) || (__state == 6u) || (__state == 9u) || (__state == 12u))
    {
        Stair_Ch1_Set_Auto_Speed(STAIR_OPT_VX_LIFT_MPS);
    }
    else if (__state == 8u)
    {
        /* S8 起步先用稳速前推, 等后腿抬过第 2 阶高度后再恢复全速, 防后轮撞立面反弹溜坡 */
        Stair_Ch1_Set_Auto_Speed(STAIR_OPT_VX_S8_CLEAR_MPS);
    }
    else if (__state == 13u)
    {
        Stair_Ch1_Set_Auto_Speed(STAIR_OPT_VX_S13_MPS);
    }
    else
    {
        Stair_Ch1_Set_Auto_Speed(STAIR_OPT_VX_ADV_MPS);
    }
}

/* V2:提前 120 ms 预触发下一状态的继电器(抗 +40 ms 实车电磁阀延迟,实现 0 ms 无缝切态) */
static void Climb_Lookahead_Relay(uint8_t __next_state)
{
    const bool nxt_pa0 = ((__next_state >= 1u) && (__next_state <= 6u)) ||
                         ((__next_state >= 8u) && (__next_state <= 13u));
    const bool nxt_pa2 = ((__next_state >= 2u) && (__next_state <= 13u));

    if (__next_state == 7u)
    {
        Relay_Set(RELAY_OUT_PA0, false);    /* S7 需要先收回 PA0 */
    }
    else
    {
        if (nxt_pa0) { Relay_Set(RELAY_OUT_PA0, true); }
        if (nxt_pa2) { Relay_Set(RELAY_OUT_PA2, true); }
    }
}
#endif

/* 进入某个上楼梯状态(1~14) */
static void Climb_Enter_State(uint8_t __state, uint32_t __now)
{
    s_state  = __state;
    s_t0_ms  = __now;

    /* 进入上楼梯状态(S1)时自动通过 msg_center 通知龙门架收起夹爪(Z=18.61cm, Flip=+30.0°), 防撞台阶且保前配重 */
    if (__state == 1u)
    {
        Gantry_Coord_Cmd_t gcmd;
        memset(&gcmd, 0, sizeof(gcmd));
        gcmd.mode     = 1u;                                                /* HOLD */
        gcmd.flags    = 0x03u;                                             /* 仅更新 Z + Flip, 不动底座 X 与夹爪气缸 */
        gcmd.z_m      = GANTRY_STAIR_STOW_Z_RAD * GANTRY_Z_M_PER_RAD;      /* 0.1861 m */
        gcmd.flip_rad = GANTRY_STAIR_STOW_FL_RAD;                          /* +1.0896 rad (+62.43 deg) */
        (void)Msg_Publish(MSG_TOPIC_GANTRY_CMD, &gcmd, (uint16_t)sizeof(gcmd));
    }

#if STAIR_CLIMB_OPT_V2
    /* ① 继电器与相位:
       - S1: 立刻抬腿,先断开 PA0/PA2(等抬过第一级 315 ms 再伸 PA0,防顶立面把车后推);
       - S2: 从第一部分手动进第二部分,先伸 PA2 等 120 ms 锁实再收前腿;
       - S3~S13: 已在上一态提前 120 ms 预触发,直接 0 ms 无缝进入 RUN;
       - S14: 断开两路、同步四腿起点高度,电梯式同步降落。 */
    if (__state == 1u)
    {
        s_phase = STAIR_CLIMB_PHASE_RUN;
        Relay_Apply_Stair_State(0u);
        Stair_Motor_Set_Trap_Limits(STAIR_TRAP_VMAX_DEFAULT, STAIR_TRAP_AMAX_DEFAULT);
        Stair_Motor_Set_Targets(s_target[1]);
    }
    else if (__state == 2u)
    {
        s_phase = STAIR_CLIMB_PHASE_RELAY;
        Relay_Apply_Stair_State(2u);
        Stair_Motor_Set_Trap_Limits(STAIR_TRAP_VMAX_DEFAULT, STAIR_TRAP_AMAX_DEFAULT);
    }
    else if (__state == 14u)
    {
        s_phase = STAIR_CLIMB_PHASE_RUN;
        Relay_Apply_Stair_State(14u);
        Stair_Motor_Sync_Descent_Start();
        Stair_Motor_Set_Trap_Limits(STAIR_TRAP_S14_VMAX, STAIR_TRAP_S14_AMAX);
        Stair_Motor_Set_Targets(s_target[14]);
    }
    else
    {
        s_phase = STAIR_CLIMB_PHASE_RUN;
        Relay_Apply_Stair_State(__state);
        Stair_Motor_Set_Trap_Limits(STAIR_TRAP_VMAX_DEFAULT, STAIR_TRAP_AMAX_DEFAULT);
        Stair_Motor_Set_Targets(s_target[__state]);
    }

    /* ② ch1 分段底盘速度 */
    if (__state == 1u)
    {
        Climb_Set_Ch1((uint8_t)STAIR_CH1_PASS);
    }
    else if (__state <= 13u)
    {
        Climb_Apply_Opt_Speed(__state);
        Climb_Set_Ch1((uint8_t)STAIR_CH1_AUTO);
    }
    else
    {
        Climb_Set_Ch1((uint8_t)STAIR_CH1_HOLD);
    }
#else
    s_phase = STAIR_CLIMB_PHASE_RELAY;

    /* ① 继电器(规格:先切继电器) */
    Relay_Apply_Stair_State(__state);

    /* ② ch1:第一部分不接管;2~13 自动前进;14 中位 */
    if (__state == 1u)
    {
        Climb_Set_Ch1((uint8_t)STAIR_CH1_PASS);
    }
    else if (__state <= 13u)
    {
        Stair_Ch1_Set_Auto_Speed(STAIR_FORWARD_SPEED);
        Climb_Set_Ch1((uint8_t)STAIR_CH1_AUTO);
    }
    else
    {
        Climb_Set_Ch1((uint8_t)STAIR_CH1_HOLD);
    }
#endif

    /* ③ 位置环:上台阶参数 */
    Stair_Motor_Set_Gain_Mode(1u);

    /* ④ 只有状态1 期间允许 (1,1) 确认 */
    Stair_Switch_Set_Part1_Active(__state == 1u);
}

/* 结束:锁状态14 目标 + 两路断开 + ch1 中位 + 回平地参数 */
static void Climb_Enter_End(uint32_t __now)
{
    s_state = STAIR_CLIMB_END;
    s_phase = STAIR_CLIMB_PHASE_RUN;
    s_t0_ms = __now;

    Relay_Apply_Stair_State(0u);            /* 两路断开 */
    Stair_Motor_Set_Pitch_Trim(0.0f);
    Stair_Motor_Set_Trap_Limits(STAIR_TRAP_VMAX_DEFAULT, STAIR_TRAP_AMAX_DEFAULT);
    Stair_Motor_Set_Targets(s_target[14]);  /* 锁状态14 目标 */
    Stair_Motor_Set_Gain_Mode(2u);          /* 平地保持(小力矩架住腿) */
    Climb_Set_Ch1((uint8_t)STAIR_CH1_HOLD); /* ch1=中位,保持接管 */
    Stair_Switch_Set_Part1_Active(false);
    s_part2 = false;
}

/* 中止:锁当前绝对角 + 两路断开 + ch1 中位 + 回平地参数 */
static void Climb_Enter_Abort(uint32_t __now)
{
    s_state = STAIR_CLIMB_ABORT;
    s_phase = STAIR_CLIMB_PHASE_RUN;
    s_t0_ms = __now;

    Relay_Apply_Stair_State(0u);            /* 两路断开 */
    Stair_Motor_Set_Pitch_Trim(0.0f);
    Stair_Motor_Hold_All();                 /* 以当前绝对角为目标持续 PID */
    Stair_Motor_Set_Gain_Mode(2u);          /* 平地保持(小力矩架住腿) */
    Climb_Set_Ch1((uint8_t)STAIR_CH1_HOLD);
    Stair_Switch_Set_Part1_Active(false);
    s_part2 = false;
}

/* 回平地(IDLE):两路断开、ch1 交还遥控、平地参数 */
static void Climb_Enter_Idle(uint32_t __now)
{
    s_state = STAIR_CLIMB_IDLE;
    s_phase = STAIR_CLIMB_PHASE_RUN;
    s_t0_ms = __now;

    Relay_Apply_Stair_State(0u);
    Stair_Motor_Set_Gain_Mode(2u);          /* 平地保持(小力矩架住腿) */
    Climb_Set_Ch1((uint8_t)STAIR_CH1_PASS);
    Stair_Switch_Set_Part1_Active(false);
    s_part2 = false;
}

/* 刷新对外快照 */
static void Climb_Update_Data(uint32_t __now)
{
    uint8_t i;

    s_data.State      = s_state;
    s_data.Phase      = s_phase;
    s_data.State_Ms   = (uint32_t)(__now - s_t0_ms);
    s_data.Part2_Ms   = (s_part2) ? (uint32_t)(__now - s_part2_start_ms) : 0u;
    s_data.Part2_Active = s_part2;
    s_data.Ch1_Mode   = (uint8_t)Stair_Ch1_Get_Mode();
    s_data.Gain_Mode  = Stair_Motor_Get_Gain_Mode();
    s_data.Relay_PA0  = Relay_Get(RELAY_OUT_PA0);
    s_data.Relay_PA2  = Relay_Get(RELAY_OUT_PA2);

    if ((s_state >= 1u) && (s_state <= 14u))
    {
        for (i = 0u; i < 4u; i++)
        {
            s_data.Target[i] = s_target[s_state][i];
        }
    }
    else if (s_state == STAIR_CLIMB_END)
    {
        for (i = 0u; i < 4u; i++)
        {
            s_data.Target[i] = s_target[14][i];
        }
    }
    else
    {
        for (i = 0u; i < 4u; i++)
        {
            s_data.Target[i] = Stair_Motor_Get()[i].Target;
        }
    }
}

/* ============================================================================
 * 四、对外接口
 * ========================================================================== */

void Stair_Climb_Init(void)
{
    memset(&s_data, 0, sizeof(s_data));

    s_state = STAIR_CLIMB_IDLE;
    s_phase = STAIR_CLIMB_PHASE_RUN;
    s_t0_ms = (uint32_t)Timestamp_Get_Ms();
    s_last_tick_ms = s_t0_ms;
    s_boot_ms = s_t0_ms;
    s_part2_start_ms = 0u;
    s_offline_ms = 0u;
    s_combo_lost_ms = 0u;
    s_part2 = false;

    Relay_Apply_Stair_State(0u);
    Stair_Motor_Set_Gain_Mode(2u);          /* 平地保持(上电即架住腿) */
    Climb_Set_Ch1((uint8_t)STAIR_CH1_PASS);
    Stair_Switch_Set_Part1_Active(false);

    s_inited = true;
}

void Stair_Climb_Task(void)
{
    const uint32_t now = (uint32_t)Timestamp_Get_Ms();
    uint32_t       dt_ms;
    uint8_t        l;
    uint8_t        r;
    Enum_Stair_Sw_Event evt;

    if (!s_inited)
    {
        return;
    }

    /* 互锁: 若上位机正在使用底盘独立抬升/降落或上/下 30cm 高台, 爬楼梯在 IDLE 态不抢占四腿电机 */
    if ((s_state == STAIR_CLIMB_IDLE) && (Chassis_Lift_Is_Active() || Platform_30cm_Is_Active()))
    {
        Climb_Update_Data(now);
        return;
    }

    dt_ms = (uint32_t)(now - s_last_tick_ms);
    if (dt_ms > 100u)
    {
        dt_ms = 100u;           /* 卡顿保护:不要把长时间一次算进超时 */
    }
    s_last_tick_ms = now;

    l = Stair_Switch_Left();
    r = Stair_Switch_Right();
    evt = Stair_Switch_Take_Event();

#if STAIR_CLIMB_AUTO_DEMO
    /* 无遥控自测:上电 2 s 自动进状态1;状态1 停 3 s 自动进第二部分(不需要拨杆) */
    if ((s_state == STAIR_CLIMB_IDLE) &&
        ((uint32_t)(now - s_boot_ms) > STAIR_CLIMB_DEMO_START_MS))
    {
        Stair_Motor_Enable(true);
        Climb_Enter_State(1u, now);
    }
    else if ((s_state == 1u) &&
             ((uint32_t)(now - s_t0_ms) > STAIR_CLIMB_DEMO_PART2_MS))
    {
        s_part2 = true;
        s_part2_start_ms = now;
        s_combo_lost_ms = 0u;
        Climb_Enter_State(2u, now);
    }
#endif

    /* ① 遥控有效性与组合保持计时 */
    if ((l == 0u) || (r == 0u))
    {
        s_offline_ms += dt_ms;
    }
    else
    {
        s_offline_ms = 0u;
    }

    if ((l == STAIR_SW_UP) && (r == STAIR_SW_UP))
    {
        s_combo_lost_ms = 0u;
    }
    else if (s_part2)
    {
        s_combo_lost_ms += dt_ms;
    }

    /* ② 状态推进 */
    switch (s_state)
    {
    case STAIR_CLIMB_IDLE:
        if (evt == STAIR_SW_EVT_PART1)
        {
            Stair_Motor_Enable(true);               /* 第一部分:腿开始伸 */
            Climb_Enter_State(1u, now);
        }
        break;

    case 1u:
        /* 第一部分:不限时,只等 (1,1) 确认;只有掉线能中止 */
#if !STAIR_CLIMB_AUTO_DEMO
        if (s_offline_ms > STAIR_CLIMB_OFFLINE_MS)
        {
            Climb_Enter_Abort(now);
            break;
        }
#endif
#if STAIR_CLIMB_OPT_V2
        /* V2:等底盘抬过第一级立面(315 ms)再伸出 PA0,避免顶立面把整车后推 */
        if ((uint32_t)(now - s_t0_ms) >= STAIR_OPT_S1_PA0_DELAY_MS)
        {
            Relay_Set(RELAY_OUT_PA0, true);
        }
        if (evt == STAIR_SW_EVT_PART2)
        {
            s_part2 = true;
            s_part2_start_ms = now;
            s_combo_lost_ms = 0u;
            Climb_Enter_State(2u, now);             /* 状态2 起步同一拍接管 ch1 并伸 PA2 */
        }
#else
        if (s_phase == STAIR_CLIMB_PHASE_RELAY)
        {
            if ((uint32_t)(now - s_t0_ms) >= STAIR_CLIMB_RELAY_LEAD_MS)
            {
                Stair_Motor_Set_Targets(s_target[1]);   /* 120 ms 后起调 */
                s_phase = STAIR_CLIMB_PHASE_RUN;
                s_t0_ms = now;
            }
        }
        else if (evt == STAIR_SW_EVT_PART2)
        {
            s_part2 = true;
            s_part2_start_ms = now;
            s_combo_lost_ms = 0u;
            Climb_Enter_State(2u, now);             /* 状态2 起步同一拍接管 ch1 */
        }
#endif
        break;

    case 2u:
    case 3u:
    case 4u:
    case 5u:
    case 6u:
    case 7u:
    case 8u:
    case 9u:
    case 10u:
    case 11u:
    case 12u:
    case 13u:
    case 14u:
    {
        /* 第二部分通用:中止判定(自测模式忽略,因为没有遥控器) */
#if !STAIR_CLIMB_AUTO_DEMO
        if (s_offline_ms > STAIR_CLIMB_OFFLINE_MS)
        {
            Climb_Enter_Abort(now);
            break;
        }
        if (s_combo_lost_ms > STAIR_CLIMB_COMBO_LOST_MS)
        {
            Climb_Enter_Abort(now);
            break;
        }
        if (s_part2 && ((uint32_t)(now - s_part2_start_ms) > STAIR_CLIMB_TIMEOUT_MS))
        {
            Climb_Enter_Abort(now);
            break;
        }
#endif

        switch (s_phase)
        {
        case STAIR_CLIMB_PHASE_RELAY:
            if ((uint32_t)(now - s_t0_ms) >= STAIR_CLIMB_RELAY_LEAD_MS)
            {
                Stair_Motor_Set_Targets(s_target[s_state]);   /* 120 ms 后起调 */
                s_phase = STAIR_CLIMB_PHASE_RUN;
                s_t0_ms = now;
            }
            break;

        case STAIR_CLIMB_PHASE_RUN:
        {
            const uint16_t slot    = s_slot_ms[s_state];
            const uint32_t elapsed = (uint32_t)(now - s_t0_ms);
#if STAIR_CLIMB_OPT_V2
            const uint16_t min_t   = s_min_ms[s_state];
            const bool     legs_ok = Stair_Motor_All_In_Position() ||
                                     ((elapsed >= 190u) &&
                                      Stair_Motor_All_In_Position_Tol(STAIR_OPT_INPOS_TOL_RAD,
                                                                      STAIR_OPT_INPOS_W_RAD_S));
            const bool     ready   = (elapsed >= (uint32_t)slot) ||
                                     (legs_ok && (elapsed >= (uint32_t)min_t));

            /* S8 分段调速: 后腿(ID1/ID2)抬过第 2 阶安全线后, 切回全速前推 */
            if (s_state == 8u)
            {
                const Stair_Leg_Data_t *legs = Stair_Motor_Get();
                if ((fabsf(legs[0].Pos) <= STAIR_OPT_S8_RL_CLEAR_RAD) &&
                    (fabsf(legs[1].Pos) <= STAIR_OPT_S8_RL_CLEAR_RAD))
                {
                    Stair_Ch1_Set_Auto_Speed(STAIR_OPT_VX_ADV_MPS);
                }
            }

            /* 提前 120 ms 预触发下一状态继电器(抗 +40 ms 实车电磁阀延迟) */
            if ((s_state < 14u) &&
                (elapsed >= ((min_t > STAIR_CLIMB_RELAY_LEAD_MS) ?
                             (uint32_t)(min_t - STAIR_CLIMB_RELAY_LEAD_MS) : 0u)))
            {
                Climb_Lookahead_Relay((uint8_t)(s_state + 1u));
            }

            if (ready)
            {
                if (s_state == 12u)
                {
                    s_phase = STAIR_CLIMB_PHASE_PAUSE;      /* S12 后短停 30 ms */
                    s_t0_ms = now;
                }
                else if (s_state == 13u)
                {
                    /* S13 后保持 PA2 向下支撑伸出继续深滚入 L1, 等四轮完全上平台进 S14 时再收 PA2 */
                    s_phase = STAIR_CLIMB_PHASE_POSTROLL;
                    s_t0_ms = now;
                }
                else if (s_state == 14u)
                {
                    Climb_Enter_End(now);
                }
                else
                {
                    Climb_Enter_State((uint8_t)(s_state + 1u), now);
                }
            }
#else
            if ((elapsed >= (uint32_t)slot) || Stair_Motor_All_In_Position())
            {
                if (s_state == 12u)
                {
                    s_phase = STAIR_CLIMB_PHASE_PAUSE;      /* 状态12 后停 355 ms */
                    s_t0_ms = now;
                }
                else if (s_state == 13u)
                {
                    s_phase = STAIR_CLIMB_PHASE_POSTROLL;   /* 状态13 后底盘再走 445 ms */
                    s_t0_ms = now;
                }
                else if (s_state == 14u)
                {
                    Climb_Enter_End(now);
                }
                else
                {
                    Climb_Enter_State((uint8_t)(s_state + 1u), now);
                }
            }
#endif
            break;
        }

        case STAIR_CLIMB_PHASE_PAUSE:
#if STAIR_CLIMB_OPT_V2
            if ((uint32_t)(now - s_t0_ms) >= STAIR_OPT_PAUSE12_MS)
#else
            if ((uint32_t)(now - s_t0_ms) >= STAIR_CLIMB_PAUSE12_MS)
#endif
            {
                Climb_Enter_State(13u, now);
            }
            break;

        case STAIR_CLIMB_PHASE_POSTROLL:
#if STAIR_CLIMB_OPT_V2
            if ((uint32_t)(now - s_t0_ms) >= STAIR_OPT_POSTROLL_MS)
            {
                s_phase = STAIR_CLIMB_PHASE_SETTLE;         /* 滚入 L1 后先全停稳 160 ms 再降腿 */
                s_t0_ms = now;
                Climb_Set_Ch1((uint8_t)STAIR_CH1_HOLD);
            }
#else
            if ((uint32_t)(now - s_t0_ms) >= STAIR_CLIMB_POSTROLL_MS)
            {
                Climb_Enter_State(14u, now);                /* 底盘停的同拍进 14 */
            }
#endif
            break;

        case STAIR_CLIMB_PHASE_SETTLE:
#if STAIR_CLIMB_OPT_V2
            if ((uint32_t)(now - s_t0_ms) >= STAIR_OPT_SETTLE_MS)
            {
                Climb_Enter_State(14u, now);                /* 车速归零停稳后,S14 四腿同步降落 */
            }
#else
            Climb_Enter_State(14u, now);
#endif
            break;

        default:
            s_phase = STAIR_CLIMB_PHASE_RUN;
            s_t0_ms = now;
            break;
        }
        break;
    }

    case STAIR_CLIMB_END:
        /* 结束锁存:拨杆离开 (1,1) 才交还手动 */
#if STAIR_CLIMB_AUTO_DEMO
        /* ★ 台架自测(2026-11-14):
           所有上楼梯动作做完后,先把四台电机**转回测试开始时的角度**(= 上电 0 点),
           等它们都到位(或超时 7 s),再回 IDLE 重新开始下一轮。
           ⚠️ 纯测试代码,正式用遥控时把 STAIR_CLIMB_AUTO_DEMO 改回 0 即整体失效。 */
        {
            static const float s_home[4] = { 0.0f, 0.0f, 0.0f, 0.0f };  /* 上电姿态 = 0 点 */
            const uint32_t te = (uint32_t)(now - s_t0_ms);

            if (te > 1000u)
            {
                Stair_Motor_Set_Targets(s_home);    /* 回初始角度 */

                if ((Stair_Motor_All_In_Position()) || (te > 7000u))
                {
                    Climb_Enter_Idle(now);          /* 回 IDLE,准备下一轮 */
                }
            }
        }
#else
        if (!((l == STAIR_SW_UP) && (r == STAIR_SW_UP)))
        {
            Climb_Enter_Idle(now);
        }
#endif
        break;

    case STAIR_CLIMB_ABORT:
        /* 中止封锁:必须拨回 (2,2) 才恢复(重置长按计时由 stair_switch 负责) */
        if ((l == STAIR_SW_MID) && (r == STAIR_SW_MID))
        {
            Climb_Enter_Idle(now);
        }
        break;

    default:
        Climb_Enter_Idle(now);
        break;
    }

    /* ③ 刷新对外快照 */
    Climb_Update_Data(now);
}

const Stair_Climb_Data_t *Stair_Climb_Get(void)
{
    return &s_data;
}

bool Stair_Climb_Is_Active(void)
{
    return (s_state >= 1u) && (s_state <= 14u);
}

uint8_t Stair_Climb_State(void)
{
    return s_state;
}

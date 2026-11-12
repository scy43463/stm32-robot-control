//
// cmd_task.cpp — 指令任务:遥控器/键鼠 + 裁判系统 + 上位机 → 统一控制指令
// 说明 / 用法 / 坑 见同目录 cmd_task.md
//

#include "cmd_task.h"

#include "dev_remote.h"             /* 遥控器:杆量/拨杆/键鼠 */
#include "dev_minipc.h"          /* miniPC(USB CDC):上位机/视觉经它转发 */
#include "dev_referee.h"        /* 裁判系统:比赛状态/功率上限 */
#include "msg_center.h"         /* 环形数组:收 RC/REFEREE/HOST,发 CMD */
#include "stair/stair_ch1.h"    /* 上楼梯 ch1 接管(第二部分自动前进) */

#include <string.h>

static_assert(sizeof(Cmd_Data_t) <= MSG_SLOT_SIZE, "Cmd_Data_t 超过 MSG_SLOT_SIZE,会被环形数组静默拒收");

/* ============================================================================
 * 可调参数
 * ========================================================================== */

#define CMD_MAX_VX          1.0f        /* 底盘前后最大速度(m/s) */
#define CMD_MAX_VY          1.0f        /* 底盘左右最大速度(m/s) */
#define CMD_MAX_W           2.0f        /* 底盘最大旋转角速度(rad/s) */
#define CMD_DEAD_ZONE       0.05f       /* 摇杆死区(归一化) */

/* ★ 横移方向:-1 = 把 "右杆左右" 的符号反过来(实测往左打杆车往右走)。
   只修正横移(Vy);前后(Vx)和自转(W)不受影响。 */
#define CMD_SIGN_VY         (-1.0f)

/* ★ 摇杆通道映射(实测:标准 DBUS 顺序)
     ch0 = 右杆左右 → Vy      ch1 = 右杆上下 → Vx
     ch2 = 左杆左右 → W       ch3 = 左杆上下(未用)
   ⚠️ 不要再把 Vx/Vy 互换:互换是**镜像**(翻手性),会把自转弄坏。
      车头相对算法 x 轴差 90° 的问题,在 chassis_task.cpp 里用**旋转**
      (CHASSIS_FRAME_ROT_SIGN)解决,与通道无关。 */
#define CMD_CH_VX           1u          /* 前后:右杆上下(ch1) */
#define CMD_CH_VY           0u          /* 横移:右杆左右(ch0) */
#define CMD_CH_W            2u          /* 自转:左杆左右(ch2) */

#define CMD_GIMBAL_SENS     0.0016f     /* 鼠标灵敏度:rad / 每个鼠标计数 */
#define CMD_PITCH_MIN       (-0.60f)    /* 云台 pitch 下限(rad) */
#define CMD_PITCH_MAX       (0.50f)     /* 云台 pitch 上限(rad) */

/* ★ 小陀螺总开关:0 = **停用**(S2 打到上、键 R 都不再置 Chassis_Spin)。
   停用后底盘永远走 count_run1(普通麦轮),云台的小陀螺前馈也自动失效(它看 chas.Spin)。
   要恢复:改成 1 即可,chassis / gimbal 两侧的代码原样保留、不用动。 */
#define CMD_SPIN_ENABLE     0

/* ★ 云台总开关:0 = **停用**(本车不装云台)。
   停用后:不再产生云台指令,Gimbal_Enable 恒为 false(云台任务锁住当前角);
   左拨杆 S2 的"云台使能/不使能"语义随之消失 ⇒ S2 三个档位全部空闲。
   要恢复:改成 1 即可。 */
#define CMD_GIMBAL_ENABLE   0

/* ============================================================================
 * 内部状态
 * ========================================================================== */

static Cmd_Data_t s_cmd;
static uint32_t s_minipc_seq = 0u;     /* 上位机指令序号(判断有没有新指令) */

/* ============================================================================
 * 小工具
 * ========================================================================== */

static float Apply_Dead_Zone(float __value, float __dead_zone)
{
    if ((__value < __dead_zone) && (__value > -__dead_zone))
    {
        return 0.0f;
    }
    return __value;
}

static float Clamp_Float(float __value, float __min, float __max)
{
    if (__value > __max)
    {
        return __max;
    }
    if (__value < __min)
    {
        return __min;
    }
    return __value;
}

/* ============================================================================
 * 上电清零(安全态)
 * ========================================================================== */

static void Cmd_Set_Idle(void)
{
    uint32_t seq = s_cmd.Seq;

    memset(&s_cmd, 0, sizeof(s_cmd));
    s_cmd.Seq = seq;
    s_cmd.Mode = CMD_MODE_IDLE;
}

/* ============================================================================
 * 对外接口
 * ========================================================================== */

void Cmd_Init(void)
{
    memset(&s_cmd, 0, sizeof(s_cmd));
    s_cmd.Mode = CMD_MODE_IDLE;
}

void Cmd_Task(void)
{
    Remote_Data_t rc;
    Referee_Data_t ref;
    uint32_t seq;
    MiniPC_Data_t host;           /* 上位机指令(USB CDC) */
    bool rc_ok;
    bool ref_ok;

    /* ① 推进两个输入设备(掉线检测 + 有新帧就发布到各自话题) */
    Remote_Task();
    Referee_Task();
    MiniPC_Task();    /* miniPC:组帧/校验/掉线检测 + 有新帧就发布到 MSG_TOPIC_MINIPC */

    /* ② 从环形数组取最新数据(广播型:取最新,不弹出) */
    rc_ok = Msg_Latest(MSG_TOPIC_RC, &rc, (uint16_t)sizeof(rc), &seq);
    if (!rc_ok)
    {
        rc = *Remote_Get();         /* 还没发布过(刚上电):直接用当前值 */
    }

    ref_ok = Msg_Latest(MSG_TOPIC_REFEREE, &ref, (uint16_t)sizeof(ref), &seq);
    if (!ref_ok)
    {
        ref = *Referee_Get();
    }

    s_cmd.Seq++;
    s_cmd.Src = 0u;
    s_cmd.Referee_Online = ref.Online;
    s_cmd.Chassis_Power_Limit = ref.Chassis_Power_Limit;
    s_cmd.Referee_Heat = ref.Heat;
    s_cmd.Referee_Heat_Limit = ref.Heat_Limit;

    /* ③ 非比赛禁发弹:裁判系统在线时,只有比赛进行中(Game_Progress == 4)才允许 */
    s_cmd.Referee_Shoot_Allowed = (ref.Online) ? Referee_Is_In_Match() : true;

    /* ④ 模式:遥控器掉线 ⇒ IDLE(安全第一) */
    if ((!rc_ok) || (rc.Lost))
    {
        Cmd_Set_Idle();
        (void)Msg_Publish(MSG_TOPIC_CMD, &s_cmd, (uint16_t)sizeof(s_cmd));
        return;
    }

    s_cmd.Src |= CMD_SRC_RC;

    /* ========================================================================
     * ★ 操作速查（给上机的人看）—— 拨杆都是"上=1 / 中=2 / 下=3"
     *
     *  【怎么开车】右拨杆打到【上】(1) = REMOTE，然后用摇杆：
     *      右摇杆上下 = 前进/后退   右摇杆左右 = 横移   左摇杆左右 = 自转
     *      左拨杆此时随便放（云台/小陀螺已停用，左拨杆没有功能）
     *
     *  【怎么上楼梯】两个组合，都是**按住 1 秒**才生效：
     *      ① 第一部分启动：左下(2) + 右下(2)  =(2,2) 按住 1 s
     *         → 腿伸到状态1；底盘**仍可手动**（摇杆能前后）；不限时
     *      ② 第二部分确认：左上(1) + 右上(1)  =(1,1) 按住 1 s
     *         → 只能在①进行中按；按下的同一拍底盘开始**自动前进**，摇杆失效
     *      过渡组合 (1,2)、(2,1) 直接忽略，不会触发任何东西。
     *
     *  【怎么停车】右拨杆打到【下】(3) = IDLE：底盘全零，不动。
     *
     *  ⚠️ 注意：(2,2) 的右拨杆是"中"，而右拨杆中档 = AUTO 模式（上位机自动）。
     *     目前 AUTO 保留 ⇒ 上位机在线时可能抢底盘；此冲突待解决（抢占或换组合）。
     * ====================================================================== */

    switch (rc.Switch[0])       /* 右拨杆 S1:1 上 = 遥控, 2 中 = 自动, 3 下 = 空闲 */
    {
    case 1u:
        s_cmd.Mode = CMD_MODE_REMOTE;
        break;
    case 2u:
        s_cmd.Mode = CMD_MODE_AUTO;
        break;
    default:
        Cmd_Set_Idle();
        (void)Msg_Publish(MSG_TOPIC_CMD, &s_cmd, (uint16_t)sizeof(s_cmd));
        return;
    }

    /* ⑤ 底盘:右杆前后 → vx,右杆左右 → vy,左杆左右 → w(通道号见顶部 CMD_CH_xxx) */
    s_cmd.Chassis_Vx = Apply_Dead_Zone(Remote_Get_Ch_Norm(CMD_CH_VX), CMD_DEAD_ZONE) * CMD_MAX_VX;
    /* ★ 横移方向修正(2026-11-08 实测):往左打杆车往右走 ⇒ Vy 取负。
       只影响横移,不碰前后/自转;换车或改装向时先核对这里。 */
    s_cmd.Chassis_Vy = Apply_Dead_Zone(Remote_Get_Ch_Norm(CMD_CH_VY), CMD_DEAD_ZONE) * CMD_MAX_VY * CMD_SIGN_VY;
    s_cmd.Chassis_W = Apply_Dead_Zone(Remote_Get_Ch_Norm(CMD_CH_W), CMD_DEAD_ZONE) * CMD_MAX_W;

#if CMD_SPIN_ENABLE
    /* 小陀螺:左拨杆 S2 上;或键盘 R 切一下(遥控器上更顺手) */
    s_cmd.Chassis_Spin = (rc.Switch[1] == 1u) || Remote_Key_Pressed(RC_KEY_R);
#else
    /* ★ 小陀螺停用(CMD_SPIN_ENABLE = 0):永远给普通麦轮,不记 top_yaw、不旋转指令 */
    s_cmd.Chassis_Spin = false;
#endif

    /* ⑥ 云台:鼠标增量式(相对角累加),键盘 F 归中
       ★ 本车不用云台(CMD_GIMBAL_ENABLE = 0):整段注释掉 ⇒ 左拨杆 S2 不再有"云台使能"语义,
         云台任务收到 Enable=false 只锁住当前角,不会动。 */
#if CMD_GIMBAL_ENABLE
    if (Remote_Key_Pressed(RC_KEY_F))
    {
        s_cmd.Gimbal_Yaw = 0.0f;
        s_cmd.Gimbal_Pitch = 0.0f;
    }
    else
    {
        s_cmd.Gimbal_Yaw += (float)rc.Mouse_X * CMD_GIMBAL_SENS;
        s_cmd.Gimbal_Pitch += (float)rc.Mouse_Y * CMD_GIMBAL_SENS;
    }
    s_cmd.Gimbal_Pitch = Clamp_Float(s_cmd.Gimbal_Pitch, CMD_PITCH_MIN, CMD_PITCH_MAX);
    s_cmd.Gimbal_Enable = (rc.Switch[1] != 3u);     /* S2 打到最下 = 云台不使能(调试/搬运) */
#else
    s_cmd.Gimbal_Yaw    = 0.0f;
    s_cmd.Gimbal_Pitch  = 0.0f;
    s_cmd.Gimbal_Enable = false;                    /* 不用云台:永远不使能(锁当前角) */
#endif

    /* ⑦ 发射:Shift = 摩擦轮,Q = 单发,E = 连发;非比赛期禁止 */
    if (Remote_Key_Pressed(RC_KEY_SHIFT) || Remote_Key_Pressed(RC_KEY_Q) || Remote_Key_Pressed(RC_KEY_E))
    {
        s_cmd.Src |= CMD_SRC_KEYBOARD;
    }
    s_cmd.Shoot_Enable = Remote_Key_Pressed(RC_KEY_SHIFT) && s_cmd.Referee_Shoot_Allowed;
    if (Remote_Key_Pressed(RC_KEY_Q))
    {
        s_cmd.Shoot_Rate = 1u;
    }
    else if (Remote_Key_Pressed(RC_KEY_E))
    {
        s_cmd.Shoot_Rate = 2u;
    }
    else
    {
        s_cmd.Shoot_Rate = 0u;
    }
    if (!s_cmd.Referee_Shoot_Allowed)
    {
        s_cmd.Shoot_Rate = 0u;
    }

    /* ⑧ 上位机(USB CDC):自动模式下,它的指令覆盖底盘/云台/发射目标 */
    if (Msg_Is_New(MSG_TOPIC_MINIPC, s_minipc_seq) &&
        Msg_Latest(MSG_TOPIC_MINIPC, &host, (uint16_t)sizeof(host), &s_minipc_seq))
    {
        s_cmd.Src |= CMD_SRC_HOST;
        if ((s_cmd.Mode == CMD_MODE_AUTO) && host.Online)
        {
            s_cmd.Chassis_Vx = host.Cmd.Chassis_Vx;
            s_cmd.Chassis_Vy = host.Cmd.Chassis_Vy;
            s_cmd.Chassis_W = host.Cmd.Chassis_W;
            s_cmd.Gimbal_Yaw = host.Cmd.Gimbal_Yaw;
            s_cmd.Gimbal_Pitch = host.Cmd.Gimbal_Pitch;
            s_cmd.Shoot_Enable = (host.Cmd.Shoot_Enable != 0u) && s_cmd.Referee_Shoot_Allowed;
            s_cmd.Shoot_Rate = s_cmd.Referee_Shoot_Allowed ? host.Cmd.Shoot_Rate : 0u;
        }
    }
    if (ref.Online)
    {
        s_cmd.Src |= CMD_SRC_REFEREE;
    }

    /* ⑧.5 上楼梯 ch1 接管(规格):
       第一部分 PASS(真实遥控) / 第二部分 AUTO(自动前进 0.6 m/s,其它轴 0)
       / 状态14·结束·中止后 HOLD(中位,保持接管)
       ★ 放在上位机覆盖之后 ⇒ 上楼梯时楼梯优先;PASS 模式下这里什么都不改 */
    Stair_Ch1_Apply(&s_cmd.Chassis_Vx, &s_cmd.Chassis_Vy, &s_cmd.Chassis_W);

    /* ⑨ 发出去(广播型:谁要用谁 Msg_Latest) */
    (void)Msg_Publish(MSG_TOPIC_CMD, &s_cmd, (uint16_t)sizeof(s_cmd));
}

const Cmd_Data_t *Cmd_Get(void)
{
    return &s_cmd;
}

Enum_Cmd_Mode Cmd_Get_Mode(void)
{
    return (Enum_Cmd_Mode)s_cmd.Mode;
}

uint32_t Cmd_Get_Seq(void)
{
    return s_cmd.Seq;
}

const char *Cmd_Get_Mode_Name(Enum_Cmd_Mode __mode)
{
    switch (__mode)
    {
    case CMD_MODE_REMOTE:   return "REMOTE";
    case CMD_MODE_AUTO:     return "AUTO";
    case CMD_MODE_TEST:     return "TEST";
    default:                return "IDLE";
    }
}

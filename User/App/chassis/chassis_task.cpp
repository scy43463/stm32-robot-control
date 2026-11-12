//
// chassis_task.cpp — 底盘任务(麦轮 Class_chassis_M4:指令 + IMU → 四轮目标 + 里程计)
// 说明 / 用法 / 坑 见同目录 chassis_task.md
//

#include "chassis_task.h"
#include "dev_electric.h"

#include "cmd_task.h"            /* Cmd_Data_t:控制指令 */
#include "alg_chassis_control.h"    /* Class_chassis_M4 */
#include "imu_task.h"               /* 连续 yaw(小陀螺零位对齐用) */
#include "robot_def.h"          /* CHASSIS_MOTOR_x:电机分配集中在这里 */
#include "robot.h"              /* 决策层门控(流程图:robot → chassis) */
#include "motor_task.h"         /* 电机目标写入(内部做 rpm ↔ rad/s 换算) */
#include "msg_center.h"             /* 收 CMD/IMU,发 CHASSIS */
#include "error_task.h"             /* 写关键数据快照 */
#include "math_support.h"           /* MATH_RPM_TO_RADPS */
#include "bsp_timestamp.h"          /* Timestamp_Get_Ms():斜坡按真实 dt 计算 */

#include <string.h>

static_assert(sizeof(Chassis_Data_t) <= MSG_SLOT_SIZE, "Chassis_Data_t 超过 MSG_SLOT_SIZE");

/* ============================================================================
 * 参数(★ 按实车改)
 * ========================================================================== */

/* ★★ 几何参数:必须按实车量(现在是对角 600×600 mm + 轮半径 60 mm 的**占位值**)★★
   HALF_A = 前后轮中心距的一半;HALF_B = 左右轮中心距的一半;WHEEL_R = 轮子半径
   (麦轮 4 寸轮直径 101.6 mm ⇒ R ≈ 0.0508;量你自己的轮子填) */
#define CHASSIS_HALF_A      0.30f       /* 半轴距 a/2 [m] */
#define CHASSIS_HALF_B      0.30f       /* 半轮距 b/2 [m] */
#define CHASSIS_WHEEL_R     0.06f       /* 轮半径 [m] */
#define CHASSIS_WHEEL_KD    1.0f        /* MIT 速度控制的阻尼 kd(轮子用 kp=0 + kd;大疆这条路径不用) */
#define CHASSIS_POWER_KP    0.5f        /* 限功率回退速度(0~1,越大回退越快) */

/* ★★ 车体坐标系相对算法坐标系的旋转档位(按 90° 整数倍):
       0 = 0°   1 = +90°   2 = 180°   3 = -90°(=270°)
   只旋转平移(vx,vy),**不改变自转 ω** ⇒ 用它单独修"整体转了几度",不会把自转串坏。
   ⚠️ 与 s_motor_dir 分工:
      · 旋钮 A(本宏):整体转 0/90/180/270 ⇒ 修"平移方向";
      · 旋钮 B(s_motor_dir):某些轮子装反     ⇒ 修"自转变前后分组 / 某个轮子反转"。
   一次只动一个,别两边一起凑。 */
#define CHASSIS_FRAME_QUARTER_TURNS   2

/* ★ 台架自检:1 = **忽略遥控指令**,固定给一个自转角速度(架空验证"四轮方向/解算"用)。
   ⚠️ 打开时上电就会一直自转 ⇒ 必须架空,测完立刻改回 0。
   现象对照:
     · 四轮按"左两轮一个方向、右两轮相反"转 ⇒ 算法和电机都正常,问题在遥控通道;
     · 四轮两两抵消/方向不对      ⇒ A/B 或装配;
     · 四个都不转                  ⇒ 电机没写进去(看 Chassis.Unit_Count / 错误码 20+n)。 */
#define CHASSIS_SELFTEST_W_ENABLE   0
#define CHASSIS_SELFTEST_W_RAD_S    1.0f    /* 1 rad/s ⇒ 四轮约 ±67 rpm */

/* 麦轮装配表:4 个轮的辊子方向(A/B)+ 方位(±1)
   ★ 坐标系:x 向前为正、y 向左为正、ω 逆时针为正(算法层约定,不能改)。
   ★ 下标 = 电机注册表下标(motor_task.cpp 的 s_dj_ids = 0x202/0x201/0x204/0x203)
     = 右前 / 左前 / 左后 / 右后 ⇒ 这张表按**真实轮位**填:

        0 右前 A(+x,-y) | 1 左前 B(+x,+y) | 2 左后 A(-x,+y) | 3 右后 B(-x,-y)

   ★★ "车头相对算法 x 轴差 90°" 由上面的 CHASSIS_FRAME_ROT_SIGN **旋转**解决,
      **不要**再靠换通道(镜像)或转这张表(等于换轮子)来凑 —— 那两种都会破坏自转。
   ⚠️ 某个轮子反着转 → 用下面的 s_motor_dir 修,别改接线。 */
static chassis_M_wheel_init s_m4_init[CHASSIS_UNIT_N] = {
    {CHASSIS_A, {+1, -1}},      /* 0 = 右前(注册表 0 = CAN 0x202) */
    {CHASSIS_B, {+1, +1}},      /* 1 = 左前(注册表 1 = CAN 0x201) */
    {CHASSIS_A, {-1, +1}},      /* 2 = 左后(注册表 2 = CAN 0x204) */
    {CHASSIS_B, {-1, -1}},      /* 3 = 右后(注册表 3 = CAN 0x203) */
};

/* 每路电机的**安装方向**:+1 = 给正目标时轮子"往前滚";-1 = 反了。
   ★★ 实测这台车是**左右镜像装法**(左侧两台电机朝外) ⇒ 左前/右后取 -1。
   ★ 这就是"平移看着歪 90°、自转变前后分组"的真正原因;
     改这里之后 **不要**再动通道、也不要再加坐标旋转。
   ★ 判据(架空):平移四轮同向、自转"左列同向/右列反向";方向反了就整组取反。 */
static const float s_motor_dir[CHASSIS_UNIT_N] = {+1.0f, -1.0f, +1.0f, -1.0f};

/* 底盘单元 → 电机注册表下标(在 motor_task 里;按实车接线改) */
static const uint8_t s_motor_index[CHASSIS_UNIT_N] = {CHASSIS_MOTOR_0, CHASSIS_MOTOR_1, CHASSIS_MOTOR_2, CHASSIS_MOTOR_3};

/* ============================================================================
 * ★ 斜坡(加速度)限制
 *
 * 设计取值(用户给定):
 *     轴          每 1 ms 最大变化      等效最大加/减速度
 *     X (前后)    0.001 m/s            1.0 m/s²
 *     Y (左右)    0.001 m/s            1.0 m/s²
 *     W (自旋)    0.001 rad/s          1.0 rad/s²
 *
 * 做法:每个控制周期按**真实 dt(ms)** 算允许增量,把目标值逐周期逼近,
 *       ⇒ 摇杆猛推 / 松手 / 掉线回零 都不会让轮速瞬间跳变。
 * 影响:0 → 1.0 m/s 需要约 1 s;1.0 m/s → 0 也约 1 s。
 * ⚠️ 想要更"跟手"就把三个数调大(例如 0.003 ⇒ 3 m/s²),想更"柔"就调小。
 * ========================================================================== */
#define CHASSIS_RAMP_VX_PER_MS   0.001f   /* m/s   per ms ⇒ 1.0 m/s²   */
#define CHASSIS_RAMP_VY_PER_MS   0.001f   /* m/s   per ms ⇒ 1.0 m/s²   */
#define CHASSIS_RAMP_W_PER_MS    0.001f   /* rad/s per ms ⇒ 1.0 rad/s² */
#define CHASSIS_RAMP_DT_MAX_MS   100u     /* 单次最多按 100ms 补偿(防卡顿后一步跳完) */

static float    s_ramp_vx = 0.0f;         /* 斜坡后的实际下发值 */
static float    s_ramp_vy = 0.0f;
static float    s_ramp_w  = 0.0f;
static uint32_t s_ramp_ms = 0u;           /* 上次更新的时间戳 */

/* 每周期最多走 max_delta,超过就截断(线性斜坡) */
static float Chassis_Slope_Limit(float __now, float __target, float __max_delta)
{
    const float d = __target - __now;

    if (d >  __max_delta) { return __now + __max_delta; }
    if (d < -__max_delta) { return __now - __max_delta; }
    return __target;
}

/* ============================================================================
 * 内部状态
 * ========================================================================== */

static Class_chassis_M4 s_m4;
/* ---- 舵轮(D4)路径:预留,当前**未接入控制回路**(现在是 4 麦轮)----
   3508屁股 1:1 × 外部 1:4 的减速比预设来自 alg_chassis_control.h 的 Enum_Chassis_Steer_Ratio;
   以后改舵轮再按实车填电机下标/方向/零位。 */
static chassis_D_steer_def s_d4_steer[CHASSIS_UNIT_N] = {
    /* 轮号            舵向电机下标    总减速比                        方向   零位 */
    { 0xFFu,           CHASSIS_STEER_RATIO_3508BARE_1TO4, +1.0f, 0.0f },   /* 0 号(麦轮:无舵向) */
    { 0xFFu,           CHASSIS_STEER_RATIO_3508BARE_1TO4, +1.0f, 0.0f },   /* 1 号(未装) */
    { 0xFFu,           CHASSIS_STEER_RATIO_3508BARE_1TO4, +1.0f, 0.0f },   /* 2 号(未装) */
    { 0xFFu,           CHASSIS_STEER_RATIO_3508BARE_1TO4, +1.0f, 0.0f },   /* 3 号(未装) */
};

/* 舵轮实例(切换到 D4 时用):把配置喂给舵轮类 */
static void chassis_d4_steer_load(Class_chassis_D4 &__d4)
{
    for (uint8_t i = 0u; i < CHASSIS_UNIT_N; i++)
    {
        __d4.Set_Steer_Def(i, s_d4_steer[i]);
    }
}

/* ---- 2 舵轮 + 2 全向轮(D Q / Q D)预留配置 ----
   Q 轮在另外两个角,只承重、无动力、无编码器,不参与解算。
   当前 Chassis_Task 仍用 s_m4;启用 D2Q2 时:
     · 用 s_d2q2 替换 s_m4 的 count_run1/forward_count;
     · 给两个 D 轮各配 1 个转向 + 1 个驱动电机(当前 motor_task 只有单台 3508)。 */
static Class_chassis_D2Q2 s_d2q2;
static const chassis_D_wheel_init s_d2q2_init[CHASSIS_D2Q2_UNIT_N] = {
    { +CHASSIS_HALF_A, +CHASSIS_HALF_B, 0.0f },   /* 前左 D */
    { -CHASSIS_HALF_A, -CHASSIS_HALF_B, 0.0f },   /* 后右 D */
};
static Chassis_Data_t s_data;
static Cmd_Data_t s_cmd;
static uint32_t s_cmd_seq = 0u;
static uint32_t s_imu_seq = 0u;
static bool s_last_spin = false;
static Robot_Data_t s_robot;    /* 决策层门控(默认 fail-open) */
static uint32_t s_robot_seq = 0u;
static bool s_inited = false;

/* ============================================================================
 * 对外接口
 * ========================================================================== */

void Chassis_Init(void)
{
    memset(&s_data, 0, sizeof(s_data));
    memset(&s_cmd, 0, sizeof(s_cmd));
    s_cmd_seq = 0u;
    s_imu_seq = 0u;
    s_last_spin = false;

    /* 斜坡状态从 0 开始(上电不会自己动) */
    s_ramp_vx = 0.0f;
    s_ramp_vy = 0.0f;
    s_ramp_w  = 0.0f;
    s_ramp_ms = (uint32_t)Timestamp_Get_Ms();

#if CHASSIS_PHOTO_ENABLE
    /* PE2/PE3 两路光电找零:USART10 已在 main 里跳过初始化 */
    Electric_Input_Init();
#endif

    s_m4.Init(CHASSIS_HALF_A, CHASSIS_HALF_B, CHASSIS_WHEEL_R, s_m4_init);

    /* D2Q2 预留:初始化配置(当前不参与 Chassis_Task 的控制回路) */
    s_d2q2.Init(CHASSIS_HALF_A, CHASSIS_HALF_B, CHASSIS_WHEEL_R, s_d2q2_init);
    s_d2q2.Set_Steer_Def(0u, chassis_D_steer_def{CHASSIS_MOTOR_0,
                                                 CHASSIS_STEER_RATIO_3508BARE_1TO4,
                                                 +1.0f, 0.0f});
    s_d2q2.Set_Steer_Def(1u, chassis_D_steer_def{CHASSIS_MOTOR_2,
                                                 CHASSIS_STEER_RATIO_3508BARE_1TO4,
                                                 +1.0f, 0.0f});

    s_data.Unit_Count = 0u;
    s_inited = true;
    s_robot.Motion_Allowed = true;  /* 没收到决策层数据之前先允许(免得车被锁死) */
}

void Chassis_Task(void)
{
    Cmd_Data_t cmd;
    Imu_Data_t imu;
    Error_Snapshot_t *snap;
    fp32 xyv[3];
    fp32 now_speed[CHASSIS_UNIT_N];
    uint8_t unit_count;
    uint8_t i;
    float scale;

    if (!s_inited)
    {
        return;
    }

    s_data.Seq++;

    /* ① 收控制指令(广播型:取最新,不弹出) */
    /* 决策层门控(robot → chassis) */
    if (Msg_Is_New(MSG_TOPIC_ROBOT, s_robot_seq) &&
        Msg_Latest(MSG_TOPIC_ROBOT, &s_robot, (uint16_t)sizeof(s_robot), &s_robot_seq))
    {
        /* 拿到最新门控 */
    }

    if (Msg_Is_New(MSG_TOPIC_CMD, s_cmd_seq))
    {
        if (Msg_Latest(MSG_TOPIC_CMD, &cmd, (uint16_t)sizeof(cmd), &s_cmd_seq))
        {
            s_cmd = cmd;
        }
    }

    /* ② 收底盘 IMU(连续 yaw 是小陀螺的基准) */
    if (Msg_Is_New(MSG_TOPIC_IMU_CHASSIS, s_imu_seq))
    {
        (void)Msg_Latest(MSG_TOPIC_IMU_CHASSIS, &imu, (uint16_t)sizeof(imu), &s_imu_seq);
    }
    else
    {
        imu = *Imu_Get(IMU_CHANNEL_CHASSIS);
    }

    /* ③ 小陀螺**上升沿** ⇒ 记下此刻 yaw 作 0 位(★ 不是上电 0 位) */
    if (s_cmd.Chassis_Spin && (!s_last_spin))
    {
        s_m4.Set_Top_Yaw(imu.Yaw_Total);
    }
    s_last_spin = s_cmd.Chassis_Spin;

    /* 门控:决策层不许动 ⇒ 指令全零(比赛倒计时期间底盘锁死) */
    if (!s_robot.Motion_Allowed)
    {
        s_cmd.Chassis_Vx = 0.0f;
        s_cmd.Chassis_Vy = 0.0f;
        s_cmd.Chassis_W = 0.0f;
    }

    /* ③.5 斜坡(加速度)限制:目标值 → 逐周期逼近 → 实际下发
           X/Y 每 ms 最多 0.001 m/s、W 每 ms 最多 0.001 rad/s
           (掉线/锁死时目标是 0,这里同样会"按斜坡刹停",不会瞬间断) */
    {
        const uint32_t now_ms = (uint32_t)Timestamp_Get_Ms();
        uint32_t       dt_ms  = (uint32_t)(now_ms - s_ramp_ms);

        if (dt_ms > CHASSIS_RAMP_DT_MAX_MS)
        {
            dt_ms = CHASSIS_RAMP_DT_MAX_MS;     /* 卡顿/断点后不一步跳完 */
        }
        s_ramp_ms = now_ms;

        s_ramp_vx = Chassis_Slope_Limit(s_ramp_vx, s_cmd.Chassis_Vx,
                                        CHASSIS_RAMP_VX_PER_MS * (float)dt_ms);
        s_ramp_vy = Chassis_Slope_Limit(s_ramp_vy, s_cmd.Chassis_Vy,
                                        CHASSIS_RAMP_VY_PER_MS * (float)dt_ms);
        s_ramp_w  = Chassis_Slope_Limit(s_ramp_w,  s_cmd.Chassis_W,
                                        CHASSIS_RAMP_W_PER_MS  * (float)dt_ms);

        s_cmd.Chassis_Vx = s_ramp_vx;
        s_cmd.Chassis_Vy = s_ramp_vy;
        s_cmd.Chassis_W  = s_ramp_w;
    }

    /* ④ 反解:机体系速度(m/s, m/s, rad/s) → 四轮 rpm
          小陀螺模式走 count_run2(内部按 yaw - top_yaw 旋到机体系) */
#if CHASSIS_SELFTEST_W_ENABLE
    /* 台架自检:架空,只给自转,排除遥控器/通道/死区的干扰 */
    xyv[0] = 0.0f;
    xyv[1] = 0.0f;
    xyv[2] = CHASSIS_SELFTEST_W_RAD_S;
#else
    /* ★★ 车体坐标系相对算法坐标系的旋转档位(90° 的整数倍):
         0 = 0°   1 = +90°   2 = 180°   3 = -90°(=270°)
       只旋转平移;ω 原样透传(旋转不改变自转)。
       ⚠️ 这里只修"坐标摆放";某个轮子装反要用 s_motor_dir,两者别混用。 */
    xyv[0] = 0.0f;
    xyv[1] = 0.0f;
#if   CHASSIS_FRAME_QUARTER_TURNS == 0
    xyv[0] =  s_cmd.Chassis_Vx;   xyv[1] =  s_cmd.Chassis_Vy;
#elif CHASSIS_FRAME_QUARTER_TURNS == 1
    xyv[0] = -s_cmd.Chassis_Vy;   xyv[1] =  s_cmd.Chassis_Vx;
#elif CHASSIS_FRAME_QUARTER_TURNS == 2
    xyv[0] = -s_cmd.Chassis_Vx;   xyv[1] = -s_cmd.Chassis_Vy;
#else
    xyv[0] =  s_cmd.Chassis_Vy;   xyv[1] = -s_cmd.Chassis_Vx;
#endif
    xyv[2] = s_cmd.Chassis_W;
#endif
    if (s_cmd.Chassis_Spin)
    {
        s_m4.count_run2(xyv, imu.Yaw_Total);
    }
    else
    {
        s_m4.count_run1(xyv);
    }

    /* ⑤ 有几路电机可用(注册表里 index 有效且初始化成功) */
    unit_count = 0u;
    for (i = 0u; i < CHASSIS_UNIT_N; i++)
    {
        if (s_motor_index[i] < motor_task_get_count())
        {
            if (motor_task_is_init_ok(s_motor_index[i]))
            {
                unit_count++;
            }
        }
    }
    s_data.Unit_Count = unit_count;

    /* ⑥ 实测轮速(rpm,已按安装方向归一)+ 正解里程计 */
    for (i = 0u; i < CHASSIS_UNIT_N; i++)
    {
        now_speed[i] = motor_task_get_wheel_rpm(s_motor_index[i]) * s_motor_dir[i];
        s_data.Wheel_Now_Speed[i] = now_speed[i];
    }
    s_m4.forward_count(now_speed);
    s_data.Vx = s_m4.Get_Vx();
    s_data.Vy = s_m4.Get_Vy();
    s_data.W = s_m4.Get_Vw();

    /* ⑦ 限功率(简化:按"实测力矩×转速"估功率,超了就按比例回退速度指令) */
    s_data.Power_Limit = s_cmd.Chassis_Power_Limit;
    s_data.Power_Est = 0.0f;
    for (i = 0u; i < CHASSIS_UNIT_N; i++)
    {
        float t = motor_task_get_now_torque(s_motor_index[i]);
        float w = now_speed[i] * MATH_RPM_TO_RADPS;        /* rpm → rad/s */
        s_data.Power_Est += (t < 0.0f) ? (-t * ((w < 0.0f) ? -w : w)) : (t * ((w < 0.0f) ? -w : w));
    }
    scale = 1.0f;
    if ((s_data.Power_Limit != 0u) && (s_data.Power_Est > (float)s_data.Power_Limit))
    {
        /* 回退系数:超得越多回退越多,但不低于 0 */
        scale = 1.0f - CHASSIS_POWER_KP * (s_data.Power_Est / (float)s_data.Power_Limit - 1.0f);
        if (scale < 0.0f)
        {
            scale = 0.0f;
        }
    }

    /* ⑧ 写电机目标:算法给 rpm,换算成关节侧 rad/s 由 motor_task 做
           ★ s_motor_dir 只修"装反的电机",正常装法全是 +1 */
    for (i = 0u; i < CHASSIS_UNIT_N; i++)
    {
        float rpm = s_m4.Get_Speed(i) * scale * s_motor_dir[i];
        if ((s_motor_index[i] < motor_task_get_count()) && motor_task_is_init_ok(s_motor_index[i]))
        {
            (void)motor_task_set_wheel_rpm(s_motor_index[i], rpm, CHASSIS_WHEEL_KD);
        }
        s_data.Wheel_Speed[i] = rpm;
        s_data.Wheel_Seat[i] = 0.0f;        /* 麦轮没有舵向 */
    }

    /* ⑨ 发布 + 状态 */
    s_data.Yaw_Total = imu.Yaw_Total;
    s_data.Top_Yaw = s_m4.Get_Top_Yaw();
    s_data.Mode = s_cmd.Mode;
    s_data.Spin = s_cmd.Chassis_Spin;
    s_data.Online = (unit_count > 0u) && imu.Online;
    (void)Msg_Publish(MSG_TOPIC_CHASSIS, &s_data, (uint16_t)sizeof(s_data));

    /* ⑩ 写进 error_task 的关键数据快照(它按 10Hz 落盘) */
    snap = Error_Get_Snapshot();
    snap->Chassis_Cmd[0] = s_cmd.Chassis_Vx;
    snap->Chassis_Cmd[1] = s_cmd.Chassis_Vy;
    snap->Chassis_Cmd[2] = s_cmd.Chassis_W;
    snap->Chassis_Now[0] = s_data.Vx;
    snap->Chassis_Now[1] = s_data.Vy;
    snap->Chassis_Now[2] = s_data.W;
    snap->Mode = s_cmd.Mode;
}

const Chassis_Data_t *Chassis_Get(void)
{
    return &s_data;
}

bool Chassis_Is_Online(void)
{
    return s_data.Online;
}

float Chassis_Get_Wheel_Rpm(uint8_t __unit)
{
    if (__unit >= CHASSIS_UNIT_N)
    {
        return 0.0f;
    }
    return s_data.Wheel_Speed[__unit];
}

void Chassis_Set_Top_Yaw_Now(void)
{
    s_m4.Set_Top_Yaw(Imu_Get_Yaw_Total(IMU_CHANNEL_CHASSIS));
}

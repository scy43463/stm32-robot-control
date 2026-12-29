/* ============================================================================
 * gantry_task.h — 龙门架夹爪任务(FDCAN3: M1=Z轴升降 1:2, M2=夹爪翻转 2:1)
 * 说明 / 用法 / 坑 见同目录 gantry_task.md
 * ========================================================================== */

#ifndef GANTRY_TASK_H
#define GANTRY_TASK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 可配置宏(★ = 按实车标定后固化) ---- */
#define GANTRY_MOTOR_N              3u      /* 0:M1(Z轴,ID1), 1:M2(翻转,ID2), 2:M3(底座X轴,ID3) */
#define GANTRY_MOTOR_ID_BASE        1u      /* 起始 CAN ID:1->M1, 2->M2, 3->M3 */
#define GANTRY_IDX_Z                0u      /* M1 (CAN ID 1) = 夹爪 Z 轴上下升降 */
#define GANTRY_IDX_FLIP             1u      /* M2 (CAN ID 2) = 夹爪翻转 */
#define GANTRY_IDX_X                2u      /* M3 (CAN ID 3) = 机械臂底座 X 轴前后平移 */

#define GANTRY_Z_RATIO              0.5f    /* Z 轴升降同步带减速比 1:2 (电机 1 rad -> 从动轮 2 rad) */
#define GANTRY_FLIP_RATIO           2.0f    /* 夹爪翻转同步带减速比 2:1 (电机 2 rad -> 夹爪 1 rad) */
#define GANTRY_X_RATIO_DEFAULT      1.0f    /* 底座 X 轴传动比(电机侧) */

/* 物理坐标换算(★ 2026-12-04 实测尺量确认, 统一 SI 单位 m / rad):
 *   夹爪 Z 轴: 0.00 ~ 21.00 rad = 0.000 ~ 0.210 m (21 cm -> 0.01000 m/rad)
 *   底座 X 轴: 0.00 ~ 14.80 rad = 0.000 ~ 0.300 m (30 cm -> 0.02027 m/rad) */
#define GANTRY_Z_STROKE_M           0.210f
#define GANTRY_Z_M_PER_RAD          (GANTRY_Z_STROKE_M / 21.00f)
#define GANTRY_X_STROKE_M           0.300f
#define GANTRY_X_M_PER_RAD          (GANTRY_X_STROKE_M / 14.80f)

/* 方向(★ 2026-12-04 实测确认): M1(Z)向上为 +1, M2(Flip)正向为 -1, M3(X)车尾->车头为 -1 */
#define GANTRY_Z_DIR_DEFAULT        1.0f
#define GANTRY_FLIP_DIR_DEFAULT     (-1.0f)
#define GANTRY_X_DIR_DEFAULT        (-1.0f)
#define GANTRY_FLIP_ZERO_FIXED      1u      /* 1=翻转轴用电机硬件零点(0 rad),防上电姿态漂移破坏重力相位 */
#define GANTRY_X_ZERO_FIXED         0u      /* 0=上电自动以当前车尾初始位为 X=0(RS-05 断电丢多圈计数,固定+7.14会导致回退多走 2π 撞车尾) */
#define GANTRY_X_ZERO_OFFSET_RAD    0.00f   /* 仅 GANTRY_X_ZERO_FIXED=1 时使用 */

/* 默认软限位与安全互锁(机构侧 rad, 上电最下方为 0) */
#define GANTRY_Z_MIN_DEFAULT        0.00f   /* 底部机械死点(实测负向 -0.14 rad 顶死) */
#define GANTRY_Z_MAX_DEFAULT        21.60f  /* 实测 M1 至 22.0 rad 全程顺滑,覆盖 21.36 cm 满行程 */
#define GANTRY_Z_FLIP_SAFE_DEFAULT  (-0.50f)/* 2026-12-10:Pick/Carry 工作角在 -53°~-24°,留 -0.50 防 Z=0 噪声误锁翻转 */
#define GANTRY_FLIP_MIN_DEFAULT     (-3.15f)/* 防缠线:翻转软限位锁死 ±180°(严禁转 360°) */
#define GANTRY_FLIP_MAX_DEFAULT     3.15f
#define GANTRY_FLIP_HOME_TOL        0.08f   /* 翻转回正容差 [rad] */
#define GANTRY_FLIP_NEVER_LIMP      1u      /* 1=M2 翻转轴永不泄力(OFF 态保持刚度+重力前馈,防下落卡死) */
#define GANTRY_FLIP_OFF_HOLD_KP     45.0f   /* OFF 待机态 M2 保持刚度(与 HOLD 同刚度,不下沉) */
#define GANTRY_FLIP_OFF_HOLD_KD     2.0f    /* OFF 待机态 M2 保持阻尼 */

/* 2026-12-10/11 实车示教固化的 600g 箱子高速抓取/放下点位 */
#define GANTRY_PICK_Z_RAD           0.5562f   /* 抓取位 Z (0.56 cm) */
#define GANTRY_PICK_FL_RAD          (-0.5155f)/* 抓取位翻转角 (-29.53 deg) */
#define GANTRY_CARRY_Z_RAD          19.0000f  /* 抬升搬运位 Z (19.0 cm, 距顶部机械死点留 ~2 cm 安全余量防顶死) */
#define GANTRY_CARRY_FL_RAD         (-0.4275f)/* 搬运位翻转角 (-24.49 deg,含 +8° 600g 防下垂抬头补偿) */
#define GANTRY_STAIR_STOW_Z_RAD     18.6113f  /* 上楼梯夹爪收起位 Z (18.61 cm, 2026-12-22 实车示教+3D防撞校核) */
#define GANTRY_STAIR_STOW_FL_RAD    0.5236f   /* 上楼梯夹爪收起位翻转角 (+30.00 deg, 仿真核验: 避开台阶且保留前配重, 最大俯仰 7.8°) */
#define GANTRY_DROP_Z_RAD           0.8500f   /* 放回轻放位 Z (0.85 cm) */
#define GANTRY_GRIP_CLOSE_MS        300u      /* 气缸充气夹紧保底时间 [ms](420->300ms 提速且不滑箱) */
#define GANTRY_GRIP_OPEN_MS         260u      /* 气缸张开释放等待时间 [ms](400->260ms) */

/* 遥控器双拨杆组合控制夹爪抓取/放下(与上楼梯(2,2)/(1,1)、开车(2,1)、停车(2/3,3)零冲突)
 *   左拨杆=S2(Switch[1]), 右拨杆=S1(Switch[0]); 上=1, 中=2, 下=3
 *   (3, 1) 左下 + 右上 按住 500 ms => 自动抓取并抬升至搬运位保持
 *   (3, 2) 左下 + 右中 按住 500 ms => 自动原路放回并松开夹爪(保持 HOLD 不泄力) */
#define GANTRY_RC_COMBO_ENABLE      1u
#define GANTRY_RC_HOLD_MS           500u
#define GANTRY_RC_PICK_L            3u        /* 左下 */
#define GANTRY_RC_PICK_R            1u        /* 右上 */
#define GANTRY_RC_PLACE_L           3u        /* 左下 */
#define GANTRY_RC_PLACE_R           2u        /* 右中 */
#define GANTRY_X_MIN_DEFAULT        0.00f   /* 车尾安全零点(m3=+7.80, 距 +8.00 死点留 0.20 rad) */
#define GANTRY_X_MAX_DEFAULT        14.80f  /* 车头无阻力安全限位(m3=-7.00, 距 15.89 硬限位留 1.09 rad) */

/* 默认 MIT 增益(电机侧,温柔防冲击)与斜坡速度(电机侧 rad/s) */
#define GANTRY_Z_KP_DEFAULT         60.0f   /* 50->60: 适配 32 rad/s 高速 Z 轴, 防误触发 M1_FOLLOW */
#define GANTRY_Z_KD_DEFAULT         2.2f
#define GANTRY_FLIP_KP_DEFAULT      45.0f   /* 提高翻转刚度,防抓重箱子时下垂 */
#define GANTRY_FLIP_KD_DEFAULT      2.0f
#define GANTRY_X_KP_DEFAULT         45.0f   /* 极限高速下提高底座刚度,防加减速触发 M3_FOLLOW */
#define GANTRY_X_KD_DEFAULT         1.8f
#define GANTRY_DAMP_Z_KD            0.01f   /* 纯重力补偿浮空模式阻尼(轻盈手感) */
#define GANTRY_DAMP_FLIP_KD         0.02f
#define GANTRY_DAMP_X_KD            0.05f   /* 底座 X 轴水平轻阻尼 */
#define GANTRY_VMAX_DEFAULT         16.0f   /* Flip 电机侧最大角速度 [rad/s] */
#define GANTRY_AMAX_DEFAULT         80.0f   /* Flip 电机侧最大角加速度 [rad/s^2] */
#define GANTRY_Z_VMAX_DEFAULT       13.0f   /* Z 轴实测 24V 物理满速 [rad/s](S04~S06 实测 M1 满速平台=13.0 rad/s, 设高只会拉大 ez_m 误报) */
#define GANTRY_Z_AMAX_DEFAULT       90.0f   /* Z 轴快起加速度 [rad/s^2](满速 19cm ~0.85s, ez_m < 0.1 rad) */
#define GANTRY_X_VMAX_DEFAULT       32.0f   /* 底座 X 轴极限竞速档 [rad/s] (RS-05 24V 上限 33) */
#define GANTRY_X_AMAX_DEFAULT       180.0f  /* 底座 X 轴最大角加速度 [rad/s^2] */
#define GANTRY_X_SMOOTH_N           25u     /* 500 Hz 下 50 ms S 曲线平滑窗口 */
/* ---- ★ 上电自动回零(撞车尾机械限位) ----
   为什么需要: RS-05 断电丢多圈计数, 而它的位置字段量程只有 ±12.57 rad(±2 圈),
   本轴行程 14.8 rad(2.36 圈) 比量程还大 —— 所以"记住圈数"没法覆盖全行程。
   做法: 进 HOLD 后先以低速朝车尾顶, 顶到机械限位(力矩上来且不动)就地置零。 */
#define GANTRY_X_HOME_KP            10.0f   /* 回零专用刚度: 10 x 0.12rad = 1.2 N.m, 顶到限位不会砸 */
#define GANTRY_X_HOME_ENABLE        1u      /* 1 = 进 HOLD 时自动回零 */
#define GANTRY_X_HOME_VMAX          1.5f    /* 回零速度(电机侧 rad/s) */
#define GANTRY_X_HOME_TAU_NM        0.55f   /* 备用判据(位置判据失效时用) */
#define GANTRY_X_HOME_VEL_EPS       0.15f   /* 判"不动"的速度阈值 */
#define GANTRY_X_HOME_HOLD_MS       250u    /* 连续不动这么久 -> 认为顶到限位 */
#define GANTRY_X_HOME_LEAD_MAX     0.12f   /* 目标最多超前当前这么多: kp10 x 0.12 = 1.2 N.m 上限 */
#define GANTRY_X_HOME_GRACE_MS     1000u   /* 回零完成后这段时间不判 X 的跟随/堵转故障 */
#define GANTRY_X_HOME_RELAX_MS     450u    /* 顶到位后松力等回弹稳定, 再置零 */
#define GANTRY_X_HOME_KICK_RAD     0.08f   /* 目标至少超前当前这么多, 保证起步能动(否则会被判成"已到位") */
#define GANTRY_X_HOME_CRAWL_RAD_S  1.5f    /* 回零爬行速度(机构侧 rad/s): 只在轴真的动时才推进目标 */
#define GANTRY_X_HOME_MOVE_EPS     0.0015f /* 一个周期内位置变化小于这个就算"停住了" */
/* ★ 回零必须先真的走过这么多(机构 rad, 0.30 ≈ 6 mm)才允许判"到位"。
   原因: 进 HOLD 那一刻轴本来就是静止的, 第一拍就满足"不动" -> 立刻置零在半路,
   之后所有绝对位置都错, 底座会一直往前冲顶到底。 */
#define GANTRY_X_HOME_MIN_TRAVEL   0.30f
/* ★ 兜底: 回零超过这么久还没走够 MIN_TRAVEL -> 认定"本来就在安全死点",
   直接完成回零(在当前位置置零). 否则"已经在死点"的情况会永远回零不完,
   之后所有绝对位置指令都被忽略 -> 底座"没了". */
#define GANTRY_X_HOME_MAX_MS       3000u
#define GANTRY_X_AUTO_HOME_AT_BOOT 1u       /* 1 = 上电 M3 上线后立即自动回零并停在待命位, 不等到首次抓取 */
#define GANTRY_X_BOOT_PARK_M       0.0080f  /* 上电回零完成后停靠位 [m] (与 ARM_BASE_X_INIT_M 一致) */

/* 动力补偿默认参数(电机侧 SI, 适配 0~600g 抓取):
 *   tau_cmd = tau_g(q, m) + J(m)*a_ref + B*w_ref + Fc*tanh(w_ref/v0) + tau_dob
 *   其中 tau_dob 为有界外力/负载观测器, 0~600g 未知物体无需称重即可自动补平静差 */
#define GANTRY_PAYLOAD_MAX_KG       0.60f   /* 最大支持负载 [kg] (600 g) */
#define GANTRY_Z_J0_DEFAULT         0.025f  /* Z 轴电机侧等效空载惯量 [kg·m^2] */
#define GANTRY_Z_B_DEFAULT          0.040f  /* Z 轴电机侧粘滞阻尼 [N·m·s/rad] */
#define GANTRY_Z_FC_DEFAULT         0.320f  /* Z 轴电机侧库仑摩擦前馈(取实测 0.456 的 70%) [N·m] */
#define GANTRY_Z_KG_LOAD            0.500f  /* Z 轴负载重力增益 [N·m/kg] */
#define GANTRY_Z_KJ_LOAD            0.015f  /* Z 轴负载惯量增益 [kg·m^2/kg] */

#define GANTRY_FLIP_J0_DEFAULT      0.015f  /* 翻转轴电机侧等效空载惯量 [kg·m^2] */
#define GANTRY_FLIP_B_DEFAULT       0.025f  /* 翻转轴电机侧粘滞阻尼 [N·m·s/rad] */
#define GANTRY_FLIP_FC_DEFAULT      0.160f  /* 翻转轴电机侧库仑摩擦前馈(取实测 0.24 的 67%) [N·m] */
#define GANTRY_FLIP_KG_LOAD         0.600f  /* 翻转轴负载重力增益 [N·m/kg] */
#define GANTRY_FLIP_KJ_LOAD         0.012f  /* 翻转轴负载惯量增益 [kg·m^2/kg] */

#define GANTRY_X_J0_DEFAULT         0.020f  /* 底座 X 轴电机侧等效惯量 [kg·m^2] */
#define GANTRY_X_B_DEFAULT          0.030f  /* 底座 X 轴粘滞阻尼 [N·m·s/rad] */
#define GANTRY_X_FC_DEFAULT         0.150f  /* 底座 X 轴库仑摩擦前馈 [N·m] */

#define GANTRY_FRIC_VEPS_RAD_S      0.12f   /* tanh 库仑摩擦平滑过渡速度 [rad/s] */
#define GANTRY_DOB_TAU_S            0.25f   /* 负载扰动观测器一阶时间常数 [s] */
#define GANTRY_DOB_Z_MIN_NM         (-0.35f)
#define GANTRY_DOB_Z_MAX_NM         1.20f   /* Z 轴未知负载观测上限(覆盖 0~600g+) */
#define GANTRY_DOB_FL_LIMIT_NM      1.20f   /* 翻转轴未知负载观测上限(防抓箱子下垂) */

/* 默认重力补偿模型(电机侧 N·m, 2026-12-04 Z=17.5~18 实测自由落体 + 360° 浮空验证固化):
 *   Z 轴(M1, 1:2):   tau_z  = +0.96246 (上行 1.418 / 下行 0.507, 静摩擦 ±0.456)
 *   翻转(M2, 2:1):   tau_fl = -0.38000*cos(theta) + 0.16000*sin(theta)
 *                    (纯重力幅值 0.412 N·m 电机侧 / 0.824 N·m 关节侧, 重心最高点约 67° / 最低点约 247°,
 *                     kp=0, kd=0.01 实测 45°~315° 7 姿态漂移均 <= 0.58°) */
#define GANTRY_Z_FF_DEFAULT         0.96246f
#define GANTRY_FLIP_GC_DEFAULT      (-0.38000f)
#define GANTRY_FLIP_GS_DEFAULT      0.16000f
#define GANTRY_FLIP_G0_DEFAULT      0.00000f

/* 安全保护阈值(高敏感度防暴力堵转) */
#define GANTRY_ONLINE_TIMEOUT_MS    60u    /* 500->60: 电机一停就立刻停发, 否则 200Hz 下 32 帧就能把 TEC 顶到 256 -> bus-off */


#define GANTRY_ERR_LIMIT_RAD        1.20f   /* Z/Flip 电机侧跟随误差保护 [rad] */
#define GANTRY_ERR_HOLD_MS          300u    /* 超误差持续时间 [ms] -> 立刻失能 */
#define GANTRY_STALL_TAU_NM         4.20f   /* Z/Flip 电机侧力矩堵转保护 [N·m](3.80 在高速起抬段误报) */
#define GANTRY_STALL_VEL_RAD_S      0.25f   /* 且转速低于该值判为顶死/堵转 */
#define GANTRY_STALL_HOLD_MS        120u    /* Z/Flip 堵转持续时间 [ms] -> 立刻失能 */
/* 底座 X 轴(M3)高敏防卡死专用阈值: 正常平推仅 0.2~0.6 N·m, 碰死点/阻挡 50 ms 内立刻卸力 */
#define GANTRY_X_ERR_LIMIT_RAD      0.50f   /* 0.80 太松: 顶到死点也不报故障, 一直使劲往前顶 */   /* 0.45rad=9mm 太紧, 正常加速段就会误判堵转 */   /* 约 0.9 cm 跟随误差即判定卡阻 */
#define GANTRY_X_STALL_TAU_NM       1.80f   /* 电机侧堵转力矩阈值 [N·m] */
#define GANTRY_X_STALL_VEL_RAD_S    0.40f   /* 速度低于此值且超力矩即判顶死 */
#define GANTRY_X_STALL_HOLD_MS      50u     /* 50 ms 极速卸力保护 */
#define GANTRY_MOTOR_POS_BOUND      12.20f  /* 灵足协议 ±12.57 rad 防溢出边界 */
#define GANTRY_INPOS_TOL_RAD        0.04f   /* 到位判定容差(机构侧) */
#define GANTRY_INPOS_HOLD_MS        150u

#define GANTRY_PRINT_PERIOD_MS      500u    /* UART7 文本打印周期 [ms] (2 Hz) */
#define GANTRY_PING_PERIOD_MS       500u    /* 未使能时补发主动上报/读参数周期 [ms] */

/* 状态机 */
typedef enum
{
    GANTRY_ST_OFF   = 0u,   /* 全失能(安全默认) */
    GANTRY_ST_HOLD  = 1u,   /* 使能闭环保持/跟踪(含重力前馈) */
    GANTRY_ST_FAULT = 2u,   /* 故障锁存(全失能) */
    GANTRY_ST_DAMP  = 3u,   /* 纯重力补偿浮空/示教(kp=0, 轻阻尼 kd + 实时重力补偿) */
} Gantry_State_e;

/* 故障码 */
typedef enum
{
    GANTRY_FLT_NONE      = 0u,
    GANTRY_FLT_M1_OFF    = 1u,  /* M1 掉线 */
    GANTRY_FLT_M2_OFF    = 2u,  /* M2 掉线 */
    GANTRY_FLT_M1_ERR    = 3u,  /* M1 驱动器报错 */
    GANTRY_FLT_M2_ERR    = 4u,  /* M2 驱动器报错 */
    GANTRY_FLT_M1_FOLLOW = 5u,  /* M1 跟随误差过大/堵转 */
    GANTRY_FLT_M2_FOLLOW = 6u,  /* M2 跟随误差过大/堵转 */
    GANTRY_FLT_POS_BOUND = 7u,  /* 接近灵足 ±12.57 协议边界 */
    GANTRY_FLT_M3_OFF    = 8u,  /* M3(X轴)掉线 */
    GANTRY_FLT_M3_ERR    = 9u,  /* M3(X轴)驱动器报错 */
    GANTRY_FLT_M3_FOLLOW = 10u, /* M3(X轴)跟随误差过大/堵转 */
} Gantry_Fault_e;

/* SWD 在线调试命令码 */
typedef enum
{
    GANTRY_CMD_NONE       = 0u,
    GANTRY_CMD_ENABLE     = 1u, /* 锁当前位姿并使能进入 HOLD */
    GANTRY_CMD_DISABLE    = 2u, /* 失能回 OFF */
    GANTRY_CMD_CLEAR_FLT  = 3u, /* 清故障回 OFF */
    GANTRY_CMD_SET_Z      = 4u, /* p0 = z_target [机构侧 rad] */
    GANTRY_CMD_SET_FLIP   = 5u, /* p0 = flip_target [机构侧 rad] */
    GANTRY_CMD_SET_DIR    = 6u, /* p0 = dir_z(±1), p1 = dir_flip(±1) */
    GANTRY_CMD_SET_GAINS  = 7u, /* p0=z_kp, p1=z_kd, p2=fl_kp, p3=fl_kd */
    GANTRY_CMD_SET_LIMITS = 8u, /* p0=z_min, p1=z_max, p2=z_flip_safe, p3=fl_max */
    GANTRY_CMD_SET_FF     = 9u, /* p0=z_ff, p1=fl_gc, p2=fl_gs, p3=vmax */
    GANTRY_CMD_REZERO     = 10u,/* OFF 态重抓当前位置为软件零点 */
    GANTRY_CMD_ZERO_MOTOR = 11u,/* OFF 态对 p0(0=M1,1=M2) 执行灵足硬件置零 */
    GANTRY_CMD_RUN_DEMO   = 12u,/* p0=z_up, p1=flip_ang, p2=hold_ms */
    GANTRY_CMD_SET_RAW_Z  = 13u,/* 标定用:p0=电机侧相对位移(绕过软限位但保误差保护) */
    GANTRY_CMD_SET_RAW_FL = 14u,/* 标定用:p0=电机侧相对位移(仅在允许时用) */
    GANTRY_CMD_SET_DAMP      = 15u,/* 切到纯重力补偿浮空模式(p0=z_kd, p1=fl_kd; <=0 用默认) */
    GANTRY_CMD_SET_FL_G0     = 16u,/* p0=fl_g0 翻转重力常数偏置 */
    GANTRY_CMD_SET_DYN       = 17u,/* p0=payload_kg(0..0.6), p1=amax(>0), p2=dyn_ff_en, p3=dob_en */
    GANTRY_CMD_SET_DYN_PARAM = 18u,/* p0=axis(0=Z,1=Flip,2=X), p1=J, p2=B, p3=Fc */
    GANTRY_CMD_SET_X         = 19u,/* p0=x_target [机构侧 rad] (机械臂底座 X 轴) */
    GANTRY_CMD_SET_X_CFG     = 20u,/* p0=x_dir(±1), p1=x_min, p2=x_max, p3=x_ratio(>0) */
    GANTRY_CMD_SET_X_GAINS   = 21u,/* p0=x_kp, p1=x_kd, p2=damp_x_kd */
    GANTRY_CMD_SCAN_ID       = 22u,/* OFF 态扫描 ID p0..p1(主动上报探查未知电机 ID) */
    GANTRY_CMD_SET_POSE_M    = 23u,/* 米制快捷坐标指令: p0=z_m[0..0.21], p1=flip_rad, p2=x_m[0..0.30], p3=payload_kg */
    GANTRY_CMD_SET_GRIPPER   = 24u,/* 夹爪继电器(PE9): p0>=0.5 闭合夹紧, p0<0.5 张开 */
    GANTRY_CMD_AUTO_PICK     = 25u,/* 启动一键自动抓取序列(同遥控器 (3,1) 组合) */
    GANTRY_CMD_AUTO_PLACE    = 26u,/* 启动一键自动放下序列(同遥控器 (3,2) 组合) */
    GANTRY_CMD_STAIR_STOW    = 27u,/* 上楼梯防撞收起夹爪(Z=18.61cm, Flip=+62.4deg) */
} Gantry_Cmd_e;

/**
 * @brief 上位机/视觉米制坐标控制指令(走 MSG_TOPIC_GANTRY_CMD, 车体系 {R}: +X 向前, +Z 向上)
 */
typedef struct
{
    uint8_t mode;       /* 0=OFF, 1=HOLD(位置+动力补偿), 2=DAMP(纯重力浮空), 3=CLEAR_FLT */
    uint8_t flags;      /* bit0=Z, bit1=Flip, bit2=X, bit3=payload_kg, bit4=gripper (0=全更新) */
    uint8_t gripper;    /* 0=张开(PE9 断开), 1=闭合夹紧(PE9 吸合) */
    uint8_t _pad;
    float   z_m;        /* 夹爪高度 [m] (0.000 ~ 0.210) */
    float   flip_rad;   /* 夹爪翻转角 [rad] */
    float   x_m;        /* 机械臂底座 X 坐标 [m] (0.000 ~ 0.300, 车尾=0 -> 车头=0.30) */
    float   payload_kg; /* 已知负载质量 [kg] (0.0 ~ 0.6, 未知填 0 由 DOB 自动补) */
} Gantry_Coord_Cmd_t;

/**
 * @brief 上位机/视觉米制坐标反馈(走 MSG_TOPIC_GANTRY_FB, 500 Hz 刷新)
 */
typedef struct
{
    uint8_t state;       /* Gantry_State_e */
    uint8_t fault;       /* Gantry_Fault_e */
    uint8_t interlock;   /* bit0=翻转互锁, bit1=Z 下降互锁 */
    uint8_t online_mask; /* bit0=M1(Z), bit1=M2(Flip), bit2=M3(X) */
    float   z_m;         /* 当前夹爪高度 [m] */
    float   flip_rad;    /* 当前翻转角 [rad] */
    float   x_m;         /* 当前底座 X 坐标 [m] */
    float   z_tgt_m;     /* 目标夹爪高度 [m] */
    float   flip_tgt_rad;/* 目标翻转角 [rad] */
    float   x_tgt_m;     /* 目标底座 X 坐标 [m] */
    float   payload_kg;  /* 当前设定负载 [kg] */
    float   z_dob_nm;    /* Z 轴未知负载观测值 [N·m] */
    float   flip_dob_nm; /* 翻转轴未知负载观测值 [N·m] */
} Gantry_Coord_Feedback_t;

/**
 * @brief SWD 命令槽(通过 OpenOCD 写 p0..p3, cmd, 最后写 seq 触发)
 */
typedef struct
{
    uint32_t seq;
    uint32_t cmd;
    float    p0;
    float    p1;
    float    p2;
    float    p3;
    uint32_t ack_seq;
    uint32_t last_rc;       /* 0 = OK, 非 0 = 拒绝原因 */
} Gantry_Lab_Cmd_t;

/**
 * @brief 单台龙门架电机状态(单位一律 SI:rad / rad·s⁻¹ / N·m)
 */
typedef struct
{
    uint8_t  Can_Id;        /* CAN ID */
    bool     Online;        /* 是否在线 */
    uint8_t  Pattern;       /* 灵足状态:0复位 / 1标定 / 2运行 */
    uint8_t  MError;        /* 故障码(0 = 无故障) */
    uint8_t  Run_Mode;      /* 0x7005 运行模式回读 */
    uint8_t  Run_Mode_Ok;   /* 运行模式是否回读到 */
    uint32_t Rx_Count;      /* 累计收到反馈帧数 */
    float    Pos;           /* 电机侧原始位置 [rad] */
    float    Vel;           /* 电机侧角速度 [rad/s] */
    float    Torque;        /* 电机侧力矩 [N·m] */
    float    Zero_Pos;      /* 软件零点(电机侧 rad) */
} Gantry_Motor_State_t;

/**
 * @brief 龙门架诊断快照(可通过串口或 SWD 直读)
 */
typedef struct
{
    uint32_t Seq;                               /* 任务心跳 */
    uint8_t  State;                             /* Gantry_State_e */
    uint8_t  Fault;                             /* Gantry_Fault_e */
    uint8_t  Demo_Step;                         /* 自动演示步号(0=未运行) */
    uint8_t  Interlock_Flags;                   /* bit0=翻转被底部互锁, bit1=下降被翻转互锁 */
    uint32_t Can3_Rx_All;                       /* FDCAN3 总收帧数 */
    uint32_t Can3_Rx_Bad;                       /* 未匹配 ID/类型帧数 */
    uint32_t Can3_Unknown_Id;                   /* 最近一帧未匹配的原始 CAN ID */
    float    Z_Pos;                             /* 机构侧 Z 位置 [rad] */
    float    Z_Target;                          /* 机构侧 Z 目标 [rad] */
    float    Z_Ramp;                            /* 机构侧 Z 斜坡当前值 [rad] */
    float    Flip_Pos;                          /* 机构侧翻转角 [rad] */
    float    Flip_Target;                       /* 机构侧翻转目标 [rad] */
    float    Flip_Ramp;                         /* 机构侧翻转斜坡当前值 [rad] */
    Gantry_Motor_State_t Motor[GANTRY_MOTOR_N]; /* 各电机状态 */
    /* ---- 动力补偿与负载观测诊断(追加在末尾,保持原有 SWD 偏移兼容) ---- */
    float    Payload_Kg;                        /* 当前设定显式负载 [kg] (0~0.6) */
    float    Z_FF_Total;                        /* Z 轴当前总前馈力矩(电机侧) [N·m] */
    float    Flip_FF_Total;                     /* 翻转轴当前总前馈力矩(电机侧) [N·m] */
    float    Z_DOB_Est;                         /* Z 轴未知负载观测值(电机侧) [N·m] */
    float    Flip_DOB_Est;                      /* 翻转轴未知负载观测值(电机侧) [N·m] */
    uint8_t  Dyn_FF_En;                         /* 1=开启动力前馈(惯量+摩擦+速度) */
    uint8_t  DOB_En;                            /* 1=开启未知负载观测器 */
    uint8_t  X_Active;                          /* 1=M3(底座 X 轴)已参与控制 */
    uint8_t  _pad0;
    float    X_Pos;                             /* 机构侧底座 X 位置 [rad] */
    float    X_Target;                          /* 机构侧底座 X 目标 [rad] */
    float    X_Ramp;                            /* 机构侧底座 X 规划值 [rad] */
    float    X_FF_Total;                        /* 底座 X 轴当前总前馈力矩(电机侧) [N·m] */
    float    Z_Pos_M;                           /* 夹爪 Z 物理坐标 [m] (0.000 ~ 0.210) */
    float    X_Pos_M;                           /* 底座 X 物理坐标 [m] (0.000 ~ 0.300) */
} Gantry_Data_t;

/**
 * @brief 初始化龙门架模块(绑定 FDCAN3,注册 M1/M2 灵足 05,上电保持失能)
 */
bool Gantry_Init(void);

/**
 * @brief 跑一拍(由 gantry 任务按 GANTRY_TASK_PERIOD_MS 周期调用)
 */
void Gantry_Task(void);

/**
 * @brief 读龙门架状态(只读)
 */
const Gantry_Data_t *Gantry_Get(void);

#ifdef __cplusplus
}
#endif

#endif // GANTRY_TASK_H

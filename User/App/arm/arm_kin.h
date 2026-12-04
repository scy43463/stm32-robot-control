/* ============================================================================
 * alg_arm_kinematics.h — 平面 2R 平行轴机械臂运动学（FK / 雅可比 / 逆解 / DLS / 重力）
 *
 * 坐标系（与上位机 two_axis_2r/two_r.py 完全一致）:
 *   {A}: 基座平面系, x 向右、y 向上, 两关节轴都沿 +z（右手系, z 垂直纸面向外）
 *        p = [L1*cos(q1) + L2*cos(q1+q2), L1*sin(q1) + L2*sin(q1+q2)]
 *   q1: 第一连杆相对 +x 的转角, 逆时针为正
 *   q2: 第二连杆相对第一连杆的转角, 逆时针为正
 *   phi = q1 + q2: 末端连杆朝向（2R 无法独立控制姿态）
 *
 * 说明 / 用法 / 坑 见同目录 alg_arm_kinematics.md
 * ========================================================================== */

#ifndef ALG_ARM_KINEMATICS_H
#define ARM_KIN_H

#include "struct_typedef.h"

#include <stdbool.h>

/* ---- 默认几何（实测：L1=230 mm，L2=200 mm） ---- */
#define ARM_2R_L1_DEFAULT       0.350f
#define ARM_2R_L2_DEFAULT       0.147f

/* ---- 默认关节限位（初始折叠: q1=0 水平向前, q2=+π 折回 -X；其余由标定确定） ---- */
#define ARM_2R_Q1_MIN_DEFAULT   (0.0f)
#define ARM_2R_Q1_MAX_DEFAULT   (2.80f)
#define ARM_2R_Q2_MIN_DEFAULT   (0.0f)
#define ARM_2R_Q2_MAX_DEFAULT   (3.14159265f)

/* DLS 默认参数（two_r.py 的推荐起点） */
#define ARM_2R_DLS_KP_DEFAULT       10.0f
#define ARM_2R_DLS_DAMPING_DEFAULT  0.02f
#define ARM_2R_DLS_QDOT_MAX_DEFAULT 1.00f
#define ARM_2R_DLS_LAM_MAX_DEFAULT  0.50f
#define ARM_2R_DLS_LAM_SCALE        0.05f
#define ARM_2R_LIMIT_EPS            0.10f   /* 逆解限位容差:限位附近不换支(实车实测 q1 会略过冲) */

/* 重力/前馈模型（相位形式，6 个线性系数）
 *
 *   τ1 = ga·cos(q1+β1) + gb·cos(q1+q2+β2) + gc1
 *   τ2 =                gb·cos(q1+q2+β2) + gc2
 *
 * 展开成对 q 的线性组合（固件按这个算，避免运行时再算 β）：
 *   τ1 = ga_c·cos q1 - ga_s·sin q1 + gb_c·cos(q1+q2) - gb_s·sin(q1+q2) + gc1
 *   τ2 =                             gb_c·cos(q1+q2) - gb_s·sin(q1+q2) + gc2
 * 其中 ga = hypot(ga_c, ga_s)，β1 = atan2(ga_s, ga_c)，gb/β2 同理。
 *
 * 为什么带相位:辨识出来的"重力相位"和运动学零位可能差几度到二十度
 * （连杆质心不在连杆轴线上 / 机械零位与水平差一点）。带相位可以在**不动
 * 运动学零位**的前提下把重力补偿做到最优 —— 视觉用的零位不该被重力标定改掉。
 */
struct Struct_Arm_Gravity
{
    fp32 ga_c = 0.0f;
    fp32 ga_s = 0.0f;
    fp32 gb_c = 0.0f;
    fp32 gb_s = 0.0f;
    fp32 gc1 = 0.0f;
    fp32 gc2 = 0.0f;
    /* ----------------------------------------------------------------------
     * R2 bench extension (not present in the R1 algorithm file).
     * Linear stiffness terms = harness / return-spring torque:
     *     tau1 += k1 * q1        tau2 += k2 * q2
     * Measured: after the 6-parameter fit the leftover residual is nearly a
     * straight line in q (up to 0.49 N.m on tau1 and 1.3 N.m on tau2 at the
     * ends of the travel), which is what a cable bundle pulling on the joints
     * looks like.  Two extra terms cut the fit residual from 0.16 to 0.11.
     * LOCAL fit over the reachable travel (q1 0.65..1.55, q2 0.12..0.95);
     * do not extrapolate.  k1 = k2 = 0 gives back the plain 6-parameter model.
     * -------------------------------------------------------------------- */
    fp32 k1 = 0.0f;
    fp32 k2 = 0.0f;

    /* 负载（被抓物体）的重力，同样用相位形式；SET_PAYLOAD 时由 (mp,lp,φ) 算出：
       τ1 += A1·cos(q1+φ1) + A2·cos(q1+q2+φ2)，  A1 = mp·g·L1, A2 = mp·g·lp
       τ2 +=                 A2·cos(q1+q2+φ2)                                   */
    fp32 p1c = 0.0f;
    fp32 p1s = 0.0f;
    fp32 p2c = 0.0f;
    fp32 p2s = 0.0f;
};

/* 刚体动力学参数（直驱 1:1，转子惯量直接加在关节侧）
 *   M11 = a + b + 2c·cos q2,  M12 = b + c·cos q2,  M22 = b
 *   C   = [h·q̇2, h(q̇1+q̇2); -h·q̇1, 0],  h = -c·sin q2
 *   a = m1·lc1² + I1 + m2·L1² + J1 (+ 负载)   b = m2·lc2² + I2 + J2 (+ 负载)
 *   c = m2·L1·lc2 (+ 负载)
 * 连杆质量/质心来自重力辨识（均匀杆假设），转子惯量来自厂家表。 */
struct Struct_Arm_Dyn
{
    fp32 m1 = 0.0f;
    fp32 lc1 = 0.175f;
    fp32 I1 = 0.0f;
    fp32 m2 = 0.0f;
    fp32 lc2 = 0.0735f;
    fp32 I2 = 0.0f;
    fp32 J1 = 0.0f;    /* RS-02 低速端等效惯量 */
    fp32 J2 = 0.0f;    /* RS-05 */

    /* 负载：抓取点距关节 2 的距离 lp [m]（含夹爪/物体半径），质量 mp [kg]，
       Io = 物体绕自身质心的转动惯量 [kg·m²]（点质量的近似为 0；600g 盒子约 1~5e-3） */
    fp32 mp = 0.0f;
    fp32 lp = 0.220f;
    fp32 Io = 0.0f;
};

/* 平面位姿 */
struct Struct_Arm_2R_Pose
{
    fp32 x;        /* {A} 平面 x [m] */
    fp32 y;        /* {A} 平面 y [m]（向上为正） */
    fp32 phi;      /* 末端朝向 q1+q2 [rad] */
    fp32 rx;       /* 机器人系 X（前） [m] */
    fp32 ry;       /* 机器人系 Y（左） [m] */
    fp32 rz;       /* 机器人系 Z（上） [m] */
};

/* 逆解结果 */
struct Struct_Arm_2R_IK
{
    fp32 q1;         /* [rad] */
    fp32 q2;         /* [rad] */
    fp32 x_used;     /* 实际参与求解的目标（不可达时是投影点） [m] */
    fp32 y_used;
    fp32 r;          /* 目标到基座的距离 [m] */
    bool reachable;  /* 目标在可达圆环内 */
    bool limit_ok;   /* 解在关节限位内 */
    bool clamped;    /* 不可达 ⇒ 已投影到工作空间边界 */
    int8_t elbow;    /* +1 = q2 取正（肘下）；-1 = q2 取负（肘上） */
};

class Class_Arm_2R
{
public:
    void Init(fp32 __l1, fp32 __l2);

    void Set_Links(fp32 __l1, fp32 __l2);
    void Set_Limits(fp32 __q1_min, fp32 __q1_max, fp32 __q2_min, fp32 __q2_max);
    void Set_Mount(fp32 __yaw, fp32 __x0, fp32 __y0, fp32 __z0);

    /* 正解 + 基座安装变换（yaw 绕机器人 Z 轴，把平面 +x 转到机器人 XY 平面内） */
    void FK(fp32 __q1, fp32 __q2, Struct_Arm_2R_Pose *__out) const;

    /* 2×2 几何雅可比, row-major: J = [J00 J01; J10 J11] */
    void Jacobian(fp32 __q1, fp32 __q2, fp32 *__J) const;

    /* det(J) = L1*L2*sin(q2)；q2 = 0 或 ±π 时奇异 */
    fp32 Det_J(fp32 __q1, fp32 __q2) const;

    /* 最小奇异值（奇异度量；0 = 奇异） */
    fp32 Sigma_Min(fp32 __q1, fp32 __q2) const;

    /* 单分支逆解（elbow = +1 / -1） */
    Struct_Arm_2R_IK IK(fp32 __x, fp32 __y, int8_t __elbow) const;

    /* 两分支都试：优先不超限，再选离上一拍最近 */
    Struct_Arm_2R_IK IK_Best(fp32 __x, fp32 __y, fp32 __q1_prev, fp32 __q2_prev) const;

    /* 一步笛卡尔闭环（阻尼最小二乘）
       q_dot = J^T (J J^T + λ²I)^-1 (v_ff + Kp·(p_des - p))
       λ 在奇异附近按 σ_min 自适应放大 */
    bool DLS_Step(fp32 __q1, fp32 __q2, fp32 __x_des, fp32 __y_des,
                  fp32 __vx, fp32 __vy, fp32 __dt, fp32 __kp, fp32 __damping,
                  fp32 __qdot_max, fp32 __lam_max,
                  fp32 *__dq1, fp32 *__dq2, fp32 *__err, fp32 *__sigma) const;

    /* 竖直平面重力前馈（相位形式，见文件头的 Struct_Arm_Gravity 说明）
       τ1 = ga_c·cos q1 - ga_s·sin q1 + gb_c·cos(q1+q2) - gb_s·sin(q1+q2) + gc1
       τ2 =                             gb_c·cos(q1+q2) - gb_s·sin(q1+q2) + gc2 */
    void Gravity(fp32 __q1, fp32 __q2, const Struct_Arm_Gravity &__g,
                 fp32 *__tau1, fp32 *__tau2) const;

    /* 刚体动力学前馈: τ = M(q)·q̈ + C(q,q̇)·q̇（不含重力，重力由 Gravity 给）
       参数里含负载 mp/lp —— 负载同时改 M 和 C。 */
    void Dynamics(fp32 __q1, fp32 __q2, fp32 __dq1, fp32 __dq2,
                  fp32 __ddq1, fp32 __ddq2, const Struct_Arm_Dyn &__p,
                  fp32 *__tau1, fp32 *__tau2) const;

    bool In_Limits(fp32 __q1, fp32 __q2) const;
    void Clamp_To_Limits(fp32 *__q1, fp32 *__q2) const;

    fp32 Get_L1() const { return l1; }
    fp32 Get_L2() const { return l2; }
    fp32 Get_Q1_Min() const { return q1_min; }
    fp32 Get_Q1_Max() const { return q1_max; }
    fp32 Get_Q2_Min() const { return q2_min; }
    fp32 Get_Q2_Max() const { return q2_max; }

    /* 可达圆环半径 [m] */
    void Workspace_Radius(fp32 *__r_min, fp32 *__r_max) const;

protected:
    fp32 l1 = ARM_2R_L1_DEFAULT;
    fp32 l2 = ARM_2R_L2_DEFAULT;

    fp32 q1_min = ARM_2R_Q1_MIN_DEFAULT;
    fp32 q1_max = ARM_2R_Q1_MAX_DEFAULT;
    fp32 q2_min = ARM_2R_Q2_MIN_DEFAULT;
    fp32 q2_max = ARM_2R_Q2_MAX_DEFAULT;

    fp32 mount_yaw = 0.0f;
    fp32 mount_x = 0.0f;
    fp32 mount_y = 0.0f;
    fp32 mount_z = 0.0f;
};

#endif // ARM_KIN_H

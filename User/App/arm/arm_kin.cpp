//
// alg_arm_kinematics.cpp — 平面 2R 平行轴机械臂运动学实现
// 说明 / 用法 / 坑 见同目录 alg_arm_kinematics.md
//

#include "arm_kin.h"

#include <math.h>

namespace
{
constexpr fp32 ARM_2R_PI = 3.14159265358979f;
/* Elbow zero convention (2026-11-24, confirmed by the operator):
 *   at q = (0, 0) the two links are STACKED (L2 lies on top of L1), i.e. the
 *   elbow is FOLDED, so the direction of link 2 is q1 + q2 + PI.
 *   Caution when checking this by eye: a folded arm viewed along its length is
 *   also a straight-looking line -- the reliable test is the DISTANCE from the
 *   J1 axis: folded = |L1 - L2| = 203 mm, straight = L1 + L2 = 497 mm. */
constexpr fp32 ARM_2R_ELBOW_OFF = 3.14159265358979f;
constexpr fp32 ARM_2R_TWO_PI = 6.28318530717959f;

inline fp32 Wrap_Pi(fp32 __a)
{
    while (__a > ARM_2R_PI)
    {
        __a -= ARM_2R_TWO_PI;
    }
    while (__a < -ARM_2R_PI)
    {
        __a += ARM_2R_TWO_PI;
    }
    return __a;
}

inline fp32 Clamp_F(fp32 __v, fp32 __lo, fp32 __hi)
{
    if (__v > __hi) { return __hi; }
    if (__v < __lo) { return __lo; }
    return __v;
}
} // namespace

void Class_Arm_2R::Init(fp32 __l1, fp32 __l2)
{
    Set_Links(__l1, __l2);
}

void Class_Arm_2R::Set_Links(fp32 __l1, fp32 __l2)
{
    if ((__l1 > 0.0f) && (__l2 > 0.0f))
    {
        l1 = __l1;
        l2 = __l2;
    }
}

void Class_Arm_2R::Set_Limits(fp32 __q1_min, fp32 __q1_max, fp32 __q2_min, fp32 __q2_max)
{
    if (__q1_min <= __q1_max)
    {
        q1_min = __q1_min;
        q1_max = __q1_max;
    }
    if (__q2_min <= __q2_max)
    {
        q2_min = __q2_min;
        q2_max = __q2_max;
    }
}

void Class_Arm_2R::Set_Mount(fp32 __yaw, fp32 __x0, fp32 __y0, fp32 __z0)
{
    mount_yaw = __yaw;
    mount_x = __x0;
    mount_y = __y0;
    mount_z = __z0;
}

void Class_Arm_2R::Workspace_Radius(fp32 *__r_min, fp32 *__r_max) const
{
    if (__r_min != nullptr) { *__r_min = fabsf(l1 - l2); }
    if (__r_max != nullptr) { *__r_max = l1 + l2; }
}

void Class_Arm_2R::FK(fp32 __q1, fp32 __q2, Struct_Arm_2R_Pose *__out) const
{
    if (__out == nullptr)
    {
        return;
    }

    const fp32 c1 = cosf(__q1);
    const fp32 s1 = sinf(__q1);
    /* ? two different angles on purpose:
       - ga_c/ga_s/gb_c/gb_s/gc1/gc2 are an EMPIRICAL fit in q, so they must be
         evaluated at the raw q1+q2 (the offset is a geometric fact, not part of
         the fit);
       - the payload terms p1c..p2s are computed from mp/lp, i.e. real physics,
         so they use the true link-2 direction q1 + q2 + ELBOW_OFF. */
    const fp32 c12  = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 s12  = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 c12p = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 s12p = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);

    const fp32 x = l1 * c1 + l2 * c12;
    const fp32 y = l1 * s1 + l2 * s12;

    __out->x = x;
    __out->y = y;
    __out->phi = Wrap_Pi(__q1 + __q2 + ARM_2R_ELBOW_OFF);

    /* 安装变换: 平面 +x 是水平方向, 由 mount_yaw 在机器人 XY 平面内定向;
       平面 +y 是竖直向上 ⇒ 映射到机器人 +Z。 */
    const fp32 cy = cosf(mount_yaw);
    const fp32 sy = sinf(mount_yaw);
    __out->rx = mount_x + x * cy;
    __out->ry = mount_y + x * sy;
    __out->rz = mount_z + y;
}

void Class_Arm_2R::Jacobian(fp32 __q1, fp32 __q2, fp32 *__J) const
{
    if (__J == nullptr)
    {
        return;
    }

    const fp32 c1 = cosf(__q1);
    const fp32 s1 = sinf(__q1);
    /* ? two different angles on purpose:
       - ga_c/ga_s/gb_c/gb_s/gc1/gc2 are an EMPIRICAL fit in q, so they must be
         evaluated at the raw q1+q2 (the offset is a geometric fact, not part of
         the fit);
       - the payload terms p1c..p2s are computed from mp/lp, i.e. real physics,
         so they use the true link-2 direction q1 + q2 + ELBOW_OFF. */
    const fp32 c12  = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 s12  = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 c12p = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 s12p = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);

    __J[0] = -l1 * s1 - l2 * s12;
    __J[1] = -l2 * s12;
    __J[2] = l1 * c1 + l2 * c12;
    __J[3] = l2 * c12;
}

fp32 Class_Arm_2R::Det_J(fp32 __q1, fp32 __q2) const
{
    (void)__q1;
    return l1 * l2 * sinf(__q2 + ARM_2R_ELBOW_OFF);
}

fp32 Class_Arm_2R::Sigma_Min(fp32 __q1, fp32 __q2) const
{
    fp32 J[4];
    Jacobian(__q1, __q2, J);

    /* J J^T 的特征值: λ = (tr ± sqrt(tr² - 4·det²)) / 2 */
    const fp32 tr = J[0] * J[0] + J[1] * J[1] + J[2] * J[2] + J[3] * J[3];
    const fp32 det = J[0] * J[3] - J[1] * J[2];
    fp32 disc = tr * tr - 4.0f * det * det;
    if (disc < 0.0f) { disc = 0.0f; }

    fp32 lam_min = 0.5f * (tr - sqrtf(disc));
    if (lam_min < 0.0f) { lam_min = 0.0f; }
    return sqrtf(lam_min);
}

bool Class_Arm_2R::In_Limits(fp32 __q1, fp32 __q2) const
{
    constexpr fp32 eps = ARM_2R_LIMIT_EPS;
    return (__q1 >= (q1_min - eps)) && (__q1 <= (q1_max + eps)) &&
           (__q2 >= (q2_min - eps)) && (__q2 <= (q2_max + eps));
}

void Class_Arm_2R::Clamp_To_Limits(fp32 *__q1, fp32 *__q2) const
{
    if (__q1 != nullptr) { *__q1 = Clamp_F(*__q1, q1_min, q1_max); }
    if (__q2 != nullptr) { *__q2 = Clamp_F(*__q2, q2_min, q2_max); }
}

Struct_Arm_2R_IK Class_Arm_2R::IK(fp32 __x, fp32 __y, int8_t __elbow) const
{
    Struct_Arm_2R_IK out{};

    const fp32 r = sqrtf(__x * __x + __y * __y);
    const fp32 r_min = fabsf(l1 - l2);
    const fp32 r_max = l1 + l2;

    out.r = r;
    out.elbow = (__elbow >= 0) ? 1 : -1;

    const bool reachable = (r >= (r_min - 1.0e-6f)) && (r <= (r_max + 1.0e-6f));
    out.reachable = reachable;
    out.clamped = !reachable;

    const fp32 r_c = Clamp_F(r, r_min + 1.0e-6f, r_max - 1.0e-6f);
    const fp32 ang = (r < 1.0e-9f) ? 0.0f : atan2f(__y, __x);
    out.x_used = r_c * cosf(ang);
    out.y_used = r_c * sinf(ang);

    fp32 c2 = (r_c * r_c - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
    c2 = Clamp_F(c2, -1.0f, 1.0f);

    const fp32 q2 = (fp32)out.elbow * acosf(c2);
    const fp32 q1 = ang - atan2f(l2 * sinf(q2), l1 + l2 * cosf(q2));

    out.q1 = Wrap_Pi(q1);
    /* the planar solution measures the elbow from "link 2 collinear with
       link 1"; on this bench that pose is q2 = PI, so subtract it */
    out.q2 = Wrap_Pi(q2 - ARM_2R_ELBOW_OFF);
    out.limit_ok = In_Limits(out.q1, out.q2);
    return out;
}

Struct_Arm_2R_IK Class_Arm_2R::IK_Best(fp32 __x, fp32 __y,
                                       fp32 __q1_prev, fp32 __q2_prev) const
{
    Struct_Arm_2R_IK best{};
    fp32 best_cost = 1.0e30f;

    for (int8_t elbow = 1; elbow >= -1; elbow = (int8_t)(elbow - 2))
    {
        const Struct_Arm_2R_IK cand = IK(__x, __y, elbow);

        const fp32 d1 = Wrap_Pi(cand.q1 - __q1_prev);
        const fp32 d2 = Wrap_Pi(cand.q2 - __q2_prev);
        fp32 cost = d1 * d1 + d2 * d2;

        /* 限位用"软惩罚":只按超限量加代价,优先保持当前分支。
           之前用硬 +1000,当前关节刚好过冲 0.03 rad 时就会被迫换支,
           实车表现为 CART 一给目标就整条臂大甩。 */
        fp32 over1 = 0.0f;
        fp32 over2 = 0.0f;
        if (cand.q1 < q1_min) { over1 = q1_min - cand.q1; }
        if (cand.q1 > q1_max) { over1 = cand.q1 - q1_max; }
        if (cand.q2 < q2_min) { over2 = q2_min - cand.q2; }
        if (cand.q2 > q2_max) { over2 = cand.q2 - q2_max; }

        cost += 200.0f * (over1 * over1 + over2 * over2);
        if ((over1 + over2) > 0.30f)
        {
            cost += 1000.0f;      /* 明显超限才强排斥 */
        }

        if (cost < best_cost)
        {
            best_cost = cost;
            best = cand;
        }
    }

    return best;
}

bool Class_Arm_2R::DLS_Step(fp32 __q1, fp32 __q2, fp32 __x_des, fp32 __y_des,
                            fp32 __vx, fp32 __vy, fp32 __dt, fp32 __kp, fp32 __damping,
                            fp32 __qdot_max, fp32 __lam_max,
                            fp32 *__dq1, fp32 *__dq2, fp32 *__err, fp32 *__sigma) const
{
    if ((__dq1 == nullptr) || (__dq2 == nullptr) || (__dt <= 0.0f))
    {
        return false;
    }

    fp32 J[4];
    Jacobian(__q1, __q2, J);

    const fp32 sigma = Sigma_Min(__q1, __q2);
    const fp32 sigma_floor = (sigma > 1.0e-6f) ? sigma : 1.0e-6f;
    const fp32 ratio = ARM_2R_DLS_LAM_SCALE / sigma_floor;
    fp32 lam = __damping * sqrtf(1.0f + ratio * ratio);
    if (lam < __damping) { lam = __damping; }
    if (lam > __lam_max) { lam = __lam_max; }

    const fp32 c1 = cosf(__q1);
    const fp32 s1 = sinf(__q1);
    /* ? two different angles on purpose:
       - ga_c/ga_s/gb_c/gb_s/gc1/gc2 are an EMPIRICAL fit in q, so they must be
         evaluated at the raw q1+q2 (the offset is a geometric fact, not part of
         the fit);
       - the payload terms p1c..p2s are computed from mp/lp, i.e. real physics,
         so they use the true link-2 direction q1 + q2 + ELBOW_OFF. */
    const fp32 c12  = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 s12  = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 c12p = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 s12p = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);
    const fp32 px = l1 * c1 + l2 * c12;
    const fp32 py = l1 * s1 + l2 * s12;

    const fp32 ex = __x_des - px;
    const fp32 ey = __y_des - py;
    const fp32 tx = __vx + __kp * ex;
    const fp32 ty = __vy + __kp * ey;

    const fp32 lam2 = lam * lam;
    const fp32 a00 = J[0] * J[0] + J[1] * J[1] + lam2;
    const fp32 a01 = J[0] * J[2] + J[1] * J[3];
    const fp32 a11 = J[2] * J[2] + J[3] * J[3] + lam2;
    const fp32 det = a00 * a11 - a01 * a01;
    if (fabsf(det) < 1.0e-12f)
    {
        *__dq1 = 0.0f;
        *__dq2 = 0.0f;
        if (__err != nullptr) { *__err = sqrtf(ex * ex + ey * ey); }
        if (__sigma != nullptr) { *__sigma = sigma; }
        return false;
    }

    const fp32 y0 = (a11 * tx - a01 * ty) / det;
    const fp32 y1 = (a00 * ty - a01 * tx) / det;

    fp32 dq1 = J[0] * y0 + J[2] * y1;
    fp32 dq2 = J[1] * y0 + J[3] * y1;

    dq1 = Clamp_F(dq1, -__qdot_max, __qdot_max);
    dq2 = Clamp_F(dq2, -__qdot_max, __qdot_max);

    *__dq1 = dq1;
    *__dq2 = dq2;
    if (__err != nullptr) { *__err = sqrtf(ex * ex + ey * ey); }
    if (__sigma != nullptr) { *__sigma = sigma; }
    return true;
}

void Class_Arm_2R::Gravity(fp32 __q1, fp32 __q2, const Struct_Arm_Gravity &__g,
                           fp32 *__tau1, fp32 *__tau2) const
{
    const fp32 c1 = cosf(__q1);
    const fp32 s1 = sinf(__q1);
    /* ? two different angles on purpose:
       - ga_c/ga_s/gb_c/gb_s/gc1/gc2 are an EMPIRICAL fit in q, so they must be
         evaluated at the raw q1+q2 (the offset is a geometric fact, not part of
         the fit);
       - the payload terms p1c..p2s are computed from mp/lp, i.e. real physics,
         so they use the true link-2 direction q1 + q2 + ELBOW_OFF. */
    const fp32 c12  = cosf(__q1 + __q2);                    /* empirical fit in q */
    const fp32 s12  = sinf(__q1 + __q2);
    const fp32 c12p = cosf(__q1 + __q2 + ARM_2R_ELBOW_OFF); /* payload: real geometry */
    const fp32 s12p = sinf(__q1 + __q2 + ARM_2R_ELBOW_OFF);

    if (__tau1 != nullptr)
    {
        *__tau1 = (__g.ga_c * c1) - (__g.ga_s * s1) + (__g.gb_c * c12) - (__g.gb_s * s12) + __g.gc1
                + (__g.p1c * c1) - (__g.p1s * s1) + (__g.p2c * c12p) - (__g.p2s * s12p)
                + (__g.k1 * __q1);                          /* harness stiffness */
    }
    if (__tau2 != nullptr)
    {
        *__tau2 = (__g.gb_c * c12) - (__g.gb_s * s12) + __g.gc2
                + (__g.p2c * c12p) - (__g.p2s * s12p)
                + (__g.k2 * __q2);                          /* harness stiffness */
    }
}

void Class_Arm_2R::Dynamics(fp32 __q1, fp32 __q2, fp32 __dq1, fp32 __dq2,
                            fp32 __ddq1, fp32 __ddq2, const Struct_Arm_Dyn &__p,
                            fp32 *__tau1, fp32 *__tau2) const
{
    /* 惯性常数（负载当作集中在抓取点 lp 的质点） */
    const fp32 a = (__p.m1 * __p.lc1 * __p.lc1) + __p.I1
                 + (__p.m2 * l1 * l1) + __p.J1
                 + (__p.mp * l1 * l1);          /* R2 fix: a point mass at lp only adds mp*L1^2 to a (the old form added mp*lp^2 twice) */
    const fp32 b = (__p.m2 * __p.lc2 * __p.lc2) + __p.I2 + __p.J2
                 + (__p.mp * __p.lp * __p.lp);
    const fp32 c = (__p.m2 * l1 * __p.lc2) + (__p.mp * l1 * __p.lp);

    const fp32 q2e = __q2 + ARM_2R_ELBOW_OFF;   /* true elbow angle (folded = 0) */
    const fp32 c2 = cosf(q2e);
    const fp32 h = -c * sinf(q2e);          /* h = -c·sin q2 */

    /* 物体绕自身质心的转动惯量：随连杆 2 一起转，三阶 M 都要加上 */
    const fp32 m11 = a + b + (2.0f * c * c2) + __p.Io;
    const fp32 m12 = b + (c * c2) + __p.Io;
    const fp32 m22 = b + __p.Io;

    if (__tau1 != nullptr)
    {
        *__tau1 = (m11 * __ddq1) + (m12 * __ddq2) + (h * ((2.0f * __dq1 * __dq2) + (__dq2 * __dq2)));
    }
    if (__tau2 != nullptr)
    {
        *__tau2 = (m12 * __ddq1) + (m22 * __ddq2) - (h * __dq1 * __dq1);
    }
}

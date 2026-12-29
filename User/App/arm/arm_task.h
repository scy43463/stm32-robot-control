/* ============================================================================
 * arm_task.h - 2-axis (2R) arm on Unitree IM6014 (RS485) + LingZu RS-05 (CAN2)
 *
 *   J1 = Unitree IM6014, ID 1, RS485 (USART2, 4 Mbps, half-duplex polled)
 *   J2 = Unitree IM6014, ID 2, same bus, alternating frames
 *   J3 = LingZu RS-05,   ID 5, CAN2 (end-effector roll; disabled by default)
 *
 * Model (same structure as the LingZu arm in ../R1, see arm_task.md):
 *   {A} plane: origin = J1 axis, +x = horizontal forward, +y = vertical up
 *              (robot frame: rx = x, rz = y; joint axes along -Y)
 *   q1: angle of link1 from +x, positive = up.  vertical (+Z) => q1 = +pi/2
 *   q2: angle of link2 relative link1, positive = CCW
 *   p(q) = [L1*cos q1 + L2*cos(q1+q2), L1*sin q1 + L2*sin(q1+q2)]
 *
 *   gravity feed-forward (phase form, 6 linear coefficients):
 *     tau1 = ga_c*cos q1 - ga_s*sin q1 + gb_c*cos(q1+q2) - gb_s*sin(q1+q2) + gc1
 *     tau2 =                             gb_c*cos(q1+q2) - gb_s*sin(q1+q2) + gc2
 *   dynamics feed-forward: M(q)*qdd_ref + C(q,qd_ref)*qd_ref  (incl. payload)
 *
 * Units: joint side rad / rad/s / N.m everywhere (motor_YS convention).
 * Docs / pitfalls / on-board self test: see arm_task.md
 * ========================================================================== */

#ifndef ARM_TASK_H
#define ARM_TASK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- configuration ---------------- */
#define ARM_TASK_ENABLE          1

#define ARM_J1_ID                1u
#define ARM_J2_ID                2u
#define ARM_J3_ID                5u
#define ARM_HAVE_J3              1     /* 1 = RS-05 on CAN2 exists (kept off by default) */

/* geometry (measured: L1 = 350 mm, L2 = 147 mm) */
#define ARM_L1_DEFAULT           0.350f
#define ARM_L2_DEFAULT           0.147f

/* Encoder -> joint mapping:  q = offset + dir*(p - p_zero)
 *
 * p1_zero = 0.460 rad is the J1 mechanical stop (link1 vertical, -X blocked),
 * which is also the "initial state" the user described, so q1 = +pi/2 there.
 * p2_zero = 4.396 rad is the J2 encoder reading at that same pose (q2 = 0).
 *
 * dir = -1 on both: raw encoder grows when the joint moves the *free* way
 * (J1 forward/down, J2 opposite to J1), i.e. q1 decreases / q2 increases.
 *
 * NOTE the kinematic zero of J2 is only "somewhere"; gravity identification
 * returns the true phase (beta2), and SET_Q_OFFSET can shift it without
 * touching the model. See arm_task.md section "zero vs gravity phase".
 */
#define ARM_Q1_OFFSET_DEFAULT    1.5707963f
#define ARM_Q2_OFFSET_DEFAULT    0.0f
#define ARM_DIR1_DEFAULT         (-1)
#define ARM_DIR2_DEFAULT         (-1)
#define ARM_PZERO1_DEFAULT       1.5248f  /* 2026-12-11 新 6014 实测竖直机械死点零位 */
#define ARM_PZERO2_DEFAULT       1.6639f  /* 2026-12-11 新 6014 实测收回位零位 */
#define ARM_ZERO_FIXED           1     /* 1 = use the constants above (survive reboot) */

/* joint soft limits [rad].
 * Measured travel: q1 can be walked from the vertical stop (1.57) forward to
 * 0.59 and beyond; q2 is free upward from ~0.00 (a hard stop sits just below
 * q2 = 0) and was walked to 0.90+.  Limits stay a little inside that:
 *   q1 [0.05, 1.56]  -- 1.57 is the mechanical stop, never command it
 *   q2 [-0.10, 1.30] -- the upper end is not yet measured, widen after probing */
#define ARM_Q1_MIN_DEFAULT       (-1.05f) /* 2026-12-20 覆盖新小箱子抓取位 q1=-0.8823 rad */
#define ARM_Q1_MAX_DEFAULT       1.750f   /* 覆盖新 6014 竖直死点 */
#define ARM_Q2_MIN_DEFAULT       (-2.60f) /* 2026-12-11 覆盖实测初始折叠位 q2=-2.0519 rad */
#define ARM_Q2_MAX_DEFAULT       3.50f

/* MIT gains.
 * kp/kd measured on this bench 2026-11-23 with the identified model:
 *   kp=80, kd=2 -> mean |hold error| 0.0069 rad, kp=150, kd=3 -> 0.0044 rad,
 *   both with std ~1e-4 rad over 2 s (no hunting), so 150/3 is the default.
 * Why not higher: >200 starts to amplify the 6014's coarse speed feedback
 * (kd * measured velocity noise) and the arm buzzes. */
#define ARM_KP1_DEFAULT          135.0f     /* 极限竞速稳态档: 提高刚度与阻尼抑制高速滞后与甩尾 */
#define ARM_KD1_DEFAULT          2.40f
#define ARM_KD2_DEFAULT          2.60f
#define ARM_KP2_DEFAULT          130.0f

/* DAMP = float / teach: gravity feed-forward + a very soft position loop.
 *
 * Measured on this arm: with kp=kd=0 (feed-forward only) the arm drifts
 * 0.0000 rad over 5 s and the residual torque is 0.02 N.m (= 0.1 N at the end
 * effector), so the model basically cancels gravity by itself.  A tiny kp is
 * kept so the arm still parks after being bumped, and kd gives a damped feel
 * instead of free-coasting.
 *
 * Runtime tune: SET_DAMP_GAINS(kp, kd)  [command 28]
 *   (0.0, 0.0) -> pure gravity compensation, nothing resists your hand
 *   (2.0, 0.6) -> default: light, still settles where you let go
 *   (8.0, 1.5) -> the old "float" feel, noticeably firmer
 * HOLD / JOINT use kp=150 instead -- that is the rigid one (and why the arm
 * feels "stuck" there: it is a position lock, not the compensation). */
/* Per-joint, because the two joints are not alike: J1 carries up to 5.2 N.m of
 * gravity while J2 never exceeds ~1.4 N.m, so J2 can be far softer and the hand
 * still feels it light.  What the hand fights in DAMP is NOT the gravity term:
 *   position loop  kp * offset   (offset capped by ARM_DAMP_DRAG_ERR)
 *   damping        kd * speed    (dominant while actually dragging)
 * measured: J2 with kp=20/kd=2 felt "stiff" (kd*1 rad/s = 2 N.m of pure drag). */
#define ARM_DAMP_KP              18.0f   /* J1 */
#define ARM_DAMP_KD              1.00f
#define ARM_DAMP_KP2             3.0f    /* J2: 实测轻盈无阻力手感 */
#define ARM_DAMP_KD2             0.15f
#define ARM_DAMP_FOLLOW_ERR      0.04f   /* deadband kept for the small-angle feel */
#define ARM_DAMP_FOLLOW_VMAX     2.50f
/* ★ when to follow the hand.  A residual / kp bigger than the deadband used to
   make the reference chase a slow gravity sag -> the arm "fell" forever in
   float mode.  Only a deliberate drag (big offset or real speed) may move the
   reference; a slow sag is left to the position loop + integrator. */
#define ARM_DAMP_DRAG_ERR        0.05f   /* [rad] star dragging almost at once, so the hand feels ~kp*0.05 = 1 N.m, not 4.5 */
#define ARM_DAMP_DRAG_DQ         0.35f   /* [rad/s] */
/* In teach mode the hand may go past the soft limits (they are only "commanded"
   bounds).  The reference is allowed this much beyond them so the loop does not
   fight the hand at full kp, and going past them never latches a fault. */
#define ARM_DAMP_REF_MARGIN      0.35f   /* [rad] */

/* joint trajectory (trapezoid: guide gain -> vmax -> amax) */
#define ARM_JOINT_VMAX_DEFAULT   2.20f
#define ARM_JOINT_AMAX_DEFAULT   7.00f
/* guide gain of the joint trapezoid: e*K gives the wanted velocity, so the
   last radians converge with tau = 1/K.  6.0 took ~0.8 s to settle (which
   dominated phase (1) of the grasp cycle); 20.0 keeps the profile triangular
   but settles in ~0.2 s. */
#define ARM_JOINT_KP_GUIDE       20.0f

/* static integral on top of the feed-forward (JOINT / HOLD only).
 *
 * Why it is needed: this arm has ~0.5-0.8 N.m of output-side stiction (measured
 * by sweeping both directions at the same pose), and the 6-parameter model
 * still leaves ~0.3 N.m of shape error.  PD alone converts that into a steady
 * offset of residual/kp (0.5/80 = 6 mrad).  Integrating it away costs nothing
 * and does not require a bigger kp (bigger kp amplifies encoder noise).
 * Time constant kp/ki ~ 6 s.
 */
/* Measured the hard way: with ki=12 and a 2.5 N.m clamp the integrator wound up
 * overnight in DAMP and drove q2 into its soft limit -> latched FAULT 10 and the
 * arm went limp.  An integrator only has to eat the model residual (<=0.5 N.m),
 * so it is now slow, small, and frozen near the limits. */
#define ARM_INT_KI               12.0f   /* [N.m/(rad.s)] */
#define ARM_INT_LIM              1.5f    /* [N.m] clamp, JOINT/HOLD */
#define ARM_INT_LIM_DAMP         0.25f   /* [N.m] clamp in DAMP: below the 0.6 N.m stiction, so the integrator can preload but never break the joint away and walk it into a limit */
#define ARM_INT_ERR_GATE         0.15f   /* only integrate when |err| below this */
#define ARM_INT_LIMIT_MARGIN     0.08f   /* [rad] stop integrating this close to a limit */
/* Integrator deadband.  Without it the integral + the ~0.6 N.m stiction form a
 * stick-slip limit cycle: measured +/-0.05 rad (1.7 deg) hunting with a ~50 s
 * period when left alone in DAMP.  Inside the deadband the integrator holds its
 * value instead of hunting, and the arm parks. */
#define ARM_INT_DEADBAND         0.006f  /* [rad] */

/* feed-forward / torque limit */
/* 12 N.m 在 0.35 m 上是 34 N 末端力, 顶到东西会把整车推得发震;
   6 N.m 仍高于最恶劣姿态的重力(约 5.2), 不会削掉重力前馈。 */
/* 前馈不是反馈: 它不会因为接触误差而暴涨(真正的接触力由 ARM_ERR_CLAMP 兜),
   所以这里放宽到 14, 保证向下姿态的重力/速度前馈不被削顶。 */
#define ARM_TAU_LIMIT_DEFAULT    14.0f      /* 恢复原值: 与大箱子完全一致 */
/* 0.03 太紧: 连刹车力矩也只有 3 N.m, 高速段刹不住会冲过头触发跟随故障
   (实测冲过目标 90 mm -> FAULT 8)。0.06 在 kp=100 下是 6 N.m:
   够停住、又只有原来 12 N.m 的一半。 */
/* ★ 触底保护: 下探段(相位 8)里实测位落后参考位超过这么多, 认为顶到东西了,
   立刻冻结参考(不再往下压)。原来没有这个保护, 3 mm 的设定下压会变成 7.5 mm 的实际下探
   (触底后继续挤), 吸盘/工件都吃多余的力。 */
#define ARM_PRESS_ABORT_ERR      0.020f
#define ARM_ERR_CLAMP_DEFAULT    0.130f     /* 极限加减速段提供充足 PD 跟踪力矩, 留足带箱余量 */
/* 掉线判定的去抖时间: 必须连续失联超过这么久才报 OFFLINE 故障。
   原来只要有一拍 s_online=false 就立刻 Fault_Set -> 力矩全零 -> 臂自由下落
   (实测收臂到位后 0.4 s 掉 98 mm)。300 ms 内的单帧抖动不该判死。 */
#define ARM_OFFLINE_DEBOUNCE_MS  800u   /* 300->800: 偶发丢帧不再中断动作; 真断开时多保持 0.5s */
#define ARM_TEMP_WARN_C          65.0f
#define ARM_TEMP_FAULT_C         80.0f
#define ARM_FOLLOW_ERR_RAD       0.45f
#define ARM_FOLLOW_MS            600u

/* gravity acceleration (payload model) */
#define ARM_GRAV_ACC             9.80665f

/* Identified gravity coefficients (phase form, joint side N.m) -- measured on
 * THIS arm 2026-11-23 by a dense bidirectional sweep (23 poses, q1 0.70..1.40 x
 * q2 0.15..0.85, both directions averaged so the ~0.6 N.m stiction cancels):
 *
 *   tau1 = ga_c*cos q1 - ga_s*sin q1 + gb_c*cos(q1+q2) - gb_s*sin(q1+q2) + gc1
 *   tau2 =                             gb_c*cos(q1+q2) - gb_s*sin(q1+q2) + gc2
 *
 *   ga = 5.13 N.m, beta1 = +6.2 deg      gb = 1.71 N.m, beta2 = -157.1 deg
 *   residual rms 0.28 N.m (stiction alone is +/-0.6, so this is the noise floor)
 *
 * The coefficients are frame-dependent: they belong to q = offset + dir*(p-pzero)
 * with dir = -1.  Changing dir / q_offset invalidates them -- re-identify.
 */
/* 2026-12-11 装车实测 18 点双向扫频重拟合(新 6014, 24.5V, q1 0.80..1.48 x q2 0.20..2.00, 含滞回 RMS=0.386/0.236 N.m) */
#define ARM_GRAV_GAC_DEFAULT     5.51861f
#define ARM_GRAV_GAS_DEFAULT    (-1.71883f)
#define ARM_GRAV_GBC_DEFAULT     0.52915f
#define ARM_GRAV_GBS_DEFAULT    (-0.00195f)
#define ARM_GRAV_GC1_DEFAULT    (-2.25334f)
#define ARM_GRAV_GC2_DEFAULT     0.24510f
/* harness / return-spring stiffness [N.m/rad]:  tau1 += k1*q1, tau2 += k2*q2.
 * LOCAL fit over q1 0.65..1.55 / q2 0.12..0.95 -- do not extrapolate.
 * Set both to 0 to fall back to the plain 6-parameter model. */
#define ARM_GRAV_K1_DEFAULT     0.0f
#define ARM_GRAV_K2_DEFAULT     0.0f

/* dynamics (rigid body + rotor inertia at the joint side) */
#define ARM_DYN_ENABLE_DEFAULT   1.0f   /* inert while the dyn masses are 0 */
#define ARM_DYN_ACC_TAU          0.020f
/* Rigid-body dynamics, identified 2026-11-24.
 *
 * Two independent routes agree:
 *   (1) back-solved from the gravity fit (uniform rod, lc=L/2, I=mL^2/12):
 *       ga = 5.12 N.m -> m1 = 0.430 kg, gb = 0.92 N.m -> m2 = 1.276 kg
 *       => a = 0.174, b = 0.0092, c = 0.0328 kg.m^2
 *   (2) scanning (a,b,c) against 6 fast-move logs (1488 samples):
 *       best 0.366 N.m rms at a=0.16 b=0.005 c=0.01, theory gives 0.378
 *       (the same data with NO dynamics feed-forward leaves 0.513 N.m)
 *   So the theory values are used: 26% of the fast-move residual goes away and
 *   the parameters stay physical (c > 0).
 *
 * J1/J2 (rotor inertia reflected at the joint) are folded into a/b already and
 * left at 0 here; add them only if a later identification separates them.
 */
#define ARM_M1_DEFAULT           0.430f
#define ARM_LC1_DEFAULT          0.175f
#define ARM_I1_DEFAULT           4.39e-3f    /* m1*L1^2/12 */
#define ARM_M2_DEFAULT           1.276f
#define ARM_LC2_DEFAULT          0.0735f
#define ARM_I2_DEFAULT           2.30e-3f    /* m2*L2^2/12 */
#define ARM_JROT_DEFAULT         0.0f

/* Coulomb friction feed-forward (the last piece of the dynamics model).
 * Fitted on the excitation logs: fc1 = 0.73, fc2 = 0.51 N.m cut the residual
 * from 0.459 to 0.395 N.m (-14%).  A viscous term came out negative, which is
 * unphysical, so only Coulomb is used.
 * It is applied on the REFERENCE velocity through tanh(w/EPS) rather than on the
 * measured one: at standstill the reference is exactly 0 -> no friction term at
 * all, so the integrator still owns the static error and nothing chatters. */
#define ARM_DYN_FC1              0.55f   /* [N.m] J1 (was 0.70: too much kick at low speed) */
#define ARM_DYN_FC2              0.38f   /* [N.m] J2 (was 0.50) */
/* tanh smoothing width.  0.05 rad/s made the friction term switch almost like a
   step at low speed, which showed up as stick-slip jitter (measured 2.3x more
   velocity ripple in the 10-100 Hz band).  0.20 ramps it over +/-11 deg/s. */
#define ARM_DYN_FC_EPS           0.20f   /* [rad/s] tanh smoothing width */

/* payload (gripped object) */
/* Taught suction (pick) pose, recorded on the bench 2026-11-24 19:57.
 * q1=35.34 deg, q2=26.67 deg -> end effector (354.5, 332.2) mm, r=485.9 mm.
 * NOTE: r is 98% of the 497 mm reach, so a vertical lift from here is
 * geometrically impossible -- GRASP_LIFT shrinks the lift height to ~0 and the
 * path bends towards the target immediately.  Re-teach if the object moves.
 * 1 = GRASP_LIFT first descends onto this pose; 0 = use the current pose. */
/* Taught INITIAL state (rest / ready pose), recorded 2026-11-24 20:2x:
 * q1=90.20 deg, q2=0.20 deg -> end effector (-2.3, +497.0) mm, i.e. straight up
 * at full stretch (r = L1+L2).  That is a boundary/singular configuration, so
 * GO_INIT drives it in JOINT space instead of through a Cartesian IK path. */
/* 2026-12-11 实车三点示教固化: INIT(折叠) -> PICK(前伸吸取) -> HOME/POST(抬起回缩) */
#define ARM_INIT_Q1_DEFAULT      1.5580f  /* 89.27 deg, ee=(0.1339, 0.2803) m */
#define ARM_INIT_Q2_DEFAULT      (-2.0519f) /* -117.57 deg */

#define ARM_HOME_FIXED           1
#define ARM_HOME_Q1_DEFAULT      1.3014f  /* 抓取后到达位 POST: 74.56 deg, ee=(0.2164, 0.4175) m */
#define ARM_HOME_Q2_DEFAULT      (-0.7250f) /* -41.54 deg */

#define ARM_PICK_FIXED           1
/* 贝塞尔抓取节拍: 慢速调试期单段 1.20 s，下探末段提前开吸盘，落点 0 ms 无停顿直接连贯起抬 */
#define ARM_CYCLE_T_S            3.00f   /* 只在不给 T 且算不出距离时兜底 */
/* ★ 按行程自动定时: T = 路径长 / 额定速度.
   固定 T 时, 行程长的那一段速度就高、需要的力矩也大
   (实测: 从 INIT 走 400mm 力矩 4.15 N.m, 从 POST 走 250mm 只有 2.65). */
#define ARM_HOST_SPEED_MAX       1.50f   /* 上位机可控末端速度上限 [m/s] */
#define ARM_PATH_V_NOM           0.80f   /* 大箱子极限稳态甜点速度 [m/s] (空载 tau1<=18Nm, 留足带箱余量) */
#define ARM_PATH_T_MIN           0.60f
#define ARM_PATH_T_MAX           0.90f
#define ARM_CYCLE_DWELL_MS       0
/* 放下: 到底先保持吸合 80ms 等 J1 追平使箱底与地面平行, 再断吸喷气 100ms, 总驻留 180ms */
#define ARM_PLACE_DWELL_MS       180u
#define ARM_PLACE_SETTLE_MS      80u      /* 到底先吸住稳平 80 ms, 再切喷气放箱 */
#define ARM_PLACE_BLOW_LEAD_M    0.000f   /* 取消空中提前 4mm 撒手(避免 J1 滞后歪着把箱子摔地上) */

/* 相对示教抓取点额外下压 15 mm(比原先 5 mm 多压 1 cm)，融在同段下探贝塞尔里连贯到位 */
/* 强制下压深度: 15 mm 会把 PD 顶到力矩上限(实测震车), 改 3 mm;
   真正的接触力由下面的 ARM_ERR_CLAMP 兜底。 */
#define ARM_PICK_PRESS_DEFAULT   0.0015f
#define ARM_REACH_MARGIN         0.005f   /* only guard the curve interior; the taught pick point itself is at 98% of the reach */
/* ============================================================================
 * 【抓取方式 B：小箱子 (SMALL)】—— 独立参数区
 *
 * 与大箱子(BIG)的关系：
 *   初始位    : **相同**  (用 ARM_INIT_Q1/Q2_DEFAULT)
 *   抓取后位 : **相同**  (用 ARM_HOME_Q1/Q2_DEFAULT)
 *   底座伸出 : **相同**  (ARM_BASE_X_PICK_M)
 *   底座回位 : **相同**  (ARM_BASE_X_POST_M)
 *   抓取位    : **不同**  <-- 下面这两个就是唯一差异
 *
 * ⚠️ 小箱子的抓取位还未标定，目前先写成与大箱子相同，
 *    标定后只需改这两个数(不需要动任何其他代码)。
 * ========================================================================== */
/* ---- 下面四项: 小箱子**独立**参数(与大箱子不同) ---- */
#define ARM_SMALL_BASE_X_PICK_M  0.2300f    /* 2026-12-20 新标定小箱子抓取底座 X (留 10mm 避开 ±12rad 钳位) */
#define ARM_SMALL_BASE_X_PLACE_M 0.1618f    /* 原小箱子放下底座 X (不变) */
/* ★ 预抬升(仅小箱子): 到底后先**竖直只抬 8 mm**、用 0.8 s 慢慢脱开箱面,
   然后才走原来的贝塞尔回抓取后位. 理由: 吸盘朝向 = q1+q2, 抬一点就歪一点,
   先慢慢抬 8 mm(歪 ~13°)让真空吸牢, 避免一下子抬高把箱子带歪. */
/* ★ 小箱子操作全走**关节空间**(不用逆解) -> 彻底避开奇点冲过头.
   抬升只转肩关节 q1(肘角不变): 台高 12.8 mm 时吸盘只歪 4.3°(纯垂直抬要歪 18.5°). */
/* ★ 【J2 硬限位】机构没有限位柱, 用软件代替:
   吸住物体后(抬起开始), J2 角度严格限在 [MIN, MAX] 内, 超出就钳住.
   默认: 允许到抓取后位(-0.725), 再往折叠方向多 0.025 就停; 另一边到抓取位(-0.031)再往上 0.031 就停. */
#define ARM_SMALL_Q2_MIN         (-0.750f)
#define ARM_SMALL_Q2_MAX         (0.000f)
/* ★ 小箱子必须走**关节空间**(1): 它的抓取位 r=205mm, 离内死点(203mm)只有 2mm,
   逆解在那里会放大 4~10 倍 -> J2 跟不上 -> flt=8. 大箱子 r=266mm 安全, 不受影响. */
#define ARM_SMALL_JOINT_MODE     1u
#define ARM_SMALL_DESCEND_T      5.00f      /* 4.0->5.0: 放慢, 降低所需力矩 -> 不卡 */
#define ARM_SMALL_LIFT_T        1.50f   /* 只转 q1 抬起耗时 */
#define ARM_SMALL_BACK_T         4.00f      /* 3.0->4.0 */
/* ★ 不需要显式停顿: 小箱子现在也是**两段独立轨迹**(POST->抓取位, 抓取位->POST),
   每段五次曲线两端速度都归零 -> 底部自然停一下, 和大箱子完全一样. */
#define ARM_SMALL_PICK_HOLD_MS   0u
#define ARM_SMALL_SPEED_SCALE    4.30f     /* 小箱子极限稳态甜点档 */
#define ARM_SMALL_JOINT_VMAX     3.15f     /* 小箱子关节空间单轴额定角速度 [rad/s] (误差压至 <17°) */
#define ARM_SMALL_T_MIN_S        0.40f
#define ARM_SMALL_T_MAX_S        1.10f     /* 小箱子单段最大时长 [s] */
#define ARM_SMALL_LIFT_DQ1       0.450f     /* 抬起量: 二次贝塞尔峰值约为控制点的一半, 0.45 -> 实际抬 ~34mm */
#define ARM_SMALL_LIFT_T_S       2.00f      /* 1.5->2.0 */
#define ARM_SMALL_DESCEND_T_S    5.00f      /* 2.2->5.0: J2 要转 2rad, 放慢后电机才跟得上 */
#define ARM_SMALL_PRELIFT_M      0.008f
#define ARM_SMALL_PRELIFT_T_S    0.80f
#define ARM_SMALL_T_DEFAULT        2.40f     /* 小箱子每段时长: 比自动值(1.42s)慢一倍, 跟随误差小 */
#define ARM_SMALL_PICK_H          0.10f     /* TODO: 小箱子的控制点抬高 [m]    (大箱子 = 0.10) */
#define ARM_SMALL_PICK_PRESS      0.0000f     /* 小箱子取消下压: 直接到位, 不多走也不回弹 */

/* ---- 下面是小箱子的抓取位(两个关节角, 待标定) ---- */
#define ARM_SMALL_PICK_Q1        (-0.8823f) /* 2026-12-20 新标定小箱子抓取位: -50.55 deg, ee=(0.2812,-0.4050) */
#define ARM_SMALL_PICK_Q2        (-0.2770f) /* 2026-12-20 新标定小箱子抓取位: -15.87 deg */
#define ARM_SMALL_PLACE_Q1       (0.3250f)  /* 原小箱子放下位(保持不变): ee=(199,48) */
#define ARM_SMALL_PLACE_Q2       (0.1266f)  /* 原小箱子放下位(保持不变) */
/* 底座回位: 两种箱子**相同**，共用 ARM_BASE_X_POST_M (8 mm) */

/* 动作顺序：
 *   大箱子: 底座先伸出 -> 机械臂下探(见相位 20)
 *   小箱子: **机械臂先运动到位 -> 底座再动**(=1)
 */
#define ARM_SMALL_ARM_FIRST      0u   /* 0 = 底座先伸出(同大箱子, 已验证); 1 = 臂先座后 */

/* ---- 小箱子的轨迹规划(贝塞尔 + 弧长 S 曲线) ----
 * 几何: 一条二次贝塞尔曲线, 从抓取后位下去穿过吸取点再回到抓取后位;
 * 时间: **对整条路径做弧长参数化 + 五次 S 曲线速度**, 所以
 *       在吸取点速度不为 0 -> 不会“到底停一下再抬”.
 * 对照: 大箱子仍用原来的"两段独立曲线", 一行不改. */
#define ARM_SMALL_VPLAN_ENABLE   0u   /* 0 = 小箱子用和大箱子完全相同的两段式机制(已验证); 1 = 用我写的弧长规划(尚未验证) */
#define ARM_SMALL_VPLAN_N        65u      /* 弧长表采样点数 */
#define ARM_SMALL_VPLAN_SPEED    0.20f    /* 额定末端速度 m/s(与大箱子一致) */

#define ARM_PICK_Q1_DEFAULT      (-0.3683f) /* 抓取位 PICK: -21.10 deg, ee=(0.3873, -0.2599) m */
#define ARM_PICK_Q2_DEFAULT      (-0.7761f) /* -44.47 deg */

/* 大箱子第 2 层放下位(2026-12-20 实车示教): 其它流程/速度/落稳喷气完全同地面放下, 仅放下位姿不同 */
#define ARM_BIG_PLACE_L2_Q1       (0.7569f)  /* +43.37 deg, ee=(0.3144, +0.1061) m, q1+q2=-65.95 deg */
#define ARM_BIG_PLACE_L2_Q2       (-1.9078f) /* -109.31 deg */
#define ARM_BIG_PLACE_L2_BASE_X_M 0.2205f    /* 相对车尾零点: POST(8.0mm) + 实测212.5mm */

/* 配合底座 X 轴(M3, via MSG_TOPIC_GANTRY_CMD)联动目标 [m] */
#define ARM_BASE_X_INIT_M        0.0080f   /* 初始位: 车尾让 8 mm, 别停在极限上(会一直顶) */
/* 实测: 底座从车尾零点最多走到 264 mm(灵足 ±12.57 rad 协议限幅), 289 mm 出去会被钳住.
   抓取位改到实际可达的 264 mm。 */
#define ARM_BASE_X_PICK_M        0.2400f   /* 0.264 -> 0.240: RS-05 限幅 ±12rad 实际只能到 243mm, 264 永远到不了 */
#define ARM_BASE_X_POST_M        0.0080f   /* 抓取后回车尾也让 8 mm, 同上 */
/* 机械臂抬到 POST 进入 HOLD 后, 再等这么久才让底座回缩(先让臂和箱子稳住) */
/* 机械臂抬到 POST 后底座立即回缩(不再等待): 用户要求动作连贯.
   底座现在是 S 曲线 + 100 Hz 发帧, 起步冲击已经很小; 若仍看到臂被带得晃,
   把这个值改成 100~300 即可重新插入一段缓冲。 */
#define ARM_BASE_RETRACT_DELAY_MS 0u      /* 机械臂抬升末段已提前启动底座回缩, 到达后零停顿衔接 */
#define ARM_BASE_ARRIVE_M         0.095f  /* 底座距目标 < 95mm(~0.18s 收尾期)即平滑启动臂下探, 消除座停→臂动割裂感 */
#define ARM_PLACE_BASE_WAIT_MS    4000u    /* 兜底超时: 到位信号一直没来也要开始下探 */

/* ---- 遥控器双拨杆一键抓/放 ----
   约定(与上楼梯/龙门架一致): 左拨杆 = Switch[1], 右拨杆 = Switch[0]; 上=1 中=2 下=3;
   组合写作 (左, 右)。已占用: 楼梯 (2,2)/(1,1), 龙门架 (3,1)/(3,2)。
   本模块用:
       (1,2) 左上 + 右中, 按住 800 ms  => 抓取
       (1,3) 左上 + 右下, 按住 800 ms  => 放下
   离开组合才允许再次触发。 */
#define ARM_RC_COMBO_ENABLE       1u
/* 1 = 上电两台电机都在线后, 自动标定 + 进 JOINT 锁住当前姿态.
   不开的话必须先用 SWD 发 SET_CALIBRATED/SET_MODE, 否则遥控组合
   永远不会生效(它要求 s_enabled && s_calibrated). */
#define ARM_AUTO_ENABLE_AT_BOOT   1u
#define ARM_RC_HOLD_MS            800u
/* 1 = 上电/使能后必须先把拨杆移出组合位一次, 才允许触发.
   否则拨杆停在组合位上时, 一使能就会立刻反复抓/放(实测过). */
#define ARM_RC_ARM_NEED_CLEAR     1u
#define ARM_RC_GRASP_L            1u    /* 抓取: 左拨杆 */
#define ARM_RC_GRASP_R            2u    /* 抓取: 右拨杆 */
#define ARM_RC_PLACE_L            1u    /* 放下: 左拨杆 */
#define ARM_RC_PLACE_R            3u    /* 放下: 右拨杆 */

/* ---- 小箱子的两组组合(与大箱子/ 龙门架/ 楼梯都不冲突) ---- */
#define ARM_RC_SGRASP_L           2u    /* 小箱抓取: 左中 */
#define ARM_RC_SGRASP_R           1u    /* 小箱抓取: 右上 */
#define ARM_RC_SPLACE_L           2u    /* 小箱放下: 左中 */
#define ARM_RC_SPLACE_R           3u    /* 小箱放下: 右下 */

#define ARM_PAYLOAD_MP_DEFAULT   0.0f
#define ARM_PAYLOAD_LP_DEFAULT   0.147f   /* = L2: the grasped object sits at the end effector */

/* Bezier primitives: end-effector speed / time bounds */
#define ARM_BZ_SPEED_DEFAULT     0.55f
/* lower bound of a Bezier's duration: it used to be 0.8 s, which silently
   overrode any shorter explicit T (the 0.5 s phases could never happen) */
#define ARM_BZ_TMIN              0.25f
#define ARM_BZ_TMAX              8.0f
#define ARM_HOLD_VMAX            0.10f

/* vacuum (pneumatic) output: PE3 经 relay_task (RELAY_OUT_PE13->GPIO_PIN_3) 驱动机械臂吸盘继电器 */
#define ARM_VACUUM_PIN_ENABLE    1
/* 1 = 同步 PE2(喷气) 继电器(suck_io 模块) */
#define ARM_SUCK_SYNC_ENABLE     1
#define ARM_VACUUM_GPIO_PORT     GPIOE
#define ARM_VACUUM_GPIO_PIN      GPIO_PIN_3
#define ARM_VACUUM_ACTIVE_HIGH   1

/* states */
#define ARM_STATE_OFF            0u
#define ARM_STATE_INIT           1u
#define ARM_STATE_DAMP           2u
#define ARM_STATE_JOINT          3u
#define ARM_STATE_CART           4u
#define ARM_STATE_FAULT          6u
#define ARM_STATE_TORQUE         7u
#define ARM_STATE_HOLD           8u
#define ARM_STATE_BEZIER         9u

/* requested modes (0x5C / SWD commands) */
#define ARM_MODE_OFF             0u
#define ARM_MODE_DAMP            1u
#define ARM_MODE_JOINT           2u
#define ARM_MODE_CART            3u
#define ARM_MODE_CALIB           4u
#define ARM_MODE_TORQUE          5u
#define ARM_MODE_HOLD            6u
#define ARM_MODE_BEZIER          7u

/* fault codes */
#define ARM_FAULT_NONE           0u
#define ARM_FAULT_M1_OFFLINE     1u
#define ARM_FAULT_M2_OFFLINE     2u
#define ARM_FAULT_M1_ERROR       3u
#define ARM_FAULT_M2_ERROR       4u
#define ARM_FAULT_M1_OVERTEMP    5u
#define ARM_FAULT_M2_OVERTEMP    6u
#define ARM_FAULT_M1_FOLLOW      7u
#define ARM_FAULT_M2_FOLLOW      8u
#define ARM_FAULT_M1_LIMIT       9u
#define ARM_FAULT_M2_LIMIT       10u
#define ARM_FAULT_IK             11u
#define ARM_FAULT_CALIB          12u
#define ARM_FAULT_ESTOP          13u
#define ARM_FAULT_NOT_CALIB      14u
#define ARM_FAULT_M1_STALL       15u
#define ARM_FAULT_M2_STALL       16u
#define ARM_FAULT_CMD_OVERFLOW   17u

/* status snapshot (little endian, floats are f32) */
typedef struct
{
    uint8_t  state;
    uint8_t  mode;
    uint8_t  flags;      /* bit0 j1 online, bit1 j2 online, bit2 enabled, bit3 calibrated,
                            bit4 moving, bit5 temp warn, bit6 ik clamped, bit7 estop */
    uint8_t  fault;

    float    q1, q2, dq1, dq2;
    float    tau1, tau2;
    float    q1_ref, q2_ref;
    float    p1, p2;

    float    x, y, phi;
    float    rx, ry, rz;

    float    L1, L2;
    float    q1_min, q1_max, q2_min, q2_max;

    float    temp1, temp2;
    float    tau1_cmd, tau2_cmd;

    uint32_t uptime_ms;

    float    tx, ty;
    float    ik_q1, ik_q2;

    float    ga, gb;
    uint8_t  flags2;     /* bit0 dir1<0, bit1 dir2<0, bit3 gravity on, bit5 cart, bit6 j3 on */
    uint8_t  reserved1[3];

    float    q1_offset, q2_offset;

    float    pick_x, pick_y;   /* suction point   (end-effector, {A}) */
    float    lift_x, lift_y;   /* post-grasp point */
    float    q3, tau3;         /* RS-05 end-effector roll */
} Arm_Status_t;

/* ---------------- lifecycle ---------------- */
bool Arm_Init(void);
void Arm_Task(void);
void Arm_Get_Status(Arm_Status_t *__out);

/* ---------------- command interface (queued, executed in Arm_Task) ------- */
void Arm_Set_Mode(uint8_t __mode);
void Arm_Set_Joint(float __q1, float __q2);
void Arm_Set_Cart(float __x, float __y, int8_t __elbow);
void Arm_Set_Gains(float __kp1, float __kd1, float __kp2, float __kd2);
void Arm_Set_Limits(float __q1_min, float __q1_max, float __q2_min, float __q2_max);
void Arm_Set_Links(float __l1, float __l2);
void Arm_Set_Gravity(float __ga_c, float __ga_s, float __gb_c, float __gb_s,
                     float __gc1, float __gc2);
/* grasp -> lift: the CURRENT pose is taken as the suction point, the vacuum is
   switched on after __dwell_ms, then a quadratic Bezier climbs to the initial
   pose (captured when the arm was enabled, or taught with SET_HOME).
   __h = vertical rise of the Bezier control point [m] (start tangent is vertical)
   __speed = path speed [m/s], __T = explicit duration [s] (0 = derive from speed) */
void Arm_Grasp_Lift(float __h, float __dwell_ms, float __speed, float __T);

/* Diagnostic: 1 = park J1 at its current angle and let only J2 follow the
   planned trajectory; 0 = normal 2-axis motion. */
void Arm_Set_Q1_Lock(uint8_t __en);
/* Mirror diagnostic: 1 = park J2 and let only J1 follow the trajectory. */
void Arm_Set_Q2_Lock(uint8_t __en);

/* CURVE PLANNER -- the minimal interface: start point, end point, duration.
 *
 *   __sx,__sy : start of the end effector [m]; pass 0,0 to mean "where it is
 *               now".  A start that is more than 20 mm away from the measured
 *               pose is ignored (the reference must never jump).
 *   __ex,__ey : end of the end effector [m]
 *   __T       : motion time [s]; 0 = derive it from the chord and the default
 *               path speed
 *   __h       : bulb of the quadratic Bezier control point above the chord [m];
 *               0 = straight line
 *
 * Joint angles come from the analytic IK, joint rates from differencing that
 * reference, and the feed-forward from the gravity / rigid-body / friction
 * model, so the motor law stays T = t_ff + kp(angle-angle_last) + kd(w-w_last). */
void Arm_Plan_Move(float __sx, float __sy, float __ex, float __ey, float __T, float __h);

/* ONE FULL GRASP CYCLE (the sequence the task needs):
      initial state -> (Bezier) pick pose -> dwell + suction -> (Bezier) post-grasp
   The move to the initial state is done in joint space, the rest in Cartesian
   Bezier curves.  __h = control-point rise [m], __dwell_ms = suction dwell,
   __speed = path speed [m/s], __T = explicit duration [s] (0 = derive). */
void Arm_Cycle_Grasp(float __h, float __dwell_ms, float __speed, float __T);

/**
 * @brief 放下序列(37): 底座先移到抓取位 -> 机械臂下放(保持吸取) -> 到底切"喷气"(继电器断开)
 *        -> 机械臂抬起(继续喷气) -> 抬到位后继电器停止、底座回位 -> HOLD
 * @param __dwell_ms 到底后停留多久再开始抬(<=0 用默认)
 * @param __speed    贝塞尔末端速度(<=0 用默认)
 * @param __T        每段时长 s(<=0 用 ARM_CYCLE_T_S)
 */
void Arm_Cycle_Place(float __dwell_ms, float __speed, float __T);

/**
 * @brief 大箱子第 2 层放下序列(41): 流程与 Arm_Cycle_Place 完全相同, 仅放下位改为第 2 层
 */
void Arm_Cycle_Place_L2(float __dwell_ms, float __speed, float __T);

/**
 * @brief 【抓取方式 B：小箱子】初始位与抓取后位同 BIG，只有抓取位不同
 * @note 独立实现，不共享 BIG 的任何一行逻辑
 */
void Arm_Cycle_Grasp_Small(float __h, float __dwell_ms, float __speed, float __T);

/** @brief 【抓取方式 B：小箱子】放下：机械臂先到位，底座再动 */
void Arm_Cycle_Place_Small(float __dwell_ms, float __speed, float __T);

/* drive back to the taught initial state (joint space: that pose is at the
   stretch limit, a Cartesian path into it is rejected by the reach check) */
void Arm_Go_Init(void);

/* harness stiffness: tau1 += k1*q1, tau2 += k2*q2 ; (0,0) = plain 6-parameter model */
void Arm_Set_Stiff(float __k1, float __k2);
void Arm_Set_Zero(float __p1_zero, float __p2_zero);
void Arm_Set_Q_Offset(float __q1_off, float __q2_off);
void Arm_Set_Dir(int8_t __dir1, int8_t __dir2);
void Arm_Set_Calibrated(uint8_t __yes);
void Arm_Emergency_Stop(void);
void Arm_Clear_Fault(void);
void Arm_Set_Torque(float __tau1, float __tau2);
void Arm_Set_Traj(float __vmax, float __amax);
void Arm_Set_Tau_Limit(float __tau_limit);
void Arm_Set_Dyn(float __enable);
void Arm_Set_Payload(float __mp, float __lp, float __phi1, float __phi2);
void Arm_Set_Hold(void);
void Arm_Set_Lift(float __dz);
void Arm_Set_Vacuum(uint8_t __on);
/* SET_PICK(gx, gy, h, dwell_ms, press_m, speed_mps) */
void Arm_Set_Pick(float __gx, float __gy, float __h, float __dwell_ms,
                  float __press, float __speed);
/* SET_GO(gx, gy, h, speed_mps, T_seconds) ; T<=0 => derive from speed */
void Arm_Set_Go(float __gx, float __gy, float __h, float __speed, float __T);
void Arm_Set_J3(float __q3);          /* RS-05 end-effector roll target [rad] */

bool  Arm_Is_Calibrated(void);
bool  Arm_Is_Online(void);

#ifdef __cplusplus
}
#endif

#endif /* ARM_TASK_H */

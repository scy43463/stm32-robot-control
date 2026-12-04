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
#define ARM_PZERO1_DEFAULT       0.460f
#define ARM_PZERO2_DEFAULT       4.396f
#define ARM_ZERO_FIXED           1     /* 1 = use the constants above (survive reboot) */

/* joint soft limits [rad].
 * Measured travel: q1 can be walked from the vertical stop (1.57) forward to
 * 0.59 and beyond; q2 is free upward from ~0.00 (a hard stop sits just below
 * q2 = 0) and was walked to 0.90+.  Limits stay a little inside that:
 *   q1 [0.05, 1.56]  -- 1.57 is the mechanical stop, never command it
 *   q2 [-0.10, 1.30] -- the upper end is not yet measured, widen after probing */
#define ARM_Q1_MIN_DEFAULT       0.05f
#define ARM_Q1_MAX_DEFAULT       1.580f   /* the taught initial pose sits at 1.574 (against the vertical stop) */
#define ARM_Q2_MIN_DEFAULT       0.00f   /* real mechanical stop */
#define ARM_Q2_MAX_DEFAULT       3.20f

/* MIT gains.
 * kp/kd measured on this bench 2026-11-23 with the identified model:
 *   kp=80, kd=2 -> mean |hold error| 0.0069 rad, kp=150, kd=3 -> 0.0044 rad,
 *   both with std ~1e-4 rad over 2 s (no hunting), so 150/3 is the default.
 * Why not higher: >200 starts to amplify the 6014's coarse speed feedback
 * (kd * measured velocity noise) and the arm buzzes. */
#define ARM_KP1_DEFAULT          120.0f   /* 300 excited a 14 Hz structural mode */
#define ARM_KD1_DEFAULT          2.50f
#define ARM_KP2_DEFAULT          120.0f
#define ARM_KD2_DEFAULT          2.50f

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
#define ARM_DAMP_KP2             10.0f   /* J2: soft (this is motor ID 2) */
#define ARM_DAMP_KD2             0.30f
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
#define ARM_JOINT_VMAX_DEFAULT   0.60f
#define ARM_JOINT_AMAX_DEFAULT   2.00f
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
#define ARM_TAU_LIMIT_DEFAULT    12.0f
#define ARM_TEMP_WARN_C          65.0f
#define ARM_TEMP_FAULT_C         80.0f
#define ARM_FOLLOW_ERR_RAD       0.35f
#define ARM_FOLLOW_MS            400u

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
#define ARM_GRAV_GAC_DEFAULT     5.08891f
#define ARM_GRAV_GAS_DEFAULT     0.54998f
#define ARM_GRAV_GBC_DEFAULT    (-0.82410f)
#define ARM_GRAV_GBS_DEFAULT    (-0.40497f)
#define ARM_GRAV_GC1_DEFAULT     0.17205f
#define ARM_GRAV_GC2_DEFAULT    (-0.01861f)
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
#define ARM_INIT_Q1_DEFAULT      1.57437f
#define ARM_INIT_Q2_DEFAULT      0.00346f

/* Taught "after grasping" pose, recorded 2026-11-24 20:1x:
 * q1=87.84 deg, q2=68.61 deg -> end effector (-121.6, +408.5) mm, r=426 mm.
 * The grasp sequence lifts from the pick pose to this one and holds it. */
#define ARM_HOME_FIXED           1
#define ARM_HOME_Q1_DEFAULT      1.25776f
#define ARM_HOME_Q2_DEFAULT      1.41632f

#define ARM_PICK_FIXED           1
/* keep this much clearance from the stretch limit when pre-checking a path [m] */
/* tuned grasp timing: 0.4 s descent, 0.3 s dwell, 0.4 s lift */
/* path duration per leg.  0.40 s gave 4.56 rad/s at the joints (552 rpm at the
   motor); 0.60 s is exactly 2/3 of that speed -> ~3.0 rad/s (368 rpm). */
/* 0.60 -> 0.90 s: another 1/3 slower (speed x 2/3 again, 4/9 of the
   original 0.40 s setting -> ~2.0 rad/s at the joints, ~245 rpm). */
#define ARM_CYCLE_T_S            0.90f
#define ARM_CYCLE_DWELL_MS       300

/* extra travel past the taught pick pose, straight down (-Z), done inside the
   same approach curve (no separate slow pressing stage) */
#define ARM_PICK_PRESS_DEFAULT   0.010f
#define ARM_REACH_MARGIN         0.005f   /* only guard the curve interior; the taught pick point itself is at 98% of the reach */
#define ARM_PICK_Q1_DEFAULT      0.61671f
#define ARM_PICK_Q2_DEFAULT      0.46541f

#define ARM_PAYLOAD_MP_DEFAULT   0.0f
#define ARM_PAYLOAD_LP_DEFAULT   0.147f   /* = L2: the grasped object sits at the end effector */

/* Bezier primitives: end-effector speed / time bounds */
#define ARM_BZ_SPEED_DEFAULT     0.15f
/* lower bound of a Bezier's duration: it used to be 0.8 s, which silently
   overrode any shorter explicit T (the 0.5 s phases could never happen) */
#define ARM_BZ_TMIN              0.30f
#define ARM_BZ_TMAX              8.0f
#define ARM_HOLD_VMAX            0.10f

/* vacuum (pneumatic) output; 0 = placeholder (flag only) */
#define ARM_VACUUM_PIN_ENABLE    0
#define ARM_VACUUM_GPIO_PORT     GPIOC
#define ARM_VACUUM_GPIO_PIN      GPIO_PIN_0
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

#ifndef CORE_BALANCE_MOUNT_H
#define CORE_BALANCE_MOUNT_H

#include "core_types.h"
#include "core_kin.h"

/* ============================================================================
 * Engine Mechanical Balance (1x/2x Balancer Shafts), Dynamic CG & 6-DOF Mounts
 * Zero heap allocations, strict C99 IEEE-754 deterministic.
 *
 * Canonical Engine Frame:
 *   +X : Lateral right
 *   +Y : Inline cylinder bore axis up
 *   +Z : Crankshaft axial (front -> rear)
 *   Rotations: roll_z (about +Z), pitch_x (about +X), yaw_y (about +Y)
 * ============================================================================ */

#define BM_MAX_MOUNTS 4

typedef enum {
    BAL_MODE_NONE      = 0,  /* Inherently balanced (I6, cross-plane V8) or none     */
    BAL_MODE_2X_TWIN   = 1,  /* Twin counter-rotating 2x Lanchester shafts (I4)      */
    BAL_MODE_1X_COUPLE = 2,  /* Single 1x counter-rotating rocking-couple shaft      */
    BAL_MODE_1X_FORCE  = 3   /* Single 1x counter-rotating primary-force shaft (1CYL)*/
} BalancerMode;

typedef struct {
    BalancerMode mode;
    int          enabled;          /* 1 = installed & active, 0 = disabled/deleted   */
    int          fault_belt_broken;/* 1 = balance belt/chain snapped (omega_bal -> 0)*/
    int          _pad0;

    double       speed_ratio;      /* 2.0 (Lanchester) or 1.0 (1x shaft)             */
    double       mr_per_weight;    /* kg*m, mass-radius per eccentric weight         */
    double       phase_base_rad;   /* rad, nominal counter-phase angle at theta=0    */
    double       phase_err_rad;    /* rad, timing fault (e.g. pi = 180 deg out!)     */

    /* Shaft centerline positions in Engine Frame [m] */
    double       shaft_L_x, shaft_L_y;
    double       shaft_R_x, shaft_R_y;
    double       z_arm_m;          /* m, half-span of couple weights (+z_arm, -z_arm)*/
    double       z_mid_m;          /* m, axial midpoint of engine                    */
    double       drag_coeff_Nms;   /* N*m*s/rad, parasitic bearing/chain drag        */
    double       cw_couple_mr;     /* kg*m, +1x crank CW couple weight (if n_cw==0)  */
    double       cw_couple_phase;  /* rad, +1x crank CW couple phase                 */
    double       cw_force_mr;      /* kg*m, +1x crank CW force weight (if n_cw==0)   */
    double       cw_force_phase;   /* rad, +1x crank CW force phase                  */
} BalancerCfg;

typedef struct {
    double x, y, z;                /* m, mount position in Engine Frame              */
    double kx, ky, kz;             /* N/m, triaxial elastomer stiffness              */
    double cx, cy, cz;             /* N*s/m, triaxial viscous damping                */
    double health;                 /* [0.1..1.0], 1.0=intact, ~0.18=torn mount       */
    double _pad0;
} EngineMountPoint;

typedef struct {
    BalancerCfg      bal;

    /* Static mass & inertia properties (Engine Frame) */
    double           m_static_kg;      /* kg, block + head + manifolds + accessories */
    double           m_total_kg;       /* kg, static + reciprocating + rotating      */
    double           cg0_x, cg0_y, cg0_z; /* m, static structure CG                  */
    double           I_xx, I_yy, I_zz; /* kg*m^2, principal inertia about CG         */

    int              n_mounts;
    int              fault_mount_torn; /* 1 = Front-Right mount torn (asymmetric!)   */
    EngineMountPoint mounts[BM_MAX_MOUNTS];
} BalanceMountCfg;

typedef struct {
    /* Balancer shaft instantaneous angles & drag */
    double theta_bal_L;            /* rad, Shaft L angle (for 3D GLB BALANCER_L)     */
    double theta_bal_R;            /* rad, Shaft R angle (for 3D GLB BALANCER_R)     */
    double tau_bal_drag_Nm;        /* N*m, parasitic drag reflected to crankshaft    */

    /* Balancer force & moment contributions (Engine Frame) */
    double F_bal_x, F_bal_y;       /* N                                              */
    double M_bal_x, M_bal_y, M_bal_z; /* N*m (about origin)                          */

    /* Unbalanced vs. Net (post-balancer) forces & moments */
    double F_raw_x, F_raw_y;       /* N, F1 + F2 before balancer                     */
    double F_net_x, F_net_y;       /* N, F1 + F2 + F_bal                             */
    double M_raw_x, M_raw_y;       /* N*m, M1 + M2 before balancer                   */
    double M_net_x, M_net_y, M_net_z; /* N*m, net moments about instantaneous CG     */

    /* Instantaneous Dynamic Center of Gravity (Engine Frame) */
    double cg_x, cg_y, cg_z;       /* m                                              */
    double dcg_x, dcg_y, dcg_z;    /* m, shift relative to mean/static CG            */

    /* 6-DOF Rigid-Body Mount State (CG displacement & Euler small-angles) */
    double disp_x, disp_y, disp_z; /* m                                              */
    double vel_x,  vel_y,  vel_z;  /* m/s                                            */
    double roll_z, pitch_x, yaw_y; /* rad                                            */
    double w_roll, w_pitch, w_yaw; /* rad/s                                          */

    /* Linear accelerations & smoothed diagnostic vibration RMS */
    double acc_x, acc_y, acc_z;    /* m/s^2                                          */
    double vib_rms_ms2;            /* m/s^2, smoothed 3-axis rigid-body accel RMS    */
    double vib_rms_sq_ema;         /* (m/s^2)^2, internal EMA accumulator            */
} BalanceMountState;

/* Initialize balancer geometry, static CG, inertia tensor & 4 mounts from CrankConfig. */
void core_bm_init(BalanceMountCfg *cfg, BalanceMountState *st,
                  const CrankConfig *crank_cfg, double m_static_kg);

/* Reset dynamic mount displacements/velocities without changing configuration. */
void core_bm_reset(const BalanceMountCfg *cfg, BalanceMountState *st);

/* Evaluate instantaneous balancer forces, Dynamic CG, and step 6-DOF mount solver.
 * tau_crank_react_Nm: net torque delivered to crank (gas + inertia) whose opposite
 *                     rolls the engine block about +Z. */
void core_bm_step(const BalanceMountCfg *cfg, BalanceMountState *st,
                  const CrankConfig *crank_cfg, const CrankState *crank_st,
                  double tau_crank_react_Nm, double dt_s);

#endif /* CORE_BALANCE_MOUNT_H */

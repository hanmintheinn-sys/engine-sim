#ifndef CORE_KIN_H
#define CORE_KIN_H

#include "core_types.h"
#include "core_valve_kin.h"

/* ============================================================================
 * Workstream C — Kinematics, Multi-Cylinder Dynamics & 3D Pose (SPEC §6)
 * ============================================================================ */

#define KIN_MAX_CYL   16
#define KIN_MAX_PINS  16
#define KIN_MAX_CW    16
#define POSE_STRIDE    8

typedef enum {
    LAYOUT_1CYL = 0, LAYOUT_I2, LAYOUT_V2, LAYOUT_I3, LAYOUT_I4,
    LAYOUT_V4, LAYOUT_I5, LAYOUT_I6, LAYOUT_V6, LAYOUT_V8
} EngineLayout;

typedef struct {
    double       B, S, l, r, A_p;          /* m, m^2                              */
    double       e_pin;                    /* m, wrist-pin offset                 */
    double       theta_tdc, theta_bdc;     /* rad, shifted extrema if e_pin != 0  */
    double       s_tdc, s_bdc, S_eff;      /* m                                   */
    double       V_d, V_c, cr;             /* m^3, -                              */
    double       m_piston, m_rod, rod_com; /* kg, -, l_c/l                        */
    double       m_recip, m_rot;           /* kg, dynamically equivalent masses   */
    double       J_crank, J_rot;           /* kg*m^2                              */
    EngineLayout layout;
    int          n_cyl;
    int          n_pins;
    int          n_strokes;                /* 4 (default) or 2                    */
    int          n_cw;
    int          _pad0;
    double       bank_angle[KIN_MAX_CYL];  /* rad                                 */
    double       pin_phase[KIN_MAX_CYL];   /* rad                                 */
    double       fire_offset[KIN_MAX_CYL]; /* rad in [0, 2*pi*n_strokes)          */
    double       z_pos[KIN_MAX_CYL];       /* m                                   */
    int          pin_id[KIN_MAX_CYL];      /* shared crankpin index               */
    double       cw_mr[KIN_MAX_CW];        /* kg*m                                */
    double       cw_phase[KIN_MAX_CW];     /* rad                                 */
    double       cw_z[KIN_MAX_CW];         /* m                                   */
} CrankConfig;

typedef struct {
    double theta_cyl, s, ds_dth, d2s_dth2; /* rad, m, m/rad, m/rad^2              */
    double phi, dphi_dth, d2phi_dth2;      /* rad, -, -                           */
    double V, dV_dth;                      /* m^3, m^3/rad                        */
    double tau_gas, tau_inertia;           /* N*m                                 */
    double F_rod, F_side;                  /* N                                   */
    double F_pin_gx, F_pin_gy;             /* N, global engine (X, Y)             */
    double F_pin_rad, F_pin_tan;           /* N, local crankpin frame             */
    double lift_in, dL_in, d2L_in;         /* m, m/rad, m/rad^2                   */
    double lift_ex, dL_ex, d2L_ex;         /* m, m/rad, m/rad^2                   */
    double F_contact_in, F_contact_ex;     /* N                                   */
    double ptv_clear_in, ptv_clear_ex;     /* m                                   */
    unsigned int flags;
    int    _pad0;
} CylinderKin;

typedef struct {
    /* --- integrated state (adjacent & 8-byte aligned) --- */
    double theta;                          /* rad, master crank angle             */
    double omega;                          /* rad/s, crank angular velocity       */
    double alpha;                          /* rad/s^2, d(omega)/dt                */
    double J_eff, dJ_dth;                  /* kg*m^2, kg*m^2/rad                  */
    double tau_gas_total, tau_inertia_total;
    double tau_fric, tau_acc, tau_load, tau_starter;
    double F_pin_sum_x[KIN_MAX_PINS];      /* N, vector sum on shared pin         */
    double F_pin_sum_y[KIN_MAX_PINS];      /* N                                   */
    double F1_x, F1_y, F2_x, F2_y;         /* N, shaking forces                   */
    double M1_x, M1_y, M2_x, M2_y;         /* N*m, rocking couples                */
    double t_wall, t_comp, t_sim;          /* s, Neumaier accumulator state       */
    long long n_steps;
    int    starter_engaged;
    unsigned int flags;
    CylinderKin cyl[KIN_MAX_CYL];
} CrankState;

typedef struct {
    double theta_crank;                    /* rad                                 */
    double y_piston;                       /* m                                   */
    double phi_conrod;                     /* rad                                 */
    double lift_in;                        /* m                                   */
    double lift_ex;                        /* m                                   */
    double p_cyl;                          /* Pa                                  */
    double F_pin_x;                        /* N                                   */
    double F_pin_y;                        /* N                                   */
} PoseFrame;

/* Auxiliary load/friction parameter block for crankshaft dynamics (§6.3.2) */
typedef struct {
    double p_atm;              /* Pa                                              */
    double p_max_bar;          /* bar, peak pressure for Chen-Flynn               */
    double fmep_a, fmep_b, fmep_c, fmep_d; /* Chen-Flynn bar-based coefficients   */
    double omega_eps;          /* rad/s, smooth tanh gate                         */
    double tau_stall;          /* N*m, starter stall torque                       */
    double omega_starter_max;  /* rad/s, starter overrunning no-load speed           */
    double tau_acc0, c_acc;    /* N*m, N*m*s/rad accessory drag                   */
    double tau_brake, c_visc;  /* N*m, N*m*s^2/rad^2 dyno brake & viscous load    */
    int    starter_engaged;
    int    _pad0;
} CrankLoadParams;

/* Pressure callback for coupled RK4 stages: returns p_cyl [Pa] for cyl k at
 * crank angle theta_master and simulation time t_eval. */
typedef double (*CoreKinPressureFn)(int cyl_idx,
                                    double theta_master,
                                    double theta_cyc,
                                    double t_eval,
                                    void *user_ctx);

CORE_STATIC_ASSERT(sizeof(PoseFrame) == POSE_STRIDE * sizeof(double), "PoseFrame stride");
CORE_STATIC_ASSERT(sizeof(CrankConfig)      % sizeof(double) == 0, "CrankConfig stride");
CORE_STATIC_ASSERT(sizeof(CylinderKin)      % sizeof(double) == 0, "CylinderKin stride");
CORE_STATIC_ASSERT(sizeof(CrankState)       % sizeof(double) == 0, "CrankState stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(PoseFrame)  == CORE_ALIGNOF(double), "PoseFrame align");
CORE_STATIC_ASSERT(CORE_ALIGNOF(CrankState) == CORE_ALIGNOF(double), "CrankState align");
CORE_STATIC_ASSERT(offsetof(CrankState, omega) - offsetof(CrankState, theta) == sizeof(double),
                   "theta, omega must be adjacent");
CORE_STATIC_ASSERT(offsetof(CrankState, theta) % sizeof(double) == 0, "theta alignment");
CORE_STATIC_ASSERT(offsetof(CrankState, omega) % sizeof(double) == 0, "omega alignment");

/* Build a standard multi-cylinder layout config (1CYL..V8) and validate invariants (§6.2.1). */
int core_kin_init_layout(CrankConfig *cfg,
                         EngineLayout layout,
                         double B, double S, double l, double e_pin, double cr,
                         double m_piston, double m_rod, double rod_com,
                         double J_crank, double bore_pitch, int with_cw);

/* Finalize derived geometry/mass fields and validate assembly + phase invariants. */
int core_kin_validate_config(CrankConfig *cfg);

/* Reset CrankState to initial (theta0, omega0). */
void core_kin_reset_state(CrankState *st, double theta0, double omega0);

/* Exact single-cylinder slider-crank kinematics (§6.1.1). */
void core_kin_eval_slider(const CrankConfig *cfg, double theta_cyl, CylinderKin *out);

/* Evaluate full multi-cylinder kinematics, forces, shared-pin vectors, balance,
 * valvetrain (if vt != NULL), and pose buffer (if pose != NULL). */
void core_kin_eval_state(const CrankConfig *cfg,
                         const ValvetrainParams *vt,
                         const double *p_cyl_arr,
                         double p_atm,
                         double alpha_hint,
                         CrankState *st,
                         PoseFrame *pose_out);

/* Compute external friction/starter/accessory/load torques (§6.3.2). */
double core_kin_starter_torque(const CrankLoadParams *ld, double omega);
double core_kin_fmep_friction_torque(const CrankConfig *cfg,
                                     const CrankLoadParams *ld,
                                     double omega);
double core_kin_accessory_torque(const CrankLoadParams *ld, double omega);
double core_kin_dyno_torque(const CrankLoadParams *ld, double omega);

/* Petroff hydrodynamic journal bearing torque [N*m] and power [W] (§6.3.2). */
void core_kin_petroff_bearing(double mu, double omega, double D, double L, double c,
                              double *T_out, double *P_out);

/* Fixed-step classical RK4 step on (theta, omega) with NO internal omega clamping (§6.3.1). */
void core_kin_step_rk4(const CrankConfig *cfg,
                       const CrankLoadParams *ld,
                       CoreKinPressureFn p_fn,
                       void *user_ctx,
                       double dt_fixed,
                       CrankState *st);

/* Host frame accumulator using Neumaier compensated summation (§6.3.3).
 * Returns number of fixed physics steps executed during this frame. */
int core_kin_step_host_frame(const CrankConfig *cfg,
                             const CrankLoadParams *ld,
                             CoreKinPressureFn p_fn,
                             void *user_ctx,
                             double frame_dt,
                             double dt_fixed,
                             CrankState *st);

/* Compute Phase-2 torsional Gershgorin max frequency [rad/s] and RK4 dt limit [s] (§6.2.3). */
void core_kin_torsional_gershgorin(const double *J_arr,
                                   const double *k_arr,
                                   int n_masses,
                                   double *omega_max_out,
                                   double *dt_rk4_limit_out);


/* ============================================================================
 * Phase 5A — Editable Crankshaft Config (Angles, Journals, Length, Mass)
 * ============================================================================ */
typedef struct {
    double d_main;          /* m, main journal diameter                     */
    double l_main;          /* m, main journal width/length                 */
    double c_main;          /* m, radial bearing clearance (main)           */
    double d_rod;           /* m, crankpin (rod) journal diameter           */
    double l_rod;           /* m, crankpin journal width/length             */
    double c_rod;           /* m, radial bearing clearance (rod)            */
    double crank_length;    /* m, overall crankshaft axial length           */
    double bore_pitch;      /* m, cylinder-to-cylinder axial pitch          */
    double m_main_journal;  /* kg, mass per main journal                    */
    double m_rod_pin;       /* kg, mass per crankpin                        */
    double m_web;           /* kg, mass per crank web/cheek                 */
    double m_cw_each;       /* kg, counterweight mass per throw             */
    double r_cw_com;        /* m, counterweight COM radius                  */
    double rho_steel;       /* kg/m^3, material density (default 7850)      */
    int    n_main_journals; /* typically n_cyl + 1 for inline               */
    int    n_pins;          /* active crankpins                             */
    double pin_angle_deg[KIN_MAX_CYL]; /* editable throw angle [deg]        */
    double cw_angle_deg[KIN_MAX_CW];   /* editable counterweight angle [deg]*/
} CrankEditableCfg;

void core_kin_crank_cfg_default(CrankEditableCfg *ec, const CrankConfig *base);
int  core_kin_apply_crank_cfg(CrankConfig *cfg, const CrankEditableCfg *ec);

#endif /* CORE_KIN_H */

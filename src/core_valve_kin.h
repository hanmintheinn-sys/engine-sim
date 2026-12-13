#ifndef CORE_VALVE_KIN_H
#define CORE_VALVE_KIN_H

#include "core_types.h"

/* ============================================================================
 * Valvetrain C^2 Kinematics & Valve-Float Parameters (SPEC §6.4, §6.6)
 * ============================================================================ */

typedef struct {
    double theta_ivo, dur_in, L_max_in;    /* rad, rad, m                         */
    double theta_evo, dur_ex, L_max_ex;    /* rad, rad, m                         */
    double F_preload, k_s, m_vt;           /* N, N/m, kg                          */
    double recess_clear, cant_angle;       /* m, rad                              */
    double omega_float_in, omega_float_ex; /* rad/s, precomputed analytical limit */
} ValvetrainParams;

CORE_STATIC_ASSERT(sizeof(ValvetrainParams) % sizeof(double) == 0,
                   "ValvetrainParams stride");

/* Initialize and precompute exact cam-nose valve-float speeds (§6.4.2).
 * Returns 0 on success, non-zero (SIM_ERR_CONFIG) on invalid geometry. */
int core_valve_kin_init(ValvetrainParams *vt);

/* Evaluate 6th-order C^2 dwell-rise-dwell polynomial lift and derivatives (§6.4.1). */
void core_valve_kin_eval_lift(double theta_cyc,
                              double theta_open,
                              double dur,
                              double L_max,
                              double *L_out,
                              double *dL_dth_out,
                              double *d2L_dth2_out);

/* Compute analytical critical cam-nose float angular velocity [rad/s] (§6.4.2). */
double core_valve_kin_float_omega(double dur,
                                  double L_max,
                                  double F_preload,
                                  double k_s,
                                  double m_vt);

/* Compute cam-follower contact force [N] and PTV clearance [m] (§6.4.2-§6.4.3). */
double core_valve_kin_contact_force(const ValvetrainParams *vt,
                                    double lift,
                                    double d2L_dth2,
                                    double omega);

double core_valve_kin_ptv_clearance(const ValvetrainParams *vt,
                                    double s_tdc,
                                    double s_piston,
                                    double lift);


/* ============================================================================
 * Phase 5A — Editable Camshaft, Lobe, Follower & Rocker Arm Foundation
 * ============================================================================ */
typedef enum {
    VT_OHV_INBLOCK = 0, /* In-block cam + lifter + pushrod + rocker arm   */
    VT_SOHC        = 1, /* Single overhead cam + rocker/finger follower   */
    VT_DOHC        = 2  /* Dual overhead cam + direct bucket/roller       */
} ValvetrainArchType;

typedef enum {
    FOLLOWER_FLAT   = 0,
    FOLLOWER_ROLLER = 1,
    FOLLOWER_BUCKET = 2
} CamFollowerType;

typedef struct {
    double r_base_m;        /* m, cam lobe base circle radius                 */
    double lobe_lift_m;     /* m, peak lobe lift above base circle            */
    double dur_crank_deg;   /* deg, duration in crank degrees                 */
    double open_crank_deg;  /* deg, nominal opening crank angle               */
    double vvt_phase_deg;   /* deg, VVT cam phaser advance(+) / retard(-)     */
} CamLobeSpec;

typedef struct {
    double ratio;           /* rocker arm ratio (e.g. 1.5-1.7 OHV, 1.0 DOHC)  */
    double m_rocker_kg;     /* kg, effective rocker mass at valve tip         */
    double m_pushrod_kg;    /* kg, pushrod + lifter mass (OHV only)           */
    double m_valve_kg;      /* kg, valve + retainer + 1/3 spring mass         */
} RockerArmSpec;

typedef struct {
    ValvetrainArchType arch;
    CamFollowerType    follower;
    CamLobeSpec        in_lobe;
    CamLobeSpec        ex_lobe;
    RockerArmSpec      in_rocker;
    RockerArmSpec      ex_rocker;
    double             lsa_deg;        /* deg, lobe separation angle          */
    double             F_preload_N;    /* N, valve spring seat preload        */
    double             k_spring_Nm;    /* N/m, valve spring rate              */
    double             recess_clear_m; /* m, piston valve-pocket clearance    */
    double             cant_angle_deg; /* deg, valve inclination angle        */
} ValvetrainEditableCfg;

void   core_valve_kin_cfg_default(ValvetrainEditableCfg *ec, ValvetrainArchType arch);
int    core_valve_kin_apply_cfg(ValvetrainParams *vt, const ValvetrainEditableCfg *ec);
double core_valve_kin_lobe_radius(const CamLobeSpec *lobe, double theta_crank_rad,
                                  double *dR_dth_out, double *d2R_dth2_out);

#endif /* CORE_VALVE_KIN_H */

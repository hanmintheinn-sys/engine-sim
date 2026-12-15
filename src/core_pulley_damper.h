#ifndef CORE_PULLEY_DAMPER_H
#define CORE_PULLEY_DAMPER_H

#include <stdint.h>

typedef struct {
    /* Editable main pulley & harmonic balancer geometry */
    double  hub_od_m;             /* m, inner steel hub outer diameter         */
    double  hub_id_m;             /* m, crank snout bore diameter              */
    double  ring_id_m;            /* m, outer inertia ring inner diameter      */
    double  ring_od_m;            /* m, outer inertia ring outer diameter      */
    double  thickness_m;          /* m, axial pulley thickness                 */
    double  rho_steel;            /* kg/m^3, steel/cast iron density           */
    int32_t n_ribs;               /* serpentine PK belt ribs (e.g. 6)          */
    int32_t fault_delaminated;    /* 1 = rubber bond failed (ring decoupled)   */

    /* Elastomer & crankshaft snout torsional parameters */
    double  k_elastomer_Nm_rad;   /* N*m/rad, elastomer torsional stiffness    */
    double  c_elastomer_Nms_rad;  /* N*m*s/rad, elastomer torsional damping    */
    double  k_crank_snout_Nm_rad; /* N*m/rad, front crank torsional stiffness  */
    double  c_crank_snout_Nms_rad;/* N*m*s/rad, internal crank damping         */

    /* Engine mount vibration parameters */
    double  m_engine_kg;          /* kg, total engine assembly mass            */
    double  k_mount_Nm;           /* N/m, total vertical mount stiffness       */
    double  c_mount_Nsm;          /* N*s/m, total mount damping                */
    int32_t fault_mount_torn;     /* 1 = torn rubber mount (stiffness drops)   */
    int32_t mount_external;       /* 1 = external 6-DOF solver owns mounts     */

    /* Derived properties (computed by core_pulley_validate) */
    double  mass_hub_kg;
    double  mass_ring_kg;
    double  J_hub_kgm2;           /* kg*m^2, hub rotational inertia            */
    double  J_ring_kgm2;          /* kg*m^2, inertia ring rotational inertia   */
    double  f_damper_hz;          /* Hz, tuned absorber natural frequency      */
    double  zeta_damper;          /* -, elastomer damping ratio                */
} PulleyDamperCfg;

typedef struct {
    PulleyDamperCfg cfg;
    /* 2-DOF Torsional state (relative to rigid-body crank rotation) */
    double  theta_snout_rad;      /* rad, crank snout torsional twist          */
    double  omega_snout_rads;     /* rad/s, crank snout twist velocity         */
    double  theta_ring_rad;       /* rad, inertia ring twist angle             */
    double  omega_ring_rads;      /* rad/s, inertia ring twist velocity        */
    double  tau_elastomer_Nm;     /* N*m, instantaneous elastomer torque       */
    double  P_elastomer_W;        /* W, damper hysteresis heat dissipation     */

    /* Engine block mount vibration state */
    double  y_mount_m;            /* m, vertical block displacement            */
    double  v_mount_ms;           /* m/s, vertical block velocity              */
    double  a_mount_ms2;          /* m/s^2, vertical block acceleration        */
} PulleyDamperState;

void core_pulley_init_default(PulleyDamperState *st);
int  core_pulley_validate(PulleyDamperCfg *cfg);
void core_pulley_step(PulleyDamperState *st, double tau_firing_ripple_Nm,
                      double tau_belt_load_Nm, double F_shaking_N, double dt);

#endif /* CORE_PULLEY_DAMPER_H */

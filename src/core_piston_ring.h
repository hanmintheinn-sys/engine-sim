#ifndef CORE_PISTON_RING_H
#define CORE_PISTON_RING_H

#include <stdint.h>

/* ============================================================================
 * Piston, Rings, Liner Wear, Blow-by & Wrist Pin Friction — Strict SI & Sockets
 * (m, m^2, m^3, m/s, kg, kg/s, Pa, Pa*s, K, N, N*m, W, rad/s, s)
 * ============================================================================ */

typedef struct {
    /* Editable piston, ring & pin geometry (SI) */
    double  bore_nom_m;          /* m, nominal bore at 293.15 K (0.086 m)     */
    double  piston_diam_cold_m;  /* m, cold piston skirt OD (0.08594 m)       */
    double  cte_piston_per_K;    /* 1/K, piston alloy CTE (~22e-6 / K)        */
    double  skirt_height_m;      /* m, effective piston skirt height (0.035)  */
    double  ring_height_m;       /* m, compression ring axial face (0.0015)   */
    double  ring_end_gap_m;      /* m, nominal ring end-gap (0.00030 m)       */
    double  ring_tension_N;      /* N, installed radial ring tension (18 N)   */
    double  pin_diam_m;          /* m, wrist pin outer diameter (0.022 m)     */
    double  m_piston_kg;         /* kg, piston + rings mass                   */
    double  m_pin_kg;            /* kg, wrist pin mass                        */
    int32_t n_comp_rings;        /* compression rings count (default 2)       */
    int32_t _pad0;

    /* Wear & Faults */
    double  ring_wear_frac;      /* -, [0, 1] ring face/gap wear state        */
    double  liner_wear_init_m;   /* m, initial radial liner wear              */
    int32_t fault_ring_stuck;    /* 1 = top ring seized in groove (blow-by)   */
    int32_t fault_oil_starved;   /* 1 = dry liner / boundary scuffing         */
} PistonRingCfg;

/* Decoupled Socket Link — Inputs from Cylinder, Crank/Rod, Block & Oil */
typedef struct {
    double  p_cyl_pa;            /* Pa (abs), cylinder gas pressure           */
    double  T_cyl_K;             /* K, cylinder gas temperature               */
    double  p_crankcase_pa;      /* Pa (abs), crankcase pressure (~101325 Pa) */
    double  v_piston_ms;         /* m/s, instantaneous piston velocity        */
    double  F_rod_side_N;        /* N, piston-to-wall side thrust force       */
    double  F_pin_load_N;        /* N, radial load on wrist pin               */
    double  omega_pin_rads;      /* rad/s, con-rod small-end angular speed    */
    double  bore_hot_m;          /* m, hot cylinder bore from Block socket    */
    double  T_piston_K;          /* K, piston crown/skirt temperature         */
    double  mu_oil_Pa_s;         /* Pa*s, oil dynamic viscosity from Oil sock */
    double  oil_film_avail;      /* -, [0, 1] oil supply availability (0=dry) */
} PistonRingSocketIn;

/* Decoupled Socket Link — Outputs back to Crank, Cylinder, Block & Oil */
typedef struct {
    double  clearance_hot_m;     /* m, hot radial piston-to-wall clearance    */
    double  F_ring_fric_N;       /* N, ring-pack friction force magnitude     */
    double  F_skirt_fric_N;      /* N, piston skirt friction force magnitude  */
    double  tau_pin_fric_Nm;     /* N*m, wrist pin friction torque magnitude  */
    double  P_fric_total_W;      /* W, total friction heat to block/oil sock  */
    double  mdot_blowby_kgs;     /* kg/s, gas leakage into crankcase          */
    double  Q_oil_burn_m3s;      /* m^3/s, oil scraped past oil control ring  */
    double  liner_wear_rate_ms;  /* m/s, instantaneous Archard wear rate      */
    double  liner_wear_accum_m;  /* m, cumulative radial liner wear           */
    int32_t seizure_flag;        /* 1 if clearance collapsed or dry scuffing  */
    int32_t _pad0;
} PistonRingSocketOut;

typedef struct {
    PistonRingCfg       cfg;
    double              liner_wear_accum_m;
    PistonRingSocketOut out;
} PistonRingState;

void core_pr_init_default(PistonRingState *st);
void core_pr_step(PistonRingState *st, const PistonRingSocketIn *in, double dt_s);

#endif /* CORE_PISTON_RING_H */

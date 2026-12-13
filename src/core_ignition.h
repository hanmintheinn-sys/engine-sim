#ifndef CORE_IGNITION_H
#define CORE_IGNITION_H

#include <stdint.h>

/* ============================================================================
 * Inductive Ignition System Foundation — Strict SI Units & Decoupled Sockets
 * (H, Ohm, V, A, J, W, s, m, Pa, K)
 * ============================================================================ */

typedef struct {
    /* Primary inductive coil parameters (SI) */
    double  L_pri_H;            /* H, primary inductance (e.g. 0.004 H)       */
    double  R_pri_Ohm;          /* Ohm, primary winding resistance (0.6 Ohm)  */
    double  I_limit_A;          /* A, igniter current limit (e.g. 10.0 A)     */
    double  v_igbt_sat_V;       /* V, igniter IGBT saturation drop (0.4 V)    */

    /* Secondary & spark plug parameters (SI) */
    double  eta_transfer;       /* -, magnetic-to-spark energy eff (~0.65)    */
    double  k_v_sec_V_per_A;    /* V/A, open-circuit secondary V per pri A    */
    double  v_sec_max_V;        /* V, coil insulation ceiling (e.g. 45000 V)  */
    double  plug_gap_m;         /* m, spark plug electrode gap (0.0009 m)     */
    double  v_bd_base_V;        /* V, zero-pressure breakdown intercept       */
    double  k_paschen_VK_Pam;   /* V*K/(Pa*m), Paschen P*d/T slope            */
    double  E_min_ignite_J;     /* J, minimum spark energy to ignite (0.015J) */
    double  P_arc_W;            /* W, average inductive arc power (~50 W)     */

    /* Faults */
    int32_t fault_open_pri;     /* 1 = open primary winding / broken wire     */
    int32_t fault_open_sec;     /* 1 = open HT lead / secondary winding       */
    int32_t fault_plug_fouled;  /* 1 = carbon/oil fouled plug (shunt leak)    */
    int32_t _pad0;
} IgnitionCoilCfg;

/* Decoupled Socket Link — Inputs from Electrical, ECU & Cylinder modules */
typedef struct {
    double  v_bus_V;            /* V, electrical bus supply voltage           */
    double  p_cyl_pa;           /* Pa (abs), cylinder pressure at spark       */
    double  T_cyl_K;            /* K, cylinder gas temperature at spark       */
    int32_t dwell_cmd;          /* 1 = charging coil, 0 = fire on falling edge*/
    int32_t _pad0;
} IgnitionSocketIn;

/* Decoupled Socket Link — Outputs back to Electrical & Combustion modules */
typedef struct {
    double  I_pri_A;            /* A, instantaneous primary coil current      */
    double  E_stored_J;         /* J, stored magnetic energy 0.5 * L * I^2    */
    double  v_sec_avail_V;      /* V, available secondary voltage at fire     */
    double  v_breakdown_V;      /* V, required plug breakdown voltage         */
    double  E_spark_J;          /* J, delivered spark energy on fire event    */
    double  arc_duration_s;     /* s, spark plasma arc duration               */
    int32_t spark_fired;        /* 1 on step where valid spark ignites mix    */
    int32_t misfire_flag;       /* 1 on fire event if breakdown/energy failed */
} IgnitionSocketOut;

typedef struct {
    IgnitionCoilCfg   cfg;
    double            I_pri_A;
    int32_t           prev_dwell;
    int32_t           _pad0;
    IgnitionSocketOut out;
} IgnitionCoilState;

void   core_ign_init_default(IgnitionCoilState *st);
double core_ign_breakdown_V(const IgnitionCoilCfg *c, double p_cyl_pa, double T_cyl_K);
void   core_ign_step(IgnitionCoilState *st, const IgnitionSocketIn *in, double dt_s);

#endif /* CORE_IGNITION_H */

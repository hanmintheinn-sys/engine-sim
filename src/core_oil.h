#ifndef CORE_OIL_H
#define CORE_OIL_H

#include <stdint.h>

typedef enum {
    OIL_SAE_0W20  = 0,
    OIL_SAE_5W30  = 1,
    OIL_SAE_10W40 = 2,
    OIL_SAE_15W50 = 3
} OilSaeGrade;

typedef struct {
    OilSaeGrade grade;
    int32_t     _pad0;
    double      vogel_A;          /* Pa*s, Vogel pre-exponential            */
    double      vogel_B;          /* K, Vogel activation temp               */
    double      vogel_C;          /* K, Vogel reference temp                */
    double      pump_disp_m3_rev; /* m^3/rev, positive-displacement pump    */
    double      pump_vol_eff;     /* -, volumetric efficiency [0.7..0.95]   */
    double      p_relief_pa;      /* Pa, relief valve cracking pressure     */
    double      k_relief;         /* (m^3/s)/Pa, relief valve conductance   */
    double      gallery_c_eq;     /* m^3/s per (Pa / Pa*s), leak geometry   */
    double      m_oil_kg;         /* kg, total sump oil mass                */
    double      cp_oil;           /* J/(kg*K), specific heat (~2000)        */
    double      hA_cooler;        /* W/K, sump/cooler heat rejection        */
    /* Faults (0.0 = healthy) */
    double      fault_starve_frac;/* [0, 1] pickup clog / low oil level     */
    int32_t     fault_relief_open;/* 1 = relief valve stuck open            */
    int32_t     _pad1;
} OilConfig;

typedef struct {
    OilConfig cfg;
    double    T_oil_K;            /* K, sump/gallery oil temperature        */
    double    mu_Pa_s;            /* Pa*s, dynamic viscosity at T_oil_K     */
    double    p_gallery_pa;       /* Pa (gauge), main oil gallery pressure  */
    double    Q_pump_m3s;         /* m^3/s, pump delivery flow              */
    double    Q_relief_m3s;       /* m^3/s, bypassed relief flow            */
    double    Q_gallery_m3s;      /* m^3/s, net flow to bearings/jets       */
} OilSystemState;

void   core_oil_init(OilSystemState *oil, OilSaeGrade grade, double T_init_K);
double core_oil_viscosity(const OilConfig *cfg, double T_K);
void   core_oil_step(OilSystemState *oil, double omega_rad_s,
                     double Q_bearing_leak_m3s, double P_fric_W,
                     double T_coolant_K, double dt);

#endif /* CORE_OIL_H */

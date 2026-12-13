#include "core_oil.h"
#include <math.h>
#include <string.h>

static const double OIL_PI = 3.14159265358979323846;

static double oil_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_oil_init(OilSystemState *oil, OilSaeGrade grade, double T_init_K) {
    if (!oil) return;
    memset(oil, 0, sizeof(*oil));
    oil->cfg.grade = grade;

    /* Calibrated Vogel parameters: mu(T) = A * exp(B / (T - C)) [Pa*s] */
    switch (grade) {
        case OIL_SAE_0W20:
            oil->cfg.vogel_A = 0.000085; oil->cfg.vogel_B = 900.0;  oil->cfg.vogel_C = 165.0; break;
        case OIL_SAE_10W40:
            oil->cfg.vogel_A = 0.000105; oil->cfg.vogel_B = 1020.0; oil->cfg.vogel_C = 162.0; break;
        case OIL_SAE_15W50:
            oil->cfg.vogel_A = 0.000120; oil->cfg.vogel_B = 1080.0; oil->cfg.vogel_C = 160.0; break;
        case OIL_SAE_5W30:
        default:
            oil->cfg.vogel_A = 0.000095; oil->cfg.vogel_B = 960.0;  oil->cfg.vogel_C = 164.0; break;
    }

    oil->cfg.pump_disp_m3_rev = 1.45e-5;  /* 14.5 cc/rev gerotor pump */
    oil->cfg.pump_vol_eff     = 0.88;
    oil->cfg.p_relief_pa      = 4.5e5;    /* 4.5 bar gauge relief     */
    oil->cfg.k_relief         = 2.0e-8;   /* m^3/s per Pa above crack */
    oil->cfg.gallery_c_eq     = 1.4e-11;  /* equivalent gallery geom  */
    oil->cfg.m_oil_kg         = 4.2;
    oil->cfg.cp_oil           = 2050.0;
    oil->cfg.hA_cooler        = 65.0;

    oil->T_oil_K      = (T_init_K > 220.0) ? T_init_K : 363.15;
    oil->mu_Pa_s      = core_oil_viscosity(&oil->cfg, oil->T_oil_K);
    oil->p_gallery_pa = 0.0;
}

double core_oil_viscosity(const OilConfig *cfg, double T_K) {
    if (!cfg) return 0.010;
    double Tc = oil_clamp(T_K, 233.15, 473.15);
    double denom = Tc - cfg->vogel_C;
    if (denom < 20.0) denom = 20.0;
    double mu = cfg->vogel_A * exp(cfg->vogel_B / denom);
    return oil_clamp(mu, 0.0015, 5.0);
}

void core_oil_step(OilSystemState *oil, double omega_rad_s,
                   double Q_bearing_leak_m3s, double P_fric_W,
                   double T_coolant_K, double dt) {
    if (!oil || dt <= 0.0) return;

    oil->mu_Pa_s = core_oil_viscosity(&oil->cfg, oil->T_oil_K);

    double rev_s = fabs(omega_rad_s) / (2.0 * OIL_PI);
    double starve = oil_clamp(oil->cfg.fault_starve_frac, 0.0, 1.0);
    double Q_pump = oil->cfg.pump_vol_eff * oil->cfg.pump_disp_m3_rev * rev_s * (1.0 - starve);
    oil->Q_pump_m3s = Q_pump;

    /* Laminar gallery conductance G = gallery_c_eq / mu */
    double G_gal = oil->cfg.gallery_c_eq / oil->mu_Pa_s;
    if (oil->cfg.fault_relief_open) {
        G_gal += oil->cfg.k_relief;
    }

    double Q_net = Q_pump - (Q_bearing_leak_m3s > 0.0 ? 0.1 * Q_bearing_leak_m3s : 0.0);
    if (Q_net < 0.0) Q_net = 0.0;

    /* Solve P_gallery with proportional relief valve above p_relief_pa */
    double p_unclamped = (G_gal > 1e-18) ? (Q_net / G_gal) : 0.0;
    double p_target = p_unclamped;
    double Q_rel = 0.0;

    if (!oil->cfg.fault_relief_open && p_unclamped > oil->cfg.p_relief_pa) {
        double p_rel = oil->cfg.p_relief_pa;
        p_target = (Q_net + oil->cfg.k_relief * p_rel) / (G_gal + oil->cfg.k_relief);
        Q_rel = oil->cfg.k_relief * (p_target - p_rel);
    }

    /* First-order hydraulic compliance lag (tau = 0.02s) */
    double alpha = oil_clamp(dt / 0.02, 0.0, 1.0);
    oil->p_gallery_pa += alpha * (p_target - oil->p_gallery_pa);
    oil->Q_relief_m3s  = Q_rel;
    oil->Q_gallery_m3s = (Q_pump > Q_rel) ? (Q_pump - Q_rel) : 0.0;

    /* Thermal balance: friction heating vs cooler/sump rejection */
    double T_sink = (T_coolant_K > 250.0) ? T_coolant_K : 360.0;
    double Q_cool = oil->cfg.hA_cooler * (oil->T_oil_K - T_sink);
    double dT_dt  = (P_fric_W - Q_cool) / (oil->cfg.m_oil_kg * oil->cfg.cp_oil);
    oil->T_oil_K  = oil_clamp(oil->T_oil_K + dT_dt * dt, 233.15, 463.15);
}

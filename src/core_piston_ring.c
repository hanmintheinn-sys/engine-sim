#include "core_piston_ring.h"
#include <math.h>
#include <string.h>

static const double PR_PI    = 3.14159265358979323846;
static const double PR_R_GAS = 287.0;
static const double PR_GAMMA = 1.35;

static double pr_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static double pr_orifice_mdot(double cd, double area_m2, double p_up, double T_up, double p_dn) {
    if (area_m2 <= 1e-14 || p_up <= 100.0 || T_up <= 100.0 || p_dn >= p_up) return 0.0;
    double pr = p_dn / p_up;
    if (pr < 0.02) pr = 0.02;
    double pr_crit = 0.536;
    double psi = 0.676;
    if (pr > pr_crit) {
        double t1 = pow(pr, 2.0 / PR_GAMMA);
        double t2 = pow(pr, (PR_GAMMA + 1.0) / PR_GAMMA);
        double d  = t1 - t2;
        psi = (d > 0.0) ? sqrt((2.0 * PR_GAMMA / (PR_GAMMA - 1.0)) * d) : 0.0;
    }
    return cd * area_m2 * (p_up / sqrt(PR_R_GAS * T_up)) * psi;
}

void core_pr_init_default(PistonRingState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    PistonRingCfg *c = &st->cfg;
    c->bore_nom_m         = 0.08600;
    c->piston_diam_cold_m = 0.08594;  /* 60 um diametral / 30 um radial cold clearance */
    c->cte_piston_per_K   = 22.0e-6;  /* Al-Si cast piston */
    c->skirt_height_m     = 0.035;
    c->ring_height_m      = 0.0015;
    c->ring_end_gap_m     = 0.00030;  /* 0.30 mm end gap */
    c->ring_tension_N     = 18.0;
    c->pin_diam_m         = 0.022;
    c->m_piston_kg        = 0.38;
    c->m_pin_kg           = 0.11;
    c->n_comp_rings       = 2;
}

void core_pr_step(PistonRingState *st, const PistonRingSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const PistonRingCfg *c = &st->cfg;
    PistonRingSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    double v_abs   = fabs(in->v_piston_ms);
    double mu_oil  = (in->mu_oil_Pa_s > 1.5e-3) ? in->mu_oil_Pa_s : 1.5e-3;
    double oil_f   = c->fault_oil_starved ? 0.0 : pr_clamp(in->oil_film_avail, 0.0, 1.0);
    double wear_f  = pr_clamp(c->ring_wear_frac, 0.0, 1.0);
    double w_liner = c->liner_wear_init_m + st->liner_wear_accum_m;

    /* 1. Thermal Piston-to-Wall Clearance & Seizure Check */
    double d_pis_hot = c->piston_diam_cold_m * (1.0 + c->cte_piston_per_K * (in->T_piston_K - 293.15));
    double bore_eff  = (in->bore_hot_m > 0.01 ? in->bore_hot_m : c->bore_nom_m) + 2.0 * w_liner;
    double clr_rad   = 0.5 * (bore_eff - d_pis_hot);
    int32_t seized   = (clr_rad <= 2.0e-6) ? 1 : 0;

    /* 2. Blow-by Gas Leakage Past Compression Rings */
    double gap_eff   = c->ring_end_gap_m + 2.0 * PR_PI * w_liner;
    double A_blowby  = gap_eff * 5.0e-4 * (1.0 + 3.0 * wear_f);
    if (c->fault_ring_stuck) {
        A_blowby += 4.0e-6; /* 4 mm^2 stuck ring blow-by passage */
    }
    double p_cc = (in->p_crankcase_pa > 1.0e4) ? in->p_crankcase_pa : 101325.0;
    double mdot_bb = pr_orifice_mdot(0.65, A_blowby, in->p_cyl_pa, in->T_cyl_K, p_cc);

    /* 3. Ring-Pack Radial Load & Stribeck Friction */
    double dp_gas = (in->p_cyl_pa > p_cc) ? (in->p_cyl_pa - p_cc) : 0.0;
    int32_t n_r   = (c->n_comp_rings > 0) ? c->n_comp_rings : 2;
    double F_rad  = (double)n_r * (c->ring_tension_N + 0.75 * dp_gas * PR_PI * bore_eff * c->ring_height_m);

    double mu_ring = (oil_f < 0.1)
                   ? 0.18
                   : (0.015 + 0.095 * exp(-v_abs / 1.5) + 0.003 * sqrt(mu_oil * v_abs * 1e3));
    double F_ring  = mu_ring * F_rad;

    /* 4. Piston Skirt Hydrodynamic / Boundary Friction */
    double clr_safe = (clr_rad > 5.0e-6) ? clr_rad : 5.0e-6;
    double mu_skirt = (oil_f < 0.1) ? 0.16 : (0.012 + 0.06 * exp(-v_abs / 2.0));
    double A_skirt  = 0.5 * PR_PI * bore_eff * c->skirt_height_m;
    double F_visc   = (oil_f >= 0.1) ? (mu_oil * v_abs * A_skirt / clr_safe) : 0.0;
    double F_skirt  = mu_skirt * fabs(in->F_rod_side_N) + F_visc;
    if (seized) {
        F_skirt += 5000.0; /* metallic scuffing / seizure drag */
    }

    /* 5. Piston Wrist Pin Friction Torque */
    double w_pin  = fabs(in->omega_pin_rads);
    double mu_pin = (oil_f < 0.1) ? 0.16 : (0.020 + 0.080 * exp(-w_pin / 10.0));
    double tau_pin = mu_pin * fabs(in->F_pin_load_N) * (0.5 * c->pin_diam_m);

    /* 6. Archard Cylinder Liner Wear Rate & Oil Consumption */
    double A_ring_face = PR_PI * bore_eff * c->ring_height_m * (double)n_r;
    double p_contact   = (A_ring_face > 1e-9) ? (F_rad / A_ring_face) : 0.0;
    double k_archard   = (oil_f < 0.1 || seized) ? 1.0e-11 : 1.0e-15;
    double wear_rate   = k_archard * p_contact * v_abs;
    st->liner_wear_accum_m += wear_rate * dt_s;

    /* Oil transport past the ring pack (M10 Task 4): the oil-control
     * ring scrapes a hydrodynamic film h ~ sqrt(mu*v/p_contact)
     * [ASSUMED: coefficient 5.8e-3 giving h~2 um at mu=0.01 Pa.s,
     * v=5 m/s, p_contact=4.2e5 Pa]; swept volume rate pi*D*h*v times
     * the fraction passing the ring pack.
     * wear and a stuck ring raise the passing fraction by orders of
     * magnitude [ASSUMED: healthy 2e-5, +3e-3*wear^2, +5e-3 stuck].
     * This Q_oil is
     * the blue-smoke source term — no extinction-coefficient boost. */
    double h_film = 5.8e-3 * sqrt(mu_oil * v_abs
                                  / (p_contact > 1.0e4 ? p_contact : 1.0e4));
    double f_pass = 2.0e-5 + 3.0e-3 * wear_f * wear_f
                  + (c->fault_ring_stuck ? 5.0e-3 : 0.0);
    double Q_oil_burn  = (oil_f > 0.0)
                       ? (PR_PI * bore_eff * h_film * v_abs * f_pass * oil_f)
                       : 0.0;

    o->clearance_hot_m    = clr_rad;
    o->F_ring_fric_N      = F_ring;
    o->F_skirt_fric_N     = F_skirt;
    o->tau_pin_fric_Nm    = tau_pin;
    o->P_fric_total_W     = (F_ring + F_skirt) * v_abs + tau_pin * w_pin;
    o->mdot_blowby_kgs    = mdot_bb;
    o->Q_oil_burn_m3s     = Q_oil_burn;
    o->liner_wear_rate_ms = wear_rate;
    o->liner_wear_accum_m = c->liner_wear_init_m + st->liner_wear_accum_m;
    o->seizure_flag       = seized;
}

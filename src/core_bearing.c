#include "core_bearing.h"
#include <math.h>
#include <string.h>

static const double BRG_PI = 3.14159265358979323846;

static double brg_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_bearing_default(BearingGeom *bg, double d_m, double l_m, double c_m) {
    if (!bg) return;
    bg->d_journal    = (d_m > 1e-4) ? d_m : 0.055;
    bg->l_bearing    = (l_m > 1e-4) ? l_m : 0.024;
    bg->c_radial     = (c_m > 1e-6) ? c_m : 2.5e-5;
    bg->sigma_rough  = 0.6e-6;  /* 0.6 um composite Ra */
    bg->mu_boundary  = 0.12;
    bg->p_supply_min = 0.5e5;   /* 0.5 bar minimum feed */
}

void core_bearing_eval(const BearingGeom *bg, double omega_rad_s, double F_radial_N,
                       double mu_Pa_s, double p_oil_pa, BearingResult *out) {
    if (!bg || !out) return;
    memset(out, 0, sizeof(*out));

    double R = 0.5 * bg->d_journal;
    double L = bg->l_bearing;
    double c = bg->c_radial;
    double F = fabs(F_radial_N);
    double w = fabs(omega_rad_s);
    double mu = (mu_Pa_s > 1e-4) ? mu_Pa_s : 1e-4;

    /* Oil supply starvation factor: collapses hydrodynamic capacity if p_oil -> 0 */
    double feed_factor = brg_clamp(p_oil_pa / bg->p_supply_min, 0.0, 1.0);
    double N_rps = w / (2.0 * BRG_PI);

    /* Ocvirk short-bearing load capacity number C_n = F / (mu * N * L * D * (R/c)^2 * (L/D)^2) */
    double LD = L / bg->d_journal;
    double Rc = R / c;
    double hydro_cap = mu * N_rps * L * bg->d_journal * (Rc * Rc) * (LD * LD) * feed_factor;

    /* Deterministic monotone bisection for eccentricity epsilon in [0, 0.995] */
    double eps = 0.995;
    if (F <= 1e-6) {
        eps = 0.0;
    } else if (hydro_cap > 1e-12) {
        double target = F / hydro_cap;
        double lo = 0.0, hi = 0.995;
        for (int it = 0; it < 20; it++) {
            double mid = 0.5 * (lo + hi);
            double om2 = 1.0 - mid * mid;
            double f_mid = (BRG_PI * mid * sqrt(16.0 * mid * mid + BRG_PI * BRG_PI * om2))
                         / (4.0 * om2 * om2);
            if (f_mid < target) lo = mid;
            else                hi = mid;
        }
        eps = 0.5 * (lo + hi);
    }

    double h_min = c * (1.0 - eps);
    double lambda = h_min / (bg->sigma_rough > 1e-9 ? bg->sigma_rough : 1e-9);

    /* Stribeck blend: hydrodynamic (Petroff) + mixed/boundary contact */
    double tau_hydro = (2.0 * BRG_PI * mu * R * R * R * L * w)
                     / (c * sqrt(1.0 - eps * eps + 1e-6)) * feed_factor;

    double w_bound = brg_clamp((3.0 - lambda) / 3.0, 0.0, 1.0);
    w_bound = w_bound * w_bound;
    if (feed_factor < 0.25) {
        double dry_boost = (0.25 - feed_factor) / 0.25;
        if (dry_boost > w_bound) w_bound = dry_boost;
    }
    double tau_bound = bg->mu_boundary * F * R * w_bound;
    double tau_tot = tau_hydro + tau_bound;

    /* Side oil leakage flow (Poiseuille + eccentricity enhancement) */
    double p_pos = (p_oil_pa > 0.0) ? p_oil_pa : 0.0;
    double Q_leak = (BRG_PI * bg->d_journal * c * c * c * p_pos)
                  / (6.0 * mu * L) * (1.0 + 1.5 * eps * eps);

    out->eccentricity = eps;
    out->h_min_m      = h_min;
    out->lambda_film  = lambda;
    out->tau_fric_Nm  = (omega_rad_s >= 0.0) ? tau_tot : -tau_tot;
    out->P_loss_W     = tau_tot * w;
    out->Q_leak_m3s   = Q_leak;
    out->seized_flag  = (lambda < 0.5 && F > 2000.0 && feed_factor < 0.2) ? 1u : 0u;
}

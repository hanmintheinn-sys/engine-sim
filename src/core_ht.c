#include "core_ht.h"
#include <string.h>

void core_ht_init_default(HtParams *ht, HtModel model, double bore, double T_wall)
{
    if (!ht) {
        return;
    }
    memset(ht, 0, sizeof(*ht));
    ht->model       = model;
    ht->T_wall      = T_wall;
    ht->B           = bore;
    ht->C1_closed   = 2.28;    /* [VERIFIED: Woschni 1967, Heywood] */
    ht->C1_exchange = 6.18;    /* [VERIFIED: Woschni 1967, Heywood] */
    ht->C2          = 3.24e-3; /* [VERIFIED: Woschni 1967, m/(s*K)] */
    ht->lift_blend  = 1.0e-5;  /* [ASSUMED: §5.5.2 C1 blend scale l_0 = 10 um] */
    ht->w_min_frac  = 0.05;    /* [ASSUMED: §5.5.2] */
    ht->w_min_abs   = 0.5;     /* [ASSUMED: §5.5.2 cranking floor, m/s] */
    ht->fmep_a      = 0.50;    /* [ASSUMED: §5.5.5 bar] */
    ht->fmep_b      = 5.0e-3;  /* [ASSUMED: §5.5.5 -] */
    ht->fmep_c      = 0.060;   /* [ASSUMED: §5.5.5 bar/(m/s)] */
    ht->fmep_d      = 1.5e-3;  /* [ASSUMED: §5.5.5 bar/(m/s)^2] */
    ht->omega_eps   = 20.0;    /* [ASSUMED: §5.5.5 rad/s] */
    double B_safe   = core_max(bore, 1.0e-3);
    ht->B_cached    = bore;
    ht->C_w_B       = (3.26 / pow(1000.0, 0.8)) * pow(B_safe, -0.2);
}

double core_ht_woschni_h(const HtParams *ht, double p, double T, double V,
                         double Sp, double L_i, double L_e, double V_d,
                         double p_ref_w, double V_ref_w,
                         double T_ref_w, double gamma_ref_w,
                         double *w_out)
{
    /* C6: mandatory smooth C1 blend on valve lift */
    double L_sum = core_max(0.0, L_i) + core_max(0.0, L_e);
    double l0    = (ht->lift_blend > 0.0) ? ht->lift_blend : 1.0e-5;
    double f_o   = L_sum / (L_sum + l0);
    double C1    = ht->C1_closed + (ht->C1_exchange - ht->C1_closed) * f_o;

    double w = C1 * Sp;
    if (p_ref_w > CORE_P_MIN && V_ref_w > 0.0 && V > 0.0) {
        double p_mot = p_ref_w * pow(V_ref_w / V, gamma_ref_w);
        double dp_term = (1.0 - f_o) * ht->C2 * (V_d * T_ref_w / (p_ref_w * V_ref_w)) * (p - p_mot);
        w += dp_term;
    }

    double w_floor = core_max(ht->w_min_frac * Sp, ht->w_min_abs);
    if (w < w_floor) {
        w = w_floor;
    }
    if (w_out) {
        *w_out = w;
    }

    /* §5.5.1 Woschni 1967 SI conversion: 3.26 / 1000^0.8 * B^(-0.2) */
    double C_w_B;
    if (ht->B == ht->B_cached && ht->C_w_B > 0.0) {
        C_w_B = ht->C_w_B;
    } else {
        double B_safe = core_max(ht->B, 1.0e-3);
        C_w_B = (3.26 / pow(1000.0, 0.8)) * pow(B_safe, -0.2);
    }
    double p_safe = core_max(p, CORE_P_MIN);
    double T_safe = core_max(T, CORE_T_MIN);
    return C_w_B * exp(0.8 * log(p_safe * w) - 0.55 * log(T_safe));
}

double core_ht_hohenberg_h(double p, double T, double V, double Sp)
{
    /* §5.5.3 Hohenberg 1979 SI conversion: 130 * (1e-5)^0.8 = 0.01300 */
    const double C_h = 0.01300;
    double p_safe = core_max(p, CORE_P_MIN);
    double T_safe = core_max(T, CORE_T_MIN);
    double V_safe = core_max(V, 1.0e-9);
    return C_h * pow(V_safe, -0.06) * pow(p_safe * (Sp + 1.4), 0.8) * pow(T_safe, -0.4);
}

double core_ht_coeff(const HtParams *ht, double p, double T, double V,
                     double Sp, double L_i, double L_e, double V_d,
                     double p_ref_w, double V_ref_w,
                     double T_ref_w, double gamma_ref_w,
                     double *w_out)
{
    if (!ht || ht->model == HT_NONE) {
        if (w_out) *w_out = 0.0;
        return 0.0;
    }
    if (ht->model == HT_WOSCHNI) {
        return core_ht_woschni_h(ht, p, T, V, Sp, L_i, L_e, V_d,
                                 p_ref_w, V_ref_w, T_ref_w, gamma_ref_w, w_out);
    }
    if (ht->model == HT_HOHENBERG) {
        if (w_out) *w_out = Sp + 1.4;
        return core_ht_hohenberg_h(p, T, V, Sp);
    }
    if (w_out) *w_out = 0.0;
    return 0.0;
}

double core_ht_fmep_pa(const HtParams *ht, double p_max_pa, double S_p, double omega)
{
    if (!ht) {
        return 0.0;
    }
    double p_max_bar = core_max(p_max_pa, 0.0) * 1.0e-5;
    double gate = (ht->omega_eps > 0.0) ? tanh(omega / ht->omega_eps) : 1.0;
    double fmep_bar = (ht->fmep_a + ht->fmep_b * p_max_bar) * gate
                    + ht->fmep_c * S_p
                    + ht->fmep_d * S_p * fabs(S_p);
    return 1.0e5 * fmep_bar;
}

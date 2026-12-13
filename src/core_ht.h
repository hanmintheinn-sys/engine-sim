#ifndef CORE_HT_H
#define CORE_HT_H

#include "core_types.h"

/* ============================================================================
 * Wall Heat Transfer & Mechanical Friction (§5.5, §5.7)
 * ============================================================================ */

typedef enum {
    HT_NONE      = 0,
    HT_WOSCHNI   = 1,
    HT_HOHENBERG = 2
} HtModel;

typedef struct {
    HtModel model;
    int     _pad0;
    double  T_wall;         /* K                                            */
    double  B;              /* m, for Woschni                               */
    double  C1_closed;      /* 2.28                                         */
    double  C1_exchange;    /* 6.18                                         */
    double  C2;             /* 3.24e-3 m/(s K)                              */
    double  lift_blend;     /* 1e-5 m, the C1 blend scale l_0               */
    double  w_min_frac;     /* 0.05, floor w >= frac * Sp                   */
    double  w_min_abs;      /* 0.5 m/s, absolute cranking floor             */
    double  fmep_a, fmep_b, fmep_c, fmep_d;  /* Chen-Flynn, bar-based    */
    double  omega_eps;      /* 20 rad/s, tanh gate                          */
    double  B_cached;       /* cached bore for C_w_B                        */
    double  C_w_B;          /* precomputed (3.26/1000^0.8) * B^(-0.2)       */
} HtParams;

CORE_STATIC_ASSERT(sizeof(HtParams) % sizeof(double) == 0, "HtParams stride");

/* Initialize default Woschni/Chen-Flynn parameters (§5.5). */
void core_ht_init_default(HtParams *ht, HtModel model, double bore, double T_wall);

/* Woschni 1967 with smooth C1 blend (C6) & cranking floor (§5.5.1-5.5.2). */
double core_ht_woschni_h(const HtParams *ht, double p, double T, double V,
                         double Sp, double L_i, double L_e, double V_d,
                         double p_ref_w, double V_ref_w,
                         double T_ref_w, double gamma_ref_w,
                         double *w_out);

/* Hohenberg 1979 in SI units (§5.5.3). */
double core_ht_hohenberg_h(double p, double T, double V, double Sp);

/* Model dispatch returning heat-transfer coefficient h_c [W/(m^2*K)]. */
double core_ht_coeff(const HtParams *ht, double p, double T, double V,
                     double Sp, double L_i, double L_e, double V_d,
                     double p_ref_w, double V_ref_w,
                     double T_ref_w, double gamma_ref_w,
                     double *w_out);

/* Chen-Flynn FMEP in Pa with tanh(omega / omega_eps) zero-speed gate (§5.5.5). */
double core_ht_fmep_pa(const HtParams *ht, double p_max_pa, double S_p, double omega);

#endif /* CORE_HT_H */

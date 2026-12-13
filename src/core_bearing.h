#ifndef CORE_BEARING_H
#define CORE_BEARING_H

#include <stdint.h>

typedef struct {
    double d_journal;       /* m, journal diameter                           */
    double l_bearing;       /* m, bearing axial length                       */
    double c_radial;        /* m, radial clearance                           */
    double sigma_rough;     /* m, composite surface roughness (~0.6e-6 m)    */
    double mu_boundary;     /* -, boundary friction coeff (~0.12)            */
    double p_supply_min;    /* Pa, minimum oil pressure for full film        */
} BearingGeom;

typedef struct {
    double   eccentricity;  /* -, epsilon in [0, 0.995]                      */
    double   h_min_m;       /* m, minimum oil film thickness                 */
    double   lambda_film;   /* -, film parameter h_min / sigma_rough         */
    double   tau_fric_Nm;   /* N*m, total resisting friction torque          */
    double   P_loss_W;      /* W, viscous + boundary shear power             */
    double   Q_leak_m3s;    /* m^3/s, side oil leakage flow                  */
    uint32_t seized_flag;   /* 1 if metal-to-metal seizure risk              */
    uint32_t _pad0;
} BearingResult;

void core_bearing_default(BearingGeom *bg, double d_m, double l_m, double c_m);
void core_bearing_eval(const BearingGeom *bg, double omega_rad_s, double F_radial_N,
                       double mu_Pa_s, double p_oil_pa, BearingResult *out);

#endif /* CORE_BEARING_H */

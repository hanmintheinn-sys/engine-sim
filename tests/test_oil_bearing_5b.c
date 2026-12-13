#include <stdio.h>
#include <math.h>
#include "../src/core_oil.h"
#include "../src/core_bearing.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Phase 5B Oil Physics & Hydrodynamic Bearing Verification ===\n");

    /* M5B-1: Vogel Viscosity vs Temperature & SAE Grade Hierarchy */
    {
        OilSystemState o0, o5, o10;
        core_oil_init(&o0,  OIL_SAE_0W20,  373.15);
        core_oil_init(&o5,  OIL_SAE_5W30,  373.15);
        core_oil_init(&o10, OIL_SAE_10W40, 373.15);

        double mu_cold = core_oil_viscosity(&o5.cfg, 293.15); /* 20 C  */
        double mu_hot  = core_oil_viscosity(&o5.cfg, 373.15); /* 100 C */
        int ok = (mu_cold > 5.0 * mu_hot) && (o10.mu_Pa_s > o5.mu_Pa_s) && (o5.mu_Pa_s > o0.mu_Pa_s);
        pass_all &= ok;
        printf("  M5B-1 (Vogel SAE)      : 5W30(20C=%.1fmPa*s, 100C=%.1fmPa*s) 0W20<5W30<10W40 -> %s\n",
               mu_cold * 1e3, mu_hot * 1e3, ok ? "PASS" : "FAIL");
    }

    /* M5B-2: Oil Pump RPM Ramp & Pressure Relief Valve Clamp */
    {
        OilSystemState oil;
        core_oil_init(&oil, OIL_SAE_5W30, 363.15);
        double w_idle = 800.0  * 2.0 * PI / 60.0;
        double w_high = 6000.0 * 2.0 * PI / 60.0;

        for (int i = 0; i < 400; i++) core_oil_step(&oil, w_idle, 1e-5, 200.0, 363.15, 0.001);
        double p_idle = oil.p_gallery_pa;

        for (int i = 0; i < 400; i++) core_oil_step(&oil, w_high, 2e-5, 1200.0, 363.15, 0.001);
        double p_high = oil.p_gallery_pa;

        int ok = (p_idle > 1.0e5) && (p_high > p_idle) && (p_high >= 4.4e5 && p_high <= 5.2e5);
        pass_all &= ok;
        printf("  M5B-2 (Pump & Relief)  : P_idle=%.2fbar P_6000=%.2fbar (relief=4.5bar) -> %s\n",
               p_idle * 1e-5, p_high * 1e-5, ok ? "PASS" : "FAIL");
    }

    /* M5B-3: Hydrodynamic Bearing vs Oil Starvation (Stribeck Friction Spike & Seizure) */
    {
        BearingGeom bg;
        BearingResult r_ok, r_dry;
        core_bearing_default(&bg, 0.055, 0.024, 2.5e-5);

        double w_3000 = 3000.0 * 2.0 * PI / 60.0;
        double F_load = 12000.0; /* 12 kN combustion radial load */
        double mu_hot = 0.011;   /* 11 mPa*s at 90 C */

        core_bearing_eval(&bg, w_3000, F_load, mu_hot, 4.0e5, &r_ok);
        core_bearing_eval(&bg, w_3000, F_load, mu_hot, 0.0,   &r_dry);

        int ok = (r_ok.h_min_m > 2.0e-6) && (r_ok.seized_flag == 0u) &&
                 (r_dry.tau_fric_Nm > 3.0 * r_ok.tau_fric_Nm) && (r_dry.seized_flag == 1u);
        pass_all &= ok;
        printf("  M5B-3 (Bearing/Dry)    : OK(h=%.2fum tau=%.2fNm) vs DRY(h=%.2fum tau=%.1fNm seize=%u) -> %s\n",
               r_ok.h_min_m * 1e6, r_ok.tau_fric_Nm,
               r_dry.h_min_m * 1e6, r_dry.tau_fric_Nm, r_dry.seized_flag, ok ? "PASS" : "FAIL");
    }

    printf("Phase 5B Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

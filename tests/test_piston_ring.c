#include <stdio.h>
#include <math.h>
#include "../src/core_piston_ring.h"

int main(void) {
    int pass_all = 1;
    printf("=== Piston, Rings, Liner Wear, Blow-by & Pin (SI) Verification ===\n");

    /* PR-1: Healthy vs Stuck Ring Blow-by & Oil Consumption at 50 bar */
    {
        PistonRingState s_ok, s_stuck;
        core_pr_init_default(&s_ok);
        core_pr_init_default(&s_stuck);
        s_stuck.cfg.fault_ring_stuck = 1;

        PistonRingSocketIn in = {
            .p_cyl_pa = 5.0e6, .T_cyl_K = 1500.0, .p_crankcase_pa = 101325.0,
            .v_piston_ms = 8.0, .F_rod_side_N = 1200.0, .F_pin_load_N = 18000.0,
            .omega_pin_rads = 25.0, .bore_hot_m = 0.08610, .T_piston_K = 360.0,
            .mu_oil_Pa_s = 0.010, .oil_film_avail = 1.0
        };
        core_pr_step(&s_ok,    &in, 0.001);
        core_pr_step(&s_stuck, &in, 0.001);

        int ok = (s_ok.out.mdot_blowby_kgs > 1e-4 && s_ok.out.mdot_blowby_kgs < 1.5e-3) &&
                 (s_stuck.out.mdot_blowby_kgs > 10.0 * s_ok.out.mdot_blowby_kgs) &&
                 (s_stuck.out.Q_oil_burn_m3s > 10.0 * s_ok.out.Q_oil_burn_m3s);
        pass_all &= ok;
        printf("  PR-1 (Blow-by/Oil) : OK(bb=%.2fg/s) Stuck(bb=%.2fg/s) -> %s\n",
               s_ok.out.mdot_blowby_kgs * 1e3, s_stuck.out.mdot_blowby_kgs * 1e3,
               ok ? "PASS" : "FAIL");
    }

    /* PR-2: Hydrodynamic vs Oil-Starved Friction, Pin Torque & Archard Wear */
    {
        PistonRingState s_ok, s_dry;
        core_pr_init_default(&s_ok);
        core_pr_init_default(&s_dry);
        s_dry.cfg.fault_oil_starved = 1;

        PistonRingSocketIn in = {
            .p_cyl_pa = 3.0e6, .T_cyl_K = 1200.0, .p_crankcase_pa = 101325.0,
            .v_piston_ms = 10.0, .F_rod_side_N = 1500.0, .F_pin_load_N = 15000.0,
            .omega_pin_rads = 30.0, .bore_hot_m = 0.08610, .T_piston_K = 360.0,
            .mu_oil_Pa_s = 0.010, .oil_film_avail = 1.0
        };
        core_pr_step(&s_ok,  &in, 0.001);
        core_pr_step(&s_dry, &in, 0.001);

        int ok = (s_dry.out.F_ring_fric_N > 3.0 * s_ok.out.F_ring_fric_N) &&
                 (s_dry.out.tau_pin_fric_Nm > 3.0 * s_ok.out.tau_pin_fric_Nm) &&
                 (s_dry.out.liner_wear_rate_ms > 1000.0 * s_ok.out.liner_wear_rate_ms);
        pass_all &= ok;
        printf("  PR-2 (Fric/Wear)   : OK(Fr=%.1fN Tpin=%.2fNm) Dry(Fr=%.1fN Tpin=%.2fNm Wear=%.1fnm/s) -> %s\n",
               s_ok.out.F_ring_fric_N, s_ok.out.tau_pin_fric_Nm,
               s_dry.out.F_ring_fric_N, s_dry.out.tau_pin_fric_Nm,
               s_dry.out.liner_wear_rate_ms * 1e9, ok ? "PASS" : "FAIL");
    }

    /* PR-3: Thermal Overheat Piston Clearance Collapse -> Seizure */
    {
        PistonRingState st;
        core_pr_init_default(&st);

        PistonRingSocketIn in_hot = {
            .p_cyl_pa = 1.0e6, .T_cyl_K = 900.0, .p_crankcase_pa = 101325.0,
            .v_piston_ms = 6.0, .F_rod_side_N = 500.0, .F_pin_load_N = 5000.0,
            .omega_pin_rads = 15.0, .bore_hot_m = 0.08605, .T_piston_K = 580.0,
            .mu_oil_Pa_s = 0.006, .oil_film_avail = 1.0
        };
        core_pr_step(&st, &in_hot, 0.001);

        int ok = (st.out.clearance_hot_m <= 0.0) && (st.out.seizure_flag == 1) &&
                 (st.out.F_skirt_fric_N >= 5000.0);
        pass_all &= ok;
        printf("  PR-3 (Seizure)     : T_pis=580K clr=%.1fum seized=%d F_skirt=%.0fN -> %s\n",
               st.out.clearance_hot_m * 1e6, st.out.seizure_flag, st.out.F_skirt_fric_N,
               ok ? "PASS" : "FAIL");
    }

    printf("Piston/Ring Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

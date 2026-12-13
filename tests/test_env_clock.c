#include <stdio.h>
#include <math.h>
#include <inttypes.h>
#include "../src/core_env_clock.h"

int main(void) {
    int pass_all = 1;
    printf("=== Environment Boundary & Master Clock (SI) Verification ===\n");

    /* EC-1: Master Clock Zero-Drift 20,000 Ticks (1.000000 s) & Multi-Rate Tiers */
    {
        MasterClock clk;
        ClockTickFlags fl = {0};
        core_clock_init_default(&clk);

        for (int i = 0; i < 20000; i++) {
            core_clock_step(&clk, &fl);
        }
        double t_run1 = clk.time_s;
        uint64_t f1 = clk.cnt_fast, m1 = clk.cnt_med, s1 = clk.cnt_slow;

        /* Deterministic reset & bit-identical replay */
        core_clock_reset(&clk);
        for (int i = 0; i < 20000; i++) {
            core_clock_step(&clk, &fl);
        }
        int ok = (f1 == 20000ULL) && (m1 == 1000ULL) && (s1 == 100ULL) &&
                 (fabs(t_run1 - 1.0) < 1e-15) && (t_run1 == clk.time_s);
        pass_all &= ok;
        printf("  EC-1 (MasterClk) : t=%.9fs fast=%" PRIu64 " med=%" PRIu64 " slow=%" PRIu64 " -> %s\n",
               clk.time_s, f1, m1, s1, ok ? "PASS" : "FAIL");
    }

    /* EC-2: ISA Altitude Lapse, Moist Air Density/O2 & Sutherland Viscosity */
    {
        EnvBoundaryState s_sl, s_alt, s_dry35, s_wet35;
        core_env_init_default(&s_sl);
        core_env_init_default(&s_alt);
        core_env_init_default(&s_dry35);
        core_env_init_default(&s_wet35);

        s_sl.cfg.rel_humidity = 0.0;
        core_env_compute_air(&s_sl.cfg, &s_sl.out);

        s_alt.cfg.altitude_m   = 2000.0;
        s_alt.cfg.rel_humidity = 0.0;
        core_env_compute_air(&s_alt.cfg, &s_alt.out);

        s_dry35.cfg.T_amb_override_K = 308.15; s_dry35.cfg.rel_humidity = 0.0;
        s_wet35.cfg.T_amb_override_K = 308.15; s_wet35.cfg.rel_humidity = 0.90;
        core_env_compute_air(&s_dry35.cfg, &s_dry35.out);
        core_env_compute_air(&s_wet35.cfg, &s_wet35.out);

        int ok = (fabs(s_sl.out.rho_air_kg_m3 - 1.2250) < 0.002) &&
                 (fabs(s_sl.out.a_sound_ms - 340.3) < 0.5) &&
                 (s_alt.out.p_amb_pa > 78000.0 && s_alt.out.p_amb_pa < 81000.0) &&
                 (s_alt.out.rho_air_kg_m3 < 1.03) &&
                 (s_wet35.out.rho_air_kg_m3 < s_dry35.out.rho_air_kg_m3) &&
                 (s_wet35.out.o2_mass_frac < s_dry35.out.o2_mass_frac);
        pass_all &= ok;
        printf("  EC-2 (Atmosphere): SL(rho=%.4f a=%.1f) 2km(P=%.1fkPa rho=%.3f) Hum(O2=%.4f<%.4f) -> %s\n",
               s_sl.out.rho_air_kg_m3, s_sl.out.a_sound_ms,
               s_alt.out.p_amb_pa * 1e-3, s_alt.out.rho_air_kg_m3,
               s_wet35.out.o2_mass_frac, s_dry35.out.o2_mass_frac, ok ? "PASS" : "FAIL");
    }

    /* EC-3: Speed-Hold PI Dyno (45 kW) & Vehicle Road-Load (Flat vs 10% Uphill) */
    {
        EnvBoundaryState s_dyno, s_flat, s_hill;
        core_env_init_default(&s_dyno);
        core_env_init_default(&s_flat);
        core_env_init_default(&s_hill);

        s_dyno.cfg.dyno_mode = DYNO_SPEED_HOLD;
        double w_crk = 320.0;
        double J_fly = 0.25;
        EnvSocketIn in_d = { .clutch_engaged = 1, .dyno_omega_tgt_rads = 300.0 };
        for (int i = 0; i < 2000; i++) {
            in_d.omega_crank_rads = w_crk;
            core_env_step(&s_dyno, &in_d, 0.001);
            w_crk += ((150.0 - s_dyno.out.tau_load_Nm) / J_fly) * 0.001;
        }

        s_flat.cfg.dyno_mode = DYNO_VEHICLE_ROAD; s_flat.cfg.road_grade_rad = 0.0;
        s_hill.cfg.dyno_mode = DYNO_VEHICLE_ROAD; s_hill.cfg.road_grade_rad = 0.10;
        EnvSocketIn in_r = { .omega_crank_rads = 250.0, .clutch_engaged = 1, .wind_head_ms = 0.0 };
        core_env_step(&s_flat, &in_r, 0.001);
        core_env_step(&s_hill, &in_r, 0.001);

        int ok = (fabs(w_crk - 300.0) < 0.5) &&
                 (fabs(s_dyno.out.tau_load_Nm - 150.0) < 0.5) &&
                 (fabs(s_dyno.out.P_dyno_absorb_W - 45000.0) < 300.0) &&
                 (fabs(s_flat.out.v_veh_ms - 20.0) < 0.05) &&
                 (s_hill.out.tau_load_Nm > 4.0 * s_flat.out.tau_load_Nm);
        pass_all &= ok;
        printf("  EC-3 (Dyno/Road) : Dyno(w=%.1f T=%.1fNm P=%.1fkW) Road(Flat=%.1fNm Hill=%.1fNm) -> %s\n",
               w_crk, s_dyno.out.tau_load_Nm, s_dyno.out.P_dyno_absorb_W * 1e-3,
               s_flat.out.tau_load_Nm, s_hill.out.tau_load_Nm, ok ? "PASS" : "FAIL");
    }

    printf("Env/Clock Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

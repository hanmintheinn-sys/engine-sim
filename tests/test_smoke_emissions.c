#include <stdio.h>
#include <math.h>
#include "../src/core_smoke_emissions.h"

int main(void) {
    int pass_all = 1;
    printf("=== Exhaust Smoke & DPF Emissions (SI + Socket Links) Verification ===\n");

    /* SM-1: Black (Rich Soot), Blue (Oil Burn), White (Blown Gasket) Classification */
    {
        SmokeEmissionsState s_blk, s_blu, s_wht;
        core_smoke_init(&s_blk, SMOKE_ENG_DIESEL, 0);
        core_smoke_init(&s_blu, SMOKE_ENG_DIESEL, 0);
        core_smoke_init(&s_wht, SMOKE_ENG_DIESEL, 0);

        SmokeSocketIn base = {
            .p_amb_pa = 101325.0, .T_exh_K = 700.0, .T_coolant_K = 363.15,
            .p_coolant_gauge_pa = 1.0e5, .mdot_exh_kgs = 0.05, .mdot_fuel_kgs = 0.008,
            .lambda_actual = 1.4, .Q_oil_burn_m3s = 0.0, .gasket_leak_area_m2 = 0.0
        };
        SmokeSocketIn in_blk = base; in_blk.lambda_actual = 0.72;
        SmokeSocketIn in_blu = base; in_blu.Q_oil_burn_m3s = 2.0e-7;
        SmokeSocketIn in_wht = base; in_wht.gasket_leak_area_m2 = 5.0e-6;

        core_smoke_step(&s_blk, &in_blk, 0.01);
        core_smoke_step(&s_blu, &in_blu, 0.01);
        core_smoke_step(&s_wht, &in_wht, 0.01);

        int ok = (s_blk.out.black_frac > 0.9 && s_blk.out.opacity_pct > 25.0) &&
                 (s_blu.out.blue_frac  > 0.9 && s_blu.out.opacity_pct > 20.0) &&
                 (s_wht.out.white_frac > 0.9 && s_wht.out.opacity_pct > 20.0);
        pass_all &= ok;
        printf("  SM-1 (Blk/Blu/Wht): Blk=%.1f%% Blu=%.1f%% Wht=%.1f%% -> %s\n",
               s_blk.out.opacity_pct, s_blu.out.opacity_pct, s_wht.out.opacity_pct,
               ok ? "PASS" : "FAIL");
    }

    /* SM-2: DPF Soot Filtration (97% Reduction) & Clogged Backpressure Spike */
    {
        SmokeEmissionsState s_raw, s_dpf;
        core_smoke_init(&s_raw, SMOKE_ENG_DIESEL, 0);
        core_smoke_init(&s_dpf, SMOKE_ENG_DIESEL, 1);

        SmokeSocketIn in = {
            .p_amb_pa = 101325.0, .T_exh_K = 650.0, .T_coolant_K = 363.15,
            .p_coolant_gauge_pa = 1.0e5, .mdot_exh_kgs = 0.06, .mdot_fuel_kgs = 0.008,
            .lambda_actual = 0.72
        };
        core_smoke_step(&s_raw, &in, 0.01);
        core_smoke_step(&s_dpf, &in, 0.01);
        double dp_clean = s_dpf.out.dp_dpf_pa;

        /* Load DPF to 95% capacity */
        s_dpf.dpf_soot_kg = 0.038;
        core_smoke_step(&s_dpf, &in, 0.01);

        int ok = (s_dpf.out.opacity_pct < 0.1 * s_raw.out.opacity_pct) &&
                 (s_dpf.out.dpf_clogged_flag == 1) &&
                 (s_dpf.out.dp_dpf_pa > 10.0 * dp_clean);
        pass_all &= ok;
        printf("  SM-2 (DPF Filter) : Raw=%.1f%% DPF=%.1f%% dP(clean=%.2fkPa clog=%.1fkPa) -> %s\n",
               s_raw.out.opacity_pct, s_dpf.out.opacity_pct,
               dp_clean * 1e-3, s_dpf.out.dp_dpf_pa * 1e-3, ok ? "PASS" : "FAIL");
    }

    /* SM-3: DPF Active Regeneration @ 900 K Clears Clog & Drops Backpressure */
    {
        SmokeEmissionsState st;
        core_smoke_init(&st, SMOKE_ENG_DIESEL, 1);
        st.dpf_soot_kg = 0.036; /* 90% loaded -> clogged */

        SmokeSocketIn in_reg = {
            .p_amb_pa = 101325.0, .T_exh_K = 900.0, .T_coolant_K = 363.15,
            .p_coolant_gauge_pa = 1.0e5, .mdot_exh_kgs = 0.06, .mdot_fuel_kgs = 0.004,
            .lambda_actual = 1.50
        };
        core_smoke_step(&st, &in_reg, 0.05);
        double dp_before = st.out.dp_dpf_pa;
        int reg_seen = st.out.dpf_regen_active;

        for (int i = 0; i < 1200; i++) { /* 60 s active regen */
            core_smoke_step(&st, &in_reg, 0.05);
        }
        int ok = (reg_seen == 1) && (st.dpf_soot_kg < 0.010) &&
                 (st.out.dpf_clogged_flag == 0) && (st.out.dp_dpf_pa < 0.3 * dp_before);
        pass_all &= ok;
        printf("  SM-3 (DPF Regen)  : Soot(36.0g->%.1fg) dP(%.1f->%.2fkPa) clog=%d -> %s\n",
               st.dpf_soot_kg * 1e3, dp_before * 1e-3, st.out.dp_dpf_pa * 1e-3,
               st.out.dpf_clogged_flag, ok ? "PASS" : "FAIL");
    }

    printf("Smoke/DPF Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

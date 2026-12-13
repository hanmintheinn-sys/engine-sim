#include <stdio.h>
#include <math.h>
#include "../src/core_exhaust_turbo.h"

int main(void) {
    int pass_all = 1;
    printf("=== Exhaust, Turbo, Wastegate, EGR, O2/EGT & Cat (SI) Verification ===\n");

    /* EX-1: Turbo Spool & Wastegate Boost Regulation vs Stuck-Closed Overboost */
    {
        ExhaustTurboState s_ok, s_stuck;
        core_exh_init_default(&s_ok);
        core_exh_init_default(&s_stuck);
        s_stuck.cfg.fault_wg_stuck_closed = 1;

        ExhaustSocketIn in = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .p_intake_man_pa = 180000.0,
            .T_coolant_K = 363.15, .mdot_comp_kgs = 0.085, .mdot_exh_kgs = 0.090,
            .T_exh_K = 1050.0, .lambda_actual = 1.0, .wg_cmd = 0.0, .egr_cmd = 0.0
        };
        for (int i = 0; i < 1500; i++) {
            core_exh_step(&s_ok,    &in, 0.001);
            core_exh_step(&s_stuck, &in, 0.001);
        }
        int ok = (s_ok.out.p_boost_pa > 1.70e5 && s_ok.out.p_boost_pa < 2.25e5) &&
                 (s_ok.out.wg_open_frac > 0.1) && (s_ok.out.overboost_flag == 0) &&
                 (s_stuck.out.p_boost_pa > s_ok.out.p_boost_pa + 0.25e5) &&
                 (s_stuck.out.overboost_flag == 1);
        pass_all &= ok;
        printf("  EX-1 (Turbo/WG)   : OK(Boost=%.2fbar wg=%.2f) StuckClosed(Boost=%.2fbar OB=%d) -> %s\n",
               s_ok.out.p_boost_pa * 1e-5, s_ok.out.wg_open_frac,
               s_stuck.out.p_boost_pa * 1e-5, s_stuck.out.overboost_flag, ok ? "PASS" : "FAIL");
    }

    /* EX-2: EGR Flow/Cooling + Narrowband/Wideband O2 (Rich vs Lean) + EGT */
    {
        ExhaustTurboState s_rich, s_lean;
        core_exh_init_default(&s_rich);
        core_exh_init_default(&s_lean);

        ExhaustSocketIn in_r = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .p_intake_man_pa = 65000.0,
            .T_coolant_K = 363.15, .mdot_comp_kgs = 0.04, .mdot_exh_kgs = 0.045,
            .T_exh_K = 900.0, .lambda_actual = 0.85, .wg_cmd = 0.0, .egr_cmd = 0.50
        };
        ExhaustSocketIn in_l = in_r; in_l.lambda_actual = 1.25;

        for (int i = 0; i < 300; i++) {
            core_exh_step(&s_rich, &in_r, 0.001);
            core_exh_step(&s_lean, &in_l, 0.001);
        }
        int ok = (s_rich.out.mdot_egr_kgs > 0.002) && (s_rich.out.T_egr_out_K < 600.0) &&
                 (s_rich.out.v_o2_nb_V > 0.75) && (s_lean.out.v_o2_nb_V < 0.20) &&
                 (s_lean.out.v_o2_wb_V > s_rich.out.v_o2_wb_V + 1.0) &&
                 (s_rich.out.v_egt_V > 0.020);
        pass_all &= ok;
        printf("  EX-2 (EGR/O2/EGT) : EGR=%.1fg/s NB(R=%.2fV L=%.2fV) WB(R=%.2fV L=%.2fV) EGT=%.1fmV -> %s\n",
               s_rich.out.mdot_egr_kgs * 1e3, s_rich.out.v_o2_nb_V, s_lean.out.v_o2_nb_V,
               s_rich.out.v_o2_wb_V, s_lean.out.v_o2_wb_V, s_rich.out.v_egt_V * 1e3,
               ok ? "PASS" : "FAIL");
    }

    /* EX-3: Catalytic Converter Clog (92%) -> Backpressure Spike */
    {
        ExhaustTurboState s_clean, s_clog;
        core_exh_init_default(&s_clean);
        core_exh_init_default(&s_clog);
        s_clog.cfg.cat_clog_frac = 0.92;

        ExhaustSocketIn in = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .p_intake_man_pa = 120000.0,
            .T_coolant_K = 363.15, .mdot_comp_kgs = 0.06, .mdot_exh_kgs = 0.065,
            .T_exh_K = 950.0, .lambda_actual = 1.0, .wg_cmd = 0.0, .egr_cmd = 0.0
        };
        for (int i = 0; i < 500; i++) {
            core_exh_step(&s_clean, &in, 0.001);
            core_exh_step(&s_clog,  &in, 0.001);
        }
        int ok = (s_clog.out.dp_cat_pa > 10.0 * s_clean.out.dp_cat_pa) &&
                 (s_clog.out.p_exh_man_pa > s_clean.out.p_exh_man_pa + 2.0e4);
        pass_all &= ok;
        printf("  EX-3 (Cat Clog)   : Clean(dP=%.2fkPa Pexh=%.1fkPa) Clog92%%(dP=%.1fkPa Pexh=%.1fkPa) -> %s\n",
               s_clean.out.dp_cat_pa * 1e-3, s_clean.out.p_exh_man_pa * 1e-3,
               s_clog.out.dp_cat_pa * 1e-3,  s_clog.out.p_exh_man_pa * 1e-3,
               ok ? "PASS" : "FAIL");
    }

    printf("Exhaust/Turbo Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

#include <stdio.h>
#include <math.h>
#include "../src/core_intake_air.h"

int main(void) {
    int pass_all = 1;
    printf("=== Air Intake, Filter, Throttle, Idle & Sensors (SI) Verification ===\n");

    /* IA-1: Clean vs Clogged Filter + ETC Dual TPS + MAF/MAP Sensors */
    {
        IntakeAirState s_clean, s_clog;
        core_intake_init(&s_clean, THROT_ETC, IDLE_NONE_ETC, FAL_PORT_EFI);
        core_intake_init(&s_clog,  THROT_ETC, IDLE_NONE_ETC, FAL_PORT_EFI);
        s_clog.cfg.filter_clog_frac = 0.90;

        /* ETC throttle_cmd is now signed H-bridge duty: u=0.103 holds
         * theta~=0.35 against the return spring (u=(k/Km)*(th-th_limp)),
         * same operating point as the old 0.35 position command. */
        IntakeSocketIn in = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .T_coolant_K = 363.15,
            .v_bus_V = 13.8, .throttle_cmd = 0.103, .iacv_cmd = 0.0,
            .mdot_eng_demand_kgs = 0.045
        };
        for (int i = 0; i < 400; i++) {
            core_intake_step(&s_clean, &in, 0.001);
            core_intake_step(&s_clog,  &in, 0.001);
        }
        int ok = (s_clog.out.dp_filter_pa > 5.0 * s_clean.out.dp_filter_pa) &&
                 (s_clog.out.p_man_pa < s_clean.out.p_man_pa) &&
                 (fabs((s_clean.out.v_tps1_V + s_clean.out.v_tps2_V) - 5.0) < 1e-6) &&
                 (s_clean.out.v_maf_V > 1.5 && s_clean.out.v_map_V > 1.0);
        pass_all &= ok;
        printf("  IA-1 (Filter/ETC)  : Clean(MAP=%.1fkPa dPf=%.2fkPa) Clog90%%(MAP=%.1fkPa dPf=%.1fkPa) -> %s\n",
               s_clean.out.p_man_pa * 1e-3, s_clean.out.dp_filter_pa * 1e-3,
               s_clog.out.p_man_pa * 1e-3,  s_clog.out.dp_filter_pa * 1e-3, ok ? "PASS" : "FAIL");
    }

    /* IA-2: Idle Systems (Stepper IACV, Wax Cold Fast-Idle, ETC Limp-Home) */
    {
        IntakeAirState s_stp, s_wax_cold, s_wax_hot, s_limp;
        core_intake_init(&s_stp,      THROT_CABLE, IDLE_IACV_STEPPER, FAL_PORT_EFI);
        core_intake_init(&s_wax_cold, THROT_CABLE, IDLE_WAX_THERMO,   FAL_PORT_EFI);
        core_intake_init(&s_wax_hot,  THROT_CABLE, IDLE_WAX_THERMO,   FAL_PORT_EFI);
        core_intake_init(&s_limp,     THROT_ETC,   IDLE_NONE_ETC,     FAL_GDI);
        s_limp.cfg.fault_etc_limp = 1;

        IntakeSocketIn in_idle = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .T_coolant_K = 283.15,
            .v_bus_V = 13.8, .throttle_cmd = 0.0, .iacv_cmd = 0.60,
            .mdot_eng_demand_kgs = 0.004
        };
        IntakeSocketIn in_hot = in_idle; in_hot.T_coolant_K = 363.15;
        IntakeSocketIn in_wot = in_idle; in_wot.throttle_cmd = 1.0;

        for (int i = 0; i < 300; i++) {
            core_intake_step(&s_stp,      &in_idle, 0.001);
            core_intake_step(&s_wax_cold, &in_idle, 0.001);
            core_intake_step(&s_wax_hot,  &in_hot,  0.001);
            core_intake_step(&s_limp,     &in_wot,  0.001);
        }
        int ok = (s_stp.out.mdot_idle_kgs > 0.002) &&
                 (s_wax_cold.out.A_idle_eff_m2 > 5.0 * s_wax_hot.out.A_idle_eff_m2) &&
                 (fabs(s_limp.out.throt_angle_deg - s_limp.cfg.etc_limp_deg) < 0.2);
        pass_all &= ok;
        printf("  IA-2 (Idle/Limp)   : IACV=%.1fg/s Wax(Cold=%.0fmm2 Hot=%.0fmm2) Limp=%.1fdeg -> %s\n",
               s_stp.out.mdot_idle_kgs * 1e3,
               s_wax_cold.out.A_idle_eff_m2 * 1e6, s_wax_hot.out.A_idle_eff_m2 * 1e6,
               s_limp.out.throt_angle_deg, ok ? "PASS" : "FAIL");
    }

    /* IA-3: Unmetered Vacuum Leak Fault (Total Air > MAF Air & High Idle MAP) */
    {
        IntakeAirState s_ok, s_leak;
        core_intake_init(&s_ok,   THROT_CABLE, IDLE_IACV_PWM_ROTARY, FAL_PORT_EFI);
        core_intake_init(&s_leak, THROT_CABLE, IDLE_IACV_PWM_ROTARY, FAL_PORT_EFI);
        s_leak.cfg.fault_vac_leak_m2 = 4.0e-5; /* 40 mm^2 hose off */

        IntakeSocketIn in = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .T_coolant_K = 363.15,
            .v_bus_V = 13.8, .throttle_cmd = 0.0, .iacv_cmd = 0.25,
            .mdot_eng_demand_kgs = 0.004
        };
        for (int i = 0; i < 400; i++) {
            core_intake_step(&s_ok,   &in, 0.001);
            core_intake_step(&s_leak, &in, 0.001);
        }
        int ok = (s_leak.out.mdot_leak_kgs > 0.001) &&
                 (s_leak.out.mdot_total_in_kgs > s_leak.out.mdot_maf_kgs) &&
                 (s_leak.out.p_man_pa > s_ok.out.p_man_pa + 5.0e3);
        pass_all &= ok;
        printf("  IA-3 (Vac Leak)    : OK(MAP=%.1fkPa) Leak(MAP=%.1fkPa MAF=%.1fg/s Leak=%.1fg/s) -> %s\n",
               s_ok.out.p_man_pa * 1e-3, s_leak.out.p_man_pa * 1e-3,
               s_leak.out.mdot_maf_kgs * 1e3, s_leak.out.mdot_leak_kgs * 1e3,
               ok ? "PASS" : "FAIL");
    }

    printf("Intake Air Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

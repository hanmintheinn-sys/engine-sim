#include <stdio.h>
#include <math.h>
#include "../src/core_ecu_control.h"

int main(void) {
    int pass_all = 1;
    printf("=== Virtual ECU Control Strategy (Maps, O2 Trim, PIDs, Limp) Verification ===\n");

    /* ECUC-1: 2D VE/Ign Maps, Battery Dwell, Knock Retard & O2 STFT/LTFT Closed-Loop */
    {
        EcuCtrlState ecu;
        core_ecuc_init(&ecu, ECUC_ENG_SI_GASOLINE);

        EcuCtrlSocketIn in = {
            .sync_ok = 1, .rpm = 2500.0, .pedal_frac = 0.25,
            .p_map_pa = 65000.0, .T_iat_K = 298.15, .T_clt_K = 363.15,
            .v_batt_V = 10.0, .lambda_meas = 1.0, .p_boost_pa = 101325.0,
            .p_rail_pa = 3.5e5
        };
        core_ecuc_step(&ecu, &in, 0.01);
        double dw_10v = ecu.out.dwell_s;
        double ve_lo  = ecu.out.ve_est;
        double adv_0  = ecu.out.ign_adv_deg;

        /* Higher load + 14V + knock event */
        in.v_batt_V       = 14.0;
        in.p_map_pa       = 150000.0;
        in.knock_detected = 1;
        core_ecuc_step(&ecu, &in, 0.01);
        double dw_14v = ecu.out.dwell_s;
        double ve_hi  = ecu.out.ve_est;
        double kr_1   = ecu.out.knock_retard_deg;

        /* Closed-loop O2 STFT/LTFT correcting a -15% lean injector disturbance over 6.0 s */
        in.p_map_pa       = 65000.0;
        in.knock_detected = 0;
        double lam_plant  = 1.0 / 0.85;
        for (int i = 0; i < 600; i++) {
            in.lambda_meas = lam_plant;
            core_ecuc_step(&ecu, &in, 0.01);
            double trim = (1.0 + ecu.out.stft) * (1.0 + ecu.out.ltft);
            lam_plant = 1.0 / (0.85 * trim);
        }

        int ok = (ve_hi > ve_lo + 0.15) && (dw_10v > dw_14v + 1.0e-3) &&
                 (kr_1 >= 2.9) && (adv_0 > 20.0) &&
                 (fabs(lam_plant - 1.0) < 0.02) &&
                 (ecu.out.ltft > 0.08) && (ecu.out.closed_loop_active == 1);
        pass_all &= ok;
        printf("  ECUC-1 (Maps/O2)  : VE(%.2f->%.2f) Dwl(%.1f->%.1fms) KR=%.1fdeg O2(lam=%.3f STFT=%+.1f%% LTFT=%+.1f%%) -> %s\n",
               ve_lo, ve_hi, dw_10v * 1e3, dw_14v * 1e3, kr_1, lam_plant,
               ecu.out.stft * 100.0, ecu.out.ltft * 100.0, ok ? "PASS" : "FAIL");
    }

    /* ECUC-2: Idle Speed PID Recovery (A/C Step Load) & Turbo Wastegate Boost PID */
    {
        EcuCtrlState ecu;
        core_ecuc_init(&ecu, ECUC_ENG_SI_GASOLINE);

        /* Simple crank plant for idle PID verification */
        double rpm = 700.0;
        double dt  = 0.01;
        EcuCtrlSocketIn in = {
            .sync_ok = 1, .pedal_frac = 0.0, .p_map_pa = 35000.0,
            .T_iat_K = 298.15, .T_clt_K = 363.15, .v_batt_V = 13.8,
            .lambda_meas = 1.0, .p_boost_pa = 101325.0, .p_rail_pa = 3.5e5
        };

        for (int i = 0; i < 300; i++) { /* 3.0 s no A/C */
            in.rpm = rpm;
            core_ecuc_step(&ecu, &in, dt);
            double tau_eng = 120.0 * ecu.out.etc_cmd;
            double tau_ld  = 12.0 + 0.008 * rpm;
            rpm += ((tau_eng - tau_ld) / 0.25) * (60.0 / 6.2831853) * dt;
        }
        double rpm_no_ac = rpm;
        double etc_no_ac = ecu.out.etc_cmd;

        for (int i = 0; i < 400; i++) { /* 4.0 s with +12 Nm A/C clutch load */
            in.rpm = rpm;
            core_ecuc_step(&ecu, &in, dt);
            double tau_eng = 120.0 * ecu.out.etc_cmd;
            double tau_ld  = 24.0 + 0.008 * rpm;
            rpm += ((tau_eng - tau_ld) / 0.25) * (60.0 / 6.2831853) * dt;
        }
        double rpm_ac = rpm;
        double etc_ac = ecu.out.etc_cmd;

        /* Wastegate PID: underboost (closed) vs overboost (open) */
        EcuCtrlState ecu_wg;
        core_ecuc_init(&ecu_wg, ECUC_ENG_SI_GASOLINE);
        EcuCtrlSocketIn in_wg = in;
        in_wg.rpm = 3500.0; in_wg.pedal_frac = 1.0; in_wg.p_boost_pa = 1.4e5;
        for (int i = 0; i < 50; i++) core_ecuc_step(&ecu_wg, &in_wg, 0.01);
        double wg_low = ecu_wg.out.wg_cmd;

        in_wg.p_boost_pa = 2.3e5; /* 0.3 bar over target 2.0 bar */
        for (int i = 0; i < 100; i++) core_ecuc_step(&ecu_wg, &in_wg, 0.01);
        double wg_hi = ecu_wg.out.wg_cmd;

        int ok = (fabs(rpm_no_ac - 800.0) < 15.0) && (fabs(rpm_ac - 800.0) < 15.0) &&
                 (etc_ac > etc_no_ac + 0.08) && (wg_low < 0.05) && (wg_hi > 0.70);
        pass_all &= ok;
        printf("  ECUC-2 (Idle/WG)  : Idle(%.0f->%.0fRPM ETC=%.2f->%.2f) WG(low=%.2f over=%.2f) -> %s\n",
               rpm_no_ac, rpm_ac, etc_no_ac, etc_ac, wg_low, wg_hi, ok ? "PASS" : "FAIL");
    }

    /* ECUC-3: CRDI SCV Rail PID, Rev Limiter Fuel/Spark Cut & Limp-Home Derate */
    {
        EcuCtrlState dsl;
        core_ecuc_init(&dsl, ECUC_ENG_CI_DIESEL);

        double p_rail = 3.5e7; /* 350 bar start */
        EcuCtrlSocketIn in_d = {
            .sync_ok = 1, .rpm = 2500.0, .pedal_frac = 0.70,
            .p_map_pa = 1.8e5, .T_iat_K = 315.0, .T_clt_K = 363.15,
            .v_batt_V = 14.0, .p_boost_pa = 1.8e5
        };
        for (int i = 0; i < 300; i++) { /* 1.5 s closed-loop rail tracking */
            in_d.p_rail_pa = p_rail;
            core_ecuc_step(&dsl, &in_d, 0.005);
            p_rail += ((1.8e8 * dsl.out.scv_duty - p_rail) / 0.08) * 0.005;
        }
        double p_rail_err = fabs(p_rail - dsl.out.p_rail_tgt_pa);

        /* Rev Limiter & Limp-Home on SI Gasoline ECU */
        EcuCtrlState gas;
        core_ecuc_init(&gas, ECUC_ENG_SI_GASOLINE);
        EcuCtrlSocketIn in_g = {
            .sync_ok = 1, .rpm = 6700.0, .pedal_frac = 1.0,
            .p_map_pa = 1.0e5, .T_iat_K = 298.15, .T_clt_K = 363.15,
            .v_batt_V = 14.0, .lambda_meas = 0.85, .p_boost_pa = 1.8e5,
            .p_rail_pa = 3.5e5
        };
        core_ecuc_step(&gas, &in_g, 0.01);
        int rev_ok = (gas.out.rev_limit_active == 1) &&
                     (gas.out.inj_pw_s == 0.0) && (gas.out.spark_enable == 0);

        /* Limp-Home Derate: pedal=1.0 capped to <=0.25, RPM capped at 2500 */
        in_g.limp_home_in = 1;
        in_g.rpm          = 2000.0;
        core_ecuc_step(&gas, &in_g, 0.01);
        double etc_limp   = gas.out.etc_cmd;
        double boost_limp = gas.out.p_boost_tgt_pa;

        in_g.rpm = 2600.0; /* exceeds 2500 RPM limp ceiling */
        core_ecuc_step(&gas, &in_g, 0.01);
        int limp_ok = (etc_limp <= 0.2501) && (boost_limp <= 1.1501e5) &&
                      (gas.out.rev_limit_active == 1) && (gas.out.limp_active == 1);

        int ok = (p_rail_err < 1.5e6) && (p_rail > 1.15e8) && rev_ok && limp_ok;
        pass_all &= ok;
        printf("  ECUC-3 (CRDI/Limp): Rail=%.0f/%.0fbar(SCV=%.2f) RevCut=%d Limp(ETC=%.2f Cut@2600=%d) -> %s\n",
               p_rail * 1e-5, dsl.out.p_rail_tgt_pa * 1e-5, dsl.out.scv_duty,
               rev_ok, etc_limp, gas.out.rev_limit_active, ok ? "PASS" : "FAIL");
    }

    printf("ECU Control Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

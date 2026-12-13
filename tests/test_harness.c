#include <stdio.h>
#include <math.h>
#include "../src/core_harness.h"

int main(void) {
    int pass_all = 1;
    printf("=== Wire & Harness Layer (SI + Fault Injection) Verification ===\n");

    /* WH-1: Copper Wire R(T) & Ground Offset (Single-Ended Shift vs Diff Rejection) */
    {
        HarnessState h0, h_load;
        core_harness_init_default(&h0);
        core_harness_init_default(&h_load);

        double r_20c  = core_harness_copper_R(2.0, 0.5e-6, 293.15);
        double r_120c = core_harness_copper_R(2.0, 0.5e-6, 393.15);

        HarnessSocketIn in0 = { .T_harness_K = 333.15, .v_batt_V = 13.8, .I_gnd_return_A = 0.0 };
        in0.v_sens_eng_V[HPIN_MAP] = 2.50;
        in0.v_sens_eng_V[HPIN_CKP] = 2.50;

        HarnessSocketIn in150 = in0;
        in150.I_gnd_return_A = 150.0; /* 150 A starter/alt ground return */

        for (int i = 0; i < 50; i++) {
            core_harness_step(&h0,     &in0,   0.001);
            core_harness_step(&h_load, &in150, 0.001);
        }

        double shift_map = h_load.out.v_sens_ecu_V[HPIN_MAP] - h0.out.v_sens_ecu_V[HPIN_MAP];
        double shift_ckp = fabs(h_load.out.v_sens_ecu_V[HPIN_CKP] - h0.out.v_sens_ecu_V[HPIN_CKP]);
        int ok = (fabs((r_120c / r_20c) - 1.393) < 0.005) &&
                 (h_load.out.v_gnd_offset_V > 0.35) &&
                 (fabs(shift_map - h_load.out.v_gnd_offset_V) < 0.01) &&
                 (shift_ckp < 1e-12);
        pass_all &= ok;
        printf("  WH-1 (R(T)/GND)  : R120/R20=%.3f Vgnd=%.3fV dMAP=%.3fV dCKP=%.1eV -> %s\n",
               r_120c / r_20c, h_load.out.v_gnd_offset_V, shift_map, shift_ckp,
               ok ? "PASS" : "FAIL");
    }

    /* WH-2: Stray RC Lag (1-tau = 63.2%) & Corroded Actuator Connector Drop */
    {
        HarnessState h_rc, h_clean, h_corr;
        core_harness_init_default(&h_rc);
        core_harness_init_default(&h_clean);
        core_harness_init_default(&h_corr);

        /* High-Z sensor line: R_src = 2000 Ohm, C_stray = 50 nF -> tau ~ 100 us */
        h_rc.cfg.sens[HPIN_O2].r_src_Ohm = 2000.0;
        h_rc.cfg.sens[HPIN_O2].c_stray_F = 50.0e-9;

        HarnessSocketIn in_rc = { .T_harness_K = 298.15, .v_batt_V = 13.8 };
        in_rc.v_sens_eng_V[HPIN_O2] = 5.0;

        for (int i = 0; i < 10; i++) core_harness_step(&h_rc, &in_rc, 1.0e-5); /* 100 us */
        double v_1tau = h_rc.out.v_sens_ecu_V[HPIN_O2];
        for (int i = 0; i < 90; i++) core_harness_step(&h_rc, &in_rc, 1.0e-5); /* 1.0 ms */
        double v_10tau = h_rc.out.v_sens_ecu_V[HPIN_O2];

        h_corr.cfg.act[HPACT_INJ1].fault = WIRE_FAULT_HIGH_RES;
        HarnessSocketIn in_act = { .T_harness_K = 313.15, .v_batt_V = 13.8 };
        in_act.v_act_ecu_V[HPACT_INJ1] = 13.8;
        for (int i = 0; i < 20; i++) {
            core_harness_step(&h_clean, &in_act, 0.001);
            core_harness_step(&h_corr,  &in_act, 0.001);
        }

        int ok = (v_1tau > 3.00 && v_1tau < 3.30) && (v_10tau > 4.90) &&
                 (h_clean.out.v_act_eng_V[HPACT_INJ1] > 13.0) &&
                 (h_corr.out.v_act_eng_V[HPACT_INJ1] < 10.0) &&
                 (h_corr.act_st[HPACT_INJ1].P_loss_W > 2.5);
        pass_all &= ok;
        printf("  WH-2 (RC/Corr)   : RC(1tau=%.2fV 10tau=%.2fV) Inj(OK=%.2fV Corr=%.2fV P=%.1fW) -> %s\n",
               v_1tau, v_10tau, h_clean.out.v_act_eng_V[HPACT_INJ1],
               h_corr.out.v_act_eng_V[HPACT_INJ1], h_corr.act_st[HPACT_INJ1].P_loss_W,
               ok ? "PASS" : "FAIL");
    }

    /* WH-3: Pin-Level Faults (Open, Short-GND, Short-VBATT, Pin-Swap) */
    {
        HarnessState h;
        core_harness_init_default(&h);

        h.cfg.sens[HPIN_CLT].fault = WIRE_FAULT_OPEN;
        h.cfg.sens[HPIN_MAP].fault = WIRE_FAULT_SHORT_GND;
        h.cfg.sens[HPIN_IAT].fault = WIRE_FAULT_SHORT_VBATT;
        core_harness_swap_sens_pins(&h, HPIN_TPS1, HPIN_TPS2);

        HarnessSocketIn in = { .T_harness_K = 298.15, .v_batt_V = 13.8 };
        in.v_sens_eng_V[HPIN_CLT]  = 1.50;
        in.v_sens_eng_V[HPIN_MAP]  = 2.80;
        in.v_sens_eng_V[HPIN_IAT]  = 2.10;
        in.v_sens_eng_V[HPIN_TPS1] = 1.20;
        in.v_sens_eng_V[HPIN_TPS2] = 3.80;

        for (int i = 0; i < 50; i++) core_harness_step(&h, &in, 0.001);

        int ok = (h.out.v_sens_ecu_V[HPIN_CLT] > 4.95) &&
                 (h.out.v_sens_ecu_V[HPIN_MAP] < 0.01) &&
                 (h.sens_st[HPIN_IAT].v_node_V > 13.5) &&
                 (fabs(h.out.v_sens_ecu_V[HPIN_IAT] - 5.5) < 1e-6) &&
                 (fabs(h.out.v_sens_ecu_V[HPIN_TPS1] - 3.80) < 0.02) &&
                 (fabs(h.out.v_sens_ecu_V[HPIN_TPS2] - 1.20) < 0.02);
        pass_all &= ok;
        printf("  WH-3 (PinFaults) : OpenCLT=%.2fV ShGndMAP=%.2fV ShVbIAT=%.1fV(clmp=%.1fV) SwapTPS=%.2f/%.2fV -> %s\n",
               h.out.v_sens_ecu_V[HPIN_CLT], h.out.v_sens_ecu_V[HPIN_MAP],
               h.sens_st[HPIN_IAT].v_node_V, h.out.v_sens_ecu_V[HPIN_IAT],
               h.out.v_sens_ecu_V[HPIN_TPS1], h.out.v_sens_ecu_V[HPIN_TPS2],
               ok ? "PASS" : "FAIL");
    }

    printf("Wire/Harness Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

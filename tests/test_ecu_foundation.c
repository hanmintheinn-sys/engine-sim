#include <stdio.h>
#include <math.h>
#include "../src/core_ecu_foundation.h"

int main(void) {
    int pass_all = 1;
    printf("=== ECU Foundation (Sync, Analog, Fault Diag, CPU) Verification ===\n");

    /* ECU-1: 60-2 CKP Missing-Tooth Sync + CMP 720-deg Phase Lock @ 1200 RPM */
    {
        EcuFoundationState ecu;
        core_ecu_init_default(&ecu);

        double dt = 1.0e-5; /* 50 us capture resolution */
        double rpm_true = 1200.0;
        double deg_per_s = (rpm_true / 60.0) * 360.0;

        EcuSocketIn in = {0};
        in.kick_wdt = 1;
        for (int c = 0; c < ECU_ADC_CHANNELS; c++) in.adc_raw[c] = 2048;
        in.adc_raw[ECU_ADC_VBATT] = 2825; /* ~13.8V */

        for (int i = 0; i < 15000; i++) { /* 0.15 s = 3 crank revs */
            double ang720 = fmod(i * dt * deg_per_s, 720.0);
            double ang360 = fmod(ang720, 360.0);
            int tooth = (int)(ang360 / 6.0);
            double frac = fmod(ang360, 6.0) / 6.0;
            /* 60-2: teeth 58 and 59 are missing */
            in.ckp_dig = (tooth < 58 && frac < 0.5) ? 1 : 0;
            /* CMP high during first 30 deg of 720-deg cycle */
            in.cmp_dig = (ang720 < 30.0) ? 1 : 0;
            core_ecu_step(&ecu, &in, dt);
        }
        int ok = (ecu.out.sync_mode == ECU_SYNC_FULL_720) &&
                 (fabs(ecu.out.rpm - 1200.0) < 25.0);
        pass_all &= ok;
        printf("  ECU-1 (CKP/CMP)   : sync=%d rpm=%.1f (expected 1200) ang=%.1fdeg -> %s\n",
               (int)ecu.out.sync_mode, ecu.out.rpm, ecu.out.crank_angle_deg,
               ok ? "PASS" : "FAIL");
    }

    /* ECU-2: Analog Read + CLT Open & TPS Correlation Fault -> DTC, MIL & Limp-Home */
    {
        EcuFoundationState ecu;
        core_ecu_init_default(&ecu);

        EcuSocketIn in = {0};
        in.kick_wdt = 1;
        in.adc_raw[ECU_ADC_MAP]   = 2048; /* 2.50 V */
        in.adc_raw[ECU_ADC_TPS1]  = 1638; /* 2.00 V */
        in.adc_raw[ECU_ADC_TPS2]  = 1638; /* 2.00 V -> sum 4.0 V != 5.0 V (FAULT!) */
        in.adc_raw[ECU_ADC_CLT]   = 4090; /* 4.99 V -> Open circuit (FAULT!) */
        in.adc_raw[ECU_ADC_IAT]   = 2048;
        in.adc_raw[ECU_ADC_VBATT] = 2825;

        for (int i = 0; i < 100; i++) { /* 100 ms = 10 diag ticks */
            core_ecu_step(&ecu, &in, 0.001);
        }
        int fault_ok = (ecu.diag.status[DTC_CLT_RANGE] == DTC_ST_CONFIRMED) &&
                       (ecu.diag.status[DTC_TPS_CORR]  == DTC_ST_CONFIRMED) &&
                       (ecu.out.mil_on == 1) && (ecu.out.limp_home == 1) &&
                       (ecu.out.dtc_active_count == 2);

        core_ecu_clear_dtcs(&ecu);
        int clear_ok = (ecu.out.mil_on == 0) && (ecu.out.dtc_active_count == 0);
        int ok = fault_ok && clear_ok;
        pass_all &= ok;
        printf("  ECU-2 (ADC/DTC)   : Faults(cnt=%d MIL=%d Limp=%d) Clear(cnt=%d) -> %s\n",
               fault_ok ? 2 : ecu.out.dtc_active_count, fault_ok ? 1 : 0,
               fault_ok ? 1 : 0, ecu.out.dtc_active_count, ok ? "PASS" : "FAIL");
    }

    /* ECU-3: Deterministic CPU Multi-Rate Scheduler (1/10/100 ms) & Watchdog */
    {
        EcuFoundationState ecu;
        core_ecu_init_default(&ecu);

        EcuSocketIn in = {0};
        in.kick_wdt = 1;
        for (int c = 0; c < ECU_ADC_CHANNELS; c++) in.adc_raw[c] = 2048;
        in.adc_raw[ECU_ADC_VBATT] = 2825;

        for (int i = 0; i < 1000; i++) { /* 1.000 s */
            core_ecu_step(&ecu, &in, 0.001);
        }
        int sched_ok = (ecu.cpu.cnt_1ms == 1000U) &&
                       (ecu.cpu.cnt_10ms == 100U) &&
                       (ecu.cpu.cnt_100ms == 10U) &&
                       (ecu.out.wdt_reset_flag == 0);

        /* Stop kicking WDT for 60 ms -> must trip WDT reset */
        in.kick_wdt = 0;
        for (int i = 0; i < 60; i++) core_ecu_step(&ecu, &in, 0.001);

        int ok = sched_ok && (ecu.out.wdt_reset_flag == 1);
        pass_all &= ok;
        printf("  ECU-3 (CPU/WDT)   : 1ms=%u 10ms=%u 100ms=%u WDT_trip=%d -> %s\n",
               ecu.cpu.cnt_1ms, ecu.cpu.cnt_10ms, ecu.cpu.cnt_100ms,
               ecu.out.wdt_reset_flag, ok ? "PASS" : "FAIL");
    }

    printf("ECU Foundation Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

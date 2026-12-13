#include <stdio.h>
#include <math.h>
#include "../src/core_elec_signal.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Electrical Signal, VR/Schmitt, NTC/Piezo & Boost Injector Verification ===\n");

    /* ES-1: VR Coil Speed Scaling + Schmitt Trigger Hysteresis Noise Rejection */
    {
        VrCoilState vr;
        SchmittState sch;
        core_es_vr_init(&vr);
        core_es_schmitt_init(&sch, 0.2, 0.8, 5.0, 0);

        double pk_lo = 0.0, pk_hi = 0.0;
        for (int i = 0; i < 200; i++) {
            double s = sin(2.0 * PI * (double)i / 40.0);
            double v1 = core_es_vr_step(&vr, 100.0, s, 1e-4);
            if (fabs(v1) > pk_lo) pk_lo = fabs(v1);
        }
        for (int i = 0; i < 200; i++) {
            double s = sin(2.0 * PI * (double)i / 40.0);
            double v2 = core_es_vr_step(&vr, 300.0, s, 1e-4);
            if (fabs(v2) > pk_hi) pk_hi = fabs(v2);
        }

        int b0 = core_es_schmitt_step(&sch, 0.0);
        int b1 = core_es_schmitt_step(&sch, 1.2); /* crosses 0.8 V -> HIGH */
        int b2 = core_es_schmitt_step(&sch, 0.5); /* noise dip, stays HIGH (> 0.2 V) */
        int b3 = core_es_schmitt_step(&sch, 0.1); /* drops < 0.2 V -> LOW */

        int ok = (pk_hi > 2.5 * pk_lo) && (b0 == 0 && b1 == 1 && b2 == 1 && b3 == 0);
        pass_all &= ok;
        printf("  ES-1 (VR/Schmitt) : VR(100=%.2fV 300=%.2fV) Schmitt=%d->%d->%d->%d -> %s\n",
               pk_lo, pk_hi, b0, b1, b2, b3, ok ? "PASS" : "FAIL");
    }

    /* ES-2: NTC Resistance/Divider + Harness Open Fault + Piezo Knock Charge ODE */
    {
        NtcSensorState ntc;
        PiezoSensorState pz;
        core_es_ntc_init(&ntc);
        core_es_piezo_init(&pz);

        double v_25c = core_es_ntc_step(&ntc, 298.15, 0.001);
        double v_90c = core_es_ntc_step(&ntc, 363.15, 0.001);
        ntc.harness.fault_open = 1;
        double v_open = core_es_ntc_step(&ntc, 363.15, 0.001);

        double vp_pk = core_es_piezo_step(&pz, 200.0, 1e-4); /* 200 N knock step */
        double vp_dec = 0.0;
        for (int i = 0; i < 40; i++) vp_dec = core_es_piezo_step(&pz, 200.0, 1e-4); /* 4 ms decay */

        int ok = (v_90c < 0.5 * v_25c) && (v_open > 4.9) &&
                 (vp_pk > 3.0) && (vp_dec < 0.2 * vp_pk);
        pass_all &= ok;
        printf("  ES-2 (NTC/Piezo)  : NTC(25C=%.2fV 90C=%.2fV Open=%.2fV) Piezo(pk=%.2fV dec=%.2fV) -> %s\n",
               v_25c, v_90c, v_open, vp_pk, vp_dec, ok ? "PASS" : "FAIL");
    }

    /* ES-3: Boost Converter + CRDI Peak-and-Hold Solenoid & Piezo Injector */
    {
        InjDriverState sol, pzi;
        core_es_inj_init(&sol, INJ_DRV_PEAK_HOLD);
        core_es_inj_init(&pzi, INJ_DRV_PIEZO);

        /* Pre-charge boost capacitors for 20 ms */
        for (int i = 0; i < 2000; i++) {
            core_es_inj_step(&sol, 13.8, 0, 1e-5);
            core_es_inj_step(&pzi, 13.8, 0, 1e-5);
        }
        double vb_sol = sol.v_boost_V;
        double vb_pzi = pzi.v_boost_V;

        /* Fire 1.0 ms injection pulse */
        double i_pk_sol = 0.0;
        for (int i = 0; i < 100; i++) {
            core_es_inj_step(&sol, 13.8, 1, 1e-5);
            core_es_inj_step(&pzi, 13.8, 1, 1e-5);
            if (sol.i_inj_A > i_pk_sol) i_pk_sol = sol.i_inj_A;
        }
        double i_hold_sol = sol.i_inj_A;
        double lift_sol   = sol.needle_open;
        double lift_pzi   = pzi.needle_open;

        int ok = (vb_sol > 75.0) && (vb_pzi > 110.0) &&
                 (i_pk_sol >= 15.0) && (i_hold_sol < 8.0) &&
                 (lift_sol > 0.9) && (lift_pzi > 0.95);
        pass_all &= ok;
        printf("  ES-3 (Boost/Inj)  : Sol(Vb=%.0fV Ipk=%.1fA Ih=%.1fA lift=%.2f) Piezo(Vb=%.0fV lift=%.2f) -> %s\n",
               vb_sol, i_pk_sol, i_hold_sol, lift_sol, vb_pzi, lift_pzi, ok ? "PASS" : "FAIL");
    }

    printf("Elec Signal Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

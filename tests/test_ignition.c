#include <stdio.h>
#include <math.h>
#include "../src/core_ignition.h"

int main(void) {
    int pass_all = 1;
    printf("=== Inductive Ignition System (SI + Socket Links) Verification ===\n");

    /* IG-1: L/R Dwell Charging (3.0 ms vs 1.0 ms) & Stored/Spark Energy */
    {
        IgnitionCoilState c3, c1;
        core_ign_init_default(&c3);
        core_ign_init_default(&c1);

        IgnitionSocketIn in = { .v_bus_V = 13.8, .p_cyl_pa = 8.0e5, .T_cyl_K = 600.0, .dwell_cmd = 1 };
        for (int i = 0; i < 30; i++) core_ign_step(&c3, &in, 1e-4); /* 3.0 ms */
        for (int i = 0; i < 10; i++) core_ign_step(&c1, &in, 1e-4); /* 1.0 ms */

        double I_3ms = c3.out.I_pri_A;
        double E_3ms = c3.out.E_stored_J;
        double I_1ms = c1.out.I_pri_A;

        in.dwell_cmd = 0; /* Fire */
        core_ign_step(&c3, &in, 1e-4);

        int ok = (I_3ms > 2.0 * I_1ms) && (fabs(E_3ms - 0.5 * c3.cfg.L_pri_H * I_3ms * I_3ms) < 1e-12) &&
                 (c3.out.spark_fired == 1) && (c3.out.E_spark_J > 0.050) && (c3.out.arc_duration_s > 0.001);
        pass_all &= ok;
        printf("  IG-1 (Dwell/Energy) : I_3ms=%.2fA(E=%.1fmJ) vs I_1ms=%.2fA -> Spark=%.1fmJ(%.2fms) -> %s\n",
               I_3ms, E_3ms * 1e3, I_1ms, c3.out.E_spark_J * 1e3, c3.out.arc_duration_s * 1e3,
               ok ? "PASS" : "FAIL");
    }

    /* IG-2: Paschen Breakdown Voltage & High-Boost Wide-Gap Misfire */
    {
        IgnitionCoilState s_ok, s_wide;
        core_ign_init_default(&s_ok);
        core_ign_init_default(&s_wide);
        s_wide.cfg.plug_gap_m = 0.0018; /* worn 1.8 mm gap */

        IgnitionSocketIn in = { .v_bus_V = 13.8, .p_cyl_pa = 3.0e6, .T_cyl_K = 750.0, .dwell_cmd = 1 };
        for (int i = 0; i < 30; i++) {
            core_ign_step(&s_ok,   &in, 1e-4);
            core_ign_step(&s_wide, &in, 1e-4);
        }
        in.dwell_cmd = 0;
        core_ign_step(&s_ok,   &in, 1e-4);
        core_ign_step(&s_wide, &in, 1e-4);

        int ok = (s_ok.out.spark_fired == 1 && s_ok.out.misfire_flag == 0) &&
                 (s_wide.out.spark_fired == 0 && s_wide.out.misfire_flag == 1) &&
                 (s_wide.out.v_breakdown_V > s_wide.out.v_sec_avail_V);
        pass_all &= ok;
        printf("  IG-2 (Boost/Gap)    : 0.9mm(Vbd=%.1fkV fire=%d) 1.8mm(Vbd=%.1fkV misfire=%d) -> %s\n",
               s_ok.out.v_breakdown_V * 1e-3, s_ok.out.spark_fired,
               s_wide.out.v_breakdown_V * 1e-3, s_wide.out.misfire_flag, ok ? "PASS" : "FAIL");
    }

    /* IG-3: Open Primary Coil & Fouled Plug Faults */
    {
        IgnitionCoilState s_open, s_foul;
        core_ign_init_default(&s_open);
        core_ign_init_default(&s_foul);
        s_open.cfg.fault_open_pri    = 1;
        s_foul.cfg.fault_plug_fouled = 1;

        IgnitionSocketIn in = { .v_bus_V = 13.8, .p_cyl_pa = 8.0e5, .T_cyl_K = 600.0, .dwell_cmd = 1 };
        for (int i = 0; i < 30; i++) {
            core_ign_step(&s_open, &in, 1e-4);
            core_ign_step(&s_foul, &in, 1e-4);
        }
        double I_open = s_open.out.I_pri_A;
        double I_foul = s_foul.out.I_pri_A;

        in.dwell_cmd = 0;
        core_ign_step(&s_open, &in, 1e-4);
        core_ign_step(&s_foul, &in, 1e-4);

        int ok = (fabs(I_open) < 1e-12 && s_open.out.misfire_flag == 1) &&
                 (I_foul > 5.0 && s_foul.out.spark_fired == 0 && s_foul.out.misfire_flag == 1);
        pass_all &= ok;
        printf("  IG-3 (Open/Fouled)  : Open(I=%.1fA mis=%d) Fouled(I=%.1fA Vav=%.1fkV mis=%d) -> %s\n",
               I_open, s_open.out.misfire_flag, I_foul, s_foul.out.v_sec_avail_V * 1e-3,
               s_foul.out.misfire_flag, ok ? "PASS" : "FAIL");
    }

    printf("Ignition Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

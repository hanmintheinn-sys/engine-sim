#include <stdio.h>
#include <math.h>
#include "../src/core_block_head.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Engine Block & Cylinder Head (SI + Socket Links) Verification ===\n");

    /* BH-1: Cast Iron vs Aluminum Block Mass & Bore Thermal Expansion */
    {
        BlockHeadState s_iron, s_alu;
        core_bh_init(&s_iron, MAT_CAST_IRON,    MAT_ALUMINUM_356, 373.15);
        core_bh_init(&s_alu,  MAT_ALUMINUM_356, MAT_ALUMINUM_356, 373.15);

        BlockHeadSocketIn in = {
            .T_coolant_K = 363.15, .coolant_flow_frac = 1.0,
            .T_oil_K = 368.15, .T_amb_K = 298.15
        };
        core_bh_step(&s_iron, &in, 0.001);
        core_bh_step(&s_alu,  &in, 0.001);

        int ok = (s_iron.cfg.m_block_kg > 2.5 * s_alu.cfg.m_block_kg) &&
                 (s_alu.out.d_bore_thermal_m > 1.8 * s_iron.out.d_bore_thermal_m);
        pass_all &= ok;
        printf("  BH-1 (Mass/CTE)   : Iron(m=%.1fkg dB=%.1fum) Alu(m=%.1fkg dB=%.1fum) -> %s\n",
               s_iron.cfg.m_block_kg, s_iron.out.d_bore_thermal_m * 1e6,
               s_alu.cfg.m_block_kg,  s_alu.out.d_bore_thermal_m * 1e6, ok ? "PASS" : "FAIL");
    }

    /* BH-2: Normal Cooling Rejection vs Coolant-Loss Head Warpage & Blown Gasket */
    {
        BlockHeadState s_ok, s_dry;
        core_bh_init(&s_ok,  MAT_CAST_IRON, MAT_ALUMINUM_356, 363.15);
        core_bh_init(&s_dry, MAT_CAST_IRON, MAT_ALUMINUM_356, 363.15);

        BlockHeadSocketIn in_ok = {
            .Q_comb_head_W = 12000.0, .Q_fric_block_W = 8000.0,
            .T_coolant_K = 363.15, .coolant_flow_frac = 1.0,
            .T_oil_K = 368.15, .T_amb_K = 298.15
        };
        BlockHeadSocketIn in_dry = in_ok;
        in_dry.coolant_flow_frac = 0.0;

        for (int i = 0; i < 2000; i++) { /* 100 s */
            core_bh_step(&s_ok,  &in_ok,  0.05);
            core_bh_step(&s_dry, &in_dry, 0.05);
        }
        int ok = (s_ok.out.T_head_K > s_ok.out.T_block_K) &&
                 (s_ok.out.Q_to_coolant_W > 15000.0) &&
                 (s_ok.out.gasket_blown_flag == 0) &&
                 (s_dry.out.head_warp_m > 5.0e-5) &&
                 (s_dry.out.gasket_blown_flag == 1) &&
                 (s_dry.out.gasket_leak_area_m2 > 0.0);
        pass_all &= ok;
        printf("  BH-2 (Therm/Warp) : OK(Th=%.1fK Qcool=%.0fW blown=%d) Dry(Th=%.1fK warp=%.2fmm blown=%d) -> %s\n",
               s_ok.out.T_head_K, s_ok.out.Q_to_coolant_W, s_ok.out.gasket_blown_flag,
               s_dry.out.T_head_K, s_dry.out.head_warp_m * 1e3, s_dry.out.gasket_blown_flag,
               ok ? "PASS" : "FAIL");
    }

    /* BH-3: Block Mount Vibration & Structural Knock Sensor Acceleration */
    {
        BlockHeadState s_smooth, s_knock;
        core_bh_init(&s_smooth, MAT_CAST_IRON, MAT_ALUMINUM_356, 363.15);
        core_bh_init(&s_knock,  MAT_CAST_IRON, MAT_ALUMINUM_356, 363.15);

        double dt = 1e-4;
        double pk_smooth = 0.0, pk_knock = 0.0, pk_y = 0.0;
        for (int i = 0; i < 500; i++) {
            double t = i * dt;
            BlockHeadSocketIn in_s = {
                .T_coolant_K = 363.15, .coolant_flow_frac = 1.0,
                .T_oil_K = 368.15, .T_amb_K = 298.15,
                .F_shaking_N = 1500.0 * sin(2.0 * PI * 15.0 * t),
                .F_comb_impact_N = 20.0
            };
            BlockHeadSocketIn in_k = in_s;
            /* Sharp knock impulse at t = 10 ms */
            in_k.F_comb_impact_N = (i >= 100 && i < 105) ? 4000.0 : 20.0;

            core_bh_step(&s_smooth, &in_s, dt);
            core_bh_step(&s_knock,  &in_k, dt);

            if (fabs(s_smooth.out.a_knock_sensor_ms2) > pk_smooth)
                pk_smooth = fabs(s_smooth.out.a_knock_sensor_ms2);
            if (fabs(s_knock.out.a_knock_sensor_ms2) > pk_knock)
                pk_knock = fabs(s_knock.out.a_knock_sensor_ms2);
            if (fabs(s_smooth.out.y_mount_m) > pk_y)
                pk_y = fabs(s_smooth.out.y_mount_m);
        }
        int ok = (pk_knock > 50.0) && (pk_knock > 10.0 * pk_smooth) && (pk_y > 1e-4);
        pass_all &= ok;
        printf("  BH-3 (Vib/Knock)  : MountY=%.2fmm KnockAccel(Smooth=%.1f vs Knock=%.1f m/s^2) -> %s\n",
               pk_y * 1e3, pk_smooth, pk_knock, ok ? "PASS" : "FAIL");
    }

    printf("Block/Head Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

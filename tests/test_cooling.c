#include <stdio.h>
#include <math.h>
#include "../src/core_cooling.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Engine Cooling System (SI) Verification ===\n");

    /* CL-1: Cold Warm-Up & Wax Thermostat Temperature Regulation */
    {
        CoolingState st;
        core_cooling_init(&st, WP_DRV_BELT, 300.15);
        double w_2500 = 2500.0 * 2.0 * PI / 60.0;

        for (int i = 0; i < 2400; i++) { /* 120 s */
            core_cooling_step(&st, w_2500, 0.0, 18000.0, 20.0, 298.15, 0.05);
        }
        int ok = (st.T_eng_K >= 355.0 && st.T_eng_K <= 370.0) &&
                 (st.thermo_open_frac > 0.05 && st.thermo_open_frac < 0.99) &&
                 (st.T_rad_K < st.T_eng_K) && (st.boiling_flag == 0);
        pass_all &= ok;
        printf("  CL-1 (Thermostat)  : T_eng=%.1fK(%.1fC) T_rad=%.1fK open=%.2f -> %s\n",
               st.T_eng_K, st.T_eng_K - 273.15, st.T_rad_K, st.thermo_open_frac,
               ok ? "PASS" : "FAIL");
    }

    /* CL-2: Electric Fan at Idle vs Stuck-Closed Thermostat Boiling Fault */
    {
        CoolingState s_ok, s_stuck;
        core_cooling_init(&s_ok,    WP_DRV_BELT, 365.15);
        core_cooling_init(&s_stuck, WP_DRV_BELT, 365.15);
        s_stuck.cfg.fault_thermo_stuck_closed = 1;

        double w_800 = 800.0 * 2.0 * PI / 60.0;
        for (int i = 0; i < 2000; i++) { /* 100 s idle, v_veh = 0 m/s */
            core_cooling_step(&s_ok,    w_800, 0.0, 8000.0, 0.0, 298.15, 0.05);
            core_cooling_step(&s_stuck, w_800, 0.0, 8000.0, 0.0, 298.15, 0.05);
        }
        int ok = (s_ok.fan_duty > 0.05) && (s_ok.boiling_flag == 0) &&
                 (s_ok.T_eng_K < 376.0) &&
                 (s_stuck.boiling_flag == 1) && (s_stuck.overheat_flag == 1) &&
                 (s_stuck.T_eng_K > s_stuck.T_boil_K);
        pass_all &= ok;
        printf("  CL-2 (Fan/Boil)    : OK(T=%.1fK fan=%.2f boil=%d) Stuck(T=%.1fK Tboil=%.1fK boil=%d) -> %s\n",
               s_ok.T_eng_K, s_ok.fan_duty, s_ok.boiling_flag,
               s_stuck.T_eng_K, s_stuck.T_boil_K, s_stuck.boiling_flag,
               ok ? "PASS" : "FAIL");
    }

    /* CL-3: Water Pump Drive Link (Belt vs Electric @ 0 RPM vs Broken Drive) */
    {
        CoolingState s_belt, s_elec, s_brk;
        core_cooling_init(&s_belt, WP_DRV_BELT,     360.15);
        core_cooling_init(&s_elec, WP_DRV_ELECTRIC, 360.15);
        core_cooling_init(&s_brk,  WP_DRV_BELT,     360.15);
        s_brk.cfg.fault_drive_broken = 1;

        double w_2000 = 2000.0 * 2.0 * PI / 60.0;
        core_cooling_step(&s_belt, w_2000, 0.0, 10000.0, 10.0, 298.15, 0.01);
        core_cooling_step(&s_elec, 0.0,    0.8, 10000.0,  0.0, 298.15, 0.01);
        core_cooling_step(&s_brk,  w_2000, 0.0, 10000.0, 10.0, 298.15, 0.01);

        int ok = (s_belt.Q_pump_m3s > 5e-4) && (s_belt.tau_crank_drag_Nm > 0.2) &&
                 (s_elec.Q_pump_m3s > 5e-4) && (fabs(s_elec.tau_crank_drag_Nm) < 1e-12) &&
                 (fabs(s_brk.Q_pump_m3s) < 1e-12) && (fabs(s_brk.tau_crank_drag_Nm) < 1e-12);
        pass_all &= ok;
        printf("  CL-3 (Drive Link)  : Belt(Q=%.2fL/s T=%.2fNm) Elec@0(Q=%.2fL/s) Brk(Q=%.2fL/s) -> %s\n",
               s_belt.Q_pump_m3s * 1e3, s_belt.tau_crank_drag_Nm,
               s_elec.Q_pump_m3s * 1e3, s_brk.Q_pump_m3s * 1e3, ok ? "PASS" : "FAIL");
    }

    printf("Cooling Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

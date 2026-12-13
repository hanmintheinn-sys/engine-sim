#include <stdio.h>
#include <math.h>
#include "../src/core_fuel_delivery.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Fuel Delivery System (SI + Socket Links) Verification ===\n");

    /* FD-1: Port EFI (Gasoline) — LP Pump + Filter + Pipe -> 3.5 bar Rail */
    {
        FuelDeliveryState st;
        core_fuel_init(&st, FUEL_SYS_PORT_EFI, FUEL_GASOLINE);

        FuelSocketIn in = {0};
        in.v_bus_V          = 13.8;
        in.lp_pump_duty     = 1.0;
        in.prv_setpoint_pa  = 3.5e5; /* 3.5 bar */
        in.Q_inj_demand_m3s = 1.2e-5;
        in.T_fuel_K         = 300.15;

        for (int i = 0; i < 500; i++) core_fuel_step(&st, &in, 0.001);

        int ok = (fabs(st.out.p_rail_pa - 3.5e5) < 0.25e5) &&
                 (st.out.dp_filter_pa > 0.0) && (st.out.dp_pipe_pa > 0.0) &&
                 (st.out.I_elec_draw_A > 4.0) && (st.out.starved_flag == 0);
        pass_all &= ok;
        printf("  FD-1 (Port EFI)   : P_rail=%.2fbar dP_filt=%.2fbar I=%.1fA mdot=%.2fg/s -> %s\n",
               st.out.p_rail_pa * 1e-5, st.out.dp_filter_pa * 1e-5,
               st.out.I_elec_draw_A, st.out.mdot_inj_kgs * 1e3, ok ? "PASS" : "FAIL");
    }

    /* FD-2: CRDI Common Rail (Diesel) — Gear HP Pump + SCV -> 1200 bar + Drive Drag */
    {
        FuelDeliveryState st;
        core_fuel_init(&st, FUEL_SYS_CRDI, FUEL_DIESEL);

        FuelSocketIn in = {0};
        in.omega_drive_rads = 2000.0 * 2.0 * PI / 60.0;
        in.v_bus_V          = 14.0;
        in.lp_pump_duty     = 1.0;
        in.scv_duty         = 0.85;
        in.prv_setpoint_pa  = 1.2e8;  /* 1200 bar */
        in.Q_inj_demand_m3s = 6.0e-6;
        in.T_fuel_K         = 313.15;

        for (int i = 0; i < 1000; i++) core_fuel_step(&st, &in, 0.001);

        int ok = (st.out.p_rail_pa >= 1.15e8 && st.out.p_rail_pa <= 1.30e8) &&
                 (st.out.tau_drive_drag_Nm > 5.0) && (st.out.starved_flag == 0);
        pass_all &= ok;
        printf("  FD-2 (CRDI Rail)  : P_rail=%.0fbar T_drag=%.1fNm P_mech=%.0fW -> %s\n",
               st.out.p_rail_pa * 1e-5, st.out.tau_drive_drag_Nm, st.out.P_pump_mech_W,
               ok ? "PASS" : "FAIL");
    }

    /* FD-3: Clogged Filter (99.8%) Starvation & Rail Pressure Collapse */
    {
        FuelDeliveryState st;
        core_fuel_init(&st, FUEL_SYS_CRDI, FUEL_DIESEL);
        st.cfg.filter_clog_frac = 0.998;

        FuelSocketIn in = {0};
        in.omega_drive_rads = 2000.0 * 2.0 * PI / 60.0;
        in.v_bus_V          = 14.0;
        in.lp_pump_duty     = 1.0;
        in.scv_duty         = 0.85;
        in.prv_setpoint_pa  = 1.2e8;
        in.Q_inj_demand_m3s = 6.0e-6;
        in.T_fuel_K         = 313.15;

        for (int i = 0; i < 1000; i++) core_fuel_step(&st, &in, 0.001);

        int ok = (st.out.starved_flag == 1) && (st.out.p_rail_pa < 1.0e5);
        pass_all &= ok;
        printf("  FD-3 (Filter Clog): P_rail=%.2fbar starved=%d Q_inj=%.2fcc/s -> %s\n",
               st.out.p_rail_pa * 1e-5, st.out.starved_flag, st.out.Q_inj_actual_m3s * 1e6,
               ok ? "PASS" : "FAIL");
    }

    printf("Fuel Delivery Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

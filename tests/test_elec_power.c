#include <stdio.h>
#include <math.h>
#include "../src/core_elec_power.h"

int main(void) {
    int pass_all = 1;
    printf("=== Automotive Electrical Power (SI) Verification ===\n");

    /* EP-1: Battery Cell Arrhenius R(T), Copper Wire R = rho*L/A, Switch Fault */
    {
        ElecPowerSystem sys;
        core_elec_init_default(&sys);
        double r_warm = core_elec_batt_R(&sys.batt);
        sys.batt.T_batt_K = 253.15; /* -20 C cold soak */
        double r_cold = core_elec_batt_R(&sys.batt);

        double r_wire = core_elec_wire_R(&sys.wire_starter);
        double r_sw_ok  = core_elec_switch_R(&sys.sw_starter, 1, 12.6);
        double r_sw_off = core_elec_switch_R(&sys.sw_starter, 0, 12.6);

        int ok = (r_cold > 2.0 * r_warm) &&
                 (r_wire > 0.0009 && r_wire < 0.0012) &&
                 (r_sw_ok < 0.005) && (r_sw_off > 1.0e6);
        pass_all &= ok;
        printf("  EP-1 (Cell/Wire/Sw) : R_batt(25C=%.1fmOhm, -20C=%.1fmOhm) R_wire=%.2fmOhm -> %s\n",
               r_warm * 1e3, r_cold * 1e3, r_wire * 1e3, ok ? "PASS" : "FAIL");
    }

    /* EP-2: Starter Cranking Sag, Wire/Switch Drop & Coulomb Counting */
    {
        ElecPowerSystem sys;
        core_elec_init_default(&sys);
        double soc0 = sys.batt.soc;

        for (int i = 0; i < 500; i++) {
            core_elec_step(&sys, 1, 20.0, 5.0, 0.001); /* 20 rad/s (~191 RPM) */
        }
        int ok = (sys.I_starter_A > 100.0) &&
                 (sys.v_bus_V < sys.v_ocv_V) &&
                 (sys.v_starter_V < sys.v_bus_V) &&
                 (sys.tau_starter_Nm > 30.0) &&
                 (sys.batt.soc < soc0);
        pass_all &= ok;
        printf("  EP-2 (Starter/Sag)  : I_st=%.0fA V_bus=%.2fV V_st=%.2fV T=%.1fNm P_wire=%.1fW -> %s\n",
               sys.I_starter_A, sys.v_bus_V, sys.v_starter_V,
               sys.tau_starter_Nm, sys.P_wire_loss_W, ok ? "PASS" : "FAIL");
    }

    /* EP-3: Alternator + PI Regulator (14.2 V) & Shorted-Field Overvoltage Fault */
    {
        ElecPowerSystem sys_ok, sys_ov;
        core_elec_init_default(&sys_ok);
        core_elec_init_default(&sys_ov);
        sys_ok.batt.soc = 0.75;
        sys_ov.batt.soc = 0.95;
        sys_ov.reg.fault_shorted_field = 1;

        for (int i = 0; i < 1500; i++) {
            core_elec_step(&sys_ok, 0, 250.0, 25.0, 0.001); /* 250 rad/s (~2387 RPM) */
            core_elec_step(&sys_ov, 0, 250.0, 10.0, 0.001);
        }
        int ok = (fabs(sys_ok.v_bus_V - 14.2) < 0.25) &&
                 (sys_ok.I_alt_A > 25.0) && (sys_ok.I_batt_A > 0.0) &&
                 (sys_ok.tau_alt_drag_Nm > 1.0) &&
                 (sys_ov.v_bus_V > 15.2);
        pass_all &= ok;
        printf("  EP-3 (Alt/Reg/OV)   : OK(V=%.2fV I_alt=%.1fA T_drag=%.2fNm) OV_Fault(V=%.2fV) -> %s\n",
               sys_ok.v_bus_V, sys_ok.I_alt_A, sys_ok.tau_alt_drag_Nm,
               sys_ov.v_bus_V, ok ? "PASS" : "FAIL");
    }

    printf("Elec Power Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

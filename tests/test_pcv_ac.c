#include <stdio.h>
#include <math.h>
#include "../src/core_pcv_ac.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== PCV / Crankcase, EVAP Purge & A/C Clutch Load (SI) Verification ===\n");

    /* PA-1: PCV Idle Metering vs Stuck-Open (Leak/Boost Backflow) vs Stuck-Closed (Overpressure) */
    {
        PcvAcState s_ok, s_open, s_closed, s_ok_bst, s_open_bst;
        core_pcv_ac_init(&s_ok,       AC_TYPE_FIXED_CLUTCH);
        core_pcv_ac_init(&s_open,     AC_TYPE_FIXED_CLUTCH);
        core_pcv_ac_init(&s_closed,   AC_TYPE_FIXED_CLUTCH);
        core_pcv_ac_init(&s_ok_bst,   AC_TYPE_FIXED_CLUTCH);
        core_pcv_ac_init(&s_open_bst, AC_TYPE_FIXED_CLUTCH);

        s_open.cfg.fault_pcv_stuck_open     = 1;
        s_closed.cfg.fault_pcv_stuck_closed = 1;
        s_open_bst.cfg.fault_pcv_stuck_open = 1;

        PcvAcSocketIn in_idle = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .p_intake_man_pa = 32000.0,
            .T_oil_K = 358.15, .mdot_blowby_kgs = 0.0003,
            .omega_crank_rads = 84.0, .v_bus_V = 13.8
        };
        PcvAcSocketIn in_high_bb = in_idle;
        in_high_bb.mdot_blowby_kgs = 0.0012; /* 1.2 g/s blow-by */

        PcvAcSocketIn in_boost = in_idle;
        in_boost.p_intake_man_pa = 180000.0; /* 1.8 bar abs boost */
        in_boost.mdot_blowby_kgs = 0.0005;

        for (int i = 0; i < 3000; i++) {
            core_pcv_ac_step(&s_ok,       &in_idle,    0.001);
            core_pcv_ac_step(&s_open,     &in_idle,    0.001);
            core_pcv_ac_step(&s_closed,   &in_high_bb, 0.001);
            core_pcv_ac_step(&s_ok_bst,   &in_boost,   0.001);
            core_pcv_ac_step(&s_open_bst, &in_boost,   0.001);
        }

        int ok = (s_ok.out.p_cc_gauge_pa < 0.0) && (s_ok.out.oil_seal_blow_flag == 0) &&
                 (s_open.out.mdot_pcv_kgs > 3.0 * s_ok.out.mdot_pcv_kgs) &&
                 (s_closed.out.p_cc_gauge_pa > 8000.0 && s_closed.out.oil_seal_blow_flag == 1) &&
                 (fabs(s_ok_bst.out.mdot_pcv_kgs) < 1e-12 && s_ok_bst.out.oil_seal_blow_flag == 0) &&
                 (s_open_bst.out.mdot_pcv_kgs < -0.001 && s_open_bst.out.oil_seal_blow_flag == 1);
        pass_all &= ok;
        printf("  PA-1 (PCV/CC)   : OK(Pcc=%.2fkPa pcv=%.2fg/s) Open=%.2fg/s Closed=+%.1fkPa(seal=%d) BstOpen=+%.1fkPa -> %s\n",
               s_ok.out.p_cc_gauge_pa * 1e-3, s_ok.out.mdot_pcv_kgs * 1e3,
               s_open.out.mdot_pcv_kgs * 1e3, s_closed.out.p_cc_gauge_pa * 1e-3,
               s_closed.out.oil_seal_blow_flag, s_open_bst.out.p_cc_gauge_pa * 1e-3,
               ok ? "PASS" : "FAIL");
    }

    /* PA-2: EVAP Canister Purge Flow, HC Depletion & Boost Check Valve */
    {
        PcvAcState st;
        core_pcv_ac_init(&st, AC_TYPE_FIXED_CLUTCH);
        double hc_start = st.canister_hc_kg;

        PcvAcSocketIn in = {
            .p_amb_pa = 101325.0, .T_amb_K = 298.15, .p_intake_man_pa = 40000.0,
            .T_oil_K = 358.15, .mdot_blowby_kgs = 0.0003,
            .omega_crank_rads = 150.0, .v_bus_V = 13.8, .evap_purge_cmd = 0.0
        };
        core_pcv_ac_step(&st, &in, 0.01);
        double evap_off = st.out.mdot_evap_fuel_kgs;

        in.evap_purge_cmd = 0.80;
        for (int i = 0; i < 500; i++) core_pcv_ac_step(&st, &in, 0.01); /* 5.0 s */
        double evap_air  = st.out.mdot_evap_air_kgs;
        double evap_fuel = st.out.mdot_evap_fuel_kgs;
        double hc_after  = st.canister_hc_kg;

        /* Boost check valve blocks purge */
        in.p_intake_man_pa = 160000.0;
        core_pcv_ac_step(&st, &in, 0.01);
        double evap_bst = st.out.mdot_evap_fuel_kgs;

        int ok = (evap_off == 0.0) && (evap_air > 0.0005) && (evap_fuel > 0.00005) &&
                 (hc_after < hc_start - 0.0003) && (evap_bst == 0.0);
        pass_all &= ok;
        printf("  PA-2 (EVAP)     : Air=%.2fg/s HC=%.2fg/s Canister(%.2f->%.2fg) BoostBlk=%.1f -> %s\n",
               evap_air * 1e3, evap_fuel * 1e3, hc_start * 1e3, hc_after * 1e3, evap_bst,
               ok ? "PASS" : "FAIL");
    }

    /* PA-3: A/C Clutch Step Load, Variable Displacement & Seized Compressor Belt Slip */
    {
        PcvAcState s_fix, s_var, s_sz;
        core_pcv_ac_init(&s_fix, AC_TYPE_FIXED_CLUTCH);
        core_pcv_ac_init(&s_var, AC_TYPE_VAR_DISP);
        core_pcv_ac_init(&s_sz,  AC_TYPE_FIXED_CLUTCH);
        s_sz.cfg.fault_ac_seized = 1;

        double w_1000 = 1000.0 * 2.0 * PI / 60.0;
        PcvAcSocketIn in = {
            .p_amb_pa = 101325.0, .T_amb_K = 308.15, .p_intake_man_pa = 35000.0,
            .T_oil_K = 358.15, .omega_crank_rads = w_1000, .v_bus_V = 13.8,
            .ac_clutch_cmd = 0, .ac_disp_cmd = 0.20
        };
        core_pcv_ac_step(&s_fix, &in, 0.005);
        double tau_off = s_fix.out.tau_ac_crank_Nm;
        double i_off   = s_fix.out.I_ac_elec_A;

        in.ac_clutch_cmd = 1;
        for (int i = 0; i < 60; i++) { /* 0.30 s */
            core_pcv_ac_step(&s_fix, &in, 0.005);
            core_pcv_ac_step(&s_var, &in, 0.005);
            core_pcv_ac_step(&s_sz,  &in, 0.005);
        }
        double tau_on   = s_fix.out.tau_ac_crank_Nm;
        double i_on     = s_fix.out.I_ac_elec_A;
        double p_ac     = s_fix.out.P_ac_mech_W;
        double tau_v20  = s_var.out.tau_ac_crank_Nm;

        in.ac_disp_cmd = 0.90;
        for (int i = 0; i < 120; i++) core_pcv_ac_step(&s_var, &in, 0.005);
        double tau_v90  = s_var.out.tau_ac_crank_Nm;

        int ok = (tau_off < 0.5 && i_off == 0.0) &&
                 (tau_on > 12.0 && tau_on < 28.0) && (i_on > 3.5 && i_on < 4.5) &&
                 (p_ac > 1200.0) &&
                 (tau_v90 > 2.5 * tau_v20) &&
                 (s_sz.out.tau_ac_crank_Nm > 60.0 && s_sz.out.ac_belt_slip_flag == 1);
        pass_all &= ok;
        printf("  PA-3 (A/C Load) : Fix(OFF=%.2f ON=%.1fNm I=%.1fA P=%.0fW) Var(20%%=%.1f 90%%=%.1fNm) Seized=%.1fNm(slip=%d) -> %s\n",
               tau_off, tau_on, i_on, p_ac, tau_v20, tau_v90,
               s_sz.out.tau_ac_crank_Nm, s_sz.out.ac_belt_slip_flag, ok ? "PASS" : "FAIL");
    }

    printf("PCV/EVAP/AC Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

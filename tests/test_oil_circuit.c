#include <stdio.h>
#include <math.h>
#include "../src/core_oil_circuit.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Oil Pump, Relief, Filter & Drive Link Verification ===\n");

    /* OC-1: Drive Type Link (Crank 1:1 vs Cam 0.5:1 vs Electric Pre-Lube @ 0 RPM) */
    {
        OilCircuitState s_crk, s_cam, s_el;
        core_oil_circuit_init(&s_crk, OP_DRV_CRANK_DIRECT);
        core_oil_circuit_init(&s_cam, OP_DRV_CAM_SHAFT);
        core_oil_circuit_init(&s_el,  OP_DRV_ELECTRIC);

        double w_2000 = 2000.0 * 2.0 * PI / 60.0;
        for (int i = 0; i < 200; i++) {
            core_oil_circuit_step(&s_crk, w_2000, 0.0, 0.012, 0.001);
            core_oil_circuit_step(&s_cam, w_2000, 0.0, 0.012, 0.001);
            core_oil_circuit_step(&s_el,  0.0,    0.8, 0.012, 0.001);
        }
        int ok = (s_crk.p_gallery_pa > s_cam.p_gallery_pa) &&
                 (s_crk.tau_crank_drag_Nm > 0.2) &&
                 (s_el.p_gallery_pa > 2.5e5) && (fabs(s_el.tau_crank_drag_Nm) < 1e-12);
        pass_all &= ok;
        printf("  OC-1 (Drive Link)   : Crank=%.2fbar(T=%.2fNm) Cam=%.2fbar Elec@0RPM=%.2fbar -> %s\n",
               s_crk.p_gallery_pa * 1e-5, s_crk.tau_crank_drag_Nm,
               s_cam.p_gallery_pa * 1e-5, s_el.p_gallery_pa * 1e-5, ok ? "PASS" : "FAIL");
    }

    /* OC-2: Relief Valve Clamp vs Stuck-Closed Overpressure vs Stuck-Open Drop */
    {
        OilCircuitState s_ok, s_closed, s_open;
        core_oil_circuit_init(&s_ok,     OP_DRV_CRANK_DIRECT);
        core_oil_circuit_init(&s_closed, OP_DRV_CRANK_DIRECT);
        core_oil_circuit_init(&s_open,   OP_DRV_CRANK_DIRECT);
        s_closed.cfg.fault_relief_stuck_closed = 1;
        s_open.cfg.fault_relief_stuck_open     = 1;

        double w_5500 = 5500.0 * 2.0 * PI / 60.0;
        for (int i = 0; i < 200; i++) {
            core_oil_circuit_step(&s_ok,     w_5500, 0.0, 0.012, 0.001);
            core_oil_circuit_step(&s_closed, w_5500, 0.0, 0.012, 0.001);
            core_oil_circuit_step(&s_open,   w_5500, 0.0, 0.012, 0.001);
        }
        int ok = (s_ok.relief_open == 1) && (s_ok.p_pump_pa >= 4.4e5 && s_ok.p_pump_pa <= 5.2e5) &&
                 (s_closed.p_pump_pa > 7.5e5) && (s_open.p_pump_pa < 1.5e5);
        pass_all &= ok;
        printf("  OC-2 (Relief Valve) : OK=%.2fbar StuckClosed=%.2fbar StuckOpen=%.2fbar -> %s\n",
               s_ok.p_pump_pa * 1e-5, s_closed.p_pump_pa * 1e-5, s_open.p_pump_pa * 1e-5,
               ok ? "PASS" : "FAIL");
    }

    /* OC-3: Oil Filter Clean vs 95% Clogged -> Bypass Valve Opens & Saves Gallery */
    {
        OilCircuitState s_clean, s_clog;
        core_oil_circuit_init(&s_clean, OP_DRV_CRANK_DIRECT);
        core_oil_circuit_init(&s_clog,  OP_DRV_CRANK_DIRECT);
        s_clog.cfg.filter_clog_frac = 0.95;

        double w_3500 = 3500.0 * 2.0 * PI / 60.0;
        for (int i = 0; i < 200; i++) {
            core_oil_circuit_step(&s_clean, w_3500, 0.0, 0.012, 0.001);
            core_oil_circuit_step(&s_clog,  w_3500, 0.0, 0.012, 0.001);
        }
        int ok = (s_clean.bypass_open == 0) && (s_clean.dp_filter_pa < 0.6e5) &&
                 (s_clog.bypass_open  == 1) && (s_clog.Q_bypass_m3s > 0.0) &&
                 (s_clog.p_gallery_pa > 2.5e5);
        pass_all &= ok;
        printf("  OC-3 (Filter/Byp)   : Clean(dP=%.2fbar byp=%d) Clog95%%(dP=%.2fbar byp=%d P_gal=%.2fbar) -> %s\n",
               s_clean.dp_filter_pa * 1e-5, s_clean.bypass_open,
               s_clog.dp_filter_pa * 1e-5, s_clog.bypass_open, s_clog.p_gallery_pa * 1e-5,
               ok ? "PASS" : "FAIL");
    }

    printf("Oil Circuit Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

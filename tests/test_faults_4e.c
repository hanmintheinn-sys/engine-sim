#include <stdio.h>
#include <math.h>
#include "../src/sim_orchestrator.h"

static void run_crank(SimState *sim, double peak_p[4], double *end_rpm) {
    const double dt = 0.00025;
    for (int k = 0; k < 4; k++) peak_p[k] = 0.0;

    sim->ecu.enabled   = 0;
    sim->starter_on    = 1;
    sim->app_pedal     = 1.0; /* WOT cranking compression test */
    sim->dyno_brake_Nm = 0.0;
    sim->dyno_visc     = 0.0001;

    for (int i = 0; i < 3200; i++) {
        sim_step_fixed(sim, dt);
        if (i >= 1200) {
            for (int k = 0; k < 4; k++) {
                double pk = sim->p_cyl_cur[k] > sim->cyl[k].p ? sim->p_cyl_cur[k] : sim->cyl[k].p;
                if (pk > peak_p[k]) peak_p[k] = pk;
            }
        }
    }
    *end_rpm = sim->sil_bench.bus.sockets[sim->sock_crank].effort * 60.0 / (2.0 * 3.14159265358979323846);
}

static void run_fired(SimState *sim, double peak_p[4], double *peak_pman, double *end_rpm) {
    const double dt = 0.00025;
    for (int k = 0; k < 4; k++) peak_p[k] = 0.0;
    *peak_pman = 0.0;

    sim->ecu.enabled    = 1;
    sim->p_boost_target = 1.6e5;

    for (int i = 0; i < 4000; i++) {
        double t = sim->t_sim;
        sim->starter_on    = (t < 0.30) ? 1 : 0;
        sim->app_pedal     = (t < 0.30) ? 0.35 : 0.55;
        sim->dyno_brake_Nm = 0.0;
        sim->dyno_visc     = 0.0001;

        sim_step_fixed(sim, dt);
        if (i >= 2400) {
            if (sim->p_man > *peak_pman) *peak_pman = sim->p_man;
            for (int k = 0; k < 4; k++) {
                double pk = sim->p_cyl_cur[k] > sim->cyl[k].p ? sim->p_cyl_cur[k] : sim->cyl[k].p;
                if (pk > peak_p[k]) peak_p[k] = pk;
            }
        }
    }
    *end_rpm = sim->sil_bench.bus.sockets[sim->sock_crank].effort * 60.0 / (2.0 * 3.14159265358979323846);
}

int main(void) {
    int pass_all = 1;
    printf("=== Phase 4E Part-Level Mechanical/Fluid Fault Verification ===\n");

    /* F4E-1: Piston Ring Blow-by on Cyl #1 (WOT Cranking Compression Test) */
    {
        static SimState sim;
        double pk[4], rpm;
        sim_init(&sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99);
        sim_set_physics_mode(&sim, SIM_PHYS_COUPLED_0D_1D);
        sim.part_faults.ring_blowby_cda_m2[0] = 8.0e-6;
        run_crank(&sim, pk, &rpm);
        int ok = (rpm > 100.0) && (pk[0] < 0.80 * pk[1]) && (pk[1] > 8.0e5);
        pass_all &= ok;
        printf("  F4E-1 (Ring Blow-by) : CrankRPM=%.0f Cyl0=%.1fbar vs Cyl1=%.1fbar -> %s\n",
               rpm, pk[0] * 1e-5, pk[1] * 1e-5, ok ? "PASS" : "FAIL");
    }

    /* F4E-2: Intake Valve Leak on Cyl #2 (WOT Cranking Compression Test) */
    {
        static SimState sim;
        double pk[4], rpm;
        sim_init(&sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99);
        sim_set_physics_mode(&sim, SIM_PHYS_COUPLED_0D_1D);
        sim.part_faults.valve_in_leak_cda_m2[1] = 8.0e-6;
        run_crank(&sim, pk, &rpm);
        int ok = (rpm > 100.0) && (pk[1] < 0.80 * pk[0]) && (pk[0] > 8.0e5);
        pass_all &= ok;
        printf("  F4E-2 (Valve Leak)   : CrankRPM=%.0f Cyl1=%.1fbar vs Cyl0=%.1fbar -> %s\n",
               rpm, pk[1] * 1e-5, pk[0] * 1e-5, ok ? "PASS" : "FAIL");
    }

    /* F4E-3: Clogged Injector (60% clogged) on Cyl #3 (Fired Load) */
    {
        static SimState sim;
        double pk[4], pman, rpm;
        sim_init(&sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99);
        sim_set_physics_mode(&sim, SIM_PHYS_COUPLED_0D_1D);
        sim.part_faults.inj_clog_frac[2] = 0.60;
        run_fired(&sim, pk, &pman, &rpm);
        int ok = (rpm > 1000.0) && (pk[2] < 0.85 * pk[0]) && (pk[0] > 40.0e5);
        pass_all &= ok;
        printf("  F4E-3 (Clogged Inj)  : RPM=%.0f Cyl2=%.1fbar vs Cyl0=%.1fbar -> %s\n",
               rpm, pk[2] * 1e-5, pk[0] * 1e-5, ok ? "PASS" : "FAIL");
    }

    /* F4E-4: Stuck Wastegate (OPEN vs CLOSED, Fired Load) */
    {
        static SimState s_open, s_closed;
        double pk1[4], pk2[4], pman_open, pman_closed, rpm1, rpm2;
        sim_init(&s_open,   LAYOUT_I4, ECU_MODE_SI_PFI, 99);
        sim_init(&s_closed, LAYOUT_I4, ECU_MODE_SI_PFI, 99);
        sim_set_physics_mode(&s_open,   SIM_PHYS_COUPLED_0D_1D);
        sim_set_physics_mode(&s_closed, SIM_PHYS_COUPLED_0D_1D);
        s_open.part_faults.wg_fault_mode   = WG_FAULT_STUCK_OPEN;
        s_closed.part_faults.wg_fault_mode = WG_FAULT_STUCK_CLOSED;
        run_fired(&s_open, pk1, &pman_open, &rpm1);
        run_fired(&s_closed, pk2, &pman_closed, &rpm2);
        int ok = (rpm1 > 1000.0) && (rpm2 > 1000.0) && (pman_closed > 1.5 * pman_open);
        pass_all &= ok;
        printf("  F4E-4 (Stuck WG)     : RPM=(%.0f,%.0f) MAP_OPEN=%.2fbar vs MAP_CLOSED=%.2fbar -> %s\n",
               rpm1, rpm2, pman_open * 1e-5, pman_closed * 1e-5, ok ? "PASS" : "FAIL");
    }

    printf("Phase 4E Summary: %s\n", pass_all ? "4/4 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

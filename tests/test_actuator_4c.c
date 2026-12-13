#include <stdio.h>
#include <math.h>
#include "../src/sil_bus.h"
#include "../src/sil_registry.h"
#include "../src/actuator/actuator_core.h"

int main(void) {
    const double dt = 0.00025;
    int pass_all = 1;
    printf("=== Phase 4C Actuator Physics Verification ===\n");

    /* A4C-1: Ignition Coil L/R Dwell & Spark Energy */
    {
        SilBench b;
        sil_bench_init(&b);
        actuator_core_register_all(&b);
        int32_t s_cmd = sil_bus_alloc_socket(&b.bus, SOCK_ELEC_SIG);
        int32_t s_out = sil_bus_alloc_socket(&b.bus, SOCK_ELEC_SIG);
        sil_reg_add_part(&b, "actuator.ign_coil", &s_cmd, 1, &s_out, 1, NULL);

        b.bus.sockets[s_cmd].effort = 5.0;
        b.bus.sockets[s_cmd].aux0   = 12.6;
        for (int i = 0; i < 12; i++) sil_bench_step(&b, dt); /* 3.0 ms */

        double I_meas = b.bus.sockets[s_out].flow;
        double I_an   = (12.6 / 0.7) * (1.0 - exp(-0.003 * 0.7 / 0.0035));
        double rel_err = fabs(I_meas - I_an) / I_an;

        b.bus.sockets[s_cmd].effort = 0.0;
        sil_bench_step(&b, dt);
        double v_sec = b.bus.sockets[s_out].effort;
        double e_spk = b.bus.sockets[s_out].aux1;

        int ok = (rel_err < 0.01) && (e_spk > 0.02) && (v_sec > 5000.0);
        pass_all &= ok;
        printf("  A4C-1 (Coil L/R)   : I=%.3fA (an=%.3fA err=%.2e) E=%.4fJ Vsec=%.0fV -> %s\n",
               I_meas, I_an, rel_err, e_spk, v_sec, ok ? "PASS" : "FAIL");
    }

    /* A4C-2: Solenoid vs Piezo Injector Opening Lag */
    {
        SilBench b;
        sil_bench_init(&b);
        actuator_core_register_all(&b);
        int32_t s_cmd  = sil_bus_alloc_socket(&b.bus, SOCK_ELEC_SIG);
        int32_t s_rail = sil_bus_alloc_socket(&b.bus, SOCK_FLUID_GAS);
        int32_t s_sol_e = sil_bus_alloc_socket(&b.bus, SOCK_ELEC_SIG);
        int32_t s_sol_f = sil_bus_alloc_socket(&b.bus, SOCK_FLUID_GAS);
        int32_t s_pzo_e = sil_bus_alloc_socket(&b.bus, SOCK_ELEC_SIG);
        int32_t s_pzo_f = sil_bus_alloc_socket(&b.bus, SOCK_FLUID_GAS);

        int32_t in_pair[2] = { s_cmd, s_rail };
        int32_t out_sol[2] = { s_sol_e, s_sol_f };
        int32_t out_pzo[2] = { s_pzo_e, s_pzo_f };
        sil_reg_add_part(&b, "actuator.inj_solenoid", in_pair, 2, out_sol, 2, NULL);
        sil_reg_add_part(&b, "actuator.inj_piezo",    in_pair, 2, out_pzo, 2, NULL);

        b.bus.sockets[s_cmd].effort  = 5.0;
        b.bus.sockets[s_rail].effort = 1500.0e5; /* 1500 bar */
        double t90_sol = -1.0, t90_pzo = -1.0;
        for (int i = 1; i <= 40; i++) {
            sil_bench_step(&b, dt);
            if (t90_sol < 0.0 && b.bus.sockets[s_sol_e].aux1 >= 0.90) t90_sol = i * dt;
            if (t90_pzo < 0.0 && b.bus.sockets[s_pzo_e].aux1 >= 0.90) t90_pzo = i * dt;
        }
        double m_sol = b.bus.sockets[s_sol_f].flow;
        double m_pzo = b.bus.sockets[s_pzo_f].flow;
        int ok = (t90_pzo > 0.0) && (t90_sol > 0.0) && (t90_pzo < 0.5 * t90_sol) && (m_sol > 0.0) && (m_pzo > 0.0);
        pass_all &= ok;
        printf("  A4C-2 (Sol vs Pzo) : t90_sol=%.2fms t90_pzo=%.2fms mdot=(%.4f,%.4f)kg/s -> %s\n",
               t90_sol * 1e3, t90_pzo * 1e3, m_sol, m_pzo, ok ? "PASS" : "FAIL");
    }

    /* A4C-3: ETC H-Bridge Limp-Home Fault & Determinism */
    {
        SilBench b1, b2;
        sil_bench_init(&b1); actuator_core_register_all(&b1);
        sil_bench_init(&b2); actuator_core_register_all(&b2);

        int32_t c1 = sil_bus_alloc_socket(&b1.bus, SOCK_ELEC_SIG);
        int32_t e1 = sil_bus_alloc_socket(&b1.bus, SOCK_ELEC_SIG);
        int32_t m1 = sil_bus_alloc_socket(&b1.bus, SOCK_MECH_ROT);
        int32_t o1[2] = { e1, m1 };
        sil_reg_add_part(&b1, "actuator.etc_hbridge", &c1, 1, o1, 2, NULL);

        int32_t c2 = sil_bus_alloc_socket(&b2.bus, SOCK_ELEC_SIG);
        int32_t e2 = sil_bus_alloc_socket(&b2.bus, SOCK_ELEC_SIG);
        int32_t m2 = sil_bus_alloc_socket(&b2.bus, SOCK_MECH_ROT);
        int32_t o2[2] = { e2, m2 };
        sil_reg_add_part(&b2, "actuator.etc_hbridge", &c2, 1, o2, 2, NULL);

        b1.bus.sockets[c1].effort = 0.6; b2.bus.sockets[c2].effort = 0.6;
        for (int i = 0; i < 800; i++) { sil_bench_step(&b1, dt); sil_bench_step(&b2, dt); }
        double th_open = b1.bus.sockets[m1].aux0;

        sil_bus_set_fault(&b1.bus, c1, SOCK_FAULT_OPEN);
        sil_bus_set_fault(&b2.bus, c2, SOCK_FAULT_OPEN);
        for (int i = 0; i < 2000; i++) { sil_bench_step(&b1, dt); sil_bench_step(&b2, dt); }
        double th_limp = b1.bus.sockets[m1].aux0;
        double diff = fabs(b1.bus.sockets[m1].aux0 - b2.bus.sockets[m2].aux0);

        int ok = (th_open > 0.5) && (fabs(th_limp - 0.12) < 0.01) && (diff == 0.0);
        pass_all &= ok;
        printf("  A4C-3 (ETC Limp)   : th_open=%.3frad th_limp=%.4frad diff=%.1e -> %s\n",
               th_open, th_limp, diff, ok ? "PASS" : "FAIL");
    }

    printf("Phase 4C Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

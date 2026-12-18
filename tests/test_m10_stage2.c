#include <stdio.h>
#include <math.h>
#include <string.h>
#include "../src/sim_orchestrator.h"
#include "../src/core_engine_profile.h"

/* M10 Stage 2: Task2 8-cell runners + adaptive 8->6 conservative remap;
 * Task3 legacy parity (BC backflow entropy/T, Darcy friction + wall heat,
 * X-tau PFI film). Audio wave tap + SIM_WARN surfacing are in wasm_bridge
 * (verified by node gates). */
static SimClosedLoop g_cl;
static Pipe1D g_pipe, g_pipe2;

static void totals(const Pipe1D *p, double out[3]) {
    int i, c;
    out[0] = out[1] = out[2] = 0.0;
    for (i = 0; i < p->n_cells; ++i)
        for (c = 0; c < 3; ++c)
            out[c] += p->U[STRIDE_U * CELL(i) + c] * p->dx;
}

int main(void) {
    int pass_all = 1;
    printf("=== M10 Stage2 (8-cell/adaptive/legacy-parity) Verification ===\n");

    /* S2-1: conservative remap 8->6->8, no new extrema, invalid rejected */
    {
        double t0[3], t1[3], t2[3], rmin = 1e30, rmax = -1e30;
        int i, ok;
        core_pipe1d_init_runner(&g_pipe, 0.45, 0.040, 8, 120000.0, 700.0, 0.0, 1.335, 287.0);
        for (i = 0; i < 8; ++i) {
            double p = 100000.0 + 30000.0 * sin(1.7 * (double)i) + 5000.0 * i;
            double T = 600.0 + 40.0 * i;
            double u = -20.0 + 15.0 * i;
            core_pipe1d_set_cell_prim(&g_pipe, i, p / (287.0 * T), u, p);
            if (g_pipe.U[STRIDE_U * CELL(i)] < rmin) rmin = g_pipe.U[STRIDE_U * CELL(i)];
            if (g_pipe.U[STRIDE_U * CELL(i)] > rmax) rmax = g_pipe.U[STRIDE_U * CELL(i)];
        }
        totals(&g_pipe, t0);
        ok = (core_pipe1d_remap_cells(&g_pipe, 6) == 0 && g_pipe.n_cells == 6);
        totals(&g_pipe, t1);
        for (i = 0; i < 6; ++i) {
            double r = g_pipe.U[STRIDE_U * CELL(i)];
            double pr, uu, pp, TT, aa;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(i), &pr, &uu, &pp, &TT, &aa);
            if (!(r >= rmin - 1e-12 && r <= rmax + 1e-12 && isfinite(pp) && pp > 0.0)) ok = 0;
        }
        ok &= (core_pipe1d_remap_cells(&g_pipe, 8) == 0 && g_pipe.n_cells == 8);
        totals(&g_pipe, t2);
        ok &= (core_pipe1d_remap_cells(&g_pipe, 3) == -1 && g_pipe.n_cells == 8);
        ok &= (core_pipe1d_remap_cells(&g_pipe, PIPE_MAX_CELLS + 1) == -1);
        for (i = 0; i < 3; ++i)
            ok &= (fabs(t1[i] - t0[i]) <= 1e-12 * (1.0 + fabs(t0[i])) &&
                   fabs(t2[i] - t0[i]) <= 1e-12 * (1.0 + fabs(t0[i])));
        pass_all &= ok;
        printf("  S2-1 (Remap)       : dm=%.3e dmom=%.3e dE=%.3e (8->6) -> %s\n",
               t1[0] - t0[0], t1[1] - t0[1], t1[2] - t0[2], ok ? "PASS" : "FAIL");
    }

    /* S2-2: defaults 8 cells, friction + wall heat parameterized on */
    {
        EngineProfilePOD pod;
        int ok;
        core_profile_init_builtin(&pod, (int)LAYOUT_I4, 0);
        ok = (pod.in_runner_n_cells == 8 && pod.ex_runner_n_cells == 8 &&
              pod.in_runner_enable_friction == 1 && pod.ex_runner_enable_friction == 1 &&
              pod.in_runner_enable_wall_ht == 1 && pod.ex_runner_enable_wall_ht == 1);
        ok &= (sim_cl_init(&g_cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 7u) == 0);
        ok &= (g_cl.pipe_in[0].n_cells == 8 && g_cl.pipe_ex[0].n_cells == 8 &&
               g_cl.pipe_in[0].enable_friction == 1 && g_cl.pipe_in[0].enable_wall_ht == 1 &&
               g_cl.pipe_ex[0].enable_friction == 1 && g_cl.pipe_ex[0].enable_wall_ht == 1 &&
               g_cl.pipe_in[0].bc_lo.type == BC_RESERVOIR &&
               g_cl.pipe_ex[0].bc_hi.type == BC_OUTLET);
        pass_all &= ok;
        printf("  S2-2 (Defaults)    : pod=%d/%d CL=%d/%d fric/ht=%d%d/%d%d -> %s\n",
               pod.in_runner_n_cells, pod.ex_runner_n_cells,
               g_cl.pipe_in[0].n_cells, g_cl.pipe_ex[0].n_cells,
               g_cl.pipe_in[0].enable_friction, g_cl.pipe_in[0].enable_wall_ht,
               g_cl.pipe_ex[0].enable_friction, g_cl.pipe_ex[0].enable_wall_ht,
               ok ? "PASS" : "FAIL");
    }

    /* S2-3: adaptive only n_cyl>=8, hysteresis 4500/3800 */
    {
        int ok, i;
        ok = (sim_cl_init(&g_cl, LAYOUT_V8, ECUC_ENG_SI_GASOLINE, 358.15, 11u) == 0);
        ok &= (g_cl.pipe_in[0].n_cells == 8);
        sim_cl_set_controls(&g_cl, 1, 0, 0.5, 0, 0.0, 0);
        for (i = 0; i < 40; ++i) { /* force 5000 rpm each tick */
            g_cl.crank.omega = 5000.0 * CORE_PI / 30.0;
            if (sim_cl_step_tick(&g_cl) != 0) ok = 0;
        }
        ok &= (g_cl.pipe_in[0].n_cells == 6 && g_cl.pipe_ex[7].n_cells == 6 &&
               g_cl.run_adaptive_reduced == 1);
        for (i = 0; i < 40; ++i) { /* 4100 rpm: hysteresis hold */
            g_cl.crank.omega = 4100.0 * CORE_PI / 30.0;
            if (sim_cl_step_tick(&g_cl) != 0) ok = 0;
        }
        ok &= (g_cl.pipe_in[0].n_cells == 6);
        for (i = 0; i < 40; ++i) { /* 3700 rpm: restore 8 */
            g_cl.crank.omega = 3700.0 * CORE_PI / 30.0;
            if (sim_cl_step_tick(&g_cl) != 0) ok = 0;
        }
        ok &= (g_cl.pipe_in[0].n_cells == 8 && g_cl.pipe_ex[7].n_cells == 8 &&
               g_cl.run_adaptive_reduced == 0 && isfinite(g_cl.sock_next.p_port_in_pa[0]));
        /* I4 never adapts, even at 6000 rpm */
        ok &= (sim_cl_init(&g_cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 13u) == 0);
        sim_cl_set_controls(&g_cl, 1, 0, 0.5, 0, 0.0, 0);
        for (i = 0; i < 40; ++i) {
            g_cl.crank.omega = 6000.0 * CORE_PI / 30.0;
            if (sim_cl_step_tick(&g_cl) != 0) ok = 0;
        }
        ok &= (g_cl.pipe_in[0].n_cells == 8 && g_cl.run_adaptive_reduced == 0);
        pass_all &= ok;
        printf("  S2-3 (Adaptive)    : V8 8->6@5000 hold@4100 ->8@3700, I4 stays 8 -> %s\n",
               ok ? "PASS" : "FAIL");
    }

    /* S2-4: BC_OUTLET backflow takes reservoir entropy/T; BC_RESERVOIR
     * reversion keeps interior entropy (not reservoir T). */
    {
        double r, u, p, T, a, s_gh, s_res;
        int ok;
        core_pipe1d_init_runner(&g_pipe, 0.45, 0.040, 8, 100000.0, 400.0, 0.0, 1.4, 287.0);
        g_pipe.bc_hi.type = BC_OUTLET; g_pipe.bc_hi.dir = -1;
        g_pipe.bc_hi.p_amb = 120000.0; g_pipe.bc_hi.T_amb = 900.0;
        core_pipe1d_refresh_ghosts(&g_pipe, 0.0);
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, GHI(&g_pipe) + 1, &r, &u, &p, &T, &a);
        s_gh = p / pow(r, 1.4);
        s_res = 120000.0 / pow(120000.0 / (287.0 * 900.0), 1.4);
        ok = (T > 700.0 && fabs(s_gh / s_res - 1.0) < 1e-9 && u < 0.0);
        printf("  S2-4a (Outlet bf)  : ghost T=%.1fK u=%.2f s/s_res=%.12f -> %s\n",
               T, u, s_gh / s_res, ok ? "PASS" : "FAIL");
        pass_all &= ok;

        core_pipe1d_init_runner(&g_pipe, 0.35, 0.044, 8, 120000.0, 600.0, 0.0, 1.4, 287.0);
        g_pipe.bc_lo.type = BC_RESERVOIR; g_pipe.bc_lo.dir = +1;
        g_pipe.bc_lo.reflective = 1; g_pipe.bc_lo.p0 = 90000.0; g_pipe.bc_lo.T0 = 300.0;
        core_pipe1d_refresh_ghosts(&g_pipe, 0.0);
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, GLO(&g_pipe) - 1, &r, &u, &p, &T, &a);
        {
            double T_isen = 600.0 * pow(90000.0 / 120000.0, 0.4 / 1.4);
            ok = (fabs(T - T_isen) < 1.0 && T > 450.0);
            printf("  S2-4b (Reserv rev) : ghost T=%.1fK isentropic=%.1fK (T0=300) -> %s\n",
                   T, T_isen, ok ? "PASS" : "FAIL");
            pass_all &= ok;
        }
    }

    /* S2-5: Darcy friction + wall heat actually act (on vs off) */
    {
        double t_on[3], t_off[3];
        int i, ok;
        for (i = 0; i < 2; ++i) {
            Pipe1D *pp = (i == 0) ? &g_pipe : &g_pipe2;
            core_pipe1d_init_runner(pp, 0.45, 0.040, 8, 150000.0, 800.0, 60.0, 1.335, 287.0);
            pp->bc_lo.type = BC_PERIODIC; pp->bc_hi.type = BC_PERIODIC;
            pp->T_wall = 500.0; pp->roughness = 2.0e-5;
            pp->enable_friction = (i == 0) ? 1 : 0;
            pp->enable_wall_ht = (i == 0) ? 1 : 0;
            {
                int s;
                for (s = 0; s < 200; ++s) core_pipe1d_step(pp, 2.0e-5, s * 2.0e-5);
            }
        }
        totals(&g_pipe, t_on); totals(&g_pipe2, t_off);
        ok = (t_on[1] < t_off[1] - 1e-6 && t_on[2] < t_off[2] - 1e-3 &&
              fabs(t_on[0] - t_off[0]) < 1e-12);
        pass_all &= ok;
        printf("  S2-5 (Fric+HT)     : mom on/off=%.6f/%.6f E on/off=%.4f/%.4f -> %s\n",
               t_on[1], t_off[1], t_on[2], t_off[2], ok ? "PASS" : "FAIL");
    }

    /* S2-6: X-tau exact conservation (unit) + CL PFI film builds,
     * GDI/CI bypass (film identically zero). */
    {
        double film = 0.0, m_in = 0.0, m_cyl = 0.0;
        int i, ok;
        for (i = 0; i < 10000; ++i) {
            double mdot = (i < 5000) ? 0.004 : 0.0;
            m_cyl += core_ecu_aquino_step(&film, mdot, 0.35, 0.25, 0.001);
            m_in += mdot * 0.001;
        }
        ok = (fabs(m_cyl + film - m_in) < 1e-12 && film > 0.0 && film < 1e-6);
        printf("  S2-6a (Xtau unit)  : in=%.9f cyl+film=%.9f film=%.3e -> %s\n",
               m_in, m_cyl + film, film, ok ? "PASS" : "FAIL");
        pass_all &= ok;

        /* CL PFI: crank + idle, film must build on at least one cylinder */
        ok = (sim_cl_init(&g_cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 17u) == 0);
        for (i = 0; i < 15000 && ok; ++i) {
            double rpm = g_cl.sock_next.omega_crank * (30.0 / CORE_PI);
            int crank = (g_cl.clk.time_s < 0.75 &&
                         !(g_cl.sock_next.ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720 && rpm > 480.0)) ? 1 : 0;
            sim_cl_set_controls(&g_cl, 1, crank, 0.0, 0, 0.0, 0);
            if (sim_cl_step_tick(&g_cl) != 0) ok = 0;
        }
        sim_cl_set_controls(&g_cl, 1, 0, 0.0, 0, 0.0, 0);
        ok &= (sim_cl_step_duration(&g_cl, 1.0) == 0);
        {
            double fmax = 0.0;
            int k;
            for (k = 0; k < 4; ++k) if (g_cl.m_film_kg[k] > fmax) fmax = g_cl.m_film_kg[k];
            ok &= (fmax > 1e-7 && isfinite(g_cl.sock_next.omega_crank));
            printf("  S2-6b (Xtau CL PFI): film_max=%.3e kg rpm=%.0f -> %s\n",
                   fmax, g_cl.sock_next.omega_crank * (30.0 / CORE_PI),
                   ok ? "PASS" : "FAIL");
            pass_all &= ok;
        }
        /* CI bypass */
        ok = (sim_cl_init(&g_cl, LAYOUT_I4, ECUC_ENG_CI_DIESEL, 358.15, 19u) == 0);
        sim_cl_set_controls(&g_cl, 1, 1, 0.3, 0, 0.0, 0);
        ok &= (sim_cl_step_duration(&g_cl, 0.5) == 0);
        ok &= (g_cl.m_film_kg[0] == 0.0 && g_cl.m_film_kg[1] == 0.0);
        printf("  S2-6c (Xtau CI)    : film=%.3e -> %s\n", g_cl.m_film_kg[0],
               ok ? "PASS" : "FAIL");
        pass_all &= ok;
        /* GDI profile bypass */
        {
            EngineProfilePOD pod;
            core_profile_init_builtin(&pod, (int)LAYOUT_I4, 0);
            pod.fuel_mode = (int32_t)ECU_MODE_SI_GDI;
            ok = (sim_cl_apply_profile(&g_cl, &pod, 23u) == 0);
            sim_cl_set_controls(&g_cl, 1, 1, 0.3, 0, 0.0, 0);
            ok &= (sim_cl_step_duration(&g_cl, 0.5) == 0);
            ok &= (g_cl.m_film_kg[0] == 0.0 && g_cl.fuel.cfg.sys_type == FUEL_SYS_GDI);
            printf("  S2-6d (Xtau GDI)   : film=%.3e sys=%d -> %s\n",
                   g_cl.m_film_kg[0], (int)g_cl.fuel.cfg.sys_type,
                   ok ? "PASS" : "FAIL");
            pass_all &= ok;
        }
    }

    printf("=== M10 Stage2: %s ===\n", pass_all ? "ALL PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "../src/sim_orchestrator.h"

/* M10 realism gate (Stages 1-3 consolidated assertions):
 *  R1 DBW APP fault -> derate + limp (Task 1)
 *  R2 8-cell adaptive remap conservation + determinism memcmp (Task 2)
 *  R3 3-species smoke source terms (Task 4)
 *  R4 DPF backpressure chokes boost via p_post_turb (Task 4)
 *  R5 CL integration: fault presets act through plant physics only */
static SimClosedLoop g_cl;
static Pipe1D g_pipe, g_pipe2;

static int crank_to_idle(SimClosedLoop *cl, int eng, uint64_t seed) {
    if (sim_cl_init(cl, LAYOUT_I4, eng, 358.15, seed) != 0) return 0;
    for (int i = 0; i < 15000; ++i) {
        double rpm = cl->sock_next.omega_crank * (30.0 / CORE_PI);
        int crank = (cl->clk.time_s < 0.75 &&
                     !(cl->sock_next.ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720 &&
                       rpm > 480.0)) ? 1 : 0;
        sim_cl_set_controls(cl, 1, crank, 0.0, 0, 0.0, 0);
        if (sim_cl_step_tick(cl) != 0) return 0;
    }
    sim_cl_set_controls(cl, 1, 0, 0.0, 0, 0.0, 0);
    return sim_cl_step_duration(cl, 1.0) == 0;
}

static void pipe_totals(const Pipe1D *p, double out[3]) {
    out[0] = out[1] = out[2] = 0.0;
    for (int i = 0; i < p->n_cells; ++i)
        for (int c = 0; c < 3; ++c)
            out[c] += p->U[STRIDE_U * CELL(i) + c] * p->dx;
}

int main(void) {
    int pass_all = 1;
    printf("=== M10 Realism (DBW / Remap / Smoke / DPF) Verification ===\n");

    /* R1: APP1 open at 80% pedal -> pedal_est 0, ETC capped, limp+DTC */
    {
        SimClTelemetry tel;
        int ok = crank_to_idle(&g_cl, ECUC_ENG_SI_GASOLINE, 0xDB10ULL);
        sim_cl_set_controls(&g_cl, 1, 0, 0.80, 0, 20.0, 0);
        sim_cl_step_duration(&g_cl, 0.4);
        sim_cl_set_harness_sens_fault(&g_cl, HPIN_APP1, WIRE_FAULT_OPEN);
        sim_cl_step_duration(&g_cl, 0.4);
        sim_cl_get_telemetry(&g_cl, &tel);
        ok &= (tel.app_frac < 0.02) && (tel.etc_cmd <= 0.251) &&
              (g_cl.ecu_fnd.diag.app_fault == 1) &&
              (g_cl.ecu_fnd.diag.status[DTC_TPS_CORR] == DTC_ST_CONFIRMED) &&
              (tel.limp_home == 1);
        pass_all &= ok;
        printf("  R1 (DBW APP fault) : APPest=%.0f%% tgt=%.0f%% TPS=%.0f%% limp=%d -> %s\n",
               tel.app_frac * 100, tel.etc_cmd * 100, tel.tps_frac * 100,
               tel.limp_home, ok ? "PASS" : "FAIL");
    }

    /* R2: conservative remap 8->6->8 + bit determinism (memcmp) */
    {
        double t0[3], t1[3], t2[3];
        int ok = 1;
        for (int r = 0; r < 2; ++r) {
            Pipe1D *p = (r == 0) ? &g_pipe : &g_pipe2;
            core_pipe1d_init_runner(p, 0.45, 0.040, 8, 120000.0, 700.0, 0.0,
                                    1.335, 287.0);
            for (int i = 0; i < 8; ++i) {
                double pr = 100000.0 + 30000.0 * sin(1.7 * (double)i) + 5000.0 * i;
                double T = 600.0 + 40.0 * i;
                core_pipe1d_set_cell_prim(p, i, pr / (287.0 * T),
                                          -20.0 + 15.0 * i, pr);
            }
        }
        pipe_totals(&g_pipe, t0);
        ok &= (core_pipe1d_remap_cells(&g_pipe, 6) == 0);
        ok &= (core_pipe1d_remap_cells(&g_pipe2, 6) == 0);
        pipe_totals(&g_pipe, t1);
        /* identical inputs + deterministic remap => identical state */
        ok &= (memcmp(g_pipe.U, g_pipe2.U, sizeof(g_pipe.U)) == 0);
        ok &= (core_pipe1d_remap_cells(&g_pipe, 8) == 0);
        ok &= (core_pipe1d_remap_cells(&g_pipe2, 8) == 0);
        pipe_totals(&g_pipe, t2);
        ok &= (memcmp(g_pipe.U, g_pipe2.U, sizeof(g_pipe.U)) == 0);
        for (int c = 0; c < 3; ++c)
            ok &= (fabs(t1[c] - t0[c]) <= 1e-12 * (1.0 + fabs(t0[c])) &&
                   fabs(t2[c] - t0[c]) <= 1e-12 * (1.0 + fabs(t0[c])));
        /* stepped determinism after remap */
        for (int s = 0; s < 100; ++s) {
            core_pipe1d_step(&g_pipe, 2.0e-5, s * 2.0e-5);
            core_pipe1d_step(&g_pipe2, 2.0e-5, s * 2.0e-5);
        }
        ok &= (memcmp(g_pipe.U, g_pipe2.U, sizeof(g_pipe.U)) == 0);
        pass_all &= ok;
        printf("  R2 (Remap determ.) : dm=%.3e dmom=%.3e dE=%.3e memcmp=0 -> %s\n",
               t1[0] - t0[0], t1[1] - t0[1], t1[2] - t0[2],
               ok ? "PASS" : "FAIL");
    }

    /* R3: three species from physical source terms */
    {
        SmokeEmissionsState s;
        SmokeSocketIn base;
        memset(&base, 0, sizeof(base));
        base.p_amb_pa = 101325.0; base.T_amb_K = 298.15;
        base.T_exh_K = 750.0; base.T_coolant_K = 363.15;
        base.p_coolant_gauge_pa = 1.0e5; base.p_exh_man_pa = 110000.0;
        base.mdot_exh_kgs = 0.06; base.mdot_fuel_kgs = 0.004;
        base.lambda_actual = 2.5; base.v_inj_bus_V = 13.5;

        /* black: diesel turbo-lag lambda 1.25 soots, lambda 2.5 clean;
         * low injector voltage worsens atomization -> more soot */
        core_smoke_init(&s, SMOKE_ENG_DIESEL, 0);
        core_smoke_step(&s, &base, 0.01);
        double soot_lean = s.out.mdot_soot_raw_kgs;
        SmokeSocketIn in = base; in.lambda_actual = 1.25;
        core_smoke_step(&s, &in, 0.01);
        double soot_lag = s.out.mdot_soot_raw_kgs;
        double op_lag = s.out.opacity_pct, blk = s.out.black_frac;
        in.v_inj_bus_V = 8.0;
        core_smoke_step(&s, &in, 0.01);
        double soot_lowv = s.out.mdot_soot_raw_kgs;
        /* rich SI */
        core_smoke_init(&s, SMOKE_ENG_GASOLINE, 0);
        in = base; in.lambda_actual = 0.80; in.mdot_fuel_kgs = 0.006;
        core_smoke_step(&s, &in, 0.01);
        double op_si_rich = s.out.opacity_pct;
        in.lambda_actual = 1.0;
        core_smoke_step(&s, &in, 0.01);
        double op_si_stoich = s.out.opacity_pct;

        /* blue: ring + PCV + turbo-seal oil paths sum by mass */
        core_smoke_init(&s, SMOKE_ENG_DIESEL, 0);
        in = base; in.Q_oil_burn_m3s = 4.0e-8;
        in.Q_oil_pcv_m3s = 1.0e-8; in.Q_oil_turbo_m3s = 2.0e-8;
        core_smoke_step(&s, &in, 0.01);
        double blue_mdot = s.out.mdot_oil_smoke_kgs;
        double blue_frac = s.out.blue_frac, op_blue = s.out.opacity_pct;

        /* white: gasket leak; cold condensation; misfire HC */
        core_smoke_init(&s, SMOKE_ENG_GASOLINE, 0);
        in = base; in.lambda_actual = 1.0; in.gasket_leak_area_m2 = 4.0e-6;
        core_smoke_step(&s, &in, 0.01);
        double wht_gasket = s.out.white_frac, op_gasket = s.out.opacity_pct;
        double cool_leak = s.out.mdot_coolant_leak_kgs;
        in = base; in.lambda_actual = 1.0; in.T_amb_K = 268.15;
        in.T_exh_K = 330.0; in.mdot_exh_kgs = 0.012;
        in.mdot_fuel_kgs = 0.0008;
        core_smoke_step(&s, &in, 0.01);
        double cond = s.out.mdot_condensate_kgs;
        in = base; in.lambda_actual = 1.6; in.T_exh_K = 380.0; /* cold misfire */
        in.mdot_hc_unburned_kgs = 0.002; /* misfire: half the fuel unburned */
        core_smoke_step(&s, &in, 0.01);
        double wht_hc = s.out.mdot_white_smoke_kgs;
        double hc_white_frac = s.out.white_frac;

        /* DPF removed vs fitted at same engine-out soot */
        SmokeEmissionsState s_fit, s_rem;
        core_smoke_init(&s_fit, SMOKE_ENG_DIESEL, 1);
        core_smoke_init(&s_rem, SMOKE_ENG_DIESEL, 1);
        s_rem.cfg.fault_dpf_removed = 1;
        in = base; in.lambda_actual = 0.85; in.mdot_fuel_kgs = 0.008;
        core_smoke_step(&s_fit, &in, 0.01);
        core_smoke_step(&s_rem, &in, 0.01);

        int ok = (soot_lag > 20.0 * soot_lean + 1e-7) && (blk > 0.8) &&
                 (op_lag > 0.5) && (soot_lowv > 1.15 * soot_lag) &&
                 (op_si_rich > 3.0 * op_si_stoich + 1.0) &&
                 (fabs(blue_mdot - 850.0 * 7.0e-8) < 1e-12) &&
                 (blue_frac > 0.8) && (op_blue > 5.0) &&
                 (wht_gasket > 0.8) && (op_gasket > 20.0) &&
                 (cool_leak > 0.002) && (cond > 1e-5) &&
                 (wht_hc > 0.001) && (hc_white_frac > 0.5) &&
                 (s_rem.out.opacity_pct > 5.0 * s_fit.out.opacity_pct) &&
                 (s_rem.out.dp_dpf_pa == 0.0) && (s_fit.out.dp_dpf_pa > 0.0);
        pass_all &= ok;
        printf("  R3 (3-species)     : lag=%.1f%%(blk%.2f) SIrich=%.1f%% blue=%.1f%% "
               "gasket=%.1f%% cond=%.2e HCwht=%.2e DPFrem/fit=%.1f/%.1f%% -> %s\n",
               op_lag, blk, op_si_rich, op_blue, op_gasket, cond, wht_hc,
               s_rem.out.opacity_pct, s_fit.out.opacity_pct,
               ok ? "PASS" : "FAIL");
    }

    /* R4: DPF dp feedback — p_post_turb = p_amb+dp_cat+dp_dpf chokes
     * turbine expansion, boost falls, manifold backs up */
    {
        ExhaustTurboState a, b;
        ExhaustSocketIn in;
        memset(&in, 0, sizeof(in));
        in.p_amb_pa = 101325.0; in.T_amb_K = 298.15;
        in.p_intake_man_pa = 180000.0; in.T_coolant_K = 363.15;
        in.mdot_comp_kgs = 0.085; in.mdot_exh_kgs = 0.090;
        in.T_exh_K = 820.0; in.lambda_actual = 1.4;
        in.wg_cmd = 0.0; in.egr_cmd = 0.0;
        core_exh_init_default(&a);
        core_exh_init_default(&b);
        for (int i = 0; i < 3000; ++i) {
            in.dp_dpf_pa = 0.0;
            core_exh_step(&a, &in, 0.001);
            in.dp_dpf_pa = 60000.0; /* clogged DPF */
            core_exh_step(&b, &in, 0.001);
        }
        double dpost = b.out.p_post_turb_pa - a.out.p_post_turb_pa;
        int ok = (fabs(dpost - 60000.0) < 1.0) &&
                 (b.out.p_boost_pa < a.out.p_boost_pa - 5000.0) &&
                 (b.out.p_exh_man_pa > a.out.p_exh_man_pa + 20000.0) &&
                 (b.out.omega_turbo_rads < a.out.omega_turbo_rads);
        pass_all &= ok;
        printf("  R4 (DPF choke)     : dp_post=+%.0fkPa boost %.0f->%.0fkPa "
               "p_exh %.0f->%.0fkPa w %.0f->%.0f -> %s\n",
               dpost * 1e-3, a.out.p_boost_pa * 1e-3, b.out.p_boost_pa * 1e-3,
               a.out.p_exh_man_pa * 1e-3, b.out.p_exh_man_pa * 1e-3,
               a.out.omega_turbo_rads, b.out.omega_turbo_rads,
               ok ? "PASS" : "FAIL");
    }

    /* R5: CL presets through plant physics: blue preset raises opacity
     * with blue dominance at idle; clogged-DPF fault on diesel raises
     * dp_dpf and p_post_turb in the live socket bus */
    {
        int ok = crank_to_idle(&g_cl, ECUC_ENG_SI_GASOLINE, 0xDB11ULL);
        sim_cl_step_duration(&g_cl, 0.5);
        double op0 = g_cl.sock_next.smoke_out.opacity_pct;
        sim_cl_set_smoke_demo(&g_cl, 2); /* ring wear/stuck + turbo seal */
        sim_cl_set_controls(&g_cl, 1, 0, 0.35, 0, 30.0, 0);
        sim_cl_step_duration(&g_cl, 1.5);
        double op_blue = g_cl.sock_next.smoke_out.opacity_pct;
        double blue_frac = g_cl.sock_next.smoke_out.blue_frac;
        sim_cl_set_smoke_demo(&g_cl, 0);
        ok &= (op_blue > op0 + 2.0) && (blue_frac > 0.5);

        ok &= crank_to_idle(&g_cl, ECUC_ENG_CI_DIESEL, 0xDB12ULL);
        sim_cl_set_controls(&g_cl, 1, 0, 0.55, 0, 40.0, 0);
        sim_cl_step_duration(&g_cl, 1.0);
        double dp0 = g_cl.sock_next.smoke_out.dp_dpf_pa;
        double ppost0 = g_cl.sock_next.exh_out.p_post_turb_pa;
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_DPF_CLOGGED, 1.0);
        sim_cl_step_duration(&g_cl, 1.0);
        double dp1 = g_cl.sock_next.smoke_out.dp_dpf_pa;
        double ppost1 = g_cl.sock_next.exh_out.p_post_turb_pa;
        ok &= (g_cl.smoke.cfg.has_dpf == 1) && (dp1 > dp0 + 5000.0) &&
              (ppost1 > ppost0 + 5000.0) &&
              (g_cl.sock_next.smoke_out.dpf_clogged_flag == 1);
        pass_all &= ok;
        printf("  R5 (CL presets/DPF): op %.2f->%.1f%% blue=%.2f | dp_dpf %.1f->%.1fkPa "
               "p_post %.0f->%.0fkPa -> %s\n",
               op0, op_blue, blue_frac, dp0 * 1e-3, dp1 * 1e-3,
               ppost0 * 1e-3, ppost1 * 1e-3, ok ? "PASS" : "FAIL");
    }

    printf("M10 Realism Summary: %s\n",
           pass_all ? "5/5 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}

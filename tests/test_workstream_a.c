#include "sim_orchestrator.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

/* Pre-allocated static state structs (zero heap allocation) */
static SimClosedLoop g_cl;
static SimClosedLoop g_cl_b;
static SimClosedLoop g_si_base;
static SimClosedLoop g_ci_base;
static SimClosedLoop g_hot_base;
static SimState      g_legacy_sim;

/* Self-contained SHA-256 for determinism checks */
static uint32_t wa_rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

static void wa_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    static const uint32_t K[64] = {
        0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
        0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
        0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
        0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
        0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
        0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
        0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
        0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
    };
    uint32_t h[8] = {
        0x6a09e667u,0xbb67ae85u,0x3c6ef372u,0xa54ff53au,
        0x510e527fu,0x9b05688cu,0x1f83d9abu,0x5be0cd19u
    };
    uint8_t blk[64];
    uint64_t total_bits = (uint64_t)len * 8ULL;
    size_t pos = 0;

    while (pos + 64u <= len) {
        uint32_t w[64], a, b, c, d, e, f, g, hh;
        int i;
        for (i = 0; i < 16; ++i) {
            size_t o = pos + (size_t)i * 4u;
            w[i] = ((uint32_t)data[o] << 24) | ((uint32_t)data[o + 1] << 16) |
                   ((uint32_t)data[o + 2] << 8) | (uint32_t)data[o + 3];
        }
        for (i = 16; i < 64; ++i) {
            uint32_t s0 = wa_rotr(w[i - 15], 7) ^ wa_rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = wa_rotr(w[i - 2], 17) ^ wa_rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        a = h[0]; b = h[1]; c = h[2]; d = h[3];
        e = h[4]; f = h[5]; g = h[6]; hh = h[7];
        for (i = 0; i < 64; ++i) {
            uint32_t S1 = wa_rotr(e, 6) ^ wa_rotr(e, 11) ^ wa_rotr(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = hh + S1 + ch + K[i] + w[i];
            uint32_t S0 = wa_rotr(a, 2) ^ wa_rotr(a, 13) ^ wa_rotr(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
        pos += 64u;
    }

    {
        size_t rem = len - pos;
        int pad_two = (rem >= 56u) ? 1 : 0;
        int pass;
        for (pass = 0; pass <= pad_two; ++pass) {
            uint32_t w[64], a, b, c, d, e, f, g, hh;
            int i;
            memset(blk, 0, sizeof(blk));
            if (pass == 0) {
                if (rem > 0u) memcpy(blk, data + pos, rem);
                blk[rem] = 0x80u;
            }
            if (pass == pad_two) {
                for (i = 0; i < 8; ++i) {
                    blk[56 + i] = (uint8_t)(total_bits >> (56 - 8 * i));
                }
            }
            for (i = 0; i < 16; ++i) {
                w[i] = ((uint32_t)blk[i * 4] << 24) | ((uint32_t)blk[i * 4 + 1] << 16) |
                       ((uint32_t)blk[i * 4 + 2] << 8) | (uint32_t)blk[i * 4 + 3];
            }
            for (i = 16; i < 64; ++i) {
                uint32_t s0 = wa_rotr(w[i - 15], 7) ^ wa_rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
                uint32_t s1 = wa_rotr(w[i - 2], 17) ^ wa_rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
                w[i] = w[i - 16] + s0 + w[i - 7] + s1;
            }
            a = h[0]; b = h[1]; c = h[2]; d = h[3];
            e = h[4]; f = h[5]; g = h[6]; hh = h[7];
            for (i = 0; i < 64; ++i) {
                uint32_t S1 = wa_rotr(e, 6) ^ wa_rotr(e, 11) ^ wa_rotr(e, 25);
                uint32_t ch = (e & f) ^ ((~e) & g);
                uint32_t t1 = hh + S1 + ch + K[i] + w[i];
                uint32_t S0 = wa_rotr(a, 2) ^ wa_rotr(a, 13) ^ wa_rotr(a, 22);
                uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
                uint32_t t2 = S0 + maj;
                hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
            }
            h[0] += a; h[1] += b; h[2] += c; h[3] += d;
            h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
        }
    }
    for (int i = 0; i < 8; ++i) {
        out[i * 4 + 0] = (uint8_t)(h[i] >> 24);
        out[i * 4 + 1] = (uint8_t)(h[i] >> 16);
        out[i * 4 + 2] = (uint8_t)(h[i] >> 8);
        out[i * 4 + 3] = (uint8_t)(h[i]);
    }
}

static int step_stats(SimClosedLoop *cl, double duration_s,
                      double *peak_p0_bar, double *peak_rpm, double *peak_boost_pa,
                      double *max_twist_rad)
{
    uint64_t n_ticks = (uint64_t)floor(duration_s / 5.0e-5 + 0.5);
    double pk_p = 0.0, pk_rpm = 0.0, pk_boost = 0.0, pk_tw = 0.0;
    for (uint64_t i = 0; i < n_ticks; ++i) {
        if (sim_cl_step_tick(cl) != 0) return -1;
        double p_b = cl->sock_next.p_cyl_pa[0] * 1.0e-5;
        double rpm = cl->crank.omega * (30.0 / CORE_PI);
        double tw  = fabs(cl->pulley.theta_snout_rad - cl->pulley.theta_ring_rad);
        if (p_b > pk_p) pk_p = p_b;
        if (rpm > pk_rpm) pk_rpm = rpm;
        if (cl->sock_next.exh_out.p_boost_pa > pk_boost) pk_boost = cl->sock_next.exh_out.p_boost_pa;
        if (tw > pk_tw) pk_tw = tw;
    }
    if (peak_p0_bar) *peak_p0_bar = pk_p;
    if (peak_rpm) *peak_rpm = pk_rpm;
    if (peak_boost_pa) *peak_boost_pa = pk_boost;
    if (max_twist_rad) *max_twist_rad = pk_tw;
    return 0;
}

static int crank_and_settle(SimClosedLoop *cl, EcuCtrlEngineType eng, double T0, uint64_t seed)
{
    if (sim_cl_init(cl, LAYOUT_I4, eng, T0, seed) != 0) return -1;
    sim_cl_set_controls(cl, 1, 1, 0.05, 0, 0.0, 0);
    if (sim_cl_step_duration(cl, 0.50) != 0) return -1;
    sim_cl_set_controls(cl, 1, 0, 0.0, 0, 0.0, 0);
    if (sim_cl_step_duration(cl, 0.70) != 0) return -1;
    return 0;
}

static int test_wa1_pipe_cfl(void)
{
    Pipe1D p;
    int rc_gen = core_pipe1d_init(&p, 0.35, 0.044, 6, CORE_P_ATM, CORE_T_REF, 0.0);
    int gen_err = (rc_gen == -1 && (p.flags & SIM_ERR_CONFIG)) ? 1 : 0;

    int rc_bad_run = core_pipe1d_init_runner(&p, 0.35, 0.044, 3, CORE_P_ATM, CORE_T_REF, 0.0,
                                             CORE_GAMMA_AIR, CORE_R_AIR);
    int bad_run_err = (rc_bad_run == -1 && (p.flags & SIM_ERR_CONFIG)) ? 1 : 0;

    int rc_ok_run = core_pipe1d_init_runner(&p, 0.35, 0.044, 6, CORE_P_ATM, CORE_T_REF, 0.0,
                                            CORE_GAMMA_AIR, CORE_R_AIR);
    int ok_run = (rc_ok_run == 0 && !(p.flags & SIM_ERR_CONFIG)) ? 1 : 0;

    /* Rapid SI transient: idle -> WOT -> redline -> fuel cut decel */
    double si_pk_rpm = 0.0, ci_pk_rpm = 0.0, ci_pk_rail = 0.0;
    int si_ok = 1, ci_ok = 1;
    if (sim_cl_init(&g_cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 0xA101ULL) != 0) return 0;
    sim_cl_set_controls(&g_cl, 1, 1, 0.05, 0, 0.0, 0);
    if (sim_cl_step_duration(&g_cl, 0.35) != 0) si_ok = 0;
    sim_cl_set_controls(&g_cl, 1, 0, 0.0, 0, 0.0, 0);
    if (sim_cl_step_duration(&g_cl, 0.40) != 0) si_ok = 0;
    sim_cl_set_controls(&g_cl, 1, 0, 1.0, 0, 12.0, 0);
    if (step_stats(&g_cl, 0.65, NULL, &si_pk_rpm, NULL, NULL) != 0) si_ok = 0;
    sim_cl_set_controls(&g_cl, 1, 0, 0.0, 0, 0.0, 0);
    if (sim_cl_step_duration(&g_cl, 0.25) != 0) si_ok = 0;
    si_ok &= !(g_cl.flags & (SIM_ERR_NAN | SIM_WARN_CFL_SAT)) && (si_pk_rpm > 3500.0) &&
             isfinite(g_cl.sock_next.p_port_in_pa[0]) && isfinite(g_cl.sock_next.p_port_ex_pa[0]);

    /* Snapshot SHA-256 of SI runner transient end state */
    uint8_t h_si[32];
    wa_sha256((const uint8_t *)&g_cl.sock_next, sizeof(g_cl.sock_next), h_si);

    /* Rapid CRDI diesel transient: crank -> settle (check 0 false DTCs) -> snap WOT -> decel */
    if (sim_cl_init(&g_cl, LAYOUT_I4, ECUC_ENG_CI_DIESEL, 358.15, 0xA102ULL) != 0) return 0;
    sim_cl_set_controls(&g_cl, 1, 1, 0.05, 0, 0.0, 0);
    if (sim_cl_step_duration(&g_cl, 0.35) != 0) ci_ok = 0;
    sim_cl_set_controls(&g_cl, 1, 0, 0.0, 0, 0.0, 0);
    if (sim_cl_step_duration(&g_cl, 0.65) != 0) ci_ok = 0;
    int ci_idle_dtc = g_cl.ecu_fnd.out.dtc_active_count;
    sim_cl_set_controls(&g_cl, 1, 0, 1.0, 0, 18.0, 0);
    for (int i = 0; i < 12000; ++i) {
        if (sim_cl_step_tick(&g_cl) != 0) { ci_ok = 0; break; }
        double r = g_cl.crank.omega * (30.0 / CORE_PI);
        if (r > ci_pk_rpm) ci_pk_rpm = r;
        if (g_cl.sock_next.fuel_out.p_rail_pa > ci_pk_rail) ci_pk_rail = g_cl.sock_next.fuel_out.p_rail_pa;
    }
    sim_cl_set_controls(&g_cl, 1, 0, 0.0, 0, 0.0, 0);
    if (sim_cl_step_duration(&g_cl, 0.20) != 0) ci_ok = 0;
    ci_ok &= !(g_cl.flags & (SIM_ERR_NAN | SIM_WARN_CFL_SAT)) && (ci_idle_dtc == 0) &&
             (ci_pk_rpm > 2500.0) && (ci_pk_rail > 6.0e7);

    /* Legacy COUPLED_0D_1D throttle snap */
    int leg_ok = 1;
    EcuFuelMode modes[2] = { ECU_MODE_SI_PFI, ECU_MODE_CRDI_DIESEL };
    for (int m = 0; m < 2; ++m) {
        sim_init(&g_legacy_sim, LAYOUT_I4, modes[m], 0xB100ULL + (uint64_t)m);
        sim_set_physics_mode(&g_legacy_sim, SIM_PHYS_COUPLED_0D_1D);
        g_legacy_sim.starter_on = 0;
        g_legacy_sim.ecu.enabled = 1;
        g_legacy_sim.ecu.tps_target = 1.0;
        g_legacy_sim.dyno_brake_Nm = 10.0;
        for (int s = 0; s < 1500; ++s) {
            if (s == 1000) g_legacy_sim.ecu.tps_target = 0.0;
            if (sim_step_fixed(&g_legacy_sim, 0.00025) != 0) leg_ok = 0;
        }
        if (g_legacy_sim.flags & (SIM_ERR_NAN | SIM_WARN_CFL_SAT)) leg_ok = 0;
    }

    int pass = gen_err && bad_run_err && ok_run && si_ok && ci_ok && leg_ok;
    printf("  WA-1 (Pipe/CFL)    : ctor_guard=%d runner_min=%d SI_pk=%.0fRPM CI_pk=%.0fRPM/Prail=%.0fbar cfl_sat=%d sha=%02x%02x%02x%02x -> %s\n",
           gen_err && bad_run_err, ok_run, si_pk_rpm, ci_pk_rpm, ci_pk_rail * 1.0e-5,
           (g_cl.flags & SIM_WARN_CFL_SAT) ? 1 : 0, h_si[0], h_si[1], h_si[2], h_si[3],
           pass ? "PASS" : "FAIL");
    return pass;
}

static int run_recover_check(SimClosedLoop *cl, EcuDtcCode code)
{
    sim_cl_clear_dtcs(cl);
    if (sim_cl_step_duration(cl, 0.15) != 0) return 0;
    return (cl->ecu_fnd.diag.status[code] == DTC_ST_INACTIVE &&
            cl->ecu_fnd.out.dtc_active_count == 0 &&
            cl->ecu_fnd.out.mil_on == 0 &&
            cl->ecu_fnd.out.limp_home == 0);
}

static int test_wa2_faults_and_dtcs(void)
{
    int pass = 1;
    if (crank_and_settle(&g_si_base, ECUC_ENG_SI_GASOLINE, 358.15, 0xC101ULL) != 0) return 0;
    if (crank_and_settle(&g_ci_base, ECUC_ENG_CI_DIESEL,   358.15, 0xC102ULL) != 0) return 0;
    if (crank_and_settle(&g_hot_base, ECUC_ENG_SI_GASOLINE, 378.15, 0xC103ULL) != 0) return 0;
    /* Hot dyno soak condition: coolant just below 110 C alarm (108.5 C), head/block heat-soaked (124 C) */
    g_hot_base.cooling.T_eng_K           = 381.65;
    g_hot_base.cooling.T_rad_K           = 375.00;
    g_hot_base.sock_cur.cool_T_eng_K     = 381.65;
    g_hot_base.sock_next.cool_T_eng_K    = 381.65;
    g_hot_base.block_head.T_head_K       = 397.15;
    g_hot_base.block_head.T_block_K      = 393.15;
    g_hot_base.sock_cur.bh_out.T_head_K  = 397.15;
    g_hot_base.sock_next.bh_out.T_head_K = 397.15;

    if (g_si_base.ecu_fnd.out.dtc_active_count != 0 || g_ci_base.ecu_fnd.out.dtc_active_count != 0) {
        printf("  WA-2 pre-check FAIL: unexpected baseline DTCs (si=%d ci=%d)\n",
               g_si_base.ecu_fnd.out.dtc_active_count, g_ci_base.ecu_fnd.out.dtc_active_count);
        return 0;
    }

    /* Healthy loaded SI & CRDI baselines */
    double si_ref_p0 = 0.0, si_ref_tw = 0.0, ci_ref_p0 = 0.0;
    g_cl = g_si_base;
    sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
    step_stats(&g_cl, 0.35, &si_ref_p0, NULL, NULL, &si_ref_tw);
    double si_ref_rpm = g_cl.crank.omega * (30.0 / CORE_PI);

    g_cl = g_ci_base;
    sim_cl_set_controls(&g_cl, 1, 0, 0.35, 0, 15.0, 0);
    step_stats(&g_cl, 0.35, &ci_ref_p0, NULL, NULL, NULL);
    double ci_ref_rpm = g_cl.crank.omega * (30.0 / CORE_PI);

    /* 1. HPACT_IGN1 OPEN -> misfire + DTC_IGN_PRIMARY (P0351) + FF + clear */
    {
        double pk0 = 0.0;
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_IGN1, WIRE_FAULT_OPEN);
        sim_cl_step_duration(&g_cl, 0.20);
        step_stats(&g_cl, 0.20, &pk0, NULL, NULL, NULL);
        int dtc_ok = (g_cl.ecu_fnd.diag.status[DTC_IGN_PRIMARY] == DTC_ST_CONFIRMED) &&
                     (g_cl.ecu_fnd.diag.ff_rpm > 400.0);
        int phys_ok = (pk0 < 0.6 * si_ref_p0) && (g_cl.crank.omega * (30.0 / CORE_PI) < si_ref_rpm - 60.0);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_IGN1, WIRE_FAULT_NONE);
        sim_cl_step_duration(&g_cl, 0.40);
        int clr_ok = run_recover_check(&g_cl, DTC_IGN_PRIMARY);
        int ok = dtc_ok && phys_ok && clr_ok;
        pass &= ok;
        printf("  WA-2a (IGN1 OPEN)  : Pcyl0=%.1f vs %.1f bar P0351=%d clr=%d -> %s\n",
               pk0, si_ref_p0, dtc_ok, clr_ok, ok ? "PASS" : "FAIL");
    }

    /* 2. HPACT_IGN1 SHORT_VBATT -> misfire + DTC_IGN_PRIMARY (P0351) */
    {
        double pk0 = 0.0;
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_IGN1, WIRE_FAULT_SHORT_VBATT);
        sim_cl_step_duration(&g_cl, 0.20);
        step_stats(&g_cl, 0.20, &pk0, NULL, NULL, NULL);
        int ok = (pk0 < 0.6 * si_ref_p0) && (g_cl.ecu_fnd.diag.status[DTC_IGN_PRIMARY] == DTC_ST_CONFIRMED);
        pass &= ok;
        printf("  WA-2b (IGN1 VBAT)  : Pcyl0=%.1f bar P0351=%d -> %s\n",
               pk0, g_cl.ecu_fnd.diag.status[DTC_IGN_PRIMARY] == DTC_ST_CONFIRMED, ok ? "PASS" : "FAIL");
    }

    /* 3. HPACT_INJ1 OPEN (SI & CRDI) + HIGH_RES (CRDI) -> P0201 + fuel cut/derate */
    {
        double pk_si = 0.0, pk_ci = 0.0;
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_INJ1, WIRE_FAULT_OPEN);
        sim_cl_step_duration(&g_cl, 0.20);
        step_stats(&g_cl, 0.20, &pk_si, NULL, NULL, NULL);
        int si_dtc = (g_cl.ecu_fnd.diag.status[DTC_INJ_CIRCUIT] == DTC_ST_CONFIRMED);
        int si_no_burn = (g_cl.comb[0].out.Q_chem_W < 1.0);

        g_cl = g_ci_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.35, 0, 15.0, 0);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_INJ1, WIRE_FAULT_OPEN);
        sim_cl_step_duration(&g_cl, 0.20);
        step_stats(&g_cl, 0.20, &pk_ci, NULL, NULL, NULL);
        int ci_dtc = (g_cl.ecu_fnd.diag.status[DTC_INJ_CIRCUIT] == DTC_ST_CONFIRMED);
        int ci_cut = (g_cl.crank.omega * (30.0 / CORE_PI) < ci_ref_rpm - 40.0) && (pk_ci < 0.8 * ci_ref_p0);

        sim_cl_set_harness_act_fault(&g_cl, HPACT_INJ1, WIRE_FAULT_HIGH_RES);
        sim_cl_step_duration(&g_cl, 0.05);
        int hr_derate = (g_cl.inj_drv[0].v_boost_V < 72.0);
        int ok = si_dtc && si_no_burn && (pk_si < 0.70 * si_ref_p0) && ci_dtc && ci_cut && hr_derate;
        pass &= ok;
        printf("  WA-2c (INJ1 OPEN)  : SI_P0=%.1f CI_P0=%.1f P0201=(%d,%d) Vbst=%.1fV -> %s\n",
               pk_si, pk_ci, si_dtc, ci_dtc, g_cl.inj_drv[0].v_boost_V, ok ? "PASS" : "FAIL");
    }

    /* 4. HPACT_INJ1 SHORT_VBATT -> flooding + P0201 */
    {
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_INJ1, WIRE_FAULT_SHORT_VBATT);
        sim_cl_step_duration(&g_cl, 0.35);
        int ok = (g_cl.comb[0].out.lambda_actual < 0.7) &&
                 (g_cl.ecu_fnd.diag.status[DTC_INJ_CIRCUIT] == DTC_ST_CONFIRMED);
        pass &= ok;
        printf("  WA-2d (INJ1 VBAT)  : lam0=%.2f P0201=%d -> %s\n",
               g_cl.comb[0].out.lambda_actual,
               g_cl.ecu_fnd.diag.status[DTC_INJ_CIRCUIT] == DTC_ST_CONFIRMED, ok ? "PASS" : "FAIL");
    }

    /* 5. HPIN_CMP SHORT_GND -> P0340 + clear */
    {
        g_cl = g_si_base;
        sim_cl_set_harness_sens_fault(&g_cl, HPIN_CMP, WIRE_FAULT_SHORT_GND);
        sim_cl_step_duration(&g_cl, 0.30);
        int dtc_ok = (g_cl.ecu_fnd.diag.status[DTC_CMP_LOSS] == DTC_ST_CONFIRMED);
        sim_cl_set_harness_sens_fault(&g_cl, HPIN_CMP, WIRE_FAULT_NONE);
        sim_cl_step_duration(&g_cl, 0.25);
        int clr_ok = run_recover_check(&g_cl, DTC_CMP_LOSS);
        int ok = dtc_ok && clr_ok;
        pass &= ok;
        printf("  WA-2e (CMP LOSS)   : P0340=%d clr=%d -> %s\n", dtc_ok, clr_ok, ok ? "PASS" : "FAIL");
    }

    /* 6. CL_FAULT_TIMING_JUMPED_TEETH -> P0016 (no P0340) + CL_FAULT_TIMING_SNAPPED */
    {
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_TIMING_JUMPED_TEETH, 2.0);
        sim_cl_step_duration(&g_cl, 0.35);
        double err_deg = g_cl.timing_drive.phase_error_crank_deg;
        int dtc_ok = (g_cl.ecu_fnd.diag.status[DTC_CAM_CRANK_CORR] == DTC_ST_CONFIRMED) &&
                     (g_cl.ecu_fnd.diag.status[DTC_CMP_LOSS] == DTC_ST_INACTIVE);
        int phys_ok = (fabs(err_deg + 30.0) < 3.0) && (g_cl.crank.omega * (30.0 / CORE_PI) < si_ref_rpm - 20.0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_TIMING_JUMPED_TEETH, 0.0);
        sim_cl_step_duration(&g_cl, 0.25);
        int clr_ok = run_recover_check(&g_cl, DTC_CAM_CRANK_CORR);

        g_cl = g_si_base;
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_TIMING_SNAPPED, 1.0);
        sim_cl_step_duration(&g_cl, 0.35);
        int snap_ok = (g_cl.timing_drive.omega_cam_rads < 5.0);
        int ok = dtc_ok && phys_ok && clr_ok && snap_ok;
        pass &= ok;
        printf("  WA-2f (Timing)     : err=%.1fdeg P0016=%d clr=%d snap_cam=%.1f -> %s\n",
               err_deg, dtc_ok, clr_ok, g_cl.timing_drive.omega_cam_rads, ok ? "PASS" : "FAIL");
    }

    /* 7. CL_FAULT_O2_OPEN + HPIN_O2 SHORT_VBATT -> P0134 / P0130 */
    {
        g_cl = g_si_base;
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_O2_OPEN, 1.0);
        sim_cl_step_duration(&g_cl, 0.15);
        int o2_a = (g_cl.ecu_fnd.diag.status[DTC_O2_FAULT] == DTC_ST_CONFIRMED);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_O2_OPEN, 0.0);
        sim_cl_clear_dtcs(&g_cl);
        sim_cl_set_harness_sens_fault(&g_cl, HPIN_O2, WIRE_FAULT_SHORT_VBATT);
        sim_cl_step_duration(&g_cl, 0.15);
        int o2_b = (g_cl.ecu_fnd.diag.status[DTC_O2_FAULT] == DTC_ST_CONFIRMED);
        sim_cl_set_harness_sens_fault(&g_cl, HPIN_O2, WIRE_FAULT_NONE);
        sim_cl_step_duration(&g_cl, 0.10);
        int clr_ok = run_recover_check(&g_cl, DTC_O2_FAULT);
        int ok = o2_a && o2_b && clr_ok;
        pass &= ok;
        printf("  WA-2g (O2 Fault)   : open=%d vbat=%d clr=%d -> %s\n", o2_a, o2_b, clr_ok, ok ? "PASS" : "FAIL");
    }

    /* 8. CL_FAULT_FUEL_LP_DEAD -> P0087 + rail drop */
    {
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_FUEL_LP_DEAD, 1.0);
        sim_cl_step_duration(&g_cl, 0.30);
        int ok = (g_cl.fuel.out.p_rail_pa < 0.5e5) &&
                 (g_cl.ecu_fnd.diag.status[DTC_RAIL_PRESS_LOW] == DTC_ST_CONFIRMED);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_FUEL_LP_DEAD, 0.0);
        sim_cl_step_duration(&g_cl, 0.35);
        int clr_ok = (g_cl.fuel.out.p_rail_pa > 2.5e5) && run_recover_check(&g_cl, DTC_RAIL_PRESS_LOW);
        ok &= clr_ok;
        pass &= ok;
        printf("  WA-2h (LP Fuel)    : Prail=%.2fbar P0087=%d clr=%d -> %s\n",
               g_cl.fuel.out.p_rail_pa * 1e-5, ok, clr_ok, ok ? "PASS" : "FAIL");
    }

    /* 9. CL_FAULT_OIL_STARVE -> P0524 + Limp */
    {
        g_cl = g_si_base;
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_OIL_STARVE, 0.92);
        sim_cl_step_duration(&g_cl, 0.25);
        double p_oil_lo = g_cl.oil_circuit.p_gallery_pa;
        int dtc_ok = (g_cl.ecu_fnd.diag.status[DTC_OIL_PRESS_LOW] == DTC_ST_CONFIRMED) &&
                     (g_cl.ecu_fnd.out.limp_home == 1) && (p_oil_lo < 75000.0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_OIL_STARVE, 0.0);
        sim_cl_step_duration(&g_cl, 0.25);
        int clr_ok = (g_cl.oil_circuit.p_gallery_pa > 1.2e5) && run_recover_check(&g_cl, DTC_OIL_PRESS_LOW);
        int ok = dtc_ok && clr_ok;
        pass &= ok;
        printf("  WA-2i (Oil Starve) : Poil=%.2fbar Limp=%d P0524=%d clr=%d -> %s\n",
               p_oil_lo * 1e-5, dtc_ok, dtc_ok, clr_ok, ok ? "PASS" : "FAIL");
    }

    /* 10. Cooling faults: healthy cools down (<383.15K), pump broken & thermo closed -> P0217 + Limp */
    {
        g_cl = g_hot_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.80, 0, 25.0, 0);
        sim_cl_step_duration(&g_cl, 2.50);
        double t_ok = g_cl.cooling.T_eng_K;
        int healthy_ok = (t_ok < 383.15) && (g_cl.ecu_fnd.diag.status[DTC_CLT_OVERTEMP] == DTC_ST_INACTIVE);

        g_cl = g_hot_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.80, 0, 25.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_COOL_PUMP_BROKEN, 1.0);
        for (int s = 0; s < 50 && g_cl.ecu_fnd.diag.status[DTC_CLT_OVERTEMP] != DTC_ST_CONFIRMED; ++s) {
            sim_cl_step_duration(&g_cl, 0.20);
        }
        double t_pump = g_cl.cooling.T_eng_K;
        int pump_ok = (t_pump >= 383.15) &&
                      (g_cl.ecu_fnd.diag.status[DTC_CLT_OVERTEMP] == DTC_ST_CONFIRMED) &&
                      (g_cl.ecu_fnd.out.limp_home == 1) &&
                      (g_cl.sock_next.ecu_ctrl_out.etc_cmd <= 0.251);

        g_cl = g_hot_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.80, 0, 25.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_COOL_THERMO_CLOSED, 1.0);
        for (int s = 0; s < 40 && g_cl.ecu_fnd.diag.status[DTC_CLT_OVERTEMP] != DTC_ST_CONFIRMED; ++s) {
            sim_cl_step_duration(&g_cl, 0.15);
        }
        double t_thermo = g_cl.cooling.T_eng_K;
        int thermo_ok = (t_thermo >= 383.15) &&
                        (g_cl.ecu_fnd.diag.status[DTC_CLT_OVERTEMP] == DTC_ST_CONFIRMED) &&
                        (g_cl.ecu_fnd.out.limp_home == 1);
        int ok = healthy_ok && pump_ok && thermo_ok;
        pass &= ok;
        printf("  WA-2j (Overheat)   : OK=%.1fC PumpBrk=%.1fC ThermoCls=%.1fC P0217=(%d,%d) -> %s\n",
               t_ok - 273.15, t_pump - 273.15, t_thermo - 273.15, pump_ok, thermo_ok,
               ok ? "PASS" : "FAIL");
    }

    /* 11. CL_FAULT_WG_STUCK_CLOSED -> P0234 + Limp */
    {
        double pk_boost_ok = 0.0, pk_boost_fault = 0.0;
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 1.0, 0, 42.0, 0);
        step_stats(&g_cl, 1.60, NULL, NULL, &pk_boost_ok, NULL);
        int healthy_ok = (g_cl.ecu_fnd.diag.status[DTC_OVERBOOST] == DTC_ST_INACTIVE);

        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 1.0, 0, 42.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_WG_STUCK_CLOSED, 1.0);
        step_stats(&g_cl, 1.60, NULL, NULL, &pk_boost_fault, NULL);
        int dtc_ok = (pk_boost_fault > 2.35e5) &&
                     (g_cl.ecu_fnd.diag.status[DTC_OVERBOOST] == DTC_ST_CONFIRMED) &&
                     (g_cl.ecu_fnd.out.limp_home == 1) &&
                     (g_cl.sock_next.ecu_ctrl_out.etc_cmd <= 0.251);
        int ok = healthy_ok && dtc_ok;
        pass &= ok;
        printf("  WA-2k (Overboost)  : BoostOK=%.2f vs Stuck=%.2fbar P0234=%d Limp=%d -> %s\n",
               pk_boost_ok * 1e-5, pk_boost_fault * 1e-5, dtc_ok, g_cl.ecu_fnd.out.limp_home,
               ok ? "PASS" : "FAIL");
    }

    /* 12. CL_FAULT_HEAD_GASKET_BLOWN, CL_FAULT_PULLEY_DELAM, CL_FAULT_DPF_CLOGGED (P2002) */
    {
        double pk_gk_ref = 0.0, pk_gk = 0.0, tw_delam = 0.0;
        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_step_duration(&g_cl, 0.25);
        step_stats(&g_cl, 0.25, &pk_gk_ref, NULL, NULL, NULL);

        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        double t_cool_pre = g_cl.cooling.T_eng_K;
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_HEAD_GASKET_BLOWN, 1.0);
        sim_cl_step_duration(&g_cl, 0.25);
        step_stats(&g_cl, 0.25, &pk_gk, NULL, NULL, NULL);
        double gk_wht = g_cl.smoke.out.white_frac;
        int gk_ok = (gk_wht > 0.01) && (pk_gk < pk_gk_ref) &&
                    (g_cl.cooling.T_eng_K > t_cool_pre);

        g_cl = g_si_base;
        sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 12.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_PULLEY_DELAM, 1.0);
        step_stats(&g_cl, 0.35, NULL, NULL, NULL, &tw_delam);
        int delam_ok = (tw_delam > 2.5 * si_ref_tw);

        g_cl = g_ci_base;
        double dp_ref = g_cl.smoke.out.dp_dpf_pa;
        sim_cl_set_controls(&g_cl, 1, 0, 0.35, 0, 15.0, 0);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_DPF_CLOGGED, 1.0);
        sim_cl_step_duration(&g_cl, 0.25);
        double dp_clog = g_cl.smoke.out.dp_dpf_pa;
        int dpf_dtc = (dp_clog > dp_ref * 5.0) &&
                      (g_cl.ecu_fnd.diag.status[DTC_DPF_CLOGGED] == DTC_ST_CONFIRMED);
        sim_cl_set_engine_fault(&g_cl, CL_FAULT_DPF_CLOGGED, 0.0);
        g_cl.smoke.dpf_soot_kg = 0.0;
        sim_cl_step_duration(&g_cl, 0.10);
        int dpf_clr = run_recover_check(&g_cl, DTC_DPF_CLOGGED);

        int ok = gk_ok && delam_ok && dpf_dtc && dpf_clr;
        pass &= ok;
        printf("  WA-2l (Mech/DPF)   : Gasket(P=%.1f wht=%.2f ok=%d) Delam=%.3fvs%.3f(ok=%d) DPF(P2002=%d clr=%d) -> %s\n",
               pk_gk, gk_wht, gk_ok, tw_delam, si_ref_tw, delam_ok, dpf_dtc, dpf_clr,
               ok ? "PASS" : "FAIL");
    }

    return pass;
}

static void run_wa3_sequence(SimClosedLoop *cl, SimClTelemetry *tm_out)
{
    sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 0xA301ULL);
    sim_cl_set_controls(cl, 1, 1, 0.05, 0, 0.0, 0);
    sim_cl_step_duration(cl, 0.35);
    sim_cl_set_controls(cl, 1, 0, 0.25, 0, 12.0, 0);
    sim_cl_step_duration(cl, 0.65);

    sim_cl_set_harness_act_fault(cl, HPACT_IGN1, WIRE_FAULT_OPEN);
    sim_cl_set_engine_fault(cl, CL_FAULT_TIMING_JUMPED_TEETH, 2.0);
    sim_cl_set_engine_fault(cl, CL_FAULT_OIL_STARVE, 0.92);
    sim_cl_step_duration(cl, 0.35);

    sim_cl_set_harness_act_fault(cl, HPACT_IGN1, WIRE_FAULT_NONE);
    sim_cl_set_engine_fault(cl, CL_FAULT_TIMING_JUMPED_TEETH, 0.0);
    sim_cl_set_engine_fault(cl, CL_FAULT_OIL_STARVE, 0.0);
    sim_cl_step_duration(cl, 0.20);
    sim_cl_clear_dtcs(cl);
    sim_cl_step_duration(cl, 0.30);
    sim_cl_get_telemetry(cl, tm_out);
}

static int test_wa3_determinism(void)
{
    SimClTelemetry ta, tb;
    uint8_t ha[32], hb[32];
    run_wa3_sequence(&g_cl, &ta);
    run_wa3_sequence(&g_cl_b, &tb);

    int cmp_cl = memcmp(&g_cl, &g_cl_b, sizeof(g_cl));
    int cmp_tm = memcmp(&ta, &tb, sizeof(ta));
    wa_sha256((const uint8_t *)&g_cl, sizeof(g_cl), ha);
    wa_sha256((const uint8_t *)&g_cl_b, sizeof(g_cl_b), hb);

    int ok = (cmp_cl == 0) && (cmp_tm == 0) && (memcmp(ha, hb, 32) == 0) &&
             (ta.dtc_count == 0) && (ta.limp_home == 0) && (ta.rpm > 1000.0);
    printf("  WA-3 (Determinism) : RPM=%.4f memcmp=(%d,%d) clr_dtc=%d sha=%02x%02x%02x%02x -> %s\n",
           ta.rpm, cmp_cl, cmp_tm, ta.dtc_count, ha[0], ha[1], ha[2], ha[3],
           ok ? "PASS" : "FAIL");
    return ok;
}

int main(void)
{
    int p1, p2, p3, overall;
    printf("=== Workstream A: Physics Fidelity, Subsystem Wiring & ECU DTC Verification ===\n");
    p1 = test_wa1_pipe_cfl();
    p2 = test_wa2_faults_and_dtcs();
    p3 = test_wa3_determinism();
    overall = p1 && p2 && p3;
    printf("Workstream A Summary: WA-1=%s WA-2=%s WA-3=%s | OVERALL: %s\n",
           p1 ? "PASS" : "FAIL", p2 ? "PASS" : "FAIL", p3 ? "PASS" : "FAIL",
           overall ? "PASS" : "FAIL");
    return overall ? 0 : 1;
}

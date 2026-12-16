#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "sim_orchestrator.h"

static SimClosedLoop g_cl_a;
static SimClosedLoop g_cl_b;
static SimCheckpoint g_ck_a[SIM_CHECKPOINT_CAP];
static SimCheckpoint g_ck_b[SIM_CHECKPOINT_CAP];
static SimReplayCmd  g_log[SIM_CMD_LOG_CAP];

static void encode_cmd24(uint8_t out[SIM_CMD24_BYTES],
                         uint8_t op, uint8_t a, uint8_t b, uint8_t c,
                         uint32_t u32a, double f64a, double f64b)
{
    uint64_t ua = 0ULL, ub = 0ULL;
    memset(out, 0, SIM_CMD24_BYTES);
    out[0] = op;
    out[1] = a;
    out[2] = b;
    out[3] = c;
    out[4] = (uint8_t)(u32a);
    out[5] = (uint8_t)(u32a >> 8);
    out[6] = (uint8_t)(u32a >> 16);
    out[7] = (uint8_t)(u32a >> 24);
    memcpy(&ua, &f64a, 8u);
    memcpy(&ub, &f64b, 8u);
    out[8]  = (uint8_t)(ua);        out[9]  = (uint8_t)(ua >> 8);
    out[10] = (uint8_t)(ua >> 16);  out[11] = (uint8_t)(ua >> 24);
    out[12] = (uint8_t)(ua >> 32);  out[13] = (uint8_t)(ua >> 40);
    out[14] = (uint8_t)(ua >> 48);  out[15] = (uint8_t)(ua >> 56);
    out[16] = (uint8_t)(ub);        out[17] = (uint8_t)(ub >> 8);
    out[18] = (uint8_t)(ub >> 16);  out[19] = (uint8_t)(ub >> 24);
    out[20] = (uint8_t)(ub >> 32);  out[21] = (uint8_t)(ub >> 40);
    out[22] = (uint8_t)(ub >> 48);  out[23] = (uint8_t)(ub >> 56);
}

static int test_m8_c1_clock_divider(void)
{
    MasterClock clk;
    ClockTickFlags fl;
    uint32_t t;
    uint64_t cnt_1d_div1 = 0ULL, cnt_1d_div2 = 0ULL, cnt_1d_div4 = 0ULL;

    core_clock_init_default(&clk);
    if (clk.cfg.dt_ns != 50000ULL || clk.cfg.div_1d != 2u) {
        fprintf(stderr, "M8-C1 FAIL: unexpected default clock dt_ns=%llu div_1d=%u\n",
                (unsigned long long)clk.cfg.dt_ns, clk.cfg.div_1d);
        return 1;
    }
    if (core_clock_set_1d_divider(&clk, 0u) == 0) {
        fprintf(stderr, "M8-C1 FAIL: div_1d=0 must be rejected\n");
        return 1;
    }

    for (t = 0u; t < 200u; ++t) {
        core_clock_step(&clk, &fl);
        if (fl.run_1d) {
            cnt_1d_div2++;
            if (fabs(fl.dt_1d_s - 100.0e-6) > 1e-12) {
                fprintf(stderr, "M8-C1 FAIL: div_1d=2 dt_1d_s=%.9f\n", fl.dt_1d_s);
                return 1;
            }
        }
    }

    core_clock_reset(&clk);
    if (core_clock_set_1d_divider(&clk, 1u) != 0) return 1;
    for (t = 0u; t < 200u; ++t) {
        core_clock_step(&clk, &fl);
        if (fl.run_1d) cnt_1d_div1++;
    }

    core_clock_reset(&clk);
    if (core_clock_set_1d_divider(&clk, 4u) != 0) return 1;
    for (t = 0u; t < 200u; ++t) {
        core_clock_step(&clk, &fl);
        if (fl.run_1d) {
            cnt_1d_div4++;
            if (fabs(fl.dt_1d_s - 200.0e-6) > 1e-12) {
                fprintf(stderr, "M8-C1 FAIL: div_1d=4 dt_1d_s=%.9f\n", fl.dt_1d_s);
                return 1;
            }
        }
    }

    if (cnt_1d_div1 != 200ULL || cnt_1d_div2 != 100ULL || cnt_1d_div4 != 50ULL) {
        fprintf(stderr, "M8-C1 FAIL: counts div1=%llu div2=%llu div4=%llu\n",
                (unsigned long long)cnt_1d_div1,
                (unsigned long long)cnt_1d_div2,
                (unsigned long long)cnt_1d_div4);
        return 1;
    }

    printf("  M8-C1 (MasterClock 1D Divider): div1=%llu div2=%llu(100us) div4=%llu(200us) -> PASS\n",
           (unsigned long long)cnt_1d_div1,
           (unsigned long long)cnt_1d_div2,
           (unsigned long long)cnt_1d_div4);
    return 0;
}

static int test_m8_c2_digest_and_replay(void)
{
    uint8_t cmd[SIM_CMD24_BYTES];
    uint32_t n_log, n_ck_a, n_ck_b, i;
    SimStateDigest da, db;
    char hex_a[65], hex_b[65];

    if (sim_cl_init(&g_cl_a, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 42ULL) != 0) {
        fprintf(stderr, "M8-C2 FAIL: sim_cl_init A failed\n");
        return 1;
    }
    sim_cl_ckpt_set_interval(&g_cl_a, 2000u);
    sim_cl_cmd_log_clear(&g_cl_a);
    sim_cl_cmd_log_set_active(&g_cl_a, 1);

    /* Tick 0: crank with starter */
    encode_cmd24(cmd, (uint8_t)SIM_CMD_CL_CONTROLS, 1u, 1u, 0u, 0u, 0.12, 0.0);
    if (sim_cl_apply_cmd24(&g_cl_a, cmd, 1) != 0) return 1;
    if (sim_cl_step_ticks(&g_cl_a, 10000u) != 0) return 1;

    /* Tick 10000: release starter, add dyno load + throttle chirp */
    encode_cmd24(cmd, (uint8_t)SIM_CMD_CL_CONTROLS, 1u, 0u, 2u, 0u, 0.45, 35.0);
    if (sim_cl_apply_cmd24(&g_cl_a, cmd, 1) != 0) return 1;
    if (sim_cl_step_ticks(&g_cl_a, 4000u) != 0) return 1;

    /* Tick 14000: inject TPS1 open wire fault */
    encode_cmd24(cmd, (uint8_t)SIM_CMD_SET_SENS_FAULT, 3u, 1u, 0u, 0u, 0.0, 0.0);
    if (sim_cl_apply_cmd24(&g_cl_a, cmd, 1) != 0) return 1;
    if (sim_cl_step_ticks(&g_cl_a, 3000u) != 0) return 1;

    /* Tick 17000: heal fault & clear DTCs */
    encode_cmd24(cmd, (uint8_t)SIM_CMD_SET_SENS_FAULT, 3u, 0u, 0u, 0u, 0.0, 0.0);
    if (sim_cl_apply_cmd24(&g_cl_a, cmd, 1) != 0) return 1;
    encode_cmd24(cmd, (uint8_t)SIM_CMD_CLEAR_DTCS, 0u, 0u, 0u, 0u, 0.0, 0.0);
    if (sim_cl_apply_cmd24(&g_cl_a, cmd, 1) != 0) return 1;
    if (sim_cl_step_ticks(&g_cl_a, 3000u) != 0) return 1;

    sim_cl_cmd_log_set_active(&g_cl_a, 0);
    n_log  = sim_cl_cmd_log_copy_fifo(&g_cl_a, g_log, SIM_CMD_LOG_CAP);
    n_ck_a = sim_cl_ckpt_copy_fifo(&g_cl_a, g_ck_a, SIM_CHECKPOINT_CAP);
    sim_cl_compute_digest(&g_cl_a, &da);
    sim_cl_digest_to_hex(&da, hex_a);

    if (n_log != 5u || n_ck_a != 10u) {
        fprintf(stderr, "M8-C2 FAIL: expected 5 cmds / 10 ckpts, got %u / %u\n", n_log, n_ck_a);
        return 1;
    }

    /* Replay exact recorded command log into fresh SimClosedLoop instance B */
    memset(&g_cl_b, 0, sizeof(g_cl_b));
    sim_cl_ckpt_set_interval(&g_cl_b, 2000u);
    if (sim_cl_replay_load(&g_cl_b, g_log, n_log) != 0) return 1;
    sim_cl_replay_set_armed(&g_cl_b, 1);

    if (sim_cl_init(&g_cl_b, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 42ULL) != 0) return 1;
    if (sim_cl_step_to_tick(&g_cl_b, 20000ULL) != 0) return 1;

    n_ck_b = sim_cl_ckpt_copy_fifo(&g_cl_b, g_ck_b, SIM_CHECKPOINT_CAP);
    sim_cl_compute_digest(&g_cl_b, &db);
    sim_cl_digest_to_hex(&db, hex_b);

    if (n_ck_b != n_ck_a || g_cl_b.replay_queue.applied != (uint64_t)n_log) {
        fprintf(stderr, "M8-C2 FAIL: replay count mismatch ckpts=%u/%u applied=%llu\n",
                n_ck_b, n_ck_a, (unsigned long long)g_cl_b.replay_queue.applied);
        return 1;
    }
    for (i = 0u; i < n_ck_a; ++i) {
        if (g_ck_a[i].tick_u64 != g_ck_b[i].tick_u64 ||
            g_ck_a[i].fnv64 != g_ck_b[i].fnv64 ||
            memcmp(g_ck_a[i].sha256, g_ck_b[i].sha256, 32u) != 0) {
            fprintf(stderr, "M8-C2 FAIL: checkpoint %u mismatch at tick %llu\n",
                    i, (unsigned long long)g_ck_a[i].tick_u64);
            return 1;
        }
    }
    if (da.fnv64 != db.fnv64 || memcmp(da.sha256, db.sha256, 32u) != 0) {
        fprintf(stderr, "M8-C2 FAIL: final digest mismatch\n  A=%s\n  B=%s\n", hex_a, hex_b);
        return 1;
    }

    printf("  M8-C2 (Replay & SHA-256 Match): cmds=%u ckpts=%u sha256=%.16s.. -> PASS\n",
           n_log, n_ck_a, hex_a);
    return 0;
}

int main(void)
{
    printf("=== M8 C99 MasterClock Divider, Canonical Digest & Deterministic Replay ===\n");
    if (test_m8_c1_clock_divider() != 0) return 1;
    if (test_m8_c2_digest_and_replay() != 0) return 1;
    printf("M8 C99 Summary: M8-C1=PASS M8-C2=PASS | OVERALL: PASS\n");
    return 0;
}

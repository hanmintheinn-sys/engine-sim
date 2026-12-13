#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "core_ecu.h"
#include "sim_orchestrator.h"

/* Static SimState instances in .bss (never on stack, ~6 MB each) */
static SimState g_sim1;
static SimState g_sim2;
static SimState g_sim3;

/* ---------- Compact Dependency-Free C99 SHA-256 (FIPS 180-4 From Primes) ---------- */
typedef struct {
    uint32_t h[8];
    uint32_t k[64];
    uint8_t  buf[64];
    size_t   buflen;
    uint64_t total_bytes;
} MiniSha256;

static uint32_t rotr32(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}

static int is_prime_int(int n)
{
    int d;
    if (n < 2) return 0;
    for (d = 2; d * d <= n; ++d) {
        if ((n % d) == 0) return 0;
    }
    return 1;
}

static void sha256_init(MiniSha256 *ctx)
{
    int p = 2, cnt = 0;
    memset(ctx, 0, sizeof(*ctx));
    while (cnt < 64) {
        if (is_prime_int(p)) {
            double c = cbrt((double)p);
            double cf = c - floor(c);
            ctx->k[cnt] = (uint32_t)(cf * 4294967296.0);
            if (cnt < 8) {
                double s = sqrt((double)p);
                double sf = s - floor(s);
                ctx->h[cnt] = (uint32_t)(sf * 4294967296.0);
            }
            cnt++;
        }
        p++;
    }
}

static void sha256_compress(MiniSha256 *ctx, const uint8_t blk[64])
{
    uint32_t w[64];
    uint32_t a, b, c, d, e, f, g, h;
    int i;

    for (i = 0; i < 16; ++i) {
        w[i] = ((uint32_t)blk[4 * i] << 24) | ((uint32_t)blk[4 * i + 1] << 16) |
               ((uint32_t)blk[4 * i + 2] << 8) | (uint32_t)blk[4 * i + 3];
    }
    for (i = 16; i < 64; ++i) {
        uint32_t s0 = rotr32(w[i - 15], 7u) ^ rotr32(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
        uint32_t s1 = rotr32(w[i - 2], 17u) ^ rotr32(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    a = ctx->h[0]; b = ctx->h[1]; c = ctx->h[2]; d = ctx->h[3];
    e = ctx->h[4]; f = ctx->h[5]; g = ctx->h[6]; h = ctx->h[7];

    for (i = 0; i < 64; ++i) {
        uint32_t S1  = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        uint32_t ch  = (e & f) ^ ((~e) & g);
        uint32_t t1  = h + S1 + ch + ctx->k[i] + w[i];
        uint32_t S0  = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2  = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    ctx->h[0] += a; ctx->h[1] += b; ctx->h[2] += c; ctx->h[3] += d;
    ctx->h[4] += e; ctx->h[5] += f; ctx->h[6] += g; ctx->h[7] += h;
}

static void sha256_update(MiniSha256 *ctx, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    size_t i;
    for (i = 0; i < len; ++i) {
        ctx->buf[ctx->buflen++] = p[i];
        ctx->total_bytes++;
        if (ctx->buflen == 64u) {
            sha256_compress(ctx, ctx->buf);
            ctx->buflen = 0u;
        }
    }
}

static void sha256_final_hex(MiniSha256 *ctx, char hex_out[65])
{
    uint64_t bits = ctx->total_bytes * 8ULL;
    uint8_t pad = 0x80u;
    uint8_t zero = 0x00u;
    uint8_t len_be[8];
    int i;

    sha256_update(ctx, &pad, 1u);
    while (ctx->buflen != 56u) {
        sha256_update(ctx, &zero, 1u);
    }
    for (i = 0; i < 8; ++i) {
        len_be[i] = (uint8_t)((bits >> (56 - 8 * i)) & 0xFFu);
    }
    sha256_update(ctx, len_be, 8u);
    for (i = 0; i < 8; ++i) {
        sprintf(hex_out + 8 * i, "%08x", ctx->h[i]);
    }
    hex_out[64] = '\0';
}

/* ---------- E1: Trigger Wheel Accuracy, Phase Lock & Fault Recovery ---------- */
static int run_e1(FILE *jf)
{
    static const char *pnames[4] = {"60-2", "36-2", "36-1", "36-2+1"};
    static const long long exp_teeth[4] = {5800, 3400, 3500, 3500};
    int pid, mode, all_ok = 1;
    double worst_accel_err = 0.0, worst_steady_err = 0.0;

    for (pid = 0; pid < 4; ++pid) {
        TriggerConfig cfg;
        core_ecu_trigger_init_pattern(&cfg, pid);

        for (mode = 0; mode < 2; ++mode) {
            TriggerState st;
            double dt = 0.0002;
            double t = 0.0, theta = 0.0;
            double rev_lock_crank = -1.0, rev_lock_720 = -1.0;
            double max_rpm_err_pct = 0.0;
            double target_theta = 100.0 * CORE_TWO_PI;

            core_ecu_trigger_reset(&st);
            while (theta < target_theta - 1.0e-12) {
                double rpm_cur, w_cur, w_next, th_next, step_dt = dt;
                if (mode == 0) {
                    /* Smooth cranking acceleration 200 -> 1200 -> 6000 RPM */
                    double s1 = 0.5 * (1.0 + tanh((t - 0.8) / 0.35));
                    double s2 = 0.5 * (1.0 + tanh((t - 2.2) / 0.60));
                    rpm_cur = 200.0 + 1000.0 * s1 + 4800.0 * s2;
                } else {
                    rpm_cur = 6000.0;
                }
                w_cur = rpm_cur * (CORE_PI / 30.0);
                if (mode == 0) {
                    double t2 = t + dt;
                    double s1 = 0.5 * (1.0 + tanh((t2 - 0.8) / 0.35));
                    double s2 = 0.5 * (1.0 + tanh((t2 - 2.2) / 0.60));
                    w_next = (200.0 + 1000.0 * s1 + 4800.0 * s2) * (CORE_PI / 30.0);
                } else {
                    w_next = w_cur;
                }
                th_next = theta + 0.5 * (w_cur + w_next) * step_dt;
                if (th_next > target_theta) {
                    step_dt *= (target_theta - theta) / (th_next - theta);
                    th_next = target_theta;
                }

                {
                    int em = core_ecu_trigger_step(&cfg, &st, theta, th_next, t, step_dt);
                    if (em > 0) {
                        if (rev_lock_crank < 0.0 && st.sync_state >= ECU_SYNC_CRANK) {
                            rev_lock_crank = st.theta_last_tooth / CORE_TWO_PI;
                        }
                        if (rev_lock_720 < 0.0 && st.sync_state == ECU_SYNC_FULL_720) {
                            rev_lock_720 = st.theta_last_tooth / CORE_TWO_PI;
                        }
                        if (st.sync_state == ECU_SYNC_FULL_720 && st.tooth_count > 10) {
                            double t_ev = st.t_last_tooth;
                            double w_true;
                            if (mode == 0) {
                                double s1 = 0.5 * (1.0 + tanh((t_ev - 0.8) / 0.35));
                                double s2 = 0.5 * (1.0 + tanh((t_ev - 2.2) / 0.60));
                                w_true = (200.0 + 1000.0 * s1 + 4800.0 * s2) * (CORE_PI / 30.0);
                            } else {
                                w_true = 6000.0 * (CORE_PI / 30.0);
                            }
                            double err_pct = 100.0 * fabs(st.omega_meas - w_true) / w_true;
                            max_rpm_err_pct = core_max(max_rpm_err_pct, err_pct);
                        }
                    }
                }
                theta = th_next;
                t += step_dt;
            }

            if (mode == 0) worst_accel_err  = core_max(worst_accel_err,  max_rpm_err_pct);
            else           worst_steady_err = core_max(worst_steady_err, max_rpm_err_pct);

            if (st.tooth_count != exp_teeth[pid] ||
                rev_lock_crank < 0.0 || rev_lock_crank > 1.0001 ||
                rev_lock_720   < 0.0 || rev_lock_720   > 1.0001 ||
                st.sync_loss_count != 0 || max_rpm_err_pct > 0.1) {
                all_ok = 0;
            }
            if (mode == 0) {
                printf("  E1 %-6s: teeth=%lld/%lld lock=%.3f rev accel_err=%.5f%% gaps_bad=%lld\n",
                       pnames[pid], st.tooth_count, exp_teeth[pid],
                       rev_lock_720, max_rpm_err_pct, st.sync_loss_count);
            }
        }
    }

    /* Fault & zero-RPM guard check on 60-2 */
    TriggerConfig cfg60;
    TriggerState stf;
    core_ecu_trigger_init_pattern(&cfg60, 0);
    core_ecu_trigger_reset(&stf);
    core_ecu_trigger_step(&cfg60, &stf, 0.0, 0.0, 0.0, 0.001);
    int zero_ok = (stf.tooth_count == 0 && stf.omega_meas == 0.0 && stf.sync_state == ECU_SYNC_NONE);

    /* Run 3000 RPM, inject 1 dropped tooth and 1 spurious noise pulse, verify recovery */
    double w3k = 3000.0 * (CORE_PI / 30.0);
    double dt_t = (CORE_TWO_PI / 60.0) / w3k;
    double t_ev = 0.0;
    for (int rev = 0; rev < 6; ++rev) {
        for (int s = 0; s < 58; ++s) {
            if (s == 30 && (rev % 2 == 0)) core_ecu_trigger_on_cam(&stf);
            if (rev == 2 && s == 20) {
                /* Drop tooth 20 */
            } else {
                core_ecu_trigger_on_tooth(&cfg60, &stf, t_ev);
                if (rev == 3 && s == 15) {
                    /* Spurious extra pulse mid-slot */
                    core_ecu_trigger_on_tooth(&cfg60, &stf, t_ev + 0.35 * dt_t);
                }
            }
            t_ev += dt_t;
        }
        t_ev += 2.0 * dt_t; /* 2 missing teeth */
    }
    int fault_ok = zero_ok && ((stf.flags & SIM_WARN_SYNC_LOSS) != 0u) &&
                   (stf.sync_loss_count >= 2) && (stf.sync_state == ECU_SYNC_FULL_720);
    if (!fault_ok) all_ok = 0;

    printf("  E1 faults: zero_rpm_safe=%d sync_loss_cnt=%lld recovered=%d -> %s\n",
           zero_ok, stf.sync_loss_count, (stf.sync_state == ECU_SYNC_FULL_720),
           all_ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"E1\": {\"worst_accel_rpm_err_pct\": %.6f, \"worst_steady_rpm_err_pct\": %.6e, "
                "\"zero_rpm_safe\": %s, \"sync_loss_count\": %lld, \"recovered\": %s, \"pass\": %s},\n",
                worst_accel_err, worst_steady_err, zero_ok ? "true" : "false",
                stf.sync_loss_count, (stf.sync_state == ECU_SYNC_FULL_720) ? "true" : "false",
                all_ok ? "true" : "false");
    }
    return all_ok;
}

/* ---------- E2: 16x16 VE, Aquino X-Tau Conservation & CRDI Fueling ---------- */
static int run_e2(FILE *jf)
{
    Table2D16x16 tbl;
    int i, j;
    double max_ve_err = 0.0, clamp_lo_err, clamp_hi_err, sd_err;

    /* Linear test surface: f(x, y) = 0.5 + 1e-5*x + 2e-6*y -> exact bilinear */
    for (i = 0; i < ECU_TBL_N; ++i) {
        tbl.x_axis[i] = 500.0 + 400.0 * (double)i;
        tbl.y_axis[i] = 20000.0 + 15000.0 * (double)i;
    }
    for (j = 0; j < ECU_TBL_N; ++j) {
        for (i = 0; i < ECU_TBL_N; ++i) {
            tbl.values[j * ECU_TBL_N + i] = 0.5 + 1.0e-5 * tbl.x_axis[i] + 2.0e-6 * tbl.y_axis[j];
        }
    }
    if (core_ecu_table2d_validate(&tbl) != 0) return 0;

    /* Corners, midpoints, interior */
    {
        double xs[4] = {500.0, 6500.0, 3500.0, 3123.45};
        double ys[4] = {20000.0, 245000.0, 132500.0, 137000.0};
        for (i = 0; i < 4; ++i) {
            double got = core_ecu_table2d_eval(&tbl, xs[i], ys[i]);
            double ex  = 0.5 + 1.0e-5 * xs[i] + 2.0e-6 * ys[i];
            max_ve_err = core_max(max_ve_err, fabs(got - ex));
        }
    }
    clamp_lo_err = fabs(core_ecu_table2d_eval(&tbl, 100.0, 5000.0) - tbl.values[0]);
    clamp_hi_err = fabs(core_ecu_table2d_eval(&tbl, 9999.0, 500000.0) - tbl.values[255]);
    {
        double m_air = core_ecu_speed_density_air(100000.0, 300.0, 0.0005, 0.85);
        double m_ex  = (100000.0 * 0.0005 / (CORE_R_AIR * 300.0)) * 0.85;
        sd_err = fabs(m_air - m_ex);
    }

    /* Aquino X-tau tip-in / tip-out conservation + compensated vs uncompensated */
    double X = 0.45, tau_ww = 0.25, dt = 0.001;
    double m_f_comp = X * 0.0015 * tau_ww, m_obs = m_f_comp;
    double m_f_un   = m_f_comp;
    double inj_c = 0.0, cyl_c = 0.0, inj_u = 0.0, cyl_u = 0.0;
    double max_exc_c = 0.0, max_exc_u = 0.0;
    double m0_c = m_f_comp, m0_u = m_f_un;

    for (i = 0; i < 1500; ++i) {
        double t = (double)i * dt;
        double mdot_des = (t < 0.2) ? 0.0015 :
                          (t < 0.25) ? (0.0015 + 0.0025 * (t - 0.2) / 0.05) :
                          (t < 0.80) ? 0.0040 :
                          (t < 0.95) ? (0.0040 - 0.0020 * (t - 0.80) / 0.15) : 0.0020;
        double mdot_cmd = core_ecu_aquino_compensate(mdot_des, m_obs, X, tau_ww);
        double mc = core_ecu_aquino_step(&m_f_comp, mdot_cmd, X, tau_ww, dt);
        core_ecu_aquino_step(&m_obs, mdot_cmd, X, tau_ww, dt);
        inj_c += mdot_cmd * dt;
        cyl_c += mc;
        double lam_c = (mdot_des * dt) / mc;
        max_exc_c = core_max(max_exc_c, 100.0 * fabs(lam_c - 1.0));

        double mu = core_ecu_aquino_step(&m_f_un, mdot_des, X, tau_ww, dt);
        inj_u += mdot_des * dt;
        cyl_u += mu;
        double lam_u = (mdot_des * dt) / mu;
        max_exc_u = core_max(max_exc_u, 100.0 * fabs(lam_u - 1.0));
    }
    double cons_c = fabs(inj_c - (cyl_c + (m_f_comp - m0_c))) / inj_c;
    double cons_u = fabs(inj_u - (cyl_u + (m_f_un - m0_u))) / inj_u;

    /* CRDI diesel smoke clamp, redline fuel-cut & 0.0 s coil dwell */
    CrdiParams crdi = {0.72, 2.2e-7, 835.0, 0.85, 4800.0, 0.015};
    double mf_smoke = 0.0, tinj_smoke = 0.0, mf_red = 0.0, tinj_red = 0.0, mf_norm = 0.0, tinj_norm = 0.0;
    uint32_t fl_s = 0u, fl_r = 0u, fl_n = 0u;
    double afr_d = 14.5;
    core_ecu_crdi_fuel(&crdi, 80.0e-6, 650.0e-6, 2500.0, 140.0e6, 4.0e6, 13.8, afr_d, &mf_smoke, &tinj_smoke, &fl_s);
    core_ecu_crdi_fuel(&crdi, 40.0e-6, 650.0e-6, 4900.0, 140.0e6, 4.0e6, 13.8, afr_d, &mf_red, &tinj_red, &fl_r);
    core_ecu_crdi_fuel(&crdi, 20.0e-6, 650.0e-6, 2500.0, 100.0e6, 3.0e6, 13.8, afr_d, &mf_norm, &tinj_norm, &fl_n);
    double mf_exp_smoke = (650.0e-6 * 0.85) / afr_d;
    double d_dwell = core_ecu_dwell_vbatt(13.8, ECU_MODE_CRDI_DIESEL);

    int ok = (max_ve_err <= 1.0e-14) && (clamp_lo_err <= 1.0e-14) &&
             (clamp_hi_err <= 1.0e-14) && (sd_err <= 1.0e-14) &&
             (cons_c <= 1.0e-12) && (cons_u <= 1.0e-12) &&
             (max_exc_c <= 0.5) && (max_exc_u >= 15.0) &&
             (fabs(mf_smoke - mf_exp_smoke) <= 1.0e-12) && ((fl_s & SIM_WARN_SMOKE_LIMIT) != 0u) &&
             (mf_red == 0.0) && (tinj_red == 0.0) && ((fl_r & SIM_WARN_REV_LIMIT) != 0u) &&
             (tinj_norm > 0.0) && (d_dwell == 0.0);

    printf("  E2 VE=%.1e | Aquino cons=%.2e comp=%.3f%% uncomp=%.2f%% | CRDI=%.2f mg dwell=%.1f s -> %s\n",
           max_ve_err, cons_c, max_exc_c, max_exc_u, mf_smoke * 1.0e6, d_dwell,
           ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"E2\": {\"ve_err\": %.6e, \"aquino_cons_err\": %.6e, "
                "\"comp_afr_exc_pct\": %.4f, \"uncomp_afr_exc_pct\": %.4f, "
                "\"crdi_smoke_mg\": %.4f, \"crdi_redline_mg\": %.4f, \"crdi_dwell_s\": %.1f, \"pass\": %s},\n",
                max_ve_err, cons_c, max_exc_c, max_exc_u, mf_smoke * 1.0e6,
                mf_red * 1.0e6, d_dwell, ok ? "true" : "false");
    }
    return ok;
}

/* ---------- E3: Sensor Lag, OOR Faults, Knock Window & xorshift64* ---------- */
static int run_e3(FILE *jf)
{
    SensorChannel s;
    uint32_t fl = 0u;
    int i;

    core_ecu_sensor_init(&s, 0.050, 0.0, 2.0, 0.5, 5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_step(&s, 0.0, 0.0005, NULL, &fl);
    for (i = 0; i < 100; ++i) {
        core_ecu_sensor_step(&s, 1.0, 0.0005, NULL, &fl);
    }
    double y100 = s.y_filt;
    double ex = 1.0 - exp(-1.0);
    double lag_err = fabs(y100 - ex);

    /* OOR faults: 5V (<0.2V / >4.8V), 3.3V divider (<0.132V / >3.168V), dual-TPS mismatch */
    uint32_t fl_lo = 0u, fl_hi = 0u, fl_b = 0u, fl_tps = 0u;
    double y_lo = core_ecu_sensor_step_voltage(&s, 0.10, &fl_lo);
    double y_hi = core_ecu_sensor_step_voltage(&s, 4.90, &fl_hi);

    SensorChannel vb;
    core_ecu_sensor_init(&vb, 0.01, 0.0, 20.0, 12.0, 3.3, 0.0, 3.3, 0.132, 3.168, 0.0);
    double y_b = core_ecu_sensor_step_voltage(&vb, 0.05, &fl_b);

    DualTpsSensor tps;
    core_ecu_sensor_init(&tps.track1, 0.002, 0.0, 1.0, 0.07, 5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&tps.track2, 0.002, 0.0, 1.0, 0.07, 5.0, 4.5, 0.5, 0.2, 4.8, 0.0);
    core_ecu_dual_tps_check_voltages(&tps, 2.8, 2.8, &fl_tps);

    int oor_ok = ((fl_lo & SIM_WARN_SENSOR_FAULT) != 0u) && (y_lo == 0.5) &&
                 ((fl_hi & SIM_WARN_SENSOR_FAULT) != 0u) && (y_hi == 0.5) &&
                 ((fl_b  & SIM_WARN_SENSOR_FAULT) != 0u) && (y_b  == 12.0) &&
                 ((fl_tps & SIM_WARN_SENSOR_FAULT) != 0u) && (tps.fault == 1);

    /* Knock gate strictly [10, 60] deg ATDC */
    double k_out = 0.0, k_in = 1.0e9;
    for (i = 0; i < 720; ++i) {
        double th = (double)i * (CORE_PI / 180.0);
        double kv = core_ecu_knock_gate(th, 2.5);
        if (i < 10 || i > 60) k_out = core_max(k_out, fabs(kv));
        else                  k_in  = core_min(k_in,  kv);
    }

    /* Deterministic xorshift64* PRNG repeatability */
    uint64_t s1 = 0xCAFEBABE12345678ULL, s2 = 0xCAFEBABE12345678ULL;
    double prng_diff = 0.0;
    for (i = 0; i < 64; ++i) {
        prng_diff = core_max(prng_diff, fabs(core_ecu_rand_normal(&s1) - core_ecu_rand_normal(&s2)));
    }

    int ok = (lag_err <= 1.0e-12) && oor_ok && (k_out == 0.0) && (k_in == 2.5) && (prng_diff == 0.0);
    printf("  E3 lag=%.12f (err=%.2e) OOR=%d knock_out=%.1f knock_in=%.2f prng_diff=%.1f -> %s\n",
           y100, lag_err, oor_ok, k_out, k_in, prng_diff, ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"E3\": {\"lag_1tau\": %.12f, \"lag_err\": %.6e, \"oor_faults_ok\": %s, "
                "\"knock_out\": %.1f, \"knock_in\": %.2f, \"prng_diff\": %.1f, \"pass\": %s},\n",
                y100, lag_err, oor_ok ? "true" : "false", k_out, k_in, prng_diff,
                ok ? "true" : "false");
    }
    return ok;
}

/* ---------- E4: Closed-Loop PID Stability (ETC, Idle +10Nm, Boost 2.0 bar) ---------- */
static void step_etc_plant(double *a, double *v, double u, double dt)
{
    const double J = 0.0004, b = 0.06, k = 0.30, Km = 4.0, a0 = 0.07;
    double k1a = *v, k1v = (Km * u - b * (*v) - k * (*a - a0)) / J;
    double k2a = *v + 0.5 * dt * k1v;
    double k2v = (Km * u - b * k2a - k * (*a + 0.5 * dt * k1a - a0)) / J;
    double k3a = *v + 0.5 * dt * k2v;
    double k3v = (Km * u - b * k3a - k * (*a + 0.5 * dt * k2a - a0)) / J;
    double k4a = *v + dt * k3v;
    double k4v = (Km * u - b * k4a - k * (*a + dt * k3a - a0)) / J;
    *a += (dt / 6.0) * (k1a + 2.0 * k2a + 2.0 * k3a + k4a);
    *v += (dt / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
}

static void run_e4c_boost(int use_pid, double *p_final_bar, double *p_peak_bar)
{
    TurboState tc;
    PidController bpid;
    double p_in = CORE_P_ATM, p_ex = 1.20e5, peak = p_in;
    double V_in = 0.003, V_ex = 0.002, Vdot_eng = 0.055;
    double p_tgt = 2.0e5, dt = 0.001;
    int step;

    core_turbo_init_default(&tc);
    tc.mdot_ref  = 0.045;
    tc.p_wg_open = 6.0e5; /* High cracking spring for uncontrolled negative control */
    tc.T3        = 1000.0;
    tc.p4        = 1.05e5;
    tc.x         = 3000.0 * 3000.0;
    tc.omega     = 3000.0;
    core_ecu_pid_init(&bpid, 3.5e-9, 9.0e-9, 0.45e-9, 0.02, 0.0, tc.A_wg, -0.5e-4, tc.A_wg, 4.0);

    for (step = 0; step < 4000; ++step) {
        if (use_pid) {
            double u_ff = 0.90e-4 * core_clamp((p_in - 1.70e5) / 0.30e5, 0.0, 1.0);
            tc.A_wg_cmd = core_ecu_pid_step(&bpid, -p_tgt, -p_in, u_ff, dt);
        } else {
            tc.A_wg_cmd = -1.0; /* Passive §5.6.6 schedule */
        }
        tc.p3 = p_ex;
        {
            double pr_req = core_max(1.0, p_in / CORE_P_ATM);
            double R_t = tc.cp_t * (tc.gam_t - 1.0) / tc.gam_t;
            double mdot_eng = (p_in / (CORE_R_AIR * 320.0)) * Vdot_eng;
            double dp_in, dp_ex;

            core_turbo_step_rk4(&tc, CORE_P_ATM, CORE_T_REF, pr_req, dt);
            dp_in = (CORE_R_AIR * 320.0 / V_in) * (tc.mdot_c - mdot_eng);
            dp_ex = (R_t * tc.T3 / V_ex) * (mdot_eng * 1.07 - tc.mdot_exh);
            p_in  = core_max(30000.0, p_in + dt * dp_in);
            p_ex  = core_max(tc.p4,   p_ex + dt * dp_ex);
            peak  = core_max(peak, p_in);
        }
    }
    *p_final_bar = p_in * 1.0e-5;
    *p_peak_bar  = peak * 1.0e-5;
}

static int run_e4(FILE *jf)
{
    /* E4a: ETC 10% -> 80% -> 15% + limp spring */
    PidController etc;
    double a = 0.10, v = 0.0, dt = 0.001;
    double peak_up = a, min_dn = 0.80, t_set_up = 0.0, t_set_dn = 0.0, max_int = 0.0;
    int sat_seen = 0, i;

    core_ecu_pid_init(&etc, 12.0, 50.0, 0.08, 0.004, -1.0, 1.0, -0.30, 0.30, 4.0);
    for (i = 0; i < 800; ++i) {
        double u_ff = (0.30 * (0.80 - 0.07)) / 4.0;
        double u = core_ecu_pid_step(&etc, 0.80, a, u_ff, dt);
        if (fabs(u) >= 0.999) sat_seen = 1;
        max_int = core_max(max_int, fabs(etc.integral));
        step_etc_plant(&a, &v, u, dt);
        peak_up = core_max(peak_up, a);
        if (fabs(a - 0.80) > 0.02 * 0.70) t_set_up = (double)i * dt;
    }
    double ss_up = fabs(a - 0.80);
    double os_up = 100.0 * core_max(0.0, peak_up - 0.80) / 0.70;

    for (i = 0; i < 800; ++i) {
        double u_ff = (0.30 * (0.15 - 0.07)) / 4.0;
        double u = core_ecu_pid_step(&etc, 0.15, a, u_ff, dt);
        max_int = core_max(max_int, fabs(etc.integral));
        step_etc_plant(&a, &v, u, dt);
        min_dn = core_min(min_dn, a);
        if (fabs(a - 0.15) > 0.02 * 0.65) t_set_dn = (double)i * dt;
    }
    double ss_dn = fabs(a - 0.15);
    double os_dn = 100.0 * core_max(0.0, 0.15 - min_dn) / 0.65;

    for (i = 0; i < 2000; ++i) {
        step_etc_plant(&a, &v, 0.0, dt);
    }
    double limp_err = fabs(a - 0.07);
    int ok_a = (os_up <= 5.0) && (os_dn <= 5.0) && (t_set_up <= 0.16) && (t_set_dn <= 0.16) &&
               (ss_up <= 1.0e-3) && (ss_dn <= 1.0e-3) && sat_seen &&
               (max_int <= 0.30 + 1.0e-12) && (limp_err <= 1.0e-4);

    /* E4b: Coupled Idle +10 N*m load step via SimState */
    sim_init(&g_sim1, LAYOUT_I4, ECU_MODE_SI_PFI, 42ULL);
    g_sim1.ecu.enabled = 1;
    g_sim1.crank.omega = 850.0 * (CORE_PI / 30.0);
    g_sim1.p_man = 0.40e5;
    g_sim1.ecu.tps_actual = 0.05;
    double sum_pre = 0.0, sum_ld = 0.0, min_droop = 1.0e9;
    int cnt_pre = 0, cnt_ld = 0;
    for (i = 0; i < 18400; ++i) {
        double t = g_sim1.t_sim;
        g_sim1.dyno_brake_Nm = (t >= 2.6) ? 10.0 : 0.0;
        sim_step_fixed(&g_sim1, 0.00025);
        double rpm = g_sim1.crank.omega * (30.0 / CORE_PI);
        if (t >= 2.2 && t < 2.6) { sum_pre += rpm; cnt_pre++; }
        if (t >= 2.6) min_droop = core_min(min_droop, rpm);
        if (t >= 4.0 && t < 4.6) { sum_ld += rpm; cnt_ld++; }
    }
    double mean_pre = sum_pre / (double)cnt_pre;
    double mean_ld  = sum_ld  / (double)cnt_ld;
    double err_ld   = fabs(mean_ld - 850.0);
    int ok_b = (fabs(mean_pre - 850.0) <= 15.0) && (err_ld <= 15.0) && (min_droop > 650.0);

    /* E4c: Boost PID 2.0 bar via TurboState.A_wg_cmd vs passive negative control */
    double b_fin = 0.0, b_pk = 0.0, pas_fin = 0.0, pas_pk = 0.0;
    run_e4c_boost(1, &b_fin, &b_pk);
    run_e4c_boost(0, &pas_fin, &pas_pk);
    double b_os = 100.0 * core_max(0.0, b_pk - 2.0) / (2.0 - 1.01325);
    double b_err = fabs(b_fin - 2.0) / 2.0;
    int ok_c = (b_err <= 0.005) && (b_os <= 5.0) && (pas_fin > 2.15);

    int ok = ok_a && ok_b && ok_c;
    printf("  E4 ETC(os=%.2f%%/%.2f%%, set=%.3f/%.3fs, limp=%.1e) | Idle(pre=%.1f, +10Nm=%.1f, err=%.2f) | Boost(%.4f bar, os=%.2f%%, pas=%.2f) -> %s\n",
           os_up, os_dn, t_set_up, t_set_dn, limp_err, mean_pre, mean_ld, err_ld,
           b_fin, b_os, pas_fin, ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"E4\": {\"etc_os_up\": %.4f, \"etc_os_dn\": %.4f, \"etc_ss_err\": %.6e, "
                "\"idle_pre_rpm\": %.3f, \"idle_loaded_rpm\": %.3f, \"idle_err_rpm\": %.3f, "
                "\"boost_final_bar\": %.4f, \"boost_os_pct\": %.4f, \"boost_passive_bar\": %.4f, \"pass\": %s},\n",
                os_up, os_dn, core_max(ss_up, ss_dn), mean_pre, mean_ld, err_ld,
                b_fin, b_os, pas_fin, ok ? "true" : "false");
    }
    return ok;
}

/* ---------- E5: Safe-Boot, End-to-End Bit-Determinism (30/60 Hz) & Timing ---------- */
static void run_e5_scenario(SimState *sim, double frame_hz,
                            double trace_last[16], char hash_out[65],
                            int *safe_boot_ok_out, int *nan_cnt_out)
{
    MiniSha256 sha;
    double dt_fixed = 0.00025;
    double frame_dt = 1.0 / frame_hz;
    double T_total = 5.0, t_pushed = 0.0;
    int safe_ok = 1, nans = 0, i;

    sim_init(sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL);
    sha256_init(&sha);

    /* Phase 0: Safe-Boot OFF verification (40 steps at 0 RPM) */
    for (i = 0; i < 40; ++i) {
        sim_step_fixed(sim, dt_fixed);
        if (sim->ecu.inj_pulse_s != 0.0 || sim->ecu.ign_dwell_s != 0.0 ||
            sim->ecu.etc_duty != 0.0 || sim->ecu.wg_duty != 0.0 ||
            sim->turbo.A_wg_cmd != 0.0 ||
            ((sim->flags & SIM_WARN_SAFE_BOOT) == 0u) ||
            sim->ecu.trig.sync_state != ECU_SYNC_NONE) {
            safe_ok = 0;
        }
    }

    /* Reset cleanly for deterministic 20 000-step coupled run across 30/60 Hz */
    sim_reset(sim, 99ULL);
    sim->ecu.enabled = 1;

    while ((sim->t_wall + sim->t_comp) < T_total - 1.0e-12) {
        double fdt = frame_dt;
        double t_cur = sim->t_wall + sim->t_comp;
        if (t_cur + fdt > T_total) fdt = T_total - t_cur;
        t_pushed = t_cur + fdt;
        (void)t_pushed;

        /* Advance via Neumaier host accumulator with time-driven controls */
        double t_next = sim->t_wall + fdt;
        sim->t_comp += (fabs(sim->t_wall) >= fabs(fdt))
            ? (sim->t_wall - t_next) + fdt
            : (fdt - t_next) + sim->t_wall;
        sim->t_wall = t_next;
        double t_target = sim->t_wall + sim->t_comp;

        while (sim->t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
            double t = sim->t_sim;
            sim->starter_on = (t < 0.80) ? 1 : 0;
            if (t < 1.8) {
                sim->app_pedal = 0.0; sim->dyno_brake_Nm = 0.0; sim->dyno_visc = 0.0;
            } else if (t < 3.0) {
                sim->app_pedal = 0.0; sim->dyno_brake_Nm = 10.0; sim->dyno_visc = 0.0;
            } else {
                sim->app_pedal = 0.75; sim->dyno_brake_Nm = 15.0; sim->dyno_visc = 0.0006;
            }
            if (sim_step_fixed(sim, dt_fixed) != 0) nans++;
            if ((sim->n_steps % 200) == 0) {
                double tr[16];
                sim_pack_trace16(sim, tr);
                sha256_update(&sha, tr, sizeof(tr));
            }
        }
    }

    sim_pack_trace16(sim, trace_last);
    sha256_update(&sha, trace_last, 16 * sizeof(double));
    sha256_final_hex(&sha, hash_out);
    if (safe_boot_ok_out) *safe_boot_ok_out = safe_ok;
    if (nan_cnt_out)      *nan_cnt_out      = nans;
}

static int run_e5(FILE *jf)
{
    double tr1[16], tr2[16], tr3[16];
    char h1[65], h2[65], h3[65];
    int sb1 = 0, sb2 = 0, sb3 = 0, nan1 = 0, nan2 = 0, nan3 = 0;
    double max_diff_rep = 0.0, max_diff_30_60 = 0.0;
    clock_t t0 = clock();
    int i;

    run_e5_scenario(&g_sim1, 60.0, tr1, h1, &sb1, &nan1);
    clock_t t1 = clock();
    run_e5_scenario(&g_sim2, 60.0, tr2, h2, &sb2, &nan2);
    run_e5_scenario(&g_sim3, 30.0, tr3, h3, &sb3, &nan3);

    double elapsed_s = (double)(t1 - t0) / (double)CLOCKS_PER_SEC;
    double us_per_step = (elapsed_s * 1.0e6) / (double)g_sim1.n_steps;
    double rt_factor   = (elapsed_s > 0.0) ? (5.0 / elapsed_s) : 0.0;

    for (i = 0; i < 16; ++i) {
        max_diff_rep   = core_max(max_diff_rep,   fabs(tr1[i] - tr2[i]));
        max_diff_30_60 = core_max(max_diff_30_60, fabs(tr1[i] - tr3[i]));
    }
    int hash_ok = (strcmp(h1, h2) == 0) && (strcmp(h1, h3) == 0);
    double final_rpm = g_sim1.crank.omega * (30.0 / CORE_PI);
    int ok = sb1 && sb2 && sb3 && (nan1 == 0) && (nan2 == 0) && (nan3 == 0) &&
             (g_sim1.n_steps == 20000) && (g_sim3.n_steps == 20000) &&
             (max_diff_rep == 0.0) && (max_diff_30_60 == 0.0) && hash_ok &&
             (g_sim1.ecu.trig.sync_state == ECU_SYNC_FULL_720) && (final_rpm > 1500.0);

    printf("  E5 safe_boot=%d sync=%d hash_ok=%d diff=(%.1f,%.1f) sha256=%.16s... steps=%lld cpu=%.4fs (%.2f us/step, %.1fx RT) RPM=%.1f -> %s\n",
           sb1, g_sim1.ecu.trig.sync_state, hash_ok, max_diff_rep, max_diff_30_60, h1, g_sim1.n_steps,
           elapsed_s, us_per_step, rt_factor, final_rpm, ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"E5\": {\"safe_boot_ok\": %s, \"max_diff_repeat\": %.1f, "
                "\"max_diff_30_60hz\": %.1f, \"sha256\": \"%s\", \"hashes_equal\": %s, "
                "\"steps\": %lld, \"elapsed_s\": %.6f, \"us_per_step_c99\": %.3f, "
                "\"rt_factor_c99\": %.2f, \"final_rpm\": %.2f, \"pass\": %s}\n",
                sb1 ? "true" : "false", max_diff_rep, max_diff_30_60, h1,
                hash_ok ? "true" : "false", g_sim1.n_steps, elapsed_s,
                us_per_step, rt_factor, final_rpm, ok ? "true" : "false");
    }
    return ok;
}

int main(int argc, char **argv)
{
    const char *json_path = NULL;
    FILE *jf = NULL;
    int p1, p2, p3, p4, p5, all_ok;

    for (int i = 1; i < argc - 1; ++i) {
        if (strcmp(argv[i], "--json") == 0) {
            json_path = argv[i + 1];
        }
    }
    if (json_path) {
        jf = fopen(json_path, "w");
        if (jf) fprintf(jf, "{\n");
    }

    printf("=== C99 E-Series Verification (Workstream D) ===\n");
    p1 = run_e1(jf);
    p2 = run_e2(jf);
    p3 = run_e3(jf);
    p4 = run_e4(jf);
    p5 = run_e5(jf);
    all_ok = p1 && p2 && p3 && p4 && p5;

    if (jf) {
        fprintf(jf, "}\n");
        fclose(jf);
    }

    printf("E-Series Summary: %d/5 PASS | OVERALL: %s\n",
           p1 + p2 + p3 + p4 + p5, all_ok ? "PASS" : "FAIL");
    return all_ok ? 0 : 1;
}

#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "core_engine_profile.h"
#include "core_state_contract.h"

/* Bridge API implemented in src/wasm_bridge.c (linked natively) */
extern int           wasm_sim_init(int layout, int fuel_mode, uint32_t seed);
extern void          wasm_sim_reset(uint32_t seed);
extern void          wasm_sim_set_controls(int ecu_enabled, int starter_on,
                                           double pedal, double brake_nm,
                                           double visc, double boost_bar);
extern int           wasm_sim_step_fixed(double dt_fixed);
extern int           wasm_sim_step_frame(double frame_dt, double dt_fixed);
extern void          wasm_sim_set_physics_mode(int mode);
extern int           wasm_get_physics_mode(void);
extern int           wasm_get_active_mode(void);
extern int           wasm_get_pose_stride(void);
extern const double *wasm_get_pose_ptr(void);
extern const double *wasm_get_trace_ring_ptr(void);
extern int           wasm_get_trace_ring_cap(void);
extern int           wasm_get_trace_latest_idx(void);
extern uint32_t      wasm_get_trace_sample_count(void);
extern float        *wasm_get_audio_ring_ptr(void);
extern int           wasm_get_audio_ring_len(void);
extern uint32_t      wasm_get_audio_write_idx(void);
extern int           wasm_get_n_cyl(void);
extern uint32_t      wasm_get_flags(void);
extern int           wasm_get_sync_state(void);
extern double        wasm_get_sim_time(void);
extern double        wasm_get_wall_time(void);
extern uint32_t      wasm_get_n_steps(void);
extern double        wasm_get_rpm(void);
extern double        wasm_get_map_pa(void);
extern double        wasm_get_turbo_rpm(void);
extern double        wasm_get_tps(void);
extern double        wasm_get_inj_pulse_s(void);
extern double        wasm_get_ign_dwell_s(void);
extern double        wasm_get_etc_duty(void);
extern double        wasm_cl_get_dbw(int idx);
extern double        wasm_get_wg_duty(void);
extern double        wasm_get_p_inj_pa(void);
extern int           wasm_get_wiebe_terms(void);
extern double        wasm_get_opacity_pct(void);
extern double        wasm_get_cyl_bank_angle(int k);
extern double        wasm_get_cyl_pin_phase(int k);
extern double        wasm_get_cyl_z_pos(int k);
extern double        wasm_get_cyl_fire_offset(int k);
extern double        wasm_get_geom_bore(void);
extern double        wasm_get_geom_stroke(void);
extern double        wasm_get_geom_conrod(void);
extern double        wasm_get_geom_s_tdc(void);
extern double        wasm_get_geom_e_pin(void);
extern double        wasm_get_geom_cr(void);
extern double        wasm_get_runner_in_p(int cyl_idx);
extern double        wasm_get_runner_ex_p(int cyl_idx);
extern void          wasm_pack_runner_cells_f32(void);
extern int           wasm_get_runner_cell_count(void);
extern int           wasm_get_runner_cell_stride(void);
extern float        *wasm_get_runner_in_cells_ptr(void);
extern float        *wasm_get_runner_ex_cells_ptr(void);
extern void          wasm_pack_bm_state_f32(void);
extern int           wasm_get_bm_state_len(void);
extern float        *wasm_get_bm_state_ptr(void);
extern double        wasm_sil_get_sensor_v(int sock_id);
extern double        wasm_sil_get_sensor_aux1(int sock_id);
extern void          wasm_sil_set_fault(int sock_id, int fault_flags);
extern int           wasm_sil_get_part_count(void);
extern int           wasm_sil_get_default_sock_id(int sensor_idx);

extern int           wasm_cl_init(int layout, int eng_type, double T_init_K, uint32_t seed);
extern void          wasm_cl_reset(uint32_t seed);
extern void          wasm_cl_scope_reset(void);
extern void          wasm_cl_set_controls(int key_run, int key_crank, double pedal,
                                          int ac_clutch_cmd, double dyno_torque_nm, int clutch_engaged);
extern int           wasm_cl_step_tick(void);
extern int           wasm_cl_step_scope_frame(double frame_dt);
extern void          wasm_cl_set_1d_euler(int enable);
extern int           wasm_cl_get_1d_euler(void);
extern void          wasm_cl_set_balancer_enabled(int enabled);
extern int           wasm_cl_get_balancer_enabled(void);
extern void          wasm_cl_set_smoke_demo(int demo_id);
extern const float  *wasm_cl_get_scope_ptr(void);
extern int           wasm_cl_get_scope_cap(void);
extern int           wasm_cl_get_scope_ch(void);
extern uint32_t      wasm_cl_get_scope_write_idx(void);
extern double        wasm_cl_get_ecu_rpm(void);
extern double        wasm_cl_get_p_rail_pa(void);
extern double        wasm_cl_get_p_boost_pa(void);
extern double        wasm_cl_get_lambda(void);
extern double        wasm_cl_get_t_coolant_k(void);
extern double        wasm_cl_get_t_head_k(void);
extern double        wasm_cl_get_t_block_k(void);
extern double        wasm_cl_get_t_oil_k(void);
extern double        wasm_cl_get_p_oil_pa(void);
extern double        wasm_cl_get_v_batt_v(void);
extern double        wasm_cl_get_throt_deg(void);
extern double        wasm_cl_get_stft(void);
extern double        wasm_cl_get_ltft(void);
extern int           wasm_cl_get_dtc_count(void);
extern int           wasm_cl_get_mil(void);
extern int           wasm_cl_get_limp_home(void);
extern int           wasm_cl_get_ac_engaged(void);
extern int           wasm_cl_get_dtc_max(void);
extern int           wasm_cl_get_dtc_status(int idx);
extern int           wasm_cl_get_dtc_debounce(int idx);
extern int           wasm_cl_get_dtc_pcode(int idx);
extern int           wasm_cl_get_ff_valid(void);
extern int           wasm_cl_get_ff_pcode(void);
extern double        wasm_cl_get_ff_rpm(void);
extern double        wasm_cl_get_ff_map_pa(void);
extern double        wasm_cl_get_ff_clt_k(void);
extern double        wasm_cl_get_ff_vbatt_v(void);
extern double        wasm_cl_get_ff_lambda(void);
extern double        wasm_cl_get_ff_throt_deg(void);
extern double        wasm_cl_get_ff_time_s(void);
extern double        wasm_cl_get_extra_telem(int idx);
extern double        wasm_cl_get_cyl_p_bar(int k);
extern double        wasm_cl_get_cyl_t_k(int k);
extern int           wasm_cl_get_cyl_spark(int k);
extern int           wasm_cl_get_cyl_inj(int k);
extern double        wasm_cl_get_exh_temp_k(void);
extern double        wasm_cl_get_exh_mdot_kgs(void);
extern double        wasm_cl_get_crank_torque_nm(void);
extern int           wasm_cl_get_knock_flag(void);
extern void          wasm_set_engine_fault(int fault_id, double value);
extern void          wasm_set_harness_sens_fault(int pin_idx, int fault_type);
extern void          wasm_set_harness_act_fault(int pin_idx, int fault_type);
extern void          wasm_set_harness_gnd_corroded(int corroded);
extern void          wasm_swap_harness_sens_pins(int pin_a, int pin_b);
extern void          wasm_clear_dtcs(void);
extern uint8_t      *wasm_get_profile_pod_ptr(void);
extern int           wasm_get_profile_pod_size(void);
extern int           wasm_get_profile_abi_version(void);
extern int           wasm_get_last_profile_err(void);
extern int           wasm_apply_profile_pod(void);
extern int           wasm_apply_profile_pod_seed(uint32_t seed);
extern uint32_t      wasm_get_tick_lo(void);
extern uint32_t      wasm_get_tick_hi(void);
extern double        wasm_get_tick_u64_f64(void);
extern uint32_t      wasm_get_tick_prev_lo(void);
extern uint32_t      wasm_get_tick_prev_hi(void);
extern double        wasm_get_tick_prev_u64_f64(void);
extern double        wasm_get_t_prev_s(void);
extern double        wasm_get_t_curr_s(void);
extern const double *wasm_get_prev_pose_ptr(void);
extern const float  *wasm_get_prev_pose_f32_ptr(void);
extern const float  *wasm_get_prev_bm_state_ptr(void);
extern uint32_t      wasm_get_event_count(void);
extern const SimEvent *wasm_get_event_ptr(void);
extern void          wasm_clear_events(void);
extern int           wasm_cl_set_1d_divider(int div_1d);
extern int           wasm_cl_get_1d_divider(void);
extern int           wasm_cl_step_ticks(uint32_t n_ticks);
extern int           wasm_cl_step_to_tick(uint32_t target_lo, uint32_t target_hi);
extern void          wasm_cl_compute_digest(void);
extern const uint8_t *wasm_cl_get_digest_ptr(void);
extern void          wasm_cl_ckpt_set_interval(uint32_t interval_ticks);
extern uint32_t      wasm_cl_ckpt_get_interval(void);
extern void          wasm_cl_ckpt_capture_now(void);
extern void          wasm_cl_ckpt_clear(void);
extern uint32_t      wasm_cl_ckpt_drain_copy(void);
extern const uint8_t *wasm_cl_ckpt_drain_ptr(void);
extern void          wasm_cl_cmd_log_set_active(int active);
extern int           wasm_cl_cmd_log_is_active(void);
extern void          wasm_cl_cmd_log_clear(void);
extern uint32_t      wasm_cl_cmd_log_drain_copy(void);
extern const uint8_t *wasm_cl_cmd_log_drain_ptr(void);
extern void          wasm_cl_replay_clear(void);
extern uint8_t      *wasm_cl_cmd24_stage_ptr(void);
extern int           wasm_cl_replay_append_staged(uint32_t tick_lo, uint32_t tick_hi);
extern void          wasm_cl_replay_set_armed(int armed);
extern int           wasm_cl_replay_is_armed(void);
extern uint32_t      wasm_cl_replay_applied_count(void);


#define SIM5_MAGIC          0x53494D35u
#define SIM5_VERSION        2u
#define HMPA_MAGIC          0x484D5041u
#define MAX_CYL_SLOTS       16
#define MAX_HTTP_SLOTS      8
#define MAX_TRACE_DELTA     256u
#define MAX_SCOPE_DELTA     1024u
#define MAX_AUDIO_DELTA     1024u
#define WS_TX_BUF_CAP       131072u
#define WS_RX_BUF_CAP       65536u
#define FILE_IO_BUF_CAP     16384u

/* Control Opcodes (24-byte client -> server packet; CMD_CL_APPLY_PROFILE uses 24 + POD frame) */
enum {
    CMD_CL_INIT          = 1,
    CMD_CL_RESET         = 2,
    CMD_CL_SCOPE_RESET   = 3,
    CMD_CL_CONTROLS      = 4,
    CMD_CL_SET_1D_EULER  = 5,
    CMD_CL_SMOKE_DEMO    = 6,
    CMD_SIM_INIT         = 7,
    CMD_SIM_CONTROLS_A   = 8,
    CMD_SIM_CONTROLS_B   = 9,
    CMD_SIM_PHYS_MODE    = 10,
    CMD_SET_ENG_FAULT    = 11,
    CMD_SET_SENS_FAULT   = 12,
    CMD_SET_ACT_FAULT    = 13,
    CMD_SET_GND_CORR     = 14,
    CMD_SWAP_PINS        = 15,
    CMD_CLEAR_DTCS       = 16,
    CMD_SIL_FAULT        = 17,
    CMD_SET_PAUSED       = 18,
    CMD_STEP_SINGLE      = 19,
    CMD_SIM_RESET        = 20,
    CMD_CL_SET_BALANCER  = 21,
    CMD_CL_APPLY_PROFILE = 22,
    CMD_CL_SET_1D_DIVIDER = 23,
    CMD_CL_STEP_TICKS = 24,
    CMD_REPLAY_CTRL = 25,
    CMD_REPLAY_LOAD_ENTRIES = 26,
    CMD_REPLAY_SYNC = 27
};

/* Static server memory (zero malloc) */
static volatile sig_atomic_t g_stop = 0;
static char     g_web_dir[200] = "web";
static int      g_ws_fd        = -1;
static uint8_t  g_ws_rx[WS_RX_BUF_CAP];
static size_t   g_ws_rx_len    = 0u;
static uint8_t  g_ws_tx[WS_TX_BUF_CAP];
static uint8_t  g_http_buf[4096];
static uint8_t  g_file_buf[FILE_IO_BUF_CAP];

static uint32_t g_seq               = 0u;
static uint32_t g_geom_seq          = 1u;
static uint32_t g_last_trace_count  = 0u;
static uint32_t g_last_audio_idx    = 0u;
static uint32_t g_last_scope_idx    = 0u;
static int      g_paused            = 0;
static double   g_rt_smoothed       = 0.0;
static int      g_legacy_ecu        = 1;
static int      g_legacy_starter    = 0;
static double   g_legacy_pedal      = 0.0;
static double   g_legacy_brake      = 0.0;
static double   g_legacy_visc       = 0.04;
static double   g_legacy_boost      = 1.6;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static double mono_time_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1.0e-9;
}

/* ---------- Built-in FIPS 180-4 SHA-1 + RFC 4648 Base64 ---------- */
static uint32_t rotl32(uint32_t v, unsigned int n)
{
    return (v << n) | (v >> (32u - n));
}

static void sha1_digest(const uint8_t *msg, size_t len, uint8_t out[20])
{
    uint32_t h0 = 0x67452301u;
    uint32_t h1 = 0xEFCDAB89u;
    uint32_t h2 = 0x98BADCFEu;
    uint32_t h3 = 0x10325476u;
    uint32_t h4 = 0xC3D2E1F0u;
    uint8_t  buf[128];
    size_t   total, blk;

    if (len > 119u) {
        len = 119u;
    }
    memset(buf, 0, sizeof(buf));
    memcpy(buf, msg, len);
    buf[len] = 0x80u;
    total = (len + 9u <= 64u) ? 64u : 128u;
    {
        uint64_t bits = (uint64_t)len * 8ULL;
        int i;
        for (i = 0; i < 8; ++i) {
            buf[total - 1u - (size_t)i] = (uint8_t)((bits >> (i * 8)) & 0xFFu);
        }
    }

    for (blk = 0u; blk < total; blk += 64u) {
        uint32_t w[80];
        uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
        int i;
        for (i = 0; i < 16; ++i) {
            size_t o = blk + (size_t)i * 4u;
            w[i] = ((uint32_t)buf[o] << 24) | ((uint32_t)buf[o + 1u] << 16) |
                   ((uint32_t)buf[o + 2u] << 8) | (uint32_t)buf[o + 3u];
        }
        for (i = 16; i < 80; ++i) {
            w[i] = rotl32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1u);
        }
        for (i = 0; i < 80; ++i) {
            uint32_t f, k, tmp;
            if (i < 20) {
                f = (b & c) | ((~b) & d);
                k = 0x5A827999u;
            } else if (i < 40) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1u;
            } else if (i < 60) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCu;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6u;
            }
            tmp = rotl32(a, 5u) + f + e + k + w[i];
            e = d; d = c; c = rotl32(b, 30u); b = a; a = tmp;
        }
        h0 += a; h1 += b; h2 += c; h3 += d; h4 += e;
    }

    {
        uint32_t hs[5];
        int i;
        hs[0] = h0; hs[1] = h1; hs[2] = h2; hs[3] = h3; hs[4] = h4;
        for (i = 0; i < 5; ++i) {
            out[i * 4 + 0] = (uint8_t)((hs[i] >> 24) & 0xFFu);
            out[i * 4 + 1] = (uint8_t)((hs[i] >> 16) & 0xFFu);
            out[i * 4 + 2] = (uint8_t)((hs[i] >>  8) & 0xFFu);
            out[i * 4 + 3] = (uint8_t)((hs[i] >>  0) & 0xFFu);
        }
    }
}

static void base64_encode_20(const uint8_t in[20], char out[29])
{
    static const char tbl[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int i = 0, o = 0;
    while (i < 18) {
        uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | (uint32_t)in[i + 2];
        out[o++] = tbl[(v >> 18) & 63u];
        out[o++] = tbl[(v >> 12) & 63u];
        out[o++] = tbl[(v >>  6) & 63u];
        out[o++] = tbl[v & 63u];
        i += 3;
    }
    {
        uint32_t v = ((uint32_t)in[18] << 16) | ((uint32_t)in[19] << 8);
        out[o++] = tbl[(v >> 18) & 63u];
        out[o++] = tbl[(v >> 12) & 63u];
        out[o++] = tbl[(v >>  6) & 63u];
        out[o++] = '=';
        out[o]   = '\0';
    }
}

/* ---------- Socket helpers ---------- */
static int send_all_timeout(int fd, const uint8_t *buf, size_t len, int timeout_ms)
{
    size_t sent = 0u;
    while (sent < len) {
        ssize_t n = send(fd, buf + sent, len - sent, 0);
        if (n > 0) {
            sent += (size_t)n;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd;
            pfd.fd = fd;
            pfd.events = POLLOUT;
            pfd.revents = 0;
            if (poll(&pfd, 1, timeout_ms) <= 0) {
                return -1;
            }
        } else {
            return -1;
        }
    }
    return 0;
}

static int ws_send_frame(int fd, uint8_t opcode, const uint8_t *payload, size_t len)
{
    uint8_t hdr[10];
    size_t  hlen = 0u;
    hdr[0] = (uint8_t)(0x80u | (opcode & 0x0Fu));
    if (len < 126u) {
        hdr[1] = (uint8_t)len;
        hlen = 2u;
    } else if (len < 65536u) {
        hdr[1] = 126u;
        hdr[2] = (uint8_t)((len >> 8) & 0xFFu);
        hdr[3] = (uint8_t)(len & 0xFFu);
        hlen = 4u;
    } else {
        hdr[1] = 127u;
        hdr[2] = 0u; hdr[3] = 0u; hdr[4] = 0u; hdr[5] = 0u;
        hdr[6] = (uint8_t)((len >> 24) & 0xFFu);
        hdr[7] = (uint8_t)((len >> 16) & 0xFFu);
        hdr[8] = (uint8_t)((len >>  8) & 0xFFu);
        hdr[9] = (uint8_t)(len & 0xFFu);
        hlen = 10u;
    }
    if (send_all_timeout(fd, hdr, hlen, 50) != 0) {
        return -1;
    }
    if (len > 0u && send_all_timeout(fd, payload, len, 80) != 0) {
        return -1;
    }
    return 0;
}

static void ws_close_client(void)
{
    if (g_ws_fd >= 0) {
        close(g_ws_fd);
        g_ws_fd = -1;
    }
    g_ws_rx_len = 0u;
}

/* ---------- Binary Frame Packer (SIM5 v2) ---------- */
static void put_u32(uint8_t *dst, size_t *off, uint32_t v)
{
    memcpy(dst + *off, &v, 4u);
    *off += 4u;
}

static void put_u64(uint8_t *dst, size_t *off, uint64_t v)
{
    memcpy(dst + *off, &v, 8u);
    *off += 8u;
}

static void put_i32(uint8_t *dst, size_t *off, int32_t v)
{
    memcpy(dst + *off, &v, 4u);
    *off += 4u;
}

static void put_f64(uint8_t *dst, size_t *off, double v)
{
    memcpy(dst + *off, &v, 8u);
    *off += 8u;
}

static int ws_stream_snapshot(uint32_t executed_steps)
{
    size_t   off = 0u;
    int      n_cyl, pstride, k, i;
    uint32_t trace_cnt, trace_latest, trace_delta, trace_cap;
    uint32_t audio_widx, audio_delta, audio_len;
    uint32_t scope_widx, scope_delta, scope_cap, scope_ch;
    const double *pose_ptr;
    const double *prev_pose_ptr;
    const double *trace_ptr;
    const float  *audio_ptr;
    const float  *scope_ptr;
    const float  *bm_ptr;
    const float  *prev_bm_ptr;
    const SimEvent *ev_ptr;
    int      sock_ids[11];
    int      dtc_max;
    int      n_run_cells;
    int      bm_len;
    uint32_t ev_cnt;
    uint64_t tick_curr_u64, tick_prev_u64;
    double   t_curr_s, t_prev_s;
    size_t   pose_bytes, trace_bytes, scope_bytes, audio_bytes;
    size_t   dtc_ext_bytes, sil_ext_bytes, run_bytes, bm_bytes;
    size_t   sec5i_bytes, sec5j_bytes, total_bytes;

    if (g_ws_fd < 0) {
        return 0;
    }

    wasm_pack_runner_cells_f32();
    n_run_cells = wasm_get_runner_cell_count();
    if (n_run_cells < 0) n_run_cells = 0;
    if (n_run_cells > 32) n_run_cells = 32;
    dtc_max = wasm_cl_get_dtc_max();
    if (dtc_max < 8) dtc_max = 8;
    if (dtc_max > 32) dtc_max = 32;

    n_cyl = wasm_get_n_cyl();
    if (n_cyl < 1) n_cyl = 1;
    if (n_cyl > MAX_CYL_SLOTS) n_cyl = MAX_CYL_SLOTS;
    pstride = wasm_get_pose_stride();
    if (pstride < 1 || pstride > 32) pstride = 8;

    trace_cnt    = wasm_get_trace_sample_count();
    trace_latest = (uint32_t)wasm_get_trace_latest_idx();
    trace_cap    = (uint32_t)wasm_get_trace_ring_cap();
    if (trace_cap == 0u) trace_cap = 1024u;
    trace_delta  = trace_cnt - g_last_trace_count;
    if (trace_delta > MAX_TRACE_DELTA) trace_delta = MAX_TRACE_DELTA;
    if (trace_delta > trace_cap) trace_delta = trace_cap;

    audio_widx  = wasm_get_audio_write_idx();
    audio_len   = (uint32_t)wasm_get_audio_ring_len();
    if (audio_len == 0u) audio_len = 4096u;
    audio_delta = audio_widx - g_last_audio_idx;
    if (audio_delta > MAX_AUDIO_DELTA) audio_delta = MAX_AUDIO_DELTA;
    if (audio_delta > audio_len) audio_delta = audio_len;

    scope_widx  = wasm_cl_get_scope_write_idx();
    scope_cap   = (uint32_t)wasm_cl_get_scope_cap();
    scope_ch    = (uint32_t)wasm_cl_get_scope_ch();
    if (scope_cap == 0u) scope_cap = 2048u;
    if (scope_ch == 0u) scope_ch = 8u;
    scope_delta = scope_widx - g_last_scope_idx;
    if (scope_delta > MAX_SCOPE_DELTA) scope_delta = MAX_SCOPE_DELTA;
    if (scope_delta > scope_cap) scope_delta = scope_cap;

    pose_ptr      = wasm_get_pose_ptr();
    prev_pose_ptr = wasm_get_prev_pose_ptr();
    trace_ptr     = wasm_get_trace_ring_ptr();
    scope_ptr     = wasm_cl_get_scope_ptr();
    audio_ptr     = wasm_get_audio_ring_ptr();
    wasm_pack_bm_state_f32();
    bm_len        = wasm_get_bm_state_len();
    bm_ptr        = wasm_get_bm_state_ptr();
    prev_bm_ptr   = wasm_get_prev_bm_state_ptr();
    ev_cnt        = wasm_get_event_count();
    if (ev_cnt > SIM_EVENT_RING_CAP) ev_cnt = SIM_EVENT_RING_CAP;
    ev_ptr        = (ev_cnt > 0u) ? wasm_get_event_ptr() : NULL;
    if (!ev_ptr) ev_cnt = 0u;

    tick_curr_u64 = ((uint64_t)wasm_get_tick_hi() << 32) | (uint64_t)wasm_get_tick_lo();
    tick_prev_u64 = ((uint64_t)wasm_get_tick_prev_hi() << 32) | (uint64_t)wasm_get_tick_prev_lo();
    t_prev_s      = wasm_get_t_prev_s();
    t_curr_s      = wasm_get_t_curr_s();

    pose_bytes    = (pose_ptr != NULL) ? ((size_t)n_cyl * (size_t)pstride * sizeof(double)) : 0u;
    trace_bytes   = (trace_ptr != NULL && trace_delta > 0u) ? ((size_t)trace_delta * 16u * sizeof(double)) : 0u;
    scope_bytes   = (scope_ptr != NULL && scope_delta > 0u) ? ((size_t)scope_delta * (size_t)scope_ch * sizeof(float)) : 0u;
    audio_bytes   = (audio_ptr != NULL && audio_delta > 0u) ? ((size_t)audio_delta * sizeof(float)) : 0u;
    dtc_ext_bytes = (dtc_max > 8) ? ((size_t)(dtc_max - 8) * 12u) : 0u;
    sil_ext_bytes = 80u;
    {
        int stride = wasm_get_runner_cell_stride();
        const float *in_cells = wasm_get_runner_in_cells_ptr();
        const float *ex_cells = wasm_get_runner_ex_cells_ptr();
        run_bytes = (n_run_cells > 0 && in_cells && ex_cells && stride >= n_run_cells)
                    ? ((size_t)n_cyl * (size_t)n_run_cells * 2u * sizeof(float)) : 0u;
    }
    bm_bytes      = (bm_ptr && prev_bm_ptr && bm_len == 16) ? 64u : 0u;
    sec5i_bytes   = 32u + ((prev_pose_ptr != NULL) ? pose_bytes : 0u) + bm_bytes;
    sec5j_bytes   = 8u + (size_t)ev_cnt * sizeof(SimEvent);
    total_bytes   = SIM5_FIXED_BYTES + pose_bytes + trace_bytes + scope_bytes + audio_bytes +
                    dtc_ext_bytes + sil_ext_bytes + run_bytes + bm_bytes +
                    sec5i_bytes + sec5j_bytes + 64u + 48u; /* 5k DBW 8xf64 + 5l plume 6xf64 */

    /* Single upfront total-packet byte-budget guard (fail-closed, zero partial writes) */
    if (total_bytes > WS_TX_BUF_CAP) {
        return -1;
    }

    g_last_trace_count = trace_cnt;
    g_last_audio_idx   = audio_widx;
    g_last_scope_idx   = scope_widx;
    g_seq++;

    /* 1. Header (20 x uint32 = 80 bytes) */
    put_u32(g_ws_tx, &off, SIM5_MAGIC);
    put_u32(g_ws_tx, &off, SIM5_VERSION);
    put_u32(g_ws_tx, &off, g_seq);
    put_u32(g_ws_tx, &off, g_geom_seq);
    put_u32(g_ws_tx, &off, (uint32_t)wasm_get_active_mode());
    put_u32(g_ws_tx, &off, (uint32_t)wasm_get_physics_mode());
    put_u32(g_ws_tx, &off, (uint32_t)wasm_cl_get_1d_euler());
    put_u32(g_ws_tx, &off, (uint32_t)n_cyl);
    put_u32(g_ws_tx, &off, (uint32_t)pstride);
    put_u32(g_ws_tx, &off, wasm_get_n_steps());
    put_u32(g_ws_tx, &off, trace_cnt);
    put_u32(g_ws_tx, &off, trace_latest);
    put_u32(g_ws_tx, &off, audio_widx);
    put_u32(g_ws_tx, &off, scope_widx);
    put_u32(g_ws_tx, &off, audio_delta);
    put_u32(g_ws_tx, &off, trace_delta);
    put_u32(g_ws_tx, &off, scope_delta);
    put_u32(g_ws_tx, &off, executed_steps);
    put_u32(g_ws_tx, &off, wasm_get_flags());
    put_u32(g_ws_tx, &off, (uint32_t)wasm_get_sync_state());

    /* 2. Int32 Block (48 x int32 = 192 bytes) */
    for (i = 0; i < 11; ++i) {
        sock_ids[i] = wasm_sil_get_default_sock_id(i);
    }
    put_i32(g_ws_tx, &off, wasm_get_wiebe_terms());
    put_i32(g_ws_tx, &off, wasm_cl_get_dtc_count());
    put_i32(g_ws_tx, &off, wasm_cl_get_mil());
    put_i32(g_ws_tx, &off, wasm_cl_get_limp_home());
    put_i32(g_ws_tx, &off, wasm_cl_get_ac_engaged());
    put_i32(g_ws_tx, &off, wasm_cl_get_knock_flag());
    put_i32(g_ws_tx, &off, wasm_cl_get_ff_valid());
    put_i32(g_ws_tx, &off, wasm_cl_get_ff_pcode());
    put_i32(g_ws_tx, &off, wasm_sil_get_part_count());
    for (i = 0; i < 6; ++i) put_i32(g_ws_tx, &off, sock_ids[i]);
    put_i32(g_ws_tx, &off, g_paused);
    for (i = 0; i < 8; ++i) put_i32(g_ws_tx, &off, wasm_cl_get_dtc_status(i));
    for (i = 0; i < 8; ++i) put_i32(g_ws_tx, &off, wasm_cl_get_dtc_debounce(i));
    for (i = 0; i < 8; ++i) put_i32(g_ws_tx, &off, wasm_cl_get_dtc_pcode(i));
    put_i32(g_ws_tx, &off, dtc_max);
    for (i = 6; i < 11; ++i) put_i32(g_ws_tx, &off, sock_ids[i]);
    put_i32(g_ws_tx, &off, 5);
    put_i32(g_ws_tx, &off, n_run_cells);

    /* 3. Scalar Float64 Block (64 x double = 512 bytes) */
    put_f64(g_ws_tx, &off, wasm_get_rpm());
    put_f64(g_ws_tx, &off, wasm_get_map_pa());
    put_f64(g_ws_tx, &off, wasm_get_turbo_rpm());
    put_f64(g_ws_tx, &off, wasm_get_tps());
    put_f64(g_ws_tx, &off, wasm_get_inj_pulse_s());
    put_f64(g_ws_tx, &off, wasm_get_p_inj_pa());
    put_f64(g_ws_tx, &off, wasm_get_sim_time());
    put_f64(g_ws_tx, &off, wasm_get_opacity_pct());
    put_f64(g_ws_tx, &off, wasm_cl_get_lambda());
    put_f64(g_ws_tx, &off, wasm_cl_get_p_oil_pa());
    put_f64(g_ws_tx, &off, wasm_cl_get_stft());
    put_f64(g_ws_tx, &off, wasm_cl_get_t_coolant_k());
    put_f64(g_ws_tx, &off, wasm_cl_get_v_batt_v());
    put_f64(g_ws_tx, &off, wasm_cl_get_exh_temp_k());
    put_f64(g_ws_tx, &off, wasm_cl_get_exh_mdot_kgs());
    put_f64(g_ws_tx, &off, wasm_cl_get_crank_torque_nm());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_rpm());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_map_pa());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_clt_k());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_vbatt_v());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_lambda());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_throt_deg());
    put_f64(g_ws_tx, &off, wasm_cl_get_ff_time_s());
    put_f64(g_ws_tx, &off, g_rt_smoothed);
    for (i = 0; i < 10; ++i) put_f64(g_ws_tx, &off, wasm_cl_get_extra_telem(i));
    put_f64(g_ws_tx, &off, wasm_get_geom_bore());
    put_f64(g_ws_tx, &off, wasm_get_geom_stroke());
    put_f64(g_ws_tx, &off, wasm_get_geom_conrod());
    put_f64(g_ws_tx, &off, wasm_get_geom_s_tdc());
    put_f64(g_ws_tx, &off, wasm_get_geom_e_pin());
    put_f64(g_ws_tx, &off, wasm_get_geom_cr());
    for (i = 0; i < 6; ++i) put_f64(g_ws_tx, &off, wasm_sil_get_sensor_v(sock_ids[i]));
    for (i = 0; i < 6; ++i) put_f64(g_ws_tx, &off, wasm_sil_get_sensor_aux1(sock_ids[i]));
    put_f64(g_ws_tx, &off, wasm_cl_get_p_rail_pa());
    put_f64(g_ws_tx, &off, wasm_cl_get_p_boost_pa());
    put_f64(g_ws_tx, &off, wasm_cl_get_t_head_k());
    put_f64(g_ws_tx, &off, wasm_cl_get_throt_deg());
    put_f64(g_ws_tx, &off, wasm_cl_get_ecu_rpm());
    put_f64(g_ws_tx, &off, wasm_cl_get_ltft());
    put_f64(g_ws_tx, &off, wasm_cl_get_t_block_k());
    put_f64(g_ws_tx, &off, wasm_cl_get_t_oil_k());
    put_f64(g_ws_tx, &off, wasm_get_wall_time());
    put_f64(g_ws_tx, &off, wasm_get_ign_dwell_s());
    put_f64(g_ws_tx, &off, wasm_get_etc_duty());
    put_f64(g_ws_tx, &off, wasm_get_wg_duty());

    /* 4. Per-Cylinder Fixed Block (1152 bytes) */
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_get_cyl_bank_angle(k) : 0.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_get_cyl_pin_phase(k)  : 0.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_get_cyl_z_pos(k)      : 0.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_get_cyl_fire_offset(k): 0.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_get_runner_in_p(k)    : 101325.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_get_runner_ex_p(k)    : 101325.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_cl_get_cyl_p_bar(k)   : 1.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_f64(g_ws_tx, &off, k < n_cyl ? wasm_cl_get_cyl_t_k(k)     : 300.0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_i32(g_ws_tx, &off, k < n_cyl ? wasm_cl_get_cyl_spark(k)   : 0);
    for (k = 0; k < MAX_CYL_SLOTS; ++k) put_i32(g_ws_tx, &off, k < n_cyl ? wasm_cl_get_cyl_inj(k)     : 0);

    /* 5. Variable-Length Trailing Arrays */
    if (pose_bytes > 0u) {
        memcpy(g_ws_tx + off, pose_ptr, pose_bytes);
        off += pose_bytes;
    }

    if (trace_bytes > 0u) {
        uint32_t j;
        for (j = 0u; j < trace_delta; ++j) {
            uint32_t slot = (trace_latest + 1u + trace_cap - trace_delta + j) % trace_cap;
            size_t   rec_bytes = 16u * sizeof(double);
            memcpy(g_ws_tx + off, trace_ptr + (size_t)slot * 16u, rec_bytes);
            off += rec_bytes;
        }
    }

    if (scope_bytes > 0u) {
        uint32_t j;
        for (j = 0u; j < scope_delta; ++j) {
            uint32_t slot = (scope_widx - scope_delta + j) % scope_cap;
            size_t   s_bytes = (size_t)scope_ch * sizeof(float);
            memcpy(g_ws_tx + off, scope_ptr + (size_t)slot * (size_t)scope_ch, s_bytes);
            off += s_bytes;
        }
    }

    if (audio_bytes > 0u) {
        uint32_t j;
        for (j = 0u; j < audio_delta; ++j) {
            uint32_t slot = (audio_widx - audio_delta + j) % audio_len;
            memcpy(g_ws_tx + off, &audio_ptr[slot], sizeof(float));
            off += sizeof(float);
        }
    }

    /* 5e. Extended OBD-II DTC table (slots 8 .. dtc_max - 1) */
    for (i = 8; i < dtc_max; ++i) {
        put_i32(g_ws_tx, &off, wasm_cl_get_dtc_status(i));
        put_i32(g_ws_tx, &off, wasm_cl_get_dtc_debounce(i));
        put_i32(g_ws_tx, &off, wasm_cl_get_dtc_pcode(i));
    }

    /* 5f. Extended SIL sensors (indices 6 .. 10: 5 v + 5 aux1 doubles) */
    for (i = 6; i < 11; ++i) put_f64(g_ws_tx, &off, wasm_sil_get_sensor_v(sock_ids[i]));
    for (i = 6; i < 11; ++i) put_f64(g_ws_tx, &off, wasm_sil_get_sensor_aux1(sock_ids[i]));

    /* 5g. 1D Euler Runner cell-by-cell pressures (n_cyl * n_run_cells * 2 float32) */
    if (run_bytes > 0u) {
        int stride = wasm_get_runner_cell_stride();
        const float *in_cells = wasm_get_runner_in_cells_ptr();
        const float *ex_cells = wasm_get_runner_ex_cells_ptr();
        size_t row_bytes = (size_t)n_run_cells * sizeof(float);
        for (k = 0; k < n_cyl; ++k) {
            memcpy(g_ws_tx + off, &in_cells[k * stride], row_bytes);
            off += row_bytes;
        }
        for (k = 0; k < n_cyl; ++k) {
            memcpy(g_ws_tx + off, &ex_cells[k * stride], row_bytes);
            off += row_bytes;
        }
    }

    /* 5h. Balance Shaft, Dynamic CG & 6-DOF Mount State (16 float32 = 64 B) */
    if (bm_bytes == 64u) {
        memcpy(g_ws_tx + off, bm_ptr, 64u);
        off += 64u;
    }

    /* 5i. SIM5 v2 Canonical Snapshot Metadata (tick_prev/curr_u64, t_prev/curr_s) + prevPose + prevBmState */
    put_u64(g_ws_tx, &off, tick_prev_u64);
    put_u64(g_ws_tx, &off, tick_curr_u64);
    put_f64(g_ws_tx, &off, t_prev_s);
    put_f64(g_ws_tx, &off, t_curr_s);
    if (prev_pose_ptr != NULL && pose_bytes > 0u) {
        memcpy(g_ws_tx + off, prev_pose_ptr, pose_bytes);
        off += pose_bytes;
    }
    if (bm_bytes == 64u) {
        memcpy(g_ws_tx + off, prev_bm_ptr, 64u);
        off += 64u;
    }

    /* 5j. SIM5 v2 Discrete SimEvent[] Batch */
    put_u32(g_ws_tx, &off, ev_cnt);
    put_u32(g_ws_tx, &off, 0u);
    if (ev_cnt > 0u && ev_ptr != NULL) {
        size_t ev_bytes = (size_t)ev_cnt * sizeof(SimEvent);
        memcpy(g_ws_tx + off, ev_ptr, ev_bytes);
        off += ev_bytes;
    }

    /* 5k. M10 DBW diag (8 x f64: APP, ETC tgt, duty, TPS, Vapp1/2, Vtps1/2).
     * Trailing section: fixed 1936 B header/blocks unchanged. */
    for (i = 0; i < 8; ++i) put_f64(g_ws_tx, &off, wasm_cl_get_dbw(i));

    /* 5l. M10 plume diag (6 x f64: collector wave Pa, T_amb K, soot/oil/
     * white tailpipe mdot kg/s, dp_dpf Pa). Trailing; header unchanged. */
    for (i = 10; i < 16; ++i) put_f64(g_ws_tx, &off, wasm_cl_get_extra_telem(i));

    if (off != total_bytes || ws_send_frame(g_ws_fd, 0x02u, g_ws_tx, off) != 0) {
        ws_close_client();
        return -1;
    }
    if (ev_cnt > 0u) {
        wasm_clear_events();
    }
    return 0;
}

static void sync_delta_cursors(void)
{
    g_last_trace_count = wasm_get_trace_sample_count();
    g_last_audio_idx   = wasm_get_audio_write_idx();
    g_last_scope_idx   = wasm_cl_get_scope_write_idx();
}

static void m8_put_u32_le(uint8_t *buf, size_t *off, uint32_t v)
{
    buf[(*off)++] = (uint8_t)(v & 0xFFu);
    buf[(*off)++] = (uint8_t)((v >> 8) & 0xFFu);
    buf[(*off)++] = (uint8_t)((v >> 16) & 0xFFu);
    buf[(*off)++] = (uint8_t)((v >> 24) & 0xFFu);
}

static void m8_put_u64_le(uint8_t *buf, size_t *off, uint64_t v)
{
    m8_put_u32_le(buf, off, (uint32_t)(v & 0xFFFFFFFFULL));
    m8_put_u32_le(buf, off, (uint32_t)((v >> 32) & 0xFFFFFFFFULL));
}

static void m8_put_f64_le(uint8_t *buf, size_t *off, double d)
{
    uint64_t u = 0ULL;
    if (d == 0.0) d = 0.0;
    memcpy(&u, &d, 8u);
    m8_put_u64_le(buf, off, u);
}

static uint32_t m8_rd_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void m8_put_digest(uint8_t *buf, size_t *off, const SimStateDigest *d)
{
    m8_put_u64_le(buf, off, d->tick_u64);
    m8_put_f64_le(buf, off, d->sim_time_s);
    m8_put_u64_le(buf, off, d->fnv64);
    memcpy(buf + *off, d->sha256, 32u);
    *off += 32u;
}

static void ws_send_replay_sync(uint32_t req_seq)
{
    uint32_t n_ckpts, n_cmds, i;
    const SimStateDigest *live_d;
    const SimCheckpoint  *ckpts;
    const SimReplayCmd   *cmds;
    size_t off = 0u;
    size_t total_bytes;

    if (g_ws_fd < 0) return;

    wasm_cl_compute_digest();
    live_d  = (const SimStateDigest *)wasm_cl_get_digest_ptr();
    n_ckpts = wasm_cl_ckpt_drain_copy();
    ckpts   = (const SimCheckpoint *)wasm_cl_ckpt_drain_ptr();
    n_cmds  = wasm_cl_cmd_log_drain_copy();
    cmds    = (const SimReplayCmd *)wasm_cl_cmd_log_drain_ptr();

    total_bytes = 96u + (size_t)n_ckpts * 56u + (size_t)n_cmds * 32u;
    if (total_bytes > WS_TX_BUF_CAP) {
        return;
    }

    m8_put_u32_le(g_ws_tx, &off, HMRP_MAGIC_U32);
    m8_put_u32_le(g_ws_tx, &off, 1u);
    m8_put_u32_le(g_ws_tx, &off, req_seq);
    m8_put_u32_le(g_ws_tx, &off, (uint32_t)wasm_cl_get_1d_divider());
    m8_put_u32_le(g_ws_tx, &off, wasm_cl_ckpt_get_interval());
    m8_put_u32_le(g_ws_tx, &off, (uint32_t)wasm_cl_cmd_log_is_active());
    m8_put_u32_le(g_ws_tx, &off, (uint32_t)wasm_cl_replay_is_armed());
    m8_put_u32_le(g_ws_tx, &off, wasm_cl_replay_applied_count());
    m8_put_u32_le(g_ws_tx, &off, n_ckpts);
    m8_put_u32_le(g_ws_tx, &off, n_cmds);
    m8_put_digest(g_ws_tx, &off, live_d);

    for (i = 0u; i < n_ckpts; ++i) {
        m8_put_digest(g_ws_tx, &off, &ckpts[i]);
    }
    for (i = 0u; i < n_cmds; ++i) {
        m8_put_u64_le(g_ws_tx, &off, cmds[i].tick_u64);
        memcpy(g_ws_tx + off, cmds[i].cmd_24B, SIM_CMD24_BYTES);
        off += SIM_CMD24_BYTES;
    }

    if (off == total_bytes) {
        (void)ws_send_frame(g_ws_fd, 0x02u, g_ws_tx, off);
    }
}

static void handle_replay_load_frame(const uint8_t *payload, size_t plen)
{
    uint8_t  flags = 0u;
    uint32_t req_seq = 0u;
    uint32_t count = 0u;
    uint32_t i;
    uint8_t *cmd_dst = wasm_cl_cmd24_stage_ptr();

    if (plen < 16u || !cmd_dst) {
        return;
    }
    flags   = payload[1];
    req_seq = m8_rd_u32_le(payload + 4u);
    count   = m8_rd_u32_le(payload + 8u);
    if ((flags & 1u) != 0u) {
        wasm_cl_replay_clear();
    }
    if (count > SIM_REPLAY_CMD_CAP || 16u + (size_t)count * 32u > plen) {
        ws_send_replay_sync(req_seq);
        return;
    }
    for (i = 0u; i < count; ++i) {
        const uint8_t *ent = payload + 16u + (size_t)i * 32u;
        uint32_t t_lo = m8_rd_u32_le(ent + 0u);
        uint32_t t_hi = m8_rd_u32_le(ent + 4u);
        memcpy(cmd_dst, ent + 8u, SIM_CMD24_BYTES);
        (void)wasm_cl_replay_append_staged(t_lo, t_hi);
    }
    ws_send_replay_sync(req_seq);
}

static void handle_cmd_24(const uint8_t pkt[24])
{
    uint8_t  op   = pkt[0];
    uint8_t  a    = pkt[1];
    uint8_t  b    = pkt[2];
    uint8_t  c    = pkt[3];
    uint32_t u32a = 0u;
    double   f64a = 0.0, f64b = 0.0;

    memcpy(&u32a, pkt + 4, 4u);
    memcpy(&f64a, pkt + 8, 8u);
    memcpy(&f64b, pkt + 16, 8u);

    switch (op) {
        case CMD_CL_INIT:
            (void)wasm_cl_init((int)a, (int)b, f64a > 200.0 ? f64a : 358.15, u32a);
            wasm_cl_scope_reset();
            sync_delta_cursors();
            g_last_trace_count = 0u;
            g_geom_seq++;
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_CL_RESET:
            wasm_cl_reset(u32a);
            wasm_cl_scope_reset();
            sync_delta_cursors();
            g_last_trace_count = 0u;
            g_geom_seq++;
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_CL_SCOPE_RESET:
            wasm_cl_scope_reset();
            sync_delta_cursors();
            break;
        case CMD_CL_CONTROLS:
            wasm_cl_set_controls((int)a, (int)b, f64a, (int)(c & 1u), f64b, (int)((c >> 1) & 1u));
            break;
        case CMD_CL_SET_1D_EULER:
            wasm_cl_set_1d_euler((int)a);
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_CL_SMOKE_DEMO:
            wasm_cl_set_smoke_demo((int)a);
            break;
        case CMD_SIM_INIT:
            (void)wasm_sim_init((int)a, (int)b, u32a);
            g_legacy_ecu = 0; g_legacy_starter = 0;
            g_legacy_pedal = 0.0; g_legacy_brake = 0.0;
            g_legacy_visc = 0.0; g_legacy_boost = 1.6;
            sync_delta_cursors();
            g_geom_seq++;
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_SIM_RESET:
            wasm_sim_reset(u32a);
            g_legacy_ecu = 0; g_legacy_starter = 0;
            g_legacy_pedal = 0.0; g_legacy_brake = 0.0;
            g_legacy_visc = 0.0; g_legacy_boost = 1.6;
            sync_delta_cursors();
            g_geom_seq++;
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_SIM_CONTROLS_A:
            g_legacy_ecu     = (int)a;
            g_legacy_starter = (int)b;
            g_legacy_pedal   = f64a;
            g_legacy_brake   = f64b;
            wasm_sim_set_controls(g_legacy_ecu, g_legacy_starter, g_legacy_pedal,
                                  g_legacy_brake, g_legacy_visc, g_legacy_boost);
            break;
        case CMD_SIM_CONTROLS_B:
            g_legacy_visc  = f64a;
            g_legacy_boost = f64b;
            wasm_sim_set_controls(g_legacy_ecu, g_legacy_starter, g_legacy_pedal,
                                  g_legacy_brake, g_legacy_visc, g_legacy_boost);
            break;
        case CMD_SIM_PHYS_MODE:
            wasm_sim_set_physics_mode((int)a);
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_SET_ENG_FAULT:
            wasm_set_engine_fault((int)u32a, f64a);
            break;
        case CMD_CL_SET_BALANCER:
            wasm_cl_set_balancer_enabled((int)a);
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_SET_SENS_FAULT:
            wasm_set_harness_sens_fault((int)a, (int)b);
            break;
        case CMD_SET_ACT_FAULT:
            wasm_set_harness_act_fault((int)a, (int)b);
            break;
        case CMD_SET_GND_CORR:
            wasm_set_harness_gnd_corroded((int)a);
            break;
        case CMD_SWAP_PINS:
            wasm_swap_harness_sens_pins((int)a, (int)b);
            break;
        case CMD_CLEAR_DTCS:
            wasm_clear_dtcs();
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_SIL_FAULT:
            wasm_sil_set_fault((int)u32a, (int)f64a);
            break;
        case CMD_SET_PAUSED:
            g_paused = (a != 0u) ? 1 : 0;
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_STEP_SINGLE:
            if (wasm_get_active_mode() == 1) {
                (void)wasm_cl_step_tick();
            } else {
                (void)wasm_sim_step_fixed(f64a > 1e-6 ? f64a : 0.00025);
            }
            (void)ws_stream_snapshot(1u);
            break;
        case CMD_CL_SET_1D_DIVIDER:
            (void)wasm_cl_set_1d_divider((int)(u32a > 0u ? u32a : (uint32_t)a));
            (void)ws_stream_snapshot(0u);
            break;
        case CMD_CL_STEP_TICKS:
            if (wasm_get_active_mode() == 1 && u32a > 0u) {
                (void)wasm_cl_step_ticks(u32a);
                (void)ws_stream_snapshot(u32a);
            }
            break;
        case CMD_REPLAY_CTRL:
            switch ((SimReplayCtrlOp)a) {
                case SIM_REPLAY_CTRL_REC_START:
                    wasm_cl_cmd_log_set_active(1);
                    break;
                case SIM_REPLAY_CTRL_REC_STOP:
                    wasm_cl_cmd_log_set_active(0);
                    break;
                case SIM_REPLAY_CTRL_REC_CLEAR:
                    wasm_cl_cmd_log_clear();
                    break;
                case SIM_REPLAY_CTRL_CKPT_SET_INTERVAL:
                    wasm_cl_ckpt_set_interval(u32a);
                    break;
                case SIM_REPLAY_CTRL_CKPT_CAPTURE_NOW:
                    wasm_cl_ckpt_capture_now();
                    break;
                case SIM_REPLAY_CTRL_CKPT_CLEAR:
                    wasm_cl_ckpt_clear();
                    break;
                case SIM_REPLAY_CTRL_QUEUE_CLEAR:
                    wasm_cl_replay_clear();
                    break;
                case SIM_REPLAY_CTRL_QUEUE_ARM:
                    wasm_cl_replay_set_armed(u32a != 0u ? 1 : 0);
                    break;
                default:
                    break;
            }
            break;
        case CMD_REPLAY_SYNC:
            ws_send_replay_sync(u32a);
            break;
        default:
            break;
    }
}

static void handle_profile_upload_frame(const uint8_t *payload, size_t plen)
{
    uint32_t seed = 1u;
    uint32_t req_seq = 0u;
    uint32_t pod_sz = 0u;
    int32_t  rc = (int32_t)SIM_ERR_CONFIG;
    int32_t  err_field = (int32_t)EP_ERR_STRUCT_SIZE;
    int      expected = wasm_get_profile_pod_size();
    uint8_t *dst = wasm_get_profile_pod_ptr();
    uint8_t  ack[16];
    size_t   off = 0u;

    if (plen >= 16u) {
        memcpy(&seed, payload + 4u, 4u);
        memcpy(&req_seq, payload + 8u, 4u);
        memcpy(&pod_sz, payload + 12u, 4u);
    }

    if (expected > 0 && dst != NULL &&
        pod_sz == (uint32_t)expected &&
        plen == 24u + (size_t)expected) {
        memcpy(dst, payload + 24u, (size_t)expected);
        rc = (int32_t)wasm_apply_profile_pod_seed(seed ? seed : 1u);
        err_field = (int32_t)wasm_get_last_profile_err();
        if (rc == 0) {
            wasm_cl_scope_reset();
            sync_delta_cursors();
            g_last_trace_count = 0u;
            g_geom_seq++;
            (void)ws_stream_snapshot(0u);
        }
    }

    put_u32(ack, &off, HMPA_MAGIC);
    put_u32(ack, &off, req_seq);
    put_i32(ack, &off, rc);
    put_i32(ack, &off, err_field);
    if (ws_send_frame(g_ws_fd, 0x02u, ack, sizeof(ack)) != 0) {
        ws_close_client();
    }
}

static void ws_on_readable(void)
{
    ssize_t n;
    if (g_ws_fd < 0) return;
    if (g_ws_rx_len >= WS_RX_BUF_CAP) {
        ws_close_client();
        return;
    }
    n = recv(g_ws_fd, g_ws_rx + g_ws_rx_len, WS_RX_BUF_CAP - g_ws_rx_len, 0);
    if (n <= 0) {
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            return;
        }
        ws_close_client();
        return;
    }
    g_ws_rx_len += (size_t)n;

    while (g_ws_rx_len >= 2u) {
        uint8_t opcode = g_ws_rx[0] & 0x0Fu;
        int     masked = (g_ws_rx[1] & 0x80u) ? 1 : 0;
        uint64_t plen  = g_ws_rx[1] & 0x7Fu;
        size_t  hdr    = 2u;
        uint8_t mask[4] = {0, 0, 0, 0};
        size_t  i;

        if (plen == 126u) {
            if (g_ws_rx_len < 4u) break;
            plen = ((uint64_t)g_ws_rx[2] << 8) | (uint64_t)g_ws_rx[3];
            hdr = 4u;
        } else if (plen == 127u) {
            if (g_ws_rx_len < 10u) break;
            plen = 0u;
            for (i = 0u; i < 8u; ++i) {
                plen = (plen << 8) | (uint64_t)g_ws_rx[2u + i];
            }
            hdr = 10u;
        }
        if (masked) {
            if (g_ws_rx_len < hdr + 4u) break;
            memcpy(mask, g_ws_rx + hdr, 4u);
            hdr += 4u;
        }
        if (plen > (uint64_t)(WS_RX_BUF_CAP - hdr)) {
            ws_close_client();
            return;
        }
        if (g_ws_rx_len < hdr + (size_t)plen) {
            break;
        }

        if (masked) {
            for (i = 0u; i < (size_t)plen; ++i) {
                g_ws_rx[hdr + i] ^= mask[i & 3u];
            }
        }

        if (opcode == 0x02u) {
            if ((size_t)plen >= 24u && g_ws_rx[hdr] == (uint8_t)CMD_CL_APPLY_PROFILE) {
                handle_profile_upload_frame(g_ws_rx + hdr, (size_t)plen);
            } else if ((size_t)plen >= 16u && g_ws_rx[hdr] == (uint8_t)CMD_REPLAY_LOAD_ENTRIES) {
                handle_replay_load_frame(g_ws_rx + hdr, (size_t)plen);
            } else {
                size_t pos = 0u;
                while (pos + 24u <= (size_t)plen) {
                    handle_cmd_24(g_ws_rx + hdr + pos);
                    pos += 24u;
                }
            }
        } else if (opcode == 0x09u) {
            (void)ws_send_frame(g_ws_fd, 0x0Au, g_ws_rx + hdr, (size_t)plen);
        } else if (opcode == 0x08u) {
            (void)ws_send_frame(g_ws_fd, 0x08u, NULL, 0u);
            ws_close_client();
            return;
        }

        {
            size_t consumed = hdr + (size_t)plen;
            if (consumed < g_ws_rx_len) {
                memmove(g_ws_rx, g_ws_rx + consumed, g_ws_rx_len - consumed);
            }
            g_ws_rx_len -= consumed;
        }
    }
}

/* ---------- HTTP Static File Server & WebSocket Upgrade ---------- */
static const char *mime_for_path(const char *p)
{
    const char *dot = strrchr(p, '.');
    if (!dot) return "application/octet-stream";
    if (strcmp(dot, ".html") == 0) return "text/html; charset=utf-8";
    if (strcmp(dot, ".js")   == 0) return "application/javascript; charset=utf-8";
    if (strcmp(dot, ".mjs")  == 0) return "application/javascript; charset=utf-8";
    if (strcmp(dot, ".wasm") == 0) return "application/wasm";
    if (strcmp(dot, ".css")  == 0) return "text/css; charset=utf-8";
    if (strcmp(dot, ".json") == 0) return "application/json";
    if (strcmp(dot, ".svg")  == 0) return "image/svg+xml";
    if (strcmp(dot, ".glb")  == 0) return "model/gltf-binary";
    if (strcmp(dot, ".gltf") == 0) return "model/gltf+json";
    return "application/octet-stream";
}

static int ci_starts_with(const char *s, const char *prefix)
{
    while (*prefix) {
        char a = *s++, b = *prefix++;
        if (a >= 'A' && a <= 'Z') a = (char)(a + 32);
        if (b >= 'A' && b <= 'Z') b = (char)(b + 32);
        if (a != b) return 0;
    }
    return 1;
}

static void handle_http_connection(int fd)
{
    ssize_t n;
    char    method[16], target[200], fpath[440];
    char    ws_key[64];
    int     is_ws_upgrade = 0;

    memset(g_http_buf, 0, sizeof(g_http_buf));
    n = recv(fd, g_http_buf, sizeof(g_http_buf) - 1u, 0);
    if (n <= 0) {
        close(fd);
        return;
    }
    g_http_buf[n] = '\0';

    method[0] = '\0';
    target[0] = '\0';
    if (sscanf((const char *)g_http_buf, "%15s %199s", method, target) != 2 ||
        strcmp(method, "GET") != 0) {
        const char *bad = "HTTP/1.1 405 Method Not Allowed\r\nConnection: close\r\n\r\n";
        (void)send_all_timeout(fd, (const uint8_t *)bad, strlen(bad), 50);
        close(fd);
        return;
    }

    /* Strip query string */
    {
        char *q = strchr(target, '?');
        if (q) *q = '\0';
    }

    /* Scan headers for WebSocket upgrade */
    ws_key[0] = '\0';
    {
        const char *p = (const char *)g_http_buf;
        while (*p) {
            const char *eol = strstr(p, "\r\n");
            if (!eol) break;
            if (ci_starts_with(p, "upgrade:") && (strstr(p, "websocket") || strstr(p, "Websocket") || strstr(p, "WebSocket"))) {
                is_ws_upgrade = 1;
            } else if (ci_starts_with(p, "sec-websocket-key:")) {
                const char *v = p + 18;
                size_t klen = 0u;
                while (*v == ' ' || *v == '\t') v++;
                while (v < eol && *v != ' ' && *v != '\r' && klen + 1u < sizeof(ws_key)) {
                    ws_key[klen++] = *v++;
                }
                ws_key[klen] = '\0';
            }
            p = eol + 2;
        }
    }

    if (is_ws_upgrade && strcmp(target, "/ws") == 0 && ws_key[0] != '\0') {
        char    concat[110];
        uint8_t digest[20];
        char    accept[29];
        char    resp[256];
        int     rlen;

        snprintf(concat, sizeof(concat), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", ws_key);
        sha1_digest((const uint8_t *)concat, strlen(concat), digest);
        base64_encode_20(digest, accept);
        rlen = snprintf(resp, sizeof(resp),
                        "HTTP/1.1 101 Switching Protocols\r\n"
                        "Upgrade: websocket\r\n"
                        "Connection: Upgrade\r\n"
                        "Sec-WebSocket-Accept: %s\r\n\r\n",
                        accept);
        if (rlen > 0 && send_all_timeout(fd, (const uint8_t *)resp, (size_t)rlen, 100) == 0) {
            ws_close_client();
            g_ws_fd = fd;
            g_ws_rx_len = 0u;
            (void)fcntl(g_ws_fd, F_SETFL, O_NONBLOCK);
#ifdef TCP_NODELAY
            {
                int one = 1;
                (void)setsockopt(g_ws_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            }
#endif
            sync_delta_cursors();
            (void)ws_stream_snapshot(0u);
            return;
        }
        close(fd);
        return;
    }

    /* Static file serving with path-traversal protection */
    if (strstr(target, "..") != NULL || target[0] != '/') {
        const char *forb = "HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\n";
        (void)send_all_timeout(fd, (const uint8_t *)forb, strlen(forb), 50);
        close(fd);
        return;
    }

    if (strcmp(target, "/") == 0) {
        snprintf(fpath, sizeof(fpath), "%s/index.html", g_web_dir);
    } else if (strncmp(target, "/profiles/", 10) == 0 && strchr(target + 10, '/') == NULL) {
        struct stat p_st;
        snprintf(fpath, sizeof(fpath), "%s/../profiles/%s", g_web_dir, target + 10);
        if (stat(fpath, &p_st) != 0) {
            snprintf(fpath, sizeof(fpath), "profiles/%s", target + 10);
        }
    } else {
        snprintf(fpath, sizeof(fpath), "%s%s", g_web_dir, target);
    }

    {
        struct stat st;
        int ffd = open(fpath, O_RDONLY);
        if (ffd < 0 || fstat(ffd, &st) != 0 || !S_ISREG(st.st_mode)) {
            const char *nf = "HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 9\r\n\r\nNot Found";
            if (ffd >= 0) close(ffd);
            (void)send_all_timeout(fd, (const uint8_t *)nf, strlen(nf), 50);
            close(fd);
            return;
        }
        {
            char hdr[320];
            int hlen = snprintf(hdr, sizeof(hdr),
                                "HTTP/1.1 200 OK\r\n"
                                "Content-Type: %s\r\n"
                                "Content-Length: %lld\r\n"
                                "Cache-Control: no-cache\r\n"
                                "Connection: close\r\n\r\n",
                                mime_for_path(fpath), (long long)st.st_size);
            if (hlen > 0 && send_all_timeout(fd, (const uint8_t *)hdr, (size_t)hlen, 100) == 0) {
                for (;;) {
                    ssize_t r = read(ffd, g_file_buf, sizeof(g_file_buf));
                    if (r <= 0) break;
                    if (send_all_timeout(fd, g_file_buf, (size_t)r, 200) != 0) break;
                }
            }
        }
        close(ffd);
    }
    close(fd);
}

int main(int argc, char **argv)
{
    int port = 8080;
    int listen_fd;
    struct sockaddr_in addr;
    double last_tick_s;

    if (argc >= 2) {
        port = atoi(argv[1]);
        if (port <= 0 || port > 65535) port = 8080;
    }
    if (argc >= 3 && strlen(argv[2]) < sizeof(g_web_dir)) {
        snprintf(g_web_dir, sizeof(g_web_dir), "%s", argv[2]);
    }

    signal(SIGPIPE, SIG_IGN);
    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);

    /* Initialize Phase 5C 0D+1D Euler Engine as default */
    (void)wasm_cl_init(0, 0, 358.15, 99u);
    wasm_cl_scope_reset();
    sync_delta_cursors();

    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        perror("socket");
        return 1;
    }
    {
        int reuse = 1;
        (void)setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    }
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons((uint16_t)port);

    if (bind(listen_fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("bind");
        close(listen_fd);
        return 1;
    }
    if (listen(listen_fd, 16) != 0) {
        perror("listen");
        close(listen_fd);
        return 1;
    }
    (void)fcntl(listen_fd, F_SETFL, O_NONBLOCK);

    printf("ENGINE-SIM Native ARM64 C99 0D+1D Server listening on http://127.0.0.1:%d (ws://127.0.0.1:%d/ws, web=%s)\n",
           port, port, g_web_dir);
    fflush(stdout);

    last_tick_s = mono_time_s();

    while (!g_stop) {
        struct pollfd pfds[2];
        nfds_t nfds = 1;
        int timeout_ms = 4;

        pfds[0].fd      = listen_fd;
        pfds[0].events  = POLLIN;
        pfds[0].revents = 0;
        if (g_ws_fd >= 0) {
            pfds[1].fd      = g_ws_fd;
            pfds[1].events  = POLLIN;
            pfds[1].revents = 0;
            nfds = 2;
        }

        if (poll(pfds, nfds, timeout_ms) > 0) {
            if (pfds[0].revents & POLLIN) {
                for (;;) {
                    int cfd = accept(listen_fd, NULL, NULL);
                    if (cfd < 0) break;
                    handle_http_connection(cfd);
                }
            }
            if (nfds == 2 && (pfds[1].revents & (POLLIN | POLLHUP | POLLERR))) {
                ws_on_readable();
            }
        }

        /* 60 Hz deterministic native physics step & binary WebSocket stream */
        {
            double now_s = mono_time_s();
            double dt    = now_s - last_tick_s;
            if (dt >= (1.0 / 60.0)) {
                double frame_dt = (dt > 0.033) ? 0.033 : dt;
                uint32_t exec_steps = 0u;
                last_tick_s = now_s;

                if (g_ws_fd >= 0) {
                    if (!g_paused) {
                        double t0 = mono_time_s();
                        if (wasm_get_active_mode() == 1) {
                            exec_steps = (uint32_t)wasm_cl_step_scope_frame(frame_dt);
                            double cpu_s = mono_time_s() - t0;
                            double inst_rt = (exec_steps * 5.0e-5) / (cpu_s > 1.0e-6 ? cpu_s : 1.0e-6);
                            g_rt_smoothed = (g_rt_smoothed <= 0.0) ? inst_rt : (0.85 * g_rt_smoothed + 0.15 * inst_rt);
                        } else {
                            exec_steps = (uint32_t)wasm_sim_step_frame(frame_dt, 0.00025);
                            double cpu_s = mono_time_s() - t0;
                            double inst_rt = (exec_steps * 0.00025) / (cpu_s > 1.0e-6 ? cpu_s : 1.0e-6);
                            g_rt_smoothed = (g_rt_smoothed <= 0.0) ? inst_rt : (0.85 * g_rt_smoothed + 0.15 * inst_rt);
                        }
                    }
                    (void)ws_stream_snapshot(exec_steps);
                }
            }
        }
    }

    ws_close_client();
    close(listen_fd);
    return 0;
}

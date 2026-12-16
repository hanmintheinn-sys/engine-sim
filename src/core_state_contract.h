#ifndef ENGINE_SIM_CORE_STATE_CONTRACT_H
#define ENGINE_SIM_CORE_STATE_CONTRACT_H

#include "core_types.h"
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Phase M3 — Canonical Physics State Interface & SimEvent Ring (DR-004)
 * Clean-room C99 header. Zero dynamic allocation (all storage fixed-capacity).
 * Strict SI units throughout: m, kg, s, Pa, K, J, W, N*m, rad, rad/s.
 * ============================================================================ */

#define SIM5_MAGIC_U32      0x354D4953u /* Little-endian 'SIM5'               */
#define SIM5_VERSION_V1     1u
#define SIM5_VERSION_V2     2u
#define SIM5_FIXED_BYTES    1936u
#define SIM_EVENT_RING_CAP  64u

typedef enum {
    SIM_EVT_NONE            = 0,
    SIM_EVT_DTC_TRANS       = 1,  /* code=dtc_id, flags=1:PEND,2:CONF,3:CLR  */
    SIM_EVT_SYNC_TRANS      = 2,  /* code=new_sync_mode, flags=1:LOCK,0:LOSS */
    SIM_EVT_KNOCK_ONSET     = 3,  /* code=cyl_idx, value=peak_sensor_V       */
    SIM_EVT_CFL_SAT         = 4,  /* code=saturated(0/1), flags=sim_flags    */
    SIM_EVT_REV_LIMITER     = 5,  /* code=active(0/1), value=rpm             */
    SIM_EVT_ENGINE_STALL    = 6,  /* code=stalled(0/1), value=rpm            */
    SIM_EVT_OVERHEAT        = 7,  /* code=active(0/1), value=T_clt_K         */
    SIM_EVT_OIL_PRESS_LOW   = 8,  /* code=active(0/1), value=p_oil_pa        */
    SIM_EVT_MIL_LIMP        = 9,  /* flags=(mil?1:0)|(limp?2:0), code=prev   */
    SIM_EVT_PROFILE_APPLIED = 10, /* code=schema_ver, value=disp_m3          */
    EVENT_PROFILE_APPLIED   = 10
} SimEventType;

enum {
    SIM_EVT_DTC_CLEARED   = 0u,
    SIM_EVT_DTC_PENDING   = 1u,
    SIM_EVT_DTC_CONFIRMED = 2u
};

enum {
    SIM_EVT_SYNC_LOSS = 0u,
    SIM_EVT_SYNC_LOCK = 1u
};

enum {
    SIM_EVT_FLAG_MIL  = (1u << 0),
    SIM_EVT_FLAG_LIMP = (1u << 1)
};

/* Fixed 32-byte deterministic discrete event record (wire & C99 identical) */
typedef struct {
    uint64_t tick_u64;   /* 8 B @ offset 0:  64-bit monotonic tick counter    */
    double   sim_time_s; /* 8 B @ offset 8:  cumulative physical time [s]     */
    uint16_t type;       /* 2 B @ offset 16: SimEventType                     */
    uint16_t code;       /* 2 B @ offset 18: event-specific code / DTC ID     */
    uint32_t flags;      /* 4 B @ offset 20: state / transition flags         */
    double   value;      /* 8 B @ offset 24: SI scalar associated with event  */
} SimEvent;

CORE_STATIC_ASSERT(sizeof(SimEvent) == 32u, "SimEvent wire ABI must be 32 bytes");
CORE_STATIC_ASSERT(sizeof(SimEvent) % sizeof(double) == 0u, "SimEvent 8B align");

/* Fixed 56-byte canonical snapshot header contract */
typedef struct {
    uint32_t magic;         /* 4 B @ 0:  SIM5_MAGIC_U32                       */
    uint16_t version;       /* 2 B @ 4:  SIM5_VERSION_V2                      */
    uint16_t flags;         /* 2 B @ 6:  contract validity bitmask            */
    uint64_t tick_u64;      /* 8 B @ 8:  current 64-bit tick                  */
    double   sim_time_s;    /* 8 B @ 16: current physical simulation time [s] */
    double   dt_s;          /* 8 B @ 24: snapshot step interval [s]           */
    uint32_t n_cyl;         /* 4 B @ 32: active cylinder count                */
    uint32_t sim_flags;     /* 4 B @ 36: SimFlags bitmask                     */
    uint32_t event_count;   /* 4 B @ 40: events carried with snapshot         */
    uint32_t pose_stride;   /* 4 B @ 44: floats per cylinder pose             */
    double   t_prev_s;      /* 8 B @ 48: previous snapshot physical time [s]  */
} PhysSnapshotHeader;

CORE_STATIC_ASSERT(sizeof(PhysSnapshotHeader) == 56u, "PhysSnapshotHeader must be 56 B");
CORE_STATIC_ASSERT(sizeof(PhysSnapshotHeader) % sizeof(double) == 0u, "PhysSnapshotHeader 8B align");

/* Zero-malloc static ring buffer for deterministic discrete simulation events */
typedef struct {
    uint32_t head;
    uint32_t tail;
    uint32_t count;
    uint32_t total_seq;
    uint32_t dropped;
    uint32_t _pad0;
    SimEvent items[SIM_EVENT_RING_CAP];
} SimEventRing;

CORE_STATIC_ASSERT(sizeof(SimEventRing) % sizeof(double) == 0u, "SimEventRing 8B align");

static inline void sim_event_ring_reset(SimEventRing *r) {
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

static inline void sim_event_ring_push(SimEventRing *r,
                                       uint64_t tick_u64,
                                       double sim_time_s,
                                       uint16_t type,
                                       uint16_t code,
                                       uint32_t flags,
                                       double value) {
    SimEvent ev;
    if (!r) return;
    ev.tick_u64   = tick_u64;
    ev.sim_time_s = sim_time_s;
    ev.type       = type;
    ev.code       = code;
    ev.flags      = flags;
    ev.value      = value;

    if (r->count >= SIM_EVENT_RING_CAP) {
        r->head = (r->head + 1u) % SIM_EVENT_RING_CAP;
        r->count = SIM_EVENT_RING_CAP - 1u;
        r->dropped++;
    }
    r->items[r->tail] = ev;
    r->tail = (r->tail + 1u) % SIM_EVENT_RING_CAP;
    r->count++;
    r->total_seq++;
}

static inline uint32_t sim_event_ring_copy_fifo(const SimEventRing *r,
                                                SimEvent *out,
                                                uint32_t max_out) {
    uint32_t n;
    uint32_t i;
    if (!r || !out || max_out == 0u) return 0u;
    n = (r->count < max_out) ? r->count : max_out;
    for (i = 0u; i < n; i++) {
        uint32_t idx = (r->head + i) % SIM_EVENT_RING_CAP;
        out[i] = r->items[idx];
    }
    return n;
}

static inline void sim_event_ring_clear(SimEventRing *r) {
    if (!r) return;
    r->head  = 0u;
    r->tail  = 0u;
    r->count = 0u;
}

/* ============================================================================
 * Phase M8 — Deterministic State Digest, Checkpoint, Command-Log & Replay
 * ============================================================================ */

#define HMRP_MAGIC_U32        0x484D5250u /* Big-endian 'HMRP' protocol magic */
#define SIM_CHECKPOINT_CAP    512u
#define SIM_CMD_LOG_CAP       1024u
#define SIM_REPLAY_CMD_CAP    1024u
#define SIM_CMD24_BYTES       24u

typedef enum {
    SIM_CMD_CL_INIT          = 1,
    SIM_CMD_CL_RESET         = 2,
    SIM_CMD_CL_SCOPE_RESET   = 3,
    SIM_CMD_CL_CONTROLS      = 4,
    SIM_CMD_CL_SET_1D_EULER  = 5,
    SIM_CMD_CL_SMOKE_DEMO    = 6,
    SIM_CMD_SIM_INIT         = 7,
    SIM_CMD_SIM_CONTROLS_A   = 8,
    SIM_CMD_SIM_CONTROLS_B   = 9,
    SIM_CMD_SIM_PHYS_MODE    = 10,
    SIM_CMD_SET_ENG_FAULT    = 11,
    SIM_CMD_SET_SENS_FAULT   = 12,
    SIM_CMD_SET_ACT_FAULT    = 13,
    SIM_CMD_SET_GND_CORR     = 14,
    SIM_CMD_SWAP_PINS        = 15,
    SIM_CMD_CLEAR_DTCS       = 16,
    SIM_CMD_SIL_FAULT        = 17,
    SIM_CMD_SET_PAUSED       = 18,
    SIM_CMD_STEP_SINGLE      = 19,
    SIM_CMD_SIM_RESET        = 20,
    SIM_CMD_CL_SET_BALANCER  = 21,
    SIM_CMD_CL_APPLY_PROFILE = 22,
    SIM_CMD_CL_SET_1D_DIVIDER = 23,
    SIM_CMD_CL_STEP_TICKS    = 24,
    SIM_CMD_REPLAY_CTRL      = 25,
    SIM_CMD_REPLAY_LOAD_ENTRIES = 26,
    SIM_CMD_REPLAY_SYNC      = 27
} SimCmdOpcode;

typedef enum {
    SIM_REPLAY_CTRL_NOP               = 0,
    SIM_REPLAY_CTRL_REC_START         = 1,
    SIM_REPLAY_CTRL_REC_STOP          = 2,
    SIM_REPLAY_CTRL_REC_CLEAR         = 3,
    SIM_REPLAY_CTRL_CKPT_SET_INTERVAL = 4,
    SIM_REPLAY_CTRL_CKPT_CAPTURE_NOW  = 5,
    SIM_REPLAY_CTRL_CKPT_CLEAR        = 6,
    SIM_REPLAY_CTRL_QUEUE_CLEAR       = 7,
    SIM_REPLAY_CTRL_QUEUE_ARM         = 8
} SimReplayCtrlOp;

typedef struct {
    uint64_t tick_u64;
    double   sim_time_s;
    uint64_t fnv64;
    uint8_t  sha256[32];
} SimStateDigest;

typedef SimStateDigest SimCheckpoint;

typedef struct {
    uint64_t tick_u64;
    uint8_t  cmd_24B[SIM_CMD24_BYTES];
} SimReplayCmd;

typedef struct {
    uint32_t      interval_ticks; /* 0 = disabled, >0 = capture every N ticks */
    uint32_t      head;
    uint32_t      tail;
    uint32_t      count;
    uint32_t      total_seq;
    uint32_t      dropped;
    SimCheckpoint items[SIM_CHECKPOINT_CAP];
} SimCheckpointRing;

typedef struct {
    uint32_t     active;          /* 1 = recording pre-step commands          */
    uint32_t     head;
    uint32_t     tail;
    uint32_t     count;
    uint32_t     total_seq;
    uint32_t     dropped;
    SimReplayCmd items[SIM_CMD_LOG_CAP];
} SimCmdLogRing;

typedef struct {
    uint32_t     armed;           /* 1 = inject queued cmds at matching tick  */
    uint32_t     injecting;       /* 1 while applying replay cmd (reentrancy) */
    uint32_t     count;           /* total loaded entries [0..CAP]            */
    uint32_t     cursor;          /* next entry index to inject               */
    uint64_t     applied;         /* count of cmds injected during run        */
    SimReplayCmd items[SIM_REPLAY_CMD_CAP];
} SimReplayQueue;

CORE_STATIC_ASSERT(sizeof(SimStateDigest) == 56u, "SimStateDigest must be 56 bytes");
CORE_STATIC_ASSERT(sizeof(SimReplayCmd) == 32u, "SimReplayCmd must be 32 bytes");
CORE_STATIC_ASSERT(sizeof(SimCheckpointRing) % sizeof(double) == 0u, "SimCheckpointRing align");
CORE_STATIC_ASSERT(sizeof(SimCmdLogRing) % sizeof(double) == 0u, "SimCmdLogRing align");
CORE_STATIC_ASSERT(sizeof(SimReplayQueue) % sizeof(double) == 0u, "SimReplayQueue align");

static inline void sim_ckpt_ring_init(SimCheckpointRing *r) {
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

static inline void sim_ckpt_ring_clear(SimCheckpointRing *r) {
    if (!r) return;
    r->head  = 0u;
    r->tail  = 0u;
    r->count = 0u;
}

static inline void sim_ckpt_ring_push(SimCheckpointRing *r, const SimCheckpoint *c) {
    if (!r || !c) return;
    if (r->count >= SIM_CHECKPOINT_CAP) {
        r->head  = (r->head + 1u) % SIM_CHECKPOINT_CAP;
        r->count = SIM_CHECKPOINT_CAP - 1u;
        r->dropped++;
    }
    r->items[r->tail] = *c;
    r->tail = (r->tail + 1u) % SIM_CHECKPOINT_CAP;
    r->count++;
    r->total_seq++;
}

static inline uint32_t sim_ckpt_ring_copy_fifo(const SimCheckpointRing *r,
                                               SimCheckpoint *out,
                                               uint32_t max_out) {
    uint32_t n;
    uint32_t i;
    if (!r || !out || max_out == 0u) return 0u;
    n = (r->count < max_out) ? r->count : max_out;
    for (i = 0u; i < n; i++) {
        uint32_t idx = (r->head + i) % SIM_CHECKPOINT_CAP;
        out[i] = r->items[idx];
    }
    return n;
}

static inline void sim_cmd_log_clear(SimCmdLogRing *r) {
    if (!r) return;
    r->head  = 0u;
    r->tail  = 0u;
    r->count = 0u;
}

static inline void sim_cmd_log_push(SimCmdLogRing *r,
                                    uint64_t tick_u64,
                                    const uint8_t cmd_24B[SIM_CMD24_BYTES]) {
    SimReplayCmd entry;
    if (!r || !cmd_24B) return;
    entry.tick_u64 = tick_u64;
    memcpy(entry.cmd_24B, cmd_24B, SIM_CMD24_BYTES);
    if (r->count >= SIM_CMD_LOG_CAP) {
        r->head  = (r->head + 1u) % SIM_CMD_LOG_CAP;
        r->count = SIM_CMD_LOG_CAP - 1u;
        r->dropped++;
    }
    r->items[r->tail] = entry;
    r->tail = (r->tail + 1u) % SIM_CMD_LOG_CAP;
    r->count++;
    r->total_seq++;
}

static inline uint32_t sim_cmd_log_copy_fifo(const SimCmdLogRing *r,
                                             SimReplayCmd *out,
                                             uint32_t max_out) {
    uint32_t n;
    uint32_t i;
    if (!r || !out || max_out == 0u) return 0u;
    n = (r->count < max_out) ? r->count : max_out;
    for (i = 0u; i < n; i++) {
        uint32_t idx = (r->head + i) % SIM_CMD_LOG_CAP;
        out[i] = r->items[idx];
    }
    return n;
}

#ifdef __cplusplus
}
#endif

#endif /* ENGINE_SIM_CORE_STATE_CONTRACT_H */

# HM TECH — Physics State Interface Contract (Layer 5, Proposal v1.1)

**Document Status**: M0 Baseline Specification (`SIM5` v1 Audited + `SIM5` v2 Target Contract)  
**Authoritative Code Audited**: `src/wasm_bridge.c`, `src/native_ws_server.c`, `web/ws_bridge.js`, `web/geom_physics_mapper.js`, `src/core_kin.h`, `src/sim_orchestrator.h`, `verification/verify_phase3_5c.py`  
**Related Decision Requests**: [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md), [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md)

---

## 1. Purpose & Non-Negotiable Contract Rules

Layer 5 (**Physics State Interface**) is the **sole boundary** between the deterministic C99/WASM Physics Core (Layers 1–4) and downstream Geometry/Animation & Presentation consumers (Layers 6–7).

1. **Transport Parity**: Emscripten WASM (`web/engine_core.mjs` + `src/wasm_bridge.c`) and Native ARM64 C99 WebSocket (`src/native_ws_server.c` + `web/ws_bridge.js`) MUST expose identical state semantics, identical units, and identical bounds validation.
2. **Read-Only Presentation Rule**: Layer 6 (`PhysicsPoseMapper`, `GlbRigAdapter`, Three.js shaders) and Layer 7 (dashboards, 20 kHz oscilloscope, 4 kHz audio, telemetry recorder) have **strictly read-only** access to snapshot buffers (`HEAPF64` / `HEAPF32` / `SimClTelemetry`). Control inputs may cross only through validated Layer 1–2 commands (`CMD_*` / `_wasm_*_set_controls`).
3. **Zero-Allocation Hot Path**: All JS/WASM/C snapshot unpacking MUST operate on pre-allocated static linear buffers (`262144 B` in `web/ws_bridge.js:21`; `131072 B` TX / `8192 B` RX in `src/native_ws_server.c:151-152`) with zero per-frame heap allocations.
4. **Canonical Engine Frame**: Spatial pose quantities are expressed in meters (`m`) and radians (`rad`) in the Canonical Engine Frame (`+X` lateral right, `+Y` inline cylinder bore up, `+Z` crankshaft front-to-rear).

---

## 2. Current State Baseline: `SIM5` v1 Binary Wire & WASM ABI

### 2.1 Transport & Memory Map (`web/ws_bridge.js` <-> `src/wasm_bridge.c`)

Verified by `verification/verify_phase3_5c.py` (`wasm_exports=138` regex matches / `140` `EMSCRIPTEN_KEEPALIVE` functions in `src/wasm_bridge.c`, `ws_methods=141` in `web/ws_bridge.js`, `app_calls=96` missing=`0`, `bench_calls=49` missing=`0`):

| Buffer Region | `ws_bridge.js` Byte Offset | Size (Bytes) | Element Type | Source (`src/wasm_bridge.c` / `src/native_ws_server.c`) |
|---|---|---|---|---|
| `OFF_POSE` | `0` | `4096` reserved (`16 * 8 * 8 = 1024`) | `float64` | `PoseFrame[KIN_MAX_CYL]` (`POSE_STRIDE = 8`) |
| `OFF_TRACE` | `4096` | `131072` (`1024 * 16 * 8`) | `float64` | `g_trace_ring` (`WASM_TRACE_RING_CAP = 1024`, `STRIDE = 16`) |
| `OFF_SCOPE` | `135168` | `65536` (`2048 * 8 * 4`) | `float32` | `g_scope_ring` (`2048 * 8` @ 20 kHz) |
| `OFF_AUDIO` | `200704` | `16384` (`4096 * 4`) | `float32` | `g_audio_ring` (`4096` @ 4 kHz) |
| `OFF_POSE_F32` | `217088` | `1024` reserved (`16 * 8 * 4 = 512`) | `float32` | `g_pose_f32` (`wasm_pack_pose_f32()`) |
| `OFF_RUN_IN_CELLS` | `218112` | `2048` (`16 * 32 * 4`) | `float32` | `g_run_in_cells_f32` (`RUNNER_VIS_MAX_CELLS = 32`) |
| `OFF_RUN_EX_CELLS` | `220160` | `2048` (`16 * 32 * 4`) | `float32` | `g_run_ex_cells_f32` |
| `OFF_BM_STATE` | `222208` | `64` (`16 * 4`) | `float32` | `g_bm_state_f32` (`BM_STATE_F32_LEN = 16`) |
| **Total Static Arena** | `0..262143` | `262144` (`256 KB`) | — | `HEAP_BYTES = 262144` (`web/ws_bridge.js:21`) |

### 2.2 `SIM5` v1 Server -> Client Binary Telemetry Frame (Little-Endian)

Fixed prefix = **`1936` bytes** (`80 + 192 + 512 + 1152`), validated in `src/native_ws_server.c:463-658` and `web/ws_bridge.js:366-537`:

| Byte Offset | Size (B) | Section | Exact Layout & Fields |
|---|---|---|---|
| `0..79` | `80` | **1. Header** (`uint32[20]`) | `[0]=0x53494D35` (`'SIM5'`), `[1]=1`, `[2]=seq`, `[3]=geomSeq`, `[4]=activeMode`, `[5]=physMode`, `[6]=enable1d`, `[7]=nCyl`, `[8]=pStride`, `[9]=nSteps (u32)`, `[10]=traceCnt`, `[11]=traceLatest`, `[12]=audioWIdx`, `[13]=scopeWIdx`, `[14]=audioDelta`, `[15]=traceDelta`, `[16]=scopeDelta`, `[17]=execSteps`, `[18]=flags`, `[19]=syncState` |
| `80..271` | `192` | **2. Int32 Block** (`int32[48]`) | `[0]=wiebeTerms`, `[1]=dtcCnt`, `[2]=mil`, `[3]=limp`, `[4]=ac`, `[5]=knock`, `[6]=ffValid`, `[7]=ffPcode`, `[8]=silParts`, `[9..14]=sockIds[0..5]`, `[15]=paused`, `[16..23]=dtcStatus[0..7]`, `[24..31]=dtcDebounce[0..7]`, `[32..39]=dtcPcode[0..7]`, `[40]=dtcMax`, `[41..45]=sockIds[6..10]`, `[46]=extSilCnt (5)`, `[47]=nRunCells` |
| `272..783` | `512` | **3. Scalar Float64** (`double[64]`) | `[0..7]=rpm, map_pa, turbo_rpm, tps, inj_pulse_s, p_inj_pa, sim_time_s, opacity_pct`; `[8..15]=lambda, p_oil_pa, stft, t_clt_K, v_batt_V, exh_temp_K, exh_mdot_kgs, crank_tq_nm`; `[16..23]=ff_rpm..ff_time_s, rt_smoothed`; `[24..33]=extra_telem[0..9]`; `[34..39]=bore, stroke, conrod, s_tdc, e_pin, cr`; `[40..45]=sil_v[0..5]`; `[46..51]=sil_aux1[0..5]`; `[52..59]=p_rail_pa, p_boost_pa, t_head_K, throt_deg, ecu_rpm, ltft, t_block_K, t_oil_K`; `[60..63]=wall_time_s, ign_dwell_s, etc_duty, wg_duty` |
| `784..1935` | `1152` | **4. Per-Cyl Fixed** | `8 x double[16]` (`cylBank, cylPin, cylZ, cylFire, runInP, runExP, cylPBar, cylTK`) + `2 x int32[16]` (`cylSpark, cylInj`) |
| `1936+` | `nCyl*pStride*8` | **5a. Pose** | `PoseFrame[nCyl]`: `{theta_crank [rad], y_piston [m], phi_conrod [rad], lift_in [m], lift_ex [m], p_cyl [Pa], F_pin_x [N], F_pin_y [N]}` |
| Next | `traceDelta*16*8` | **5b. Trace Delta** | `16` `double`s per sample into `OFF_TRACE` |
| Next | `scopeDelta*8*4` | **5c. Scope Delta** | `8` `float32`s (`CKP, CMP, IGN1, INJ1, P_cyl1[bar], MAP, TPS1, O2`) @ `20 kHz` into `OFF_SCOPE` |
| Next | `audioDelta*4` | **5d. Audio Delta** | `float32` DC-blocked exhaust audio @ `4 kHz` into `OFF_AUDIO` |
| Next | `(dtcMax-8)*12` | **5e. Extended DTCs** | Slots `8..dtcMax-1`: `{int32 status, int32 debounce, int32 pcode}` |
| Next | `80` (`extSilCnt==5`) | **5f. Extended SIL** | `5 x float64 v` + `5 x float64 aux1` (pins `6..10`) |
| Next | `nCyl*nRunCells*2*4` | **5g. 1D Runner Cells** | `float32` pressures `[0..nRunCells-1]` per intake/exhaust runner (`native_ws_server.c:628-645`) |
| Tail | `64` (`16 * 4`) | **5h. Balance & 6-DOF** | `g_bm_state_f32[0..15]`: `[0..2]=disp_x/y/z [m]`, `[3..5]=roll_z/pitch_x/yaw_y [rad]`, `[6..8]=dcg_x/y/z [m]`, `[9..10]=theta_bal_L/R [rad]`, `[11]=vib_rms [m/s^2]`, `[12..13]=F_net_x/y [N]`, `[14]=balMode`, `[15]=balActive` |

### 2.3 `SIM5` v1 Client -> Server Commands (`24` Bytes, Little-Endian)

Struct: `{ uint8 op, uint8 a, uint8 b, uint8 c; uint32 u32a; float64 f64a; float64 f64b; }` covering opcodes `CMD_CL_INIT = 1` through `CMD_CL_SET_BALANCER = 21` (`src/native_ws_server.c:156-178`).

### 2.4 Identified Gaps & Inconsistencies in `SIM5` v1

1. **32-bit Tick Truncation**: Header `[9]` transmits `(uint32_t)n_steps` (`src/native_ws_server.c:473`, `src/wasm_bridge.c:481`), truncating `MasterClock.tick` (`uint64_t`) after `2^32` ticks (`~59.65 hours` at `50 us`).
2. **Missing `dt_s` & Snapshot Pair**: No `(t_prev_s, pose_prev)` vs `(t_curr_s, pose_curr)` pair is transmitted or cached for inter-frame interpolation.
3. **Unit Mixing in Legacy Telemetry Slots**: `cylPBar` (`bar`), `throt_deg` (`deg`), `ign_adv_deg` (`deg`), `rpm` (`rev/min`), `inj_pw_ms` (`extra_telem[8]` in `ms`) coexist with SI fields (`Pa`, `K`, `s`, `N*m`, `rad`).
4. **No Event Stream**: Discrete transitions (DTC status changes, knock onset, sync lock/loss, CFL saturation, valve float, PTV contact) must be inferred by polling rather than received as timestamped events.
5. **Dual Mode Branches**: `activeMode = 0` (`SimState`) vs `activeMode = 1` (`SimClosedLoop`) leaves many getters zeroed or approximated in `activeMode = 0` (`src/wasm_bridge.c:1256-1298`).
6. **Fallback Stride Bug**: `src/native_ws_server.c:432` clamps invalid `pstride` to `10` instead of `POSE_STRIDE = 8`, whereas `web/ws_bridge.js:386` allows `1..16`.

---

## 3. Canonical Target Contract: `SIM5` v2 (Proposal v1.1 Layer 5)

Pending Lead Architect approval of [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md) and [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md), M3 elevates the Physics State Interface to the following unified contract:

### 3.1 Authoritative Timestamp & Version Header

Every state snapshot exported from WASM or streamed via Native WS MUST carry:

```c
typedef struct {
    uint32_t magic;            /* 0x53494D35 ('SIM5')                      */
    uint32_t contract_version; /* 2u (SIM5 v2)                             */
    uint32_t seq;              /* monotonic packet sequence                */
    uint32_t geom_seq;         /* increments on EngineSpec / layout load   */
    uint64_t tick_u64;         /* exact integer MasterClock tick           */
    double   sim_time_s;       /* s, exact tick_u64 * dt_ns * 1e-9         */
    double   dt_s;             /* s, base simulation step (e.g. 5.0e-5 s)  */
    double   wall_time_s;      /* s, host frame accumulator time           */
    uint32_t n_cyl;            /* [1..16]                                  */
    uint32_t pose_stride;      /* 8                                        */
    uint32_t flags_u32;        /* SimFlags bitmask (SIM_WARN_* / SIM_ERR_*)*/
    uint32_t sync_mode;        /* 0=NONE, 1=CRANK, 2=FULL_720              */
} PhysSnapshotHeader;          /* 56 bytes, 8-byte aligned                 */
```

### 3.2 Strict SI Unit & Validation Rules

| Domain | Canonical Unit in Snapshot | Legacy Alias (Deprecated / UI-Only) | Validation Rule (Host & C99) |
|---|---|---|---|
| Length / Lift / Displacement | `m` | `mm` (CAD input only via `unitScaleToMeters`) | `isfinite(x)`, `|x| < 100.0` |
| Angle | `rad` | `deg` (UI display / ECU calibration axis) | `isfinite(x)` |
| Angular Velocity | `rad/s` | `RPM` (`omega * 30 / pi`, UI display only) | `isfinite(x)` |
| Pressure | `Pa` (absolute unless `_gauge` suffix) | `bar` (`cylPBar` in `SIM5` v1) | `isfinite(p) && p > 0.0` |
| Temperature | `K` | `°C` (`T_K - 273.15`, UI display only) | `isfinite(T) && T >= 100.0 && T <= 5000.0` |
| Force / Torque | `N`, `N*m` | `kN` (UI display only) | `isfinite(x)` |
| Mass / Mass Flow | `kg`, `kg/s` | `mg/cyc` (UI display only) | `isfinite(m) && m >= 0.0` |
| Time | `s` | `ms`, `us` (UI display only) | `tick_u64` monotonic; `dt_s > 0.0` |
| Electrical | `V`, `A`, `Ohm`, `W` | `mV` (UI display only) | `isfinite(x)` |

**Host Bounds Check (Mandatory on Every Frame)**:
- Check `ab.byteLength >= fixedSize` AND `totalComputedPayloadBytes <= ab.byteLength` BEFORE any `TypedArray` view or ring copy.
- Reject non-finite values (`!Number.isFinite(v)`) before updating `PhysicsPoseMapper` or Three.js transforms; latch `CONTRACT_NAN_REJECT` alert without corrupting scene matrices.

### 3.3 Wrap-Safe Angular & Pose State Interpolation (`0..4*pi`)

To decouple variable display frame rates (`60/120/144 Hz`) from fixed physics ticks (`50 us`) without stroboscopic artifacts or `2*pi`/`4*pi` angle snapping:

1. **Snapshot Pair**: Both WASM (`wasm_get_prev_pose_ptr()`, `wasm_get_curr_pose_ptr()`, `wasm_get_snapshot_times()`) and `SIM5` v2 trailing section `5i` provide `(tick_prev, t_prev_s, state_prev)` and `(tick_curr, t_curr_s, state_curr)`.
2. **Interpolation Parameter**:
   $$\alpha = \text{clamp}\!\left(\frac{t_{\text{render}} - t_{\text{prev}}}{t_{\text{curr}} - t_{\text{prev}}},\; 0.0,\; 1.0\right)$$
   Extrapolation ($\alpha > 1.0$ or $\alpha < 0.0$) is **strictly forbidden**.
3. **Wrap-Safe Angular Interpolation**:
   - Let cycle period $P = 4\pi$ for 4-stroke cylinder/cam-cycle angles (`0..4*pi`), or $P = 2\pi$ for single-revolution shaft angles (`crank`, `balancer`, `turbo`).
   - Given previous wrapped angle $\theta_0 \in [0, P)$ and current wrapped angle $\theta_1 \in [0, P)$:
     $$\Delta\theta_{\text{short}} = \operatorname{mod}\!\left((\theta_1 - \theta_0) + \frac{P}{2},\; P\right) - \frac{P}{2}$$
     (Wait: if $\omega \cdot \Delta t$ is near $\pi$ at extreme high speed/slow frame rate, unwrap using `theta_unwrapped_curr - theta_unwrapped_prev` directly from C99 `CrankState.theta` BEFORE modulo wrapping, guaranteeing zero $P$-aliasing even if multiple revolutions occurred in one `frame_dt`!)
     $$\theta_{\text{interp}}(\alpha) = \operatorname{mod}\!\left(\theta_{\text{prev,unwrapped}} + \alpha \cdot (\theta_{\text{curr,unwrapped}} - \theta_{\text{prev,unwrapped}}),\; P\right)$$
   - Linear scalars (`pistonY`, `rodAngleZ`, `valveInLift`, `valveExLift`, `mountDisp`, `mountRot`) MUST use the **interpolated crank angle $\theta_{\text{interp}}$** or consistent snapshot-pair linear interpolation (`y0 + alpha * (y1 - y0)` when $|\Delta\theta| < 0.1\text{ rad}$, or exact kinematic evaluation at $\theta_{\text{interp}}$ for closure error $< 10^{-12}\text{ m}$ at large $|\Delta\theta|$).

### 3.4 Discrete Event Stream (`SimEvent`)

Trailing section `5j` (and WASM ring `wasm_get_event_ring_ptr()`) emits fixed `32 B` POD events on state transitions only:

```c
typedef enum {
    SIM_EVT_NONE         = 0,
    SIM_EVT_DTC_TRANS    = 1, /* code=dtc_idx, val0=old_st, val1=new_st */
    SIM_EVT_SYNC_TRANS   = 2, /* code=new_sync_mode                     */
    SIM_EVT_KNOCK_ONSET  = 3, /* code=cyl_idx, f0=knock_intensity       */
    SIM_EVT_CFL_SAT      = 4, /* code=pipe_idx                          */
    SIM_EVT_VALVE_FLOAT  = 5, /* code=cyl_idx, f0=omega_rads            */
    SIM_EVT_PTV_CONTACT  = 6, /* code=cyl_idx, f0=clearance_m           */
    SIM_EVT_GASKET_BLOW  = 7, /* f0=leak_area_m2                        */
    SIM_EVT_FAULT_INJECT = 8  /* code=fault_id, f0=value                */
} SimEventType;

typedef struct {
    uint64_t tick_u64;
    uint32_t type;
    int32_t  code;
    double   f0;
    double   f1;
} SimEvent; /* 32 bytes */
```

### 3.5 Consumer Rules for Three.js / WebAudio / Scopes

1. **Three.js / `GlbRigAdapter`**: Reads ONLY `PhysicsPoseMapper` (`configureFromBridge` on `geomChanged`, `updateFromBridge` on `rAF`). MUST NOT modify `HEAPF64` / `HEAPF32`, compute physics integration (no JS spring-damper roll equations), or send `CMD_*` packets from render callbacks.
2. **20 kHz Oscilloscope / 4 kHz Audio**: Consume strictly via monotonic ring indices (`scopeWIdx`, `audioWIdx`) with delta clamping (`MAX_SCOPE_DELTA`, `MAX_AUDIO_DELTA`) and wrap detection (`wIdx < prevWIdx`).
3. **Deterministic Replay Recorder (M8)**: Captures `{engineSpecJsonSha256, seed_u64, initialControls, eventLog: [{tick_u64, cmd_24B}], checkpointHashes: [{tick_u64, sha256}]}` without interfering with physics stepping.

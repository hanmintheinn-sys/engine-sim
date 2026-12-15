# Decision Request DR-004: Timestamped Snapshot Interpolation (`0..4*pi`), Event Stream & `SIM5` v2 / Deterministic Replay

- **Status**: `[APPROVED — Option A (2026-12-15)]`
- **Date**: 2026-12-15
- **Scope**: Layer 1 (Deterministic Replay), Layer 5 (Physics State Interface), Layer 7 (Presentation)
- **Milestones Impacted**: M3, M8

## 1. Problem / Conflict
1. **No Multi-Snapshot Buffering or Wrap-Safe Interpolation**:
   - Both WASM (`src/wasm_bridge.c`) and Native WS `SIM5` v1 (`src/native_ws_server.c:401-665`, `web/ws_bridge.js`) expose only the instantaneous end-of-frame snapshot (`g_pose_f32` / `HEAPF64[OFF_POSE]`).
   - At variable `requestAnimationFrame` display rates (`60/120/144 Hz`) or multi-step frame bursts (`steps = sim_cl_step_host_frame()`), the renderer jumps discretely to the latest physics tick without interpolating `(t_prev, state_prev)` -> `(t_curr, state_curr)`. Naive linear interpolation of wrapped angles (`theta_crank` modulo `4*pi`, `theta_cam` modulo `2*pi`) causes visual wraparound glitches.
2. **Protocol Versioning & Payload Validation Constraints**:
   - `SIM5` v1 (`src/native_ws_server.c:145`) uses a `1936 B` fixed header+blocks plus variable trailing sections `5a..5h`. Note:
     - `native_ws_server.c:432` falls back to `pstride = 10` if out of range, while `POSE_STRIDE = 8`.
     - `web/ws_bridge.js:395` checks `1936 + poseBytes + traceBytes + scopeBytes + audioBytes <= ab.byteLength`, while trailing sections `5e..5h` rely on per-section bounds guards (`ws_bridge.js:484,493,508,528`).
     - No explicit discrete `SimEvent` ring exists for transitions (DTC confirm/clear, knock onset, sync lock/loss, CFL saturation).
3. **No Deterministic Replay Recorder / Playback Engine**:
   - Although C99 stepping is bit-deterministic (`test_5c`, `test_ws_a`, `test_wasm_determinism`), there is no input-command recording (`{tick_u64, cmd_24B}`) or snapshot trace export/playback mechanism (`MISSING`).

## 2. Evidence
- `src/native_ws_server.c:144-178, 401-665` (`SIM5` v1 packer)
- `web/ws_bridge.js:364-549` (`SIM5` v1 parser)
- `web/app.js:3337-3389` (`tick` loop, no snapshot queue or angle interpolation)
- `verification/verify_phase3_5c.py:57-70` (enforces `1936 B` fixed block & `21` CMD opcodes)

## 3. Options Considered
- **Option A — `SIM5` v2 Backward-Compatible Extension + Client Wrap-Safe `0..4*pi` Interpolator + Command-Log Replay**:
  - Keep the `1936 B` prefix intact (or add `SIM5_VERSION = 2` trailing `5i` block) carrying `(tick_prev_u64, t_prev_s, tick_curr_u64, t_curr_s)` + previous/current pose pair (`2 * nCyl * pStride` or lightweight delta) + compact `SimEvent` ring (`tick_u64, type, code, value`), enforced by a single total-packet byte-budget check. Implement a JS Layer 5 `StateBuffer` with wrap-safe shortest-arc angular interpolation over `[0, 4*pi)` (`crank`/`4-stroke cam`) and `[0, 2*pi)`. Implement M8 deterministic replay by recording `{engineProfileSha256, seed_u64, tick_u64, cmd_24B[]}` + periodic state-hash checkpoints.
  - *Trade-offs*: Tiny packet delta (`< 1 KB/frame`), zero dynamic allocation, preserves `verify_phase3_5c.py` compatibility during transition, and produces bit-exact replay files orders of magnitude smaller than raw state dumps.
- **Option B — Stream Full 20 kHz (`50 us`) State History Every Frame**:
  - Send all ~333 intermediate `50 us` poses per `16.6 ms` frame over WebSocket.
  - *Trade-offs*: Bloats WS frame size > `120 KB/frame`, risks exceeding `WS_TX_BUF_CAP` (`131072 B`) for V8/16-cyl engines.
- **Option C — Keep Single-Snapshot Polling Without Interpolation**:
  - *Trade-offs*: Violates Target Architecture v1.1 Layer 5 ("Timestamped Snapshot, Event System, Wrap-Safe State Interpolation") and M3/M8 deliverables.

## 4. Recommended Option
**Option A** — Versioned `SIM5` v2 (`tick_u64`, `sim_time_s`, `dt_s`, `(prev, curr)` pose pair, `SimEvent` stream) + wrap-safe `[0, 4*pi)` Layer 5 interpolator + deterministic input-command replay recorder.

## 5. Lead Architect Sign-Off & Guardrails
- **Approved Option**: Option A (2026-12-15)
- **Binding Guardrails**: Backward-compatible `SIM5` v2 (`tick_u64`, `(prev, curr)` pose, `SimEvent`, single packet byte-budget check) + client `[0, 4*pi)` wrap-safe interpolation + deterministic command-log replay.

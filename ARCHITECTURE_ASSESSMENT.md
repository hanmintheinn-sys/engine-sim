# Engine Simulation Architecture Assessment (M1 - M8)

## Overview
`engine-sim` implements a zero-malloc (`malloc`/`calloc`/`realloc`/`free` forbidden in core/bridge/SIL/sensor/actuator modules) C99 internal combustion engine & ECU closed-loop physics simulator with:
- **Native ARM64 C99 WebSocket Server (`build/engine_ws_server`)** serving static web assets and streaming binary `SIM5` v2 + `HMRP` deterministic replay frames.
- **Emscripten WebAssembly Module (`web/engine_core.mjs` / `web/engine_core.wasm`)** sharing identical C99 physics kernels and state contracts.
- **Browser / Node ES Module Bridge & Viewer (`web/ws_bridge.js`, `web/telemetry_recorder.js`, `web/app.js`, `web/index.html`)** with triple-buffered interpolation, 1D wave & 20 kHz scope visualization, 4 kHz WebAudio synthesis, and deterministic command-log recording/replay.

## Cross-Platform Bit-Identical Determinism (`vendor/musl_libm` + `build/libdetm.a`)
- AArch64 `glibc` `libm` (with AArch64 FMA contraction paths) vs. WASM32 `musl` `libm` previously introduced 1-ULP rounding divergence on transcendental functions (`sin`/`cos`/`tan`/`asin`/`acos`/`atan`/`atan2`/`exp`/`expm1`/`log`/`pow`/`cbrt`/`hypot`/`fmod`/`scalbn`/`tanh`), shifting closed-loop trigger-wheel tooth edges over multi-second runs.
- `vendor/musl_libm/` vendors the MIT-licensed `musl` IEEE-754 double-precision math routines with `__FP_FAST_FMA` disabled (`-fno-fast-math -ffp-contract=off -fexcess-precision=standard`), archived into `build/libdetm.a` and linked ahead of `-lm` on native targets (`Makefile`).
- `sim_cl_compute_digest()` hashes canonical simulation state (clock counters, layout/engine/1D flags, controls, crank & per-cylinder kinematics/combustion/runner state, 6-DOF balance/mount state, socket bus, ECU sync/PID/DTC/freeze-frame state, harness faults, and monotonic `events.total_seq`) into FNV-1a 64-bit and FIPS 180-4 SHA-256 digests without including transient transport-drained queue counts.

## M8: Multi-Rate Synchronization, Telemetry Recorder & Deterministic Replay
- **Parameterized 1D Divider (`core_env_clock.{h,c}`, `sim_orchestrator.c`, `wasm_bridge.c`):** Supports `div_1d` in `[1..64]` on top of the `50 us` (`20 kHz`) base tick (`div_1d = 2` -> `100 us` default; `div_1d = 1` -> `50 us`; `div_1d = 4` -> `200 us`), exposed via `CMD_CL_SET_1D_DIVIDER` (`op = 23`) and `wasm_cl_set_1d_divider`.
- **Command-Log Recorder, Checkpoints & Replay Queue:** Records timestamped 24-byte control/fault/config commands (`CMD_CL_STEP_TICKS` `op = 24`, `CMD_REPLAY_CTRL` `op = 25`, `CMD_REPLAY_LOAD_ENTRIES` `op = 26`, `CMD_REPLAY_SYNC` `op = 27`), captures periodic or on-demand state checkpoints (`SimCheckpoint`), and replays queued commands at exact `tick_u64` boundaries with zero heap allocation.
- **UI & Verification:** `web/telemetry_recorder.js` provides a pre-allocated `TelemetryRingBuffer`, CSV/JSON exporters, `.hmreplay.json` (`hmtech.replay.v1`) schema validation, time-scrubbing, and checkpoint SHA-256 verification wired into `web/ws_bridge.js`, `web/index.html`, and `web/app.js`.

## Verification Status
- `make audit`: Zero-malloc audit (`0` occurrences) and compiler determinism flag check **PASS**.
- `make test_m8_all`: Full M1–M8 regression suite (`P`, `T`, `K`, `E`, `3A`, `4A`, `4B`, `5C`, `Workstream A`, `M1` 26/26 unit tests, `WASM E5` exact bit-identical gate, `Native WS` & parity, `G1-G7` geometry/GLB, `W1-W4` 1D wave, `3B` audio, `M2` spec pipeline, `M3` state purity/contract, `M4-M5` SO(3) registry, `M6` CAD/GLB pipeline, `web/factory` gate, `M7` zero-physics render/audio, and `M8` C99 + 30s / 600,000-tick Native WS -> WASM 30/30 SHA-256 bit-identical replay) **PASS**.

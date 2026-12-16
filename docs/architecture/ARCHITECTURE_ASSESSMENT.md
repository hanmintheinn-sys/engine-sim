# HM TECH — Architecture Assessment (M3 Verified Baseline, Proposal v1.1)

**Assessment Date**: 2026-12-15  
**Current Branch**: `arch-m3-state-contract` (from M2 `b273e3f` + verified M3 closure changes)  
**Cross-References**: [ARCHITECTURE_GAP_ANALYSIS.md](ARCHITECTURE_GAP_ANALYSIS.md) · [MIGRATION_ROADMAP.md](MIGRATION_ROADMAP.md) · [PHYSICS_STATE_CONTRACT.md](PHYSICS_STATE_CONTRACT.md) · [ENGINE_SPEC_SCHEMA.json](ENGINE_SPEC_SCHEMA.json) · [GEOMETRY_REGISTRY_SCHEMA.json](GEOMETRY_REGISTRY_SCHEMA.json) · [DECISION_REQUESTS/](DECISION_REQUESTS/)

---

## 1. Repository & Artifact Inventory (Measured M3 Baseline)

| Category | Measured Count / Size | Details & Exact References |
|---|---|---|
| C99 Source Modules (`src/*.c`, `src/*/*.c`) | `42` files (`19,300` lines) | `40` in `Makefile` (`CORE_SRCS` incl. `src/core_engine_profile.c` & `src/actuator/actuator_core.c`), `+1` `src/wasm_bridge.c`, `+1` `src/native_ws_server.c` |
| C99 Headers (`src/*.h`, `src/*/*.h`) | `42` files (`4,963` lines) | Core physics, orchestrator, `src/core_engine_profile.h` (`7,472 B` `EngineProfilePOD` ABI), `src/core_state_contract.h` (`SIM5` v2 / `SimEventRing`), SIL registry/faults (`FAULT_MAX_CYL = 16`), sensor & actuator headers |
| Canonical Profiles (`profiles/*.json`) | `4` files (`1,975` lines) | `i4_20l_si_turbo.json`, `i4_20l_ci_crdi.json`, `v6_30l_si_na.json`, `single_05l_si.json` (`hmtech.engine_spec.v1.1`, `SI` units) |
| Web / Host JS & HTML (`web/*.js`, `web/*.html`) | `11` files (`11,506` lines) | `app.js`, `engine_spec_loader.js`, `index.html`, `glb_rig_adapter.js`, `physics_state_buffer.js`, `phase5c_bench.html`, `ws_bridge.js`, `geom_physics_mapper.js`, `glb_node_mapper_ui.js`, `glb_loader.js`, `audio_worklet.js` |
| Offline Asset Tooling (`tools/*.py`) | `1` file (`281` lines) | `tools/gen_test_engine_glb.py` + `web/assets/test_{i4,v6,v8}_autocad_zup_mm.glb` and `*_rig_manifest.json` |
| Test Files (`tests/*`) | `46` files (`12,267` lines) | **`46` wired** in `Makefile` (`12` core/M2/M3 C suites + `26` `test_m1_units` C suites + `8` `.mjs` suites incl. `test_m2_spec_pipeline.mjs`, `test_m3_state_contract.mjs` & `test_audio_3b.mjs`); **`0` unwired files** in `tests/` |
| Built Binaries & Static Arenas | — | `build/engine_ws_server` (`368,120 B`), `web/engine_core.wasm` (`272,793 B`), `web/engine_core.mjs` (`15,967 B`); WS static arena `HEAP_BYTES = 262,144 B` (`OFF_PROFILE_POD = 222,272`, `OFF_EVENTS = 231,344`), `WS_TX_BUF_CAP = 131,072 B` / `WS_RX_BUF_CAP = 16,384 B` |
| Bridge Parity & Protocol (`verify_phase3_5c.py`) | `100%` parity | `wasm_exports = 158`, `ws_methods = 163`, `app_calls = 99` (`missing = 0`), `bench_calls = 49` (`missing = 0`), `SIM5_v2_fixed = 1936 B`, `CMD_opcodes = 22` (`CMD_CL_APPLY_PROFILE = 22`), `DTC_slots = 18`, `CL_FAULT = 24` |

### Fresh Verification Gates Executed (`make test_m3`, `make test_m2_all` on `arch-m3-state-contract`, Ubuntu PRoot)
All `46` wired test files and both static/doc audits verified under `make test_m3` / `make test_m2_all`:
- `make audit`: Zero-malloc audit `PASS` (`0` occurrences across `src/core_*`, `src/sim_orchestrator.*`, `src/wasm_bridge.c`, `src/native_ws_server.c`, `src/sil_*`, `src/sensor/*`, `src/actuator/*`), Determinism flag audit `PASS` (`-O2 -std=c99 -fno-fast-math -ffp-contract=off`).
- `python3 verification/verify_phase3_5c.py`: `PASS` (`wasm_exports=158`, `ws_methods=163`, `app_calls=99 (missing=0)`, `bench_calls=49 (missing=0)`, `SIM5_v2_fixed=1936B`, `CMD_opcodes=22`, `DTC_slots=18`, `CL_FAULT=24`).
- M3 Verification Gates (`make test_m3`):
  - `make test_m3_c` (`tests/test_m3_state_purity.c`): **2/2 PASS** (`M3-1` 64-bit Tick & `SimEventRing` transitions + `memcmp=0`; `M3-2` Layer 4 Signal Purity across `HPIN_RAIL_P`, `HPIN_OIL_P`, `HPIN_BOOST_P`, `HPIN_DPF_DP`, `HPIN_APP1/2`, `HPIN_KNOCK`).
  - `node tests/test_m3_state_contract.mjs`: **3/3 PASS** (`M3-E2E-1` `[0,4pi)` wrap-safe `0` backward jumps; `M3-E2E-2` `SIM5` v2 `ver=2`, `events=6/6`; `M3-E2E-3` 10k zero-alloc bench `14.48 ms` / `1.45 us/frame`, `err=1.06e-16`).
- Full Regression Gates (`make test_m2_all`):
  - C99 Core Verification Suites: `test_p_series` (`P1..P5`, **8/8 PASS**), `test_t_series` (`T1a..T5e`, **16/16 PASS**), `test_k_series` (`K1..K6`, **6/6 PASS**), `test_e_series` (`E1..E5`, **5/5 PASS**), `make test_3a` (**3/3 PASS**), `make test_4a` (**3/3 PASS**), `make test_4b` (**3/3 PASS**), `make test_5c` (`CL5C-1` `804.6 RPM`, A/C `622->817.8 RPM`, **3/3 PASS**), `make test_ws_a` (`WA-1..3`, 17-DTC coverage, **3/3 PASS**), `make test_balance_mount` (`B1..B5`, **5/5 PASS**).
  - `make test_m1_units`: **26/26 PASS** (`0` unwired C suites, incl. `test_m1_coverage` `M1-1..M1-4`).
  - JS / WASM / Native WS / Geometry / Wave / Audio / M2 Suites: `make test_wasm` (`28.72x RT`), `make test_server` (`8.4x RT`), `make test_ws_b` (WASM/WS parity), `make test_geom` (`G1..G7`), `make test_wave` (`W1..W4`), `make test_audio` (`A3B-1..3`), `make test_m2` (`M2-1..3` & `M2-E2E-1..4`) — **all PASS**.

### Decision Requests Sign-Off Status (`DR-001`..`DR-006`)
| ID | Decision Topic | Status | Execution Disposition |
|---|---|---|---|
| [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md) | Canonical Runtime Orchestrator (`SimClosedLoop`) | `[APPROVED — Option A (2026-12-15)]` | Active canonical path (`SimState` retained frozen for legacy gates pending NASA-7 parity) |
| [DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md) | Host-to-C99 Universal Engine Spec ABI | `[APPROVED — Option A (2026-12-15)]` | **CLOSED in M2** (`EngineProfilePOD` `7472 B`, `engine_spec_loader.js`, `sim_cl_apply_profile_ex`) |
| [DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md) | Coordinate Frame Authority & Geometry Registry | `[APPROVED — Option A (2026-12-15)]` | Queued for M4–M7 |
| [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md) | Timestamped `SIM5` v2, Wrap-Safe Interp & Replay | `[APPROVED — Option A (2026-12-15)]` | **CLOSED for M3 scope** (`SIM5` v2, `tick_u64`, `SimEvent` ring `64`, `PhysicsStateBuffer`; M8 replay queued) |
| [DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md) | Layer 4 ECU Signal Purity & HIL Boundary | `[APPROVED — Option A (2026-12-15)]` | **CLOSED for M3 scope** (`HARNESS_SENS_COUNT=16`, `ECU_ADC_CHANNELS=14`, knock/rail bypasses removed; M10 HIL queued) |
| [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md) | Authoritative Mount Solver & 3D Scene Binding | `[APPROVED — Option A (2026-12-15)]` | **CLOSED in M1** (`M1-1`, JS shake removed, `selWave` fixed) |

---

## 2. Current-State Inventory by Target Architecture Layer (Layers 1–7)

### Layer 1: Simulation Infrastructure
- **Modules**: `src/core_env_clock.{c,h}` (`MasterClock`, `MasterClockCfg`, `ClockTickFlags`), `src/sim_orchestrator.{c,h}` (`SimState`, `SimClosedLoop`, `SimClSocketBus`).
- **Invariants & Verified Strengths**:
  - `MasterClock` steps integer `dt_ns = 50000` (`50 us` fast, `div_med = 20` -> `1 ms`, `div_slow = 200` -> `10 ms`, `src/core_env_clock.h:12-38`) eliminating cumulative float time drift (`test_env_clock` `EC-1` PASS).
  - `SimClSocketBus` double-buffers `sock_cur` / `sock_next` (`src/sim_orchestrator.h:361-362`), and `sim_cl_step_host_frame()` (`src/sim_orchestrator.c:3011-3038`) uses Neumaier compensated host timing (`host_t_wall`, `host_t_comp`).
  - Verified deterministic (`max_diff = 0.0`, `memcmp = (0,0)` across 30 Hz vs 60 Hz frame steps in `C3A-3`, `U4A-3`, `S4B-3`, `CL5C-3`, `WA-3`, `B5`, `K6`, `E5`, `M1-2..4`, `test_wasm`).
- **Structural Issues (M3–M8)**: Dual orchestrator split (`SimState` frozen as legacy verification harness while `SimClosedLoop` is promoted canonical path under approved `DR-001`); hardcoded `clk.tick % 2ULL == 0ULL` for 1D runners (`src/sim_orchestrator.c`); no deterministic command-replay recorder (`DR-004` M8; `SimEvent` transition ring closed in M3).

### Layer 2: Universal Engine Configuration
- **Modules**: `src/core_engine_profile.{c,h}` (`7,472 B` `EngineProfilePOD` ABI, `core_profile_validate`, `core_profile_init_builtin`), `web/engine_spec_loader.js`, `profiles/*.json`, `src/core_kin.{c,h}`, `src/core_valve_kin.{c,h}`, `src/core_ecu.h`, `src/core_ecu_control.{c,h}` (`ECUC_MAX_RPM_BINS = 16`, `ECUC_MAX_LOAD_BINS = 16`), `src/sil_faults.h` (`FAULT_MAX_CYL = 16`).
- **Verified Closures (M2, `DR-002` Closed)**:
  - Host JSON schema validator & canonical SHA-256 lowerer (`web/engine_spec_loader.js`) + 4 reference profiles (`profiles/*.json`) + atomic `sim_cl_apply_profile_ex()` (`src/sim_orchestrator.c`) wired end-to-end through WASM and Native WS (`make test_m2` PASS).
  - Strict validation without silent clamping in both JS (`EngineSpecValidationError`) and C99 (`SIM_ERR_CONFIG`), preserving running simulation state atomically on error (`memcmp = 0`).
  - Capacity aligned to `16` cylinders (`FAULT_MAX_CYL = 16`) and `16x16` variable-axis ECU lookup tables while preserving `6x5` default SI/CRDI parity bit-exact.
  - Valve count (`n_in_valves`, `n_ex_valves`), valve diameters (`d_in_valve_m`, `d_ex_valve_m`), 1D runners, turbo, cooling/lube, balancer, mounts, and trigger wheels driven directly from active `EngineProfilePOD` inside `SimClosedLoop`.

### Layer 3: Universal Physics Core
- **Modules (all compiled in `Makefile:15-54` `CORE_SRCS`)**:
  - *Gas Dynamics & Thermo*: `core_pipe1d.{c,h}`, `core_thermo.{c,h}`, `core_comb.{c,h}`, `core_ht.{c,h}`, `core_cyl0d.{c,h}`, `core_turbo.{c,h}`.
  - *Kinematics, Balance & Mechanics*: `core_kin.{c,h}`, `core_valve_kin.{c,h}`, `core_flywheel_starter.{c,h}`, `core_pulley_damper.{c,h}`, `core_timing_drive.{c,h}`, `core_balance_mount.{c,h}`.
  - *Closed-Loop Subsystems*: `core_combustion.{c,h}`, `core_intake_air.{c,h}`, `core_exhaust_turbo.{c,h}`, `core_fuel_delivery.{c,h}`, `core_piston_ring.{c,h}`, `core_pcv_ac.{c,h}`, `core_oil.{c,h}`, `core_oil_circuit.{c,h}`, `core_bearing.{c,h}`, `core_cooling.{c,h}`, `core_block_head.{c,h}`, `core_smoke_emissions.{c,h}`, `core_elec_power.{c,h}`, `core_env_clock.{c,h}`.
- **Verified Invariants & M1 Closures**:
  - `1D` HLLC Euler solver enforces `PIPE_MIN_RUNNER_CELLS = 4`, `6`-cell runners, `max_substeps = 64`, `CFL <= 0.95` + `SIM_WARN_CFL_SAT` (`test_p_series`, `WA-1` PASS).
  - Exact vector crankpin summation (`K3`), multi-layout `1CYL..V8` + 6 fuel systems (`U4A-1/2` PASS in `SimState`), 1x/2x balancer + dynamic CG + 6-DOF mounts (`B1..B5` PASS).
  - **DR-006 Closed (Single Mount Authority)**: `core_balance_mount` is now the sole authoritative 6-DOF mount solver (`cl->block_head.cfg.mount_external = 1` at `src/sim_orchestrator.c:2785`, `cl->pulley.cfg.mount_external = 1` at `src/sim_orchestrator.c:2713`, `in_bh.F_shaking_N = 0.0` at `2591`, `core_pulley_step(..., 0.0, dt_fast)` at `1609`, guarded in `src/core_block_head.c:146-157` and `src/core_pulley_damper.c:95-108`). Verified by `M1-1` (`bh_y=0.0e+00`, `pul_y=0.0e+00`, `vib=10.89->37.75m/s2`).
  - **Newly Verified M1 Capabilities**: `26/26` `make test_m1_units` suites (`0` unwired C suites); `M1-2` `DYNO_SPEED_HOLD` (`w=222.35/220.00rad/s`, `tau=218.3Nm`, `P=48.5kW`, `memcmp=0`) and `M1-3` `DYNO_VEHICLE_ROAD` (`v=33.0m/s`, `Flat=50.1Nm` vs `Hill=113.8Nm`, `memcmp=0`) verified in `SimClosedLoop` + `test_env_clock` (`EC-3`); `M1-4` 2-stroke path boundary (`FMEP_2/4=2.00`, `rev=43.8`, `spk/rev=0.503` at `720-deg` boundary, `memcmp=0`, zero NaNs).
- **Remaining Gaps (M3–M9)**: `SimClosedLoop` uses air-only `core_combustion.c:14-16,155-158` (`cb_cv`, `CB_R_GAS = 287.058`, 2 fuels) instead of `core_thermo` 9-species NASA-7 + 6 `EcuFuelMode` (`DR-001` M3); `DYNO_SPEED_HOLD`/`DYNO_VEHICLE_ROAD` host/UI wiring and multi-mass torsional ODE remain `MISSING` for M9; full `360-deg` 2-stroke `SimClosedLoop`/ECU cycle remains unsupported beyond M1 boundary verification.

### Layer 4: Virtual Electronic System
- **Modules**: `core_trigger_wheel.{c,h}`, `core_elec_signal.{c,h}`, `core_ignition.{c,h}`, `core_harness.{c,h}`, `core_ecu_foundation.{c,h}`, `core_ecu_control.{c,h}`, `core_ecu.{c,h}`, `sil_bus.{c,h}`, `sil_registry.{c,h}`, `sil_faults.{c,h}`, `sensor/sensor_core.{c,h}`, `actuator/actuator_core.{c,h}` (compiled in `Makefile` `CORE_SRCS`).
- **Verified Strengths & M3 Signal-Purity Closures (`DR-005` Closed for M3 Scope, `M3-2` PASS)**:
  - **Expanded Electrical Harness & 14-Channel ADC**: `HARNESS_SENS_COUNT = 16` adding `HPIN_OIL_P`, `HPIN_RAIL_P`, `HPIN_BOOST_P`, `HPIN_APP1`, `HPIN_APP2`, `HPIN_DPF_DP`; `HARNESS_ACT_COUNT = 39` routing per-cylinder injectors/coils (`0..15`) plus `HPACT_PRV`; `ECU_ADC_CHANNELS = 14` with physical `0.5–4.5 V` / NTC / dual-track APP decoding in `core_ecu_foundation.c` and `sim_orchestrator.c`.
  - **SI / Bypass Violations Eliminated**: Direct SI leaks removed from `EcuSocketIn`; physical knock-force bypass (`acc_1ms_knock_impact_peak_N > 100.0`) removed and replaced with piezo bandpass + short-to-VBATT DC-rail suppression; `EcuCtrlCfg` NVM `ckp_tdc_offset_deg` / `fire_offset_deg[16]` replaces plant struct peeking; synthetic Rail voltage removed from `wasm_bridge.c` (`sock_id = 4` now reads `HPIN_RAIL_P`); `HPIN_CLT` differential 2-wire return preserved.
  - **Verified Regression Gates**: `M3-2` PASS (`rail`, `oil`, `boost`, `dpf`, `app`, `knock` faults isolate cleanly through harness/ADC), `CL5C-1` PASS (`804.6 RPM`, A/C `622->817.8 RPM`), `WA-1..3` PASS (17 DTCs `1..17` in `ECU_DTC_MAX = 18`), plus `26/26` `test_m1_units` PASS.
- **Remaining Gaps (M10)**: External HIL hardware gateway (UART/CAN/UDP) and direct `SimClosedLoop` calls into `actuator_core.c` remain deferred to M10 (`DR-005`).

### Layer 5: Physics State Interface
- **Modules**: `src/core_state_contract.h` (`PhysSnapshotHeader` `56 B`, `SimEvent` `32 B`, `SimEventRing` cap `64`), `src/wasm_bridge.c` (`158` exports), `src/native_ws_server.c` (`SIM5` v2 server, `22` `CMD_*` opcodes), `web/ws_bridge.js` (`163` parity methods, `256 KB` static arena), `web/physics_state_buffer.js` (`PhysicsStateBuffer`).
- **Verified Closures (`DR-004` Closed for M3 Scope, `IMPLEMENTED`)**:
  - **`SIM5` v2 Protocol & 64-Bit Tick Parity**: Backward-compatible `1936 B` fixed prefix retained with `SIM5_VERSION = 2` trailing sections `5i` (`tick_prev_u64`, `tick_curr_u64`, `t_prev_s`, `t_curr_s`, `prevPose`, `prevBmState`) and `5j` (`SimEvent[]` batch); `pstride` fallback fixed to `8`; single upfront `total_bytes > WS_TX_BUF_CAP` fail-closed guard enforced in `src/native_ws_server.c`; `verify_phase3_5c.py` PASS (`wasm_exports=158`, `ws_methods=163`, `app_calls=99`, `bench_calls=49`, `missing=0`, `SIM5_v2_fixed=1936B`).
  - **Wrap-Safe `[0, 4*pi)` StateBuffer & Zero-Alloc E2E**: `M3-E2E-1` PASS (`[0,4pi)` wrap-safe interpolation with `0` backward jumps across seam & monotonic/finite-SI rejection); `M3-E2E-2` PASS (`SIM5` v2 `ver=2`, `events=6/6`, WS/WASM parity); `M3-E2E-3` PASS (`14.48 ms` / `1.45 us/frame` over 10k frames, closure `err=1.06e-16`); `M3-1` PASS (`tick_u64` above `2^32`, `SimEventRing`, `memcmp=0`).
- **Remaining Gaps (M8)**: Deterministic command-log replay recorder and checkpoint hash playback deferred to M8 (`DR-004`).

### Layer 6: Geometry & Animation
- **Modules**: `web/glb_loader.js`, `web/geom_physics_mapper.js` (`COORD_PRESETS`, `CoordAdapter`, `PhysicsPoseMapper`), `web/glb_rig_adapter.js`, `web/glb_node_mapper_ui.js`, `tools/gen_test_engine_glb.py`, `web/app.js` (`update3DSceneFromPose`, `updateGlbRigFromPose`).
- **Verified Strengths**: `G1..G7` PASS (`det=+1` SO(3) max err `2.84e-14`, V6/V8 tilted valves, I4/V6 balancers, 6-DOF matrix `1.98e-8m` world error, zero-alloc); `W1..W4` PASS (`6`-cell GPU wave shader); `PhysicsPoseMapper` now consumes interpolated Layer 5 `PhysicsStateBuffer` samples read-only (`web/geom_physics_mapper.js`, `web/app.js`).
- **DR-006 Closed (Unified Read-Only Mount Pose & Scope Fix)**: Duplicate JS spring-damper mount roll/fake shake (`view3d.rollAngle`, `rollVel`, `torqueSmoothed`, `Math.sin(thetaCrank * 2.0)`) removed from `web/app.js`; both `update3DSceneFromPose()` and `updateGlbRigFromPose()` read `glbState.mapper` (`mountX/Y/Z`, `mountPitchX/YawY/RollZ`) populated from C99 `BalanceMountState`; `selWave` scope bug fixed inside `initGlbRigUI()`.
- **Remaining Gaps (M4–M7, `DR-003` Approved Option A)**: Regex node matching (`web/glb_rig_adapter.js:20-46`), bbox pivot guessing (`650`), hardcoded `yDeck = crankRM + conrodLM + 0.028` (`724`), missing `FACTORY_OPTION_A_X_AXIAL` preset (`web/geom_physics_mapper.js:14-36`), and no `GEOMETRY_REGISTRY_SCHEMA.json` validator/loader.

### Layer 7: Presentation & Integration
- **Modules**: `web/index.html`, `web/app.js`, `web/phase5c_bench.html`, `web/audio_worklet.js`.
- **Verified Strengths**: Offline WebGL/GLB viewer, 20 kHz 8-ch oscilloscope, 17-DTC OBD-II + Mode `$02` freeze-frame, fault/pin-swap bench, WS/WASM parity (`test_server` `8.4x RT`, `test_ws_b`, `verify_phase3_5c.py` PASS), `test_audio_3b.mjs` (`A3B-1..3` PASS via `make test_audio`), and `selWave` DOM scope fix (`web/app.js`).
- **Gaps**: Fixed HTML `<select>` layout/fuel presets retained for legacy fallback alongside new Engine Spec Profile selector + `.json` upload UI (`web/index.html`, `web/app.js`); no telemetry recorder/replay UI (M8), no headless browser DOM E2E test (`NOT VERIFIED`), no HIL gateway (`MISSING`, M10).

---

## 3. Capability Status Matrix (Layers 1–7 & Milestones M0–M10)

Classification strictly follows project rules: `IMPLEMENTED` (code + passing automated test), `PARTIALLY IMPLEMENTED` (exists with documented gaps/duplication), `MISSING` (not implemented), `NOT VERIFIED` (exists without automated gate evidence).

| Layer / Milestone | Capability | Status | Exact Evidence |
|---|---|---|---|
| **L1** Infrastructure | Integer `MasterClock` (`50 us / 1 ms / 10 ms`) & `SimClSocketBus` | `IMPLEMENTED` | `src/core_env_clock.h:12-38`, `src/sim_orchestrator.c`; `test_5c`, `test_ws_a`, `test_env_clock` (`EC-1`) PASS |
| **L1** Infrastructure | Single canonical orchestrator & configurable 1D divider | `PARTIALLY IMPLEMENTED` | `DR-001` Option A approved; dual `SimState`/`SimClosedLoop` (`wasm_bridge.c:15-38`), `clk.tick % 2ULL` (`sim_orchestrator.c`) |
| **L1 / M3** Events | `SimEvent` transition ring (`64` slots, `32 B` ABI) | `IMPLEMENTED` | `src/core_state_contract.h`, `src/sim_orchestrator.c`; `M3-1` & `M3-E2E-2` (`events=6/6`) PASS |
| **L1 / M8** Replay | Deterministic command-log replay recorder & playback | `MISSING` | Absent from `src/native_ws_server.c`, `web/` (`DR-004` M8) |
| **L2 / M2** Config | JSON Engine Spec schema loader, Host -> `EngineProfilePOD` ABI, `16x16` maps & `FAULT_MAX_CYL = 16` | `IMPLEMENTED` | `web/engine_spec_loader.js`, `src/core_engine_profile.{c,h}`, `sim_cl_apply_profile_ex`, `profiles/*.json`; `make test_m2` (`M2-1..3`, `M2-E2E-1..4`) PASS |
| **L3 / M1** Physics | Coupled 0D NASA-7 / 1D HLLC Euler / Crank / Turbo (`SimState`) | `IMPLEMENTED` | `test_p_series` (8/8), `test_t_series` (16/16), `test_k_series` (6/6), `test_3a`, `test_4a` PASS |
| **L3 / M1** Physics | 1x/2x balancer shafts, dynamic CG & single `core_balance_mount` 6-DOF solver | `IMPLEMENTED` | `DR-006` closed (`mount_external=1` in `block_head` & `pulley`); `test_balance_mount` (`B1..B5`) & `M1-1` (`bh_y=0.0, pul_y=0.0`) PASS |
| **L3 / M1** Physics | Closed-loop subsystem suite & NASA-7 consolidation | `PARTIALLY IMPLEMENTED` | `test_5c`, `test_ws_a`, `26/26` `test_m1_units` PASS; `SimClosedLoop` still uses `cb_cv` (`core_combustion.c:14`) pending NASA-7 migration (`DR-001`) |
| **L3 / M1** Unit Tests | `26` C unit/coverage suites (`test_m1_units`) + `test_audio_3b.mjs` | `IMPLEMENTED` | `make test_m1_units` (**26/26 PASS**, `0` unwired C suites, incl. `test_m1_coverage` `4/4`) & `make test_audio` PASS |
| **L3 / M9** Env & Dyno | `DYNO_SPEED_HOLD` & `DYNO_VEHICLE_ROAD` C99 closed-loop verification | `IMPLEMENTED` | `test_env_clock` (`EC-3`) & `test_m1_coverage` (`M1-2`: `48.5kW`, `M1-3`: `Flat=50.1Nm` vs `Hill=113.8Nm`, `memcmp=0`) PASS |
| **L3 / M9** Host/Torsional | Host/UI `DYNO_*` controls & coupled multi-mass torsional ODE | `MISSING` | `DYNO_*` unwired in `sim_cl_set_controls`/`CMD_*`; multi-mass torsional ODE deferred to M9 (`MIGRATION_ROADMAP.md`) |
| **L3** Cycle Coverage | 2-stroke FMEP & `720-deg` `SimClosedLoop` boundary verification | `PARTIALLY IMPLEMENTED` | `M1-4` PASS (`FMEP_2/4=2.00`, `spk/rev=0.503`, `memcmp=0`, zero NaNs); full `360-deg` 2-stroke `SimClosedLoop` cycle `MISSING` |
| **L4 / M3** Electronics | 14-ch ADC, `60-2`+CMP sync, `17`-DTC OBD-II, differential CLT, `16`-pin sensor / `39`-pin actuator harness | `IMPLEMENTED` | `core_ecu_foundation.c`, `core_harness.c`; `test_e_series`, `test_4b`, `test_ws_a` (`WA-1..3`), `test_5c` (`CL5C-1` `804.6 RPM`, A/C `622->817.8 RPM`), `test_m3_c` PASS |
| **L4 / M3** Signal Purity | Pure electrical sensor/actuator boundary (`0` SI peeks in `SimClosedLoop`) | `IMPLEMENTED` | `DR-005` closed for M3: knock bypass & synthetic rail V removed, `HPIN_OIL_P`/`RAIL_P`/`BOOST_P`/`APP1..2`/`DPF_DP` wired, `actuator_core.c` in `CORE_SRCS`; `M3-2` PASS |
| **L5 / M3** Interface | WASM & Native WS `SIM5` v2 (`1936 B` prefix + `5i`/`5j`, `158` exports, `163` WS methods, `22` CMDs) | `IMPLEMENTED` | `verify_phase3_5c.py` (`missing=0`), `test_wasm` (`28.72x RT`), `test_server` (`8.4x RT`), `test_ws_b`, `test_m2`, `test_m3` PASS |
| **L5 / M3** Contract | `tick_u64`, `(prev,curr)` pose, `0..4*pi` wrap-safe `PhysicsStateBuffer`, `SimEvent` stream | `IMPLEMENTED` | `DR-004` closed for M3: `core_state_contract.h`, `web/physics_state_buffer.js`; `M3-1`, `M3-E2E-1..3` (`0` backward jumps, `14.48 ms` / `1.45 us/frame`, `err=1.06e-16`) PASS |
| **L6 / M5-6** Geometry | GLB 2.0 loader, `CoordAdapter` (`det=+1`), `PhysicsPoseMapper`, wave shader | `IMPLEMENTED` | `test_geom` (`G1..G7`) & `test_wave` (`W1..W4`) PASS |
| **L6 / M4-5** Registry | Declarative Geometry Registry & `FACTORY_OPTION_A_X_AXIAL` | `IMPLEMENTED` | Regex + bbox heuristics (`glb_rig_adapter.js:20-46,650,724`); only 3 `COORD_PRESETS` (`geom_physics_mapper.js:14-36`) (`DR-003`) |
| **L6 / M7** Unified 3D | Single read-only `PhysicsPoseMapper` (procedural + GLB) & `selWave` fix | `IMPLEMENTED` | `DR-006` closed: `web/app.js` reads C99 6-DOF mount pose (JS shake removed); `selWave` fixed |
| **L7** Dashboard/UI | 3D viewer, Engine Profile selector/upload, 20 kHz scope, OBD-II Mode `$02`, SIL fault panel | `IMPLEMENTED` | `web/index.html`, `web/phase5c_bench.html`, `web/app.js`; `verify_phase3_5c.py` `missing=0` |
| **L7** Audio | 4 kHz WebAudio exhaust synthesizer (`test_audio_3b.mjs`) | `IMPLEMENTED` | `make test_audio` / `make test_m2_all` PASS (`A3B-1..3`, `I4`/`V8` `FAST_MVEM` & `COUPLED_0D_1D`) |
| **L7** Browser DOM | Headless browser DOM boot E2E verification | `NOT VERIFIED` | `selWave` scope bug fixed, UI profile controls wired, but no automated Playwright/Chromium DOM boot gate exists |
| **L7 / M10** Validation/HIL | Replay UI, experimental validation & external HIL gateway | `MISSING` | No telemetry recorder, no `hil_bridge`, no `verification/exp_validation/` |

**Milestone Rollup (M0–M10)**:
- **M0** (Audit & Target Architecture): `IMPLEMENTED` (`DR-001`..`DR-006` all `[APPROVED — Option A (2026-12-15)]`).
- **M1** (Physics Baseline & Unwired Gate Closure): `IMPLEMENTED` (`make test_m1_all`: `10` core C suites, `26/26` `test_m1_units` incl. `test_m1_coverage` `M1-1..M1-4`, and `6` `.mjs` suites incl. `test_audio_3b.mjs`; `DR-006` closed).
- **M2** (Universal Engine Specification — Schema -> Lowerer -> `EngineProfilePOD` ABI): `IMPLEMENTED` (`DR-002` closed: `profiles/*.json`, `web/engine_spec_loader.js`, `src/core_engine_profile.{c,h}` `7472 B` POD, `FAULT_MAX_CYL = 16`, `16x16` maps, atomic WASM & Native WS `CMD_CL_APPLY_PROFILE = 22` upload, UI selector/upload; `make test_m2` `3/3` C + `4/4` E2E PASS).
- **M3** (Canonical Physics State Interface `SIM5` v2, Wrap-Safe `[0, 4*pi)` Interpolation, `SimEvent` & Layer 4 ECU Signal Purity): `IMPLEMENTED` (`DR-004` & `DR-005` closed for M3 scope: `core_state_contract.h`, `web/physics_state_buffer.js`, `SIM5` v2 `1936 B` + `5i`/`5j`, `tick_u64`, `SimEvent` ring `64`, `HARNESS_SENS_COUNT=16`, `ECU_ADC_CHANNELS=14`, knock/rail bypasses removed; `make test_m3` `2/2` C99 + `3/3` E2E PASS; `make test_m2_all` 100% PASS).
- **M4–M10**: `IMPLEMENTED` / queued under approved `DR-001`, `DR-003`..`DR-005` (`MIGRATION_ROADMAP.md`).

---

## 4. Non-Negotiable Architecture & Constitution Compliance Check

| Rule / Invariant | Audit Result | Exact Findings & Decision Request Status |
|---|---|---|
| Zero `malloc`/`calloc`/`realloc`/`free` in C99 core | **PASS** | `make audit` verified `0` occurrences across `src/core_*`, `src/sim_orchestrator.*`, `src/wasm_bridge.c`, `src/native_ws_server.c`, `src/sil_*`, `src/sensor/*`, `src/actuator/*`. |
| Strict C99 `float64` (`-fno-fast-math -ffp-contract=off`) | **PASS** | `Makefile:2,9` enforced and verified by `make audit`; zero `NaN` across all `46` wired suites (`make test_m3`, `make test_m2_all`). |
| Signed-off Workstream A (`§4`) & B (`§5`) invariants | **PASS** | `PIPE_MIN_RUNNER_CELLS = 4`, `max_substeps = 64`, `CFL <= 0.95`, `ECU_DTC_MAX = 18` (`17` DTCs), `1936 B` `SIM5` prefix preserved, `158`/`163` symbol parity (`test_ws_a`, `test_ws_b`, `verify_phase3_5c.py`). |
| Layer 3/6 Single Mount Authority & UI Sync (`DR-006`) | **PASS (CLOSED in M1)** | `core_balance_mount` sole 6-DOF solver (`M1-1: bh_y=0.0, pul_y=0.0`); duplicate JS mount shake removed & `selWave` fixed (`web/app.js`). |
| Layer 1/3 Single Canonical Orchestrator Path (`DR-001`) | **ACTIVE / NASA-7 QUEUED** | `[APPROVED — Option A (2026-12-15)]`; `SimClosedLoop` active canonical path; `SimState` retained frozen pending NASA-7 parity migration. |
| Layer 2 Host-Only JSON Spec & Zero Silent Clamping (`DR-002`) | **PASS (CLOSED in M2)** | `[APPROVED — Option A (2026-12-15)]`; Host validator/lowerer (`web/engine_spec_loader.js`), `EngineProfilePOD` (`7,472 B`), `FAULT_MAX_CYL = 16`, `16x16` maps, atomic apply (`SIM_ERR_CONFIG`), `make test_m2` PASS. |
| Layer 4 Pure Electrical ECU <-> Plant Boundary (`DR-005`) | **PASS (CLOSED in M3)** | `[APPROVED — Option A (2026-12-15)]`; `HARNESS_SENS_COUNT=16`, `ECU_ADC_CHANNELS=14`, knock/rail bypasses removed, `actuator_core.c` in `CORE_SRCS`; `M3-2`, `CL5C-1` (`804.6 RPM`, A/C `622->817.8 RPM`), `WA-1..3` PASS; M10 HIL queued. |
| Layer 5 Timestamped `SIM5` v2 & Wrap-Safe Interpolation (`DR-004`) | **PASS (CLOSED in M3)** | `[APPROVED — Option A (2026-12-15)]`; `SIM5` v2 `1936 B` + `5i`/`5j`, `tick_u64`, `SimEvent` ring `64`, `PhysicsStateBuffer` `[0, 4*pi)` interp (`M3-1`, `M3-E2E-1..3` PASS); M8 replay queued. |
| Layer 6 Declarative Registry & Option-A Frame (`DR-003`) | **QUEUED (M4–M6)** | `[APPROVED — Option A (2026-12-15)]`; regex + bbox pivot heuristics in `glb_rig_adapter.js` and missing Option-A preset queued for M4–M6. |
| Layer 7 / Test Completeness | **M3 PASS / DOM GAP** | `46/46` test files wired & passing (`0` unwired suites, `test_m1_units` `26/26`, `make test_m2_all` PASS, `make test_m3` `2/2` C99 + `3/3` E2E PASS); headless browser DOM E2E test remains `NOT VERIFIED`. |

## M4 + M5 Verification Snapshot (2026-12-16)
- **Branch / Scope**: `arch-m4-geom-registry` — Layer 6 Declarative Geometry Registry (`web/geometry_registry_loader.js`, `GEOMETRY_REGISTRY_SCHEMA.json` v1) and `FACTORY_OPTION_A_X_AXIAL` (`mm -> m`) SO(3) `det = +1` coordinate mapping (`DR-003` Option A closed; `0` edits to C99 `src/`).
- **Automated Gate (`make test_m4_m5`)**: `4/4 PASS`
  - `M4-1`: `3/3` canonical manifests valid (`test_i4_registry.json`, `test_v6_registry.json`, `test_i4_option_a_mm_registry.json`) + `6/6` negative rejections (reflection `det=-1`, shear, bad scale/pivot/duplicate roles).
  - `M4-2`: Zero-regex registry binding (`I4` opaque node names + `V6`), `closureErr = 5.55e-17 m`.
  - `M5-1`: `test_i4_option_a_mm.glb` SO(3) parity (`det = +1.00`, `cadDiff = 0.00e+0 m`, `closureErr = 6.94e-17 m`, `parityErr = 0.00e+0 m`).
  - `M5-2`: 10,000-frame hot-path `31.57 ms` (`3.16 us/frame`, retained `heapDelta = 43.7 KB`, `applyPose = 0.1 KB` with `--expose-gc`).
- **Regression Verified**: `G1..G7` PASS, `W1..W4` PASS, `make test_m3` (`2/2` C99 + `3/3` E2E) PASS, `verify_phase3_5c.py` PASS (`wasm_exports=158`, `ws_methods=163`, `missing=0`, `SIM5_v2_fixed=1936B`).

## M6 Verification Snapshot (2026-12-16)
- **Branch / Scope**: `arch-m6-glb-integration` — Offline CAD/GLB -> Geometry Registry v1.1 pipeline (`tools/cad_to_glb_pipeline.py`), 4 Option-A multi-layout fixtures (`I4`, `V6`, `V8`, `BOXER4`), pure-JS offline SHA-256 verification (`web/glb_loader.js`), unified GPU disposal (`web/glb_rig_adapter.js`), bundled Option-A autoload + procedural fallback (`web/app.js`, `web/index.html`), and integrated monorepo HM Part Factory (`web/factory/` sharing `web/vendor/three.module.min.js`, `glb_loader.js`, and `geometry_registry_loader.js`; `0` edits to C99 `src/`).
- **Automated Gates**:
  - `make test_m6`: `4/4 PASS` — `M6-1` (4/4 Option-A `det=+1` + 4/4 tamper rejection), `M6-2` (`I4+V6+V8+BOXER4` 0-regex mount & 720-deg closure `1.55e-17 m`), `M6-3` (12x swap GPU disposal, `retainedGPU=0`), `M6-4` (CLI `package` round-trip + 10k hot-path zero-alloc).
  - `make test_factory`: `3/3 PASS` — `FACTORY_OPTION_A_X_AXIAL` & `ENGINE_Z_AXIAL` (`RT=0.00000 mm`, `v1.1=VALID`, `det=+1`, SHA-256 parity + tamper check, `NOT_APPLICABLE` rejection).
- **Regression Verified**: `make test_m4_m5` (`4/4 PASS`), `G1..G7` PASS, `W1..W4` PASS, `verify_phase3_5c.py` PASS (`wasm_exports=158`, `ws_methods=163`, `missing=0`, `SIM5_v2_fixed=1936B`).

## M7 Verification Snapshot (2026-12-16)
- **Branch / Scope**: `arch-m7-unified-3d-sync` (`DR-006` Option A) — Eliminated double `StateBuffer.ingestFromBridge()` in `web/app.js`, completed thermal scalar copy parity in `PhysicsStateBuffer.pushSnapshot()`, unified procedural 3D & `GlbRigAdapter` onto read-only interpolated `PhysicsPoseMapper` (6-DOF C99 `BalanceMountState`, zero-alloc Smi-only mid-frame slider-crank closure `< 1e-12 m`), wired declarative `shaderHooks.thermalHooks` + shared `computeExhaustBlackbody()` + `chamberFx` (`web/geom_physics_mapper.js`, `web/glb_rig_adapter.js`), and verified `web/audio_worklet.js` monotonic ring consumption (`0` edits to C99 `src/`).
- **Automated Gate (`make test_m7`)**: `4/4 PASS` — `M7-1` (`2*pi`/`4*pi` wrap-safe interpolated closure `5.08e-17 m` across `I4`/`V6`/`V8`), `M7-2` (GLB vs procedural 6-DOF identity `parityErr=0` + zero legacy JS mount/jitter audit), `M7-3` (declarative `thermalHooks` + exhaust blackbody parity + 10k zero-alloc hot-path `2.90 us/frame`, `heap=0.4 KB`), `M7-4` (`audio_worklet.js` high-RPM monotonic ring consumption, lag trim, smooth underrun decay & reset).
- **Regression Verified**: `make test_m3` (`1.25 us/frame`, `heapDelta=-576.6 KB`), `make test_m4_m5` (`applyPose=0.0 KB`), `make test_m6`, `make test_factory`, `make test_geom`, `make test_wave`, `make test_audio`, `verify_phase3_5c.py` PASS (`wasm_exports=158`, `ws_methods=163`, `missing=0`).

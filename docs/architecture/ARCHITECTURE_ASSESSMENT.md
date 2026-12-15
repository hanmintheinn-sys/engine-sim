# HM TECH — Architecture Assessment (M2 Verified Baseline, Proposal v1.1)

**Assessment Date**: 2026-12-15  
**Current Branch**: `arch-m2-engine-spec` (from M1 `937868b` + verified M2 closure changes)  
**Cross-References**: [ARCHITECTURE_GAP_ANALYSIS.md](ARCHITECTURE_GAP_ANALYSIS.md) · [MIGRATION_ROADMAP.md](MIGRATION_ROADMAP.md) · [PHYSICS_STATE_CONTRACT.md](PHYSICS_STATE_CONTRACT.md) · [ENGINE_SPEC_SCHEMA.json](ENGINE_SPEC_SCHEMA.json) · [GEOMETRY_REGISTRY_SCHEMA.json](GEOMETRY_REGISTRY_SCHEMA.json) · [DECISION_REQUESTS/](DECISION_REQUESTS/)

---

## 1. Repository & Artifact Inventory (Measured M2 Baseline)

| Category | Measured Count / Size | Details & Exact References |
|---|---|---|
| C99 Source Modules (`src/*.c`, `src/*/*.c`) | `42` files (`18,781` lines) | `39` in `Makefile` (`CORE_SRCS` incl. `src/core_engine_profile.c`), `+1` `src/wasm_bridge.c`, `+1` `src/native_ws_server.c`, `+1` `src/actuator/actuator_core.c` (`ACTUATOR_OBJ`; excluded from `CORE_SRCS`/`WASM_SRCS`) |
| C99 Headers (`src/*.h`, `src/*/*.h`) | `41` files (`4,740` lines) | Core physics, orchestrator, `src/core_engine_profile.h` (`7,472 B` `EngineProfilePOD` ABI), SIL registry/faults (`FAULT_MAX_CYL = 16`), sensor & actuator headers |
| Canonical Profiles (`profiles/*.json`) | `4` files (`1,975` lines) | `i4_20l_si_turbo.json`, `i4_20l_ci_crdi.json`, `v6_30l_si_na.json`, `single_05l_si.json` (`hmtech.engine_spec.v1.1`, `SI` units) |
| Web / Host JS & HTML (`web/*.js`, `web/*.html`) | `10` files (`10,359` lines) | `app.js` (`3,843`), `engine_spec_loader.js` (`1,488`), `index.html` (`1,434`), `glb_rig_adapter.js` (`927`), `phase5c_bench.html` (`666`), `ws_bridge.js` (`627`), `geom_physics_mapper.js` (`531`), `glb_node_mapper_ui.js` (`315`), `glb_loader.js` (`276`), `audio_worklet.js` (`252`) |
| Offline Asset Tooling (`tools/*.py`) | `1` file (`281` lines) | `tools/gen_test_engine_glb.py` + `web/assets/test_{i4,v6,v8}_autocad_zup_mm.glb` and `*_rig_manifest.json` |
| Test Files (`tests/*`) | `44` files (`11,744` lines) | **`44` wired** in `Makefile` (`11` core/M2 C suites + `26` `test_m1_units` C suites + `7` `.mjs` suites incl. `test_m2_spec_pipeline.mjs` & `test_audio_3b.mjs`); **`0` unwired C suites** (`0` unwired files in `tests/`) |
| Built Binaries & Static Arenas | — | `build/engine_ws_server` (`300,384 B`), `web/engine_core.wasm` (`259,596 B`), `web/engine_core.mjs` (`15,007 B`); WS static arena `HEAP_BYTES = 262,144 B` (`OFF_PROFILE_POD = 222,272`, `7,472 B`), `WS_TX_BUF_CAP = 131,072 B` / `WS_RX_BUF_CAP = 16,384 B` |
| Bridge Parity & Protocol (`verify_phase3_5c.py`) | `100%` parity | `wasm_exports = 144`, `ws_methods = 149`, `app_calls = 101` (`missing = 0`), `bench_calls = 49` (`missing = 0`), `SIM5_fixed = 1936 B`, `CMD_opcodes = 22` (`CMD_CL_APPLY_PROFILE = 22`), `DTC_slots = 18`, `CL_FAULT = 24` |

### Fresh Verification Gates Executed (`make test_m1_all` / `make test_m2_all` on `arch-m2-engine-spec`)
All `44` wired test files and both static/doc audits verified under `make test_m1_all` / `make test_m2`:
- `make audit`: Zero-malloc audit `PASS` (`0` occurrences across `src/core_*`, `src/sim_orchestrator.*`, `src/wasm_bridge.c`, `src/native_ws_server.c`, `src/sil_*`, `src/sensor/*`, `src/actuator/*`), Determinism flag audit `PASS` (`-O2 -std=c99 -fno-fast-math -ffp-contract=off`).
- `python3 verification/verify_phase3_5c.py`: `PASS` (`wasm_exports=144`, `ws_methods=149`, `app_calls=101 (missing=0)`, `bench_calls=49 (missing=0)`, `SIM5_fixed=1936B`, `CMD_opcodes=22`, `DTC_slots=18`, `CL_FAULT=24`).
- C99 Core Verification Suites:
  - `test_p_series` (`P1`, `P1b`, `P2`, `P3a`, `P3b`, `P4a`, `P4b`, `P5`): **8/8 PASS**
  - `test_t_series` (`T1a`..`T5e`): **16/16 PASS**
  - `test_k_series` (`K1`..`K6`): **6/6 PASS**
  - `test_e_series` (`E1`..`E5`, `5.25 us/step`, `47.6x RT`): **5/5 PASS**
  - `make test_3a` (`C3A-1..3`, `79.05 us/step`, `3.16x RT`): **3/3 PASS**
  - `make test_4a` (`U4A-1` 10 layouts `1CYL..V8`, `U4A-2` 6 fuel modes, `U4A-3` determinism): **3/3 PASS**
  - `make test_4b` (`S4B-1..3`, 6 SIL sensors + fault injection): **3/3 PASS**
  - `make test_5c` (`CL5C-1..3`, `40,000` ticks `memcmp=(0,0)`): **3/3 PASS**
  - `make test_ws_a` (`WA-1`, `WA-2a..2l` 17-DTC fault coverage, `WA-3` determinism): **3/3 PASS**
  - `make test_balance_mount` (`B1..B5`, I4/I3/V6/1CYL balancers, dynamic CG, 6-DOF mounts): **5/5 PASS**
- `make test_m1_units` (**26/26 PASS**, `0` unwired C suites):
  - `25` standalone C subsystem suites (`test_actuator_4c`, `test_block_head`, `test_combustion`, `test_cooling`, `test_ecu_control`, `test_ecu_foundation`, `test_elec_power`, `test_elec_signal`, `test_env_clock`, `test_exhaust_turbo`, `test_faults_4e`, `test_flywheel_starter`, `test_fuel_delivery`, `test_harness`, `test_ignition`, `test_intake_air`, `test_mech_5a`, `test_oil_bearing_5b`, `test_oil_circuit`, `test_pcv_ac`, `test_piston_ring`, `test_pulley_damper`, `test_smoke_emissions`, `test_timing_drive`, `test_trigger_wheel`): **25/25 PASS**
  - `test_m1_coverage` (**4/4 PASS**):
    - `M1-1 (DR-006 Mount Auth)`: `vib=10.89->37.75m/s2`, `bh_y=0.0e+00`, `pul_y=0.0e+00` (`bh_y=0.0, pul_y=0.0`) -> `PASS`
    - `M1-2 (DYNO_SPEED_HOLD)`: `w=222.35/220.00rad/s`, `tau=218.3Nm`, `P=48.5kW`, `memcmp=0` -> `PASS`
    - `M1-3 (DYNO_VEHICLE_ROAD)`: `v=33.0m/s`, `Flat=50.1Nm(4437RPM)`, `Hill=113.8Nm(2740RPM)`, `memcmp=0` -> `PASS`
    - `M1-4 (2-Stroke Boundary)`: `FMEP_2/4=2.00`, `rev=43.8`, `spk/rev=0.503 (720-deg bound)`, `memcmp=0` -> `PASS`
- JS / WASM / Native WS / Geometry / Audio Suites:
  - `make test_wasm`: `PASS` (`28.86x RT` WASM vs `47.63x RT` Native, `max_diff=0.0`, `rpm_rel_diff=3.325e-15`)
  - `make test_server`: `PASS` (`NativeRT=12.4x`, HTTP static `200 OK`, binary stream, OBD-II faults)
  - `make test_ws_b`: `PASS` (`[a]`..`[d]` WASM vs Native WS parity incl. 6-DOF `vib`)
  - `make test_geom`: `PASS` (`G1..G7`, `worst_closure_err=4.39e-17m`, `7.92 us/frame` zero-alloc hot path)
  - `make test_wave`: `PASS` (`W1..W4`, 6-cell 1D runner waves, `9.35 us/frame` hot path)
  - `make test_audio` (`tests/test_audio_3b.mjs`): `PASS` (`A3B-1=PASS` Safe-Boot silence `max_abs=0.0e+0`, `A3B-2=PASS`, `A3B-3=PASS`; `I4`/`V8` across `FAST_MVEM` & `COUPLED_0D_1D`)

- M2 Verification Gates (`make test_m2`):
  - `make test_m2_c` (`tests/test_m2_engine_spec.c`): **3/3 PASS** (`M2-1` `size=7472B rejects=7 memcmp=0`, `M2-2` `16x16` bilinear + `FAULT_MAX_CYL=16` `nCyl=16`, `M2-3` SI_I4 `Ppk=62.6bar` vs CI_I4 `Ppk=94.9bar` vs V6_NA `2.97L` `memcmp=(0,0,0)`).
  - `node tests/test_m2_spec_pipeline.mjs /tmp/engine_ws_server`: **4/4 PASS** (`M2-E2E-1` `220` POD fields C99==JS `7472B`, `M2-E2E-2` `4/4` canonical profiles + `6/6` invalid rejections without clamping, `M2-E2E-3` WASM profile load/fire/atomic preserve, `M2-E2E-4` Native WS HTTP `/profiles` + `CMD_CL_APPLY_PROFILE=22` + `HMPA` Ack + atomic preserve).

### Decision Requests Sign-Off Status (`DR-001`..`DR-006`)
| ID | Decision Topic | Status | Execution Disposition |
|---|---|---|---|
| [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md) | Canonical Runtime Orchestrator (`SimClosedLoop`) | `[APPROVED — Option A (2026-12-15)]` | Queued for M3 (`SimState` retained frozen for legacy gates) |
| [DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md) | Host-to-C99 Universal Engine Spec ABI | `[APPROVED — Option A (2026-12-15)]` | **CLOSED in M2** (`EngineProfilePOD` `7472 B`, `engine_spec_loader.js`, `sim_cl_apply_profile_ex`) |
| [DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md) | Coordinate Frame Authority & Geometry Registry | `[APPROVED — Option A (2026-12-15)]` | Queued for M4–M7 |
| [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md) | Timestamped `SIM5` v2, Wrap-Safe Interp & Replay | `[APPROVED — Option A (2026-12-15)]` | Queued for M3, M8 |
| [DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md) | Layer 4 ECU Signal Purity & HIL Boundary | `[APPROVED — Option A (2026-12-15)]` | Queued for M3, M10 |
| [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md) | Authoritative Mount Solver & 3D Scene Binding | `[APPROVED — Option A (2026-12-15)]` | **CLOSED in M1** (`M1-1`, JS shake removed, `selWave` fixed) |

---

## 2. Current-State Inventory by Target Architecture Layer (Layers 1–7)

### Layer 1: Simulation Infrastructure
- **Modules**: `src/core_env_clock.{c,h}` (`MasterClock`, `MasterClockCfg`, `ClockTickFlags`), `src/sim_orchestrator.{c,h}` (`SimState`, `SimClosedLoop`, `SimClSocketBus`).
- **Invariants & Verified Strengths**:
  - `MasterClock` steps integer `dt_ns = 50000` (`50 us` fast, `div_med = 20` -> `1 ms`, `div_slow = 200` -> `10 ms`, `src/core_env_clock.h:12-38`) eliminating cumulative float time drift (`test_env_clock` `EC-1` PASS).
  - `SimClSocketBus` double-buffers `sock_cur` / `sock_next` (`src/sim_orchestrator.h:361-362`), and `sim_cl_step_host_frame()` (`src/sim_orchestrator.c:3011-3038`) uses Neumaier compensated host timing (`host_t_wall`, `host_t_comp`).
  - Verified deterministic (`max_diff = 0.0`, `memcmp = (0,0)` across 30 Hz vs 60 Hz frame steps in `C3A-3`, `U4A-3`, `S4B-3`, `CL5C-3`, `WA-3`, `B5`, `K6`, `E5`, `M1-2..4`, `test_wasm`).
- **Structural Issues (M2–M8)**: Dual orchestrator split (`SimState` frozen as legacy verification harness while `SimClosedLoop` is promoted canonical path under approved `DR-001`); hardcoded `clk.tick % 2ULL == 0ULL` for 1D runners (`src/sim_orchestrator.c:2968`); no `SimEvent` transition queue or deterministic command-replay recorder (`DR-004`).

### Layer 2: Universal Engine Configuration
- **Modules**: `src/core_engine_profile.{c,h}` (`7,472 B` `EngineProfilePOD` ABI, `core_profile_validate`, `core_profile_init_builtin`), `web/engine_spec_loader.js`, `profiles/*.json`, `src/core_kin.{c,h}`, `src/core_valve_kin.{c,h}`, `src/core_ecu.h`, `src/core_ecu_control.{c,h}` (`ECUC_MAX_RPM_BINS = 16`, `ECUC_MAX_LOAD_BINS = 16`), `src/sil_faults.h` (`FAULT_MAX_CYL = 16`).
- **Verified Closures (M2, `DR-002` Closed)**:
  - Host JSON schema validator & canonical SHA-256 lowerer (`web/engine_spec_loader.js`) + 4 reference profiles (`profiles/*.json`) + atomic `sim_cl_apply_profile_ex()` (`src/sim_orchestrator.c`) wired end-to-end through WASM and Native WS (`make test_m2` PASS).
  - Strict validation without silent clamping in both JS (`EngineSpecValidationError`) and C99 (`SIM_ERR_CONFIG`), preserving running simulation state atomically on error (`memcmp = 0`).
  - Capacity aligned to `16` cylinders (`FAULT_MAX_CYL = 16`) and `16x16` variable-axis ECU lookup tables while preserving `6x5` default SI/CRDI parity bit-exact.
  - Valve count (`n_in_valves`, `n_ex_valves`), valve diameters (`d_in_valve_m`, `d_ex_valve_m`), 1D runners, turbo, cooling/lube, balancer, mounts, and trigger wheels driven directly from active `EngineProfilePOD` inside `SimClosedLoop`.

### Layer 3: Universal Physics Core
- **Modules (all compiled in `Makefile:15-52` `CORE_SRCS`)**:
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
- **Modules**: `core_trigger_wheel.{c,h}`, `core_elec_signal.{c,h}`, `core_ignition.{c,h}`, `core_harness.{c,h}`, `core_ecu_foundation.{c,h}`, `core_ecu_control.{c,h}`, `core_ecu.{c,h}`, `sil_bus.{c,h}`, `sil_registry.{c,h}`, `sil_faults.{c,h}`, `sensor/sensor_core.{c,h}`, `actuator/actuator_core.{c,h}` (wired in `M1_UNIT_BINS` for `test_actuator_4c`; excluded from `CORE_SRCS`/`WASM_SRCS`).
- **Verified Strengths**: Differential NTC return (`HPIN_CLT`), `WIRE_FAULT_*` injection + pin swaps (`CL5C-2`, `WA-2a..2l` covering 17 DTCs `1..17` in `ECU_DTC_MAX = 18`), `60-2`/CMP sync (`E1`, `CL5C-1`), plus standalone unit verification of `test_actuator_4c`, `test_faults_4e`, `test_ecu_foundation`, `test_ecu_control`, `test_elec_power`, `test_elec_signal`, `test_harness`, `test_ignition`, `test_trigger_wheel`.
- **Signal-Purity Violations (M3/M10, `DR-005` Approved Option A)**:
  1. `EcuSocketIn` (`src/core_ecu_foundation.h:146-156`, `src/sim_orchestrator.c:1711-1719`) leaks `p_oil_pa`, `p_rail_pa`, `p_boost_pa`, `dpf_clogged_flag`, `ign_pri_fault`, `inj_ckt_fault`.
  2. `EcuCtrlSocketIn` (`src/core_ecu_control.h:88-97`, `src/sim_orchestrator.c:2556-2563`) leaks `pedal_frac = cl->ctrl_pedal`, `p_boost_pa`, `p_rail_pa`.
  3. Knock bypass (`src/sim_orchestrator.c:2508`): `|| cl->acc_1ms_knock_impact_peak_N > 100.0` bypasses open/shorted `HPIN_KNOCK`.
  4. Direct plant timing (`src/sim_orchestrator.c:1747, 1752`) reads `tw_ckp.tdc_offset_deg` and `crank_cfg.fire_offset[k]`; actuator harness sends binary `v_bus_V / 0 V` (`1534-1541`) while `cl_step_med()` reads float duties (`2295-2387`); `HPACT_IGN1`/`HPACT_INJ1` fault only cylinder `0` (`1881, 1884`).
  5. `wasm_sil_get_sensor_v(4)` synthesizes Rail voltage in bridge (`src/wasm_bridge.c:895-905`), and `src/actuator/actuator_core.c` is excluded from `CORE_SRCS`.

### Layer 5: Physics State Interface
- **Modules**: `src/wasm_bridge.c` (`140` `EMSCRIPTEN_KEEPALIVE` exports), `src/native_ws_server.c` (`SIM5` v1 server, `21` `CMD_*` opcodes), `web/ws_bridge.js` (`141` parity methods, `256 KB` static arena).
- **Verified Strengths**: `verify_phase3_5c.py` PASS (`0` missing exports/methods across `95` `app.js` and `49` `phase5c_bench.html` calls); `test_ws_b` parity PASS; `SIM5` v1 `1936 B` prefix + `5a..5h` sections (`PHYSICS_STATE_CONTRACT.md §2.2`).
- **Contract Gaps (M3/M8, `DR-004` Approved Option A)**: `32-bit` tick truncation (`src/wasm_bridge.c:481`, `src/native_ws_server.c:473`), no `(prev, curr)` timestamped pose snapshots or `0..4*pi` wrap-safe interpolation, no `SimEvent` stream, mixed units (`cylPBar`, `throt_deg`), and `pstride` clamp fallback `10` (`src/native_ws_server.c:432`).

### Layer 6: Geometry & Animation
- **Modules**: `web/glb_loader.js`, `web/geom_physics_mapper.js` (`COORD_PRESETS`, `CoordAdapter`, `PhysicsPoseMapper`), `web/glb_rig_adapter.js`, `web/glb_node_mapper_ui.js`, `tools/gen_test_engine_glb.py`, `web/app.js` (`update3DSceneFromPose`, `updateGlbRigFromPose`).
- **Verified Strengths**: `G1..G7` PASS (`det=+1` SO(3) max err `2.84e-14`, V6/V8 tilted valves, I4/V6 balancers, 6-DOF matrix `1.98e-8m` world error, `7.92 us/frame` zero-alloc); `W1..W4` PASS (`6`-cell GPU wave shader `9.35 us/frame`).
- **DR-006 Closed (Unified Read-Only Mount Pose & Scope Fix)**: Duplicate JS spring-damper mount roll/fake shake (`view3d.rollAngle`, `rollVel`, `torqueSmoothed`, `Math.sin(thetaCrank * 2.0)`) removed from `web/app.js`; both `update3DSceneFromPose()` (`web/app.js:2017-2030`) and `updateGlbRigFromPose()` (`web/app.js:3522-3548`) read `glbState.mapper` (`mountX/Y/Z`, `mountPitchX/YawY/RollZ`) populated from C99 `BalanceMountState`; `selWave` scope bug fixed (`web/app.js:3559, 3646` inside `initGlbRigUI()`).
- **Remaining Gaps (M4–M7, `DR-003` Approved Option A)**: Regex node matching (`web/glb_rig_adapter.js:20-46`), bbox pivot guessing (`650`), hardcoded `yDeck = crankRM + conrodLM + 0.028` (`724`), missing `FACTORY_OPTION_A_X_AXIAL` preset (`web/geom_physics_mapper.js:14-36`), no `GEOMETRY_REGISTRY_SCHEMA.json` validator/loader, and `(prev, curr)` snapshot interpolation pending `SIM5` v2.

### Layer 7: Presentation & Integration
- **Modules**: `web/index.html`, `web/app.js`, `web/phase5c_bench.html`, `web/audio_worklet.js`.
- **Verified Strengths**: Offline WebGL/GLB viewer, 20 kHz 8-ch oscilloscope, 17-DTC OBD-II + Mode `$02` freeze-frame, fault/pin-swap bench, WS/WASM parity (`test_server`, `test_ws_b`, `verify_phase3_5c.py` PASS), `test_audio_3b.mjs` (`A3B-1..3` PASS via `make test_audio`), and `selWave` DOM scope fix (`web/app.js:3559, 3646`).
- **Gaps**: Fixed HTML `<select>` layout/fuel presets retained for legacy fallback alongside new Engine Spec Profile selector + `.json` upload UI (`web/index.html`, `web/app.js`); no telemetry recorder/replay UI (M8), no headless browser DOM E2E test (`NOT VERIFIED`), no HIL gateway (`MISSING`, M10).

---

## 3. Capability Status Matrix (Layers 1–7 & Milestones M0–M10)

Classification strictly follows project rules: `IMPLEMENTED` (code + passing automated test), `PARTIALLY IMPLEMENTED` (exists with documented gaps/duplication), `MISSING` (not implemented), `NOT VERIFIED` (exists without automated gate evidence).

| Layer / Milestone | Capability | Status | Exact Evidence |
|---|---|---|---|
| **L1** Infrastructure | Integer `MasterClock` (`50 us / 1 ms / 10 ms`) & `SimClSocketBus` | `IMPLEMENTED` | `src/core_env_clock.h:12-38`, `src/sim_orchestrator.c:2956-3038`; `test_5c`, `test_ws_a`, `test_env_clock` (`EC-1`) PASS |
| **L1** Infrastructure | Single canonical orchestrator & configurable 1D divider | `PARTIALLY IMPLEMENTED` | `DR-001` Option A approved; dual `SimState`/`SimClosedLoop` (`wasm_bridge.c:15-38`), `clk.tick % 2ULL` (`sim_orchestrator.c:2968`) |
| **L1 / M8** Replay | `SimEvent` transition queue & deterministic replay recorder | `MISSING` | Absent from `src/sim_orchestrator.h`, `src/native_ws_server.c`, `web/` (`DR-004`) |
| **L2 / M2** Config | JSON Engine Spec schema loader, Host -> `EngineProfilePOD` ABI, `16x16` maps & `FAULT_MAX_CYL = 16` | `IMPLEMENTED` | `web/engine_spec_loader.js`, `src/core_engine_profile.{c,h}`, `sim_cl_apply_profile_ex`, `profiles/*.json`; `make test_m2` (`M2-1..3`, `M2-E2E-1..4`) PASS |
| **L3 / M1** Physics | Coupled 0D NASA-7 / 1D HLLC Euler / Crank / Turbo (`SimState`) | `IMPLEMENTED` | `test_p_series` (8/8), `test_t_series` (16/16), `test_k_series` (6/6), `test_3a`, `test_4a` PASS |
| **L3 / M1** Physics | 1x/2x balancer shafts, dynamic CG & single `core_balance_mount` 6-DOF solver | `IMPLEMENTED` | `DR-006` closed (`mount_external=1` in `block_head` & `pulley`); `test_balance_mount` (`B1..B5`) & `M1-1` (`bh_y=0.0, pul_y=0.0`) PASS |
| **L3 / M1** Physics | Closed-loop subsystem suite & NASA-7 consolidation | `PARTIALLY IMPLEMENTED` | `test_5c`, `test_ws_a`, `26/26` `test_m1_units` PASS; `SimClosedLoop` still uses `cb_cv` (`core_combustion.c:14`) pending M3 (`DR-001`) |
| **L3 / M1** Unit Tests | `26` C unit/coverage suites (`test_m1_units`) + `test_audio_3b.mjs` | `IMPLEMENTED` | `make test_m1_units` (**26/26 PASS**, `0` unwired C suites, incl. `test_m1_coverage` `4/4`) & `make test_audio` PASS |
| **L3 / M9** Env & Dyno | `DYNO_SPEED_HOLD` & `DYNO_VEHICLE_ROAD` C99 closed-loop verification | `IMPLEMENTED` | `test_env_clock` (`EC-3`) & `test_m1_coverage` (`M1-2`: `48.5kW`, `M1-3`: `Flat=50.1Nm` vs `Hill=113.8Nm`, `memcmp=0`) PASS |
| **L3 / M9** Host/Torsional | Host/UI `DYNO_*` controls & coupled multi-mass torsional ODE | `MISSING` | `DYNO_*` unwired in `sim_cl_set_controls`/`CMD_*`; multi-mass torsional ODE deferred to M9 (`MIGRATION_ROADMAP.md`) |
| **L3** Cycle Coverage | 2-stroke FMEP & `720-deg` `SimClosedLoop` boundary verification | `PARTIALLY IMPLEMENTED` | `M1-4` PASS (`FMEP_2/4=2.00`, `spk/rev=0.503`, `memcmp=0`, zero NaNs); full `360-deg` 2-stroke `SimClosedLoop` cycle `MISSING` |
| **L4 / M3** Electronics | 6-ch ADC, `60-2`+CMP sync, `17`-DTC OBD-II, differential CLT | `IMPLEMENTED` | `core_ecu_foundation.c`, `core_harness.c`; `test_e_series`, `test_4b`, `test_ws_a`, `test_ecu_*` PASS |
| **L4 / M3** Signal Purity | Pure electrical sensor/actuator boundary (`0` SI peeks) | `PARTIALLY IMPLEMENTED` | SI leaks in `sim_orchestrator.c:1711-1719,2508,2556-2563`; `wasm_bridge.c:895-905`; `actuator_core.c` excluded from `CORE_SRCS` (`DR-005`) |
| **L5** Interface | WASM & Native WS `SIM5` v1 (`1936 B`, `144` exports, `22` CMDs incl. `EngineProfilePOD` upload) | `IMPLEMENTED` | `verify_phase3_5c.py` (`missing=0`), `test_wasm`, `test_server`, `test_ws_b`, `test_m2` PASS |
| **L5 / M3** Contract | `SIM5` v2 (`tick_u64`, `(prev,curr)` pose, `0..4*pi` interp, `SimEvent`) | `MISSING` | `wasm_get_n_steps()` truncates `u32`; no `StateBuffer` or `SimEvent` (`DR-004`) |
| **L6 / M5-6** Geometry | GLB 2.0 loader, `CoordAdapter` (`det=+1`), `PhysicsPoseMapper`, wave shader | `IMPLEMENTED` | `test_geom` (`G1..G7`) & `test_wave` (`W1..W4`) PASS |
| **L6 / M4-5** Registry | Declarative Geometry Registry & `FACTORY_OPTION_A_X_AXIAL` | `MISSING` | Regex + bbox heuristics (`glb_rig_adapter.js:20-46,650,724`); only 3 `COORD_PRESETS` (`geom_physics_mapper.js:14-36`) (`DR-003`) |
| **L6 / M7** Unified 3D | Single read-only `PhysicsPoseMapper` (procedural + GLB) & `selWave` fix | `IMPLEMENTED` | `DR-006` closed: `web/app.js` reads C99 6-DOF mount pose (JS shake removed); `selWave` fixed |
| **L7** Dashboard/UI | 3D viewer, Engine Profile selector/upload, 20 kHz scope, OBD-II Mode `$02`, SIL fault panel | `IMPLEMENTED` | `web/index.html`, `web/phase5c_bench.html`, `web/app.js`; `verify_phase3_5c.py` `missing=0` |
| **L7** Audio | 4 kHz WebAudio exhaust synthesizer (`test_audio_3b.mjs`) | `IMPLEMENTED` | `make test_audio` / `make test_m1_all` PASS (`A3B-1..3`, `I4`/`V8` `FAST_MVEM` & `COUPLED_0D_1D`) |
| **L7** Browser DOM | Headless browser DOM boot E2E verification | `NOT VERIFIED` | `selWave` scope bug fixed, UI profile controls wired, but no automated Playwright/Chromium DOM boot gate exists |
| **L7 / M10** Validation/HIL | Replay UI, experimental validation & external HIL gateway | `MISSING` | No telemetry recorder, no `hil_bridge`, no `verification/exp_validation/` |

**Milestone Rollup (M0–M10)**:
- **M0** (Audit & Target Architecture): `IMPLEMENTED` (`DR-001`..`DR-006` all `[APPROVED — Option A (2026-12-15)]`).
- **M1** (Physics Baseline & Unwired Gate Closure): `IMPLEMENTED` (`make test_m1_all`: all M1 gates passing — `10` core C suites, `26/26` `test_m1_units` incl. `test_m1_coverage` `M1-1..M1-4`, and `6` `.mjs` suites incl. `test_audio_3b.mjs`; `DR-006` closed).
- **M2** (Universal Engine Specification — Schema -> Lowerer -> `EngineProfilePOD` ABI): `IMPLEMENTED` (`DR-002` closed: `profiles/*.json`, `web/engine_spec_loader.js`, `src/core_engine_profile.{c,h}` `7472 B` POD, `FAULT_MAX_CYL = 16`, `16x16` maps, atomic WASM & Native WS `CMD_CL_APPLY_PROFILE = 22` upload, UI selector/upload; `make test_m2` `3/3` C + `4/4` E2E PASS).
- **M3–M10**: `MISSING` / queued under approved `DR-001`, `DR-003`..`DR-005` (`MIGRATION_ROADMAP.md`).

---

## 4. Non-Negotiable Architecture & Constitution Compliance Check

| Rule / Invariant | Audit Result | Exact Findings & Decision Request Status |
|---|---|---|
| Zero `malloc`/`calloc`/`realloc`/`free` in C99 core | **PASS** | `make audit` verified `0` occurrences across `src/core_*`, `src/sim_orchestrator.*`, `src/wasm_bridge.c`, `src/native_ws_server.c`, `src/sil_*`, `src/sensor/*`, `src/actuator/*`. |
| Strict C99 `float64` (`-fno-fast-math -ffp-contract=off`) | **PASS** | `Makefile:2,9` enforced and verified by `make audit`; zero `NaN` across all `44` wired suites (`make test_m1_all`). |
| Signed-off Workstream A (`§4`) & B (`§5`) invariants | **PASS** | `PIPE_MIN_RUNNER_CELLS = 4`, `max_substeps = 64`, `CFL <= 0.95`, `ECU_DTC_MAX = 18` (`17` DTCs), `1936 B` `SIM5` v1, `144`/`149` symbol parity (`test_ws_a`, `test_ws_b`, `verify_phase3_5c.py`). |
| Layer 3/6 Single Mount Authority & UI Sync (`DR-006`) | **PASS (CLOSED)** | `core_balance_mount` sole 6-DOF solver (`M1-1: bh_y=0.0, pul_y=0.0`); duplicate JS mount shake removed & `selWave` fixed (`web/app.js`). |
| Layer 1/3 Single Canonical Orchestrator Path (`DR-001`) | **QUEUED (M3)** | `[APPROVED — Option A (2026-12-15)]`; `SimClosedLoop` promoted canonical, `SimState` retained frozen pending NASA-7 parity migration. |
| Layer 2 Host-Only JSON Spec & Zero Silent Clamping (`DR-002`) | **PASS (CLOSED in M2)** | `[APPROVED — Option A (2026-12-15)]`; Host validator/lowerer (`web/engine_spec_loader.js`), `EngineProfilePOD` (`7,472 B`), `FAULT_MAX_CYL = 16`, `16x16` maps, atomic apply (`SIM_ERR_CONFIG`), `make test_m2` PASS. |
| Layer 4 Pure Electrical ECU <-> Plant Boundary (`DR-005`) | **QUEUED (M3/M10)** | `[APPROVED — Option A (2026-12-15)]`; 5 plant SI/knock/actuator bypasses in `sim_orchestrator.c`, synthetic Rail voltage in `wasm_bridge.c:895-905`, `actuator_core.c` excluded from `CORE_SRCS`. |
| Layer 5 Timestamped `SIM5` & Wrap-Safe Interpolation (`DR-004`) | **QUEUED (M3/M8)** | `[APPROVED — Option A (2026-12-15)]`; `32-bit` tick truncation, single-frame polling, no `SimEvent`, unit mixing, `pstride=10` fallback. |
| Layer 6 Declarative Registry & Option-A Frame (`DR-003`) | **QUEUED (M4–M6)** | `[APPROVED — Option A (2026-12-15)]`; regex + bbox pivot heuristics in `glb_rig_adapter.js` and missing Option-A preset queued for M4–M6. |
| Layer 7 / Test Completeness | **M2 PASS / DOM GAP** | `44/44` test files wired & passing (`0` unwired C suites, `test_m1_units` `26/26`, `make test_m2` PASS, `test_audio_3b.mjs` PASS); headless browser DOM E2E test remains `NOT VERIFIED`. |

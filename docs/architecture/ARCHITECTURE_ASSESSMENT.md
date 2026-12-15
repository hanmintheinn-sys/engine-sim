# HM TECH — Architecture Assessment (Phase M0, Proposal v1.1)

**Audit Date**: 2026-12-15  
**Baseline Branch**: `arch-m0-audit` (`369abc2`)  
**Cross-References**: [ARCHITECTURE_GAP_ANALYSIS.md](ARCHITECTURE_GAP_ANALYSIS.md) · [MIGRATION_ROADMAP.md](MIGRATION_ROADMAP.md) · [PHYSICS_STATE_CONTRACT.md](PHYSICS_STATE_CONTRACT.md) · [ENGINE_SPEC_SCHEMA.json](ENGINE_SPEC_SCHEMA.json) · [GEOMETRY_REGISTRY_SCHEMA.json](GEOMETRY_REGISTRY_SCHEMA.json) · [DECISION_REQUESTS/](DECISION_REQUESTS/)

---

## 1. Repository & Artifact Inventory (Measured Baseline)

| Category | Measured Count / Size | Details & Exact References |
|---|---|---|
| C99 Source Modules (`src/*.c`, `src/*/*.c`) | `41` files (`17,295` lines) | `38` in `Makefile:15-52` (`CORE_SRCS`), `+1` `src/wasm_bridge.c` (`WASM_SRCS`), `+1` `src/native_ws_server.c` (`SERVER_BIN`), `+1` excluded (`src/actuator/actuator_core.c`) |
| C99 Headers (`src/*.h`, `src/*/*.h`) | `40` files (`4,335` lines) | Core physics, orchestrator, SIL registry/faults, sensor & actuator headers |
| Web / Host JS & HTML (`web/*.js`, `web/*.html`) | `9` files (`8,590` lines) | `app.js` (`3,695`), `index.html` (`1,377`), `glb_rig_adapter.js` (`927`), `phase5c_bench.html` (`666`), `ws_bridge.js` (`551`), `geom_physics_mapper.js` (`531`), `glb_node_mapper_ui.js` (`315`), `glb_loader.js` (`276`), `audio_worklet.js` (`252`) |
| Offline Asset Tooling (`tools/*.py`) | `1` file (`281` lines) | `tools/gen_test_engine_glb.py` + `web/assets/test_{i4,v6,v8}_autocad_zup_mm.glb` and `*_rig_manifest.json` |
| Test Files (`tests/*`) | `41` files (`10,884` lines) | **`15` wired** in `Makefile` (all `PASS` in this audit); **`26` unwired** (`25` `.c` unit suites + `tests/test_audio_3b.mjs`, `NOT VERIFIED` in automated gates) |
| Built Binaries & Static Arenas | — | `build/engine_ws_server` (`299,344 B`), `web/engine_core.wasm` (`233,884 B`), `web/engine_core.mjs` (`14,537 B`); WS static arena `HEAP_BYTES = 262,144 B` (`web/ws_bridge.js:21`), `WS_TX_BUF_CAP = 131,072 B` / `WS_RX_BUF_CAP = 8,192 B` (`src/native_ws_server.c:151-152`) |
| Bridge Parity & Protocol (`verify_phase3_5c.py`) | `100%` parity | `EMSCRIPTEN_KEEPALIVE = 140` (`138` regex matches), `ws_methods = 141`, `app_calls = 96` (`missing = 0`), `bench_calls = 49` (`missing = 0`), `SIM5_fixed = 1936 B`, `CMD_opcodes = 21`, `DTC_slots = 18`, `CL_FAULT = 24` |

### Fresh Verification Gates Executed During M0 Audit (Read-Only)
All `15` wired test suites and both static/doc audits executed cleanly on `arch-m0-audit` (`369abc2`) with zero source edits:
- `make audit`: Zero-malloc audit `PASS` (`0` occurrences), Determinism flag audit `PASS` (`-O2 -std=c99 -fno-fast-math -ffp-contract=off`).
- `python3 verification/verify_phase3_5c.py`: `PASS` (exact export/bridge/protocol inventory above).
- C99 Verification Suites:
  - `test_p_series` (`P1`, `P1b`, `P2`, `P3a`, `P3b`, `P4a`, `P4b`, `P5`): **8/8 PASS**
  - `test_t_series` (`T1a`..`T5e`): **16/16 PASS**
  - `test_k_series` (`K1`..`K6`): **6/6 PASS**
  - `test_e_series` (`E1`..`E5`, `4.05 us/step`, `61.7x RT`): **5/5 PASS**
  - `make test_3a` (`C3A-1..3`, `76.70 us/step`, `3.26x RT`): **3/3 PASS**
  - `make test_4a` (`U4A-1` 10 layouts `1CYL..V8`, `U4A-2` 6 fuel modes, `U4A-3` determinism): **3/3 PASS**
  - `make test_4b` (`S4B-1..3`, 6 SIL sensors + fault injection): **3/3 PASS**
  - `make test_5c` (`CL5C-1..3`, `40,000` ticks `memcmp=(0,0)`): **3/3 PASS**
  - `make test_ws_a` (`WA-1`, `WA-2a..2l` 17-DTC fault coverage, `WA-3` determinism): **3/3 PASS**
  - `make test_balance` (`B1..B5`, I4/I3/V6/1CYL balancers, dynamic CG, 6-DOF mounts): **5/5 PASS**
- JS / WASM / Native WS / Geometry Suites:
  - `make test_wasm`: `PASS` (`28.37x RT` WASM vs `47.73x RT` Native, `max_diff=0.0`, `rpm_rel_diff=3.325e-15`)
  - `make test_server`: `PASS` (`NativeRT=12.6x`, HTTP static `200 OK`, binary stream, OBD-II faults)
  - `make test_ws_b`: `PASS` (`[a]`..`[d]` WASM vs Native WS parity incl. 6-DOF `vib`)
  - `make test_geom`: `PASS` (`G1..G7`, `worst_closure_err=4.39e-17m`, `39.43 us/frame` zero-alloc hot path)
  - `make test_wave`: `PASS` (`W1..W4`, 6-cell 1D runner waves, `9.11 us/frame` hot path)

### Unwired Test Files (`26` of `41` files in `tests/` — `NOT VERIFIED` in Automated Targets)
Not referenced by `Makefile`:
`test_actuator_4c.c`, `test_audio_3b.mjs`, `test_block_head.c`, `test_combustion.c`, `test_cooling.c`, `test_ecu_control.c`, `test_ecu_foundation.c`, `test_elec_power.c`, `test_elec_signal.c`, `test_env_clock.c`, `test_exhaust_turbo.c`, `test_faults_4e.c`, `test_flywheel_starter.c`, `test_fuel_delivery.c`, `test_harness.c`, `test_ignition.c`, `test_intake_air.c`, `test_mech_5a.c`, `test_oil_bearing_5b.c`, `test_oil_circuit.c`, `test_pcv_ac.c`, `test_piston_ring.c`, `test_pulley_damper.c`, `test_smoke_emissions.c`, `test_timing_drive.c`, `test_trigger_wheel.c`.

---

## 2. Current-State Inventory by Target Architecture Layer (Layers 1–7)

### Layer 1: Simulation Infrastructure
- **Modules**: `src/core_env_clock.{c,h}` (`MasterClock`, `MasterClockCfg`, `ClockTickFlags`), `src/sim_orchestrator.{c,h}` (`SimState`, `SimClosedLoop`, `SimClSocketBus`).
- **Invariants & Verified Strengths**:
  - `MasterClock` steps integer `dt_ns = 50000` (`50 us` fast, `div_med = 20` -> `1 ms`, `div_slow = 200` -> `10 ms`, `src/core_env_clock.h:12-38`) eliminating cumulative float time drift.
  - `SimClSocketBus` double-buffers `sock_cur` / `sock_next` (`src/sim_orchestrator.h:361-362`), and `sim_cl_step_host_frame()` (`src/sim_orchestrator.c:3009-3036`) uses Neumaier compensated host timing (`host_t_wall`, `host_t_comp`).
  - Verified deterministic (`max_diff = 0.0`, `memcmp = (0,0)` across 30 Hz vs 60 Hz frame steps in `C3A-3`, `U4A-3`, `S4B-3`, `CL5C-3`, `WA-3`, `B5`, `K6`, `E5`, `test_wasm`).
- **Structural Issues**: Dual orchestrator split (`SimState` lacks `MasterClock`/`SimClSocketBus`, [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md)); hardcoded `clk.tick % 2ULL == 0ULL` for 1D runners (`src/sim_orchestrator.c:2966`); no `SimEvent` transition queue or deterministic command-replay recorder ([DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md)).

### Layer 2: Universal Engine Configuration
- **Modules**: `src/core_kin.{c,h}` (`EngineLayout`, `CrankConfig`, `CrankEditableCfg`), `src/core_valve_kin.{c,h}` (`ValvetrainParams`, `ValvetrainEditableCfg`), `src/core_ecu.h` (`EcuFuelMode`), `src/core_ecu_control.{c,h}` (`EcuCtrlEngineType`, `EcuCtrlCfg`), `src/sil_faults.h`.
- **Structural Issues**:
  - No Host JSON parser, `ENGINE_SPEC_SCHEMA.json` validator, or `EngineProfilePOD` staging ABI exists (`MISSING`, [DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md)).
  - Geometry, runners, maps, and block/head masses are hardcoded in `sim_init()` (`src/sim_orchestrator.c:392-430`), `sim_cl_reset()` (`2724-2820`), `cl_init_1d_runners()` (`2002-2020`), `core_ecuc_init()` (`src/core_ecu_control.c:76-156`), and `core_bh_init()` (`src/core_block_head.c:78-100`).
  - Capacity mismatch: `KIN_MAX_CYL = 16` (`src/core_kin.h:11`) vs `FAULT_MAX_CYL = 8` (`src/sil_faults.h:7`); map size mismatch: `ECU_TBL_N = 16` (`src/core_ecu.h:11`) vs `ECUC_RPM_BINS = 6, ECUC_LOAD_BINS = 5` (`src/core_ecu_control.h:11-12`).
  - Silent clamping/fallback in init paths (`src/core_combustion.c:43-45`, `src/sim_orchestrator.c:2675`).

### Layer 3: Universal Physics Core
- **Modules (all compiled in `Makefile:15-52` `CORE_SRCS`)**:
  - *Gas Dynamics & Thermo*: `core_pipe1d.{c,h}`, `core_thermo.{c,h}`, `core_comb.{c,h}`, `core_ht.{c,h}`, `core_cyl0d.{c,h}`, `core_turbo.{c,h}`.
  - *Kinematics, Balance & Mechanics*: `core_kin.{c,h}`, `core_valve_kin.{c,h}`, `core_flywheel_starter.{c,h}`, `core_pulley_damper.{c,h}`, `core_timing_drive.{c,h}`, `core_balance_mount.{c,h}`.
  - *Closed-Loop Subsystems*: `core_combustion.{c,h}`, `core_intake_air.{c,h}`, `core_exhaust_turbo.{c,h}`, `core_fuel_delivery.{c,h}`, `core_piston_ring.{c,h}`, `core_pcv_ac.{c,h}`, `core_oil.{c,h}`, `core_oil_circuit.{c,h}`, `core_bearing.{c,h}`, `core_cooling.{c,h}`, `core_block_head.{c,h}`, `core_smoke_emissions.{c,h}`, `core_elec_power.{c,h}`, `core_env_clock.{c,h}`.
- **Verified Invariants & Gaps**:
  - `1D` HLLC Euler solver enforces `PIPE_MIN_RUNNER_CELLS = 4`, `6`-cell runners, `max_substeps = 64`, `CFL <= 0.95` + `SIM_WARN_CFL_SAT` (`test_p_series`, `WA-1` PASS).
  - Exact vector crankpin summation (`K3`), multi-layout `1CYL..V8` + 6 fuel systems (`U4A-1/2` PASS in `SimState`), 1x/2x balancer + dynamic CG + 6-DOF mounts (`B1..B5` PASS).
  - **Gaps**: `SimClosedLoop` uses air-only `core_combustion.c:14-16,155-158` (`cb_cv`, `CB_R_GAS = 287.058`, 2 fuels) instead of `core_thermo` 9-species NASA-7 + 6 `EcuFuelMode` (`DR-001`); `cl_step_fast()` hardcodes 2 valves `0.032/0.028 m` (`src/sim_orchestrator.c:1645-1646`); 3 redundant C mount integrators (`DR-006`); `DYNO_SPEED_HOLD`/`DYNO_VEHICLE_ROAD` and transient multi-mass torsional compliance unwired (`NOT VERIFIED`); 2-stroke `SimClosedLoop` operation unsupported/unverified; 25 C unit test suites unwired (`NOT VERIFIED`).

### Layer 4: Virtual Electronic System
- **Modules**: `core_trigger_wheel.{c,h}`, `core_elec_signal.{c,h}`, `core_ignition.{c,h}`, `core_harness.{c,h}`, `core_ecu_foundation.{c,h}`, `core_ecu_control.{c,h}`, `core_ecu.{c,h}`, `sil_bus.{c,h}`, `sil_registry.{c,h}`, `sil_faults.{c,h}`, `sensor/sensor_core.{c,h}`, `actuator/actuator_core.{c,h}` (unwired).
- **Verified Strengths**: Differential NTC return (`HPIN_CLT`), `WIRE_FAULT_*` injection + pin swaps (`CL5C-2`, `WA-2a..2l` covering 17 DTCs `1..17` in `ECU_DTC_MAX = 18`), `60-2`/CMP sync (`E1`, `CL5C-1`).
- **Signal-Purity Violations (`[DR-005]`)**:
  1. `EcuSocketIn` (`src/core_ecu_foundation.h:146-156`, `src/sim_orchestrator.c:1711-1719`) leaks `p_oil_pa`, `p_rail_pa`, `p_boost_pa`, `dpf_clogged_flag`, `ign_pri_fault`, `inj_ckt_fault`.
  2. `EcuCtrlSocketIn` (`src/core_ecu_control.h:88-97`, `src/sim_orchestrator.c:2556-2563`) leaks `pedal_frac = cl->ctrl_pedal`, `p_boost_pa`, `p_rail_pa`.
  3. Knock bypass (`src/sim_orchestrator.c:2508`): `|| cl->acc_1ms_knock_impact_peak_N > 100.0` bypasses open/shorted `HPIN_KNOCK`.
  4. Direct plant timing (`src/sim_orchestrator.c:1747, 1752`) reads `tw_ckp.tdc_offset_deg` and `crank_cfg.fire_offset[k]`; actuator harness sends binary `v_bus_V / 0 V` (`1534-1541`) while `cl_step_med()` reads float duties (`2295-2387`); `HPACT_IGN1`/`HPACT_INJ1` fault only cylinder `0` (`1881, 1884`).
  5. `wasm_sil_get_sensor_v(4)` synthesizes Rail voltage in bridge (`src/wasm_bridge.c:895-905`), and `src/actuator/actuator_core.c` is excluded from `Makefile`.

### Layer 5: Physics State Interface
- **Modules**: `src/wasm_bridge.c` (`140` `EMSCRIPTEN_KEEPALIVE` exports), `src/native_ws_server.c` (`SIM5` v1 server, `21` `CMD_*` opcodes), `web/ws_bridge.js` (`141` parity methods, `256 KB` static arena).
- **Verified Strengths**: `verify_phase3_5c.py` PASS (`0` missing exports/methods); `test_ws_b` parity PASS; `SIM5` v1 `1936 B` prefix + `5a..5h` sections (`PHYSICS_STATE_CONTRACT.md §2.2`).
- **Contract Gaps (`[DR-004]`)**: `32-bit` tick truncation (`src/wasm_bridge.c:481`, `src/native_ws_server.c:473`), no `(prev, curr)` timestamped pose snapshots or `0..4*pi` wrap-safe interpolation, no `SimEvent` stream, mixed units (`cylPBar`, `throt_deg`), and `pstride` clamp fallback `10` (`src/native_ws_server.c:432`).

### Layer 6: Geometry & Animation
- **Modules**: `web/glb_loader.js`, `web/geom_physics_mapper.js` (`COORD_PRESETS`, `CoordAdapter`, `PhysicsPoseMapper`), `web/glb_rig_adapter.js`, `web/glb_node_mapper_ui.js`, `tools/gen_test_engine_glb.py`, `web/app.js` (`update3DSceneFromPose`, `updateGlbRigFromPose`).
- **Verified Strengths**: `G1..G7` PASS (`det=+1` SO(3) max err `2.84e-14`, V6/V8 tilted valves, I4/V6 balancers, 6-DOF matrix `1.98e-8m` world error, `39.43 us/frame` zero-alloc); `W1..W4` PASS (`6`-cell GPU wave shader `9.11 us/frame`).
- **Gaps (`[DR-003]`, `[DR-006]`)**: Regex node matching (`web/glb_rig_adapter.js:20-46`), bbox pivot guessing (`650`), hardcoded `yDeck = crankRM + conrodLM + 0.028` (`724`), missing `FACTORY_OPTION_A_X_AXIAL` preset (`web/geom_physics_mapper.js:14-36`), no `GEOMETRY_REGISTRY_SCHEMA.json` validator/loader, duplicate procedural JS spring-damper roll (`web/app.js:2026-2050`), and `selWave` scope bug (`web/app.js:3529` vs `3671`).

### Layer 7: Presentation & Integration
- **Modules**: `web/index.html`, `web/app.js`, `web/phase5c_bench.html`, `web/audio_worklet.js`.
- **Verified Strengths**: Offline WebGL/GLB viewer, 20 kHz 8-ch oscilloscope, 17-DTC OBD-II + Mode `$02` freeze-frame, fault/pin-swap bench, WS/WASM parity (`test_server`, `test_ws_b`, `verify_phase3_5c.py` PASS).
- **Gaps**: Fixed HTML `<select>` layout/fuel dropdowns (`web/index.html:1047, 1062`), no JSON Engine Spec upload UI (M2), no telemetry recorder/replay UI (M8), no headless browser DOM test (`NOT VERIFIED`, missed `selWave`), `tests/test_audio_3b.mjs` unwired (`NOT VERIFIED`), no HIL gateway (`MISSING`, M10).

---

## 3. Capability Status Matrix (Layers 1–7 & Milestones M0–M10)

Classification strictly follows M0 rules: `IMPLEMENTED` (code + passing automated test), `PARTIALLY IMPLEMENTED` (exists with documented gaps/duplication), `MISSING` (not implemented), `NOT VERIFIED` (exists without automated gate evidence).

| Layer / Milestone | Capability | Status | Exact Evidence |
|---|---|---|---|
| **L1** Infrastructure | Integer `MasterClock` (`50 us / 1 ms / 10 ms`) & `SimClSocketBus` | `IMPLEMENTED` | `src/core_env_clock.h:12-38`, `src/sim_orchestrator.c:2954-3036`; `test_5c`, `test_ws_a` PASS |
| **L1** Infrastructure | Single canonical orchestrator & configurable 1D divider | `PARTIALLY IMPLEMENTED` | Dual `SimState`/`SimClosedLoop` (`src/wasm_bridge.c:15-38`); `clk.tick % 2ULL` (`src/sim_orchestrator.c:2966`) |
| **L1 / M8** Replay | `SimEvent` transition queue & deterministic replay recorder | `MISSING` | Absent from `src/sim_orchestrator.h`, `src/native_ws_server.c`, `web/` |
| **L2 / M2** Config | C99 `10` layouts (`1CYL..V8`), `6` `EcuFuelMode`, Phase 5A structs | `PARTIALLY IMPLEMENTED` | `U4A-1/2` PASS (`SimState`); `CrankEditableCfg`/`ValvetrainEditableCfg` unwired (`test_mech_5a.c` unwired) |
| **L2 / M2** Config | JSON Engine Spec schema loader & Host -> `EngineProfilePOD` ABI | `MISSING` | Hardcoded C99 inits (`sim_orchestrator.c:2724-2820`); `FAULT_MAX_CYL=8` (`sil_faults.h:7`) |
| **L3 / M1** Physics | Coupled 0D NASA-7 / 1D HLLC Euler / Crank / Turbo (`SimState`) | `IMPLEMENTED` | `test_p_series` (8/8), `test_t_series` (16/16), `test_k_series` (6/6), `test_3a`, `test_4a` PASS |
| **L3 / M1** Physics | 1x/2x balancer shafts, dynamic CG & 6-DOF mounts | `IMPLEMENTED` | `src/core_balance_mount.{c,h}`; `make test_balance` (`B1..B5`) PASS |
| **L3 / M1** Physics | Closed-loop subsystem suite & single mount authority | `PARTIALLY IMPLEMENTED` | `test_5c`/`test_ws_a` PASS, but `SimClosedLoop` uses `cb_cv` (`core_combustion.c:14`) & 3 C mount solvers (`DR-006`) |
| **L3 / M1** Unit Tests | `25` standalone C subsystem tests + `test_audio_3b.mjs` | `NOT VERIFIED` | Exist in `tests/`, absent from `Makefile` targets |
| **L3 / M9** Env & Torsional | `DYNO_SPEED_HOLD` / `DYNO_VEHICLE_ROAD` & multi-mass torsional ODE | `NOT VERIFIED` | Enum in `core_env_clock.h:41-46`, unwired in `sim_cl_set_controls`; `test_env_clock.c` unwired |
| **L3** Cycle Coverage | 2-stroke cycle execution in `SimClosedLoop` | `NOT VERIFIED` | `core_kin.c:338` supports `2*pi`, `SimClosedLoop` assumes `720°` (`cl_wrap_4pi`, `ECU_SYNC_FULL_720`) |
| **L4 / M3** Electronics | 6-ch ADC, `60-2`+CMP sync, `17`-DTC OBD-II, differential CLT | `IMPLEMENTED` | `core_ecu_foundation.c`, `core_harness.c`; `test_e_series`, `test_4b`, `test_ws_a` PASS |
| **L4 / M3** Signal Purity | Pure electrical sensor/actuator boundary (`0` SI peeks) | `PARTIALLY IMPLEMENTED` | SI leaks in `sim_orchestrator.c:1711-1719,2508,2556-2563`; `wasm_bridge.c:895-905`; `actuator_core.c` unwired |
| **L5** Interface | WASM & Native WS `SIM5` v1 (`1936 B`, `140` exports, `21` CMDs) | `IMPLEMENTED` | `verify_phase3_5c.py`, `test_wasm`, `test_server`, `test_ws_b` PASS |
| **L5 / M3** Contract | `SIM5` v2 (`tick_u64`, `(prev,curr)` pose, `0..4*pi` interp, `SimEvent`) | `MISSING` | `wasm_get_n_steps()` truncates `u32`; no `StateBuffer` or `SimEvent` (`DR-004`) |
| **L6 / M5-6** Geometry | GLB 2.0 loader, `CoordAdapter` (`det=+1`), `PhysicsPoseMapper`, wave shader | `IMPLEMENTED` | `test_geom` (`G1..G7`) & `test_wave` (`W1..W4`) PASS |
| **L6 / M4-5** Registry | Declarative Geometry Registry & `FACTORY_OPTION_A_X_AXIAL` | `MISSING` | Regex + bbox heuristics (`glb_rig_adapter.js:20-46,650,724`); only 3 `COORD_PRESETS` (`geom_physics_mapper.js:14-36`) |
| **L6 / M7** Unified 3D | Single read-only `PhysicsPoseMapper` driving procedural + GLB | `PARTIALLY IMPLEMENTED` | `app.js:2026-2050` runs JS roll/shake vs `app.js:3542-3574` (`hasC99Bm`); `selWave` bug (`3529` vs `3671`) |
| **L7** Dashboard/UI | 3D viewer, 20 kHz scope, OBD-II Mode `$02`, SIL fault panel | `IMPLEMENTED` | `web/index.html`, `web/phase5c_bench.html`; `verify_phase3_5c.py` `missing=0` |
| **L7** Browser & Audio | Headless browser DOM boot E2E & WebAudio synthesizer verification | `NOT VERIFIED` | No browser DOM test (`selWave` uncaught); `tests/test_audio_3b.mjs` unwired |
| **L7 / M10** Validation/HIL | Spec upload/replay UI, experimental validation & external HIL gateway | `MISSING` | No telemetry recorder, no `hil_bridge`, no `verification/exp_validation/` |

**Milestone Rollup (M0–M10)**:
- **M0** (Audit & Target Architecture): Deliverables complete upon Lead Architect sign-off (`DR-001`..`DR-006`).
- **M1** (Physics Baseline & Unwired Gate Closure): `PARTIALLY IMPLEMENTED` (15 core gates green; 26 tests unwired, dual orchestrator/mount solver & `selWave` open).
- **M2–M10**: `MISSING` / queued behind Lead Architect DR sign-off (`MIGRATION_ROADMAP.md`).

---

## 4. Non-Negotiable Architecture & Constitution Compliance Check

| Rule / Invariant | Audit Result | Exact Findings & Required Decision Requests |
|---|---|---|
| Zero `malloc`/`calloc`/`realloc`/`free` in C99 core | **PASS** | `make audit` verified `0` occurrences across `src/core_*`, `src/sim_orchestrator.*`, `src/wasm_bridge.c`, `src/native_ws_server.c`, `src/sil_*`, `src/sensor/*`. |
| Strict C99 `float64` (`-fno-fast-math -ffp-contract=off`) | **PASS** | `Makefile:2,9` enforced and verified by `make audit`; zero `NaN` across all `15` passing suites. |
| Signed-off Workstream A (`§4`) & B (`§5`) invariants | **PASS** | `PIPE_MIN_RUNNER_CELLS = 4`, `max_substeps = 64`, `CFL <= 0.95`, `ECU_DTC_MAX = 18` (`17` DTCs), `1936 B` `SIM5` v1, `140`/`141` symbol parity (`test_ws_a`, `test_ws_b`, `verify_phase3_5c.py`). |
| Layer 1/3 Single Canonical Path & Mount Authority | **VIOLATION** | Dual `SimState`/`SimClosedLoop` ([DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md)); 4 mount/shake solvers across C99 & JS ([DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)). |
| Layer 2 Host-Only JSON Spec & Zero Silent Clamping | **VIOLATION** | Hardcoded geometry/maps, `FAULT_MAX_CYL = 8` vs `16`, and silent default clamping ([DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md)). |
| Layer 4 Pure Electrical ECU <-> Plant Boundary | **VIOLATION** | 5 plant SI/knock/actuator bypasses in `sim_orchestrator.c`, synthetic Rail voltage in `wasm_bridge.c:895-905`, unwired `actuator_core.c` ([DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md)). |
| Layer 5 Timestamped `SIM5` & Wrap-Safe Interpolation | **VIOLATION** | `32-bit` tick truncation, single-frame polling, no `SimEvent`, unit mixing, `pstride=10` fallback ([DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md)). |
| Layer 6 Declarative Registry & Read-Only Sync | **VIOLATION** | Regex + bbox pivot heuristics in `glb_rig_adapter.js`, missing Option-A preset, duplicate JS mount/shake in `app.js` ([DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md), [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)). |
| Layer 7 / Test Completeness | **GAP** | `26` test files unwired in `Makefile` (`NOT VERIFIED`); `web/app.js:3529` vs `3671` `selWave` scope bug undetected by Node-only test suite. |

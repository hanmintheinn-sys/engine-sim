# HM TECH — Architecture Gap Analysis (Proposal v1.1)

**Audit Date**: 2026-12-15  
**Baseline Branch**: `arch-m0-audit` (`369abc2`)  
**Cross-Reference**: [ARCHITECTURE_ASSESSMENT.md](ARCHITECTURE_ASSESSMENT.md) · [MIGRATION_ROADMAP.md](MIGRATION_ROADMAP.md) · [DECISION_REQUESTS/](DECISION_REQUESTS/)

---

## 1. Gap Analysis by Target Architecture Layer (Layers 1–7)

### Layer 1: Simulation Infrastructure (Clock, Multi-Rate Scheduler, Event Sync, Replay)
- **Current Strength**: `MasterClock` (`src/core_env_clock.h:12-38`) tracks integer `dt_ns = 50000 ns` (`tick_u64`, `div_fast=1`, `div_med=20`, `div_slow=200`) with zero cumulative float drift; `SimClSocketBus` (`sock_cur`/`sock_next`, `src/sim_orchestrator.h:360-362`) enforces deterministic cross-tier snapshots and exact mass/energy conservation accumulators (`acc_1ms_*`, `acc_10ms_*`); `sim_cl_step_host_frame()` (`src/sim_orchestrator.c:3009-3036`) uses Neumaier compensated host summation.
- **Concrete Gaps**:
  1. **Dual Clock / Orchestrator Split**: Legacy `SimState` (`src/sim_orchestrator.h:52-115`) uses float `t_sim = n_steps * dt_fixed` without `MasterClock` or `SimClSocketBus` ([DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md)).
  2. **1D Euler Cadence Hardcoded**: `sim_cl_step_tick()` (`src/sim_orchestrator.c:2966`) triggers 1D runners at hardcoded `clk.tick % 2ULL == 0ULL` (`100 us`) instead of a configurable `MasterClockCfg` divider.
  3. **No Discrete Event Sync**: No `SimEvent` queue exists to notify Layer 5/7 of transitions (DTC confirmation, knock onset, sync lock/loss, CFL saturation, PTV contact) ([DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md)).
  4. **No Deterministic Replay Recorder / Playback (`MISSING`)**: There is no input-command recording (`{tick_u64, cmd_24B}`) or checkpoint hash replay controller in C99 or JS (M8).

### Layer 2: Universal Engine Configuration (JSON Spec -> Fixed-Size C99 POD, Zero Malloc)
- **Current Strength**: Runtime C99 `CrankConfig` supports `10` layouts (`LAYOUT_1CYL..V8`, up to `KIN_MAX_CYL = 16`), `EcuFuelMode` defines `6` SI/CI fuel systems (`src/core_ecu.h:20-27`), and Phase 5A introduced `CrankEditableCfg` (`src/core_kin.h:192-214`) and `ValvetrainEditableCfg` (`src/core_valve_kin.h:83-98`).
- **Concrete Gaps**:
  1. **Hardcoded C99 Init Parameters**: `sim_init()` (`src/sim_orchestrator.c:392-430`), `sim_cl_reset()` (`2724-2820`), `cl_init_1d_runners()` (`2002-2020`), `core_ecuc_init()` (`src/core_ecu_control.c:76-156`), and `core_bh_init()` (`src/core_block_head.c:78-100`) hardcode `86 x 86 mm` bore/stroke, `143 mm` rod, `95 mm` bore pitch, `350/450 mm` runners, `60-2` trigger, `40 mm` throttle, `1.4 L` plenum, and fixed `6x5` ECU maps.
  2. **No JSON Loader or Host-to-C99 POD Lowering (`MISSING`)**: No JSON schema validation or Host-to-C99 `EngineProfilePOD` staging ABI exists ([DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md)).
  3. **Capacity & Table Conflicts**: `FAULT_MAX_CYL = 8` (`src/sil_faults.h:7`) conflicts with `KIN_MAX_CYL = 16`; `core_ecu.h` uses `16x16` (`Table2D16x16`) whereas `core_ecu_control.h` uses `6x5` (`ECUC_RPM_BINS=6, ECUC_LOAD_BINS=5`).
  4. **Silent Clamping in Init Paths**: Several C init functions silently clamp or substitute defaults instead of rejecting invalid configs with `SIM_ERR_CONFIG` (e.g., `src/core_combustion.c:43-45`, `src/sim_orchestrator.c:2675`).
  5. **Phase 5A Editable API Unwired**: `core_kin_apply_crank_cfg()` and `core_valve_kin_lobe_radius()` are only called by the unwired `tests/test_mech_5a.c`.

### Layer 3: Universal Physics Core (Mechanical, Balance/Mounts, Thermo, 1D Gas, Combustion, Fuel, Thermal, Oil, Electrical, Environment)
- **Current Strength**: Verified P/T/K/E solver physics (`core_pipe1d`, `core_thermo`, `core_cyl0d`, `core_comb`, `core_ht`, `core_turbo`, `core_kin`, `core_valve_kin`), full closed-loop subsystems (`core_combustion`, `core_intake_air`, `core_exhaust_turbo`, `core_fuel_delivery`, `core_ignition`, `core_piston_ring`, `core_pcv_ac`, `core_oil`, `core_oil_circuit`, `core_bearing`, `core_cooling`, `core_block_head`, `core_balance_mount`, `core_smoke_emissions`, `core_elec_power`, `core_env_clock`), zero malloc, strict `-fno-fast-math`.
- **Concrete Gaps**:
  1. **Dual Combustion & Thermo Divergence**: `SimClosedLoop` uses `core_combustion.c` (`cb_cv(T)` air-only linear heat capacity, `CB_R_GAS = 287.058`, only `SI_GASOLINE`/`CI_DIESEL`) instead of `core_thermo` (9-species NASA-7) and `6`-mode `EcuFuelMode` Multi-Wiebe + evap cooling in `core_cyl0d.c` / `core_comb.c` ([DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md)).
  2. **Hardcoded Cylinder Geometry in Orchestrator Loops**: `cl_step_fast()` (`src/sim_orchestrator.c:1645-1646`) hardcodes `2` valves, `0.032 m` intake / `0.028 m` exhaust diameters, and `piston_ring[k].cfg.piston_diam_cold_m = 0.08586` (`2818`).
  3. **Three Redundant Mount Solvers**: `core_pulley_damper.h:49-53`, `core_block_head.h:107-108`, and `core_balance_mount.h:92-102` each integrate separate engine mount displacement ODEs ([DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)).
  4. **Environment / Road-Load / Dyno Gaps**: `DYNO_SPEED_HOLD` and `DYNO_VEHICLE_ROAD` (`src/core_env_clock.h:41-46`) are not exposed via `sim_cl_set_controls` / `wasm_bridge.c` / `native_ws_server.c`, and standalone `tests/test_env_clock.c` is unwired in `Makefile`; environmental road roughness / multi-harmonic chassis excitation and torsional 2-mass/multi-mass shaft coupling (`core_kin_torsional_gershgorin` exists only as a static calculator) are `MISSING` (M9).
  5. **2-Stroke Cycle Coverage**: `CrankConfig.n_strokes` allows `2`, and `core_kin.c:338` handles `2*pi`, but `SimClosedLoop` (`cl_wrap_4pi`, `theta_720_deg`) and `EcuFoundationState` (`ECU_SYNC_FULL_720`) assume 4-stroke `720°` cycles.
  6. **Unwired Unit Test Coverage**: 24 C subsystem unit test files (`tests/test_block_head.c`, `test_combustion.c`, `test_cooling.c`, `test_oil_circuit.c`, `test_mech_5a.c`, `test_oil_bearing_5b.c`, etc.) are not wired into `Makefile` targets (`NOT VERIFIED` directly as standalone unit suites).

### Layer 4: Virtual Electronic System (Sensors, Harness, Front-End/ADC, Virtual ECU, Actuator Drivers/Physics)
- **Current Strength**: `core_harness.c` models temperature-dependent copper resistance, ground strap resistance lift, single-ended vs differential return (`HPIN_CLT` differential), wire faults (`OPEN`, `SHORT_GND`, `SHORT_VBATT`, `HIGH_RES`), and pin swaps; `core_elec_signal.c` models VR coil, Schmitt trigger, NTC thermistor, piezo knock, and boost/peak-hold/piezo injector drivers; `core_ecu_foundation.c` implements `60-2`+CMP sync, 6-ch 12-bit ADC, WDT, and 17-DTC OBD-II; `core_ecu_control.c` implements VE/Ign maps, STFT/LTFT, Idle PID, WG PID, SCV rail PID, knock retard, and limp-home.
- **Concrete Gaps ([DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md))**:
  1. **Direct SI / Plant Peeking**:
     - `EcuSocketIn` (`src/core_ecu_foundation.h:150-156`, `src/sim_orchestrator.c:1711-1719`) receives `p_oil_pa`, `p_rail_pa`, `p_boost_pa`, `dpf_clogged_flag`, `ign_pri_fault`, `inj_ckt_fault` directly as SI/boolean plant values.
     - `EcuCtrlSocketIn` (`src/core_ecu_control.h:88-97`, `src/sim_orchestrator.c:2556-2563`) receives `pedal_frac = cl->ctrl_pedal` (no APP1/APP2 sensor), `p_boost_pa`, `p_rail_pa` directly as SI floats.
     - Knock detection bypass (`src/sim_orchestrator.c:2508`): `|| cl->acc_1ms_knock_impact_peak_N > 100.0` allows ECU knock retard even when `HPIN_KNOCK` is open/shorted!
     - Sequential scheduler (`src/sim_orchestrator.c:1747, 1752`) reads `cl->tw_ckp.tdc_offset_deg` and `cl->crank_cfg.fire_offset[k]` directly from plant structs.
  2. **Actuator Harness PWM & Multi-Cyl Bypass**: `cl_populate_harness_in()` (`sim_orchestrator.c:1534-1541`) sends only binary `v_bus_V / 0 V` enable onto `HPACT_*` wires while `cl_step_med()` reads float duties directly from `cur->ecu_ctrl_out`; `HPACT_IGN1`/`HPACT_INJ1` (`1881, 1884`) fault only cylinder `0` while cylinders `1..N-1` bypass harness faults.
  3. **Missing Harness Pins & SIL Disconnection**: `HarnessSensPin` lacks `HPIN_RAIL_P`, `HPIN_OIL_P`, `HPIN_BOOST_P`, `HPIN_DPF_DP`, `HPIN_APP1`, `HPIN_APP2` (`wasm_bridge.c:895-905` synthesizes SIL Rail voltage analytically); `src/actuator/actuator_core.c` is excluded from `Makefile` `CORE_SRCS` and unused by `SimClosedLoop`.
  4. **No External HIL Bridge (`MISSING`)**: No serialized CAN/ADC/PWM HIL hardware adapter exists (M10).

### Layer 5: Physics State Interface (Common WASM/WS Contract, Snapshot, Units, Events, Wrap-Safe Interpolation)
- **Current Strength**: `verify_phase3_5c.py` and `test_ws_wasm_parity.mjs` enforce 100% symbol parity (`138` regex / `140` `EMSCRIPTEN_KEEPALIVE` exports, `141` `ws_bridge.js` methods), `1936 B` `SIM5` v1 fixed layout + `5a..5h` sections, `21` `CMD_*` opcodes, and `18` DTC slots.
- **Concrete Gaps ([DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md))**:
  1. **No Timestamped Snapshot Pair or `0..4*pi` Wrap-Safe Interpolation (`MISSING`)**: Only latest single-frame state is streamed; variable `rAF` renders without interpolating `(t_prev, t_curr)`.
  2. **32-bit Tick Truncation**: `SIM5` v1 Header `[9]` truncates `uint64_t tick` to `uint32_t`.
  3. **No Discrete Event Stream (`MISSING`)**: No `SimEvent` ring for DTC/knock/sync/CFL transitions.
  4. **Unit & Mode Splits**: `cylPBar` (`bar`), `throt_deg` (`deg`), and `inj_pw_ms` (`ms`) break strict-SI payload uniformity; `pstride` clamp fallback in `src/native_ws_server.c:432` is `10` instead of `8`.

### Layer 6: Geometry & Animation (GLB + Geometry Registry, Coord Mapping, Joints, Read-Only Binding, Three.js)
- **Current Strength**: `web/glb_loader.js` parses GLB 2.0 zero-dependency offline; `web/geom_physics_mapper.js` implements `CoordAdapter` (`det = +1` SO(3), verified to `2.84e-14`) and zero-alloc `PhysicsPoseMapper` (`7.54 us/frame`); `web/glb_rig_adapter.js` wraps CAD parts into kinematic pivots, handles V6/V8 tilted DOHC/SOHC valves, balancer shafts, 6-DOF mount pose, and GPU DataTexture 1D wave shaders (`G1–G7`, `W1–W4` PASS).
- **Concrete Gaps ([DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md))**:
  1. **Regex Discovery & Heuristic Pivots**: `GlbRigAdapter` still relies on regex tables (`SINGLE_ROLE_DEFS`, `CYL_ROLE_DEFS` in `web/glb_rig_adapter.js:20-46`), bounding-box pivot centers (`205, 650`), and hardcoded `yDeck = crankRM + conrodLM + 0.028` (`724`) instead of a formal `GEOMETRY_REGISTRY_SCHEMA.json` declarative joint/component registry (M4).
  2. **Option-A Frame Preset Missing**: `COORD_PRESETS` (`web/geom_physics_mapper.js:14-36`) defines `ENGINE_NATIVE`, `AUTOCAD_ZUP_MM_CRANK_Y`, and `AUTOCAD_ZUP_MM_CRANK_X`, but lacks an explicit `FACTORY_OPTION_A_X_AXIAL` preset and formal CAD->Engine registry validation gate (M5).
  3. **Duplicate Procedural 3D Animation Path**: `web/app.js:1914-2058` (`update3DSceneFromPose`) computes its own JS spring-damper mount roll (`view3d.rollAngle`) and synthetic shake instead of consuming `PhysicsPoseMapper` / C99 `BalanceMountState` (M7 / [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)).
  4. **Pre-existing Scope Defect in `web/app.js`**: `selWave` is declared in `loadGlbArrayBuffer` (`3529`) instead of `initGlbRigUI` (`3671`), creating an unguarded reference at DOM boot.

### Layer 7: Presentation & Integration (Dashboard, 3D Viewer, 20 kHz Scope, 17-DTC OBD, Telemetry/Recorder, WS/WASM, HIL)
- **Current Strength**: Offline `web/index.html` + `web/app.js` + `web/phase5c_bench.html` deliver WebGL/GLB 3D viewer, 20 kHz 8-ch oscilloscope, 17-DTC OBD-II scanner + Mode `$02` freeze-frame, 4 kHz WebAudio exhaust synthesizer (`web/audio_worklet.js`), harness pin-fault/swap UI, and WS/WASM dual backend.
- **Concrete Gaps**:
  1. **No Telemetry Export / Replay UI (`MISSING`)**: No CSV/JSON/binary trace recorder or replay scrubber (M8).
  2. **No Engine Spec Profile Upload/Editor UI (`MISSING`)**: UI exposes only fixed `<select>` dropdowns for `layout` (`0..9`) and `fuelMode` (`0..5`) (`web/index.html`) rather than loading arbitrary JSON Engine Specs (M2).
  3. **No Browser E2E DOM Test**: `tests/*.mjs` verify Node/WASM/WS/Three mathheadless, but no headless Chromium/Playwright DOM test caught the `selWave` reference issue in `web/app.js:3671`.
  4. **No HIL Interface (`MISSING`)**: No hardware-in-the-loop UART/CAN/UDP bridge (M10).

---

## 2. Specific Cross-Cutting Audit Deep Dives

### (a) Hardcoded C Layouts vs. JSON-Driven Universal Engine Spec (M2)
- `core_kin_init_layout()` (`src/core_kin.c:93-291`) hardcodes `10` `EngineLayout` presets (`1CYL..V8`), while `sim_init()` (`src/sim_orchestrator.c:392-430`) and `sim_cl_reset()` (`2724-2820`) hardcode all scalar dimensions (`B=0.086`, `S=0.086`, `l=0.143`, `e_pin=0.001`, `bore_pitch=0.095`, `L_in=0.35`, `D_in=0.044`, `L_ex=0.45`, `D_ex=0.040`).
- Even `core_bm_init()` (`src/core_balance_mount.c:57-60, 174-203`) hardcodes balancer shaft X/Y offsets (`+-0.095, 0.035`), static CG factor (`0.58 * s_tdc`), cuboid width (`0.34`), and mount coordinates (`+-0.22, -0.02`).
- **M2 Target**: Move all defaults out into declarative JSON profiles (`profiles/*.json`) validated against `ENGINE_SPEC_SCHEMA.json` in Host JS/Python and passed as a single `EngineProfilePOD` buffer into C99 `sim_cl_init_from_spec()`.

### (b) `SimState` (`g_active_mode=0`) vs. `SimClosedLoop` (`g_active_mode=1`) Duplication (M3)
- Two top-level engine structs (`SimState` ~6 MB and `SimClosedLoop`) duplicate `CrankConfig`, `ValvetrainParams`, `CrankState`, `PoseFrame[16]`, `Pipe1D` arrays, and ECU state in `src/sim_orchestrator.h`, forcing `src/wasm_bridge.c` and `src/native_ws_server.c` to carry dual `if (g_active_mode == 1)` branches and 21 `CMD_*` opcodes split across `CMD_CL_*` and `CMD_SIM_*`.
- Critically, `SimState` holds the verified NASA-7 9-species thermodynamics (`core_thermo`) and 6 fuel modes, whereas `SimClosedLoop` holds the multi-rate closed-loop plant and diagnostics (`[DR-001]`).

### (c) Missing Snapshot Interpolation & Deterministic Replay Recorder (M3 / M8)
- `SIM5` v1 streams only the latest snapshot (`wasm_get_pose_ptr()`, `g_pose_f32`) with `uint32_t` step count (`[9]`).
- No `(prev, curr)` snapshot buffer, no `0..4*pi` wrapped angular interpolation, no `SimEvent` transition stream, and no deterministic input-command replay recorder exist (`[DR-004]`).

### (d) Regex Node Discovery vs. Geometry Registry & Option-A <-> Engine Frame Contract (M4 / M5 / M6)
- `web/glb_rig_adapter.js:20-46` relies on regex node matching unless `rig_manifest.json` supplies a manual `nodeMap` string-to-string rename, while pivots (`650`) and valve deck offsets (`724`) are still heuristic.
- `GEOMETRY_REGISTRY_SCHEMA.json` replaces heuristic discovery with declarative `components[]`, `joints[]`, explicit `basisMatrix3x3` (`det = +1`, covering `FACTORY_OPTION_A_X_AXIAL`, `AUTOCAD_ZUP_MM_CRANK_Y`, `AUTOCAD_ZUP_MM_CRANK_X`, `ENGINE_Z_AXIAL`), read-only `physicsBindings[]`, and explicit `shaderHooks` (`[DR-003]`).

### (e) Remaining ECU-to-Physics Signal-Purity Gaps & HIL Readiness (Layer 4 / M10)
- `sim_orchestrator.c` leaks plant SI states (`p_oil_pa`, `p_rail_pa`, `p_boost_pa`, `pedal_frac`, `dpf_clogged_flag`, `tdc_offset_deg`, `fire_offset`) and raw knock force (`acc_1ms_knock_impact_peak_N > 100.0` at line `2508`) into `EcuFoundationState` / `EcuCtrlState`, while `HPACT_*` only gate binary supply power (`1534-1541`) and `k > 0` cylinders ignore harness faults (`1881, 1884`). Closing these via `[DR-005]` is the prerequisite for true M10 HIL swap-in.

# HM TECH — Universal ICE Digital Twin Migration Roadmap (M1 -> M10, Proposal v1.1)

**Document Status**: M0 Architecture Deliverable (Execution Halted Pending Lead Architect Approval)  
**Baseline Branch**: `arch-m0-audit` (`369abc2`)  
**Prerequisite Decision Requests**: [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md) · [DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md) · [DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md) · [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md) · [DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md) · [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)  
**Cross-References**: [ARCHITECTURE_ASSESSMENT.md](ARCHITECTURE_ASSESSMENT.md) · [ARCHITECTURE_GAP_ANALYSIS.md](ARCHITECTURE_GAP_ANALYSIS.md) · [ENGINE_SPEC_SCHEMA.json](ENGINE_SPEC_SCHEMA.json) · [PHYSICS_STATE_CONTRACT.md](PHYSICS_STATE_CONTRACT.md) · [GEOMETRY_REGISTRY_SCHEMA.json](GEOMETRY_REGISTRY_SCHEMA.json)

---

## 0. Global Non-Negotiable Invariants Preserved Across All Milestones

1. **Zero `malloc`/`calloc`/`realloc`/`free` in `src/`**: Checked by `make audit` at every milestone exit.
2. **Strict C99 `float64` (`double`) Determinism**: `-O2 -std=c99 -fno-fast-math -ffp-contract=off -fexcess-precision=standard -Wall -Wextra -Werror`; zero `NaN`/`Inf` propagation; no clamping of intermediate RK4 stage speeds (`omega`).
3. **Signed-Off Workstream Protection**: Workstream A (§4: 1D CFL, `PIPE_MIN_RUNNER_CELLS = 4`, `max_substeps = 64`) and Workstream B (§5: `1936 B` `SIM5` v1 compatibility prefix / parity invariants) remain untouched or strictly backward-compatible until versioned cutover gates pass.
4. **Gate Regression Rule**: Every milestone must leave `make audit`, `python3 verification/verify_phase3_5c.py`, and all prior green test targets passing before advancing.

---

## M0 -> M1: Physics Baseline Verification & Unwired Gate Closure

- **Depends On**: Lead Architect Sign-Off on M0 Audit + [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md), [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)
- **Objective**: Close all unverified unit test gaps, resolve orchestrator parameter drift, retire redundant 1-DOF mount solvers, and fix pre-existing UI scoping defects without breaking signed-off Workstreams A/B.
- **Entry Criteria**: M0 deliverables reviewed; Lead Architect approves DR-001 (canonical orchestrator policy) and DR-006 (mount unification).
- **Exact Files Touched**:
  - `Makefile`: Wire the standalone subsystem unit tests (`tests/test_block_head.c`, `test_combustion.c`, `test_cooling.c`, `test_oil_circuit.c`, `test_oil_bearing_5b.c`, `test_mech_5a.c`, `test_ecu_foundation.c`, `test_ecu_control.c`, `test_elec_power.c`, `test_elec_signal.c`, `test_harness.c`, `test_env_clock.c`, `test_exhaust_turbo.c`, `test_intake_air.c`, `test_fuel_delivery.c`, `test_ignition.c`, `test_piston_ring.c`, `test_pcv_ac.c`, `test_smoke_emissions.c`, `test_flywheel_starter.c`, `test_pulley_damper.c`, `test_timing_drive.c`, `test_trigger_wheel.c`, `test_actuator_4c.c`, `test_faults_4e.c`) and `tests/test_audio_3b.mjs` into an automated `make test_units` target, plus optionally integrate NASA-7 `core_thermo` equivalence verification in `SimClosedLoop` prep.
  - `src/sim_orchestrator.c`, `src/sim_orchestrator.h`: Align `SimState` (`sim_init`) vs `SimClosedLoop` (`sim_cl_reset`) default diesel geometry (`CR`, `m_piston`, `m_rod`) and unify mount actuation so `BalanceMountState` (`core_balance_mount`) is sole authority (DR-006). Begin upgrading `SimClosedLoop` combustion (`cl_step_fast`) to invoke 9-species `core_thermo` + 6-mode `EcuFuelMode` Multi-Wiebe (DR-001).
  - `src/core_block_head.c`, `src/core_block_head.h`, `src/core_pulley_damper.c`, `src/core_pulley_damper.h`: Deprecate/remove duplicate 1-DOF `y_mount_m` integration under DR-006 while retaining `BlockHeadState` thermal soak and knock modal substepping.
  - `web/app.js`: Fix `selWave` declaration scope (`line 3529` -> `initGlbRigUI` at `line 3671`).
- **Zero-Malloc / Determinism Guardrails**: Re-verify `make audit`; confirm `SimClosedLoop` knock substepping bounds (`[8, 8192]`) and fixed `50 us` `MasterClock` remain identical bit-for-bit across runs.
- **Verification Gates**:
  - `make all && make server && make wasm && make audit`
  - `make test` (`P/T/K/E`), `make test_3a`, `make test_4a`, `make test_4b`, `make test_5c`, `make test_ws_a`, `make test_ws_b`, `make test_balance`, `make test_wasm`, `make test_server`, `make test_geom`, `make test_wave`, `make test_units`
  - `python3 verification/verify_phase3_5c.py`
  - Add headless DOM smoke test checking zero `ReferenceError` on page boot (`selWave` fix).
- **Rollback Safety**: `Makefile` unit target additions are additive; DR-001/DR-006 orchestrator alignment can be gated on a compile/config flag or cleanly reverted per commit without touching `core_thermo.c` / `core_pipe1d.c`.

---

## M2: Universal Engine Configuration (`ENGINE_SPEC_SCHEMA.json` -> C99 POD)

- **Depends On**: M1 complete + Lead Architect Sign-Off on [DR-002](DECISION_REQUESTS/DR-002_engine_spec_host_to_c99_abi.md) & [DR-001](DECISION_REQUESTS/DR-001_dual_orchestrator_canonical_path.md)
- **Objective**: Eliminate hardcoded engine geometry, valvetrain profiles, 1D runner dimensions, material volumes, balance/mount geometry, trigger teeth, and ECU calibration maps from C99 init paths by lowering JSON specs in Host JS/Python into a fixed-size C99 POD struct.
- **Entry Criteria**: All M1 regression gates green; DR-002 approved (`EngineProfilePOD` layout, capacity alignment `FAULT_MAX_CYL = 16`, map table sizing `16x16` or variable breakpoint `<= 16`).
- **Exact Files Touched**:
  - `profiles/` (new): Canonical JSON engine profiles (`i4_na_pfi_2000cc.json`, `i4_crdi_diesel_2000cc.json`, `v6_gdi_turbo_3000cc.json`, `v8_crossplane_4000cc.json`, `1cyl_research_500cc.json`).
  - `web/engine_spec_loader.js` & `tools/validate_engine_spec.py` (new): Schema validator enforcing `docs/architecture/ENGINE_SPEC_SCHEMA.json` constraints and lowering JSON -> packed little-endian `EngineProfilePOD` binary buffer.
  - `src/core_engine_spec.h` & `src/core_engine_spec.c` (new, added to `Makefile` `CORE_SRCS`): Defines `EngineProfilePOD` and strict C99 validator returning `SIM_ERR_CONFIG` on out-of-range fields (zero silent clamping).
  - `src/sil_faults.h`, `src/core_ecu_control.h`, `src/core_ecu_control.c`: Align `FAULT_MAX_CYL = KIN_MAX_CYL = 16` and unify ECU lookup tables cleanly within static arrays.
  - `src/sim_orchestrator.h`, `src/sim_orchestrator.c`: Implement `sim_cl_init_from_spec(SimClosedLoop *cl, const EngineProfilePOD *spec)` replacing hardcoded values in `sim_cl_reset()`, `cl_init_1d_runners()`, `cl_step_fast()` valve counts/diameters (`1645-1646`), `core_bh_init()`, `core_bm_init()`, and `core_ecuc_init()`. Wire Phase 5A `core_kin_apply_crank_cfg()` / `core_valve_kin_lobe_radius()`.
  - `src/wasm_bridge.c`, `src/native_ws_server.c`, `web/ws_bridge.js`, `web/app.js`: Add static staging buffer export (`wasm_get_spec_buf_ptr()`, `wasm_cl_apply_spec()`) + WS `CMD_CL_APPLY_SPEC` / chunked spec upload; expose JSON Profile Selector/Upload in UI while retaining legacy preset IDs mapped onto JSON profiles.
- **Zero-Malloc / Determinism Guardrails**: `EngineProfilePOD` allocated once inside `WASM` static `.bss` / `SimClosedLoop` fixed struct; `malloc` strictly prohibited (`make audit` enforced). Host JSON parsing happens strictly at init/reset time (`pause`), never inside step loops.
- **Verification Gates**:
  - Round-trip schema validation (`jsonschema` Draft 2020-12) for all sample profiles + negative invalid-range tests (`SIM_ERR_CONFIG` asserted).
  - Equivalence gate verifying `i4_na_pfi_2000cc.json` matches existing hardcoded baseline within `1e-12` relative tolerance on `test_ws_a`, `test_5c`, `test_wasm`, `test_balance`.
  - Test custom non-preset geometries (e.g., `I5`, `V8`, 12-cyl) end-to-end without recompiling C99.
- **Rollback Safety**: Retain legacy `sim_cl_init(layout, fuel_mode)` as a thin wrapper populating default `EngineProfilePOD` internally until parity is verified.

---

## M3: Canonical Physics State Interface (`SIM5` v2, Interpolation & Signal Purity)

- **Depends On**: M2 complete + Lead Architect Sign-Off on [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md) & [DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md)
- **Objective**: Implement `PHYSICS_STATE_CONTRACT.md` (`SIM5` v2), expose `(prev, curr)` timestamped snapshots with wrap-safe `0..4*pi` interpolation and `SimEvent` transitions, eliminate Layer 4 plant-SI leaks, and enforce strict WASM/Native WS parity + total-packet payload bounds checking.
- **Entry Criteria**: M2 green; DR-004 (`SIM5` v2 layout) and DR-005 (ECU signal purity) approved.
- **Exact Files Touched**:
  - `src/core_harness.h`, `src/core_harness.c`, `src/core_elec_signal.h`, `src/core_elec_signal.c`, `src/ecu_foundation.{c,h}`, `src/core_ecu_control.{c,h}`: Add `HPIN_OIL_P`, `HPIN_RAIL_P`, `HPIN_BOOST_P`, `HPIN_DPF_DP`, `HPIN_APP1`, `HPIN_APP2`, multi-cylinder injector/ignition harness fault coverage (`k = 0..nCyl-1`), analog/PWM actuator harness routing, and wire `src/actuator/actuator_core.c` into `Makefile` (DR-005).
  - `src/sim_orchestrator.h`, `src/sim_orchestrator.c`: Remove raw plant SI peeks in `cl_step_fast()` / `cl_step_med()` (including line `2508` knock bypass, line `1747/1752` direct `tdc_offset_deg`/`fire_offset`, and direct pressures). Maintain double-buffered previous/current `PoseFrame` + `MasterClock.tick_u64` + `sim_time_s` + `dt_s` + `SimEvent[32]` ring buffer.
  - `src/wasm_bridge.c`, `src/native_ws_server.c`, `web/ws_bridge.js`: Fix `pstride` fallback (`8`), upgrade `SIM5_VERSION` / `5i` (`prev+curr` snapshot) + `5j` (`SimEvent` ring) with single pre-access packet byte-budget verification and non-finite rejection guard (`CONTRACT_NAN_REJECT`). Remove `wasm_bridge.c:895-905` synthetic Rail voltage formula.
  - `web/state_interpolator.js` (new) & `web/app.js`: Implement Layer 5 `StateBuffer` with wrap-safe shortest-arc interpolation over `[0, 4*pi)` / `[0, 2*pi)` and $\alpha \in [0, 1]$ clamping.
  - `verification/verify_phase3_5c.py` & `tests/test_ws_wasm_parity.mjs`: Update parity checker to validate `SIM5` v2 sections (`5i`, `5j`), `tick_u64`, zero missing exports, and exact WASM vs WS interpolation parity.
- **Zero-Malloc / Determinism Guardrails**: `StateBuffer` pre-allocates fixed Float64/Float32 slots; C99 `SimEvent` ring uses static circular storage (`SIM_EVENT_RING_CAP = 64`). Interpolator NEVER feeds values back into physics.
- **Verification Gates**:
  - New `tests/test_layer4_signal_purity.c`: Verifies open knock wire (`HPIN_KNOCK`) disables knock retard, cut APP/rail/oil/DPF wires trigger respective OBD DTCs instead of silent fallback, and faults on cylinders `k >= 1` affect spark/injection.
  - New `tests/test_state_contract_m3.mjs`: Tests `4*pi` wrap continuity, `NaN` packet rejection, truncated WS buffer rejection, and zero jitter at arbitrary render timestamps.
  - All existing gates (`make audit`, `test_ws_a`, `test_ws_b`, `test_5c`, `test_wasm`, `test_server`) PASS.
- **Rollback Safety**: `SIM5` v2 appends sections `5i`/`5j` or negotiates protocol version during WS handshake while preserving WASM getter compatibility.

---

## M4: Declarative Geometry Registry (`GEOMETRY_REGISTRY_SCHEMA.json`)

- **Depends On**: M3 complete + Lead Architect Sign-Off on [DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md)
- **Objective**: Replace regex-only discovery (`SINGLE_ROLE_DEFS` / `CYL_ROLE_DEFS`), bbox pivot guessing, and hardcoded `yDeck` offsets in `web/glb_rig_adapter.js` with declarative JSON asset manifests conforming to `GEOMETRY_REGISTRY_SCHEMA.json`.
- **Entry Criteria**: M3 green; DR-003 approved.
- **Exact Files Touched**:
  - `tools/gen_test_engine_glb.py`, `tools/validate_geometry_registry.py` (new): Emit full `GEOMETRY_REGISTRY_SCHEMA.json`-compliant `*_rig_manifest.json` files (components, joints, explicit `origin`/`explicit_local`/`kinematic_wristpin` pivots, read-only bindings, shader hooks) alongside `web/assets/test_{i4,v6,v8}_autocad_zup_mm.glb`.
  - `web/geometry_registry_loader.js` (new): Strict client-side parser/validator for `hmtech.geometry_registry.v1.1` (checks required roles, valid component references, joint constraints, read-only binding expressions, non-zero `unitScaleToMeters`).
  - `web/glb_rig_adapter.js`: Consume validated Geometry Registry first; isolate legacy regex matching purely as an optional author-time assist inside `web/glb_node_mapper_ui.js`.
  - `web/glb_node_mapper_ui.js`: Upgrade export button to generate valid `GEOMETRY_REGISTRY_SCHEMA.json` manifests (with interactive pivot mode + joint axis authoring).
- **Zero-Malloc / Determinism Guardrails**: Asset parsing & validation occur exclusively on GLB/manifest load, never inside `rAF` `updateFromBridge()`. Read-only binding evaluator compiles to flat pre-bound JS target setters at load time.
- **Verification Gates**:
  - `python3 tools/validate_geometry_registry.py web/assets/*.json`
  - Extended `tests/test_geom_physics_layer.mjs`: Verify 100% deterministic node binding without regex fallback on `I4`, `V6`, `V8` test GLBs, plus reject malformed registries with explicit error diagnostics.
- **Rollback Safety**: Keep fallback path in `GlbNodeMapperUI` for unmanifested user GLBs while logging `[DEPRECATION]` telemetry banner.

---

## M5: Formal CAD-to-Engine Coordinate Frame Mapping

- **Depends On**: M4 complete + [DR-003](DECISION_REQUESTS/DR-003_coordinate_frame_authority.md)
- **Objective**: Implement explicit `CoordAdapter` contracts supporting `ENGINE_Z_AXIAL`, `FACTORY_OPTION_A_X_AXIAL` (`+X` crank axial, `+Z` bore up), `AUTOCAD_ZUP_MM_CRANK_Y`, `AUTOCAD_ZUP_MM_CRANK_X`, and validated `CUSTOM` orthogonal matrices with automated CAD-axis & scale verification.
- **Entry Criteria**: M4 Geometry Registry schema loader active and green.
- **Exact Files Touched**:
  - `web/geom_physics_mapper.js`: Add `FACTORY_OPTION_A_X_AXIAL` to `COORD_PRESETS`; enforce strict orthogonality (`||R^T R - I||_inf < 1e-9`) and handedness (`det(R) = +1`, rejecting reflections) plus unit scaling verification (`mm -> m = 0.001`).
  - `tools/gen_test_engine_glb.py`: Add an Option-A (`+X` crank axial, `+Z` up, `m` or `mm`) GLB fixture generator for automated cross-frame closure tests.
  - `web/glb_rig_adapter.js`: Support `restPoseMode` (`assembled_theta0`, `local_origin`, `cad_zero`) cleanly from registry metadata rather than implicit heuristic offsets.
  - `tests/test_geom_physics_layer.mjs`: Expand G-series geometry tests (`G8`: `FACTORY_OPTION_A_X_AXIAL` closure error `< 1e-12 m` and zero reflection/shear across all joints).
- **Zero-Malloc / Determinism Guardrails**: `CoordAdapter` computes static `THREE.Matrix4` / transform tables on asset load only. Zero changes to C99 physics core.
- **Verification Gates**:
  - `make test_geom` (`G1..G8` PASS, closure error `< 1e-12 m`)
  - Automated multi-frame round-trip test proving `I4`/`V6`/`V8` articulated kinematics match bit-for-bit across `ENGINE_Z_AXIAL`, `FACTORY_OPTION_A_X_AXIAL`, and `AUTOCAD_ZUP_MM_CRANK_*`.
- **Rollback Safety**: Frame transforms are table-driven in `COORD_PRESETS` and validated before mounting the rig; failed validation falls back to procedural canonical wire-frame view safely.

---

## M6: End-to-End CAD/STEP -> GLB Pipeline & Asset Integration

- **Depends On**: M5 complete
- **Objective**: Establish reproducible offline CAD/STEP -> HM-Part-Factory -> `.GLB` + Geometry Registry asset pipeline (`tools/`) and verify multi-layout (`I4`, `V6`, `V8`, custom V/boxer) GLB assembly mounting without per-engine custom code.
- **Entry Criteria**: M5 `FACTORY_OPTION_A_X_AXIAL` and `AUTOCAD_ZUP_*` coordinate gates green.
- **Exact Files Touched**:
  - `tools/cad_to_glb_pipeline.py` (new): Validates hierarchy, applies quantization/axis checks, checks mesh/pivot names against `ENGINE_SPEC_SCHEMA.json` layout (`nCylinders`, banks, valvetrain type), computes `glbSha256`, and outputs synchronized `.glb` + `.registry.json`.
  - `web/glb_loader.js`, `web/glb_rig_adapter.js`, `web/app.js`: Support bundled `.glb` + paired registry autoload when selecting an Engine Spec profile; unify WebGL resource disposal on profile/asset swap cleanly (no GPU memory leak).
  - `web/assets/`: Add verified Option-A multi-cylinder GLB + registry fixtures alongside AutoCAD Z-up fixtures.
- **Zero-Malloc / Determinism Guardrails**: Offline Python/CLI tooling only; runtime `GlbLoader` parses statically into Three.js buffers on profile switch, never in `rAF`.
- **Verification Gates**:
  - Pipeline regression tests generating GLBs from synthetic/STEP-derived specs and mounting them in Three.js headless tests (`tests/test_geom_physics_layer.mjs`).
  - SHA-256 verification match between `assetMetadata.glbSha256` and loaded buffer.
- **Rollback Safety**: Unchanged C99 core; procedural Three.js fallback remains cleanly selectable in `web/app.js`.

---

## M7: Unified Read-Only Physics-Sync 3D & Volumetric Flow/Thermal Animation

- **Depends On**: M3 (`StateBuffer`) + M6 (`GlbRigAdapter` + Registry) + [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)
- **Objective**: Retire the duplicate procedural JS mount/vibration code (`web/app.js:1914-2058`), drive ALL 3D visuals (GLB & procedural fallback, 6-DOF block/head vibration, 1D wave shaders, exhaust thermal glow, spark plasma, spray cone) strictly through interpolated read-only `SIM5` v2 snapshots and declarative `shaderHooks`.
- **Entry Criteria**: M3 interpolated `StateBuffer` and M6 validated `GlbRigAdapter` green.
- **Exact Files Touched**:
  - `web/app.js`: Refactor `update3DSceneFromPose()` (`lines 1914-2058`) so both procedural fallback meshes and GLB rigs consume interpolated `PhysicsPoseMapper` + `CoordAdapter` transforms, completely removing `view3d.rollAngle` JS spring-damper math and fake `Math.sin(thetaCrank * 2.0)` jitter (`DR-006`).
  - `web/glb_rig_adapter.js`: Drive `shaderHooks` (runner wave DataTexture `1D` wave shaders, cylinder combustion flash, exhaust manifold blackbody emission from `exhTempK`, coolant/oil flow shaders) strictly via uniform buffers fed from interpolated Layer 5 snapshots.
  - `web/audio_worklet.js`: Verify monotonic ring consumption and optional pitch-free high-RPM continuity under `SIM5` v2.
- **Zero-Malloc / Determinism Guardrails**: Per-frame Three.js render path updates uniform scalars, `DataTexture.needsUpdate`, and pre-allocated `Matrix4`/`Quaternion`/`Vector3` temporaries only (`0` heap allocations per `rAF`).
- **Verification Gates**:
  - `make test_wave`, `make test_geom`, `node tests/test_audio_3b.mjs`
  - New `tests/test_render_zero_physics.mjs`: Verifies interpolated render across `2*pi` / `4*pi` wrap points maintains exact crank/piston/conrod/valve closure (`< 1e-12 m`), and matches 6-DOF C99 `BalanceMountState` identically in GLB and procedural views.
- **Rollback Safety**: `app.js` procedural fallback mesh geometry remains available via toggle switch (`view3d.useGlb`) while still reading the unified read-only `PhysicsPoseMapper`.

---

## M8: Multi-Rate Synchronization, Telemetry Recorder & Deterministic Replay

- **Depends On**: M3 (`SIM5` v2 + `MasterClock` + `SimEvent`) + M7 complete + [DR-004](DECISION_REQUESTS/DR-004_snapshot_interpolation_and_sim5_v2.md)
- **Objective**: Parameterize `MasterClock` cadence cleanly (`1D` runner divider from config instead of hardcoded `clk.tick % 2`), implement deterministic input-command logging, binary/CSV/JSON telemetry recording, FNV-1a/SHA-256 checkpoint verification, and time-scrubbed replay playback across WASM and Native WS.
- **Entry Criteria**: M7 complete; M3 `tick_u64` & `SimEvent` streams verified.
- **Exact Files Touched**:
  - `src/core_env_clock.{c,h}`, `src/sim_orchestrator.{c,h}`: Parameterize `MasterClockCfg` dividers cleanly (preserving `dt_ns = 50000` default and `100 us` 1D default via config). Expose deterministic FNV-1a/SHA-256 periodic state digest helper and deterministic replay/reset hook (`cmd_24B` timestamped injection at exact `tick_u64`).
  - `src/native_ws_server.c`, `src/wasm_bridge.c`, `web/ws_bridge.js`: Expose replay/checkpoint digests and ring buffer export without dynamic allocation in C99 hot path.
  - `web/telemetry_recorder.js` (new), `web/app.js`, `web/index.html`: Add host circular/bounded capture UI for CSV telemetry export + deterministic `.hmreplay.json` input log (`{engineSpec, sha256, initialControls, cmdLog: [{tick_u64, cmd_24B}], checkpoints}`) + Play/Pause/Re-verify Replay mode showing live hash comparison (`LIVE_HASH == REPLAY_HASH`).
- **Zero-Malloc / Determinism Guardrails**: Command playback injects `cmd_24B` deterministically BEFORE `sim_cl_step_tick()` when `clk.tick == next_cmd.tick_u64`, making WASM and Native ARM64 execution bit-identical independent of host wall-clock jitter. Zero `malloc` in C99 recorder hooks.
- **Verification Gates**:
  - New `tests/test_replay_determinism.mjs` + C test: Record 30 seconds of transient sweep (throttle chirp, gear/load change, injected wire fault, cleared DTC) in Native WS server, replay command log in WASM (`engine_core.wasm`), assert SHA-256 match across all checkpoint ticks (`diff == 0.0`).
  - `make audit` & `verify_phase3_5c.py` PASS.
- **Rollback Safety**: Replay logging is opt-in observer state in JS host/bridge; simulation stepping runs identically with recorder idle.

---

## M9: Environmental Fidelity, Dyno Road-Load & Structural/Torsional Vibration Physics

- **Depends On**: M8 complete + [DR-006](DECISION_REQUESTS/DR-006_mount_solver_unification_and_ui_sync.md)
- **Objective**: Wire `DYNO_SPEED_HOLD` and `DYNO_VEHICLE_ROAD` (`src/core_env_clock.h`) cleanly to runtime controls and UI, upgrade transient crankshaft/flywheel torsional vibration beyond static `core_kin_torsional_gershgorin` eigen-bounds, and model environmental chassis excitation / thermal altitude coupling end-to-end.
- **Entry Criteria**: M8 deterministic replay & multi-rate sync green; DR-006 single-mount authority active.
- **Exact Files Touched**:
  - `src/core_env_clock.{c,h}`: Extend ISA moist-air ambient + road load solver (`grade`, `headwind`, synthetic road roughness displacement excitation `z_road(t)` into mounts, transmission gear ratios & clutch slip).
  - `src/core_flywheel_starter.{c,h}`, `src/core_pulley_damper.{c,h}`, `src/core_balance_mount.{c,h}`, `src/sim_orchestrator.{c,h}`: Implement coupled 2-mass/multi-mass crankshaft torsional compliance (`theta_crank`, `theta_flywheel`, `theta_damper` RK4/symplectic step) feeding realistic torsional damper heating, clutch engagement shock, and 6-DOF mount reaction torques + structural NVH spectrum into audio/3D/knock-background channels.
  - `src/wasm_bridge.c`, `src/native_ws_server.c`, `web/ws_bridge.js`, `web/app.js`, `web/index.html`: Expose dyno modes (`FREE_NEUTRAL`, `BRAKE_LOAD`, `SPEED_HOLD`, `VEHICLE_ROAD`), gear/grade/ambient altitude/humidity controls in dashboard and `CMD_*` / `ENGINE_SPEC_SCHEMA.json`.
- **Zero-Malloc / Determinism Guardrails**: Fixed small-DOF (`<= 4` inertial nodes + 6-DOF mount) static state integrated inside `50 us` `cl_step_fast()`; stability criteria verified mathematically (`dt_torsional < 0.2 / omega_n`) and documented in `docs/`.
- **Verification Gates**:
  - Standalone & integrated `test_env_clock`, `test_balance` (`B1..B5` + road/chassis excitation gate), `test_pulley_damper`, and torsional natural frequency sweep verification comparing runtime FFT peak against analytical `core_kin_torsional_gershgorin()` bounds.
  - `make audit` & all Workstream A/B gates PASS.
- **Rollback Safety**: New `DynoMode` and torsional compliance parameters default cleanly via `ENGINE_SPEC_SCHEMA.json` backward-compatible presets (`DYNO_BRAKE_LOAD` rigid-crank fallback toggle for baseline regression checks).

---

## M10: Experimental Validation Suite & Hardware-In-the-Loop (HIL) Gateway

- **Depends On**: M9 complete + M3 ([DR-005](DECISION_REQUESTS/DR-005_ecu_signal_purity_and_hil_boundary.md) pure electrical ECU boundary enforced)
- **Objective**: Replace simulated virtual ECU (`EcuFoundationState` + `EcuCtrlState`) optionally with an external real-time HIL interface over deterministic lockstep UART/CAN/UDP-HIL framing while running quantitative experimental dynamometer validation benchmarks against published/test-cell ICE datasets.
- **Entry Criteria**: M3 Layer 4 signal purity verified (`0` plant SI peeks); M8 replay verified; M9 road/dyno loads active.
- **Exact Files Touched**:
  - `src/hil_bridge.{c,h}` (new, host/native daemon side, outside zero-malloc real-time inner physics step if sockets/serial I/O used, OR static ring-buffered POSIX poll in `native_ws_server.c` companion): Serializes Layer 4 electrical sensor outputs (CKP VR waveform/edges, CMP Hall edges, MAP/MAF/O2/TPS/CLT/IAT/APP1/APP2/OilP/RailP/BoostP voltages, knock piezo RMS, shunt currents) and consumes external ECU hardware/FMU actuator electrical pulses (`IGN_dwell[0..15]`, `INJ_pw[0..15]`, `ETC_pwm`, `WG_pwm`, `SCV_pwm`).
  - `src/sim_orchestrator.{c,h}`: Add `ECU_SOURCE_INTERNAL_SIL` vs `ECU_SOURCE_EXTERNAL_HIL` switch using identical Layer 4 `HarnessIn`/`HarnessOut` electrical structures.
  - `verification/exp_validation/` (new): Automated Python validation scripts comparing C99 digital twin outputs (motoring/firing P-theta traces, IMEP/BMEP, BSFC islands, knock retard response, coolant warmup curve, manifold wave tuning, idle PID step response) against documented empirical reference envelopes.
  - `tools/hil_bench_runner.py` (new): Closed-loop HIL loopback harness (running external Python/ECU process over localhost UDP/pipe simulating real ECU latency & jitter checks).
- **Zero-Malloc / Determinism Guardrails**: `src/hil_bridge` keeps static pre-allocated packet structs; `SIL` mode remains 100% deterministic. Under real-time `HIL` mode, step-deadline overruns increment deterministic `SIM_WARN_HIL_OVERRUN` telemetry counters cleanly without corrupting physics integrators.
- **Verification Gates**:
  - Software loopback HIL verification proving an external out-of-process reference ECU driving Layer 4 electrical signals reproduces internal SIL IMEP/AFR/OBD-DTC behavior within specified tolerances.
  - Quantitative M10 validation report documenting RMS error tolerances (`IMEP`, `P_max`, crank angle of `P_max`, VE, emissions trend) under `verification/`.
  - `make audit` + all full-repo C/WASM/WS suites PASS.
- **Rollback Safety**: `ECU_SOURCE_INTERNAL_SIL` remains default; `HIL` compilation/mode isolated cleanly behind explicit server config flag without affecting WASM client builds (`wasm32` targets remain self-contained).

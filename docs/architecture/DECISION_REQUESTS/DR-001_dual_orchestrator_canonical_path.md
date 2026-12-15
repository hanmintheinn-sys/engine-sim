# Decision Request DR-001: Canonical Runtime Orchestrator Path (`SimState` vs. `SimClosedLoop`)

- **Status**: `[APPROVED — Option A (2026-12-15)]`
- **Date**: 2026-12-15
- **Scope**: Layer 1 (Simulation Infrastructure), Layer 3 (Universal Physics Core), Layer 5 (Physics State Interface)
- **Milestones Impacted**: M1, M2, M3, M8

## 1. Problem / Conflict
The repository currently contains **two parallel, partially incompatible simulation orchestrators** inside `src/sim_orchestrator.h` and `src/sim_orchestrator.c`, switched at runtime by `g_active_mode` in `src/wasm_bridge.c:38`:

1. **`SimState` (`g_active_mode = 0`, ~6 MB struct)** — `src/sim_orchestrator.h:52-115`, `src/sim_orchestrator.c:378-1399`:
   - Uses `core_cyl0d` + `core_comb` + NASA-7 9-species real-gas thermodynamics (`core_thermo`), all 6 `EcuFuelMode` variants (`SI_PFI`, `CRDI_DIESEL`, `SI_GDI`, `CI_VE_ROTARY`, `CI_INLINE_PUMP`, `CI_PDE_EUI`) with Multi-Wiebe burn and fuel evaporation cooling (`core_ecu.h:20-27`, `sim_orchestrator.c:62-77, 1058-1180`), `SilBench` (`sensor_core.c`), `Pipe1D` (`pipes[16]`, `plenums[4]`), and `Table2D16x16` (`EcuState`).
   - **Gaps**: Lacks `MasterClock`, double-buffered socket bus, `HarnessState`, `ElecPowerSystem`, `CoolingState`, `OilSystemState`/`OilCircuitState`/`BearingGeom`, `BlockHeadState`, `BalanceMountState` (6-DOF), `SmokeEmissionsState`, 17-DTC OBD-II (`EcuFoundationState`), and 20 kHz oscilloscope ring (`WASM_SCOPE_CAP`).
2. **`SimClosedLoop` (`g_active_mode = 1`, default active path)** — `src/sim_orchestrator.h:303-435`, `src/sim_orchestrator.c:1405-3258`, `src/native_ws_server.c:1060`:
   - Uses deterministic `MasterClock` (`50 us / 1 ms / 10 ms`), double-buffered `SimClSocketBus` (`sock_cur`/`sock_next`), `HarnessState`, `EcuFoundationState` (17 DTCs), `EcuCtrlState` (`6x5` maps), `BalanceMountState`, `CoolingState`, `OilSystemState`, `BlockHeadState`, `SmokeEmissionsState`, `Pipe1D` runners (`pipe_in[16]`, `pipe_ex[16]`), and 20 kHz oscilloscope.
   - **Gaps / Divergences**:
     - Uses simplified air-only variable-`cv` combustion `core_combustion.c:14-16,155-158` (`cb_cv(T)`, constant `CB_R_GAS = 287.058`) instead of NASA-7 9-species `core_thermo` (`core_cyl0d`).
     - Supports only 2 engine types (`ECUC_ENG_SI_GASOLINE`, `ECUC_ENG_CI_DIESEL` in `core_ecu_control.h:15-18`) rather than all 6 `EcuFuelMode` modes.
     - Bypasses `SilBench` / `sensor_core.c` and `actuator_core.c`, causing `src/wasm_bridge.c:887-914` to synthesize SIL sensor indices `0..10` manually (including an analytic formula for Rail Pressure `case 4`).
     - Parameter drift between init paths: `sim_init()` hardcodes diesel `CR = 16.5`, `m_piston = 0.35 kg`, `m_rod = 0.50 kg` (`src/sim_orchestrator.c:394-395`), whereas `sim_cl_reset()` hardcodes diesel `CR = 17.5`, `m_piston = 0.38 kg`, `m_rod = 0.55 kg` (`src/sim_orchestrator.c:2728-2729`).
     - `wasm_bridge.c`, `native_ws_server.c`, and `web/ws_bridge.js` must maintain dual getters, dual command opcodes (`CMD_CL_*` vs `CMD_SIM_*`), and dual UI branches (`web/app.js:338, 2584-2650`).

## 2. Evidence
- `src/sim_orchestrator.h:52-115` (`SimState`) vs `src/sim_orchestrator.h:303-435` (`SimClosedLoop`)
- `src/wasm_bridge.c:15-16, 38` (`g_sim`, `g_cl`, `g_active_mode`)
- `src/core_combustion.c:14-16, 155-158` (`cb_cv`, `CB_R_GAS`) vs `src/core_thermo.h:10-108` & `src/core_cyl0d.h:25-90`
- `src/sim_orchestrator.c:392-397` vs `src/sim_orchestrator.c:2726-2730`
- `src/native_ws_server.c:156-178` (`CMD_CL_*` vs `CMD_SIM_*`)

## 3. Options Considered
- **Option A — Promote `SimClosedLoop` as Single Canonical Orchestrator (with NASA-7 + 6 Fuel Modes Migrated In)**:
  - Keep `SimClosedLoop` (`MasterClock` + `SimClSocketBus`) as the sole production digital-twin orchestrator; upgrade its cylinder solver to use `core_thermo` (NASA-7) and all 6 `EcuFuelMode` Multi-Wiebe modes + optional fast MVEM flag, and deprecate `SimState` (`g_active_mode=0`) once P/T/K/E + U4A parity gates run against the unified orchestrator.
  - *Trade-offs*: Eliminates dual-bridge code (`~40%` reduction in bridge surface), unifies state contract, preserves all Workstream A/B and Phase 5C guarantees; requires M1/M3 migration tests to prove NASA-7 integration keeps `test_5c` and `test_ws_a` green.
- **Option B — Retain Both Orchestrators Permanently with Shared Config & Telemetry Header**:
  - Keep `SimState` for fast P/T/K/E/U4A research and `SimClosedLoop` for full twin simulation, wrapping both behind a common config loader and state snapshot.
  - *Trade-offs*: Zero short-term migration risk to P/T/K/E, but perpetuates duplicated physics, duplicated bridge exports, divergent thermodynamic accuracy (`core_thermo` vs `cb_cv`), and UI mode confusion.
- **Option C — Keep `SimState` as Canonical and Port Closed-Loop Subsystems Into It**:
  - Port `MasterClock`, `HarnessState`, `BalanceMountState`, etc., into `SimState`.
  - *Trade-offs*: High churn on `SimState` threatens signed-off Workstream C/D & Phase 3A/4A invariants directly.

## 4. Recommended Option
**Option A** — Designate `SimClosedLoop` as the single canonical Twin orchestrator in M1–M3, preserve `SimState` frozen as a legacy verification harness only if needed for `test_p/t/k/e_series` until `core_thermo` + 6-mode `EcuFuelMode` parity is proven inside `SimClosedLoop`, and unify all runtime bridge contracts around one state path.

## 5. Lead Architect Sign-Off & Guardrails
- **Approved Option**: Option A (2026-12-15)
- **Binding Guardrails**: `SimClosedLoop` is the canonical Twin orchestrator; `SimState` remains frozen as a legacy verification harness until NASA-7 + 6-mode `EcuFuelMode` parity is proven in `SimClosedLoop`.

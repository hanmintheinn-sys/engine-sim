# Decision Request DR-002: Host-to-C99 Universal Engine Spec ABI & Capacity Alignment

- **Status**: `[APPROVED — Option A (2026-12-15)]`
- **Date**: 2026-12-15
- **Scope**: Layer 2 (Universal Engine Configuration), Layer 3 (Physics Core), Layer 4 (Virtual ECU)
- **Milestones Impacted**: M2

## 1. Problem / Conflict
Target Architecture v1.1 Layer 2 mandates JSON-driven Universal Engine Profiles parsed in Host JS/Python at init-time **only**, lowered into fixed-size POD structs / flat buffers with **zero `malloc` inside the C99 core**. Currently:
1. Engine geometry, valve timing, runner lengths/diameters, battery/starter constants, material volumes, and ECU lookup maps are hardcoded in C99:
   - `sim_init()` (`src/sim_orchestrator.c:392-430`)
   - `sim_cl_reset()` (`src/sim_orchestrator.c:2724-2820`)
   - `cl_init_1d_runners()` (`src/sim_orchestrator.c:2002-2020`)
   - `core_ecuc_init()` (`src/core_ecu_control.c:76-156`)
   - `core_bh_init()` (`src/core_block_head.c:78-100`)
   - Unused Phase 5A editable structs exist (`CrankEditableCfg` in `src/core_kin.h:192-214`, `ValvetrainEditableCfg` in `src/core_valve_kin.h:83-98`) but are not exposed across WASM/WS or `Makefile` tests.
2. **Array-Capacity & Table Mismatch Conflicts**:
   - `KIN_MAX_CYL = 16` (`src/core_kin.h:11`) vs. `FAULT_MAX_CYL = 8` (`src/sil_faults.h:7`) — `SilPartFaults` cannot represent cylinders `8..15`.
   - `EcuState` (`src/core_ecu.h:11, 71-75`) uses `Table2D16x16` (`16x16` maps), whereas `EcuCtrlState` (`src/core_ecu_control.h:11-12, 30-34`) uses fixed `ECUC_RPM_BINS = 6`, `ECUC_LOAD_BINS = 5`.
3. **Validation Rule Conflict**: `core_combustion.c`, `core_ecu_control.c`, and `sim_cl_init()` silently replace invalid/out-of-range inputs with hardcoded defaults (e.g., `src/core_combustion.c:43-45`, `src/sim_orchestrator.c:2675`), whereas Target Architecture v1.1 requires strict schema bounds and C99 `SIM_ERR_CONFIG` rejection without silent clamping.

## 2. Evidence
- `src/sim_orchestrator.c:392-430, 2002-2020, 2724-2820`
- `src/core_kin.h:11, 192-214`, `src/core_valve_kin.h:83-98`
- `src/sil_faults.h:7` (`FAULT_MAX_CYL = 8`)
- `src/core_ecu.h:11` (`ECU_TBL_N = 16`) vs `src/core_ecu_control.h:11-12` (`ECUC_RPM_BINS = 6`, `ECUC_LOAD_BINS = 5`)
- `Makefile:270-275` (`make audit` zero-malloc check)

## 3. Options Considered
- **Option A — Static Linear-Memory `EngineProfilePOD` Staging Buffer + Explicit C99 Validator**:
  - Define a versioned, `double`-aligned C99 POD struct `EngineProfilePOD` (`CORE_STATIC_ASSERT` stride/alignment checked) backed by a static staging buffer in WASM/WS (`_wasm_get_engine_spec_ptr()`, `CMD_LOAD_ENGINE_SPEC`). Host JS/Python validates JSON against `ENGINE_SPEC_SCHEMA.json`, lowers to little-endian `EngineProfilePOD`, and calls `sim_cl_init_from_spec()`. C99 validates all physical invariants (`SIM_ERR_CONFIG` on failure, zero silent clamping). Align `FAULT_MAX_CYL` to `KIN_MAX_CYL = 16` and standardize ECU calibration maps to `ECU_TBL_N = 16` (supporting active bin count `<= 16`).
  - *Trade-offs*: Zero malloc, identical binary ABI across WASM and Native WS, preserves `make audit` cleanly; requires fixed `sizeof(EngineProfilePOD)` versioning.
- **Option B — Granular Per-Parameter Setter RPCs Over WASM/WS**:
  - Add 60+ `_wasm_set_*` functions and WS opcodes to mutate parameters individually after default init.
  - *Trade-offs*: High RPC chattiness, non-atomic partial configuration states, hard to validate cross-field invariants (e.g., `l > r + |e|`), bloats `SIM5` command opcodes.
- **Option C — Embedded C99 JSON Parser on Static Arena**:
  - Parse JSON directly in C99 using a fixed token buffer.
  - *Trade-offs*: Directly violates Target Architecture v1.1 Layer 2 ("JSON Spec parsed in Host JS/Python init-time ONLY") and increases C99 attack surface / binary size.

## 4. Recommended Option
**Option A** — Single atomic `EngineProfilePOD` staging buffer lowered from `ENGINE_SPEC_SCHEMA.json` in Host JS/Python, paired with strict C99 `SIM_ERR_CONFIG` validation, `FAULT_MAX_CYL = 16`, and unified `16x16` (variable-count `n_rpm_bins`/`n_load_bins <= 16`) ECU tables.

## 5. Lead Architect Sign-Off & Guardrails
- **Approved Option**: Option A (2026-12-15)
- **Binding Guardrails**: JSON spec parsing & strict range validation occur in Host JS/Python init-time ONLY (reject out-of-range, no silent clamping); C99 receives static `EngineProfilePOD` with `SIM_ERR_CONFIG` validation, `FAULT_MAX_CYL = 16`, and up to `16x16` ECU maps.

# Decision Request DR-006: Authoritative Rigid-Body Mount Solver Unification & 3D Scene Binding

- **Status**: `[APPROVED — Option A (2026-12-15)]`
- **Date**: 2026-12-15
- **Scope**: Layer 3 (Mechanical / Mounts), Layer 6 (Geometry & Animation), Layer 7 (Presentation)
- **Milestones Impacted**: M1, M6, M7, M9

## 1. Problem / Conflict
1. **Four Separate Engine Mount / Shake Solvers Coexist**:
   - `PulleyDamperState` (`src/core_pulley_damper.h:49-53`) integrates a 1-DOF vertical mount (`y_mount_m`, `v_mount_ms`, `a_mount_ms2`).
   - `BlockHeadState` (`src/core_block_head.h:95-96, 107-108`) integrates a second 1-DOF vertical mount (`y_mount_m`, `v_mount_ms`, `a_mount_ms2`) driven by `crank_F1_shaking_N` (`sim_orchestrator.c:2591`).
   - `BalanceMountState` (`src/core_balance_mount.h:92-102`) integrates the full 6-DOF rigid-body mount solver (`disp_x/y/z`, `roll_z`, `pitch_x`, `yaw_y`) with 4 triaxial elastomer mounts (`BM_MAX_MOUNTS = 4`).
   - `web/app.js:2026-2050` (`update3DSceneFromPose`) integrates yet a fourth JS-only procedural spring-damper roll (`view3d.rollAngle`) plus synthetic harmonic shake (`Math.sin(thetaCrank * 2.0) * 0.00035`) for the fallback Three.js procedural mesh, while `updateGlbRigFromPose` (`web/app.js:3542-3574`) reads C99 `BalanceMountState` via `PhysicsPoseMapper`.
   - `sim_cl_set_engine_fault(CL_FAULT_MOUNT_TORN)` (`src/sim_orchestrator.c:3226-3230`) sets `fault_mount_torn` across all three C structs simultaneously (`bal_mount_cfg`, `block_head.cfg`, `pulley.cfg`).
2. **Pre-existing Frontend Scope Defect Observed During Audit**:
   - In `web/app.js:3529`, `const selWave = document.getElementById('sel-glb-wave');` is declared inside `loadGlbArrayBuffer()`, whereas `initGlbRigUI()` (`web/app.js:3671`) references `if (selWave)` without declaring `selWave` in `initGlbRigUI` scope (ES module strict mode throws `ReferenceError` on page boot).

## 2. Evidence
- `src/core_pulley_damper.h:49-53`, `src/core_block_head.h:107-108`, `src/core_balance_mount.h:92-102`
- `src/sim_orchestrator.c:1609, 1620-1623, 2591, 3226-3230`
- `web/app.js:2026-2050, 3529, 3553-3559, 3671`

## 3. Options Considered
- **Option A — Single Authoritative C99 `core_balance_mount` 6-DOF Solver + Unified `PhysicsPoseMapper` Presentation**:
  - Make `BalanceMountState` the sole rigid-body mount solver in C99 (retire duplicate 1-DOF `y_mount_m` integration inside `PulleyDamperState` and `BlockHeadState`, keeping `BlockHeadState` strictly for thermal soak + 2 kHz structural knock modal acceleration `a_knock_sensor_ms2`), drive both the procedural 3D view and GLB rig from `PhysicsPoseMapper` 6-DOF outputs, and fix `selWave` scoping in `web/app.js` during M1/M6 cleanup.
  - *Trade-offs*: Eliminates redundant ODE integrations and guarantees procedural and GLB views display identical C99 6-DOF mount physics.
- **Option B — Keep `BlockHeadState` 1-DOF Mount Internally and Use `BalanceMountState` Only for 3D**:
  - *Trade-offs*: Wastes CPU on conflicting mount ODEs with differing natural frequencies/damping (`k_mount_Nm = 1.1e6` in `core_block_head.c:95` vs `ky_each` ~13.8 Hz in `core_balance_mount.c:195`).

## 4. Recommended Option
**Option A** — Unify rigid-body mount dynamics solely in `core_balance_mount` and drive all Three.js views (procedural and GLB) read-only from `PhysicsPoseMapper`.

## 5. Lead Architect Sign-Off & Guardrails
- **Approved Option**: Option A (2026-12-15)
- **Binding Guardrails**: Single authoritative `core_balance_mount` 6-DOF mount solver + unified read-only `PhysicsPoseMapper` UI binding (retire JS fake mount shake, fix `selWave` scope bug).

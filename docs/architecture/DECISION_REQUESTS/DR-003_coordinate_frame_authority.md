# Decision Request DR-003: Coordinate Frame Authority (`ENGINE_Z_AXIAL` vs. `FACTORY_OPTION_A_X_AXIAL`) & Procedural Scene Alignment

- **Status**: `[APPROVED — Option A (2026-12-15)]`
- **Date**: 2026-12-15
- **Scope**: Layer 6 (Geometry & Animation)
- **Milestones Impacted**: M4, M5, M6, M7

## 1. Problem / Conflict
1. **Coordinate Frame Authority**:
   - The C99 Physics Core (`src/core_balance_mount.h:11-16`, `src/core_kin.c`) and Three.js Twin runtime (`web/geom_physics_mapper.js:9-13`) define the **Canonical Engine Frame** as: `+X` lateral right, `+Y` inline cylinder bore up, `+Z` crankshaft front-to-rear (meters, radians).
   - External CAD/STEP/HM-Part-Factory assets use differing conventions: `AUTOCAD_ZUP_MM_CRANK_Y`, `AUTOCAD_ZUP_MM_CRANK_X` (`web/geom_physics_mapper.js:23-35`), or Proposal v1.1 **Option-A Factory Frame** (`+X` crank axial, `+Z` up).
2. **Regex Discovery & Heuristic Pivots**:
   - `web/glb_rig_adapter.js:20-46, 572-610` binds CAD nodes using regex patterns (`SINGLE_ROLE_DEFS`, `CYL_ROLE_DEFS`), infers rotating shaft pivots via bounding-box centroids (`computeEngineBBoxCenter`, `web/glb_rig_adapter.js:205, 650`), and hardcodes valve deck height `yDeck = mapper.crankRM + mapper.conrodLM + 0.028` (`web/glb_rig_adapter.js:724`) when `rig_manifest.json` lacks explicit metadata.
3. **Dual Procedural vs. GLB Animation Paths**:
   - `web/app.js:1914-2058` (`update3DSceneFromPose`) runs its own hardcoded procedural Three.js scene update loop (including a JS-only spring-damper roll calculation `view3d.rollAngle` and synthetic `Math.sin(thetaCrank * 2.0)` vibration at lines `2027-2050`), while `updateGlbRigFromPose` (`web/app.js:3542-3574`) routes through `PhysicsPoseMapper` and `GlbRigAdapter` reading C99 `BalanceMountState`.
   - Observed defect in `web/app.js:3529` vs `3671`: `const selWave` is declared inside `loadGlbArrayBuffer` (`line 3529`) rather than `initGlbRigUI` (`line 3671`), creating an unguarded reference in strict ES module scope.

## 2. Evidence
- `src/core_balance_mount.h:11-16`
- `web/geom_physics_mapper.js:9-36` (`COORD_PRESETS`, `CoordAdapter`)
- `web/glb_rig_adapter.js:20-46, 205-229, 640-725`
- `web/app.js:1914-2058, 3529, 3542-3574, 3671`
- `tools/gen_test_engine_glb.py:3-8`

## 3. Options Considered
- **Option A — Retain Canonical `ENGINE_Z_AXIAL_Y_UP_M` in Physics Core & Enforce Declarative Geometry Registry SO(3) Transform at Asset Load**:
  - Keep C99 Physics Core and Three.js Twin runtime strictly in `ENGINE_Z_AXIAL_Y_UP_M` (`+X` right, `+Y` up, `+Z` crank). Require CAD assets (including Option-A `+X` axial and AutoCAD Z-up mm) to declare `GEOMETRY_REGISTRY_SCHEMA.json` with validated `det = +1` `basisMatrix3x3`, `unitScaleToMeters`, explicit `components[]` roles, `joints[]`, and `pivotMode` (`origin`, `explicit_local`, or `bbox_center`). Keep regex matching only as a deprecated fallback in the interactive Node Mapper UI. Unify procedural fallback animation to consume `PhysicsPoseMapper` (retiring JS-only fake mount roll).
  - *Trade-offs*: Zero impact on verified C99 kinematics/6-DOF balance gates (`K1-K6`, `B1-B5`, `G1-G7`); cleanly isolates CAD authoring conventions in Layer 6.
- **Option B — Migrate C99 Physics Core to Option-A (`+X` Crank Axial, `+Z` Bore Up)**:
  - Rewrite `core_kin.c`, `core_balance_mount.c`, `PoseFrame`, and tests to Option-A axes.
  - *Trade-offs*: Massive regression risk to signed-off Workstream C (`K1-K6`) and Balance/Mount (`B1-B5`) equations and Three.js Y-up conventions.
- **Option C — Keep Regex Auto-Binding + BBox Heuristics Permanently**:
  - Rely on `SINGLE_ROLE_DEFS` / `CYL_ROLE_DEFS` regexes without requiring a Geometry Registry.
  - *Trade-offs*: Breaks silently on arbitrary OEM CAD/STEP naming or asymmetric/off-center rotating parts where bbox center != shaft axis.

## 4. Recommended Option
**Option A** — Keep `ENGINE_Z_AXIAL_Y_UP_M` authoritative inside Physics Core + Three.js Twin scene, mandate `GEOMETRY_REGISTRY_SCHEMA.json` (with explicit `FACTORY_OPTION_A_X_AXIAL` basis preset) for M4–M6, and unify procedural + GLB rendering onto `PhysicsPoseMapper` in M7.

## 5. Lead Architect Sign-Off & Guardrails
- **Approved Option**: Option A (2026-12-15)
- **Binding Guardrails**: `ENGINE_Z_AXIAL_Y_UP_M` is authoritative in Physics Core + Three.js scene; CAD/Option-A assets require validated `det = +1` SO(3) `basisMatrix3x3` via `GEOMETRY_REGISTRY_SCHEMA.json`.

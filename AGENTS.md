# AGENTS.md — Engine Physics Engineering Constitution

## 1. Verify First, Document Second
- Before updating specification documents, write and run reference verification scripts inside `verification/`.
- Never fabricate or estimate measured test numbers; report exact terminal outputs.

## 2. Clean-Room & Citation Discipline
- Never copy-paste GPL/LGPL source code verbatim. Derive equations from first principles.
- Tag every non-trivial constant or empirical bound with `[VERIFIED: <source>]` or `[ASSUMED: <justification & range>]`.

## 3. Non-Negotiable Physics & Numerical Invariants
- Strict SI units everywhere inside the core (m, kg, s, Pa, K, J, W, N·m, rad, rad/s).
- Zero `malloc`/`free` inside time-stepping loops; flat pre-allocated C99 structs.
- `double` (float64) for all state variables, accumulators, and integrators; no `-ffast-math`.
- Fixed-step deterministic integration; never clamp `omega` inside intermediate RK4 stages.
- Positive slider-crank gas torque: `tau_gas = -(p - p_atm) * A_p * (ds/dtheta) = (p - p_atm) * (dV/dtheta)`.
- Sum crankpin forces as vectors on shared pins; never scalar-sum magnitudes.

## 4. Scope Discipline
- Do not modify signed-off Workstreams A (§4) or B (§5) equations/tables except explicitly requested carry-over errata.

## 5. Workstream A / B Build Targets & Runtime Invariants
- Verification & build targets: `make all`, `make server`, `make wasm`, `make audit`, `make test` (`P/T/K/E`), `make test_3a`, `make test_4a`, `make test_4b`, `make test_5c`, `make test_ws_a`, `make test_ws_b`, `make test_wasm`, `make test_server`, plus `verification/verify_phase3_5c.py`.
- 1D Runner & CFL invariants (Workstream A): `PIPE_MIN_RUNNER_CELLS = 4`, 8-cell default SI/CI intake & exhaust runners (M10: deterministic adaptive 8->6 only n_cyl>=8 & rpm>=4500, back at <=3800, conservative remap), `max_substeps = 64`, final-substep ceiling `CFL <= 0.95` latching `SIM_WARN_CFL_SAT` (`1u << 17`).
- Extended OBD-II & Harness invariants: `ECU_DTC_MAX = 18` (`17` active DTCs `1..17`), `HPIN_CLT` differential 2-wire NTC return (`is_differential = 1` in `sim_cl_reset`), adaptive knock-mode substepping in `core_block_head.c` (`dt_stab = 0.5 / omega_n`, `sub` in `[8, 8192]`) with `!isfinite` guards in `es_clamp` and `hr_clamp`.
- Native ARM64 `SIM5` v1 WebSocket vs. WASM parity invariants (Workstream B): `1936 B` fixed telemetry header/blocks (`5a..5f` trailing sections with extended DTCs `8..dtcMax-1` + extended SIL `6..10`), `24 B` LE commands `CMD_*` `1..20`, strict payload bounds checks before heap writes, and zero missing/stubbed `_wasm_*`/`_ws_*` methods in `web/ws_bridge.js`.

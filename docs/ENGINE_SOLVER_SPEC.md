# Engine Physics Solver Specification

**Target:** C99 (native + Emscripten/WASM) core, ES-module JavaScript frontend
**Status:** Workstream A signed off (A.3); Workstream B signed off (A.5); Workstream C delivered (A.6); Workstream D delivered (A.7). All four solver workstreams specified and verified.
**Revision:** A.7 — 2026-12-12

**Changes in A.7 — Complete Spec (Workstream D §7 + Unified Bitmask Registry + I5 Erratum)**

1. **§7 updated to authoritative Workstream D scope:** crank/cam trigger wheel synthesis & decoder (`60-2`, `36-2`, `36-1`, `36-2+1` with half-speed cam sync, acceleration-compensated tooth-edge RPM & `SIM_WARN_SYNC_LOSS`, §7.1), flat `16×16` clamped Speed-Density VE (`Table2D16x16`), exact exponential Aquino (1981) `X-tau` wall-wetting & inverse compensator, and CRDI diesel fueling/rail dynamics with smoke-limit AFR clamp, governor cut & `0.0 s` coil dwell (§7.2), all 9 deterministic `SensorChannel` models with `0–5 V` / `0–3.3 V` OOR fault detection, dual-track TPS redundancy, UEGO transport ring, `[10°, 60°] ATDC` knock window gate & optional `xorshift64*` PRNG (`noise_std = 0` default, §7.3), unified conditional-integration / `dt`-scaled back-calculation anti-windup PID with LPF derivative-on-measurement for ETC (with limp-home return spring), ISC (`+spark`), and Boost (`TurboState.A_wg_cmd`, §7.4), Safe-Boot OFF contract + normative 8-step `sim_orchestrator` + unified collision-free **Warning/Error Bitmask Registry across Workstreams A–D** (§7.5), and flat C99 structs (`16×16` axes/tables, `EcuConfig`, `EcuState`, `SimState`) with `_Static_assert` ABI checks (§7.6). Verified by `verification/t_d.py` (**E1–E5 all PASS**, `verification/e_results_A7.json`).
2. **Carry-over errata fixed:** updated signed-off §6.2.1 `I5` (`1-2-4-5-3`) table row `pin_phase` from `0, 216, 288, 144, 72` to `0, 216, 144, 72, 288` so `(fire_offset + pin_phase) % 360 == 0` holds for all 5 cylinders (verified against `verification/t_c.py`), added the unified `SIM_WARN_*` / `SIM_ERR_*` bitmask table across A–D, and extended §8/§9 for **E1–E5**.

**Changes in A.6 — Workstream C added (§6) + four A.5 carry-over errata**

1. **§6 added in full:** exact slider-crank kinematics with `e_pin` wrist-pin offset
   and TDC/BDC shift (§6.1), 10 multi-cylinder layouts (`1CYL` through `V8`) with
   shaking balance and Phase-2 torsional ODE stability bounds (§6.2), Lagrangian
   variable-inertia crankshaft dynamics with starter/Chen–Flynn/Petroff/dyno loads
   and Neumaier fixed-step frame accumulator (§6.3), `C^2` valvetrain kinematics and
   closed-form valve-float speed (§6.4), 3D CAD / Three.js right-handed SI pose
   buffer contract (`PoseFrame`, §6.5), and flat C99 structures + `_Static_assert`
   ABI checks (§6.6). Verified by `verification/t_c.py` (K1–K6 all PASS).
2. **A.5 carry-over errata folded (no signed-off §4/§5 equations/tables altered):**
   - Fixed inverted Double-Wiebe prose in A.5 Changelog #5, `CombustionParams.delta_p`
     comment ("premixed duration factor"), and `VALIDATION_TEST_SUITE.md` §8.6/§8.10.
   - Synced `HtParams.w_min_abs` (`0.5 m/s`) with §5.8, fixed §5.1 array shape
     `double[9][2][9]` → `double[9][2][7]`, fixed §5.6.3 prose ("vanishes as
     `sqrt(dp/p)`"), and fixed §9 C11 typo ("Kurbo" → "Turbo").
   - Added §5.3.5 / §9 note for `eta_comb < 1.0`: `Y_b = x_r + (1 - x_r) * eta_comb * x_b`.
   - Added optional `TurboState.A_wg_cmd` ECU override hook note for Workstream D.
3. **§8 and §9 extended** for K1–K6 and carry-overs C12–C16.

**Changes in A.5 — seven defects from the Rev A.4 review**

1. **1000× unit bug in `RU` vs `SPEC_W`.** §5.2.1/§5.7 mixed `RU = 8.3145`
   J/(mol·K) with a kg/kmol molecular-weight table, which yields
   \(R_{N_2} = 0.2968\) J/(kg·K) instead of 296.8. The table is now kg/mol
   (N2 = 0.0280134) so `RU/W` gives 296.8 J/(kg·K) directly, with a startup
   assert and a comment for ports that prefer kg/kmol.
2. **Burned gas vs burned fuel.** §5.3.5 separated \(m_{f,b} = \eta m_f x_b\)
   (fuel mass, energy bookkeeping only) from the burned *gas* fraction
   \(Y_b = x_r + (1-x_r)x_b\), which now runs from \(x_r\) to 1.0 instead of
   topping out at 5.6 %. In the T4 SI column \(T_{max}\) rises 2368 → 2428 K and
   \(W\) 582 → 623 J.
3. **T2b vs T4 heat-loss contradiction.** The Woschni reference state was
   latched at \(-360°\) TDC instead of IVC, inflating \(V_d/V_{ivc}\) by 9.5×.
   Now latched at IVC into dedicated `p_ref_w/V_ref_w/T_ref_w/gamma_ref_w`
   fields (the old code reused `T_ivc` and leaked state between runs).
   T2b now reports \(W = 620.8\) J (T4: 623.3 J) and \(Q_w = 234.7\) J over the
   full 720°, of which 184.3 J is the closed period that T4 reports as 12.02 %
   of \(Q_{comb}\); the remaining 50 J is exhaust-stroke loss that T4's window
   excludes.
4. **Turbocharger energy balance.** \(J\,d\omega/dt = P_t\eta_m - P_c - P_f\) was
   dimensionally wrong (N·m = W). It is now
   \(J\omega\,d\omega/dt = \dots\), integrated in \(x = \omega^2\) (§5.6.1),
   with \(\omega_{ref} = 10^4\) rad/s (~95.5 k rpm), \(J = 3\times10^{-5}\)
   kg·m², \(t_{63} = 0.45\) s. The turbine gained the subsonic
   Saint-Venant branch so \(\dot m_t \to 0\) as \(p_3 \to p_4\) (§5.6.3), and
   §5.6.5/§5.6.6 added the intercooler and the wastegate split
   \(\dot m_{exh} = \dot m_t + \dot m_{wg}\).
5. **Double-Wiebe durations swapped.** \(z_p\) was divided by the full
   \(dur\) and \(z_d\) by \(\delta_p\,dur\), so the premixed spike was
   stretched and the diffusion tail compressed. Now \(z_p\) uses
   \(\delta_p\,dur\) and \(z_d\) uses the full \(dur\); defaults \(m_d = 1.0\),
   \(\beta = 0.30\). CRDI \(p_{max}\) 108.8 → 130.5 bar.
6. **T3c ratios.** The \(1/\omega\) scaling was printed with the ratio inverted
   (0.5/0.25); it now reads \(I(1000)/I(2000) = 2.000\),
   \(I(500)/I(2000) = 4.000\). The undocumented 1° gap between
   \(\theta_{ign}\) and \(\theta_{soc}\) is removed: start of combustion is the
   ignition angle, \(\theta_{soc} \equiv \theta_{ign}\).
7. **Minor unit/label fixes.** §5.4.6 heat-release rate is [J/rad] (×ω for W);
   §5.5.2 adds the absolute 0.5 m/s cranking floor; §5.3.3 factor-2 prose
   corrected (two strokes per revolution, independent of cycle type); §5.2.3
   states that 1011.44 is the 21/79 mole split (23.3/76.7 by mass, no Ar); §5.7
   replaces the tautological `offsetof` assert with real adjacency/alignment
   checks.

**Changes in A.4 — Workstream B added (§5)**

1. §5 added in full: real-gas property engine (§5.2), the 0D open-system first
   law in crank-angle form (§5.3), single/double Wiebe with the ignition-delay
   integral and charge limits (§5.4), Woschni/Hohenberg/Chen–Flynn (§5.5), the
   dynamic turbocharger (§5.6), C99 structures `Cylinder0D` / `CombustionParams`
   / `TurboState` (§5.7), guards and float64 mandates (§5.8), simplifications
   (§5.9).
2. **Defect found and fixed during this workstream:** the valve boundary flux
   carried specific internal energy \(u_s\) instead of static enthalpy
   \(h_s = u_s + R_{mix}T\), i.e. the flow work \(pv\) was missing. Every
   discrete closure test passed; the error is only visible against physics.
   Corrected cycle numbers change \(W\) by 5 % and \(T_{max}\) by 19 % (§5.3.4).
   Test T2c added specifically to catch this class of defect.
3. §4.7-style unit traps recorded for the two converted correlations: Woschni's
   \(3.26/1000^{0.8} = 0.012978\) and Hohenberg's \(130\cdot(10^{-5})^{0.8} =
   0.01300\) (§5.5.1, §5.5.3), with the term-by-term conversion written out.
4. §5.5.2: the Woschni \(C_1\) closed/exchange switch is now a continuous blend
   \(C_1 = 2.28 + 3.90 f_o\) on the valve-lift fraction; the hard switch cost the
   RK4-vs-DOP853 cross-check its convergence order entirely.
5. §5.2.4: \(T(u)\) inversion is a fixed 40-iteration Newton (was 25, which left
   a \(10^{-8}\) J/kg residual and stalled the independent cross-check).
6. §8 cross-reference extended for T1–T5. §9 carry-over register extended with
   C5–C8 from this workstream.

**Changes in A.3** (review of A.2, plus further reference-implementation checks;
measurements in `verification/README.md`):

1. §4.4 Step 3 — HLLC star state. \((\rho E)_K\) is now defined explicitly as
   total energy per unit volume, distinct from the specific \(E\) of §3.1. The
   bracket of \(\mathbf{U}^*_K\) carries \((\rho E)_K/\rho_K\), and a
   term-by-term unit check was added.
2. §1.3 / §4.10 / §4.11 — ghost-cell storage unified. `GHOST = 2`, physical
   cells at array indices `GHOST … GHOST + n_cells - 1`, every array of length
   `n_cells + 2*GHOST`, and the `i = 1` / `i = n-2` references in §4.6.1 and
   §4.6.2 replaced by named indices.
3. §4.6.1 — reservoir BC. Supersonic straight-inlet inflow is now impossible by
   construction (static pressure clamped at \(r_{\text{crit}}p_0\)), and reversion
   (\(p_b>p_0\)) is handled as static-pressure outflow at \(p_0\) instead of the
   former \(u_b=0\) clamp, which blocked real intake reversion and injected
   stagnation enthalpy above \(c_pT_0\).
4. §4.6.4 — valve effective area capped at the seat throat area.
5. §4.6.6 added — two test-only boundary types (periodic, acoustic drive) so P1b
   and P3b run against the production flux loop rather than a private harness.
6. §8 cross-reference extended for P1b, P3a and P3b.

**Changes in A.2:** §4.6.3 wall boundary rewritten — a mirror ghost alone leaks
mass at \(O(h)\) under MUSCL (measured \(\Delta M/M = 6.5\times10^{-6}\)); the wall
face flux is now the explicit override \(\mathbf{F}=[0,\,p_1,\,0]\). P4 split
into P4a/P4b.

---

## 1. Scope, Conventions, Units

### 1.1 Unit system

Every quantity inside the solver is SI base or derived-SI. No exceptions, no
implicit conversions in the hot loop.

| Domain | Canonical unit | Forbidden inside core |
|---|---|---|
| Length | m | mm, cm, in |
| Mass | kg | g, mg |
| Time | s | ms (except documented telemetry), deg CA |
| Pressure | Pa | bar, kPa, atm, psi |
| Temperature | K | °C, °F |
| Energy | J | kJ, cal |
| Power | W | kW, hp |
| Torque | N·m | lbf·ft |
| Angle | rad | deg (converted at boundary) |
| Angular velocity | rad/s | rpm (converted at boundary) |
| Mass flow | kg/s | g/s, kg/h |
| Specific gas constant | J/(kg·K) | — |
| Dynamic viscosity | Pa·s | cP |

**Unit conversion is permitted only at the three I/O boundaries**, and each
conversion is listed in the table below.

| Boundary | Quantity | Conversion applied |
|---|---|---|
| JS → core (setter) | crank speed | `omega = rpm * 2π / 60` |
| JS → core (setter) | crank angle | `theta = deg * π / 180` |
| JS → core (setter) | boost / MAP | `p = bar * 1e5` |
| JS → core (setter) | temperature | `T = degC + 273.15` |
| JS → core (setter) | fuel rate | `mdot = g_per_s * 1e-3` |
| core → JS (telemetry) | any pressure | exposed as Pa; UI converts |
| core → JS (telemetry) | any angle | exposed as rad; UI converts |

No conversion is performed inside `core_*` translation units.

### 1.2 Sign and orientation conventions

- `x` runs along the pipe centreline, positive from the upstream end to the
  downstream end of each pipe object.
- `u > 0` means flow in the `+x` direction.
- Pressure is always positive static pressure.
- Heat `q" > 0` means heat enters the gas.
- Work `W > 0` means the gas does work on the piston.
- Crank angle `theta` is measured from firing TDC, positive after TDC.
- Torque `tau > 0` is in the direction of crank rotation.

### 1.3 Storage and indexing

- Cell-centred finite volumes. **Physical** cell index `i = 0 ... n_cells-1`.
- `GHOST = 2` cells per side for the MUSCL stencil. Ghosts are stored, not implied: they occupy real array slots.
- **Array** index is `g = i + GHOST`. Physical cells therefore live at `g = GHOST ... GHOST + n_cells - 1`; left ghosts at `g = 0, 1`; right ghosts at `g = n_cells + GHOST, n_cells + GHOST + 1`. Every per-cell array has length `n_cells + 2*GHOST`.
- There are **no negative indices anywhere** in the interface. Code holding a physical index converts once, `g = i + GHOST`, and works in `g` thereafter.
- Interface `g+1/2` sits between array cells `g` and `g+1`. A pipe with `n_cells` physical cells has `n_cells + 1` physical faces, at `g = GHOST-1 ... n_cells + GHOST - 1`, so one face is flush with each end.
- Cell `g` spans `[x_g - dx_g/2, x_g + dx_g/2]`, uniform `dx` in Phase 1.
- All arrays are contiguous `double`, cell index fastest-varying.

### 1.4 Provenance tags

| Tag | Meaning |
|---|---|
| `[VERIFIED: source]` | Value or equation traced to a named reference; safe to ship |
| `[ASSUMED: justification, range]` | Engineering choice or empirical value; must be re-checked against bench data before certification |

Every numeric literal that is not 0, 1, 2 or a pure mathematical constant carries
one of these tags. Un-tagged literals are a review failure.

---

## 2. System Architecture

### 2.1 Module map

| Module | Language | Responsibility | Owns state |
|---|---|---|---|
| `core_thermo` | C99 | NASA-7 `cp0(T)`, `h0(T)`, `s0(T)`, mixture bookkeeping, `R`, `gamma` | gas tables (const, ROM) |
| `core_pipe1d` | C99 | 1D Euler FVM: reconstruction, HLLC, SSP-RK2, friction, wall heat | `Pipe1D` |
| `core_bc` | C99 | Reservoir, outlet, wall, valve, junction boundary states | — (stateless) |
| `core_cyl0d` | C99 | 0D variable-volume cylinder energy/mass ODE | `Cylinder0D` |
| `core_comb` | C99 | Wiebe, double-Wiebe, ignition delay, Woschni, Chen-Flynn | `CombustionState` |
| `core_valve` | C99 | Compressible orifice mass flow, lift-to-area, Cd table | `ValveGeom` |
| `core_turbo` | C99 | Compressor/turbine maps, shaft balance | `TurboState` |
| `core_kin` | C99 | Slider-crank position/velocity/acceleration, gas and inertia torque | `Kinematics` |
| `core_ecu` | C99 | Trigger decoding, VE, wall wetting, sensor/actuator models | `EcuState` |
| `sim_orchestrator` | C99 | Substep sequencing, coupling, CFL control, determinism guard | `SimState` |
| `wasm_bridge` | C99/JS | Memory views, setters, telemetry ring buffer | — |

`core_thermo`, `core_bc`, `core_valve`, `core_kin` are pure functions with no
mutable state. Everything mutable lives in flat structs owned by `SimState`.

### 2.2 Execution order per crank-angle substep

```
  ┌──────────────────────────────────────────────────────────────────┐
  │ 1. ECU trigger decode        (per tooth event, may be sub-Δθ)    │
  │ 2. Kinematics update         theta -> x, dx/dtheta, d2x/dtheta2   │
  │ 3. Cylinder 0D integrate     sub-cycled Δt_cyl, n_cyl_sub steps   │
  │ 4. Valve flow evaluation     quasi-steady, per valve              │
  │ 5. Pipe 1D advance           CFL sub-cycled Δt_pipe, n_pipe_sub   │
  │ 6. Junction/plenum update    mass + energy balance                │
  │ 7. Turbo shaft balance       only every N_tc substeps             │
  │ 8. Telemetry commit          fixed cadence, fixed stride          │
  └──────────────────────────────────────────────────────────────────┘
```

Item order is normative. Items 4 and 5 may be swapped only if the valve is
formulated as a pipe boundary condition rather than a lumped orifice; the
default is 4 before 5 (explicit coupling, one-step lag on pipe pressure).

### 2.3 Coupling frequencies

| Coupling | Rate | Notes |
|---|---|---|
| Crank substep `Δθ` | 0.5° CA default, 0.1° CA minimum | fixes the outer loop; must divide 720° exactly |
| Cylinder ODE | `Δt_cyl ≤ 0.05 ms` or `Δθ/4`, whichever is finer | stiff, uses sub-cycling |
| Pipe 1D | CFL-controlled, `≤ 0.4` | independent of `Δθ` |
| Valve | once per `Δθ` | explicit, quasi-steady |
| Junction | once per pipe substep | explicit with acoustic limit |
| Turbo shaft | every 20 crank degrees or 1 ms | time constant ≫ Δθ |
| ECU | per tooth (0.1°–6° depending on wheel) | event driven |
| Telemetry | every 10th `Δθ` | fixed for determinism |

Splitting is **Lie (first-order)**: cylinder and pipes exchange boundary data
once per `Δθ`. Strang splitting is a Phase-2 option and is not assumed by the
tests.

### 2.4 Determinism contract

1. No wall-clock reads anywhere in the core.
2. No dynamic allocation after `sim_init()`.
3. No data-dependent loop counts in floating-point reductions.
4. Fixed iteration counts for every iterative solver (Newton, Colebrook,
   turbo map inversion); convergence failure is reported, never re-tried with
   a different count.
5. Telemetry written on a fixed stride and fixed order.
6. Single-threaded in Phase 1. Any future threading must be over independent
   pipes with a fixed partition, so summation order is unchanged.
7. `-ffast-math`, `-Ofast`, and FMA contraction are prohibited. Build uses
   `-fno-fast-math -ffp-contract=off -fexcess-precision=standard`.

`float64` is mandatory for: conservative state, pressure, temperature, CFL
accumulators, junction mass/energy balances, and any accumulated integral.
`float32` is permitted only for: telemetry values after they are written,
UI-only derived quantities, and vertex buffers.

---

## 3. Common Infrastructure

### 3.1 Conservative state

For every pipe cell:

\[
\mathbf{U} = \begin{bmatrix}\rho \\ \rho u \\ \rho E\end{bmatrix},
\qquad
E = e + \tfrac{1}{2}u^{2},
\qquad
p = (\gamma-1)\rho e
\]

Here \(E = e + \tfrac12 u^2\) is the **specific** total energy (J/kg) and
\(\rho E\) the total energy per unit volume (J/m³). §4.4 Step 3 keeps that
distinction explicit and it is the single most common place to introduce a
factor-of-\(\rho\) bug, so the two symbols are never used interchangeably.

with \(\gamma\) from `core_thermo` at the cell temperature
(`[VERIFIED: ideal-gas caloric EOS; Cantera ideal_gas phase]`). For Phase 1 the
1D solver uses a calorically perfect gas with \(\gamma = 1.4\) for air
(`[VERIFIED: standard air value, 300–1000 K, <2% error]`); temperature-dependent
\(\gamma\) is available via `core_thermo` but is not the default in the pipe
because it breaks the closed-form HLLC wave speeds.

Derived primitive vector:

\[
\mathbf{W} = \begin{bmatrix}\rho \\ u \\ p\end{bmatrix}
= \begin{bmatrix}\rho \\ (\rho u)/\rho \\ (\gamma-1)\left(\rho E - \tfrac{(\rho u)^2}{2\rho}\right)\end{bmatrix}
\]

### 3.2 Time-step selection

\[
\Delta t_{\text{CFL}} = \mathrm{CFL}\cdot\min_i \frac{\Delta x_i}{|u_i| + a_i},
\qquad a_i = \sqrt{\gamma p_i/\rho_i}
\]

\[
\Delta t_{\text{src}} = 0.25 \cdot \min_i \frac{\rho_i c_{v,i} T_i}{\left|S_{E,i}\right| + \varepsilon},
\qquad \varepsilon = 10^{-30}
\]

\[
\Delta t = \min\left(\Delta t_{\text{CFL}},\ \Delta t_{\text{src}}\right)
\]

| Constant | Value | Tag |
|---|---|---|
| CFL default | 0.40 | `[ASSUMED: MUSCL + SSP-RK2 in 1D, stable to ≈0.9; 0.4 leaves margin for source terms]` |
| CFL hard cap | 0.90 | `[ASSUMED: above this HLLC positivity is not guaranteed for strong rarefactions]` |
| CFL minimum | 0.02 | floor to bound step count |
| Source safety factor | 0.25 | `[ASSUMED: keeps explicit source update within 25% of the local relaxation time]` |

### 3.3 Positivity, domain and NaN guards

Applied after every stage and at every accepted step, in this order:

| # | Guard | Action | Rationale |
|---|---|---|---|
| G1 | `rho < rho_min` | set `rho = rho_min`, rescale `rho_u` and `rho_E` proportionally | density positivity |
| G2 | `p < p_min` | set `p = p_min`, recompute `rho_E = p/(γ-1) + ½ρu²` | pressure positivity |
| G3 | `T < T_min` | set `T = T_min`, recompute `e = cv·T` | temperature positivity, `cp0` table domain |
| G4 | `a² ≤ 0` | set `a = a_min` | sqrt domain |
| G5 | `\|u\| > u_max` | clamp to sign(u)·u_max, rescale `rho_E` | runaway |
| G6 | any `!isfinite` | abort step, roll back to previous accepted state, halve `Δt`, retry once; second failure → `SIM_ERR_NAN` | NaN containment |
| G7 | `Re < Re_min` in friction | use regularized velocity | 1/Re blow-up |
| G8 | `log` argument `≤ 0` | clamp to `1e-30` | Haaland log domain |
| G9 | valve `p_dn/p_up ≤ 0` | set ratio to `1e-6` | `pow` domain |
| G10 | valve lift `< 0` | clamp to 0, area to 0 | geometry |

| Constant | Value | Tag |
|---|---|---|
| `rho_min` | `1e-6 kg/m³` | `[ASSUMED: below vacuum-plume densities; far under any engine state]` |
| `p_min` | `10 Pa` | `[ASSUMED: intake vacuum floor with margin]` |
| `T_min` | `200 K` | `[ASSUMED: below coldest cranking case, above cp0 table start at 200 K]` |
| `a_min` | `1 m/s` | `[ASSUMED: prevents 0/0 in CFL when u→0 and p→p_min]` |
| `u_max` | `1000 m/s` | `[ASSUMED: exceeds any engine gas velocity; catches divergence]` |
| `Re_min` | `1.0` | `[ASSUMED: regularization floor]` |

Rollback requires one saved copy of the state per pipe (`U_prev`), which is part
of the pre-allocated arena, not a malloc.

---

## 4. Workstream A — 1D Compressible Gas Dynamics and Boundaries

### 4.1 Governing equations

Cross-section-averaged Euler equations with source terms, per unit volume:

\[
\frac{\partial \mathbf{U}}{\partial t} + \frac{\partial \mathbf{F}}{\partial x} = \mathbf{S}
\]

\[
\mathbf{U} = \begin{bmatrix}\rho\\ \rho u\\ \rho E\end{bmatrix},
\quad
\mathbf{F} = \begin{bmatrix}\rho u\\ \rho u^{2}+p\\ u(\rho E+p)\end{bmatrix},
\quad
\mathbf{S} = \begin{bmatrix}0\\ S_{m}\\ S_{e}\end{bmatrix}
\]

Momentum source (Darcy–Weisbach, §4.7):

\[
S_{m} = -\frac{1}{2}\frac{f}{D}\,\rho\,u\,|u|
\]

Energy source (wall heat, §4.8):

\[
S_{e} = \frac{4\,q''}{D},
\qquad q'' = h\,(T_{w} - T)
\]

**Friction contributes no energy source.** This is deliberate and is the reason
the friction test (P4a/P4b) can demand exact total-energy conservation: the momentum
sink alone converts resolved kinetic energy into internal energy, because
\(\rho E\) is unchanged while \(\rho u\) falls, so \(e = E - u^2/2\) rises.
Adding a separate dissipation term to \(S_e\) would double-count.

Also note the entropy consequence: mechanical energy is not destroyed, it is
thermalized. Entropy rises, total energy is exactly conserved. This is the
physically correct behaviour for a pipe friction model and is what OpenModelica
`ThermoPower.Flow1D` achieves with its momentum-only friction term
(`[VERIFIED: ThermoPower Flow1D momentum balance formulation]`).

Variable table:

| Symbol | C99 field | Unit | Valid range | Notes |
|---|---|---|---|---|
| \(\rho\) | `U[STRIDE_U*g+0]` | kg/m³ | `1e-6 … 200` | air at 200 bar, 200 K ≈ 340 |
| \(\rho u\) | `U[STRIDE_U*g+1]` | kg/(m²·s) | `-1e5 … 1e5` | |
| \(\rho E\) | `U[STRIDE_U*g+2]` | J/m³ | `1e2 … 1e10` | |
| \(p\) | derived | Pa | `10 … 3e7` | |
| \(T\) | derived | K | `200 … 3500` | |
| \(u\) | derived | m/s | `-1000 … 1000` | |
| \(a\) | derived | m/s | `1 … 1200` | |
| \(f\) | `pipe.f[i]` | – | `0.004 … 0.2` | recomputed each step |
| \(D\) | `pipe.D` | m | `1e-3 … 0.5` | constant per pipe |
| \(\Delta x\) | `pipe.dx` | m | `1e-4 … 0.05` | uniform |

### 4.2 Finite-volume discretization

Indexing note: the equations below are written in **physical** index `i`, which
is what a reader checks; the implementation runs the same loops in array index
`g = i + GHOST` (§1.3). No equation changes under the substitution, only the loop
bounds.

Cell update, method of lines:

\[
\frac{d\mathbf{U}_i}{dt} = -\frac{1}{\Delta x_i}\left(\mathbf{F}_{i+1/2} - \mathbf{F}_{i-1/2}\right) + \mathbf{S}_i
\]

Interface fluxes come from the HLLC solver acting on the two reconstructed
interface states:

\[
\mathbf{F}_{i+1/2} = \mathrm{HLLC}\left(\mathbf{W}^{-}_{i+1/2},\ \mathbf{W}^{+}_{i+1/2}\right)
\]

Second-order accuracy in space comes from MUSCL reconstruction (§4.3); second
order in time from SSP-RK2 (§4.5). First-order fallback (piecewise constant) is
retained behind a runtime flag for debugging and for the positivity fallback
path.

Faces flagged as wall in `bc_lo`/`bc_hi` are an exception: their flux is not
produced by the Riemann solver but set directly to
\(\mathbf{F}=[0,\,p_{\text{face}},\,0]^{\mathsf T}\) (§4.6.3). The flux loop
must therefore test the face index against the wall flags *after* the HLLC
call and overwrite. This is the only place in the flux assembly where a
boundary condition bypasses the Riemann solver, and it is the reason P4b can
demand round-off-level mass conservation.

### 4.3 MUSCL reconstruction and limiters

Reconstruction is performed on **primitive** variables \(\mathbf{W}=(\rho,u,p)\),
not on conservative variables. Reason: primitive reconstruction keeps `p` and
`ρ` positive far more robustly near strong expansions, and it makes the limiter
act on the quantity that actually drives the flux.

Slope for cell \(i\):

\[
\Delta_{-} = \frac{\mathbf{W}_i - \mathbf{W}_{i-1}}{\Delta x},
\qquad
\Delta_{+} = \frac{\mathbf{W}_{i+1} - \mathbf{W}_i}{\Delta x}
\]

Interface states:

\[
\mathbf{W}^{-}_{i+1/2} = \mathbf{W}_i + \tfrac{1}{2}\,\sigma_i\,\Delta x,
\qquad
\mathbf{W}^{+}_{i+1/2} = \mathbf{W}_{i+1} - \tfrac{1}{2}\,\sigma_{i+1}\,\Delta x
\]

Limiter \(\sigma_i = \phi(\Delta_-, \Delta_+)\):

| Limiter | Formula | TVD | Order at smooth extrema |
|---|---|---|---|
| Minmod | \(\mathrm{mm}(a,b)=\tfrac12(\mathrm{sgn}\,a+\mathrm{sgn}\,b)\min(\lvert a\rvert,\lvert b\rvert)\) | yes | 1 |
| MC (monotonized central) | \(\mathrm{mm}\!\left(2a,\ 2b,\ \tfrac12(a+b)\right)\) | yes | 2 |
| Van Leer | \(\dfrac{2ab}{a+b}\) if \(ab>0\), else 0 | yes | 2 |
| Superbee | \(\max\!\left[\mathrm{mm}(2a,b),\ \mathrm{mm}(a,2b)\right]\) | yes | 1–2 |

Default is **MC** (`[VERIFIED: van Leer 1979; Sweby 1984 TVD region]`), because it
keeps second-order accuracy at smooth extrema where minmod clips and where the
engine boundary layers are least damped.

Component-wise limiting introduces a small amount of non-monotonicity in
non-characteristic variables. That is acceptable here because the HLLC flux is
positivity-preserving for the component-wise reconstructed state as long as the
reconstructed `p` and `ρ` stay positive, which the guard chain enforces. Full
characteristic limiting is a Phase-2 option and is explicitly out of scope.

**Positivity fallback.** After reconstruction, if any interface state has
`ρ ≤ ρ_min` or `p ≤ p_min`, that interface is recomputed with first-order
states (`σ = 0` for both adjacent cells). The limiter is not globally disabled,
only locally, so one bad cell does not degrade the whole pipe.

### 4.4 HLLC approximate Riemann solver

Three-wave model: left acoustic \(S_L\), contact \(S_M\), right acoustic \(S_R\).
The contact is retained exactly, which is why HLLC resolves the Sod contact
discontinuity and does not smear it like plain HLL
(`[VERIFIED: Toro, Spruce & Speares 1994; Toro 2009 §10.5]`).

**Step 1 — wave speed estimates (pressure-based).**

PVRS estimate:

\[
p_{*} = \max\left[0,\ \tfrac12(p_L+p_R) - \tfrac12 (u_R-u_L)\,\bar\rho\,\bar a\right],
\quad
\bar\rho=\tfrac12(\rho_L+\rho_R),\ \bar a=\tfrac12(a_L+a_R)
\]

\[
q_K =
\begin{cases}
1, & p_* \le p_K\\[4pt]
\sqrt{1 + \dfrac{\gamma+1}{2\gamma}\left(\dfrac{p_*}{p_K}-1\right)}, & p_* > p_K
\end{cases}
\]

\[
S_L = \min\left(u_L - a_L q_L,\ u_L - a_L\right),
\qquad
S_R = \max\left(u_R + a_R q_R,\ u_R + a_R\right)
\]

The `min`/`max` against the unaugmented acoustic speeds is an Einfeldt-style
bound that prevents `S_L > S_R` in pathological expansions
(`[VERIFIED: Einfeldt 1988 bounding; Batten et al. 1997]`).

**Step 2 — contact speed** from the Rankine–Hugoniot jump across the two
acoustic waves:

\[
S_M = \frac{p_R - p_L + \rho_L u_L (S_L-u_L) - \rho_R u_R (S_R-u_R)}
{\rho_L (S_L-u_L) - \rho_R (S_R-u_R)}
\]

Guard: if the denominator magnitude is below `1e-30`, fall back to
\(S_M = \tfrac12(u_L+u_R)\) and set the whole flux to the simpler HLL flux for
that interface.

**Step 3 — star states.** With \(K \in \{L,R\}\), write the third component of
\(\mathbf{U}_K\) as \((\rho E)_K\) — total energy **per unit volume** (J/m³).
This is not the specific energy \(E_K\) of §3.1 (J/kg); the two differ by a factor
\(\rho_K\), and dividing by \(\rho_K\) a second time is the classic HLLC
transcription error:

\[
\mathbf{U}^{*}_{K} =
\rho_K \frac{S_K-u_K}{S_K-S_M}
\begin{bmatrix}
1\\[3pt]
S_M\\[3pt]
\dfrac{(\rho E)_K}{\rho_K} + (S_M-u_K)\left(S_M + \dfrac{p_K}{\rho_K (S_K-u_K)}\right)
\end{bmatrix}
\]

Unit check, term by term. The leading factor carries kg/m³, so the bracket must
be \([\,\text{--},\ \mathrm{m\,s^{-1}},\ \mathrm{J\,kg^{-1}}\,]\) for the product
to land in \([\,\mathrm{kg\,m^{-3}},\ \mathrm{kg\,m^{-2}s^{-1}},\ \mathrm{J\,m^{-3}}\,]\).
The pressure group \(p_K/[\rho_K(S_K-u_K)]\) is Pa·m³·s/(kg·m) = m/s, so
\((S_M-u_K)\) times an m/s quantity is J/kg. Code that writes \(E_K/\rho_K\) with
\(E_K\) already specific puts kg/m³ in the third slot instead of J/m³ — a factor of
\(\rho\). The symptom is a contact that travels at roughly the right speed with
the wrong energy, and a pressure plate that is visibly wrong across the contact in
P1 while the density profile still looks plausible.

**Step 4 — flux selection.**

\[
\mathbf{F}^{\mathrm{HLLC}} =
\begin{cases}
\mathbf{F}_L, & S_L \ge 0\\
\mathbf{F}_L + S_L(\mathbf{U}^{*}_L-\mathbf{U}_L), & S_L < 0 \le S_M\\
\mathbf{F}_R + S_R(\mathbf{U}^{*}_R-\mathbf{U}_R), & S_M < 0 < S_R\\
\mathbf{F}_R, & S_R \le 0
\end{cases}
\]

Positivity: the HLLC flux preserves \(\rho>0\) and \(p>0\) for
\(\mathrm{CFL}\le1\) with a calorically perfect gas
(`[VERIFIED: Toro 2009, Ch. 10 positivity results]`). With MUSCL reconstruction
the guarantee is lost, hence the CFL default of 0.4 and the guard chain.

**Dry-gas note.** No cavitation or two-phase branch. If `p` reaches `p_min` the
state is clamped and the step is flagged; a dedicated low-pressure branch is
Phase 3.

### 4.5 Time integration

SSP-RK2 (Heun), which is strong-stability-preserving with the same CFL limit as
forward Euler (`[VERIFIED: Gottlieb & Shu 1998]`):

\[
\mathbf{U}^{(1)} = \mathbf{U}^{n} + \Delta t\,\mathcal{L}(\mathbf{U}^{n})
\]

\[
\mathbf{U}^{n+1} = \tfrac12\mathbf{U}^{n} + \tfrac12\left[\mathbf{U}^{(1)} + \Delta t\,\mathcal{L}(\mathbf{U}^{(1)})\right]
\]

where \(\mathcal{L}\) is the spatially discretized operator of §4.2 including
sources. Two sequential sweeps over the pipe, one stage buffer, no allocation.

Order of operations inside \(\mathcal{L}\):

1. fill ghost cells (§4.6)
2. reconstruct interface states
3. HLLC flux at `n_cells+1` interfaces
4. divergence
5. friction coefficient per cell
6. sources
7. guard chain G1–G5

Stage 2 repeats all seven steps. Sources are evaluated with the stage state, not
frozen at \(t^n\); this matters for the enthalpy test (P2) because the boundary
ghost state is a function of the interior state at each stage.

### 4.6 Boundary conditions

Each pipe end carries a `bc_type` and a parameter block. Ghost cells are filled,
then the same interior flux routine is used; there is no special-cased boundary
flux code. This keeps one code path and makes conservation auditable.

Notation throughout §4.6: subscripts `1` and `n-2` are **physical** cell labels
(first and last physical cell), a shorthand kept for readability. In array terms
these are `g = GLO(p)` and `g = GHI(p)`. Ghost cells are written with `g` and are
at array indices `0, 1` (left) and `GHI+1, GHI+2` (right).

Sign convention at each end: `u > 0` points into the domain at the low end and
out of it at the high end. A boundary state with `u_b < 0` at the low end is
therefore outflow (mass leaving the domain).

#### 4.6.1 Reservoir / plenum inlet (stagnation, `h0`-preserving)

Given reservoir total pressure \(p_0\), total temperature \(T_0\), and the
first interior cell (`g = GLO`, physical cell 1), with \(p_1, \rho_1, a_1\)
denoting its state:

**Inflow branch (\(p_0 \ge p_1\)).**

1. Set boundary static pressure equal to the interior pressure, then clamp it so
   the inlet cannot exceed Mach 1:
   \[
   p_b = \max\left(p_{1},\ r_{\text{crit}}\,p_0\right),
   \qquad r_{\text{crit}} = \left(\tfrac{2}{\gamma+1}\right)^{\gamma/(\gamma-1)}
   \]
   At \(p_b = r_{\text{crit}}p_0\) the energy relation of step 4 gives
   \(u_b = a_b\) exactly, because there \(2c_p(T_0-T_b) = 2c_pT_0(1-r_{\text{crit}}^{(\gamma-1)/\gamma})
   = a_b^{2}\) follows from \(c_p(\gamma-1)=\gamma R\). The clamp is therefore
   exactly the sonic-inflow limit, not an arbitrary floor. Without it a deep
   expansion in the pipe drives \(u_b\) supersonic through a straight-face
   inlet, which has no physical meaning and destabilises the interface flux.
2. Isentropic static temperature:
   \[
   T_b = T_0\left(\frac{p_b}{p_0}\right)^{(\gamma-1)/\gamma}
   \]
3. Density: \(\rho_b = p_b/(R T_b)\).
4. Velocity from energy conservation, \(c_p T_b + \tfrac12 u_b^2 = c_p T_0\):
   \[
   u_b = \sqrt{\max\left(0,\ 2 c_p (T_0-T_b)\right)}
   \]
5. Ghost \(\mathbf{U}_g = [\rho_b,\ \rho_b u_b,\ \rho_b(c_v T_b + \tfrac12 u_b^2)]^T\).

**Reversion branch (\(p_1 > p_0\)).** The plenum is being charged, not drained,
and the interior must be allowed to push mass back out. Pin the static pressure
at \(p_0\) and hold the leaving (leftward-travelling) characteristic from the
interior:

\[
p_b = p_0,\qquad
\rho_b = \rho_1\left(\frac{p_0}{p_1}\right)^{1/\gamma},\qquad
a_b = \sqrt{\gamma p_b/\rho_b}
\]
\[
u_b = u_1 + \frac{2\left(a_b - a_1\right)}{\gamma-1}
\]

This is \(J^{-} = u - 2a/(\gamma-1)\) held constant across the face, which is the
same construction §4.6.2 already uses at the high end (there with \(J^{+}\)). When
\(p_1>p_0\) it returns \(u_b<0\), i.e. mass leaving the domain into the
reservoir, with total enthalpy matching the interior rather than an imposed
\(c_pT_0\).

The former rule "if \(p_b>p_0\), set \(u_b=0\)" was wrong on two counts.
Physically it makes the intake a one-way check valve, so the solver cannot
represent reversion during valve overlap or at a tuned-length resonance, where
the column genuinely bounces back into the plenum. Energetically, with \(u_b=0\)
and \(p_b=p_1>p_0\), steps 2 and 5 produce a ghost whose total enthalpy is
\(c_pT_b = c_pT_0\,(p_1/p_0)^{(\gamma-1)/\gamma} > c_pT_0\): the boundary
invents stagnation enthalpy it does not possess. The characteristic form cannot
do that, because it carries the interior's own invariant out and \(p_0\)'s static
state in.

P2 is unaffected: it runs entirely on the inflow branch with the clamp inactive
(\(p_1 \approx p_0 > r_{\text{crit}}p_0\)), so its ghost enthalpy is still
\(c_pT_0\) to machine precision.

Total enthalpy of the ghost state is \(c_p T_0\) **by construction**, so the
boundary energy flux is \(\rho_b u_b c_p T_0\) exactly. This is what makes the
P2 drift test a machine-precision check rather than a tolerance check.

Trade-off, stated explicitly: this BC is reflective (pressure is pinned to the
interior). For acoustic studies where the reservoir must be non-reflecting, use
the characteristic variant below.

**Characteristic (non-reflecting) variant**, used when `bc.reflective = 0`:

\[
J^{+} = \frac{2a_0}{\gamma-1},\qquad
J^{-} = u_1 - \frac{2a_1}{\gamma-1}
\]
\[
u_b = \tfrac12(J^{+}+J^{-}),\qquad
a_b = \tfrac{\gamma-1}{4}(J^{+}-J^{-})
\]
\[
\rho_b = \rho_0\left(\frac{a_b}{a_0}\right)^{2/(\gamma-1)},\qquad
p_b = \rho_b a_b^{2}/\gamma
\]

This variant is exactly total-enthalpy-preserving only when the outgoing
invariant already carries reservoir enthalpy; the residual is second order in
the acoustic amplitude. P2 therefore uses the reflective variant.

#### 4.6.2 Static-pressure outlet

Prescribed \(p_{\text{amb}}\), last interior cell (`g = GHI`, physical cell
`n_cells-1`):

\[
p_b = p_{\text{amb}},\qquad
\rho_b = \rho_{n-2}\left(\frac{p_b}{p_{n-2}}\right)^{1/\gamma}
\]
\[
u_b = u_{n-2} + \frac{2(a_{n-2}-a_b)}{\gamma-1},\qquad a_b=\sqrt{\gamma p_b/\rho_b}
\]

If \(u_b < 0\) the boundary is backflow; in that case switch to the reservoir
formulation with \(p_0=p_{\text{amb}}\), \(T_0=T_b\) so the reversed flow
carries a defined total enthalpy instead of an extrapolated one.

#### 4.6.3 Wall (adiabatic, slip)

\[
u_b = -u_1,\qquad \rho_b = \rho_1,\qquad p_b = p_1
\]

The mirror state is used **for the reconstruction stencil only**. The wall face
flux is then **overridden**, not taken from the Riemann solver:

\[
F^{\text{wall}} = \bigl[\,0,\;\; p_1,\;\; 0\,\bigr]^{\mathsf T}
\]

where \(p_1\) is the pressure of the adjacent interior cell, taken first order
(no reconstruction). Zero mass flux and zero energy flux by construction,
pressure only in the momentum slot: exact reflection, with mass and total
energy conserved to round-off.

**This override is mandatory, and the reason is numerical, not cosmetic.** With
MUSCL reconstruction the mirrored pair is *not* symmetric across the face: the
ghost slope vanishes but the adjacent interior cell still carries a non-zero
momentum slope, so the reconstructed face velocities are not equal and
opposite, and HLLC returns a non-zero mass flux. Measured on the P4b
configuration with the unoverridden mirror wall: \(|\dot m_{\text{wall}}|\)
peaks near \(4\times10^{-2}\ \mathrm{kg\,m^{-2}s^{-1}}\) at
\(|u|\approx 0.1\ \mathrm{m\,s^{-1}}\), giving \(\Delta M/M = 6.5\times10^{-6}\)
and \(\Delta E/E = 1.1\times10^{-8}\) over 88 573 steps — an \(O(h)\) leak that
silently invalidates every conservation claim downstream of it. With the
override the same case gives \(\Delta M/M = 2.1\times10^{-15}\) and
\(\Delta E/E = 2.1\times10^{-15}\).

A slip wall (zero shear) is the correct model for a 1D pipe end; no boundary
layer is resolved, so no viscous wall function applies. Wall heat is handled
through \(S_e\) in the adjacent cell, not through the ghost state.

#### 4.6.4 Valve / throttle orifice

Quasi-steady compressible nozzle between upstream stagnation state
\((p_u, T_u)\) and downstream static pressure \(p_d\):

\[
r = \frac{p_d}{p_u},\qquad
r_{\text{crit}} = \left(\frac{2}{\gamma+1}\right)^{\gamma/(\gamma-1)} = 0.5283\ \ (\gamma=1.4)
\]

Subsonic branch \(r_{\text{crit}} < r < 1\):

\[
\dot m = \frac{C_d A\, p_u}{\sqrt{R T_u}}
\sqrt{\frac{2\gamma}{\gamma-1}\left(r^{2/\gamma} - r^{(\gamma+1)/\gamma}\right)}
\]

Choked branch \(r \le r_{\text{crit}}\):

\[
\dot m = \frac{C_d A\, p_u}{\sqrt{R T_u}}\,
\sqrt{\gamma}\left(\frac{2}{\gamma+1}\right)^{(\gamma+1)/[2(\gamma-1)]}
\]

Energy: the flow carries \(h_0 = c_p T_u\). Backflow (\(p_d > p_u\)) swaps the
roles of the two states; the enthalpy then enters the cylinder from the port
side. This matters during valve overlap, where both intake and exhaust ports can
backflow simultaneously in different pipes.

Effective area from lift, capped at the seat throat:

\[
A_{\text{curtain}} = n_v\, \pi D_v L_v \cos\beta,
\qquad
A_{\text{seat}} = n_v\, \frac{\pi D_v^{2}}{4}
\]
\[
A_{\text{eff}} = \min\left(A_{\text{curtain}},\ A_{\text{seat}}\right) C_d(L_v/D_v)
\]

with \(\beta\) the seat angle and \(C_d\) a 1D table over \(L_v/D_v\).

The cap is not cosmetic. The curtain area grows linearly with lift while the seat
area is fixed, so the two cross at

\[
\frac{L_v}{D_v} = \frac{1}{4\cos\beta} \approx 0.354 \quad (\beta=45^\circ)
\]

Beyond that lift the seat throat controls and further lift buys no area, which is
why measured poppet \(C_d\) curves flatten at high lift. Without the cap the model
keeps opening the valve past the point where the hardware stops flowing, and the
0D cylinder discharges unrealistically fast — a P5 time-scale error rather than a
P5 tolerance error. The cap also keeps \(A_{\text{eff}} \le A_{\text{seat}}\), so
the discharge cannot exceed the value implied by the port throat at any lift.

| Constant | Value | Tag |
|---|---|---|
| \(C_d\) range | 0.55–0.75 | `[ASSUMED: poppet-valve flow-bench range; table must be replaced by bench data]` |
| \(\beta\) | 45° typical | `[ASSUMED: 30–45° production range]` |
| \(C_d\) at `L/D → 0` | 0.62 | `[ASSUMED: sharp-edged orifice limit]` |

#### 4.6.5 Multi-pipe junction (4-into-1 collector)

Model the collector as a 0D plenum of volume \(V_j\) with \(N\) connected pipe
ends. Conserved:

\[
\frac{dM_j}{dt} = \sum_{k=1}^{N} \dot m_k
\]
\[
\frac{d(M_j e_j)}{dt} = \sum_{k=1}^{N} \dot m_k h_{0,k}^{(\text{up})}
\]

where \(h_{0,k}^{(\text{up})}\) is the total enthalpy of the side that is
upstream for that branch: the pipe if \(\dot m_k>0\) (into the junction), the
junction if \(\dot m_k<0\). Pressure follows \(p_j=(\gamma-1)\rho_j e_j\).

Pipe ends see \(p_j\) through the static-pressure BC of §4.6.2. Explicit
coupling is used, limited by the junction acoustic time:

\[
\Delta t_j \le 0.5\,\frac{V_j}{\bar a_j \sum_k A_k}
\]

Branch loss, applied as an extra momentum sink in the branch pipe:

\[
S_{m,\text{loss}} = -\frac{K}{2}\frac{\rho u|u|}{L_{\text{branch}}}
\]

with \(K\) from a loss-coefficient table (`[ASSUMED: K = 0.3–1.2 for a 4-into-1
collector; must be calibrated or replaced by a 3D-derived table]`).

Conservation property: the junction conserves mass exactly by construction and
conserves total enthalpy exactly when the upwinding rule above is used, because
the same \(h_0\) is removed from one side and added to the other at every step.

#### 4.6.6 Test-only boundary types

Two extra boundary types exist so the verification suite drives the production
flux loop instead of a private harness. Both are compiled unconditionally (they
are a few dozen lines) but are rejected by the scenario validator in production
builds.

**`BC_PERIODIC`** — used by P1b. The low ghosts copy the last physical cells and
the high ghosts copy the first:

| array slot | copies from |
|---|---|
| `g = 0` | `g = GHI - 1` |
| `g = 1` | `g = GHI` |
| `g = GHI + 1` | `g = GLO` |
| `g = GHI + 2` | `g = GLO + 1` |

No flux override: the face at `g = GLO-1` and the face at `g = GHI` are computed
by the ordinary Riemann solver and are the same physical face, so the pipe is a
closed ring. Requires `n_cells >= 2*GHOST`; the validator enforces it.

**`BC_ACOUSTIC_DRIVE`** — used by P3b. Prescribes a static pressure time history
at the low face and derives the velocity from the leaving characteristic, exactly
as §4.6.1's reversion branch does:

\[
p_b(t) = p_{\text{amb}} + A\sin\left(2\pi f t\right),\qquad
\rho_b = \rho_1\left(\frac{p_b}{p_1}\right)^{1/\gamma}
\]
\[
u_b(t) = u_1 + \frac{2\left(a_b - a_1\right)}{\gamma-1}
\]

\(p_b(t)\) is imposed as the **ghost-cell** static pressure. A ramp of at least
two periods is applied to \(A\) at \(t=0\) so the sine does not start with a step;
P3b's acceptance criteria are evaluated after the ramp.

Consequence, stated because it is the origin of a measured offset: the ghost sits
half a cell from the face, so the pressure the flux routine actually sees is a
Riemann average of \(p_b\) and \(p_1\), not \(p_b\) itself. The driven end behaves
like a pressure-release point displaced *inward* from the face, so the closed-open
column formed with the rigid wall at the other end resonates at

\[
f_1 \approx \frac{a_0}{4\left(L-\delta\right)}
\]

which is a **higher** frequency than \(a_0/4L\) — measured 88.0 Hz against
86.80 Hz, i.e. \(+1.4\%\), giving \(\delta = L\left(1 - \frac{86.80}{88.0}\right)
= 0.0136\) m on a 1 m duct. The sign matters: an effective length of
\(L+\delta\) would predict a *lower* peak, which contradicts the measurement.

The naive half-cell argument predicts \(\delta \sim \Delta x/2 = 2.5\) mm at
\(N=200\); the measured \(\delta\) is 5.4× larger and, more importantly, identical
at \(N=100\) and \(N=200\), so \(\delta\) is not tracking \(\Delta x\) at all. Do
not model it as a half-cell displacement. Treat it as a fixed end correction:
P3b's peak-location tolerance (\(\pm3\%\)) absorbs it, and M7 in the test suite
requires the offset to be grid-stable. If a future change makes the offset vanish
under refinement, the drive BC has started behaving like a velocity boundary and
the half-wave mode at 173.6 Hz will appear in the sweep.

### 4.7 Friction (Darcy–Weisbach)

Reynolds number with regularization to keep the 1/Re branch finite at zero flow:

\[
u_{\text{reg}} = \operatorname{sgn}(u)\sqrt{u^{2}+u_{\varepsilon}^{2}},
\qquad u_\varepsilon = 10^{-3}\ \text{m/s}
\]
\[
Re = \frac{\rho\,|u_{\text{reg}}|\,D}{\mu}
\]

Friction factor:

\[
f =
\begin{cases}
64/Re, & Re < 2300\\[4pt]
\text{blend}, & 2300 \le Re \le 4000\\[4pt]
f_{\text{Haaland}}, & Re > 4000
\end{cases}
\]

Haaland explicit approximation (no iteration, deterministic):

\[
\frac{1}{\sqrt{f}} = -1.8\log_{10}\left[\left(\frac{\varepsilon/D}{3.7}\right)^{1.11} + \frac{6.9}{Re}\right]
\]

(`[VERIFIED: Haaland 1983; ≤2% deviation from Colebrook–White for ε/D ≤ 0.05,
Re ≥ 4000]`.) Blend region uses linear interpolation in \(\log Re\) between the
laminar value at 2300 and the Haaland value at 4000, which keeps `f` continuous
and monotone.

Source term, per unit volume:

\[
S_m = -\frac{1}{2}\frac{f}{D}\rho\,u\,|u|
\]

with the same `u_reg` substitution inside `|u|` for `Re < Re_min`.

| Constant | Value | Tag |
|---|---|---|
| \(\mu\) air at 300 K | `1.846e-5 Pa·s` | `[VERIFIED: Sutherland fit, 0.1% at 300 K]` |
| Sutherland \(S_\mu\) | `110.4 K` | `[VERIFIED: Sutherland 1893, air]` |
| \(T_{\text{ref},\mu}\) | `273.15 K` | `[VERIFIED]` |
| \(\mu_{\text{ref}}\) | `1.716e-5 Pa·s` | `[VERIFIED: Sutherland 1893, air]` |
| `u_eps` | `1e-3 m/s` | `[ASSUMED: below any physically meaningful engine pipe velocity, above float noise]` |
| ε (roughness) | `1.5e-6 m` | `[ASSUMED: drawn steel tube, 0.5–3 µm range]` |

Sutherland law used to keep `μ` temperature-consistent:

\[
\mu(T) = \mu_{\text{ref}}\left(\frac{T}{T_{\text{ref}}}\right)^{3/2}\frac{T_{\text{ref}}+S_\mu}{T+S_\mu}
\]

### 4.8 Pipe wall heat transfer

Gnielinski correlation (preferred over plain Colburn because it is valid down to
the transitional Reynolds numbers seen during cranking):

\[
Nu = \frac{(f/8)(Re-1000)\,Pr}{1 + 12.7\sqrt{f/8}\left(Pr^{2/3}-1\right)}
\]
\[
h = \frac{Nu\,k}{D},\qquad q'' = h\,(T_w - T),\qquad S_e = \frac{4q''}{D}
\]

(`[VERIFIED: Gnielinski 1976; valid 3000 < Re < 5e6, 0.5 < Pr < 2000]`.)

Below `Re = 3000`, \(Nu = 3.66\) (fully developed laminar, constant wall
temperature) with a smooth blend between 2300 and 3000.

| Constant | Value | Tag |
|---|---|---|
| \(Pr\) air | from `cp·μ/k`, not hard-coded | — |
| \(k\) air at 300 K | `0.0262 W/(m·K)` | `[VERIFIED: standard air property]` |
| \(T_w\) default | `450 K` | `[ASSUMED: 400–500 K for a warmed head/port; use per-wall inputs when available]` |

Sign convention: \(q''>0\) heats the gas. During blowdown the gas is hotter
than the wall, \(q''<0\), and \(S_e\) removes energy — this is where the
exhaust-port heat loss appears in the 1D model.

### 4.9 Stability and edge-case handling

| Case | Handling |
|---|---|
| Zero flow (`u = 0`) | `u_reg` in Re, `S_m` vanishes quadratically, no division by `u` |
| Reverse flow | All fluxes are sign-agnostic; BCs swap upwind side; valve swaps roles |
| Choked orifice | Branch test on \(r\) vs \(r_{\text{crit}}\), continuous at the boundary to O(Δr²) |
| Valve overlap | Independent per-valve orifice evaluations, both may backflow |
| Negative pressure attempt | G2 clamps and re-derives `rho_E` |
| Strong rarefaction | Einfeldt bound on `S_L`, `S_R`; first-order fallback per interface |
| CFL violation attempt | `Δt` reduced, step re-attempted; two consecutive failures → error |
| `n_cells < 8` | Constructor rejects: MUSCL stencil needs ≥ 4 cells plus ghosts |
| Zero-length pipe | Constructor rejects |
| Duct area jump | Not supported in Phase 1; uniform `A` per pipe, jumps require a junction object |
| Wall temperature < gas temperature for entire run | Allowed; `q''` stays negative, no instability at CFL 0.4 |
| Junction with all flows out | Mass would go negative; G1 applies and the junction pressure collapses to `p_min`, flags `SIM_WARN_JUNCTION_DRY` |

### 4.10 C99 data structures

All structures are plain, fixed-size, and allocated once. No pointers inside
the hot path point to heap memory after `sim_init`.

```c
/* ---------- constants ---------- */
#define PIPE_MAX_CELLS      4096
#define PIPE_MAX_PIPES        16
#define GHOST                 2
#define STRIDE_U               3      /* rho, rho*u, rho*E */

#define ARR_LEN ( PIPE_MAX_CELLS + 2*GHOST )

typedef enum {
    BC_RESERVOIR      = 0,
    BC_OUTLET         = 1,
    BC_WALL           = 2,
    BC_VALVE          = 3,
    BC_JUNCTION       = 4,
    BC_PIPE_END       = 5,
    BC_PERIODIC       = 6,   /* TEST_ONLY — P1b                     */
    BC_ACOUSTIC_DRIVE = 7    /* TEST_ONLY — P3b, prescribed p_b(t)  */
} BcType;

typedef struct {
    BcType  type;
    double  p0;        /* Pa, reservoir total pressure            */
    double  T0;        /* K,  reservoir total temperature         */
    double  p_amb;     /* Pa, outlet static pressure              */
    double  T_wall;    /* K                                       */
    int     reflective;/* 1 = pin p to interior (h0 exact)        */
    int     index;     /* junction / valve index                  */
} BcParams;

typedef struct {
    /* geometry -- immutable after init */
    double  L;          /* m                                        */
    double  D;          /* m                                        */
    double  A;          /* m^2                                      */
    double  dx;         /* m, uniform                               */
    double  roughness;  /* m                                        */
    int     n_cells;
    int     _pad0;

    BcParams bc_lo;
    BcParams bc_hi;

    /* state -- contiguous, cell-major, 3 doubles per ARRAY cell.
     * Length is ARR_LEN, not PIPE_MAX_CELLS: the extra 2*GHOST slots hold the
     * stencil ghosts (see 1.3).  Physical cell i is array index i + GHOST. */
    double  U   [ARR_LEN * STRIDE_U];
    double  U0  [ARR_LEN * STRIDE_U];  /* stage / rollback copy        */
    double  U1  [ARR_LEN * STRIDE_U];  /* RK stage                     */
    double  f   [ARR_LEN];             /* friction factor, ghosts incl */
    double  h   [ARR_LEN];             /* wall htc                     */

    /* diagnostics */
    double  mass;
    double  energy;
    double  momentum;
    double  mdot_lo;
    double  mdot_hi;
    double  dt_last;
    int     flags;
} Pipe1D;

typedef struct {
    double  V;          /* m^3                                     */
    double  M;          /* kg                                      */
    double  E;          /* J, total internal + kinetic (0 here)    */
    double  p;
    double  T;
    int     n_branches;
    int     branch_pipe[PIPE_MAX_PIPES];
    int     branch_sign[PIPE_MAX_PIPES];
    double  K_loss[PIPE_MAX_PIPES];
} Junction;
```

Accessor macros keep the hot loop free of pointer arithmetic errors:

```c
#define CELL(i)    ((i) + GHOST)          /* physical -> array index */
#define GLO(p)     ( GHOST )                       /* first physical */
#define GHI(p)     ( (p)->n_cells + GHOST - 1 )    /* last physical  */
#define RHO(U,i)   ((U)[STRIDE_U*(i) + 0])
#define RHOU(U,i)  ((U)[STRIDE_U*(i) + 1])
#define RHOE(U,i)  ((U)[STRIDE_U*(i) + 2])
```

The `U`, `U0`, `U1`, `f` and `h` accessors take an **array** index. `CELL(i)` is
applied exactly once, at the site that owns a physical index (boundary
conditions, diagnostics, trace output, JS view construction). Loop bounds over
physical cells are `g = GLO(p) … GHI(p)`; the flux loop runs over
`g = GLO(p)-1 … GHI(p)`, which is the set of physical faces.

Zero-malloc audit rule: the only permitted allocation site is `sim_init()`
(one arena) and `sim_reset()` (memset only). `grep -n "malloc\|calloc\|realloc\|free"`
in `core_*` must return nothing.

### 4.11 WASM memory and JS interface contract

Single linear memory, statically laid out by the linker (`-s TOTAL_MEMORY`,
`-s ALLOW_MEMORY_GROWTH=0`). JS creates typed-array views once.

| Region | Symbol | Type | Length | Purpose |
|---|---|---|---|---|
| 0 | `WASM_STATE` | — | — | static/global data |
| 1 | `WASM_PIPES` | `Float64Array` | `PIPE_MAX_PIPES*ARR_LEN*3` | conservative state, direct view |
| 2 | `WASM_TRACE` | `Float64Array` | `TRACE_LEN*TRACE_STRIDE` | ring buffer, append-only |
| 3 | `WASM_SCRATCH` | `Float64Array` | implementation-defined | RK stage, not exported |
| 4 | `WASM_F32_MIRROR` | `Float32Array` | `TRACE_LEN*TRACE_STRIDE` | optional GPU upload copy |

Telemetry record layout (stride 16, all `double` in the core, downcast only in
the mirror):

| Offset | Field | Unit |
|---|---|---|
| 0 | `theta` | rad |
| 1 | `t` | s |
| 2 | `p_cyl` | Pa |
| 3 | `T_cyl` | K |
| 4 | `m_cyl` | kg |
| 5 | `mdot_in` | kg/s |
| 6 | `mdot_out` | kg/s |
| 7 | `p_man` | Pa |
| 8 | `T_man` | K |
| 9 | `p_exh` | Pa |
| 10 | `omega_tc` | rad/s |
| 11 | `tau_ind` | N·m |
| 12 | `xb` | – |
| 13 | `q_wall` | W |
| 14 | `flags` | – (bitfield as double) |
| 15 | `reserved` | – |

JS side:

```js
const buf = new Float64Array(memory.buffer, WASM_TRACE, TRACE_LEN * 16);
// read record k
const rec = (k) => buf.subarray(k * 16, k * 16 + 16);
```

Indexing the pipe state view. The view covers `ARR_LEN` slots per pipe, ghosts
included, so a physical cell is never at offset `i*3`:

```js
const GHOST = 2, STRIDE = 3, ARR_LEN = 4096 + 2 * GHOST;
const P     = new Float64Array(memory.buffer, WASM_PIPES,
                               PIPE_MAX_PIPES * ARR_LEN * STRIDE);
const cell  = (p, i) => (p * ARR_LEN + i + GHOST) * STRIDE;   // i physical
// array cells g = 0,1 and g = n_cells+GHOST … are ghosts: do not read them in JS
```

Rules:

- Core writes only; JS reads only. No JS write into `WASM_TRACE`.
- The ring buffer never reallocates; the consumer must keep up or drop records.
- `WASM_F32_MIRROR` is filled by `wasm_export_pack_f32()` in one pass, so the
  render path never touches `float64`.
- Struct field order is part of the ABI. Changing it bumps `SPEC_VERSION`.

### 4.12 Simplifications and upgrade path

| Simplification | Consequence | Upgrade path |
|---|---|---|
| Uniform `Δx` per pipe | no local refinement | non-uniform `dx[i]` array (stencil code already index-based) |
| Calorically perfect gas in pipes (`γ=1.4`) | ≤2% error in `a` at 1500 K | temperature-dependent `γ` with table-based HLLC wave speeds |
| No area change inside a pipe | area jumps need junction objects | quasi-1D `A(x)` with source term \(p\,dA/dx\) |
| No wall thermal inertia | wall temp is an input | 1D radial wall conduction → conjugate coupling |
| Lumped 0D collector | no 3D wave interaction in the collector | replace with a short 1D branch network |
| Explicit valve–pipe coupling | one-step lag, ≤1 `Δθ` | implicit coupling / Newton on the valve–pipe interface |
| No turbulence model | friction and heat transfer are correlations | 1D turbulence transport or 3D CFD hand-off |
| Single phase | no condensation, no fuel film in the pipe | Eulerian film model |

Out of scope by construction: 3D in-cylinder flow, spray, flame propagation,
structural vibration. Those are the CFD/FEA hand-off, not this solver.

---

## 5. Workstream B — 0D Cylinder Thermodynamics, Real Gas, Combustion, Turbocharger

The cylinder is a single-zone, open-system control volume: one temperature, one
pressure, one composition per crank angle. That is the correct level of closure
for a gas-dynamics solver whose in-cylinder information is already a bulk state —
the 1D pipes resolve what the 0D model cannot (runner tuning, valve pressure
waves), and the 0D model supplies what the pipes cannot (heat release, wall heat
transfer, blowdown). Nothing in this section introduces a second thermodynamic
state inside the cylinder.

### 5.1 Module map and per-substep dataflow

| Module | Responsibility | Depends on |
|---|---|---|
| `core_thermo` | NASA-7 species functions, mixture rules, \(T(u)\) inversion, equilibrium products | — (const tables only) |
| `core_cyl0d` | kinematics, valve orifice flow, first-law RHS, RK4 stepper, telemetry | `core_thermo`, `core_comb`, `core_ht` |
| `core_comb` | single/double Wiebe, ignition-delay integral, charge limits | `core_thermo` |
| `core_ht` | Woschni, Hohenberg, Chen–Flynn FMEP | — |
| `core_turbo` | compressor map, turbine, shaft ODE | — |

Nothing in this list allocates. `core_thermo` carries the species table as a
`static const double[9][2][7]`, so the whole property engine is read-only memory.

Dataflow inside one crank-angle substep (called by §2.2 step 6):

```
theta_n
  |
  +--> core_cyl0d_kinematics(theta)      V, dV/dtheta, A_wall
  |
  +--> core_comb_burn(theta)             x_b, dx_b/dtheta        [algebraic, no state]
  |
  +--> Y_b = x_r + (1 - x_r) * x_b       burned GAS fraction   [algebraic]
  |      (NOT m_f,b/m: fuel is 6 % of the charge)
  |
  +--> core_thermo_T_from_u(U/m, Y_b)    T          [fixed 40 Newton iterations]
  |      p = m R_mix T / V,  cp, gamma
  |
  +--> valve areas from lift(theta)      A_i, A_e
  |      port state from the 1D end cell (intake runner / exhaust runner)
  |      -> mdot_i, h_i, mdot_e, h_e     [upwind, choked-orifice]
  |
  +--> core_ht_h(p, T, V, Sp, ...)       h_c  ->  Qdot_w
  |
  +--> RHS = [ (mdot_i - mdot_e)/w ,
  |            Qc_rad + (-Qdot_w + mdot_i h_i - mdot_e h_e)/w - p dV/dtheta ]
  |
  +--> RK4 stage  |  guards  |  accept  |  telemetry
theta_(n+1)
```

The valve is the only place where Workstream A and Workstream B touch. §4.6.4
supplies the effective area (seat-throat capped); this section supplies the
upstream state during blowdown and the downstream state during intake. In the
coupled build the port state is the end cell of the runner, so the coupling is
one crank-angle substep lagged; in the standalone 0D build it is a fixed
reservoir \((p_i,T_i)\) / \((p_e,T_e)\). **Both must produce the same numbers to
first order in \(\Delta\theta\)** — that is test T4's role in the coupled
configuration, and the reason the 0D model is written against an abstract port
state rather than against constants.

### 5.2 Real-gas property engine (`core_thermo`)

#### 5.2.1 Species set and polynomial form

Nine species: `O2 N2 CO2 H2O CO H2 OH O H`. Enough for lean and rich
hydrocarbon combustion plus dissociation; no NO chemistry (out of scope, Phase-2
upgrade).

Standard NASA-7 form, per species \(s\), on each of two temperature intervals
\([200,1000]\) and \([1000,6000]\) K:

\[
\frac{c_p^\circ}{R_u} = a_1 + a_2T + a_3T^2 + a_4T^3 + a_5T^4
\]
\[
\frac{h^\circ}{R_uT} = a_1 + \frac{a_2T}{2} + \frac{a_3T^2}{3} + \frac{a_4T^3}{4} + \frac{a_5T^4}{5} + \frac{a_6}{T}
\]
\[
\frac{s^\circ}{R_u} = a_1\ln T + a_2T + \frac{a_3T^2}{2} + \frac{a_4T^3}{3} + \frac{a_5T^4}{4} + a_7
\]

`[VERIFIED: Cantera `gri30` NASA-7 coefficient set, `thermo_b_data.py` generated from `/tmp/nasa7.json`]`
Coefficients are stored as `SPEC[s]['lo']` / `['hi']`, switch at `SPEC[s]['tm'] = 1000 K`,
molecular weights `SPEC[s]['W']` in **kg/mol** (`N2 = 0.0280134`,
`O2 = 0.0319988`).

Unit discipline, stated once and enforced below: \(R_u = 8.31446261815324\)
J/(mol·K) pairs with \(W\) in **kg/mol**, so \(R = R_u/W = 296.80\) J/(kg·K) for
N2 — the correct number, with no factor of 1000 anywhere. Two mistakes are
possible and both have been made in practice:

| Stored \(W\) | Required \(R_u\) | \(R_{N_2}\) | Verdict |
|---|---|---|---|
| kg/mol (0.0280134) | 8.31446261815324 J/(mol·K) | 296.80 J/(kg·K) | correct, used here |
| kg/kmol (28.0134) | 8314.46261815324 J/(kmol·K) | 296.80 J/(kg·K) | equivalent, also correct |
| kg/kmol (28.0134) | 8.31446 J/(mol·K) | 0.2968 J/(kg·K) | **wrong by 1000x** |
| g/mol (28.0134) | 8.31446 | 0.2968 | same error, same cause |

The reference implementation stores kg/mol. The C99 port stores kg/mol in
`SPEC_W[]` and pairs it with `RU = 8.31446261815324`; a build-time check
(§5.7) asserts `RU/SPEC_W[SP_N2]` is 296.8 +- 0.1, which catches a kg/kmol
table against a J/(mol·K) constant at the first run instead of producing a
plausible-looking 0.297 J/(kg·K) gas constant.

#### 5.2.2 Sensible reference at 298.15 K

Every species internal energy is shifted so that \(u_s(T_{ref}) = 0\) at
\(T_{ref} = 298.15\) K:

\[
u_s(T) = u^\circ(T) - u^\circ(T_{ref}), \qquad h_s(T) = u_s(T) + R\,T
\]

Consequence: the only carrier of chemical energy in the model is the explicit
source term \(Q_{comb} = \eta\,m_f\,\mathrm{LHV}\,x_b(\theta)\), with LHV defined
at 298.15 K. This is what makes the LHV bookkeeping exact instead of approximate
(§5.4.5) and it removes \(\Delta h_f\) from every flux. It is also why **every**
enthalpy crossing a boundary must be the sensible static enthalpy \(h_s\), not
\(u_s\): \(h_s\) carries the flow work \(RT\). Using \(u_s\) in the valve flux
converts the filling problem from \(T \to \gamma T_{res}\) to \(T \to T_{res}\),
an \(O(1)\) error (this was found and fixed in the reference implementation
during this workstream; see §5.3.4).

LHV used by the model `[VERIFIED: standard values, 25 °C reference]`:

| Fuel | LHV | \(AFR_{st}\) |
|---|---|---|
| iso-octane `iC8H18` | 44.4 MJ/kg | 15.13 |
| n-heptane `nC7H16` | 44.6 MJ/kg | 15.17 |

#### 5.2.3 Mixture rules

Mass fractions \(Y = \{y_s\}\). All mixture properties are mass-weighted; no
pseudo-pure or mole-fraction shortcut is used:

\[
R_{mix} = R_u \sum_s \frac{y_s}{W_s}, \qquad
c_p = \sum_s y_s c_{p,s}(T), \qquad
c_v = c_p - R_{mix}, \qquad
\gamma = \frac{c_p}{c_v}
\]

Species with \(y_s = 0\) are skipped, so the loop cost is composition-dependent
in the reference code but fixed-length in the C build (the species set is the
full 9 with zero coefficients, §5.7).

Measured check `[MEASURED: T1b / verification/README.md]`: dry air at
300 K gives \(c_p = 1011.44\) J/(kg·K) and \(\gamma = 1.3985\); at 1000 K,
\(c_p = 1148.84\) J/(kg·K) and \(\gamma = 1.3349\). Textbook air at 300 K is
1005 J/(kg·K), \(\gamma = 1.400\) — the 0.6 % offset is the real
temperature-dependent \(c_p\) of the O2/N2 mixture, not an error. The 21/79
figure is a **mole** split (21 % O2, 79 % N2 by volume); by mass it is
23.3/76.7, there is no argon in the nine-species set, and \(c_p\) is evaluated
per kilogram from the mole split, not from the mass split.

#### 5.2.4 \(T(u)\) inversion — the only implicit step in the cylinder

The state carries internal energy, so temperature is recovered by inverting
\(u_s(T)\) at fixed composition. \(u_s(T)\) is strictly increasing
(\(c_v > 0\) everywhere on \([200,3500]\) K), so Newton is globally convergent
from any starting point in the bracket, and the bracket is enforced:

```
T = T_guess                          /* warm start from previous substep */
repeat 40 times:
    T = T - (u_s(T) - u_target) / c_v(T)
    T = clamp(T, 200, 3500)
```

**The iteration count is fixed at 40, not convergence-tested.** This is the
zero-malloc / deterministic pattern required by §2.4: a data-dependent loop
count makes the result depend on the floating-point path in a way that cannot be
bit-reproduced across builds. From a 2× off initial guess the residual falls
\(10^{-1} \to 10^{-2} \to 10^{-4} \to 10^{-8} \to 10^{-16}\); 40 iterations is
\(5\times\) margin past machine precision, so the extra cost is a few hundred
flops per substep and the tolerance on \(T\) is \(10^{-12}\) K.

Measured: at 25 iterations the \(u\) residual was \(10^{-8}\) J/kg, which made
the pressure map noisy at that level and stalled the independent DOP853
cross-check (§8, T4 cross-check) with micro-steps at \(t = t_0\). At 40 the
residual is at machine precision and the cross-check converges cleanly.

Guard: if \(|c_v| < 1\) J/(kg·K) the step is refused and `STATE_THERMO_FAIL` is
raised (§5.8). This cannot happen with the 9-species set, but it can with a
corrupted composition after a guard trip, and a silent division by ~0 would
propagate NaN into the pressure.

#### 5.2.5 Composition models

Two paths, selected at build time by `COMP_MODEL`:

**(a) Frozen complete combustion (Phase-1, default, used by all T-tests).**
Given the charge composition, compute the element moles \((b_C,b_H,b_O,b_N)\),
allocate oxygen to CO2 first, then H2O, then O2:

\[
n_{CO_2} = \min\!\left(b_C,\ \max\!\left(0,\ \tfrac12\left(b_O - \tfrac12 b_H\right)\right)\right)
\]
\[
n_{H_2O} = \min\!\left(\tfrac12 b_H,\ \max(0,\ b_O - 2n_{CO_2})\right)
\]
\[
n_{O_2} = \max\!\left(0,\ \tfrac12\left(b_O - 2n_{CO_2} - n_{H_2O}\right)\right),\quad
n_{CO} = \max(0,\ b_C - n_{CO_2}),\quad
n_{H_2} = \max\!\left(0,\ \tfrac12 b_H - n_{H_2O}\right)
\]

This is deliberately not equilibrium: rich mixtures yield CO and H2 with no
water-gas shift. Documented consequence (§5.9): burned-gas \(c_p\) is
under-predicted by roughly 1 % at \(\phi = 1.1\), because the shift
\(CO + H_2O \rightleftharpoons CO_2 + H_2\) is endothermic in the forward
direction at 2500 K. It is used because it is \(O(1)\) arithmetic, monotone, and
differentiable, which the stiff RK4 stages need.

**(b) Gibbs minimisation (Phase-2, available, verified standalone).**
Nine species, four element balances, Lagrange multipliers \(\lambda_e\):

\[
\mu_s = \frac{g_s^\circ(T)}{W_s} + \frac{R_uT}{W_s}\ln\!\left(\frac{y_s p}{p^\circ}\right) = \sum_e a_{s,e}\lambda_e
\]

solved by damped Newton in \((\ln n_s, \lambda_e)\), fixed 24 iterations with a
deterministic step limit. Measured worst element-balance residual over
\(\phi\in[0.2,1.2]\), \(T\in[350,3400]\) K, \(p\in\{1,20,80\}\) bar:
\(2.685\times10^{-14}\) (at \(\phi=0.2\), 350 K, 20 bar), max 21 iterations
(`verification/aux_b.py`). This path is not on the hot loop; it exists so the
frozen model's error is measurable rather than assumed.

#### 5.2.6 Adiabatic flame temperature (property-engine self-check)

Constant-\(h\), constant-\(p\) burn from 298.15 K, \(\phi\)-swept, air oxidiser:

| \(\phi\) | 0.6 | 0.8 | 1.0 | 1.1 |
|---|---|---|---|---|
| \(T_{ad}\), iC8H18 (K) | 1864.3 | 2184.3 | 2346.1 | 2231.8 |

n-heptane, \(\phi\) = 0.5 / 0.7 / 0.9: 1688.9 / 2046.7 / 2305.9 K.

`[VERIFIED: computed here from NASA-7 h°, consistent with standard tables to
0.5 %; the peak at phi ≈ 1 and the fall-off on the rich side are the correct
qualitative behaviour]`. This table is the property engine's acceptance test: a
sign error in any \(a_6\) or a unit slip in \(W\) moves it by hundreds of kelvin.

### 5.3 0D open-system cylinder (`core_cyl0d`)

#### 5.3.1 State and the first law

State vector, two doubles:

\[
\mathbf{y} = \begin{bmatrix} m \\ U \end{bmatrix},
\qquad m\ \text{[kg]}, \quad U = m\,u_s\ \text{[J]}
\]

Open-system first law, exactly as required, with \(u\) the specific internal
energy and \(h_i^0\) the stagnation enthalpy of the incoming stream:

\[
\frac{d(m u)}{dt} = \dot{Q}_{comb} - \dot{Q}_{wall} - p\frac{dV}{dt} + \sum_i \dot{m}_i\,h_i^0
\]

Expanded for the implemented state \((m,U)\):

\[
\frac{dm}{dt} = \dot{m}_{in} - \dot{m}_{out}
\]
\[
\frac{dU}{dt} = \dot{Q}_{comb} - \dot{Q}_{wall} - p\frac{dV}{dt} + \dot{m}_{in}h_{in}^0 - \dot{m}_{out}h_{out}^0
\]

with, for a bulk-velocity-free port state (quasi-steady orifice, \(u^2/2 \ll h\)),

\[
h^0 \approx h_s = u_s(T) + R_{mix}T
\]

\(R_{mix}T\) is 86 kJ/kg for air at 300 K against \(u_s = 0\): dropping it is a
100 % error on the intake flux. See §5.3.4.

Sign convention (§1.2): \(\dot{m}_{in} > 0\) into the cylinder, \(\dot{Q} > 0\)
into the gas, \(W = \int p\,dV > 0\) out of the gas.

#### 5.3.2 Crank-angle form and the \(\omega\) bookkeeping

The integrator advances crank angle, not time, because the burn profile and the
valve events are functions of \(\theta\). With \(d\theta = \omega\,dt\):

\[
\frac{dm}{d\theta} = \frac{\dot{m}_{in} - \dot{m}_{out}}{\omega}
\]
\[
\frac{dU}{d\theta} = \frac{1}{\omega}\left(\dot{Q}_{comb} - \dot{Q}_{wall} + \dot{m}_{in}h_{in} - \dot{m}_{out}h_{out}\right) - p\frac{dV}{d\theta}
\]

and since the heat-release rate is known per radian directly,
\(\dot{Q}_{comb}/\omega = \eta\,m_f\,\mathrm{LHV}\,dx_b/d\theta_{rad}\), the
implemented form is

\[
\frac{dU}{d\theta} = \underbrace{\eta\,m_f\,\mathrm{LHV}\,\frac{dx_b}{d\theta_{rad}}}_{\text{[J/rad]}}
 + \frac{1}{\omega}\left(-\dot{Q}_{wall} + \dot{m}_{in}h_{in} - \dot{m}_{out}h_{out}\right)
 - p\frac{dV}{d\theta}
\]

**Two \(\omega\) traps, both hit during implementation, both now regression-tested:**

| Trap | Wrong | Right | Factor at 2000 rpm |
|---|---|---|---|
| Wiebe gives \(dx_b/d\theta\) per **degree** | \(dx_b \cdot \pi/180\) | \(dx_b \cdot 180/\pi\) | 3.29e4 |
| \(Q_c\) already per radian, divided by \(\omega\) again | \(Q_c/\omega\) | \(Q_c\) | 209 |

The first produced \(Q_c = 7.3\) J instead of 1533 J. The second produced the
same 209× shortfall from the other direction. Both are caught by T2a/T3b, which
assert the *integral*, not the rate, so a wrong \(\omega\) cannot hide.

Total released heat is evaluated algebraically, never integrated:

\[
Q_{comb} = \eta\,m_f\,\mathrm{LHV}\,x_b(\theta_{end})
\]

which is exact for any step size because \(x_b\) is a state function of
\(\theta\) alone (§5.4.1). The measured cycle integral equals
\(m_f\,\mathrm{LHV}\) to 0.000e+00 relative (T3b) and \(1533.004\) J against
\(m_f\,\mathrm{LHV} = 1533.004\) J (T2b).

#### 5.3.3 Kinematics and wetted area

Slider-crank, \(\theta\) from firing TDC, \(a = S/2\), \(l\) = conrod:

\[
V(\theta) = V_c + A_p\left(l + a - a\cos\theta - \sqrt{l^2 - a^2\sin^2\theta}\right),
\qquad V_c = \frac{V_d}{CR - 1}
\]

\[
\frac{dV}{d\theta} = A_p\left(a\sin\theta + \frac{a^2\sin\theta\cos\theta}{\sqrt{l^2 - a^2\sin^2\theta}}\right)
\]

**The second term is positive.** Differentiating
\(-\sqrt{l^2-a^2\sin^2\theta}\) gives
\(+a^2\sin\theta\cos\theta/\sqrt{\cdot}\); a sign slip here (found and fixed in
the reference implementation) moves the compression work by 0.167 in \(pV^\gamma\)
at TDC, which is 0.3 % of peak pressure but a first-order error in \(W\).

Wetted area (head deck + piston crown + exposed liner):

\[
A_{wall}(\theta) = 2A_p + \pi B\,\frac{V(\theta)}{A_p}
\]

Mean piston speed \(S_p = 2S\,n/60\) [m/s] with \(n\) in rev/min. The factor 2
is 2 strokes per revolution — the piston covers one stroke down and one stroke
up in every revolution — and it is the same for a two-stroke and a four-stroke.
It has nothing to do with how many power strokes occur: that is one per
revolution for a two-stroke and one per two revolutions for a four-stroke, and
it enters only through the cycle period, never through \(S_p\).

#### 5.3.4 Valve flow and the upwind enthalpy

Quasi-steady compressible orifice, `[VERIFIED: standard isentropic nozzle with
discharge coefficient, identical to §4.6.4]`:

\[
\dot{m} =
\begin{cases}
A_{eff}\,p_u\sqrt{\dfrac{\gamma}{R T_u}}\left(\dfrac{2}{\gamma+1}\right)^{\frac{\gamma+1}{2(\gamma-1)}}, & \dfrac{p_d}{p_u} \le r_c \\[2mm]
A_{eff}\,\dfrac{p_u}{\sqrt{R T_u}}\sqrt{\dfrac{2\gamma}{\gamma-1}\left(r^{2/\gamma} - r^{(\gamma+1)/\gamma}\right)}, & r > r_c
\end{cases}
\]
\[
r = \frac{p_d}{p_u},\qquad r_c = \left(\frac{2}{\gamma+1}\right)^{\frac{\gamma}{\gamma-1}}
\]

Effective area from §4.6.4: \(A_{eff} = C_d\min(\pi D_v L\cos\beta,\ \pi D_v^2/4)\),
half-sine lift over the event, seat-throat capped. \(D_v = 0.033\) m,
\(C_d = 0.60\), \(\beta = 45°\), \(L_{max} = 0.010\) m in the reference engine.

Upwind selection — the stream that crosses the boundary carries *its own* state:

| Path | \(\dot{m}\) sign | \(h\) used |
|---|---|---|
| Intake, \(p_i \ge p\) | + | \(h_s(Y_u, T_i)\) — port state |
| Intake backflow, \(p_i < p\) | − | \(h_s(Y_{mix}, T)\) — interior state |
| Exhaust out, \(p \ge p_e\) | + | \(h_s(Y_{mix}, T)\) — interior state |
| Exhaust backflow, \(p_e > p\) | − | \(h_s(Y_b, T_e)\) — **`T_e`, not `T`** |

The last row is carry-over C2 from Rev A.3 applied here: on outlet backflow the
gas entering the cylinder is the exhaust reservoir gas at \(T_e\), never the
interior gas. Using the interior temperature would make the backflow flux
identically zero in energy, which silently deletes the residual-gas enthalpy.

**Measured defect and fix (this revision).** The reference implementation
initially passed \(u_s\) rather than \(h_s = u_s + R_{mix}T\) through the valve.
Every closure test still passed, because T2b checks the *discrete identity*
\(U_{end}-U_0 = Q_c - Q_w + H_{in} - H_{out} - W\), and a consistent-but-wrong
flux satisfies it exactly. The error is only visible against physics: a volume
filled adiabatically from a reservoir must reach \(T\) such that
\(u_s(T) = h_s(T_{res})\), i.e. \(T \to \gamma T_{res}\), and the \(u_s\) form
gives \(T_{res}\).

Magnitude in the reference engine, before and after the fix:

| Quantity (T2b, 720°) | \(u_s\) flux (wrong) | \(h_s\) flux (correct, A.5) |
|---|---|---|
| trapped mass / \(\rho_iV_d\) | 1.268 | 1.0046 |
| \(T_{max}\) | 1743.9 K | 2484.9 K |
| cycle work \(W\) | 451.8 J | 620.8 J |
| \(Q_w\) | 605.9 J | 234.7 J |

(The wrong-flux column is from the A.4 cycle, where the Woschni latch was also
mis-set; the comparison is qualitative — three of the four numbers move by
more than 30 %, in directions that cannot be confused. The \(h_s\) column is
the current T2b run.)

The trapped-mass ratio above 1 is the giveaway: with the wrong flux the model
converged to an over-full, under-hot cylinder. This is recorded because it is
exactly the class of error a "self-consistent" residual test cannot catch, and
the suite now carries a dedicated check — T2c, adiabatic tank fill, which fails
the \(u_s\) variant by 25.9 % (300.000 K measured against 404.836 K analytic).

#### 5.3.5 Burned-gas algebra, and why composition is not a state variable

Two different masses share the name "burned", and conflating them was a real
defect in the first draft:

\[
m_{f,b}(\theta) = \eta\,m_f\,x_b(\theta)\ \ \text{(burned FUEL, kg)}
\]
\[
Y_b(\theta) = x_r + \left(1 - x_r\right) x_b(\theta)\ \ \text{(burned GAS mass fraction, -)}
\]

\(Y_b\) is the composition variable that blends reactant and product
properties:

\[
c_p = (1-Y_b)\,c_{p,u}(T) + Y_b\,c_{p,b}(T), \quad
u_s = (1-Y_b)\,u_{s,u}(T) + Y_b\,u_{s,b}(T), \quad
R = (1-Y_b)\,R_u + Y_b\,R_b
\]

**Why \(m_{f,b}/m\) is wrong.** Fuel is 5-7 % of the trapped charge mass
(\(1/(1+AFR)\approx0.062\) for a stoichiometric iso-octane charge). With
\(Y_b = m_{f,b}/m\), the composition at the end of combustion is 94 % reactant
and 6 % product: the cylinder never becomes burned gas, \(c_p\), \(R\) and
\(\gamma\) stay at their fresh-charge values through the entire expansion, and
\(p\), \(T\) and the wall heat flux are computed on the wrong gas. The
energy balance still closes (it was never the problem), which is why only the
pressure trace shows it: measured on the reference SI engine, correcting this
moved \(p_{max}\) 47.3 -> 49.9 bar, \(T_{max}\) 2368 -> 2428 K and
\(W\) 582 -> 623 J.

Every kilogram of charge that passes through the flame becomes product gas, so
the correct statement is that \(Y_b\) runs from the residual fraction
\(x_r = m_{res}/m\) at IVC to 1.0 at the end of combustion. \(x_r = 0\) for a
scavenged reference case (T2b, T4); a real engine runs \(x_r\) = 0.03-0.10.
*(Implementation note for \(\eta < 1.0\): use \(Y_b = x_r + (1 - x_r)\,\eta\,x_b\)
so unburned charge retains fresh-reactant properties; see carry-over C12 in §9.)*

Burned fuel stays algebraic, not integrated. Consequences, all deliberate:

1. The Wiebe normalisation is exact by construction: \(\int dx_b = 1\) implies
   \(m_{f,b}(\theta_{end}) = \eta m_f\) to machine precision, independent of
   step size and of the burn-rate model (T3a), and \(Y_b(\theta_{end}) = 1\).
2. Composition leaves the state vector, so there is no advection-diffusion
   stiffness between \(Y_b\) and \(m\); the stiffest eigenvalue of the cylinder
   ODE is the wall heat-transfer one, which is benign.
3. During valve overlap the trapped mass changes but \(Y_b\) depends only on
   \(\theta\), so incoming fresh charge dilutes the burned fraction — the
   physical behaviour — without any extra transport equation.
4. On backflow the products leave but \(Y_b\) does not decrease. This is a
   Phase-1 simplification: it over-predicts \(Y_b\) after heavy exhaust
   backflow. Documented in §5.9; the fix is to carry burned mass as a third
   state with an upwind flux, a 3-line change to the RHS.

#### 5.3.6 Integration and the discrete energy identity

Classical RK4 in \(\theta\), fixed step, no adaptive control (determinism, §2.4).
Integrals of \(p\,dV\), \(\dot{Q}_w\), \(\dot{m}h\) use the trapezoidal rule on
end-of-step states; \(Q_{comb}\) uses the exact algebraic form of §5.3.2.

\[
W = \oint p\,dV \approx \sum_k \tfrac12\left(p_k + p_{k+1}\right)\left.\frac{dV}{d\theta}\right|_{\theta_{k+1/2}}\Delta\theta
\]

Discrete identity asserted every cycle:

\[
U_{end} - U_0 = Q_{comb} - Q_w + H_{in} - H_{out} - W
\]

Measured (T2b, 720°, \(\Delta\theta = 0.125°\), 5760 steps):

| quantity | value |
|---|---|
| \(Q_{comb}\) | 1533.004 J |
| \(Q_w\) | 234.65 J (15.31 %) |
| \(W\) (indicated, closed + pump) | 620.76 J |
| \(p_{max}\) / \(T_{max}\) | 50.51 bar / 2484.9 K |
| \(m\) at IVC (\(m_{ivc}\)) | \(6.0587\times10^{-4}\) kg |
| \(m_{in}\) / \(m_{out}\) | \(5.4238\times10^{-4}\) / \(5.8196\times10^{-4}\) kg |
| \(m_0 \to m_{end}\) (720°) | \(6.3486\times10^{-5} \to 2.3903\times10^{-5}\) kg |
| \(\|res_e\|/Q_{comb}\) | \(4.72\times10^{-6}\) (7.2 mJ out of 1533 J) |
| \(\|res_m\|/m_{ref}\) | \(1.02\times10^{-5}\) |
| \(\eta_{vol}\) | 1.0046 |

Step-size table for the same case (energy residual normalised by \(Q_{comb}\)):

| \(\Delta\theta\) | \(\|res_e\|/Q_{comb}\) | observed order | \(\|res_m\|/m_{ref}\) |
|---|---|---|---|
| 0.5° | \(4.202\times10^{-5}\) | — | \(5.62\times10^{-5}\) |
| 0.25° | \(1.456\times10^{-5}\) | 1.530 | \(3.09\times10^{-6}\) |
| 0.125° | \(4.720\times10^{-6}\) | 1.625 | \(1.02\times10^{-5}\) |

Both residuals are trapezoid truncation error on fluxes with a near-discontinuous
start at the valve events; the observed order sits between 1 and 2 (the kink at
IVO/EVC costs half an order) and the residual is bounded by the substep size, not
by an instability. \(W\) here is now consistent with T4 below (620.8 J against
623.3 J; the 0.4 % is the pump loop and the coarser step). \(Q_w\) is not
directly comparable and should not be forced to be: this window is all 720°, so
it includes exhaust-stroke loss, while T4 reports IVC → EVO only (184.3 J,
12.02 %). The earlier A.4 table reported \(Q_w = 651.4\) J / \(W = 429.9\) J,
which could not be reconciled with either, because the Woschni reference state
(\(p_{ivc}, V_{ivc}, T_{ivc}\)) was latched at \(-360°\) TDC instead of IVC,
inflating \(V_d/V_{ivc}\) by 9.5× and the \(\Delta p\)-term velocity by the same
factor.

Reference SI engine, 2000 rpm, \(\phi\) = 0.9, CR 10.5, \(p_i\) = 1 bar,
\(T_i\) = 300 K (T4): \(p_{max}\) 49.94 bar, \(T_{max}\) 2427.5 K,
IMEP 12.478 bar, \(\eta_i\) 40.66 %, \(Q_w/Q_{comb}\) 12.02 %, \(W\) 623.3 J.
Adiabatic variant: 50.99 bar, 2521.5 K, 13.486 bar, 43.95 %, 673.7 J.
Hohenberg variant: 50.05 bar, 2444.1 K, 12.552 bar, 40.90 %, \(Q_w/Q_{comb}\)
12.12 %, 627.0 J. The 2.6 % spread in \(Q_w\) between the two correlations
(12.02 % vs 12.12 % of \(Q_{comb}\)) is the honest uncertainty of a 0D wall model
and is stated as such; it propagates to 0.6 % in IMEP.

CRDI reference (same geometry, CR 16.5, \(\phi\) 0.70, \(p_i\) 2 bar,
\(T_i\) 330 K, double Wiebe \(\beta = 0.30\), ignition by the Wolfer integral):
\(p_{max}\) 130.54 bar, \(T_{max}\) 1958.8 K, IMEP 19.332 bar, \(\eta_i\) 46.24 %,
\(Q_w/Q_{comb}\) 12.57 %, \(W\) 965.7 J, \(\theta_{ign} = \theta_{soc} = -5.03°\) aTDC,
\(I_{end} = 1.515\). The pump loop on this case is stiffer (CR 16.5 raises
\(|dp/dV|\)); RK4-vs-DOP853 convergence is first order at \(\Delta\theta = 0.5°\)
(\(2.8\times10^{-7}\) at 0.0625°), which is why the CRDI default step is 0.0625°,
not 0.25°.

### 5.4 Combustion models (`core_comb`)

#### 5.4.1 Single Wiebe (SI)

\[
x_b = 1 - \exp\!\left[-a\left(\frac{\theta-\theta_{soc}}{\Delta\theta_b}\right)^{m+1}\right],
\qquad
\frac{dx_b}{d\theta} = \frac{a(m+1)}{\Delta\theta_b}z^m\exp(-az^{m+1}),
\quad z = \frac{\theta-\theta_{soc}}{\Delta\theta_b}
\]

with \(a = 5.0\), \(m = 2.0\) `[VERIFIED: standard Wiebe parameters; a = 5
gives x_b = 0.9933 at z = 1, i.e. the "burn duration" contains 99.3 % of the
fuel, and a = 6.908 would give 99.9 %]`. Defaults: \(\theta_{soc} = -10°\) aTDC,
\(\Delta\theta_b = 50°\).

Normalisation: \(\int_0^\infty (dx_b/d\theta)\,d\theta = 1\) exactly, because the
substitution \(w = az^{m+1}\) gives \(\int_0^\infty e^{-w}dw = 1\). Measured:
1.000000000000, \(dx_b \ge 0\) everywhere (minimum 0.000e+00), \(x_b(\Delta\theta_b)\)
= 0.993262, \(x_b(\theta\to\infty)\) = 1.000000000000 (T3a).

#### 5.4.2 Double Wiebe (CRDI)

Premixed + diffusion, two independent \((a,m,\Delta\theta)\) sets with weights
\(\beta\) and \(1-\beta\):

\[
x_b = \beta\left[1 - e^{-a_p z_p^{m_p+1}}\right] + (1-\beta)\left[1 - e^{-a_d z_d^{m_d+1}}\right]
\]
\[
z_p = \frac{\theta-\theta_{soc}}{\delta_p\,\Delta\theta_b}
\quad\text{(premixed, short)},\qquad
z_d = \frac{\theta-\theta_{soc}}{\Delta\theta_b}
\quad\text{(diffusion, long)}
\]

**The premixed term carries the short denominator.** The premixed spike is the
fast burn of the fuel that has already evaporated and mixed during the ignition
delay; it is over within \(\delta_p\Delta\theta_b\), typically 30-40 % of the
burn window. The diffusion tail is the long, mixing-limited burn that runs to
\(\Delta\theta_b\). The first draft had the two denominators exchanged, which
produced a 60 %-weight, full-length premixed term and a 40 %-weight, 0.4-length
diffusion term: a heat-release shape with the diffusion spike in front, i.e. a
diesel burning like a spark-ignition engine with a long tail. The integral is
unaffected, so only the pressure trace revealed it.

Defaults: \(\beta = 0.30\) premixed mass fraction, \(a_p = a_d = 5.0\),
\(m_p = 2.0\), \(m_d = 1.0\), \(\delta_p = 0.35\). Each term normalises
independently, so the total is exactly 1 for any \(\beta\) - the weights cannot
break the energy balance (T3a: double integral 1.000000000000,
\(x_b(\Delta\theta_b)\) = 0.997305).

`[ASSUMED: beta = 0.30, delta_p = 0.35, m_d = 1.0 are representative of a
medium-duty CRDI at 2000 rpm and part load; valid ranges beta 0.20-0.35,
delta_p 0.25-0.50, m_d 0.8-1.2, m_p 1.5-2.5. They set the shape of the
heat-release curve, not its integral.]`

#### 5.4.3 Ignition delay

Two correlations, both SI, both integrated as a crank-angle integral:

**Douaud–Eyzat (SI, knock):**

\[
\tau = 1.768\times10^{-2}\left(\frac{ON}{100}\right)^{3.402}p_{bar}^{-1.05}\exp\!\left(\frac{3800}{T}\right)\ \text{[s]}
\]

`[VERIFIED: Douaud & Eyzat 1978 form; p in bar, T in K, ON = octane number]`
Reference ON = 95.

**Wolfer (diesel):**

\[
\tau = 0.44\times10^{-3}\,p_{bar}^{-1.19}\exp\!\left(\frac{4650}{T}\right)\ \text{[s]}
\]

`[VERIFIED: Wolfer 1938 form as given in Heywood, p in bar]`

Both are written with \(p_{bar} = p_{Pa}/10^5\) **explicitly**, because both
constants were fitted with pressure in bar. Writing \(p_{Pa}\) with a
\(10^{-5}\) coefficient instead is the kPa/Pa trap of §4.7 in another place; the
guard is that \(p\) is converted at the correlation boundary and the comment
names the unit.

#### 5.4.4 Ignition criterion and start-of-combustion

Livengood–Wu integral, in crank angle:

\[
I(\theta) = \int_{\theta_{ivo}}^{\theta}\frac{d\theta'}{\omega\,\tau\left(p(\theta'),T(\theta')\right)},
\qquad \text{ignition at } I = 1
\]

Because \(\tau\) depends only on the (p,T) trace, \(I\) scales as
\(1/\omega\): at half engine speed the same crank window is twice as much
time, so \(I\) **doubles**. Measured (T3c): \(I(2000) = 1.514899\),
\(I(1000)/I(2000) = 2.000000000000\), \(I(500)/I(2000) = 4.000000000000\)
- exact, because \(\omega\) factors out of the integral analytically.

The first version of the harness divided the integrand by 2 and labelled the
result "1000 rpm"; that is 4000 rpm, and it printed the ratios upside down
(0.5, 0.25) while the prose claimed the correct physics. This matters beyond
bookkeeping: a mis-scaled \(I\) moves \(\theta_{ign}\) by degrees and decides
whether a cold-start case fires at all.

Analytic check with constant \(\tau\): \(I(\Delta t = \tau/2) = 0.500000000000\),
\(I(\Delta t = \tau) = 1.000000000000\); reference \(\tau = 0.6551\) ms.

`theta_soc` is found by bracketing \(I\) on the motored trace and linear
interpolation of the crossing (not root-finding on the burning trace — the burn
must not feed back into its own ignition timing).

**\(\theta_{soc} = \theta_{ign}\) exactly.** The first draft added an
undocumented \(+1°\) offset, which made the reported start of combustion
disagree with the ignition angle printed beside it and hid the fact that it was
a placeholder. There is no physical basis for it in a single-zone model: the
delay integral reaching unity *is* the definition of ignition, and the first law
starts releasing heat at that crank angle. Any real lag between kernel growth
and a measurable pressure rise belongs inside \(\tau\), not in an offset
applied after the fact. Measured: \(\theta_{ign} =
-5.025°\) aTDC at \(p = 71.37\) bar, \(T = 806.2\) K, with \(\tau(TDC) = 0.7868\)
ms at 74.81 bar / 813.5 K.

Guard: if \(I_{end} < 1\) the engine is declared non-firing, `SIM_WARN_NO_IGNITION`
is set, and \(x_b \equiv 0\) for that cycle. \(\tau\) is floored at \(10^{-7}\) s
and capped at 10 s to keep \(1/(\omega\tau)\) finite when a guard has pushed
\(T\) to its floor.

#### 5.4.5 Charge limits (smoke / rich guards)

\[
\phi_{used} = \min(\phi_{req}, \phi_{smoke}) \quad\text{(diesel)},\qquad
\phi_{used} = \min(\phi_{req}, 1.25) \quad\text{(SI)}
\]

with \(\phi_{smoke} = 0.70\) `[ASSUMED: modern CRDI smoke limit, valid range
0.65-0.80; Bosch smoke-number-limited AFR is 1.3-1.6 x stoichiometric]`. The
guard sets `SIM_WARN_SMOKE_LIMIT` and the fuel mass is recomputed from the
trapped air:

\[
m_f = \frac{m_{air}}{AFR_{st}/\phi_{used}}
\]

This is not cosmetic. The single-zone model has no mixing, so at \(\phi = 1\) it
returns stoichiometric products with zero soot and a \(T_{max}\) that no diesel
reaches; the guard keeps the model inside its calibration box and makes the
violation visible in telemetry rather than silently plausible.

#### 5.4.6 Heat-release bookkeeping

\[
\dot{Q}_{comb}\big|_{\theta} = \eta\,m_f\,\mathrm{LHV}\,\frac{dx_b}{d\theta_{rad}}
\quad\text{[J/rad]}, \qquad
Q_{comb}^{cycle} = \eta\,m_f\,\mathrm{LHV}\ \text{[J]}
\]

This is **energy per radian, not power**. The power form is
\(\dot{Q}_{comb}[\mathrm{W}] = \omega\,\dot{Q}_{comb}[\mathrm{J/rad}]\). Because
the cylinder ODE is integrated in crank angle, the J/rad form is the one that
enters the RHS directly, and no further multiplication by \(\omega\) is made —
multiplying again is the 209x error at 2000 rpm recorded in §5.3.2.

Only \(x_b\) is integrated; the fuel energy enters once, through this source.
Verified (T3b): \(Q_c = Q_{ref} = 1487.013521\) J, relative difference
0.000e+00, \(x_b\) monotone on \([0,1]\).

\(\eta\) (`eta_comb`) is the combustion efficiency, default 1.0; it is the
single place where unburned HC/CO losses can be entered without touching the
chemistry.

### 5.5 Wall heat transfer and mechanical friction (`core_ht`)

#### 5.5.1 Woschni 1967 — the unit conversion that must be derived, not guessed

Textbook form, \(p\) in **kPa**:

\[
h = 3.26\,B^{-0.2}p_{kPa}^{0.8}T^{-0.55}w^{0.8}\quad[\mathrm{W\,m^{-2}K^{-1}}]
\]

Converting to SI by algebra, term by term:

\[
p_{kPa}^{0.8} = \left(\frac{p_{Pa}}{1000}\right)^{0.8} = \frac{p_{Pa}^{0.8}}{1000^{0.8}},
\qquad 1000^{0.8} = 251.1886
\]

\[
\boxed{h = \underbrace{\frac{3.26}{251.1886}}_{0.0129779}B^{-0.2}p_{Pa}^{0.8}T^{-0.55}w^{0.8}}
\]

Multiplying by \(1000^{0.8}\) instead of dividing inflates \(h\) by
\(1000^{1.6} = 6.31\times10^{4}\). In the reference implementation this produced
\(h \approx 819\) W/(m²K) where the model needs 0.0130, a \(T_{max}\) that
collapsed to the 200 K floor and \(Q_w = 1.6\times10^{7}\) J — a 4-order-of-
magnitude error that looks like an instability, not like a unit bug. The
independent cross-check that caught it: Hohenberg's SI coefficient is 0.01300
(§5.5.3), i.e. the two correlations agree to 0.2 % when both are converted
correctly. **Always cross-check a converted empirical coefficient against a
second correlation.**

Dimensional honesty: the correlation is *not* dimensionally homogeneous. The
coefficient 0.012978 carries the units
kg⁻⁰·⁸ m⁰·² s¹·⁶ K⁰·⁵⁵ W m⁻²K⁻¹ that make the product come out in
W m⁻² K⁻¹:

| Factor | Dimension | Exponent contribution |
|---|---|---|
| \(B^{-0.2}\) | m⁻⁰·² | m |
| \(p^{0.8}\) | Pa⁰·⁸ = kg⁰·⁸ m⁻⁰·⁸ s⁻¹·⁶ | kg, m, s |
| \(T^{-0.55}\) | K⁻⁰·⁵⁵ | K |
| \(w^{0.8}\) | m⁰·⁸ s⁻⁰·⁸ | m, s |
| product | kg⁰·⁸ m⁻⁰·² s⁻²·⁴ K⁻⁰·⁵⁵ | ≠ kg m⁰ s⁻³ K⁻¹ |

Hence the coefficient must absorb the mismatch, and hence the conversion is an
algebraic step that is either right or wrong by a known factor — never an
intuition.

Burn/exchange velocity:

\[
w = C_1S_p + (1-f_o)\,C_2\frac{V_dT_{ivc}}{p_{ivc}V_{ivc}}\left(p - p_{mot}\right),
\qquad C_2 = 3.24\times10^{-3}\ \mathrm{m\,s^{-1}K^{-1}}
\]

\[
p_{mot} = p_{ivc}\left(\frac{V_{ivc}}{V}\right)^{\gamma_{ivc}}
\]

Note the \(\Delta p\) term is a **ratio** group: \((p-p_{mot})/p_{ivc}\) and
\(V_d/V_{ivc}\) are dimensionless, so this term needs no unit conversion and the
constant \(C_2\) is unit-invariant. Only the leading 3.26 converts. This is worth
stating because it is where people "helpfully" convert twice.

\(C_1 = 2.28\) closed period, \(6.18\) gas exchange
`[VERIFIED: Woschni 1967 coefficients as tabulated in Heywood]`.

#### 5.5.2 The \(C_1\) blend — a discontinuity that breaks integrator order

A hard switch \(C_1 = 2.28 \to 6.18\) at a valve event makes \(h\) discontinuous,
and any integrator stage that straddles the event sees a jump. Measured in this
implementation: the RK4-vs-DOP853 cross-check lost order entirely and a single
\(0.5°\) step carried a \(3.2\times10^{-3}\) J error, matching
\((160-72)\cdot A\cdot\Delta T\cdot(h/6)/\omega\) analytically — i.e. exactly one
Kutta stage of a half-open valve.

The fix is a blend on a lift scale:

\[
f_o = \frac{L_i + L_e}{L_i + L_e + \ell_0}, \qquad \ell_0 = 10\ \mu m,
\qquad C_1 = 2.28 + 3.90\,f_o
\]

so \(f_o \to 0\) at closed, \(\to 1\) when either valve is open by \(\gg 10\ \mu m\),
and \(C_1\) is \(C^\infty\) in \(\theta\) through the half-sine lift. \(f_o\) also
multiplies the \(\Delta p\) term's suppression factor \((1-f_o)\): the motored-
pressure term is a closed-period concept and must vanish once the valves are
open. After the blend the cross-check recovered orders 3.98 / 3.88 / 3.49 (T4).

Also enforced: \(w \ge \max(0.05\,S_p,\ 0.5\ \mathrm{m/s})\). The relative
floor alone is not enough — at \(\omega = 0\) (cranking, or the first step of a
spin-up) \(0.05\,S_p\) is itself zero, so \(h \to 0\) exactly where the wall
model matters most. The absolute 0.5 m/s floor is the crank-driven gas velocity
produced by the starter motor compressing the charge; it keeps \(h\) finite and
positive at zero speed.

#### 5.5.3 Hohenberg 1979

\[
h = 130\,V^{-0.06}p_{bar}^{0.8}T^{-0.4}\left(S_p + 1.4\right)^{0.8}
\]

\[
p_{bar}^{0.8} = p_{Pa}^{0.8}\cdot(10^{-5})^{0.8} = p_{Pa}^{0.8}\cdot10^{-4}
\;\Rightarrow\; h = 0.01300\,V^{-0.06}p_{Pa}^{0.8}T^{-0.4}(S_p+1.4)^{0.8}
\]

`[VERIFIED: Hohenberg 1979; the (Sp + 1.4) term is a unit-carrying constant, Sp
in m/s, 1.4 in m/s]`. \(V\) in m³. The 1.4 m/s offset is what keeps \(h\) finite
at zero speed, which is why Hohenberg is the safer choice for cranking and
motoring studies.

Measured against Woschni on the same cycle: \(Q_w/Q_{comb}\) 12.12 % vs 12.02 %,
\(T_{max}\) 2444.1 vs 2427.5 K, IMEP 12.552 vs 12.478 bar — a 0.8 % difference
in \(Q_w\), 0.6 % in IMEP, and 0.7 % in peak temperature. The two correlations
agree far more closely here than on the A.4 cycle (which had a mis-set Woschni
reference state); the remaining spread bounds the model's wall-heat uncertainty
honestly.

#### 5.5.4 Wall temperature

\(T_{wall}\) is an input, default 450 K (SI) / 480 K (diesel)
`[ASSUMED: time-averaged metal temperature, valid 400-550 K; the model has no
wall thermal inertia, so a transient cold start must not use this value]`.
Local variation between crown, liner and deck is ignored; \(A_{wall}\) is the
total wetted area and \(T_{wall}\) is a single lumped temperature. Documented in
§5.9.

#### 5.5.5 Chen–Flynn FMEP

\[
\mathrm{FMEP} = (a + b\,p_{max})\tanh\!\left(\frac{\omega}{\omega_\epsilon}\right)
 + c\,S_p + d\,S_p^2 \quad\text{[bar]}
\]

\[
\mathrm{FMEP}_{Pa} = 10^5\cdot\mathrm{FMEP}_{bar}
\]

`[VERIFIED: Chen & Flynn 1965 form]`, coefficients
`[ASSUMED: a = 0.50 bar, b = 5.0e-3, c = 0.060 bar/(m/s), d = 1.5e-3
bar/(m/s)^2; valid ranges a 0.4-1.0, b 0.004-0.007, c 0.04-0.08,
d 1.0e-3-2.0e-3]`. Every term is a pressure in bar, so the whole expression is
converted once — feeding SI pressures into \(b\) would be a \(10^{5}\) error.

The `tanh(omega/omega_eps)` gate, \(\omega_\epsilon = 20\) rad/s, is required by
the same argument as the turbo shaft (§5.6.4): a constant Coulomb FMEP at
\(\omega = 0\) means the engine cannot be cranked from rest and puts a jump at
the start of any spin-up. \(cS_p\) and \(dS_p^2\) already vanish as \(\omega\)
and \(\omega^2\).

Measured at the reference SI condition (\(p_{max}\) 49.94 bar,
\(S_p\) 5.733 m/s, 2000 rpm, \(\omega\) = 209.44 rad/s, \(V_d = 4.9956\times10^{-4}\) m³):
FMEP = 1.1430 bar = 114.30 kPa, \(W_{fric}\) = 57.10 J/cycle against
\(W_i\) = 623.35 J. Mechanical efficiency 91.61 %, BMEP 11.335 bar. FMEP at
exactly zero speed: 0.0 (gate verified).

### 5.6 Dynamic turbocharger (`core_turbo`)

#### 5.6.1 Shaft dynamics

The shaft balance is a **momentum** balance, so the left-hand side must be a
torque:

\[
J\,\omega\,\frac{d\omega}{dt} = P_t\,\eta_{mech} - P_c - P_f(\omega)\qquad[\mathrm{W}]
\]

(equivalently \(J\,d\omega/dt = (P_t\eta_{mech} - P_c - P_f)/\omega\), a torque
in N·m). Writing \(J\,d\omega/dt = P_t\eta_{mech} - P_c - P_f\) equates a torque
to a power and is dimensionally wrong; it is off by a factor \(\omega\) and
happens to look right only because both sides are "per second" quantities in
loose engineering shorthand.

Integrated in \(x = \omega^2\), which removes the \(\omega \to 0\) singularity:

\[
\frac{dx}{dt} = \frac{2}{J}\left(P_t\eta_{mech} - P_c - P_f(\sqrt{x})\right),
\qquad \omega = \sqrt{\max(x,0)}
\]

`[VERIFIED: standard turbo shaft balance]`. \(J = 3.0\times10^{-5}\) kg·m²
`[ASSUMED: small automotive turbocharger shaft and wheels, valid 1e-5-3e-4]`,
\(\eta_{mech} = 0.96\).

The momentum form \(d\omega/dt = R/(J\omega)\) is singular at rest and produces
\(\omega(t) \propto \sqrt{t}\) with an infinite initial slope; the \(x\)-form has
a finite \(dx/dt\) at \(x = 0\) (measured \(1.902\times10^{8}\) rad²/s² per s)
and integrates spin-up from rest with no special case. Both forms are exported;
`shaft_rhs` is for telemetry, `shaft_rhs_sq` is what the integrator uses.

**Speed scale.** \(\omega_{ref} = 10\,000\) rad/s ≈ 95 500 rpm and
\(J = 3.0\times10^{-5}\) kg·m². The first draft used 12 000 rpm for
\(\omega_{ref}\), which is not a turbocharger speed at all: it produced a shaft
time constant of 7.7 ms (a real small turbo spools in 0.3-1.5 s) and a pressure
ratio of 4.7 at 18 000 rpm. The reference point now sits where the machines
actually run, and the spin-up time constant follows from \(J\omega^2/(2P)\)
(measured 0.45 s, §5.6.7).

#### 5.6.2 Compressor (Phase-1 parametric map)

\[
\Pi_{surge}(\omega) = 1 + \min\left(2.6\left(\frac{\omega}{\omega_{ref}}\right)^2,\ \Pi_{surge,max}\right),
\qquad \omega_{ref} = 10\,000\ \mathrm{rad/s}
\]

\[
x = \frac{\Pi_c - 1}{\Pi_{surge}-1},\quad
\dot{m}_c = \dot{m}_{ref}N\sqrt{1-x^2},\quad
\eta_c = \mathrm{clamp}\left(\eta_{max} - 0.22x^2 - 0.10\max(0,N-1)^2,\ 0.45,\ \eta_{max}\right)
\]

\[
P_c = \frac{\dot{m}_c\,c_{p,a}T_0}{\eta_c}\left(\Pi_c^{\frac{\gamma_a-1}{\gamma_a}} - 1\right),
\qquad
T_2 = T_0\left(1 + \frac{\Pi_c^{\frac{\gamma_a-1}{\gamma_a}} - 1}{\eta_c}\right)
\]

with \(N = \omega/\omega_{ref}\), \(\dot{m}_{ref} = 0.027\) kg/s,
\(\eta_{max} = 0.78\), \(\Pi_{surge,max} = 3.2\),
\(\Pi_c = \mathrm{clamp}(\Pi_{req}, 1, \Pi_{surge})\).
`[ASSUMED: parametric placeholder shaped to be monotone in speed and decreasing
in pressure ratio; PR_surge_max = 3.2, mdot_ref = 0.027 kg/s for a small turbo
on a 0.5-2.0 L engine. NOT a real compressor map — see upgrade path]`.

The clamp to \(\Pi_{surge}\) is the surge guard: a demand above the surge line is
served at the surge line and `SIM_WARN_TURBO_SURGE` is set. Clamping rather than
extrapolating is deliberate — a negative \(1-x^2\) would make \(\dot{m}_c\)
imaginary. \(T_2\) is the compressor delivery temperature before any cooler;
it is what the intercooler of §5.6.5 acts on.

#### 5.6.3 Turbine and wastegate

The turbine is a converging nozzle with **both** branches, sharing one
expression with the cylinder valves of §5.3.4:

\[
\dot{m}_{t} =
\begin{cases}
\dfrac{A_t p_3}{\sqrt{R_tT_3}}\sqrt{\gamma_t}\left(\dfrac{2}{\gamma_t+1}\right)^{\frac{\gamma_t+1}{2(\gamma_t-1)}}, & \dfrac{p_4}{p_3} \le r_c \\[3mm]
\dfrac{A_t p_3}{\sqrt{R_tT_3}}\sqrt{\dfrac{2\gamma_t}{\gamma_t-1}\left(r^{2/\gamma_t} - r^{(\gamma_t+1)/\gamma_t}\right)}, & r > r_c
\end{cases}
\]
\[
r = \frac{p_4}{p_3},\qquad r_c = \left(\frac{2}{\gamma_t+1}\right)^{\frac{\gamma_t}{\gamma_t-1}},\qquad
R_t = c_{p,t}\frac{\gamma_t-1}{\gamma_t}
\]

\[
P_t = \dot{m}_t\,c_{p,t}T_3\,\eta_t\left[1 - \Pi_t^{-\frac{\gamma_t-1}{\gamma_t}}\right],
\qquad \Pi_t = \max\left(\frac{p_3}{p_4}, 1\right)
\]

**The subsonic branch is not optional.** Choked-only flow returns a non-zero
\(\dot{m}_t\) at \(p_3 = p_4\) — the turbine pulls mass out of an exhaust pipe
with no pressure difference across it, which evacuates the pipe the moment the
turbo is coupled to a 1D model in Workstream C. Measured (T5c): at
\(p_3 = p_4 = 1.5\) bar, \(\dot{m}_t = 0\) and \(P_t = 0\) exactly; a 1e-9
relative pressure difference gives 1.26e-6 kg/s, i.e. the branch is continuous
and vanishes as \(\sqrt{\Delta p/p}\) as it should.

\(A_t = 9.0\times10^{-5}\) m², \(\eta_t = 0.72\), \(\gamma_t = 1.335\),
\(c_{p,t} = 1150\) J/(kg·K) `[ASSUMED: fixed-gas turbine, valid 600-1000 K;
real \eta_t 0.65-0.78]`. The \(\max(\cdot,1)\) is the guard against expansion
work from a negative pressure ratio.

#### 5.6.4 Bearing friction and the \(\omega \to 0\) gate

\[
P_f = \left[b_0\tanh\!\left(\frac{\omega}{\omega_\epsilon}\right) + b_1\omega\right]\omega,
\qquad b_0 = 2.0\times10^{-4}\ \mathrm{N\,m},\ b_1 = 1.0\times10^{-7}\ \mathrm{N\,m\,s}
\]

`[ASSUMED: representative small-turbo bearing loss]`. The `tanh` is what makes
the Coulomb term \(C^1\) through zero: without it the shaft has a stick
condition at \(\omega = 0\) and Newton/ODE solvers chatter there. Measured at
\(\omega = 0\): \(P_f = 0\), \(P_c = 0\), \(\dot{m}_c = 0\), \(\eta_c = 0\),
\(\Pi = 1\), all finite (T5c).

#### 5.6.5 Charge-air cooler

Effectiveness form, applied to the compressor delivery temperature:

\[
T_{ic} = T_2 - \varepsilon_{ic}\left(T_2 - T_{cool}\right),\qquad
\varepsilon_{ic} \in [0,1],\quad T_{cool} = 298.15\ \mathrm{K}
\]

\(\varepsilon_{ic} = 0\) is a straight pipe, \(\varepsilon_{ic} = 1\) an
infinite-area cooler that reaches the sink. Default 0.65
`[ASSUMED: air-to-air charge cooler on a small turbo engine, real 0.60-0.85]`.
Measured (T5e) at \(\Pi_c = 2\) and \(\omega = 12\,000\) rad/s:
\(T_2 = 384.69\) K, and \(T_{ic}\) = 384.69 / 341.42 / 328.44 / 311.13 /
298.15 K at \(\varepsilon_{ic}\) = 0 / 0.5 / 0.65 / 0.85 / 1. Monotone in
\(\varepsilon_{ic}\), and the compressor work is unchanged by construction —
the cooler recovers density, not shaft power (that appears as reduced pumping
loss and knock margin in the cycle, Workstream C).

#### 5.6.6 Wastegate / VGT bypass

The exhaust flow splits between turbine and bypass:

\[
\dot{m}_{exh} = \dot{m}_t + \dot{m}_{wg},\qquad
A_{wg}(p_3) = A_{wg,max}\,\mathrm{clamp}\!\left(\frac{p_3 - p_{wg,open}}{p_{wg,open}},\ 0,\ 1\right)
\]

with \(\dot{m}_{wg}\) from the same nozzle expression as the turbine, and
\(A_{wg,max} = 1.5\times10^{-4}\) m², \(p_{wg,open} = 1.9\times10^{5}\) Pa
`[ASSUMED: proportional stand-in for a poppet/actuator; opens at the boost
set point and is fully open at twice the set point]`. Measured (T5e):

| \(p_3\) bar | \(A_{wg}\) m² | \(\dot{m}_t\) kg/s | \(\dot{m}_{wg}\) kg/s | \(\dot{m}_{exh}\) kg/s |
|---|---|---|---|---|
| 1.2 | 0 | 0.00983 | 0 | 0.00983 |
| 1.7 | 0 | 0.01994 | 0 | 0.01994 |
| 1.9 | 0 | 0.02259 | 0 | 0.02259 |
| 2.1 | 1.58e-5 | 0.02498 | 0.00438 | 0.02936 |
| 2.5 | 4.74e-5 | 0.02974 | 0.01565 | 0.04539 |
| 3.0 | 8.68e-5 | 0.03568 | 0.03443 | 0.07011 |

Closed below the set point, opening continuously above it, mass conserved to
rounding. Because the bypass does no work, the wastegate is what caps boost:
turbine power stops rising with \(p_3\) once the bypass takes the extra flow.
A VGT is the same object with \(A_t\) scheduled on speed, so the split lives in
one function.

#### 5.6.7 Steady balance and spin-up verification

T5a (root of \(R(\omega) = 0\) at fixed \(\Pi_c = 2\)):
\(\omega_{ss} = 12\,729.777\) rad/s (121 560 rpm),
\(P_t\eta_{mech} = 2852.76\) W \(= P_c\), \(P_f = 0.0015\) W, residual
\(-8.93\times10^{-13}\) W (relative \(3.13\times10^{-16}\)),
\(\dot{m}_c = 0.032649\) kg/s, \(\dot{m}_t = 0.024978\) kg/s,
\(\eta_c = 0.7511\).

T5b (spin-up 0 → 30 s from rest at \(x=0\), `max_step` 2e-3 s, fine grid early):
settles to \(\lvert\omega-\omega_{ss}\rvert/\omega_{ss} = 1.56\times10^{-9}\),
monotone, time constant 0.452 s, \(R(0) = 2852.8\) W, \(\omega(0.1\ \mathrm{s})
= 4361\) rad/s. Energy identity \(\tfrac12J\omega^2 = \int R\,dt\) holds to
\(2.87\times10^{-5}\) relative — the residual is the finite-time truncation of
the integral near the exponential tail, not a model error. The 30 s horizon is
set by the corrected inertia: the shaft needs ~20 time constants to settle to
1e-8, and a 0.6 s window (adequate for the old 7.7 ms constant) would have
reported a 0.8 % residual and looked like a physics failure.

T5d (map monotonicity): \(\dot{m}\) increasing in speed and decreasing in
\(\Pi\): True; \(\dot{m}_{max} = 0.0424\) kg/s over 2000-16 000 rad/s;
\(\Pi_{surge}\) at 12 000 rad/s \(= 4.20\) (the 3.2 cap plus one).

### 5.7 C99 structures and WASM memory layout

Extension of §4.10. Same rules: plain aggregates, no pointers into the hot path,
everything allocated once in `sim_init`.

```c
/* ---------------- thermodynamic tables (read-only, .rodata) -------------- */
#define N_SPECIES   9
#define N_RANGE     2
#define N_COEF      7

typedef enum { SP_O2=0, SP_N2, SP_CO2, SP_H2O, SP_CO, SP_H2, SP_OH, SP_O, SP_H } Species;

/* core_thermo.c */
extern const double SPEC_A  [N_SPECIES][N_RANGE][N_COEF];
extern const double SPEC_W  [N_SPECIES];      /* kg/mol  (N2 0.0280134)   */
extern const double SPEC_TM [N_SPECIES];      /* range switch, K          */
#define RU 8.31446261815324                   /* J/(mol K) -- pairs with  */
                                              /* kg/mol, NOT kg/kmol       */
/* If a port stores kg/kmol (28.0134) it MUST use 8314.46261815324 here,
 * otherwise every specific gas constant is 1000x too small. Enforced at
 * startup: assert(fabs(RU/SPEC_W[SP_N2] - 296.80) < 0.1);                */
#define P0 101325.0                           /* Pa                       */
#define TREF 298.15                           /* K, sensible reference    */

/* ---------------- cylinder geometry (immutable after init) --------------- */
typedef struct {
    double B;        /* bore, m                                            */
    double S;        /* stroke, m                                          */
    double l;        /* conrod, m                                          */
    double a;        /* S/2, m                                             */
    double Ap;       /* piston area, m^2                                   */
    double Vd;       /* displaced volume, m^3                              */
    double Vc;       /* clearance volume, m^3                              */
    double cr;       /* compression ratio, -                               */
    int    n_cyl;    /* cylinders sharing this geometry (0D: 1)            */
    int    _pad0;
} Geo0D;

/* ---------------- combustion parameters --------------------------------- */
typedef enum { WIEBE_SINGLE = 0, WIEBE_DOUBLE = 1 } WiebeKind;

typedef struct {
    WiebeKind kind;
    int    enable;          /* 0 = motored                                  */
    double th_soc;          /* rad, start of combustion (firing TDC = 0)    */
    double dur;             /* rad, burn duration                           */
    double a_p, m_p;        /* premixed / single-Wiebe shape                */
    double a_d, m_d;        /* diffusion shape (WIEBE_DOUBLE)               */
    double beta;            /* premixed mass fraction, -                    */
    double delta_p;         /* premixed duration factor, -                  */
    double eta_comb;        /* combustion efficiency, -                     */

    /* ignition (optional, overrides th_soc when id_enable) */
    int    id_enable;
    int    id_model;        /* 0 = none (fixed th_soc), 1 = Douaud-Eyzat,
                               2 = Wolfer                                  */
    double id_A;            /* s, pre-exponential (1.768e-2 or 4.4e-4)      */
    double id_n;            /* pressure exponent (1.05 or 1.19)             */
    double id_Ea_R;         /* K (3800 or 4650)                             */
    double id_ON;           /* octane number, Douaud-Eyzat only             */

    /* charge limits */
    double phi_req, phi_used;
    double phi_smoke;       /* diesel smoke limit, -                        */
    double phi_rich_si;     /* SI rich clamp, -                             */
    double AFR_st;          /* stoichiometric AFR, -                        */
    double LHV;             /* J/kg                                         */
    double m_f;             /* kg, fuel per cycle per cylinder              */
    unsigned int flags;     /* SIM_WARN_SMOKE_LIMIT | SIM_WARN_NO_IGNITION  */
    int    _pad1;
} CombustionParams;

/* ---------------- wall heat transfer / friction -------------------------- */
typedef enum { HT_NONE = 0, HT_WOSCHNI = 1, HT_HOHENBERG = 2 } HtModel;

typedef struct {
    HtModel model;
    int     _pad0;
    double  T_wall;         /* K                                            */
    double  B;              /* m, for Woschni                               */
    double  C1_closed;      /* 2.28                                         */
    double  C1_exchange;    /* 6.18                                         */
    double  C2;             /* 3.24e-3 m/(s K)                              */
    double  lift_blend;     /* 1e-5 m, the C1 blend scale l_0               */
    double  w_min_frac;     /* 0.05, floor w >= frac * Sp                   */
    double  w_min_abs;      /* 0.5 m/s, absolute cranking floor w >= w_min_abs */
    double  fmep_a, fmep_b, fmep_c, fmep_d;  /* Chen-Flynn, bar-based    */
    double  omega_eps;      /* 20 rad/s, tanh gate                          */
} HtParams;

/* ---------------- the cylinder ------------------------------------------- */
typedef struct {
    Geo0D   geo;
    CombustionParams comb;
    HtParams ht;

    /* --- valve / port interface (filled by the coupling layer) --- */
    double  A_i, A_e;       /* m^2, effective areas this substep            */
    double  p_i, T_i;       /* Pa, K, intake port                           */
    double  T_e;            /* K, exhaust port                              */
    double  p_e;            /* Pa                                           */
    double  Y_u[N_SPECIES]; /* fresh charge, mass fractions                 */
    double  Y_b[N_SPECIES]; /* products, mass fractions                     */
    double  R_u_mix, R_b_mix;

    /* --- immutable initial condition (set once per cycle) + Woschni latch --- */
    double  m_ivc, T_ivc;   /* kg, K -- NEVER overwritten by the latch      */
    double  p_ref_w, V_ref_w, T_ref_w, gamma_ref_w;  /* IVC latch for Woschni */
    double  x_r;            /* -, residual burned-gas fraction at IVC        */
    double  T_guess;        /* warm start for T(u)                          */

    /* --- state --- */
    double  m;              /* kg                                           */
    double  U;              /* J, sensible internal energy                  */
    double  m_fb;           /* kg, burned FUEL = eta m_f x_b (energy only)  */
    double  x_b;            /* -, Wiebe burn fraction                       */
    double  Y_b_frac;       /* -, burned GAS fraction x_r+(1-x_r) x_b, the
                             **   one that blends reactants and products   */

    /* --- derived, refreshed every call --- */
    double  T, p, V, dV, A_wall, w_vel, h_c;
    double  mdot_i, mdot_e, h_i, h_e, Qdot_w, Qdot_c;
    double  fmep;           /* Pa                                           */

    /* --- accumulators --- */
    double  W, Qw_int, Qc_int, H_in, H_out, m_in, m_out;
    double  p_max, T_max, p_min, T_min;
    double  theta;          /* rad                                          */
    double  omega;          /* rad/s                                        */
    unsigned int flags;
    int     guard_state;    /* 0 ok, 1 dt reduced, 2 rolled back, 3 clamped */
} Cylinder0D;

/* ---------------- turbocharger ------------------------------------------- */
typedef struct {
    double  J;              /* kg m^2                                       */
    double  eta_mech;
    double  b0, b1;         /* N m, N m s                                   */
    double  omega_eps;      /* rad/s                                        */
    double  omega_ref;      /* rad/s                                        */
    double  mdot_ref;       /* kg/s                                         */
    double  PR_surge_max, eta_c_max, eta_t;
    double  A_t;            /* m^2                                          */
    double  p3, T3, p4;     /* Pa, K, Pa                                    */
    double  cp_c, cp_t, gam_c, gam_t;
    double  eta_ic, T_cool; /* -, K  charge-air cooler                      */
    double  A_wg, p_wg_open;/* m^2, Pa  wastegate / VGT bypass              */
    double  A_wg_cmd;       /* m^2, optional ECU override (< 0 = passive §5.6.6 law) */

    /* --- state and outputs --- */
    double  x;              /* rad^2/s^2  (= omega^2)                       */
    double  omega, PR_c, PR_t;
    double  mdot_c, mdot_t, mdot_wg, mdot_exh, eta_c;
    double  T2, T_ic;       /* K, compressor delivery and after the cooler   */
    double  P_c, P_t, P_f, R_shaft;   /* W                                  */
    double  mdot_c_prev;    /* kg/s, one-step lag for the intake BC         */
    unsigned int flags;
    int     _pad0;
} TurboState;
```

Zero-malloc audit: `grep -n "malloc\|calloc\|realloc\|free"` in `core_thermo.c`,
`core_cyl0d.c`, `core_comb.c`, `core_ht.c`, `core_turbo.c` must return nothing.
The species tables are `static const` and land in `.rodata`; `T_from_u` uses a
fixed 40-iteration loop with no work array.

Layout invariants (asserted at build time):

```c
_Static_assert(N_SPECIES == 9, "thermo table width");
/* Stride and alignment: the JS side builds Float64Array views from these. */
_Static_assert(sizeof(Cylinder0D) % sizeof(double) == 0, "Cylinder0D stride");
_Static_assert(sizeof(TurboState)  % sizeof(double) == 0, "TurboState stride");
_Static_assert(_Alignof(Cylinder0D) == _Alignof(double), "Cylinder0D align");
_Static_assert(_Alignof(TurboState)  == _Alignof(double), "TurboState align");
/* No padding may sit inside the hot state pair: m and U must stay adjacent
 * and 8-byte aligned, because the JS telemetry view reads them as a pair. */
_Static_assert(offsetof(Cylinder0D, U) - offsetof(Cylinder0D, m) == sizeof(double),
               "m,U must be adjacent");
_Static_assert(offsetof(Cylinder0D, m) % sizeof(double) == 0, "m alignment");
_Static_assert(offsetof(Cylinder0D, U) % sizeof(double) == 0, "U alignment");
/* The single-double hot fields of TurboState must all be 8-byte aligned. */
_Static_assert(offsetof(TurboState, x) % sizeof(double) == 0, "x alignment");
_Static_assert(offsetof(TurboState, omega) % sizeof(double) == 0, "omega alignment");
_Static_assert(offsetof(TurboState, R_shaft) % sizeof(double) == 0, "R alignment");
```

The old assertion `_Static_assert(offsetof(Cylinder0D, m) == offsetof(Cylinder0D, m), "")`
is always true and asserted nothing; it is replaced by the adjacency and
alignment checks above, which is what the JS view actually depends on.

`Cylinder0D` and `TurboState` are exported as AoS blocks; JS builds one
`Float64Array` view per instance from the exported stride, exactly the C1
mechanism of §9. The telemetry struct below is a separate, flat, fixed-length
array so the trace path never aliases the state:

```c
/* Telemetry frame: TELEM_STRIDE doubles per crank-angle sample. */
#define TELEM_STRIDE 22
enum {
    TL_THETA=0, TL_P, TL_T, TL_V, TL_M, TL_U, TL_XB, TL_YB, TL_MDOT_I, TL_MDOT_E,
    TL_HC, TL_QW, TL_QDOTC, TL_MB, TL_PMAX, TL_TMAX, TL_FMEP, TL_W, TL_QC_INT,
    TL_FLAGS, TL_GUARD, TL_DT
};
```

| Field | Unit | Why it is in the trace |
|---|---|---|
| `TL_P, TL_T, TL_V` | Pa, K, m³ | p–V and log p–log V diagnostics |
| `TL_M, TL_U` | kg, J | the conserved state, for closure audits |
| `TL_XB, TL_YB, TL_MB` | –, –, kg | burn and composition |
| `TL_MDOT_I/E` | kg/s | signed; sign tells inflow from outflow |
| `TL_HC` | W/(m²K) | heat-transfer coefficient, for correlation comparison |
| `TL_QW, TL_QDOTC` | W | the two sources |
| `TL_W, TL_QC_INT` | J | running integrals, for the cycle closure |
| `TL_FMEP` | Pa | friction, so BMEP can be reconstructed offline |
| `TL_FLAGS, TL_GUARD` | – | which guard fired, and at which gate |

`TL_PMAX/TL_TMAX` are running extrema since the last reset, so a supervisor can
read peak cylinder pressure without a second pass.

### 5.8 Guards, determinism, float64 mandates

| Condition | Detection | Action |
|---|---|---|
| \(m \le 0\) | after each step | gate 1: halve \(\Delta\theta\), retry; gate 2: roll back to last committed state; gate 3: clamp \(m\) to \(10^{-9}\) kg, set `STATE_CLAMPED` (carry-over C4) |
| \(T \notin [200, 3500]\) K | in `T_from_u` | clamp inside Newton (bounded by construction), flag `STATE_TEMP_CLAMP` if the clamp bound is active at exit |
| \(p \le 0\) | \(p = mRT/V\) | impossible for \(T>0\); asserted in debug, floored at 1 Pa in release with a flag |
| \(\lvert c_v\rvert < 1\) J/(kg·K) | in `T_from_u` | refuse step, `STATE_THERMO_FAIL` |
| \(Y_b \notin [0,1]\) | after burn update | clamp + `SIM_WARN_YB`; only reachable via a clamped \(m\) |
| \(w < \max(0.05 S_p,\ 0.5\ \mathrm{m/s})\) | Woschni velocity | floor (`w_min_frac`, `w_min_abs`), no flag (physical: wall-adjacent gas moves with piston/cranking charge) |
| \(r_c\) domain | orifice | \(r\) clamped to \([0,1]\), branch chosen on \(r \le r_c\) |
| \(x < 0\) | turbo shaft | \(x \leftarrow \max(x,0)\); \(dx/dt\) is finite at 0 |
| \(I_{end} < 1\) | ignition | `SIM_WARN_NO_IGNITION`, \(x_b \equiv 0\) |
| \(\phi > \phi_{smoke}\) | charge limit | clamp, `SIM_WARN_SMOKE_LIMIT`, recompute \(m_f\) |
| \(\Pi_c > \Pi_{surge}\) | compressor | clamp to surge line, `SIM_WARN_TURBO_SURGE` |

`float64` is mandatory for: `m`, `U`, `T`, `p`, the \(T(u)\) Newton iterate, all
\(\lambda\)/equilibrium arithmetic, the ignition integral \(I\), and the shaft
\(x=\omega^2\) (the spin-up from \(x=0\) loses 7 digits in \(x\) relative to
\(\omega\)). `float32` is safe only for telemetry output values (pressure,
temperature, flow) where \(10^{-7}\) relative is below sensor resolution — and
even there the *accumulated* integrals must stay `float64`.

No `-ffast-math`, no `-ffinite-math-only`, no reassociation. The Newton counter
and all `min/max` clamps are written to be branch-stable so that two builds with
different vector widths produce bit-identical traces (`§2.4`).

### 5.9 Simplifications and upgrade path

| Simplification | Consequence | Upgrade path |
|---|---|---|
| Single zone | no temperature stratification; \(T_{max}\) is a bulk value; NOx chemistry impossible | multi-zone (burned/unburned/boundary) with the same state vector |
| Frozen complete combustion products | rich-side \(c_p\) low by ~1 %; no CO burnout, no water-gas shift | enable `COMP_MODEL_EQUIL` (path (b), already implemented and verified) |
| \(Y_b\) algebraic, not transported | \(Y_b\) over-predicts after heavy exhaust backflow | add burned-gas mass as a third state with an upwind flux |
| Constant \(T_{wall}\) | no cold-start or thermal-transient behaviour | 1D radial wall conduction, conjugate to the gas |
| Woschni/Hohenberg 1967/1979 | 4 % spread between them; both calibrated on large-bore diesels | keep both, report the envelope, or calibrate a multiplier to test data |
| Chen–Flynn FMEP | lumped; no ring/piston breakdown, no speed-dependent oil film | Rezeka–Henien or a 5-term breakdown |
| Parametric compressor map | correct topology, wrong numbers | table lookup with monotone bicubic interpolation; the shaft ODE is unchanged |
| Fixed-gas turbine | \(\eta_t\), \(c_{p,t}\) constants | turbine map + variable geometry |
| No residual-gas state at IVC | \(Y_b(IVC)\) is an input latch `x_r`, default 0 | close the loop from the previous cycle's \(Y_b\) at EVO |
| No cycle-to-cycle coupling | one cycle is independent | wrap the 720° loop with an \(x_r\) feedback (already structured for it) |

Kept deliberately out of scope: spray atomisation, flame propagation, knock
chemistry, NOx/soot, and any spatial resolution inside the cylinder. Those need
a 3D CFD hand-off, not a 0D model.

---
## 6. Workstream C — Kinematics, Multi-Cylinder Dynamics, Valvetrain & 3D Coupling

Workstream C promotes crank speed from a prescribed constant parameter (§5.3.2) to a coupled dynamic state \(\mathbf{y} = [\theta, \omega]^{\mathsf{T}}\) driven by multi-cylinder gas pressures, exact variable-inertia slider-crank mechanics, friction, accessories, starter, and dyno loads, while supplying smooth \(C^2\) valvetrain lift laws and zero-copy 3D CAD pose buffers (`core_kin`, `core_valve_kin`).

### 6.1 Exact slider-crank kinematics & forces (`core_kin`)

#### 6.1.1 Coordinate convention and exact wrist-pin offset geometry

Right-handed SI engine frame:
- **Global axes:** \(+Y\) vertical upward (reference bore direction), \(+Z\) along the crankshaft centerline (axial cylinder station \(z_k\)), \(+X = \hat{\mathbf{Y}} \times \hat{\mathbf{Z}}\) transverse right.
- **Crank rotation:** Positive crank angle \(\theta\) [rad] rotates clockwise looking from the front pulley along \(-Z\) (from \(+Y\) toward \(+X\)), so torque \(\tau > 0\) acts in the direction of increasing \(\theta\) (§1.2).
- **Local cylinder \(k\) frame:** Bank tilt \(\beta_k\) from \(+Y\) toward \(+X\) defines local bore unit vector \(\hat{\mathbf{y}}_k = [\sin\beta_k,\, \cos\beta_k]^{\mathsf{T}}\) and local transverse unit vector \(\hat{\mathbf{x}}_k = [\cos\beta_k,\, -\sin\beta_k]^{\mathsf{T}}\) (\(\hat{\mathbf{x}}_k \times \hat{\mathbf{y}}_k = +\hat{\mathbf{Z}}\)).

With crank throw radius \(r = S/2\) (notation \(a = S/2\) in §5.3.3), connecting-rod center-to-center length \(l\), and optional wrist-pin offset \(e_{\text{pin}}\) (positive in \(+\hat{\mathbf{x}}_k\)), geometric assembly requires \(l > r + |e_{\text{pin}}|\) (enforced in constructor).

For cylinder \(k\) at local crank angle \(\theta_k\):
- Crankpin position in local \((\hat{\mathbf{x}}_k, \hat{\mathbf{y}}_k)\): \(\mathbf{r}_{\text{pin},k} = [r\sin\theta_k,\, r\cos\theta_k]^{\mathsf{T}}\).
- Wrist-pin position in local \((\hat{\mathbf{x}}_k, \hat{\mathbf{y}}_k)\): \(\mathbf{r}_{\text{wrist},k} = [e_{\text{pin}},\, s(\theta_k)]^{\mathsf{T}}\).
- Conrod vector from crankpin to wrist pin: \(\mathbf{l}_{\text{rod},k} = \mathbf{r}_{\text{wrist},k} - \mathbf{r}_{\text{pin},k} = [-l\sin\phi_k,\, l\cos\phi_k]^{\mathsf{T}}\).

Defining auxiliary variables:
\[
u(\theta_k) = r\sin\theta_k - e_{\text{pin}}, \qquad
D(\theta_k) = \sqrt{l^2 - u(\theta_k)^2} = l\cos\phi(\theta_k) > 0
\]
the exact piston-pin height above the crank axis, conrod angle, and their exact derivatives with respect to \(\theta_k\) are (`[VERIFIED: analytical slider-crank closure]`):
\[
s(\theta_k) = r\cos\theta_k + D(\theta_k), \qquad
\phi(\theta_k) = \operatorname{atan2}\!\left(u(\theta_k),\, D(\theta_k)\right)
\]
\[
\frac{ds}{d\theta_k} = -r\sin\theta_k - \frac{u\,r\cos\theta_k}{D} = -\frac{r\sin(\theta_k + \phi_k)}{\cos\phi_k}
\]
\[
\frac{d^2s}{d\theta_k^2} = -r\cos\theta_k + \frac{u\,r\sin\theta_k}{D} - \frac{l^2 r^2 \cos^2\theta_k}{D^3}
\]
\[
\frac{d\phi}{d\theta_k} = \frac{r\cos\theta_k}{D}, \qquad
\frac{d^2\phi}{d\theta_k^2} = -\frac{r\sin\theta_k}{D} + \frac{u\,r^2\cos^2\theta_k}{D^3}
\]

**Exact TDC/BDC angle shift when \(e_{\text{pin}} \neq 0\).** Extrema occur where \(ds/d\theta_k = 0 \iff \sin(\theta_k + \phi_k) = 0\) (crank throw and conrod collinear):
\[
\theta_{\text{TDC}} = \arcsin\!\left(\frac{e_{\text{pin}}}{l + r}\right), \qquad
s_{\text{TDC}} = \sqrt{(l + r)^2 - e_{\text{pin}}^2}
\]
\[
\theta_{\text{BDC}} = \pi + \arcsin\!\left(\frac{e_{\text{pin}}}{l - r}\right), \qquad
s_{\text{BDC}} = \sqrt{(l - r)^2 - e_{\text{pin}}^2}
\]
The true effective stroke is \(S_{\text{eff}} = s_{\text{TDC}} - s_{\text{BDC}} \ge 2r\) (strictly \(> 2r\) whenever \(e_{\text{pin}} \neq 0\)). Displaced and clearance volumes are \(V_d = A_p\,S_{\text{eff}}\) and \(V_c = V_d / (\mathrm{CR} - 1)\) with \(A_p = \pi B^2 / 4\), giving exact instantaneous volume and derivative:
\[
V(\theta_k) = V_c + A_p\left(s_{\text{TDC}} - s(\theta_k)\right), \qquad
\frac{dV}{d\theta_k} = -A_p\frac{ds}{d\theta_k}, \qquad
\frac{V_{\max}}{V_{\min}} = \frac{V(\theta_{\text{BDC}})}{V(\theta_{\text{TDC}})} = \mathrm{CR}
\]
For \(e_{\text{pin}} = 0\), \(\theta_{\text{TDC}} = 0\), \(\theta_{\text{BDC}} = \pi\), and \(V, dV/d\theta\) reduce identically to §5.3.3.

#### 6.1.2 Connecting-rod mass partitioning and piston/pin forces

By standard two-point-mass dynamical equivalence preserving rod mass \(m_{\text{rod}}\) and center of mass at distance \(l_c\) from the crankpin center (`[VERIFIED: planar rigid-body dynamic equivalence; Taylor 1985]`; default \(l_c / l = 0.30\) `[ASSUMED: typical forged steel/powder-metal automotive conrod, range 0.25–0.35]`):
\[
m_{\text{rot}} = m_{\text{rod}}\left(1 - \frac{l_c}{l}\right), \qquad
m_{\text{recip}} = m_{\text{piston}} + m_{\text{pin}} + m_{\text{rings}} + m_{\text{rod}}\frac{l_c}{l}
\]
(Neglected residual rod rotational inertia \(I_{\text{rod,res}} = I_{\text{rod}} - m_{\text{rod}} l_c (l - l_c)\) is a documented Phase-2 refinement in §6.7.)

With piston acceleration \(\ddot{s}_k = s_k''\,\omega^2 + s_k'\,\dot{\omega}\) (\(\dot{\omega} = d\omega/dt\)) and pressure difference \(\Delta p_k = p_k - p_{\text{atm}}\):

1. **Gas torque** (virtual work \(\delta W = -(p_k - p_{\text{atm}})A_p\,\delta s_k\); \(ds_k/d\theta_k < 0\) on \(0 < \theta_k < \pi\)):
   \[
   \tau_{\text{gas},k} = -(p_k - p_{\text{atm}})\,A_p\,\frac{ds_k}{d\theta_k} = (p_k - p_{\text{atm}})\,\frac{dV_k}{d\theta_k}
   \]
2. **Conrod axial compressive load** (\(F_{\text{rod},k} > 0\) in compression) and **piston-on-liner side thrust** (along local \(+\hat{\mathbf{x}}_k\)):
   \[
   F_{\text{vert},k} = (p_k - p_{\text{atm}})\,A_p + m_{\text{recip},k}\,\ddot{s}_k
   \]
   \[
   F_{\text{rod},k} = \frac{F_{\text{vert},k}}{\cos\phi_k}, \qquad
   F_{\text{side},k} = -F_{\text{vert},k}\tan\phi_k
   \]
3. **2D crankpin force vector** exerted *on* the crankpin by cylinder \(k\) (rod load plus rotating big-end mass inertial reaction \(-m_{\text{rot},k}\mathbf{a}_{\text{pin},k}\)):
   \[
   \mathbf{F}_{\text{pin},k}^{\text{local}} = \begin{bmatrix} F_{\text{pin},lx} \\ F_{\text{pin},ly} \end{bmatrix}
   = \begin{bmatrix} F_{\text{vert},k}\tan\phi_k \\ -F_{\text{vert},k} \end{bmatrix}
   + m_{\text{rot},k}\,r \begin{bmatrix} \omega^2\sin\theta_k - \dot{\omega}\cos\theta_k \\ \omega^2\cos\theta_k + \dot{\omega}\sin\theta_k \end{bmatrix}
   \]
   Transformed to global engine \((X, Y)\) and rotating crankpin radial/tangential components:
   \[
   \begin{bmatrix} F_{\text{pin},gx} \\ F_{\text{pin},gy} \end{bmatrix}
   = \begin{bmatrix} \cos\beta_k & \sin\beta_k \\ -\sin\beta_k & \cos\beta_k \end{bmatrix}
   \begin{bmatrix} F_{\text{pin},lx} \\ F_{\text{pin},ly} \end{bmatrix},
   \qquad
   F_{\text{pin,rad}} = \mathbf{F}_{\text{pin},k}^{\text{local}} \cdot \begin{bmatrix}\sin\theta_k \\ \cos\theta_k\end{bmatrix},
   \quad
   F_{\text{pin,tan}} = \mathbf{F}_{\text{pin},k}^{\text{local}} \cdot \begin{bmatrix}\cos\theta_k \\ -\sin\theta_k\end{bmatrix}
   \]

**Shared-pin vector summation rule (anti-pattern prohibition).** Whenever two cylinders share a crankpin (e.g., 90° V2/V4/V8), the resultant bearing load MUST be computed by vector addition in the global \((X, Y)\) frame:
\[
\mathbf{F}_{\text{pin},j}^{\text{global}} = \sum_{k \in \text{pin } j} \mathbf{F}_{\text{pin},k}^{\text{global}}, \qquad
\left\|\mathbf{F}_{\text{pin},j}^{\text{global}}\right\|_2 \le \sum_{k \in \text{pin } j}\left\|\mathbf{F}_{\text{pin},k}^{\text{global}}\right\|_2
\]
Scalar-summing magnitudes or estimating pin loads as a scalar fraction (e.g., `0.35 * F_inertia`) is forbidden: it breaks Newton–Euler crankpin torque equivalence \(r(\mathbf{F}_{\text{pin}}^{\text{local}} \cdot \hat{\mathbf{e}}_t) = \tau_{\text{gas}} + \tau_{\text{inertia}} - m_{\text{recip}}(s')^2\dot{\omega} - m_{\text{rot}}r^2\dot{\omega}\) and overstates shared V8 pin loads by 4.9% at peak load and up to 77.6% at overlap crank angles (K3b).

#### 6.1.3 Exact variable-inertia Lagrangian torque

The kinetic energy of the crankshaft, rotating rod ends, and reciprocating pistons is:
\[
E_k(\theta, \omega) = \frac{1}{2} J_{\text{eff}}(\theta)\,\omega^2, \qquad
J_{\text{eff}}(\theta) = J_{\text{rot}} + \sum_{k=0}^{N_{\text{cyl}}-1} m_{\text{recip},k}\left(\frac{ds_k}{d\theta_k}\right)^2
\]
where \(J_{\text{rot}} = J_{\text{crank+flywheel}} + \sum_k m_{\text{rot},k}\,r^2\). Applying the Euler–Lagrange equation \(\frac{d}{dt}\frac{\partial E_k}{\partial \omega} - \frac{\partial E_k}{\partial \theta} = \tau_{\text{ext}}\) retains the exact \(\omega^2\) variable-inertia term (`[VERIFIED: analytical Lagrangian dynamics]`):
\[
J_{\text{eff}}(\theta)\,\frac{d\omega}{dt} + \frac{1}{2}\frac{dJ_{\text{eff}}}{d\theta}\,\omega^2 = \tau_{\text{gas,total}} - \tau_{\text{fric}} - \tau_{\text{acc}} - \tau_{\text{load}} + \tau_{\text{starter}}
\]
where:
\[
\frac{dJ_{\text{eff}}}{d\theta} = 2\sum_{k=0}^{N_{\text{cyl}}-1} m_{\text{recip},k}\left(\frac{ds_k}{d\theta_k}\right)\left(\frac{d^2s_k}{d\theta_k^2}\right), \qquad
\tau_{\text{inertia}}(\theta, \omega) = -\frac{1}{2}\frac{dJ_{\text{eff}}}{d\theta}\,\omega^2 = -\sum_{k=0}^{N_{\text{cyl}}-1} m_{\text{recip},k}\,\omega^2\left(\frac{ds_k}{d\theta_k}\right)\left(\frac{d^2s_k}{d\theta_k^2}\right)
\]
At constant \(\omega\), periodicity of \(J_{\text{eff}}(\theta)\) guarantees \(\int_0^{2\pi} \tau_{\text{inertia}}\,d\theta = -\tfrac{1}{2}\omega^2[J_{\text{eff}}(2\pi) - J_{\text{eff}}(0)] = 0.0\ \text{J}\) (K2a), and in a frictionless free spin (\(p = p_{\text{atm}}\), \(\tau_{\text{load}} = \tau_{\text{fric}} = 0\)), \(E_k(\theta) = \tfrac{1}{2}J_{\text{eff}}(\theta)\,\omega(\theta)^2\) is an exact invariant (K2b).

---

### 6.2 Multi-cylinder layouts, firing orders & shaking balance

#### 6.2.1 Phase consistency and supported geometries

Projecting crankpin \(j\) at global angle \(\theta + \psi_k\) onto bank \(k\) tilted by \(\beta_k\) gives cylinder \(k\)'s local slider-crank angle and 4-stroke cycle angle:
\[
\theta_k(\theta) = \theta + \psi_k - \beta_k, \qquad
\theta_{\text{cyc},k}(\theta) = \left(\theta - \theta_{\text{fire},k}\right) \bmod 4\pi
\]
Constructor validation MUST enforce crankpin/firing-order consistency for every cylinder \(k\):
\[
\left(\theta_{\text{fire},k} + \psi_k - \beta_k\right) \bmod 2\pi = 0 \quad (\text{tolerance } \le 10^{-9}\text{ rad})
\]
To prevent \(2\pi\) IEEE-754 phase drift when cancelling multi-cylinder harmonics to \(\le 10^{-12}\text{ N}\), `pin_phase_k` and counterweight angles are wrapped in degrees modulo \(360^\circ\) *before* degree-to-radian conversion.

| Layout | `n_cyl` | `n_pins` | Pin type | Bank angles \(\beta_k\) [deg] | Firing order / offsets [deg] | Pin phases \(\psi_k\) [deg] | Shaking balance notes |
|---|---|---|---|---|---|---|---|
| `1CYL` | 1 | 1 | single | `0` | `0` | `0` | Unbalanced primary/secondary forces; 50% CW standard |
| `I2` | 2 | 2 | split (360°) | `0, 0` | `0, 360` | `0, 0` | Even-fire parallel twin; primary/secondary forces add |
| `V2` | 2 | 1 | shared (90°) | `-45, +45` | `0, 450` | `315, 315` | Odd-fire; 100% V-pair primary force balanced by single CW |
| `I3` | 3 | 3 | split (120°) | `0, 0, 0` | `1-2-3` (`0, 240, 480`) | `0, 120, 240` | Primary & secondary forces = 0; residual rocking couples |
| `I4` | 4 | 4 | split (flat) | `0` × 4 | `1-3-4-2` (`0, 540, 180, 360`) | `0, 180, 180, 0` | Primary force & couples = 0; secondary force \(= 4m_{\text{rec}}r\omega^2\lambda\) |
| `V4` | 4 | 2 | shared (90°) | `-45, +45` × 2 | `0, 90, 540, 630` | `315, 315, 135, 135` | Primary force = 0; CWs cancel primary couple |
| `I5` | 5 | 5 | split (72°) | `0` × 5 | `1-2-4-5-3` (`0, 144, 576, 288, 432`) | `0, 216, 144, 72, 288` | Primary & secondary forces = 0; small rocking couples |
| `I6` | 6 | 6 | split (sym) | `0` × 6 | `1-5-3-6-2-4` (`0, 480, 240, 600, 120, 360`) | `0, 240, 120, 120, 240, 0` | Primary & secondary forces and rocking couples all = 0 |
| `V6` | 6 | 6 | split (60°) | `(+30, -30)` × 3 | `1-2-3-4-5-6` (`0, 120, 240, 360, 480, 600`) | `30, 210, 150, 330, 270, 90` | Even-fire; primary & secondary forces = 0 |
| `V8` | 8 | 4 | shared (90°) | `(+45, -45)` × 4 | `1-8-4-3-6-5-7-2` (`0, 630, 270, 180, 450, 360, 540, 90`) | `45, 45, 135, 135, 315, 315, 225, 225` | Cross-plane; primary/secondary forces = 0; CWs cancel primary couple |

#### 6.2.2 Primary & secondary shaking forces and rocking couples

Summing cylinder-head gas pressure, piston side thrust, and main-bearing crankpin forces shows internal gas pressures cancel identically on the engine block, leaving pure inertial shaking loads at constant \(\omega\) (`[VERIFIED: standard engine balancing kinematics]`):
\[
\mathbf{F}_1(\theta) = \sum_{k=0}^{N_{\text{cyl}}-1} \left[ m_{\text{recip},k}\,r\,\omega^2\cos\theta_k\,\hat{\mathbf{y}}_k + m_{\text{rot},k}\,r\,\omega^2\hat{\mathbf{e}}_r(\theta + \psi_k) \right] + \sum_{c=0}^{N_{\text{cw}}-1} (m_{\text{cw}} r_{\text{cw}})_c\,\omega^2\hat{\mathbf{e}}_r(\theta + \psi_{\text{cw},c})
\]
\[
\mathbf{F}_2(\theta) = \sum_{k=0}^{N_{\text{cyl}}-1} m_{\text{recip},k}\,r\,\omega^2\,\lambda\,\cos(2\theta_k)\,\hat{\mathbf{y}}_k, \qquad \lambda = \frac{r}{l}
\]
With axial cylinder center \(z_k\) along \(+Z\), right-handed rocking couples \(\mathbf{M} = (0, 0, z_k)^{\mathsf{T}} \times \mathbf{F}_k\) about the block origin are:
\[
M_x = -\sum_k z_k F_{y,k}, \qquad M_y = +\sum_k z_k F_{x,k}
\]
Exact non-approximated shaking force replaces \(r\omega^2(\cos\theta_k + \lambda\cos 2\theta_k)\) with \(-s_k''\,\omega^2\). For flat-plane I4, the exact upward peak at \(\theta = 0\) equals \(4 m_{\text{recip}} r \omega^2 \lambda\) identically, the downward peak at \(\theta = \pi/2\) equals \(4 m_{\text{recip}} r \omega^2 \lambda / \sqrt{1 - \lambda^2}\), and the exact 2nd-harmonic Fourier amplitude is \(4 m_{\text{recip}} r \omega^2 (\lambda + \tfrac{1}{4}\lambda^3 + \dots)\). For a 90° V-pair sharing a pin, the combined primary reciprocating force equals a pure rotating vector \(m_{\text{recip}} r\omega^2 \hat{\mathbf{e}}_r(\theta + \psi_j)\), so throw counterweights with \((m_{\text{cw}} r_{\text{cw}}) = (2 m_{\text{rot}} + m_{\text{recip}}) r\) opposing each pin eliminate both primary force and primary rocking couple on cross-plane V8 (K4).

#### 6.2.3 Phase-2 optional multi-mass torsional crankshaft ODE

When torsional crankshaft compliance is enabled (Phase-2), the shaft splits into \(M\) lumped rotary inertias \(J_0, \dots, J_{M-1}\) (throws + flywheel) coupled by torsional springs \(k_{t,m}\) [N·m/rad] and viscous dampers \(c_{t,m}\) [N·m·s/rad]:
\[
J_m \ddot{\theta}_m + c_{t,m-1}(\dot{\theta}_m - \dot{\theta}_{m-1}) + c_{t,m}(\dot{\theta}_m - \dot{\theta}_{m+1}) + k_{t,m-1}(\theta_m - \theta_{m-1}) + k_{t,m}(\theta_m - \theta_{m+1}) = \tau_m(\theta_m, \dot{\theta}_m)
\]
By the Gershgorin circle theorem on \(\mathbf{J}^{-1}\mathbf{K}\), the highest torsional natural frequency \(\omega_{\max}\) is bounded strictly by (`[VERIFIED: Gershgorin bound on symmetric tridiagonal mass-stiffness pencil]`):
\[
\omega_{\max} \le \max_{0 \le m < M-1} \sqrt{2\,k_{t,m}\left(\frac{1}{J_m} + \frac{1}{J_{m+1}}\right)}
\]
For classical RK4 fixed time stepping, the undamped imaginary-axis stability limit is \(\Delta t_{\text{torsion}} \cdot \omega_{\max} \le 2\sqrt{2} \approx 2.828\); the solver enforces \(\Delta t_{\text{torsion}} \le 1.0 / \omega_{\max}\) via sub-cycling whenever \(\Delta t_{\text{crank}} > 1.0 / \omega_{\max}\).

---

### 6.3 Crankshaft rotational dynamics, friction & frame-rate determinism

#### 6.3.1 Coupled RK4 integrator and no-clamp rule

Integrating \(\mathbf{y} = [\theta, \omega]^{\mathsf{T}}\) in physical time \(t\) with fixed step \(\Delta t_{\text{fixed}}\):
\[
\frac{d\theta}{dt} = \omega, \qquad
\frac{d\omega}{dt} = \frac{\tau_{\text{gas,total}} + \tau_{\text{inertia}}(\theta, \omega) - \tau_{\text{fric}}(\omega, p_{\max}) - \tau_{\text{acc}}(\omega) - \tau_{\text{load}}(\omega) + \tau_{\text{starter}}(\omega)}{J_{\text{eff}}(\theta)}
\]
Notice the sign of \(\tau_{\text{inertia}} = -\tfrac{1}{2}(dJ_{\text{eff}}/d\theta)\,\omega^2\) on the numerator: it is **added** when moving \(+\tfrac{1}{2}(dJ_{\text{eff}}/d\theta)\,\omega^2\) from the LHS of the Lagrangian balance.

**No-clamp RK4 invariant:** `omega` MUST NEVER be clamped inside intermediate RK4 stages \(k_1, k_2, k_3, k_4\) (clamping breaks 4th-order accuracy and induces stall chatter). All Coulomb-like friction and brake terms use odd smooth `tanh(omega / omega_eps)` gates through \(\omega = 0\).

#### 6.3.2 Starter, Chen–Flynn, Petroff bearing & dyno load models

Every torque below is strictly in SI [N·m] as a function of \(\omega\) [rad/s] (never RPM inside core):

1. **Starter motor with overrunning clutch:**
   \[
   \tau_{\text{starter}}(\omega) =
   \begin{cases}
   \tau_{\text{stall}}\,\max\!\left(0,\ 1 - \dfrac{\max(\omega, 0)}{\omega_{\text{starter,max}}}\right), & \text{starter engaged} \\
   0, & \text{disengaged}
   \end{cases}
   \]
   Reference values: \(\tau_{\text{stall}} = 120\ \mathrm{N\cdot m}\), \(\omega_{\text{starter,max}} = 45.0\ \mathrm{rad/s}\) (`[ASSUMED: 1.4–2.0 kW automotive starter with ring-gear reduction]`).
2. **Chen–Flynn FMEP friction torque** (from §5.5.5, with mean piston speed \(S_p = S\,\omega / \pi\) and odd quadratic term for smooth reverse-swing damping):
   \[
   \mathrm{FMEP}_{\text{bar}}(\omega, p_{\max}) = \left(a + b\,p_{\max,\text{bar}}\right)\tanh\!\left(\frac{\omega}{\omega_\epsilon}\right) + c\,S_p + d\,S_p\,|S_p|
   \]
   \[
   \tau_{\text{fric}}(\omega, p_{\max}) = \frac{10^5\,\mathrm{FMEP}_{\text{bar}}\,V_{d,\text{total}}}{\pi\,n_{\text{strokes}}} \quad [\mathrm{N\cdot m}]
   \]
   with \(\omega_\epsilon = 8.0\text{–}20.0\ \mathrm{rad/s}\) `[ASSUMED: smooth zero-speed Coulomb regularization]` and \(V_{d,\text{total}} = N_{\text{cyl}} V_d\).
3. **Petroff journal bearing derivation (explicit component check / Phase-2 bearing breakdown):**
   For a concentric journal of diameter \(D = 2r\), length \(L\), radial clearance \(c\), and oil viscosity \(\mu\), Couette shear stress \(\tau_{\text{shear}} = \mu\,\omega\,r / c\) over area \(2\pi r L\) at lever arm \(r\) gives (`[VERIFIED: Petroff 1883 hydrodynamic journal bearing law]`):
   \[
   T_{\text{petroff}} = \left(\frac{\mu\,\omega\,r}{c}\right)(2\pi r L)\,r = \frac{2\pi\,\mu\,\omega\,r^3 L}{c} = \frac{\pi\,\mu\,\omega\,D^3 L}{4c}\ [\mathrm{N\cdot m}]
   \]
   \[
   P_{\text{petroff}} = T_{\text{petroff}}\,\omega = \frac{\pi\,\mu\,\omega^2 D^3 L}{4c} = \frac{\pi^3\,\mu\,N_{\text{rps}}^2 D^3 L}{c}\ [\mathrm{W}]
   \]
4. **Accessory and dyno loads:**
   \[
   \tau_{\text{acc}}(\omega) = \tau_{\text{acc},0}\tanh\!\left(\frac{\omega}{\omega_\epsilon}\right) + c_{\text{acc}}\,\omega, \qquad
   \tau_{\text{load}}(\omega) = \tau_{\text{brake}}\tanh\!\left(\frac{\omega}{\omega_\epsilon}\right) + c_{\text{visc}}\,\omega\,|\omega|
   \]

#### 6.3.3 Frame-rate-independent Neumaier fixed-step accumulator

Browser frame deltas (`1/30 s`, `1/60 s`, `1/144 s`, or variable jitter) MUST NOT enter `dt_fixed`. Furthermore, naive float64 summation `t_wall += frame_dt` drifts by \(-2.487\times10^{-14}\text{ s}\) at 30 Hz vs \(+2.203\times10^{-13}\text{ s}\) at 144 Hz over 10.0 s, dropping or adding one step at exact boundary times. The host accumulator MUST use **Neumaier compensated summation** paired with integer step counting `t_sim = n_steps * dt_fixed`:

```c
double t_next = acc->t_wall + frame_dt;
acc->t_comp += (fabs(acc->t_wall) >= fabs(frame_dt))
    ? (acc->t_wall - t_next) + frame_dt
    : (frame_dt - t_next) + acc->t_wall;
acc->t_wall = t_next;
double t_target = acc->t_wall + acc->t_comp;
while (acc->t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
    core_kin_step_rk4(state, dt_fixed);
    acc->n_steps++;
    acc->t_sim = (double)acc->n_steps * dt_fixed;
}
```
Measured across 30 Hz, 60 Hz, 144 Hz, and mixed jitter over 10.0 s (`20 000` steps at `dt_fixed = 0.0005 s`): `max |theta_diff| == 0.0` and `max |omega_diff| == 0.0` (K6).

---

### 6.4 Valvetrain \(C^2\) kinematics & high-RPM valve float (`core_valve_kin`)

#### 6.4.1 Smooth \(C^2\) polynomial lift curve

Workstream B's half-sine lift (§5.3.4) has a non-zero slope jump at IVO/IVC/EVO/EVC that caps 720° quadrature convergence at order ~1.53 (T2b). For Workstream C, `core_valve_kin` uses a symmetric 6th-order \(C^2\) dwell-rise-dwell polynomial over active crank duration \(\Delta\theta_v = \theta_{\text{close}} - \theta_{\text{open}}\) with normalized phase \(\xi = (\theta_{\text{cyc}} - \theta_{\text{open}}) / \Delta\theta_v \in [0, 1]\) (`[VERIFIED: polynomial cam synthesis with zero endpoint velocity and acceleration]`):
\[
L(\xi) = L_{\max}\left[4\xi(1-\xi)\right]^3 = 64\,L_{\max}\,\xi^3(1-\xi)^3 \quad (0 < \xi < 1;\ \text{else } 0)
\]
Letting \(w = \xi - \tfrac{1}{2} \in [-\tfrac{1}{2}, \tfrac{1}{2}]\) and \(u = 1 - 4w^2 = 4\xi(1-\xi)\):
\[
L = L_{\max}\,u^3, \qquad
\frac{dL}{d\theta} = \frac{L_{\max}}{\Delta\theta_v}\left(-24\,w\,u^2\right), \qquad
\frac{d^2L}{d\theta^2} = \frac{L_{\max}}{\Delta\theta_v^2}\left(-24\,u^2 + 384\,w^2 u\right)
\]
Properties:
- \(L = dL/d\theta = d^2L/d\theta^2 = 0\) identically at opening (\(\xi = 0\)) and seating (\(\xi = 1\)), eliminating valve-event derivative kinks (K5).
- \(L(\theta) \ge 0\) everywhere on \([0, 1]\) with peak \(L(\tfrac{1}{2}) = L_{\max}\).

#### 6.4.2 Valve float criterion and closed-form critical RPM

Spring restoring force and cam-nose deceleration separation force are:
\[
F_{\text{spring}}(L) = F_{\text{preload}} + k_s\,L, \qquad
a_{\text{valve}} = -\frac{d^2L}{dt^2} = -\omega^2\frac{d^2L}{d\theta^2}
\]
\[
F_{\text{contact}} = F_{\text{spring}}(L) - m_{\text{vt}}\,a_{\text{valve}} = F_{\text{preload}} + k_s\,L + m_{\text{vt}}\,\omega^2\frac{d^2L}{d\theta^2}
\]
Whenever \(F_{\text{contact}} \le 0\), the follower separates from the cam nose and `SIM_WARN_VALVE_FLOAT` is raised. Let \(q = w^2\); on the entire negative-curvature nose region \(q \in [0, 0.05]\) where \(d^2L/d\theta^2 \le 0\), \(dF_{\text{contact}}/dq > 0\) strictly once \(m_{\text{vt}}\omega^2 L_{\max}/\Delta\theta_v^2 \ge k_s L_{\max}/32\) (which always holds near float since at float it exceeds \(k_s L_{\max}/24\)). Hence the global minimum of \(F_{\text{contact}}\) occurs **strictly at the cam nose** (\(w = 0, L = L_{\max}, d^2L/d\theta^2 = -24 L_{\max}/\Delta\theta_v^2\)), yielding the exact closed-form critical float speed:
\[
\omega_{\text{float}} = \Delta\theta_v\,\sqrt{\frac{F_{\text{preload}} + k_s\,L_{\max}}{24\,m_{\text{vt}}\,L_{\max}}}, \qquad
N_{\text{float,RPM}} = \frac{30}{\pi}\,\omega_{\text{float}}
\]
Reference parameters (`dur_in = 215 deg`, `L_max = 0.010 m`, `F_preload = 280 N`, `k_s = 45000 N/m`, `m_vt = 0.110 kg` `[ASSUMED: DOHC direct-acting bucket valvetrain]`) yield \(N_{\text{float}} = 5958.6335\text{ rpm}\) (K5).

#### 6.4.3 Piston-to-valve (PTV) clearance check

Given installed valve-recess + head-gasket clearance \(c_{\text{recess}}\) at TDC and valve-stem cant angle \(\alpha_v\) relative to the cylinder bore axis:
\[
c_{\text{PTV},v}(\theta) = c_{\text{recess},v} + \left(s_{\text{TDC}} - s(\theta_k)\right) - L_v(\theta_{\text{cyc},k})\cos\alpha_v
\]
If \(c_{\text{PTV},v} \le 0\), `SIM_WARN_PTV_CONTACT` is set in `CrankState.flags` and `CylinderKin.flags`.

---

### 6.5 3D CAD / Browser pose buffer contract (`core_kin` → JS / Three.js / BVH)

`core_kin` exports a flat, zero-copy `Float64Array` region `WASM_POSE` (stride `POSE_STRIDE = 8` doubles per cylinder, plus optional single-pass `Float32Array` GPU mirror `WASM_POSE_F32` via `wasm_export_pack_pose_f32()`).

| Offset | Field | Unit | Frame & renderer semantics |
|---|---|---|---|
| 0 | `theta_crank` | rad | Master crank angle; Three.js crankshaft rotation `mesh.rotation.z = -theta_crank` |
| 1 | `y_piston` | m | Wrist-pin height \(s(\theta_k)\) along cylinder local bore axis \(+\hat{\mathbf{y}}_k\) from crank centerline |
| 2 | `phi_conrod` | rad | Conrod obliquity angle \(\phi_k\); global rod Z-rotation is `phi_conrod - beta_k` |
| 3 | `lift_in` | m | Intake valve lift \(L_{\text{in}} \ge 0\) along valve stem closing/opening axis |
| 4 | `lift_ex` | m | Exhaust valve lift \(L_{\text{ex}} \ge 0\) along valve stem closing/opening axis |
| 5 | `p_cyl` | Pa | Instantaneous cylinder static pressure |
| 6 | `F_pin_x` | N | Crankpin force vector X-component in global right-handed engine `(X, Y)` |
| 7 | `F_pin_y` | N | Crankpin force vector Y-component in global right-handed engine `(X, Y)` |

```js
const POSE_STRIDE = 8;
const pose64 = new Float64Array(memory.buffer, WASM_POSE, nCyl * POSE_STRIDE);
const cylPose = (k) => pose64.subarray(k * POSE_STRIDE, (k + 1) * POSE_STRIDE);
```

**Legacy GLB mirror / unit-scale boundary rule:** Legacy CAD exports often arrive in millimetres, Z-up, or mirrored left-handed coordinates (`det(M) = -1`). All unit scaling (`0.001`), axis permutation, and handedness correction MUST be baked **once** into the static asset root matrix (`engineAssetRoot.matrix`) at JS GLB load time, **never** inside `core_kin` or `WASM_POSE`. `WASM_POSE` stays strictly right-handed SI metres (`+Y` bore reference, `+Z` crank axis).

---

### 6.6 C99 structures and ABI `_Static_assert` checks

All Workstream C structs are flat, statically bounded aggregates allocated once inside `sim_init()`.

```c
#define KIN_MAX_CYL   16
#define KIN_MAX_PINS  16
#define KIN_MAX_CW    16
#define POSE_STRIDE    8

typedef enum {
    LAYOUT_1CYL = 0, LAYOUT_I2, LAYOUT_V2, LAYOUT_I3, LAYOUT_I4,
    LAYOUT_V4, LAYOUT_I5, LAYOUT_I6, LAYOUT_V6, LAYOUT_V8
} EngineLayout;

typedef enum {
    SIM_WARN_NONE        = 0u,
    SIM_WARN_VALVE_FLOAT = (1u << 8),
    SIM_WARN_PTV_CONTACT = (1u << 9)
} KinWarnFlags;

typedef struct {
    double       B, S, l, r, A_p;          /* m, m^2                              */
    double       e_pin;                    /* m, wrist-pin offset                 */
    double       theta_tdc, theta_bdc;     /* rad, shifted extrema if e_pin != 0  */
    double       s_tdc, s_bdc, S_eff;      /* m                                   */
    double       V_d, V_c, cr;             /* m^3, -                              */
    double       m_piston, m_rod, rod_com; /* kg, -, l_c/l                        */
    double       m_recip, m_rot;           /* kg, dynamically equivalent masses   */
    double       J_crank, J_rot;           /* kg*m^2                              */
    EngineLayout layout;
    int          n_cyl;
    int          n_pins;
    int          n_strokes;                /* 4 (default) or 2                    */
    int          n_cw;
    int          _pad0;
    double       bank_angle[KIN_MAX_CYL];  /* rad                                 */
    double       pin_phase[KIN_MAX_CYL];   /* rad                                 */
    double       fire_offset[KIN_MAX_CYL]; /* rad in [0, 2*pi*n_strokes)          */
    double       z_pos[KIN_MAX_CYL];       /* m                                   */
    int          pin_id[KIN_MAX_CYL];      /* shared crankpin index               */
    double       cw_mr[KIN_MAX_CW];        /* kg*m                                */
    double       cw_phase[KIN_MAX_CW];     /* rad                                 */
    double       cw_z[KIN_MAX_CW];         /* m                                   */
} CrankConfig;

typedef struct {
    double theta_ivo, dur_in, L_max_in;    /* rad, rad, m                         */
    double theta_evo, dur_ex, L_max_ex;    /* rad, rad, m                         */
    double F_preload, k_s, m_vt;           /* N, N/m, kg                          */
    double recess_clear, cant_angle;       /* m, rad                              */
    double omega_float_in, omega_float_ex; /* rad/s, precomputed analytical limit */
} ValvetrainParams;

typedef struct {
    double theta_cyl, s, ds_dth, d2s_dth2; /* rad, m, m/rad, m/rad^2              */
    double phi, dphi_dth, d2phi_dth2;      /* rad, -, -                           */
    double V, dV_dth;                      /* m^3, m^3/rad                        */
    double tau_gas, tau_inertia;           /* N*m                                 */
    double F_rod, F_side;                  /* N                                   */
    double F_pin_gx, F_pin_gy;             /* N, global engine (X, Y)             */
    double F_pin_rad, F_pin_tan;           /* N, local crankpin frame             */
    double lift_in, dL_in, d2L_in;         /* m, m/rad, m/rad^2                   */
    double lift_ex, dL_ex, d2L_ex;         /* m, m/rad, m/rad^2                   */
    double F_contact_in, F_contact_ex;     /* N                                   */
    double ptv_clear_in, ptv_clear_ex;     /* m                                   */
    unsigned int flags;
    int    _pad0;
} CylinderKin;

typedef struct {
    /* --- integrated state (adjacent & 8-byte aligned) --- */
    double theta;                          /* rad, master crank angle             */
    double omega;                          /* rad/s, crank angular velocity       */
    double alpha;                          /* rad/s^2, d(omega)/dt                */
    double J_eff, dJ_dth;                  /* kg*m^2, kg*m^2/rad                  */
    double tau_gas_total, tau_inertia_total;
    double tau_fric, tau_acc, tau_load, tau_starter;
    double F_pin_sum_x[KIN_MAX_PINS];      /* N, vector sum on shared pin         */
    double F_pin_sum_y[KIN_MAX_PINS];      /* N                                   */
    double F1_x, F1_y, F2_x, F2_y;         /* N, shaking forces                   */
    double M1_x, M1_y, M2_x, M2_y;         /* N*m, rocking couples                */
    double t_wall, t_comp, t_sim;          /* s, Neumaier accumulator state       */
    long long n_steps;
    int    starter_engaged;
    unsigned int flags;
    CylinderKin cyl[KIN_MAX_CYL];
} CrankState;

typedef struct {
    double theta_crank;                    /* rad                                 */
    double y_piston;                       /* m                                   */
    double phi_conrod;                     /* rad                                 */
    double lift_in;                        /* m                                   */
    double lift_ex;                        /* m                                   */
    double p_cyl;                          /* Pa                                  */
    double F_pin_x;                        /* N                                   */
    double F_pin_y;                        /* N                                   */
} PoseFrame;

_Static_assert(sizeof(PoseFrame) == POSE_STRIDE * sizeof(double), "PoseFrame stride");
_Static_assert(sizeof(CrankConfig)      % sizeof(double) == 0, "CrankConfig stride");
_Static_assert(sizeof(ValvetrainParams) % sizeof(double) == 0, "ValvetrainParams stride");
_Static_assert(sizeof(CylinderKin)      % sizeof(double) == 0, "CylinderKin stride");
_Static_assert(sizeof(CrankState)       % sizeof(double) == 0, "CrankState stride");
_Static_assert(_Alignof(PoseFrame)      == _Alignof(double),   "PoseFrame align");
_Static_assert(_Alignof(CrankState)     == _Alignof(double),   "CrankState align");
_Static_assert(offsetof(CrankState, omega) - offsetof(CrankState, theta) == sizeof(double),
               "theta, omega must be adjacent");
_Static_assert(offsetof(CrankState, theta) % sizeof(double) == 0, "theta alignment");
_Static_assert(offsetof(CrankState, omega) % sizeof(double) == 0, "omega alignment");
```

Zero-malloc audit: `grep -n "malloc\|calloc\|realloc\|free"` in `core_kin.c` and `core_valve_kin.c` must return nothing.

---

### 6.7 Guards, simplifications & upgrade path

| Item | Handling / Simplification | Upgrade path |
|---|---|---|
| Assembly guard | Reject `l <= r + |e_pin|` and `(fire_offset + pin_phase - bank_angle) % 2pi != 0` at `crank_init` | — |
| RK4 stage rule | Never clamp `omega` inside RK4 stages; smooth `tanh(omega / omega_eps)` through zero | — |
| Conrod inertia | Two-point-mass equivalence (`m_recip, m_rot`); neglects residual \(I_{\text{rod,res}} = I_{\text{rod}} - m_{\text{rod}} l_c(l - l_c)\) | Add \(I_{\text{rod,res}}(d\phi_k/d\theta)^2\) to \(J_{\text{eff}}\) in Phase 2 |
| Rigid crankshaft | Phase 1 uses single rigid `(theta, omega)` | Enable §6.2.3 multi-mass torsional ODE with sub-cycled \(\Delta t \le 1/\omega_{\max}\) |
| Rigid valvetrain | Valve float sets `SIM_WARN_VALVE_FLOAT` at \(F_{\text{contact}} \le 0\); lift tracks cam algebraically | Add 1-DOF valve-bounce ODE on separation in Phase 2 |

---

## 7. Workstream D — ECU Digital Twin, Trigger Wheels, Sensors, Actuators & System Coupling

Workstream D closes the engine digital twin loop across **`core_ecu_trigger`**, **`core_ecu_fuel`**, **`core_ecu_sensors`**, **`core_ecu_ctrl`**, and **`sim_orchestrator`**, connecting **Workstream A (1D Pipes) ↔ Workstream B (0D Thermo/Comb/Turbo) ↔ Workstream C (Kinematics/Crank/Valves/3D Pose) ↔ Workstream D (ECU)** under fixed-step deterministic execution (`float64`, zero `malloc`/`free`, safe-boot actuators `0.0`).

---

### 7.1 Crank/Cam Trigger Wheel Synthesis & Missing-Tooth Decoder (`core_ecu_trigger`)

#### 7.1.1 Wheel Geometry & Cam Phase Lock

The trigger subsystem synthesizes discrete crank reluctor pulses and a 4-stroke half-speed cam sync pulse from continuous master crank angle \(\theta\):

| Pattern | `N_teeth` | `N_missing` | `N_extra` | Physical crank teeth/rev | Angular tooth spacing \(\Delta\theta_0\) | Notes |
|---|---|---|---|---|---|---|
| `60-2` | 60 | 2 | 0 | `58` | \(6^\circ\) (`0.104720 rad`) | Slots `0..57` physical; `58, 59` missing gap |
| `36-2` | 36 | 2 | 0 | `34` | \(10^\circ\) (`0.174533 rad`) | Slots `0..33` physical; `34, 35` missing gap |
| `36-1` | 36 | 1 | 0 | `35` | \(10^\circ\) (`0.174533 rad`) | Slots `0..34` physical; `35` missing gap |
| `36-2+1` | 36 | 2 | 1 | `35` | \(10^\circ\) + \(+1\) @ `17.5` | `34` regular slots (`0..33`) + extra tooth at `175°` (`0.5+0.5` split) |

For 4-stroke `720°` (`4*pi`) cycle discrimination, the half-speed cam sensor emits one pulse per \(4\pi\) cycle at `cam_pulse_cyc_rad` (default `180°` `[ASSUMED: generic test calibration]` placed inside revolution 0 `[0, 360°)` ahead of the `360°` missing-tooth gap so both crank sync and full `720°` sync lock within \(\le 1.0\) revolution).

#### 7.1.2 Sub-Step Crossing, Sync State Machine, Fault Detection & RPM Reconstruction

Across fixed physics step \([\theta^n, \theta^{n+1}]\) over \(\Delta t\), every physical crank tooth crossing \(\theta_{\text{tooth}} \in (\theta^n, \theta^{n+1}]\) is interpolated to sub-step time:
\[
f_k = \frac{\theta_{\text{tooth}} - \theta^n}{\theta^{n+1} - \theta^n} \in (0, 1], \qquad
t_m = t^n + f_k\,\Delta t, \qquad
\Delta t_m = t_m - t_{m-1}
\]
Comparing \(\Delta t_m\) against the stored single-tooth normalized period \(\Delta t_{\text{norm}}\):
\[
r = \frac{\Delta t_m}{\Delta t_{\text{norm}}}, \qquad
r_{\text{gap}} \in [1 + 0.55\,N_{\text{missing}},\ 1 + 1.45\,N_{\text{missing}}]
\]
`[ASSUMED: covers cranking compression speed variation across 60-2, 36-2, 36-1, 36-2+1]`.

1. **Gap & `+1` extra-tooth normalization:** On a valid missing-tooth gap, store \(\Delta t_{\text{norm}} = \Delta t_m / (N_{\text{missing}} + 1)\). On a configured `36-2+1` extra half-slot tooth (`0.38 <= r <= 0.64`), toggle `in_plus_one_half` so two consecutive `0.5` intervals reconstruct full period \(\Delta t_{\text{norm}} = 2\Delta t_m\) without triggering a false `2.0x` gap on the following tooth.
2. **Synchronization FSM:**
   - `ECU_SYNC_NONE -> ECU_SYNC_CRANK`: first valid missing-tooth gap sets `tooth_idx = 0`.
   - `ECU_SYNC_CRANK -> ECU_SYNC_FULL_720` (or `NONE -> FULL_720` if `cam_seen_this_rev`): cam pulse resolves `rev_half` in `[0, 4*pi)`. Every valid gap verifies `tooth_idx + 1 == N_phys_base` and flips `rev_half ^= 1`.
   - **`SIM_WARN_SYNC_LOSS` (`P0335`):** an unexpected gap (`tooth_idx + 1 != N_phys_base`), unconfigured short pulse (`r < 0.65`), or missed gap drops to `ECU_SYNC_NONE`, increments `sync_loss_count`, and re-locks on the next valid gap.
   - **Zero-RPM safe guard:** when `dtheta_step <= 0`, zero crossings occur (`0` divisions, `omega_meas = 0.0`, no false sync).
3. **Acceleration-compensated tooth-edge RPM reconstruction:** Defining interval speed \(\omega_{\text{mid},m} = \Delta\theta_{\text{span}} / \Delta t_m\) centered at \(t_{\text{mid},m} = t_m - \frac{1}{2}\Delta t_m\) and angular acceleration \(\hat{\alpha}_m = (\omega_{\text{mid},m} - \omega_{\text{mid},m-1}) / (t_{\text{mid},m} - t_{\text{mid},m-1})\):
   \[
   \omega_{\text{ecu}}(t_m) = \max\!\left(0,\ \omega_{\text{mid},m} + \tfrac{1}{2}\,\Delta t_m\,\hat{\alpha}_m\right)
   \]
   eliminates first-order finite-tooth speed lag during rapid cranking acceleration (`200 -> 1200 RPM`) as verified in E1 (`max rel err <= 0.0092%` across all 4 patterns vs `<= 0.1%` threshold).

---

### 7.2 Air-Charge Estimation, Wall-Wetting & Fueling (`core_ecu_fuel`)

#### 7.2.1 Speed-Density VE Model (`16 × 16` Clamped Lookup)

Volumetric efficiency \(\eta_v(\mathrm{RPM}, p_{\text{map}})\) is stored in a flat pre-allocated `16 × 16` table (`ECU_TBL_N = 16`, `values[256]`, `[ASSUMED: generic test calibration]`) with edge clamping (zero extrapolation outside axis bounds):
\[
m_{\text{air,est}} = \left(\frac{p_{\text{map}}\,V_d}{R_{\text{air}}\,\max(T_{\text{iat}}, 200\text{ K})}\right)\,\eta_v(\mathrm{RPM}, p_{\text{map}})
\]
(adjusted by trapped residual factor `(1 - x_r)` when coupled to the 0D cylinder model, giving desired cycle SI fuel \(m_{f,\text{des}} = m_{\text{air,est}} / (\mathrm{AFR}_{\text{st}}\,\lambda_{\text{target}}) \cdot f_{\text{trim}}\)).

#### 7.2.2 Aquino (`X-Tau`) Wall-Wetting Fuel Film Dynamics (SI Port Injection)

Port-fuel puddling fraction \(X \in [0, 1)\) and evaporation time constant \(\tau_{ww} > 0\) obey (`[VERIFIED: Aquino 1981, SAE 810494]`):
\[
\frac{dm_{\text{film}}}{dt} = X\,\dot{m}_{f,\text{inj}} - \frac{m_{\text{film}}}{\tau_{ww}}, \qquad
\dot{m}_{f,\text{cyl}} = (1 - X)\,\dot{m}_{f,\text{inj}} + \frac{m_{\text{film}}}{\tau_{ww}}
\]
Integrated analytically with exact exponential update (`e = exp(-dt / tau_ww)`) for unconditional stability at arbitrary \(\Delta t\):
\[
m_{\text{film}}^{n+1} = m_{\text{film}}^n\,e + X\,\dot{m}_{f,\text{inj}}\,\tau_{ww}\,(1 - e), \qquad
m_{f,\text{cyl}}^n = \dot{m}_{f,\text{inj}}\,\Delta t - \left(m_{\text{film}}^{n+1} - m_{\text{film}}^n\right)
\]
Exact fuel mass conservation \(m_{\text{film}}^{n+1} - m_{\text{film}}^n + m_{f,\text{cyl}}^n = \dot{m}_{f,\text{inj}}\,\Delta t\) holds to float64 precision (E2). Inverse transient compensation using observed film \(\hat{m}_{\text{film}}\):
\[
\dot{m}_{f,\text{cmd}} = \max\!\left(0,\ \frac{\dot{m}_{f,\text{des}} - \hat{m}_{\text{film}} / \hat{\tau}_{ww}}{1 - \hat{X}}\right)
\]
prevents tip-in lean spikes and tip-out rich spikes.

#### 7.2.3 CRDI Diesel Fueling & Rail Pressure Model (`ECU_MODE_CRDI_DIESEL`)

In compression-ignition CRDI mode (`fuel_mode == ECU_MODE_CRDI_DIESEL`):

1. **Smoke-limit AFR clamp & governor cut:** Pedal torque-demand map \(m_{f,\text{req}}(\text{pedal}, \mathrm{RPM})\) is clamped against live air-charge smoke limit:
   \[
   m_{f,\text{smoke}} = \frac{m_{\text{air,est}}\,\phi_{\text{smoke}}}{\mathrm{AFR}_{\text{st,diesel}}}, \qquad
   m_{f,\text{cmd}} = \begin{cases}
   0, & \mathrm{RPM} \ge \mathrm{RPM}_{\text{redline}}\quad (\text{sets }\texttt{SIM\_WARN\_REV\_LIMIT | SIM\_WARN\_FUEL\_CUT}) \\
   \min(m_{f,\text{req}},\,m_{f,\text{smoke}}), & \text{otherwise}\quad (\text{sets }\texttt{SIM\_WARN\_SMOKE\_LIMIT}\text{ if clamped})
   \end{cases}
   \]
2. **Injector pulse width & rail pressure dynamics:** With battery dead-time \(t_{\text{dead}}(V_{\text{batt}})\) (`[ASSUMED: generic test calibration]`):
   \[
   \Delta p_{\text{inj}} = \max(p_{\text{rail}} - p_{\text{cyl}}, 0), \qquad
   t_{\text{inj}} = t_{\text{dead}}(V_{\text{batt}}) + \frac{m_{f,\text{cmd}}}{C_d\,A_{\text{inj}}\,\sqrt{2\,\rho_{\text{fuel}}\,\Delta p_{\text{inj}}}}
   \]
   and 1st-order rail pressure ZOH update \(p_{\text{rail}}^{n+1} = p_{\text{rail}}^n + (p_{\text{rail,tgt}} - p_{\text{rail}}^n)(1 - e^{-\Delta t/\tau_{\text{rail}}})\).
3. **Ignition interlock:** Coil dwell and spark scheduling are **strictly zero** (`ign_dwell_s = 0.0 s`, spark disabled) whenever `fuel_mode == ECU_MODE_CRDI_DIESEL`.

---

### 7.3 Sensor Transfer Functions & Diagnostics (`core_ecu_sensors`)

Every sensor channel applies exact exponential 1st-order lag in SI space, optional seeded PRNG noise (`xorshift64*`, Vigna 2014; **default `noise_std = 0.0`** for strict bit-determinism), ratiometric electrical voltage mapping (`0–5 V` or `0–3.3 V`), and out-of-range fault detection with limp fallback:
\[
y_{\text{filt},k} = y_{\text{filt},k-1} + \left(1 - e^{-\Delta t/\tau_s}\right)\left(x_{\text{true},k} - y_{\text{filt},k-1}\right), \qquad
V_{\text{raw}} = \mathrm{clamp}\!\left(V_{\text{lo}} + \frac{x_{\text{noisy}} - x_{\min}}{x_{\max} - x_{\min}}(V_{\text{hi}} - V_{\text{lo}}),\ 0,\ V_{\text{rail}}\right)
\]
If \(V_{\text{raw}} < V_{\text{fault,lo}}\) (`0.2 V` on 5V rail, `0.132 V` on 3.3V divider) or \(V_{\text{raw}} > V_{\text{fault,hi}}\) (`4.8 V` / `3.168 V`), the channel asserts `SIM_WARN_SENSOR_FAULT` and substitutes `x_safe`.

| # | Channel | \(\tau_s\) [s] | SI Range | Electrical / Fault Contract |
|---|---|---|---|---|
| 1 | `MAP` | `0.004` | `10–300 kPa` | `0.5–4.5 V` (`<0.2 V` / `>4.8 V` fault) `[ASSUMED: generic test calibration]` |
| 2 | `MAF` | `0.005` | `0–0.25 kg/s` | `0.5–4.5 V` (`<0.2 V` / `>4.8 V` fault) |
| 3 | `IAT` | `0.20` | `220–420 K` | 5V NTC pull-up divider (`R0=2500, beta=3435, R_pull=2490`) + Beta inverse |
| 4 | `CLT` | `2.00` | `230–410 K` | 5V NTC pull-up divider + cold-start enrichment/timing offset |
| 5 | `TPS` (dual) | `0.002` | `0.0–1.0` | **Dual redundant tracks:** Track 1 `0.5–4.5 V`, Track 2 `4.5–0.5 V`; fault if OOR or `|V1+V2-5.0| > 0.25 V` |
| 6 | `UEGO / Lambda` | `0.060` | `0.55–1.80 λ` | `0.5–4.5 V` + static 128-slot `uego_ring` exhaust transport delay (`0` malloc) |
| 7 | `Rail Pressure` | `0.003` | `0–220 MPa` | `0.5–4.5 V` CRDI common-rail sensor (`<0.2 V` / `>4.8 V` fault) |
| 8 | `Battery V` | `0.010` | `0–20.0 V` | **`0–3.3 V` resistor divider** (`<0.132 V` / `>3.168 V` fault) |
| 9 | `Knock Intensity` | gated | `>= 0.0` | Bandpass energy proxy **strictly gated to `[10°, 60°] ATDC`** (`0.0` everywhere outside window) |

---

### 7.4 Actuator Scheduling & Anti-Windup PID Controllers (`core_ecu_ctrl`)

#### 7.4.1 Ignition Timing, Knock Retard & Battery Coil Dwell

Base spark advance \(\theta_{\text{adv,base}}(\mathrm{RPM}, p_{\text{map}})\) is interpolated from a second `16 × 16` table (`[ASSUMED: generic test calibration]`), adjusted by idle fast spark trim (`±8° / +10°`), cold-start CLT offset, and knock retard (gated to `[10°, 60°] ATDC`, setting `SIM_WARN_KNOCK` when above threshold). Coil dwell time \(t_{\text{dwell}}(V_{\text{batt}})\) (`[ASSUMED: 5.20 ms @ 8 V .. 2.50 ms @ 15 V]`) and injector dead time \(t_{\text{dead}}(V_{\text{batt}})\) use clamped 1D voltage interpolation; `ign_dwell_s = 0.0` identically in `ECU_MODE_CRDI_DIESEL`.

#### 7.4.2 Unified Filtered-Derivative Anti-Windup PID (`PidController`)

Every closed-loop controller computes error \(e_k = r_k - y_k\), **derivative on measurement** (avoiding setpoint step kick) with 1st-order LPF \(\tau_d\), and **conditional integration freeze + time-scaled back-calculation anti-windup**:
\[
\dot{y}_f = \frac{y_k - y_{k-1}}{\Delta t}, \qquad
d_k = d_{k-1} + \left(1 - e^{-\Delta t/\tau_d}\right)\left(-K_d\,\dot{y}_f - d_{k-1}\right)
\]
\[
u_{\text{unsat}} = u_{\text{ff}} + K_p\,e_k + I_{k-1} + d_k, \qquad
u_k = \mathrm{clamp}(u_{\text{unsat}},\,u_{\min},\,u_{\max})
\]
\[
I_k = \begin{cases}
I_{k-1}, & (u_{\text{unsat}} > u_{\max} \land e_k > 0) \lor (u_{\text{unsat}} < u_{\min} \land e_k < 0) \\
\mathrm{clamp}\!\left(I_{k-1} + \left[K_i\,e_k + K_{\text{aw}}(u_k - u_{\text{unsat}})\right]\Delta t,\ I_{\min},\ I_{\max}\right), & \text{otherwise}
\end{cases}
\]

Applied to four subsystems:
1. **Electronic Throttle Control (`etc_pid`):** commands H-bridge duty \(u \in [-1, +1]\) driving 2nd-order throttle servo \(J_{\text{thr}}\ddot{\alpha} + b\dot{\alpha} + k_{\text{ret}}(\alpha - \alpha_{\text{limp}}) = K_m u\), where \(\alpha_{\text{limp}} = 0.07\) (`7%` mechanical return spring when de-energized).
2. **Idle Speed Control (`idle_pid`):** regulates \(\omega_{\text{idle,ref}}\) (`850 RPM`) via ETC setpoint trim plus fast zero-lag idle spark trim (`0.45 deg/(rad/s)`).
3. **Closed-Loop Boost / Wastegate (`boost_pid` -> `TurboState.A_wg_cmd`):** drives `TurboState.A_wg_cmd` in `[0, A_wg_max]` (carry-over C13, §5.7) with boost cracking feedforward to track target MAP (`2.0 bar`) without overshoot runaway.
4. **Closed-Loop Lambda (`lambda_pid`):** adjusts fuel multiplier `fuel_trim` in `[0.75, 1.25]` from transport-delayed UEGO feedback.

---

### 7.5 System Orchestrator (`sim_orchestrator`), Safe-Boot & Unified Bitmask Registry

#### 7.5.1 Normative 8-Step System Loop & Safe-Boot Contract

**Safe-Boot Contract:** At power-on reset (`ecu.enabled == 0`), ALL actuator outputs are strictly forced OFF (`inj_pulse_s = 0.0`, `ign_dwell_s = 0.0`, `etc_duty = 0.0`, `wg_duty = 0.0`, `turbo.A_wg_cmd = 0.0`, `spark_adv_rad = 0.0`), flag `SIM_WARN_SAFE_BOOT` is asserted, ETC relaxes toward its `7%` limp spring, and zero-RPM cranking executes without division by zero or false trigger sync.

When running (`sim_step_fixed(SimState *sim, double dt_fixed)`):
1. **ECU Sensors & Actuators (`core_ecu`):** advance all 9 `SensorChannel` states, evaluate `idle_pid -> etc_pid`, `boost_pid -> turbo.A_wg_cmd`, `lambda_pid`, `16×16` Speed-Density VE / CRDI fueling, and spark/dwell.
2. **Kinematics & `C^2` Valvetrain (`core_kin`, `core_valve_kin`):** evaluate `(s_k, ds_k, d2s_k, V_k, dV_k)`, smooth `C^2` lifts `(L_in, L_ex)` and seat-capped areas (§4.6.4), valve-float and PTV checks.
3. **Cylinder 0D Thermo & Cycle `x_r` Feedback (C5, C8, C9, C12):** capture `m_ivo` at overlap TDC; at IVC latch `x_r = clamp(m_ivo / m_ivc, 0.01, 0.35)`, step Aquino `m_film` (`SI`) or CRDI fuel (`Diesel`), and latch Woschni reference state; integrate `(m_k, U_k)` using `core_thermo_h_sens()` and `Y_b = x_r + (1 - x_r)*eta_comb*x_b`; at EVO push `lambda_cyl` into `uego_ring`.
4. **Valve Orifice Flows (`core_valve`)**: compressible intake/exhaust fluxes carrying static enthalpy `h_s`.
5. **1D Pipe / Plenums / Collector (`core_pipe1d`, `Junction`)**: advance CFL-subcycled 1D acoustic pipes (or equivalent charge/intake/exhaust plenums).
6. **Turbocharger Shaft ODE (`core_turbo`)**: integrate `x_tc = omega_tc^2` using `turbo.A_wg_cmd` override.
7. **Crankshaft RK4 & Trigger Decode (`core_kin`, `core_ecu_trigger`)**: advance rigid-body `(theta, omega)` with exact variable-inertia Lagrangian term and zero internal-stage `omega` clamp (§6.3.1), decode trigger teeth across `[theta^n, theta^{n+1}]`, and update rev-limit hysteresis.
8. **Fixed-Cadence Telemetry & `PoseFrame` (`wasm_bridge`)**: emit 32-double `PoseFrame` (`WASM_POSE`) and `TELEM` (`WASM_TRACE`) driven by the Neumaier host accumulator (§6.3.3).

#### 7.5.2 Unified Warning / Error Bitmask Registry (`SimFlags`, Workstreams A–D)

All modules share one 32-bit unsigned bitmask (`uint32_t flags`) with strictly partitioned, non-colliding bit allocations preserving Workstream C bits `8..9` verbatim:

| Bit | Mask | Constant | Owner | Trigger condition |
|---|---|---|---|---|
| 0 | `0x00000001u` | `STATE_CLAMPED` | Workstream A/B | §3.3 Gate 3 fallback mass/pressure floor clamp (`1e-9 kg`) |
| 1 | `0x00000002u` | `STATE_TEMP_CLAMP` | Workstream B | Cylinder/plenum temperature clamped to `[200, 3500]` K |
| 2 | `0x00000004u` | `SIM_WARN_YB` | Workstream B | Burned gas fraction `Y_b` outside `[0, 1]` |
| 3 | `0x00000008u` | `SIM_WARN_NO_IGNITION` | Workstream B | Auto-ignition integral `I_end < 1` at cycle end |
| 4 | `0x00000010u` | `SIM_WARN_SMOKE_LIMIT` | Workstream B/D | Equivalence ratio exceeds smoke limit (`phi > phi_smoke`) |
| 5 | `0x00000020u` | `SIM_WARN_TURBO_SURGE` | Workstream B | Compressor pressure ratio exceeds surge line (`PR_req > PR_surge`) |
| 6 | `0x00000040u` | `SIM_WARN_JUNCTION_DRY` | Workstream A | §4.6.5 junction mass fell to `p_min` floor |
| 7 | `0x00000080u` | `STATE_THERMO_FAIL` | Workstream B | Non-physical mixture capacity (`\|c_v\| < 1 J/(kg*K)`) in `T_from_u` |
| 8 | `0x00000100u` | `SIM_WARN_VALVE_FLOAT` | Workstream C | Valvetrain follower contact force `F_contact <= 0` (§6.4) |
| 9 | `0x00000200u` | `SIM_WARN_PTV_CONTACT` | Workstream C | Piston-to-valve clearance below safety margin (§6.4) |
| 10 | `0x00000400u` | `SIM_WARN_SYNC_LOSS` | Workstream D | Trigger wheel unexpected gap, missing gap, or extra noise pulse |
| 11 | `0x00000800u` | `SIM_WARN_SENSOR_FAULT` | Workstream D | Electrical OOR (`<0.2V`/`>4.8V`, `<0.132V`/`>3.168V`) or dual-TPS mismatch |
| 12 | `0x00001000u` | `SIM_WARN_KNOCK` | Workstream D | Knock energy inside `[10°, 60°] ATDC` >= threshold |
| 13 | `0x00002000u` | `SIM_WARN_REV_LIMIT` | Workstream D | Hysteresis over-speed rev limiter engaged |
| 14 | `0x00004000u` | `SIM_WARN_FUEL_CUT` | Workstream D | Zero-fuel cut active (DFCO, redline cut, or stall interlock) |
| 15 | `0x00008000u` | `SIM_WARN_ETC_FAULT` | Workstream D | ETC limp-home spring fallback active |
| 16 | `0x00010000u` | `SIM_WARN_SAFE_BOOT` | Workstream D | ECU disabled / safe-boot inhibit (`inj = dwell = etc = wg = 0`) |
| 24 | `0x01000000u` | `SIM_ERR_NAN` | Core G6 | Non-finite state abort after step retry (§2.3) |
| 25 | `0x02000000u` | `SIM_ERR_CONFIG` | Core Init | Invalid static table axis / geometry invariant at initialization |

---

### 7.6 C99 Structures & ABI `_Static_assert` Checks

```c
#define ECU_TBL_N      16
#define ECU_DELAY_RING 128

typedef enum {
    ECU_SYNC_NONE = 0, ECU_SYNC_CRANK = 1, ECU_SYNC_FULL_720 = 2
} EcuSyncState;

typedef enum {
    ECU_MODE_SI_PFI = 0, ECU_MODE_CRDI_DIESEL = 1
} EcuFuelMode;

typedef struct {
    double x_axis[ECU_TBL_N];
    double y_axis[ECU_TBL_N];
    double values[ECU_TBL_N * ECU_TBL_N]; /* flat 16x16 = 256 doubles */
} Table2D16x16;

typedef struct {
    int    n_teeth, n_missing, n_extra, _pad0;
    double extra_slot_pos;
    double tooth0_offset_rad;
    double cam_pulse_cyc_rad;
} TriggerConfig;

typedef struct {
    double       t_last_tooth, dt_last_norm, omega_interval_prev, t_mid_prev;
    double       theta_last_tooth, omega_meas;
    long long    gap_count, tooth_count, sync_loss_count;
    int          sync_state, tooth_idx, rev_half, cam_seen_this_rev;
    int          in_plus_one_half, has_prev_tooth, has_omega_prev, _pad0;
    uint32_t     flags, _pad1;
} TriggerState;

typedef struct {
    double   tau_s, x_min, x_max, x_safe;
    double   v_rail, v_op_lo, v_op_hi, v_fault_lo, v_fault_hi, noise_std;
    double   y_filt, y_meas, v_raw;
    int      initialized, fault;
} SensorChannel;

typedef struct {
    SensorChannel track1, track2;
    double        y_meas;
    int           fault, _pad0;
} DualTpsSensor;

typedef struct {
    SensorChannel map_sens, maf_sens, iat_sens, clt_sens;
    DualTpsSensor tps_sens;
    SensorChannel uego_sens, p_rail_sens, vbatt_sens;
    double        knock_peak_win, knock_last;
} EcuSensors;

typedef struct {
    double kp, ki, kd, tau_d, u_min, u_max, i_min, i_max, kaw;
    double integral, y_prev, d_filt, last_u;
    int    initialized, _pad0;
} PidController;

typedef struct {
    double Cd_inj, A_inj, rho_fuel, phi_smoke, redline_rpm, tau_rail;
} CrdiParams;

typedef struct {
    TriggerConfig trig_cfg;
    Table2D16x16  ve_table;
    Table2D16x16  spark_table;
    CrdiParams    crdi;
    double        mdot_inj_si, X_wet, tau_wet;
    double        idle_rpm, redline_rpm, redline_res_rpm;
    EcuFuelMode   fuel_mode;
    int           _pad0;
} EcuConfig;

typedef struct {
    EcuConfig     cfg;
    TriggerState  trig;
    EcuSensors    sensors;
    uint64_t      prng_state;                 /* xorshift64* deterministic seed */
    double        uego_ring[ECU_DELAY_RING];
    PidController etc_pid, idle_pid, lambda_pid, boost_pid;
    double        m_film_cyl[KIN_MAX_CYL];
    double        m_film_obs[KIN_MAX_CYL];
    double        p_rail, tps_target, tps_actual, tps_vel;
    double        etc_duty, wg_duty, A_wg_cmd, inj_pulse_s, ign_dwell_s;
    double        fuel_trim, lambda_meas, spark_adv_rad, knock_retard_rad;
    double        m_fuel_cmd_per_cyl, m_fuel_delivered_per_cyl;
    int           uego_head, enabled, rev_limit_active;
    uint32_t      flags;
} EcuState;

typedef struct {
    CrankConfig      crank_cfg;
    ValvetrainParams vt_params;
    CrankState       crank;
    Cylinder0D       cyl[KIN_MAX_CYL];
    Pipe1D           pipes[PIPE_MAX_PIPES];
    Junction         plenums[4];
    TurboState       turbo;
    EcuState         ecu;
    PoseFrame        pose[KIN_MAX_CYL];
    double           app_pedal, dyno_brake_Nm, dyno_visc, clt_true, v_batt_true;
    int              starter_on, n_pipes, n_plenums;
    uint32_t         flags;
    double           t_wall, t_comp, t_sim;
    long long        n_steps;
} SimState;

_Static_assert(sizeof(Table2D16x16)  % sizeof(double) == 0, "Table2D16x16 stride");
_Static_assert(sizeof(TriggerState)  % sizeof(double) == 0, "TriggerState stride");
_Static_assert(sizeof(SensorChannel) % sizeof(double) == 0, "SensorChannel stride");
_Static_assert(sizeof(PidController) % sizeof(double) == 0, "PidController stride");
_Static_assert(sizeof(EcuState)      % sizeof(double) == 0, "EcuState stride");
_Static_assert(sizeof(SimState)      % sizeof(double) == 0, "SimState stride");
_Static_assert(_Alignof(EcuState)    == _Alignof(double),   "EcuState align");
_Static_assert(_Alignof(SimState)    == _Alignof(double),   "SimState align");
_Static_assert(offsetof(EcuState, prng_state) % sizeof(uint64_t) == 0, "PRNG align");
```

Zero-malloc audit: `grep -n "malloc\|calloc\|realloc\|free"` in `core_ecu_*.c`, `sim_orchestrator.c`, and `wasm_bridge.c` must return nothing; all storage resides in pre-allocated flat C99 structs initialized in `sim_init()`.

---

### 7.7 Guards, Determinism & Phase-2 Upgrade Path

| Item | Handling / Simplification | Upgrade path |
|---|---|---|
| Sensor PRNG | `xorshift64*` (`noise_std = 0.0` default for bit-determinism); seeded fixed-draw noise when enabled | — |
| Trigger wheel | `60-2`, `36-2`, `36-1`, `36-2+1` crank + half-speed cam pulse | Multi-tooth variable VVT cam phaser decoder in Phase 2 |
| Fuel film (`X-tau`) | Constant `(X, tau_ww)` with exact ZOH mass conservation | Full 2D `(RPM, MAP, CLT)` X-tau tables in Phase 2 |
| Rail & fueling | Single-pulse CRDI + SI PFI with 1st-order `tau_rail` & `0.0 s` diesel dwell | Split pilot/main/post injection pulses in Phase 2 |
| Anti-windup PID | Conditional integration freeze + `dt`-scaled back-calc + filtered derivative-on-measurement | Gain-scheduled PID tables in Phase 2 |

---

## 8. Verification Cross-Reference

Every claim in §4 maps to a numbered test in `VALIDATION_TEST_SUITE.md`:

| Spec section | Test |
|---|---|
| §4.2–4.5 FVM, MUSCL, HLLC, SSP-RK2 | P1 (shock-capturing order), P1b (smooth advection order) |
| §4.4 Step 3 star-state unit consistency | P1 (pressure plate across the contact) |
| §4.6.1 reservoir enthalpy preservation | P2 |
| §4.6.1 reversion branch, §4.6.6 periodic BC | P1b (periodic ring, no reservoir) |
| §4.3 wave speed and boundary reflection gain | P3a |
| §4.6.6 acoustic drive BC, resonant peaks | P3b |
| §4.7 friction energy semantics | P4a |
| §4.6.3 wall face flux override | P4b |
| §4.6.4 choked orifice, effective-area cap | P5 |
| §3.2–3.3 guards | P1 (positivity), P5 (no-NaN) |
| §1.3, §4.10, §4.11 storage and indexing | all tests (state views) |
| §5.2 NASA-7 tables, mixture rules | T1b (variable \(\gamma\) adiabatic), §5.2.6 flame-temperature table |
| §5.2.4 fixed 40-iteration \(T(u)\) Newton | T1b (entropy drift), T4 (independent-integrator stability) |
| §5.2.5(b) Gibbs minimisation | `aux_b.py` element-balance sweep, residual 2.685e-14 |
| §5.3.1–5.3.2 first law and \(\omega\) bookkeeping | T2a (closure vs step), T3b (heat-release identity) |
| §5.3.4 valve flux carries \(h_s\), not \(u_s\) | T2c (tank fill, with negative control), T2b (trapped-mass ratio) |
| §5.3.5 burned-gas algebra \(Y_b = x_r + (1-x_r)x_b\) | T2a, T2b (\(T_{max}\), \(Q_w\)), T3a |
| §5.3.6 RK4 + discrete identity | T2a, T2b |
| §5.4.1–5.4.2 Wiebe, single and double | T3a, T4 (CRDI) |
| §5.4.4 ignition-delay integral, \(\omega\) scaling | T3c, T4 (CRDI \(\theta_{soc}\)) |
| §5.4.5 charge limits | T3d |
| §5.5.1–5.5.3 Woschni (IVC latch), Hohenberg, \(C_1\) blend | T2a (IVC latch), T2b (720° closure), T4 (three variants) |
| §5.5.5 Chen–Flynn FMEP, \(\tanh\) gate | T4d |
| §5.6.1 shaft ODE in \(x=\omega^2\), energy identity | T5a, T5b |
| §5.6.2–5.6.3 both turbine branches, \(\dot m_t \to 0\) at \(p_3 \to p_4\) | T5c, T5d |
| §5.6.5 charge-air cooler, §5.6.6 wastegate split | T5e |
| §5.7 structs and telemetry stride | all T-tests (state and trace views) |
| §6.1 slider-crank geometry, `e_pin` TDC/BDC shift, exact derivatives | K1 (geometry & 4th-order central FD check) |
| §6.1.3 Lagrangian variable-inertia torque & energy conservation | K2 (constant-\(\omega\) work = 0, free-spin \(E_k\) conservation + neg control) |
| §6.1.2 gas torque, IMEP–torque–power identity, shared-pin vectors | K3 (4-stroke IMEP identity, V8 shared-pin vector vs scalar neg control) |
| §6.2 multi-cylinder layouts, shaking forces/couples, Phase-2 torsion | K4 (10 layouts, I6/I4/V8 balance, Gershgorin torsional bound) |
| §6.4 `C^2` valvetrain lift, cam-nose float RPM, PTV clearance | K5 (`IVO/IVC/EVO/EVC` \(C^2\) checks, analytic vs numeric float RPM, PTV overlap) |
| §6.3, §6.5, §6.6 RK4 transient, Petroff, Neumaier accumulator, `PoseFrame` | K6 (0 RPM crank→idle→load→coastdown, 30/60/144 Hz bit-determinism, Petroff) |
| §7.1 `60-2`/`36-2`/`36-1`/`36-2+1` crank + cam sync, accel-compensated RPM, fault recovery | E1 (`100` rev cranking & `6000 RPM`, `<= 1` rev lock, `<= 0.1%` speed err, `SIM_WARN_SYNC_LOSS`) |
| §7.2 `16×16` Speed-Density VE, Aquino `X-tau` film conservation, CRDI diesel & rail dynamics | E2 (bilinear/clamp `<= 1e-14`, `X-tau` mass identity & neg ctrl, CRDI smoke/rev-cut & `0.0 s` dwell) |
| §7.3 All 9 `SensorChannel` models, `0–5 V`/`0–3.3 V` OOR faults, dual-TPS, `[10°, 60°]` knock gate | E3 (`63.212%` at `tau_s` `<= 1e-12`, electrical OOR fault flags, `== 0.0` outside knock gate) |
| §7.4 Filtered-derivative anti-windup PID (ETC step, Idle `+10 N·m`, Boost `2.0 bar` `A_wg_cmd`) | E4 (ETC `<= 5%` OS + limp spring, Idle `850 ± 15 RPM`, Boost `2.0 bar` vs passive neg ctrl) |
| §7.5–§7.7 Coupled 8-step `SimState`, Safe-Boot `0.0` contract, Bitmask Registry, `xorshift64*` ABI | E5 (`safe_boot_off == True`, `30/60 Hz` repeat `max_diff == 0.0`, SHA-256 bit-identity, bench timing) |

---

## 9. Carry-over register (C99 implementation phase)

Items accepted at the Rev A.3 and Rev A.4 sign-offs that are implementation-phase
work, not spec defects. They are recorded here so they cannot be lost between
documents. None of them reopens a signed-off workstream: C1–C4 came from the
Workstream A review, C5–C11 from the two Workstream B reviews.

| # | Item | Where | Action at implementation |
|---|---|---|---|
| C1 | `WASM_PIPES` must be a true contiguous `double` array — either genuinely SoA (one flat block, all pipes' `U`/`U0`/`U1`/`f`/`h` interleaved by design) or AoS with the byte stride of `Pipe1D` exported to JS | §4.10 vs §4.11 | If AoS, export `stride_bytes = sizeof(Pipe1D)` in the WASM export table and build the JS `Float64Array` views from it; never hard-code `ARR_LEN` in JS. Add a build-time `_Static_assert` that `sizeof(Pipe1D) % sizeof(double) == 0`. |
| C2 | Inward normal `dir = ±1` must be a parameter of the reservoir and static-pressure BCs so one routine serves both pipe ends; outlet backflow must use `T_amb`, not the interior `T_b` | §4.6.1, §4.6.2 | `int dir` field in `BcParams`. All velocity relations multiply the characteristic term by `dir`. The backflow reservoir substitution uses `(p_0, T_0) = (p_amb, T_amb)`. Test both ends in T-series. |
| C3 | Laminar `f = 64/Re` must not saturate at the turbulent `f_max = 0.2` during flow reversal; physical ceiling is `f_max = 100.0` for the laminar branch | §4.7 guard table | Two ceilings: `f_laminar_max = 100.0`, `f_turbulent_max = 0.2`. The `tanh` regularization of `Re` at `u → 0` already bounds `f`; the 0.2 cap is a turbulent-branch guard only. |
| C4 | Interior cell clamping on guard trip (`p`, `T`, `ρ` floors) must be the last of three gates, not the first | §3.3 guard chain | Gate 1: reduce `Δt` and retry the step. Gate 2: roll back to the last committed state and halve `Δt`. Gate 3: only then clamp, set the `STATE_CLAMPED` flag, and emit a diagnostic counter. Silent clamping must be visible in telemetry. |
| C5 | The valve boundary flux must use the static enthalpy \(h_s = u_s + R_{mix}T\), never the internal energy \(u_s\). One accessor, `core_thermo_h_sens()`, must be the only path to a boundary enthalpy | §5.3.4 | The reference implementation got this wrong and every closure test passed. A single shared accessor makes the same mistake impossible twice. T2c is mandatory in CI at every commit. | 
| C6 | The Woschni \(C_1\) blend scale \(\ell_0 = 10\ \mu m\) and the \((1-f_o)\) suppression of the \(\Delta p\) term must both be present; the hard switch must not be kept behind a compile flag | §5.5.2 | A flag would eventually be flipped "for comparison" and would silently cost the integrator its order. If a switch is needed for diagnostics, it must set a warning flag in telemetry. |
| C7 | The NASA-7 range switch at \(T_m = 1000\) K is \(C^0\) but not \(C^1\): a jump of 0.218 J/kg (O2) and 0.233 J/kg (N2) in \(c_p\). The CRDI charge crosses it during compression, which limits the observed cross-check order to 1.17–2.62 | §5.2.1, T4 | Phase 1: accept and document (the jump is 0.02 % of \(c_p\), invisible in any engineering output). Phase 2: blend \(c_p\) over 990–1010 K before enabling equilibrium chemistry. Do **not** relax the SI tolerance to match the CRDI number — the SI case is the order-of-accuracy claim, the CRDI case is an agreement check. |
| C8 | Burned-gas fraction is algebraic (\(Y_b = x_r + (1-x_r)x_b\)), so it is not transported and does not decrease on exhaust backflow; \(Y_b\) over-predicts after heavy overlap. Residual fraction \(x_r\) is an input latch, not closed from the previous cycle | §5.3.5 | Keep the RHS signature in terms of a state vector so \(m_b\) can become a third state with an upwind flux without touching the numerics. Cycle-to-cycle \(x_r\) feedback belongs to the Workstream C/D coupling layer. |
| C9 | The Woschni reference state must be latched at **IVC**, once per cycle, into fields that are never written again by the integrator. Reusing the `T_ivc`/`p_ivc` slots as working registers silently poisons a second run on the same handle | §5.3.6, §5.5.1 | Dedicated `p_ref_w, V_ref_w, T_ref_w, gamma_ref_w`. `m_ivc`/`T_ivc` are treated as read-only after `core_cyl0d_init()`. T2b must reproduce bit-identically when the same `Cylinder0D` is run twice. |
| C10 | The turbine needs both Saint-Venant branches in one expression; the choked-only form leaves a finite \(\dot m_t\) at \(p_3 = p_4\), which makes the shaft ODE non-physical near zero speed | §5.6.3 | Branch on \(\Pi_t\) against the critical ratio; assert \(\dot m_t \le \epsilon\) when \(\lvert p_3-p_4\rvert \le 10^{-9}\,p_4\) (T5c). Keep the same branch in the C port. |
| C11 | Turbo-class speed scaling: the reference turbo map is defined at \(\omega_{ref} = 10^4\) rad/s; the shaft ODE must be integrated in \(x = \omega^2\) and \(J\omega\,d\omega/dt\) must never be coded as \(J\,d\omega/dt\) (= N·m = W, caught in review) | §5.6.1 | Unit comment on the line. A `_Static_assert`-style comment `/* J*omega*domega/dt [kg m^2 * 1/s * 1/s^2 * s = W] */` next to the residual. T5a checks the steady residual is < \(10^{-12}\) W. |
| C12 | Partial combustion efficiency burned-gas algebra when `eta_comb < 1.0` | §5.3.5 | Use `Y_b = x_r + (1.0 - x_r) * comb.eta_comb * x_b` when `eta_comb < 1.0` so unburned charge preserves fresh-reactant thermo properties (matches §5.3.5 at default `eta_comb = 1.0`). |
| C13 | ECU wastegate boost override hook in `TurboState` | §5.7 | `A_wg_cmd >= 0` overrides the passive `A_wg(p3)` schedule of §5.6.6 for Workstream D closed-loop boost control; `A_wg_cmd < 0` selects passive pneumatic operation. |
| C14 | Browser host frame accumulator must use Neumaier compensated summation (`t_sim = n_steps * dt_fixed`) | §6.3.3 | Naive `t_wall += frame_dt` drifts by `-2.5e-14 s` (30 Hz) vs `+2.2e-13 s` (144 Hz) over 10 s and drops/adds a step at boundaries. Keep Neumaier `t_comp` in `CrankState` / JS host wrapper (verified `max diff == 0.0` in K6). |
| C15 | Phase-2 torsional crankshaft sub-cycling and residual conrod rotational inertia | §6.2.3, §6.7 | Sub-cycle torsional ODE whenever `dt_crank > 1.0 / omega_gershgorin`, and optionally add `I_rod_res * (dphi_k/dtheta)^2` to `J_eff`. |
| C16 | Legacy GLB mirror/unit normalization at Three.js asset load boundary | §6.5 | Bake `mm -> m` and `det = -1` handedness correction once into `engineAssetRoot.matrix`; keep `WASM_POSE` strictly right-handed SI metres (`+Y` bore, `+Z` crank). |
| C17 | Normalized period across missing-tooth gaps & `36-2+1` `+1` extra tooth | §7.1.2 | Divide `dt_cur` by `N_missing + 1` on valid gaps (and double `dt_cur` on `0.5`-slot `+1` pairs) before storing `dt_last_norm`; otherwise the next physical tooth yields `ratio ~ 1/(N_missing + 1)` or `2.0` and triggers false `SIM_WARN_SYNC_LOSS`. |
| C18 | Cam sync polarity for `<= 1.0` revolution `720°` phase lock | §7.1.1 | Place half-speed cam pulse in `[0, 2*pi)` ahead of the `360°` gap (`cam_pulse_cyc_rad = 180 deg`) so both crank gap lock and `ECU_SYNC_FULL_720` settle within `<= 1.0` revolution from key-on cranking. |
| C19 | Zero-default `xorshift64*` sensor noise, safe-boot `0.0` inhibit & unified `SimFlags` | §7.3, §7.5 | Keep `noise_std = 0.0` default for CI bit-determinism (`max diff == 0.0`); enforce `inj_pulse = ign_dwell = etc_duty = wg_duty = 0` when `ecu.enabled == 0` (`SIM_WARN_SAFE_BOOT`); strictly preserve collision-free `SimFlags` bit assignments (`0..25`) across Workstreams A–D. |
| C20 | `dt`-scaled back-calculation + conditional freeze inside `PidController` | §7.4.2 | Never apply unscaled `kaw * (u - u_unsat)` without `* dt` inside `PidController.step()`, and freeze integration when saturated in the error direction; unscaled subtraction per step drives `integral` negative to `i_min` during step saturation. |

**Errata folded into text across revisions** (no rework of signed-off equations, recorded for traceability):
- **Rev A.3:** §4.6.6's end correction now reads \(L-\delta\) (effective acoustic length shorter), and P1 SI scaling names \(u_{\text{ref}}=\sqrt{p_{\text{ref}}/\rho_{\text{ref}}}=316.23\text{ m/s}\).
- **Rev A.7:** Fixed §6.2.1 `I5` (`1-2-4-5-3`) table cell `pin_phase` from `0, 216, 288, 144, 72` to `0, 216, 144, 72, 288` so `(fire_offset + pin_phase) % 360 == 0` holds for all 5 cylinders (matching `verification/t_c.py`).

---

## 10. Phase 3A / 3B — Coupled 0D+1D Euler Runners & 4 kHz Audio Synthesis

*Added in Revision A.8 (post-Workstream D integration) without modifying signed-off §4 or §5 equations.*

### 10.1 Compact 1D Runner Pipe & CFL Sub-Stepping (`PIPE_MIN_RUNNER_CELLS`, `SIM_WARN_CFL_SAT`)

To capture intake Helmholtz/ram tuning and exhaust blowdown pressure-wave dynamics at real-time speed inside both legacy `SIM_PHYS_COUPLED_0D_1D` and Phase 5C `SimClosedLoop`, each cylinder pairs compact 1D HLLC Euler runner pipes initialized via `core_pipe1d_init_runner()` `[VERIFIED: src/core_pipe1d.c:178]`:

| Parameter / Constant | Intake Runner (`pipe_in[k]`) | Exhaust Runner (`pipe_ex[k]`) | Tag / Source |
|---|---|---|---|
| Minimum cell guard | `PIPE_MIN_RUNNER_CELLS = 4` (`2 * GHOST`) | `PIPE_MIN_RUNNER_CELLS = 4` | `[VERIFIED: src/core_pipe1d.h:11]` |
| Production runner cell count | `6` active interior cells | `6` active interior cells | `[VERIFIED: src/sim_orchestrator.c:116,1998]` |
| Geometry (`L`, `D`) | `L = 0.35 m`, `D = 0.044 m` | `L = 0.45 m`, `D = 0.040 m` | `[VERIFIED: src/sim_orchestrator.c:1998,2013]` |
| Gas constants (`gamma`, `R`) | `CORE_GAMMA_AIR = 1.4`, `CORE_R_AIR = 287.05 J/(kg*K)` | `gamma = 1.335`, `R = 287.0 J/(kg*K)` | `[VERIFIED: src/sim_orchestrator.c:1998,2013]` |
| Thermal / friction BCs | `T_wall = 330.0 K`, `enable_friction = 1`, `enable_wall_ht = 0` | `T_wall = 600.0 K`, `enable_friction = 1`, `enable_wall_ht = 1` | `[VERIFIED: src/sim_orchestrator.c:1999-2016]` |
| End boundary conditions | `bc_lo = BC_RESERVOIR` (`reflective = 1`), `bc_hi = BC_VALVE` | `bc_lo = BC_VALVE`, `bc_hi = BC_OUTLET` | `[VERIFIED: src/sim_orchestrator.c:2003-2025]` |

In `SimClosedLoop`, `cl_init_1d_runners()` initializes `n_cyl` intake and exhaust runners directly from `sock_next` plenum states (`p_in0` clamped to `[18, 350] kPa`, `p_ex0` clamped to `[50, 450] kPa`) and `cl_step_1d_runners()` advances them every `2 * dt_fast = 100 us` (`clk.tick % 2ULL == 0`) `[VERIFIED: src/sim_orchestrator.c:1982-2035,2961]`. On toggle (`sim_cl_set_1d_euler(cl, 1)`), runners are re-initialized smoothly from current plenum conditions `[VERIFIED: src/sim_orchestrator.c:2899-2920]`.

Workstream A replaces silent single-step overshoot with `step_pipe_cfl_substeps()` `[VERIFIED: src/sim_orchestrator.c:2070-2098]`:
- Budget: `max_substeps = 64` substeps per macro step, nominal target `cfl_target = 0.80` `[VERIFIED: src/sim_orchestrator.c:2073,2146]`.
- Final-slot safety guard (`sub == max_substeps - 1`): computes `dt_ceil = dt_cfl * (0.95 / cfl_target)` enforcing `CFL <= 0.95`. If `dt_rem > dt_ceil`, it clamps `dt_sub = dt_ceil` and latches `SIM_WARN_CFL_SAT = (1u << 17)` (`0x00020000u`) into `flags_out` `[VERIFIED: src/core_types.h:78, src/sim_orchestrator.c:2083-2088]`.

### 10.2 Phase 3B — 4 kHz Real-Time Exhaust Audio Synthesis & DC Blocker

The WASM/native bridge synthesizes a `4 kHz` mono float32 stream into `g_audio_ring[4096]` (`WASM_AUDIO_RING_LEN = 4096`) `[VERIFIED: src/wasm_bridge.c:12,20]`:
- **Sample cadence:** once every `250 us` step in legacy `wasm_sim_step_fixed`, and every `5` fast ticks (`5 * 50 us = 250 us`) via `(g_cl.clk.tick % 5ULL) == 0ULL` in `SimClosedLoop` `[VERIFIED: src/wasm_bridge.c:286-299,927-947]`.
- **Bank stereo/phase asymmetry & idle mute gate:** V-bank cylinders apply alternating bank weights (`1.08` for `bank_angle > 0`, `0.92` for `bank_angle < 0`, `1.0` inline) over valve-lift-weighted blowdown pressure `(p_cyl - p_atm)*(lift_ex/0.010) + mdot_exh*1.2e6`, summed with `0.25 * max(0, p_exh_man - p_atm)` and normalized by `n_cyl * 3.0e5`. Below `|omega| < 3.0 rad/s` output mutes, ramping smoothly over `3..10 rad/s` (`gate = clamp((|omega| - 3.0)/7.0, 0, 1)`) `[VERIFIED: src/wasm_bridge.c:94-112]`.
- **First-order DC-blocking filter:**
  $$y[n] = x_{\text{raw}}[n] - x_{\text{raw}}[n-1] + 0.965\,y[n-1]$$
  with `!isfinite(y)` safety reset clearing both delay taps to `0.0` `[VERIFIED: src/wasm_bridge.c:288-296,935-943]`.

---

## 11. Phase 4A–4E — Universal Layouts, SIL Socket Bus, OEM Harness & Mechanical Faults

### 11.1 Phase 4A — Universal Engine Layouts & Multi-Wiebe Fuel Systems

| Category | Enum Values | Count | Tag / Source |
|---|---|---|---|
| `EngineLayout` | `LAYOUT_1CYL=0, I2, V2, I3, I4, V4, I5, I6, V6, V8=9` (`KIN_MAX_CYL = 16`, `POSE_STRIDE = 8`) | `10` | `[VERIFIED: src/core_kin.h:11-19]` |
| `EcuFuelMode` | `ECU_MODE_SI_PFI=0, CRDI_DIESEL=1, SI_GDI=2, CI_VE_ROTARY=3, CI_INLINE_PUMP=4, CI_PDE_EUI=5` | `6` | `[VERIFIED: src/core_ecu.h:21-30]` |

Non-PFI/non-standard CRDI modes and coupled configurations activate Multi-Wiebe heat release (up to `3` Wiebe terms) with intake/in-cylinder fuel evaporation cooling `[VERIFIED: src/sim_orchestrator.c:67,1006-1170]`.

### 11.2 Phase 4B — Parameter-Free SIL Physical Socket Bus (`SilBus` & `SilBench`)

`sil_bus.h` and `sil_registry.h` isolate physical plant sockets from part models (`SIL_MAX_SOCKETS = 128`, `SIL_MAX_PARTS = 64`, `SIL_MAX_VTABLE_TYPES = 32`, `SIL_PART_MAX_PORTS = 4`, `SIL_PART_MAX_PARAMS = 12`, `SIL_PART_MAX_STATE = 8`) `[VERIFIED: src/sil_bus.h:11, src/sil_registry.h:10-14]`:
- **4 pure-SI `SocketDomain` types:** `SOCK_MECH_ROT=0` (`effort=omega [rad/s]`, `flow=torque [N*m]`, `aux0=theta [rad]`), `SOCK_FLUID_GAS=1` (`effort=p [Pa]`, `flow=mdot [kg/s]`, `aux0=T [K]`, `aux1=lambda`), `SOCK_THERMAL=2` (`effort=T [K]`, `flow=q_dot [W]`), `SOCK_ELEC_SIG=3` (`effort=V [V]`, `flow=I [A]`, `aux0=R_out [Ohm]`, `aux1=v_peak`) `[VERIFIED: src/sil_bus.h:13-18]`.
- **Electrical socket fault flags:** `SOCK_FAULT_NONE=0`, `SOCK_FAULT_OPEN=(1<<0)`, `SOCK_FAULT_SHORT_GND=(1<<1)`, `SOCK_FAULT_SHORT_VBATT=(1<<2)` applied uniformly via `sil_bus_apply_elec_fault(s, 12.6)` `[VERIFIED: src/sil_bus.h:20-25,49]`.
- **6 Registered SIL Sensors (`SIL_BRANCH_SENSOR`, `src/sensor/sensor_core.c`):**
  1. `"sensor.ckp_vr"` (`[n_teeth=60, n_missing=2, air_gap_mm=0.8, k_flux=0.10, R_coil=850 Ohm, L_coil=0.025 H, v_clamp=24.0 V]`) `[VERIFIED: src/sensor/sensor_core.c:47-57]`
  2. `"sensor.cmp_hall"` (`[v_pullup=5.0 V, v_low=0.1 V, tooth_start=85.0 deg, tooth_width=30.0 deg, R_pullup=1000 Ohm]`) `[VERIFIED: src/sensor/sensor_core.c:133-143]`
  3. `"sensor.map_piezo"` (`[p_min=10 kPa, p_max=300 kPa, v_min=0.5 V, v_max=4.5 V, tau=0.004 s]`) `[VERIFIED: src/sensor/sensor_core.c:190-200]`
  4. `"sensor.ntc_temp"` (`[R25=2500 Ohm, beta=3435 K, R_pullup=2490 Ohm, v_ref=5.0 V, tau=2.0 s]`) `[VERIFIED: src/sensor/sensor_core.c:241-251]`
  5. `"sensor.rail_piezo"` (`[p_min=0, p_max=2500 bar, v_min=0.5 V, v_max=4.5 V, tau=0.003 s]`) `[VERIFIED: src/sensor/sensor_core.c:202-208]`
  6. `"sensor.o2_wideband"` (`[tau=0.060 s, v_stoich=2.5 V, gain=2.0 V/lambda, v_min=0.5 V, v_max=4.5 V]`) `[VERIFIED: src/sensor/sensor_core.c:285-295]`

### 11.3 Phase 4C — Physical Actuators & OEM Wire/Harness Model (`HPIN_CLT` Differential Return)

Four SIL actuators register under `SIL_BRANCH_ACTUATOR` (`src/actuator/actuator_core.c`) `[VERIFIED: src/actuator/actuator_core.c:225-235]`:
- `"actuator.ign_coil"`: `L/R` dwell (`R=0.7 Ohm`, `L=3.5 mH`), IGBT current limit `I_sat=12.0 A`, flyback clamp `35 kV` `[VERIFIED: src/actuator/actuator_core.c:12-62]`.
- `"actuator.inj_solenoid"`: `L/R` coil (`R=12 Ohm`, `L=8 mH`), `I_open=0.65 A`, `I_hold=0.35 A`, opening/closing lag `0.8/0.5 ms`, orifice `CdA=2.2e-7 m^2`, `rho=750 kg/m^3` `[VERIFIED: src/actuator/actuator_core.c:65-115]`.
- `"actuator.inj_piezo"`: RC stack charge (`R=8 Ohm`, `C=3.5 uF`, `v_nom=140 V`, `t_open=0.15 ms`, `CdA=3.0e-7 m^2`) `[VERIFIED: src/actuator/actuator_core.c:117-168]`.
- `"actuator.etc_hbridge"`: DC H-bridge motor (`Ra=2.2 Ohm`, `La=1.5 mH`, `Kt=Ke=0.025`, return spring `Ks=0.08`, mechanical limp stop `theta_limp=0.12 rad`, quad-substepped) `[VERIFIED: src/actuator/actuator_core.c:170-223]`.

`core_harness.h` / `core_harness.c` models `10` sensor wires (`HPIN_CKP=0..HPIN_VBATT=9`) and `8` actuator wires (`HPACT_INJ1=0..HPACT_STARTER=7`) `[VERIFIED: src/core_harness.h:12-35]`:
- **Copper temperature law:** $\rho(T) = 1.68\times10^{-8}\,[1 + 0.00393\,(T - 293.15)]\,\Omega\cdot\text{m}$ `[VERIFIED: src/core_harness.c:12-17]`.
- **Engine-to-chassis ground strap:** `0.60 m` x `16 mm^2` copper braid (`gnd_r_contact = 0.0020 Ohm`, corroded `gnd_r_corroded = 0.0250 Ohm`) generating `v_gnd_offset_V = I_gnd_return_A * r_gnd` `[VERIFIED: src/core_harness.c:58-62,169-173]`.
- **Single-ended vs. differential 2-wire return:** single-ended pins experience `+v_gnd_off` (sensors) or `-v_gnd_off` (actuators), whereas `is_differential = 1` rejects ground lift. In `sim_cl_reset()`, `HPIN_CLT` sets `is_differential = 1` (dedicated 2-wire NTC sensor ground return, matching `HPIN_CKP` and `HPIN_KNOCK`) so corroded block grounds do not skew coolant temperature readings `[VERIFIED: src/core_harness.c:65,73,113, src/sim_orchestrator.c:2786]`.
- **Fault modes & pin swap:** `WIRE_FAULT_NONE=0`, `OPEN=1` (float to `v_pull`), `SHORT_GND=2`, `SHORT_VBATT=3`, `HIGH_RES=4` (`+1500 Ohm` sensor / `+6.0 Ohm` actuator); `pin_map` permits runtime connector swaps via `core_harness_swap_sens_pins()` / `core_harness_swap_act_pins()` `[VERIFIED: src/core_harness.h:37-59,87-103, src/core_harness.c:24,41,87-103]`.

### 11.4 Phase 4E & Workstream B — Part-Level Faults & Knock Stability Guard

`SilPartFaults` (`src/sil_faults.h`) injects compressible orifice ring blow-by (`ring_blowby_cda_m2`), intake/exhaust valve leakage (`valve_in/ex_leak_cda_m2`), injector flow clogging (`inj_clog_frac`), and `WastegateFaultMode` (`0..3`) `[VERIFIED: src/sil_faults.h:9-35]`. In `SimClosedLoop`, `sim_cl_set_engine_fault()` exposes `21` mechanical/fluid faults (`CL_FAULT_RING_STUCK_CYL0=0` through `CL_FAULT_PULLEY_DELAM=20`, including oil starvation `0..1`, coolant pump/thermostat failure, jumped timing teeth with cam phase tracking, snapped belt, clogged DPF, seized A/C compressor, open ignition coil primary, fouled spark plug, and head gasket breach) `[VERIFIED: src/sim_orchestrator.h:147-167, src/sim_orchestrator.c:3124-3217]`.

**Workstream B Numerical Fix (`src/core_block_head.c` & NaN Clamps):** At `dt_slow = 10 ms`, the structural knock mode (`k_struct_Nm`, `m_struct_eff_kg`) previously used a fixed `sub = 8` (`dt_sub = 1.25 ms`), exceeding the semi-implicit Euler stability limit `omega_n * dt < 2` (`omega_n = sqrt(6.4e8 / 4.0) = 12649.1 rad/s`) and producing non-finite knock voltages in WASM. `core_bh_step()` now computes `dt_stab = 0.5 / max(omega_n, 1.0)` and sub-steps dynamically with `sub = clamp(ceil(dt_s / dt_stab), 8, 8192)`, paired with `!isfinite(x)` guards in `es_clamp()` and `hr_clamp()` `[VERIFIED: src/core_block_head.c:153-166, src/core_harness.c:5-10]`.

---

## 12. Phase 5C — Multi-Rate `SimClosedLoop`, ECU Control & 17-DTC OBD-II Table

### 12.1 Multi-Rate `MasterClock` & Double-Buffered Socket Bus

`MasterClock` (`src/core_env_clock.h`) advances in exact integer nanoseconds (`dt_ns = 50000 ns = 50 us`) so `time_s = tick * dt_ns * 1e-9` has zero cumulative float drift `[VERIFIED: src/core_env_clock.h:12-28]`:

| Tier / Cadence | Period / Divider | Executed Subsystems & Socket Coupling | Tag / Source |
|---|---|---|---|
| **Fast** (`div_fast = 1`) | `50 us` (`20 kHz`) | Crank RK4 + valvetrain + CKP/CMP wheels, VR/Schmitt, wire harness, `core_ecu_step()` CKP/CMP sync + WDT, sequential spark/fuel angle scheduler, cylinder 0D RK4 + wall-wetting | `[VERIFIED: src/core_env_clock.h:14, src/sim_orchestrator.c:1544-1980,2958]` |
| **1D Runner** (`tick % 2`) | `100 us` (`10 kHz`) | 6-cell intake & exhaust HLLC Euler runners + CFL substepping (`step_pipe_cfl_substeps`), port wave telemetry, cycle mass/enthalpy accumulators | `[VERIFIED: src/sim_orchestrator.c:2104-2220,2961]` |
| **Medium** (`div_med = 20`) | `1.0 ms` (`1 kHz`) | `12-bit` ADC IIR filtering, `core_ecuc_step()` control strategy, intake/turbo/fuel delivery, piston rings, PCV/A/C, oil circuit, main/rod bearings | `[VERIFIED: src/core_env_clock.h:15, src/sim_orchestrator.c:2226-2565,2964]` |
| **Slow** (`div_slow = 200`) | `10.0 ms` (`100 Hz`) | Block/head soak & knock structural mode, cooling/thermostat/fan, oil thermal/Vogel viscosity, tailpipe smoke/DPF, `10 ms` OBD-II diagnostic task | `[VERIFIED: src/core_env_clock.h:16, src/sim_orchestrator.c:2569-2664,2967]` |

All cross-tier coupling reads `sock_cur` and writes `sock_next` atomically per tick, using `acc_1ms_*` and `acc_10ms_*` mass/energy accumulators to conserve energy across time scales `[VERIFIED: src/sim_orchestrator.h:354-402]`.

### 12.2 Virtual ECU Foundation & Closed-Loop Control Strategy

- **Foundation (`src/core_ecu_foundation.c`):** `60-2` missing-tooth CKP (`gap_ratio_thresh = 1.8`, `sync_timeout_s = 0.25 s`) + CMP 720-deg phase lock (`cmp_corr_tol_deg = 10.0 deg`); `6`-channel `12-bit` ADC (`v_ref = 5.0 V`, `alpha = 0.25`, valid `[0.15, 4.85] V`, except `ECU_ADC_VBATT` valid `[2.0, 4.5] V` at `1/4` divider); hardware watchdog (`wdt_timeout_s = 0.050 s`); `10 ms` diagnostic debounce (`dtc_confirm_cnt = 5`, up/down counter) `[VERIFIED: src/core_ecu_foundation.c:11-72,169-238]`.
- **Control Strategy (`src/core_ecu_control.c`):**
  - `6x5` 2D VE and Spark Advance maps, `5`-bin Vbatt dwell and injector dead-time tables, speed-density trapped air mass, Aquino/cold-start enrichment `[VERIFIED: src/core_ecu_control.h:11-40, src/core_ecu_control.c:101-108,213-259]`.
  - **Idle PID:** warm/cold target (`800` / `1200 RPM` vs CLT), anti-windup clamped `[0.02, 0.60]` duty `[VERIFIED: src/core_ecu_control.c:136-141,180-204]`.
  - **O2 STFT / LTFT:** closed-loop when SI, synced, warm (`T_clt >= 333.15 K`), off-WOT (`pedal < 0.80`, `MAP < 125 kPa`), `kp_stft = 0.35`, `ki_stft = 1.20`, `k_ltft_learn = 0.25`, limits `stft_limit = +/-0.25`, `ltft_limit = +/-0.20` with bumpless bleed `[VERIFIED: src/core_ecu_control.c:129-134,227-249]`.
  - **Boost & CRDI SCV Rail PIDs:** WG target `101.325..200 kPa`; CRDI rail target `350..1600 bar` (`p_rail_min = 3.5e7 Pa`, `p_rail_max = 1.6e8 Pa`) `[VERIFIED: src/core_ecu_control.c:114-115,144-149,292-315]`.
  - **Knock Retard & Rev/Limp Limits:** knock retards `3.0 deg/event` up to `12.0 deg` max, recovering at `1.5 deg/s`; normal rev cut `6500 RPM` SI / `4600 RPM` CI (`150 RPM` hysteresis); **Limp-Home** enforces `limp_rpm_limit = 2500.0 RPM`, `limp_etc_max = 0.25`, `limp_boost_max_pa = 1.15e5 Pa` (`1.15 bar`), `limp_rail_max_pa = 6.0e7 Pa` (`600 bar`), and CI pedal cap `0.35` `[VERIFIED: src/core_ecu_control.c:113,120,125-127,151-155,206,262,294,308]`.

### 12.3 Full 17-DTC OBD-II Diagnostic Table (`ECU_DTC_MAX = 18`)

Slots `1..17` are evaluated in `ecu_run_diag_10ms()` every `10 ms` (`confirm_cnt = 5` -> `50 ms` min confirm). When the first confirmed DTC latches (`active_count == 0` -> `CONFIRMED`), `ecu_update_dtc()` captures `ff_rpm` and `ff_vbatt_V`, and `obd_ff_update()` snapshots `map_pa`, `clt_K`, `lambda`, `throt_deg`, and `time_s` for Mode `$02` freeze-frame telemetry `[VERIFIED: src/core_ecu_foundation.c:46-72,169-238, src/wasm_bridge.c:1265-1357]`:

| Slot | Enum (`EcuDtcCode`) | P-Code(s) (`decode_dtc_pcode`) | Mask (`diag_en_mask`) | Trigger Condition (`10 ms` check) | Limp | Tag / Source |
|---|---|---|---|---|---|---|
| `0` | `DTC_NONE` | — | — | Reserved empty slot | No | `[VERIFIED: src/core_ecu_foundation.h:34]` |
| `1` | `DTC_CKP_LOSS` | `P0335` | Always | CKP signal lost / sync drop (also external WASM/UI inject) | No | `[VERIFIED: src/core_ecu_foundation.h:35, src/wasm_bridge.c:1274]` |
| `2` | `DTC_MAP_RANGE` | `P0107` (<0.25V) / `P0108` (>4.75V) / `P0106` | Always | `ECU_ADC_MAP` outside `[0.15, 4.85] V` | No | `[VERIFIED: src/core_ecu_foundation.c:170, src/wasm_bridge.c:1275-1278]` |
| `3` | `DTC_CLT_RANGE` | `P0117` (<0.25V) / `P0118` (>=0.25V) | Always | `ECU_ADC_CLT` outside `[0.15, 4.85] V` | No | `[VERIFIED: src/core_ecu_foundation.c:171, src/wasm_bridge.c:1279-1280]` |
| `4` | `DTC_IAT_RANGE` | `P0112` (<0.25V) / `P0113` (>=0.25V) | Always | `ECU_ADC_IAT` outside `[0.15, 4.85] V` | No | `[VERIFIED: src/core_ecu_foundation.c:172, src/wasm_bridge.c:1281-1282]` |
| `5` | `DTC_TPS_CORR` | `P0122` / `P0123` / `P2135` | Always | `\|V_TPS1 + V_TPS2 - 5.0\| > 0.45 V` or ADC OOR | **Yes** | `[VERIFIED: src/core_ecu_foundation.c:177-181, src/wasm_bridge.c:1283-1286]` |
| `6` | `DTC_VBATT_LOW` | `P0562` | Always | `ECU_ADC_VBATT` outside `[2.0, 4.5] V` | No | `[VERIFIED: src/core_ecu_foundation.c:173, src/wasm_bridge.c:1287]` |
| `7` | `DTC_WDT_TIMEOUT` | `P0606` | Always | CPU watchdog un-kicked `>= 0.050 s` | **Yes** | `[VERIFIED: src/core_ecu_foundation.c:174,254-261, src/wasm_bridge.c:1288]` |
| `8` | `DTC_CMP_LOSS` | `P0340` | `cmp_ref_rise_deg >= 0` | `sync != NONE && rpm > 150 && cmp_silent_deg > 760` | No | `[VERIFIED: src/core_ecu_foundation.c:183-187, src/wasm_bridge.c:1289]` |
| `9` | `DTC_CAM_CRANK_CORR` | `P0016` | `cmp_ref_rise_deg >= 0` | `running_sync && \|phase_err\| > cmp_corr_tol_deg` (`10 deg`) | No | `[VERIFIED: src/core_ecu_foundation.c:142-146,186-188, src/wasm_bridge.c:1290]` |
| `10` | `DTC_O2_FAULT` | `P0134` (<0.25V) / `P0130` | `ECU_DIAG_EN_O2` | `v_o2_V < 0.25 V` or `> 4.75 V` | No | `[VERIFIED: src/core_ecu_foundation.c:191-194, src/wasm_bridge.c:1291-1292]` |
| `11` | `DTC_RAIL_PRESS_LOW` | `P0087` | `ECU_DIAG_EN_RAIL` | `FULL_720 && rpm > 450 && run_t >= 0.50 s && p_rail < 0.65 * p_rail_tgt` | No | `[VERIFIED: src/core_ecu_foundation.c:196-200, src/wasm_bridge.c:1293]` |
| `12` | `DTC_OIL_PRESS_LOW` | `P0524` | `ECU_DIAG_EN_OIL` | `FULL_720 && rpm > 450 && run_t >= 0.50 s && p_oil < 75000 Pa` | **Yes** | `[VERIFIED: src/core_ecu_foundation.c:203-207, src/wasm_bridge.c:1294]` |
| `13` | `DTC_CLT_OVERTEMP` | `P0217` | `ECU_DIAG_EN_OVERHEAT` | `!ADC_CLT.fault_range && T_clt >= 383.15 K (110 C)` | **Yes** | `[VERIFIED: src/core_ecu_foundation.c:209-212, src/wasm_bridge.c:1295]` |
| `14` | `DTC_OVERBOOST` | `P0234` | `ECU_DIAG_EN_BOOST` | `rpm > 1200 && p_boost > 235000 Pa` | **Yes** | `[VERIFIED: src/core_ecu_foundation.c:214-217, src/wasm_bridge.c:1296]` |
| `15` | `DTC_IGN_PRIMARY` | `P0351` | `ECU_DIAG_EN_IGN` (SI) | `in->ign_pri_fault != 0` (latched by open/short coil harness) | No | `[VERIFIED: src/core_ecu_foundation.c:219-221, src/wasm_bridge.c:1297]` |
| `16` | `DTC_INJ_CIRCUIT` | `P0201` | `ECU_DIAG_EN_INJ` | `in->inj_ckt_fault != 0` (latched by open/short inj harness) | No | `[VERIFIED: src/core_ecu_foundation.c:223-225, src/wasm_bridge.c:1298]` |
| `17` | `DTC_DPF_CLOGGED` | `P2002` | `ECU_DIAG_EN_DPF` (CI) | `in->is_diesel && in->dpf_clogged_flag != 0` | No | `[VERIFIED: src/core_ecu_foundation.c:227-230, src/wasm_bridge.c:1299]` |

*Extended MIL hysteresis & ignition/injector fault hold (`src/sim_orchestrator.c`):* `cl->ign_pri_hold_s` and `cl->inj_ckt_hold_s` keep transient actuator faults visible to the `10 ms` diagnostic task, and `sim_cl_clear_dtcs()` clears both hold timers and calls `core_ecu_clear_dtcs()` on both `sock_cur` and `sock_next` `[VERIFIED: src/sim_orchestrator.c:1690,3219-3229]`.

---

## 13. Workstream A / B — Native ARM64 `SIM5` v1 WebSocket Binary Protocol & WASM Parity

The native HTTP/WebSocket server (`src/native_ws_server.c`) executes the exact same C99 core as Emscripten WASM at `60 Hz` (`frame_dt <= 0.033 s`, RFC 6455 binary frames up to `WS_TX_BUF_CAP = 131072 B`) `[VERIFIED: src/native_ws_server.c:134-141,940-960]`. `web/ws_bridge.js` exposes the identical `_wasm_*` / `_ws_*` + `HEAPF64` / `HEAPF32` surface over a pre-allocated `262144 B` (`256 KB`) linear buffer (zero per-frame GC allocations) `[VERIFIED: web/ws_bridge.js:11-26]`.

### 13.1 Server -> Client Binary Telemetry Frame (`SIM5` v1, Little-Endian)

Fixed header + blocks total **`1936` bytes** (`80 + 192 + 512 + 1152`), followed by variable-length trailing sections **`5a`..`5f`** `[VERIFIED: src/native_ws_server.c:447-611, verification/verify_phase3_5c.py]`:

| Byte Offset | Size (B) | Section / Layout | Fields |
|---|---|---|---|
| `0..79` | `80` | **1. Header** (`uint32[20]`) | `[0]=0x53494D35` (`'SIM5'`), `[1]=1`, `[2]=seq`, `[3]=geomSeq`, `[4]=activeMode`, `[5]=physMode`, `[6]=enable1d`, `[7]=nCyl`, `[8]=pStride (8)`, `[9]=nSteps`, `[10]=traceCnt`, `[11]=traceLatest`, `[12]=audioWIdx`, `[13]=scopeWIdx`, `[14]=audioDelta`, `[15]=traceDelta`, `[16]=scopeDelta`, `[17]=execSteps`, `[18]=flags`, `[19]=syncState` |
| `80..271` | `192` | **2. Int32 Block** (`int32[48]`) | `[0]=wiebeTerms`, `[1]=dtcCnt`, `[2]=mil`, `[3]=limp`, `[4]=ac`, `[5]=knock`, `[6]=ffValid`, `[7]=ffPcode`, `[8]=silParts`, `[9..14]=sockIds[0..5]`, `[15]=paused`, `[16..23]=dtcStatus[0..7]`, `[24..31]=dtcDebounce[0..7]`, `[32..39]=dtcPcode[0..7]`, `[40]=dtcMax (18)`, `[41..45]=sockIds[6..10]`, `[46]=extSilCnt (5)`, `[47]=0` |
| `272..783` | `512` | **3. Scalar Float64** (`double[64]`) | `[0..7]=rpm, map_pa, turbo_rpm, tps, inj_pulse_s, p_inj_pa, sim_time, opacity_pct`; `[8..15]=lambda, p_oil_pa, stft, t_clt_K, v_batt_V, exh_temp_K, exh_mdot_kgs, crank_tq_nm`; `[16..23]=ff_rpm..ff_time_s, rt_smoothed`; `[24..33]=extra_telem[0..9]`; `[34..39]=bore, stroke, conrod, s_tdc, e_pin, cr`; `[40..45]=sil_v[0..5]`; `[46..51]=sil_aux1[0..5]`; `[52..59]=p_rail_pa, p_boost_pa, t_head_K, throt_deg, ecu_rpm, ltft, t_block_K, t_oil_K`; `[60..63]=wall_time, ign_dwell_s, etc_duty, wg_duty` |
| `784..1935` | `1152` | **4. Per-Cyl Fixed Block** | `8x double[16]` (`cylBank, cylPin, cylZ, cylFire, runInP, runExP, cylPBar, cylTK`) + `2x int32[16]` (`cylSpark, cylInj`) |
| `1936+` | `nCyl*pStride*8` | **5a. Pose** (`double`) | Packed into `HEAPF64[OFF_POSE=0]` (`_wasm_pack_pose_f32()` converts to `HEAPF32[OFF_POSE_F32=217088]`) |
| Next | `traceDelta*16*8` | **5b. Trace Ring Delta** | Written into `1024`-slot circular ring `HEAPF64[OFF_TRACE=4096]` |
| Next | `scopeDelta*8*4` | **5c. 20 kHz Scope Delta** | `8`-ch `float32` samples written into `2048`-slot ring `HEAPF32[OFF_SCOPE=135168]` |
| Next | `audioDelta*4` | **5d. 4 kHz Audio Delta** | `float32` samples written into `4096`-sample ring `HEAPF32[OFF_AUDIO=200704]` |
| Next | `(dtcMax-8)*12` | **5e. Extended DTCs** (`8..17`) | Per slot: `{ int32 status, int32 debounce, int32 pcode }` (Workstream A expansion) |
| Tail | `80` (`extSilCnt==5`) | **5f. Extended SIL** (`6..10`) | `5 x double sensor_v` followed by `5 x double sensor_aux1` (`DataView` alignment-safe reads) |

### 13.2 Client -> Server Command Packets (`24` Bytes, Little-Endian)

Fixed struct layout: `{ uint8 op, a, b, c; uint32 u32a; double f64a, f64b; }` `[VERIFIED: src/native_ws_server.c:626-743]`:

| Opcode | Name | Payload Mapping & Server Behavior |
|---|---|---|
| `1` | `CMD_CL_INIT` | `wasm_cl_init(a=layout, b=engType, f64a>200?f64a:358.15, u32a=seed)`, resets scope & trace cursor `0`, `g_geom_seq++`, pushes immediate snapshot |
| `2` | `CMD_CL_RESET` | `wasm_cl_reset(u32a=seed)`, resets scope & trace cursor `0`, `g_geom_seq++`, pushes immediate snapshot |
| `3` | `CMD_CL_SCOPE_RESET` | `wasm_cl_scope_reset()`, syncs delta cursors |
| `4` | `CMD_CL_CONTROLS` | `wasm_cl_set_controls(a=keyRun, b=keyCrank, f64a=pedal, c&1=ac, f64b=dynoNm, (c>>1)&1=clutch)` |
| `5` | `CMD_CL_SET_1D_EULER` | `wasm_cl_set_1d_euler(a)`, pushes immediate snapshot |
| `6` | `CMD_CL_SMOKE_DEMO` | `wasm_cl_set_smoke_demo(a)` |
| `7` | `CMD_SIM_INIT` | `wasm_sim_init(a=layout, b=fuelMode, u32a=seed)`, resets legacy control shadow vars, `g_geom_seq++`, pushes snapshot |
| `8` | `CMD_SIM_CONTROLS_A` | Updates legacy `ecu=a, starter=b, pedal=f64a, brake=f64b` |
| `9` | `CMD_SIM_CONTROLS_B` | Updates legacy `visc=f64a, boost=f64b` |
| `10` | `CMD_SIM_PHYS_MODE` | `wasm_sim_set_physics_mode(a)`, pushes immediate snapshot |
| `11` | `CMD_SET_ENG_FAULT` | `wasm_set_engine_fault(u32a=faultId, f64a=value)` |
| `12` | `CMD_SET_SENS_FAULT` | `wasm_set_harness_sens_fault(a=pin, b=wireFault)` |
| `13` | `CMD_SET_ACT_FAULT` | `wasm_set_harness_act_fault(a=pin, b=wireFault)` |
| `14` | `CMD_SET_GND_CORR` | `wasm_set_harness_gnd_corroded(a)` |
| `15` | `CMD_SWAP_PINS` | `wasm_swap_harness_sens_pins(a=pinA, b=pinB)` |
| `16` | `CMD_CLEAR_DTCS` | `wasm_clear_dtcs()`, pushes immediate snapshot |
| `17` | `CMD_SIL_FAULT` | `wasm_sil_set_fault(u32a=sockId, (int)f64a=flags)` |
| `18` | `CMD_SET_PAUSED` | `g_paused = (a != 0) ? 1 : 0`, pushes immediate snapshot |
| `19` | `CMD_STEP_SINGLE` | Steps 1 tick (`wasm_cl_step_tick` in Phase 5C or `wasm_sim_step_fixed(f64a>1e-6?f64a:0.00025)` in legacy), streams `executed_steps=1` |
| `20` | `CMD_SIM_RESET` | `wasm_sim_reset(u32a=seed)`, resets legacy control shadow vars, `g_geom_seq++`, pushes immediate snapshot |

Bounds & Stale-Snapshot Fence (`web/ws_bridge.js`): validates `ab.byteLength >= 1936`, `nCyl` and `pStride` in `[1, 16]`, `poseBytes <= 4096`, `traceDelta <= 1024`, `scopeDelta <= 2048`, `audioDelta <= 4096`, total payload length `1936 + poseBytes + traceBytes + scopeBytes + audioBytes <= ab.byteLength`, increments `pendingInitAcks` across `init`/`reset` to drop pre-ack frames with stale `geomSeq`, and clears `lastCtrlSig`/`lastLegacySig` + local rings on `geomChanged` or write-index wrap `[VERIFIED: web/ws_bridge.js:100-178,348-498]`.

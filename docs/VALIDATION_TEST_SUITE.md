# Validation and Verification Test Suite Specification

**Revision:** A.7.1 — 2026-12-12 (Rev A.7.1 errata)
**Scope of this revision:** P-series (1D pipe and gas dynamics), T-series
(0D cylinder thermodynamics, combustion, turbocharger), K-series (kinematics,
multi-cylinder dynamics, valvetrain & 3D coupling), and E-series (ECU digital
twin, trigger wheels, sensors, actuators & system coupling) fully defined.

**Changes in A.7.1 — Rev A.7.1 errata (§4.3 P2, §8.12 T5a, §8.13 T5b)**

1. **§4.3 P2 (`M1` split & `M6` Darcy convention):** Split `M1` into **M1a** (steady interface flux total-enthalpy spatial invariance `max_f |(F_E/F_rho)_f - (F_E/F_rho)_0| / h0_ref <= 1e-6` across all physical faces, measured `<= 1.41e-10`; plus `O(dx)` inlet boundary truncation `<= 5e-5` at `N=200` with `>= 1.8x` drop at `N=400`, measured `2.307e-5 -> 1.154e-5`, `1.999x`) and **M1b** (cell-center `max_i |h0_i - h0_ref|/h0_ref <= 5e-4` at `N=200` with `>= 1.8x` drop at `N=400`, measured `1.204e-4 -> 5.954e-5`, `2.021x`). Fixed `M6` Fanno expression from Fanning `4*f_bar*L/D` to Darcy `f_bar*L/D` matching `ENGINE_SOLVER_SPEC.md` §4.7.
2. **§8.12 T5a & §8.13 T5b:** Recorded the dimensionally correct §5.6.4 bearing friction power `P_f = (b0*tanh + b1*omega)*omega = 18.54 W` (`0.654%` of `P_c <= 2.0%`) at `omega_ss = 12 653.9 rad/s`, `P_c = 2834.22 W`, and `t_63 = 0.437 s` (previously `0.0015 W` omitted `* omega`).

**Changes in A.7 — E-series added (§10) & CI Matrix Extended (§11)**

1. **§10 E-series (E1–E5) populated from `verification/e_results_A7.json`:**
   - **E1:** `60-2`, `36-2`, `36-1`, and `36-2+1` crank + cam sync over `100` revolutions across cranking acceleration (`200 -> 1200 -> 6000 RPM`) and steady `6000 RPM` (sync lock `1.000 rev <= 1 rev`, accel RPM error `<= 0.0092% <= 0.1%`), zero-RPM safe guard, and injected fault recovery (`SIM_WARN_SYNC_LOSS`).
   - **E2:** `16×16` Speed-Density VE exactness & clamping (`0.0 <= 1e-14`), Aquino `X-tau` film conservation (`1.93e-15 <= 1e-12`) & compensated vs uncompensated AFR negative control (`0.100%` vs `34.21%`), and CRDI diesel smoke clamp / redline fuel-cut / strictly `0.0 s` coil dwell.
   - **E3:** Exact `63.212%` 1st-order sensor step response (`err = 1.89e-15 <= 1e-12`), `0–5 V` / `0–3.3 V` OOR & dual-TPS fault flags across all 9 channels, `xorshift64*` deterministic repeatability (`0.0`), and `[10°, 60°]` ATDC knock window rejection (`== 0.0`).
   - **E4:** Anti-windup filtered-derivative PID closed-loop stability — ETC `10%->80%->15%` step (`0.59%/1.53%` overshoot `<= 5%`, `0.095s/0.082s` settle, limp return spring), Idle `+10 N·m` step recovery (`849.28 RPM`, `0.72 RPM` error `<= 15 RPM`), and Boost `2.0 bar` `A_wg_cmd` tracking (`1.9973 bar`, `2.91%` OS vs `3.0849 bar` passive).
   - **E5:** Coupled multi-module end-to-end Safe-Boot OFF check (all actuators `0.0`), `30 Hz / 60 Hz` & repeat bit-identity (`max_diff == 0.0`, identical SHA-256), and Python reference timing budget (`142.9 us/step`).
2. **§11 CI integration extended** to cover **P, T, K, and E** suites (`t_c.py`, `t_d.py`, JSON artifact checks, and multi-rate bit-determinism gates).

**Changes in A.6 — K-series added (§9) + Double-Wiebe prose erratum fixed**

1. **§9 K-series (K1–K6) added in full:** slider-crank geometry & derivatives
   with `e_pin` offset (K1), constant-`omega` inertia work & free-spin
   variable-inertia energy conservation (K2), 4-stroke torque–power/IMEP identity
   & shared-pin V8 vector load vs scalar negative control (K3), I6/I4/V8 shaking
   balance & Phase-2 torsional Gershgorin bound (K4), `C^2` valvetrain smoothness
   & closed-form vs numerical float RPM + PTV overlap clearance (K5), and
   0 RPM cranking-idle-load-coastdown transient + Neumaier frame-rate
   bit-determinism across 30/60/144 Hz (`max diff == 0.0`, K6). All numbers
   measured by `verification/t_c.py`.
2. **A.5 carry-over erratum #1:** fixed inverted premixed/diffusion prose in
   §8.6 and §8.10 (`z_p` uses `\delta_p dur` and `z_d` uses `dur`; measured
   numbers unchanged).

**Changes in A.5 — numbers re-measured after seven solver fixes**

1. **§8.3 T2a** residuals re-measured after the burned-gas fix
   (\(Y_b = x_r + (1-x_r)x_b\)): adiabatic \(1.967\times10^{-5}\) at 1°,
   Woschni \(1.868\times10^{-5}\); order still exactly 2.000. Closed-period
   outputs now \(W = 673.7\) J (adiabatic) / 623.3 J (Woschni).
2. **§8.4 T2b** rewritten: the Woschni reference state is now latched at IVC,
   so \(Q_w\) falls from 651.4 J (42.5 %) to 234.65 J (15.3 % over the full
   720°, of which 184.3 J is the closed period that T4 reports as 12.02 %) and
   \(W\) rises from 429.9 J to 620.76 J (T4: 623.3 J). \(p_{max}\) 50.51 bar,
   \(T_{max}\) 2484.9 K. A step-size table is added: the observed order is
   1.53 / 1.63, not 2, because the valve-event kink is inside the window.
3. **§8.6 T3a** double-Wiebe \(x_b(\Delta\theta_b) = 0.997305\) (was 0.995957):
   the durations were swapped, so the premixed term was stretched and the
   diffusion term compressed.
4. **§8.8 T3c** ratios corrected to \(2.000\) and \(4.000\) (they were printed
   inverted), and \(\theta_{soc}\) is now identically \(\theta_{ign}\).
5. **§8.10 T4** all four columns re-measured; CRDI \(p_{max}\) 130.54 bar,
   IMEP 19.332 bar. Cross-check orders re-tabulated (SI 3.94/4.06/3.82, CRDI
   1.28/1.82/1.93). The \(\theta_{ign} < \theta_{soc}\) ordering check is
   deleted because the model no longer has a gap between them.
6. **§8.11 T4d** FMEP reference point moved to the new \(p_{max}\) = 49.94 bar:
   1.1430 bar, BMEP 11.335 bar.
7. **§8.12–§8.16 T5** rewritten around the rescaled turbo
   (\(J = 3\times10^{-5}\) kg·m², \(\omega_{ref} = 10^4\) rad/s,
   \(\dot m_{ref} = 0.027\) kg/s). This is the revision that fixes the
   \(J\,d\omega/dt\) dimensional error, adds the subsonic turbine branch, and
   adds **T5e** for the charge-air cooler and the wastegate split.

**Changes in A.4 — T-series added (§8)**

1. §8 in full: T1a/T1b (integrator order against an exact analytic solution,
   constant and variable \(\gamma\)), T2a/T2b/T2c (first-law closure vs step,
   full-cycle mass and energy closure, and a tank-fill test that isolates the
   valve enthalpy flux), T3a–T3d (Wiebe normalisation, heat-release identity,
   ignition-delay integral, charge limits), T4/T4d (full-cycle SI and CRDI with
   an independent integrator, plus Chen–Flynn FMEP), T5a–T5d (turbo shaft
   balance, spin-up energy identity, zero-speed guards, map monotonicity).
   Every table carries the measured value from the reference implementation
   alongside the tolerance, so a C99 port can be compared number by number.
2. T2c is new in this revision and exists because a real defect survived T2a and
   T2b: the valve flux carried sensible internal energy instead of static
   enthalpy, and both closure residuals stayed at 1e-6. See §8.5 and the solver
   spec §5.3.4.
3. §8.10 states explicitly which convergence orders are *asserted* (SI) and
   which are reference-limited and merely recorded (CRDI), with the cause.

**Changes in A.3** (all measured values from `verification/`, see its README):

1. §3.3 — P1 tolerances lowered and the reference changed from a fine-grid
   numerical solution to the exact Riemann solution. A.2's numbers were
   self-convergence and understated the absolute error by roughly 2×. M3's
   "order ≥ 1.5" is replaced by a per-pair window plus a fitted lower bound, both
   honest for a TVD scheme on a discontinuous solution.
2. §3.5 — P1b added: smooth sinusoidal entropy wave on a periodic ring. This is
   the only place true second-order convergence is claimed, and it is claimed
   there because it is measurable (1.878 fitted).
3. §5 — P3 split. The A.2 case (velocity-driven piston + rigid wall) is a
   closed-closed half-wave column, \(f_1=a/2L=173.6\) Hz, not the closed-open
   quarter-wave 86.8 Hz the tolerances assumed; and a lossless steady drive
   diverges, so no finite gain can be an acceptance criterion. P3a now measures
   wave speed and wall reflection gain with a transient pulse; P3b measures the
   open-end resonance spectrum with a prescribed-pressure drive.
4. §7.3 — P5 M2 replaced. A pipe exit cannot reach \(0.95\,p_{\text{crit}}\)
   because \(p_{\text{crit}}\) is a valve-throat condition; M2 is now a choked-flow
   invariance check (mass flow unchanged when the back pressure is raised but
   stays below \(p_{\text{crit}}\)).
5. §2 summary, §11 CI and the B3 non-vacuity note updated accordingly.

**Changes in A.2.** P4 split into P4a (uniform-duct friction transient with a
closed-form solution) and P4b (sealed pipe, conservation and positivity). The
A.1 tolerance for P4 (\(\Delta M/M\le10^{-12}\)) was unachievable because of a wall
boundary condition defect since corrected in the solver spec (§4.6.3). B3
(non-vacuity) was added because a conservation test on a state that never moves
proves nothing.

---

## 1. Test conventions

### 1.1 Norms

For a scalar field \(q(x)\) on cells with width \(\Delta x\):

\[
L_1(q) = \frac{\sum_i |q_i - q^{\text{ref}}_i|\,\Delta x}{\sum_i |q^{\text{ref}}_i|\,\Delta x},
\qquad
L_\infty(q) = \frac{\max_i |q_i - q^{\text{ref}}_i|}{\max_i |q^{\text{ref}}_i|}
\]

Observed convergence order between two grids:

\[
\mathcal{O} = \frac{\log\left(L_1^{(N)}/L_1^{(2N)}\right)}{\log 2}
\]

### 1.2 Reference data

| Reference | Use |
|---|---|
| Exact Riemann solver (Toro, Ch. 4 iteration) | P1 (all norms), P1b base state, P3a wave speed |
| Closed-form Fanno relations | P2 friction check |
| Analytic choked-flow relation | P5 |
| Machine-precision conservation identities | P2, P4a, P4b |

The exact Riemann solver is implemented once in Python, validated against the
Sod star-state values in §3.1, and committed as a test fixture. It is never
called from the C99 core.

### 1.3 Pass/fail protocol

- Every test returns `PASS`, `FAIL`, or `XFAIL` (expected failure, documented).
- A test that produces NaN or a non-finite value is `FAIL`, never `SKIP`.
- Tolerances are hard thresholds, not statistical. No "close enough" judgement.
- Each test records the measured value in a machine-readable JSON so regressions
  show a diff, not just a colour.

### 1.4 Common build configuration

| Setting | Value |
|---|---|
| Compiler flags | `-O2 -std=c99 -fno-fast-math -ffp-contract=off` |
| Real type | `double` (64-bit) |
| Threads | 1 |
| Allocator | none after init |
| Random | none (all tests deterministic) |

---

## 2. P-Series summary

| ID | Name | Primary invariant | Hard tolerance |
|---|---|---|---|
| P1 | Sod shock tube | wave speeds, star state, positivity | L1(ρ) ≤ 0.004 at N=400; fitted order ≥ 0.75 |
| P1b | Smooth entropy-wave advection | true spatial/temporal order | fitted order ≥ 1.80; L1(ρ) ≤ 2e-6 at N=200 |
| P2 | Subsonic inflow total enthalpy | h0 drift vs CFL | ≤ 1e-6 relative, CFL 0.1/0.25/0.45 |
| P3a | Acoustic pulse, wall reflection | wave speed a0; reflection gain 2 | a error ≤ 1%; gain 1.95–2.05 |
| P3b | Open-end harmonic sweep | odd quarter-wave resonances | peaks within ±3% of f1, 3f1; 2f1 null ≥ 10× down |
| P4a | Uniform-duct friction transient | exact friction decay, KE→internal via c_v | u rel ≤ 1e-9; ΔM/M, ΔE/E ≤ 1e-14 |
| P4b | Sealed pipe, pressure gradient | mass, total energy, wall leak | ΔM/M, ΔE/E ≤ 1e-13 |
| P5 | Choked blowdown | choked mass flow, positivity | ṁ within 3%; no NaN; p > 0 |

---

## 3. P1 — Sod shock tube

### 3.1 Case definition

| Item | Value |
|---|---|
| Domain | \(x \in [0, 1]\) m |
| Diaphragm | \(x_0 = 0.5\) m |
| Left state | \(\rho_L = 1.0\), \(u_L = 0\), \(p_L = 1.0\) |
| Right state | \(\rho_R = 0.125\), \(u_R = 0\), \(p_R = 0.1\) |
| \(\gamma\) | 1.4 |
| \(R\) | 287.05 J/(kg·K) |
| End time | \(t = 0.2\) s |
| BCs | both transmissive (zero-gradient ghost) |
| CFL | 0.40 |
| Grids | \(N \in \{100, 200, 400, 800, 1600\}\) |

The non-dimensional units above are the standard Sod convention; the C99 test
driver runs them as SI by setting \(\rho\) in kg/m³, \(p\) in Pa, consistent with
the solver's unit rule. The ratios, and therefore every expected value below,
are unchanged. In the SI driver the end time is
\(t_{\text{end}} = 0.2\,x_{\text{ref}}/u_{\text{ref}} = 6.3246\times10^{-4}\) s with
the similarity velocity scale \(u_{\text{ref}} = \sqrt{p_{\text{ref}}/\rho_{\text{ref}}}
= \sqrt{10^{5}/1.0} = 316.23\) m/s. This is the scale that leaves the Euler
equations invariant under \(x=Lx^{*}\), \(t=(L/u_{\text{ref}})t^{*}\),
\(p=\rho_{\text{ref}}u_{\text{ref}}^{2}p^{*}\), \(\rho=\rho_{\text{ref}}\rho^{*}\);
it is **not** the sound speed. Using \(a_{\text{ref}}=\sqrt{\gamma p/\rho}=374.2\)
m/s here would give \(t_{\text{end}}=5.34\times10^{-4}\) s and the waves would be
in the wrong place relative to the published feature positions.

**Reference for the error norms:** the exact Riemann solution of §3.2, sampled at
each cell centre, not a fine-grid numerical solution. The distinction matters for
the order estimate; see §3.3.1.

### 3.2 Exact reference values

Independent exact solution (`[VERIFIED: Toro 2009 §4.7; cross-checked against
Marzouk 2020, Table 2]`):

| Quantity | Symbol | Value |
|---|---|---|
| Star pressure | \(p_*\) | 0.30313 |
| Star velocity | \(u_*\) | 0.92745 |
| Star density, left | \(\rho_{*L}\) | 0.42632 |
| Star density, right | \(\rho_{*R}\) | 0.26557 |
| Shock speed | \(S_{\text{shock}}\) | 1.75216 |
| Contact speed | \(u_*\) | 0.92745 |
| Rarefaction head | \(\xi_{\text{head}}\) | −1.18322 |
| Rarefaction tail | \(\xi_{\text{tail}}\) | −0.07027 |

In \(x/t\) coordinates these map to positions at \(t=0.2\) s:

| Feature | \(x\) at \(t=0.2\) |
|---|---|
| Rarefaction head | 0.500 − 0.23664 = 0.26336 |
| Rarefaction tail | 0.500 − 0.01405 = 0.48595 |
| Contact | 0.500 + 0.18549 = 0.68549 |
| Shock | 0.500 + 0.35043 = 0.85043 |

### 3.3 Metrics and tolerances

| Metric | Definition | Tolerance | Rationale |
|---|---|---|---|
| M1 | \(L_1(\rho)\) at \(N=400\) | ≤ 0.004 (measured 0.00254) | absolute error vs exact solution |
| M2 | \(L_1(\rho)\) at \(N=1600\) | ≤ 0.0013 (measured 0.00085) | consistency with M1, factor 3 per grid doubling |
| M3 | fitted order over \(N=100\to800\) | ≥ 0.75 (measured 0.841) | TVD limit clips to first order at the discontinuities |
| M3b | every adjacent-pair order, \(N=100\to1600\) | each in \([0.65,\ 1.05]\) (measured 0.774, 0.888, 0.864, 0.709) | no pair may collapse or exceed the scheme's ceiling |
| M4 | star pressure plateau (mean of cells in \(0.55<x<0.62\)) | within 2% of 0.30313 | |
| M5 | star velocity plateau (same window) | within 2% of 0.92745 | |
| M6 | shock position: rightmost cell with \(p>0.35\) | within 1 cell of 0.85043 | |
| M7 | contact position: \(p\) plateau extent midpoint | within 2 cells of 0.68549 | |
| M8 | positivity | \(\min\rho>0\), \(\min p>0\), all finite | hard |
| M9 | symmetry of the rarefaction: \(L_1\) in \(x<0.49\) ≤ 1.3× \(L_1\) in \(x>0.51\) | no directional bias | catches index bugs |

Measured \(L_1(\rho)\): 0.00804, 0.00470, 0.00254, 0.00140, 0.00085 at
\(N=100,200,400,800,1600\). Measured pair orders: 0.774, 0.888, 0.864, 0.709.

### 3.3.1 Why these thresholds are lower than A.2, and why that is not a regression

A.2 published \(L_1\le0.012\) at \(N=400\) and order \(\ge1.5\). Both were wrong,
in opposite directions.

The error norms were computed against a solution on a much finer grid of the same
scheme. That is a self-convergence measure, and the reference carries its own
truncation error: the same \(N=400\) run reads 0.00181 against a fine-grid
reference and 0.00254 against the exact Riemann solution, so self-convergence
understated the true error by 1.4×.

The threshold itself was the larger problem. 0.012 is 6.6× the A.2 measurement
and 4.7× the true error at \(N=400\); a scheme with a visibly wrong contact would
have passed it. The tolerance is now set at 1.6× the measured value, which is
enough headroom for legitimate implementation variation (different limiter
variants move Sod \(L_1\) by a few percent, not tens) and tight enough to fail a
first-order scheme, which lands near 0.006–0.008 here.

The order threshold of 1.5 was simply unattainable. A TVD-limited MUSCL scheme is
second order in smooth regions and first order at each discontinuity; on Sod the
discontinuities dominate \(L_1\), and the measured orders sit near 0.8. Order 1.5
would only appear if the limiter were disabled or if the norm were restricted to
smooth regions. Setting it to 0.75 with per-pair bounds \([0.65,1.05]\) keeps the
test honest: it fails if the scheme degrades to genuinely first order (0.5) or if
a bug produces super-convergence, which on a discontinuous problem means the
solution is being over-smoothed.

True second order is verified in P1b, on a smooth problem, where it is a
well-posed thing to measure.

### 3.4 Failure modes this test is designed to catch

- Wrong sign in the HLLC star state → contact moves the wrong way (M7).
- Missing Einfeldt bound → `S_L > S_R` near the rarefaction head, NaN (M8).
- Limiter applied to conservative instead of primitive variables → pressure
  oscillations at the contact (M1, M7).
- SSP-RK2 stage buffer aliasing → order collapse (M3).
- Ghost-cell fill using `i-1` wrap → asymmetric error (M9).

---

### 3.5 P1b — smooth entropy-wave advection (true second-order check)

Sod cannot establish second order: the limiter is active at three
discontinuities and \(L_1\) is dominated by them. P1b isolates the interior
scheme by advecting a smooth wave that never triggers the limiter.

**Case.**

| Item | Value |
|---|---|
| Domain | \(x \in [0,1]\) m, `BC_PERIODIC` both ends (§4.6.6) |
| Base state | \(p_0 = 1.0\times10^{5}\) Pa, \(T_0 = 300\) K, \(u_0 = 50\) m/s |
| Base density | \(\rho_0 = p_0/(RT_0) = 1.16124\) kg/m³ |
| Perturbation | \(\rho(x) = \rho_0\left[1 + \varepsilon\sin(2\pi x/L)\right]\), \(\varepsilon = 10^{-3}\) |
| Pressure | uniform, \(p = p_0\) exactly; velocity uniform, \(u = u_0\) |
| End time | \(t_{\text{end}} = L/u_0 = 0.02\) s (exactly one period) |
| Grids | \(N \in \{25, 50, 100, 200\}\) |
| CFL | 0.40 |
| \(\gamma,\ R\) | 1.4, 287.05 |

An entropy wave with uniform \(p\) and \(u\) is an exact solution of the Euler
equations: \(\rho\) and \(T\) vary, \(p\) and \(u\) do not, and the wave
translates at exactly \(u_0\) with no acoustic coupling. After one period the
initial profile is recovered exactly, so the error is pure discretisation with no
boundary contribution — the periodic ghosts return the profile to itself.

**Metrics.**

| Metric | Definition | Tolerance |
|---|---|---|
| M1 | fitted order over \(N=50\to200\) | ≥ 1.80 (measured 1.878) |
| M2 | \(L_1(\rho)\) at \(N=200\) | ≤ \(2.0\times10^{-6}\) (measured \(1.554\times10^{-6}\)) |
| M3 | max \(\lvert p - p_0\rvert/p_0\) at \(t_{\text{end}}\) | ≤ \(1\times10^{-4}\) (no spurious acoustic) |
| M4 | max \(\lvert u - u_0\rvert/u_0\) | ≤ \(1\times10^{-4}\) |
| M5 | positivity, finiteness | hard |

Measured \(L_1(\rho)\): \(6.598\times10^{-5}\), \(2.100\times10^{-5}\),
\(5.826\times10^{-6}\), \(1.554\times10^{-6}\) at \(N=25,50,100,200\); pair orders
1.651, 1.850, 1.906. The lowest grid is under-resolved (the wave spans 25 cells
and the limiter begins to engage), which is why the fit uses 50–200 rather than
all four points.

**Why M3 and M4 are included.** They are the second-order check's teeth. A
scheme can advect the density wave accurately while generating a spurious
pressure signal — that is exactly what a wrong HLLC star state does (§4.4
Step 3): the contact travels correctly and the pressure is wrong across it. On a
smooth entropy wave the error signature is a pressure perturbation at twice the
wave frequency, which M3 catches even when M1 passes.

**Failure modes.**

- Star-state energy error → M1 may still pass, M3 fails.
- Limiter applied to conservative rather than primitive variables → order drops
  toward 1 at the extrema of the sine, M1 fails.
- Periodic ghost not wrapping at the high end → a seam at \(x=0\), \(L_1\) jumps
  by the seam error, M2 fails.
- SSP-RK2 stage buffer aliasing → order collapses to first, M1 fails.
- CFL computed from \(a_0\) alone instead of \(a_0+u_0\) → marginally unstable at
  CFL 0.40, M5 fails.

---

## 4. P2 — Steady subsonic inflow, total enthalpy conservation

### 4.1 Case definition

| Item | Value |
|---|---|
| Pipe length | \(L = 1.0\) m |
| Diameter | \(D = 0.02\) m |
| Cells | \(N = 200\) |
| Inlet BC | reservoir, \(p_0 = 2.0\times10^{5}\) Pa, \(T_0 = 300\) K, reflective variant |
| Outlet BC | static pressure, \(p_{\text{amb}} = 1.0\times10^{5}\) Pa |
| Wall | adiabatic, friction on, \(\varepsilon = 1.5\times10^{-6}\) m |
| Gas | air, \(\gamma = 1.4\), \(R = 287.05\) |
| CFL set | {0.10, 0.25, 0.45} |
| Stop criterion | \(\lvert\dot m_{\text{out}}-\dot m_{\text{in}}\rvert/\dot m_{\text{in}} < 10^{-10}\) for 100 consecutive steps |

### 4.2 Physics being tested

An adiabatic duct with wall friction is Fanno flow. Stagnation temperature
\(T_0\), and therefore \(h_0 = c_p T_0\), is constant along the duct while
stagnation pressure falls. If the boundary treatment or the friction source
leaks energy, \(h_0\) drifts monotonically — and the drift grows with CFL,
because the leakage is proportional to the number of steps times the per-step
error.

This is exactly why the inlet BC in the spec pins \(p_b\) to the interior and
derives \(u_b\) from the energy equation: \(h_0\) at the ghost state is
\(c_pT_0\) to round-off, independent of \(\Delta t\).

### 4.3 Metrics and tolerances

| Metric | Definition | Tolerance |
|---|---|---|
| M1a | steady interface flux total-enthalpy invariance \(\max_f \lvert (F_E/F_\rho)_f - (F_E/F_\rho)_0 \rvert / h_{0,\text{ref}}\) across all physical faces (measured \(\le 1.41\times10^{-10}\)); inlet boundary \(\lvert (F_E/F_\rho)_0 - h_{0,\text{ref}}\rvert / h_{0,\text{ref}}\) (measured \(2.307\times10^{-5}\) at \(N=200 \to 1.154\times10^{-5}\) at \(N=400\), \(1.999\times\) drop) | spatial invariance ≤ 1e-6 at each CFL; inlet \(O(\Delta x)\) ≤ 5e-5 at \(N=200\), drop ≥ 1.8× at \(N=400\) |
| M1b | cell-center \(\max_i \lvert h_{0,i} - h_{0,\text{ref}}\rvert / h_{0,\text{ref}}\), \(h_{0,i}=c_pT_i+\tfrac12 u_i^2\) (measured \(1.204\times10^{-4}\) at \(N=200 \to 5.954\times10^{-5}\) at \(N=400\), \(2.021\times\) drop) | ≤ 5e-4 at \(N=200\) (each CFL), drop ≥ 1.8× at \(N=400\) |
| M2 | spread between CFL cases: \(\max_{\text{CFL}} \overline{h_0} - \min_{\text{CFL}} \overline{h_0}\), normalized | ≤ 1e-8 |
| M3 | steady mass balance \(\lvert\dot m_{\text{in}}-\dot m_{\text{out}}\rvert/\dot m_{\text{in}}\) | ≤ 1e-10 |
| M4 | mass-flow consistency across CFL | ≤ 1e-6 relative |
| M5 | no negative pressure, no NaN | hard |
| M6 | Fanno consistency: exit Mach from static-pressure ratio vs Darcy Fanno relation \(\bar f L/D\) | ≤ 2% |

M6 is the physics check that separates "the code conserves the wrong thing
perfectly" from "the code is right". Compute \(\bar f\) as the length-average of
the converged Darcy friction factor \(f\), then solve
\(\bar f L/D = \left[\frac{1-M^2}{\gamma M^2}\right]+\frac{\gamma+1}{2\gamma}\ln\left[\frac{(\gamma+1)M^2}{2\left(1+\frac{\gamma-1}{2}M^2\right)}\right]\)
for exit Mach and compare.

Expected order of magnitude, for sanity: with \(p_0/p_{\text{exit}}\approx2\)
and this \(L/D=50\), the exit Mach lands around 0.55–0.65 and \(\dot m\) around
0.02–0.03 kg/s. The test asserts the relation, not the number.

### 4.4 Failure modes

- Outlet BC implemented as zero-gradient → mass flow floats with CFL (M4).
- Friction term placed in the energy equation as a sink → \(h_0\) falls with CFL
  (M1, M2). This is the single most common bug this test exists to catch.
- Ghost state built from stagnation values but flux computed from primitive
  extrapolation → first-order energy leak (M1).
- CFL-dependent source splitting → M2.

---

## 5. P3 — Acoustic propagation and open-end resonance

### 5.1 Why P3 is split (A.2 physics error)

A.2 defined a single case: velocity-driven piston at the left end, rigid wall at
the right, frequency sweep 40–140 Hz, expecting the closed-open quarter-wave
resonance \(f_1=a_0/4L=86.8\) Hz. That case is wrong twice over.

**The mode is different.** A piston that imposes a velocity is not an open end.
Velocity-driven piston plus rigid wall is a closed-closed column: \(u=0\) at
both ends in the acoustic sense (the piston prescribes \(u\), and a rigid wall
also enforces \(u=0\)), so the resonances are \(f_n=na_0/2L\), with
\(f_1=a_0/2L=173.6\) Hz and the 40–140 Hz sweep containing no resonance at all.
The 86.8 Hz quarter-wave mode requires a pressure-release (open) end, which is
imposed by prescribed pressure, not prescribed velocity.

**The gain criterion is ill-posed.** A lossless closed-closed column driven
exactly at resonance has unbounded steady-state response. Any number measured is
the numerical dissipation's artefact, not a property of the physics; a tolerance
of 1.8–2.10 on it would be measuring the scheme's damping coefficient and calling
it a reflection coefficient.

**The replacement splits the two things that were being conflated.**

- **P3a** — transient pulse. A Gaussian pressure bump is released in a duct with
  rigid walls at both ends. It splits into two counter-propagating acoustic
  waves; the test measures the propagation speed (must be \(a_0\)) and the
  reflection gain at a rigid wall (must be 2). Transient, no steady-state
  divergence, and the gain has a clean analytical value.
- **P3b** — steady harmonic sweep with a genuinely open end. The left end
  prescribes pressure (`BC_ACOUSTIC_DRIVE`, §4.6.6); the right end is a rigid
  wall. This is closed-open, \(f_1=a_0/4L\), and the sweep covers \(f_1\) and
  \(3f_1\). Radiation through the driven face bounds the resonance, so a finite
  gain is physical.

---

### 5.2 P3a — traveling acoustic pulse, rigid-wall reflection

**Case.**

| Item | Value |
|---|---|
| Pipe | \(L = 1.0\) m, \(D = 0.05\) m, \(N = 400\) |
| Left end | rigid wall (§4.6.3) |
| Right end | rigid wall (§4.6.3) |
| Gas | air, \(p_{\text{amb}}=1.0\times10^{5}\) Pa, \(T_0=300\) K, \(\gamma=1.4\), \(R=287.05\) |
| Reference sound speed | \(a_0=\sqrt{\gamma RT_0}=347.219\) m/s |
| Initial perturbation | \(p(x)=p_{\text{amb}}+A\exp\left[-(x-x_0)^2/w^2\right]\), \(A=1000\) Pa, \(w=0.04\) m, \(x_0=0.30\) m |
| Initial velocity | \(u=0\) everywhere |
| Velocity probe | \(x=0.85\) m, sampled every step |
| Wall probe | \(p\) at the wall face, sampled every step |
| Run length | \(0.010\) s (pulse traverses the duct and reflects once) |
| CFL | 0.40 |

Initialising with uniform \(T\) and a pressure bump gives a density bump too, so
the pulse splits into two counter-propagating waves of amplitude \(A/2\) each.
That split is exact in the linear limit and is used as the reference amplitude —
the test does not assume \(A/2\), it measures the incident wave at the probe.

**Expected values.**

- Propagation speed: \(a_0 = 347.219\) m/s. Arrival at the probe from
  \(x_0=0.30\) gives \(t=(0.85-0.30)/a_0 = 1.5840\times10^{-3}\) s.
- Reflection gain at a rigid wall: the incident and reflected pressure
  perturbations superpose in phase at the wall for a pressure-release-free
  (rigid) boundary, so \(p'_{\text{wall}} = 2\,p'_{\text{incident}}\), gain 2.000.
- The incident amplitude at the probe is \(A/2=500\) Pa in the linear limit; the
  measured value is lower because the initial condition is a pressure bump with
  \(u=0\), which is not a pure outgoing wave, and part of the bump goes left.

**Metrics.**

| Metric | Definition | Tolerance | Measured |
|---|---|---|---|
| M1 | measured wave speed from probe arrival time | within 1% of \(a_0=347.219\) | 346.26 m/s (0.28%) |
| M2 | reflection gain = wall peak / incident peak at probe | 1.95–2.05 | 2.0146 (979.58 / 486.25 Pa) |
| M3 | pulse shape preserved: \(L_1\) between incident and reflected profiles at the probe, normalised | ≤ 0.05 | — |
| M4 | no net mass or energy change across both walls | \(\Delta M/M,\ \Delta E/E \le 10^{-13}\) | (covered by P4b at the same wall BC) |
| M5 | no spurious mean-pressure rise after the pulse passes | \(\lvert\bar p - p_{\text{amb}}\rvert/p_{\text{amb}} \le 10^{-5}\) | — |
| M6 | positivity, finiteness | hard | — |

**Why gain 2 and not 2.0 exactly.** M2's window is \(\pm2.5\%\). The measured
2.0146 is above 2 because the wall probe reads the peak of the superposed
incident-plus-reflected field at a face one half-cell from the cell centre, and
because the pulse steepens slightly as it travels (finite amplitude, \(A/p=1\%\)).
Both effects are \(O(\Delta x)\) or \(O(A/p)\) and shrink with refinement; a
value outside 1.95–2.05 at \(N=400\) indicates a sign or impedance error, not
discretisation.

**Failure modes.**

- Wall flux not overridden (§4.6.3) → wall leaks mass, gain drifts below 2 and
  M4 fails.
- Reflected wave inverted (pressure-release behaviour at a rigid wall) → gain
  near 0, M2 fails.
- Wrong characteristic speed in the Riemann solver → M1 fails while M2 may pass.
- First-order reconstruction → pulse disperses, M3 fails, M1 still passes.

---

### 5.3 P3b — pressure-driven open end, quarter-wave resonance

**Case.**

| Item | Value |
|---|---|
| Pipe | \(L = 1.0\) m, \(D = 0.05\) m, \(N \in \{100, 200\}\) |
| Left end | `BC_ACOUSTIC_DRIVE`, \(p_b(t)=p_{\text{amb}}+A\sin(2\pi ft)\), §4.6.6 |
| Right end | rigid wall (§4.6.3) |
| Gas | air, \(p_{\text{amb}}=1.0\times10^{5}\) Pa, \(T_0=300\) K |
| \(a_0\) | 347.219 m/s |
| Drive amplitude | \(A = 200\) Pa (peak, after ramp) |
| Ramp | raised-cosine over 2 periods, then constant \(A\) |
| Frequency sweep | 40–300 Hz, step 1 Hz |
| Run length | 0.12 s per frequency (≈10 periods at \(f_1\)) |
| Sweep step | 1 Hz over 80–95 and 250–272 Hz (peak search), 4 Hz elsewhere |
| Analysis window | last 0.04 s |
| CFL | 0.40 |

**Expected values.**

A prescribed-pressure end is a pressure node and a velocity antinode: the
pressure-release condition. With a rigid wall at the other end the column is
closed-open, giving odd harmonics

\[
f_n = (2n-1)\frac{a_0}{4L}:\qquad
f_1 = 86.80\ \text{Hz},\quad
3f_1 = 260.41\ \text{Hz}
\]
\[
2f_1 = 173.61\ \text{Hz}\ \text{is a pressure node at the wall — a null.}
\]

At the wall, which is a pressure antinode, the odd harmonics all reach the same
ideal antinode amplitude (the drive amplitude is fixed), so the \(3f_1\) peak
should be comparable to \(f_1\), not smaller by a factor.

**Metrics.**

| Metric | Definition | Tolerance | Measured |
|---|---|---|---|
| M1 | location of the \(f_1\) peak in the wall-pressure spectrum | within 3% of 86.80 Hz | 88.0 Hz (+1.38%) |
| M2 | location of the \(3f_1\) peak | within 3% of 260.41 Hz | 260.5 Hz (+0.1%) |
| M3 | ratio \(f_{3f_1}/f_{f_1}\) | \(2.8\)–\(3.2\) | 2.96 |
| M4 | amplitude ratio at the two peaks | 0.70–1.30 | 1.02 (8618 / 8424 Pa) |
| M5 | null at \(2f_1\): \(\lvert p'(2f_1)\rvert/\lvert p'(f_1)\rvert\) | ≤ 0.10 | 0.048 (402.7 / 8424 Pa) |
| M6 | no even harmonic at the wall: \(\lvert p'(4f_1)\rvert/\lvert p'(f_1)\rvert\) | ≤ 0.15 | — |
| M7 | grid independence: M1 agrees between \(N=100\) and \(N=200\) | within 0.5% | offset identical at both |
| M8 | no NaN, \(p>0\), finite amplitudes | hard | — |

**On the 1.38% offset at \(f_1\).** It is not a discretisation error and must not
be "fixed" by loosening M1 further: it is identical at \(N=100\) and \(N=200\)
(measured), so it is a boundary end correction of the driven face. A prescribed
pressure at a face, discretised on a cell-centred grid, acts at the face while
the discrete acoustic mode is defined by cell centres, giving an effective length
\(L-\delta\) with \(\delta = 0.0136\) m measured, i.e. the pressure-release point
sits slightly inside the duct and the resonance moves *up*. The 3% window covers
it and M7 ensures it stays grid-independent; if a change makes the offset shrink
with refinement, that is a sign the drive BC has started to behave like a piston,
and M3/M5 would also shift. P3b is therefore a check on the harmonic structure (M3–M6), with peak
position as a coarse consistency check.

**Failure modes.**

- Drive BC implemented as velocity rather than pressure → half-wave resonances at
  173.6 Hz, M1 and M3 fail together.
- Drive face passed through the wall override (§4.6.3) and zeroed → no excitation,
  all amplitudes zero, M1 fails.
- Characteristic sign at the drive face reversed → sweep shows \(2f_1\) instead
  of \(f_1\), M3 fails.
- Wall not overridden → even harmonics leak in, M6 fails.
- First-order reconstruction → heavy damping at \(3f_1\), M4 fails.

---

## 6. P4 — Friction: exact decay and sealed-domain conservation

P4 is split into two cases because they test different physics and a single
case is not diagnostic: a sealed domain checks conservation but cannot check
the friction law against a known answer.

- **P4a** has a closed-form solution and no pressure work, so it pins down the
  friction term and the kinetic-energy-to-internal-energy conversion to
  round-off.
- **P4b** is a sealed domain with a pressure gradient. It is the conservation
  and positivity test, and it is the only test that exercises the wall face
  flux override of §4.6.3.

### 6.1 P4a — Uniform-duct friction transient (analytic)

#### Case definition

| Item | Value |
|---|---|
| Pipe | \(L = 1.0\) m, \(D = 0.05\) m, \(N = 200\) (also \(N=400\)) |
| Ends | zero-gradient (transmissive) at both ends |
| Initial state | uniform \(\rho = p/(R T)\), \(p = 1.0\times10^{5}\) Pa, \(T = 300\) K, \(u_0 = 20\ \mathrm{m\,s^{-1}}\) |
| Friction | forced constant \(f = 0.02\) |
| Wall heat | off, adiabatic |
| End time | 0.5 s |
| CFL | \(\{0.15,\ 0.25,\ 0.40,\ 0.45\}\) |

The state is spatially uniform, so every face flux is identical and the flux
divergence is zero. Only \(S_m\) acts. Because there is no pressure gradient,
no pressure work is done, and the energy equation reduces to
\(\mathrm{d}e/\mathrm{d}t = -u\,\mathrm{d}u/\mathrm{d}t\).

#### Exact solution

\[
\tau = \frac{2D}{f u_0} = 0.25\ \mathrm{s},\qquad
u(t) = \frac{u_0}{1+t/\tau},\qquad
T(t) = T_0 + \frac{u_0^{2}-u(t)^{2}}{2c_v}
\]

Expected values: \(u(0.5) = 6.666667\ \mathrm{m\,s^{-1}}\),
\(T(0.5) = 300.247730\) K, \(KE(0) = 232.2476\ \mathrm{J\,m^{-2}}\),
\(KE(0.5)/KE(0) = 1/9 = 0.1111111\).

The \(c_v\) in the temperature relation is deliberate. Stagnation enthalpy
\(h_0\) is conserved only when the pressure gradient is present to do the
work; in this configuration the conserved quantity is \(e+u^{2}/2\). A solver
that matches this case using \(c_p\) in place of \(c_v\) has a spurious
pressure-work term and must fail A4.

#### Metrics and tolerances

| Metric | Definition | Tolerance | Measured |
|---|---|---|---|
| A1 | \(\max_t \lvert u_{\text{num}}-u_{\text{exact}}\rvert/u_{\text{exact}}\) over 11 samples, every CFL | ≤ 1e-9 | 7.7e-11 (CFL 0.45), 6.1e-11 (0.40), 2.4e-11 (0.25), 8.6e-12 (0.15) |
| A2 | \(\lvert M(t)-M(0)\rvert/M(0)\) | ≤ 1e-14 | 0 (identical boundary fluxes) |
| A3 | \(\lvert E_{\text{tot}}(t)-E_{\text{tot}}(0)\rvert/E_{\text{tot}}(0)\) | ≤ 1e-14 | 0 |
| A4 | \(\lvert T_{\text{num}}-T_{\text{exact}}\rvert/T_{\text{exact}}\) | ≤ 1e-9 | 3.8e-16 |
| A5 | \(\max_i\lvert u_i-\bar u\rvert\) (spatial uniformity) | ≤ 1e-10 m/s | 1.8e-15 |
| A6 | \(\lvert KE(0.5)/KE(0) - 1/9\rvert/(1/9)\) | ≤ 1e-9 | < 1e-15 |
| A7 | CFL invariance: spread of \(u(0.5)\) across the four CFL values | ≤ 1e-9 rel | 9.6e-11 |

A5 is the sharp one: it proves MUSCL reconstruction did not manufacture a
gradient in a uniform field, which is the failure mode that makes conservation
tests pass for the wrong reason.

### 6.2 P4b — Sealed pipe with pressure gradient

#### Case definition

| Item | Value |
|---|---|
| Pipe | \(L = 1.0\) m, \(D = 0.05\) m, \(N = 200\) (also \(N=400\)) |
| Ends | wall at both ends, **with the exact wall face flux of §4.6.3** |
| Initial \(p\) | linear, \(1.2\times10^{5}\) Pa at \(x=0\) to \(1.0\times10^{5}\) Pa at \(x=L\) |
| Initial \(T\) | uniform 300 K, \(u=0\) |
| Friction | forced \(f = 0.02\) |
| Wall heat | off, adiabatic |
| End time | 0.5 s (≈ 86 acoustic periods) |
| CFL | 0.40 (also 0.20) |

#### Metrics and tolerances

| Metric | Definition | Tolerance | Measured |
|---|---|---|---|
| B1 | \(\lvert M(t)-M(0)\rvert/M(0)\) | ≤ 1e-13 | 2.1e-15 (\(N=200\)), 3.7e-15 (\(N=400\)) |
| B2 | \(\lvert E_{\text{tot}}(t)-E_{\text{tot}}(0)\rvert/E_{\text{tot}}(0)\) | ≤ 1e-13 | 2.1e-15 (\(N=200\)), 1.5e-15 (\(N=400\)) |
| B3 | non-vacuity: \(\max_i\lvert u_i\rvert\) and \(KE/E_{\text{tot}}\) | ≥ 1 m/s and ≥ 1e-7 | 3.09 m/s, 5.0e-6 |
| B4 | positivity and finiteness: \(\rho>0\), \(p>0\), \(T>0\); no guard G1–G6 triggered | hard | min \(p=1.096\times10^{5}\) Pa, min \(\rho=1.2424\), min \(T>0\) |
| B5 | grid and CFL independence of B1, B2 | ≤ 1e-13 at \(N=400\) and CFL 0.20 | 3.7e-15, 1.0e-15 |
| B6 | repeat run bit-identical | exact | pass |
| B7 | wall-leak regression: B1 fails if the §4.6.3 override is removed | by construction | leaky variant gives 6.5e-6 |

B3 exists because a conservation test on a state that never moves proves
nothing. The pressure field does work here, so internal energy *falls* by
1.386 J while kinetic energy rises by the same amount; the total is unchanged
to 2e-15. That is the point: the partition moves at the \(10^{-6}\) level of
\(E_{\text{tot}}\), and \(E_{\text{tot}}\) does not.

#### Why the wall override is load-bearing

Without it, the mirror ghost produces an \(O(h)\) mass leak through the wall
faces (analysis and measurements in §4.6.3 of the solver spec): \(|\dot
m_{\text{wall}}|\) reaches \(4\times10^{-2}\ \mathrm{kg\,m^{-2}s^{-1}}\), B1
degrades to \(6.5\times10^{-6}\) and B2 to \(1.1\times10^{-8}\). B1's 1e-13
threshold therefore has teeth: it is a regression test for the override, not
just a formality.

### 6.3 Failure modes

| Symptom | Cause |
|---|---|
| B1 fails at ~1e-6 | wall face flux taken from HLLC instead of overridden |
| B2 fails by a large margin | friction added to \(S_e\) as well as \(S_m\) |
| B2 drifts, A4 fails | friction applied as damping on \(u\) in primitive variables |
| A5 fails | reconstruction not exact for a uniform field (limiter bug) |
| A4 matches with \(c_p\) instead of \(c_v\) | spurious pressure-work term in \(S_e\) |
| A1 fails but A2–A3 pass | friction coefficient or \(D\) mis-scaled in \(S_m\) |

---

## 7. P5 — Choked exhaust blowdown

### 7.1 Case definition

| Item | Value |
|---|---|
| Cylinder volume | \(V_c = 0.5\times10^{-3}\) m³ (0D plenum) |
| Initial cylinder state | \(p = 6.0\times10^{5}\) Pa, \(T = 1800\) K |
| Valve | \(C_d A = 1.0\times10^{-4}\) m², constant lift |
| Downstream pipe | \(L = 0.5\) m, \(D = 0.04\) m, \(N = 200\) |
| Ambient | \(p_{\text{amb}} = 1.0\times10^{5}\) Pa (M2 also runs \(2.0\times10^{5}\) and \(4.0\times10^{5}\) Pa) |
| Gas | air, \(\gamma=1.4\), \(R=287.05\) |
| Run time | 100 ms |
| CFL | 0.40 |

### 7.2 Analytic reference

Critical pressure ratio:

\[
r_{\text{crit}} = \left(\frac{2}{\gamma+1}\right)^{\gamma/(\gamma-1)} = 0.52828
\]
\[
p_{\text{crit}} = 0.52828 \times 6.0\times10^{5} = 3.17\times10^{5}\ \text{Pa}
\]

Choked mass flow at \(t=0\):

\[
\dot m_0 = \frac{C_dA\,p_0}{\sqrt{RT_0}}\sqrt{\gamma}\left(\frac{2}{\gamma+1}\right)^{(\gamma+1)/[2(\gamma-1)]}
\]

\[
\sqrt{RT_0}=\sqrt{287.05\times1800}=718.7\ \text{m/s}
\]
\[
\sqrt{\gamma}\left(\frac{2}{\gamma+1}\right)^{3}=1.1832\times0.5787=0.6847
\]
\[
\dot m_0 = \frac{1.0\times10^{-4}\times6.0\times10^{5}}{718.7}\times0.6847 = 0.0572\ \text{kg/s}
\]

### 7.3 Metrics and tolerances

| Metric | Definition | Tolerance |
|---|---|---|
| M1 | initial valve mass flow vs \(\dot m_0 = 0.0572\) kg/s | ≤ 3% |
| M2 | choked invariance: initial \(\dot m\) at \(p_{\text{amb}}=1.0\times10^{5}\) vs \(2.0\times10^{5}\) Pa, both \(<p_{\text{crit}}\) | identical to ≤ 1e-12 relative |
| M2b | transition: initial \(\dot m\) at \(p_{\text{amb}}=4.0\times10^{5}\) Pa (\(>p_{\text{crit}}\)) | strictly less than M2's value, within 3% of the subsonic branch law |
| M2c | downstream static pressure at the valve throat while choked | \(< p_{\text{crit}} = 3.17\times10^{5}\) Pa, checked explicitly |
| M3 | mass conservation: \(\lvert M_{\text{cyl}}(0)-M_{\text{cyl}}(t_f)-\int\dot m\,dt\rvert/M_{\text{cyl}}(0)\) | ≤ 1e-8 |
| M4 | energy conservation over cylinder + pipe + outflow enthalpy | ≤ 1e-6 |
| M5 | positivity: \(p>0\), \(T>0\), \(\rho>0\) for every cell, every step | hard |
| M6 | no NaN or Inf at any step | hard |
| M7 | cylinder pressure decays monotonically after 1 ms | no rebound above previous local max |
| M8 | transition from choked to subsonic happens once, without oscillation beyond 2 sign changes | no chatter |
| M9 | CFL stability: run at CFL 0.40 and 0.45, both produce finite solutions with M1 within tolerance | no CFL cliff |

**Why M2 changed.** A.2 required the *pipe exit* static pressure to reach
\(\ge0.95\,p_{\text{crit}}\) while choked. That is unachievable and the
expectation was confused: \(p_{\text{crit}}\) is a condition at the valve throat,
not at a point 0.5 m downstream. The pipe exit discharges to \(p_{\text{amb}}\),
and with \(A_{\text{pipe}} = 1.257\times10^{-3}\) m² against a throat
\(C_dA = 1.0\times10^{-4}\) m², the pipe Mach number settles near 0.28 — the exit
pressure stays close to ambient by construction of the area ratio. The old metric
would have failed for every correct implementation.

The physical content worth testing is that while the throat is choked the mass
flow is set by upstream stagnation conditions alone and is invariant to
downstream pressure. M2 checks that directly: raising \(p_{\text{amb}}\) from 1.0
to \(2.0\times10^{5}\) Pa leaves both values below \(p_{\text{crit}}\), so the
throat remains choked and \(\dot m\) must not move. M2b confirms the test is not
vacuous by pushing the back pressure above \(p_{\text{crit}}\), where the flow
must unchoke and the mass flow must fall. M2c records where the critical
condition actually lives.

M8 guards against the classic choked/subsonic branch chatter at the
\(r = r_{\text{crit}}\) crossing. The branch test must be evaluated on a smoothly
varying ratio; if chattering appears, the orifice law is being evaluated on
stale and current states in the same step.

### 7.4 Failure modes

- Choked branch missing → mass flow scales with back pressure, M2 fails (M1
  would still pass with \(p_{\text{amb}}=1.0\times10^{5}\) Pa, which is why M2
  exists).
- Branch evaluated with stagnation instead of static downstream pressure → early
  unchoke, M8 fails.
- Valve energy flux using static instead of total enthalpy → M4 fails slowly and
  monotonically, which is the signature.
- CFL computed without the source limit → temperature spikes in the first
  millisecond, M5 fails.

---

## 8. T-Series — 0D cylinder thermodynamics, combustion, turbocharger

Every number below was produced by `verification/t_b.py` (T1–T5) and
`verification/aux_b.py` (T3d, T4d) and is reproducible with
`python3 t_b.py T1 T2 T3 T4 T5` (about 6 minutes) plus `python3 aux_b.py`
(a few seconds). Measured values are quoted so that a C99 port can be compared
against the reference implementation directly, not just against a tolerance.

Test indices follow the brief: T1 order/consistency, T2 conservation, T3
combustion, T4 full cycle, T5 turbocharger.

| Test | What it proves | Reference | Pass criterion (worst step) |
|---|---|---|---|
| T1a | RK4 order on the cylinder ODE, exact analytic solution | constant-\(\gamma\) closed adiabatic, \(p=p_0(V_0/V)^\gamma\) | \(e_\infty(2°) \le 1\times10^{-7}\), order ≥ 3.5 |
| T1b | same with NASA-7 variable \(\gamma\), plus entropy conservation | adiabatic reversible | \(\Delta s/R(0.5°) \le 1\times10^{-11}\), order ≥ 4.5 |
| T2a | discrete first-law closure vs step, closed period | internal identity | \(\lvert\text{res}\rvert/Q_c(0.25°) \le 3\times10^{-6}\), order ≥ 1.9 |
| T2b | same over a full 720° cycle with valve flows | internal identity | \(\lvert res_e\rvert/Q_c \le 5\times10^{-6}\), \(res_m/m_{ref} \le 2\times10^{-5}\) |
| T2c | the valve flux carries \(h\), not \(u\) | adiabatic tank fill, \(u_f = h_0\) | rel ≤ 3e-6, step spread ≤ 1e-12 |
| T3a | Wiebe normalisation, non-negativity | \(\int dx_b \,d\theta = 1\) | exact to 1e-12 |
| T3b | heat release equals \(m_f \mathrm{LHV}\eta\) | algebraic identity | rel ≤ 1e-12 |
| T3c | ignition-delay integral and its \(\omega\) scaling | Livengood–Wu, constant \(\tau\) | exact to 1e-12, \(\theta_{ign}\) ±0.02° |
| T3d | charge limits (smoke / rich clamp) | clamp law | exact |
| T4 | full-cycle SI and CRDI, two heat-transfer models, RK4 vs DOP853 | independent integrator | \(e_p(0.0625°) \le 5\times10^{-9}\), order ≥ 3.4 (SI) |
| T5a | steady turbo shaft balance | \(P_t\eta = P_c + P_f\) | residual ≤ 1e-9 W |
| T5b | spin-up from rest, energy identity | \(\tfrac12J\omega^2 = \int R\,dt\) | ≤ 5e-5 relative |
| T5c | \(\omega \to 0\) guards, turbine shut-off at \(p_3 = p_4\) | all quantities finite, no NaN, \(\dot m_t \to 0\) | hard |
| T5d | map monotonicity | monotone in speed and pressure ratio | hard |
| T5e | charge-air cooler and wastegate split | effectiveness form, \(\dot m_{exh} = \dot m_t + \dot m_{wg}\) | monotone, exact conservation |

### 8.1 T1a — constant-\(\gamma\) adiabatic compression, exact analytic reference

**Case.** Single cylinder, valves closed, no combustion, no heat transfer.
Geometry 0.086 × 0.086 m, \(l = 0.143\) m, CR 10.5. Calorically perfect gas,
\(\gamma = 1.4\), \(c_v = 718\) J/(kg·K), \(R = c_v(\gamma-1) = 287.2\)
J/(kg·K). Initial state at BDC (\(\theta = -180°\), firing TDC at \(\theta = 0\)):
\(p_0 = 1.0\times10^{5}\) Pa, \(T_0 = 293.15\) K,
\(m = p_0V_{BDC}/(RT_0)\). Run \(-180° \to 0°\) (compression) then
\(0° \to +180°\) (expansion), \(\Delta\theta \in \{2, 1, 0.5, 0.25\}°\).

**Analytic reference.** For a closed adiabatic volume with no work other than
\(p\,dV\):

\[
p(\theta) = p_0\left(\frac{V_0}{V(\theta)}\right)^{\gamma},
\qquad
T(\theta) = T_0\left(\frac{V_0}{V(\theta)}\right)^{\gamma-1}
\]

The exact compression work is
\(W_c = \frac{p_0V_0}{\gamma-1}\left[(V_0/V_{TDC})^{\gamma-1} - 1\right] = 215.527\) J.

**Metrics.**

| Metric | Definition | \(\Delta\theta = 2°\) | 1° | 0.5° | 0.25° | Tolerance |
|---|---|---|---|---|---|---|
| \(e_\infty\) | max over cycle of \(\|p-p_{exact}\|/p_{exact}\) | 2.400e-8 | 1.521e-9 | 9.580e-11 | 6.012e-12 | ≤ 1e-7 at 2° |
| observed order | \(\log_2(e_i/e_{i+1})\) | — | 3.980 | 3.989 | 3.994 | ≥ 3.5 |
| \(e_{L2}\) | L2 of the same | 5.506e-9 | 3.382e-10 | 2.095e-11 | 1.303e-12 | order ≥ 3.5 (measured 4.02/4.01/4.01) |
| \(pV^\gamma\) drift | max \|pV^γ - p_0V_0^γ\|/(p_0V_0^γ) | 1.57e-9 | 4.90e-11 | 1.53e-12 | 4.82e-14 | ≤ 1e-8 |
| \(\|W_{net}\|/W_c\) | relative work closure | 1.32e-9 | 4.12e-11 | 1.29e-12 | 3.88e-14 | ≤ 5e-9 at 2° |
| quadrature error | \(W_c\) vs 215.527 J | 6.30e-4 | 1.57e-4 | 3.94e-5 | 9.84e-6 | ratio ≈ 4.0 per halving |

The last row is the trapezoid error of \(\oint p\,dV\), which converges at
second order and therefore dominates the work error long after the state error
has gone to machine precision. A port that reports 4th-order work convergence
is not integrating \(p\,dV\) with the trapezoid rule, and should be checked.

**Failure modes.**
- \(dV/d\theta\) sign error in the liner term → \(pV^\gamma\) drift ~0.167 (measured
  during development), order collapses to 1.
- Sampling \(p\) before the state update instead of after → order 1 while
  \(e_\infty\) still looks small.
- Wrong \(\gamma\) in HLLC-style wave speeds leaking into the 0D path → constant
  offset in \(p\), no order reduction; caught by the \(pV^\gamma\) drift row.
- Adaptive stepping with a tolerance instead of a fixed step → order cannot be
  measured; the test requires fixed steps.

### 8.2 T1b — variable \(\gamma\) (NASA-7), entropy conservation

Same geometry and same initial state (\(p_0 = 1.0\times10^{5}\) Pa,
\(T_0 = 293.15\) K, BDC), but with the full property engine and a stoichiometric
iso-octane/air charge (\(\phi = 1\)): 9 species, \(c_p(T)\) from NASA-7,
\(T = T(u)\) inverted by Newton. Run \(-180° \to 0° \to +180°\), same step
set. The charge is a mixture, not pure air, so \(R_{mix}\) and \(c_p\) differ
from T1a's idealisation — that difference is part of what is being measured.

**Analytic reference.** For an adiabatic reversible process the mass-specific
entropy is constant. The metric is the drift of \(s\) at fixed composition:

\[
\frac{\Delta s}{R} = \frac{s(T,p) - s(T_0,p_0)}{R}
\]

with \(s\) from the NASA-7 polynomials. No closed-form \(p(\theta)\) exists,
which is the point: this test measures the property engine and the inversion,
not the integrator alone.

**Metrics.**

| Metric | 2° | 1° | 0.5° | 0.25° | Tolerance |
|---|---|---|---|---|---|
| \(\Delta s/R\) | 2.517e-9 | 7.874e-11 | 2.465e-12 | 7.611e-14 | ≤ 1e-11 at 0.5° |
| observed order | — | 4.999 | 4.997 | 5.018 | ≥ 4.5 |
| \(\Delta T\) (K) | 2.620e-7 | 8.194e-9 | 2.562e-10 | 8.015e-12 | ≤ 1e-8 at 0.5° |
| \(\Delta p/p\) | 8.936e-10 | 2.795e-11 | 8.740e-13 | 2.736e-14 | ≤ 1e-10 at 0.5° |
| \(W_c\) (J) | −198.4 | −198.3 | −198.2 | −198.2 | monotone, limit −198.2 |
| \(p_{top}\) (bar) | 22.795 | 22.795 | 22.795 | 22.795 | ±0.01 % |
| \(T_{top}\) (K) | 636.41 | 636.41 | 636.41 | 636.41 | ±0.01 % |

Note \(W_c = 198.2\) J here against 215.5 J in T1a: the variable-\(c_p\) gas is
colder at TDC for the same compression ratio, so less work is required. Both
numbers are correct; do not "fix" the difference.

**Failure modes.**
- \(T(u)\) left at 25 Newton iterations → a \(10^{-8}\) J/kg residual that shows
  up as entropy drift stuck near 1e-9 with no order (measured).
- Species molecular weight in g/mol instead of kg/kmol → factor-\(10^3\) in
  \(R\) and \(c_p\), \(p_{top}\) off by orders of magnitude.
- Using the low-temperature polynomial above 1000 K → kink in \(\Delta s/R\)
  at TDC (see T4 note on the NASA-7 switch).

### 8.3 T2a — closed-period first-law closure vs step size

**Case.** The reference SI engine of §8.4, initialised at IVC
(\(m_{IVC} = p_iV_{IVC}/(R_uT_i)\), \(T_{IVC} = T_i = 300\) K) with combustion
(incomplete-single Wiebe, \(\theta_{soc} = -10°\), \(\Delta\theta_b = 50°\),
\(\eta = 1\)),
run over the closed period IVC (−140°) → EVO (+140°). Two variants:
`ht = none` (adiabatic) and `ht = woschni`. \(\Delta\theta \in \{1, 0.5, 0.25,
0.125\}°\).

**Reference.** The discrete identity

\[
res = (U_{end} - U_0) - \left(Q_c - Q_w + H_{in} - H_{out} - W\right)
\]

must vanish as the step vanishes. No valve flow occurs in this window, so
\(H_{in} = H_{out} = 0\) and the residual isolates the source and work
quadratures.

**Metrics** (residual relative to \(Q_c = 1533.004\) J):

| \(\Delta\theta\) | 1° | 0.5° | 0.25° | 0.125° | Tolerance |
|---|---|---|---|---|---|
| adiabatic | 1.967e-5 | 4.918e-6 | 1.230e-6 | 3.074e-7 | ≤ 3e-6 at 0.25° |
| Woschni | 1.868e-5 | 4.668e-6 | 1.167e-6 | 2.917e-7 | ≤ 3e-6 at 0.25° |
| observed order | — | 2.000 | 2.000 | 2.000 | ≥ 1.9 |

Both variants are exactly second order, which is the signature of trapezoid
quadrature on the sources — the expected result, and the reason a first-order
result here means a bookkeeping bug rather than a discretisation choice.
Cycle outputs are stable to 4 digits from 0.5° on: \(W = 673.7\) J (adiabatic)
and \(623.3\) J (Woschni), \(p_{max}\) 50.99 / 49.94 bar, \(T_{max}\)
2521.5 / 2427.5 K, \(\Delta U = 859.3\) / 725.4 J. The I2% distance between the
adiabatic and Woschni columns (12.0 % in \(Q_w\), 7.5 % in \(W\) over the closed
period) is the wall-model contribution; it is not a closure defect.

**Failure modes.**
- \(Q_c\) divided by \(\omega\) twice → residual of order \(Q_c\) (not small at all).
- \(dx_b\) converted per degree with \(\pi/180\) → \(Q_c\) 3.29e4 times too small.
- Work accumulated with the endpoint pressure instead of the trapezoid →
  residual stuck at 1e-3 with no order.
- \(Q_w\) sign flipped → residual = 2\(Q_w\)/Q_c ≈ 0.22, order 0.

### 8.4 T2b — full 720° cycle, mass and energy closure

**Case.** Reference SI engine (`engine_si()`): 0.086 × 0.086 m, \(l = 0.143\) m,
CR 10.5, iso-octane, \(\phi = 0.9\), 2000 rpm, \(p_i = 1.0\times10^{5}\) Pa,
\(T_i = 300\) K, \(p_e = 1.05\times10^{5}\) Pa, \(T_e = 700\) K, Woschni heat
transfer, \(T_{wall} = 450\) K. Valves: IVO −355°, IVC −140°, EVO +140°,
EVC +355°, \(D_v = 0.033\) m, \(L_{max} = 0.010\) m, \(C_d = 0.60\),
seat angle 45°. Run −360° → +360° at \(\Delta\theta = 0.125°\) (5760 steps) for
the quoted numbers; the step-size study also runs 0.5° and 0.25°.

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| \(m_0\) at −360° | 6.348632e-5 kg | — |
| \(m_{trap}\) at IVC | 6.058668e-4 kg | — |
| \(m_{in}\) / \(m_{out}\) | 5.423807e-4 / 5.819637e-4 kg | — |
| \(m_{end}\) at +360° | 2.390269e-5 kg | — |
| \(\|res_e\|/Q_c\) | 4.720e-6 (7.2 mJ of 1533 J) | ≤ 5e-6 |
| \(\|res_m\|/m_{ref}\) | 1.020e-5 | ≤ 2e-5 |
| \(Q_c\) vs \(m_f\mathrm{LHV}\) | 1533.004 vs 1533.004 J | ≤ 1e-12 |
| \(Q_w\) (all 720°) | 234.65 J (15.31 % of \(Q_c\)) | 10–25 % of \(Q_c\) |
| \(W\) (indicated, all 720°) | 620.76 J (40.5 % of \(Q_c\)) | 30–45 % of \(Q_c\) |
| \(p_{max}\) / \(T_{max}\) | 50.51 bar / 2484.9 K | ±3 % |
| trapped mass / \(\rho_iV_d\) | 1.0046 | 0.95–1.15 |
| guard trips (`bad`) | 0 | hard 0 |

Step-size study for the same case (\(Q_c\) fixed at 1533.004 J):

| \(\Delta\theta\) | \(\|res_e\|/Q_c\) | \(\|res_m\|/m_{ref}\) | \(W\) (J) | \(Q_w\) (J) | \(p_{max}\) (bar) |
|---|---|---|---|---|---|
| 0.5° | 4.202e-5 | 5.623e-5 | 620.76 | 234.61 | 50.51 |
| 0.25° | 1.456e-5 | 3.085e-6 | 620.76 | 234.64 | 50.51 |
| 0.125° | 4.720e-6 | 1.020e-5 | 620.76 | 234.65 | 50.51 |

Observed order on the energy residual: 1.530 (0.5°→0.25°), 1.625 (0.25°→0.125°).
It is deliberately *not* asserted at 2: the 720° window contains four valve
events, each of which puts a kink in the flux integrand, and trapezoid
quadrature across a kink costs exactly half an order. T2a (closed period, no
valve events) is where second order is asserted. The mass residual has no clean
order because it is dominated by round-off in \(m_{in}\) and \(m_{out}\) at the
finer steps; it stays two to three orders below the tolerance.

**Revision note (A.5).** A.4 reported \(Q_w = 651.4\) J and \(W = 429.9\) J for
this case while T4 reported \(Q_w/Q_c = 11.08\) % and \(W = 582.4\) J for the
same closed period. The cause was the Woschni reference state: it was latched
at \(-360°\) TDC instead of IVC, so \(V_d/V_{ivc}\) (and with it the
\(\Delta p\)-term velocity) was 9.5× too large for the whole cycle. Latching at
IVC reproduces T4 to the last digit, and both are now reported from the same
run.

The trapped-mass ratio is the physical sanity check that T2c formalises: a
naturally aspirated engine at WOT traps about one displaced volume of fresh
charge, and the ratio must be near 1. Anything above ~1.15 means the model is
creating mass (or energy) at a boundary.

**Failure modes.**
- Valve flux carrying \(u_s\) instead of \(h_s\) → the trapped-mass ratio jumps to
  1.27, \(T_{max}\) falls 19 %, \(W\) falls 5 %, and *both residuals still pass*.
  This is why T2c exists.
- Woschni reference state latched at the wrong crank angle → \(Q_w\) 2.8× too
  large and \(W\) 31 % too small, with the residuals unaffected (the A.4
  defect). Asserted implicitly by requiring \(W\) here to match T4's closed-period
  \(W\) within 1 %; \(Q_w\) is deliberately not cross-asserted, because the two
  windows differ by the exhaust stroke.
- Outlet backflow using the interior \(T_b\) instead of \(T_e\) (carry-over C2) →
  residual-gas enthalpy silently deleted; \(T_{max}\) drops, residuals unaffected.
- Residual mass using the pre-update mass → residual ∝ step, no order.
- Valve area not capped at the seat throat → trapped mass ratio > 1.3 at high
  lift.

### 8.5 T2c — adiabatic tank fill: the valve flux must carry \(h\), not \(u\)

**Case.** Fixed volume \(V_0 = 2.0\times10^{-4}\) m³ (a stub geometry with
\(dV/d\theta \equiv 0\)), adiabatic (`ht = none`), no work, no combustion.
Intake only, \(A_{eff} = C_d\min(\pi D_v L\cos\beta,\ \pi D_v^2/4)\) with
\(L = 1.0\times10^{-4}\) m → \(A_{eff} = 4.40\times10^{-6}\) m².
Reservoir \(p_i = 30\times10^{5}\) Pa, \(T_i = 300\) K. Initial mass
\(1\times10^{-9}\) kg at 300 K. Run 0° → 60° at 2000 rpm, \(\Delta\theta \in
\{1, 0.5, 0.25\}°\). Tank pressure stays below 1.23 bar, i.e. \(r = p_d/p_u <
0.05 \ll r_c = 0.528\), so the flow is choked for the whole run and no backflow
can occur.

**Analytic reference.** With a constant stagnation enthalpy entering and no
outflow, work or heat, \(U = m\,h_0\) holds identically at every instant:

\[
u_f = h_0 = u_s(T_i) + R_{mix}T_i
\quad\Longrightarrow\quad
T_f \text{ solves } u_s(T_f) = h_s(T_i)
\]

For a calorically perfect gas this is \(T_f = \gamma T_i = 407.34\) K; with the
variable-\(c_p\) mixture it is 404.8366 K. The result is independent of the fill
rate, of \(\Delta\theta\), and of the path — which is what makes it a sharp test.

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| \(T_{measured}\) | 404.836169 K | — |
| \(T_{analytic}\) | 404.836635 K | — |
| relative error | 1.153e-6 | ≤ 3e-6 |
| step spread (1° vs 0.25°) | 5.62e-16 | ≤ 1e-12 |
| \(u/h_0 - 1\) | −4.482e-6 | must equal the seed term below |
| seed term \((m_0/m_f)(u_0-h_0)/h_0\) | −4.482e-6 | agreement ≤ 1 % (structure check) |
| \(p_{end}\) | 1.2257 bar | < 2 bar (stays choked) |
| \(m_{end}\) | 2.1932e-4 kg | — |
| **negative control** (\(u_s\) flux) | 300.000 K | must be ≥ 20 % below \(T_f\) (measured 25.9 %) |

The negative control is part of the test, not an aside: it proves the test has
teeth. A variant that returns 300 K — the reservoir temperature, which is what
a missing flow-work term produces — must fail.

**Failure modes.**
- Valve flux carrying \(u_s\) → 300.000 K, fails by 25.9 %.
- Flux using stagnation pressure instead of static in \(\rho\) → \(T_f\) too
  high; the \(u/h_0\) structure check breaks.
- Orifice evaluated with the downstream temperature in the density → mass flow
  wrong by \(\sqrt{T_d/T_u}\); the ratio \(p_{end}\) moves, \(T_f\) still passes
  (this test is deliberately blind to it; T2b covers it).
- Choked branch missing → \(p_{end}\) overshoots 30 bar and the run reverses,
  breaking the single-direction assumption; the harness asserts \(p_{end} < 2\)
  bar for exactly this reason.

### 8.6 T3a — Wiebe normalisation and non-negativity

**Case.** Purely algebraic. Single Weibe \((a, m, \Delta\theta_b) = (5.0, 2.0,
50°)\), and double Wiebe \((\beta, a_p, m_p, a_d, m_d, \delta_p) = (0.60, 5.0,
2.0, 5.0, 2.0, 0.40)\), \(\theta_{soc} = 0\). Integrate \(dx_b/d\theta\) from
0° to 200° with a fine grid and scan \(x_b - x_b(\theta-d\theta)\) for a
negative increment.

**Analytic reference.**

\[
\int_0^{\infty}\frac{dx_b}{d\theta}d\theta = 1
\]

exactly, because \(w = a z^{m+1}\) maps the integral to \(\int_0^\infty e^{-w}dw\).

**Metrics.**

| Metric | Single | Double | Tolerance |
|---|---|---|---|
| \(\int dx_b\,d\theta\) | 1.000000000000 | 1.000000000000 | 1e-12 |
| \(\min dx_b\) | 0.000e+00 | 0.000e+00 | ≥ 0 hard |
| \(x_b(\Delta\theta_b)\) | 0.993262 | 0.997305 | ±1e-6 |
| \(x_b(\theta \to \infty)\) | 1.000000000000 | 1.000000000000 | 1e-12 |

The double-Wiebe \(x_b(\Delta\theta_b) = 0.997305 > 0.993262\) is expected, and
the direction matters: the premixed term runs over the shorter
\(\delta_p\Delta\theta_b = 0.40\,\Delta\theta_b\), the diffusion term over the
full \(\Delta\theta_b\), so at \(z_d = 1\) the premixed term is *further* along
its own normalised curve and the total has burnt more.
A.4 had the two sub-durations swapped and reported 0.995957, i.e. the opposite
ordering with a plausible-looking number — the reason this row is asserted at
±1e-6 rather than eyeballed.

**Failure modes.**
- Missing normalisation in the double form (summing two unweighted Wiebes) →
  integral 2.0, \(Q_c\) doubles.
- Weights \(1-\beta\) written as \(\beta\) → integral still 1, but the shape is
  wrong; only T4's IMEP/\(p_{max}\) would notice.
- \(\Delta\theta\) in radians in one term and degrees in the other → shape
  inverted, \(dx_b\) negative somewhere (caught by the min row).
- The two Wiebe durations swapped (\(z_p\) over the full window,
  \(z_d\) over \(\delta_p\Delta\theta_b\)) → integral still 1, \(x_b(\Delta\theta_b)\)
  moves down through 0.996, and only the CRDI \(p_{max}\) in T4 notices.

### 8.7 T3b — heat release equals \(m_f\,\mathrm{LHV}\,\eta\)

**Case.** Fixed composition, iso-octane, \(\phi = 0.9\), \(m_f =
3.35\times10^{-5}\) kg, \(\eta = 1\), \(\mathrm{LHV} = 44.4\times10^{6}\) J/kg.
Compare the cycle integral of the implemented source against the algebraic
reference \(Q_{ref} = \eta\,m_f\,\mathrm{LHV}\) and check monotonicity of
\(x_b\).

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| \(Q_c\) | 1487.013521 J | — |
| \(Q_{ref}\) | 1487.013521 J | — |
| relative difference | 0.000e+00 | ≤ 1e-12 |
| \(x_b\) range | [0.000000, 1.000000000000] | [0,1] hard |
| \(x_b\) monotone | True | hard |

The exact zero is not luck: \(Q_c\) is evaluated as
\(\eta m_f \mathrm{LHV} x_b(\theta_{end})\) with \(x_b \to 1\) to machine
precision, so any nonzero difference would mean the source and the burn
fraction are computed from different quantities.

**Failure modes.**
- LHV in kJ/kg (44 400) → \(Q_c\) 1000× too small.
- \(\eta\) applied twice or not at all → relative difference exactly 0 or 100 %.
- \(x_b\) normalised at \(\theta_{end}\) instead of analytically → \(Q_c\)
  correct but shape step-dependent; T3a catches it.

### 8.8 T3c — ignition-delay integral

**Case.** Three sub-cases.

(a) *Analytic.* Constant \(\tau = 0.6551\) ms, constant \(\omega\). Check
\(I(\Delta t = \tau/2) = 0.5\) and \(I(\Delta t = \tau) = 1\).

(b) *Speed scaling.* Wolfer correlation on a fixed motored (p,T) trace at
\(n \in \{500, 1000, 2000\}\) rpm. Because \(\tau\) depends only on (p,T),
\(I \propto 1/\omega\) exactly.

(c) *Engine.* Reference CRDI at 2000 rpm: find \(\theta\) where \(I = 1\).

**Analytic reference.**

\[
I(\theta) = \int_{\theta_{ivo}}^{\theta}\frac{d\theta'}{\omega\,\tau\left(p(\theta'),T(\theta')\right)}
\]

with \(\tau\) from Wolfer, \(\tau = 4.4\times10^{-4}p_{bar}^{-1.19}\exp(4650/T)\) s.

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| \(I(\Delta t = \tau/2)\) | 0.500000000000 | 1e-12 |
| \(I(\Delta t = \tau)\) | 1.000000000000 | 1e-12 |
| \(I(2000\ \mathrm{rpm})\) | 1.514899 | ±1 % |
| \(I(1000)/I(2000)\) | 2.000000000000 | 1e-12 |
| \(I(500)/I(2000)\) | 4.000000000000 | 1e-12 |
| \(\tau\) range on the trace | 0.7864 – 253174 ms | positive, finite |
| \(\tau\) at TDC | 0.7868 ms at 74.81 bar / 813.5 K | ±2 % |
| \(\theta_{ign}\) | −5.025° aTDC | ±0.02° |
| \(p_{ign}\) / \(T_{ign}\) | 71.37 bar / 806.2 K | ±1 % |
| \(I_{end}\) | 1.5149 | ≥ 1 (fires) |

The ratios are written as \(I(\text{slow})/I(\text{fast})\), so they are
**greater** than one: halving the speed doubles the crank-angle interval spent
above the same \((p,T)\) path and therefore doubles the integral. A.4 printed
0.500 and 0.250 — the reciprocal — next to prose that said "doubles", which is
the kind of inconsistency a port can copy without noticing. The check is
structural, not numerical: if \(\omega\) appeared anywhere else in the
integrand (inside \(\tau\), for example) the ratios would move.

**Failure modes.**
- \(p\) in Pa with a bar-fitted coefficient (or vice versa) → \(\tau\) off by
  \(10^{5\times1.19}\), ignition never reached or immediate.
- Integral accumulated with \(dt\) instead of \(d\theta/\omega\) → ratios become
  1.0 instead of 0.5.
- \(\theta_{soc}\) found on the burning trace instead of the motored trace →
  ignition retards itself, \(I_{end}\) < 1, non-physical limit cycle.
- \(\tau\) floored at a large value → integral never reaches 1, `SIM_WARN_NO_IGNITION`.

### 8.9 T3d — charge limits (smoke and rich clamps)

**Case.** Algebraic clamp, `charge_limits()`.

| Requested | Fuel | \(\phi_{used}\) | Flag | Reason |
|---|---|---|---|---|
| 0.95 | nC7H16 | 0.70 | 1 (`SMOKE_LIMIT`) | above diesel smoke limit |
| 0.50 | nC7H16 | 0.50 | 0 | inside |
| 0.90 | iC8H18 | 0.90 | 0 | inside |
| 1.40 | iC8H18 | 1.25 | 2 (`RICH_CLAMP`) | beyond SI rich limit |

Tolerance: exact equality on \(\phi_{used}\) and on the flag. The consequence
downstream is that \(m_f = m_{air}/(AFR_{st}/\phi_{used})\) must be recomputed,
so a second assertion belongs in the port: after a clamp,
\(m_f \le m_{air}/AFR_{st}\times\phi_{smoke}\).

**Failure modes.** Flag set but \(m_f\) not recomputed → the guard is decorative
and \(Q_c\) corresponds to the requested \(\phi\); caught by comparing \(Q_c\)
against \(m_f\mathrm{LHV}\) with the clamped \(m_f\).

### 8.10 T4 — full-cycle SI and CRDI

**Case A (SI).** `engine_si()`: geometry and valve data as T2b, iso-octane,
\(\phi = 0.9\), 2000 rpm, \(p_i = 1\) bar, \(T_i = 300\) K, single Wiebe
\(\theta_{soc} = -10°\), \(\Delta\theta_b = 50°\), \(T_{wall} = 450\) K. Run
IVC (−140°) → EVO (+140°), \(\Delta\theta = 0.25°\). Three heat-transfer
variants: Woschni, none (adiabatic), Hohenberg.

**Case B (CRDI).** Same bore/stroke, CR 16.5, n-heptane, \(\phi = 0.70\),
\(p_i = 2\) bar, \(T_i = 330\) K, \(p_e = 1.5\) bar, \(T_e = 500\) K,
\(T_{wall} = 480\) K, double Wiebe \((\beta, m_d, \delta_p) = (0.30, 1.0, 0.35)\)
with \((a_p, m_p, a_d) = (5.0, 2.0, 5.0)\), start of combustion from the Wolfer
integral (not prescribed). These are the A.5 defaults: the diffusion fraction
\(1-\beta = 0.70\) over the full burn window and a premixed duration of 35 % of
the burn window (\(\delta_p = 0.35\)) are what
a CRDI combustion system actually shows, and they are what puts \(p_{max}\) at
130 bar rather than 109.

**Reference.** No closed-form solution exists; the reference is an independent
integrator on the same ODE and the same constitutive model:

| Quantity | Woschni | adiabatic | Hohenberg | CRDI |
|---|---|---|---|---|
| \(p_{max}\) (bar) | 49.94 | 50.99 | 50.05 | 130.54 |
| \(T_{max}\) (K) | 2427.5 | 2521.5 | 2444.1 | 1958.8 |
| IMEP (bar) | 12.478 | 13.486 | 12.552 | 19.332 |
| \(\eta_i\) (%) | 40.66 | 43.95 | 40.90 | 46.24 |
| \(Q_w/Q_c\) (%) | 12.02 | 0.00 | 12.12 | 12.57 |
| \(W\) (J) | 623.3 | 673.7 | 627.0 | 965.7 |
| \(\theta_{ign}\) (° aTDC) | — | — | — | −5.03 |
| \(\theta_{soc}\) (° aTDC) | −10 (input) | −10 | −10 | −5.03 (= \(\theta_{ign}\)) |
| \(I_{end}\) | — | — | — | 1.515 |

Cross-check: RK4 vs DOP853 (rtol 1e-12, atol 1e-14) at
\(\Delta\theta \in \{0.5, 0.25, 0.125, 0.0625\}°\):

| Case | \(e_p(0.5°)\) | 0.25° | 0.125° | 0.0625° | order | Tolerance |
|---|---|---|---|---|---|---|
| SI \(p\) | 2.243e-9 | 1.467e-10 | 8.791e-12 | 6.228e-13 | 3.935 / 4.061 / 3.819 | \(e_p(0.0625°) \le 5e-9\), order ≥ 3.4 |
| SI \(W\) | 1.838e-10 | 1.606e-11 | 6.159e-13 | 7.204e-14 | — | ≤ 1e-9 |
| CRDI \(p\) | 9.148e-6 | 3.761e-6 | 1.067e-6 | 2.800e-7 | 1.283 / 1.818 / 1.930 | ≤ 5e-6, order not asserted |
| CRDI \(W\) | 3.120e-6 | 1.285e-6 | 3.648e-7 | 9.580e-8 | — | ≤ 1e-5 |

The SI orders (3.94 / 4.06 / 3.82) fluctuate around 4 rather than falling
monotonically: the last pair is limited by interpolating the DOP853 reference
onto the RK4 grid between its internal nodes, not by the solver. The CRDI orders
are an order of magnitude worse (1.28 / 1.82 / 1.93) for two known reasons: the
NASA-7 range switch at 1000 K puts a \(C^0\) kink in \(c_p\) (O2: 0.218 J/kg,
N2: 0.233 J/kg) that the diesel charge crosses during compression, and the
diffusion Wiebe of the A.5 shape has a steep early slope that the fixed
\(\Delta\theta\) grid resolves at first order near the start of injection.
Convergence is reference-limited, not solver-limited, and it is still improving
at the finest step. **The CRDI order is not asserted** — only the magnitude at
the finest step, which is a genuine two-integrator agreement check. The
practical consequence is recorded in the spec: CRDI defaults to
\(\Delta\theta = 0.0625°\), SI to 0.25°.

**Semantics checks (asserted, not just recorded).**

| Check | Statement | Measured |
|---|---|---|
| \(Q_w\) effect | \(0 < Q_w^{Woschni}/Q_c < 0.2\) | 12.02 % |
| correlation spread | Woschni vs Hohenberg IMEP within 1 % | 0.59 % (12.478 vs 12.552) |
| adiabatic bound | \(\eta_i\)(adiabatic) > \(\eta_i\)(Woschni) | 43.95 > 40.66 |
| rich CRDI | \(T_{max}\) diesel < \(T_{max}\) SI | 1959 < 2428 (different \(\phi\)) |
| injection timing | \(\theta_{soc} \equiv \theta_{ign}\) | both −5.03° |
| \(p_{max}\) diesel | higher than SI due to CR 16.5 | 130.5 vs 49.9 bar |

**Failure modes.**
- Heat transfer added to the energy equation twice (once as \(Q_w\), once as a
  source in \(p\,dV\)) → \(\eta_i\) drops by ~2×\(Q_w/Q_c\) = 22 %.
- Woschni coefficient multiplied instead of divided by \(1000^{0.8}\) → \(h\)
  up 6.3e4×, \(T_{max}\) collapses to the 200 K floor, run reports `bad > 0`.
- Hard \(C_1\) switch at the valve events → cross-check order collapses to ~1 and
  \(W\) is off by \(3.2\times10^{-3}\) J per straddling step.
- Double-Wiebe weights not summing to 1 → \(Q_c\) ≠ \(m_f\mathrm{LHV}\); caught
  by the T3b assertion being reused inside T4.
- \(\theta_{soc}\) prescribed for the diesel instead of computed → \(I_{end}\)
  no longer equals 1.515 at the reported angle.
- Double-Wiebe durations swapped (A.4 defect) → CRDI \(p_{max}\) 108.8 bar
  instead of 130.5 bar, with every other check inside tolerance.

### 8.11 T4d — Chen–Flynn FMEP (`aux_b.py`)

**Case.** \(p_{max} = 49.94\) bar (the A.5 Woschni \(p_{max}\) from T4),
\(W_i = 623.35\) J, \(S_p = 5.7333\) m/s, \(\omega = 209.440\)
rad/s, coefficients \((a,b,c,d) = (0.50, 5.0\times10^{-3}, 0.060,
1.5\times10^{-3})\) in the bar-based form.

| Metric | Measured | Tolerance |
|---|---|---|
| FMEP at reference point | 1.1430 bar = 114.30 kPa | ±2 % |
| \(W_{fric}\) per cycle | 57.10 J | — |
| \(\eta_m\) (with \(W_i = 623.35\) J) | 91.61 % | 85–95 % |
| BMEP | 11.335 bar | 11.3 ± 0.2 bar |
| FMEP at \(\omega = 0\) | 0.0 Pa | exactly 0 (hard) |

**Failure modes.** SI pressures fed into the bar-based \(b\) → FMEP 1e5× too
large; missing `tanh` gate → FMEP ≠ 0 at rest and a jump at the start of any
spin-up; \(S_p\) computed with \(n\) instead of \(2S n/60\) → factor-2 error in
the speed terms.

### 8.12 T5a — steady turbo shaft balance

**Case.** Default `TurboState`: \(J = 3.0\times10^{-5}\) kg·m²,
\(\omega_{ref} = 1.0\times10^{4}\) rad/s, \(\dot m_{ref} = 0.027\) kg/s,
\(\eta_{mech} = 0.96\), \(\eta_t = 0.72\), \(A_t = 9.0\times10^{-5}\) m²,
\(p_3 = 2.1\) bar, \(T_3 = 900\) K, \(p_4 = 1.05\) bar, compressor at
\(\Pi_c = 2.0\), \(p_0 = 101325\) Pa, \(T_0 = 298.15\) K. The root of

\[
R(\omega) = P_t(\omega)\eta_{mech} - P_c(\omega) - P_f(\omega)
\]

is bracketed on \([1,\,2\times10^{4}]\) rad/s and found by Brent's method to
\(x_{tol} = 10^{-12}\). The turbine nozzle is choked over this whole range, so
\(P_t\) is nearly independent of shaft speed while \(P_c\) rises steeply with it;
\(R(\omega)\) is therefore monotone decreasing and the root is unique.

| Metric | Measured (Rev A.7.1 errata) | Tolerance |
|---|---|---|
| \(\omega_{ss}\) | 12 653.917 rad/s | reproducible to 1e-12 relative |
| \(P_t\eta_{mech}\) | 2852.76 W | — |
| \(P_c\) | 2834.22 W | — |
| \(P_f\) | 18.54 W (0.654 % of \(P_c\)) | ≤ 2.0 % of \(P_c\) |
| \(\|R\|/P_c\) | 1.404e-16 | ≤ 1e-12 |
| \(\dot m_t\) | 0.024978 kg/s | — |
| \(\eta_c\) at the operating point | 0.7515 | 0.45–0.78 |

The scale is deliberate: a 2.0 L-class turbo runs at 100–150 k rpm, so
\(\omega_{ss}\) in the 120 k rpm band with 2.85 kW at the compressor is a
physically sensible small-turbo operating point. The A.4 turbo (12 000 rpm reference,
\(J = 1.2\times10^{-4}\)) settled at 18 270 rpm with a 7.7 ms time constant,
which is a model-turbocharger, not an engine turbocharger.

**Failure modes.** Turbine power without \(\eta_{mech}\) → residual 4 % of
\(P_c\). Friction with the wrong sign → no root (runaway) or a root at
\(\omega < 0\). \(\Pi_t\) allowed below 1 → negative turbine work and a
spurious second root. \(J\,d\omega/dt\) coded instead of
\(J\omega\,d\omega/dt\) (A.4 defect) → the "residual" has units of N·m and
this test cannot even be formed; it is caught by a unit comment and by T5b's
energy identity, which needs the \(\omega\) factor to close.

### 8.13 T5b — spin-up from rest and the energy identity

**Case.** Same turbo, integrated in \(x = \omega^2\):

\[
\frac{dx}{dt} = \frac{2}{J}\Big(P_t\eta_{mech} - P_c - P_f\Big) = \frac{2R}{J},
\qquad \omega = \sqrt{x}
\]

from \(x = 0\), \(t = 0 \to 30\) s (about 66 time constants), DOP853 with
\(r_{tol} = 10^{-13}\), \(a_{tol} = 10^{-8}\), \(\Delta t_{max} = 2\) ms, output
grid 0.1 ms to 0.2 s then 2 ms. The identity checked is

\[
\tfrac12 J\,\omega^2(t) = \int_0^t R(\omega(t'))\,dt'
\]

with \(R\) re-evaluated from the trajectory, so the test closes the ODE against
the power terms rather than against itself.

| Metric | Measured (Rev A.7.1 errata) | Tolerance |
|---|---|---|
| \(\lvert\omega_{end} - \omega_{ss}\rvert/\omega_{ss}\) | 1.193e-9 | ≤ 1e-6 |
| energy identity, max relative error | 1.334e-6 | ≤ 5e-5 |
| monotone in \(t\) | True | hard |
| \(\omega(100\ \mathrm{ms})\) | 4359.8 rad/s | — |
| \(t_{63}\) (63 % of \(\omega_{ss}\)) | 0.4374 s | 0.3–1.0 s |
| \(dx/dt\) at \(x = 0\) | \(1.9018\times10^{8}\) rad²/s³ | finite, \(= 2R(0)/J\) |

The 1.334e-6 energy residual is quadrature on the exponential tail: \(R\) is
largest at \(t = 0\) where \(\omega\) changes fastest relative to the output
grid. It is a property of the trapezoid accumulation in the test harness, not of the
integrator, and it shrinks with the output grid while the state error stays at
1e-9.

\(t_{63} = 0.437\) s is the check that the rescaled inertia is physical: the
shaft time constant is \(J\omega_{ss}^2/(2P_c) \approx 0.85\) s, so a 63 %
spin-up in under half a second is what a small turbo does on a transient. The
A.4 value, 7.67 ms, was two orders of magnitude fast because \(J\) was
\(4\times\) too large and the map was referenced to 12 000 rpm.

**Failure modes.** Integrating \(d\omega/dt = R/(J\omega)\) directly from
\(\omega = 0\) → division by zero or a micro-step at \(t = 0\); the energy
identity is then off by the initial jump. Comparing \(\tfrac12J\omega^2\) to
\(\int P_t\,dt\) instead of \(\int R\,dt\) → 4 % mismatch that looks like a
solver bug. Integrating in \(\omega\) rather than \(x\) near rest → the last
three digits of \(\omega\) are noise and \(t_{63}\) moves by 10 %.

### 8.14 T5c — zero-speed guards and turbine shut-off

**Case.** Evaluate every turbo function at \(\omega = 0\), at
\(\omega = 10^{-3}\) rad/s, at \(x = 0\), and at \(p_3 = p_4\) (no turbine
pressure difference) and \(p_3 = p_4(1 + 10^{-9})\).

| Quantity | Required | Measured |
|---|---|---|
| \(P_c(\omega = 0)\) | 0 | 0.0 |
| \(\dot m_c(\omega = 0)\) | 0 | 0.0 |
| \(\eta_c(\omega = 0)\) | 0 | 0.0 |
| \(\Pi_c(\omega = 0)\) | 1 | 1.0 |
| \(P_f(\omega = 0)\) | 0 | 0.0 |
| \(dx/dt\) at \(x = 0\) | finite, no NaN | \(1.902\times10^{8}\) |
| \(P_c(\omega = 10^{-3})\) | \(\to 0\) | 7.600e-18 W |
| \(\dot m_t\) at \(p_3 = p_4\) | 0 | 0.0 |
| \(P_t\) at \(p_3 = p_4\) | 0 | 0.0 |
| \(\dot m_{exh}\) at \(p_3 = p_4\) | 0 | 0.0 |
| \(\dot m_t\) at \(p_3 = p_4(1+10^{-9})\) | \(\to 0\) | \(1.2565\times10^{-6}\) kg/s |
| all values NaN/Inf free | hard | True |
| gate is non-trivial (some quantity nonzero) | hard | True |

The last four rows are the subsonic-branch check. A choked-only Saint-Venant
form gives a finite \(\dot m_t\) at \(p_3 = p_4\) (of order
\(A_tp_3/\sqrt{T_3}\)), and the shaft then has a spurious torque at rest. With
both branches, \(\dot m_t \propto \sqrt{1 - (p_4/p_3)^{(\gamma-1)/\gamma}}\),
so it vanishes as \(\sqrt{\Delta p/p}\) and the 1e-9 perturbation returns
1.26e-6 kg/s rather than a constant offset.

The "non-trivial gate" row guards against a guard that zeroes the entire
right-hand side: if everything is identically zero at rest, the shaft never
spins up. \(dx/dt\) at \(x = 0\) is finite and equals \(2R(0)/J\), the correct
physical initial acceleration.

**Failure modes.** `1/omega` without a `max(omega, omega_eps)` guard → Inf at
\(t = 0\). `tanh` omitted from the friction law → a step in \(P_f\) at
\(\omega = 0\). `sqrt` of a negative \(x\) after a bad step → NaN, caught by
the finite check. Choked-only turbine → the \(p_3 = p_4\) rows fail while every
other test still passes.

### 8.15 T5d — map monotonicity

**Case.** \(\omega\) swept 2000–16 000 rad/s at \(\Pi_c = 1.6\); \(\Pi_c\)
swept 1.05–2.5 at \(\omega = 12\,000\) rad/s.

| Property | Required | Measured |
|---|---|---|
| \(\dot m_c\) increasing in \(\omega\) at fixed \(\Pi\) | True | True |
| \(P_c\) increasing in \(\omega\) | True | True |
| \(\dot m_c\) decreasing in \(\Pi\) at fixed \(\omega\) | True | True |
| \(\dot m_{c,min}\) over the sweep | 0.0 | 0.0 (at the surge clamp, \(\omega = 2000\)) |
| \(\dot m_{c,max}\) over the sweep | \(\propto \dot m_{ref}N\) | 0.042434 kg/s at 16 000 rad/s |
| \(\Pi_{surge}(12\,000\ \mathrm{rad/s})\) | \(1 + \min(2.6N^2,\,3.2)\) | 4.2 |

The surge line is \(\Pi_{surge} = 1 + \min(2.6N^2, 3.2)\) with
\(N = \omega/\omega_{ref}\), i.e. a cap of 3.2 *above* 1. The measured 4.2 at
\(N = 1.2\) is the capped value; a port that stores the cap as a total pressure
ratio rather than an increment will report 3.2 here and should be corrected.

Monotonicity is what makes the compressor/clamp pair well-posed: a non-monotone
map admits multiple operating points and the shaft ODE can chatter between them.

**Failure modes.** Surge clamp not applied → \(\sqrt{1-x^2}\) imaginary.
Monotone cubic interpolation overshoot (Phase 2 table lookup) → a fold in the
map that this test catches. Reference speed stored as rpm → \(N\) 104.7× too
small and every row degenerates (\(\Pi_{surge} \to 1\)).

### 8.16 T5e — charge-air cooler and wastegate split

**Case.** \(\omega = 12\,000\) rad/s, \(\Pi_c = 2.0\): compressor delivery
\(T_2 = 384.694\) K. Cooler effectiveness swept
\(\varepsilon \in \{0, 0.5, 0.65, 0.85, 1.0\}\) with
\(T_{cool} = 298.15\) K. Then the exhaust split is evaluated at
\(T_3 = 900\) K, \(p_4 = 1.05\) bar, \(A_t = 9.0\times10^{-5}\) m²,
\(A_{wg} = 1.5\times10^{-4}\) m², \(p_{wg,open} = 1.9\) bar.

**Cooler model.**

\[
T_{ic} = T_2 - \varepsilon\,(T_2 - T_{cool}), \qquad
\varepsilon = \frac{T_2 - T_{ic}}{T_2 - T_{cool}}
\]

| \(\varepsilon\) | 0.00 | 0.50 | 0.65 | 0.85 | 1.00 |
|---|---|---|---|---|---|
| \(T_{ic}\) (K) | 384.69 | 341.42 | 328.44 | 311.13 | 298.15 |

Default \(\varepsilon = 0.65\) gives 328.44 K, a 56 K drop — in the range real
charge coolers deliver at this pressure ratio. Monotone in \(\varepsilon\):
True. The interior core, not the gas, is the limit: an effectiveness that
returns \(T_{ic} < T_{cool}\) is unphysical and is clamped by construction.

**Wastegate split.** \(A_{wg}(p_3) = A_{wg}\min(\max((p_3 - p_{wg,open})/p_{wg,open},
0), 1)\), and the exhaust mass flow is \(\dot m_{exh} = \dot m_t + \dot m_{wg}\).

| \(p_3\) (bar) | 1.2 | 1.7 | 1.9 | 2.1 | 2.5 | 3.0 |
|---|---|---|---|---|---|---|
| \(A_{wg}\) (m²) | 0 | 0 | 0 | 1.579e-5 | 4.737e-5 | 8.684e-5 |
| \(\dot m_t\) (kg/s) | 0.00983 | 0.01994 | 0.02259 | 0.02498 | 0.02974 | 0.03568 |
| \(\dot m_{wg}\) (kg/s) | 0 | 0 | 0 | 0.00438 | 0.01565 | 0.03443 |
| \(\dot m_{exh}\) (kg/s) | 0.00983 | 0.01994 | 0.02259 | 0.02936 | 0.04539 | 0.07011 |

Closed below the set point: True. Opens above it: True. Mass split conserved
to \(< 10^{-15}\) kg/s at every point: True (asserted, not observed).

The interesting column is \(p_3 = 2.1\) bar: the wastegate is only 5 % open but
carries 15 % of the exhaust, because it is a large low-restriction orifice in
parallel with a small choked turbine nozzle. That is the behaviour that makes a
wastegate control loop well-conditioned, and it is the reason the split is
modelled explicitly rather than as a bleed on the turbine area.

**Failure modes.** Cooler applied before the compressor (i.e. to \(T_0\))
instead of after → \(T_2\) unchanged and this table flat. Wastegate flow
computed with the turbine area → the conservation row still passes, but the
split collapses to 50/50 at every pressure and the 15 % bypass at 2.1 bar
disappears. Wastegate area proportional to
\(p_3\) instead of \(p_3 - p_{wg,open}\) → nonzero bypass at 1.2 bar and a
boost leak at idle.

---

## 9. K-Series — Kinematics, Multi-Cylinder Dynamics, Valvetrain & 3D Coupling

Every number below was produced by `verification/t_c.py` (reproducible with
`python3 verification/t_c.py --json verification/k_results.json`, ~11 s total)
and corresponds directly to `ENGINE_SOLVER_SPEC.md` §6. Measured values are
quoted alongside hard pass/fail thresholds so a C99 port can be verified metric
by metric.

| Test | What it proves | Reference | Hard tolerance |
|---|---|---|---|
| K1 | Exact slider-crank geometry, `e_pin` TDC/BDC shift, analytical derivatives | `V_max/V_min = CR`, 4th-order central FD (`h = 1e-3 rad`) | `CR` rel ≤ `1e-12`; `ds/dth, d2s/dth2, dphi/dth` FD4 err ≤ `1e-10` |
| K2 | Constant-`omega` inertia work = 0; free-spin Lagrangian energy conservation | Periodic trapezoid integral = 0; `E_k = 0.5*J_eff*omega^2` invariant + neg control | `|int tau_inertia dth| <= 1e-12 J`; `max |dE|/E0 <= 1e-9` over 10 rev (`osc >= 5%`) |
| K3 | 4-stroke torque–power/IMEP identity & shared-pin V8 vector load | `mean(tau_gas) == IMEP*V_d/(4*pi)`; vector sum vs scalar neg control | rel err ≤ `1e-10`; scalar sum overstates shared-pin load; torque consistency ≤ `1e-11` |
| K4 | Multi-cylinder shaking balance (10 layouts; I6, I4, V8) & Phase-2 torsion | Analytic harmonic cancellation, `4*m_rec*r*w^2*lambda`, Gershgorin bound | I6 all ≤ `1e-12`; I4 `F1 <= 1e-12`, `F2` within 2% exact / `1e-12` Fourier; V8 CW `F1, M1 <= 1e-12` |
| K5 | Valvetrain `C^2` endpoint smoothness & analytical vs numerical valve-float RPM | `L = dL = d2L = 0` at `IVO/IVC/EVO/EVC`; cam-nose float speed; PTV overlap | endpoints ≤ `1e-12`, `min(L) >= 0`; float RPM err ≤ `0.1%`; `0 < PTV < recess` |
| K6 | Crankshaft transient & frame-rate bit-determinism + Petroff + `PoseFrame` | 0 RPM start→idle→load→coastdown; 30/60/144 Hz + jitter Neumaier accumulator | 0 NaN, 0 coastdown chatter; `max |dtheta| == 0.0`, `max |domega| == 0.0`; Petroff ≤ `1e-14` |

### 9.1 K1 — Slider-crank geometry & derivatives (`e_pin = 0` and `1.5 mm`)

**Case.** Bore \(B = 0.086\) m, stroke \(S = 0.086\) m (\(r = 0.043\) m),
conrod \(l = 0.143\) m, \(\mathrm{CR} = 10.5\). Evaluated across 720 uniform
angles \(\theta \in [0, 2\pi)\) for both \(e_{\text{pin}} = 0\) and
\(e_{\text{pin}} = 1.5\times10^{-3}\) m, comparing exact analytical
\(ds/d\theta\), \(d^2s/d\theta^2\), \(d\phi/d\theta\), \(d^2\phi/d\theta^2\)
against 4th-order central finite differences (\(h = 10^{-3}\) rad).

**Metrics.**

| Metric | `e_pin = 0` | `e_pin = 1.5 mm` | Tolerance |
|---|---|---|---|
| \(\theta_{\text{TDC}}\) / \(\theta_{\text{BDC}}\) (deg) | 0.000000 / 180.000000 | 0.462068 / 180.859469 | exact shifted extrema |
| \(V_{\max}/V_{\min}\) | 10.500000000000 | 10.500000000000 | rel err ≤ `1e-12` (1.69e-16 / 2.88e-15) |
| \(\|ds/d\theta\|_{\text{TDC},\text{BDC}}\) | 0.0 / 3.68e-18 | 5.42e-20 / 5.64e-18 | ≤ `1e-13` |
| \(\max\|ds/d\theta - \mathrm{FD4}\|/r\) | 1.273e-12 | 1.088e-12 | ≤ `1e-10` |
| \(\max\|d^2s/d\theta^2 - \mathrm{FD4}\|/r\) | 5.040e-13 | 5.209e-13 | ≤ `1e-10` |
| \(\max\|d\phi/d\theta - \mathrm{FD4}\|\) | 1.519e-13 | 1.609e-13 | ≤ `1e-10` |
| \(\max\|d^2\phi/d\theta^2 - \mathrm{FD4}\|\) | 1.800e-13 | 1.761e-13 | ≤ `1e-10` |
| geometric closure residual \(/l^2\) | 5.090e-16 | 5.090e-16 | ≤ `1e-14` |

**Failure modes.**
- Ignoring TDC/BDC shift when \(e_{\text{pin}} \neq 0\) → \(V_{\max}/V_{\min} \neq \mathrm{CR}\) and non-zero piston velocity at assumed TDC.
- Sign slip in \(D'(\theta)\) or \(D''(\theta)\) → FD4 residual jumps to \(O(10^{-1})\).

### 9.2 K2 — Inertia work & free-spin energy conservation

**Case A (constant \(\omega = 4000\text{ rpm} = 418.879\text{ rad/s}\)).** Single
cylinder (\(m_p = 0.35\) kg, \(m_{\text{rod}} = 0.50\) kg, \(l_c/l = 0.30\)),
integrate \(\tau_{\text{inertia}}(\theta, \omega)\) over \([0, 2\pi)\) with 720
periodic trapezoidal nodes for \(e_{\text{pin}} = 0\) and \(1.5\text{ mm}\).

**Case B (free-spin frictionless slider-crank).** Single cylinder
(\(e_{\text{pin}} = 1.5\text{ mm}\), \(m_p = 0.38\) kg, \(m_{\text{rod}} = 0.52\) kg,
low \(J_{\text{crank}} = 0.0035\) kg·m² so \(\omega(\theta)\) oscillates
visibly), \(p \equiv p_{\text{atm}}\), \(\tau_{\text{load}} = \tau_{\text{fric}} = 0\),
\(\omega_0 = 200.0\) rad/s, integrated over 10 revolutions via fixed-step RK4
(\(\Delta t = 5\times10^{-5}\) s, 6649 steps). Negative control omits
\(-0.5\,(dJ_{\text{eff}}/d\theta)\,\omega^2\).

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| K2a `1cyl_e0` \(\lvert\int_0^{2\pi} \tau_{\text{inertia}}\,d\theta\rvert\) | 2.598e-14 J (peak 108.20 N·m) | ≤ `1e-12` J |
| K2a `1cyl_e1p5mm` \(\lvert\int_0^{2\pi} \tau_{\text{inertia}}\,d\theta\rvert\) | 7.230e-14 J (peak 108.92 N·m) | ≤ `1e-12` J |
| K2b \(E_0 = \tfrac{1}{2}J_{\text{eff}}(0)\omega_0^2\) | 83.4629 J | — |
| K2b \(\max \lvert E_k(\theta) - E_0\rvert / E_0\) (10.00 rev) | 5.849e-11 | ≤ `1e-9` |
| K2b \(\omega\) range (non-vacuity check) | `[178.124, 200.003]` rad/s (10.94% swing) | swing ≥ 5% |
| K2b **negative control** (dropped \(\tau_{\text{inertia}}\)) | 2.607e-1 (26.07% drift in 1 rev) | must exceed `5e-2` |

**Failure modes.** Dropping \(-0.5(dJ_{\text{eff}}/d\theta)\omega^2\) or flipping
its sign → energy drifts by 26% (or doubles oscillation) while constant-\(\omega\)
integral checks still pass if coded independently.

### 9.3 K3 — Torque–power, IMEP & shared-pin V8 vectors

**Case A (4-stroke identity).** Smooth fired 720° cycle pressure trace on the
reference cylinder at 3000 rpm (1440 nodes), evaluated for \(e_{\text{pin}} = 0\)
and \(e_{\text{pin}} = 1.5\text{ mm}\).

**Case B (shared-pin 90° V8 vector sum vs scalar negative control).**
Cylinders 1 (\(+45^\circ\)) and 2 (\(-45^\circ\)) sharing crankpin 0
(\(\psi_0 = +45^\circ\), \(B = 0.092\) m, \(S = 0.086\) m, \(l = 0.152\) m,
\(m_p = 0.38\) kg, \(m_{\text{rod}} = 0.54\) kg) at 6000 rpm across 720 angles
over \(4\pi\).

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| K3a `e_0` \(W_{\text{ind}}\) / IMEP / \(\overline{\tau_{\text{gas}}}\) | 274.6632 J / 5.4981 bar / 21.857002 N·m | — |
| K3a `e_0` torque identity rel err / power identity rel err | 1.625e-16 / 2.649e-16 | ≤ `1e-10` |
| K3a `e_1p5mm` \(W_{\text{ind}}\) / IMEP / \(\overline{\tau_{\text{gas}}}\) | 276.2235 J / 5.5290 bar / 21.981168 N·m | — |
| K3a `e_1p5mm` torque identity rel err / power identity rel err | 0.000e+00 / 1.317e-16 | ≤ `1e-10` |
| K3b V8 shared-pin peak vector magnitude | 26 008.95 N | — |
| K3b **negative control** scalar magnitude sum peak | 27 273.46 N (+4.86% peak; +77.60% max angle) | scalar must exceed vector (>2% peak, >25% max angle) |
| K3b shared-pin tangential torque consistency \(r(\mathbf{F}_{\text{shared}}\cdot\hat{\mathbf{e}}_t)\) vs \(\sum\tau_k\) | 4.926e-13 | ≤ `1e-11` |

**Failure modes.** Missing minus sign on `-(p - p_atm)*A_p*(ds/dtheta)` → negative
IMEP torque; scalar-adding bank pin forces or using `0.35*F_inertia` shortcut →
overstates peak shared-pin load and breaks pin-torque identity.

### 9.4 K4 — Multi-cylinder shaking balance

**Case.** Reference geometry \(B = 0.086\) m, \(S = 0.072\) m (\(r = 0.036\) m),
\(l = 0.200\) m (\(\lambda = 0.180\)), \(m_p = 0.35\) kg, \(m_{\text{rod}} = 0.45\) kg.
All 10 layouts (`1CYL, I2, V2, I3, I4, V4, I5, I6, V6, V8`) validated for
crankpin/firing-order phase consistency; balance metrics evaluated at
\(\omega = 75.0\) rad/s (~716 rpm, plus relative balance check at 5000 rpm).
Phase-2 torsional crankshaft Gershgorin bound checked on a 4-throw I4 + flywheel
(\(J_{\text{throw}} = 0.008\), \(J_{\text{fw}} = 0.14\) kg·m², \(k_t = 3.5\text{–}4.2\times10^5\) N·m/rad).

**Metrics.**

| Layout | Metric | Measured | Tolerance |
|---|---|---|---|
| I6 (`1-5-3-6-2-4`) | max primary force \(F_1\) / secondary force \(F_2\) | 4.72e-13 N / 8.53e-14 N | ≤ `1e-12` N |
| I6 (`1-5-3-6-2-4`) | max primary couple \(M_1\) / secondary couple \(M_2\) | 7.16e-15 N·m / 8.88e-16 N·m | ≤ `1e-12` N·m |
| I6 (`1-5-3-6-2-4`) | max exact couple / 5000 rpm relative \(F_1\) | 8.88e-15 N·m / 4.64e-15 | ≤ `1e-12` N·m / ≤ `1e-14` |
| I4 (`1-3-4-2`) | max primary force \(F_1\) / couples \(M_1, M_2\) | 4.56e-13 N / 3.55e-15, 4.44e-16 N·m | ≤ `1e-12` N / N·m |
| I4 (`1-3-4-2`) | 2nd-harm model vs \(4m_{\text{rec}}r\omega^2\lambda = 70.7130\) N | 70.7130 N (rel err 0.00e+00) | exact (`<= 1e-12`) |
| I4 (`1-3-4-2`) | exact non-approx slider peak / exact DFT 2nd harm | 71.8872 N (+1.660%) / 71.2946 N (err 0.00e+00) | ≤ 2% vs \(4m_{\text{rec}}r\omega^2\lambda\); exact DFT ≤ `1e-12` |
| V8 (`90°`, CW) | max primary \(F_1\) / secondary \(F_2\) / primary couple \(M_1\) | 7.34e-13 N / 1.39e-13 N / 3.83e-14 N·m | ≤ `1e-12` N / N·m |
| V8 (**neg ctrl**) | primary couple \(M_1\) without counterweights | 71.40 N·m | > 50 N·m |
| Phase-2 torsion | Gershgorin \(\omega_{\max}\) bound / RK4 \(\Delta t_{\text{lim}}\) | 13 228.76 rad/s / 2.138e-4 s | explicit stability bound |

**Failure modes.** Wrapping `pin_phase_k` via `radians(deg) % (2*pi)` instead
of modulo 360° prior to radian conversion introduces `~1e-15` rad drift, inflating
5000 rpm cancellation residuals above `1e-12`; omitting V8 counterweights leaves
a large unbalanced primary rocking couple.

### 9.5 K5 — Valvetrain \(C^2\) smoothness & float RPM

**Case.** Intake (`IVO = 365°`, `dur_in = 215°`, `L_max_in = 0.010 m`) and exhaust
(`EVO = 140°`, `dur_ex = 215°`, `L_max_ex = 0.0095 m`) with `F_preload = 280 N`,
`k_s = 45000 N/m`, `m_vt = 0.110 kg`, `recess_clear = 2.200 mm`. Numerical float
RPM located via 60-step bisection on a 0.25° crank-angle grid. PTV clearance
verified on an active 50° overlap cam (`IVO = 335°`, `EVO = 170°`) with a zero-recess
negative control.

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| Endpoint `L, dL/dth, d2L/dth2` at `IVO, IVC, EVO, EVC` | ≤ `1.37e-44` m, `3.94e-30` m/rad, `7.57e-16` m/rad² | ≤ `1e-12` |
| Minimum lift across `[0, dur]` | `0.000e+00` m | ≥ `0.0` (hard) |
| Analytical critical valve-float RPM | `5958.6335` rpm | — |
| Numerical grid-crossing float RPM | `5958.6335` rpm (rel err `0.000e+00`) | ≤ `0.1%` |
| Active-overlap min PTV clearance | `1.303` mm (`0.001303` m) | `0 < PTV < 2.200 mm` |
| **Negative control** (zero recess overlap) | `-0.897` mm (`SIM_WARN_PTV_CONTACT`) | `< 0.0` |

**Failure modes.** Wrong sign on cam nose inertia (`F_preload + k_s*L - m_vt*(+d2L/dt2)`)
falsely predicts float on the opening ramp instead of the cam nose; half-sine lift
leaves non-zero `dL/dth` at IVO/IVC/EVO/EVC (`~1e-2` m/rad), failing endpoint `C^2` checks.

### 9.6 K6 — Crankshaft transient & frame-rate determinism

**Case.** 4-cylinder flat-plane I4 (`1-3-4-2`, `B = S = 0.086 m`, `l = 0.143 m`,
`e_pin = 1.0 mm`, `J_crank = 0.16 kg·m²`) simulated over 10.0 s at fixed
\(\Delta t_{\text{fixed}} = 0.0005\) s (20 000 RK4 steps, no `omega` clamping inside
stages):
- `0.00–0.85 s`: 0 RPM starter cranking (`tau_stall = 120 N·m`, `omega_free = 45 rad/s`), fueling enables at `0.45 s`
- `0.85–3.00 s`: fired idle (`p_man = 0.42 bar`)
- `3.00–5.00 s`: dyno load step (`+14 N·m` brake + `0.0008 * omega * |omega|` viscous)
- `5.00–10.00 s`: fuel-cut coastdown (`p_man = 0.32 bar`) to rest

Run four times under `30 Hz`, `60 Hz`, `144 Hz`, and mixed-jitter frame-delta
streams via the Neumaier compensated host accumulator (§6.3.3). Also verifies
the Petroff journal bearing identity (`mu = 0.012 Pa·s`, `omega = 200 rad/s`,
`D = 0.052 m`, `L = 0.024 m`, `c = 30 um`) and `PoseFrame` export (`32` doubles).

**Metrics.**

| Metric | Measured | Tolerance |
|---|---|---|
| Total fixed physics steps (`dt_fixed = 0.0005 s`) | 20 000 across all 4 frame streams | exact equality |
| RPM trajectory `(0.5 / 1.0 / 2.5 / 3.0 / 4.5 / 5.0 / 7.5 / 10.0 s)` | `443.4 / 776.7 / 1566.7 / 1769.9 / 566.2 / 490.8 / 1.1e-20 / 8.85e-31` rpm | crank > 150; idle > 900; load drops > 100 without stall; final < 1.0 |
| `max |theta_diff|` across 30 / 60 / 144 Hz & mixed jitter | `0.0` rad | `== 0.0` (bit-identical) |
| `max |omega_diff|` across 30 / 60 / 144 Hz & mixed jitter | `0.0` rad/s | `== 0.0` (bit-identical) |
| Coastdown zero crossings after `t = 5.5 s` / NaN count | `0` / `0` | hard `0` / `0` |
| Petroff `T` / `P` / `N_rps^2` identity rel err | `0.212032` N·m / `42.4064` W / `0.00e+00` | ≤ `1e-14` |
| `PoseFrame` buffer size (4 cylinders × 8 doubles) | `32` doubles | exact `4 * POSE_STRIDE` |

**Failure modes.** Clamping `omega` inside intermediate RK4 stages destroys
4th-order accuracy; naive `t_wall += frame_dt` summation misses step 20 000 at
30 Hz (`-2.49e-14 s` drift) while 60/144 Hz execute it (`max_dtheta != 0`);
unregularized Coulomb friction causes sign chatter near 0 RPM during coastdown.

---

## 10. E-Series — ECU Digital Twin, Trigger Wheels, Sensors, Actuators & System Coupling

Every number below was measured directly by `verification/t_d.py` (reproducible with
`python3 verification/t_d.py --json verification/e_results_A7.json`, `11.292 s` total)
and corresponds directly to `ENGINE_SOLVER_SPEC.md` §7.

| Test | What it proves | Reference | Hard tolerance |
|---|---|---|---|
| E1 | `60-2`, `36-2`, `36-1`, `36-2+1` crank + cam sync over `100` rev (cranking accel & `6000 RPM`), RPM err & fault recovery | Exact crank/cam timestamps; injected dropped + extra pulse; `0 RPM` guard | teeth exact (`5800/3400/3500/3500`); lock ≤ `1` rev; false gaps = `0`; RPM err ≤ `0.1%`; fault re-lock |
| E2 | `16×16` Speed-Density VE exactness/clamp, Aquino `X-tau` film conservation, CRDI smoke clamp, rev cut & `0.0 s` dwell | Exact bilinear/clamp; analytic `X-tau` mass balance; uncompensated neg control; CRDI flow identity | VE err ≤ `1e-14`; `X-tau` mass err ≤ `1e-12`; comp AFR ≤ `0.5%` (neg ctrl ≥ `15%`); CRDI dwell == `0.0 s` |
| E3 | 1st-order sensor lag step response (`63.212% @ tau_s`), `0–5 V` / `0–3.3 V` OOR & dual-TPS faults, `[10°, 60°]` knock gate | Exact `1 - exp(-1)` analytical response; injected voltage faults; swept knock bursts | lag err ≤ `1e-12`; OOR/TPS faults = `True`; outside knock window == `0.0`; PRNG diff == `0.0` |
| E4 | Anti-windup filtered-derivative PID: ETC step (`10→80→15%` + limp), Idle `+10 N·m` step, Boost `2.0 bar` `A_wg_cmd` | 2nd-order DC throttle servo; coupled 4-cyl idle plant; TurboPlant + passive wastegate neg ctrl | ETC OS ≤ `5%` & zero ss err; Idle `850 ± 15 RPM`; Boost `2.0 bar` err ≤ `0.5%` & OS ≤ `5%` |
| E5 | Safe-Boot OFF (`all actuators == 0.0`), coupled multi-module bit-determinism (`30/60 Hz` & repeat) & perf timing | Coupled 8-step `SimState` (`20 000` steps, `5.0 s`), SHA-256 across state & telemetry | Safe-Boot all `0.0`; `max_diff == 0.0`; identical SHA-256; `0` NaN |

---

### 10.1 E1 — Trigger wheel accuracy, phase lock & fault recovery

**Case A (`100` revolutions, `dt = 0.0002 s`).** All four wheels (`60-2`, `36-2`,
`36-1`, `36-2+1`) evaluated over `100` full revolutions under both rapid
cranking-to-redline acceleration (`200 -> 1200 -> 6000 RPM`, `C^infty` velocity
profile) and steady `6000 RPM`, with half-speed cam pulse at `180°`.

**Case B (zero-RPM safety & injected fault recovery on `60-2`).** Zero-RPM step
followed by `3000 RPM` run injecting one dropped tooth and one spurious mid-slot
noise pulse.

**Metrics (`e_results_A7.json`).**

| Wheel pattern | Physical teeth (`100` rev) | Crank / `720°` sync lock | Cranking accel max RPM err | Steady `6000 RPM` err | False gaps | Tolerance |
|---|---|---|---|---|---|---|
| `60-2` | `5800 / 5800` | `1.000` / `1.000` rev | `0.00614%` | `1.888e-10%` | `0` | exact count, ≤ `1.0` rev, ≤ `0.1%`, `0` bad |
| `36-2` | `3400 / 3400` | `1.000` / `1.000` rev | `0.00157%` | `1.555e-10%` | `0` | exact count, ≤ `1.0` rev, ≤ `0.1%`, `0` bad |
| `36-1` | `3500 / 3500` | `1.000` / `1.000` rev | `0.00157%` | `1.555e-10%` | `0` | exact count, ≤ `1.0` rev, ≤ `0.1%`, `0` bad |
| `36-2+1` | `3500 / 3500` | `1.000` / `1.000` rev | `0.00918%` | `2.554e-10%` | `0` | exact count, ≤ `1.0` rev, ≤ `0.1%`, `0` bad |

- **Fault & zero-RPM guard:** `zero_rpm_safe = True` (`0` teeth, `0.0 rad/s`, `ECU_SYNC_NONE`), `sync_loss_flagged = True` (`SIM_WARN_SYNC_LOSS`), `sync_loss_count = 2`, `recovered_full_720 = True`.

---

### 10.2 E2 — Speed-density `16×16` VE, Aquino `X-tau` & CRDI fueling

**Case A (`16×16` lookup & Speed-Density).** Corners, midpoints, arbitrary
interior point `(3123.45 RPM, 137 kPa)`, below-min clamp, above-max clamp, and
ideal-gas air mass calculation.

**Case B (Aquino `X-tau`, `X = 0.45`, `tau_ww = 0.25 s`, `dt = 0.001 s`).** Tip-in
(`0.0015 -> 0.0040 kg/s` in `50 ms`) and tip-out (`0.0040 -> 0.0020 kg/s` in `150 ms`).

**Case C (CRDI diesel).** High torque request `80 mg` against `m_air = 650 mg`
(`phi_smoke = 0.85`), over-rev at `4900 RPM >= 4800 RPM`, and light load `20 mg`.

**Metrics (`e_results_A7.json`).**

| Metric | Measured | Hard tolerance |
|---|---|---|
| `16×16` VE max bilinear err (corners / midpoints / interior) | `0.000e+00` (`0.0`) | ≤ `1e-14` |
| `16×16` axis edge clamping err (`low` / `high`) & SD air err | `0.0` / `0.0` / `0.0` | ≤ `1e-14` |
| Aquino film mass conservation rel err (`comp` / `uncomp`) | `1.929e-15` / `3.345e-14` | ≤ `1e-12` |
| Aquino compensated tip-in/out max AFR excursion | `0.0998%` (`lambda in [0.9991, 1.0010]`) | ≤ `0.5%` |
| **Negative control** uncompensated `X-tau` excursion | `34.212%` (`lambda in [0.7495, 1.3421]`) | ≥ `15.0%` |
| CRDI smoke-limit clamp (`80 mg` req -> `m_f_cmd`) | `38.1034 mg == 38.1034 mg` (`t_inj = 1.8120 ms`) | exact clamp (`<= 1e-12`) |
| CRDI redline cut (`4900 RPM`) / light-load `t_inj` | `0.0000 mg` (`t_inj = 0.0 s`) / `1.1738 ms` | `== 0.0` at redline |
| CRDI ignition coil dwell (`max_coil_dwell_s` all cases) | `0.0 s` | `== 0.0 s` strictly |

---

### 10.3 E3 — Sensor lag, electrical OOR bounds & knock windowing

**Case.** Step `0 -> 1.0` on `tau_s = 0.050 s` over `100` steps (`dt = 0.5 ms`) and
single step (`dt = tau_s`), voltage fault injection across 5V (`<0.2V`/`>4.8V`),
3.3V battery divider (`<0.132V`/`>3.168V`), dual-track TPS mismatch (`V1+V2 = 5.6V`),
and `720°` knock window sweep inside/outside `[10°, 60°] ATDC`.

**Metrics (`e_results_A7.json`).**

| Metric | Measured | Hard tolerance |
|---|---|---|
| Step response at `t = tau_s` (`100` steps vs `1 - exp(-1)`) | `0.6321205588285558` (`err = 1.887e-15`) | ≤ `1e-12` |
| Exact single-step ZOH error at `dt = tau_s` | `0.000e+00` (`0.0`) | ≤ `1e-12` |
| OOR `<0.2V`/`>4.8V`, 3.3V divider & dual-TPS redundancy | `oor_faults_ok = True` (`x_safe` fallback) | all faults tripped |
| All 9 sensor channels nominal accuracy & `xorshift64*` diff | `all_9_channels_ok = True`, `prng_noise_diff = 0.0` | exact determinism |
| Knock gate outside `[10°, 60°]` ATDC (`10` angles) | `0.0` | `== 0.0` strictly |
| Knock gate inside `[10°, 60°]` ATDC (`2.5` input) | `2.5000` (`err = 0.0`) | `== 2.50` |

---

### 10.4 E4 — Closed-loop PID stability & anti-windup

**Case A (ETC H-bridge step `10% -> 80% -> 15%` + limp spring).** 2nd-order DC
throttle motor (`dt = 0.001 s`), followed by zero-duty mechanical return to `7.0%`.

**Case B (Idle ISC `+10 N·m` step).** Coupled 4-cyl engine stabilized at `850 RPM`
idle (`2.2..2.6 s`), then subjected to `+10 N·m` accessory load (`2.6..4.6 s`).

**Case C (Boost PID `2.0 bar` via `TurboState.A_wg_cmd`).** Closed-loop turbo
spool with cracking feedforward vs passive wastegate (`A_wg_cmd = -1`) negative control.

**Metrics (`e_results_A7.json`).**

| Metric | Measured | Hard tolerance |
|---|---|---|
| ETC overshoot (`10%->80%` / `80%->15%`) | `0.585%` / `1.526%` | ≤ `5.0%` |
| ETC 2% settling time (`up` / `down`) & steady err | `0.095 s` / `0.082 s` (`ss_err = 7.82e-7`) | ≤ `0.16 s` / ≤ `1e-3` |
| ETC saturation without windup / `7%` limp spring err | `saturated = True` (`max_int = 0.30 <= 0.30`) / `1.311e-5` | bounded integral / ≤ `1e-4` |
| Idle RPM (`pre-load` / `+10 N·m` settled / `droop`) | `854.90` / `849.28 RPM` (`err = 0.722 RPM`, `droop = 738.6 RPM`) | `850 ± 15 RPM` |
| Boost PID `A_wg_cmd` (`2.0 bar` target) | `1.9973 bar` (`err = 0.137%`, peak `2.0287 bar`, `OS = 2.91%`) | err ≤ `0.5%`, OS ≤ `5.0%` |
| **Negative control** passive wastegate (`A_wg_cmd < 0`) | `3.0849 bar` | overboosts > `2.15 bar` |

---

### 10.5 E5 — End-to-end determinism, safe-boot contract & performance budget

**Case.** Safe-boot verification (`ecu.enabled = False` at `0 RPM` for `40` steps)
followed by full coupled 4-cyl + Turbo + ECU run (`5.0 s`, `20 000` steps at
`dt_fixed = 0.00025 s`, starter -> idle -> `+10 N·m` load -> WOT boost) across
two identical `60 Hz` runs and one `30 Hz` host frame-delta cadence via the
Neumaier compensated accumulator.

**Metrics (`e_results_A7.json`).**

| Metric | Measured | Hard tolerance |
|---|---|---|
| Safe-Boot OFF (`inj`, `dwell`, `etc_duty`, `wg_duty`, `A_wg_cmd`) | All `0.0`, `SIM_WARN_SAFE_BOOT` set, `ECU_SYNC_NONE`, `0` div0/NaN | all `== 0.0` strictly |
| State vector diff (`repeat` / `telem` / `30 Hz vs 60 Hz`) | `0.0` / `0.0` / `0.0` | `== 0.0` (bit-identical) |
| SHA-256 (`run1` / `run2` / `30 Hz`) | `922e830892024cf1...` (identical across all 3) | exact bit equality |
| Coupled final telemetry (`5.0 s`, `0` NaN) | `0` NaN, `4112.42 RPM`, `MAP = 1.4890 bar`, `turbo = 109 275 RPM` | `0` NaN, `ECU_SYNC_FULL_720` |
| Python reference throughput (`20 000` steps) | `2.858 s` (`142.88 us/step`, `1.750×` real-time on 1 core) | Tier A budget ≤ `120 s` |

---

## 11. CI integration

All four verified workstreams (**P, T, K, and E**) execute in CI with zero optional dependencies (pure Python stdlib reference scripts for verification, transitioning to identical C99 native + Emscripten WASM binary gates):

| Item | Requirement |
|---|---|
| Workstream scripts | `verification/t_a.py` (**P**), `verification/t_b.py` (**T**), `verification/t_c.py` (**K1–K6**), `verification/t_d.py` (**E1–E5**) |
| Runtime budget (Tier A) | **P1, P2, P3a, P4a, P4b, P5**, **T1–T5**, **K1–K6** (`~10.9 s`), **E1–E5** (`~11.3 s`) — all Tier A checks ≤ `120 s` on one core |
| Runtime budget (Tier B) | `P1b`, `P3b` full 1 Hz sweep (`40–300 Hz`) and multi-seed Monte Carlo sensor sweeps ≤ `20 min`, nightly only |
| Artifacts | JSON reports (`verification/k_results.json`, `verification/e_results_A7.json`, P/T JSONs) with measured values, tolerances, and PASS/FAIL |
| Regression gate | Every tolerance failure fails CI; tolerances may be tightened only with a linked physical justification |
| Reproducibility | Zero OS entropy; `xorshift64*` seeded PRNG with `noise_std = 0.0` default; fixed grids, tables (`16×16`), and CFL/timestep schedules |
| Platforms | Linux x86-64 C99 (`-O2`, strict IEEE-754 float64, **no** `-ffast-math`); Emscripten WASM at `-O2` with matching compiler flags |
| Determinism check | **P4b B6**, **K6** (`30/60/144 Hz`), and **E5** (`30/60 Hz` + repeat) SHA-256 hashes must match bit-for-bit (`max diff == 0.0`) both in-process and across native C99 vs WASM |

---

## 12. Phase 3–5C & Workstream A / B Integration Verification Suites

Beyond the core solver workstreams (**P, T, K, E**), every integration phase and Workstream A/B runtime gate has a dedicated zero-allocation C99 or Node.js harness wired through `Makefile`:

| Suite / Gate | Source / Script | Makefile Target | Verified Scope & Acceptance Criteria |
|---|---|---|---|
| **Phase 3A Coupled 0D+1D** | `tests/test_coupled_3a.c` | `make test_3a` | `C3A-1` SI I4 0D+1D (`0` NaNs, peak pressure, intake/exhaust runner wave delta-P), `C3A-2` CRDI 0D+1D (ignition dwell & compression autoignition), `C3A-3` `30 Hz` vs `60 Hz` step-count, state `max_diff`, and SHA-256 bit-identity |
| **Phase 3B 4 kHz Audio Tap** | `tests/test_audio_3b.mjs` | `node tests/test_audio_3b.mjs` | Validates `4 kHz` `g_audio_ring` emission, DC-blocker high-pass convergence (`abs(dc) < 0.02`), RPM firing-frequency scaling, V8 bank asymmetry, and speed fade gating across layouts |
| **Phase 4A Universal Core** | `tests/test_universal_4a.c` | `make test_4a` | `U4A-1` all `10` layouts (`LAYOUT_1CYL..V8`), `U4A-2` all `6` fuel systems (`ECU_MODE_SI_PFI..CI_PDE_EUI`) + Multi-Wiebe burn monotonicity & evaporation cooling, `U4A-3` `I5` + CRDI/VE rotary `30/60 Hz` SHA-256 determinism |
| **Phase 4B SIL Socket Bus** | `tests/test_sil_4b.c` | `make test_4b` | `S4B-1` OEM `60-2` vs Custom `36-1` VR triggers at `3000 RPM`, `S4B-2` all `6` registered SIL sensors live over `1.0 s`, `S4B-3` `SOCK_FAULT_SHORT_GND/VBATT/OPEN` injection, recovery, and `30/60 Hz` determinism |
| **Phase 4C Actuators** | `tests/test_actuator_4c.c` | Standalone `/tmp` build | `A4C-1` Ignition coil `L/R` current vs analytical exponential + `>15 kV` secondary flyback, `A4C-2` Solenoid vs Piezo injector `t90` response, `A4C-3` ETC H-bridge return-spring limp settle on fault |
| **Phase 4E Part Faults** | `tests/test_faults_4e.c` | Standalone `/tmp` build | `F4E-1` Cyl-0 stuck ring blow-by compression loss, `F4E-2` Cyl-1 valve leak, `F4E-3` Cyl-2 clogged injector, `F4E-4` Wastegate stuck open vs stuck closed MAP differential |
| **ECU Unit Suites** | `tests/test_ecu_foundation.c`, `tests/test_ecu_control.c` | Standalone `/tmp` builds | Foundation (`ECU-1..3`: `60-2+CMP` full sync, ADC/TPS/CLT DTC+MIL+Limp+Clear, `1/10/100 ms` scheduler & `60 ms` WDT reset) and Control (`ECUC-1..3`: VE/Ign/dwell maps, `-15%` O2 STFT/LTFT learning, Idle + WG PIDs, CRDI SCV rail tracking & `2500 RPM`/`0.25` ETC limp) |
| **Block/Head & Knock Mode** | `tests/test_block_head.c` | Standalone `/tmp` build | Block/head thermal soak, bore thermal expansion, gasket warpage blow-out, torn mount vibration, and dynamically substepped structural knock acceleration stability |
| **Phase 5C Closed-Loop** | `tests/test_phase5c_closed_loop.c` | `make test_5c` | `CL5C-1` crank-to-idle convergence (`<=1.0 s` sync, `800 RPM` idle, `+12 N·m` A/C load recovery), `CL5C-2` harness CLT (`P0118`) + TPS (`P0122`/`P2135`) DTC confirm + freeze-frame + limp derate (`ETC <= 0.25`) + clear, `CL5C-3` `MasterClock` `50us/1ms/10ms` `memcmp==0` & SHA-256 bit-determinism |
| **WASM Multi-Rate Gate** | `tests/test_wasm_determinism.mjs` | `make test_wasm` | Verifies Emscripten WASM build (`web/engine_core.mjs`) matches `30 Hz` vs `60 Hz` bit-identity and non-NaN telemetry |
| **Native ARM64 WS Server** | `tests/test_native_ws.mjs` | `make test_server` | Verifies offline static HTTP serving (`/index.html`, `/ws_bridge.js`), RFC 6455 SHA-1 handshake, `SIM5` v1 streaming, `1D` runner waves, `20 kHz` scope/`4 kHz` audio deltas, and `P0118`/`P0122` DTCs |
| **Workstream A Gate** | `tests/test_workstream_a.c` | `make test_ws_a` | `WA-1` `PIPE_MIN_RUNNER_CELLS=4` guard + 6-cell SI/CI runner wave dynamics + CFL substep cap `SIM_WARN_CFL_SAT` latch + determinism hash; `WA-2` extended 17-DTC (`ECU_DTC_MAX=18`) faults & limp actions (`P0524, P0340, P0016, P0130/134, P0087, P0351, P0201, P2002`); `WA-3` fault-clear determinism |
| **Workstream B Parity Gate** | `tests/test_ws_wasm_parity.mjs` | `make test_ws_b` | Side-by-side Phase 5C parity run (`web/engine_core.mjs` vs `web/ws_bridge.js` + `engine_ws_server`): `[a]` Boot + pause/single-step/resume, `[b]` Layout/fuel init + `1D=ON` vs `1D=OFF` runner wave check, `[c]` Legacy (`0..7`) + Workstream A (`8..17`: `P0524, P0351, P0087`) DTC confirm, limp-home, Mode `$02` freeze-frame, and `CMD_CLEAR_DTCS` recovery |
| **Core Policy & Doc Check** | `Makefile` (`audit`) & `verification/verify_phase3_5c.py` | `make audit` | Enforces zero `malloc`/`calloc`/`realloc`/`free` across C core + bridge + SIL + sensors, enforces `-fno-fast-math` & `-ffp-contract=off` on native & WASM, and validates `SIM5`/API parity symbol coverage (`1936 B` fixed frame, `20` opcodes, `18` DTC slots) |

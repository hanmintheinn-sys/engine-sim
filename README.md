# Engine-Sim — Unified High-Fidelity 4-Stroke ICE Digital Twin (M10)

Zero-malloc ISO C99 + WebAssembly + Three.js 4-stroke internal combustion engine simulator and virtual ECU diagnostic bench.

## Live Demo (GitHub Pages — Static WASM Mode)
Once GitHub Pages is enabled (`Settings -> Pages -> Source: GitHub Actions`), open:
[Live Demo](https://hanmintheinn-sys.github.io/engine-sim/)

## Key Capabilities (M10 Physical Realism)
- **Drive-by-Wire (DBW) Chain:** Dual-track `APP1/APP2` -> Harness fault model -> ECU ADC plausibility -> closed-loop ETC PID (`[-1, 1]` H-bridge duty) -> 2nd-order RK4 geared DC throttle servo + mechanical limp spring -> `TPS1/TPS2` feedback.
- **1D Euler Gas Dynamics:** Default 8-cell intake & exhaust runners (HLLC + MUSCL + RK2) with Darcy-Weisbach wall friction, convective wall heat transfer, and deterministic conservative `8 -> 6 -> 8` adaptive remapping for `n_cyl >= 8` at high RPM.
- **Thermodynamics & Fuel Film:** NASA-7 species properties, Woschni heat transfer, SI/CI combustion efficiency `eta(lambda, T_wall)`, mass-conserving Aquino X-tau PFI wall-wetting + intake port vapor puddle (`m_port_vap_kg`), and 1D exhaust collector wave audio synthesis.
- **3-Species Exhaust Smoke & DPF Choke:** Carbon-balance Black soot, hydrodynamic ring/PCV/turbo-seal Blue oil mist, gasket/dew-point/HC-mist White smoke, and Darcy-Forchheimer DPF backpressure coupled to post-turbine expansion (`p_post_turb = p_amb + dp_cat + dp_dpf`).
- **Deterministic Parity (M8):** Exact 0-ULP SHA-256 parity between Native ARM64 WebSocket server and Emscripten WASM runtime across 600k-tick (30s) replays.

## Local Build & Verification
```bash
# Build native binaries, Native WS server, and WASM bundle
make all server wasm

# Run zero-malloc & determinism audits
make audit

# Run verification suites
make test_ws_a test_5c test_m2 test_m3 test_m8 test_wave test_m10
```

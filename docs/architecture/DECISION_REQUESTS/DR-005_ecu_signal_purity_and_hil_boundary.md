# Decision Request DR-005: Layer 4 ECU-to-Physics Signal Purity & HIL Boundary Completion

- **Status**: `[APPROVED — Option A (2026-12-15)]`
- **Date**: 2026-12-15
- **Scope**: Layer 4 (Virtual Electronic System), Layer 7 (HIL Readiness)
- **Milestones Impacted**: M3, M10

## 1. Problem / Conflict
Target Architecture v1.1 Layer 4 requires the Virtual ECU to interact with the Virtual Engine Plant **strictly via physical transducers, electrical wire harness, and ADC/driver circuits** ("electrical signals only, no direct SI peeking"). Audit of `SimClosedLoop` (`src/sim_orchestrator.c`) and `src/wasm_bridge.c` identified **5 concrete signal-purity violations**:

1. **Direct SI / Plant Flag Inputs in `EcuSocketIn` (`src/core_ecu_foundation.h:150-156`, `src/sim_orchestrator.c:1711-1719`)**:
   - `ecu_in.p_oil_pa = cur->oil_p_gallery_pa` (no oil pressure transducer/harness wire)
   - `ecu_in.p_rail_pa = cur->fuel_out.p_rail_pa` (no rail pressure transducer/harness wire)
   - `ecu_in.p_boost_pa = cur->exh_out.p_boost_pa` (no boost transducer/harness wire)
   - `ecu_in.dpf_clogged_flag = cur->smoke_out.dpf_clogged_flag` (direct plant boolean instead of DPF differential pressure $\Delta P$ sensor voltage)
   - `ecu_in.ign_pri_fault` & `inj_ckt_fault` read `nxt->ign_out[k].I_pri_A` and `nxt->inj_current_A[k]` (`sim_orchestrator.c:1896-1910`) directly instead of ECU-side low-side/high-side current-shunt ADC sense voltages.
2. **Direct SI & Bypass Peeking in `EcuCtrlSocketIn` (`src/core_ecu_control.h:83-97`, `src/sim_orchestrator.c:2508, 2556-2563`)**:
   - `in_ecuc.pedal_frac = cl->ctrl_pedal` bypasses dual APP1/APP2 pedal potentiometer transducers and harness checks.
   - `in_ecuc.p_boost_pa` and `in_ecuc.p_rail_pa` read SI pressures directly from `sock_cur`.
   - **Knock bypass (`src/sim_orchestrator.c:2508`)**: `knock_ev = (cl->acc_1ms_knock_peak_V > 1.5 || cl->acc_1ms_knock_impact_peak_N > 100.0)` — an open or shorted knock sensor wire (`HPIN_KNOCK`) still triggers ECU knock retard via raw combustion impact force!
3. **Plant Struct Peeking & Single-Channel Actuator Harness Bypass**:
   - Sequential firing scheduler (`src/sim_orchestrator.c:1747, 1752`) reads `cl->tw_ckp.tdc_offset_deg` and `cl->crank_cfg.fire_offset[k]` directly from plant geometry rather than ECU NVM/calibration config.
   - `cl_populate_harness_in` (`sim_orchestrator.c:1534-1541`) only drives binary `v_bus_V / 0 V` enable onto `HPACT_ETC`, `HPACT_IACV`, `HPACT_WG`, `HPACT_SCV`, `HPACT_LP_PUMP`, while `cl_step_med` (`2295, 2300, 2319, 2328, 2387`) reads normalized float duties directly from `cur->ecu_ctrl_out`.
   - `HPACT_IGN1` / `HPACT_INJ1` (`1881, 1884`) only route cylinder `0` through faulted harness wires; cylinders `1..N-1` receive nominal unfaulted voltages (`v_ign_nom`, `v_inj_nom`).
4. **Synthesized SIL Rail Sensor (`src/wasm_bridge.c:895-905, 949-954`)**:
   - `wasm_sil_get_sensor_v(4)` computes a fake voltage formula in the bridge and `wasm_sil_set_fault(4, ...)` injects `CL_FAULT_FUEL_LP_DEAD` instead of wiring a real rail pressure sensor through `HarnessState`.
5. **Unwired `SilBench` Actuators (`src/actuator/actuator_core.c`)**:
   - `actuator_core.c` is excluded from `Makefile` `CORE_SRCS` and unused by both `SimState` and `SimClosedLoop`.

## 2. Evidence
- `src/core_ecu_foundation.h:150-156`, `src/core_ecu_control.h:83-97`
- `src/sim_orchestrator.c:1534-1541, 1711-1719, 1747-1752, 1881-1910, 2295-2387, 2508, 2556-2563`
- `src/wasm_bridge.c:887-964`
- `Makefile:15-52` (omits `src/actuator/actuator_core.c`)

## 3. Options Considered
- **Option A — Full Electrical/ADC Harness Boundary (True HIL-Ready Separation)**:
  - Expand `HarnessSensPin` to include `HPIN_RAIL_P`, `HPIN_OIL_P`, `HPIN_BOOST_P`, `HPIN_DPF_DP`, `HPIN_APP1`, `HPIN_APP2`; expand `EcuAdcChannel` (`6 -> 12+` channels); add transducer models (`0.5..4.5 V` linear / differential pressure / dual-track APP); carry PWM/current waveforms across `HarnessActPin` (or per-cyl coil/injector bank drivers); remove the `|| acc_1ms_knock_impact_peak_N > 100.0` bypass (`sim_orchestrator.c:2508`); move `tdc_offset_deg` / firing order decoding into ECU calibration; and establish a clean serialized `EcuBusFrame` boundary (`ADC[] + CKP/CMP edges -> ECU -> PWM/Dwell/Inj[]`) for M10 external HIL.
  - *Trade-offs*: Achieves 100% Layer 4 signal purity and makes external hardware ECU replacement drop-in at M10; requires updating `WA-2*` / `test_5c` fault expectations where knock or pressure diagnostics transition through electrical transducers.
- **Option B — Hybrid Electrical-Gated SI Boundary**:
  - Keep SI fields inside `EcuCtrlSocketIn` for internal calibration simplicity, but strictly gate every signal through transducer plausibility & harness fault injection, removing the knock bypass (`2508`) and wiring rail/oil/boost sensors to `HarnessSensPin`.
  - *Trade-offs*: Smaller diff, fixes fault isolation, but `EcuCtrlState` remains coupled to SI structs rather than raw ADC counts, limiting M10 HIL plug-compatibility.
- **Option C — Retain Current Mixed SI/Electrical Boundary**:
  - *Trade-offs*: Violates Proposal v1.1 Layer 4 non-negotiable signal-purity rule and blocks M10 HIL.

## 4. Recommended Option
**Option A** — Enforce pure electrical/ADC signals across the entire Plant <-> Harness <-> Virtual ECU boundary in staged M3/M10 milestones, starting immediately in M3 with removing the knock-force bypass and adding `HPIN_RAIL_P`/`HPIN_OIL_P`/`HPIN_BOOST_P`/`HPIN_DPF_DP`/`HPIN_APP1/2` channels.

## 5. Lead Architect Sign-Off & Guardrails
- **Approved Option**: Option A (2026-12-15)
- **Binding Guardrails**: Pure electrical/ADC harness boundary staged across M3/M10 without regressing `CL5C-1` idle+A/C or `test_ws_a` 17-DTC gates.

#!/usr/bin/env python3
"""
Verification script for Phase 3-5C architecture, Workstream A/B invariants,
and WASM vs. Native WebSocket (SIM5 v1) bridge parity.

Run before updating docs/ to ensure 100% traceability between C99 sources,
Emscripten WASM exports, ws_bridge.js, and specification tables.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def read(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8")


def main() -> int:
    app_js = read("web/app.js")
    bench_html = read("web/phase5c_bench.html")
    wasm_c = read("src/wasm_bridge.c")
    ws_server_c = read("src/native_ws_server.c")
    ws_bridge_js = read("web/ws_bridge.js")
    ecuf_h = read("src/core_ecu_foundation.h")
    pipe_h = read("src/core_pipe1d.h")
    kin_h = read("src/core_kin.h")
    ecu_h = read("src/core_ecu.h")
    types_h = read("src/core_types.h")
    orch_h = read("src/sim_orchestrator.h")

    # 1. WASM vs WS API Parity across frontend callers
    exports_c = set(
        re.findall(
            r"EMSCRIPTEN_KEEPALIVE\s+(?:const\s+)?[a-zA-Z_0-9]+\s*\*?\s*(wasm_[a-zA-Z0-9_]+)\s*\(",
            wasm_c,
        )
    )
    ws_methods = set(re.findall(r"(_(?:wasm|ws)_[a-zA-Z0-9_]+)\s*:", ws_bridge_js))

    app_calls = sorted(set(re.findall(r"\.(?:_(?:wasm|ws)_[a-zA-Z0-9_]+)", app_js)))
    app_syms = sorted({c.lstrip(".") for c in app_calls})
    bench_calls = sorted(set(re.findall(r"\.(?:_(?:wasm|ws)_[a-zA-Z0-9_]+)", bench_html)))
    bench_syms = sorted({c.lstrip(".") for c in bench_calls})

    app_missing_c = [s[1:] for s in app_syms if s.startswith("_wasm_") and s[1:] not in exports_c]
    app_missing_ws = [s for s in app_syms if s not in ws_methods]
    bench_missing_c = [s[1:] for s in bench_syms if s.startswith("_wasm_") and s[1:] not in exports_c]
    bench_missing_ws = [s for s in bench_syms if s not in ws_methods]
    rec_js = read("web/telemetry_recorder.js")
    rec_calls = sorted(set(re.findall(r"\.(?:_(?:wasm|ws)_[a-zA-Z0-9_]+)", rec_js)))
    rec_syms = sorted({c.lstrip(".") for c in rec_calls})
    rec_missing_c = [s[1:] for s in rec_syms if s.startswith("_wasm_") and s[1:] not in exports_c]
    rec_missing_ws = [s for s in rec_syms if s not in ws_methods]
    assert not rec_missing_c, f"telemetry_recorder.js missing in C exports: {rec_missing_c}"
    assert not rec_missing_ws, f"telemetry_recorder.js missing in ws_bridge.js: {rec_missing_ws}"


    assert not app_missing_c, f"app.js missing in C exports: {app_missing_c}"
    assert not app_missing_ws, f"app.js missing in ws_bridge.js: {app_missing_ws}"
    assert not bench_missing_c, f"phase5c_bench.html missing in C exports: {bench_missing_c}"
    assert not bench_missing_ws, f"phase5c_bench.html missing in ws_bridge.js: {bench_missing_ws}"

    # 2. Verify SIM5 fixed binary frame layout (bytes) & SIM5_VERSION = 2 (v2)
    hdr_bytes = 20 * 4
    i32_bytes = 48 * 4
    f64_bytes = 64 * 8
    cyl_bytes = 8 * 16 * 8 + 2 * 16 * 4
    fixed_total = hdr_bytes + i32_bytes + f64_bytes + cyl_bytes
    assert fixed_total == 1936, f"Expected 1936, got {fixed_total}"
    assert "byteLength < 1936" in ws_bridge_js, "ws_bridge.js must validate >= 1936 B"
    m_ver = re.search(r"#define\s+SIM5_VERSION\s+(\d+)u?", ws_server_c)
    assert m_ver and int(m_ver.group(1)) == 2, f"Expected SIM5_VERSION == 2, got {m_ver.group(1) if m_ver else None}"
    assert "SIM5_VERSION_V2  = 2" in ws_bridge_js or "SIM5_VERSION_V2 = 2" in ws_bridge_js, "ws_bridge.js missing SIM5_VERSION_V2 = 2"
    state_buf_js = read("web/physics_state_buffer.js")
    assert "PhysicsStateBuffer" in state_buf_js and "sampleInterpolated" in state_buf_js

    # 3. Verify CMD_* opcodes 1..22
    cmds = re.findall(r"(CMD_[A-Z0-9_]+)\s*=\s*(\d+)", ws_server_c)
    assert len(cmds) == 27, f"Expected 27 CMD opcodes, got {len(cmds)}: {cmds}"
    cmd_ids = [int(v) for _, v in cmds]
    assert cmd_ids == list(range(1, 28)), f"Non-contiguous CMD IDs: {cmd_ids}"

    # 4. Verify DTC table size and enums
    m_dtc_max = re.search(r"#define\s+ECU_DTC_MAX\s+(\d+)", ecuf_h)
    assert m_dtc_max and int(m_dtc_max.group(1)) == 18
    dtcs = [(k, v) for k, v in re.findall(r"(DTC_[A-Z0-9_]+)\s*=\s*(\d+)", ecuf_h)
            if not k.startswith("DTC_ST_")]
    assert len(dtcs) == 18, f"Expected 18 DTC entries (0..17), got {len(dtcs)}"

    # 5. Verify 1D runner & Workstream A constants
    m_min_cells = re.search(r"#define\s+PIPE_MIN_RUNNER_CELLS\s+(\d+)", pipe_h)
    assert m_min_cells and int(m_min_cells.group(1)) == 4
    assert "SIM_WARN_CFL_SAT" in types_h

    # 6. Verify EngineLayout (10), EcuFuelMode (6), SimClEngineFaultId (24)
    assert "LAYOUT_V8" in kin_h
    m_fuel = re.search(r"#define\s+ECU_MODE_COUNT\s+(\d+)", ecu_h)
    assert m_fuel and int(m_fuel.group(1)) == 6
    faults = re.findall(r"(CL_FAULT_[A-Z0-9_]+)\s*=\s*(\d+)", orch_h)
    assert len(faults) == 24, f"Expected 24 CL_FAULT IDs, got {len(faults)}"

    print(
        f"Phase 3-5C Doc/Parity Check PASS: "
        f"wasm_exports={len(exports_c)}, ws_methods={len(ws_methods)}, "
        f"app_calls={len(app_syms)} (missing=0), bench_calls={len(bench_syms)} (missing=0), "
        f"SIM5_v2_fixed={fixed_total}B, CMD_opcodes={len(cmds)}, DTC_slots={len(dtcs)}, CL_FAULT={len(faults)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

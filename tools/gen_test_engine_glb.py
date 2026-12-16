#!/usr/bin/env python3
"""
Generate glTF 2.0 (.glb) test engine assemblies (I4, V6 60-deg, V8 90-deg)
in AutoCAD Z-up mm AND Factory Option-A (+X Crank Axial, +Y Up, +Z Exhaust, mm),
plus declarative GEOMETRY_REGISTRY_SCHEMA.json reference manifests.

Queries exact C99/WASM geometry (bore, stroke, conrod, e_pin, bank_angle,
pin_phase, z_pos) from web/engine_core.mjs when Node.js is available, or
uses the exact C99 core_kin.c / sim_init SSOT layout constants offline.
"""
import hashlib
import json
import math
import os
import shutil
import struct
import subprocess

NODE_QUERY = r"""
import createEngineModule from './web/engine_core.mjs';
const m = await createEngineModule();
const out = {};
for (const [name, id] of [['i4', 4], ['v6', 8], ['v8', 9]]) {
  const rc = m._wasm_sim_init(id, 0, 42);
  if (rc !== 0) throw new Error('wasm_sim_init failed for ' + name);
  const n = m._wasm_get_n_cyl();
  const cyls = [];
  for (let k = 0; k < n; k++) {
    cyls.push({
      bank: m._wasm_get_cyl_bank_angle(k),
      pin: m._wasm_get_cyl_pin_phase(k),
      z: m._wasm_get_cyl_z_pos(k),
    });
  }
  out[name] = {
    layoutId: id,
    nCyl: n,
    bore: m._wasm_get_geom_bore(),
    stroke: m._wasm_get_geom_stroke(),
    conrod: m._wasm_get_geom_conrod(),
    ePin: m._wasm_get_geom_e_pin(),
    cyls,
  };
}
process.stdout.write(JSON.stringify(out));
"""

BOX_INDICES = [
    0, 2, 1, 0, 3, 2,
    4, 5, 6, 4, 6, 7,
    0, 1, 5, 0, 5, 4,
    2, 3, 7, 2, 7, 6,
    0, 4, 7, 0, 7, 3,
    1, 2, 6, 1, 6, 5,
]


def query_c99_ssot_fallback():
    """Exact C99 core_kin.c + sim_init layout constants (used if Node.js is absent)."""
    bore, stroke, conrod, e_pin, pitch = 0.086, 0.086, 0.143, 0.001, 0.095
    deg = math.pi / 180.0

    i4_cyls = [
        {"bank": 0.0, "pin": p * deg, "z": (k - 1.5) * pitch}
        for k, p in enumerate([0.0, 180.0, 180.0, 0.0])
    ]
    v6_banks = [30.0, -30.0, 30.0, -30.0, 30.0, -30.0]
    v6_pins = [30.0, 210.0, 150.0, 330.0, 270.0, 90.0]
    v6_cyls = [
        {"bank": v6_banks[k] * deg, "pin": v6_pins[k] * deg, "z": ((k // 2) - 1.0) * pitch}
        for k in range(6)
    ]
    v8_banks = [45.0, -45.0, 45.0, -45.0, 45.0, -45.0, 45.0, -45.0]
    v8_pins = [45.0, 45.0, 135.0, 135.0, 315.0, 315.0, 225.0, 225.0]
    v8_cyls = [
        {"bank": v8_banks[k] * deg, "pin": v8_pins[k] * deg, "z": ((k // 2) - 1.5) * pitch}
        for k in range(8)
    ]
    return {
        "i4": {"layoutId": 4, "nCyl": 4, "bore": bore, "stroke": stroke, "conrod": conrod, "ePin": e_pin, "cyls": i4_cyls},
        "v6": {"layoutId": 8, "nCyl": 6, "bore": bore, "stroke": stroke, "conrod": conrod, "ePin": e_pin, "cyls": v6_cyls},
        "v8": {"layoutId": 9, "nCyl": 8, "bore": bore, "stroke": stroke, "conrod": conrod, "ePin": e_pin, "cyls": v8_cyls},
    }


def eng_to_autocad_mm(x_m, y_m, z_m):
    return (x_m * 1000.0, -z_m * 1000.0, y_m * 1000.0)


def eng_to_option_a_mm(x_m, y_m, z_m):
    # Inverse of FACTORY_OPTION_A_X_AXIAL R=[0,0,1; 0,1,0; -1,0,0] (det=+1):
    # X_fac = -Z_eng (+X Front/Crank, -X Rear/Flywheel)
    # Y_fac = +Y_eng (+Y Head/Up)
    # Z_fac = +X_eng (+Z Exhaust, -Z Intake)
    return (-z_m * 1000.0, y_m * 1000.0, x_m * 1000.0)


def bank_to_eng(xl, yl, zl, bank_rad, z_cyl):
    cb = math.cos(bank_rad)
    sb = math.sin(bank_rad)
    return (xl * cb + yl * sb, -xl * sb + yl * cb, zl + z_cyl)


def make_box_bank(cx, cy, cz, sx, sy, sz, rot_z_local=0.0, bank_rad=0.0, z_cyl=0.0, eng_to_cad=eng_to_autocad_mm):
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    cr = math.cos(rot_z_local)
    sr = math.sin(rot_z_local)
    local_corners = [
        (-hx, -hy, -hz), ( hx, -hy, -hz), ( hx,  hy, -hz), (-hx,  hy, -hz),
        (-hx, -hy,  hz), ( hx, -hy,  hz), ( hx,  hy,  hz), (-hx,  hy,  hz),
    ]
    verts = []
    for dx, dy, dz in local_corners:
        xl = cx + dx * cr - dy * sr
        yl = cy + dx * sr + dy * cr
        zl = cz + dz
        xe, ye, ze = bank_to_eng(xl, yl, zl, bank_rad, z_cyl)
        verts.append(eng_to_cad(xe, ye, ze))
    return verts, list(BOX_INDICES)


def merge_meshes(*parts_vi):
    verts, indices = [], []
    for pv, pi in parts_vi:
        off = len(verts)
        verts.extend(pv)
        indices.extend(idx + off for idx in pi)
    return verts, indices


def write_glb(out_path, scene_name, parts, generator_tag="HMTECH AutoCAD-Zup-mm C99-SSOT Generator"):
    bin_buf = bytearray()
    buffer_views = []
    accessors = []
    meshes = []
    nodes = []

    for name, mat_idx, verts, indices in parts:
        pos_off = len(bin_buf)
        vmin = [1e30, 1e30, 1e30]
        vmax = [-1e30, -1e30, -1e30]
        for vx, vy, vz in verts:
            bin_buf += struct.pack("<fff", vx, vy, vz)
            if vx < vmin[0]: vmin[0] = vx
            if vy < vmin[1]: vmin[1] = vy
            if vz < vmin[2]: vmin[2] = vz
            if vx > vmax[0]: vmax[0] = vx
            if vy > vmax[1]: vmax[1] = vy
            if vz > vmax[2]: vmax[2] = vz
        pos_len = len(bin_buf) - pos_off
        while len(bin_buf) % 4: bin_buf.append(0)

        pos_bv = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": pos_off, "byteLength": pos_len, "target": 34962})
        pos_acc = len(accessors)
        accessors.append({
            "bufferView": pos_bv, "componentType": 5126, "count": len(verts),
            "type": "VEC3", "min": vmin, "max": vmax,
        })

        idx_off = len(bin_buf)
        for ii in indices:
            bin_buf += struct.pack("<H", ii)
        idx_len = len(bin_buf) - idx_off
        while len(bin_buf) % 4: bin_buf.append(0)

        idx_bv = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": idx_off, "byteLength": idx_len, "target": 34963})
        idx_acc = len(accessors)
        accessors.append({
            "bufferView": idx_bv, "componentType": 5123, "count": len(indices), "type": "SCALAR",
        })

        mesh_idx = len(meshes)
        meshes.append({
            "name": name,
            "primitives": [{"attributes": {"POSITION": pos_acc}, "indices": idx_acc, "material": mat_idx}],
        })
        nodes.append({"name": name, "mesh": mesh_idx})

    materials = [
        {"name": "Steel",     "pbrMetallicRoughness": {"baseColorFactor": [0.65, 0.70, 0.76, 1.0], "metallicFactor": 0.85, "roughnessFactor": 0.28}},
        {"name": "DarkIron",  "pbrMetallicRoughness": {"baseColorFactor": [0.22, 0.25, 0.30, 1.0], "metallicFactor": 0.75, "roughnessFactor": 0.45}},
        {"name": "CastAlloy", "pbrMetallicRoughness": {"baseColorFactor": [0.40, 0.46, 0.54, 0.32], "metallicFactor": 0.60, "roughnessFactor": 0.40}, "alphaMode": "BLEND"},
        {"name": "PistonAl",  "pbrMetallicRoughness": {"baseColorFactor": [0.82, 0.86, 0.92, 1.0], "metallicFactor": 0.82, "roughnessFactor": 0.22}},
        {"name": "IntakeBlu", "pbrMetallicRoughness": {"baseColorFactor": [0.22, 0.74, 0.97, 1.0], "metallicFactor": 0.60, "roughnessFactor": 0.30}},
        {"name": "ExhaustOr", "pbrMetallicRoughness": {"baseColorFactor": [0.97, 0.45, 0.09, 1.0], "metallicFactor": 0.60, "roughnessFactor": 0.30}},
    ]

    gltf = {
        "asset": {"version": "2.0", "generator": generator_tag},
        "scene": 0,
        "scenes": [{"name": scene_name, "nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_buf)}],
    }

    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4: json_bytes += b" "
    while len(bin_buf) % 4: bin_buf.append(0)

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_buf)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_buf), 0x004E4942))
        f.write(bin_buf)
    sha256 = hashlib.sha256(open(out_path, "rb").read()).hexdigest()
    print(f"Generated {out_path} ({total_len} bytes, {len(nodes)} nodes, sha256={sha256[:12]}...)")
    return sha256


def build_engine_parts(tag, geom, intake_tilt_deg=20.0, exhaust_tilt_deg=20.0, eng_to_cad=eng_to_autocad_mm):
    bore = geom["bore"]
    stroke = geom["stroke"]
    r = 0.5 * stroke
    L = geom["conrod"]
    e = geom["ePin"]
    cyls = geom["cyls"]
    zs = [c["z"] for c in cyls]
    z_min, z_max = min(zs), max(zs)
    z_mid = 0.5 * (z_min + z_max)
    z_span = max(0.11, (z_max - z_min) + 0.11)

    parts = []
    # Crankshaft + Flywheel along Engine Z
    parts.append(("CRANK_SHAFT", 0, *make_box_bank(0.0, 0.0, z_mid, 0.044, 0.044, z_span + 0.04, 0.0, 0.0, 0.0, eng_to_cad)))
    parts.append(("FLYWHEEL",    1, *make_box_bank(0.0, 0.0, z_max + 0.075, 0.22, 0.22, 0.024, 0.0, 0.0, 0.0, eng_to_cad)))
    parts.append(("BLK_BLOCK",   2, *make_box_bank(0.0, 0.095, z_mid, 0.17, 0.17, z_span + 0.02, 0.0, 0.0, 0.0, eng_to_cad)))
    if tag == "i4":
        bal_len = max(0.14, z_span - 0.04)
        lobe_len = max(0.08, bal_len - 0.036)
        for bname, sx in (("BALANCER_L", -0.095), ("BALANCER_R", 0.095)):
            parts.append((bname, 1, *merge_meshes(
                make_box_bank(sx, 0.035, z_mid, 0.016, 0.016, bal_len, 0.0, 0.0, 0.0, eng_to_cad),
                make_box_bank(sx, 0.035, z_mid - 0.5 * bal_len + 0.007, 0.044, 0.044, 0.014, 0.0, 0.0, 0.0, eng_to_cad),
                make_box_bank(sx, 0.035 + 0.012, z_mid + 0.010, 0.022, 0.020, lobe_len, 0.0, 0.0, 0.0, eng_to_cad),
            )))
    elif tag == "v6":
        z_arm = max(0.5 * (z_max - z_min), 0.085)
        bal_len = max(0.22, 2.0 * z_arm + 0.03)
        parts.append(("BALANCER_L", 1, *merge_meshes(
            make_box_bank(-0.085, 0.040, z_mid, 0.016, 0.016, bal_len, 0.0, 0.0, 0.0, eng_to_cad),
            make_box_bank(-0.085, 0.040 + 0.012, z_mid + z_arm, 0.022, 0.020, 0.036, 0.0, 0.0, 0.0, eng_to_cad),
            make_box_bank(-0.085, 0.040 - 0.012, z_mid - z_arm, 0.022, 0.020, 0.036, 0.0, 0.0, 0.0, eng_to_cad),
        )))

    # Group banks (Inline: 1 bank; V6/V8: 2 banks)
    banks_present = sorted({round(c["bank"], 4) for c in cyls})
    y_deck = r + L + 0.028
    y_cam = r + L + 0.078

    if len(banks_present) == 1:
        b = banks_present[0]
        parts.append(("BLK_HEAD",  2, *make_box_bank(0.0, y_deck + 0.020, z_mid, 0.15, 0.055, z_span, 0.0, b, 0.0, eng_to_cad)))
        parts.append(("CAM_IN_B1", 1, *make_box_bank(-0.026, y_cam, z_mid, 0.022, 0.022, z_span - 0.02, 0.0, b, 0.0, eng_to_cad)))
        parts.append(("CAM_EX_B1", 1, *make_box_bank( 0.026, y_cam, z_mid, 0.022, 0.022, z_span - 0.02, 0.0, b, 0.0, eng_to_cad)))
    else:
        # Bank 1 = negative angle (left), Bank 2 = positive angle (right); intake faces V-valley
        b1, b2 = banks_present[0], banks_present[-1]
        parts.append(("BLK_HEAD",    2, *make_box_bank(0.0, y_deck + 0.020, z_mid, 0.14, 0.052, z_span, 0.0, b1, 0.0, eng_to_cad)))
        parts.append(("BLK_HEAD_B2", 2, *make_box_bank(0.0, y_deck + 0.020, z_mid, 0.14, 0.052, z_span, 0.0, b2, 0.0, eng_to_cad)))
        parts.append(("CAM_IN_B1",   1, *make_box_bank( 0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b1, 0.0, eng_to_cad)))
        parts.append(("CAM_EX_B1",   1, *make_box_bank(-0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b1, 0.0, eng_to_cad)))
        parts.append(("CAM_IN_B2",   1, *make_box_bank(-0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b2, 0.0, eng_to_cad)))
        parts.append(("CAM_EX_B2",   1, *make_box_bank( 0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b2, 0.0, eng_to_cad)))

    rad_in = math.radians(intake_tilt_deg)
    rad_ex = math.radians(exhaust_tilt_deg)

    for k, c in enumerate(cyls):
        b = c["bank"]
        pin = c["pin"]
        zk = c["z"]
        th = pin - b
        dx = r * math.sin(th) - e
        y_cp = r * math.cos(th)
        y_wp = y_cp + math.sqrt(max(1e-12, L * L - dx * dx))
        phi = math.asin(max(-1.0, min(1.0, dx / L)))
        x_cp = r * math.sin(th)
        num = f"{k+1:02d}"

        # Piston at exact theta=0 wristpin
        parts.append((f"PISTON_{num}", 3, *make_box_bank(e, y_wp, 0.0, bore * 0.94, 0.040, bore * 0.94, 0.0, b, zk, eng_to_cad)))

        # Conrod spanning exact crankpin -> wristpin at theta=0
        parts.append((f"CONROD_{num}", 0, *make_box_bank(0.5 * (x_cp + e), 0.5 * (y_cp + y_wp), 0.0, 0.017, L, 0.017, phi, b, zk, eng_to_cad)))

        # DOHC tilted intake & exhaust valves (mirrorVBank for V-engine valley alignment)
        m_sign = -1.0 if (len(banks_present) > 1 and b < -1e-6) else 1.0
        parts.append((f"VALVE_IN_{num}", 4, *make_box_bank(-0.019 * m_sign, y_deck + 0.008, 0.0, 0.024, 0.044, 0.024,  m_sign * rad_in, b, zk, eng_to_cad)))
        parts.append((f"VALVE_EX_{num}", 5, *make_box_bank( 0.019 * m_sign, y_deck + 0.008, 0.0, 0.022, 0.044, 0.022, -m_sign * rad_ex, b, zk, eng_to_cad)))
        parts.append((f"RUNNER_IN_{num}", 4, *make_box_bank(-0.082 * m_sign, y_deck + 0.022, 0.0, 0.075, 0.032, 0.032, 0.0, b, zk, eng_to_cad)))
        parts.append((f"RUNNER_EX_{num}", 5, *make_box_bank( 0.088 * m_sign, y_deck + 0.014, 0.0, 0.075, 0.030, 0.030, 0.0, b, zk, eng_to_cad)))

    return parts


def build_registry_doc(asset_id, profile_id, glb_uri, glb_sha256, source_frame, basis_m3, tag, geom):
    r = 0.5 * geom["stroke"]
    L = geom["conrod"]
    y_cam = r + L + 0.078
    cyls = geom["cyls"]
    n_cyl = len(cyls)

    components = [
        {"componentId": "CRANK_SHAFT", "glbNodeName": "CRANK_SHAFT", "role": "CRANK_SHAFT", "parentComponentId": "BLK_BLOCK", "pivotMode": "origin"},
        {"componentId": "FLYWHEEL",    "glbNodeName": "FLYWHEEL",    "role": "FLYWHEEL",    "parentComponentId": "CRANK_SHAFT", "pivotMode": "origin"},
        {"componentId": "BLK_BLOCK",   "glbNodeName": "BLK_BLOCK",   "role": "BLK_BLOCK",   "parentComponentId": None, "pivotMode": "origin"},
        {"componentId": "BLK_HEAD",    "glbNodeName": "BLK_HEAD",    "role": "BLK_HEAD",    "bankIndex": 0, "parentComponentId": "BLK_BLOCK", "pivotMode": "origin"},
    ]
    joints = [
        {"jointId": "j_crank_main", "jointType": "revolute", "parentComponentId": "BLK_BLOCK", "childComponentId": "CRANK_SHAFT", "anchorEngineM": [0.0, 0.0, 0.0], "axisEngine": [0.0, 0.0, -1.0]},
        {"jointId": "j_flywheel",   "jointType": "rigid",    "parentComponentId": "CRANK_SHAFT", "childComponentId": "FLYWHEEL",  "anchorEngineM": [0.0, 0.0, 0.0], "axisEngine": [0.0, 0.0, 1.0]},
    ]
    bindings = [
        {"bindingId": "b_crank_rot",    "readOnly": True, "targetComponentId": "CRANK_SHAFT", "targetProperty": "rotation.z", "sourceChannel": "crank.theta", "scale": -1.0, "offset": 0.0},
        {"bindingId": "b_flywheel_rot", "readOnly": True, "targetComponentId": "FLYWHEEL",    "targetProperty": "rotation.z", "sourceChannel": "crank.theta", "scale": -1.0, "offset": 0.0},
    ]

    if tag == "i4":
        components.extend([
            {"componentId": "BALANCER_L", "glbNodeName": "BALANCER_L", "role": "BALANCER_L", "parentComponentId": "BLK_BLOCK", "pivotMode": "explicit_local", "explicitPivotEngineM": [-0.095, 0.035, 0.0]},
            {"componentId": "BALANCER_R", "glbNodeName": "BALANCER_R", "role": "BALANCER_R", "parentComponentId": "BLK_BLOCK", "pivotMode": "explicit_local", "explicitPivotEngineM": [ 0.095, 0.035, 0.0]},
            {"componentId": "CAM_IN_B1",  "glbNodeName": "CAM_IN_B1",  "role": "CAM_IN_B1",  "bankIndex": 0, "parentComponentId": "BLK_HEAD", "pivotMode": "explicit_local", "explicitPivotEngineM": [-0.026, y_cam, 0.0]},
            {"componentId": "CAM_EX_B1",  "glbNodeName": "CAM_EX_B1",  "role": "CAM_EX_B1",  "bankIndex": 0, "parentComponentId": "BLK_HEAD", "pivotMode": "explicit_local", "explicitPivotEngineM": [ 0.026, y_cam, 0.0]},
        ])
        joints.extend([
            {"jointId": "j_bal_l", "jointType": "revolute", "parentComponentId": "BLK_BLOCK", "childComponentId": "BALANCER_L", "anchorEngineM": [-0.095, 0.035, 0.0], "axisEngine": [0.0, 0.0, -1.0]},
            {"jointId": "j_bal_r", "jointType": "revolute", "parentComponentId": "BLK_BLOCK", "childComponentId": "BALANCER_R", "anchorEngineM": [ 0.095, 0.035, 0.0], "axisEngine": [0.0, 0.0, -1.0]},
            {"jointId": "j_cam_in_b1", "jointType": "revolute", "parentComponentId": "BLK_HEAD", "childComponentId": "CAM_IN_B1", "anchorEngineM": [-0.026, y_cam, 0.0], "axisEngine": [0.0, 0.0, -1.0]},
            {"jointId": "j_cam_ex_b1", "jointType": "revolute", "parentComponentId": "BLK_HEAD", "childComponentId": "CAM_EX_B1", "anchorEngineM": [ 0.026, y_cam, 0.0], "axisEngine": [0.0, 0.0, -1.0]},
        ])
        bindings.extend([
            {"bindingId": "b_bal_l", "readOnly": True, "targetComponentId": "BALANCER_L", "targetProperty": "rotation.z", "sourceChannel": "bm.theta_bal_L", "scale": -1.0, "offset": 0.0},
            {"bindingId": "b_bal_r", "readOnly": True, "targetComponentId": "BALANCER_R", "targetProperty": "rotation.z", "sourceChannel": "bm.theta_bal_R", "scale": -1.0, "offset": 0.0},
            {"bindingId": "b_cam_in_b1", "readOnly": True, "targetComponentId": "CAM_IN_B1", "targetProperty": "rotation.z", "sourceChannel": "aux.cam_rad", "scale": -1.0, "offset": 0.0},
            {"bindingId": "b_cam_ex_b1", "readOnly": True, "targetComponentId": "CAM_EX_B1", "targetProperty": "rotation.z", "sourceChannel": "aux.cam_rad", "scale": -1.0, "offset": 0.0},
        ])
    elif any(abs(c["bank"]) > 1e-6 for c in cyls):
        if tag == "v6":
            components.append(
                {"componentId": "BALANCER_L",  "glbNodeName": "BALANCER_L",  "role": "BALANCER_L",  "parentComponentId": "BLK_BLOCK", "pivotMode": "explicit_local", "explicitPivotEngineM": [-0.085, 0.040, 0.0]}
            )
            joints.append(
                {"jointId": "j_bal_l", "jointType": "revolute", "parentComponentId": "BLK_BLOCK", "childComponentId": "BALANCER_L", "anchorEngineM": [-0.085, 0.040, 0.0], "axisEngine": [0.0, 0.0, -1.0]}
            )
            bindings.append(
                {"bindingId": "b_bal_l", "readOnly": True, "targetComponentId": "BALANCER_L", "targetProperty": "rotation.z", "sourceChannel": "bm.theta_bal_L", "scale": -1.0, "offset": 0.0}
            )
        components.extend([
            {"componentId": "BLK_HEAD_B2", "glbNodeName": "BLK_HEAD_B2", "role": "BLK_HEAD_B2", "bankIndex": 1, "parentComponentId": "BLK_BLOCK", "pivotMode": "origin"},
            {"componentId": "CAM_IN_B1",   "glbNodeName": "CAM_IN_B1",   "role": "CAM_IN_B1",   "bankIndex": 0, "parentComponentId": "BLK_HEAD", "pivotMode": "bbox_center"},
            {"componentId": "CAM_EX_B1",   "glbNodeName": "CAM_EX_B1",   "role": "CAM_EX_B1",   "bankIndex": 0, "parentComponentId": "BLK_HEAD", "pivotMode": "bbox_center"},
            {"componentId": "CAM_IN_B2",   "glbNodeName": "CAM_IN_B2",   "role": "CAM_IN_B2",   "bankIndex": 1, "parentComponentId": "BLK_HEAD_B2", "pivotMode": "bbox_center"},
            {"componentId": "CAM_EX_B2",   "glbNodeName": "CAM_EX_B2",   "role": "CAM_EX_B2",   "bankIndex": 1, "parentComponentId": "BLK_HEAD_B2", "pivotMode": "bbox_center"},
        ])
        joints.extend([
            {"jointId": "j_cam_in_b1", "jointType": "revolute", "parentComponentId": "BLK_HEAD", "childComponentId": "CAM_IN_B1", "axisEngine": [0.0, 0.0, -1.0]},
            {"jointId": "j_cam_ex_b1", "jointType": "revolute", "parentComponentId": "BLK_HEAD", "childComponentId": "CAM_EX_B1", "axisEngine": [0.0, 0.0, -1.0]},
            {"jointId": "j_cam_in_b2", "jointType": "revolute", "parentComponentId": "BLK_HEAD_B2", "childComponentId": "CAM_IN_B2", "axisEngine": [0.0, 0.0, -1.0]},
            {"jointId": "j_cam_ex_b2", "jointType": "revolute", "parentComponentId": "BLK_HEAD_B2", "childComponentId": "CAM_EX_B2", "axisEngine": [0.0, 0.0, -1.0]},
        ])
        bindings.extend([
            {"bindingId": "b_cam_in_b1", "readOnly": True, "targetComponentId": "CAM_IN_B1", "targetProperty": "rotation.z", "sourceChannel": "aux.cam_rad", "scale": -1.0, "offset": 0.0},
            {"bindingId": "b_cam_ex_b1", "readOnly": True, "targetComponentId": "CAM_EX_B1", "targetProperty": "rotation.z", "sourceChannel": "aux.cam_rad", "scale": -1.0, "offset": 0.0},
            {"bindingId": "b_cam_in_b2", "readOnly": True, "targetComponentId": "CAM_IN_B2", "targetProperty": "rotation.z", "sourceChannel": "aux.cam_rad", "scale": -1.0, "offset": 0.0},
            {"bindingId": "b_cam_ex_b2", "readOnly": True, "targetComponentId": "CAM_EX_B2", "targetProperty": "rotation.z", "sourceChannel": "aux.cam_rad", "scale": -1.0, "offset": 0.0},
        ])

    for k in range(n_cyl):
        num = f"{k+1:02d}"
        b_idx = 0 if cyls[k]["bank"] >= -1e-6 else 1
        head_id = "BLK_HEAD" if (tag == "i4" or cyls[k]["bank"] < 0.0) else "BLK_HEAD_B2"
        if tag == "v6":
            head_id = "BLK_HEAD" if cyls[k]["bank"] < 0.0 else "BLK_HEAD_B2"
            b_idx = 0 if cyls[k]["bank"] < 0.0 else 1

        components.extend([
            {"componentId": f"PISTON_{num}",    "glbNodeName": f"PISTON_{num}",    "role": "PISTON",    "cylIndex": k, "bankIndex": b_idx, "parentComponentId": "BLK_BLOCK", "pivotMode": "origin"},
            {"componentId": f"CONROD_{num}",    "glbNodeName": f"CONROD_{num}",    "role": "CONROD",    "cylIndex": k, "bankIndex": b_idx, "parentComponentId": f"PISTON_{num}", "pivotMode": "origin"},
            {"componentId": f"VALVE_IN_{num}",  "glbNodeName": f"VALVE_IN_{num}",  "role": "VALVE_IN",  "cylIndex": k, "bankIndex": b_idx, "parentComponentId": head_id, "pivotMode": "origin"},
            {"componentId": f"VALVE_EX_{num}",  "glbNodeName": f"VALVE_EX_{num}",  "role": "VALVE_EX",  "cylIndex": k, "bankIndex": b_idx, "parentComponentId": head_id, "pivotMode": "origin"},
            {"componentId": f"RUNNER_IN_{num}", "glbNodeName": f"RUNNER_IN_{num}", "role": "RUNNER_IN", "cylIndex": k, "bankIndex": b_idx, "parentComponentId": head_id, "pivotMode": "origin"},
            {"componentId": f"RUNNER_EX_{num}", "glbNodeName": f"RUNNER_EX_{num}", "role": "RUNNER_EX", "cylIndex": k, "bankIndex": b_idx, "parentComponentId": head_id, "pivotMode": "origin"},
        ])
        joints.extend([
            {"jointId": f"j_piston_{num}",   "jointType": "prismatic", "parentComponentId": "BLK_BLOCK",      "childComponentId": f"PISTON_{num}",   "axisEngine": [0.0, 1.0, 0.0]},
            {"jointId": f"j_conrod_{num}",   "jointType": "revolute",  "parentComponentId": f"PISTON_{num}",  "childComponentId": f"CONROD_{num}",   "axisEngine": [0.0, 0.0, 1.0]},
            {"jointId": f"j_valve_in_{num}", "jointType": "prismatic", "parentComponentId": head_id,          "childComponentId": f"VALVE_IN_{num}", "axisEngine": [0.0, -1.0, 0.0]},
            {"jointId": f"j_valve_ex_{num}", "jointType": "prismatic", "parentComponentId": head_id,          "childComponentId": f"VALVE_EX_{num}", "axisEngine": [0.0, -1.0, 0.0]},
        ])
        bindings.extend([
            {"bindingId": f"b_piston_{num}",   "readOnly": True, "targetComponentId": f"PISTON_{num}",   "targetProperty": "position.y",      "sourceChannel": f"pose[{k}].y_piston",   "scale": 1.0, "offset": 0.0},
            {"bindingId": f"b_conrod_{num}",   "readOnly": True, "targetComponentId": f"CONROD_{num}",   "targetProperty": "rotation.z",      "sourceChannel": f"pose[{k}].phi_conrod", "scale": 1.0, "offset": 0.0},
            {"bindingId": f"b_valve_in_{num}", "readOnly": True, "targetComponentId": f"VALVE_IN_{num}", "targetProperty": "stemVector.lift", "sourceChannel": f"pose[{k}].lift_in",    "scale": 1.0, "offset": 0.0},
            {"bindingId": f"b_valve_ex_{num}", "readOnly": True, "targetComponentId": f"VALVE_EX_{num}", "targetProperty": "stemVector.lift", "sourceChannel": f"pose[{k}].lift_ex",    "scale": 1.0, "offset": 0.0},
        ])

    return {
        "schemaVersion": "hmtech.geometry_registry.v1.1",
        "assetMetadata": {
            "assetId": asset_id,
            "engineProfileId": profile_id,
            "glbUri": glb_uri,
            "glbSha256": glb_sha256,
            "generator": "tools/gen_test_engine_glb.py",
            "authoringUnits": "mm",
            "unitScaleToMeters": 0.001,
        },
        "coordinateMapping": {
            "sourceFrame": source_frame,
            "targetFrame": "ENGINE_Z_AXIAL_Y_UP_M",
            "basisMatrix3x3": basis_m3,
            "originOffsetM": [0.0, 0.0, 0.0],
            "restPoseMode": "assembled_theta0",
        },
        "valvetrainRig": {
            "type": "DOHC",
            "intakeTiltDeg": 20.0,
            "exhaustTiltDeg": 20.0,
            "mirrorVBank": True,
        },
        "components": components,
        "joints": joints,
        "physicsBindings": bindings,
        "shaderHooks": {
            "thermalHooks": [
                {"componentId": "BLK_BLOCK", "sourceTempChannel": "t_block_K", "coldK": 330.0, "hotK": 420.0, "emissiveRgb": [0.85, 0.25, 0.05]},
                {"componentId": "BLK_HEAD",  "sourceTempChannel": "t_head_K",  "coldK": 375.0, "hotK": 450.0, "emissiveRgb": [0.85, 0.15, 0.02]},
            ],
            "chamberFxHooks": [],
            "runnerWave1D": {
                "mode": "emissive",
                "intakeScaleKpa": 25.0,
                "exhaustScaleKpa": 140.0,
                "flipIntake": False,
                "flipExhaust": False,
                "centerlinesCad": {},
            },
        },
    }


def build_engine_glb(tag, geom, intake_tilt_deg=20.0, exhaust_tilt_deg=20.0, use_node=True):
    out_glb = f"web/assets/test_{tag}_autocad_zup_mm.glb"
    if not use_node and os.path.exists(out_glb):
        sha = hashlib.sha256(open(out_glb, "rb").read()).hexdigest()
        return sha

    parts = build_engine_parts(tag, geom, intake_tilt_deg, exhaust_tilt_deg, eng_to_autocad_mm)
    sha = write_glb(out_glb, f"{tag.upper()}_AutoCAD_Zup_mm", parts)

    manifest = {
        "schema": "hmtech.rig_manifest.v1",
        "coordPreset": "AUTOCAD_ZUP_MM_CRANK_Y",
        "restPoseMode": "assembled_theta0",
        "originOffsetM": [0, 0, 0],
        "valvetrain": {
            "type": "DOHC",
            "intakeTiltDeg": intake_tilt_deg,
            "exhaustTiltDeg": exhaust_tilt_deg,
            "mirrorVBank": True,
        },
        "nodeMap": {},
    }
    out_man = f"web/assets/test_{tag}_rig_manifest.json"
    with open(out_man, "w") as f:
        json.dump(manifest, f, indent=2)
        f.write("\n")
    return sha


def main():
    has_node = bool(shutil.which("node"))
    if has_node:
        raw = subprocess.check_output(["node", "--input-type=module", "-e", NODE_QUERY], text=True)
        geoms = json.loads(raw)
    else:
        geoms = query_c99_ssot_fallback()

    shas = {}
    for tag in ("i4", "v6", "v8"):
        shas[tag] = build_engine_glb(tag, geoms[tag], intake_tilt_deg=20.0, exhaust_tilt_deg=20.0, use_node=has_node)

    # Generate FACTORY_OPTION_A_X_AXIAL (+X Front/Crank, +Y Up, +Z Exhaust, mm) I4 test asset
    opt_a_parts = build_engine_parts("i4", geoms["i4"], 20.0, 20.0, eng_to_option_a_mm)
    opt_a_glb = "web/assets/test_i4_option_a_mm.glb"
    opt_a_sha = write_glb(
        opt_a_glb,
        "I4_OptionA_X_Axial_mm",
        opt_a_parts,
        generator_tag="HMTECH Factory-OptionA-X-Axial-mm C99-SSOT Generator",
    )

    # Emit declarative GEOMETRY_REGISTRY_SCHEMA.json reference manifests
    reg_specs = [
        ("web/assets/test_i4_registry.json",
         build_registry_doc("test_i4_autocad_zup_mm", "i4_20l_si_turbo", "./assets/test_i4_autocad_zup_mm.glb",
                            shas["i4"], "AUTOCAD_ZUP_MM_CRANK_Y", [1, 0, 0, 0, 0, 1, 0, -1, 0], "i4", geoms["i4"])),
        ("web/assets/test_v6_registry.json",
         build_registry_doc("test_v6_autocad_zup_mm", "v6_30l_si_na", "./assets/test_v6_autocad_zup_mm.glb",
                            shas["v6"], "AUTOCAD_ZUP_MM_CRANK_Y", [1, 0, 0, 0, 0, 1, 0, -1, 0], "v6", geoms["v6"])),
        ("web/assets/test_i4_option_a_mm_registry.json",
         build_registry_doc("test_i4_option_a_mm", "i4_20l_si_turbo", "./assets/test_i4_option_a_mm.glb",
                            opt_a_sha, "FACTORY_OPTION_A_X_AXIAL", [0, 0, 1, 0, 1, 0, -1, 0, 0], "i4", geoms["i4"])),
    ]
    for path, doc in reg_specs:
        with open(path, "w") as f:
            json.dump(doc, f, indent=2)
            f.write("\n")
        print(f"Generated {path} ({len(doc['components'])} components, {len(doc['joints'])} joints)")


if __name__ == "__main__":
    main()

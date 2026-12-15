#!/usr/bin/env python3
"""
Generate glTF 2.0 (.glb) test engine assemblies (I4, V6 60-deg, V8 90-deg)
authored in AutoCAD convention (Z-up, millimeters, world-origin baked pivots at theta=0):
  AutoCAD +X -> Engine +X
  AutoCAD +Z -> Engine +Y (inline bore up)
  AutoCAD -Y -> Engine +Z (crankshaft axial)

Queries exact C99/WASM geometry (bore, stroke, conrod, e_pin, bank_angle,
pin_phase, z_pos) directly from web/engine_core.mjs for Single-Source-of-Truth accuracy.
"""
import json, math, os, struct, subprocess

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

def eng_to_autocad_mm(x_m, y_m, z_m):
    return (x_m * 1000.0, -z_m * 1000.0, y_m * 1000.0)

def bank_to_eng(xl, yl, zl, bank_rad, z_cyl):
    cb = math.cos(bank_rad)
    sb = math.sin(bank_rad)
    return (xl * cb + yl * sb, -xl * sb + yl * cb, zl + z_cyl)

def make_box_bank(cx, cy, cz, sx, sy, sz, rot_z_local=0.0, bank_rad=0.0, z_cyl=0.0):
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
        verts.append(eng_to_autocad_mm(xe, ye, ze))
    return verts, list(BOX_INDICES)

def merge_meshes(*parts_vi):
    verts, indices = [], []
    for pv, pi in parts_vi:
        off = len(verts)
        verts.extend(pv)
        indices.extend(idx + off for idx in pi)
    return verts, indices

def write_glb(out_path, scene_name, parts):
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
        "asset": {"version": "2.0", "generator": "HMTECH AutoCAD-Zup-mm C99-SSOT Generator"},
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
    print(f"Generated {out_path} ({total_len} bytes, {len(nodes)} AutoCAD Z-up mm nodes)")

def build_engine_glb(tag, geom, intake_tilt_deg=20.0, exhaust_tilt_deg=20.0):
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
    parts.append(("CRANK_SHAFT", 0, *make_box_bank(0.0, 0.0, z_mid, 0.044, 0.044, z_span + 0.04)))
    parts.append(("FLYWHEEL",    1, *make_box_bank(0.0, 0.0, z_max + 0.075, 0.22, 0.22, 0.024)))
    parts.append(("BLK_BLOCK",   2, *make_box_bank(0.0, 0.095, z_mid, 0.17, 0.17, z_span + 0.02)))
    if tag == "i4":
        bal_len = max(0.14, z_span - 0.04)
        lobe_len = max(0.08, bal_len - 0.036)
        for bname, sx in (("BALANCER_L", -0.095), ("BALANCER_R", 0.095)):
            parts.append((bname, 1, *merge_meshes(
                make_box_bank(sx, 0.035, z_mid, 0.016, 0.016, bal_len),
                make_box_bank(sx, 0.035, z_mid - 0.5 * bal_len + 0.007, 0.044, 0.044, 0.014),
                make_box_bank(sx, 0.035 + 0.012, z_mid + 0.010, 0.022, 0.020, lobe_len),
            )))
    elif tag == "v6":
        z_arm = max(0.5 * (z_max - z_min), 0.085)
        bal_len = max(0.22, 2.0 * z_arm + 0.03)
        parts.append(("BALANCER_L", 1, *merge_meshes(
            make_box_bank(-0.085, 0.040, z_mid, 0.016, 0.016, bal_len),
            make_box_bank(-0.085, 0.040 + 0.012, z_mid + z_arm, 0.022, 0.020, 0.036),
            make_box_bank(-0.085, 0.040 - 0.012, z_mid - z_arm, 0.022, 0.020, 0.036),
        )))

    # Group banks (Inline: 1 bank; V6/V8: 2 banks)
    banks_present = sorted({round(c["bank"], 4) for c in cyls})
    y_deck = r + L + 0.028
    y_cam = r + L + 0.078

    if len(banks_present) == 1:
        b = banks_present[0]
        parts.append(("BLK_HEAD",  2, *make_box_bank(0.0, y_deck + 0.020, z_mid, 0.15, 0.055, z_span, 0.0, b, 0.0)))
        parts.append(("CAM_IN_B1", 1, *make_box_bank(-0.026, y_cam, z_mid, 0.022, 0.022, z_span - 0.02, 0.0, b, 0.0)))
        parts.append(("CAM_EX_B1", 1, *make_box_bank( 0.026, y_cam, z_mid, 0.022, 0.022, z_span - 0.02, 0.0, b, 0.0)))
    else:
        # Bank 1 = negative angle (left), Bank 2 = positive angle (right); intake faces V-valley
        b1, b2 = banks_present[0], banks_present[-1]
        parts.append(("BLK_HEAD",    2, *make_box_bank(0.0, y_deck + 0.020, z_mid, 0.14, 0.052, z_span, 0.0, b1, 0.0)))
        parts.append(("BLK_HEAD_B2", 2, *make_box_bank(0.0, y_deck + 0.020, z_mid, 0.14, 0.052, z_span, 0.0, b2, 0.0)))
        parts.append(("CAM_IN_B1",   1, *make_box_bank( 0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b1, 0.0)))
        parts.append(("CAM_EX_B1",   1, *make_box_bank(-0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b1, 0.0)))
        parts.append(("CAM_IN_B2",   1, *make_box_bank(-0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b2, 0.0)))
        parts.append(("CAM_EX_B2",   1, *make_box_bank( 0.026, y_cam, z_mid, 0.020, 0.020, z_span - 0.02, 0.0, b2, 0.0)))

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
        parts.append((f"PISTON_{num}", 3, *make_box_bank(e, y_wp, 0.0, bore * 0.94, 0.040, bore * 0.94, 0.0, b, zk)))

        # Conrod spanning exact crankpin -> wristpin at theta=0
        parts.append((f"CONROD_{num}", 0, *make_box_bank(0.5 * (x_cp + e), 0.5 * (y_cp + y_wp), 0.0, 0.017, L, 0.017, phi, b, zk)))

        # DOHC tilted intake & exhaust valves (mirrorVBank for V-engine valley alignment)
        m_sign = -1.0 if (len(banks_present) > 1 and b < -1e-6) else 1.0
        parts.append((f"VALVE_IN_{num}", 4, *make_box_bank(-0.019 * m_sign, y_deck + 0.008, 0.0, 0.024, 0.044, 0.024,  m_sign * rad_in, b, zk)))
        parts.append((f"VALVE_EX_{num}", 5, *make_box_bank( 0.019 * m_sign, y_deck + 0.008, 0.0, 0.022, 0.044, 0.022, -m_sign * rad_ex, b, zk)))
        parts.append((f"RUNNER_IN_{num}", 4, *make_box_bank(-0.082 * m_sign, y_deck + 0.022, 0.0, 0.075, 0.032, 0.032, 0.0, b, zk)))
        parts.append((f"RUNNER_EX_{num}", 5, *make_box_bank( 0.088 * m_sign, y_deck + 0.014, 0.0, 0.075, 0.030, 0.030, 0.0, b, zk)))

    out_glb = f"web/assets/test_{tag}_autocad_zup_mm.glb"
    write_glb(out_glb, f"{tag.upper()}_AutoCAD_Zup_mm", parts)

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

def main():
    raw = subprocess.check_output(["node", "--input-type=module", "-e", NODE_QUERY], text=True)
    geoms = json.loads(raw)
    for tag in ("i4", "v6", "v8"):
        build_engine_glb(tag, geoms[tag], intake_tilt_deg=20.0, exhaust_tilt_deg=20.0)

if __name__ == "__main__":
    main()

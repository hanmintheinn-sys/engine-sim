#!/usr/bin/env python3
"""
HM TECH Digital Twin — M6 Offline CAD/GLB -> Geometry Registry Pipeline
100% Python 3 stdlib (zero external dependencies).

Subcommands:
  generate --all-fixtures | --layout <I4|V6|V8|BOXER4|1CYL> | --spec <engine_spec.json>
  package  --glb <in.glb> --out-registry <out.json> [--layout I4] [--frame ...] [--units mm|m]
  verify   <glb_path> <registry_json_path> | --all-fixtures
"""

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import gen_test_engine_glb as gen  # noqa: E402

SCHEMA_VERSION = "hmtech.geometry_registry.v1.1"
GLB_MAGIC = 0x46546C67
GLB_CHUNK_JSON = 0x4E4F534A
GLB_CHUNK_BIN = 0x004E4942

FRAME_BASIS = {
    "FACTORY_OPTION_A_X_AXIAL": [0, 0, 1, 0, 1, 0, -1, 0, 0],
    "AUTOCAD_ZUP_MM_CRANK_Y":   [1, 0, 0, 0, 0, 1, 0, -1, 0],
    "ENGINE_Z_AXIAL_Y_UP_M":    [1, 0, 0, 0, 1, 0, 0, 0, 1],
}

PROFILE_MAP = {
    "i4":     ("test_i4_option_a_mm",     "i4_20l_si_turbo"),
    "v6":     ("test_v6_option_a_mm",     "v6_30l_si_na"),
    "v8":     ("test_v8_option_a_mm",     "v8_40l_si_na"),
    "boxer4": ("test_boxer4_option_a_mm", "boxer4_20l_si_na"),
    "1cyl":   ("test_1cyl_option_a_mm",   "single_05l_si_na"),
}


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def check_so3_matrix(m, tol=1e-6):
    if not isinstance(m, list) or len(m) != 9 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in m):
        return False, 0.0, ["basisMatrix3x3 must be 9 finite numbers"]
    r00, r01, r02, r10, r11, r12, r20, r21, r22 = [float(x) for x in m]
    det = (
        r00 * (r11 * r22 - r12 * r21)
        - r01 * (r10 * r22 - r12 * r20)
        + r02 * (r10 * r21 - r11 * r20)
    )
    errs = []
    if abs(det - 1.0) > tol:
        errs.append(f"det(R)={det:.6f} != +1 (reflection or non-unit scale rejected)")
    cols = [(r00, r10, r20), (r01, r11, r21), (r02, r12, r22)]
    for i in range(3):
        for j in range(3):
            dot = cols[i][0] * cols[j][0] + cols[i][1] * cols[j][1] + cols[i][2] * cols[j][2]
            exp = 1.0 if i == j else 0.0
            if abs(dot - exp) > tol:
                errs.append(f"(R^T R)[{i},{j}]={dot:.6f} != {exp}")
    return len(errs) == 0, det, errs


def parse_glb_json(glb_path):
    with open(glb_path, "rb") as f:
        data = f.read()
    if len(data) < 20:
        raise ValueError("GLB file shorter than 20 bytes")
    magic, version, total_len = struct.unpack_from("<III", data, 0)
    if magic != GLB_MAGIC:
        raise ValueError(f"Invalid GLB magic 0x{magic:08x}")
    if version != 2:
        raise ValueError(f"Unsupported GLB version {version}")
    if total_len > len(data):
        raise ValueError(f"Truncated GLB: header={total_len}, actual={len(data)}")
    off = 12
    gltf = None
    has_bin = False
    while off + 8 <= total_len:
        c_len, c_type = struct.unpack_from("<II", data, off)
        off += 8
        if off + c_len > total_len:
            raise ValueError("GLB chunk exceeds file length")
        if c_type == GLB_CHUNK_JSON:
            gltf = json.loads(data[off:off + c_len].decode("utf-8"))
        elif c_type == GLB_CHUNK_BIN:
            has_bin = True
        off += c_len
    if gltf is None:
        raise ValueError("GLB missing JSON chunk")
    return gltf, hashlib.sha256(data).hexdigest(), len(data), has_bin


def build_boxer4_geom():
    """180-deg opposed flat-4 (Boxer 4) geometry in SI meters."""
    deg = math.pi / 180.0
    bore, stroke, conrod, e_pin, pitch = 0.092, 0.075, 0.130, 0.001, 0.113
    # Bank +90 deg (right) & -90 deg (left), staggered crankpins
    banks = [90.0, -90.0, 90.0, -90.0]
    pins = [0.0, 180.0, 180.0, 0.0]
    z_offsets = [-1.5 * pitch, -0.5 * pitch, 0.5 * pitch, 1.5 * pitch]
    cyls = [
        {"bank": banks[k] * deg, "pin": pins[k] * deg, "z": z_offsets[k]}
        for k in range(4)
    ]
    return {
        "layoutId": 5,
        "nCyl": 4,
        "bore": bore,
        "stroke": stroke,
        "conrod": conrod,
        "ePin": e_pin,
        "cyls": cyls,
    }


def build_1cyl_geom():
    return {
        "layoutId": 1,
        "nCyl": 1,
        "bore": 0.086,
        "stroke": 0.086,
        "conrod": 0.143,
        "ePin": 0.001,
        "cyls": [{"bank": 0.0, "pin": 0.0, "z": 0.0}],
    }


def geom_from_spec_json(spec_path):
    with open(spec_path, "r", encoding="utf-8") as f:
        spec = json.load(f)
    arch = spec.get("architecture", spec)
    geo = spec.get("geometry", spec)
    n_cyl = int(arch.get("nCylinders", arch.get("nCyl", 4)))
    bank_deg = float(arch.get("bankAngleDeg", 0.0))
    bore = float(geo.get("boreM", 0.086))
    stroke = float(geo.get("strokeM", 0.086))
    conrod = float(geo.get("conrodLengthM", 0.143))
    e_pin = float(geo.get("wristPinOffsetM", 0.001))
    pitch = float(geo.get("borePitchM", 0.095))
    pin_angles = arch.get("crankPinAnglesDeg") or [0.0] * n_cyl
    deg = math.pi / 180.0
    cyls = []
    if abs(bank_deg) > 1e-6 and n_cyl >= 2:
        half = bank_deg * 0.5
        pairs = (n_cyl + 1) // 2
        for k in range(n_cyl):
            b = half if (k % 2 == 0) else -half
            z = ((k // 2) - (pairs - 1) * 0.5) * pitch
            p = float(pin_angles[k % len(pin_angles)])
            cyls.append({"bank": b * deg, "pin": p * deg, "z": z})
    else:
        for k in range(n_cyl):
            z = (k - (n_cyl - 1) * 0.5) * pitch
            p = float(pin_angles[k % len(pin_angles)])
            cyls.append({"bank": 0.0, "pin": p * deg, "z": z})
    tag = str(spec.get("profileId", arch.get("layout", f"custom_{n_cyl}cyl"))).lower()
    return tag, {
        "layoutId": int(arch.get("layoutId", 4)),
        "nCyl": n_cyl,
        "bore": bore,
        "stroke": stroke,
        "conrod": conrod,
        "ePin": e_pin,
        "cyls": cyls,
    }


def load_ssot_geoms():
    has_node = bool(shutil.which("node"))
    if has_node:
        try:
            raw = subprocess.check_output(
                ["node", "--input-type=module", "-e", gen.NODE_QUERY],
                cwd=REPO_ROOT,
                text=True,
            )
            geoms = json.loads(raw)
        except Exception:
            geoms = gen.query_c99_ssot_fallback()
    else:
        geoms = gen.query_c99_ssot_fallback()
    geoms["boxer4"] = build_boxer4_geom()
    geoms["1cyl"] = build_1cyl_geom()
    return geoms


def generate_option_a_fixture(tag, geom, out_dir="web/assets", asset_id=None, profile_id=None):
    tag_l = tag.lower()
    default_asset, default_profile = PROFILE_MAP.get(tag_l, (f"test_{tag_l}_option_a_mm", f"{tag_l}_custom"))
    asset_id = asset_id or default_asset
    profile_id = profile_id or default_profile

    os.makedirs(out_dir, exist_ok=True)
    glb_path = os.path.join(out_dir, f"{asset_id}.glb")
    reg_path = os.path.join(out_dir, f"{asset_id}_registry.json")
    glb_uri = f"./assets/{asset_id}.glb"

    parts = gen.build_engine_parts(tag_l, geom, 20.0, 20.0, gen.eng_to_option_a_mm)
    glb_sha = gen.write_glb(
        glb_path,
        f"{tag_l.upper()}_OptionA_X_Axial_mm",
        parts,
        generator_tag="HMTECH Factory-OptionA-X-Axial-mm C99-SSOT Generator",
    )
    doc = gen.build_registry_doc(
        asset_id,
        profile_id,
        glb_uri,
        glb_sha,
        "FACTORY_OPTION_A_X_AXIAL",
        FRAME_BASIS["FACTORY_OPTION_A_X_AXIAL"],
        tag_l,
        geom,
    )
    with open(reg_path, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=2)
        f.write("\n")
    return glb_path, reg_path, glb_sha, len(doc["components"]), len(doc["joints"])


SINGLE_PATTERNS = [
    ("CRANK_SHAFT",  re.compile(r"^(CRANK_SHAFT|CRANKSHAFT(_\d+)?)$", re.I)),
    ("FLYWHEEL",     re.compile(r"^(FLYWHEEL(_\d+)?)$", re.I)),
    ("PULLEY_CRANK", re.compile(r"^(PULLEY_CRANK|CRANK_PULLEY(_\d+)?)$", re.I)),
    ("CAM_IN_B1",    re.compile(r"^CAM_IN(_B1)?$", re.I)),
    ("CAM_EX_B1",    re.compile(r"^CAM_EX(_B1)?$", re.I)),
    ("CAM_IN_B2",    re.compile(r"^CAM_IN_B2$", re.I)),
    ("CAM_EX_B2",    re.compile(r"^CAM_EX_B2$", re.I)),
    ("BLK_BLOCK",    re.compile(r"^(BLK_BLOCK|CYLINDER_BLOCK(_\d+)?)$", re.I)),
    ("BLK_HEAD",     re.compile(r"^(BLK_HEAD(_B1)?|CYLINDER_HEAD(_\d+)?)$", re.I)),
    ("BLK_HEAD_B2",  re.compile(r"^BLK_HEAD_B2$", re.I)),
]

CYL_PATTERNS = [
    ("PISTON",     re.compile(r"^PISTON[_-]?0*(\d+)$", re.I)),
    ("CONROD",     re.compile(r"^CONROD[_-]?0*(\d+)$", re.I)),
    ("VALVE_IN",   re.compile(r"^VALVE_IN[_-]?0*(\d+)$", re.I)),
    ("VALVE_EX",   re.compile(r"^VALVE_EX[_-]?0*(\d+)$", re.I)),
    ("RUNNER_IN",  re.compile(r"^RUNNER_IN[_-]?0*(\d+)$", re.I)),
    ("RUNNER_EX",  re.compile(r"^RUNNER_EX[_-]?0*(\d+)$", re.I)),
    ("CHAMBER_FX", re.compile(r"^CHAMBER_FX[_-]?0*(\d+)$", re.I)),
]


def package_external_glb(args):
    glb_path = args.glb
    gltf, glb_sha, glb_bytes, has_bin = parse_glb_json(glb_path)
    if not has_bin:
        raise ValueError("GLB missing BIN chunk")

    basis = FRAME_BASIS.get(args.frame)
    if basis is None:
        raise ValueError(f"Unknown frame: {args.frame}")
    ok_so3, det, errs = check_so3_matrix(basis)
    if not ok_so3:
        raise ValueError("; ".join(errs))

    unit_scale = 0.001 if args.units == "mm" else 1.0
    n_cyl = args.ncyl
    nodes = [nd.get("name", "") for nd in gltf.get("nodes", []) if nd.get("name")]

    components = []
    joints = []
    bindings = []
    used_single = set()
    used_cyl = set()

    for nm in nodes:
        matched = False
        for role, rx in SINGLE_PATTERNS:
            if rx.match(nm) and role not in used_single:
                used_single.add(role)
                comp_id = role
                parent = None if role == "BLK_BLOCK" else ("CRANK_SHAFT" if role in ("FLYWHEEL", "PULLEY_CRANK") else "BLK_BLOCK")
                pivot_mode = "origin" if role in ("CRANK_SHAFT", "FLYWHEEL", "PULLEY_CRANK", "BLK_BLOCK", "BLK_HEAD", "BLK_HEAD_B2") else "bbox_center"
                comp = {
                    "componentId": comp_id,
                    "glbNodeName": nm,
                    "role": role,
                    "pivotMode": pivot_mode,
                }
                if parent:
                    comp["parentComponentId"] = parent
                components.append(comp)
                if role == "CRANK_SHAFT":
                    joints.append({
                        "jointId": "j_crank_main",
                        "jointType": "revolute",
                        "parentComponentId": "BLK_BLOCK" if "BLK_BLOCK" in used_single else comp_id,
                        "childComponentId": comp_id,
                        "anchorEngineM": [0.0, 0.0, 0.0],
                        "axisEngine": [0.0, 0.0, -1.0],
                    })
                    bindings.append({
                        "bindingId": "b_crank_rot",
                        "readOnly": True,
                        "targetComponentId": comp_id,
                        "targetProperty": "rotation.z",
                        "sourceChannel": "crank.theta",
                        "scale": -1.0,
                        "offset": 0.0,
                    })
                matched = True
                break
        if matched:
            continue

        for role, rx in CYL_PATTERNS:
            m = rx.match(nm)
            if m:
                idx = int(m.group(1)) - 1
                if 0 <= idx < n_cyl and (role, idx) not in used_cyl:
                    used_cyl.add((role, idx))
                    comp_id = f"{role}_{idx + 1:02d}"
                    components.append({
                        "componentId": comp_id,
                        "glbNodeName": nm,
                        "role": role,
                        "cylIndex": idx,
                        "parentComponentId": "BLK_BLOCK",
                        "pivotMode": "origin",
                    })
                    if role == "PISTON":
                        bindings.append({
                            "bindingId": f"b_piston_{idx + 1:02d}",
                            "readOnly": True,
                            "targetComponentId": comp_id,
                            "targetProperty": "position.y",
                            "sourceChannel": f"pose[{idx}].y_piston",
                            "scale": 1.0,
                            "offset": 0.0,
                        })
                break

    if not components:
        raise ValueError(f"No recognized engine component nodes found in {glb_path} (nodes={nodes[:10]})")

    # Fix parentComponentId references if BLK_BLOCK wasn't present in partial exports
    comp_ids = {c["componentId"] for c in components}
    for c in components:
        if "parentComponentId" in c and c["parentComponentId"] not in comp_ids:
            del c["parentComponentId"]
    for j in joints:
        if j["parentComponentId"] not in comp_ids:
            j["parentComponentId"] = j["childComponentId"]

    asset_id = args.asset_id or os.path.splitext(os.path.basename(glb_path))[0]
    glb_uri = args.glb_uri or f"./assets/{os.path.basename(glb_path)}"
    doc = {
        "schemaVersion": SCHEMA_VERSION,
        "assetMetadata": {
            "assetId": asset_id,
            "engineProfileId": args.profile_id or f"custom_{n_cyl}cyl",
            "glbUri": glb_uri,
            "glbSha256": glb_sha,
            "generator": "tools/cad_to_glb_pipeline.py:package",
            "authoringUnits": args.units,
            "unitScaleToMeters": unit_scale,
        },
        "coordinateMapping": {
            "sourceFrame": args.frame,
            "targetFrame": "ENGINE_Z_AXIAL_Y_UP_M",
            "basisMatrix3x3": basis,
            "originOffsetM": [0.0, 0.0, 0.0],
            "restPoseMode": "assembled_theta0",
        },
        "valvetrainRig": {
            "type": args.valvetrain,
            "intakeTiltDeg": 20.0,
            "exhaustTiltDeg": 20.0,
            "mirrorVBank": True,
        },
        "components": components,
        "joints": joints,
        "physicsBindings": bindings,
        "shaderHooks": {
            "thermalHooks": [
                {"componentId": "BLK_BLOCK", "sourceTempChannel": "t_block_K", "coldK": 330.0, "hotK": 420.0, "emissiveRgb": [0.85, 0.25, 0.05]}
            ] if "BLK_BLOCK" in comp_ids else [],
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
    os.makedirs(os.path.dirname(os.path.abspath(args.out_registry)), exist_ok=True)
    with open(args.out_registry, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=2)
        f.write("\n")
    print(f"PACKAGED {glb_path} ({glb_bytes} B, sha256={glb_sha[:12]}...) -> {args.out_registry} ({len(components)} components, det={det:+.2f})")


def verify_pair(glb_path, reg_path):
    errors = []
    if not os.path.isfile(glb_path):
        return False, [f"Missing GLB: {glb_path}"]
    if not os.path.isfile(reg_path):
        return False, [f"Missing Registry JSON: {reg_path}"]

    gltf, actual_sha, glb_bytes, has_bin = parse_glb_json(glb_path)
    if not has_bin:
        errors.append("GLB missing BIN chunk")

    with open(reg_path, "r", encoding="utf-8") as f:
        reg = json.load(f)

    if reg.get("schemaVersion") != SCHEMA_VERSION:
        errors.append(f"schemaVersion={reg.get('schemaVersion')} != {SCHEMA_VERSION}")

    am = reg.get("assetMetadata", {})
    exp_sha = am.get("glbSha256", "")
    if exp_sha != actual_sha:
        errors.append(f"SHA-256 mismatch: expected={exp_sha[:16]} actual={actual_sha[:16]}")
    if not isinstance(am.get("unitScaleToMeters"), (int, float)) or am["unitScaleToMeters"] <= 0:
        errors.append("Invalid assetMetadata.unitScaleToMeters")

    cm = reg.get("coordinateMapping", {})
    ok_so3, det, so3_errs = check_so3_matrix(cm.get("basisMatrix3x3"))
    if not ok_so3:
        errors.extend(so3_errs)

    node_names = {nd.get("name", "") for nd in gltf.get("nodes", []) if nd.get("name")}
    comps = reg.get("components", [])
    if not comps:
        errors.append("components[] is empty")
    seen_ids = set()
    for c in comps:
        cid = c.get("componentId")
        gnm = c.get("glbNodeName")
        if cid in seen_ids:
            errors.append(f"Duplicate componentId: {cid}")
        seen_ids.add(cid)
        if gnm not in node_names:
            errors.append(f"Component {cid} references missing GLB node '{gnm}'")

    for j in reg.get("joints", []):
        if j.get("childComponentId") not in seen_ids:
            errors.append(f"Joint {j.get('jointId')} missing childComponentId '{j.get('childComponentId')}'")
    for b in reg.get("physicsBindings", []):
        if b.get("targetComponentId") not in seen_ids:
            errors.append(f"Binding {b.get('bindingId')} missing targetComponentId '{b.get('targetComponentId')}'")
        if b.get("readOnly") is not True:
            errors.append(f"Binding {b.get('bindingId')} must have readOnly=true")

    if errors:
        return False, errors
    print(f"  VERIFY PASS: {os.path.basename(glb_path)} ({glb_bytes/1024:.1f} KB, sha256={actual_sha[:12]}..., det={det:+.2f}, comps={len(comps)})")
    return True, []


def main():
    p = argparse.ArgumentParser(description="HM TECH M6 CAD/GLB -> Geometry Registry Pipeline")
    sub = p.add_subparsers(dest="cmd", required=True)

    pg = sub.add_parser("generate", help="Generate Option-A GLB + Geometry Registry manifest(s)")
    pg.add_argument("--all-fixtures", action="store_true", help="Generate I4, V6, V8, BOXER4 Option-A fixtures in web/assets/")
    pg.add_argument("--layout", choices=["I4", "V6", "V8", "BOXER4", "1CYL"], help="Single layout to generate")
    pg.add_argument("--spec", help="Path to ENGINE_SPEC_SCHEMA JSON file")
    pg.add_argument("--out-dir", default="web/assets", help="Output directory")

    pp = sub.add_parser("package", help="Validate external GLB and emit v1.1 Geometry Registry JSON")
    pp.add_argument("--glb", required=True, help="Input GLB path")
    pp.add_argument("--out-registry", required=True, help="Output registry JSON path")
    pp.add_argument("--frame", default="FACTORY_OPTION_A_X_AXIAL", choices=list(FRAME_BASIS.keys()))
    pp.add_argument("--units", default="mm", choices=["mm", "m"])
    pp.add_argument("--ncyl", type=int, default=4)
    pp.add_argument("--valvetrain", default="DOHC", choices=["DOHC", "SOHC", "OHV"])
    pp.add_argument("--asset-id", default=None)
    pp.add_argument("--profile-id", default=None)
    pp.add_argument("--glb-uri", default=None)

    pv = sub.add_parser("verify", help="Verify GLB + Registry JSON integrity (SHA-256, SO(3), node coverage)")
    pv.add_argument("--all-fixtures", action="store_true", help="Verify all 4 Option-A fixtures in web/assets/")
    pv.add_argument("glb", nargs="?")
    pv.add_argument("registry", nargs="?")

    args = p.parse_args()

    if args.cmd == "generate":
        geoms = load_ssot_geoms()
        if args.all_fixtures:
            for tag in ("i4", "v6", "v8", "boxer4"):
                glb_p, reg_p, sha, nc, nj = generate_option_a_fixture(tag, geoms[tag], args.out_dir)
                print(f"Generated {glb_p} + {reg_p} (comps={nc}, joints={nj}, sha256={sha[:12]}...)")
        elif args.spec:
            tag, geom = geom_from_spec_json(args.spec)
            glb_p, reg_p, sha, nc, nj = generate_option_a_fixture(tag, geom, args.out_dir)
            print(f"Generated {glb_p} + {reg_p} (comps={nc}, joints={nj}, sha256={sha[:12]}...)")
        elif args.layout:
            tag = args.layout.lower()
            glb_p, reg_p, sha, nc, nj = generate_option_a_fixture(tag, geoms[tag], args.out_dir)
            print(f"Generated {glb_p} + {reg_p} (comps={nc}, joints={nj}, sha256={sha[:12]}...)")
        else:
            p.error("generate requires --all-fixtures, --layout, or --spec")

    elif args.cmd == "package":
        package_external_glb(args)

    elif args.cmd == "verify":
        pairs = []
        if args.all_fixtures:
            for tag in ("i4", "v6", "v8", "boxer4"):
                aid = PROFILE_MAP[tag][0]
                pairs.append((f"web/assets/{aid}.glb", f"web/assets/{aid}_registry.json"))
        elif args.glb and args.registry:
            pairs.append((args.glb, args.registry))
        else:
            p.error("verify requires --all-fixtures OR <glb> <registry>")

        all_ok = True
        for gp, rp in pairs:
            ok, errs = verify_pair(gp, rp)
            if not ok:
                all_ok = False
                print(f"  VERIFY FAIL ({gp}):")
                for e in errs:
                    print(f"    - {e}")
        if not all_ok:
            sys.exit(1)


if __name__ == "__main__":
    main()

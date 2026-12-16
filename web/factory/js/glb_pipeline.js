import * as THREE from '../../vendor/three.module.min.js';
import { GEOMETRY_CLASSIFICATION, SO3_OPTION_A_TO_ENGINE, registry } from './part_registry.js';
import { computeSha256Hex } from '../../glb_loader.js';
import { validateGeometryRegistry } from '../../geometry_registry_loader.js';

const GLB_MAGIC      = 0x46546C67;
const GLB_CHUNK_JSON = 0x4E4F534A;
const GLB_CHUNK_BIN  = 0x004E4942;

export const MM_TO_M = 0.001;
export const M_TO_MM = 1000.0;
export const ROUND_TRIP_TOL_MM = 0.15;

export function disposeObject(root) {
  if (!root) return;
  root.traverse((obj) => {
    if (obj.geometry) obj.geometry.dispose();
    if (obj.material) {
      if (Array.isArray(obj.material)) obj.material.forEach((m) => m && m.dispose());
      else obj.material.dispose();
    }
  });
}

export function isNonExportableSpec(spec) {
  if (!spec) return false;
  const def = registry.get(spec.type);
  if (def && (def.noGlbExport || def.classification === GEOMETRY_CLASSIFICATION.NOT_APPLICABLE)) return true;
  return Boolean(spec.noGlbExport || spec.classification === GEOMETRY_CLASSIFICATION.NOT_APPLICABLE);
}

export function removeDegenerateTriangles(inputGeo, areaEps = 1e-10) {
  const pos = inputGeo.attributes.position;
  const norm = inputGeo.attributes.normal || null;
  const uv = inputGeo.attributes.uv || null;
  const idx = inputGeo.index;
  const triCount = idx ? Math.floor(idx.count / 3) : Math.floor(pos.count / 3);
  const kept = [];
  let removedCount = 0;

  const v0 = new THREE.Vector3(), v1 = new THREE.Vector3(), v2 = new THREE.Vector3();
  const e1 = new THREE.Vector3(), e2 = new THREE.Vector3(), cr = new THREE.Vector3();

  for (let t = 0; t < triCount; t++) {
    const i0 = idx ? idx.getX(t * 3)     : t * 3;
    const i1 = idx ? idx.getX(t * 3 + 1) : t * 3 + 1;
    const i2 = idx ? idx.getX(t * 3 + 2) : t * 3 + 2;
    if (i0 === i1 || i1 === i2 || i2 === i0) { removedCount++; continue; }
    v0.fromBufferAttribute(pos, i0);
    v1.fromBufferAttribute(pos, i1);
    v2.fromBufferAttribute(pos, i2);
    e1.subVectors(v1, v0);
    e2.subVectors(v2, v0);
    const area = 0.5 * cr.crossVectors(e1, e2).length();
    if (!Number.isFinite(area) || area <= areaEps) { removedCount++; continue; }
    kept.push(i0, i1, i2);
  }

  const out = new THREE.BufferGeometry();
  out.setAttribute('position', pos.clone());
  if (norm) out.setAttribute('normal', norm.clone());
  if (uv)   out.setAttribute('uv', uv.clone());
  out.setIndex(new THREE.BufferAttribute(pos.count > 65535 ? new Uint32Array(kept) : new Uint16Array(kept), 1));
  return { geometry: out, removedCount, keptCount: kept.length / 3 };
}

export function repairGeometryWinding(inputGeo) {
  const geo = inputGeo.clone();
  const pos = geo.attributes.position;
  if (!geo.index) {
    const seq = pos.count > 65535 ? new Uint32Array(pos.count) : new Uint16Array(pos.count);
    for (let i = 0; i < pos.count; i++) seq[i] = i;
    geo.setIndex(new THREE.BufferAttribute(seq, 1));
  }
  const idx = geo.index;
  const triCount = Math.floor(idx.count / 3);
  if (triCount === 0) return { geometry: geo, badWindingBefore: 0, badWindingAfter: 0, flippedTriangles: 0 };

  geo.computeBoundingBox();
  const diag = geo.boundingBox ? geo.boundingBox.min.distanceTo(geo.boundingBox.max) : 1.0;
  const invTol = 1.0 / Math.max(1e-6, diag * 1e-5);
  const posMap = new Map();
  const topo = new Int32Array(pos.count);
  let nextId = 0;
  for (let i = 0; i < pos.count; i++) {
    const k = `${Math.round(pos.getX(i) * invTol)},${Math.round(pos.getY(i) * invTol)},${Math.round(pos.getZ(i) * invTol)}`;
    let id = posMap.get(k);
    if (id === undefined) { id = nextId++; posMap.set(k, id); }
    topo[i] = id;
  }

  const edgeMap = new Map();
  const addEdge = (u, v, t) => {
    if (u === v) return;
    const key = u < v ? `${u}:${v}` : `${v}:${u}`;
    let list = edgeMap.get(key);
    if (!list) { list = []; edgeMap.set(key, list); }
    list.push({ tri: t, dir: u < v ? 1 : -1 });
  };
  for (let t = 0; t < triCount; t++) {
    addEdge(topo[idx.getX(t * 3)],     topo[idx.getX(t * 3 + 1)], t);
    addEdge(topo[idx.getX(t * 3 + 1)], topo[idx.getX(t * 3 + 2)], t);
    addEdge(topo[idx.getX(t * 3 + 2)], topo[idx.getX(t * 3)],     t);
  }

  const adj = Array.from({ length: triCount }, () => []);
  let badBefore = 0;
  for (const list of edgeMap.values()) {
    if (list.length === 2) {
      const same = list[0].dir === list[1].dir;
      if (same) badBefore++;
      adj[list[0].tri].push({ nbr: list[1].tri, flipRel: same ? 1 : 0 });
      adj[list[1].tri].push({ nbr: list[0].tri, flipRel: same ? 1 : 0 });
    }
  }

  const visited = new Uint8Array(triCount);
  const flipFlag = new Uint8Array(triCount);
  const queue = new Int32Array(triCount);
  const p0 = new THREE.Vector3(), p1 = new THREE.Vector3(), p2 = new THREE.Vector3(), cr = new THREE.Vector3();

  for (let s = 0; s < triCount; s++) {
    if (visited[s]) continue;
    let qH = 0, qT = 0;
    queue[qT++] = s; visited[s] = 1;
    const comp = [];
    let bnd = 0, cx = 0, cy = 0, cz = 0;
    while (qH < qT) {
      const cur = queue[qH++];
      comp.push(cur);
      if (adj[cur].length < 3) bnd += (3 - adj[cur].length);
      const a = idx.getX(cur * 3), b = idx.getX(cur * 3 + 1), c = idx.getX(cur * 3 + 2);
      cx += (pos.getX(a) + pos.getX(b) + pos.getX(c)) / 3;
      cy += (pos.getY(a) + pos.getY(b) + pos.getY(c)) / 3;
      cz += (pos.getZ(a) + pos.getZ(b) + pos.getZ(c)) / 3;
      for (const e of adj[cur]) {
        if (!visited[e.nbr]) { visited[e.nbr] = 1; flipFlag[e.nbr] = flipFlag[cur] ^ e.flipRel; queue[qT++] = e.nbr; }
      }
    }
    cx /= comp.length; cy /= comp.length; cz /= comp.length;
    let vol = 0;
    for (const t of comp) {
      const i0 = idx.getX(t * 3);
      const i1 = idx.getX(t * 3 + (flipFlag[t] ? 2 : 1));
      const i2 = idx.getX(t * 3 + (flipFlag[t] ? 1 : 2));
      p0.set(pos.getX(i0) - cx, pos.getY(i0) - cy, pos.getZ(i0) - cz);
      p1.set(pos.getX(i1) - cx, pos.getY(i1) - cy, pos.getZ(i1) - cz);
      p2.set(pos.getX(i2) - cx, pos.getY(i2) - cy, pos.getZ(i2) - cz);
      vol += p0.dot(cr.crossVectors(p1, p2)) / 6.0;
    }
    if (bnd === 0 && comp.length >= 4 && vol < -1e-12) {
      badBefore++;
      for (const t of comp) flipFlag[t] ^= 1;
    }
  }

  let flippedTriangles = 0;
  const arr = idx.array;
  for (let t = 0; t < triCount; t++) {
    if (flipFlag[t]) {
      const tmp = arr[t * 3 + 1]; arr[t * 3 + 1] = arr[t * 3 + 2]; arr[t * 3 + 2] = tmp;
      flippedTriangles++;
    }
  }
  idx.needsUpdate = true;
  geo.computeVertexNormals();

  let badAfter = 0;
  for (const list of edgeMap.values()) {
    if (list.length === 2) {
      const d0 = list[0].dir * (flipFlag[list[0].tri] ? -1 : 1);
      const d1 = list[1].dir * (flipFlag[list[1].tri] ? -1 : 1);
      if (d0 === d1) badAfter++;
    }
  }
  return { geometry: geo, badWindingBefore: badBefore, badWindingAfter: badAfter, flippedTriangles };
}

export function prepareExportScene(entries, options = {}) {
  const targetFrame = options.targetFrame || 'FACTORY_OPTION_A_X_AXIAL';
  const toSO3 = targetFrame === 'ENGINE_Z_AXIAL_Y_UP_M';
  const stripUV = options.stripUnusedUVs !== false;

  const exportRoot = new THREE.Group();
  exportRoot.name = options.rootName || 'HM_Part_Factory_Export';

  const stats = {
    targetFrame, exportedParts: 0, skippedNotApplicable: 0, meshCount: 0,
    trianglesAfter: 0, degenerateRemoved: 0, windingBadBefore: 0, windingBadAfter: 0, uvStripped: 0,
  };

  const rootInv = new THREE.Matrix4(), relMat = new THREE.Matrix4();
  const basisMat = new THREE.Matrix4();
  if (toSO3) {
    const b = SO3_OPTION_A_TO_ENGINE;
    basisMat.set(b[0]*MM_TO_M, b[1]*MM_TO_M, b[2]*MM_TO_M, 0, b[3]*MM_TO_M, b[4]*MM_TO_M, b[5]*MM_TO_M, 0, b[6]*MM_TO_M, b[7]*MM_TO_M, b[8]*MM_TO_M, 0, 0, 0, 0, 1);
  } else {
    basisMat.makeScale(MM_TO_M, MM_TO_M, MM_TO_M);
  }

  for (const { spec, object } of entries) {
    if (!object) continue;
    if (isNonExportableSpec(spec)) { stats.skippedNotApplicable++; continue; }

    object.updateMatrixWorld(true);
    rootInv.copy(object.matrixWorld).invert();
    const partNode = new THREE.Group();
    partNode.name = (spec && spec.component_name) || object.name || 'Part';

    const wp = new THREE.Vector3(), wq = new THREE.Quaternion(), ws = new THREE.Vector3();
    object.matrixWorld.decompose(wp, wq, ws);
    if (toSO3) {
      partNode.position.set(wp.z * MM_TO_M, wp.y * MM_TO_M, -wp.x * MM_TO_M);
      const q90 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI * 0.5);
      partNode.quaternion.copy(q90).multiply(wq).multiply(q90.clone().invert());
    } else {
      partNode.position.set(wp.x * MM_TO_M, wp.y * MM_TO_M, wp.z * MM_TO_M);
      partNode.quaternion.copy(wq);
    }

    object.traverse((child) => {
      if (!child.isMesh || !child.geometry || !child.visible) return;
      relMat.multiplyMatrices(rootInv, child.matrixWorld);
      let g = child.geometry.clone();
      g.applyMatrix4(relMat);

      const deg = removeDegenerateTriangles(g, 1e-8);
      g.dispose(); g = deg.geometry;
      stats.degenerateRemoved += deg.removedCount;
      if (deg.keptCount === 0) { g.dispose(); return; }

      const w = repairGeometryWinding(g);
      g.dispose(); g = w.geometry;
      stats.windingBadBefore += w.badWindingBefore;
      stats.windingBadAfter  += w.badWindingAfter;

      g.applyMatrix4(basisMat);
      g.computeVertexNormals();

      const mat = Array.isArray(child.material) ? child.material[0] : child.material;
      if (stripUV && !(mat && mat.map)) {
        if (g.attributes.uv) { g.deleteAttribute('uv'); stats.uvStripped++; }
      }
      if (g.attributes.tangent && !(mat && mat.normalMap)) g.deleteAttribute('tangent');

      const outMesh = new THREE.Mesh(g, mat ? mat.clone() : new THREE.MeshStandardMaterial({ color: 0x94a3b8 }));
      outMesh.name = child.name || `${partNode.name}_Mesh`;
      partNode.add(outMesh);
      stats.meshCount++;
      stats.trianglesAfter += g.index ? Math.floor(g.index.count / 3) : Math.floor(g.attributes.position.count / 3);
    });

    if (partNode.children.length > 0) {
      partNode.userData = { part_type: spec ? spec.type : 'custom', role: spec ? spec.role : 'STATIC_PART' };
      exportRoot.add(partNode);
      stats.exportedParts++;
    }
  }
  exportRoot.updateMatrixWorld(true);
  return { exportRoot, stats };
}

const pad4 = (n) => (n + 3) & ~3;

export function encodeGroupToGlbBuffer(rootGroup, assetExtras = {}) {
  rootGroup.updateMatrixWorld(true);
  const binParts = [], bufferViews = [], accessors = [], materials = [], meshes = [], nodes = [];
  const matMap = new Map();
  let binLen = 0;

  const appendBin = (typed, target) => {
    const pad = pad4(binLen) - binLen;
    if (pad) { binParts.push(new Uint8Array(pad)); binLen += pad; }
    const byteOffset = binLen;
    const bytes = new Uint8Array(typed.buffer, typed.byteOffset, typed.byteLength);
    binParts.push(bytes); binLen += bytes.byteLength;
    const bv = { buffer: 0, byteOffset, byteLength: bytes.byteLength };
    if (target) bv.target = target;
    bufferViews.push(bv);
    return bufferViews.length - 1;
  };

  const addMat = (mat) => {
    const key = mat ? mat.uuid : '__def__';
    if (matMap.has(key)) return matMap.get(key);
    const c = (mat && mat.color) ? mat.color : new THREE.Color(0x94a3b8);
    materials.push({
      name: (mat && mat.name) || `Mat_${materials.length}`,
      pbrMetallicRoughness: {
        baseColorFactor: [c.r, c.g, c.b, mat && typeof mat.opacity === 'number' ? mat.opacity : 1],
        metallicFactor: mat && typeof mat.metalness === 'number' ? mat.metalness : 0.4,
        roughnessFactor: mat && typeof mat.roughness === 'number' ? mat.roughness : 0.45,
      },
      doubleSided: Boolean(mat && mat.side === THREE.DoubleSide),
    });
    const idx = materials.length - 1;
    matMap.set(key, idx);
    return idx;
  };

  const addMesh = (mesh) => {
    const g = mesh.geometry;
    const p = g.attributes.position, n = g.attributes.normal, idx = g.index;
    const pArr = p.array instanceof Float32Array ? p.array : new Float32Array(p.array);
    const minP = [Infinity, Infinity, Infinity], maxP = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < p.count; i++) {
      for (let a = 0; a < 3; a++) {
        const v = pArr[i * 3 + a];
        if (v < minP[a]) minP[a] = v;
        if (v > maxP[a]) maxP[a] = v;
      }
    }
    const posAcc = accessors.length;
    accessors.push({ bufferView: appendBin(pArr, 34962), componentType: 5126, count: p.count, type: 'VEC3', min: minP, max: maxP });
    const attrs = { POSITION: posAcc };
    if (n) {
      const nArr = n.array instanceof Float32Array ? n.array : new Float32Array(n.array);
      attrs.NORMAL = accessors.length;
      accessors.push({ bufferView: appendBin(nArr, 34962), componentType: 5126, count: n.count, type: 'VEC3' });
    }
    const prim = { attributes: attrs, material: addMat(mesh.material), mode: 4 };
    if (idx) {
      const u32 = p.count > 65535;
      const iArr = u32 ? new Uint32Array(idx.array) : new Uint16Array(idx.array);
      prim.indices = accessors.length;
      accessors.push({ bufferView: appendBin(iArr, 34963), componentType: u32 ? 5125 : 5123, count: idx.count, type: 'SCALAR' });
    }
    meshes.push({ name: mesh.name || `Mesh_${meshes.length}`, primitives: [prim] });
    return meshes.length - 1;
  };

  const visit = (obj) => {
    const ni = nodes.length;
    const nd = { name: obj.name || `Node_${ni}` };
    nodes.push(nd);
    if (obj.position.lengthSq() > 0) nd.translation = [obj.position.x, obj.position.y, obj.position.z];
    if (Math.abs(obj.quaternion.w - 1) > 1e-7 || obj.quaternion.x || obj.quaternion.y || obj.quaternion.z) {
      nd.rotation = [obj.quaternion.x, obj.quaternion.y, obj.quaternion.z, obj.quaternion.w];
    }
    if (obj.isMesh && obj.geometry) nd.mesh = addMesh(obj);
    if (obj.userData && Object.keys(obj.userData).length) nd.extras = obj.userData;
    if (obj.children && obj.children.length) nd.children = obj.children.map(visit);
    return ni;
  };

  const rootIdx = visit(rootGroup);
  const bPad = pad4(binLen) - binLen;
  if (bPad) { binParts.push(new Uint8Array(bPad)); binLen += bPad; }

  const gltf = {
    asset: { version: '2.0', generator: 'HM Part Factory', extras: assetExtras },
    scene: 0, scenes: [{ name: rootGroup.name, nodes: [rootIdx] }],
    nodes, meshes, materials, accessors, bufferViews, buffers: [{ byteLength: binLen }],
  };
  const rawJson = new TextEncoder().encode(JSON.stringify(gltf));
  const jsonLen = pad4(rawJson.byteLength);
  const jsonBytes = new Uint8Array(jsonLen).fill(0x20);
  jsonBytes.set(rawJson, 0);

  const total = 12 + 8 + jsonLen + 8 + binLen;
  const buf = new ArrayBuffer(total);
  const dv = new DataView(buf), u8 = new Uint8Array(buf);
  dv.setUint32(0, GLB_MAGIC, true); dv.setUint32(4, 2, true); dv.setUint32(8, total, true);
  dv.setUint32(12, jsonLen, true);  dv.setUint32(16, GLB_CHUNK_JSON, true); u8.set(jsonBytes, 20);
  let off = 20 + jsonLen;
  dv.setUint32(off, binLen, true);  dv.setUint32(off + 4, GLB_CHUNK_BIN, true); off += 8;
  for (const part of binParts) { u8.set(part, off); off += part.byteLength; }
  return buf;
}

export function decodeGlbBufferToGroup(buf) {
  const dv = new DataView(buf);
  if (buf.byteLength < 20 || dv.getUint32(0, true) !== GLB_MAGIC) throw new Error('INVALID_GLB');
  const total = dv.getUint32(8, true);
  let off = 12, gltf = null, bin = null;
  while (off + 8 <= total) {
    const len = dv.getUint32(off, true), typ = dv.getUint32(off + 4, true); off += 8;
    if (typ === GLB_CHUNK_JSON) gltf = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, off, len)));
    else if (typ === GLB_CHUNK_BIN) bin = new Uint8Array(buf, off, len);
    off += len;
  }
  const nCompMap = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4 };
  const readAcc = (ai) => {
    const a = gltf.accessors[ai], bv = gltf.bufferViews[a.bufferView];
    const n = a.count * nCompMap[a.type];
    const start = bin.byteOffset + (bv.byteOffset || 0) + (a.byteOffset || 0);
    const sdv = new DataView(bin.buffer, start);
    if (a.componentType === 5126) { const o = new Float32Array(n); for (let i = 0; i < n; i++) o[i] = sdv.getFloat32(i * 4, true); return o; }
    if (a.componentType === 5125) { const o = new Uint32Array(n);  for (let i = 0; i < n; i++) o[i] = sdv.getUint32(i * 4, true);  return o; }
    const o = new Uint16Array(n); for (let i = 0; i < n; i++) o[i] = sdv.getUint16(i * 2, true); return o;
  };
  const mats = (gltf.materials || []).map((m) => {
    const bc = (m.pbrMetallicRoughness && m.pbrMetallicRoughness.baseColorFactor) || [0.7, 0.75, 0.8, 1];
    return new THREE.MeshStandardMaterial({ color: new THREE.Color(bc[0], bc[1], bc[2]), metalness: 0.5, roughness: 0.4 });
  });
  const buildNode = (ni) => {
    const nd = gltf.nodes[ni];
    let obj;
    if (nd.mesh !== undefined) {
      const pr = gltf.meshes[nd.mesh].primitives[0];
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(readAcc(pr.attributes.POSITION), 3));
      if (pr.attributes.NORMAL !== undefined) g.setAttribute('normal', new THREE.BufferAttribute(readAcc(pr.attributes.NORMAL), 3));
      if (pr.indices !== undefined) g.setIndex(new THREE.BufferAttribute(readAcc(pr.indices), 1));
      if (!g.attributes.normal) g.computeVertexNormals();
      obj = new THREE.Mesh(g, mats[pr.material] || new THREE.MeshStandardMaterial({ color: 0x94a3b8 }));
    } else obj = new THREE.Group();
    obj.name = nd.name || `Node_${ni}`;
    if (nd.translation) obj.position.set(...nd.translation);
    if (nd.rotation)    obj.quaternion.set(...nd.rotation);
    if (nd.children)    nd.children.forEach((ci) => obj.add(buildNode(ci)));
    return obj;
  };
  const root = new THREE.Group();
  (gltf.scenes[gltf.scene || 0].nodes || []).forEach((ni) => root.add(buildNode(ni)));
  root.updateMatrixWorld(true);
  return { root, gltf };
}

function measureMm(root, scale) {
  root.updateMatrixWorld(true);
  const box = new THREE.Box3(), v = new THREE.Vector3();
  let tris = 0;
  root.traverse((c) => {
    if (!c.isMesh || !c.geometry) return;
    const p = c.geometry.attributes.position;
    tris += c.geometry.index ? Math.floor(c.geometry.index.count / 3) : Math.floor(p.count / 3);
    for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(c.matrixWorld).multiplyScalar(scale); box.expandByPoint(v); }
  });
  return { box, tris };
}

export function verifyGlbRoundTrip(exportRootMeters, glbBuffer, tolMm = ROUND_TRIP_TOL_MM) {
  const ref = measureMm(exportRootMeters, M_TO_MM);
  const { root } = decodeGlbBufferToGroup(glbBuffer);
  const rt = measureMm(root, M_TO_MM);
  const maxBBoxErrMm = Math.max(
    Math.abs(ref.box.min.x - rt.box.min.x), Math.abs(ref.box.min.y - rt.box.min.y), Math.abs(ref.box.min.z - rt.box.min.z),
    Math.abs(ref.box.max.x - rt.box.max.x), Math.abs(ref.box.max.y - rt.box.max.y), Math.abs(ref.box.max.z - rt.box.max.z)
  );
  disposeObject(root);
  return { pass: maxBBoxErrMm <= tolMm && ref.tris === rt.tris && rt.tris > 0, maxBBoxErrMm, tolMm, refTris: ref.tris, rtTris: rt.tris, glbBytes: glbBuffer.byteLength };
}

export function buildGeometryRegistryManifest(entries, options = {}) {
  const opts = typeof options === 'string' ? { targetFrame: options } : (options || {});
  const targetFrame = opts.targetFrame || 'FACTORY_OPTION_A_X_AXIAL';
  const isEngine = targetFrame === 'ENGINE_Z_AXIAL_Y_UP_M';
  const glbSha256 = opts.glbSha256 || (opts.glbBuffer ? computeSha256Hex(opts.glbBuffer) : '');
  const assetId = opts.assetId || `hm_factory_${isEngine ? 'twin_so3' : 'opt_a'}`;
  const glbUri = opts.glbUri || `./assets/${assetId}.glb`;
  const engineProfileId = opts.engineProfileId || 'custom_factory_assembly';

  const CYL_ROLES = new Set(['PISTON', 'CONROD', 'VALVE_IN', 'VALVE_EX', 'RUNNER_IN', 'RUNNER_EX', 'CHAMBER_FX']);
  const exportable = entries.filter(({ spec, object }) => spec && object && !isNonExportableSpec(spec));

  let blockId = null;
  let crankId = null;
  for (const { spec } of exportable) {
    if (spec.role === 'BLK_BLOCK' && !blockId) blockId = spec.component_name;
    if (spec.role === 'CRANK_SHAFT' && !crankId) crankId = spec.component_name;
  }

  const roleCounts = new Map();
  const components = [];
  const joints = [];
  const physicsBindings = [];

  for (const { spec } of exportable) {
    const role = spec.role || 'BLK_BLOCK';
    const cid = spec.component_name;
    const comp = {
      componentId: cid,
      glbNodeName: cid,
      role,
      parentComponentId: null,
      pivotMode: (spec.pivot && spec.pivot.type) || 'origin',
    };
    if (role === 'BLK_BLOCK') {
      comp.parentComponentId = null;
    } else if ((role === 'FLYWHEEL' || role === 'PULLEY_CRANK') && crankId) {
      comp.parentComponentId = crankId;
    } else if (blockId && cid !== blockId) {
      comp.parentComponentId = blockId;
    }
    if (CYL_ROLES.has(role)) {
      const idx = roleCounts.get(role) || 0;
      roleCounts.set(role, idx + 1);
      comp.cylIndex = idx;
    }
    components.push(comp);

    if (role === 'CRANK_SHAFT') {
      if (blockId) {
        joints.push({
          jointId: 'j_crank_main',
          jointType: 'revolute',
          parentComponentId: blockId,
          childComponentId: cid,
          anchorEngineM: [0.0, 0.0, 0.0],
          axisEngine: [0.0, 0.0, -1.0],
        });
      }
      physicsBindings.push({
        bindingId: 'b_crank_rot',
        readOnly: true,
        targetComponentId: cid,
        targetProperty: 'rotation.z',
        sourceChannel: 'crank.theta',
        scale: -1.0,
        offset: 0.0,
      });
    } else if (role === 'FLYWHEEL') {
      if (crankId) {
        joints.push({
          jointId: 'j_flywheel',
          jointType: 'rigid',
          parentComponentId: crankId,
          childComponentId: cid,
          anchorEngineM: [0.0, 0.0, 0.0],
          axisEngine: [0.0, 0.0, 1.0],
        });
      }
      physicsBindings.push({
        bindingId: 'b_flywheel_rot',
        readOnly: true,
        targetComponentId: cid,
        targetProperty: 'rotation.z',
        sourceChannel: 'crank.theta',
        scale: -1.0,
        offset: 0.0,
      });
    }
  }

  const manifest = {
    schemaVersion: 'hmtech.geometry_registry.v1.1',
    assetMetadata: {
      assetId,
      engineProfileId,
      glbUri,
      glbSha256,
      generator: 'HM Part Factory (web/factory)',
      authoringUnits: 'm',
      unitScaleToMeters: 1.0,
    },
    coordinateMapping: {
      sourceFrame: isEngine ? 'ENGINE_Z_AXIAL' : targetFrame,
      targetFrame: 'ENGINE_Z_AXIAL_Y_UP_M',
      basisMatrix3x3: isEngine ? [1, 0, 0, 0, 1, 0, 0, 0, 1] : [...SO3_OPTION_A_TO_ENGINE],
      originOffsetM: [0.0, 0.0, 0.0],
      restPoseMode: 'assembled_theta0',
    },
    valvetrainRig: {
      type: 'DOHC',
      intakeTiltDeg: 20.0,
      exhaustTiltDeg: 20.0,
      mirrorVBank: true,
    },
    components,
    joints,
    physicsBindings,
    shaderHooks: {
      thermalHooks: blockId ? [{
        componentId: blockId,
        sourceTempChannel: 't_block_K',
        coldK: 330.0,
        hotK: 420.0,
        emissiveRgb: [0.85, 0.25, 0.05],
      }] : [],
      chamberFxHooks: [],
      runnerWave1D: {
        mode: 'emissive',
        intakeScaleKpa: 25.0,
        exhaustScaleKpa: 140.0,
        flipIntake: false,
        flipExhaust: false,
        centerlinesCad: {},
      },
    },
  };

  const validation = validateGeometryRegistry(manifest);
  return { manifest, validation };
}

export function exportEntriesToGlb(entries, options = {}) {
  const { exportRoot, stats } = prepareExportScene(entries, options);
  if (stats.exportedParts === 0) { disposeObject(exportRoot); throw new Error('EXPORT_REJECTED: No exportable parts.'); }
  const glbBuffer = encodeGroupToGlbBuffer(exportRoot, {
    coordinate_frame: stats.targetFrame, export_units: 'm', unit_scale_to_meters: 1.0, determinant: 1,
  });
  const roundTrip = verifyGlbRoundTrip(exportRoot, glbBuffer, ROUND_TRIP_TOL_MM);
  disposeObject(exportRoot);
  if (!roundTrip.pass) throw new Error(`ROUND_TRIP_FAIL: ${roundTrip.maxBBoxErrMm.toFixed(4)}mm > ${ROUND_TRIP_TOL_MM}mm`);
  const glbSha256 = computeSha256Hex(glbBuffer);
  const { manifest, validation } = buildGeometryRegistryManifest(entries, {
    ...options,
    targetFrame: stats.targetFrame,
    glbSha256,
  });
  return { glbBuffer, glbSha256, stats, roundTrip, manifest, validation };
}

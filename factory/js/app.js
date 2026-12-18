import { createMaterials } from './materials.js';
import { registry } from './parts/index.js';
import { createViewport } from './core_scene.js';
import {
  disposeObject, exportEntriesToGlb,
  decodeGlbBufferToGroup, M_TO_MM,
} from './glb_pipeline.js';

const $ = (id) => document.getElementById(id);
const mats = createMaterials();
const vp = createViewport($('viewport'));
const entries = new Map();
let selectedId = null;
let seq = 1;

const log = (msg) => { $('logBox').textContent = msg; };

function download(data, name, mime) {
  const url = URL.createObjectURL(new Blob([data], { type: mime }));
  const a = document.createElement('a'); a.href = url; a.download = name; a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1200);
}

function renderWorkspaceList() {
  const list = $('wsList');
  list.innerHTML = '';
  for (const [id, { spec }] of entries) {
    const btn = document.createElement('button');
    btn.className = `ws-item${id === selectedId ? ' active' : ''}`;
    btn.textContent = `${spec.component_name}${spec.noGlbExport ? ' [N/A]' : ''}`;
    btn.onclick = () => selectEntry(id);
    list.appendChild(btn);
  }
}

function renderInspector() {
  const box = $('paramBox');
  box.innerHTML = '';
  if (!selectedId || !entries.has(selectedId)) { box.innerHTML = '<div class="muted">Select a part to edit params.</div>'; return; }
  const entry = entries.get(selectedId);
  const def = registry.get(entry.spec.type);
  if (!def || !def.params.length) { box.innerHTML = '<div class="muted">No editable parameters.</div>'; return; }

  for (const p of def.params) {
    const val = entry.spec.params[p.key];
    const row = document.createElement('label');
    row.className = 'param-row';
    row.innerHTML = `<span>${p.label} <b class="cyan">${val}${p.unit}</b></span>
      <input type="range" min="${p.min}" max="${p.max}" step="${p.step}" value="${val}">`;
    const inp = row.querySelector('input');
    const lbl = row.querySelector('b');
    inp.oninput = () => {
      const nv = parseFloat(inp.value);
      lbl.textContent = `${nv}${p.unit}`;
      entry.spec.params[p.key] = nv;
      const oldPos = entry.object.position.clone();
      vp.assemblyGroup.remove(entry.object);
      disposeObject(entry.object);
      const rebuilt = def.build(entry.spec.params, mats);
      rebuilt.name = entry.spec.component_name;
      rebuilt.position.copy(oldPos);
      entry.object = rebuilt;
      vp.assemblyGroup.add(rebuilt);
    };
    box.appendChild(row);
  }
}

function selectEntry(id) {
  selectedId = id;
  renderWorkspaceList();
  renderInspector();
  if (id && entries.has(id)) vp.frameObject(entries.get(id).object);
}

function addPart(type) {
  const built = registry.buildInstance(type, null, mats, String(seq++).padStart(2, '0'));
  entries.set(built.spec.id, built);
  vp.assemblyGroup.add(built.object);
  selectEntry(built.spec.id);
  log(`Added ${built.spec.component_name} (${built.spec.classification})`);
}

// Populate Catalog
const catSel = $('partTypeSelect');
for (const def of registry.list()) {
  const opt = document.createElement('option');
  opt.value = def.type;
  opt.textContent = `${def.category} — ${def.label}`;
  catSel.appendChild(opt);
}

$('btnAdd').onclick = () => addPart(catSel.value);
$('btnDelete').onclick = () => {
  if (!selectedId || !entries.has(selectedId)) return;
  const e = entries.get(selectedId);
  vp.assemblyGroup.remove(e.object); disposeObject(e.object);
  entries.delete(selectedId);
  selectedId = entries.size ? entries.keys().next().value : null;
  renderWorkspaceList(); renderInspector();
};
$('btnClear').onclick = () => {
  for (const e of entries.values()) { vp.assemblyGroup.remove(e.object); disposeObject(e.object); }
  entries.clear(); selectedId = null; renderWorkspaceList(); renderInspector();
};

const getExportTarget = (selOnly) => selOnly && selectedId && entries.has(selectedId)
  ? [entries.get(selectedId)] : Array.from(entries.values());

$('btnExportGlb').onclick = () => {
  try {
    const frame = $('frameSelect').value;
    const tag = frame === 'ENGINE_Z_AXIAL_Y_UP_M' ? 'TwinSO3' : 'OptA';
    const fileName = `HM_Assembly_${tag}.glb`;
    const res = exportEntriesToGlb(getExportTarget(false), {
      targetFrame: frame, rootName: 'HM_Assembly', assetId: `hm_assembly_${tag.toLowerCase()}`, glbUri: `./assets/${fileName}`,
    });
    download(res.glbBuffer, fileName, 'model/gltf-binary');
    log(`EXPORT PASS | ${frame} | parts=${res.stats.exportedParts} (N/A skip=${res.stats.skippedNotApplicable}) | sha256=${res.glbSha256.slice(0, 12)}.. | RT=${res.roundTrip.maxBBoxErrMm.toFixed(5)}mm | v1.1=${res.validation.ok ? 'VALID' : 'ERR'}`);
  } catch (err) { log(`EXPORT ERROR: ${err.message}`); }
};

$('btnExportReg').onclick = () => {
  try {
    const frame = $('frameSelect').value;
    const tag = frame === 'ENGINE_Z_AXIAL_Y_UP_M' ? 'TwinSO3' : 'OptA';
    const fileName = `HM_Assembly_${tag}.glb`;
    const res = exportEntriesToGlb(getExportTarget(false), {
      targetFrame: frame, rootName: 'HM_Assembly', assetId: `hm_assembly_${tag.toLowerCase()}`, glbUri: `./assets/${fileName}`,
    });
    if (!res.validation.ok) throw new Error(`v1.1 invalid: ${res.validation.errors[0]}`);
    download(JSON.stringify(res.manifest, null, 2), `HM_Assembly_${tag}_registry.json`, 'application/json');
    log(`v1.1 Registry PASS | comps=${res.manifest.components.length} | sha256=${res.glbSha256.slice(0, 12)}.. | det=+1`);
  } catch (err) { log(`REGISTRY ERROR: ${err.message}`); }
};

$('btnImportGlb').onclick = () => $('glbInput').click();
$('glbInput').onchange = async (ev) => {
  const f = ev.target.files[0]; if (!f) return;
  const { root } = decodeGlbBufferToGroup(await f.arrayBuffer());
  root.scale.multiplyScalar(M_TO_MM);
  const id = `imp_${seq++}`;
  const spec = { id, type: 'imported', component_name: f.name.replace(/\.glb$/i, ''), classification: 'IMPORTED', role: 'STATIC_PART', params: {} };
  entries.set(id, { spec, object: root });
  vp.assemblyGroup.add(root);
  selectEntry(id);
  log(`Imported ${f.name} (m -> mm)`);
  ev.target.value = '';
};

// Boot with starter Piston
addPart('piston');

// Interactive AutoCAD / Blender GLB Node Mapper Panel + DOHC/SOHC Valve Tilt + rig_manifest.json I/O

import {
    STATIC_OVERRIDE,
    VALVETRAIN_PRESETS,
    buildRoleOptions,
    normalizeManifest,
    serializeManifest,
} from './glb_rig_adapter.js';

function escHtml(s) {
    return String(s)
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;');
}

export function createGlbNodeMapperUI(containerEl, hooks) {
    if (!containerEl) return null;

    const uiState = {
        open: false,
        search: '',
        filter: 'all',
    };

    containerEl.innerHTML = `
      <div class="nm-toolbar">
        <input type="text" class="nm-search" id="nm-search" placeholder="Filter GLB node name..." />
        <select id="nm-filter" title="Filter nodes">
          <option value="all">All Nodes</option>
          <option value="mapped">Mapped</option>
          <option value="unbound">Unbound / Static</option>
        </select>
        <select id="nm-rest-mode" title="CAD Pivot Mode">
          <option value="assembled_theta0">Pivot: AutoCAD World @ θ=0</option>
          <option value="local_origin">Pivot: Local Part Origin</option>
        </select>
        <span class="nm-off-grp" title="Engine Frame Origin Offset (mm)">
          Offset(mm)
          <input type="number" id="nm-off-x" step="1" value="0" />
          <input type="number" id="nm-off-y" step="1" value="0" />
          <input type="number" id="nm-off-z" step="1" value="0" />
        </span>
      </div>
      <div class="nm-toolbar">
        <select id="nm-vt-preset" title="Valvetrain Valve Stem Tilt Preset">
          <option value="DOHC_PENTROOF">DOHC Pent-Roof (20° / 20°)</option>
          <option value="SOHC_CANTED">SOHC Canted (15° / 15°)</option>
          <option value="SOHC_PARALLEL">SOHC Parallel Wedge (12° / -12°)</option>
          <option value="OHV_VERTICAL">OHV Vertical (0° / 0°)</option>
          <option value="CUSTOM">Custom Tilt</option>
        </select>
        <span class="nm-off-grp" title="Intake & Exhaust Valve Stem Tilt Angles (deg)">
          In°<input type="number" id="nm-vt-in" min="-45" max="45" step="0.5" value="20" />
          Ex°<input type="number" id="nm-vt-ex" min="-45" max="45" step="0.5" value="20" />
        </span>
        <label class="nm-chk" title="Mirror intake/exhaust side across V6/V8 banks (intake in V-valley)">
          <input type="checkbox" id="nm-vt-mirror" checked /> Mirror V-Bank
        </label>
        <input type="file" id="nm-manifest-file" accept=".json,application/json" style="display:none" />
        <button type="button" id="nm-btn-load">Load manifest.json</button>
        <button type="button" id="nm-btn-save">Save manifest.json</button>
        <button type="button" id="nm-btn-reset">Reset Map</button>
      </div>
      <div class="nm-meta" id="nm-meta">Load a .glb file to map custom AutoCAD/Blender node names.</div>
      <div class="nm-table-wrap">
        <table class="nm-table">
          <thead>
            <tr>
              <th style="width:32px">3D</th>
              <th>GLB Node Name</th>
              <th style="width:78px">Status</th>
              <th>Assigned Physics Role</th>
            </tr>
          </thead>
          <tbody id="nm-tbody"></tbody>
        </table>
      </div>
    `;

    const elSearch = containerEl.querySelector('#nm-search');
    const elFilter = containerEl.querySelector('#nm-filter');
    const elRestMode = containerEl.querySelector('#nm-rest-mode');
    const elOffX = containerEl.querySelector('#nm-off-x');
    const elOffY = containerEl.querySelector('#nm-off-y');
    const elOffZ = containerEl.querySelector('#nm-off-z');
    const elVtPreset = containerEl.querySelector('#nm-vt-preset');
    const elVtIn = containerEl.querySelector('#nm-vt-in');
    const elVtEx = containerEl.querySelector('#nm-vt-ex');
    const elVtMirror = containerEl.querySelector('#nm-vt-mirror');
    const elFile = containerEl.querySelector('#nm-manifest-file');
    const btnLoad = containerEl.querySelector('#nm-btn-load');
    const btnSave = containerEl.querySelector('#nm-btn-save');
    const btnReset = containerEl.querySelector('#nm-btn-reset');
    const elMeta = containerEl.querySelector('#nm-meta');
    const elTbody = containerEl.querySelector('#nm-tbody');

    function detectVtPreset(vt) {
        for (const [k, p] of Object.entries(VALVETRAIN_PRESETS)) {
            if (p.type === vt.type &&
                Math.abs(p.intakeTiltDeg - vt.intakeTiltDeg) < 1e-6 &&
                Math.abs(p.exhaustTiltDeg - vt.exhaustTiltDeg) < 1e-6) {
                return k;
            }
        }
        return 'CUSTOM';
    }

    function syncHeaderControls() {
        const m = hooks.getManifest();
        elRestMode.value = m.restPoseMode || 'assembled_theta0';
        const off = m.originOffsetM || [0, 0, 0];
        elOffX.value = Math.round(off[0] * 1000 * 100) / 100;
        elOffY.value = Math.round(off[1] * 1000 * 100) / 100;
        elOffZ.value = Math.round(off[2] * 1000 * 100) / 100;

        const vt = m.valvetrain || VALVETRAIN_PRESETS.DOHC_PENTROOF;
        elVtIn.value = vt.intakeTiltDeg;
        elVtEx.value = vt.exhaustTiltDeg;
        elVtMirror.checked = !!vt.mirrorVBank;
        elVtPreset.value = detectVtPreset(vt);
    }

    function render() {
        containerEl.hidden = !uiState.open;
        if (!uiState.open) return;

        syncHeaderControls();
        const rig = hooks.getRig();
        const nCyl = hooks.getNCyl();
        if (!rig) {
            elMeta.textContent = 'No .glb loaded. Click "Load AutoCAD .glb" or choose a Test I4/V6/V8 .glb first.';
            elTbody.innerHTML = '';
            return;
        }

        const nodes = rig.getNodeTable();
        const rpt = rig.getBindingReport();
        const hi = rig.getHighlightedNode();
        const opts = buildRoleOptions(nCyl);

        const q = uiState.search.trim().toLowerCase();
        const filtered = nodes.filter((nd) => {
            if (q && !nd.rawName.toLowerCase().includes(q) &&
                !nd.canonicalTarget.toLowerCase().includes(q)) {
                return false;
            }
            if (uiState.filter === 'mapped') return nd.status === 'auto' || nd.status === 'manual';
            if (uiState.filter === 'unbound') return nd.status === 'static' || nd.status === 'conflict';
            return true;
        });

        const mappedCnt = nodes.filter((n) => n.status === 'auto' || n.status === 'manual').length;
        const vt = rpt.valvetrain || {};
        const conflictTxt = (rpt.conflicts && rpt.conflicts.length > 0)
            ? ` · ⚠ ${rpt.conflicts.length} conflict(s): ${rpt.conflicts.slice(0, 2).join(', ')}`
            : '';
        elMeta.textContent = `Nodes: ${nodes.length} (${mappedCnt} mapped) · ${vt.type || 'DOHC'} ${vt.intakeTiltDeg}°/${vt.exhaustTiltDeg}° · Layout: ${nCyl} cyl${conflictTxt}`;

        const rowsHtml = [];
        for (let i = 0; i < filtered.length; i++) {
            const nd = filtered[i];
            const isHi = (hi === nd.rawName);
            const selVal = nd.override || '';
            const badgeCls = `nm-badge nm-badge-${nd.status}`;
            const badgeTxt = nd.status.toUpperCase();
            const typeHint = nd.isMesh ? `${nd.triCount}△` : 'GRP';

            const optParts = [
                `<option value=""${selVal === '' ? ' selected' : ''}>(Auto${nd.canonicalTarget && !nd.override ? ': ' + nd.canonicalTarget : ''})</option>`,
                `<option value="${STATIC_OVERRIDE}"${selVal === STATIC_OVERRIDE ? ' selected' : ''}>STATIC (Unbound)</option>`,
                '<optgroup label="Global Assemblies">',
            ];
            for (let s = 0; s < opts.singles.length; s++) {
                const o = opts.singles[s];
                optParts.push(`<option value="${o.value}"${selVal === o.value ? ' selected' : ''}>${o.label}</option>`);
            }
            optParts.push('</optgroup><optgroup label="Per-Cylinder Parts">');
            for (let c = 0; c < opts.cylinders.length; c++) {
                const o = opts.cylinders[c];
                optParts.push(`<option value="${o.value}"${selVal === o.value ? ' selected' : ''}>${o.label}</option>`);
            }
            optParts.push('</optgroup>');

            rowsHtml.push(`
              <tr data-raw="${escHtml(nd.rawName)}" class="${isHi ? 'nm-row-hi' : ''}">
                <td><button type="button" class="nm-hi-btn${isHi ? ' active' : ''}" data-hi="${escHtml(nd.rawName)}" title="Highlight in 3D">👁</button></td>
                <td class="nm-name"><span>${escHtml(nd.rawName)}</span> <small class="nm-tris">${typeHint}</small></td>
                <td><span class="${badgeCls}">${badgeTxt}</span></td>
                <td><select class="nm-role-sel" data-node="${escHtml(nd.rawName)}">${optParts.join('')}</select></td>
              </tr>
            `);
        }
        elTbody.innerHTML = rowsHtml.join('');
    }

    elSearch.addEventListener('input', () => { uiState.search = elSearch.value; render(); });
    elFilter.addEventListener('change', () => { uiState.filter = elFilter.value; render(); });

    elRestMode.addEventListener('change', () => {
        hooks.getManifest().restPoseMode = elRestMode.value;
        hooks.onManifestChanged();
    });

    function onOffsetChange() {
        const m = hooks.getManifest();
        m.originOffsetM = [
            (Number(elOffX.value) || 0) * 0.001,
            (Number(elOffY.value) || 0) * 0.001,
            (Number(elOffZ.value) || 0) * 0.001,
        ];
        hooks.onManifestChanged();
    }
    elOffX.addEventListener('change', onOffsetChange);
    elOffY.addEventListener('change', onOffsetChange);
    elOffZ.addEventListener('change', onOffsetChange);

    elVtPreset.addEventListener('change', () => {
        const p = VALVETRAIN_PRESETS[elVtPreset.value];
        if (!p) return;
        const m = hooks.getManifest();
        m.valvetrain = { ...p, mirrorVBank: elVtMirror.checked };
        hooks.onManifestChanged();
    });

    function onVtAnglesChange() {
        const m = hooks.getManifest();
        const inDeg = Math.max(-45, Math.min(45, Number(elVtIn.value) || 0));
        const exDeg = Math.max(-45, Math.min(45, Number(elVtEx.value) || 0));
        m.valvetrain = {
            type: (inDeg === 0 && exDeg === 0) ? 'OHV' : (m.valvetrain.type === 'SOHC' ? 'SOHC' : 'DOHC'),
            intakeTiltDeg: inDeg,
            exhaustTiltDeg: exDeg,
            mirrorVBank: !!elVtMirror.checked,
        };
        hooks.onManifestChanged();
    }
    elVtIn.addEventListener('change', onVtAnglesChange);
    elVtEx.addEventListener('change', onVtAnglesChange);
    elVtMirror.addEventListener('change', onVtAnglesChange);

    elTbody.addEventListener('change', (ev) => {
        const sel = ev.target.closest('select.nm-role-sel');
        if (!sel) return;
        const rawName = sel.getAttribute('data-node');
        const val = sel.value;
        const m = hooks.getManifest();
        if (!val) delete m.nodeMap[rawName];
        else m.nodeMap[rawName] = val;
        hooks.onManifestChanged();
    });

    elTbody.addEventListener('click', (ev) => {
        const btn = ev.target.closest('button.nm-hi-btn');
        if (!btn) return;
        const rig = hooks.getRig();
        if (rig) {
            rig.highlightNode(btn.getAttribute('data-hi'));
            render();
        }
    });

    btnLoad.addEventListener('click', () => elFile.click());
    elFile.addEventListener('change', async (ev) => {
        const file = ev.target.files && ev.target.files[0];
        if (!file) return;
        try {
            const norm = normalizeManifest(JSON.parse(await file.text()));
            hooks.onManifestLoaded(norm, file.name);
        } catch (err) {
            elMeta.textContent = `Manifest JSON Error: ${err && err.message ? err.message : String(err)}`;
        }
        elFile.value = '';
    });

    btnSave.addEventListener('click', () => {
        const json = serializeManifest(hooks.getManifest());
        const blob = new Blob([json], { type: 'application/json' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        const base = (hooks.getLabel() || 'engine').replace(/\.glb$/i, '').replace(/[^a-zA-Z0-9_-]+/g, '_');
        a.href = url;
        a.download = `${base}_rig_manifest.json`;
        document.body.appendChild(a);
        a.click();
        a.remove();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
        elMeta.textContent = `Saved ${a.download} (${Object.keys(hooks.getManifest().nodeMap).length} overrides).`;
    });

    btnReset.addEventListener('click', () => {
        const m = hooks.getManifest();
        m.nodeMap = {};
        m.originOffsetM = [0, 0, 0];
        m.restPoseMode = 'assembled_theta0';
        m.valvetrain = { ...VALVETRAIN_PRESETS.DOHC_PENTROOF };
        hooks.onManifestChanged();
    });

    return {
        setOpen(flag) {
            uiState.open = !!flag;
            if (!uiState.open && hooks.getRig()) hooks.getRig().highlightNode(null);
            render();
        },
        toggle() {
            this.setOpen(!uiState.open);
            return uiState.open;
        },
        isOpen() { return uiState.open; },
        refresh: render,
    };
}

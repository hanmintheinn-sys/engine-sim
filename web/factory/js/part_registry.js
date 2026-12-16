export const GEOMETRY_CLASSIFICATION = Object.freeze({
  PRODUCTION_CAD:       'PRODUCTION_CAD',
  PROTOTYPE_PARAMETRIC: 'PROTOTYPE_PARAMETRIC',
  NOT_APPLICABLE:       'NOT_APPLICABLE',
});

export const SO3_OPTION_A_TO_ENGINE = Object.freeze([
  0, 0, 1,
  0, 1, 0,
 -1, 0, 0,
]);

export class PartRegistry {
  constructor() {
    this._defs = new Map();
  }

  register(def) {
    if (!def || !def.type || typeof def.build !== 'function') {
      throw new Error(`Invalid part definition: ${def && def.type}`);
    }
    const normalized = {
      type: def.type,
      label: def.label || def.type,
      category: def.category || 'General',
      classification: def.classification || GEOMETRY_CLASSIFICATION.PROTOTYPE_PARAMETRIC,
      noGlbExport: Boolean(def.noGlbExport || def.classification === GEOMETRY_CLASSIFICATION.NOT_APPLICABLE),
      role: def.role || 'STATIC_PART',
      pivot: def.pivot || { type: 'origin', local_mm: [0, 0, 0], axis: [1, 0, 0] },
      params: Array.isArray(def.params) ? def.params : [],
      build: def.build,
    };
    this._defs.set(normalized.type, normalized);
    return normalized;
  }

  get(type) { return this._defs.get(type) || null; }
  list()    { return Array.from(this._defs.values()); }

  defaultParams(type) {
    const def = this.get(type);
    const out = {};
    if (!def) return out;
    for (const p of def.params) out[p.key] = p.default;
    return out;
  }

  buildInstance(type, customParams, mats, idSuffix = '01') {
    const def = this.get(type);
    if (!def) throw new Error(`Unknown part type: ${type}`);
    const params = { ...this.defaultParams(type), ...(customParams || {}) };
    const object = def.build(params, mats);
    const componentName = `${def.type.toUpperCase()}_${idSuffix}`;
    object.name = componentName;
    const spec = {
      id: `${def.type}_${idSuffix}_${Date.now().toString(36)}`,
      type: def.type,
      component_name: componentName,
      category: def.category,
      classification: def.classification,
      noGlbExport: def.noGlbExport,
      role: def.role,
      pivot: { ...def.pivot },
      params,
    };
    return { spec, object };
  }
}

export const registry = new PartRegistry();

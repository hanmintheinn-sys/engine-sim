#include "sil_registry.h"
#include <string.h>

void sil_bench_init(SilBench *bench)
{
    if (!bench) {
        return;
    }
    memset(bench, 0, sizeof(*bench));
    sil_bus_init(&bench->bus);
}

int32_t sil_reg_register_type(SilBench *bench, const PartVTable *vt)
{
    int32_t i;

    if (!bench || !vt || !vt->type_name || !vt->step) {
        return -1;
    }
    for (i = 0; i < bench->n_types; ++i) {
        if (bench->types[i] && bench->types[i]->type_name &&
            strcmp(bench->types[i]->type_name, vt->type_name) == 0) {
            return i;
        }
    }
    if (bench->n_types < 0 || bench->n_types >= SIL_MAX_VTABLE_TYPES) {
        return -1;
    }
    i = bench->n_types++;
    bench->types[i] = vt;
    return i;
}

static const PartVTable *find_vtable(const SilBench *bench, const char *type_name)
{
    int32_t i;
    for (i = 0; i < bench->n_types; ++i) {
        const PartVTable *vt = bench->types[i];
        if (vt && vt->type_name && strcmp(vt->type_name, type_name) == 0) {
            return vt;
        }
    }
    return NULL;
}

int32_t sil_reg_add_part(SilBench *bench,
                         const char *type_name,
                         const int32_t *in_socks, int n_in,
                         const int32_t *out_socks, int n_out,
                         const double *cfg_params)
{
    const PartVTable *vt;
    PartInstance *p;
    int i;

    if (!bench || !type_name) {
        return -1;
    }
    if (bench->n_parts < 0 || bench->n_parts >= SIL_MAX_PARTS) {
        return -1;
    }
    if (n_in < 0 || n_in > SIL_PART_MAX_PORTS || n_out < 0 || n_out > SIL_PART_MAX_PORTS) {
        return -1;
    }
    if ((n_in > 0 && !in_socks) || (n_out > 0 && !out_socks)) {
        return -1;
    }

    vt = find_vtable(bench, type_name);
    if (!vt) {
        return -1;
    }

    for (i = 0; i < n_in; ++i) {
        if (in_socks[i] < 0 || in_socks[i] >= bench->bus.n_sockets) {
            return -1;
        }
    }
    for (i = 0; i < n_out; ++i) {
        if (out_socks[i] < 0 || out_socks[i] >= bench->bus.n_sockets) {
            return -1;
        }
    }

    p = &bench->parts[bench->n_parts];
    memset(p, 0, sizeof(*p));
    p->id     = bench->n_parts;
    p->active = 1;
    p->vtable = vt;
    for (i = 0; i < SIL_PART_MAX_PORTS; ++i) {
        p->in_sock[i]  = (i < n_in)  ? in_socks[i]  : -1;
        p->out_sock[i] = (i < n_out) ? out_socks[i] : -1;
    }

    if (vt->init) {
        vt->init(p, cfg_params);
    }

    bench->n_parts++;
    return p->id;
}

void sil_bench_step(SilBench *bench, double dt)
{
    int32_t b, i;

    if (!bench || !isfinite(dt) || dt < 0.0) {
        return;
    }

    for (b = (int32_t)SIL_BRANCH_MECH; b <= (int32_t)SIL_BRANCH_HARNESS; ++b) {
        for (i = 0; i < bench->n_parts; ++i) {
            PartInstance *p = &bench->parts[i];
            if (p->active && p->vtable && p->vtable->step && p->vtable->branch_id == b) {
                p->vtable->step(p, bench->bus.sockets, dt);
            }
        }
    }
}

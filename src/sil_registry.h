#ifndef SIL_REGISTRY_H
#define SIL_REGISTRY_H

#include "sil_bus.h"

/* ============================================================================
 * Phase 4B — Zero-Malloc SIL Part Registry & Workbench Bench
 * ============================================================================ */

#define SIL_MAX_PARTS        64
#define SIL_MAX_VTABLE_TYPES 32
#define SIL_PART_MAX_PORTS   4
#define SIL_PART_MAX_PARAMS  12
#define SIL_PART_MAX_STATE   8

typedef enum {
    SIL_BRANCH_MECH     = 0,
    SIL_BRANCH_FLUID    = 1,
    SIL_BRANCH_SENSOR   = 2,
    SIL_BRANCH_ACTUATOR = 3,
    SIL_BRANCH_HARNESS  = 4
} SilBranchId;

typedef struct PartInstance PartInstance;

typedef struct {
    const char *type_name;   /* e.g. "sensor.ckp_vr", "sensor.map_piezo" */
    int32_t     branch_id;   /* SilBranchId                              */
    void (*init)(PartInstance *self, const double *cfg_params);
    void (*step)(PartInstance *self, PhysSocket *sockets, double dt);
} PartVTable;

struct PartInstance {
    int32_t           id;
    int32_t           active;
    const PartVTable *vtable;
    int32_t           in_sock[SIL_PART_MAX_PORTS];
    int32_t           out_sock[SIL_PART_MAX_PORTS];
    double            params[SIL_PART_MAX_PARAMS];
    double            state[SIL_PART_MAX_STATE];
};

typedef struct {
    SilBus            bus;
    int32_t           n_parts;
    int32_t           n_types;
    const PartVTable *types[SIL_MAX_VTABLE_TYPES];
    PartInstance      parts[SIL_MAX_PARTS];
} SilBench;

CORE_STATIC_ASSERT(sizeof(PartInstance) % sizeof(double) == 0, "PartInstance stride");
CORE_STATIC_ASSERT(sizeof(SilBench) % sizeof(double) == 0, "SilBench stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(SilBench) == CORE_ALIGNOF(double), "SilBench align");

void    sil_bench_init(SilBench *bench);
int32_t sil_reg_register_type(SilBench *bench, const PartVTable *vt);
int32_t sil_reg_add_part(SilBench *bench,
                         const char *type_name,
                         const int32_t *in_socks, int n_in,
                         const int32_t *out_socks, int n_out,
                         const double *cfg_params);
void    sil_bench_step(SilBench *bench, double dt);

#endif /* SIL_REGISTRY_H */

#ifndef SIL_BUS_H
#define SIL_BUS_H

#include "core_types.h"

/* ============================================================================
 * Phase 4B — Parameter-Free SIL Physical Socket Bus
 * Sockets carry ONLY pure SI physical effort/flow variables (no part params).
 * ============================================================================ */

#define SIL_MAX_SOCKETS 128

typedef enum {
    SOCK_MECH_ROT  = 0,  /* effort=omega [rad/s], flow=torque [N*m], aux0=theta [rad] */
    SOCK_FLUID_GAS = 1,  /* effort=p [Pa], flow=mdot [kg/s], aux0=T [K], aux1=lambda  */
    SOCK_THERMAL   = 2,  /* effort=T [K], flow=q_dot [W]                              */
    SOCK_ELEC_SIG  = 3   /* effort=V [V], flow=I [A], aux0=R_out [Ohm], aux1=v_peak   */
} SocketDomain;

typedef enum {
    SOCK_FAULT_NONE        = 0,
    SOCK_FAULT_OPEN        = (1 << 0), /* Floating / pull-up rail */
    SOCK_FAULT_SHORT_GND   = (1 << 1), /* Forced 0.0 V            */
    SOCK_FAULT_SHORT_VBATT = (1 << 2)  /* Forced V_batt (12.6 V)  */
} SocketFaultFlags;

typedef struct {
    int32_t domain;
    int32_t flags;
    double  effort;
    double  flow;
    double  aux0;
    double  aux1;
} PhysSocket;

typedef struct {
    int32_t    n_sockets;
    int32_t    _pad;
    PhysSocket sockets[SIL_MAX_SOCKETS];
} SilBus;

CORE_STATIC_ASSERT(sizeof(PhysSocket) % sizeof(double) == 0, "PhysSocket stride");
CORE_STATIC_ASSERT(sizeof(SilBus) % sizeof(double) == 0, "SilBus stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(SilBus) == CORE_ALIGNOF(double), "SilBus align");

void    sil_bus_init(SilBus *bus);
int32_t sil_bus_alloc_socket(SilBus *bus, SocketDomain domain); /* returns index or -1 */
void    sil_bus_set_fault(SilBus *bus, int32_t sock_id, int32_t fault_flags);
void    sil_bus_apply_elec_fault(PhysSocket *s, double v_batt);

#endif /* SIL_BUS_H */

#include "sil_bus.h"
#include <string.h>

void sil_bus_init(SilBus *bus)
{
    if (!bus) {
        return;
    }
    memset(bus, 0, sizeof(*bus));
}

int32_t sil_bus_alloc_socket(SilBus *bus, SocketDomain domain)
{
    int32_t idx;

    if (!bus || bus->n_sockets < 0 || bus->n_sockets >= SIL_MAX_SOCKETS) {
        return -1;
    }
    if (domain < SOCK_MECH_ROT || domain > SOCK_ELEC_SIG) {
        return -1;
    }

    idx = bus->n_sockets++;
    memset(&bus->sockets[idx], 0, sizeof(bus->sockets[idx]));
    bus->sockets[idx].domain = (int32_t)domain;
    bus->sockets[idx].flags  = (int32_t)SOCK_FAULT_NONE;
    return idx;
}

void sil_bus_set_fault(SilBus *bus, int32_t sock_id, int32_t fault_flags)
{
    if (!bus || sock_id < 0 || sock_id >= bus->n_sockets) {
        return;
    }
    bus->sockets[sock_id].flags = fault_flags;
}

void sil_bus_apply_elec_fault(PhysSocket *s, double v_batt)
{
    if (!s) {
        return;
    }
    if (s->flags & SOCK_FAULT_SHORT_GND) {
        s->effort = 0.0;
        s->aux1   = 0.0;
    } else if (s->flags & SOCK_FAULT_SHORT_VBATT) {
        s->effort = v_batt;
        s->aux1   = v_batt;
    } else if (s->flags & SOCK_FAULT_OPEN) {
        s->effort = 5.0;
        s->aux0   = 1.0e7;
    }
}

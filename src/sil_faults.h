#ifndef SIL_FAULTS_H
#define SIL_FAULTS_H

#include <stdint.h>
#include <string.h>

#define FAULT_MAX_CYL 16

typedef enum {
    WG_FAULT_NONE         = 0,
    WG_FAULT_STUCK_OPEN   = 1,
    WG_FAULT_STUCK_CLOSED = 2,
    WG_FAULT_STUCK_POS    = 3
} WastegateFaultMode;

typedef struct {
    double  ring_blowby_cda_m2[FAULT_MAX_CYL];
    double  valve_in_leak_cda_m2[FAULT_MAX_CYL];
    double  valve_ex_leak_cda_m2[FAULT_MAX_CYL];
    double  inj_clog_frac[FAULT_MAX_CYL];
    int32_t wg_fault_mode;
    int32_t _pad;
    double  wg_stuck_pos;
    double  p_crankcase_pa;
} SilPartFaults;

static inline void sil_faults_init(SilPartFaults *f) {
    if (!f) return;
    memset(f, 0, sizeof(*f));
    f->wg_fault_mode  = WG_FAULT_NONE;
    f->p_crankcase_pa = 101325.0;
}

double sil_fault_orifice_mdot(double cda_m2, double p_up, double T_up,
                              double p_dn, double gamma, double R_gas);

#endif /* SIL_FAULTS_H */

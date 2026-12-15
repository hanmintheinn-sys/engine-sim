#include "core_pulley_damper.h"
#include <math.h>
#include <string.h>

static const double PD_PI = 3.14159265358979323846;

void core_pulley_init_default(PulleyDamperState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    PulleyDamperCfg *c = &st->cfg;
    c->hub_id_m              = 0.032;   /* 32 mm crank snout bore   */
    c->hub_od_m              = 0.105;   /* 105 mm hub OD            */
    c->ring_id_m             = 0.115;   /* 5 mm elastomer thickness */
    c->ring_od_m             = 0.160;   /* 160 mm pulley OD         */
    c->thickness_m           = 0.028;   /* 28 mm width (6PK belt)   */
    c->rho_steel             = 7250.0;
    c->n_ribs                = 6;
    c->fault_delaminated     = 0;

    /* Tuned ~260 Hz harmonic damper for typical I4 crank torsional mode */
    c->k_elastomer_Nm_rad    = 24000.0;
    c->c_elastomer_Nms_rad   = 2.6;
    c->k_crank_snout_Nm_rad  = 52000.0;
    c->c_crank_snout_Nms_rad = 0.35;

    /* Engine mounts (~14 Hz vertical bounce mode for 140 kg engine) */
    c->m_engine_kg           = 140.0;
    c->k_mount_Nm            = 1.1e6;
    c->c_mount_Nsm           = 3200.0;
    c->fault_mount_torn      = 0;

    core_pulley_validate(c);
}

int core_pulley_validate(PulleyDamperCfg *c) {
    if (!c) return -1;
    if (c->hub_id_m < 0.0 || c->hub_od_m <= c->hub_id_m) return -1;
    if (c->ring_id_m < c->hub_od_m || c->ring_od_m <= c->ring_id_m) return -1;
    if (c->thickness_m <= 0.0 || c->rho_steel <= 100.0) return -1;
    if (c->k_crank_snout_Nm_rad <= 0.0 || c->m_engine_kg <= 1.0) return -1;

    double r_hi = 0.5 * c->hub_id_m;
    double r_ho = 0.5 * c->hub_od_m;
    double r_ri = 0.5 * c->ring_id_m;
    double r_ro = 0.5 * c->ring_od_m;

    c->mass_hub_kg  = c->rho_steel * PD_PI * (r_ho * r_ho - r_hi * r_hi) * c->thickness_m;
    c->mass_ring_kg = c->rho_steel * PD_PI * (r_ro * r_ro - r_ri * r_ri) * c->thickness_m;

    c->J_hub_kgm2   = 0.5 * c->mass_hub_kg  * (r_ho * r_ho + r_hi * r_hi);
    c->J_ring_kgm2  = 0.5 * c->mass_ring_kg * (r_ro * r_ro + r_ri * r_ri);

    if (c->J_ring_kgm2 > 1e-9 && c->k_elastomer_Nm_rad > 0.0) {
        double wn = sqrt(c->k_elastomer_Nm_rad / c->J_ring_kgm2);
        c->f_damper_hz = wn / (2.0 * PD_PI);
        c->zeta_damper = c->c_elastomer_Nms_rad / (2.0 * sqrt(c->k_elastomer_Nm_rad * c->J_ring_kgm2));
    } else {
        c->f_damper_hz = 0.0;
        c->zeta_damper = 0.0;
    }
    return 0;
}

void core_pulley_step(PulleyDamperState *st, double tau_firing_ripple_Nm,
                      double tau_belt_load_Nm, double F_shaking_N, double dt) {
    if (!st || dt <= 0.0) return;
    const PulleyDamperCfg *c = &st->cfg;

    /* 1. 2-DOF Crank Snout + Harmonic Damper Ring (symplectic Euler) */
    double k_el = c->fault_delaminated ? 0.0 : c->k_elastomer_Nm_rad;
    double c_el = c->fault_delaminated ? 0.02 : c->c_elastomer_Nms_rad;

    double dth = st->theta_snout_rad - st->theta_ring_rad;
    double dw  = st->omega_snout_rads - st->omega_ring_rads;
    double tau_el = k_el * dth + c_el * dw;

    double J_snout = c->J_hub_kgm2 + 0.008; /* hub + front crank throw inertia */
    double tau_snout_net = tau_firing_ripple_Nm - tau_belt_load_Nm
                         - c->k_crank_snout_Nm_rad * st->theta_snout_rad
                         - c->c_crank_snout_Nms_rad * st->omega_snout_rads
                         - tau_el;

    double alpha_s = tau_snout_net / J_snout;
    double alpha_r = (c->J_ring_kgm2 > 1e-9) ? (tau_el / c->J_ring_kgm2) : 0.0;

    st->omega_snout_rads += alpha_s * dt;
    st->theta_snout_rad  += st->omega_snout_rads * dt;
    st->omega_ring_rads  += alpha_r * dt;
    st->theta_ring_rad   += st->omega_ring_rads * dt;

    st->tau_elastomer_Nm = tau_el;
    st->P_elastomer_W    = c_el * dw * dw;

    /* 2. Engine Block Mount Vertical Vibration (disabled when external 6-DOF solver owns mounts) */
    if (!c->mount_external) {
        double k_mnt = c->fault_mount_torn ? (0.20 * c->k_mount_Nm)  : c->k_mount_Nm;
        double c_mnt = c->fault_mount_torn ? (0.25 * c->c_mount_Nsm) : c->c_mount_Nsm;

        double a_y = (F_shaking_N - k_mnt * st->y_mount_m - c_mnt * st->v_mount_ms) / c->m_engine_kg;
        st->v_mount_ms  += a_y * dt;
        st->y_mount_m   += st->v_mount_ms * dt;
        st->a_mount_ms2  = a_y;
    } else {
        st->v_mount_ms  = 0.0;
        st->y_mount_m   = 0.0;
        st->a_mount_ms2 = 0.0;
    }
}

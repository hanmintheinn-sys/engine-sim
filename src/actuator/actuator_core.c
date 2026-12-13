#include "actuator_core.h"
#include <math.h>
#include <stddef.h>

static double clamp_d(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* 1. Ignition Coil (L/R Dwell + IGBT Saturation + Secondary Flyback) */
static void ign_coil_init(PartInstance *self, const double *cfg) {
    static const double def[5] = { 0.7, 0.0035, 12.0, 100.0, 35000.0 };
    for (int i = 0; i < 5; i++) self->params[i] = cfg ? cfg[i] : def[i];
    for (int i = 0; i < SIL_PART_MAX_STATE; i++) self->state[i] = 0.0;
}

static void ign_coil_step(PartInstance *self, PhysSocket *socks, double dt) {
    int32_t in0 = self->in_sock[0], out0 = self->out_sock[0];
    if (in0 < 0 || out0 < 0) return;

    const PhysSocket *cmd = &socks[in0];
    PhysSocket *out = &socks[out0];

    double R = self->params[0] > 1e-6 ? self->params[0] : 0.7;
    double L = self->params[1] > 1e-9 ? self->params[1] : 0.0035;
    double I_sat = self->params[2] > 0.1 ? self->params[2] : 12.0;
    double ratio = self->params[3] > 1.0 ? self->params[3] : 100.0;
    double v_clamp = self->params[4] > 100.0 ? self->params[4] : 35000.0;
    double vbatt = cmd->aux0 > 1.0 ? cmd->aux0 : 12.6;

    int on = (cmd->effort > 2.5) ? 1 : 0;
    if (cmd->flags & (SOCK_FAULT_OPEN | SOCK_FAULT_SHORT_GND)) on = 0;
    if (cmd->flags & SOCK_FAULT_SHORT_VBATT) on = 1;

    double I = self->state[0];
    int prev_on = (self->state[1] > 0.5) ? 1 : 0;
    double last_e = self->state[2];
    double v_sec = 0.0;

    if (on) {
        double I_inf = vbatt / R;
        I = I_inf + (I - I_inf) * exp(-dt * R / L);
        if (I > I_sat) I = I_sat;
    } else if (prev_on && I > 1e-4) {
        last_e = 0.5 * L * I * I;
        v_sec = clamp_d(I * R * ratio * 20.0, 0.0, v_clamp);
        I = 0.0;
    } else {
        I = 0.0;
    }

    self->state[0] = I;
    self->state[1] = (double)on;
    self->state[2] = last_e;

    out->effort = v_sec;
    out->flow   = I;
    out->aux0   = 0.5 * L * I * I;
    out->aux1   = last_e;
    sil_bus_apply_elec_fault(out, vbatt);
}

/* 2. Solenoid Injector (L/R Current + Opening/Closing Lag + Orifice Flow) */
static void inj_sol_init(PartInstance *self, const double *cfg) {
    static const double def[8] = { 12.0, 0.008, 0.65, 0.35, 0.0008, 0.0005, 2.2e-7, 750.0 };
    for (int i = 0; i < 8; i++) self->params[i] = cfg ? cfg[i] : def[i];
    for (int i = 0; i < SIL_PART_MAX_STATE; i++) self->state[i] = 0.0;
}

static void inj_sol_step(PartInstance *self, PhysSocket *socks, double dt) {
    int32_t in0 = self->in_sock[0], in1 = self->in_sock[1];
    int32_t out0 = self->out_sock[0], out1 = self->out_sock[1];
    if (in0 < 0 || in1 < 0 || out0 < 0 || out1 < 0) return;

    const PhysSocket *cmd = &socks[in0];
    const PhysSocket *rail = &socks[in1];
    PhysSocket *out_e = &socks[out0];
    PhysSocket *out_f = &socks[out1];

    double R = self->params[0], L = self->params[1];
    double I_open = self->params[2], I_hold = self->params[3];
    double t_open = self->params[4], t_close = self->params[5];
    double CdA = self->params[6], rho = self->params[7];
    double vbatt = cmd->aux0 > 1.0 ? cmd->aux0 : 12.6;

    int on = (cmd->effort > 2.5) ? 1 : 0;
    if (cmd->flags & (SOCK_FAULT_OPEN | SOCK_FAULT_SHORT_GND)) on = 0;
    if (cmd->flags & SOCK_FAULT_SHORT_VBATT) on = 1;

    double I = self->state[0];
    double lift = self->state[1];

    double I_tgt = on ? (vbatt / R) : 0.0;
    I = I_tgt + (I - I_tgt) * exp(-dt * R / L);

    if (I >= I_open) lift += dt / (t_open > 1e-6 ? t_open : 1e-6);
    else if (I < I_hold) lift -= dt / (t_close > 1e-6 ? t_close : 1e-6);
    lift = clamp_d(lift, 0.0, 1.0);

    double dp = rail->effort - 101325.0;
    if (dp < 0.0) dp = 0.0;
    double mdot = lift * CdA * sqrt(2.0 * rho * dp);

    self->state[0] = I;
    self->state[1] = lift;

    out_e->effort = on ? vbatt : 0.0;
    out_e->flow   = I;
    out_e->aux1   = lift;
    sil_bus_apply_elec_fault(out_e, vbatt);

    out_f->effort = rail->effort;
    out_f->flow   = mdot;
}

/* 3. Piezo Injector (RC Stack Charge + Fast Needle Lift + Orifice Flow) */
static void inj_piezo_init(PartInstance *self, const double *cfg) {
    static const double def[6] = { 8.0, 3.5e-6, 140.0, 0.00015, 3.0e-7, 835.0 };
    for (int i = 0; i < 6; i++) self->params[i] = cfg ? cfg[i] : def[i];
    for (int i = 0; i < SIL_PART_MAX_STATE; i++) self->state[i] = 0.0;
}

static void inj_piezo_step(PartInstance *self, PhysSocket *socks, double dt) {
    int32_t in0 = self->in_sock[0], in1 = self->in_sock[1];
    int32_t out0 = self->out_sock[0], out1 = self->out_sock[1];
    if (in0 < 0 || in1 < 0 || out0 < 0 || out1 < 0) return;

    const PhysSocket *cmd = &socks[in0];
    const PhysSocket *rail = &socks[in1];
    PhysSocket *out_e = &socks[out0];
    PhysSocket *out_f = &socks[out1];

    double R = self->params[0], C = self->params[1];
    double v_nom = self->params[2], t_open = self->params[3];
    double CdA = self->params[4], rho = self->params[5];
    double v_drv = cmd->aux0 > 1.0 ? cmd->aux0 : v_nom;

    double u = (cmd->effort > 2.5) ? 1.0 : clamp_d(cmd->effort, 0.0, 1.0);
    if (cmd->flags & (SOCK_FAULT_OPEN | SOCK_FAULT_SHORT_GND)) u = 0.0;
    if (cmd->flags & SOCK_FAULT_SHORT_VBATT) u = 1.0;

    double V = self->state[0];
    double lift = self->state[1];
    double V_tgt = u * v_drv;
    double tau_rc = R * C;
    double I = (V_tgt - V) / R;
    V = V_tgt + (V - V_tgt) * exp(-dt / (tau_rc > 1e-9 ? tau_rc : 1e-9));

    double lift_tgt = clamp_d(V / v_nom, 0.0, 1.0);
    lift = lift_tgt + (lift - lift_tgt) * exp(-dt / (t_open > 1e-6 ? t_open : 1e-6));
    lift = clamp_d(lift, 0.0, 1.0);

    double dp = rail->effort - 101325.0;
    if (dp < 0.0) dp = 0.0;
    double mdot = lift * CdA * sqrt(2.0 * rho * dp);

    self->state[0] = V;
    self->state[1] = lift;

    out_e->effort = V;
    out_e->flow   = I;
    out_e->aux1   = lift;
    sil_bus_apply_elec_fault(out_e, 12.6);

    out_f->effort = rail->effort;
    out_f->flow   = mdot;
}

/* 4. ETC H-Bridge DC Motor + Return-Spring Limp-Home */
static void etc_hb_init(PartInstance *self, const double *cfg) {
    static const double def[8] = { 2.2, 0.0015, 0.025, 0.025, 4.0e-5, 2.0e-4, 0.08, 0.12 };
    for (int i = 0; i < 8; i++) self->params[i] = cfg ? cfg[i] : def[i];
    for (int i = 0; i < SIL_PART_MAX_STATE; i++) self->state[i] = 0.0;
    self->state[2] = self->params[7]; /* start at theta_limp_rad */
}

static void etc_hb_step(PartInstance *self, PhysSocket *socks, double dt) {
    int32_t in0 = self->in_sock[0];
    int32_t out0 = self->out_sock[0], out1 = self->out_sock[1];
    if (in0 < 0 || out0 < 0 || out1 < 0) return;

    const PhysSocket *cmd = &socks[in0];
    PhysSocket *out_e = &socks[out0];
    PhysSocket *out_m = &socks[out1];

    double Ra = self->params[0], La = self->params[1];
    double Kt = self->params[2], Ke = self->params[3];
    double J = self->params[4], B = self->params[5];
    double Ks = self->params[6], th_limp = self->params[7];
    double vbatt = cmd->aux0 > 1.0 ? cmd->aux0 : 12.6;

    double u = clamp_d(cmd->effort, -1.0, 1.0);
    if (cmd->flags & (SOCK_FAULT_OPEN | SOCK_FAULT_SHORT_GND)) u = 0.0;

    double I = self->state[0];
    double om = self->state[1];
    double th = self->state[2];
    double h = dt * 0.25;
    const double TH_MAX = 1.5707963267948966;

    for (int k = 0; k < 4; k++) {
        double dI  = (u * vbatt - Ra * I - Ke * om) / La;
        double dom = (Kt * I - B * om - Ks * (th - th_limp)) / J;
        I  += h * dI;
        om += h * dom;
        th += h * om;
        if (th < 0.0) { th = 0.0; if (om < 0.0) om = 0.0; }
        if (th > TH_MAX) { th = TH_MAX; if (om > 0.0) om = 0.0; }
    }

    self->state[0] = I;
    self->state[1] = om;
    self->state[2] = th;

    out_e->effort = u * vbatt;
    out_e->flow   = I;
    sil_bus_apply_elec_fault(out_e, vbatt);

    out_m->effort = om;
    out_m->flow   = Kt * I;
    out_m->aux0   = th;
}

static const PartVTable VT_IGN_COIL  = { "actuator.ign_coil",     SIL_BRANCH_ACTUATOR, ign_coil_init,  ign_coil_step  };
static const PartVTable VT_INJ_SOL   = { "actuator.inj_solenoid", SIL_BRANCH_ACTUATOR, inj_sol_init,   inj_sol_step   };
static const PartVTable VT_INJ_PIEZO = { "actuator.inj_piezo",    SIL_BRANCH_ACTUATOR, inj_piezo_init, inj_piezo_step };
static const PartVTable VT_ETC_HB    = { "actuator.etc_hbridge",  SIL_BRANCH_ACTUATOR, etc_hb_init,    etc_hb_step    };

void actuator_core_register_all(SilBench *bench) {
    sil_reg_register_type(bench, &VT_IGN_COIL);
    sil_reg_register_type(bench, &VT_INJ_SOL);
    sil_reg_register_type(bench, &VT_INJ_PIEZO);
    sil_reg_register_type(bench, &VT_ETC_HB);
}

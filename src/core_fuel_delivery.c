#include "core_fuel_delivery.h"
#include <math.h>
#include <string.h>

static const double FD_PI = 3.14159265358979323846;
static const double FD_G  = 9.80665;

static double fd_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_fuel_props_init(FuelProps *fp, FuelType type) {
    if (!fp) return;
    memset(fp, 0, sizeof(*fp));
    fp->type = type;
    switch (type) {
        case FUEL_DIESEL:
            fp->rho_kg_m3   = 835.0;
            fp->bulk_mod_pa = 1.60e9;
            fp->mu_Pa_s     = 3.0e-3;
            fp->p_vapor_pa  = 1.0e3;
            fp->lhv_J_kg    = 42.8e6;
            break;
        case FUEL_E85:
            fp->rho_kg_m3   = 785.0;
            fp->bulk_mod_pa = 1.15e9;
            fp->mu_Pa_s     = 1.1e-3;
            fp->p_vapor_pa  = 3.5e4;
            fp->lhv_J_kg    = 29.2e6;
            break;
        case FUEL_GASOLINE:
        default:
            fp->rho_kg_m3   = 745.0;
            fp->bulk_mod_pa = 1.30e9;
            fp->mu_Pa_s     = 5.0e-4;
            fp->p_vapor_pa  = 5.5e4;
            fp->lhv_J_kg    = 43.4e6;
            break;
    }
}

void core_fuel_init(FuelDeliveryState *st, FuelDeliveryType sys_type, FuelType fuel_type) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    FuelDeliveryCfg *c = &st->cfg;
    c->sys_type = sys_type;
    core_fuel_props_init(&c->fuel, fuel_type);

    c->tank_vol_m3      = 0.055;  /* 55 L tank */
    c->tank_height_m    = 0.25;
    c->tank_level_frac  = 0.75;

    c->lp_Q_max_m3s     = 6.0e-5; /* ~216 L/h */
    c->lp_p_shutoff_pa  = 6.0e5;  /* 6.0 bar deadhead */
    c->lp_v_nom_V       = 12.0;
    c->lp_I_nom_A       = 5.5;

    c->filter_c_clean   = 3.0e-12;
    c->filter_clog_frac = 0.0;
    c->pipe_length_m    = 2.8;
    c->pipe_diam_m      = 0.008;  /* 8 mm ID */

    if (sys_type == FUEL_SYS_CRDI) {
        c->hp_drive_type  = FHP_DRV_GEAR;
        c->hp_drive_ratio = 0.50;
        c->hp_drive_eff   = 0.96;
        c->hp_disp_m3_rev = 1.2e-6;  /* 1.2 cc/rev CP3/CP4 */
        c->hp_vol_eff     = 0.88;
        c->hp_mech_eff    = 0.84;
        c->hp_leak_G      = 3.0e-15;
        c->rail_vol_m3    = 3.5e-5;  /* 35 cc common rail */
        c->rail_p_max_pa  = 2.0e8;   /* 2000 bar */
        c->prv_G          = 4.0e-12;
    } else if (sys_type == FUEL_SYS_GDI) {
        c->hp_drive_type  = FHP_DRV_CAM_LOBE;
        c->hp_drive_ratio = 0.50;
        c->hp_drive_eff   = 0.95;
        c->hp_disp_m3_rev = 0.7e-6;  /* 0.7 cc/rev */
        c->hp_vol_eff     = 0.86;
        c->hp_mech_eff    = 0.82;
        c->hp_leak_G      = 5.0e-15;
        c->rail_vol_m3    = 4.5e-5;  /* 45 cc GDI rail */
        c->rail_p_max_pa  = 3.5e7;   /* 350 bar */
        c->prv_G          = 2.0e-11;
    } else { /* FUEL_SYS_PORT_EFI */
        c->hp_drive_type  = FHP_DRV_NONE;
        c->hp_drive_ratio = 0.0;
        c->hp_drive_eff   = 1.0;
        c->rail_vol_m3    = 2.0e-4;  /* 200 cc port rail */
        c->rail_p_max_pa  = 6.0e5;   /* 6 bar */
        c->prv_G          = 2.0e-9;  /* mechanical diaphragm FPR */
    }

    st->tank_fuel_m3 = c->tank_vol_m3 * c->tank_level_frac;
    st->p_rail_pa    = 0.0;
}

void core_fuel_step(FuelDeliveryState *st, const FuelSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const FuelDeliveryCfg *c = &st->cfg;
    FuelSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    int tank_empty = (st->tank_fuel_m3 <= 1e-6 || c->tank_level_frac <= 1e-4);
    double mu = (c->fuel.mu_Pa_s > 1e-5) ? c->fuel.mu_Pa_s : 1e-5;

    /* 1. Tank hydrostatic head + LP Electric Lift Pump */
    double p_head = tank_empty ? 0.0 : (c->fuel.rho_kg_m3 * FD_G * c->tank_height_m * c->tank_level_frac);
    double duty_lp = c->fault_lp_dead ? 0.0 : fd_clamp(in->lp_pump_duty, 0.0, 1.0);
    double v_scale = fd_clamp(in->v_bus_V / (c->lp_v_nom_V > 1.0 ? c->lp_v_nom_V : 12.0), 0.0, 1.4);

    double Q_lp_cap = (tank_empty || duty_lp <= 0.0) ? 0.0 : (c->lp_Q_max_m3s * duty_lp * v_scale);
    double p_lp_max = (tank_empty || duty_lp <= 0.0) ? 0.0 : (c->lp_p_shutoff_pa * duty_lp * v_scale + p_head);
    double I_lp     = (duty_lp > 0.0 && !c->fault_lp_dead) ? (c->lp_I_nom_A * duty_lp * v_scale) : 0.0;

    /* 2. Filter + Supply Pipe Hydraulic Resistance (SI Hagen-Poiseuille) */
    double clog   = fd_clamp(c->filter_clog_frac, 0.0, 0.999);
    double G_filt = (c->filter_c_clean * (1.0 - clog)) / mu;
    double R_filt = (G_filt > 1e-18) ? (1.0 / G_filt) : 1.0e18;

    double D = (c->pipe_diam_m > 1e-4) ? c->pipe_diam_m : 1e-4;
    double R_pipe = (128.0 * mu * c->pipe_length_m) / (FD_PI * D * D * D * D);
    double R_line = R_filt + R_pipe;

    /* 3. Flow into Rail: Port EFI (LP direct) vs GDI/CRDI (HP Pump + Drive Link) */
    double Q_in_rail = 0.0;
    double Q_lp_act  = 0.0;
    double p_lp_out  = 0.0;
    double p_hp_in   = 0.0;
    double tau_drag  = 0.0;
    double P_mech    = 0.0;
    int32_t starved  = tank_empty ? 1 : 0;

    if (c->sys_type == FUEL_SYS_PORT_EFI) {
        /* LP pump feeds rail directly through filter + pipe */
        double R_lp_int = (Q_lp_cap > 1e-12) ? (p_lp_max / Q_lp_cap) : 1.0e18;
        if (p_lp_max > st->p_rail_pa) {
            Q_lp_act = (p_lp_max - st->p_rail_pa) / (R_lp_int + R_line);
        }
        p_lp_out  = p_lp_max - Q_lp_act * R_lp_int;
        p_hp_in   = p_lp_out - Q_lp_act * R_line;
        Q_in_rail = Q_lp_act;
    } else {
        /* GDI / CRDI: HP Pump driven by Mechanical Socket + SCV metering */
        double w_hp = 0.0;
        if (!c->fault_hp_drive_broken) {
            w_hp = fabs(in->omega_drive_rads) * c->hp_drive_ratio;
        }
        double rev_s  = w_hp / (2.0 * FD_PI);
        double scv    = fd_clamp(in->scv_duty, 0.0, 1.0);
        double Q_hp_req = c->hp_vol_eff * c->hp_disp_m3_rev * rev_s * scv;

        /* Max LP feed available through filter + pipe (must stay above 0 gauge) */
        double R_lp_int = (Q_lp_cap > 1e-12) ? (p_lp_max / Q_lp_cap) : 1.0e18;
        double Q_lp_avail = (p_lp_max > 0.0) ? (p_lp_max / (R_lp_int + R_line)) : 0.0;

        Q_lp_act = (Q_hp_req < Q_lp_avail) ? Q_hp_req : Q_lp_avail;
        if (Q_hp_req > 1e-9 && Q_lp_act < 0.5 * Q_hp_req) {
            starved = 1; /* LP starvation / cavitation at HP pump inlet */
        }

        p_lp_out = (p_lp_max > Q_lp_act * R_lp_int) ? (p_lp_max - Q_lp_act * R_lp_int) : 0.0;
        p_hp_in  = p_lp_out - Q_lp_act * R_line;
        if (p_hp_in < 0.0) { p_hp_in = 0.0; starved = 1; }

        double Q_leak = c->hp_leak_G * st->p_rail_pa;
        Q_in_rail = (Q_lp_act > Q_leak) ? (Q_lp_act - Q_leak) : 0.0;

        /* Mechanical drag torque reflected to Drive Socket */
        double P_hyd = (st->p_rail_pa > p_hp_in ? (st->p_rail_pa - p_hp_in) : 0.0) * Q_lp_act;
        double eff   = (c->hp_mech_eff * c->hp_drive_eff > 0.1) ? (c->hp_mech_eff * c->hp_drive_eff) : 0.1;
        P_mech = P_hyd / eff;
        if (c->hp_drive_type != FHP_DRV_ELECTRIC && !c->fault_hp_drive_broken && fabs(in->omega_drive_rads) > 1.0) {
            tau_drag = P_mech / fabs(in->omega_drive_rads);
        }
    }

    /* 4. Common Rail Bulk-Modulus Pressure ODE (Unconditionally Stable Semi-Implicit) */
    double p_set = fd_clamp(in->prv_setpoint_pa, 0.0, c->rail_p_max_pa);
    double Q_inj_dem = (in->Q_inj_demand_m3s > 0.0) ? in->Q_inj_demand_m3s : 0.0;
    double Q_inj_act = (st->p_rail_pa > 0.5e5) ? Q_inj_dem : (Q_inj_dem * fd_clamp(st->p_rail_pa / 0.5e5, 0.0, 1.0));
    if (Q_inj_dem > 1e-9 && Q_inj_act < 0.5 * Q_inj_dem) starved = 1;

    double G_leak = c->fault_rail_leak ? (10.0 * c->prv_G) : 0.0;
    double p_trial = st->p_rail_pa + ((c->fuel.bulk_mod_pa * dt_s) / (c->rail_vol_m3 > 1e-7 ? c->rail_vol_m3 : 1e-7)) * (Q_in_rail - Q_inj_act); double G_prv = (p_trial > p_set) ? c->prv_G : 0.0;
    double alpha  = (c->fuel.bulk_mod_pa * dt_s) / (c->rail_vol_m3 > 1e-7 ? c->rail_vol_m3 : 1e-7);

    double num = st->p_rail_pa + alpha * (Q_in_rail - Q_inj_act + G_prv * p_set);
    double den = 1.0 + alpha * (G_prv + G_leak);
    double p_next = num / den;
    if (p_next < 0.0) p_next = 0.0;
    if (p_next > c->rail_p_max_pa) p_next = c->rail_p_max_pa;
    st->p_rail_pa = p_next;

    double Q_prv = (st->p_rail_pa > p_set) ? (c->prv_G * (st->p_rail_pa - p_set)) : 0.0;

    /* Update tank volume */
    st->tank_fuel_m3 -= Q_inj_act * dt_s;
    if (st->tank_fuel_m3 < 0.0) st->tank_fuel_m3 = 0.0;

    /* Populate decoupled Socket Out */
    o->p_lp_pa           = p_lp_out;
    o->dp_filter_pa      = Q_lp_act * R_filt;
    o->dp_pipe_pa        = Q_lp_act * R_pipe;
    o->p_hp_inlet_pa     = p_hp_in;
    o->p_rail_pa         = st->p_rail_pa;
    o->Q_lp_m3s          = Q_lp_act;
    o->Q_hp_m3s          = (c->sys_type == FUEL_SYS_PORT_EFI) ? 0.0 : Q_in_rail;
    o->Q_prv_return_m3s  = Q_prv;
    o->Q_inj_actual_m3s  = Q_inj_act;
    o->mdot_inj_kgs      = Q_inj_act * c->fuel.rho_kg_m3;
    o->tau_drive_drag_Nm = tau_drag;
    o->P_pump_mech_W     = P_mech;
    o->I_elec_draw_A     = I_lp + ((c->sys_type != FUEL_SYS_PORT_EFI) ? (1.2 * fd_clamp(in->scv_duty, 0.0, 1.0)) : 0.0);
    o->starved_flag      = starved;
}

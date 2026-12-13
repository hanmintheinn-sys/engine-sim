#include "core_pcv_ac.h"
#include <math.h>
#include <string.h>

static const double PA_PI     = 3.14159265358979323846;
static const double PA_R_AIR  = 287.058; /* J/(kg*K) */
static const double PA_K_REF  = 1.15;    /* R134a/R1234yf vapor polytropic k */

static double pa_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Smooth bidirectional orifice flow (regularized near dP=0, capped at choked) */
static double pa_orifice_bidir(double cd, double area_m2, double p1, double T1,
                               double p2, double T2) {
    if (area_m2 <= 1e-12 || cd <= 0.0) return 0.0;
    double dp = p1 - p2;
    if (fabs(dp) < 1e-9) return 0.0;

    double p_up = (dp > 0.0) ? p1 : p2;
    double T_up = (dp > 0.0) ? T1 : T2;
    if (p_up < 100.0) p_up = 100.0;
    if (T_up < 150.0) T_up = 150.0;

    double rho = p_up / (PA_R_AIR * T_up);
    static const double DP_LIN = 25.0; /* Pa, smooth laminar transition */
    double m_reg = cd * area_m2 * sqrt(2.0 * rho) * dp
                 / pow(dp * dp + DP_LIN * DP_LIN, 0.25);

    double m_choke = cd * area_m2 * (p_up / sqrt(PA_R_AIR * T_up)) * 0.68473;
    if (m_reg >  m_choke) m_reg =  m_choke;
    if (m_reg < -m_choke) m_reg = -m_choke;
    return m_reg;
}

void core_pcv_ac_init(PcvAcState *st, AcCompressorType ac_type) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    PcvAcCfg *c = &st->cfg;
    c->V_crankcase_m3       = 0.012;    /* 12 L crankcase internal volume */
    c->A_breather_m2        = 1.2e-5;   /* ~3.9 mm eq breather orifice    */
    c->A_pcv_max_m2         = 1.6e-5;   /* ~4.5 mm eq wide-open PCV       */
    c->A_pcv_idle_m2        = 3.5e-6;   /* ~2.1 mm eq idle-metered PCV    */
    c->p_seal_blow_gauge_pa = 8000.0;   /* 8 kPa gauge crank seal limit   */

    c->A_evap_max_m2        = 8.0e-6;   /* ~3.2 mm eq purge solenoid      */
    c->canister_cap_kg      = 0.040;    /* 40 g HC capacity               */
    c->evap_max_hc_frac     = 0.15;     /* 15% HC mass fraction when full */

    c->ac_type              = ac_type;
    c->ac_disp_m3_rev       = 1.4e-4;   /* 140 cc/rev compressor          */
    c->ac_pulley_ratio      = 1.20;
    c->ac_mech_eff          = 0.72;
    c->ac_base_drag_Nm      = 0.35;
    c->ac_tau_clutch_s      = 0.040;    /* 40 ms clutch engagement ramp   */
    c->ac_R_coil_Ohm        = 3.5;      /* ~3.9 A @ 13.8 V                */
    c->ac_p_suction_pa      = 2.8e5;    /* 2.8 bar abs low-side           */
    c->ac_belt_slip_Nm      = 65.0;     /* belt slip ceiling on seizure   */

    st->p_crankcase_pa      = 101325.0;
    st->canister_hc_kg      = 0.025;    /* 25 g initial stored fuel vapor */
    st->ac_clutch_frac      = 0.0;
}

void core_pcv_ac_step(PcvAcState *st, const PcvAcSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const PcvAcCfg *c = &st->cfg;
    PcvAcSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    double p_amb = (in->p_amb_pa > 1.0e4) ? in->p_amb_pa : 101325.0;
    double T_amb = (in->T_amb_K  > 180.0) ? in->T_amb_K  : 298.15;
    double p_int = (in->p_intake_man_pa > 5.0e3) ? in->p_intake_man_pa : p_amb;
    double T_cc  = (in->T_oil_K  > 220.0) ? in->T_oil_K  : 353.15;
    double m_bb  = (in->mdot_blowby_kgs > 0.0) ? in->mdot_blowby_kgs : 0.0;

    /* ========================================================================
     * 1. Crankcase Pressure ODE + PCV Variable Metering + Breather Vent
     * ======================================================================== */
    int sub = (int)ceil(dt_s / 2.5e-4);
    if (sub < 1)  sub = 1;
    if (sub > 32) sub = 32;
    double dt_sub = dt_s / (double)sub;
    double V_cc = (c->V_crankcase_m3 > 1e-4) ? c->V_crankcase_m3 : 0.012;

    double m_pcv_acc = 0.0, m_br_acc = 0.0;

    for (int s = 0; s < sub; s++) {
        double dp_vac = st->p_crankcase_pa - p_int;
        double A_pcv  = 0.0;

        if (c->fault_pcv_stuck_closed) {
            A_pcv = 0.0;
        } else if (c->fault_pcv_stuck_open) {
            /* Stuck wide open: loses metering and check-valve protection */
            A_pcv = c->A_pcv_max_m2;
        } else if (dp_vac > 0.0) {
            /* Normal spring-plunger PCV: opens at moderate vacuum, restricts at high idle vacuum */
            double f_open  = pa_clamp(dp_vac / 8000.0, 0.0, 1.0);
            double f_meter = pa_clamp((dp_vac - 25000.0) / 40000.0, 0.0, 1.0);
            A_pcv = f_open * (c->A_pcv_max_m2 - f_meter * (c->A_pcv_max_m2 - c->A_pcv_idle_m2));
        }

        double m_pcv = 0.0;
        if (A_pcv > 1e-12) {
            if (c->fault_pcv_stuck_open || dp_vac > 0.0) {
                m_pcv = pa_orifice_bidir(0.68, A_pcv, st->p_crankcase_pa, T_cc, p_int, T_amb);
                if (!c->fault_pcv_stuck_open && m_pcv < 0.0) m_pcv = 0.0;
            }
        }

        /* Fresh-air breather (+ into crankcase, - venting out to airbox) */
        double m_br = pa_orifice_bidir(0.65, c->A_breather_m2, p_amb, T_amb, st->p_crankcase_pa, T_cc);

        double dP = (PA_R_AIR * T_cc / V_cc) * (m_bb + m_br - m_pcv) * dt_sub;
        st->p_crankcase_pa = pa_clamp(st->p_crankcase_pa + dP, 0.5 * p_amb, 3.0 * p_amb);

        m_pcv_acc += m_pcv;
        m_br_acc  += m_br;
    }

    double m_pcv_avg = m_pcv_acc / (double)sub;
    double m_br_avg  = m_br_acc  / (double)sub;
    double p_cc_g    = st->p_crankcase_pa - p_amb;

    /* ========================================================================
     * 2. EVAP Canister Purge Flow (Vacuum-Driven with Boost Check Valve)
     * ======================================================================== */
    double evap_u = c->fault_evap_stuck_open ? 1.0 : pa_clamp(in->evap_purge_cmd, 0.0, 1.0);
    double m_evap_tot  = 0.0;
    double m_evap_fuel = 0.0;
    double m_evap_air  = 0.0;

    if (evap_u > 1e-4 && p_amb > p_int) {
        m_evap_tot = pa_orifice_bidir(0.65, c->A_evap_max_m2 * evap_u, p_amb, T_amb, p_int, T_amb);
        if (m_evap_tot < 0.0) m_evap_tot = 0.0;

        double load_f  = pa_clamp(st->canister_hc_kg / (c->canister_cap_kg > 1e-6 ? c->canister_cap_kg : 0.04),
                                  0.0, 1.0);
        double hc_frac = load_f * pa_clamp(c->evap_max_hc_frac, 0.0, 0.5);
        m_evap_fuel    = m_evap_tot * hc_frac;
        double dm_hc   = m_evap_fuel * dt_s;
        if (dm_hc > st->canister_hc_kg) {
            dm_hc       = st->canister_hc_kg;
            m_evap_fuel = dm_hc / dt_s;
        }
        st->canister_hc_kg -= dm_hc;
        if (st->canister_hc_kg < 0.0) st->canister_hc_kg = 0.0;
        m_evap_air = (m_evap_tot > m_evap_fuel) ? (m_evap_tot - m_evap_fuel) : 0.0;
    }

    /* ========================================================================
     * 3. A/C Compressor Clutch / Variable-Displacement Step Load
     * ======================================================================== */
    double v_bus   = (in->v_bus_V > 0.0) ? in->v_bus_V : 0.0;
    int    pwr_ok  = (v_bus >= 9.0 && !c->fault_ac_clutch_open);
    double disp_f  = 0.0;
    double I_ac    = 0.0;

    if (c->ac_type == AC_TYPE_VAR_DISP) {
        double tgt = pwr_ok ? pa_clamp(in->ac_disp_cmd, 0.0, 1.0) : 0.0;
        double a   = pa_clamp(dt_s / 0.12, 0.0, 1.0);
        st->ac_clutch_frac += a * (tgt - st->ac_clutch_frac);
        disp_f = 0.04 + 0.96 * st->ac_clutch_frac;
        I_ac   = pwr_ok ? (0.85 * tgt) : 0.0;
    } else {
        double tgt = (pwr_ok && in->ac_clutch_cmd != 0) ? 1.0 : 0.0;
        double tau = (c->ac_tau_clutch_s > 1e-4) ? c->ac_tau_clutch_s : 0.04;
        double a   = 1.0 - exp(-dt_s / tau);
        st->ac_clutch_frac += a * (tgt - st->ac_clutch_frac);
        disp_f = st->ac_clutch_frac;
        I_ac   = (tgt > 0.5 && c->ac_R_coil_Ohm > 0.1) ? (v_bus / c->ac_R_coil_Ohm) : 0.0;
    }

    double p_low  = (c->ac_p_suction_pa > 1.0e5) ? c->ac_p_suction_pa : 2.8e5;
    double p_high = pa_clamp(10.0e5 + 3.5e4 * (T_amb - 293.15) + 5.0e5 * disp_f, 8.0e5, 28.0e5);
    double pr     = p_high / p_low;
    double k_exp  = (PA_K_REF - 1.0) / PA_K_REF;

    double w_crk   = fabs(in->omega_crank_rads);
    double ramp_w  = pa_clamp(w_crk / 5.0, 0.0, 1.0);
    double W_rev   = p_low * (c->ac_disp_m3_rev * disp_f) * (PA_K_REF / (PA_K_REF - 1.0))
                   * (pow(pr, k_exp) - 1.0);
    double eff     = (c->ac_mech_eff > 0.1) ? c->ac_mech_eff : 0.72;
    double tau_comp = (W_rev / eff) / (2.0 * PA_PI)
                    + c->ac_base_drag_Nm * ((disp_f > 0.02) ? 1.0 : 0.15);

    int32_t belt_slip = 0;
    if (c->fault_ac_seized && (st->ac_clutch_frac > 0.10 || c->ac_type == AC_TYPE_VAR_DISP)) {
        tau_comp  = c->ac_belt_slip_Nm;
        belt_slip = 1;
    }

    double ratio     = (c->ac_pulley_ratio > 0.1) ? c->ac_pulley_ratio : 1.0;
    double tau_crank = tau_comp * ratio * ramp_w;

    /* Populate Decoupled Socket Out */
    o->p_crankcase_pa     = st->p_crankcase_pa;
    o->p_cc_gauge_pa      = p_cc_g;
    o->mdot_pcv_kgs       = m_pcv_avg;
    o->mdot_breather_kgs  = m_br_avg;
    o->oil_seal_blow_flag = (p_cc_g > c->p_seal_blow_gauge_pa) ? 1 : 0;

    o->mdot_evap_air_kgs  = m_evap_air;
    o->mdot_evap_fuel_kgs = m_evap_fuel;
    o->canister_hc_kg     = st->canister_hc_kg;

    o->ac_clutch_frac     = st->ac_clutch_frac;
    o->p_ac_high_pa       = p_high;
    o->tau_ac_crank_Nm    = tau_crank;
    o->P_ac_mech_W        = tau_crank * w_crk;
    o->I_ac_elec_A        = I_ac;
    o->ac_belt_slip_flag  = belt_slip;
}

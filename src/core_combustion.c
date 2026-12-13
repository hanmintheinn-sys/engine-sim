#include "core_combustion.h"
#include <math.h>
#include <string.h>

static const double CB_PI    = 3.14159265358979323846;
static const double CB_R_GAS = 287.058; /* J/(kg*K) */

static double cb_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static double cb_cv(double T_K) {
    return cb_clamp(718.0 + 0.18 * (T_K - 300.0), 700.0, 1100.0);
}

static double cb_orifice_mdot(double cd, double area_m2, double p_up, double T_up,
                              double p_dn, double gamma) {
    if (area_m2 <= 1e-12 || p_up <= 100.0 || T_up <= 100.0 || p_dn >= p_up) return 0.0;
    double pr = p_dn / p_up;
    if (pr < 0.02) pr = 0.02;
    double pr_crit = pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
    double psi = 0.0;
    if (pr <= pr_crit) {
        psi = sqrt(gamma * pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (gamma - 1.0)));
    } else {
        double t1 = pow(pr, 2.0 / gamma);
        double t2 = pow(pr, (gamma + 1.0) / gamma);
        double d  = t1 - t2;
        psi = (d > 0.0) ? sqrt((2.0 * gamma / (gamma - 1.0)) * d) : 0.0;
    }
    return cd * area_m2 * (p_up / sqrt(CB_R_GAS * T_up)) * psi;
}

void core_comb_init(CombustionState *st, CombustionMode mode,
                    double bore_m, double stroke_m, double comp_ratio) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    CombustionCfg *c = &st->cfg;
    c->mode          = mode;
    c->bore_m        = (bore_m   > 0.01) ? bore_m   : 0.086;
    c->stroke_m      = (stroke_m > 0.01) ? stroke_m : 0.086;
    double cr        = (comp_ratio > 4.0) ? comp_ratio : ((mode == COMB_MODE_CI_DIESEL) ? 17.5 : 10.5);
    c->V_disp_m3     = 0.25 * CB_PI * c->bore_m * c->bore_m * c->stroke_m;
    c->V_clear_m3    = c->V_disp_m3 / (cr - 1.0);

    c->comb_eff      = 0.95;
    c->wiebe_a       = 5.0;
    c->wiebe_m       = 2.0;
    c->woschni_scale = 1.0;

    if (mode == COMB_MODE_CI_DIESEL) {
        c->lhv_J_kg          = 42.8e6;
        c->afr_stoich        = 14.5;
        c->fuel_ron          = 0.0;
        c->ci_id_A           = 3.45e-3;
        c->ci_id_n           = 1.02;
        c->ci_id_Ta_K        = 2100.0;
        c->ci_premix_dur_deg = 12.0;
        c->ci_diff_dur_deg   = 45.0;
        c->ci_diff_m         = 1.0;
    } else {
        c->lhv_J_kg          = 43.4e6;
        c->afr_stoich        = 14.7;
        c->fuel_ron          = 95.0;
        c->si_ign_delay_deg  = 4.0;
        c->si_burn_dur_deg   = 42.0;
    }

    /* Initialize cylinder at TDC intake with atmospheric residual gas */
    st->T_cyl_K      = 320.0;
    st->p_cyl_pa     = 101325.0;
    st->m_air_kg     = (st->p_cyl_pa * c->V_clear_m3) / (CB_R_GAS * st->T_cyl_K);
    st->m_burned_kg  = 0.0;
    st->p_ivc_pa     = 101325.0;
    st->T_ivc_K      = 320.0;
    st->lambda_cycle = 10.0;
}

static void cb_remove_mixture(CombustionState *st, double dm_out) {
    if (dm_out <= 0.0) return;
    double m_tot = st->m_air_kg + st->m_fuel_unburned_kg + st->m_burned_kg;
    if (m_tot <= 1e-12) return;
    if (dm_out > 0.9 * m_tot) dm_out = 0.9 * m_tot;
    double frac = dm_out / m_tot;
    st->m_air_kg           -= st->m_air_kg * frac;
    st->m_fuel_unburned_kg -= st->m_fuel_unburned_kg * frac;
    st->m_burned_kg        -= st->m_burned_kg * frac;
}

void core_comb_step(CombustionState *st, const CombSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const CombustionCfg *c = &st->cfg;
    CombSocketOut *o = &st->out;

    double theta = fmod(in->theta_720_deg, 720.0);
    if (theta < 0.0) theta += 720.0;
    double V = (in->V_cyl_m3 > 1e-7) ? in->V_cyl_m3 : c->V_clear_m3;
    double p_int = (in->p_int_pa > 5.0e3) ? in->p_int_pa : 101325.0;
    double T_int = (in->T_int_K  > 180.0) ? in->T_int_K  : 298.15;
    double p_exh = (in->p_exh_pa > 5.0e3) ? in->p_exh_pa : 101325.0;
    double T_exh_p = (in->T_exh_port_K > 200.0) ? in->T_exh_port_K : 750.0;
    double T_wall  = (in->T_wall_K > 200.0) ? in->T_wall_K : 420.0;

    /* Detect new 720-deg cycle wrap (720 -> 0) */
    if (st->prev_theta_deg > 540.0 && theta < 180.0) {
        st->last_imep_pa      = st->work_cycle_J / (c->V_disp_m3 > 1e-7 ? c->V_disp_m3 : 1e-4);
        st->work_cycle_J      = 0.0;
        st->ivc_latched       = 0;
        st->comb_active       = 0;
        st->comb_done         = 0;
        st->knock_latched     = 0;
        st->ci_inj_started    = 0;
        st->ci_ignited        = 0;
        st->ci_id_integral    = 0.0;
        st->ci_ign_delay_deg  = 0.0;
        st->xb_prev           = 0.0;
        st->knock_integral    = 0.0;
        st->knock_intensity   = 0.0;
        st->m_fuel_cycle_kg   = 0.0;
        st->m_air_cycle_kg    = 0.0;
        st->m_fuel_burnable_kg = 0.0;
        st->m_fuel_premix_kg  = 0.0;
    }

    /* Latch IVC trapped residual gas & compression baseline around 195 deg */
    if (!st->ivc_latched && theta >= 190.0 && theta < 300.0) {
        double m_tot = st->m_air_kg + st->m_fuel_unburned_kg + st->m_burned_kg;
        st->x_res_trapped = (m_tot > 1e-12) ? (st->m_burned_kg / m_tot) : 0.0;
        st->p_ivc_pa      = st->p_cyl_pa;
        st->T_ivc_K       = st->T_cyl_K;
        st->m_air_cycle_kg = st->m_air_kg;
        st->ivc_latched   = 1;
    }

    /* Adaptive zero-malloc sub-stepping (dt_sub <= 25 us) */
    int sub = (int)ceil(dt_s / 2.5e-5);
    if (sub < 1)  sub = 1;
    if (sub > 64) sub = 64;
    double dt_sub = dt_s / (double)sub;

    double A_pist = 0.25 * CB_PI * c->bore_m * c->bore_m;
    double S_p    = (c->stroke_m * fabs(in->omega_crank_rads)) / CB_PI;

    double m_int_acc = 0.0, m_exh_acc = 0.0;
    double Q_chem_acc = 0.0, Q_wall_acc = 0.0, h_w_acc = 0.0;
    double F_knock_peak = 0.0;

    for (int s = 0; s < sub; s++) {
        double m_tot = st->m_air_kg + st->m_fuel_unburned_kg + st->m_burned_kg;
        if (m_tot < 1e-9) { st->m_air_kg = 1e-9; m_tot = 1e-9; }

        double cv    = cb_cv(st->T_cyl_K);
        double cp    = cv + CB_R_GAS;
        double gamma = cp / cv;
        st->p_cyl_pa = (m_tot * CB_R_GAS * st->T_cyl_K) / V;

        /* 1. Gas Exchange: Bidirectional Intake & Exhaust Valve Orifice Flow */
        double mdot_int = 0.0;
        if (in->A_int_eff_m2 > 1e-12) {
            if (p_int >= st->p_cyl_pa) {
                mdot_int = cb_orifice_mdot(0.68, in->A_int_eff_m2, p_int, T_int, st->p_cyl_pa, 1.40);
            } else {
                mdot_int = -cb_orifice_mdot(0.68, in->A_int_eff_m2, st->p_cyl_pa, st->T_cyl_K, p_int, gamma);
            }
        }

        double A_exh_tot = in->A_exh_eff_m2 + (c->fault_valve_leak_m2 > 0.0 ? c->fault_valve_leak_m2 : 0.0);
        double mdot_exh  = 0.0;
        if (A_exh_tot > 1e-12) {
            if (st->p_cyl_pa >= p_exh) {
                mdot_exh = cb_orifice_mdot(0.68, A_exh_tot, st->p_cyl_pa, st->T_cyl_K, p_exh, gamma);
            } else {
                mdot_exh = -cb_orifice_mdot(0.68, A_exh_tot, p_exh, T_exh_p, st->p_cyl_pa, 1.34);
            }
        }
        double mdot_bb = (in->mdot_blowby_kgs > 0.0) ? in->mdot_blowby_kgs : 0.0;

        /* 2. Fuel Injection Accumulation */
        double dm_fuel_in = (in->mdot_fuel_in_kgs > 0.0) ? (in->mdot_fuel_in_kgs * dt_sub) : 0.0;
        if (dm_fuel_in > 0.0) {
            st->m_fuel_unburned_kg += dm_fuel_in;
            st->m_fuel_cycle_kg    += dm_fuel_in;
            if (c->mode == COMB_MODE_CI_DIESEL && !st->ci_inj_started && theta >= 300.0 && theta < 440.0) {
                st->ci_inj_started      = 1;
                st->theta_inj_start_deg = theta;
            }
        }

        /* 3. Combustion Trigger & Heat Release (SI Wiebe vs CI Delay + Double-Wiebe) */
        double dQ_chem = 0.0;
        if (c->mode == COMB_MODE_SI_GASOLINE) {
            if (s == 0 && in->spark_fired && !st->comb_active && !st->comb_done &&
                st->m_fuel_unburned_kg > 1e-9) {
                double m_air_ref = (st->m_air_kg > 1e-9) ? st->m_air_kg : 1e-9;
                double lam_now   = m_air_ref / (st->m_fuel_unburned_kg * c->afr_stoich);
                if (lam_now >= 0.45 && lam_now <= 1.85) {
                    st->comb_active        = 1;
                    st->theta_soc_deg      = theta + c->si_ign_delay_deg;
                    double m_burn_air_cap  = st->m_air_kg / c->afr_stoich;
                    st->m_fuel_burnable_kg = (st->m_fuel_unburned_kg < m_burn_air_cap)
                                           ? st->m_fuel_unburned_kg : m_burn_air_cap;
                    st->p_soc_pa = st->p_cyl_pa;
                    st->V_soc_m3 = V;
                    st->T_soc_K  = st->T_cyl_K;
                    st->xb_prev  = 0.0;
                }
            }
            if (st->comb_active && theta >= st->theta_soc_deg) {
                double dth = theta - st->theta_soc_deg;
                double dur = (c->si_burn_dur_deg > 2.0) ? c->si_burn_dur_deg : 40.0;
                double u   = cb_clamp(dth / dur, 0.0, 1.5);
                double xb  = (u >= 1.2) ? 1.0 : (1.0 - exp(-c->wiebe_a * pow(u, c->wiebe_m + 1.0)));
                double dxb = xb - st->xb_prev;
                if (dxb > 0.0) {
                    double dm_b = st->m_fuel_burnable_kg * dxb;
                    if (dm_b > st->m_fuel_unburned_kg) dm_b = st->m_fuel_unburned_kg;
                    double dm_a = dm_b * c->afr_stoich;
                    if (dm_a > st->m_air_kg) {
                        dm_a = st->m_air_kg;
                        dm_b = dm_a / c->afr_stoich;
                    }
                    st->m_fuel_unburned_kg -= dm_b;
                    st->m_air_kg           -= dm_a;
                    st->m_burned_kg        += dm_b + dm_a;
                    dQ_chem = dm_b * c->lhv_J_kg * c->comb_eff;
                    st->xb_prev = xb;
                }
                if (xb >= 0.995 || dth > dur * 1.25) {
                    st->comb_active = 0;
                    st->comb_done   = 1;
                }
            }
        } else { /* COMB_MODE_CI_DIESEL */
            if (st->ci_inj_started && !st->ci_ignited && !st->comb_done &&
                st->m_fuel_unburned_kg > 1e-9 && st->T_cyl_K > 420.0) {
                double p_bar = st->p_cyl_pa * 1.0e-5;
                if (p_bar < 1.0) p_bar = 1.0;
                double tau_id = c->ci_id_A * pow(p_bar, -c->ci_id_n) * exp(c->ci_id_Ta_K / st->T_cyl_K);
                if (tau_id < 5.0e-5) tau_id = 5.0e-5;
                st->ci_id_integral += dt_sub / tau_id;
                if (st->ci_id_integral >= 1.0) {
                    st->ci_ignited        = 1;
                    st->comb_active       = 1;
                    st->theta_soc_deg     = theta;
                    st->ci_ign_delay_deg  = theta - st->theta_inj_start_deg;
                    if (st->ci_ign_delay_deg < 0.0) st->ci_ign_delay_deg = 0.0;
                    st->m_fuel_premix_kg  = st->m_fuel_unburned_kg;
                    st->p_soc_pa = st->p_cyl_pa;
                    st->V_soc_m3 = V;
                    st->T_soc_K  = st->T_cyl_K;
                    st->xb_prev  = 0.0;
                }
            }
            if (st->comb_active && theta >= st->theta_soc_deg) {
                double dth  = theta - st->theta_soc_deg;
                double d_pm = (c->ci_premix_dur_deg > 2.0) ? c->ci_premix_dur_deg : 12.0;
                double d_df = (c->ci_diff_dur_deg   > 5.0) ? c->ci_diff_dur_deg   : 45.0;
                double u1   = cb_clamp(dth / d_pm, 0.0, 1.5);
                double u2   = cb_clamp(dth / d_df, 0.0, 1.5);
                double xb1  = (u1 >= 1.2) ? 1.0 : (1.0 - exp(-c->wiebe_a * pow(u1, 2.5)));
                double xb2  = (u2 >= 1.2) ? 1.0 : (1.0 - exp(-c->wiebe_a * pow(u2, c->ci_diff_m + 1.0)));

                double m_tot_f = (st->m_fuel_cycle_kg > 1e-9) ? st->m_fuel_cycle_kg : 1e-9;
                double beta    = cb_clamp(st->m_fuel_premix_kg / m_tot_f, 0.15, 0.55);
                double xb      = beta * xb1 + (1.0 - beta) * xb2;

                double target_burned_f = xb * st->m_fuel_cycle_kg;
                double already_burned  = st->m_fuel_cycle_kg - st->m_fuel_unburned_kg;
                double dm_b = target_burned_f - already_burned;
                if (dm_b > 0.0) {
                    if (dm_b > st->m_fuel_unburned_kg) dm_b = st->m_fuel_unburned_kg;
                    double dm_a = dm_b * c->afr_stoich;
                    if (dm_a > st->m_air_kg) {
                        dm_a = st->m_air_kg;
                        dm_b = dm_a / c->afr_stoich;
                    }
                    st->m_fuel_unburned_kg -= dm_b;
                    st->m_air_kg           -= dm_a;
                    st->m_burned_kg        += dm_b + dm_a;
                    dQ_chem = dm_b * c->lhv_J_kg * c->comb_eff;
                }
                st->xb_prev = xb;
                if (dth > d_df * 1.25 && st->m_fuel_unburned_kg < 1e-10) {
                    st->comb_active = 0;
                    st->comb_done   = 1;
                }
            }
        }

        /* 4. Livengood-Wu (Douaud-Eyzat) Knock Integral for SI Gasoline */
        if (c->mode == COMB_MODE_SI_GASOLINE && st->ivc_latched &&
            theta > 300.0 && theta < 430.0 && st->xb_prev < 0.85 &&
            st->m_fuel_cycle_kg > 1e-9) {
            double pr_u = st->p_cyl_pa / (st->p_ivc_pa > 1.0e4 ? st->p_ivc_pa : 1.0e5);
            if (pr_u < 1.0) pr_u = 1.0;
            /* Polytropic unburned end-gas temp (n_u = 1.28 -> (n-1)/n = 0.21875) */
            double T_u   = st->T_ivc_K * pow(pr_u, 0.21875);
            double p_bar = st->p_cyl_pa * 1.0e-5;
            if (T_u > 550.0 && p_bar > 5.0) {
                double ron   = cb_clamp(c->fuel_ron, 60.0, 120.0);
                double tau_k = 0.01768 * pow(ron / 100.0, 3.4017)
                             * pow(p_bar, -1.7) * exp(3800.0 / T_u);
                if (tau_k < 2.0e-5) tau_k = 2.0e-5;
                st->knock_integral += dt_sub / tau_k;
                if (!st->knock_latched && st->knock_integral >= 1.0) {
                    st->knock_latched   = 1;
                    st->knock_intensity = (1.0 - st->xb_prev) * (st->p_cyl_pa * 1.0e-6);
                    F_knock_peak        = 1200.0 + 180.0 * st->knock_intensity;
                }
            }
        }

        /* 5. Woschni Wall Heat Transfer [W/(m^2*K)] */
        int valves_open = (in->A_int_eff_m2 > 1e-8 || in->A_exh_eff_m2 > 1e-8);
        double C1 = valves_open ? 6.18 : 2.28;
        double w_term_comb = 0.0;
        if (st->comb_active && st->p_soc_pa > 1.0e4 && st->V_soc_m3 > 1e-7) {
            double p_mot = st->p_soc_pa * pow(st->V_soc_m3 / V, 1.35);
            if (st->p_cyl_pa > p_mot) {
                w_term_comb = 3.24e-3 * (c->V_disp_m3 * st->T_soc_K / (st->p_soc_pa * st->V_soc_m3))
                            * (st->p_cyl_pa - p_mot);
            }
        }
        double w_gas = C1 * S_p + w_term_comb;
        if (w_gas < 0.5) w_gas = 0.5;

        double p_kpa = cb_clamp(st->p_cyl_pa * 1.0e-3, 5.0, 30000.0);
        double T_pos = cb_clamp(st->T_cyl_K, 200.0, 4500.0);
        double h_w   = c->woschni_scale * 3.26 * pow(c->bore_m, -0.2)
                     * pow(p_kpa, 0.8) * pow(T_pos, -0.55) * pow(w_gas, 0.8);

        double x_inst = V / A_pist;
        double A_wall = 2.0 * A_pist + CB_PI * c->bore_m * x_inst;
        double Q_wall = h_w * A_wall * (st->T_cyl_K - T_wall);
        double dQ_wall = Q_wall * dt_sub;

        /* 6. First-Law Open-System Energy & Mass Integration */
        double dH_in  = 0.0;
        double dm_out = 0.0;

        if (mdot_int >= 0.0) {
            double dm_i = mdot_int * dt_sub;
            double cp_i = cb_cv(T_int) + CB_R_GAS;
            dH_in += dm_i * (cp_i * T_int - cv * st->T_cyl_K);
            st->m_air_kg += dm_i;
        } else {
            double dm_back = (-mdot_int) * dt_sub;
            cb_remove_mixture(st, dm_back);
            dm_out += dm_back;
        }

        if (mdot_exh >= 0.0) {
            double dm_e = mdot_exh * dt_sub;
            cb_remove_mixture(st, dm_e);
            dm_out += dm_e;
        } else {
            double dm_rev = (-mdot_exh) * dt_sub;
            double cp_e = cb_cv(T_exh_p) + CB_R_GAS;
            dH_in += dm_rev * (cp_e * T_exh_p - cv * st->T_cyl_K);
            st->m_burned_kg += dm_rev;
        }

        if (mdot_bb > 0.0) {
            double dm_b_loss = mdot_bb * dt_sub;
            cb_remove_mixture(st, dm_b_loss);
            dm_out += dm_b_loss;
        }

        double dW = st->p_cyl_pa * in->dV_dt_m3s * dt_sub;
        st->work_cycle_J += dW;

        double m_new = st->m_air_kg + st->m_fuel_unburned_kg + st->m_burned_kg;
        if (m_new < 1e-9) { st->m_air_kg = 1e-9; m_new = 1e-9; }

        double dT = (dQ_chem - dQ_wall - dW + dH_in - dm_out * CB_R_GAS * st->T_cyl_K)
                  / (m_new * cv);
        st->T_cyl_K  = cb_clamp(st->T_cyl_K + dT, 200.0, 4200.0);
        st->p_cyl_pa = (m_new * CB_R_GAS * st->T_cyl_K) / V;

        m_int_acc  += mdot_int;
        m_exh_acc  += mdot_exh;
        Q_chem_acc += dQ_chem / dt_sub;
        Q_wall_acc += Q_wall;
        h_w_acc    += h_w;
    }

    /* Update cycle lambda once fuel is present */
    if (st->m_fuel_cycle_kg > 1e-9 && st->m_air_cycle_kg > 1e-9) {
        st->lambda_cycle = cb_clamp(st->m_air_cycle_kg / (st->m_fuel_cycle_kg * c->afr_stoich),
                                    0.2, 10.0);
    }

    double inv_sub = 1.0 / (double)sub;
    double Q_w_avg = Q_wall_acc * inv_sub;

    o->p_cyl_pa         = st->p_cyl_pa;
    o->T_cyl_K          = st->T_cyl_K;
    o->F_gas_piston_N   = (st->p_cyl_pa - 101325.0) * A_pist;
    o->mdot_int_kgs     = m_int_acc * inv_sub;
    o->mdot_exh_kgs     = m_exh_acc * inv_sub;
    o->T_exh_out_K      = st->T_cyl_K;
    o->Q_chem_W         = Q_chem_acc * inv_sub;
    o->Q_wall_W         = Q_w_avg;
    o->Q_to_head_W      = 0.45 * Q_w_avg;
    o->Q_to_piston_W    = 0.30 * Q_w_avg;
    o->Q_to_liner_W     = 0.25 * Q_w_avg;
    o->h_woschni_W_m2K  = h_w_acc * inv_sub;
    o->xb_burned        = st->xb_prev;
    o->x_res_trapped    = st->x_res_trapped;
    o->lambda_actual    = st->lambda_cycle;
    o->imep_pa          = st->last_imep_pa;
    o->knock_integral   = st->knock_integral;
    o->knock_intensity  = st->knock_intensity;
    o->F_knock_impact_N = F_knock_peak;
    o->knock_flag       = st->knock_latched;
    o->auto_ignited     = st->ci_ignited;
    o->ci_ign_delay_deg = st->ci_ign_delay_deg;

    st->prev_theta_deg = theta;
}

#include "core_pipe1d.h"
#include <string.h>

/* ============================================================================
 * Internal Helpers
 * ============================================================================ */

#define PIPE_FAST_MAX_CELLS 64
#define PIPE_FAST_ARR_LEN   (PIPE_FAST_MAX_CELLS + 2 * GHOST)
#define LOG_2300            7.7406644019172415
#define INV_LOG_4000_2300   1.8070594085865616

static inline double mc_limiter_fast(double dm, double dp)
{
    if (dm * dp <= 0.0) {
        return 0.0;
    }
    double adm = fabs(dm);
    double adp = fabs(dp);
    double m2  = 2.0 * ((adm < adp) ? adm : adp);
    double mid = 0.5 * (adm + adp);
    double mag = (m2 < mid) ? m2 : mid;
    return (dm < 0.0) ? -mag : mag;
}

static inline double minmod2(double a, double b)
{
    if (a * b <= 0.0) {
        return 0.0;
    }
    return (fabs(a) < fabs(b)) ? a : b;
}

static inline double eval_limiter(int limiter, double dm, double dp)
{
    switch (limiter) {
    case LIMITER_FIRST_ORDER:
        return 0.0;
    case LIMITER_MINMOD:
        return minmod2(dm, dp);
    case LIMITER_VANLEER:
        if (dm * dp <= 0.0) {
            return 0.0;
        }
        return (2.0 * dm * dp) / (dm + dp);
    case LIMITER_SUPERBEE: {
        double s1 = minmod2(2.0 * dm, dp);
        double s2 = minmod2(dm, 2.0 * dp);
        return (fabs(s1) > fabs(s2)) ? s1 : s2;
    }
    case LIMITER_MC:
    default:
        return mc_limiter_fast(dm, dp);
    }
}

static inline void cons_to_prim_no_a(double gamma, double R_gas,
                                     double rho, double rhou, double rhoE,
                                     double *rho_out, double *u_out,
                                     double *p_out, double *T_out)
{
    double r = (rho > CORE_RHO_MIN) ? rho : CORE_RHO_MIN;
    double u = rhou / r;
    double eint = rhoE - 0.5 * r * u * u;
    double p = (gamma - 1.0) * eint;
    if (p < CORE_P_MIN) {
        p = CORE_P_MIN;
    }
    double T = p / (r * R_gas);
    if (T < CORE_T_MIN) {
        T = CORE_T_MIN;
    }
    *rho_out = r;
    *u_out   = u;
    *p_out   = p;
    *T_out   = T;
}

static inline void cons_to_prim(double gamma, double R_gas,
                                double rho, double rhou, double rhoE,
                                double *rho_out, double *u_out, double *p_out,
                                double *T_out, double *a_out)
{
    double r, u, p, T;
    cons_to_prim_no_a(gamma, R_gas, rho, rhou, rhoE, &r, &u, &p, &T);
    double a2 = gamma * p / r;
    double a = (a2 > CORE_A_MIN * CORE_A_MIN) ? sqrt(a2) : CORE_A_MIN;
    *rho_out = r;
    *u_out   = u;
    *p_out   = p;
    *T_out   = T;
    *a_out   = a;
}

static void prim_to_cons(double gamma, double rho, double u, double press,
                         double *rho_out, double *rhou_out, double *rhoE_out)
{
    *rho_out  = rho;
    *rhou_out = rho * u;
    *rhoE_out = press / (gamma - 1.0) + 0.5 * rho * u * u;
}

static inline void ensure_pipe_caches(Pipe1D *p);

/* ============================================================================
 * Public Geometry, Initialization & Diagnostics
 * ============================================================================ */

static int pipe1d_init_common(Pipe1D *p, double L, double D, int n_cells,
                              int min_cells, double p_init, double T_init,
                              double u_init, double gamma, double R_gas)
{
    if (!p) {
        return -1;
    }
    memset(p, 0, sizeof(*p));

    /* Constructor validation: general solver enforces min_cells >= 8 (§4.9),
     * compact runner pipes enforce min_cells >= PIPE_MIN_RUNNER_CELLS (2*GHOST). */
    if (!(L > 0.0) || !(D > 0.0) ||
        n_cells < min_cells || n_cells > PIPE_MAX_CELLS ||
        !(p_init > CORE_P_MIN) || !(T_init >= CORE_T_MIN) ||
        !isfinite(u_init) || !(gamma > 1.0) || !(R_gas > 0.0)) {
        p->flags |= SIM_ERR_CONFIG;
        return -1;
    }

    p->L = L;
    p->D = D;
    p->A = 0.25 * CORE_PI * D * D;
    p->dx = L / (double)n_cells;
    p->roughness = 1.5e-6; /* [ASSUMED: §4.7 drawn steel tube, 0.5-3 um] */
    p->n_cells = n_cells;

    p->gamma = gamma;
    p->R_gas = R_gas;
    p->T_wall = 450.0; /* [ASSUMED: §4.8 warmed head/port default] */
    p->forced_f = -1.0;
    p->k_gas = 0.0262; /* [VERIFIED: §4.8 air thermal conductivity at 300 K] */
    p->limiter = LIMITER_MC;
    p->enable_friction = 1;
    p->enable_wall_ht = 0;
    p->enable_wall_override = 1;

    p->bc_lo.type = BC_PIPE_END;
    p->bc_lo.dir  = +1;
    p->bc_lo.reflective = 1;
    p->bc_lo.T_wall = 450.0;
    p->bc_lo.T_amb  = 300.0;
    p->bc_lo.drive_ramp_periods = 2.0;

    p->bc_hi.type = BC_PIPE_END;
    p->bc_hi.dir  = -1;
    p->bc_hi.reflective = 1;
    p->bc_hi.T_wall = 450.0;
    p->bc_hi.T_amb  = 300.0;
    p->bc_hi.drive_ramp_periods = 2.0;

    double rho_0 = p_init / (p->R_gas * T_init);
    for (int g = 0; g < n_cells + 2 * GHOST; ++g) {
        prim_to_cons(p->gamma, rho_0, u_init, p_init,
                     &RHO(p->U, g), &RHOU(p->U, g), &RHOE(p->U, g));
    }
    memcpy(p->U0, p->U, sizeof(p->U));
    memcpy(p->U1, p->U, sizeof(p->U));
    ensure_pipe_caches(p);
    core_pipe1d_compute_totals(p);
    return 0;
}

int core_pipe1d_init(Pipe1D *p, double L, double D, int n_cells,
                     double p_init, double T_init, double u_init)
{
    return pipe1d_init_common(p, L, D, n_cells, 8, p_init, T_init, u_init,
                              CORE_GAMMA_AIR, CORE_R_AIR);
}

int core_pipe1d_init_runner(Pipe1D *p, double L, double D, int n_cells,
                            double p_init, double T_init, double u_init,
                            double gamma, double R_gas)
{
    return pipe1d_init_common(p, L, D, n_cells, PIPE_MIN_RUNNER_CELLS,
                              p_init, T_init, u_init, gamma, R_gas);
}

void core_pipe1d_cell_prim(const Pipe1D *p, const double *U, int g,
                           double *rho, double *u, double *press,
                           double *T, double *a)
{
    cons_to_prim(p->gamma, p->R_gas, RHO(U, g), RHOU(U, g), RHOE(U, g),
                 rho, u, press, T, a);
}

void core_pipe1d_set_cell_prim(Pipe1D *p, int i, double rho, double u, double press)
{
    if (!p || i < 0 || i >= p->n_cells ||
        p->n_cells < PIPE_MIN_RUNNER_CELLS || p->n_cells > PIPE_MAX_CELLS) {
        return;
    }
    int g = CELL(i);
    prim_to_cons(p->gamma, rho, u, press,
                 &RHO(p->U, g), &RHOU(p->U, g), &RHOE(p->U, g));
}

void core_pipe1d_compute_totals(Pipe1D *p)
{
    double sum_m = 0.0;
    double sum_mom = 0.0;
    double sum_E = 0.0;
    const double cell_vol = p->A * p->dx;
    for (int g = GLO(p); g <= GHI(p); ++g) {
        sum_m   += RHO(p->U, g);
        sum_mom += RHOU(p->U, g);
        sum_E   += RHOE(p->U, g);
    }
    p->mass     = sum_m * cell_vol;
    p->momentum = sum_mom * cell_vol;
    p->energy   = sum_E * cell_vol;
}

/* ============================================================================
 * Friction & Wall Heat Transfer (§4.7, §4.8, C3)
 * ============================================================================ */

double core_pipe1d_mu_air(double T)
{
    /* [VERIFIED: Sutherland 1893, air] */
    const double C_suth = 1.4579326545176254e-6; /* mu_ref * (T_ref + S_mu) / (T_ref * sqrt(T_ref)) */
    const double S_mu   = 110.4;
    double Ts = (T > CORE_T_MIN) ? T : CORE_T_MIN;
    return (C_suth * Ts * sqrt(Ts)) / (Ts + S_mu);
}

static inline double haaland_f_rt(double Re, double rough_term)
{
    /* [VERIFIED: Haaland 1983] */
    double arg = rough_term + 6.9 / Re;
    if (arg < 1.0e-30) {
        arg = 1.0e-30; /* Guard G8 */
    }
    double inv_sqrt_f = -0.7817300674258533 * log(arg); /* -1.8 / ln(10) * ln(arg) */
    if (fabs(inv_sqrt_f) < 1.0e-12) {
        return 0.2;
    }
    double f = 1.0 / (inv_sqrt_f * inv_sqrt_f);
    return (f > 0.2) ? 0.2 : f; /* C3: turbulent cap = 0.2 */
}

static inline void ensure_pipe_caches(Pipe1D *p)
{
    if (p->D != p->cached_D || p->roughness != p->cached_roughness || p->cached_D <= 0.0) {
        double eps_over_D = p->roughness / p->D;
        double rough_term = pow(eps_over_D / 3.7, 1.11);
        p->cached_D          = p->D;
        p->cached_roughness  = p->roughness;
        p->cached_rough_term = rough_term;
        p->cached_f_4000     = haaland_f_rt(4000.0, rough_term);
    }
    if (p->gamma != p->cached_gamma || p->cached_gamma <= 1.0) {
        p->cached_gamma  = p->gamma;
        p->cached_r_crit = pow(2.0 / (p->gamma + 1.0), p->gamma / (p->gamma - 1.0));
    }
}

static inline double friction_factor_fast(double rho, double u, double T, double D,
                                          double rough_term, double f_4000,
                                          double *Re_out, double *mu_out)
{
    const double u_eps = 1.0e-3; /* [ASSUMED: §4.7 regularization velocity] */
    double mu = core_pipe1d_mu_air(T);
    double u_mag_reg = sqrt(u * u + u_eps * u_eps);
    double Re = rho * u_mag_reg * D / mu;
    if (Re < CORE_RE_MIN) {
        Re = CORE_RE_MIN; /* Guard G7 */
    }
    if (Re_out) {
        *Re_out = Re;
    }
    if (mu_out) {
        *mu_out = mu;
    }

    if (Re < 2300.0) {
        double f_lam = 64.0 / Re;
        return (f_lam > 100.0) ? 100.0 : f_lam; /* C3: laminar ceiling = 100.0 */
    }
    if (Re > 4000.0) {
        return haaland_f_rt(Re, rough_term);
    }
    /* Smooth linear interpolation in log(Re) across [2300, 4000] (§4.7) */
    const double f_2300 = 64.0 / 2300.0;
    double w = (log(Re) - LOG_2300) * INV_LOG_4000_2300;
    return f_2300 + w * (f_4000 - f_2300);
}

double core_pipe1d_friction_factor(double rho, double u, double T, double D,
                                   double roughness, double *Re_out)
{
    double rough_term = pow((roughness / D) / 3.7, 1.11);
    double f_4000 = haaland_f_rt(4000.0, rough_term);
    return friction_factor_fast(rho, u, T, D, rough_term, f_4000, Re_out, NULL);
}

static inline double gnielinski_nu(double f, double Re, double Pr, double pr_23)
{
    /* [VERIFIED: Gnielinski 1976] */
    double f8 = 0.125 * f;
    double denom = 1.0 + 12.7 * sqrt(f8) * (pr_23 - 1.0);
    if (denom < 1.0e-12) {
        denom = 1.0e-12;
    }
    return (f8 * (Re - 1000.0) * Pr) / denom;
}

static inline double fast_cbrt_pos(double x)
{
    if (x >= 0.25 && x <= 6.25) {
        double y = 0.36 + 0.64 * sqrt(x);
        double y3 = y * y * y;
        y = y * (y3 + 2.0 * x) / (2.0 * y3 + x);
        y3 = y * y * y;
        y = y * (y3 + 2.0 * x) / (2.0 * y3 + x);
        y3 = y * y * y;
        return y * (y3 + 2.0 * x) / (2.0 * y3 + x);
    }
    return cbrt(x);
}

static inline double pipe_wall_htc_mu(double f, double Re, double mu,
                                      double cp_over_k, double k_over_D)
{
    double Pr = cp_over_k * mu;
    double Nu;
    if (Re < 2300.0) {
        Nu = 3.66;
    } else {
        double pr_23 = fast_cbrt_pos(Pr * Pr);
        if (Re >= 3000.0) {
            Nu = gnielinski_nu(f, Re, Pr, pr_23);
        } else {
            double Nu_3000 = gnielinski_nu(f, 3000.0, Pr, pr_23);
            double w = (Re - 2300.0) / (3000.0 - 2300.0);
            Nu = 3.66 + w * (Nu_3000 - 3.66);
        }
    }
    return Nu * k_over_D;
}

/* ============================================================================
 * Boundary Condition Ghost Filling (§4.6, C2)
 * ============================================================================ */

typedef struct {
    double rho;
    double u;
    double p;
    double T;
    double a;
} CellPrim;

static inline CellPrim prim_of_cell(const Pipe1D *p, const double *U, int g)
{
    CellPrim w;
    cons_to_prim(p->gamma, p->R_gas, RHO(U, g), RHOU(U, g), RHOE(U, g),
                 &w.rho, &w.u, &w.p, &w.T, &w.a);
    return w;
}

static void fill_one_end_ghost_prim(const Pipe1D *p, double *U, const BcParams *bc,
                                    const CellPrim *w_int, double r_crit,
                                    double inv_gm1, int g_gh0, int g_gh1,
                                    double t_cur, CellPrim *w_gh_out)
{
    const double gamma = p->gamma;
    const double R     = p->R_gas;
    const double cp    = gamma * R * inv_gm1;
    const double dir   = (double)bc->dir; /* +1 at lo, -1 at hi (C2) */

    double rho_1 = w_int->rho;
    double u_1   = w_int->u;
    double p_1   = w_int->p;
    double a_1   = w_int->a;

    double rho_b = rho_1;
    double u_b   = u_1;
    double p_b   = p_1;
    double a_b_ready = -1.0;

    switch (bc->type) {
    case BC_RESERVOIR: {
        double p0 = bc->p0;
        double T0 = bc->T0;
        if (bc->reflective) {
            if (p0 >= p_1) {
                /* Inflow branch (§4.6.1): sonic clamp r_crit * p0 */
                p_b = core_max(p_1, r_crit * p0);
                double T_b = T0 * exp(((gamma - 1.0) / gamma) * log(p_b / p0));
                rho_b = p_b / (R * T_b);
                double u_in_mag = sqrt(core_max(0.0, 2.0 * cp * (T0 - T_b)));
                u_b = dir * u_in_mag;
            } else {
                /* Reversion branch (§4.6.1): pin p_b = p0, hold leaving invariant */
                p_b = p0;
                rho_b = rho_1 * exp((1.0 / gamma) * log(p0 / p_1));
                double a_b = sqrt(gamma * p_b / rho_b);
                double u_in_1 = dir * u_1;
                double u_in_b = u_in_1 + 2.0 * (a_b - a_1) * inv_gm1;
                u_b = dir * u_in_b;
                a_b_ready = a_b;
            }
        } else {
            /* Non-reflecting characteristic variant (§4.6.1) */
            double rho0 = p0 / (R * T0);
            double a0 = sqrt(gamma * p0 / rho0);
            double J_in  = 2.0 * a0 * inv_gm1;
            double J_out = dir * u_1 - 2.0 * a_1 * inv_gm1;
            double u_in_b = 0.5 * (J_in + J_out);
            double a_b = 0.25 * (gamma - 1.0) * (J_in - J_out);
            if (a_b < CORE_A_MIN) {
                a_b = CORE_A_MIN;
            }
            rho_b = rho0 * exp((2.0 * inv_gm1) * log(a_b / a0));
            p_b = rho_b * a_b * a_b / gamma;
            u_b = dir * u_in_b;
            a_b_ready = a_b;
        }
        break;
    }

    case BC_OUTLET: {
        /* §4.6.2 + C2: outflow characteristic, backflow switches to reservoir (p_amb, T_amb) */
        double p_amb = bc->p_amb;
        double u_out_1 = -dir * u_1;
        p_b = p_amb;
        rho_b = rho_1 * exp((1.0 / gamma) * log(p_b / p_1));
        double a_b = sqrt(gamma * p_b / rho_b);
        double u_out_b = u_out_1 + 2.0 * (a_1 - a_b) * inv_gm1;
        if (u_out_b < 0.0) {
            /* Backflow: reservoir formulation with (p0, T0) = (p_amb, T_amb) (C2) */
            double T_res = (bc->T_amb > CORE_T_MIN) ? bc->T_amb : (p_b / (R * rho_b));
            double p_back = core_max(p_1, r_crit * p_amb);
            double T_back = T_res * exp(((gamma - 1.0) / gamma) * log(p_back / p_amb));
            rho_b = p_back / (R * T_back);
            p_b   = p_back;
            double u_in_mag = sqrt(core_max(0.0, 2.0 * cp * (T_res - T_back)));
            u_b = dir * u_in_mag;
        } else {
            u_b = -dir * u_out_b;
            a_b_ready = a_b;
        }
        break;
    }

    case BC_WALL:
        /* §4.6.3 mirror state for MUSCL reconstruction stencil only */
        u_b = -u_1;
        a_b_ready = a_1;
        break;

    case BC_ACOUSTIC_DRIVE: {
        /* §4.6.6 TEST_ONLY: prescribed p_b(t) with raised-cosine ramp */
        double freq = bc->drive_freq;
        double ramp = 1.0;
        if (freq > 0.0 && bc->drive_ramp_periods > 0.0) {
            double T_ramp = bc->drive_ramp_periods / freq;
            if (t_cur < T_ramp) {
                ramp = 0.5 * (1.0 - cos(CORE_PI * t_cur / T_ramp));
            }
        }
        p_b = bc->p_amb + ramp * bc->drive_amp * sin(CORE_TWO_PI * freq * t_cur);
        if (p_b < CORE_P_MIN) {
            p_b = CORE_P_MIN;
        }
        rho_b = rho_1 * exp((1.0 / gamma) * log(p_b / p_1));
        double a_b = sqrt(gamma * p_b / rho_b);
        double u_in_1 = dir * u_1;
        double u_in_b = u_in_1 + 2.0 * (a_b - a_1) * inv_gm1;
        u_b = dir * u_in_b;
        a_b_ready = a_b;
        break;
    }

    case BC_VALVE:
    case BC_PIPE_END:
    case BC_JUNCTION:
    default:
        /* Transmissive / zero-gradient ghost */
        a_b_ready = a_1;
        break;
    }

    {
        double gm1 = gamma - 1.0;
        double c_rhou = rho_b * u_b;
        double c_rhoE = p_b / gm1 + 0.5 * rho_b * u_b * u_b;
        RHO(U, g_gh0)  = rho_b;
        RHOU(U, g_gh0) = c_rhou;
        RHOE(U, g_gh0) = c_rhoE;
        RHO(U, g_gh1)  = rho_b;
        RHOU(U, g_gh1) = c_rhou;
        RHOE(U, g_gh1) = c_rhoE;
    }

    if (w_gh_out) {
        double r_s = (rho_b > CORE_RHO_MIN) ? rho_b : CORE_RHO_MIN;
        double p_s = (p_b > CORE_P_MIN) ? p_b : CORE_P_MIN;
        double T_s = p_s / (r_s * R);
        if (T_s < CORE_T_MIN) {
            T_s = CORE_T_MIN;
        }
        double a_s;
        if (a_b_ready >= CORE_A_MIN && r_s == rho_b && p_s == p_b) {
            a_s = a_b_ready;
        } else {
            double a2 = gamma * p_s / r_s;
            a_s = (a2 > CORE_A_MIN * CORE_A_MIN) ? sqrt(a2) : CORE_A_MIN;
        }
        w_gh_out->rho = r_s;
        w_gh_out->u   = u_b;
        w_gh_out->p   = p_s;
        w_gh_out->T   = T_s;
        w_gh_out->a   = a_s;
    }
}

static void fill_ghosts_prim(const Pipe1D *p, double *U, double r_crit,
                             double inv_gm1, const CellPrim *w_lo,
                             const CellPrim *w_hi, double t_cur,
                             CellPrim *prim_arr)
{
    const int lo = GLO(p);
    const int hi = GHI(p);

    if (p->bc_lo.type == BC_PERIODIC && p->bc_hi.type == BC_PERIODIC) {
        /* §4.6.6 exact slot table */
        for (int c = 0; c < STRIDE_U; ++c) {
            U[STRIDE_U * 0 + c]        = U[STRIDE_U * (hi - 1) + c];
            U[STRIDE_U * 1 + c]        = U[STRIDE_U * hi + c];
            U[STRIDE_U * (hi + 1) + c] = U[STRIDE_U * lo + c];
            U[STRIDE_U * (hi + 2) + c] = U[STRIDE_U * (lo + 1) + c];
        }
        if (prim_arr) {
            prim_arr[0]      = prim_arr[hi - 1];
            prim_arr[1]      = prim_arr[hi];
            prim_arr[hi + 1] = prim_arr[lo];
            prim_arr[hi + 2] = prim_arr[lo + 1];
        }
        return;
    }

    CellPrim w_gh_lo, w_gh_hi;
    fill_one_end_ghost_prim(p, U, &p->bc_lo, w_lo, r_crit, inv_gm1,
                            lo - 1, lo - 2, t_cur, prim_arr ? &w_gh_lo : NULL);
    fill_one_end_ghost_prim(p, U, &p->bc_hi, w_hi, r_crit, inv_gm1,
                            hi + 1, hi + 2, t_cur, prim_arr ? &w_gh_hi : NULL);
    if (prim_arr) {
        prim_arr[lo - 2] = w_gh_lo;
        prim_arr[lo - 1] = w_gh_lo;
        prim_arr[hi + 1] = w_gh_hi;
        prim_arr[hi + 2] = w_gh_hi;
    }
}

static void fill_ghosts(const Pipe1D *p, double *U, double t_cur)
{
    const int lo = GLO(p);
    const int hi = GHI(p);
    if (p->bc_lo.type == BC_PERIODIC && p->bc_hi.type == BC_PERIODIC) {
        fill_ghosts_prim(p, U, 0.0, 0.0, NULL, NULL, t_cur, NULL);
        return;
    }
    double r_crit = (p->gamma == p->cached_gamma && p->cached_gamma > 1.0)
                  ? p->cached_r_crit
                  : pow(2.0 / (p->gamma + 1.0), p->gamma / (p->gamma - 1.0));
    double inv_gm1 = 1.0 / (p->gamma - 1.0);
    CellPrim w_lo = prim_of_cell(p, U, lo);
    CellPrim w_hi = prim_of_cell(p, U, hi);
    fill_ghosts_prim(p, U, r_crit, inv_gm1, &w_lo, &w_hi, t_cur, NULL);
}


/* Conservative FVM remap (M10): overlap-weighted average of conserved
 * variables. U_new_j = (1/dx_new) * sum_i overlap_ij * U_old_i, hence
 * sum_j U_new_j*dx_new == sum_i U_old_i*dx_old for rho, rhou, rhoE. */
int core_pipe1d_remap_cells(Pipe1D *p, int n_new)
{
    int i, j, c;
    int n_old;
    double dx_old, dx_new;
    if (!p || n_new < PIPE_MIN_RUNNER_CELLS || n_new > PIPE_MAX_CELLS ||
        p->n_cells < PIPE_MIN_RUNNER_CELLS || p->n_cells > PIPE_MAX_CELLS ||
        !(p->L > 0.0) || !(p->dx > 0.0)) {
        return -1;
    }
    n_old = p->n_cells;
    if (n_new == n_old) {
        return 0;
    }
    for (i = 0; i < n_old; ++i) {
        int g = CELL(i);
        if (!core_isfinite3(RHO(p->U, g), RHOU(p->U, g), RHOE(p->U, g)) ||
            !(RHO(p->U, g) > 0.0)) {
            return -1;
        }
    }
    dx_old = p->L / (double)n_old;
    dx_new = p->L / (double)n_new;
    /* Scratch in U1 (RK stage buffer, dead between steps): zero heap allocation. */
    for (j = 0; j < n_new; ++j) {
        double x0 = (double)j * dx_new;
        double x1 = x0 + dx_new;
        double acc[STRIDE_U];
        int i0 = (int)(x0 / dx_old);
        int i1 = (int)(x1 / dx_old);
        if (i0 < 0) i0 = 0;
        if (i1 > n_old - 1) i1 = n_old - 1;
        acc[0] = acc[1] = acc[2] = 0.0;
        for (i = i0; i <= i1; ++i) {
            double ox0 = (double)i * dx_old;
            double lo = (x0 > ox0) ? x0 : ox0;
            double hi = (x1 < ox0 + dx_old) ? x1 : ox0 + dx_old;
            double w = (hi - lo) / dx_new;
            int g = CELL(i);
            if (!(w > 0.0)) continue;
            for (c = 0; c < STRIDE_U; ++c) {
                acc[c] += w * p->U[STRIDE_U * g + c];
            }
        }
        for (c = 0; c < STRIDE_U; ++c) {
            p->U1[STRIDE_U * CELL(j) + c] = acc[c];
        }
    }
    p->n_cells = n_new;
    p->dx = dx_new;
    for (j = 0; j < n_new; ++j) {
        for (c = 0; c < STRIDE_U; ++c) {
            p->U[STRIDE_U * CELL(j) + c] = p->U1[STRIDE_U * CELL(j) + c];
        }
    }
    fill_ghosts(p, p->U, 0.0);
    memcpy(p->U0, p->U, sizeof(p->U));
    memcpy(p->U1, p->U, sizeof(p->U));
    core_pipe1d_compute_totals(p);
    return 0;
}

/* ============================================================================
 * HLLC Approximate Riemann Solver (§4.4)
 * ============================================================================ */

static inline void hllc_flux_fast(double gamma, double gm1, double gp1_2g,
                                  double rL, double uL, double pL,
                                  double rR, double uR, double pR,
                                  double F_out[3])
{
    double aL = sqrt(gamma * pL / rL);
    double aR = sqrt(gamma * pR / rR);

    /* Step 1: PVRS + Einfeldt bounding */
    double rho_bar = 0.5 * (rL + rR);
    double a_bar   = 0.5 * (aL + aR);
    double p_star  = core_max(0.0, 0.5 * (pL + pR) - 0.5 * (uR - uL) * rho_bar * a_bar);

    double qL = 1.0;
    if (p_star > pL) {
        qL = sqrt(1.0 + gp1_2g * (p_star / pL - 1.0));
    }
    double qR = 1.0;
    if (p_star > pR) {
        qR = sqrt(1.0 + gp1_2g * (p_star / pR - 1.0));
    }

    double SL = uL - aL * qL;
    double SR = uR + aR * qR;

    /* Step 2: Contact speed S_M with HLL fallback guard */
    double denom = rL * (SL - uL) - rR * (SR - uR);
    if (fabs(denom) < CORE_EPS_ZERO) {
        if (SL >= 0.0) {
            double rEL = pL / gm1 + 0.5 * rL * uL * uL;
            F_out[0] = rL * uL;
            F_out[1] = rL * uL * uL + pL;
            F_out[2] = uL * (rEL + pL);
        } else if (SR <= 0.0) {
            double rER = pR / gm1 + 0.5 * rR * uR * uR;
            F_out[0] = rR * uR;
            F_out[1] = rR * uR * uR + pR;
            F_out[2] = uR * (rER + pR);
        } else {
            double rEL = pL / gm1 + 0.5 * rL * uL * uL;
            double rER = pR / gm1 + 0.5 * rR * uR * uR;
            double FL0 = rL * uL, FL1 = rL * uL * uL + pL, FL2 = uL * (rEL + pL);
            double FR0 = rR * uR, FR1 = rR * uR * uR + pR, FR2 = uR * (rER + pR);
            double inv_d = 1.0 / (SR - SL);
            F_out[0] = (SR * FL0 - SL * FR0 + SL * SR * (rR - rL)) * inv_d;
            F_out[1] = (SR * FL1 - SL * FR1 + SL * SR * (rR * uR - rL * uL)) * inv_d;
            F_out[2] = (SR * FL2 - SL * FR2 + SL * SR * (rER - rEL)) * inv_d;
        }
        return;
    }

    double SM = (pR - pL + rL * uL * (SL - uL) - rR * uR * (SR - uR)) / denom;

    /* Steps 3 & 4: Star states & flux selection */
    if (SL >= 0.0) {
        double rEL = pL / gm1 + 0.5 * rL * uL * uL;
        F_out[0] = rL * uL;
        F_out[1] = rL * uL * uL + pL;
        F_out[2] = uL * (rEL + pL);
    } else if (SM >= 0.0) {
        double rEL = pL / gm1 + 0.5 * rL * uL * uL;
        double FL0 = rL * uL, FL1 = rL * uL * uL + pL, FL2 = uL * (rEL + pL);
        double dSL = SL - SM;
        if (fabs(dSL) < CORE_EPS_ZERO) {
            F_out[0] = FL0; F_out[1] = FL1; F_out[2] = FL2;
            return;
        }
        double rL_SL_uL = rL * (SL - uL);
        double fac = rL_SL_uL / dSL;
        double Us2 = ((SL - uL) * rEL + (SM - uL) * (rL_SL_uL * SM + pL)) / dSL;
        F_out[0] = FL0 + SL * (fac - rL);
        F_out[1] = FL1 + SL * (fac * SM - FL0);
        F_out[2] = FL2 + SL * (Us2 - rEL);
    } else if (SR > 0.0) {
        double rER = pR / gm1 + 0.5 * rR * uR * uR;
        double FR0 = rR * uR, FR1 = rR * uR * uR + pR, FR2 = uR * (rER + pR);
        double dSR = SR - SM;
        if (fabs(dSR) < CORE_EPS_ZERO) {
            F_out[0] = FR0; F_out[1] = FR1; F_out[2] = FR2;
            return;
        }
        double rR_SR_uR = rR * (SR - uR);
        double fac = rR_SR_uR / dSR;
        double Us2 = ((SR - uR) * rER + (SM - uR) * (rR_SR_uR * SM + pR)) / dSR;
        F_out[0] = FR0 + SR * (fac - rR);
        F_out[1] = FR1 + SR * (fac * SM - FR0);
        F_out[2] = FR2 + SR * (Us2 - rER);
    } else {
        double rER = pR / gm1 + 0.5 * rR * uR * uR;
        F_out[0] = rR * uR;
        F_out[1] = rR * uR * uR + pR;
        F_out[2] = uR * (rER + pR);
    }
}

/* ============================================================================
 * Face Flux with MUSCL Reconstruction + Wall/Valve Overrides
 * ============================================================================ */

typedef struct {
    double drho;
    double du;
    double dp;
} CellSlope;

static inline CellSlope eval_cell_slope(int limiter,
                                        const CellPrim *wm,
                                        const CellPrim *wc,
                                        const CellPrim *wp)
{
    CellSlope s;
    if (limiter == LIMITER_MC) {
        s.drho = mc_limiter_fast(wc->rho - wm->rho, wp->rho - wc->rho);
        s.du   = mc_limiter_fast(wc->u   - wm->u,   wp->u   - wc->u);
        s.dp   = mc_limiter_fast(wc->p   - wm->p,   wp->p   - wc->p);
    } else {
        s.drho = eval_limiter(limiter, wc->rho - wm->rho, wp->rho - wc->rho);
        s.du   = eval_limiter(limiter, wc->u   - wm->u,   wp->u   - wc->u);
        s.dp   = eval_limiter(limiter, wc->p   - wm->p,   wp->p   - wc->p);
    }
    return s;
}

static inline void muscl_flux_from_slopes(double gamma, double gm1, double gp1_2g,
                                          const CellPrim *wL, const CellSlope *sL,
                                          const CellPrim *wR, const CellSlope *sR,
                                          double F_out[3])
{
    double r_face_L = wL->rho + 0.5 * sL->drho;
    double u_face_L = wL->u   + 0.5 * sL->du;
    double p_face_L = wL->p   + 0.5 * sL->dp;

    double r_face_R = wR->rho - 0.5 * sR->drho;
    double u_face_R = wR->u   - 0.5 * sR->du;
    double p_face_R = wR->p   - 0.5 * sR->dp;

    /* §4.3 local positivity fallback */
    if (r_face_L <= CORE_RHO_MIN || p_face_L <= CORE_P_MIN ||
        r_face_R <= CORE_RHO_MIN || p_face_R <= CORE_P_MIN ||
        !core_isfinite3(r_face_L, u_face_L, p_face_L) ||
        !core_isfinite3(r_face_R, u_face_R, p_face_R)) {
        r_face_L = wL->rho; u_face_L = wL->u; p_face_L = wL->p;
        r_face_R = wR->rho; u_face_R = wR->u; p_face_R = wR->p;
    }

    hllc_flux_fast(gamma, gm1, gp1_2g,
                   r_face_L, u_face_L, p_face_L,
                   r_face_R, u_face_R, p_face_R, F_out);
}

static inline void compute_interior_muscl_flux(double gamma, double gm1,
                                               double gp1_2g, int limiter,
                                               const CellPrim *wm, const CellPrim *wL,
                                               const CellPrim *wR, const CellPrim *wp,
                                               double F_out[3])
{
    CellSlope sL = eval_cell_slope(limiter, wm, wL, wR);
    CellSlope sR = eval_cell_slope(limiter, wL, wR, wp);
    muscl_flux_from_slopes(gamma, gm1, gp1_2g, wL, &sL, wR, &sR, F_out);
}

static inline void compute_valve_face_flux(const Pipe1D *p, const BcParams *bc,
                                           const CellPrim *wi, double F_out[3])
{
    double u1 = wi->u, p1 = wi->p;
    double jm = bc->valve_mdot / p->A; /* signed: >0 means into pipe */
    if (fabs(jm) < 1.0e-30) {
        F_out[0] = 0.0;
        F_out[1] = p1;
        F_out[2] = 0.0;
        return;
    }
    double h0 = bc->valve_h0;
    double dir = (double)bc->dir;
    double u_port = 0.0;
    if (jm > 0.0) {
        double B_coef = (p->gamma / (p->gamma - 1.0)) * (p1 / jm);
        double disc = sqrt(B_coef * B_coef + 2.0 * h0);
        u_port = (2.0 * h0) / (B_coef + disc);
    } else {
        u_port = fabs(u1);
    }
    F_out[0] = dir * jm;
    F_out[1] = p1 + fabs(jm) * u_port;
    F_out[2] = dir * jm * h0;
}

static void compute_face_flux_prim(const Pipe1D *p, int face_g,
                                   const CellPrim *wm, const CellPrim *wL,
                                   const CellPrim *wR, const CellPrim *wp,
                                   double F_out[3])
{
    const int lo = GLO(p);
    const int hi = GHI(p);

    /* §4.6.3 Mandatory wall face flux override */
    if (p->enable_wall_override) {
        if (face_g == lo - 1 && p->bc_lo.type == BC_WALL) {
            F_out[0] = 0.0;
            F_out[1] = wR->p;
            F_out[2] = 0.0;
            return;
        }
        if (face_g == hi && p->bc_hi.type == BC_WALL) {
            F_out[0] = 0.0;
            F_out[1] = wL->p;
            F_out[2] = 0.0;
            return;
        }
    }

    /* §4.6.4 Valve orifice flux override */
    if (face_g == lo - 1 && p->bc_lo.type == BC_VALVE) {
        compute_valve_face_flux(p, &p->bc_lo, wR, F_out);
        return;
    }
    if (face_g == hi && p->bc_hi.type == BC_VALVE) {
        compute_valve_face_flux(p, &p->bc_hi, wL, F_out);
        return;
    }

    double gamma = p->gamma;
    double gm1   = gamma - 1.0;
    double gp1_2g  = (gamma + 1.0) / (2.0 * gamma);
    compute_interior_muscl_flux(gamma, gm1, gp1_2g, p->limiter,
                                wm, wL, wR, wp, F_out);
}

/* ============================================================================
 * Positivity, Domain, and NaN Guard Chain (§3.3)
 * ============================================================================ */

static int apply_guards_g1_g5(Pipe1D *p, double *U)
{
    const double gamma = p->gamma;
    const double R     = p->R_gas;
    const double cv    = R / (gamma - 1.0);
    int clamped = 0;

    for (int g = GLO(p); g <= GHI(p); ++g) {
        double rho  = RHO(U, g);
        double rhou = RHOU(U, g);
        double rhoE = RHOE(U, g);

        if (!core_isfinite3(rho, rhou, rhoE)) {
            return -1; /* G6 triggers rollback / retry */
        }

        /* G1: density positivity */
        if (rho < CORE_RHO_MIN) {
            if (rho > 1.0e-30) {
                double scale = CORE_RHO_MIN / rho;
                rhou *= scale;
                rhoE *= scale;
            } else {
                rhou = 0.0;
                rhoE = CORE_P_MIN / (gamma - 1.0);
            }
            rho = CORE_RHO_MIN;
            p->flags |= STATE_CLAMPED;
            clamped = 1;
        }

        double u = rhou / rho;
        /* G5: velocity cap */
        if (fabs(u) > CORE_U_MAX) {
            u = (u > 0.0) ? CORE_U_MAX : -CORE_U_MAX;
            rhou = rho * u;
            p->flags |= STATE_CLAMPED;
            clamped = 1;
        }

        /* G2: pressure positivity */
        double p_val = (gamma - 1.0) * (rhoE - 0.5 * rho * u * u);
        if (p_val < CORE_P_MIN) {
            p_val = CORE_P_MIN;
            rhoE = p_val / (gamma - 1.0) + 0.5 * rho * u * u;
            p->flags |= STATE_CLAMPED;
            clamped = 1;
        }

        /* G3: temperature positivity */
        double T_val = p_val / (rho * R);
        if (T_val < CORE_T_MIN) {
            T_val = CORE_T_MIN;
            rhoE = rho * cv * T_val + 0.5 * rho * u * u;
            p->flags |= STATE_TEMP_CLAMP;
            clamped = 1;
        }

        RHO(U, g)  = rho;
        RHOU(U, g) = rhou;
        RHOE(U, g) = rhoE;
    }

    return clamped ? 1 : 0;
}

/* ============================================================================
 * Time-Step Selection (§3.2)
 * ============================================================================ */

double core_pipe1d_dt(const Pipe1D *p, double cfl)
{
    if (!p || p->n_cells < PIPE_MIN_RUNNER_CELLS || p->n_cells > PIPE_MAX_CELLS ||
        !(p->dx > 0.0) || !(p->gamma > 1.0) || !(p->R_gas > 0.0)) {
        return 0.0;
    }
    const double gamma = p->gamma;
    const double R     = p->R_gas;
    const double cv    = R / (gamma - 1.0);
    const double dx    = p->dx;

    double dt_cfl = 1.0e30;
    double dt_src = 1.0e30;
    double rough_term = 0.0, f_4000 = 0.0, cp_over_k = 0.0, k_over_D = 0.0;
    if (p->enable_wall_ht) {
        if (p->D == p->cached_D && p->roughness == p->cached_roughness && p->cached_D > 0.0) {
            rough_term = p->cached_rough_term;
            f_4000     = p->cached_f_4000;
        } else {
            rough_term = pow((p->roughness / p->D) / 3.7, 1.11);
            f_4000     = haaland_f_rt(4000.0, rough_term);
        }
        cp_over_k = (gamma * R / (gamma - 1.0)) / p->k_gas;
        k_over_D  = p->k_gas / p->D;
    }

    for (int g = GLO(p); g <= GHI(p); ++g) {
        double rho, u, press, T, a;
        cons_to_prim(gamma, R, RHO(p->U, g), RHOU(p->U, g), RHOE(p->U, g),
                     &rho, &u, &press, &T, &a);
        double dt_cell = cfl * dx / (fabs(u) + a);
        if (dt_cell < dt_cfl) {
            dt_cfl = dt_cell;
        }

        double abs_SE = 0.0;
        if (p->enable_wall_ht) {
            double Re = 0.0, mu = 0.0;
            double f_calc = friction_factor_fast(rho, u, T, p->D, rough_term, f_4000, &Re, &mu);
            double f_val = (p->forced_f >= 0.0) ? p->forced_f : f_calc;
            double h_val = pipe_wall_htc_mu(f_val, Re, mu, cp_over_k, k_over_D);
            double q_wall = h_val * (p->T_wall - T);
            abs_SE += fabs(4.0 * q_wall / p->D);
        }
        if (g == GLO(p) && p->bc_lo.type == BC_VALVE) {
            abs_SE += fabs(p->bc_lo.valve_mdot * p->bc_lo.valve_h0) / (p->A * dx);
        }
        if (g == GHI(p) && p->bc_hi.type == BC_VALVE) {
            abs_SE += fabs(p->bc_hi.valve_mdot * p->bc_hi.valve_h0) / (p->A * dx);
        }
        double dt_s = 0.25 * (rho * cv * T) / (abs_SE + CORE_EPS_ZERO);
        if (dt_s < dt_src) {
            dt_src = dt_s;
        }
    }

    return (dt_cfl < dt_src) ? dt_cfl : dt_src;
}

/* ============================================================================
 * SSP-RK2 Stage & Stepper (§4.5, C4)
 * ============================================================================ */

static int run_rk_stage_fast(Pipe1D *p, double *U_in, const double *U_base,
                             double *U_out, CellPrim *prim_in, CellPrim *prim_out,
                             double dt, double alpha_base, double t_stage,
                             double *mdot_lo_out, double *mdot_hi_out,
                             double *edot_lo_out, double *edot_hi_out,
                             int compute_totals)
{
    const int lo = GLO(p);
    const int hi = GHI(p);
    const double dx      = p->dx;
    const double inv_dx  = 1.0 / dx;
    const double D       = p->D;
    const double inv_D   = 1.0 / D;
    const double gamma   = p->gamma;
    const double R       = p->R_gas;
    const double gm1     = gamma - 1.0;
    const double inv_gm1 = 1.0 / gm1;
    const double cv      = R * inv_gm1;
    const double gp1_2g  = (gamma + 1.0) / (2.0 * gamma);
    const double u_eps   = 1.0e-3;
    const double rough_term = p->cached_rough_term;
    const double f_4000     = p->cached_f_4000;
    const double cp_over_k  = (gamma * R * inv_gm1) / p->k_gas;
    const double k_over_D   = p->k_gas * inv_D;
    const int limiter       = p->limiter;
    const int en_fric       = p->enable_friction;
    const int en_ht         = p->enable_wall_ht;
    const double forced_f   = p->forced_f;
    const double b_blend    = 1.0 - alpha_base;
    int clamped = 0;
    double sum_m = 0.0, sum_mom = 0.0, sum_E = 0.0;

    /* 1. Fill ghost slots + ghost primitives without re-decoding interior */
    fill_ghosts_prim(p, U_in, p->cached_r_crit, inv_gm1,
                     &prim_in[lo], &prim_in[hi], t_stage, prim_in);

    /* 2. Left boundary face flux + sliding cell slope sR for cell lo */
    CellSlope sR = eval_cell_slope(limiter, &prim_in[lo - 1], &prim_in[lo], &prim_in[lo + 1]);
    double F_prev[3];
    if (p->enable_wall_override && p->bc_lo.type == BC_WALL) {
        F_prev[0] = 0.0;
        F_prev[1] = prim_in[lo].p;
        F_prev[2] = 0.0;
    } else if (p->bc_lo.type == BC_VALVE) {
        compute_valve_face_flux(p, &p->bc_lo, &prim_in[lo], F_prev);
    } else {
        CellSlope s_gh = eval_cell_slope(limiter, &prim_in[lo - 2], &prim_in[lo - 1], &prim_in[lo]);
        muscl_flux_from_slopes(gamma, gm1, gp1_2g,
                               &prim_in[lo - 1], &s_gh, &prim_in[lo], &sR, F_prev);
    }
    *mdot_lo_out = F_prev[0] * p->A;
    *edot_lo_out = F_prev[2] * p->A;

    /* 3. Sweep physical cells: interior/right flux, sources, SSP-RK2 update, guards G1-G5 */
    for (int g = lo; g <= hi; ++g) {
        CellSlope sL = sR;
        double F_cur[3];
        if (g < hi) {
            sR = eval_cell_slope(limiter, &prim_in[g], &prim_in[g + 1], &prim_in[g + 2]);
            muscl_flux_from_slopes(gamma, gm1, gp1_2g,
                                   &prim_in[g], &sL, &prim_in[g + 1], &sR, F_cur);
        } else {
            if (p->enable_wall_override && p->bc_hi.type == BC_WALL) {
                F_cur[0] = 0.0;
                F_cur[1] = prim_in[hi].p;
                F_cur[2] = 0.0;
            } else if (p->bc_hi.type == BC_VALVE) {
                compute_valve_face_flux(p, &p->bc_hi, &prim_in[hi], F_cur);
            } else {
                CellSlope s_gh = eval_cell_slope(limiter, &prim_in[hi], &prim_in[hi + 1], &prim_in[hi + 2]);
                muscl_flux_from_slopes(gamma, gm1, gp1_2g,
                                       &prim_in[hi], &sL, &prim_in[hi + 1], &s_gh, F_cur);
            }
        }

        double rho_c = prim_in[g].rho;
        double u_c   = prim_in[g].u;
        double T_c   = prim_in[g].T;

        double Sm = 0.0;
        double f_val = 0.0;
        double Re = 0.0;
        double mu = 0.0;
        if (en_fric || en_ht) {
            f_val = friction_factor_fast(rho_c, u_c, T_c, D, rough_term, f_4000, &Re, &mu);
            if (forced_f >= 0.0) {
                f_val = forced_f;
            }
            p->f[g] = f_val;
        } else {
            p->f[g] = 0.0;
        }

        if (en_fric) {
            double abs_u_sm = (Re < CORE_RE_MIN)
                            ? sqrt(u_c * u_c + u_eps * u_eps)
                            : fabs(u_c);
            Sm = -0.5 * (f_val * inv_D) * rho_c * u_c * abs_u_sm;
        }

        double Se = 0.0;
        if (en_ht) {
            double h_val = pipe_wall_htc_mu(f_val, Re, mu, cp_over_k, k_over_D);
            p->h[g] = h_val;
            Se = 4.0 * h_val * (p->T_wall - T_c) * inv_D;
        } else {
            p->h[g] = 0.0;
        }

        double rhs_0 = -(F_cur[0] - F_prev[0]) * inv_dx;
        double rhs_1 = -(F_cur[1] - F_prev[1]) * inv_dx + Sm;
        double rhs_2 = -(F_cur[2] - F_prev[2]) * inv_dx + Se;

        double u1_0 = RHO(U_in, g)  + dt * rhs_0;
        double u1_1 = RHOU(U_in, g) + dt * rhs_1;
        double u1_2 = RHOE(U_in, g) + dt * rhs_2;

        double rho_n, rhou_n, rhoE_n;
        if (alpha_base == 0.0) {
            rho_n  = u1_0;
            rhou_n = u1_1;
            rhoE_n = u1_2;
        } else {
            rho_n  = alpha_base * RHO(U_base, g)  + b_blend * u1_0;
            rhou_n = alpha_base * RHOU(U_base, g) + b_blend * u1_1;
            rhoE_n = alpha_base * RHOE(U_base, g) + b_blend * u1_2;
        }

        if (!core_isfinite3(rho_n, rhou_n, rhoE_n)) {
            return -1;
        }

        /* Guards G1-G5 inline */
        if (rho_n < CORE_RHO_MIN) {
            if (rho_n > 1.0e-30) {
                double scale = CORE_RHO_MIN / rho_n;
                rhou_n *= scale;
                rhoE_n *= scale;
            } else {
                rhou_n = 0.0;
                rhoE_n = CORE_P_MIN * inv_gm1;
            }
            rho_n = CORE_RHO_MIN;
            p->flags |= STATE_CLAMPED;
            clamped = 1;
        }

        double u_n = rhou_n / rho_n;
        if (fabs(u_n) > CORE_U_MAX) {
            u_n = (u_n > 0.0) ? CORE_U_MAX : -CORE_U_MAX;
            rhou_n = rho_n * u_n;
            p->flags |= STATE_CLAMPED;
            clamped = 1;
        }

        double p_n = gm1 * (rhoE_n - 0.5 * rho_n * u_n * u_n);
        if (p_n < CORE_P_MIN) {
            p_n = CORE_P_MIN;
            rhoE_n = p_n * inv_gm1 + 0.5 * rho_n * u_n * u_n;
            p->flags |= STATE_CLAMPED;
            clamped = 1;
        }

        double T_n = p_n / (rho_n * R);
        if (T_n < CORE_T_MIN) {
            T_n = CORE_T_MIN;
            rhoE_n = rho_n * cv * T_n + 0.5 * rho_n * u_n * u_n;
            p_n = rho_n * R * T_n;
            p->flags |= STATE_TEMP_CLAMP;
            clamped = 1;
        }

        RHO(U_out, g)  = rho_n;
        RHOU(U_out, g) = rhou_n;
        RHOE(U_out, g) = rhoE_n;

        if (prim_out) {
            prim_out[g].rho = rho_n;
            prim_out[g].u   = u_n;
            prim_out[g].p   = p_n;
            prim_out[g].T   = T_n;
            if (g == lo || g == hi) {
                double a2 = gamma * p_n / rho_n;
                prim_out[g].a = (a2 > CORE_A_MIN * CORE_A_MIN) ? sqrt(a2) : CORE_A_MIN;
            } else {
                prim_out[g].a = 0.0;
            }
        }
        if (compute_totals) {
            sum_m   += rho_n;
            sum_mom += rhou_n;
            sum_E   += rhoE_n;
        }

        F_prev[0] = F_cur[0];
        F_prev[1] = F_cur[1];
        F_prev[2] = F_cur[2];
    }

    *mdot_hi_out = F_prev[0] * p->A;
    *edot_hi_out = F_prev[2] * p->A;
    if (compute_totals) {
        const double cell_vol = p->A * dx;
        p->mass     = sum_m   * cell_vol;
        p->momentum = sum_mom * cell_vol;
        p->energy   = sum_E   * cell_vol;
    }

    return clamped ? 1 : 0;
}

static int run_rk_stage(Pipe1D *p, double *U_in, const double *U_base,
                        double *U_out, double dt, double alpha_base,
                        double t_stage, double *mdot_lo_out, double *mdot_hi_out,
                        double *edot_lo_out, double *edot_hi_out)
{
    const int lo = GLO(p);
    const int hi = GHI(p);
    const double dx = p->dx;
    const double u_eps = 1.0e-3;
    const double rough_term = p->cached_rough_term;
    const double f_4000     = p->cached_f_4000;
    const double cp_over_k  = (p->gamma * p->R_gas / (p->gamma - 1.0)) / p->k_gas;
    const double k_over_D   = p->k_gas / p->D;

    /* 1. Fill ghost cells */
    fill_ghosts(p, U_in, t_stage);

    /* 2-3. Left boundary face flux + sliding 4-cell primitive window */
    CellPrim wm = prim_of_cell(p, U_in, lo - 2);
    CellPrim wL = prim_of_cell(p, U_in, lo - 1);
    CellPrim wR = prim_of_cell(p, U_in, lo);
    CellPrim wp = prim_of_cell(p, U_in, lo + 1);

    double F_prev[3];
    compute_face_flux_prim(p, lo - 1, &wm, &wL, &wR, &wp, F_prev);
    *mdot_lo_out = F_prev[0] * p->A;
    *edot_lo_out = F_prev[2] * p->A;

    /* 4-6. Sweep physical cells: flux, divergence, friction, wall HT, sources */
    for (int g = lo; g <= hi; ++g) {
        wm = wL;
        wL = wR;
        wR = wp;
        wp = prim_of_cell(p, U_in, g + 2);

        double F_cur[3];
        compute_face_flux_prim(p, g, &wm, &wL, &wR, &wp, F_cur);

        double rho = wL.rho;
        double u   = wL.u;
        double T   = wL.T;

        double Sm = 0.0;
        double f_val = 0.0;
        double Re = 0.0;
        double mu = 0.0;
        if (p->enable_friction || p->enable_wall_ht) {
            f_val = friction_factor_fast(rho, u, T, p->D, rough_term, f_4000, &Re, &mu);
            if (p->forced_f >= 0.0) {
                f_val = p->forced_f;
            }
            p->f[g] = f_val;
        } else {
            p->f[g] = 0.0;
        }

        if (p->enable_friction) {
            /* §4.7: momentum-only Darcy-Weisbach sink; use u_reg only when Re < Re_min */
            double abs_u_sm = (Re < CORE_RE_MIN)
                            ? sqrt(u * u + u_eps * u_eps)
                            : fabs(u);
            Sm = -0.5 * (f_val / p->D) * rho * u * abs_u_sm;
        }

        double Se = 0.0;
        if (p->enable_wall_ht) {
            double h_val = pipe_wall_htc_mu(f_val, Re, mu, cp_over_k, k_over_D);
            p->h[g] = h_val;
            double q_wall = h_val * (p->T_wall - T);
            Se = 4.0 * q_wall / p->D;
        } else {
            p->h[g] = 0.0;
        }

        double rhs_0 = -(F_cur[0] - F_prev[0]) / dx;
        double rhs_1 = -(F_cur[1] - F_prev[1]) / dx + Sm;
        double rhs_2 = -(F_cur[2] - F_prev[2]) / dx + Se;

        double u1_0 = RHO(U_in, g)  + dt * rhs_0;
        double u1_1 = RHOU(U_in, g) + dt * rhs_1;
        double u1_2 = RHOE(U_in, g) + dt * rhs_2;

        if (alpha_base == 0.0) {
            RHO(U_out, g)  = u1_0;
            RHOU(U_out, g) = u1_1;
            RHOE(U_out, g) = u1_2;
        } else {
            double b = 1.0 - alpha_base;
            RHO(U_out, g)  = alpha_base * RHO(U_base, g)  + b * u1_0;
            RHOU(U_out, g) = alpha_base * RHOU(U_base, g) + b * u1_1;
            RHOE(U_out, g) = alpha_base * RHOE(U_base, g) + b * u1_2;
        }

        F_prev[0] = F_cur[0];
        F_prev[1] = F_cur[1];
        F_prev[2] = F_cur[2];
    }

    *mdot_hi_out = F_prev[0] * p->A;
    *edot_hi_out = F_prev[2] * p->A;

    /* 7. Guard chain G1-G5 */
    return apply_guards_g1_g5(p, U_out);
}

static int attempt_ssp_rk2_fast(Pipe1D *p, double *U0_loc, double dt, double t_cur,
                                double *mdot_lo_avg, double *mdot_hi_avg,
                                double *edot_lo_avg, double *edot_hi_avg)
{
    double   U1_loc[PIPE_FAST_ARR_LEN * STRIDE_U];
    CellPrim prim0[PIPE_FAST_ARR_LEN];
    CellPrim prim1[PIPE_FAST_ARR_LEN];
    double m_lo1 = 0.0, m_hi1 = 0.0, e_lo1 = 0.0, e_hi1 = 0.0;
    double m_lo2 = 0.0, m_hi2 = 0.0, e_lo2 = 0.0, e_hi2 = 0.0;
    const int lo = GLO(p);
    const int hi = GHI(p);

    for (int g = lo; g <= hi; ++g) {
        if (g == lo || g == hi) {
            prim0[g] = prim_of_cell(p, p->U, g);
        } else {
            cons_to_prim_no_a(p->gamma, p->R_gas, RHO(p->U, g), RHOU(p->U, g), RHOE(p->U, g),
                              &prim0[g].rho, &prim0[g].u, &prim0[g].p, &prim0[g].T);
            prim0[g].a = 0.0;
        }
    }

    int g1 = run_rk_stage_fast(p, p->U, U0_loc, U1_loc, prim0, prim1, dt, 0.0, t_cur,
                               &m_lo1, &m_hi1, &e_lo1, &e_hi1, 0);
    if (g1 < 0) {
        return -1;
    }

    int g2 = run_rk_stage_fast(p, U1_loc, U0_loc, p->U, prim1, NULL, dt, 0.5, t_cur + dt,
                               &m_lo2, &m_hi2, &e_lo2, &e_hi2, 1);
    if (g2 < 0) {
        return -1;
    }

    *mdot_lo_avg = 0.5 * (m_lo1 + m_lo2);
    *mdot_hi_avg = 0.5 * (m_hi1 + m_hi2);
    *edot_lo_avg = 0.5 * (e_lo1 + e_lo2);
    *edot_hi_avg = 0.5 * (e_hi1 + e_hi2);
    return (g1 > 0 || g2 > 0) ? 1 : 0;
}

static int attempt_ssp_rk2(Pipe1D *p, double dt, double t_cur,
                           double *mdot_lo_avg, double *mdot_hi_avg,
                           double *edot_lo_avg, double *edot_hi_avg)
{
    double m_lo1 = 0.0, m_hi1 = 0.0, e_lo1 = 0.0, e_hi1 = 0.0;
    double m_lo2 = 0.0, m_hi2 = 0.0, e_lo2 = 0.0, e_hi2 = 0.0;

    int g1 = run_rk_stage(p, p->U, p->U0, p->U1, dt, 0.0, t_cur,
                          &m_lo1, &m_hi1, &e_lo1, &e_hi1);
    if (g1 < 0) {
        return -1;
    }

    int g2 = run_rk_stage(p, p->U1, p->U0, p->U, dt, 0.5, t_cur + dt,
                          &m_lo2, &m_hi2, &e_lo2, &e_hi2);
    if (g2 < 0) {
        return -1;
    }

    *mdot_lo_avg = 0.5 * (m_lo1 + m_lo2);
    *mdot_hi_avg = 0.5 * (m_hi1 + m_hi2);
    *edot_lo_avg = 0.5 * (e_lo1 + e_lo2);
    *edot_hi_avg = 0.5 * (e_hi1 + e_hi2);
    return (g1 > 0 || g2 > 0) ? 1 : 0;
}

int core_pipe1d_step(Pipe1D *p, double dt, double t_cur)
{
    if (!p || dt <= 0.0 || !isfinite(dt)) {
        if (p) {
            p->flags |= SIM_ERR_NAN;
        }
        return -1;
    }
    if (p->n_cells < PIPE_MIN_RUNNER_CELLS || p->n_cells > PIPE_MAX_CELLS || !(p->dx > 0.0)) {
        p->flags |= SIM_ERR_CONFIG;
        return -1;
    }

    ensure_pipe_caches(p);

    const size_t n_bytes = (size_t)(p->n_cells + 2 * GHOST) * STRIDE_U * sizeof(double);
    double m_lo = 0.0, m_hi = 0.0, e_lo = 0.0, e_hi = 0.0;

    if (p->n_cells <= PIPE_FAST_MAX_CELLS) {
        double U0_loc[PIPE_FAST_ARR_LEN * STRIDE_U];
        memcpy(U0_loc, p->U, n_bytes);
        int res = attempt_ssp_rk2_fast(p, U0_loc, dt, t_cur, &m_lo, &m_hi, &e_lo, &e_hi);
        if (res == 0) {
            p->mdot_lo = m_lo;
            p->mdot_hi = m_hi;
            p->edot_lo = e_lo;
            p->edot_hi = e_hi;
            p->dt_last = dt;
            return 0;
        }
        if (res < 0) {
            memcpy(p->U, U0_loc, n_bytes);
            double dt_half = 0.5 * dt;
            double m_lo_a = 0.0, m_hi_a = 0.0, e_lo_a = 0.0, e_hi_a = 0.0;
            double m_lo_b = 0.0, m_hi_b = 0.0, e_lo_b = 0.0, e_hi_b = 0.0;
            p->guard_trips++;

            int r1 = attempt_ssp_rk2_fast(p, U0_loc, dt_half, t_cur, &m_lo_a, &m_hi_a, &e_lo_a, &e_hi_a);
            if (r1 >= 0) {
                memcpy(U0_loc, p->U, n_bytes);
                int r2 = attempt_ssp_rk2_fast(p, U0_loc, dt_half, t_cur + dt_half,
                                              &m_lo_b, &m_hi_b, &e_lo_b, &e_hi_b);
                if (r2 >= 0) {
                    p->mdot_lo = 0.5 * (m_lo_a + m_lo_b);
                    p->mdot_hi = 0.5 * (m_hi_a + m_hi_b);
                    p->edot_lo = 0.5 * (e_lo_a + e_lo_b);
                    p->edot_hi = 0.5 * (e_hi_a + e_hi_b);
                    p->dt_last = dt;
                    return 0;
                }
            }
            memcpy(p->U, U0_loc, n_bytes);
            p->flags |= SIM_ERR_NAN;
            return -1;
        }
        p->guard_trips++;
        p->mdot_lo = m_lo;
        p->mdot_hi = m_hi;
        p->edot_lo = e_lo;
        p->edot_hi = e_hi;
        p->dt_last = dt;
        return 0;
    }

    memcpy(p->U0, p->U, n_bytes);
    int res = attempt_ssp_rk2(p, dt, t_cur, &m_lo, &m_hi, &e_lo, &e_hi);

    if (res == 0) {
        p->mdot_lo = m_lo;
        p->mdot_hi = m_hi;
        p->edot_lo = e_lo;
        p->edot_hi = e_hi;
        p->dt_last = dt;
        core_pipe1d_compute_totals(p);
        return 0;
    }

    if (res < 0) {
        /* G6 / C4 Gate 1-2: roll back to U0, halve dt, retry once */
        memcpy(p->U, p->U0, n_bytes);
        double dt_half = 0.5 * dt;
        double m_lo_a = 0.0, m_hi_a = 0.0, e_lo_a = 0.0, e_hi_a = 0.0;
        double m_lo_b = 0.0, m_hi_b = 0.0, e_lo_b = 0.0, e_hi_b = 0.0;
        p->guard_trips++;

        int r1 = attempt_ssp_rk2(p, dt_half, t_cur, &m_lo_a, &m_hi_a, &e_lo_a, &e_hi_a);
        if (r1 >= 0) {
            memcpy(p->U0, p->U, n_bytes);
            int r2 = attempt_ssp_rk2(p, dt_half, t_cur + dt_half,
                                     &m_lo_b, &m_hi_b, &e_lo_b, &e_hi_b);
            if (r2 >= 0) {
                p->mdot_lo = 0.5 * (m_lo_a + m_lo_b);
                p->mdot_hi = 0.5 * (m_hi_a + m_hi_b);
                p->edot_lo = 0.5 * (e_lo_a + e_lo_b);
                p->edot_hi = 0.5 * (e_hi_a + e_hi_b);
                p->dt_last = dt;
                core_pipe1d_compute_totals(p);
                return 0;
            }
        }
        /* Second failure -> roll back and abort with SIM_ERR_NAN */
        memcpy(p->U, p->U0, n_bytes);
        p->flags |= SIM_ERR_NAN;
        return -1;
    }

    /* res > 0: G1-G5 floor clamp was engaged (Gate 3, C4) */
    p->guard_trips++;
    p->mdot_lo = m_lo;
    p->mdot_hi = m_hi;
    p->edot_lo = e_lo;
    p->edot_hi = e_hi;
    p->dt_last = dt;
    core_pipe1d_compute_totals(p);
    return 0;
}

void core_pipe1d_refresh_ghosts(Pipe1D *p, double t_cur)
{
    if (!p || p->n_cells < PIPE_MIN_RUNNER_CELLS || p->n_cells > PIPE_MAX_CELLS) {
        return;
    }
    fill_ghosts(p, p->U, t_cur);
}

void core_pipe1d_face_flux(const Pipe1D *p, int face_idx, double F_out[3])
{
    if (!p || !F_out || p->n_cells < PIPE_MIN_RUNNER_CELLS || p->n_cells > PIPE_MAX_CELLS ||
        face_idx < 0 || face_idx > p->n_cells) {
        return;
    }
    int face_g = GLO(p) - 1 + face_idx;
    CellPrim wm = prim_of_cell(p, p->U, face_g - 1);
    CellPrim wL = prim_of_cell(p, p->U, face_g);
    CellPrim wR = prim_of_cell(p, p->U, face_g + 1);
    CellPrim wp = prim_of_cell(p, p->U, face_g + 2);
    compute_face_flux_prim(p, face_g, &wm, &wL, &wR, &wp, F_out);
}

/* ============================================================================
 * Compressible Orifice & Multi-Pipe Junction (§4.6.4, §4.6.5)
 * ============================================================================ */

double core_pipe1d_orifice_mdot(double CdA, double p_u, double T_u,
                                double p_d, double gamma, double R_gas)
{
    if (CdA <= 0.0 || p_u <= p_d || p_u <= CORE_P_MIN || T_u < 100.0) {
        return 0.0;
    }
    double r = core_clamp(p_d / p_u, 1.0e-6, 1.0); /* Guard G9 */
    double r_crit = pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
    double fac;
    if (r <= r_crit) {
        fac = sqrt(gamma) * pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    } else {
        double term = pow(r, 2.0 / gamma) - pow(r, (gamma + 1.0) / gamma);
        fac = sqrt(core_max(0.0, (2.0 * gamma / (gamma - 1.0)) * term));
    }
    return (CdA * p_u / sqrt(R_gas * T_u)) * fac;
}

int core_junction_init(Junction *j, double V, double p_init, double T_init,
                       double gamma, double R_gas)
{
    if (!j || V <= 0.0 || p_init <= CORE_P_MIN || T_init < CORE_T_MIN ||
        gamma <= 1.0 || R_gas <= 0.0) {
        if (j) {
            j->flags |= SIM_ERR_CONFIG;
        }
        return -1;
    }
    memset(j, 0, sizeof(*j));
    j->V = V;
    j->gamma = gamma;
    j->R_gas = R_gas;
    j->p = p_init;
    j->T = T_init;
    double rho = p_init / (R_gas * T_init);
    double cv = R_gas / (gamma - 1.0);
    j->M = rho * V;
    j->E = j->M * cv * T_init;
    return 0;
}

double core_junction_dt_limit(const Junction *j, const Pipe1D *pipes)
{
    double a_j = sqrt(j->gamma * j->R_gas * j->T);
    double sum_A = 0.0;
    for (int k = 0; k < j->n_branches; ++k) {
        int idx = j->branch_pipe[k];
        if (idx >= 0 && idx < PIPE_MAX_PIPES) {
            sum_A += pipes[idx].A;
        }
    }
    if (sum_A <= 0.0 || a_j <= 0.0) {
        return 1.0e30;
    }
    return 0.5 * j->V / (a_j * sum_A);
}

void core_junction_step(Junction *j, const Pipe1D *pipes, double dt)
{
    const double cp = j->gamma * j->R_gas / (j->gamma - 1.0);
    const double cv = j->R_gas / (j->gamma - 1.0);
    double dM = 0.0;
    double dE = 0.0;
    double h0_j = cp * j->T;

    for (int k = 0; k < j->n_branches; ++k) {
        int idx = j->branch_pipe[k];
        int sgn = j->branch_sign[k];
        const Pipe1D *pk = &pipes[idx];
        double mdot_in = (sgn > 0) ? pk->mdot_hi : (-pk->mdot_lo);
        double h0_up;
        if (mdot_in >= 0.0) {
            int g_end = (sgn > 0) ? GHI(pk) : GLO(pk);
            double rho  = RHO(pk->U, g_end);
            double rhou = RHOU(pk->U, g_end);
            double rhoE = RHOE(pk->U, g_end);
            double r    = (rho > CORE_RHO_MIN) ? rho : CORE_RHO_MIN;
            double u    = rhou / r;
            double pr   = (pk->gamma - 1.0) * (rhoE - 0.5 * r * u * u);
            if (pr < CORE_P_MIN) pr = CORE_P_MIN;
            double T    = pr / (r * pk->R_gas);
            if (T < CORE_T_MIN) T = CORE_T_MIN;
            double cp_p = pk->gamma * pk->R_gas / (pk->gamma - 1.0);
            h0_up = cp_p * T + 0.5 * u * u;
        } else {
            h0_up = h0_j;
        }
        dM += mdot_in;
        dE += mdot_in * h0_up;
    }

    j->M += dM * dt;
    j->E += dE * dt;

    double rho_min = CORE_RHO_MIN;
    if (j->M <= rho_min * j->V) {
        j->M = rho_min * j->V;
        j->p = CORE_P_MIN;
        j->T = j->p / (rho_min * j->R_gas);
        j->E = j->M * cv * j->T;
        j->flags |= SIM_WARN_JUNCTION_DRY;
        return;
    }

    j->T = core_max(CORE_T_MIN, j->E / (j->M * cv));
    j->p = core_max(CORE_P_MIN, (j->M / j->V) * j->R_gas * j->T);
    j->E = j->M * cv * j->T;
}

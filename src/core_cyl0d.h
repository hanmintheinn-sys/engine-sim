#ifndef CORE_CYL0D_H
#define CORE_CYL0D_H

#include "core_thermo.h"
#include "core_comb.h"
#include "core_ht.h"

/* ============================================================================
 * Cylinder 0D Geometry, State & Telemetry (§5.3, §5.7)
 * ============================================================================ */

typedef struct {
    double B;        /* bore, m                                            */
    double S;        /* stroke, m                                          */
    double l;        /* conrod, m                                          */
    double a;        /* S/2, m                                             */
    double Ap;       /* piston area, m^2                                   */
    double Vd;       /* displaced volume, m^3                              */
    double Vc;       /* clearance volume, m^3                              */
    double cr;       /* compression ratio, -                               */
    int    n_cyl;    /* cylinders sharing this geometry (0D: 1)            */
    int    _pad0;
} Geo0D;

typedef struct {
    Geo0D            geo;
    CombustionParams comb;
    HtParams         ht;

    /* --- valve / port interface (filled by coupling layer or auto-lift) --- */
    double  A_i, A_e;       /* m^2, effective areas this substep            */
    double  p_i, T_i;       /* Pa, K, intake port                           */
    double  T_e;            /* K, exhaust port                              */
    double  p_e;            /* Pa                                           */
    double  Y_u[N_SPECIES]; /* fresh charge air mass fractions              */
    double  Y_b[N_SPECIES]; /* products mass fractions                      */
    double  R_u_mix, R_b_mix;

    /* --- immutable initial condition (set once per cycle) + Woschni latch --- */
    double  m_ivc, T_ivc;   /* kg, K -- NEVER overwritten by the latch (C9) */
    double  p_ref_w, V_ref_w, T_ref_w, gamma_ref_w;  /* IVC latch for Woschni */
    double  x_r;            /* -, residual burned-gas fraction at IVC       */
    double  T_guess;        /* warm start for T(u)                          */

    /* --- state (m and U adjacent and 8-byte aligned) --- */
    double  m;              /* kg                                           */
    double  U;              /* J, sensible internal energy                  */
    double  m_fb;           /* kg, burned FUEL = eta m_f x_b (energy only)  */
    double  x_b;            /* -, Wiebe burn fraction                       */
    double  Y_b_frac;       /* -, burned GAS fraction x_r+(1-x_r)*eta*x_b   */

    /* --- derived, refreshed every call --- */
    double  T, p, V, dV, A_wall, w_vel, h_c;
    double  mdot_i, mdot_e, h_i, h_e, Qdot_w, Qdot_c;
    double  fmep;           /* Pa                                           */

    /* --- accumulators --- */
    double  W, Qw_int, Qc_int, H_in, H_out, m_in, m_out;
    double  p_max, T_max, p_min, T_min;
    double  theta;          /* rad                                          */
    double  omega;          /* rad/s                                        */
    unsigned int flags;
    int     guard_state;    /* 0 ok, 1 dt reduced, 2 rolled back, 3 clamped */

    /* --- extended valve & solver mode fields (8-byte aligned tail) --- */
    double  y_f_u;          /* fuel mass fraction in fresh charge           */
    double  L_i, L_e;       /* m, current intake/exhaust valve lifts        */
    double  th_ivo, th_ivc, th_evo, th_evc; /* rad                          */
    double  L_max_in, L_max_ex;             /* m                            */
    double  D_v_in, D_v_ex;                 /* m                            */
    double  Cd_in, Cd_ex;                   /* -                            */
    double  cos_beta_in, cos_beta_ex;       /* cos(seat angle)              */
    double  th_ivc_latch;   /* rad, angle to latch Woschni reference state  */
    double  const_gamma, const_cv; /* for calorically perfect T1a mode      */
    int     n_v_in, n_v_ex;
    int     valve_auto_lift;/* 1 = evaluate half-sine lift inside RHS       */
    int     const_gamma_mode;/* 1 = constant gamma/cv (T1a)                 */
    int     neg_ctrl_us_flux;/* 1 = T2c negative control (u_s instead of h_s)*/
    int     ivc_latched;    /* 1 once Woschni reference state latched       */
    int     is_stub_vol;    /* 1 = fixed volume dV/dth == 0 (T2c tank)      */
    int     _pad_tail;
    CombMultiWiebe multi_wiebe;     /* optional 1-4 term Wiebe (Phase 4A)   */
    int            use_multi_wiebe; /* 0 = legacy single/double, 1 = multi  */
    int            _pad_mw;
    /* Phase 4E: Part-level mechanical/fluid faults (0.0 = healthy) */
    double fault_ring_blowby_cda;
    double fault_valve_in_leak_cda;
    double fault_valve_ex_leak_cda;
    double fault_p_crankcase_pa;
} Cylinder0D;

/* Layout invariants (§5.7) */
CORE_STATIC_ASSERT(sizeof(Geo0D)      % sizeof(double) == 0, "Geo0D stride");
CORE_STATIC_ASSERT(sizeof(Cylinder0D) % sizeof(double) == 0, "Cylinder0D stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(Cylinder0D) == CORE_ALIGNOF(double), "Cylinder0D align");
CORE_STATIC_ASSERT(offsetof(Cylinder0D, U) - offsetof(Cylinder0D, m) == sizeof(double),
                   "m,U must be adjacent");
CORE_STATIC_ASSERT(offsetof(Cylinder0D, m) % sizeof(double) == 0, "m alignment");
CORE_STATIC_ASSERT(offsetof(Cylinder0D, U) % sizeof(double) == 0, "U alignment");

/* Telemetry frame: TELEM_STRIDE doubles per crank-angle sample (§5.7). */
#define TELEM_STRIDE 22
enum {
    TL_THETA = 0, TL_P, TL_T, TL_V, TL_M, TL_U, TL_XB, TL_YB, TL_MDOT_I, TL_MDOT_E,
    TL_HC, TL_QW, TL_QDOTC, TL_MB, TL_PMAX, TL_TMAX, TL_FMEP, TL_W, TL_QC_INT,
    TL_FLAGS, TL_GUARD, TL_DT
};

/* ============================================================================
 * Public API
 * ============================================================================ */

void core_geo0d_init(Geo0D *g, double B, double S, double l, double cr, int n_cyl);

/* Initialize standard SI or CRDI 0D cylinder configuration (§5.3, §8.4, §8.10). */
void core_cyl0d_init(Cylinder0D *c, double B, double S, double l, double cr,
                     int is_diesel, double rpm);

/* Configure fixed-volume stub geometry for T2c tank fill. */
void core_cyl0d_init_stub(Cylinder0D *c, double V_const, double p_i, double T_i,
                          double p_0, double T_0, double m_0,
                          double A_eff, double rpm);

/* Reset state (m, U) and cycle accumulators cleanly for bit-identical repeat runs (C9). */
void core_cyl0d_reset(Cylinder0D *c, double theta0, double p0, double T0, double m_override);

/* Kinematics & wetted area (§5.3.3). */
void core_cyl0d_kinematics(const Cylinder0D *c, double theta,
                           double *V_out, double *dV_out, double *A_wall_out);

/* Valve lift (half-sine, §5.3.4) and seat-throat-capped effective area (§4.6.4). */
double core_cyl0d_half_sine_lift(double theta, double th_open, double th_close, double L_max);
double core_cyl0d_valve_eff_area(int n_v, double D_v, double L_v, double cos_beta, double Cd);

/* Compressible orifice mass flow (§5.3.4). */
double core_cyl0d_orifice_mdot(double A_eff, double p_u, double T_u,
                               double p_d, double gamma, double R_mix);

/* Latch Woschni reference state at IVC into dedicated *_ref_w fields (C9). */
void core_cyl0d_latch_woschni_ivc(Cylinder0D *c);

/* Evaluate 0D first-law RHS (dm/dtheta, dU/dtheta) without mutating c. */
void core_cyl0d_rhs(const Cylinder0D *c, double theta, double m_val, double U_val,
                    double T_guess, double *dm_dth_out, double *dU_dth_out,
                    Cylinder0D *diag_out);

/* Advance Cylinder0D by fixed crank step dtheta [rad] via RK4 + C4 guard chain (§5.3.6). */
int core_cyl0d_step_rk4(Cylinder0D *c, double dtheta);

/* Pack 22-double telemetry frame (§5.7). */
void core_cyl0d_pack_telem(const Cylinder0D *c, double dt, double out[TELEM_STRIDE]);

#endif /* CORE_CYL0D_H */

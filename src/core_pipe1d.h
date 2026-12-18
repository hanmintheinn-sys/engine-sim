#ifndef CORE_PIPE1D_H
#define CORE_PIPE1D_H

#include "core_types.h"

/* ============================================================================
 * Storage, Indexing, and Constants (§1.3, §4.10)
 * ============================================================================ */

#define PIPE_MAX_CELLS         4096
#define PIPE_MIN_RUNNER_CELLS  4
#define PIPE_MAX_PIPES         16
#define GHOST           2
#define STRIDE_U        3       /* rho, rho*u, rho*E */

#define ARR_LEN (PIPE_MAX_CELLS + 2 * GHOST)

typedef enum {
    BC_RESERVOIR      = 0,
    BC_OUTLET         = 1,
    BC_WALL           = 2,
    BC_VALVE          = 3,
    BC_JUNCTION       = 4,
    BC_PIPE_END       = 5,
    BC_PERIODIC       = 6,  /* TEST_ONLY - P1b                    */
    BC_ACOUSTIC_DRIVE = 7   /* TEST_ONLY - P3b, prescribed p_b(t) */
} BcType;

typedef enum {
    LIMITER_FIRST_ORDER = 0,
    LIMITER_MINMOD      = 1,
    LIMITER_MC          = 2, /* Default (§4.3) */
    LIMITER_VANLEER     = 3,
    LIMITER_SUPERBEE    = 4
} LimiterType;

typedef struct {
    BcType  type;
    int     dir;                 /* +1 at lo end, -1 at hi end (C2)        */
    double  p0;                  /* Pa, reservoir total pressure           */
    double  T0;                  /* K,  reservoir total temperature        */
    double  p_amb;               /* Pa, outlet static pressure             */
    double  T_wall;              /* K                                      */
    double  T_amb;               /* K, ambient temp for outlet backflow C2 */
    double  drive_amp;           /* Pa, acoustic drive peak amplitude      */
    double  drive_freq;          /* Hz, acoustic drive frequency           */
    double  drive_ramp_periods;  /* raised-cosine ramp periods (>= 2.0)    */
    double  valve_mdot;          /* kg/s, signed inflow into pipe (+in)    */
    double  valve_h0;            /* J/kg, upwind stagnation enthalpy       */
    int     reflective;          /* 1 = pin p to interior (h0 exact)       */
    int     index;               /* junction / valve index                 */
} BcParams;

typedef struct {
    /* geometry -- immutable after init */
    double  L;          /* m                                        */
    double  D;          /* m                                        */
    double  A;          /* m^2                                      */
    double  dx;         /* m, uniform                               */
    double  roughness;  /* m                                        */
    int     n_cells;
    int     _pad0;

    /* gas & physics configuration */
    double  gamma;
    double  R_gas;
    double  T_wall;
    double  forced_f;   /* >= 0 overrides Darcy-Weisbach (P4a/P4b)  */
    double  k_gas;      /* W/(m*K), thermal conductivity            */
    int     limiter;    /* LimiterType                              */
    int     enable_friction;
    int     enable_wall_ht;
    int     enable_wall_override; /* 1 = §4.6.3 override (0 for P4b B7) */

    BcParams bc_lo;
    BcParams bc_hi;

    /* state -- contiguous, cell-major, 3 doubles per ARRAY cell.
     * Length is ARR_LEN, not PIPE_MAX_CELLS: the extra 2*GHOST slots hold the
     * stencil ghosts (§1.3). Physical cell i is array index i + GHOST. */
    double  U   [ARR_LEN * STRIDE_U];
    double  U0  [ARR_LEN * STRIDE_U];  /* stage / rollback copy        */
    double  U1  [ARR_LEN * STRIDE_U];  /* RK stage                     */
    double  f   [ARR_LEN];             /* friction factor, ghosts incl */
    double  h   [ARR_LEN];             /* wall htc                     */

    /* diagnostics */
    double  mass;
    double  energy;
    double  momentum;
    double  mdot_lo;
    double  mdot_hi;
    double  edot_lo;
    double  edot_hi;
    double  dt_last;
    unsigned int flags;
    int     guard_trips;

    /* cached constants (auto-refreshed if geometry/gas fields change) */
    double  cached_D;
    double  cached_roughness;
    double  cached_rough_term;
    double  cached_f_4000;
    double  cached_gamma;
    double  cached_r_crit;
} Pipe1D;

typedef struct {
    double  V;          /* m^3                                     */
    double  M;          /* kg                                      */
    double  E;          /* J, total internal energy                */
    double  p;          /* Pa                                      */
    double  T;          /* K                                       */
    double  gamma;      /* -                                       */
    double  R_gas;      /* J/(kg*K)                                */
    int     n_branches;
    unsigned int flags;
    int     branch_pipe[PIPE_MAX_PIPES];
    int     branch_sign[PIPE_MAX_PIPES];
    double  K_loss[PIPE_MAX_PIPES];
} Junction;

/* Accessor macros (§4.10) */
#define CELL(i)    ((i) + GHOST)                  /* physical -> array index */
#define GLO(p)     ( GHOST )                      /* first physical          */
#define GHI(p)     ( (p)->n_cells + GHOST - 1 )   /* last physical           */
#define RHO(U,i)   ((U)[STRIDE_U*(i) + 0])
#define RHOU(U,i)  ((U)[STRIDE_U*(i) + 1])
#define RHOE(U,i)  ((U)[STRIDE_U*(i) + 2])

/* Build-time layout & alignment invariants (C1, §4.10, §9) */
CORE_STATIC_ASSERT(sizeof(BcParams) % sizeof(double) == 0, "BcParams stride");
CORE_STATIC_ASSERT(sizeof(Pipe1D)   % sizeof(double) == 0, "Pipe1D stride");
CORE_STATIC_ASSERT(sizeof(Junction) % sizeof(double) == 0, "Junction stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(Pipe1D)   == CORE_ALIGNOF(double), "Pipe1D align");
CORE_STATIC_ASSERT(CORE_ALIGNOF(Junction) == CORE_ALIGNOF(double), "Junction align");

/* ============================================================================
 * Public API
 * ============================================================================ */

/* Initialize pipe geometry, defaults, and uniform initial state (enforces n_cells >= 8 per §4.9).
 * Returns 0 on ok, -1 on invalid config. */
int core_pipe1d_init(Pipe1D *p, double L, double D, int n_cells,
                     double p_init, double T_init, double u_init);

/* Initialize compact cylinder runner pipe geometry (allows n_cells >= PIPE_MIN_RUNNER_CELLS for
 * the GHOST=2 MUSCL stencil) and uniform initial gas state. Returns 0 on ok, -1 on invalid config. */
int core_pipe1d_init_runner(Pipe1D *p, double L, double D, int n_cells,
                            double p_init, double T_init, double u_init,
                            double gamma, double R_gas);

/* Conservative FVM remap to n_new uniform cells over same L (M10 adaptive
 * runners): U_new_j = sum_i (overlap_len_ij/dx_new) * U_old_i for each of
 * rho/rhou/rhoE, so mass/momentum/energy integrals are conserved exactly
 * (to round-off) and every new cell is a convex combination of old cells
 * (no new extrema/spike). Zero heap allocation (U1 scratch). Returns 0 ok, -1 invalid
 * (state untouched). Ghosts refreshed, totals recomputed. */
int core_pipe1d_remap_cells(Pipe1D *p, int n_new);

/* Compute primitive state (rho, u, p, T, a) for array cell g. */
void core_pipe1d_cell_prim(const Pipe1D *p, const double *U, int g,
                           double *rho, double *u, double *press,
                           double *T, double *a);

/* Set conservative state in physical cell i from (rho, u, p). */
void core_pipe1d_set_cell_prim(Pipe1D *p, int i, double rho, double u, double press);

/* Recompute integral diagnostics (mass, energy, momentum) over physical cells. */
void core_pipe1d_compute_totals(Pipe1D *p);

/* Dynamic viscosity via Sutherland's law (§4.7) and Darcy-Weisbach friction factor (§4.7, C3). */
double core_pipe1d_mu_air(double T);
double core_pipe1d_friction_factor(double rho, double u, double T, double D,
                                   double roughness, double *Re_out);

/* Compute stable time step min(dt_CFL, dt_src) (§3.2). */
double core_pipe1d_dt(const Pipe1D *p, double cfl);

/* Advance Pipe1D by dt using SSP-RK2 + HLLC + MUSCL + guards (§4.2-4.8, C4).
 * Returns 0 on success, -1 on unrecoverable NaN (SIM_ERR_NAN). */
int core_pipe1d_step(Pipe1D *p, double dt, double t_cur);

/* Refresh boundary ghost slots of p->U at t_cur and evaluate production face flux
 * F_out[3] = {F_rho, F_mom, F_E} at physical face face_idx in [0, p->n_cells]. */
void core_pipe1d_refresh_ghosts(Pipe1D *p, double t_cur);
void core_pipe1d_face_flux(const Pipe1D *p, int face_idx, double F_out[3]);

/* Quasi-steady compressible orifice mass flow (§4.6.4). */
double core_pipe1d_orifice_mdot(double CdA, double p_u, double T_u,
                                double p_d, double gamma, double R_gas);

/* Junction init & explicit mass/energy update (§4.6.5). */
int  core_junction_init(Junction *j, double V, double p_init, double T_init,
                        double gamma, double R_gas);
double core_junction_dt_limit(const Junction *j, const Pipe1D *pipes);
void core_junction_step(Junction *j, const Pipe1D *pipes, double dt);

#endif /* CORE_PIPE1D_H */

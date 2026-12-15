#ifndef CORE_BLOCK_HEAD_H
#define CORE_BLOCK_HEAD_H

#include <stdint.h>

/* ============================================================================
 * Engine Block & Cylinder Head Physics Foundation — Strict SI & Socket Links
 * (kg, m, m^2, m^3, K, W, W/K, J/(kg*K), Pa, N, N/m, m/s^2, s)
 * ============================================================================ */

typedef enum {
    MAT_CAST_IRON    = 0, /* Grey cast iron (high mass, low CTE, high warp T) */
    MAT_ALUMINUM_356 = 1, /* Cast A356-T6 aluminum (light, high k, high CTE)  */
    MAT_CGI_IRON     = 2, /* Compacted graphite iron (high stiffness/diesel)  */
    MAT_BILLET_6061  = 3  /* Billet 6061-T6 aluminum                          */
} MetalMaterial;

typedef struct {
    MetalMaterial mat;
    int32_t       _pad0;
    double        rho_kg_m3;     /* kg/m^3, density                           */
    double        cp_J_kgK;      /* J/(kg*K), specific heat capacity          */
    double        k_cond_W_mK;   /* W/(m*K), thermal conductivity             */
    double        cte_per_K;     /* 1/K, linear thermal expansion coeff       */
    double        E_young_pa;    /* Pa, Young's modulus                       */
    double        T_warp_K;      /* K, thermal warpage onset temperature      */
} MetalProps;

typedef struct {
    MetalProps block_mat;
    MetalProps head_mat;

    /* Editable geometry & mass */
    int32_t n_cyl;               /* number of cylinders (e.g. 4)              */
    int32_t mount_external;      /* 1 = external 6-DOF solver owns mounts     */
    double  bore_nom_m;          /* m, nominal cylinder bore at 293.15 K      */
    double  vol_block_metal_m3;  /* m^3, solid metal volume of engine block   */
    double  vol_head_metal_m3;   /* m^3, solid metal volume of cylinder head  */
    double  m_internals_kg;      /* kg, crank/rods/pistons/cams/accessories   */

    /* Thermal conductance & cooling jacket areas (SI) */
    double  UA_gasket_W_K;       /* W/K, head-to-block thermal conductance    */
    double  UA_cool_block_W_K;   /* W/K, block metal -> coolant jacket UA     */
    double  UA_cool_head_W_K;    /* W/K, head metal  -> coolant jacket UA     */
    double  UA_oil_block_W_K;    /* W/K, block metal -> oil sump UA           */
    double  UA_amb_block_W_K;    /* W/K, block outer surface -> ambient air   */
    double  UA_amb_head_W_K;     /* W/K, head/valve cover -> ambient air      */

    /* Head gasket & warpage limits */
    double  k_warp_m_per_Ks;     /* m/(K*s), plastic thermal warp rate        */
    double  warp_blow_thresh_m;  /* m, warpage threshold to blow gasket       */
    double  gasket_leak_max_m2;  /* m^2, blown gasket cross-leak area         */
    int32_t fault_gasket_blown;  /* 1 = force blown head gasket               */
    int32_t fault_mount_torn;    /* 1 = torn engine mount                     */

    /* Mount & structural vibration parameters */
    double  k_mount_Nm;          /* N/m, vertical engine mount stiffness      */
    double  c_mount_Nsm;         /* N*s/m, vertical engine mount damping      */
    double  m_struct_eff_kg;     /* kg, effective modal mass for knock mode   */
    double  k_struct_ref_Nm;     /* N/m, reference block structural stiffness */
    double  c_struct_Nsm;        /* N*s/m, structural modal damping           */

    /* Derived properties (computed by core_bh_validate) */
    double  m_block_kg;          /* kg, block metal mass                      */
    double  m_head_kg;           /* kg, cylinder head metal mass              */
    double  m_total_kg;          /* kg, total engine assembly mass            */
    double  C_block_J_K;         /* J/K, block thermal capacitance            */
    double  C_head_J_K;          /* J/K, head thermal capacitance             */
    double  k_struct_Nm;         /* N/m, material-scaled structural stiffness */
} BlockHeadCfg;

/* Decoupled Socket Link — Inputs from Combustion, Cooling, Oil & Crank */
typedef struct {
    double  Q_comb_head_W;       /* W, combustion + exhaust port heat to head */
    double  Q_fric_block_W;      /* W, piston/liner + bearing heat to block   */
    double  T_coolant_K;         /* K, coolant jacket temperature             */
    double  coolant_flow_frac;   /* -, [0, 1] normalized coolant flow (0=dry) */
    double  T_oil_K;             /* K, oil sump temperature                   */
    double  T_amb_K;             /* K, engine bay ambient temperature         */
    double  F_shaking_N;         /* N, low-freq reciprocating shaking force   */
    double  F_comb_impact_N;     /* N, high-freq combustion/knock impulse     */
} BlockHeadSocketIn;

/* Decoupled Socket Link — Outputs to Cooling, Oil, Cylinder & Knock Sensor */
typedef struct {
    double  T_block_K;           /* K, engine block metal temperature         */
    double  T_head_K;            /* K, cylinder head metal temperature        */
    double  Q_to_coolant_W;      /* W, total heat rejected to coolant socket  */
    double  Q_to_oil_W;          /* W, heat rejected to oil sump socket       */
    double  Q_to_ambient_W;      /* W, convection/radiation loss to bay air   */
    double  bore_hot_m;          /* m, thermally expanded cylinder bore       */
    double  d_bore_thermal_m;    /* m, bore expansion from 293.15 K           */
    double  head_warp_m;         /* m, accumulated cylinder head warpage      */
    double  gasket_leak_area_m2; /* m^2, combustion-to-coolant leak area      */
    double  y_mount_m;           /* m, block vertical mount displacement      */
    double  a_mount_ms2;         /* m/s^2, block rigid-body acceleration      */
    double  a_knock_sensor_ms2;  /* m/s^2, high-freq block knock accel        */
    int32_t gasket_blown_flag;   /* 1 if head gasket is compromised           */
    int32_t _pad0;
} BlockHeadSocketOut;

typedef struct {
    BlockHeadCfg       cfg;
    double             T_block_K;
    double             T_head_K;
    double             head_warp_m;
    double             y_mount_m;
    double             v_mount_ms;
    double             x_struct_m;
    double             v_struct_ms;
    BlockHeadSocketOut out;
} BlockHeadState;

void core_bh_metal_init(MetalProps *mp, MetalMaterial mat);
void core_bh_init(BlockHeadState *st, MetalMaterial block_mat,
                  MetalMaterial head_mat, double T_init_K);
int  core_bh_validate(BlockHeadCfg *c);
void core_bh_step(BlockHeadState *st, const BlockHeadSocketIn *in, double dt_s);

#endif /* CORE_BLOCK_HEAD_H */

#ifndef CORE_OIL_CIRCUIT_H
#define CORE_OIL_CIRCUIT_H

#include <stdint.h>

typedef enum {
    OP_DRV_CRANK_DIRECT = 0, /* 1:1 crank snout gerotor pump                */
    OP_DRV_CHAIN        = 1, /* Crank-to-pump chain drive (editable ratio)  */
    OP_DRV_GEAR         = 2, /* Gear drive from crank/balance shaft         */
    OP_DRV_CAM_SHAFT    = 3, /* 0.5:1 camshaft / distributor shaft drive    */
    OP_DRV_ELECTRIC     = 4  /* Electric oil pump (independent of crank)    */
} OilPumpDriveType;

typedef struct {
    /* Drive link configuration */
    OilPumpDriveType drive_type;
    int32_t          fault_drive_broken;     /* 1 = chain/gear/shaft sheared */
    double           drive_ratio;            /* -, omega_pump / omega_crank  */
    double           drive_eff;              /* -, mechanical drive eff      */
    double           elec_max_omega_rads;    /* rad/s, max speed if electric */

    /* Positive-displacement pump parameters (SI) */
    double           disp_m3_rev;            /* m^3/rev, pump displacement   */
    double           vol_eff;                /* -, nominal volumetric eff    */
    double           mech_eff;               /* -, pump mechanical eff       */
    double           slip_c_eq;              /* m^3, internal slip geometry  */
    double           fault_pickup_clog_frac; /* [0, 1] pickup screen clog    */

    /* Pressure relief valve */
    double           p_relief_crack_pa;      /* Pa, relief cracking pressure */
    double           k_relief;               /* (m^3/s)/Pa, relief slope     */
    int32_t          fault_relief_stuck_open;
    int32_t          fault_relief_stuck_closed;

    /* Oil filter & bypass valve */
    double           c_filter_clean;         /* m^3, clean media conductance */
    double           filter_clog_frac;       /* [0, 0.99] media clogging     */
    double           dp_bypass_crack_pa;     /* Pa, bypass valve crack dP    */
    double           k_bypass;               /* (m^3/s)/Pa, bypass slope     */

    /* Downstream engine gallery */
    double           gallery_c_eq;           /* m^3, bearing/jet conductance */
} OilCircuitCfg;

typedef struct {
    OilCircuitCfg cfg;
    /* Live SI state & outputs */
    double   omega_pump_rads;     /* rad/s, actual oil pump shaft speed      */
    double   Q_pump_m3s;          /* m^3/s, net pump discharge flow          */
    double   Q_relief_m3s;        /* m^3/s, bypassed relief valve flow       */
    double   Q_filter_media_m3s;  /* m^3/s, filtered oil flow                */
    double   Q_bypass_m3s;        /* m^3/s, unfiltered bypass flow           */
    double   Q_gallery_m3s;       /* m^3/s, total flow reaching main gallery */
    double   p_pump_pa;           /* Pa (gauge), pump outlet pressure        */
    double   dp_filter_pa;        /* Pa, pressure drop across oil filter     */
    double   p_gallery_pa;        /* Pa (gauge), main oil gallery pressure   */
    double   tau_crank_drag_Nm;   /* N*m, mechanical drag torque on crank    */
    double   P_pump_mech_W;       /* W, shaft power consumed by pump         */
    int32_t  relief_open;         /* 1 if relief valve is bypassing          */
    int32_t  bypass_open;         /* 1 if filter bypass valve is open        */
} OilCircuitState;

void core_oil_circuit_init(OilCircuitState *st, OilPumpDriveType drv);
void core_oil_circuit_step(OilCircuitState *st, double omega_crank_rads,
                           double elec_cmd_duty, double mu_Pa_s, double dt_s);

#endif /* CORE_OIL_CIRCUIT_H */

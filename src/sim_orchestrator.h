#ifndef SIM_ORCHESTRATOR_H
#define SIM_ORCHESTRATOR_H

#include "core_types.h"
#include "core_state_contract.h"
#include "core_pipe1d.h"
#include "core_thermo.h"
#include "core_comb.h"
#include "core_ht.h"
#include "core_cyl0d.h"
#include "core_turbo.h"
#include "core_valve_kin.h"
#include "core_kin.h"
#include "core_ecu.h"
#include "core_env_clock.h"
#include "core_trigger_wheel.h"
#include "core_flywheel_starter.h"
#include "core_pulley_damper.h"
#include "core_timing_drive.h"
#include "core_elec_power.h"
#include "core_elec_signal.h"
#include "core_ignition.h"
#include "core_fuel_delivery.h"
#include "core_combustion.h"
#include "core_intake_air.h"
#include "core_exhaust_turbo.h"
#include "core_piston_ring.h"
#include "core_pcv_ac.h"
#include "core_oil.h"
#include "core_oil_circuit.h"
#include "core_bearing.h"
#include "core_cooling.h"
#include "core_block_head.h"
#include "core_balance_mount.h"
#include "core_smoke_emissions.h"
#include "core_harness.h"
#include "core_ecu_foundation.h"
#include "core_ecu_control.h"
#include "sil_registry.h"
#include "sil_faults.h"
#include "core_engine_profile.h"

/* ============================================================================
 * Unified System Orchestrator & SimState (SPEC §7.5 - §7.6)
 * NOTE: SimState is ~6 MB (Pipe1D[16]); always declare statically in .bss
 *       or WASM linear memory, NEVER on the call stack.
 * ============================================================================ */

typedef enum {
    SIM_PHYS_FAST_MVEM     = 0,
    SIM_PHYS_COUPLED_0D_1D = 1
} SimPhysicsMode;

typedef struct {
    CrankConfig      crank_cfg;
    ValvetrainParams vt_params;
    CrankState       crank;
    Cylinder0D       cyl[KIN_MAX_CYL];
    Pipe1D           pipes[PIPE_MAX_PIPES];
    Junction         plenums[4];
    TurboState       turbo;
    EcuState         ecu;
    PoseFrame        pose[KIN_MAX_CYL];

    /* External controls & coupled manifold states */
    double           app_pedal;       /* [0, 1] accelerator pedal               */
    double           dyno_brake_Nm;   /* N*m, constant brake load               */
    double           dyno_visc;       /* N*m*s^2/rad^2, quadratic dyno load     */
    double           clt_true;        /* K, coolant temperature                 */
    double           v_batt_true;     /* V, battery voltage                     */
    double           p_man;           /* Pa, intake manifold pressure           */
    double           T_man;           /* K, intake manifold temperature         */
    double           p_exh;           /* Pa, exhaust manifold pressure          */
    double           T_exh;           /* K, exhaust manifold temperature        */
    double           p_boost_target;  /* Pa, closed-loop boost target           */
    double           afr_st;          /* -, synced stoichiometric AFR           */
    double           p_cyl_cur[KIN_MAX_CYL];
    double           cyl_m_res_burned[KIN_MAX_CYL]; /* kg, trapped residual burned mass */

    int              starter_on;
    int              n_pipes;
    int              n_plenums;
    int              physics_mode;
    uint32_t         flags;
    uint32_t         _pad0;

    /* Authoritative Neumaier host clock accumulator (C14) */
    double           t_wall;
    double           t_comp;
    double           t_sim;
    long long        n_steps;

    /* Phase 4B — SIL Physical Socket Bus & Default OEM Sensor Harness */
    SilBench         sil_bench;
    SilPartFaults    part_faults;
    int32_t          sock_crank;
    int32_t          sock_intake;
    int32_t          sock_coolant;
    int32_t          sock_rail;
    int32_t          sock_exhaust;
    int32_t          sock_ckp_v;
    int32_t          sock_cmp_v;
    int32_t          sock_map_v;
    int32_t          sock_clt_v;
    int32_t          sock_rail_v;
    int32_t          sock_o2_v;
    /* Phase 4C: Default SIL Actuator sockets */
    int32_t          sock_cmd_coil;
    int32_t          sock_cmd_inj;
    int32_t          sock_cmd_etc;
    int32_t          sock_act_coil;
    int32_t          sock_act_inj;
    int32_t          sock_act_inj_flow;
    int32_t          sock_act_etc_elec;
    int32_t          sock_act_etc_mech;
    int32_t          _pad_sil0;
} SimState;

CORE_STATIC_ASSERT(sizeof(SimState) % sizeof(double) == 0, "SimState stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(SimState) == CORE_ALIGNOF(double), "SimState align");

typedef struct {
    double (*now_ns)(void);
    double bucket_ns[4]; /* 0: 1D Pipe+Plenum, 1: 0D Cyl RK4, 2: Crank/VT/Pose, 3: ECU+Turbo+Sensors */
    double sub_setup_ns;
    double sub_valve_bc_ns;
    double sub_cfl_dt_ns;
    double sub_pipe_step_ns;
    double sub_junction_ns;
    long long n_steps;
    long long n_substeps;
    int detailed;
} SimProfile;

int  sim_init(SimState *sim, EngineLayout layout, EcuFuelMode mode, uint64_t seed);
void sim_reset(SimState *sim, uint64_t seed);
void sim_set_physics_mode(SimState *sim, SimPhysicsMode mode);
int  sim_step_fixed(SimState *sim, double dt_fixed);
int  sim_step_fixed_profiled(SimState *sim, double dt_fixed, SimProfile *prof);
int  sim_step_host_frame(SimState *sim, double frame_dt, double dt_fixed);
void sim_pack_trace16(const SimState *sim, double out[16]);

/* ============================================================================
 * Phase 5C — Full Closed-Loop System Integration (Zero-Malloc, Multi-Rate)
 * [MasterClock (50us / 1ms / 10ms)] drives:
 *   [EnvBoundary] -> [Virtual Engine Plant] <-> [Harness] <-> [Virtual ECU]
 * ============================================================================ */

typedef enum {
    CL_FAULT_RING_STUCK_CYL0     = 0,
    CL_FAULT_VALVE_LEAK_CYL0     = 1,
    CL_FAULT_ETC_LIMP            = 2,
    CL_FAULT_VAC_LEAK            = 3,
    CL_FAULT_WG_STUCK_CLOSED     = 4,
    CL_FAULT_WG_STUCK_OPEN       = 5,
    CL_FAULT_O2_OPEN             = 6,
    CL_FAULT_HEAD_GASKET_BLOWN   = 7,
    CL_FAULT_COOL_PUMP_BROKEN    = 8,
    CL_FAULT_COOL_THERMO_CLOSED  = 9,
    CL_FAULT_OIL_STARVE          = 10,
    CL_FAULT_FUEL_LP_DEAD        = 11,
    CL_FAULT_FUEL_FILTER_CLOG    = 12,
    CL_FAULT_IGN_OPEN_PRI_CYL0   = 13,
    CL_FAULT_PLUG_FOULED_CYL0    = 14,
    CL_FAULT_PCV_STUCK_OPEN      = 15,
    CL_FAULT_AC_SEIZED           = 16,
    CL_FAULT_TIMING_JUMPED_TEETH = 17,
    CL_FAULT_DPF_CLOGGED         = 18,
    CL_FAULT_TIMING_SNAPPED      = 19,
    CL_FAULT_PULLEY_DELAM        = 20,
    CL_FAULT_BAL_BELT_BROKEN     = 21,
    CL_FAULT_BAL_PHASE_180       = 22,
    CL_FAULT_MOUNT_TORN          = 23,
    CL_FAULT_AIR_FILTER_CLOG     = 24, /* value = clog fraction [0,0.99] */
    CL_FAULT_TURBO_SEAL_LEAK     = 25, /* oil past turbo shaft seal */
    CL_FAULT_DPF_REMOVED         = 26  /* DPF gutted/bypassed */
} SimClEngineFaultId;

/* Double-buffered Socket Snapshot (read from sock_cur, write to sock_next) */
typedef struct {
    EnvSocketOut        env_out;
    double              omega_crank;
    double              theta_crank;
    double              tau_timing_crank_Nm;
    double              tau_bal_drag_Nm;
    double              crank_F1_shaking_N;

    double              p_cyl_pa[KIN_MAX_CYL];
    double              T_cyl_K[KIN_MAX_CYL];
    double              v_piston_ms[KIN_MAX_CYL];
    double              F_rod_side_N[KIN_MAX_CYL];
    double              F_pin_load_N[KIN_MAX_CYL];
    double              omega_pin_rads[KIN_MAX_CYL];
    double              V_cyl_m3[KIN_MAX_CYL];
    double              dV_dt_m3s[KIN_MAX_CYL];
    double              A_int_eff_m2[KIN_MAX_CYL];
    double              A_exh_eff_m2[KIN_MAX_CYL];
    double              theta_720_deg[KIN_MAX_CYL];

    TriggerWheelOut     tw_ckp_out;
    TriggerWheelOut     tw_cmp_out;
    double              v_vr_ckp_V;
    double              v_hall_cmp_V;
    double              v_knock_piezo_V;
    int32_t             ckp_dig;
    int32_t             cmp_dig;

    double              v_bus_V;
    double              tau_starter_Nm;
    double              tau_alt_drag_Nm;
    double              I_gnd_return_A;

    IgnitionSocketOut   ign_out[KIN_MAX_CYL];
    double              inj_needle_open[KIN_MAX_CYL];
    double              inj_current_A[KIN_MAX_CYL];
    double              mdot_fuel_cmd_inst_kgs[KIN_MAX_CYL];
    CombSocketOut       comb_out[KIN_MAX_CYL];

    IntakeSocketOut     intake_out;
    FuelSocketOut       fuel_out;
    ExhaustSocketOut    exh_out;
    PistonRingSocketOut pr_out[KIN_MAX_CYL];
    PcvAcSocketOut      pcv_out;

    double              oil_T_K;
    double              oil_mu_Pa_s;
    double              oil_p_gallery_pa;
    double              oil_tau_drag_Nm;
    double              brg_tau_total_Nm;
    double              brg_P_loss_total_W;
    double              brg_Q_leak_total_m3s;

    double              cool_T_eng_K;
    double              cool_flow_frac;
    double              cool_tau_drag_Nm;
    double              cool_p_cap_gauge_pa;

    BlockHeadSocketOut  bh_out;
    SmokeSocketOut      smoke_out;
    HarnessSocketOut    harness_out;
    EcuSocketOut        ecu_fnd_out;
    EcuCtrlSocketOut    ecu_ctrl_out;

    int32_t             dwell_cmd[KIN_MAX_CYL];
    int32_t             inj_cmd[KIN_MAX_CYL];
    int32_t             ign_seq_state[KIN_MAX_CYL];
    int32_t             inj_seq_state[KIN_MAX_CYL];
    double              ign_dwell_time_s[KIN_MAX_CYL];
    double              inj_open_time_s[KIN_MAX_CYL];
    double              ecu_sync_omega_rads;
    double              ecu_sync_last_edge_t_s;
    double              ecu_cpu_time_s;
    int32_t             ecu_sync_tooth_idx;
    int32_t             knock_detected;

    double              exh_T_avg_K;
    double              exh_mdot_avg_kgs;
    double              fuel_mdot_avg_kgs;
    double              comb_lambda_avg;
    double              pr_mdot_blowby_sum_kgs;
    double              pr_Q_oil_burn_sum_m3s;
    double              pr_P_fric_sum_W;
    double              ecu_rpm_ring[38];
    double              ecu_rpm_sum;
    double              ecu_rpm_filt;
    int32_t             ecu_rpm_idx;
    int32_t             ecu_rpm_cnt;

    /* 1D HLLC Euler Runner Port Boundary & Collector Wave Telemetry */
    double              p_port_in_pa[KIN_MAX_CYL];
    double              T_port_in_K[KIN_MAX_CYL];
    double              p_port_ex_pa[KIN_MAX_CYL];
    double              T_port_ex_K[KIN_MAX_CYL];
    double              runner_in_dp_pa;
    double              runner_ex_dp_pa;
    double              exhaust_collector_wave_pa;
} SimClSocketBus;

typedef struct {
    double   time_s;
    uint64_t tick;
    double   rpm;
    double   ecu_rpm;
    double   map_pa;
    double   p_rail_pa;
    double   p_boost_pa;
    double   lambda;
    double   t_coolant_K;
    double   t_head_K;
    double   t_block_K;
    double   t_oil_K;
    double   p_oil_pa;
    double   opacity_pct;
    double   v_batt_V;
    double   etc_cmd;          /* ETC target fraction (compat name) */
    double   app_frac;         /* APP-decoded pedal fraction        */
    double   etc_duty;         /* signed H-bridge duty [-1,1]       */
    double   tps_frac;         /* actual butterfly fraction         */
    double   v_app1_V;
    double   v_app2_V;
    double   v_tps1_V;
    double   v_tps2_V;
    double   throt_angle_deg;
    double   wg_cmd;
    double   stft;
    double   ltft;
    int32_t  sync_mode;
    int32_t  dtc_count;
    int32_t  mil_on;
    int32_t  limp_home;
    int32_t  ac_engaged;
    uint32_t flags;
} SimClTelemetry;

typedef struct {
    /* Deterministic Master Clock & Environment */
    MasterClock           clk;
    ClockTickFlags        clk_flags;
    EnvBoundaryState      env;

    /* Kinematics & Rotating/Reciprocating Mechanical Plant */
    CrankConfig           crank_cfg;
    CrankEditableCfg      crank_edit;
    ValvetrainParams      vt_params;
    ValvetrainEditableCfg vt_edit;
    CrankState            crank;
    PoseFrame             pose[KIN_MAX_CYL];
    FlywheelCfg           flywheel;
    StarterMotorCfg       starter_cfg;
    StarterMotorOut       starter_out;
    PulleyDamperState     pulley;
    TimingDriveState      timing_drive;
    TriggerWheelCfg       tw_ckp;
    TriggerWheelCfg       tw_cmp;

    /* Electrical Power & Signal Conditioning */
    ElecPowerSystem       elec;
    VrCoilState           vr_ckp;
    SchmittState          schmitt_ckp;
    SchmittState          schmitt_cmp;
    NtcSensorState        ntc_clt;
    PiezoSensorState      piezo_knock;
    InjDriverState        inj_drv[KIN_MAX_CYL];
    IgnitionCoilState     ign_coil[KIN_MAX_CYL];

    /* Fluid, Combustion, Thermal & Emissions Plant */
    FuelDeliveryState     fuel;
    CombustionState       comb[KIN_MAX_CYL];
    IntakeAirState        intake;
    ExhaustTurboState     exh;
    Pipe1D                pipe_in[KIN_MAX_CYL];
    Pipe1D                pipe_ex[KIN_MAX_CYL];
    PistonRingState       piston_ring[KIN_MAX_CYL];
    PcvAcState            pcv_ac;
    OilSystemState        oil_sys;
    OilCircuitState       oil_circuit;
    BearingGeom           main_brg_geom;
    BearingGeom           rod_brg_geom;
    BearingResult         main_brg_res[KIN_MAX_CYL + 1];
    BearingResult         rod_brg_res[KIN_MAX_CYL];
    CoolingState          cooling;
    BlockHeadState        block_head;
    BalanceMountCfg       bal_mount_cfg;
    BalanceMountState     bal_mount;
    SmokeEmissionsState   smoke;

    /* Wire & Harness Layer + Virtual ECU */
    HarnessState          harness;
    EcuFoundationState    ecu_fnd;
    EcuCtrlState          ecu_ctrl;

    /* Double-buffered Socket Snapshots */
    SimClSocketBus        sock_cur;
    SimClSocketBus        sock_next;

    /* Driver & Testbench Controls */
    double                ctrl_pedal;
    double                ctrl_evap_purge_cmd;
    double                ctrl_dyno_torque_Nm;
    double                ctrl_dyno_omega_tgt_rads;
    double                ctrl_wind_head_ms;
    int32_t               ctrl_key_crank;
    int32_t               ctrl_key_run;
    int32_t               ctrl_ac_clutch_cmd;
    int32_t               ctrl_clutch_engaged;
    int32_t               ecu_kick_wdt;
    int32_t               _pad_ctrl0;

    /* Cross-tier Exact Mass/Energy Accumulators */
    double                acc_1ms_cyl_int_kg;
    double                acc_1ms_cyl_exh_kg;
    double                acc_1ms_cyl_exh_enthalpy;
    double                acc_1ms_fuel_inj_m3;
    double                acc_1ms_fuel_delivered_kg;
    double                acc_1ms_knock_impact_peak_N;
    double                acc_1ms_knock_peak_V;
    double                acc_10ms_comb_head_J;
    double                acc_10ms_comb_piston_J;
    double                acc_10ms_comb_liner_J;
    double                acc_10ms_fric_block_J;
    double                acc_10ms_oil_heat_J;
    double                acc_10ms_knock_impact_peak_N;
    double                acc_10ms_exh_kg;
    double                acc_10ms_exh_enthalpy;
    double                acc_10ms_fuel_kg;
    double                acc_10ms_gasket_heat_J;
    double                acc_10ms_hc_kg; /* unburned HC out, smoke socket */
    int32_t               fault_turbo_seal; /* M10 blue-smoke oil path */
    double                ign_pri_hold_s;
    double                inj_ckt_hold_s;
    double                inj_off_diag_s[16]; /* off-state overcurrent persistence */
    double                acc_1ms_ecu_rpm_sum;
    int32_t               acc_1ms_ecu_rpm_cnt;
    int32_t               enable_1d_euler;

    /* 1D Euler Multi-Rate Accumulators & Acoustic Wave Trackers */
    double                acc_1ms_runner_in_kg;
    double                acc_1ms_runner_ex_kg;
    double                acc_1ms_runner_ex_pos_kg;
    double                acc_1ms_runner_ex_mT;
    double                acc_10ms_runner_ex_kg;
    double                acc_10ms_runner_ex_pos_kg;
    double                acc_10ms_runner_ex_mT;
    double                exh_col_dc_pa;
    double                runner_win_in_min_pa;
    double                runner_win_in_max_pa;
    double                runner_win_ex_min_pa;
    double                runner_win_ex_max_pa;
    double                runner_prev_in_dp_pa;
    double                runner_prev_ex_dp_pa;
    double                p_cyl_win_start[KIN_MAX_CYL];
    double                T_cyl_win_start[KIN_MAX_CYL];
    double                V_cyl_win_start[KIN_MAX_CYL];
    double                p_port_in_1d_pa[KIN_MAX_CYL];
    double                p_port_ex_1d_pa[KIN_MAX_CYL];
    double                acc_1d_int_kg[KIN_MAX_CYL];
    double                acc_1d_exh_kg[KIN_MAX_CYL];
    int32_t               runner_win_cnt;
    int32_t               _pad_1d0;

    /* Configuration & Host Accumulator */
    EngineLayout          layout;
    EcuCtrlEngineType     eng_type;
    uint64_t              seed;
    double                T_init_K;
    double                host_t_wall;
    double                host_t_comp;
    uint32_t              flags;
    int32_t               initialized;

    /* Profile-Driven Parameters & Active Profile ABI (M2) */
    int32_t               vt_n_in_valves;
    int32_t               vt_n_ex_valves;
    double                vt_d_in_valve_m;
    double                vt_d_ex_valve_m;
    double                vt_valve_cd;
    double                intercooler_bypass;
    double                run_cfl_target;
    int32_t               run_max_substeps;
    int32_t               run_in_n_cells;
    int32_t               run_in_en_fric;
    int32_t               run_in_en_ht;
    int32_t               run_ex_n_cells;
    int32_t               run_ex_en_fric;
    int32_t               run_ex_en_ht;
    int32_t               _pad_run0;
    double                run_in_length_m;
    double                run_in_diam_m;
    double                run_in_roughness_m;
    double                run_in_wall_temp_K;
    double                run_ex_length_m;
    double                run_ex_diam_m;
    double                run_ex_roughness_m;
    double                run_ex_wall_temp_K;
    /* M10 adaptive runners: 1 while 8->6 reduced (n_cyl>=8, rpm hysteresis) */
    int32_t               run_adaptive_reduced;
    int32_t               _pad_adapt0;
    /* M10 X-tau PFI wall film (Aquino): per-cyl film mass + params.
     * Active only for SI port injection; bypassed for GDI/CI. */
    double                ww_x;
    double                ww_tau_s;
    double                m_film_kg[KIN_MAX_CYL];
    double                m_port_vap_kg[KIN_MAX_CYL];

    /* Layer 4 Knock Bandpass & Short-VBATT DC-Rail Guard */
    double                ecu_knock_dc_V;
    double                ecu_knock_rail_s;

    /* Layer 5 Canonical Snapshot & Event Contract State (DR-004) */
    uint64_t              tick_prev_u64;
    uint64_t              tick_curr_u64;
    double                t_prev_s;
    double                t_curr_s;
    PoseFrame             pose_prev[KIN_MAX_CYL];
    BalanceMountState     bm_prev;
    SimEventRing          events;
    uint8_t               evt_prev_dtc[ECU_DTC_MAX];
    int8_t                evt_prev_mil;
    int8_t                evt_prev_limp;
    int8_t                evt_prev_sync;
    int8_t                evt_prev_cfl_sat;
    int8_t                evt_prev_knock;
    int8_t                _pad_evt[1];

    int32_t               has_active_profile;
    int32_t               _pad_prof0;
    EngineProfilePOD      active_profile;

    /* Phase M8 Deterministic Checkpoints, Command Log & Replay Queue */
    SimCheckpointRing     checkpoints;
    SimCmdLogRing         cmd_log;
    SimReplayQueue        replay_queue;
} SimClosedLoop;

CORE_STATIC_ASSERT(sizeof(SimClSocketBus) % sizeof(double) == 0, "SimClSocketBus stride");
CORE_STATIC_ASSERT(sizeof(SimClTelemetry) % sizeof(double) == 0, "SimClTelemetry stride");
CORE_STATIC_ASSERT(sizeof(SimClosedLoop)  % sizeof(double) == 0, "SimClosedLoop stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(SimClosedLoop) == CORE_ALIGNOF(double), "SimClosedLoop align");

int  sim_cl_init(SimClosedLoop *cl, EngineLayout layout, EcuCtrlEngineType eng_type,
                 double T_init_K, uint64_t seed);
void sim_cl_reset(SimClosedLoop *cl, uint64_t seed);
int  sim_cl_apply_profile(SimClosedLoop *cl, const EngineProfilePOD *pod, uint64_t seed);
int  sim_cl_apply_profile_ex(SimClosedLoop *cl, const EngineProfilePOD *pod, uint64_t seed,
                             int32_t *out_err_field);
const EngineProfilePOD *sim_cl_get_profile(const SimClosedLoop *cl);
void sim_cl_set_1d_euler(SimClosedLoop *cl, int32_t enable);
int  sim_cl_step_tick(SimClosedLoop *cl);
int  sim_cl_step_duration(SimClosedLoop *cl, double duration_s);
int  sim_cl_step_host_frame(SimClosedLoop *cl, double frame_dt);
void sim_cl_set_controls(SimClosedLoop *cl, int key_run, int key_crank,
                         double pedal, int ac_clutch_cmd,
                         double dyno_torque_nm, int clutch_engaged);
void sim_cl_get_telemetry(const SimClosedLoop *cl, SimClTelemetry *out);

void sim_cl_set_harness_sens_fault(SimClosedLoop *cl, HarnessSensPin pin, WireFaultType fault);
void sim_cl_set_harness_act_fault(SimClosedLoop *cl, HarnessActPin pin, WireFaultType fault);
void sim_cl_set_harness_gnd_corroded(SimClosedLoop *cl, int32_t corroded);
void sim_cl_swap_harness_sens_pins(SimClosedLoop *cl, HarnessSensPin a, HarnessSensPin b);
void sim_cl_set_engine_fault(SimClosedLoop *cl, SimClEngineFaultId fault_id, double value);
void sim_cl_set_balancer_enabled(SimClosedLoop *cl, int32_t enabled);
void sim_cl_clear_dtcs(SimClosedLoop *cl);
uint32_t sim_cl_event_count(const SimClosedLoop *cl);
const SimEvent *sim_cl_event_get(const SimClosedLoop *cl, uint32_t idx);
void sim_cl_event_clear(SimClosedLoop *cl);

/* Phase M8 — Multi-Rate Divider, Canonical Digest, Checkpoints, Cmd Log & Replay */
int      sim_cl_set_1d_divider(SimClosedLoop *cl, uint32_t div_1d);
uint32_t sim_cl_get_1d_divider(const SimClosedLoop *cl);
void     sim_cl_set_smoke_demo(SimClosedLoop *cl, int32_t demo_id);
int      sim_cl_set_sil_sens_fault(SimClosedLoop *cl, int32_t sock_id, int32_t fault_flags);

void     sim_cl_compute_digest(const SimClosedLoop *cl, SimStateDigest *out);
void     sim_cl_digest_to_hex(const SimStateDigest *d, char out_hex[65]);

void     sim_cl_ckpt_set_interval(SimClosedLoop *cl, uint32_t interval_ticks);
uint32_t sim_cl_ckpt_get_interval(const SimClosedLoop *cl);
void     sim_cl_ckpt_capture_now(SimClosedLoop *cl, SimCheckpoint *out);
void     sim_cl_ckpt_clear(SimClosedLoop *cl);
uint32_t sim_cl_ckpt_count(const SimClosedLoop *cl);
uint32_t sim_cl_ckpt_copy_fifo(const SimClosedLoop *cl, SimCheckpoint *out, uint32_t max_out);

void     sim_cl_cmd_log_set_active(SimClosedLoop *cl, int32_t active);
int32_t  sim_cl_cmd_log_is_active(const SimClosedLoop *cl);
void     sim_cl_cmd_log_clear(SimClosedLoop *cl);
void     sim_cl_cmd_log_record(SimClosedLoop *cl, const uint8_t cmd_24B[SIM_CMD24_BYTES]);
uint32_t sim_cl_cmd_log_count(const SimClosedLoop *cl);
uint32_t sim_cl_cmd_log_copy_fifo(const SimClosedLoop *cl, SimReplayCmd *out, uint32_t max_out);

void     sim_cl_replay_clear(SimClosedLoop *cl);
int      sim_cl_replay_load(SimClosedLoop *cl, const SimReplayCmd *entries, uint32_t count);
int      sim_cl_replay_append(SimClosedLoop *cl, uint64_t tick_u64, const uint8_t cmd_24B[SIM_CMD24_BYTES]);
void     sim_cl_replay_set_armed(SimClosedLoop *cl, int32_t armed);
int32_t  sim_cl_replay_is_armed(const SimClosedLoop *cl);

int      sim_cl_apply_cmd24(SimClosedLoop *cl, const uint8_t cmd_24B[SIM_CMD24_BYTES], int32_t record_if_active);
int      sim_cl_step_ticks(SimClosedLoop *cl, uint32_t n_ticks);
int      sim_cl_step_to_tick(SimClosedLoop *cl, uint64_t target_tick);

#endif /* SIM_ORCHESTRATOR_H */

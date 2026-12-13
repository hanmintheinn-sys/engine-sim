#ifndef CORE_THERMO_H
#define CORE_THERMO_H

#include "core_types.h"

/* ============================================================================
 * NASA-7 Thermodynamic Tables & Constants (§5.2, §5.7)
 * ============================================================================ */

#define N_SPECIES  9
#define N_RANGE    2
#define N_COEF     7

typedef enum {
    SP_O2  = 0,
    SP_N2  = 1,
    SP_CO2 = 2,
    SP_H2O = 3,
    SP_CO  = 4,
    SP_H2  = 5,
    SP_OH  = 6,
    SP_O   = 7,
    SP_H   = 8
} Species;

typedef enum {
    FUEL_NONE   = 0,
    FUEL_IC8H18 = 1,  /* iso-octane, LHV = 44.4 MJ/kg, AFR_st = 15.13 */
    FUEL_NC7H16 = 2   /* n-heptane,  LHV = 44.6 MJ/kg, AFR_st = 15.17 */
} FuelKind;

/* core_thermo.c (.rodata) */
extern const double SPEC_A  [N_SPECIES][N_RANGE][N_COEF];
extern const double SPEC_W  [N_SPECIES];      /* kg/mol (N2 = 0.0280134) */
extern const double SPEC_TM [N_SPECIES];      /* range switch, K         */

#define RU   8.31446261815324                 /* J/(mol*K) -- pairs with kg/mol */
#define P0   101325.0                         /* Pa                             */
#define TREF 298.15                           /* K, sensible reference (§5.2.2) */

CORE_STATIC_ASSERT(N_SPECIES == 9, "thermo table width");

/* ============================================================================
 * Public API
 * ============================================================================ */

/* Runtime unit-consistency check: RU / SPEC_W[SP_N2] == 296.80 +- 0.1 (§5.7). */
int core_thermo_check_units(void);

/* Standard 21% O2 / 79% N2 mole-split air mass fractions (§5.2.3). */
void core_thermo_air_21_79(double Y_out[N_SPECIES]);

/* Fuel metadata [VERIFIED: §5.2.2]: LHV [J/kg], AFR_st [-], W_fuel [kg/mol]. */
void core_thermo_fuel_props(FuelKind fuel, double *LHV_out,
                            double *AFR_st_out, double *W_out);

/* Frozen complete combustion products (§5.2.5(a)) for hydrocarbon C_n H_m in 21/79 air. */
void core_thermo_frozen_products(FuelKind fuel, double phi, double Y_b_out[N_SPECIES]);

/* Per-species evaluators (mass basis, SI). */
double core_thermo_sp_cp(int sp, double T);
double core_thermo_sp_h0(int sp, double T);
double core_thermo_sp_s0(int sp, double T);
double core_thermo_sp_u_sens(int sp, double T);
double core_thermo_sp_h_sens(int sp, double T);

/* 9-species mixture properties (mass fractions Y[N_SPECIES]). */
double core_thermo_R(const double Y[N_SPECIES]);
double core_thermo_cp(const double Y[N_SPECIES], double T);
double core_thermo_cv(const double Y[N_SPECIES], double T);
double core_thermo_gamma(const double Y[N_SPECIES], double T);
double core_thermo_u_sens(const double Y[N_SPECIES], double T);

/* Carry-over C5: single shared accessor for static sensible enthalpy h_s = u_s + R_mix * T. */
double core_thermo_h_sens(const double Y[N_SPECIES], double T);

double core_thermo_s0(const double Y[N_SPECIES], double T);
double core_thermo_s(const double Y[N_SPECIES], double T, double p);

/* Fuel-vapor-blended fresh charge properties: (1 - y_f)*Y_air + y_f*fuel. */
double core_thermo_R_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f);
double core_thermo_cp_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T);
double core_thermo_cv_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T);
double core_thermo_u_sens_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T);
double core_thermo_h_sens_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T);
double core_thermo_s0_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T);
double core_thermo_s_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T, double p);

/* Reactant/product blend (Yb_frac = x_r + (1 - x_r)*eta_comb*x_b, §5.3.5 / C12). */
void core_thermo_blend_props(const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                             FuelKind fuel, double y_f, double Yb_frac, double T,
                             double *u_out, double *cv_out, double *R_out);

double core_thermo_h_sens_blend(const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                                FuelKind fuel, double y_f, double Yb_frac, double T);

/* Fixed 40-iteration cap Newton inversion T(u) on [200, 3500] K (§5.2.4, §5.8). */
double core_thermo_T_from_u(double u_target,
                            const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                            FuelKind fuel, double y_f, double Yb_frac,
                            double T_guess, unsigned int *flags);

/* Inverted T(u) plus consistent blended (u_sens, c_v, R_mix) at converged T. */
double core_thermo_T_from_u_props(double u_target,
                                  const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                                  FuelKind fuel, double y_f, double Yb_frac,
                                  double T_guess, unsigned int *flags,
                                  double *u_out, double *cv_out, double *R_out);

#endif /* CORE_THERMO_H */

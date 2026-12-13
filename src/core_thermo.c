#include "core_thermo.h"

/* ============================================================================
 * NASA-7 Species Coefficients (ROM .rodata)
 * Order: O2, N2, CO2, H2O, CO, H2, OH, O, H
 * Range 0: [200, 1000] K, Range 1: [1000, 6000] K
 * [VERIFIED: Cantera / NASA RP-1311 / GRI-Mech 3.0 NASA-7 coefficient sets]
 * ============================================================================ */

const double SPEC_A[N_SPECIES][N_RANGE][N_COEF] = {
    /* SP_O2 (TPIS89 / RUS 89) */
    {
        {  3.78245636e+00, -2.99673416e-03,  9.84730201e-06, -9.68129509e-09,  3.24372837e-12, -1.06394356e+03,  3.65767573e+00 },
        {  3.66096065e+00,  6.56365811e-04, -1.41149627e-07,  2.05797935e-11, -1.29913436e-15, -1.21597718e+03,  3.41536279e+00 }
    },
    /* SP_N2 (NASA RP-1311 / Cantera nasa_gas) */
    {
        {  3.53100528e+00, -1.23660988e-04, -5.02999433e-07,  2.43530612e-09, -1.40881235e-12, -1.04697628e+03,  2.96747038e+00 },
        {  2.95257637e+00,  1.39690040e-03, -4.92631603e-07,  7.86010195e-11, -4.60755204e-15, -9.23948688e+02,  5.87188762e+00 }
    },
    /* SP_CO2 (L 7/88 / NASA RP-1311) */
    {
        {  2.35677352e+00,  8.98459677e-03, -7.12356269e-06,  2.45919022e-09, -1.43699548e-13, -4.83719697e+04,  9.90105222e+00 },
        {  4.63659493e+00,  2.74131991e-03, -9.95828531e-07,  1.60373011e-10, -9.16103468e-15, -4.90249341e+04, -1.93534855e+00 }
    },
    /* SP_H2O (L 8/89 / NASA RP-1311) */
    {
        {  4.19864056e+00, -2.03643410e-03,  6.52040211e-06, -5.48797062e-09,  1.77197817e-12, -3.02937267e+04, -8.49032208e-01 },
        {  2.67703787e+00,  2.97318329e-03, -7.73769690e-07,  9.44336689e-11, -4.26900959e-15, -2.98858938e+04,  6.88255571e+00 }
    },
    /* SP_CO (TPIS79) */
    {
        {  3.57953347e+00, -6.10353680e-04,  1.01681433e-06,  9.07005884e-10, -9.04424499e-13, -1.43440860e+04,  3.50840928e+00 },
        {  2.71518561e+00,  2.06252743e-03, -9.98825771e-07,  2.30053008e-10, -2.03647716e-14, -1.41518724e+04,  7.81868772e+00 }
    },
    /* SP_H2 (TPIS78) */
    {
        {  2.34433112e+00,  7.98052075e-03, -1.94781510e-05,  2.01572094e-08, -7.37611761e-12, -9.17935173e+02,  6.83010238e-01 },
        {  3.33727920e+00, -4.94024731e-05,  4.99456778e-07, -1.79566394e-10,  2.00255376e-14, -9.50158922e+02, -3.20502331e+00 }
    },
    /* SP_OH (RUS 78) */
    {
        {  3.99201543e+00, -2.40131752e-03,  4.61793841e-06, -3.88113333e-09,  1.36411470e-12,  3.61508056e+03, -1.03925458e-01 },
        {  3.09288767e+00,  5.48429716e-04,  1.26505228e-07, -8.79461556e-11,  1.17412376e-14,  3.85865700e+03,  4.47669610e+00 }
    },
    /* SP_O (L 1/90) */
    {
        {  3.16826710e+00, -3.27931884e-03,  6.64306396e-06, -6.12806624e-09,  2.11265971e-12,  2.91222592e+04,  2.05193346e+00 },
        {  2.56942078e+00, -8.59741137e-05,  4.19484589e-08, -1.00177799e-11,  1.22833691e-15,  2.92175791e+04,  4.78433864e+00 }
    },
    /* SP_H (L 7/88) */
    {
        {  2.50000000e+00,  7.05332819e-13, -1.99591964e-15,  2.30081632e-18, -9.27732332e-22,  2.54736599e+04, -4.46682853e-01 },
        {  2.50000001e+00, -2.30842973e-11,  1.61561948e-14, -4.73515235e-18,  4.98197357e-22,  2.54736599e+04, -4.46682914e-01 }
    }
};

const double SPEC_W[N_SPECIES] = {
    0.0319988,  /* O2  [VERIFIED: IUPAC] */
    0.0280134,  /* N2  [VERIFIED: IUPAC] */
    0.0440095,  /* CO2 [VERIFIED: IUPAC] */
    0.01801528, /* H2O [VERIFIED: IUPAC] */
    0.0280101,  /* CO  [VERIFIED: IUPAC] */
    0.00201588, /* H2  [VERIFIED: IUPAC] */
    0.01700734, /* OH  [VERIFIED: IUPAC] */
    0.0159994,  /* O   [VERIFIED: IUPAC] */
    0.00100794  /* H   [VERIFIED: IUPAC] */
};

const double SPEC_TM[N_SPECIES] = {
    1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0
};

/* Fuel vapor NASA-7 tables [VERIFIED: Burcat Third Millennium Database] */
static const double FUEL_A[3][N_RANGE][N_COEF] = {
    /* FUEL_NONE */
    {
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
    },
    /* FUEL_IC8H18 (C8H18, isooctane, TRC 4/85) */
    {
        {  8.15741071e-01,  7.32647307e-02,  1.78301503e-05, -6.93592790e-08,  3.21630852e-11, -3.04774255e+04,  2.41511097e+01 },
        {  1.76160941e+01,  5.13323108e-02, -1.65307266e-05,  2.43232275e-09, -1.35572757e-13, -3.63461118e+04, -6.86446285e+01 }
    },
    /* FUEL_NC7H16 (C7H16, n-heptane, Burcat) */
    {
        {  1.11532484e+01, -9.49416433e-03,  1.95571181e-04, -2.49752520e-07,  9.84873213e-11, -2.67711735e+04, -1.59096110e+01 },
        {  1.85354704e+01,  3.91420468e-02, -1.38030268e-05,  2.22403874e-09, -1.33452580e-13, -3.19500783e+04, -7.01902840e+01 }
    }
};

static const double FUEL_W[3]      = { 0.0289647, 0.11422852, 0.10020404 };
static const double FUEL_R[3]      = { RU / 0.0289647, RU / 0.11422852, RU / 0.10020404 };
static const double FUEL_LHV[3]    = { 0.0,       44.4e6,     44.6e6     }; /* [VERIFIED: §5.2.2] */
static const double FUEL_AFR_ST[3] = { 15.0,      15.13,      15.17      }; /* [VERIFIED: §5.2.2] */
static const double FUEL_NC[3]     = { 0.0,       8.0,        7.0        };
static const double FUEL_NH[3]     = { 0.0,       18.0,       16.0       };

static const double SPEC_R[N_SPECIES] = {
    RU / 0.0319988,  /* O2  */
    RU / 0.0280134,  /* N2  */
    RU / 0.0440095,  /* CO2 */
    RU / 0.01801528, /* H2O */
    RU / 0.0280101,  /* CO  */
    RU / 0.00201588, /* H2  */
    RU / 0.01700734, /* OH  */
    RU / 0.0159994,  /* O   */
    RU / 0.00100794  /* H   */
};

/* ============================================================================
 * Internal NASA-7 Polynomial Evaluators
 * ============================================================================ */

static double nasa_cp_mass(const double a[N_RANGE][N_COEF], double tm, double W, double T)
{
    const double *c = (T <= tm) ? a[0] : a[1];
    double R = RU / W;
    double cp_R = c[0] + T * (c[1] + T * (c[2] + T * (c[3] + T * c[4])));
    return R * cp_R;
}

static double nasa_h0_mass(const double a[N_RANGE][N_COEF], double tm, double W, double T)
{
    const double *c = (T <= tm) ? a[0] : a[1];
    double R = RU / W;
    double h_RT = c[0]
                + T * (0.5 * c[1]
                + T * ((1.0 / 3.0) * c[2]
                + T * (0.25 * c[3]
                + T * (0.2 * c[4]))))
                + c[5] / T;
    return R * T * h_RT;
}

static double nasa_s0_mass(const double a[N_RANGE][N_COEF], double tm, double W, double T)
{
    const double *c = (T <= tm) ? a[0] : a[1];
    double R = RU / W;
    double s_R = c[0] * log(T)
               + T * (c[1]
               + T * (0.5 * c[2]
               + T * ((1.0 / 3.0) * c[3]
               + T * (0.25 * c[4]))))
               + c[6];
    return R * s_R;
}

static double nasa_u_sens_mass(const double a[N_RANGE][N_COEF], double tm, double W, double T)
{
    double R = RU / W;
    double u_T    = nasa_h0_mass(a, tm, W, T)    - R * T;
    double u_Tref = nasa_h0_mass(a, tm, W, TREF) - R * TREF;
    return u_T - u_Tref;
}

/* ============================================================================
 * Public API
 * ============================================================================ */

int core_thermo_check_units(void)
{
    double R_n2 = RU / SPEC_W[SP_N2];
    return (fabs(R_n2 - 296.80) < 0.1) ? 0 : -1;
}

void core_thermo_air_21_79(double Y_out[N_SPECIES])
{
    for (int s = 0; s < N_SPECIES; ++s) {
        Y_out[s] = 0.0;
    }
    double m_o2 = 0.21 * SPEC_W[SP_O2];
    double m_n2 = 0.79 * SPEC_W[SP_N2];
    double m_tot = m_o2 + m_n2;
    Y_out[SP_O2] = m_o2 / m_tot;
    Y_out[SP_N2] = m_n2 / m_tot;
}

void core_thermo_fuel_props(FuelKind fuel, double *LHV_out,
                            double *AFR_st_out, double *W_out)
{
    int idx = (fuel == FUEL_IC8H18 || fuel == FUEL_NC7H16) ? (int)fuel : 0;
    if (LHV_out)    *LHV_out    = FUEL_LHV[idx];
    if (AFR_st_out) *AFR_st_out = FUEL_AFR_ST[idx];
    if (W_out)      *W_out      = FUEL_W[idx];
}

void core_thermo_frozen_products(FuelKind fuel, double phi, double Y_b_out[N_SPECIES])
{
    for (int s = 0; s < N_SPECIES; ++s) {
        Y_b_out[s] = 0.0;
    }
    if (fuel == FUEL_NONE || phi <= 0.0) {
        core_thermo_air_21_79(Y_b_out);
        return;
    }

    int idx = (int)fuel;
    double b_C = FUEL_NC[idx];
    double b_H = FUEL_NH[idx];
    double n_O2_st = b_C + 0.25 * b_H;
    double n_O2_in = n_O2_st / phi;
    double n_N2_in = (79.0 / 21.0) * n_O2_in;
    double b_O = 2.0 * n_O2_in;
    double b_N = 2.0 * n_N2_in;

    /* §5.2.5(a) frozen complete combustion */
    double n_CO2 = core_min(b_C, core_max(0.0, 0.5 * (b_O - 0.5 * b_H)));
    double n_H2O = core_min(0.5 * b_H, core_max(0.0, b_O - 2.0 * n_CO2));
    double n_O2  = core_max(0.0, 0.5 * (b_O - 2.0 * n_CO2 - n_H2O));
    double n_CO  = core_max(0.0, b_C - n_CO2);
    double n_H2  = core_max(0.0, 0.5 * b_H - n_H2O);
    double n_N2  = 0.5 * b_N;

    double m_sp[N_SPECIES] = { 0.0 };
    m_sp[SP_O2]  = n_O2  * SPEC_W[SP_O2];
    m_sp[SP_N2]  = n_N2  * SPEC_W[SP_N2];
    m_sp[SP_CO2] = n_CO2 * SPEC_W[SP_CO2];
    m_sp[SP_H2O] = n_H2O * SPEC_W[SP_H2O];
    m_sp[SP_CO]  = n_CO  * SPEC_W[SP_CO];
    m_sp[SP_H2]  = n_H2  * SPEC_W[SP_H2];

    double m_tot = 0.0;
    for (int s = 0; s < N_SPECIES; ++s) {
        m_tot += m_sp[s];
    }
    if (m_tot > 0.0) {
        double inv = 1.0 / m_tot;
        for (int s = 0; s < N_SPECIES; ++s) {
            Y_b_out[s] = m_sp[s] * inv;
        }
    }
}

double core_thermo_sp_cp(int sp, double T)
{
    return nasa_cp_mass(SPEC_A[sp], SPEC_TM[sp], SPEC_W[sp], T);
}

double core_thermo_sp_h0(int sp, double T)
{
    return nasa_h0_mass(SPEC_A[sp], SPEC_TM[sp], SPEC_W[sp], T);
}

double core_thermo_sp_s0(int sp, double T)
{
    return nasa_s0_mass(SPEC_A[sp], SPEC_TM[sp], SPEC_W[sp], T);
}

double core_thermo_sp_u_sens(int sp, double T)
{
    return nasa_u_sens_mass(SPEC_A[sp], SPEC_TM[sp], SPEC_W[sp], T);
}

double core_thermo_sp_h_sens(int sp, double T)
{
    double R = RU / SPEC_W[sp];
    return nasa_u_sens_mass(SPEC_A[sp], SPEC_TM[sp], SPEC_W[sp], T) + R * T;
}

double core_thermo_R(const double Y[N_SPECIES])
{
    double R_mix = 0.0;
    for (int s = 0; s < N_SPECIES; ++s) {
        R_mix += Y[s] * (RU / SPEC_W[s]);
    }
    return R_mix;
}

double core_thermo_cp(const double Y[N_SPECIES], double T)
{
    double cp = 0.0;
    for (int s = 0; s < N_SPECIES; ++s) {
        if (Y[s] != 0.0) {
            cp += Y[s] * core_thermo_sp_cp(s, T);
        }
    }
    return cp;
}

double core_thermo_cv(const double Y[N_SPECIES], double T)
{
    return core_thermo_cp(Y, T) - core_thermo_R(Y);
}

double core_thermo_gamma(const double Y[N_SPECIES], double T)
{
    double cp = core_thermo_cp(Y, T);
    double R  = core_thermo_R(Y);
    double cv = cp - R;
    return cp / cv;
}

double core_thermo_u_sens(const double Y[N_SPECIES], double T)
{
    double u = 0.0;
    for (int s = 0; s < N_SPECIES; ++s) {
        if (Y[s] != 0.0) {
            u += Y[s] * core_thermo_sp_u_sens(s, T);
        }
    }
    return u;
}

double core_thermo_h_sens(const double Y[N_SPECIES], double T)
{
    return core_thermo_u_sens(Y, T) + core_thermo_R(Y) * T;
}

double core_thermo_s0(const double Y[N_SPECIES], double T)
{
    double s0 = 0.0;
    for (int s = 0; s < N_SPECIES; ++s) {
        if (Y[s] != 0.0) {
            s0 += Y[s] * core_thermo_sp_s0(s, T);
        }
    }
    return s0;
}

double core_thermo_s(const double Y[N_SPECIES], double T, double p)
{
    double R = core_thermo_R(Y);
    double pr = (p > CORE_P_MIN) ? (p / P0) : (CORE_P_MIN / P0);
    return core_thermo_s0(Y, T) - R * log(pr);
}

/* ============================================================================
 * Fuel-Vapor-Blended Charge Properties
 * ============================================================================ */

double core_thermo_R_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f)
{
    double R_air = core_thermo_R(Y_air);
    if (fuel == FUEL_NONE || y_f <= 0.0) {
        return R_air;
    }
    double R_f = RU / FUEL_W[(int)fuel];
    return (1.0 - y_f) * R_air + y_f * R_f;
}

double core_thermo_cp_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T)
{
    double cp_air = core_thermo_cp(Y_air, T);
    if (fuel == FUEL_NONE || y_f <= 0.0) {
        return cp_air;
    }
    double cp_f = nasa_cp_mass(FUEL_A[(int)fuel], 1000.0, FUEL_W[(int)fuel], T);
    return (1.0 - y_f) * cp_air + y_f * cp_f;
}

double core_thermo_cv_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T)
{
    return core_thermo_cp_charge(Y_air, fuel, y_f, T)
         - core_thermo_R_charge(Y_air, fuel, y_f);
}

double core_thermo_u_sens_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T)
{
    double u_air = core_thermo_u_sens(Y_air, T);
    if (fuel == FUEL_NONE || y_f <= 0.0) {
        return u_air;
    }
    double u_f = nasa_u_sens_mass(FUEL_A[(int)fuel], 1000.0, FUEL_W[(int)fuel], T);
    return (1.0 - y_f) * u_air + y_f * u_f;
}

double core_thermo_h_sens_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T)
{
    return core_thermo_u_sens_charge(Y_air, fuel, y_f, T)
         + core_thermo_R_charge(Y_air, fuel, y_f) * T;
}

double core_thermo_s0_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T)
{
    double s0_air = core_thermo_s0(Y_air, T);
    if (fuel == FUEL_NONE || y_f <= 0.0) {
        return s0_air;
    }
    double s0_f = nasa_s0_mass(FUEL_A[(int)fuel], 1000.0, FUEL_W[(int)fuel], T);
    return (1.0 - y_f) * s0_air + y_f * s0_f;
}

double core_thermo_s_charge(const double Y_air[N_SPECIES], FuelKind fuel, double y_f, double T, double p)
{
    double R = core_thermo_R_charge(Y_air, fuel, y_f);
    double pr = (p > CORE_P_MIN) ? (p / P0) : (CORE_P_MIN / P0);
    return core_thermo_s0_charge(Y_air, fuel, y_f, T) - R * log(pr);
}

static inline double nasa_h_mass_coef(const double *c, double T)
{
    return c[5] + T * (c[0] + T * (0.5 * c[1] + T * ((1.0 / 3.0) * c[2]
         + T * (0.25 * c[3] + T * (0.2 * c[4])))));
}

static void eval_mix_props(const double Y[N_SPECIES], double T,
                           double *u_out, double *cp_out, double *R_out)
{
    double R_mix = 0.0;
    double cp    = 0.0;
    double u_sum = 0.0;

    for (int s = 0; s < N_SPECIES; ++s) {
        double ys = Y[s];
        if (ys != 0.0) {
            const double *c  = (T <= SPEC_TM[s]) ? SPEC_A[s][0] : SPEC_A[s][1];
            const double *c0 = SPEC_A[s][0];
            double R_s  = RU / SPEC_W[s];
            double cp_R = c[0] + T * (c[1] + T * (c[2] + T * (c[3] + T * c[4])));
            double h_T  = nasa_h_mass_coef(c, T);
            double h_0  = nasa_h_mass_coef(c0, TREF);
            double u_s  = R_s * ((h_T - T) - (h_0 - TREF));
            R_mix += ys * R_s;
            cp    += ys * R_s * cp_R;
            u_sum += ys * u_s;
        }
    }
    *u_out  = u_sum;
    *cp_out = cp;
    *R_out  = R_mix;
}

void core_thermo_blend_props(const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                             FuelKind fuel, double y_f, double Yb_frac, double T,
                             double *u_out, double *cv_out, double *R_out)
{
    double yb = core_clamp(Yb_frac, 0.0, 1.0);
    double yu = 1.0 - yb;
    double R_u = 0.0, u_u = 0.0, cv_u = 0.0;
    double R_b = 0.0, u_b = 0.0, cv_b = 0.0;

    if (yu > 0.0) {
        double u_air = 0.0, cp_air = 0.0, R_air = 0.0;
        eval_mix_props(Y_u, T, &u_air, &cp_air, &R_air);
        if (fuel != FUEL_NONE && y_f > 0.0) {
            int fidx = (int)fuel;
            double R_f  = RU / FUEL_W[fidx];
            double u_f  = nasa_u_sens_mass(FUEL_A[fidx], 1000.0, FUEL_W[fidx], T);
            double cp_f = nasa_cp_mass(FUEL_A[fidx], 1000.0, FUEL_W[fidx], T);
            R_u  = (1.0 - y_f) * R_air + y_f * R_f;
            u_u  = (1.0 - y_f) * u_air + y_f * u_f;
            cv_u = ((1.0 - y_f) * cp_air + y_f * cp_f) - R_u;
        } else {
            R_u  = R_air;
            u_u  = u_air;
            cv_u = cp_air - R_air;
        }
    }

    if (yb > 0.0) {
        double cp_b = 0.0;
        eval_mix_props(Y_b, T, &u_b, &cp_b, &R_b);
        cv_b = cp_b - R_b;
    }

    if (u_out)  *u_out  = yu * u_u  + yb * u_b;
    if (cv_out) *cv_out = yu * cv_u + yb * cv_b;
    if (R_out)  *R_out  = yu * R_u  + yb * R_b;
}

double core_thermo_h_sens_blend(const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                                FuelKind fuel, double y_f, double Yb_frac, double T)
{
    double u_m, cv_m, R_m;
    core_thermo_blend_props(Y_u, Y_b, fuel, y_f, Yb_frac, T, &u_m, &cv_m, &R_m);
    (void)cv_m;
    return u_m + R_m * T;
}

/* ============================================================================
 * Deterministic T(u) Inversion with Early-Exit Convergence (§5.2.4, §5.8)
 * ============================================================================ */

static inline double thermo_T_from_u_impl(double u_target,
                                          const double Y_u[N_SPECIES],
                                          const double Y_b[N_SPECIES],
                                          FuelKind fuel, double y_f, double Yb_frac,
                                          double T_guess, unsigned int *flags,
                                          double *u_out, double *cv_out, double *R_out)
{
    double T = core_clamp(T_guess, CORE_T_MIN, CORE_T_MAX);
    double yb = core_clamp(Yb_frac, 0.0, 1.0);
    double yu = 1.0 - yb;
    double yf_eff = (fuel != FUEL_NONE && y_f > 0.0) ? y_f : 0.0;
    double w_air = yu * (1.0 - yf_eff);
    double w_fuel = yu * yf_eff;
    double c_lo[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    double c_hi[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    double R_mix = 0.0;

    for (int s = 0; s < N_SPECIES; ++s) {
        double w_s = 0.0;
        if (w_air > 0.0) {
            w_s += w_air * Y_u[s];
        }
        if (yb > 0.0) {
            w_s += yb * Y_b[s];
        }
        if (w_s != 0.0) {
            double wR = w_s * SPEC_R[s];
            R_mix += wR;
            for (int j = 0; j < 6; ++j) {
                c_lo[j] += wR * SPEC_A[s][0][j];
                c_hi[j] += wR * SPEC_A[s][1][j];
            }
        }
    }
    if (w_fuel > 0.0) {
        int fidx = (int)fuel;
        double wR = w_fuel * FUEL_R[fidx];
        R_mix += wR;
        for (int j = 0; j < 6; ++j) {
            c_lo[j] += wR * FUEL_A[fidx][0][j];
            c_hi[j] += wR * FUEL_A[fidx][1][j];
        }
    }

    const double u_tref = nasa_h_mass_coef(c_lo, TREF) - R_mix * TREF;

    for (int it = 0; it < 40; ++it) {
        const double *c = (T <= 1000.0) ? c_lo : c_hi;
        double cp_cur = c[0] + T * (c[1] + T * (c[2] + T * (c[3] + T * c[4])));
        double cv_cur = cp_cur - R_mix;
        double u_cur  = (nasa_h_mass_coef(c, T) - R_mix * T) - u_tref;
        if (fabs(cv_cur) < 1.0 || !isfinite(cv_cur) || !isfinite(u_cur)) {
            if (flags) {
                *flags |= STATE_THERMO_FAIL;
            }
            if (u_out)  *u_out  = u_cur;
            if (cv_out) *cv_out = cv_cur;
            if (R_out)  *R_out  = R_mix;
            return T;
        }
        double dT = -(u_cur - u_target) / cv_cur;
        double T_next = core_clamp(T + dT, CORE_T_MIN, CORE_T_MAX);
        if (T_next == T || fabs(dT) <= 1.0e-10 * core_max(T_next, 1.0)) {
            T = T_next;
            break;
        }
        T = T_next;
    }

    if (u_out || cv_out || ((T <= CORE_T_MIN || T >= CORE_T_MAX) && flags)) {
        const double *c = (T <= 1000.0) ? c_lo : c_hi;
        double u_fin = (nasa_h_mass_coef(c, T) - R_mix * T) - u_tref;
        if ((T <= CORE_T_MIN || T >= CORE_T_MAX) && flags && fabs(u_fin - u_target) > 1.0e-3) {
            *flags |= STATE_TEMP_CLAMP;
        }
        if (u_out)  *u_out = u_fin;
        if (cv_out) {
            double cp_fin = c[0] + T * (c[1] + T * (c[2] + T * (c[3] + T * c[4])));
            *cv_out = cp_fin - R_mix;
        }
    }
    if (R_out) {
        *R_out = R_mix;
    }

    return T;
}

double core_thermo_T_from_u(double u_target,
                            const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                            FuelKind fuel, double y_f, double Yb_frac,
                            double T_guess, unsigned int *flags)
{
    return thermo_T_from_u_impl(u_target, Y_u, Y_b, fuel, y_f, Yb_frac,
                                T_guess, flags, NULL, NULL, NULL);
}

double core_thermo_T_from_u_props(double u_target,
                                  const double Y_u[N_SPECIES], const double Y_b[N_SPECIES],
                                  FuelKind fuel, double y_f, double Yb_frac,
                                  double T_guess, unsigned int *flags,
                                  double *u_out, double *cv_out, double *R_out)
{
    return thermo_T_from_u_impl(u_target, Y_u, Y_b, fuel, y_f, Yb_frac,
                                T_guess, flags, u_out, cv_out, R_out);
}

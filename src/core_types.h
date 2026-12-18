#ifndef CORE_TYPES_H
#define CORE_TYPES_H

#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <float.h>

/* ============================================================================
 * C99 Static-Assert and Alignment Macros
 * ============================================================================ */

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define CORE_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#define CORE_ALIGNOF(type)            _Alignof(type)
#else
#define CORE_SA_CAT_(a, b) a##b
#define CORE_SA_CAT(a, b)  CORE_SA_CAT_(a, b)
#define CORE_STATIC_ASSERT(cond, msg) \
    extern void core_sa_check_(char (*)[(cond) ? 1 : -1])
#ifdef __GNUC__
#define CORE_ALIGNOF(type) __extension__ __alignof__(type)
#else
#define CORE_ALIGNOF(type) offsetof(struct { char c_; type x_; }, x_)
#endif
#endif

/* ============================================================================
 * Mathematical and Physical Constants (Strict SI, §1.1, §3.3, §5.2, §5.8)
 * ============================================================================ */

#define CORE_PI       3.14159265358979323846
#define CORE_TWO_PI   6.28318530717958647692
#define CORE_FOUR_PI  12.56637061435917295385

#define CORE_P_ATM      101325.0   /* Pa   [VERIFIED: ISO standard atmosphere] */
#define CORE_T_REF      298.15     /* K    [VERIFIED: NIST 25 degC reference] */
#define CORE_R_AIR      287.05     /* J/(kg*K) [VERIFIED: standard dry air] */
#define CORE_GAMMA_AIR  1.4        /* -    [VERIFIED: standard air, §3.1] */

/* Positivity and domain guard constants (§3.3 & §5.8) */
#define CORE_RHO_MIN    1.0e-6     /* kg/m^3 [ASSUMED: §3.3 density positivity] */
#define CORE_P_MIN      10.0       /* Pa     [ASSUMED: §3.3 vacuum floor] */
#define CORE_T_MIN      200.0      /* K      [ASSUMED: §3.3/§5.8 NASA-7 lower bound] */
#define CORE_T_MAX      3500.0     /* K      [ASSUMED: §5.8 NASA-7 upper bound] */
#define CORE_A_MIN      1.0        /* m/s    [ASSUMED: §3.3 sound speed floor] */
#define CORE_U_MAX      1000.0     /* m/s    [ASSUMED: §3.3 velocity magnitude cap] */
#define CORE_RE_MIN     1.0        /* -      [ASSUMED: §3.3 friction Re floor] */
#define CORE_M_CLAMP    1.0e-9     /* kg     [ASSUMED: §5.8 Gate 3 cyl mass floor] */
#define CORE_EPS_ZERO   1.0e-30    /* -      [ASSUMED: §3.2/§4.4 denominator guard] */

/* ============================================================================
 * Unified Warning / Error Bitmask Registry (SimFlags, Workstreams A-D, §7.5.2)
 * ============================================================================ */

typedef enum {
    SIM_WARN_NONE         = 0u,
    /* Workstreams A & B (bits 0..7) */
    STATE_CLAMPED         = (1u << 0),  /* 0x00000001u: §3.3 Gate 3 floor clamp */
    STATE_TEMP_CLAMP      = (1u << 1),  /* 0x00000002u: T clamped to [200, 3500] K */
    SIM_WARN_YB           = (1u << 2),  /* 0x00000004u: Y_b outside [0, 1] */
    SIM_WARN_NO_IGNITION  = (1u << 3),  /* 0x00000008u: ignition integral I_end < 1 */
    SIM_WARN_SMOKE_LIMIT  = (1u << 4),  /* 0x00000010u: phi > phi_smoke or rich limit */
    SIM_WARN_TURBO_SURGE  = (1u << 5),  /* 0x00000020u: compressor PR_req > PR_surge */
    SIM_WARN_JUNCTION_DRY = (1u << 6),  /* 0x00000040u: §4.6.5 junction fell to p_min */
    STATE_THERMO_FAIL     = (1u << 7),  /* 0x00000080u: |c_v| < 1 J/(kg*K) in T_from_u */
    /* Workstream C (bits 8..9) */
    SIM_WARN_VALVE_FLOAT  = (1u << 8),  /* 0x00000100u: follower contact <= 0 */
    SIM_WARN_PTV_CONTACT  = (1u << 9),  /* 0x00000200u: PTV clearance <= 0 */
    /* Workstream D (bits 10..16) */
    SIM_WARN_SYNC_LOSS    = (1u << 10), /* 0x00000400u: trigger wheel fault */
    SIM_WARN_SENSOR_FAULT = (1u << 11), /* 0x00000800u: electrical OOR / TPS mismatch */
    SIM_WARN_KNOCK        = (1u << 12), /* 0x00001000u: knock >= threshold */
    SIM_WARN_REV_LIMIT    = (1u << 13), /* 0x00002000u: rev limiter engaged */
    SIM_WARN_FUEL_CUT     = (1u << 14), /* 0x00004000u: zero-fuel cut active */
    SIM_WARN_ETC_FAULT    = (1u << 15), /* 0x00008000u: ETC limp fallback */
    SIM_WARN_SAFE_BOOT    = (1u << 16), /* 0x00010000u: ECU disabled / safe-boot */
    SIM_WARN_CFL_SAT      = (1u << 17), /* 0x00020000u: 1D CFL substep cap saturated */
    SIM_WARN_OVERBOOST    = (1u << 18), /* 0x00040000u: p_boost > p_overboost_pa */
    SIM_WARN_THERMAL      = (1u << 19), /* 0x00080000u: coolant overheat/boiling */
    /* Fatal errors (bits 24..25) */
    SIM_ERR_NAN           = (1u << 24), /* 0x01000000u: non-finite state abort */
    SIM_ERR_CONFIG        = (1u << 25)  /* 0x02000000u: invalid static config */
} SimFlags;

/* ============================================================================
 * Branch-Stable Numeric Helpers
 * ============================================================================ */

static inline double core_min(double a, double b)
{
    return (a < b) ? a : b;
}

static inline double core_max(double a, double b)
{
    return (a > b) ? a : b;
}

static inline double core_clamp(double x, double lo, double hi)
{
    double t = (x < lo) ? lo : x;
    return (t > hi) ? hi : t;
}

static inline int core_isfinite3(double a, double b, double c)
{
    return isfinite(a) && isfinite(b) && isfinite(c);
}

#endif /* CORE_TYPES_H */

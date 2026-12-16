#ifndef DETM_FP_ARCH_H
#define DETM_FP_ARCH_H

/* Match Emscripten WASM32 musl libm (no AArch64 FMA contraction paths) */
#undef __FP_FAST_FMA
#undef FP_FAST_FMA
#undef __FP_FAST_FMAF
#undef FP_FAST_FMAF

#ifndef hidden
#define hidden __attribute__((__visibility__("hidden")))
#endif

#ifndef weak_alias
#define weak_alias(old, new) extern __typeof(old) new __attribute__((__weak__, __alias__(#old)))
#endif

/* Avoid symbol clash with glibc <math.h> __MATHCALL_VEC internal __sin/__cos/__tan */
#define __sin  musl___sin
#define __cos  musl___cos
#define __tan  musl___tan
#define __sinl musl___sinl
#define __cosl musl___cosl
#define __tanl musl___tanl

#endif

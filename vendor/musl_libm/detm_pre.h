#ifndef DETM_PRE_H
#define DETM_PRE_H

#undef __FP_FAST_FMA
#undef __FP_FAST_FMAF

#ifndef hidden
#define hidden __attribute__((__visibility__("hidden")))
#endif

#ifndef weak_alias
#define weak_alias(old, new) extern __typeof(old) new __attribute__((__weak__, __alias__(#old)))
#endif

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* sdr_util.h: helper macros used by the esp_sdr driver (each defined only if IDF does not already provide it). */
#ifndef SDR_UTIL_H_
#define SDR_UTIL_H_

#include <stddef.h>
#include <stdint.h>

#ifndef BIT
#define BIT(n) (1UL << (n))
#endif
#ifndef GENMASK
#define GENMASK(h, l) ((~0UL << (l)) & (~0UL >> (8 * sizeof(unsigned long) - 1 - (h))))
#endif
#ifndef FIELD_GET
#define FIELD_GET(mask, value) (((value) & (mask)) / ((mask) & -(mask)))
#endif
#ifndef FIELD_PREP
#define FIELD_PREP(mask, value) (((value) * ((mask) & -(mask))) & (mask))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif
#ifndef MIN
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#endif
#ifndef ALWAYS_INLINE
#define ALWAYS_INLINE inline __attribute__((always_inline))
#endif

#endif /* SDR_UTIL_H_ */

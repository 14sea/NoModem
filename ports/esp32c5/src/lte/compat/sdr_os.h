/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* C5 port: NoModem's OS header is only needed for these. */
#ifndef NL_COMPAT_SDR_OS_H_
#define NL_COMPAT_SDR_OS_H_
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
#ifndef CLAMP
#define CLAMP(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#endif

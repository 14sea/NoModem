/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef CELL_SCAN_XTAL_ARG_H_
#define CELL_SCAN_XTAL_ARG_H_

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

/* Parse a strict signed decimal integer in [-max_abs, max_abs] (no whitespace or trailing characters). */
static inline bool xtal_parse_ppb(const char *s, int32_t max_abs, int32_t *out)
{
	if (!s || !out || max_abs < 0) return false;
	const char c0 = s[0];
	if (c0 != '+' && c0 != '-' && (c0 < '0' || c0 > '9')) return false;
	char *end = NULL;
	errno = 0;
	const long v = strtol(s, &end, 10);
	if (errno != 0 || end == s || *end != '\0' || v < -(long)max_abs || v > (long)max_abs)
		return false;
	*out = (int32_t)v;
	return true;
}

#endif

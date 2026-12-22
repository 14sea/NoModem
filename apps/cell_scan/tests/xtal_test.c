/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* From apps/cell_scan: cc -std=c11 -Wall -Wextra -Werror -Imain tests/xtal_test.c -o xtal_test && ./xtal_test */
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include "xtal_arg.h"

int main(void)
{
	enum { max_ppb = 50000 };
	int32_t v = 12345;

	assert(xtal_parse_ppb("0", max_ppb, &v) && v == 0);
	assert(xtal_parse_ppb("-0", max_ppb, &v) && v == 0);
	assert(xtal_parse_ppb("+9553", max_ppb, &v) && v == 9553);
	assert(xtal_parse_ppb("-21941", max_ppb, &v) && v == -21941);
	assert(xtal_parse_ppb("50000", max_ppb, &v) && v == 50000);
	assert(xtal_parse_ppb("-50000", max_ppb, &v) && v == -50000);

	v = 777;
	const char *bad[] = {
		NULL, "", " ", " 100", "100 ", "\t100", "+", "-", "abc", "100abc", "0x10",
		"50001", "-50001", "99999999999999999999", "-99999999999999999999",
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		assert(!xtal_parse_ppb(bad[i], max_ppb, &v));
		assert(v == 777);
	}
	assert(!xtal_parse_ppb("0", -1, &v));
	assert(!xtal_parse_ppb("0", INT32_MIN, &v));
	assert(!xtal_parse_ppb("0", max_ppb, NULL));

	puts("xtal_parse_ppb passed");
	return 0;
}

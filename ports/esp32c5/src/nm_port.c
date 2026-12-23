/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Memory for NoModem's cell search (pss.c, sss.c) on the C5: two SRAM areas that the heap does not have.
 *   A 0x40820000-0x40830000  the lower half of RF bank 1: captures write only the upper half (IQ_BUFFER)
 *   B 0x40850000-0x4085f000  the upper half of bank 2 (c5_capture.h). A two-bank capture writes its first 32 KiB, where
 *                            the search has scratch buffers (nm_x0, nm_x1)
 * pss.c is compiled with aligned_alloc and free renamed to the first two functions. Nothing is ever freed. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nm_port.h"

#define AREA_A_START 0x40820000u
#define AREA_A_END   0x40830000u
#define AREA_B_START 0x40850000u
#define AREA_B_END   0x4085f000u

static uintptr_t next_a = AREA_A_START, next_b = AREA_B_START;

static void *take(uintptr_t *next, uintptr_t end, size_t align, size_t size)
{
	const uintptr_t at = (*next + align - 1) & ~(uintptr_t)(align - 1);
	if (at + size > end) return NULL;
	*next = at + size;
	return (void *)at;
}

void *nm_aligned_alloc(size_t align, size_t size)
{
	return take(&next_a, AREA_A_END, align < 4 ? 4 : align, size);
}

void nm_free(void *p)
{
	(void)p;
}

void *nm_alloc_b(size_t align, size_t size)
{
	return take(&next_b, AREA_B_END, align < 4 ? 4 : align, size);
}

/* All of area A as one block for something else (the LTE decoder); its owners make their tables again after
 * nm_return_a(), in the same order, so every pointer into the area keeps its value. Nothing lent: nothing to do. */
static uintptr_t kept_a;
static bool lent_a;

void *nm_lend_a(size_t *size)
{
	if (!lent_a) kept_a = next_a;
	lent_a = true;
	*size = AREA_A_END - AREA_A_START;
	return (void *)AREA_A_START;
}

void nm_return_a(bool (*remake)(void), bool *ok)
{
	*ok = true;
	if (!lent_a) return;
	lent_a = false;
	next_a = AREA_A_START;
	*ok = remake();
	next_a = kept_a;
}

size_t nm_left_a(void) { return AREA_A_END - next_a; }
size_t nm_left_b(void) { return AREA_B_END - next_b; }

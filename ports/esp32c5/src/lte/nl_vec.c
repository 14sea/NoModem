/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* C5 port of NoModem's vecstub.c: the bump arena and the few vector functions the turbo decoder uses. The arena is
 * memory lent by nl_init() or, during the turbo decoder, nl_turbo_memory. */
#include <stdbool.h>

#include "srsran/phy/utils/vector.h"

#include "nl.h"

static struct pusch_workspace arena;

void pusch_arena_reset(void) { arena.used = 0; }
size_t pusch_arena_mark(void) { return arena.used; }
void pusch_arena_rewind(size_t mark) { arena.used = mark; }

struct pusch_workspace pusch_arena_exchange(struct pusch_workspace workspace)
{
	const struct pusch_workspace previous = arena;

	arena = workspace;
	return previous;
}

void *pusch_arena_alloc(uint32_t size)
{
	const size_t at = (arena.used + 15U) & ~(size_t)15U;

	if (arena.data == NULL || at > arena.capacity || size > arena.capacity - at) return NULL;
	arena.used = at + size;
	return arena.data + at;
}

uint16_t *srsran_vec_u16_malloc(uint32_t num) { return pusch_arena_alloc((uint32_t)sizeof(uint16_t) * num); }
int16_t *srsran_vec_i16_malloc(uint32_t num) { return pusch_arena_alloc((uint32_t)sizeof(int16_t) * num); }

void srsran_vec_sub_sss(const int16_t *x, const int16_t *y, int16_t *z, const uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) z[i] = (int16_t)(x[i] - y[i]);
}
void srsran_vec_sub_bbb(const int8_t *x, const int8_t *y, int8_t *z, const uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) z[i] = (int8_t)(x[i] - y[i]);
}
void srsran_vec_lut_sss(const short *x, const unsigned short *lut, short *y, const uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) y[lut[i]] = x[i];
}
void srsran_vec_lut_bbb(const int8_t *x, const unsigned short *lut, int8_t *y, const uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) y[lut[i]] = x[i];
}

int get_srsran_verbose_level(void) { return 0; }
bool is_handler_registered(void) { return true; }
void srsran_phy_log_print(int level, const char *fmt, ...) { (void)level; (void)fmt; }

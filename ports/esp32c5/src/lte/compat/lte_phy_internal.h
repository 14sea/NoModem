/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* C5 port: the memory arena of NoModem's lte_phy_internal.h (nl_vec.c); no uplink. */
#ifndef ESP_SDR_LTE_PHY_INTERNAL_H
#define ESP_SDR_LTE_PHY_INTERNAL_H
#include <complex.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef float complex cplxf;
struct pusch_workspace {
	uint8_t *data;
	size_t capacity, used;
};
struct pusch_workspace pusch_arena_exchange(struct pusch_workspace workspace);
void pusch_arena_reset(void);
void *pusch_arena_alloc(uint32_t bytes);
size_t pusch_arena_mark(void);
void pusch_arena_rewind(size_t mark);
#endif

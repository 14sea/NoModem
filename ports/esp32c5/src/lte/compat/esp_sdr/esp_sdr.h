/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* C5 port: the little of NoModem's radio API its LTE decoder uses: the span of raw capture words. The cell's fixed
 * values are placeholders (this build reads any cell); nothing here can transmit. */
#ifndef NL_COMPAT_ESP_SDR_H_
#define NL_COMPAT_ESP_SDR_H_
#include <stddef.h>
#include <stdint.h>

#ifndef CONFIG_LTE_PHY_ANY_CELL
#define CONFIG_LTE_PHY_ANY_CELL 1
#endif
#define CONFIG_LTE20_CELL_DL_MHZ 0
#define CONFIG_LTE20_CELL_UL_MHZ 7
#define CONFIG_LTE20_CELL_PCI 0
#define CONFIG_LTE20_CELL_PRACH_RB 0
#define CONFIG_LTE20_CELL_NRB_CQI 0
#define CONFIG_LTE20_CELL_N1_PUCCH_AN 0
#define CONFIG_LTE20_CELL_DELTA_SHIFT 1

/* A capture as up to three runs of words (the C5: RF bank 1, then bank 2). */
struct esp_sdr_rx_span {
	struct {
		const uint32_t *words;
		uint32_t count;
	} seg[3];
	unsigned int segs;
	uint32_t count;
};
/* The C5's raw word: I in bits 19:10, Q in bits 9:0 (as the S3's). */
static inline int16_t esp_sdr_rx_i(uint32_t w) { return (int16_t)((int32_t)(w << 12) >> 22); }
static inline int16_t esp_sdr_rx_q(uint32_t w) { return (int16_t)((int32_t)(w << 22) >> 22); }
#endif

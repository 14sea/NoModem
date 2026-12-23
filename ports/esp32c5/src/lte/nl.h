/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* MIB and SIB1 of an LTE FDD cell from one-subframe captures of the C5 at 20 MS/s (receive only). The control channel,
 * PDSCH and turbo decoder are NoModem's (up/, copied by build.sh); the front end, the timing and the MIB are nl_front.c
 * and nl_mib.c. */
#ifndef NL_H_
#define NL_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_sdr/esp_sdr.h"
#include "lte_phy_internal.h"

#define NL_RATE_HZ 20000000
#define NL_SF_WORDS 20000     /* one subframe */
/* Work memory, 16-byte aligned: FFT buffers, tables, soft bits, REG tables, arena. */
#define NL_WORK_BYTES 65536u

int nl_init(void *work, size_t bytes);
/* Memory for the turbo decoder (it may hold the capture: the words are done with by then). 46 bytes a bit + 12 KB. */
extern struct pusch_workspace nl_turbo_memory;

/* The carrier offset (cell minus LO, Hz) that the front end takes out of every sample. */
void nl_set_cfo(float hz);

struct nl_mib {
	int nprb, ports, phich_res, sfn;
	bool phich_ext;
	int agree;            /* 0..100: how well the re-encoded word fits the soft bits */
};
/* Better start of a subframe from the CRS of its symbol 0 (port 0): the delay from the pilots' phase slope, in input
 * samples (to be added to start; right within about +-5 us); coherence 0..1 (noise: about 1 / sqrt(2 nprb)). nprb:
 * pilots to use around the carrier, 0: the width where they stand out most. *cfo_hz (may be NULL): the carrier offset
 * left after nl_set_cfo(), from the same pilots half a subframe later (within +-1 kHz). */
float nl_crs_delay(const struct esp_sdr_rx_span *span, int start, unsigned sf, int pci, int nprb, float *coherence,
		   float *cfo_hz);
/* Subframe 0 at input sample start: 0 and *mib, or -EBADMSG / -ENODATA. */
int nl_mib_decode(const struct esp_sdr_rx_span *span, int start, int pci, struct nl_mib *mib);

/* What a SIB1 reading got to. */
struct nl_block {
	int control;          /* lte20_control(): 0, or -EIO (no CFI), -ENODATA, ... */
	int cfi, mcs, nprb, tbs, rv;
	bool dci;             /* a DCI 1A for the SI-RNTI */
	float snr_db, pcfich;
};
/* The control channel's tables for a cell (2 or 4 antenna ports, any width), before the first nl_sib1_read(): 0,
 * -ENOTSUP (one port), -ENOMEM. Overwrites nl_turbo_memory. */
int nl_cell_set(int pci, const struct nl_mib *mib);
/* The block for the SI-RNTI in subframe 5 (SIB1 in even frames) at input sample start: its length with the bytes in
 * out, or -ENOMSG (no DCI), -EBADMSG (CRC), -ENODATA, ... Overwrites nl_turbo_memory once the words are read. */
int nl_sib1_read(const struct esp_sdr_rx_span *span, int start, uint8_t *out, size_t cap, struct nl_block *info);

struct sib1_info {
	int nplmn, band;
	struct {
		int mcc, mnc, mnc_digits;
	} plmn[6];
	unsigned tac, cell_id;
	bool barred, tdd;
};
int sib1_cell(const uint8_t *b, int size, struct sib1_info *out);
#endif

/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The MIB and SIB1. The MIB (PBCH, 36.211 6.6, 36.212 5.3.1) from subframe 0 of one frame, with the front end of
 * nl_front.c and the tail-biting decoder of NoModem's lte20_pdcch.c, which is compiled here (it has static helpers). */
#include <complex.h>
#include <stdint.h>

#include "lte20_pdcch.c"
#include "nl.h"

_Static_assert(2 * L20_NCRS_MAX * sizeof(cf) <= L20_PDCCH_BITS, "nl_crs_delay's two symbols of pilots");

/* One of the 6 central PRBs' 72 subcarriers (0..71) on the grid. */
static inline int centre_sc(int k) { return L20_NSC / 2 - 36 + k; }

/* The channel at central subcarrier k from the 12 pilots there. */
static cf centre_h(const cf *h, int first, int k)
{
	const int d = k - first;
	const int m = d <= 0 ? 0 : MIN(d / 6, 10);
	const float f = d <= 0 ? 0.0f : MIN((float)(d - 6 * m) / 6.0f, 1.0f);

	return h[m] + (h[m + 1] - h[m]) * f;
}

int nl_mib_decode(const struct esp_sdr_rx_span *span, int start, int pci, struct nl_mib *mib)
{
	static const uint8_t nprb_of[8] = {6, 15, 25, 50, 75, 100, 0, 0};
	static const uint16_t mask_of[3] = {0x5555, 0xffff, 0x0000}; /* 4, 2, 1 ports */
	cf h[4][12], *all = (cf *)l20.soft; /* the soft bits' memory: free here */
	float soft[480];
	uint8_t order[120], frames[1920 / 8];
	int first[4];

	l20_pci = pci;
	l20_nprb = LTE20_NPRB;
	l20_bins();
	const int shift = l20_shift(span, start);

	/* Slot 1's symbols 0 and 1 for the pilots (2, 3 below, one at a time). */
	for (int l = 0; l < 2; l++) {
		if (!l20_resample(span, start, 7 + l, shift, l20.fft[l])) return -ENODATA;
		l20_fft_start(l20.fft[l]);
	}
	for (unsigned port = 0; port < 4; port++) {
		l20_crs(l20.fft[port / 2], 1, port / 2, port, all, &first[port]);
		const cf *c = all + L20_NCRS / 2 - 6;

		/* Smoothed over three pilots, not across DC (one bin more there). */
		for (int m = 0; m < 12; m++) {
			cf sum = c[m];
			int n = 1;

			if (m != 0 && m != 6) sum += c[m - 1], n++;
			if (m != 11 && m != 5) sum += c[m + 1], n++;
			h[port][m] = sum * (1.0f / (float)n);
		}
	}
	/* Frame number bits 1:0 = which quarter of the 1920-bit scrambling sequence this frame has. */
	memset(frames, 0, sizeof(frames));
	srsran_sequence_apply_packed(frames, frames, 1920, (uint32_t)pci);
	rate_order(40, order);
	/* All four symbols' REs of the 72 subcarriers, once; the port hypotheses share them. */
	static const uint8_t ports_of[3] = {4, 2, 1};
	int16_t (*re)[2] = (int16_t (*)[2])(all + 24); /* 240 REs behind the pilots' scratch */
	uint8_t sc[240];
	int n = 0;

	for (int l = 0; l < 4; l++) {
		const int16_t *buf = l20.fft[MIN(l, 2)];

		if (l >= 2) {
			if (!l20_resample(span, start, 7 + l, shift, l20.fft[2])) return -ENODATA;
			l20_fft_start(l20.fft[2]);
		}
		for (int k = 0; k < 72; k++) {
			if (l < 2 && centre_sc(k) % 3 == L20_VSHIFT % 3) continue; /* the pilots of 4 ports, always left out */
			const int16_t *q = buf + 2 * l20.bin[centre_sc(k)];

			re[n][0] = q[0];
			re[n][1] = q[1];
			sc[n++] = (uint8_t)k;
		}
	}
	for (int hyp = 0; hyp < 3; hyp++) {
		const int ports = ports_of[hyp];
		float mean = 0;

		for (int i = 0; i < 240; i += 2) {
			const cf a = (float)re[i][0] + (float)re[i][1] * I, b = (float)re[i + 1][0] + (float)re[i + 1][1] * I;

			if (ports == 1) {
				const cf x = conjf(centre_h(h[0], first[0], sc[i])) * a, y = conjf(centre_h(h[0], first[0], sc[i + 1])) * b;

				soft[2 * i] = crealf(x), soft[2 * i + 1] = cimagf(x);
				soft[2 * i + 2] = crealf(y), soft[2 * i + 3] = cimagf(y);
				continue;
			}
			/* 4 ports (SFBC-FSTD): pairs on ports 0/2 and 1/3 in turn. */
			const int p0 = ports == 4 ? (i / 2) % 2 : 0, p1 = ports == 4 ? 2 + (i / 2) % 2 : 1;

			l20_sfbc(a, b, centre_h(h[p0], first[p0], sc[i]), centre_h(h[p1], first[p1], sc[i]),
				 centre_h(h[p0], first[p0], sc[i + 1]), centre_h(h[p1], first[p1], sc[i + 1]), soft + 2 * i);
		}
		for (int i = 0; i < 480; i++) mean += fabsf(soft[i]);
		mean /= 480.0f;
		if (!(mean > 0.0f)) continue;
		for (int part = 0; part < 4; part++) {
			int16_t acc[120] = {0};
			uint8_t bits[40], coded[120];
			int32_t agree = 0, total = 0;

			for (int i = 0; i < 480; i++) {
				const int at = 480 * part + i, v = (int)CLAMP(soft[i] * (20.0f / mean), -60.0f, 60.0f);

				acc[order[i % 120]] = (int16_t)(acc[order[i % 120]] + ((frames[at >> 3] >> (7 - (at & 7))) & 1 ? -v : v));
			}
			viterbi(acc, 40, bits, l20.trace);
			if ((crc16(bits, 24) ^ field(bits + 24, 16)) != mask_of[hyp]) continue;
			tbcc_encode(bits, 40, coded);
			for (int i = 0; i < 120; i++) {
				agree += coded[i] ? -acc[i] : acc[i];
				total += abs(acc[i]);
			}
			const int nprb = nprb_of[field(bits, 3)];

			if (total == 0 || agree * 10 < total * 6 || nprb == 0) continue;
			*mib = (struct nl_mib){.nprb = nprb, .ports = ports, .phich_ext = bits[3] != 0, .phich_res = (int)field(bits + 4, 2),
					       .sfn = (int)(field(bits + 6, 8) << 2) + part, .agree = (int)(100 * agree / total)};
			return 0;
		}
	}
	return -EBADMSG;
}

/* Scratch for up/cell_regs.c (built with malloc, calloc and free renamed): the turbo memory, free between captures. */
static size_t scratch_used;

void *nl_malloc(size_t n)
{
	const size_t at = scratch_used;

	n = (n + 15U) & ~(size_t)15U;
	if (nl_turbo_memory.data == NULL || n > nl_turbo_memory.capacity - at) return NULL;
	scratch_used = at + n;
	return nl_turbo_memory.data + at;
}

void *nl_calloc(size_t n, size_t size)
{
	void *p = nl_malloc(n * size);

	return p != NULL ? memset(p, 0, n * size) : NULL;
}

void nl_free(void *p)
{
	(void)p;
	scratch_used = 0;
}

int nl_cell_set(int pci, const struct nl_mib *mib)
{
	if (mib->ports != 2 && mib->ports != 4) return -ENOTSUP;
	return lte20_cell_set(pci, mib->ports, mib->phich_res, mib->phich_ext, mib->nprb);
}

int nl_sib1_read(const struct esp_sdr_rx_span *span, int start, uint8_t *out, size_t cap, struct nl_block *info)
{
	const struct lte20_request req = {.rnti = 0xffff, .want = LTE20_WANT_DL};
	struct lte20_control c;
	const int ret = lte20_control(span, start, 5, &req, &c);

	*info = (struct nl_block){.control = ret, .cfi = c.cfi, .dci = c.dl_found, .snr_db = c.snr_db,
				  .pcfich = c.pcfich_quality, .mcs = c.dl.mcs, .nprb = c.dl.nprb, .tbs = c.dl.tbs, .rv = c.dl.rv};
	if (ret != 0) return ret;
	if (!c.dl_found) return -ENOMSG;
	return lte20_pdsch(span, start, 5, &c, &c.dl, out, cap);
}

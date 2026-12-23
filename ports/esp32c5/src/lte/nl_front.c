/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The C5's front end for NoModem's 20 MHz LTE decoder (up/lte20_pdcch.c, up/lte20_pdsch.c), after its lte20_front.c:
 * from raw 20 MS/s capture words to OFDM symbols: carrier offset out, resampled to 30.72 MS/s (192/125, 6 taps),
 * 2048-point int16 FFT (bit-reversed: l20.bin maps subcarriers), CRS estimates; and C versions of the S3's vector
 * kernels. No FPU, one core: the FFT and the Viterbi are integer, the per-pilot work is soft float. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "sdr_os.h"

#include "srsran/phy/common/sequence.h"

#include "lte20_priv.h"
#include "nl.h"
#include "nl_taps.h"

struct l20_mem l20;
struct l20_control_state l20_cs;
float l20_cfo_hz; /* what is left after nl_cfo: 0 */
int l20_pci, l20_ports = 2;
int l20_nprb = LTE20_NPRB;
struct pusch_workspace nl_turbo_memory;

static float nl_cfo;
static uint8_t *work_next, *work_end;

void nl_set_cfo(float hz) { nl_cfo = hz; }

static unsigned rev_bits(unsigned v, unsigned bits)
{
	unsigned r = 0;

	for (unsigned i = 0; i < bits; i++) r = (r << 1) | ((v >> i) & 1U);
	return r;
}

/* From the work memory; never freed (nl_init() starts over). */
void *l20_alloc(size_t n)
{
	uint8_t *p = (uint8_t *)(((uintptr_t)work_next + 15U) & ~(uintptr_t)15U);

	if (work_next == NULL || p > work_end || n > (size_t)(work_end - p)) return NULL;
	work_next = p + n;
	return p;
}

int lte20_init(void) { return l20.w != NULL ? 0 : -ENOMEM; }

void nl_regs_set(uint16_t (*memory)[8 * LTE20_NPRB]); /* nl_mib.c */

int nl_init(void *work, size_t bytes)
{
	work_next = work;
	work_end = (uint8_t *)work + bytes;
	l20.w = NULL;
	for (int i = 0; i < L20_BUFS; i++) l20.fft[i] = l20_alloc(2U * L20_NFFT * sizeof(int16_t));
	int16_t *w = l20_alloc(L20_NFFT * sizeof(int16_t));

	l20.trace = l20_alloc(L20_TRACE_BYTES);
	l20.bin = l20_alloc(L20_NSC_MAX * sizeof(uint16_t));
	l20.soft = l20_alloc(L20_PDCCH_BITS);
	l20.scramble = l20_alloc(L20_PDCCH_BITS / 8U);
	l20_cs.h2 = l20_alloc(2U * L20_NCRS_MAX * sizeof(cf));
	l20_cs.h3 = l20_cs.h2 + L20_NCRS_MAX;
	uint16_t (*regs)[8 * LTE20_NPRB] = l20_alloc(3 * sizeof(*regs));

	if (l20.fft[0] == NULL || regs == NULL) return -ENOMEM;
	nl_regs_set(regs);
	/* Entry j = cos, sin of 2 pi rev(j) / N, Q15 (esp-dsp's layout). */
	for (unsigned j = 0; j < L20_NFFT / 2; j++) {
		const float a = 2.0f * (float)M_PI * (float)rev_bits(j, 10) / (float)L20_NFFT;

		w[2U * j] = (int16_t)(32767.0f * cosf(a));
		w[2U * j + 1U] = (int16_t)(32767.0f * sinf(a));
	}
	l20_nprb = LTE20_NPRB;
	l20_bins();
	l20.w = w;
	/* What is left: the arena (the PDSCH's soft bits: 6 bytes a bit). */
	uint8_t *rest = (uint8_t *)(((uintptr_t)work_next + 15U) & ~(uintptr_t)15U);

	(void)pusch_arena_exchange((struct pusch_workspace){.data = rest, .capacity = (size_t)(work_end - rest)});
	return 0;
}

void l20_bins(void)
{
	const unsigned nsc = (unsigned)L20_NSC;

	for (unsigned i = 0; i < nsc; i++) {
		const unsigned bin = i < nsc / 2 ? L20_NFFT - nsc / 2 + i : i - nsc / 2 + 1U;

		l20.bin[i] = (uint16_t)rev_bits(bin, 11);
	}
}

/* The capture's words */

static inline uint32_t span_word(const struct esp_sdr_rx_span *span, uint32_t at)
{
	for (unsigned s = 0; s < span->segs; s++) {
		if (at < span->seg[s].count) return span->seg[s].words[at];
		at -= span->seg[s].count;
	}
	return 0;
}

int l20_shift(const struct esp_sdr_rx_span *span, int start)
{
	uint32_t sum = 0;
	unsigned n = 0;

	for (uint32_t at = (uint32_t)MAX(start, 0); at < span->count && n < 512U; at += 16U, n++) {
		const uint32_t w = span_word(span, at);
		const int i = esp_sdr_rx_i(w), q = esp_sdr_rx_q(w);

		sum += (uint32_t)(i * i + q * q);
	}
	if (n == 0U || sum == 0U) return 0;
	/* rms of one component; about 2500 after the scaling by 32 << shift. */
	const float rms = sqrtf((float)sum / (float)(2U * n));
	int shift = 0;

	while (shift < 6 && rms * (float)(64 << shift) < 2500.0f) shift++;
	return shift;
}

/* 2048 samples of 30.72 MS/s from 12 samples inside symbol l's CP: output n is at input start + (o + n) * 125 / 192,
 * turned back by the carrier offset (phase 0 at the subframe's start). */
bool l20_resample(const struct esp_sdr_rx_span *span, int start, int l, int shift, int16_t *buf)
{
	const int o = l20_symbol_offset(l) - L20_ADV;
	int in = start + o * L20_DOWN / L20_UP, ph = o * L20_DOWN % L20_UP;
	const int down = 14 - 5 - shift, half = 1 << (down - 1);

	if (in < 2 || (uint32_t)(in + L20_NFFT * L20_DOWN / L20_UP + 5) > span->count) return false;
	/* The rotator: Q30, one complex product a sample. */
	const float turn = -2.0f * (float)M_PI * nl_cfo / 30720000.0f, at0 = turn * (float)o;
	int32_t cr = (int32_t)(1073741824.0f * 0.999999f * cosf(at0)), ci = (int32_t)(1073741824.0f * 0.999999f * sinf(at0));
	const int32_t sr = (int32_t)(1073741824.0f * cosf(turn)), si = (int32_t)(1073741824.0f * sinf(turn));
	int32_t xi[6], xq[6];

	in -= 2;
	for (int j = 0; j < 6; j++) {
		const uint32_t w = span_word(span, (uint32_t)(in + j));

		xi[j] = esp_sdr_rx_i(w);
		xq[j] = esp_sdr_rx_q(w);
	}
	in += 6; /* the next word to read */
	/* the segment of `in` */
	unsigned s = 0;
	uint32_t base = 0;

	while (s + 1 < span->segs && (uint32_t)in - base >= span->seg[s].count) base += span->seg[s++].count;
	const uint32_t *p = span->seg[s].words + ((uint32_t)in - base), *end = span->seg[s].words + span->seg[s].count;

	for (int n = 0; n < L20_NFFT; n++) {
		const int16_t *h = nl_taps[ph];
		const int32_t i = xi[0] * h[0] + xi[1] * h[1] + xi[2] * h[2] + xi[3] * h[3] + xi[4] * h[4] + xi[5] * h[5];
		const int32_t q = xq[0] * h[0] + xq[1] * h[1] + xq[2] * h[2] + xq[3] * h[3] + xq[4] * h[4] + xq[5] * h[5];
		const int32_t yi = (i + half) >> down, yq = (q + half) >> down, c = cr >> 15, d = ci >> 15;
		const int32_t ri = (yi * c - yq * d + (1 << 14)) >> 15, rq = (yi * d + yq * c + (1 << 14)) >> 15;

		buf[2 * n] = (int16_t)CLAMP(ri, -32767, 32767);
		buf[2 * n + 1] = (int16_t)CLAMP(rq, -32767, 32767);
		const int32_t nr = (int32_t)(((int64_t)cr * sr - (int64_t)ci * si) >> 30);

		ci = (int32_t)(((int64_t)cr * si + (int64_t)ci * sr) >> 30);
		cr = nr;
		ph += L20_DOWN;
		if (ph >= L20_UP) {
			ph -= L20_UP;
			for (int j = 0; j < 5; j++) xi[j] = xi[j + 1], xq[j] = xq[j + 1];
			if (p == end) {
				if (++s >= span->segs) return n == L20_NFFT - 1;
				p = span->seg[s].words;
				end = p + span->seg[s].count;
			}
			const uint32_t w = *p++;

			xi[5] = esp_sdr_rx_i(w);
			xq[5] = esp_sdr_rx_q(w);
		}
	}
	return true;
}

/* Radix-2, input in order, output bit-reversed, halved (rounded) at each of the 11 stages: C model of esp-dsp's
 * dsps_fft2r_sc16_aes3_. */
static void l20_fft(int16_t *data)
{
	const int16_t *w = l20.w;

	for (int half = L20_NFFT / 2, groups = 1; half > 0; half >>= 1, groups <<= 1) {
		int16_t *a = data;

		for (int g = 0; g < groups; g++, a += 2 * half) {
			const int32_t c = w[2 * g], s = w[2 * g + 1];
			int16_t *b = a + 2 * half;

			for (int i = 0; i < half; i++, a += 2, b += 2) {
				const int32_t re = c * b[0] + s * b[1], im = c * b[1] - s * b[0];
				const int32_t ar = ((int32_t)a[0] << 15) + (1 << 15), ai = ((int32_t)a[1] << 15) + (1 << 15);

				b[0] = (int16_t)((ar - re) >> 16);
				b[1] = (int16_t)((ai - im) >> 16);
				a[0] = (int16_t)((ar + re) >> 16);
				a[1] = (int16_t)((ai + im) >> 16);
			}
		}
	}
}

/* One core: the "other core's" jobs run at once. */
void l20_fft_start(int16_t *buf) { l20_fft(buf); }
void l20_fft_wait(void) {}
void l20_job_start(void (*fn)(void *), void *arg) { fn(arg); }
void l20_job_wait(void) {}

void l20_stream_open(struct l20_stream *s, const struct esp_sdr_rx_span *span, int start, int shift,
		     const uint8_t *list, int count)
{
	*s = (struct l20_stream){.span = span, .start = start, .shift = shift, .list = list, .count = count};
}

const int16_t *l20_stream_next(struct l20_stream *s)
{
	int16_t *buf = l20.fft[1 + s->next % 2];

	if (s->next >= s->count || !l20_resample(s->span, s->start, s->list[s->next], s->shift, buf)) return NULL;
	s->next++;
	l20_fft(buf);
	return buf;
}

void l20_stream_close(struct l20_stream *s) { (void)s; }

/* CRS (as NoModem's lte20_front.c) */

void l20_crs(const int16_t *buf, unsigned ns, unsigned l, unsigned port, cf *h, int *first)
{
	/* 36.211 6.10.1: m' = m + 110 - N; v = 0 or 3 by port and symbol. */
	const int skip = 2 * (110 - L20_NPRB);
	/* Ports 0/1: 0 or 3 by symbol; ports 2/3 (symbol 1): 3 (ns mod 2), and 3 more for port 3. */
	const unsigned v = port < 2U ? ((port == 0U) == (l == 0U) ? 0U : 3U) : (3U * (port - 2U) + 3U * (ns % 2U)) % 6U;
	const int k0 = (int)((v + L20_VSHIFT) % 6U);
	uint8_t seq[2 * 110 + 2 * LTE20_NPRB] = {0}; /* skip + 2 L20_NCRS at most */

	srsran_sequence_apply_bit(seq, seq, (uint32_t)(skip + 2 * L20_NCRS),
				  1024U * (7U * (ns + 1U) + l + 1U) * (2U * (unsigned)l20_pci + 1U) + 2U * (unsigned)l20_pci + 1U);
	for (int m = 0; m < L20_NCRS; m++) {
		const int16_t *y = buf + 2 * l20.bin[6 * m + k0];
		const int a = seq[skip + 2 * m] ? -1 : 1, b = seq[skip + 2 * m + 1] ? -1 : 1;

		h[m] = (float)(y[0] * a + y[1] * b) + (float)(y[1] * a - y[0] * b) * I;
	}
	*first = k0;
}

void l20_crs_smooth(cf *h)
{
	cf prev = h[0];

	for (int m = 1; m + 1 < L20_NCRS; m++) {
		const cf here = h[m];

		h[m] = (prev + here + h[m + 1]) * (1.0f / 3.0f);
		prev = here;
	}
}

float nl_crs_delay(const struct esp_sdr_rx_span *span, int start, unsigned sf, int pci, int nprb, float *coherence,
		   float *cfo_hz)
{
	static const uint8_t widths[] = {6, 15, 25, 50, 75, 100};
	cf *h = (cf *)l20.soft, turn = 0, best = 0;
	int first, lo, hi, done = 0, width = 0;
	float power = 0, best_level = 0;

	l20_pci = pci;
	*coherence = 0;
	if (cfo_hz != NULL) *cfo_hz = 0;
	const int shift = l20_shift(span, start);

	if (!l20_resample(span, start, 0, shift, l20.fft[0])) return 0;
	l20_fft(l20.fft[0]);
	l20_crs(l20.fft[0], 2U * sf, 0, 0, h, &first);
	/* From the carrier outwards; not across DC, where the pilots are 7 bins apart. nprb 0: the width where the sum
	 * stands out most (the cell's width is not known before its MIB). */
	lo = hi = L20_NCRS / 2;
	for (unsigned w = 0; w < sizeof(widths) && widths[w] <= L20_NPRB; w++) {
		for (; done < (int)widths[w]; done++, lo--, hi++) {
			if (done == 0) continue;
			const cf a = h[lo] * conjf(h[lo - 1]), b = h[hi] * conjf(h[hi - 1]);

			turn += a + b;
			power += 0.5f * (crealf(h[lo] * conjf(h[lo])) + crealf(h[lo - 1] * conjf(h[lo - 1])) +
					 crealf(h[hi] * conjf(h[hi])) + crealf(h[hi - 1] * conjf(h[hi - 1])));
		}
		if (nprb != 0 && nprb != (int)widths[w]) continue;
		const float c = power > 0 ? cabsf(turn) / power : 0, level = c * sqrtf((float)widths[w]);

		if (level > best_level) best_level = level, *coherence = c, best = turn, width = (int)widths[w];
	}
	if (cfo_hz != NULL && width > 0 && l20_resample(span, start, 7, shift, l20.fft[0])) {
		cf *g = h + L20_NCRS_MAX, step = 0; /* L20_PDCCH_BITS holds both (nl_mib.c checks) */

		l20_fft(l20.fft[0]);
		l20_crs(l20.fft[0], 2U * sf + 1U, 0, 0, g, &first);
		for (int m = L20_NCRS / 2 - width; m < L20_NCRS / 2 + width; m++) step += g[m] * conjf(h[m]);
		*cfo_hz = cargf(step) / (2.0f * (float)M_PI * 0.0005f);
	}
	/* 90 kHz from pilot to pilot; the window starts L20_ADV samples early, which turns the pilots up. */
	const float ahead = cargf(best) / (2.0f * (float)M_PI * 90000.0f); /* seconds the window is early */

	return ((float)L20_ADV / 30720000.0f - ahead) * (float)NL_RATE_HZ;
}

/* The S3's vector kernels in C */

/* 64-state tail-biting ACS: see l20_vit_pie in NoModem's lte20_pie.S. */
void l20_vit_pie(int16_t *m, const int16_t *y, int steps, uint8_t *trace, const int16_t *sign, int16_t *tmp)
{
	for (int s = 0; s < steps; s++, y += 3, trace += 64) {
		for (int j = 0; j < 32; j++) {
			const int16_t *g = sign + (j >> 3) * 24 + (j & 7);
			const int bm = g[0] * y[0] + g[8] * y[1] + g[16] * y[2], even = m[2 * j], odd = m[2 * j + 1];
			uint8_t *t = trace + (j >> 4) * 32 + (j & 15);

			t[0] = odd - bm > even + bm;
			tmp[j] = (int16_t)(t[0] ? odd - bm : even + bm);
			t[16] = odd + bm > even - bm;
			tmp[j + 32] = (int16_t)(t[16] ? odd + bm : even - bm);
		}
		memcpy(m, tmp, 64 * sizeof(int16_t));
	}
}

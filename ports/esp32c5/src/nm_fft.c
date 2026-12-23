/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 1024-point FFT for NoModem's cell search (pss.c) and the band sweep on the C5. The C5 has no FPU: with float
 * butterflies one transform took about 16 ms. Here the butterflies use 32-bit integers (the C5 multiplies them fast):
 *   nm_fft_q: the integer transform alone. Radix 2, each stage halved, so a magnitude below 2^28.5 stays below it (no
 *       overflow). Twiddles Q30. A product r w comes from the high words of (4 r) w (mulh); the floor of mulh is
 *       made unbiased (+1 where two floors add), and the halving rounds one output down and the other up: without
 *       that, the bias adds up over the stages to 3e-6 of the largest bin (a float FFT: 1.2e-7). The twiddles 1 and
 *       -j need no product.
 *   nm_float_to_q, nm_q_to_float: floats to integers with one scale (from the float bits, no float arithmetic),
 *       and back; fft1024_fwd uses them around nm_fft_q.
 *   nm_psd_segment: the band sweep's spectrum of one segment, integers only. */
#include <math.h>
#include <stdint.h>

#include "nm_port.h"

typedef int32_t __attribute__((may_alias)) i32a;   /* a float buffer used as integers */
typedef uint32_t __attribute__((may_alias)) u32a;

static const int32_t *twiddle; /* [512][2]: e^{-j 2 pi m / 1024}, Q30 */

int nm_fft_init(void)
{
	if (twiddle) return 0;
	int32_t *t = nm_aligned_alloc(16, sizeof(int32_t) * 1024);
	if (!t) return -1;
	for (int m = 0; m < 512; m++) {
		const double a = -2.0 * M_PI * m / 1024.0;
		t[2 * m] = (int32_t)lround(cos(a) * 1073741824.0);
		t[2 * m + 1] = (int32_t)lround(sin(a) * 1073741824.0);
	}
	twiddle = t;
	return 0;
}

int nm_fft_again(void)
{
	twiddle = 0;
	return nm_fft_init();
}

/* cos(2 pi n / 1024) from the twiddle table (nm_fft_init first). */
float nm_cos1024(unsigned n)
{
	n &= 1023;
	const float c = (float)twiddle[2 * (n & 511)] * (1.0f / 1073741824.0f);
	return n < 512 ? c : -c;
}

static inline int32_t mulh(int32_t a, int32_t b)
{
	return (int32_t)(((int64_t)a * b) >> 32);
}

void nm_fft_q(int32_t *q)
{
	for (unsigned i = 1, j = 0; i < 1024; i++) {
		unsigned b = 512;
		for (; j & b; b >>= 1) j ^= b;
		j |= b;
		if (i < j) {
			const int32_t tr = q[2 * i], ti = q[2 * i + 1];
			q[2 * i] = q[2 * j], q[2 * i + 1] = q[2 * j + 1], q[2 * j] = tr, q[2 * j + 1] = ti;
		}
	}
	for (unsigned len = 2, step = 512; len <= 1024; len <<= 1, step >>= 1) {
		const unsigned half = len / 2;
		for (unsigned k = 0; k < half; k++) {
			int32_t *p = q + 2 * k, *const end = q + 2048;
			if (k == 0) { /* w = 1 */
				for (; p < end; p += 2 * len) {
					int32_t *r = p + len;
					const int32_t p0 = p[0], p1 = p[1], r0 = r[0], r1 = r[1];
					p[0] = (p0 + r0) >> 1, p[1] = (p1 + r1) >> 1;
					r[0] = (p0 - r0 + 1) >> 1, r[1] = (p1 - r1 + 1) >> 1;
				}
			} else if (2 * k == half) { /* w = -j: r w = (r1, -r0) */
				for (; p < end; p += 2 * len) {
					int32_t *r = p + len;
					const int32_t p0 = p[0], p1 = p[1], r0 = r[0], r1 = r[1];
					p[0] = (p0 + r1) >> 1, p[1] = (p1 - r0) >> 1;
					r[0] = (p0 - r1 + 1) >> 1, r[1] = (p1 + r0 + 1) >> 1;
				}
			} else {
				const int32_t wr = twiddle[2 * k * step], wi = twiddle[2 * k * step + 1];
				for (; p < end; p += 2 * len) {
					int32_t *r = p + len;
					const int32_t a0 = r[0] * 4, a1 = r[1] * 4, p0 = p[0], p1 = p[1];
					const int32_t tr = mulh(a0, wr) - mulh(a1, wi), ti = mulh(a0, wi) + mulh(a1, wr) + 1;
					p[0] = (p0 + tr) >> 1, p[1] = (p1 + ti) >> 1;
					r[0] = (p0 - tr + 1) >> 1, r[1] = (p1 - ti + 1) >> 1;
				}
			}
		}
	}
}

int nm_float_to_q(const float *in, int32_t *out, int count, int bits)
{
	const u32a *u = (const u32a *)in;
	i32a *o = (i32a *)out;
	/* The largest |component|: for floats without the sign bit, the bit patterns sort as the values do. */
	uint32_t top = 0;
	for (int i = 0; i < count; i++) {
		const uint32_t b = u[i] & 0x7fffffffu;
		if (b > top) top = b;
	}
	const int etop = (int)(top >> 23); /* every |component| < 2^(etop - 126) */
	if (etop == 0) return NM_Q_ZERO;
	if (etop == 255) return NM_Q_BAD;
	/* A component is m 2^(e - 150) (m: 24 bits with the leading one); out = m shifted by e - etop + bits - 24, at
	 * most bits - 24, so below 2^bits (rounded when shifted down). The scale: 2^(126 + bits - etop). */
	for (int i = 0; i < count; i++) {
		const uint32_t b = u[i];
		const int e = (int)((b >> 23) & 0xffu), sh = e - etop + bits - 24;
		int32_t v = 0;
		if (e && sh > -25) {
			const int32_t m = (int32_t)((b & 0x7fffffu) | 0x800000u);
			v = sh >= 0 ? m << sh : (m + (1 << (-sh - 1))) >> -sh;
		}
		o[i] = b >> 31 ? -v : v;
	}
	return 126 + bits - etop;
}

void nm_q_to_float(const int32_t *in, float *out, int count, int s)
{
	const i32a *q = (const i32a *)in;
	u32a *u = (u32a *)out;
	/* An integer a with its leading one at bit 31 - lz is 1.f 2^(31 - lz): biased exponent 158 - lz; the value is
	 * a 2^-s; the 24 bits from the leading one, rounded. */
	for (int i = 0; i < count; i++) {
		const int32_t v = q[i];
		const uint32_t a = v < 0 ? 0u - (uint32_t)v : (uint32_t)v, sign = v < 0 ? 0x80000000u : 0u;
		if (!a) {
			u[i] = 0;
			continue;
		}
		const int lz = __builtin_clz(a);
		const uint32_t n = a << lz;
		uint32_t f = (n >> 8) + ((n >> 7) & 1u);
		int e = 158 - lz - s;
		if (f >> 24) f >>= 1, e++;
		if (e <= 0)
			u[i] = sign;
		else if (e >= 255)
			u[i] = sign | 0x7f800000u;
		else
			u[i] = sign | (uint32_t)e << 23 | (f & 0x7fffffu);
	}
}

/* Forward, unnormalized, in place, natural order (pss.c finds the direction itself: g_dir). */
void fft1024_fwd(float *data)
{
	int32_t *q = (int32_t *)(void *)data;
	const int s = nm_float_to_q(data, q, 2048, 28);
	if (s == NM_Q_ZERO || s == NM_Q_BAD) { /* zeros (or denormals) stay zeros; not finite: NaN */
		u32a *u = (u32a *)data;
		for (int i = 0; i < 2048; i++) u[i] = s == NM_Q_BAD ? 0x7fc00000u : 0u;
		return;
	}
	nm_fft_q(q);
	nm_q_to_float(q, data, 2048, s - 10); /* the transform is q 2^(10 - s) */
}

void nm_psd_segment(const uint32_t *w, int32_t mi_q8, int32_t mq_q8, int32_t *q, uint64_t *acc)
{
	for (unsigned j = 0; j < 1024; j++) {
		const int32_t c = j < 512 ? twiddle[2 * j] : -twiddle[2 * (j - 512)];
		const int32_t h = (int32_t)(((int64_t)1073741824 - c) >> 1); /* Hann, Q30 (2^30 - c reaches 2^31 at j = 512) */
		const int32_t si = ((int32_t)(w[j] << 12) >> 22) * 256 - mi_q8, sq = ((int32_t)(w[j] << 22) >> 22) * 256 - mq_q8;
		q[2 * j] = (int32_t)(((int64_t)si * h + (1 << 20)) >> 21);
		q[2 * j + 1] = (int32_t)(((int64_t)sq * h + (1 << 20)) >> 21);
	}
	nm_fft_q(q);
	for (unsigned k = 0; k < 1024; k++)
		acc[k] += (uint64_t)((int64_t)q[2 * k] * q[2 * k]) + (uint64_t)((int64_t)q[2 * k + 1] * q[2 * k + 1]);
}

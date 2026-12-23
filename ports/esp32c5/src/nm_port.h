/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The C5 parts under NoModem's cell search: memory (nm_port.c) and the FFT (nm_fft.c). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* nm_port.c */
void *nm_aligned_alloc(size_t align, size_t size); /* area A; pss.c's aligned_alloc */
void nm_free(void *p);                             /* pss.c's free: nothing is freed */
void *nm_alloc_b(size_t align, size_t size);       /* area B */
size_t nm_left_a(void);
size_t nm_left_b(void);
void *nm_lend_a(size_t *size);                    /* area A as one block; its contents are lost */
void nm_return_a(bool (*remake)(void), bool *ok); /* and back: remake() allocates and fills its first tables again */

/* nm_fft.c */
int nm_fft_init(void); /* before pss_init(): the twiddle table (area A) */
int nm_fft_again(void); /* nm_fft_init() again, into the same memory */
void fft1024_fwd(float *d); /* integer butterflies, float in and out */
float nm_cos1024(unsigned n); /* cos(2 pi n / 1024) */
/* The integer transform: 1024 complex values, each component below 2^28 in magnitude; on return the forward
 * transform divided by 1024 (rounded), each component below 2^28.5. */
void nm_fft_q(int32_t *q);
/* out = round(in 2^s), every |out| below 2^bits (bits <= 30); returns s, or NM_Q_ZERO (all zero or denormal) or
 * NM_Q_BAD (not finite). in and out may be the same buffer. */
#define NM_Q_ZERO (-10000)
#define NM_Q_BAD (-10001)
int nm_float_to_q(const float *in, int32_t *out, int count, int bits);
void nm_q_to_float(const int32_t *in, float *out, int count, int s); /* out = in 2^-s; may be the same buffer */
/* The band sweep: one segment of 1024 raw receive words, mean (Q8: mean x 256) removed, Hann window, nm_fft_q in q
 * (2048 words), |X|^2 added to acc[1024]; |X|^2 of the float transform of the windowed samples = acc 2^-14. */
void nm_psd_segment(const uint32_t *w, int32_t mi_q8, int32_t mq_q8, int32_t *q, uint64_t *acc);

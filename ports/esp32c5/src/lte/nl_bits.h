/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef NL_BITS_H_
#define NL_BITS_H_
/* Bits of a localized type 2 allocation: ceil(log2(N (N + 1) / 2)) (36.212 5.3.3.1.3). */
static inline int nl_riv_bits(int nprb)
{
	const int n = nprb * (nprb + 1) / 2;
	int b = 0;

	while ((1 << b) < n) b++;
	return b;
}
/* DCI 0/1A payload, FDD: 15 bits more, and one more for 36.212's ambiguous sizes (table 5.3.3.1.2-1). */
static inline int nl_dci1a_bits(int nprb)
{
	const int n = 15 + nl_riv_bits(nprb);

	return n + (n == 12 || n == 14 || n == 16 || n == 20 || n == 24 || n == 26 || n == 32 || n == 40);
}
#endif

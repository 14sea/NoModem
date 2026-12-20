/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef SCAN_CANDIDATES_H_
#define SCAN_CANDIDATES_H_

#include "scan.h"

/* One PSS round spans several bursts. Weak hits still need a MIB, so don't
 * let them fill every slot before a later burst gives a definite hit. */
static inline int scan_keep(struct cell *found, int n, int max, const struct cell *c)
{
	int i = 0;
	while (i < n && found[i].pci != c->pci) i++;
	if (i < n) {
		if (found[i].sss >= c->sss) return n;
	} else if (n == max) {
		if (c->weak) return n;
		for (int j = 0; j < n; j++)
			if (found[j].weak && (i == n || found[j].sss < found[i].sss)) i = j;
		if (i == n) return n;
	}
	found[i] = *c;
	return i == n ? n + 1 : n;
}
#endif

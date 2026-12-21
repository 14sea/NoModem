/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host check of cell_regs_make() (components/lte_phy/cell_regs.c) against srsRAN's tables in the repo: 50 PRB PCI 1
 * (lte_phy/pdcch_regs.h) and 100 PRB PCI 2 (lte20/l20_tables.h), both two ports, Ng 1. Prints ok or the first
 * differences:
 *   cc -I components/lte_phy -I components/lte_phy/include -I <dir with sdkconfig.h, CONFIG_LTE_PHY_ANY_CELL 1>
 *      scripts/test_cell_regs.c components/lte_phy/cell_regs.c */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define cell_pdcch_regs ref10
#define cell_pdcch_nregs nref10
#include "../components/lte_phy/pdcch_regs.h"
#undef cell_pdcch_regs
#undef cell_pdcch_nregs
#include "../components/lte20/l20_tables.h"

int cell_regs_make(int pci, int phich_res, bool phich_ext, int ports, int nprb, uint16_t *out, int max,
		   uint16_t nout[3]);

static int check(const char *name, const uint16_t *got, const uint16_t *nget, const uint16_t *const ref[3],
		 const uint16_t nref[3])
{
	int bad = 0;
	for (int c = 0; c < 3; c++) {
		if (nget[c] != nref[c]) printf("%s CFI %d: %u REGs, want %u\n", name, c + 1, nget[c], nref[c]), bad++;
		for (int i = 0; i < nref[c] && i < nget[c]; i++)
			if (got[c * 800 + i] != ref[c][i]) {
				printf("%s CFI %d REG %d: %u, want %u\n", name, c + 1, i, got[c * 800 + i], ref[c][i]);
				bad++;
				break;
			}
	}
	return bad;
}

int main(void)
{
	static uint16_t out[3 * 800], n[3];
	const uint16_t *r10[3] = {ref10[0], ref10[1], ref10[2]};
	const uint16_t *r20[3] = {l20_pdcch_regs_cfi1, l20_pdcch_regs_cfi2, l20_pdcch_regs_cfi3};
	int bad = cell_regs_make(CELL_TAB_PCI, 2, false, 2, 50, out, 800, n) != 0;
	bad += check("50 PRB", out, n, r10, nref10);
	bad += cell_regs_make(L20_TAB_PCI, 2, false, 2, 100, out, 800, n) != 0;
	bad += check("100 PRB", out, n, r20, l20_pdcch_nregs);
	puts(bad ? "FAIL" : "ok");
	return bad != 0;
}

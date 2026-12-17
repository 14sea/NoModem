/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The attach on the 20 MHz cell, random access to DNS reply (a20_attach). A DCI 0 is known too late to encode
 * for n+4, so the PUSCH is staged first and shifted to the granted PRBs. Never prints NAS bytes, keys or IMSI. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lte_ue_priv.h"

#include "lte20.h"

#include "console.h"

enum {
	save_words = LTE20_CTRL2_SAMPLES + 64U, /* the look's capture and a margin (three symbols do not fit the banks' ends) */
	stage_lead_us = 6800,                  /* encode + render of a PUSCH frame (6.2 ms), and the look's own lead */
	grant_quiet_sf = 100,                  /* no DCI 0 for this long: ask with an SR */
	sr_gap_sf = 35,
	sr_near_sf = 16,  /* an SR only when its occasion is this close (the wait before it is deaf) */
	sr_answer_sf = 20, /* an SR with no DCI 0 for us this long after it: not answered */
	live_sf = 60,      /* before a knock: control looks this long for any DCI for us */
	ta_period_sf = 928,                    /* between the eNB's timing advance commands */
	ta_tbs = 88,                           /* a block with only the command */
	ta_span_sf = 34,                       /* a command's five copies, 8 ms apart (9 at times) */
	ta_early_sf = 24,                      /* listen this long before the predicted copy */
	ta_wait_sf = 20,                       /* the longest step that may still run before a PUSCH on a copy */
	cfo_steer_hz = 800,
	burst_sf = 45,
	reuse_looks = 3,                       /* more looks with one staged frame, 10 ms apart */
	open_wait_sf = 40,
	knock_max = 16, /* knocks per attempt; when one is due: s3_lte_knock_due (as at 10 MHz) */
	mac_max = 80,
	rapid = 10, /* our preamble: the one PRACH waveform in flash */
	/* While the DNS reply is due, captures walk our last PUSCH + 4, 5, 6 (mod 8), where the eNB mostly puts its
	 * first copy; after a DCI seen or a failed decode: that block's next copy, 8 ms on. */
	watch_phase = 4,
	watch_phases = 3,
	copy_sf = 8,
	dl_turns_status = 6, /* captures before any other uplink after our DRB STATUS (its resend follows it) */
	dl_turns_query = 16, /* and from the query fully sent (the reply comes 34-150 ms after it) */
};

enum stage { st_none, st_prach, st_rar, st_msg3, st_msg4, st_complete, st_auth, st_security, st_bearer, st_dns,
	     st_reply, st_count };
static const char *const stage_names[st_count] = {"none", "prach", "rar", "msg3", "msg4", "setup_complete", "auth",
						   "security", "bearer", "dns_sent", "dns_reply"};

static struct {
	struct lte20_lo_rest rest;
	float ul_cfo;
	uint32_t msg4_sf, last_grant, last_fire, last_sr, open_until, last_dl, burst_until, heard; /* heard: our last DCI */
	uint16_t rnti;
	int ta;
	struct esp_sdr_rrc_setup_sr sr;
	struct s3_lte_srb1_tx tx, *cur;
	uint8_t pdcp[40];
	uint8_t pred_nprb, pred_mcs;
	uint8_t turn;
	uint8_t again; /* bit p: the last grant of process p asked for its block again (same NDI) */
	uint16_t dl_tbs[8];
	uint32_t dl_tbs_sf[8]; /* when dl_tbs[] was seen: a retransmission DCI (MCS 29-31) takes it within 40 ms only */
	uint8_t dl_ndi[8];
	uint16_t dl_ndi_sf[8]; /* ms of the last stored NDI, to bound the copy-skip */
	bool follow, released;
	uint8_t stage;
	/* Timing advance commands (ta_aim): a copy of one, the last copy seen, the last PUSCH on a copy. */
	uint32_t ta_ref, ta_seen_at, ta_fired_at, ta_row_at;
	uint8_t home;     /* the subframe (mod 8) of the eNB's grants outside a burst; + 8 once seen, a guess before */
	uint8_t votes[8]; /* grants seen outside a burst per subframe mod 8 since the Msg4 or the last knock */
	uint8_t last_mcs; /* of the last grant seen */
	uint16_t knocks, revived; /* knocks sent, and those the eNB answered */
	uint8_t noseed;  /* SRs in a row without a DCI 0 for us after them (the 10 MHz noseed_run) */
	/* SRB2: the eNB repeats a NAS message after the Attach Complete with a poll every 8 ms until an RLC STATUS ACKs
	 * it; only that STATUS goes back. srb2_next: the SN after the highest heard. */
	struct s3_lte_srb1_tx srb2;
	uint16_t srb2_next, srb2_pdus;
	bool srb2_poll;
	uint32_t dl_aim;   /* a subframe to capture: a copy of a block whose DCI a control look saw */
	uint32_t order_at; /* a PDCCH order for us seen (the eNB lost our timing) */
	uint8_t dl_turns, w_phase;
	uint16_t q_end;    /* the DNS query fully sent, ms after the Msg4: the reply watch runs from here */
} a;

/* The cell clock (lte20_rx_sync fills it). */
static struct lte20_cell cell;
/* Crystal correction (ppb) at 50 C (menuconfig "mhz20"); the sync steers it for this attempt and the next. */
static int32_t xtal_ppb = CONFIG_MHZ20_XTAL_PPB;

/* The crystal correction, the receive gain and the fast lock; tunes all three LOs. */
static int radio_prepare(struct lte20_lo_rest *rest)
{
#if CONFIG_MHZ20_XTAL_PPB == 0 /* auto: the first attempt starts from the scanner's value, when the board has one */
	static bool stored;
	if (!stored) stored = true, xtal_ppb = lte_ue_board_xtal_ppb(xtal_ppb);
#endif
	/* Fast-lock PLL words are relearned after a new crystal correction. */
	if (esp_sdr_get_freq_corr_ppb() != xtal_ppb) esp_sdr_fastlock_reset();
	int ret = esp_sdr_set_freq_corr_ppb(xtal_ppb);

	if (ret != 0 && ret != -ERANGE) return ret;
	(void)esp_sdr_rx_set_gain(40);
	esp_sdr_fastlock_enable(1);
	return lte20_tune_all(rest);
}

/* The staged PUSCH frame. */
static struct {
	bool on;
	uint8_t sf, nprb, mcs;
	uint16_t size;
	unsigned render;
	struct s3_lte_srb1_tb block;
	uint8_t mac[mac_max];
} st;

/* The first subframe that starts at least lead_us from now. */
static uint32_t sf_after(uint32_t lead_us)
{
	const uint64_t t = sdr_cycles64() + (uint64_t)lead_us * cycles_per_us;
	uint32_t n = lte20_rx_next(&cell, 1, 0, lead_us);

	while (n > 0U && lte20_rx_cycle(&cell, n - 1U) >= t) n--;
	return n;
}

/* TA commands every 928 ms: 88 bits, five copies 8 ms apart until acknowledged; the first 3-4 ms after the
 * SetupComplete's last PUSCH (or after a knock's Msg3); the eNB stops serving us 1920 ms after the last one
 * acknowledged. The ACK that counts is on a PUSCH granted on a copy, so a PUSCH is tried on copies 0, 2, 4.
 * ta_ref: copy 0 of a command. */

/* Copy 0 of the command nearest subframe sf, 0 none. */
static uint32_t ta_near(uint32_t sf)
{
	if (a.ta_ref == 0U || sf + ta_period_sf / 2U < a.ta_ref) return a.ta_ref;
	return a.ta_ref + (sf + ta_period_sf / 2U - a.ta_ref) / ta_period_sf * ta_period_sf;
}

/* The next subframe >= `from` for a PUSCH on copy 0, 2 or 4 of the nearest unanswered command (0 none). */
static uint32_t ta_aim(uint32_t from)
{
	if (a.ta_ref == 0U) return 0;
	from = MAX(from, a.ta_row_at + 1U);
	for (uint32_t c = ta_near(from);; c += ta_period_sf) {
		if (a.ta_fired_at >= c && a.ta_fired_at <= c + ta_span_sf) continue;
		for (uint32_t k = 0; k <= 4U * copy_sf; k += 2U * copy_sf) {
			if (c + k >= from) return c + k;
		}
	}
}

/* Listen from shortly before the predicted copy until a copy is seen. */
static bool ta_listen(uint32_t now)
{
	const uint32_t c = ta_near(now);

	return c != 0U && now + ta_early_sf >= c && now <= c + ta_span_sf && a.ta_seen_at + ta_span_sf < c;
}

/* A copy seen in subframe sf: an 88-bit DCI within 1 ms of a predicted copy, or `sure` (decoded command). The
 * grid moves to it: copy 0 kept when near a predicted one, else it becomes copy 0. */
static void ta_sighted(uint32_t sf, bool sure)
{
	const uint32_t c = ta_near(sf);
	const bool near = c != 0U && sf + 1U >= c && sf <= c + ta_span_sf && (sf + 1U - c) % copy_sf <= 2U;

	if (!sure && c != 0U && !near) return;
	a.ta_seen_at = sf;
	a.ta_ref = near ? sf - (sf + 1U - c) / copy_sf * copy_sf : sf;
}

static void reach(enum stage s)
{
	if (a.stage < s) a.stage = (uint8_t)s;
}

static unsigned pending(const struct s3_lte_srb1_tx *tx)
{
	uint8_t bsr;

	return s3_lte_srb1_pending(tx, &bsr);
}

static bool open_blocks(const struct s3_lte_srb1_tx *tx)
{
	for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		const struct s3_lte_srb1_tb *b = &tx->harq[i];

		if (b->transmissions && !b->acknowledged && !b->pad && b->transmissions < S3_LTE_SRB1_MAX_HARQ_TX) {
			return true;
		}
	}
	return false;
}

/* Bytes to send on tx: pending ones, and the RLC resends while armed. */
static unsigned owed(const struct s3_lte_srb1_tx *tx)
{
	return pending(tx) + (tx->retx != NULL && tx->retx->armed ? tx->retx->queued : 0U);
}

/* A block the eNB asked for again (same NDI) that has not gone out since. */
static bool again_wanted(const struct s3_lte_srb1_tx *tx)
{
	for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		const struct s3_lte_srb1_tb *b = &tx->harq[i];

		if ((a.again & (1U << i)) && b->transmissions && !b->acknowledged && b->transmissions < S3_LTE_SRB1_MAX_HARQ_TX) {
			return true;
		}
	}
	return false;
}

/* A PUSCH on a periodic CQI occasion would have to carry the report: not sent there. */
static bool cqi_occasion(uint32_t sf)
{
	const unsigned i = a.sr.cqi_pmi_index, tti = 10U * cell.sfn0 + sf;

	if (!a.sr.cqi_present) return false;
	if (i < 2U) return true; /* every 2 ms: no room */
	if (i <= 6U) return (tti + 5U - (i - 2U)) % 5U == 0U;
	if (i <= 16U) return (tti + 10U - (i - 7U)) % 10U == 0U;
	if (i <= 36U) return (tti + 20U - (i - 17U)) % 20U == 0U;
	if (i <= 76U) return (tti + 40U - (i - 37U)) % 40U == 0U;
	return false;
}

/* What would go out in subframe tx_sf on a grant of the predicted size: MAC PDU and HARQ entry, with the NDI the
 * eNB most likely sends (toggled, or the same when it asked for the block again). */
static int ul_plan(uint32_t tx_sf, unsigned *render, uint8_t *mac, struct s3_lte_srb1_tb *block)
{
	static struct s3_lte_srb1_tx scratch;
	const unsigned process = tx_sf % 8U;
	const struct s3_lte_srb1_tb *prev = &a.cur->harq[process];
	const bool again = prev->transmissions && !prev->acknowledged && (a.again & (1U << process)) != 0U;
	const unsigned ndi = again ? prev->ndi : !prev->ndi;
	int shift;

	if (lte20_pusch_map(LTE20_NPRB / 2U, a.pred_nprb, render, &shift) != 0) return -EINVAL;
	*render += (unsigned)shift; /* as placed for the centre of the cell: any start is then within +-49 */
	const struct esp_sdr_pusch_allocation alloc = {.rnti = a.rnti, .rb_start = *render, .rb_count = a.pred_nprb,
						       .mcs = a.pred_mcs, .slot = 2U * (tx_sf % 10U), .pci = LTE20_PCI,
						       .bandwidth_prbs = LTE20_RENDER_PRB};
	const int size = esp_sdr_pusch_block_size(&alloc);

	if (size <= 0 || size > mac_max) return -EMSGSIZE;
	scratch = *a.cur;
	if (!again) s3_lte_srb1_feedback(&scratch, process, 1);
	const int n = s3_lte_srb1_prepare(&scratch, process, ndi & 1U, s3_lte_srb1_dci_rv(a.pred_mcs), mac, (size_t)size,
					  block);

	return n < 0 ? n : size;
}

static int ul_stage(uint32_t tx_sf)
{
	int size = ul_plan(tx_sf, &st.render, st.mac, &st.block);

	st.on = false;
	if (size < 0) return size;
	const struct esp_sdr_pusch_allocation alloc = {.rnti = a.rnti, .rb_start = st.render, .rb_count = a.pred_nprb,
						       .mcs = a.pred_mcs, .slot = 2U * (tx_sf % 10U), .pci = LTE20_PCI,
						       .bandwidth_prbs = LTE20_RENDER_PRB, .rv = st.block.rv,
						       /* for a downlink block four subframes before, if any (PHICH unchanged). */
						       .ack_len = 1};
	int ret = esp_sdr_pusch_encode_staged(&alloc, st.mac, (size_t)size);

	if (ret == 0) ret = msg3_real_stage_begin(a.ul_cfo);
	if (ret == 0) ret = msg3_real_stage_finish();
	st.on = ret == 0;
	st.sf = (uint8_t)(tx_sf % 10U);
	st.nprb = a.pred_nprb;
	st.mcs = a.pred_mcs;
	st.size = (uint16_t)size;
	return ret;
}

/* A DCI 0 for us in subframe sf: HARQ bookkeeping. A toggled NDI means the eNB has the block. */
static bool ul_seen(uint32_t sf, const struct lte20_ul_grant *g)
{
	const unsigned process = (sf + 4U) % 8U;
	struct s3_lte_srb1_tb *b = &a.cur->harq[process];

	a.heard = sf;
	a.noseed = 0;
	if (sf >= a.burst_until && sf >= a.open_until && a.votes[sf % 8U] < UINT8_MAX) {
		/* A CQI request shows the home too; the most seen one wins (a lone early grant can be a neighbour). */
		a.votes[sf % 8U]++;
		if ((a.home & 8U) == 0U || a.votes[sf % 8U] > a.votes[a.home & 7U]) a.home = (uint8_t)(8U | sf % 8U);
	}
	if (!s3_lte_srb1_grant_has_tb(g->mcs, g->cqi != 0, g->nprb)) return false;
	a.last_grant = sf;
	a.again &= (uint8_t)~(1U << process);
	if (b->transmissions && g->ndi != b->ndi) {
		s3_lte_srb1_feedback(a.cur, process, 1);
	} else if (b->transmissions && !b->confirmed && !b->acknowledged) {
		a.again |= (uint8_t)(1U << process);
		a.open_until = sf + open_wait_sf; /* the eNB asks again */
	}
	if (s3_lte_srb1_grant(a.cur, process, g->ndi) == 1) {
		/* The PHICH said ACK (it does for grants we never answered too) but the NDI stayed: the block again. */
		a.again |= (uint8_t)(1U << process);
		a.open_until = sf + open_wait_sf;
	}
	if (g->mcs < 29U && g->nprb <= 8U) {
		a.last_mcs = g->mcs;
		a.pred_nprb = g->nprb;
		a.pred_mcs = g->mcs;
	}
	return true;
}

/* A control capture with a frame staged: the frame's first words are saved; look_end() puts them back. */
static int control_look(uint32_t sf, unsigned samples, const struct lte20_request *req, struct lte20_control *c,
			struct esp_sdr_rx_span *span, int *start)
{
	int ret = st.on ? msg3_real_stage_save_rx(save_words) : 0;

	if (ret != 0) {
		st.on = false;
		msg3_real_stage_cancel();
	}
	*start = 0;
	ret = lte20_rx_capture_n(&cell, sf, samples, span, start);
	if (ret == 0) ret = lte20_control(span, *start, sf % 10U, req, c);
	return ret;
}

static void look_end(void)
{
	if (st.on) msg3_real_stage_restore_rx(save_words);
}

/* Look for the grant in subframe sf and send the staged frame on it. 1 sent, 0 not, or a negative errno. */
static int ul_look(uint32_t sf)
{
	const struct lte20_request req = {.rnti = a.rnti, .want = LTE20_WANT_UL | LTE20_WANT_FAST};
	struct lte20_control c;
	struct s3_lte_srb1_tb block;
	uint8_t mac[mac_max];
	const unsigned process = (sf + 4U) % 8U;
	struct esp_sdr_rx_span span;
	int start;
	int ret = control_look(sf, LTE20_CTRL2_SAMPLES, &req, &c, &span, &start);

	if (ret != 0 || !c.ul_found || !ul_seen(sf, &c.ul)) {
		if (ret == 0 || ret == -ENODATA) lte20_rx_track(&cell, sf, &span, start); /* time for it now */
		look_end();
		return 0;
	}
	const struct lte20_ul_grant *g = &c.ul;
	const int shift = (int)g->rb_start - LTE20_RENDER_OFFSET - (int)st.render;

	if (!st.on || st.sf != (sf + 4U) % 10U || g->nprb != st.nprb || g->mcs != st.mcs || g->dmrs != 0U || g->hopping ||
	    g->cqi || shift < -49 || shift > 49 ||
	    s3_lte_srb1_prepare(a.cur, process, g->ndi, s3_lte_srb1_dci_rv(g->mcs), mac, st.size, &block) < 0 ||
	    block.rv != st.block.rv || memcmp(mac, st.mac, st.size) != 0) {
		lte20_rx_track(&cell, sf, &span, start);
		look_end();
		return 0;
	}
	look_end();
	/* The shift's tail runs on CPU1 under the retune (~0.3 ms saved). */
	if (shift != 0) ret = msg3_real_stage_shift_rb_async(shift);
	const uint32_t target = (uint32_t)lte20_rx_cycle(&cell, sf + 4U) - (uint32_t)(a.ta * 125);
	const uint32_t settle = esp_sdr_retune_settle_us();
	const int32_t margin = (int32_t)(target - sdr_cycles32());

	st.on = false;
	if (ret == 0) {
		esp_sdr_fastlock_set_settle(MIN(settle, 125U));
		ret = margin > 0 ? msg3_real_fire_staged_at(target, LTE20_UL_MHZ) : -ETIME;
		esp_sdr_fastlock_set_settle(settle);
		(void)esp_sdr_set_freq(LTE20_DL_MHZ);
	}
	if (ret != 0) {
		msg3_real_stage_cancel();
		return ret;
	}
	a.last_fire = sf + 4U;
	if (block.control && a.cur == &s3_softsim_udp()->tx && a.q_end != 0U) {
		a.dl_turns = dl_turns_status; /* our DRB STATUS: the eNB's resend follows it (on the watch's phases) */
	}
	a.again &= (uint8_t)~(1U << process);
	s3_lte_srb1_transmitted(a.cur, process, &block);
	if (a.cur == &a.tx && a.tx.pdcp == a.pdcp && a.tx.submitted == a.tx.length && !block.control &&
	    a.ta_ref == 0U) {
		/* The first TA command comes 3-4 ms after the SetupComplete's last PUSCH. */
		a.ta_ref = sf + 4U + 3U; /* + 4 when the look below sees it */
	}
	/* The PHICH four subframes on is the one sure word on this block (the eNB moves on over unanswered grants). */
	const struct lte20_request feedback = {.rnti = a.rnti, .want = LTE20_WANT_UL | LTE20_WANT_DL | LTE20_WANT_FAST |
					       LTE20_WANT_PHICH, .phich_prb = g->rb_start, .phich_dmrs = g->dmrs};

	ret = control_look(sf + 8U, LTE20_CTRL2_SAMPLES, &feedback, &c, &span, &start);
	if (ret == 0 || (ret == -ENODATA && c.phich >= 0)) {
		if (c.phich == 1) s3_lte_srb1_feedback(a.cur, process, 1);
		if (c.phich == 0) a.again |= (uint8_t)(1U << process);
		if (ret == 0 && c.ul_found) (void)ul_seen(sf + 8U, &c.ul);
		if (ret == 0 && c.dl_found) a.heard = sf + 8U;
		if (ret == 0 && c.dl_found && c.dl.tbs == ta_tbs) ta_sighted(sf + 8U, false); /* a command 4 ms after the PUSCH */
		lte20_rx_track(&cell, sf + 8U, &span, start);
	}
	a.open_until = sf + 8U + open_wait_sf;
	/* A block with more behind carries our BSR: the eNB then grants 3 PRB, MCS 2 nearly every subframe for ~40 ms. */
	if (pending(a.cur) > 0U) a.burst_until = sf + 4U + burst_sf;
	return 1;
}

/* The subframes of our scheduling request resource (36.213 table 10.1.5-1). */
static bool sr_period(unsigned *period, unsigned *phase)
{
	static const struct { uint8_t first, period; } table[] = {{0, 5}, {5, 10}, {15, 20}, {35, 40}, {75, 80}};
	unsigned i = 0;

	if (!a.sr.sr_present || a.sr.index >= 155U) return false;
	while (i + 1U < ARRAY_SIZE(table) && a.sr.index >= table[i + 1U].first) i++;
	*period = table[i].period;
	*phase = (a.sr.index - table[i].first + *period - (10U * cell.sfn0) % *period) % *period;
	return true;
}

static int pucch_fire(uint32_t sf, const size_t counts[3])
{
	const uint32_t target = (uint32_t)lte20_rx_cycle(&cell, sf) - (uint32_t)(a.ta * 125);
	const int32_t wait = (int32_t)(target - sdr_cycles32()) / (int32_t)cycles_per_us - 1500;
	const uint32_t settle = esp_sdr_retune_settle_us();

	if (wait > 0) sdr_sleep_us((uint32_t)wait);
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, LTE20_UL_MHZ);

	if (ret == 0) {
		esp_sdr_tx_cpu_own();
		ret = (int32_t)(target - sdr_cycles32()) > 0 ? esp_sdr_tx_fire_frame(counts, target) : -ETIME;
		(void)esp_sdr_tx_loop_end_on(LTE20_DL_MHZ);
	}
	esp_sdr_fastlock_set_settle(settle);
	return ret;
}

/* A scheduling request (PUCCH format 1) at the next occasion if it comes by subframe `latest`. */
static void sr_send(uint32_t latest)
{
	unsigned period, phase;

	if (!sr_period(&period, &phase)) return;
	const uint32_t sf = lte20_rx_next(&cell, period, phase, 8000);

	if (sf > latest) return;

	size_t counts[3];
	const uint16_t n1 = a.sr.resource;

	st.on = false;
	msg3_real_stage_cancel();
	int ret = lte20_pucch_stage(&n1, 1, sf % 10U, false, a.ul_cfo, counts);

	if (ret == 0) ret = pucch_fire(sf, counts);
	a.last_sr = sf;
	a.noseed += a.noseed < UINT8_MAX;
}

/* One step with something to send: an SR when grants stopped, then stage for the next good subframe and look,
 * by subframe `last` at the latest. */
static void ul_step(uint32_t last)
{
	struct s3_lte_srb1_tb block;
	uint8_t mac[mac_max];
	unsigned render;
	uint32_t now = sf_after(0);

	if (now > a.last_grant + grant_quiet_sf && now > a.last_sr + sr_gap_sf) sr_send(now + sr_near_sf);
	const uint32_t from = sf_after(stage_lead_us);
	uint32_t pick = 0;
	/* Outside a burst the eNB grants us on one subframe mod 8 ("home", one HARQ process), 3 PRB, MCS 2 (or 0); the
	 * looks go there, the guess walks until a grant is seen. In a burst (our BSR) it grants nearly every subframe
	 * and regrants an unconfirmed block on its own process: the soonest subframe, and the same frame 10 ms on. */
	const bool burst = from < a.burst_until || from < a.open_until;

	a.pred_nprb = 3;
	a.pred_mcs = a.last_mcs;
	for (uint32_t sf = from; sf < from + 10U && sf <= last && pick == 0U; sf++) {
		if (!burst && sf % 8U != a.home % 8U) continue;
		if (!cqi_occasion(sf + 4U) && ul_plan(sf + 4U, &render, mac, &block) >= 0) pick = sf;
	}
	if (pick == 0) {
		sdr_sleep_ms(2);
		return;
	}
	if (ul_stage(pick + 4U) != 0) return;
	/* A look without a fire leaves the frame staged: it fits the same subframe number 10 ms on. */
	for (unsigned n = 0; ul_look(pick) == 0 && st.on && burst && n < reuse_looks; n++) {
		const uint32_t next = pick + 10U;

		if (next > last || next < sf_after(500) || cqi_occasion(next + 4U) ||
		    ul_plan(next + 4U, &render, mac, &block) != (int)st.size || render != st.render ||
		    block.rv != st.block.rv || memcmp(mac, st.mac, st.size) != 0) {
			break;
		}
		pick = next;
	}
	if (a.home < 8U) a.home = (uint8_t)((a.home + 3U) % 8U); /* not seen yet: another one */
}

/* A reply for the oldest received SRB1 PDU (or the follow-up of the last one), once the transmitter is free. */
static void answer(struct rach_dl_state *dl, uint32_t sf)
{
	struct s3_lte_srb1_event ev = {0};
	struct s3_lte_nas_dl msg = {0};
	uint8_t auth = 0;
	size_t size = 0;
	int n = 0;

	if (a.cur != &a.tx || a.tx.submitted < a.tx.length) return;
	if (a.follow) {
		if (open_blocks(&a.tx) && sf < a.open_until) return;
		n = s3_softsim_srb1_followup(&ev, dl->reply, sizeof(dl->reply));
		a.follow = false;
	} else {
		uint8_t *pdu = s3_lte_srb1_rx_peek(&dl->rx, &size);

		if (pdu == NULL) return;
		n = s3_softsim_answer_srb1(pdu, size, &ev, &msg, &auth, dl->reply, sizeof(dl->reply));
		s3_lte_srb1_rx_pop(&dl->rx);
		a.follow = n > 0 && ev.followup != S3_LTE_REPLY_NONE;
		a.released |= ev.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE;
	}
	if (n <= 0) return;
	/* The request answers what we sent before: it arrived. */
	(void)s3_lte_srb1_delivered(&a.tx);
	(void)s3_lte_srb1_queue_copy(&a.tx, dl->sdu, sizeof(dl->sdu), dl->reply, (size_t)n);
	memset(dl->reply, 0, sizeof(dl->reply));
	if (ev.reply == S3_LTE_REPLY_AUTH_RESPONSE) reach(st_auth);
	if (ev.reply == S3_LTE_REPLY_RRC_SMC_COMPLETE) reach(st_security);
	if (ev.reply == S3_LTE_REPLY_RECONFIG_COMPLETE) reach(st_bearer); /* the Attach Accept is in: address known */
}

/* One received transport block. True when it carries a timing advance command. */
static bool dl_mac(struct rach_dl_state *dl, uint32_t sf, int length)
{
	struct s3_lte_srb1_rx_result r = {.sn = -1, .ta = -1};
	(void)s3_lte_srb1_rx_mac(&dl->rx, dl->tb, (size_t)length, &r);
	const int dns = s3_softsim_udp_rx_mac(dl->tb, (size_t)length, sf - a.msg4_sf);

	if (r.ta >= 0) a.ta += r.ta - 31;
	if (r.kind != S3_LTE_SRB1_RX_NONE) reach(st_complete); /* SRB1 traffic: the eNB has our SetupComplete */
	if (r.kind == S3_LTE_SRB1_RX_STATUS && r.rlc == 0 && r.nacks == 0 && r.sn == (int)a.tx.next_sequence &&
	    a.tx.submitted == a.tx.length) {
		(void)s3_lte_srb1_delivered(&a.tx);
	}
	struct s3_lte_dl_mac mac;
	const int sdus = s3_lte_dl_mac_demux(dl->tb, (size_t)length, &mac);

	for (int i = 0; i < sdus; i++) {
		const struct s3_lte_dl_sdu *sdu = &mac.sdu[i];

		if (sdu->lcid != 2U || sdu->size < 2U || !(sdu->bytes[0] & 0x80U)) continue; /* an AMD PDU on SRB2 */
		const uint16_t sn = (uint16_t)((sdu->bytes[0] & 3U) << 8 | sdu->bytes[1]);

		a.srb2_pdus++;
		if (a.srb2_pdus == 1U || ((sn + 1U - a.srb2_next) & 1023U) < 512U) a.srb2_next = (sn + 1U) & 1023U;
		a.srb2_poll |= (sdu->bytes[0] & 0x20U) != 0U;
	}
	if (dns == 1) reach(st_reply);
	return r.ta >= 0;
}

/* The PUSCH on a TA command copy: pending data or padding, 3 PRB at the last grant's MCS, carrying the
 * HARQ-ACK. */
static void ta_row(uint32_t t)
{
	int ret;

	a.ta_row_at = t;
	a.pred_nprb = 3;
	a.pred_mcs = 0; /* the grants on the copies: mostly MCS 0 */
	a.cur->pad = true;
	ret = ul_stage(t + 4U);
	if (ret == 0) ret = ul_look(t);
	a.cur->pad = false;
	s3_lte_srb1_drop_padding(a.cur);
	if (ret == 1) a.ta_fired_at = t;
}

/* In a TA command's window until a copy is seen: control looks back to back (3-4 ms apart; copies 8 ms). */
static void ta_step(void)
{
	const struct lte20_request req = {.rnti = a.rnti, .want = LTE20_WANT_DL | LTE20_WANT_UL | LTE20_WANT_FAST};
	struct lte20_control c;
	struct esp_sdr_rx_span span;
	int start;
	const uint32_t sf = sf_after(600);

	st.on = false;
	msg3_real_stage_cancel();
	/* No frame is staged: three control symbols (a quarter of the subframes have them). */
	const int ret = control_look(sf, LTE20_CTRL_SAMPLES, &req, &c, &span, &start);
	const bool seen = ret == 0 && c.dl_found && c.dl.tbs == ta_tbs;

	if (ret == 0 && c.ul_found) (void)ul_seen(sf, &c.ul);
	if (ret == 0 && c.order) a.order_at = sf;
	if (ret == 0 && c.dl_found) a.heard = sf;
	if (ret == 0 && c.dl_found && !seen) a.dl_aim = sf + copy_sf; /* another block: its next copy */
	if (!seen) {
		if (ret == 0 || ret == -ENODATA) lte20_rx_track(&cell, sf, &span, start);
		return;
	}
	ta_sighted(sf, false);
}

static void dl_step(struct rach_dl_state *dl)
{
	const struct lte20_request req = {.rnti = a.rnti, .want = LTE20_WANT_DL | LTE20_WANT_UL};
	struct lte20_control c;
	struct esp_sdr_rx_span span;
	int start = 0;
	uint32_t sf = sf_after(1000);
	const bool watch = a.q_end != 0U;

	if (a.dl_aim >= sf && a.dl_aim < sf + copy_sf) {
		sf = a.dl_aim; /* a copy of a block a control look saw */
	} else if (watch) {
		const unsigned want = watch_phase + a.w_phase++ % watch_phases;

		sf += (want + 2U * copy_sf - (sf - a.last_fire) % copy_sf) % copy_sf;
		if (a.dl_turns != 0U) a.dl_turns--;
	} else if (((sf - a.last_dl) & 1U) == 0U && sf - a.last_dl < 16U) {
		sf++; /* the eNB repeats a block every 8 ms: an odd step between captures meets one of the copies */
	}
	a.dl_aim = 0;
	a.last_dl = sf;
	st.on = false;
	int ret = lte20_rx_capture(&cell, sf, true, &span, &start);

	if (ret == 0) ret = lte20_control(&span, start, sf % 10U, &req, &c);
	if (ret != 0) return;
	if (c.ul_found) (void)ul_seen(sf, &c.ul);
	if (c.order) a.order_at = sf;
	if (!c.dl_found) return;
	struct lte20_dl_grant g = c.dl;
	const unsigned h = g.harq & 7U;

	a.heard = sf;
	if (g.mcs >= 29U) {
		g.tbs = sf < a.dl_tbs_sf[h] + 40U ? a.dl_tbs[h] : 0U; /* an older size would make a decode that can only fail */
		g.modulation = (uint8_t)(2U * (g.mcs - 28U));
	} else {
		a.dl_tbs[h] = g.tbs;
		a.dl_tbs_sf[h] = sf;
	}
	if (a.dl_ndi[h] == g.ndi && (uint16_t)(sf - a.msg4_sf) - a.dl_ndi_sf[h] < 40U) { /* a fresh copy of a block we have */
		return;
	}
	const int length = g.unsupported || g.tbs == 0U ? -ENOTSUP :
			   lte20_pdsch(&span, start, sf % 10U, &c, &g, dl->tb, sizeof(dl->tb));

	if (length <= 0) {
		const uint32_t soon = sf_after(1000);

		/* The eNB resends the block 8 ms on (5 copies): the next copy that can still be captured. */
		for (uint32_t n = sf + copy_sf; n <= sf + 4U * copy_sf && a.dl_aim == 0U; n += copy_sf) {
			if (n >= soon) a.dl_aim = n;
		}
		if (g.tbs == ta_tbs && sf + ta_span_sf >= ta_near(sf) && sf <= ta_near(sf) + ta_span_sf) ta_sighted(sf, false);
		return;
	}
	a.dl_ndi[h] = g.ndi;
	a.dl_ndi_sf[h] = (uint16_t)(sf - a.msg4_sf);
	/* No HARQ-ACK on the PUCCH: it cost ~30 ms of captures per block and drew 16QAM/64QAM blocks that fail in the
	 * cable's precoder null. */
	if (dl_mac(dl, sf, length)) ta_sighted(sf, true);
}

/* The DNS query on the default bearer, once the Attach Complete has gone. */
static void dns_start(uint32_t sf)
{
	const uint8_t *pdu = NULL;
	const struct s3_lte_bearer *bearer = s3_softsim_bearer();

	if (a.stage >= st_dns || bearer == NULL || a.follow || a.cur != &a.tx || a.tx.submitted < a.tx.length ||
	    (open_blocks(&a.tx) && sf < a.open_until)) {
		return;
	}
	reach(st_bearer);
	int n = s3_softsim_udp_query(&pdu);

	if (n > 0) {
		s3_softsim_udp_resend_start();
		a.cur = &s3_softsim_udp()->tx;
		(void)s3_lte_srb1_queue(a.cur, pdu, (size_t)n);
	}
	reach(st_dns);
}

/* Our RLC STATUS for the downlink, when the eNB polled. */
static void status(struct rach_dl_state *dl, uint32_t sf)
{
	uint8_t pdu[S3_LTE_SRB1_CONTROL_BYTES];

	if (dl->rx.rlc.status_needed && !a.tx.control_pending) {
		const int n = s3_lte_rlc_am_status(&dl->rx.rlc, pdu, sizeof(pdu));

		if (n > 0 && s3_lte_srb1_control(&a.tx, pdu, (size_t)n) == 0) dl->rx.rlc.status_needed = false;
	}
	if (a.srb2_poll && !a.srb2.control_pending) {
		const struct s3_lte_rlc_status ack = {.ack_sn = a.srb2_next};
		const int n = s3_lte_rlc_status_encode(&ack, pdu, sizeof(pdu));

		if (n > 0 && s3_lte_srb1_control(&a.srb2, pdu, (size_t)n) == 0) a.srb2_poll = false;
	}
	if (a.cur != &a.tx && a.cur != &a.srb2 && !a.cur->control_pending && s3_softsim_udp_status_due(sf - a.msg4_sf)) {
		const int n = s3_softsim_udp_status(pdu, sizeof(pdu));

		if (n > 0 && s3_lte_srb1_control(a.cur, pdu, (size_t)n) == 0) {
			s3_softsim_udp_status_sent(pdu, (size_t)n, sf - a.msg4_sf);
		}
	}
}

static int rach20(const uint8_t *ccch, uint8_t *block, size_t cap, struct esp_sdr_rar *rar,
		  uint32_t *msg3_sf);

/* The 10 MHz reply watch (s3_lte_up_watch) from the query fully sent: early NACK of the reply's SN, RLC resends
 * and polls; only the glue is here. The downlink goes first for dl_turns_query captures. */
static void reply_watch(uint32_t sf)
{
	struct s3_lte_up *up = s3_softsim_udp();
	struct s3_lte_srb1_tx *drb = &up->tx;
	const unsigned delta = sf - a.msg4_sf;

	if (a.stage != st_dns) return;
	if (a.q_end == 0U && drb->submitted == drb->length && !(open_blocks(drb) && sf < a.open_until)) {
		a.q_end = (uint16_t)delta;
		a.dl_turns = dl_turns_query;
		(void)s3_lte_up_watch(up, delta);
	}
	/* Its poll here, its early NACK in status(), its resends below. */
	if (a.q_end != 0U) (void)s3_lte_up_poll(up, delta);
	if (drb->retx != NULL && (drb->retx->queued != 0U) != drb->retx->armed) {
		s3_lte_srb1_resend_arm(drb, drb->retx->queued != 0U);
	}
}

/* The eNB stopped serving us (TA timer ran out; it sends PDCCH orders): a random access with our C-RNTI MAC CE
 * and a short BSR brings the connection back, as the 10 MHz knock. 0 when a DCI for us followed the Msg3. */
static int knock(struct rach_dl_state *dl)
{
	const struct lte20_request req = {.rnti = a.rnti, .want = LTE20_WANT_DL | LTE20_WANT_UL | LTE20_WANT_FAST};
	struct esp_sdr_rar rar = {0};
	struct lte20_control c;
	struct esp_sdr_rx_span span;
	int start;
	uint32_t msg3 = 0;
	uint8_t bsr;
	bool ta4 = false; /* the eNB's TA command seen at Msg3 + 4 (else it came at + 3) */

	(void)s3_lte_srb1_pending(a.cur, &bsr);
	const uint8_t marker[ESP_SDR_MSG3_CCCH_BYTES] = {S3_LTE_KNOCK_MARKER, (uint8_t)(a.rnti >> 8), (uint8_t)a.rnti, bsr};

	a.knocks++;
	st.on = false;
	msg3_real_stage_cancel();
	int ret = rach20(marker, dl->tb, sizeof(dl->tb), &rar, &msg3);

	/* The answer mostly sits at Msg3 + 4: the first look there. */
	for (uint32_t sf = MAX(sf_after(600), msg3 + 4U); ret == 0 && sf < msg3 + 40U; sf = sf_after(600)) {
		ret = control_look(sf, LTE20_CTRL_SAMPLES, &req, &c, &span, &start);
		if (ret == 0 || ret == -ENODATA) lte20_rx_track(&cell, sf, &span, start);
		if (ret == 0 && (c.ul_found || c.dl_found)) {
			if (c.ul_found) (void)ul_seen(sf, &c.ul);
			ta4 = c.dl_found && c.dl.tbs == ta_tbs && sf == msg3 + 4U;
			a.heard = sf;
			break;
		}
		ret = 0;
	}
	if (ret == 0 && a.heard < msg3) ret = -ENOMSG;
	if (ret != 0) return ret;
	/* Back: the RAR's timing, both transmitters' HARQ flushed (un-ACKed RLC data offered again). */
	a.revived++;
	a.noseed = 0;
	a.home &= 7U; /* the eNB may serve the new access on another process: learn it again */
	memset(a.votes, 0, sizeof(a.votes));
	a.ta = rar.timing_advance;
	s3_lte_srb1_knocked(&a.tx);
	s3_lte_srb1_knocked(&a.srb2);
	s3_softsim_udp_knocked();
	a.again = 0;
	a.last_grant = a.heard;
	a.ta_ref = msg3 + (ta4 ? 4U : 3U); /* the command that comes with the answer */
	a.ta_seen_at = a.ta_fired_at = 0;
	return 0;
}

/* Before a knock: true when a DCI for us came in the last live_sf, or a listen (control looks) finds one now. */
static bool alive(void)
{
	const uint32_t until = sf_after(0) + live_sf;

	if (a.heard + live_sf > sf_after(0)) return true;
	for (const uint32_t was = a.heard; a.heard == was && sf_after(0) < until;) ta_step();
	return a.heard + live_sf > until;
}

static void session(struct rach_dl_state *dl, unsigned window_ms)
{
	const uint32_t end = a.msg4_sf + window_ms;

	for (;;) {
		const uint32_t sf = sf_after(0);

		if (sf >= end || a.released || a.stage == st_reply) break;
		answer(dl, sf);
		dns_start(sf);
		status(dl, sf);
		reply_watch(sf);
		/* SRB1 first; the bearer's transmitter when SRB1 has nothing. */
		struct s3_lte_srb1_tx *drb = a.stage >= st_dns ? &s3_softsim_udp()->tx : NULL;
		const bool srb = pending(&a.tx) > 0U || (again_wanted(&a.tx) && sf < a.open_until);

		a.cur = pending(&a.srb2) > 0U ? &a.srb2 : srb || drb == NULL ? &a.tx : drb;
		/* With uplink waiting, every second step still listens: the eNB drops the connection after ~0.5 s without an
		 * RLC STATUS. TA command first: a PUSCH on its copy, else listen in its window. */
		const uint32_t from = sf_after(stage_lead_us), target = ta_aim(from);

		/* Knock on a PDCCH order, or after two SRs without a DCI 0 and a listen with no DCI for us. */
		const bool order = a.order_at > a.heard;
		const bool due = a.stage >= st_complete && a.knocks < knock_max && sf > a.last_sr + sr_answer_sf &&
				 s3_lte_knock_due(a.revived, true, false, order ? 2U : a.noseed, 0, sf - a.msg4_sf,
						  window_ms);

		if (due && !order && alive()) {
			a.noseed = 0; /* alive: two more SRs before the next knock */
		} else if (due) {
			(void)knock(dl);
		} else if (target != 0U && target <= from + 2U && !cqi_occasion(target + 4U)) {
			ta_row(target);
		} else if (target != 0U && target < from + 8U) {
			sdr_sleep_us(500); /* a look would pass the time to stage it */
		} else if ((target != 0U && target < from + ta_wait_sf) || ta_listen(sf)) {
			ta_step();
		} else if (a.dl_turns == 0U && (owed(a.cur) > 0U || (again_wanted(a.cur) && sf < a.open_until)) &&
		    (sf < a.burst_until || sf < a.msg4_sf + 140U || (a.turn++ & 1U) == 0U)) {
			ul_step(target != 0U ? target - 19U : UINT32_MAX);
		} else {
			dl_step(dl);
		}
		if (a.stage < st_complete && a.tx.submitted == a.tx.length && a.tx.confirmed == a.tx.length) {
			reach(st_complete);
		}
	}
}

/* PRACH, RAR and the Msg3 (MAC PDU from ccch). 0 with *rar and the Msg3's subframe in *msg3_sf. */
static int rach20(const uint8_t *ccch, uint8_t *block, size_t cap, struct esp_sdr_rar *rar,
		  uint32_t *msg3_sf)
{
	static const uint8_t redundancy[] = {0, 2, 3, 1};
	struct lte20_control control = {0};
	struct esp_sdr_rar rars[4];
	const float prach_cfo = lte20_ul_cfo_hz(cell.cfo_hz, a.rest.dl_hz, a.rest.prach_hz);
	const uint32_t prach_sf = lte20_rx_next(&cell, 10, 1, 70000);
	const uint32_t prach_cycle = (uint32_t)lte20_rx_cycle(&cell, prach_sf);
	int ret = lte20_prach_send(rapid, LTE20_PRACH_RB, prach_cfo, prach_cycle);

	if (ret != 0) return ret;
	const uint32_t rar_sf = prach_sf + 4U;
	const int length = lte20_rx_block(&cell, rar_sf, 2, block, cap, &control);
	const int count = length > 0 ? esp_sdr_rar_parse(block, (size_t)length, rars, 4) : 0;
	int found = -1;

	for (int i = 0; i < count; i++) {
		if (rars[i].rapid == rapid) found = i;
	}
	if (found < 0) return -ENOMSG;
	*rar = rars[found];
	const unsigned riv = (rar->ul_grant >> 9) & 1023U, mcs = (rar->ul_grant >> 5) & 15U, delay = (rar->ul_grant >> 1) & 1U;
	uint32_t rb_start, rb_count;
	unsigned render_rb = 0, k;
	int shift = 0;
	uint32_t tx_sf = 0;

	ret = riv_to_rb(riv, LTE20_NPRB, &rb_start, &rb_count) ? -EINVAL : lte20_pusch_map(rb_start, rb_count, &render_rb, &shift);
	for (k = 0; ret == 0 && k < ARRAY_SIZE(redundancy); k++) {
		tx_sf = rar_sf + 6U + delay + 8U * k;
		if ((int64_t)(lte20_rx_cycle(&cell, tx_sf) - sdr_cycles64()) > 8400 * (int64_t)cycles_per_us) break;
	}
	if (ret == 0 && k == ARRAY_SIZE(redundancy)) ret = -ETIME;
	if (ret == 0) {
		const struct esp_sdr_pusch_allocation grant = {
			.rnti = rar->temp_crnti, .rb_start = render_rb, .rb_count = rb_count, .mcs = mcs,
			.slot = 2U * (tx_sf % 10U), .pci = LTE20_PCI, .bandwidth_prbs = LTE20_RENDER_PRB, .rv = redundancy[k],
		};

		ret = msg3_real_encode_request(&grant, ccch);
		if (ret == 0) ret = msg3_real_stage_begin(a.ul_cfo);
		if (ret == 0) ret = msg3_real_stage_finish();
		if (ret == 0 && shift != 0) ret = msg3_real_stage_shift_rb(shift);
	}
	if (ret == 0) {
		const uint32_t target = (uint32_t)lte20_rx_cycle(&cell, tx_sf) -
					(uint32_t)(rar->timing_advance * 125U);
		const uint32_t settle = esp_sdr_retune_settle_us();

		esp_sdr_fastlock_set_settle(MIN(settle, 125U));
		ret = (int32_t)(target - sdr_cycles32()) > 0 ? msg3_real_fire_staged_at(target, LTE20_UL_MHZ) : -ETIME;
		esp_sdr_fastlock_set_settle(settle);
		(void)esp_sdr_set_freq(LTE20_DL_MHZ);
	}
	*msg3_sf = tx_sf;
	return ret;
}

/* Random access up to the Msg4. 0 with a.rnti, a.ta, a.msg4_sf and the setup's config. */
static int access20(uint8_t *block, size_t cap)
{
	struct lte20_control control = {0};
	struct esp_sdr_rar rar = {0};
	uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES], random_id[5];
	uint32_t tx_sf = 0;
	int length, ret = lte20_rx_sync(&cell);

	/* No sync: the crystal may be 2 kHz off; once with 800 ppb less, once with 800 more. */
	for (int step = -800; ret != 0 && step <= 800; step += 1600) {
		xtal_ppb += step == -800 ? step : 2 * step;
		ret = radio_prepare(&a.rest);
		if (ret == 0) ret = lte20_rx_tune();
		if (ret == 0) ret = lte20_rx_sync(&cell);
		if (ret != 0 && step == 800) xtal_ppb -= 800;
	}
	/* The receiver removes CFO per symbol only (2 kHz costs ~5 dB CRS SNR), so the crystal correction follows the
	 * cell (PLL step 1.4 kHz at 2.6 GHz). */
	if (ret == 0 && fabsf(cell.cfo_hz) > cfo_steer_hz) {
		xtal_ppb -= (int32_t)lroundf(cell.cfo_hz * 1000.0f / LTE20_DL_MHZ);
		ret = radio_prepare(&a.rest);
		if (ret == 0) ret = lte20_rx_tune();
		if (ret == 0) ret = lte20_rx_sync(&cell);
	}
	if (ret != 0) return ret;
	uint32_t seed[2];

	a.ul_cfo = lte20_ul_cfo_hz(cell.cfo_hz, a.rest.dl_hz, a.rest.ul_hz);
	sdr_random_fill(seed, sizeof(seed));
	memcpy(random_id, seed, sizeof(random_id));
	esp_sdr_msg3_request(ccch, random_id);
	reach(st_prach);
	ret = rach20(ccch, block, cap, &rar, &tx_sf);
	if (rar.temp_crnti == 0U) return ret != 0 ? ret : -ENOMSG;
	reach(st_rar);
	a.rnti = rar.temp_crnti;
	a.ta = rar.timing_advance;
	if (ret != 0) return ret;
	reach(st_msg3);
	/* The Msg4 comes 4 or 5 subframes after the Msg3, then 4 more copies 8 apart: the looks (5-9 ms each) go to the
	 * copies by turns, then a later start, then anywhere. */
	static const uint8_t msg4_at[] = {4, 13, 20, 29, 38};

	for (unsigned i = 0; i < 12U; i++) {
		const uint32_t at = MAX(i < ARRAY_SIZE(msg4_at) ? tx_sf + msg4_at[i] : 0U, sf_after(1000));

		length = lte20_rx_block(&cell, at, a.rnti, block, cap, &control);
		if (length > 0 && esp_sdr_msg4_setup_request(block, (size_t)length, ccch, &a.sr) == 1) {
			a.msg4_sf = at;
			reach(st_msg4);
			return 0;
		}
	}
	return -ENOMSG;
}

/* One row per attempt (ret= and stage= for the collect script), and the address when there is one. */
static void report(unsigned attempt, int ret)
{
	const struct s3_lte_bearer *bearer = s3_softsim_bearer();

	con_print("a20: attempt %u ret=%d stage=%s rnti=0x%04x cfo=%d ppb=%d", attempt, ret, stage_names[a.stage], a.rnti,
		  (int)cell.cfo_hz, (int)xtal_ppb);
	if (a.stage >= st_bearer && bearer != NULL) {
		con_print("a20: bearer ip=%u.%u.%u.%u dns=%u.%u.%u.%u", bearer->ipv4[0], bearer->ipv4[1], bearer->ipv4[2],
			  bearer->ipv4[3], bearer->dns[0], bearer->dns[1], bearer->dns[2], bearer->dns[3]);
	}
}

/* n attempts, each: radio set-up, sync, random access, attach, bearer, DNS query, until the reply or window_ms
 * after the Msg4. Then the funnel line. */
void a20_attach(unsigned attempts, int gain, unsigned window_ms)
{
	unsigned reached[st_count] = {0};
	struct rach_dl_state *dl = lte_ue_get()->dl_state;

#ifndef CONFIG_MHZ20_ALLOW_TX
	con_print("a20 attach refused: transmit not allowed (menuconfig: mhz20, MHZ20_ALLOW_TX)");
	return;
#endif
	if (!s3_softsim_loaded()) {
		con_print("a20 attach: no SIM profile loaded");
		return;
	}
	for (unsigned i = 0; i < attempts; i++) {
		memset(&a, 0, sizeof(a));
		memset(&st, 0, sizeof(st));
		memset(&dl->rx, 0, sizeof(dl->rx));
		memset(a.dl_ndi, 0xff, sizeof(a.dl_ndi));
		a.cur = &a.tx;
		a.srb2.lcid = 2;
		a.pred_nprb = 3;
		a.pred_mcs = 2;
		int ret = lte_phy_mem_init();

		if (ret == 0) ret = radio_prepare(&a.rest);
		if (ret == 0) ret = lte20_rx_tune();
		(void)esp_sdr_tx_set_gain(gain);
		if (ret == 0) ret = access20(dl->tb, sizeof(dl->tb));
		if (ret == 0) {
			const int size = s3_softsim_prepare_attach(a.sr.transaction, true, a.pdcp, sizeof(a.pdcp));

			ret = size < 0 ? size : 0;
			a.tx = (struct s3_lte_srb1_tx){.pdcp = a.pdcp, .length = (size_t)MAX(size, 0), .report_buffer = true,
						       .logical_channel_group = a.sr.srb1_lcg};
			a.srb2.logical_channel_group = a.sr.srb1_lcg;
			if (a.sr.ta_present) a.ta += (int)a.sr.ta_command - 31;
			a.last_grant = a.msg4_sf + 20U;
			a.heard = a.msg4_sf;
			a.home = (uint8_t)((a.msg4_sf + 5U) % 8U); /* a guess: Msg4 + 5 */
			a.last_mcs = 2;
		}
		if (ret == 0) {
			/* The control captures' timing offset is learned on longer captures, before any frame is staged. */
			struct esp_sdr_rx_span span;
			int start;

			for (unsigned k = 0; k < 8U && !cell.cal_known[0]; k++) {
				(void)lte20_rx_capture(&cell, sf_after(400), false, &span, &start);
			}
			ret = cell.cal_known[0] ? 0 : -ENOLCK;
		}
		if (ret == 0) session(dl, window_ms);
		(void)esp_sdr_tx_set_gain(0);
		msg3_real_stage_cancel();
		reached[a.stage]++;
		report(i, ret);
		sdr_sleep_ms(300);
	}
	/* The funnel: attempts that reached each stage or a later one. */
	char line[160];
	int used = 0;

	for (unsigned s = st_prach; s < st_count; s++) {
		unsigned n = 0;

		for (unsigned k = s; k < st_count; k++) n += reached[k];
		used += snprintf(&line[used], sizeof(line) - (size_t)used, " %s=%u", stage_names[s], n);
	}
	con_print("a20: funnel attempts=%u%s", attempts, line);
}

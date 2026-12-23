/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The MIB and SIB1 of the LTE cells at one tuning (CINFO, and CBAND's last step). Receive only. The decoder in lte/ is
 * NoModem's. Included by nomodem.h.
 *
 * The search (PSS, SSS) gives each cell's frame timing in this board's esp_timer and its offset; a cell's frames then
 * come every 10 ms times (1 - offset / frequency), because the offset is this board's crystal and the timer runs from
 * the same crystal. So a subframe is captured by the clock: subframe 0 until the MIB decodes, then subframe 5 of even
 * frames (SIB1) until its CRC holds. One subframe at 20 MS/s is 20000 words: nm_capture_long_at(), two RF banks.
 *
 * Memory: area A (64 KiB) is lent to the decoder, the search's tables in it are made again afterwards; the capture is
 * IQ_BUFFER and the start of area B; the turbo decoder works in IQ_BUFFER once the words are read. */
#pragma once
#include <errno.h>
#include "nl.h"

#define NM_INFO_LEAD_US 15     /* the capture starts this long before the subframe */
#define NM_INFO_TAIL 4416u     /* words in bank 2: 20800 in all, 1040 us */
#define NM_INFO_TRIES 8
#define NM_INFO_BW 15u         /* MHz: 20 MHz carriers whole, SNR within 5 dB over the band */
/* From the search's PSS position (the burst's trigger + the position) to the same instant as the two-bank capture
 * counts time: the decimator's delay and the difference between the two starts of the engine (measured with the CRS) */
#define NM_INFO_PSS_US 1.3
/* The pilots' phase slope repeats every 1 / 90 kHz: a start that far off looks as good, but nothing decodes. */
#define NM_INFO_ALIAS_US 11.11f

static bool nm_tables_again(void) {
    pss_free();
    return nm_fft_again() == 0 && pss_init() == 0;
}

static struct esp_sdr_rx_span nm_info_span(void) {
    return (struct esp_sdr_rx_span){
        .seg = {{IQ_BUFFER, 16384u}, {(const uint32_t *)NM_BANK2, NM_INFO_TAIL}},
        .segs = 2, .count = 16384u + NM_INFO_TAIL};
}

/* A cell's frames in this board's time. */
struct nm_frames {
    double frame0_us, frame_us; /* the start of frame 0 (any frame), the length of a frame */
    float adjust_us;            /* what the CRS add to it */
};

/* Captures subframe sf of the next frame k with k % 2 == parity (-1: any); *k, and *start: its first sample. */
static bool nm_info_capture(const struct nm_frames *f, unsigned sf, int parity, int *k, int *start, int *late_us) {
    const double lead = NM_INFO_LEAD_US, offset = f->adjust_us + sf * f->frame_us / 10.0;
    const double soon = (double)esp_timer_get_time() + 6000.0;
    int n = (int)ceil((soon - f->frame0_us - offset) / f->frame_us);
    if (parity >= 0 && (n & 1) != parity) n++;
    const double at = f->frame0_us + n * f->frame_us + offset;
    const int64_t begin = (int64_t)floor(at - lead);
    *k = n;
    if (!nm_capture_long_at(NM_INFO_TAIL, 2, begin)) return false;
    *late_us = (int)(nm_long.start - begin);
    *start = (int)lround((at - (double)nm_long.start) * 20.0);
    return true;
}

static void nm_info_cell(const struct nm_cell *cell, int32_t raster_khz, int32_t tune_khz) {
    char t[240];
    size_t size;
    const int64_t t0 = esp_timer_get_time();
    if (cell->sf > 5) {
        snprintf(t, sizeof(t), "CMIB %ld %d none 0 0\n", (long)raster_khz, cell->pci); /* TDD or extended CP */
        reply(t);
        return;
    }
    uint8_t *work = nm_lend_a(&size);
    if (nl_init(work, size) != 0) {
        reply("ERR cinfo_memory\n");
        return;
    }
    nl_turbo_memory = (struct pusch_workspace){.data = (uint8_t *)IQ_BUFFER, .capacity = 65536u};
    float cfo = cell->cfo_hz;
    nl_set_cfo(cfo);
    /* The cell is on its raster point; what the tuning misses is this board's crystal. */
    const double off_hz = (tune_khz - raster_khz) * 1000.0 + cell->cfo_hz, ppm = off_hz / (raster_khz * 1000.0);
    struct nm_frames f = {.frame_us = 10000.0 * (1.0 - ppm), .adjust_us = 0.0f};
    f.frame0_us = cell->pss_us + NM_INFO_PSS_US - (13312.0 / 30.72 + cell->sf * 1000.0) * (1.0 - ppm);
    const struct esp_sdr_rx_span span = nm_info_span();
    struct nl_mib mib = {0};
    int k = 0, k_mib = 0, start = 0, late = 0, tries = 0, r = -EBADMSG;
    float best = 0.0f;
    while (tries < NM_INFO_TRIES && r != 0) {
        tries++;
        if (!nm_info_capture(&f, 0, -1, &k, &start, &late)) {
            snprintf(t, sizeof(t), "CTRY mib %d %d capture %lu %lu\n", cell->pci, tries, (unsigned long)nm_long.timeout,
                     (unsigned long)nm_long.seam);
            reply(t);
            continue;
        }
        const int64_t t1 = esp_timer_get_time();
        float coherence, left;
        const float delay = nl_crs_delay(&span, start, 0, cell->pci, 0, &coherence, &left);
        /* Later estimates count only if they are about as clear as the best one so far. */
        const bool better = coherence > 0.2f && coherence > 0.8f * best;
        if (better) {
            start += (int)lroundf(delay);
            cfo += best > 0.0f ? 0.5f * left : left;
            nl_set_cfo(cfo);
        }
        r = nl_mib_decode(&span, start, cell->pci, &mib);
        if (better) {
            f.adjust_us += delay / 20.0f;
            if (coherence > best) best = coherence;
        }
        snprintf(t, sizeof(t), "CTRY mib %d %d %d %d %.2f %.2f %d 0 0 %.0f 0 0 0 0 %lld\n", cell->pci, tries, k, late,
                 delay / 20.0f, coherence, r, left, (long long)((esp_timer_get_time() - t1) / 1000));
        reply(t);
        /* Clear pilots and no MIB twice: a repeat of the slope later (tries 3, 4), earlier (5, 6), as found (7, 8). */
        if (r != 0 && best > 0.4f && tries % 2 == 0)
            f.adjust_us += tries == 2 ? NM_INFO_ALIAS_US : tries == 4 ? -2.0f * NM_INFO_ALIAS_US : NM_INFO_ALIAS_US;
    }
    if (r != 0) {
        snprintf(t, sizeof(t), "CMIB %ld %d none %d %lld\n", (long)raster_khz, cell->pci, tries,
                 (long long)((esp_timer_get_time() - t0) / 1000));
        reply(t);
        return;
    }
    k_mib = k;
    snprintf(t, sizeof(t), "CMIB %ld %d %d %d %d %d %d %d %d %lld\n", (long)raster_khz, cell->pci, mib.nprb, mib.ports,
             mib.phich_res, mib.phich_ext ? 1 : 0, mib.sfn, mib.agree, tries,
             (long long)((esp_timer_get_time() - t0) / 1000));
    reply(t);
    uint8_t block[300];
    const int64_t t2 = esp_timer_get_time();
    r = nl_cell_set(cell->pci, &mib);
    tries = 0;
    const int parity = (k_mib + mib.sfn) & 1; /* k with an even frame number */
    while (r == 0 && tries < NM_INFO_TRIES) {
        tries++;
        if (!nm_info_capture(&f, 5, parity, &k, &start, &late)) {
            snprintf(t, sizeof(t), "CTRY sib1 %d %d capture %lu %lu\n", cell->pci, tries,
                     (unsigned long)nm_long.timeout, (unsigned long)nm_long.seam);
            reply(t);
            continue;
        }
        const int64_t t1 = esp_timer_get_time();
        float coherence;
        const float delay = nl_crs_delay(&span, start, 5, cell->pci, mib.nprb, &coherence, NULL);
        if (coherence > 0.2f && fabsf(delay) < 40.0f) {
            start += (int)lroundf(delay);
            f.adjust_us += 0.5f * delay / 20.0f;
        }
        struct nl_block b;
        const int n = nl_sib1_read(&span, start, block, sizeof(block), &b);
        snprintf(t, sizeof(t), "CTRY sib1 %d %d %d %d %.2f %.2f %d %d %.2f %.1f %d %d %d %d %lld\n", cell->pci, tries,
                 (int)((mib.sfn + k - k_mib) & 1023), late, delay / 20.0f, coherence, n, b.cfi, b.pcfich, b.snr_db,
                 b.mcs, b.nprb, b.tbs, b.rv, (long long)((esp_timer_get_time() - t1) / 1000));
        reply(t);
        struct sib1_info si;
        if (n > 0 && sib1_cell(block, n, &si) == 0) {
            snprintf(t, sizeof(t), "CSIB1 %ld %d %u %u %d %d ", (long)raster_khz, cell->pci, si.tac, si.cell_id,
                     si.barred ? 1 : 0, si.band);
            reply(t);
            for (int i = 0; i < si.nplmn; i++) {
                snprintf(t, sizeof(t), "%s%03d-%0*d", i ? "," : "", si.plmn[i].mcc, si.plmn[i].mnc_digits,
                         si.plmn[i].mnc);
                reply(t);
            }
            reply(" ");
            for (int i = 0; i < n; i++) {
                snprintf(t, sizeof(t), "%02x", block[i]);
                reply(t);
            }
            snprintf(t, sizeof(t), " %d %lld\n", tries, (long long)((esp_timer_get_time() - t2) / 1000));
            reply(t);
            return;
        }
        if (n == -ENOMEM) r = n;
    }
    snprintf(t, sizeof(t), "CSIB1 %ld %d none %d %d %lld\n", (long)raster_khz, cell->pci, r, tries,
             (long long)((esp_timer_get_time() - t2) / 1000));
    reply(t);
}

/* want: a PCI, or -1 for every cell identified, also once and weakly: the MIB's CRC is the better proof. The tuning
 * stays, the bandwidth is the caller's to restore. Returns true when the host asked to stop. */
static bool nm_info(unsigned rounds, unsigned shifts, int want, int32_t raster_khz, int32_t tune_khz) {
    const int64_t begin = esp_timer_get_time();
    struct nm_cell cells[NM_CELLS];
    unsigned ncells = 0, read = 0;
    char t[80];
    snprintf(t, sizeof(t), "CINFO AT %ld %ld\n", (long)raster_khz, (long)tune_khz);
    reply(t);
    nm_set_bandwidth(11);
    bool stop = nm_scan(rounds, 3, 4, 1300, shifts, cells, &ncells, (float)(tune_khz - raster_khz) * 1000.0f);
    nm_set_bandwidth(NM_INFO_BW);
    for (unsigned i = 0; i < ncells && !stop; i++) {
        if (want >= 0 && cells[i].pci != want) continue;
        nm_info_cell(&cells[i], raster_khz, tune_khz);
        read++;
        stop = burst_serial_stop_requested();
    }
    bool ok;
    nm_return_a(nm_tables_again, &ok); /* does nothing if no cell needed the decoder */
    if (!ok) {
        nm_ready = false; /* the next search command fails with ERR nomodem_memory: reset the board */
        reply("ERR cinfo_tables\n");
    }
    snprintf(t, sizeof(t), "CINFO END %u %lld\n", read, (long long)((esp_timer_get_time() - begin) / 1000));
    reply(t);
    return stop;
}

/* CINFO: at the current tuning; the raster point is the nearest 100 kHz. */
static void nm_info_here(unsigned rounds, unsigned shifts, int want) {
    const struct nm_rx_state saved = nm_rx_save();
    const int32_t tune = (int32_t)frequency_mhz * 1000 + nm_offset_khz, raster = (tune + 50) / 100 * 100;
    nm_info(rounds, shifts, want, raster, tune);
    nm_rx_restore(&saved);
}

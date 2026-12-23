/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoModem's LTE cell search on the ESP32-C5, as commands of the ESP-SDR firmware. Receive only: the code tunes the
 * receiver, sets its gain and filter, and captures; nothing here transmits. families/c5_c6_c61/receiver.c includes
 * this file when the firmware is built with -DNOMODEM_SCAN=ON (nomodem.cmake).
 *
 * The commands (a line of text each; the answers are lines of text too). All but CSELF, CSMEM and FOFS need a fixed
 * gain first (GAIN MANUAL <n>). A byte from the host stops a scan after the current burst.
 *
 * CBAND <start_mhz> <stop_mhz> [<rounds> <shifts> [<captures> [<info>]]]          default: 4 2 16 1
 *     Finds the LTE cells of a band. First CSWEEP, then the cell search of CSCAN (10 MS/s, BANDWIDTH 11, 4 bursts
 *     1300 us apart per round) at the places a carrier can be, 48 at most, in this order: each edge pair; next to
 *     each carrier with a cell, channel edge to channel edge (20, 15, 10, 5 MHz), where the spectrum has room; the
 *     ends of each occupied block (two raster points each); in a block with room for more carriers of that width, the
 *     places one, two, ... widths further in from each end (tiles: the cell at an end can be too weak to find). A
 *     place whose channel overlaps a carrier with a cell is left out. Each place is tuned to its raster point plus
 *     the LO error that the last cell showed; before the first cell, an edge pair to its centre as the sweep measured
 *     it (an LTE carrier is on the 100 kHz raster, so the distance is this board's LO error, to about +-15 kHz) and
 *     the other places to the raster point. shifts: the offsets to search, +-shifts x 4.88 kHz. 2 (cells up to about
 *     +-15 kHz off) is enough for an LO error of a few ppm; a board with a larger error needs more (11 at most). Per
 *     search:
 *       CSEARCH <k> <raster_khz> rounds <r> shifts <s> tune <tune_khz> bw <mhz> from <pair|chain|end|tile>
 *       CSI ...                                                        as CSCAN; offsets from the tuning
 *       CELL <k> <raster_khz> <pci> <definite> <weak> <best_sss> <offset_hz>
 *                      per cell: how many bursts showed it clearly and weakly, its offset from the raster point
 *       CSEARCH END <k> <raster_khz> <cells> <ms>
 *     Then the image check: 10 MS/s folds +-10 and +-20 MHz onto the tuning (the filter takes only 8 to 20 dB off
 *     there). Where the same cell is found 10 or 20 MHz apart, both places are searched again at 8 MS/s, up to 3
 *     times until the cell is found:
 *       CCHECK <raster_khz> ... rate 8 look <n>, CCELL -1 ... (as CELL), CCHECK END <raster_khz> <cells> <ms>
 *       CIMAGE <raster_khz> <pci> <source_raster_khz> <likely|unsure>
 *                      not found again where the other one is. likely: its best SSS at 10 MS/s was below half of the
 *                      other's. unsure: a weak real cell, or the image of a very strong one
 *     With info 1, each place with a cell is searched again and read as CINFO does, also the likely images: an image
 *     has the SIB1 of the carrier it comes from, a real carrier has its own.
 *       CBAND DROPPED <n>                                              only if the queue of places was full
 *       CBAND END <searches> <cells> <images> <ms>                     images: the likely ones
 * CINFO <rounds> <shifts> [<pci>]
 *     Reads the MIB and SIB1 of the cells at the current tuning: the search of CBAND, then for every cell identified,
 *     also once and weakly (or only <pci>), whole subframes at 20 MS/s, BANDWIDTH 15 (nm_info.h). FDD with the normal
 *     cyclic prefix; SIB1 of cells with 2 or 4 antenna ports. A MIB that decodes (CRC) proves the cell better than
 *     the SSS; a weak identification without one is often no cell.
 *       CINFO AT <raster_khz> <tune_khz>, then the search's lines as in CSCAN
 *       CTRY <mib|sib1> <pci> <try> <frame> <late_us> <delay_us> <coherence> <result> <cfi> <pcfich> <snr_db> <mcs>
 *            <prbs> <tbs> <rv> <ms>
 *                      per try. result: 0 or a length, else -errno. For the MIB, <snr_db> is the offset in Hz that was
 *                      left, and the fields without a meaning are 0
 *       CTRY <mib|sib1> <pci> <try> capture <timeout> <seam>           the capture failed
 *       CMIB <raster_khz> <pci> <prbs> <ports> <phich_resource> <phich_extended> <sfn> <fit_%> <tries> <ms>
 *       CMIB <raster_khz> <pci> none <tries> <ms>                      0 tries: TDD or the extended cyclic prefix
 *       CSIB1 <raster_khz> <pci> <tac> <cell_identity> <barred> <band> <plmn,...> <block in hex> <tries> <ms>
 *       CSIB1 <raster_khz> <pci> none <errno> <tries> <ms>
 *       CINFO END <cells> <ms>
 *     SIB1 says where the board is: keep the output private.
 * CSWEEP <start_mhz> <stop_mhz> [<captures>]
 *     Finds LTE carriers in the spectrum (nm_sweep.h; NoModem tries every 100 kHz raster point instead, which takes
 *     hours on this chip). LO every 5 MHz from start to stop or just past it (140 MHz at most), 20 MS/s, BANDWIDTH
 *     15; per LO <captures> captures (1-16, default 16), each the mean of 15 Hann-windowed 1024-point power spectra
 *     (19.53 kHz bins), and per bin the highest of the captures: a TDD carrier sends in some captures only, and a
 *     carrier with little traffic fills other resource blocks each time. Each bin of the composite comes from the
 *     nearest LO (+-6 MHz at most; the LO's own +-2 bins from a neighbour). Then a 5-bin median, the edges (the
 *     median of the next 8 bins differs from that of the previous 8 by 5 dB or more), the carriers (a rising and a
 *     falling edge as far apart as an LTE occupied bandwidth: 18.015, 13.515, 9.015, 4.515, 2.715, 1.095 MHz, +-150
 *     kHz; the widest first, not overlapping) and the occupied blocks (6 dB or more over the floor, gaps below 500
 *     kHz joined, 4 MHz or longer).
 *       CSWEEP BEGIN ..., CSWLO <i> <mhz> <spectra> <ms> per LO
 *       CSPECP <khz> 500 <dB> x16                                      the composite in blocks of 500 kHz
 *       CEDGE <rise|fall> <hz> <step_db> <left_db> <right_db>
 *       CARRIER <k> <center_hz> <bw_mhz> <low_hz> <high_hz> <step_db> <level_db> <floor_db>
 *       CBLOCK <k> <low_hz> <high_hz>
 *       CSWEEP END <carriers> <ms>
 * CSCAN <rounds> <rate> <bursts> <step_us> <shifts>
 *     NoModem's search at the current tuning, gain and filter. Per round <bursts> captures <step_us> apart modulo 5
 *     ms (at 8 MS/s, 3 x 1700 us covers every PSS with its SSS). Each burst is decimated to 1 MS/s (CIC2 / 80, 40,
 *     20, 10, 8 for rate 0..4) and searched in windows of 1024 samples; each root at CS_PSS_MIN or more goes through
 *     cs_identify.
 *       CSB <round> <k> <window> <t_ms> <dbfs> <best> {<metric> <cfo> <pos>} x 3 <search_ms>
 *       CSI <round> <k> <window> <nid2> <pss> <cfo> <pos> <sss> <second> <pci> <sf> <layout> <half> <sure> <ms>
 *       CSCAN END <rounds> <bursts> <ms>
 * CSELF <cells> <noise>
 *     NoModem's selftest at 8 MS/s, no radio: <cells> synthetic cells (the first half at +10 dB SNR, the rest at -3
 *     dB) and <noise> bursts of noise. A CSELFCASE line per cell, then CSELF <cells> <wrong> <phantoms> <search_ms>
 *     <identify_ms> (means per burst).
 * CSMEM: memory left in the two areas, the heap, and the part of the search task's stack never used.
 * FOFS <khz>, FOFS?: an offset of the LO from FREQ, -500 to 500.
 *
 * Speed: the C5 has no FPU. The FFT uses integers (nm_fft.c), and NoModem's search has local changes for speed
 * (nomodem.patch): the results are the same to rounding.
 * Memory: nm_port.c. */
#pragma once
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "c5_capture.h"
#include "cell_search.h"
#include "nm_port.h"

#define NM_WIN 1024
#define NM_WIN_STEP (NM_WIN - 160) /* pss_search uses at most 1024 samples; a PSS with its SSS spans 138 */
#define NM_X_MAX (IQ_WORDS / 8 + 2) /* complex samples after CIC2 / 8 */
#define NM_STACK 12288
_Static_assert(2 * sizeof(float) * 2 * NM_X_MAX >= NM_LONG_MAX * 4u, "bank 2's words must stay inside nm_x0 and nm_x1");

enum nm_kind { NM_SELF, NM_SCAN, NM_SWEEP, NM_BAND, NM_INFO };
static bool nm_ready;
static float *nm_x0, *nm_x1; /* the start of area B */
static TaskHandle_t nm_main_task, nm_worker_task;
static StaticTask_t nm_worker_tcb;
static struct {
    enum nm_kind kind;
    unsigned a[6];
} nm_job;

static unsigned nm_decimation(unsigned rate) {
    static const unsigned d[5] = {80, 40, 20, 10, 8};
    return rate < 5 ? d[rate] : 0;
}

static float nm_dbfs(const uint32_t *w, unsigned n) {
    int64_t si = 0, sq = 0;
    uint64_t ss = 0;
    for (unsigned k = 0; k < n; k++) {
        const int i = (int32_t)(w[k] << 12) >> 22, q = (int32_t)(w[k] << 22) >> 22;
        si += i;
        sq += q;
        ss += (uint64_t)((int64_t)i * i + (int64_t)q * q);
    }
    const double mi = (double)si / n, mq = (double)sq / n;
    return (float)(10.0 * log10(((double)ss / n - mi * mi - mq * mq) / 262144.0 + 1e-12));
}

static void nm_selftest(unsigned cells, unsigned noise_bursts) {
    static const float cfos[5] = {-45000, -12300, 0, 17400, 45000}, snrs[2] = {10, -3};
    uint32_t *w = (uint32_t *)IQ_BUFFER, seed = 7;
    const int burst_n = (int)IQ_WORDS;
    unsigned bad = 0, cases = 0, phantoms = 0;
    int64_t t_search = 0, t_ident = 0;
    char t[200];
    for (int s = 0; s < 2; s++) {
        const unsigned count = s ? cells - (cells + 1) / 2 : (cells + 1) / 2;
        for (unsigned i = 0; i < count; i++, cases++) {
            const int pci = (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 504, sf = i % 2 ? 5 : 0;
            /* the PSS within pss_search's first 1024 samples, as the PC driver's selftest */
            const int span = (int)fminf(13000.0f, 957e-6f * CS_RAW_HZ - 2000.0f);
            const int at = 2000 + (int)((seed = seed * 1664525U + 1013904223U) >> 8) % span;
            const float cfo = cfos[i % 5], noise = 150.0f / sqrtf(2.0f) * powf(10.0f, -snrs[s] / 20.0f);
            cs_synth_words(w, burst_n, at, pci, sf, cfo, 150.0f, noise, &seed);
            const int64_t t0 = esp_timer_get_time();
            struct pss_hit h;
            const int n0 = cs_decimate(w, burst_n, 0, nm_x0);
            pss_search(nm_x0, n0, CS_SHIFTS_WIDE, &h);
            const int64_t t1 = esp_timer_get_time();
            const int n1 = cs_decimate(w, burst_n, CS_DEC / 2, nm_x1);
            struct cs_ident id;
            const int ok = cs_identify(nm_x0, n0, nm_x1, n1, h.cand[h.best], &id);
            const int64_t t2 = esp_timer_get_time();
            t_search += t1 - t0;
            t_ident += t2 - t1;
            const bool good = ok && id.pci == pci && id.sss.sf == sf && fabsf(id.pss.cfo_hz - cfo) < 1500.0f;
            bad += !good;
            snprintf(t, sizeof(t),
                     "CSELFCASE %u snr %+.0f pci %d sf %d cfo %+.0f -> pci %d sf %d cfo %+.0f pss %.2f sss %.2f %s "
                     "%lld %lld\n",
                     cases, snrs[s], pci, sf, cfo, id.pci, id.sss.sf, id.pss.cfo_hz, id.pss.metric, id.sss.metric,
                     good ? "ok" : "BAD", (long long)((t1 - t0) / 1000), (long long)((t2 - t1) / 1000));
            reply(t);
        }
    }
    for (unsigned i = 0; i < noise_bursts; i++) {
        cs_synth_words(w, burst_n, 0, 0, 0, 0, 0, 80.0f, &seed);
        struct pss_hit h;
        struct cs_ident id;
        const int n0 = cs_decimate(w, burst_n, 0, nm_x0), n1 = cs_decimate(w, burst_n, CS_DEC / 2, nm_x1);
        pss_search(nm_x0, n0, CS_SHIFTS_WIDE, &h);
        phantoms += cs_identify(nm_x0, n0, nm_x1, n1, h.cand[h.best], &id) != 0;
    }
    snprintf(t, sizeof(t), "CSELF %u %u %u %lld %lld\n", cases, bad, phantoms,
             (long long)(cases ? t_search / cases / 1000 : 0), (long long)(cases ? t_ident / cases / 1000 : 0));
    reply(t);
}

struct nm_cell {
    int16_t pci;
    uint16_t definite, weak;
    float best_sss, offset_sum;
    /* of the identification with the best SSS: its offset from the tuning, the frame half's subframe (0, 5; 0xff: TDD
     * or extended cyclic prefix), and when the PSS's useful part began (esp_timer, us: the burst's trigger + the
     * position; NM_INFO_PSS_US more at the antenna) */
    float cfo_hz;
    uint8_t sf;
    double pss_us;
};
#define NM_CELLS 16

/* Counts one identification in the table: sure cells with an offset within +-50 kHz (NoModem's raster rule) of the
 * raster point (base_hz: the tuning's distance from it), each PCI once per burst (the windows overlap). */
static void nm_count_cell(struct nm_cell *cells, unsigned *ncells, int16_t *seen, unsigned *nseen,
                          const struct cs_ident *id, int sure, float base_hz, double window_us) {
    const float offset = base_hz + id->pss.cfo_hz;
    if (!sure || fabsf(offset) > 50000.0f) return;
    for (unsigned j = 0; j < *nseen; j++)
        if (seen[j] == id->pci) return;
    if (*nseen < 8) seen[(*nseen)++] = (int16_t)id->pci;
    unsigned c = 0;
    while (c < *ncells && cells[c].pci != id->pci) c++;
    if (c == *ncells) {
        if (*ncells >= NM_CELLS) return;
        cells[c] = (struct nm_cell){.pci = (int16_t)id->pci};
        (*ncells)++;
    }
    if (sure == 2)
        cells[c].definite++;
    else
        cells[c].weak++;
    if (id->sss.metric > cells[c].best_sss) {
        cells[c].best_sss = id->sss.metric;
        cells[c].cfo_hz = id->pss.cfo_hz;
        cells[c].sf = id->sss.layout == CS_FDD_NORMAL ? (uint8_t)id->sss.sf : 0xff;
        cells[c].pss_us = window_us + id->pss.pos + (id->half ? 0.5 : 0.0); /* CS_FS is 1 MS/s */
    }
    cells[c].offset_sum += offset;
}

/* Returns true when the host asked to stop. With a cell table (CBAND) there are no CSB, BEGIN and END lines. */
static bool nm_scan(unsigned rounds, unsigned rate, unsigned bursts, unsigned step_us, unsigned shifts,
                    struct nm_cell *cells, unsigned *ncells, float base_hz) {
    const int d = (int)nm_decimation(rate);
    const int64_t begin = esp_timer_get_time();
    unsigned captured = 0;
    char t[240];
    if (!cells) {
        snprintf(t, sizeof(t), "CSCAN BEGIN mhz %u d %d shifts %u bursts %u step_us %u\n", frequency_mhz, d, shifts,
                 bursts, step_us);
        reply(t);
    }
    bool stop = false;
    for (unsigned r = 0; r < rounds && !stop; r++) {
        const int64_t ref = esp_timer_get_time() + 5000;
        for (unsigned k = 0; k < bursts && !stop; k++) {
            int64_t at = ref + (int64_t)k * step_us, start;
            while (at < esp_timer_get_time() + 3000) at += 5000;
            if (!nm_capture_at(IQ_WORDS, rate, at, &start)) {
                snprintf(t, sizeof(t), "CSB %u %u error capture\n", r, k);
                reply(t);
                continue;
            }
            captured++;
            const double trigger_us = nm_trigger_us;
            int16_t seen[8];
            unsigned nseen = 0;
            const float dbfs = nm_dbfs(IQ_BUFFER, IQ_WORDS);
            const int n0 = cs_decimate_by(IQ_BUFFER, IQ_WORDS, d, 0, nm_x0);
            int n1 = 0;
            for (int s = 0; s == 0 || s + CS_PSS_LEN + 71 < n0; s += NM_WIN_STEP) {
                const int m0 = n0 - s < NM_WIN ? n0 - s : NM_WIN;
                struct pss_hit h;
                const int64_t t0 = esp_timer_get_time();
                pss_search(nm_x0 + 2 * s, m0, (int)shifts, &h);
                const int64_t t1 = esp_timer_get_time();
                if (!cells) {
                    snprintf(t, sizeof(t), "CSB %u %u %d %lld %.1f %d %.3f %.0f %d %.3f %.0f %d %.3f %.0f %d %lld\n", r,
                             k, s, (long long)((start - begin) / 1000), dbfs, h.best, h.cand[0][0].metric,
                             h.cand[0][0].cfo_hz, h.cand[0][0].pos, h.cand[1][0].metric, h.cand[1][0].cfo_hz,
                             h.cand[1][0].pos, h.cand[2][0].metric, h.cand[2][0].cfo_hz, h.cand[2][0].pos,
                             (long long)((t1 - t0) / 1000));
                    reply(t);
                }
                for (int root = 0; root < 3; root++) {
                    if (h.cand[root][0].metric < CS_PSS_MIN) continue;
                    if (!n1) n1 = cs_decimate_by(IQ_BUFFER, IQ_WORDS, d, d / 2, nm_x1);
                    const int m1 = n1 - s < NM_WIN ? n1 - s : NM_WIN;
                    struct cs_ident id;
                    const int64_t t2 = esp_timer_get_time();
                    const int sure = cs_identify(nm_x0 + 2 * s, m0, nm_x1 + 2 * s, m1, h.cand[root], &id);
                    const int64_t t3 = esp_timer_get_time();
                    snprintf(t, sizeof(t), "CSI %u %u %d %d %.3f %.0f %d %.3f %.3f %d %d %d %d %d %lld\n", r, k, s,
                             root, id.pss.metric, id.pss.cfo_hz, id.pss.pos, id.sss.metric, id.sss.second, id.pci,
                             id.sss.sf, (int)id.sss.layout, id.half ? 1 : 0, sure, (long long)((t3 - t2) / 1000));
                    reply(t);
                    if (cells) nm_count_cell(cells, ncells, seen, &nseen, &id, sure, base_hz, trigger_us + s);
                }
            }
            stop = burst_serial_stop_requested();
        }
    }
    if (!cells) {
        snprintf(t, sizeof(t), "CSCAN END %u %u %lld\n", rounds, captured,
                 (long long)((esp_timer_get_time() - begin) / 1000));
        reply(t);
    }
    return stop;
}

#include "nm_info.h"
#include "nm_sweep.h"

static void nm_worker(void *arg) {
    (void)arg;
    const unsigned *a = nm_job.a;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        switch (nm_job.kind) {
        case NM_SELF:
            nm_selftest(a[0], a[1]);
            break;
        case NM_SCAN:
            nm_scan(a[0], a[1], a[2], a[3], a[4], NULL, NULL, 0.0f);
            break;
        case NM_SWEEP: {
            const struct nm_rx_state saved = nm_rx_save();
            nm_sweep(a[0], a[1], a[4]);
            nm_rx_restore(&saved);
            break;
        }
        case NM_BAND:
            nm_band(a[0], a[1], a[2], a[3], a[4], a[5] != 0);
            break;
        case NM_INFO:
            nm_info_here(a[0], a[1], (int)a[2]);
            break;
        }
        xTaskNotifyGive(nm_main_task);
    }
}

static bool nm_setup(void) {
    if (nm_ready) return true;
    if (nm_worker_task) return false; /* the tables were lost (nm_info): reset the board */
    if (nm_fft_init() != 0 || pss_init() != 0) return false;
    nm_x0 = nm_alloc_b(16, sizeof(float) * 2 * NM_X_MAX);
    nm_x1 = nm_alloc_b(16, sizeof(float) * 2 * NM_X_MAX);
    StackType_t *stack = nm_alloc_b(16, NM_STACK);
    if (!nm_x0 || !nm_x1 || !stack || !nm_sweep_alloc()) return false;
    nm_worker_task = xTaskCreateStatic(nm_worker, "nomodem", NM_STACK, NULL, tskIDLE_PRIORITY + 2, stack,
                                       &nm_worker_tcb);
    nm_ready = nm_worker_task != NULL;
    return nm_ready;
}

/* Runs a job on the worker (its stack is large enough for the search) and waits for it. */
static void nm_run(enum nm_kind kind, const unsigned *a) {
    nm_main_task = xTaskGetCurrentTaskHandle();
    nm_job.kind = kind;
    memcpy(nm_job.a, a, sizeof(nm_job.a));
    xTaskNotifyGive(nm_worker_task);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

static bool nm_sweep_args(const unsigned *a) {
    return a[1] >= a[0] && a[1] - a[0] <= 140 && a[4] && a[4] <= NM_SW_CAPS_MAX;
}

/* true: the line was one of the scanner's commands. */
static bool nomodem_command(const char *line) {
    char x, t[96];
    int khz;
    if (!strcmp(line, "FOFS?")) {
        snprintf(t, sizeof(t), "FOFS %d\n", nm_offset_khz);
        reply(t);
        return true;
    }
    if (sscanf(line, "FOFS %d %c", &khz, &x) == 1) {
        if (khz < -500 || khz > 500) {
            reply("ERR fofs_range\n");
            return true;
        }
        nm_offset_khz = khz;
        rx_ready = false;
        prepare_rx();
        reply("OK\n");
        return true;
    }
    if (!strcmp(line, "CSMEM")) {
        snprintf(t, sizeof(t), "CSMEM ready %d left_a %u left_b %u heap %u stack_free %u\n", nm_ready ? 1 : 0,
                 (unsigned)nm_left_a(), (unsigned)nm_left_b(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                 nm_worker_task ? (unsigned)uxTaskGetStackHighWaterMark(nm_worker_task) : 0u);
        reply(t);
        return true;
    }
    unsigned a[6] = {0, 0, 4, 2, NM_SW_CAPS, 1};
    enum nm_kind kind;
    bool ok;
    int got;
    if (!strncmp(line, "CSELF ", 6)) {
        kind = NM_SELF;
        ok = sscanf(line, "CSELF %u %u %c", &a[0], &a[1], &x) == 2 && a[0] <= 1000 && a[1] <= 1000;
    } else if (!strncmp(line, "CSCAN ", 6)) {
        kind = NM_SCAN;
        ok = sscanf(line, "CSCAN %u %u %u %u %u %c", &a[0], &a[1], &a[2], &a[3], &a[4], &x) == 5 && a[0] &&
             a[0] <= 100000 && a[1] <= 4 && a[2] && a[2] <= 64 && a[3] <= 1000000 && a[4] && a[4] <= 11;
    } else if (!strncmp(line, "CSWEEP ", 7)) {
        kind = NM_SWEEP;
        got = sscanf(line, "CSWEEP %u %u %u %c", &a[0], &a[1], &a[4], &x);
        ok = (got == 2 || got == 3) && nm_sweep_args(a);
    } else if (!strncmp(line, "CBAND ", 6)) {
        kind = NM_BAND;
        got = sscanf(line, "CBAND %u %u %u %u %u %u %c", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &x);
        ok = (got == 2 || (got >= 4 && got <= 6)) && a[2] && a[2] <= 1000 && a[3] && a[3] <= 11 && a[5] <= 1 &&
             nm_sweep_args(a);
    } else if (!strncmp(line, "CINFO ", 6)) {
        kind = NM_INFO;
        got = sscanf(line, "CINFO %u %u %u %c", &a[0], &a[1], &a[2], &x);
        ok = (got == 2 || got == 3) && a[0] && a[0] <= 1000 && a[1] && a[1] <= 11 && a[2] <= 503;
        if (got == 2) a[2] = ~0u; /* every cell */
    } else
        return false;
    if (!ok)
        reply("ERR nomodem_args\n");
    else if (kind != NM_SELF && gain_mode != GAIN_MANUAL)
        reply("ERR manual_gain_first\n");
    else if (!nm_setup())
        reply("ERR nomodem_memory\n");
    else
        nm_run(kind, a);
    return true;
}

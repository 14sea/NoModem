/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* CSWEEP and CBAND, which NoModem does not have: the carriers from the spectrum first, then the cell search only where
 * a carrier can be. Receive only. Included by nomodem.h, which describes the commands and the lines. */
#pragma once

#define NM_SW_RATE 2u     /* 20 MS/s */
#define NM_SW_BW 15u      /* MHz */
#define NM_SW_STEP_MHZ 5u /* 256 bins exactly: every LO's bins fall on the composite grid */
#define NM_SW_KUSE 307    /* bins: +-6.0 MHz of the LO */
#define NM_SW_KDC 2       /* DC and LO leakage: from a neighbouring LO */
#define NM_SW_CAPS 16u    /* captures per LO when the command does not say */
#define NM_SW_CAPS_MAX 16u
#define NM_SW_BINS 8000 /* composite: 156 MHz */
#define NM_EDGE_W 8     /* bins each side */
#define NM_EDGE_T 500   /* centi-dB */
#define NM_EDGES 64
#define NM_CARRIERS 16
#define NM_OCC_T 600  /* centi-dB over the floor: occupied (the blocks) */
#define NM_ROOM_T 300 /* centi-dB over the floor: room for a neighbouring carrier */
#define NM_BLOCKS 16
#define NM_HYPQ 256     /* places queued for a search */
#define NM_SEARCHES 48  /* cell searches per CBAND at most */
#define NM_FOUND 32     /* cells kept for the image check */
#define NM_LOOKS 3      /* image check: searches at 8 MS/s at one place at most */
#define NM_IMAGE_SSS 0.5f /* image check: an image's best SSS at 10 MS/s is below this part of its source's */
#define NM_NO_DATA INT16_MIN
#define NM_BIN_HZ (20e6 / 1024)

struct nm_edge {
    float pos; /* bins */
    int16_t step, left, right; /* centi-dB */
    int8_t sign;
};
struct nm_carrier {
    double center, low, high;
    float bw;
    int16_t step, level;
};
struct nm_sweep_geom {
    double lo0, f0; /* the first LO; the composite's bin 0 */
    unsigned los;
    int bins;
};
struct nm_block {
    double low, high; /* Hz */
};
enum { NM_FROM_PAIR, NM_FROM_CHAIN, NM_FROM_END, NM_FROM_TILE, NM_TAKEN }; /* the order of the searches */
struct nm_hyp {
    int32_t raster_khz, tune_khz; /* tune_khz 0: the raster point plus the LO error found so far */
    float bw;
    int16_t group; /* a block end (2 x block, +1 for the high end): one search of the group with a cell is enough */
    uint8_t kind;
};
struct nm_found {
    int32_t raster_khz, tune_khz;
    int16_t pci;
    uint16_t definite, weak;
    float sss;
};

static const float nm_bw[6] = {20, 15, 10, 5, 3, 1.4f};
static const double nm_occ[6] = {18.015e6, 13.515e6, 9.015e6, 4.515e6, 2.715e6, 1.095e6}; /* LTE occupied */
static const char *const nm_from[4] = {"pair", "chain", "end", "tile"};

static int16_t *nm_spec; /* the composite, centi-dB (area B); after the sweep its 5-bin median */
static struct nm_edge *nm_edges;
static struct nm_carrier *nm_cars;
static struct nm_block *nm_blocks;
static struct nm_hyp *nm_hyps;
static struct nm_found *nm_found;
static int32_t *nm_done; /* NM_SEARCHES raster points searched, then 2 x NM_SEARCHES: kHz ranges with a cell */
static struct {
    double f0;
    int bins, floor_cdb, edges, blocks;
} nm_sw; /* the last sweep */

static bool nm_sweep_alloc(void) {
    nm_spec = nm_alloc_b(4, sizeof(int16_t) * NM_SW_BINS);
    nm_edges = nm_aligned_alloc(4, sizeof(struct nm_edge) * NM_EDGES);
    nm_cars = nm_aligned_alloc(8, sizeof(struct nm_carrier) * NM_CARRIERS);
    nm_blocks = nm_aligned_alloc(8, sizeof(struct nm_block) * NM_BLOCKS);
    nm_hyps = nm_aligned_alloc(4, sizeof(struct nm_hyp) * NM_HYPQ);
    nm_found = nm_aligned_alloc(4, sizeof(struct nm_found) * NM_FOUND);
    nm_done = nm_aligned_alloc(4, sizeof(int32_t) * 3 * NM_SEARCHES);
    return nm_spec && nm_edges && nm_cars && nm_blocks && nm_hyps && nm_found && nm_done;
}

static double nm_occ_of(float bw) {
    for (int b = 0; b < 6; b++)
        if (fabsf(bw - nm_bw[b]) < 0.01f) return nm_occ[b];
    return nm_occ[0];
}

/* The LO a composite bin takes its value from: the nearest, or within the DC bins the nearer neighbour. */
static int nm_lo_for(const struct nm_sweep_geom *g, double f) {
    const double step = NM_SW_STEP_MHZ * 1e6;
    int i = (int)lround((f - g->lo0) / step);
    if (i < 0) i = 0;
    if (i >= (int)g->los) i = (int)g->los - 1;
    const double lo = g->lo0 + i * step;
    if (fabs(f - lo) <= (NM_SW_KDC + 0.5) * NM_BIN_HZ) {
        int j = f >= lo ? i + 1 : i - 1;
        if (j < 0 || j >= (int)g->los) j = f >= lo ? i - 1 : i + 1;
        if (j >= 0 && j < (int)g->los) i = j;
    }
    return i;
}

/* Adds the Hann-windowed 1024-point power spectra of one capture (mean removed) to acc; returns how many. Integers
 * (nm_psd_segment): |X|^2 = acc 2^-14. */
static unsigned nm_psd_add(const uint32_t *w, unsigned n, uint64_t *acc) {
    int32_t si = 0, sq = 0;
    for (unsigned k = 0; k < n; k++) {
        si += (int32_t)(w[k] << 12) >> 22;
        sq += (int32_t)(w[k] << 22) >> 22;
    }
    const int32_t mi = (int32_t)llround(256.0 * si / n), mq = (int32_t)llround(256.0 * sq / n);
    unsigned segs = 0;
    for (unsigned s = 0; s + 1024 <= n; s += 1024, segs++) nm_psd_segment(w + s, mi, mq, (int32_t *)(void *)nm_x0, acc);
    return segs;
}

static int16_t nm_median(int16_t *v, int n) {
    for (int i = 1; i < n; i++) {
        const int16_t x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = x;
    }
    return n & 1 ? v[n / 2] : (int16_t)((v[n / 2 - 1] + v[n / 2]) / 2);
}

/* Edges in the median-filtered composite S (E: scratch). */
static int nm_find_edges(const int16_t *S, int16_t *E, int n) {
    const int W = NM_EDGE_W;
    int ne = 0;
    for (int m = 0; m < n; m++) E[m] = 0;
    for (int m = W; m < n - W; m++) {
        int16_t a[NM_EDGE_W], b[NM_EDGE_W];
        memcpy(a, S + m - W, sizeof(a));
        memcpy(b, S + m + 1, sizeof(b));
        E[m] = (int16_t)(nm_median(b, W) - nm_median(a, W));
    }
    for (int m = W + 1; m < n - W - 1; m++)
        for (int sign = 1; sign >= -1; sign -= 2) {
            const int e = sign * E[m];
            if (e < NM_EDGE_T || e < sign * E[m - 1] || e <= sign * E[m + 1]) continue;
            int16_t a[NM_EDGE_W], b[NM_EDGE_W];
            memcpy(a, S + m - W, sizeof(a));
            memcpy(b, S + m + 1, sizeof(b));
            const int16_t left = nm_median(a, W), right = nm_median(b, W);
            const float mid = 0.5f * ((float)left + (float)right);
            float pos = (float)m;
            for (int j = m - 4; j < m + 4; j++) {
                if (j < 0 || j + 1 >= n) continue;
                const float p = S[j], q = S[j + 1];
                if ((p - mid) * (q - mid) <= 0.0f && p != q) {
                    pos = (float)j + (mid - p) / (q - p);
                    break;
                }
            }
            /* a neighbour of the same sign within 3 bins is the same edge: keep the larger step */
            if (ne && nm_edges[ne - 1].sign == sign && pos - nm_edges[ne - 1].pos < 3.0f) {
                if (e > nm_edges[ne - 1].step)
                    nm_edges[ne - 1] = (struct nm_edge){pos, (int16_t)e, left, right, (int8_t)sign};
                continue;
            }
            if (ne < NM_EDGES) nm_edges[ne++] = (struct nm_edge){pos, (int16_t)e, left, right, (int8_t)sign};
        }
    return ne;
}

/* Carriers from the edges: widest LTE bandwidth first, not overlapping one already taken; sorted by centre. */
static int nm_pair_edges(int ne, double f0) {
    int nc = 0;
    for (int b = 0; b < 6; b++)
        for (int r = 0; r < ne; r++) {
            if (nm_edges[r].sign < 0) continue;
            const double fr = f0 + nm_edges[r].pos * NM_BIN_HZ;
            for (int f = 0; f < ne; f++) {
                if (nm_edges[f].sign > 0) continue;
                const double ff = f0 + nm_edges[f].pos * NM_BIN_HZ;
                if (fabs(ff - fr - nm_occ[b]) >= 150e3 || nc >= NM_CARRIERS) continue;
                bool free = true;
                for (int c = 0; c < nc; c++)
                    if (!(ff <= nm_cars[c].low || fr >= nm_cars[c].high)) free = false;
                if (!free) continue;
                const int16_t step = nm_edges[r].step < nm_edges[f].step ? nm_edges[r].step : nm_edges[f].step;
                nm_cars[nc++] = (struct nm_carrier){(fr + ff) / 2, fr, ff, nm_bw[b], step, 0};
            }
        }
    for (int i = 1; i < nc; i++)
        for (int j = i; j > 0 && nm_cars[j].center < nm_cars[j - 1].center; j--) {
            const struct nm_carrier x = nm_cars[j];
            nm_cars[j] = nm_cars[j - 1];
            nm_cars[j - 1] = x;
        }
    return nc;
}

/* Occupied blocks of the composite S: runs at the floor + NM_OCC_T or more, joined across gaps below 500 kHz, 4 MHz
 * or longer. */
static int nm_find_blocks(const int16_t *S, int n, double f0, int floor_cdb) {
    int nb = 0, a0 = -1, b0 = -1;
    for (int m = 0; m < n;) {
        if (S[m] < floor_cdb + NM_OCC_T) {
            m++;
            continue;
        }
        const int a = m;
        while (m < n && S[m] >= floor_cdb + NM_OCC_T) m++;
        const int b = m - 1;
        if (a0 >= 0 && (a - b0) * NM_BIN_HZ < 0.5e6) {
            b0 = b;
            continue;
        }
        if (a0 >= 0 && (b0 - a0) * NM_BIN_HZ >= 4e6 && nb < NM_BLOCKS)
            nm_blocks[nb++] = (struct nm_block){f0 + a0 * NM_BIN_HZ, f0 + b0 * NM_BIN_HZ};
        a0 = a;
        b0 = b;
    }
    if (a0 >= 0 && (b0 - a0) * NM_BIN_HZ >= 4e6 && nb < NM_BLOCKS)
        nm_blocks[nb++] = (struct nm_block){f0 + a0 * NM_BIN_HZ, f0 + b0 * NM_BIN_HZ};
    return nb;
}

/* The sweep. Returns the number of carriers (in nm_cars), or -1 after an ERR or STOPPED line. Leaves the tuning
 * and bandwidth changed: the caller restores them. */
static int nm_sweep(unsigned start_mhz, unsigned stop_mhz, unsigned caps) {
    char t[200];
    const int64_t begin = esp_timer_get_time();
    struct nm_sweep_geom g;
    g.los = (stop_mhz - start_mhz + NM_SW_STEP_MHZ - 1) / NM_SW_STEP_MHZ + 1;
    g.lo0 = start_mhz * 1e6;
    g.f0 = g.lo0 - NM_SW_KUSE * NM_BIN_HZ;
    const double last = g.lo0 + (g.los - 1) * NM_SW_STEP_MHZ * 1e6;
    g.bins = (int)floor((last + NM_SW_KUSE * NM_BIN_HZ - g.f0) / NM_BIN_HZ + 1e-6) + 1;
    nm_sw.bins = 0;
    if (g.bins > NM_SW_BINS) {
        reply("ERR csweep_span\n");
        return -1;
    }
    for (unsigned i = 0; i < g.los; i++)
        if (!frequency_valid(start_mhz + i * NM_SW_STEP_MHZ)) {
            reply("ERR csweep_frequency\n");
            return -1;
        }
    snprintf(t, sizeof(t), "CSWEEP BEGIN lo %u..%u step %u los %u bins %d bin_hz %.2f f0_hz %.0f caps %u\n", start_mhz,
             (unsigned)(last / 1e6), NM_SW_STEP_MHZ, g.los, g.bins, NM_BIN_HZ, g.f0, caps);
    reply(t);
    for (int m = 0; m < g.bins; m++) nm_spec[m] = NM_NO_DATA;
    nm_set_bandwidth(NM_SW_BW);
    uint64_t *acc = (uint64_t *)(void *)nm_x1; /* 1024 x 8 bytes: nm_x1 is 2 x NM_X_MAX floats */
    int16_t *own = (int16_t *)(void *)(acc + 1024); /* (bin, k) pairs this LO fills: 615 at most, 2460 bytes */
    const float norm = 512.0f * 512.0f * 512.0f * 512.0f; /* (window sum 512 x full scale 512)^2 */
    for (unsigned i = 0; i < g.los; i++) {
        const unsigned lo_mhz = start_mhz + i * NM_SW_STEP_MHZ;
        nm_tune_khz((int64_t)lo_mhz * 1000);
        const double lo = lo_mhz * 1e6;
        int m_lo = (int)ceil((lo - NM_SW_KUSE * NM_BIN_HZ - g.f0) / NM_BIN_HZ - 1e-6);
        int m_hi = (int)floor((lo + NM_SW_KUSE * NM_BIN_HZ - g.f0) / NM_BIN_HZ + 1e-6);
        if (m_lo < 0) m_lo = 0;
        if (m_hi >= g.bins) m_hi = g.bins - 1;
        int nown = 0;
        for (int m = m_lo; m <= m_hi; m++) {
            const double f = g.f0 + m * NM_BIN_HZ;
            if (nm_lo_for(&g, f) != (int)i) continue;
            const int k = (int)lround((f - lo) / NM_BIN_HZ);
            if (k > NM_SW_KUSE || k < -NM_SW_KUSE || (k <= NM_SW_KDC && k >= -NM_SW_KDC)) continue;
            own[2 * nown] = (int16_t)m;
            own[2 * nown + 1] = (int16_t)k;
            nown++;
        }
        unsigned segs = 0;
        for (unsigned c = 0; c < caps; c++) {
            int64_t start;
            if (!nm_capture_at(IQ_WORDS, NM_SW_RATE, esp_timer_get_time() + 1000, &start)) {
                reply("ERR capture_timeout\n");
                return -1;
            }
            for (unsigned k = 0; k < 1024; k++) acc[k] = 0;
            const unsigned s = nm_psd_add(IQ_BUFFER, IQ_WORDS, acc);
            segs += s;
            /* the maximum over the captures, each the mean of its segments: a TDD carrier sends in some captures
             * only, and a carrier with little traffic fills other resource blocks each time */
            for (int j = 0; j < nown; j++) {
                const int m = own[2 * j], k = own[2 * j + 1];
                const float p = ldexpf((float)acc[k & 1023], -14) / (float)s / norm;
                const int16_t v = (int16_t)lroundf(1000.0f * log10f(p + 1e-30f));
                if (v > nm_spec[m]) nm_spec[m] = v;
            }
        }
        snprintf(t, sizeof(t), "CSWLO %u %u %u %lld\n", i, lo_mhz, segs,
                 (long long)((esp_timer_get_time() - begin) / 1000));
        reply(t);
        if (burst_serial_stop_requested()) {
            reply("CSWEEP STOPPED\n");
            return -1;
        }
    }
    /* bins no LO could fill (a sweep of one LO has its DC bins): the nearest value */
    for (int m = 1; m < g.bins; m++)
        if (nm_spec[m] == NM_NO_DATA) nm_spec[m] = nm_spec[m - 1];
    for (int m = g.bins - 2; m >= 0; m--)
        if (nm_spec[m] == NM_NO_DATA) nm_spec[m] = nm_spec[m + 1];
    /* 5-bin median (the board's own spurs are one or two bins wide); kept in nm_spec for CBAND */
    int16_t *S = (int16_t *)nm_x0, *E = (int16_t *)nm_x1;
    for (int m = 0; m < g.bins; m++) {
        int16_t v[5];
        int c = 0;
        for (int j = m - 2; j <= m + 2; j++)
            if (j >= 0 && j < g.bins) v[c++] = nm_spec[j];
        S[m] = nm_median(v, c);
    }
    memcpy(nm_spec, S, sizeof(int16_t) * g.bins);
    S = nm_spec;
    /* the floor: 10th percentile, 1 dB steps */
    uint16_t hist[161] = {0};
    for (int m = 0; m < g.bins; m++) {
        int db = S[m] / 100 + 150;
        hist[db < 0 ? 0 : db > 160 ? 160 : db]++;
    }
    int floor_db = -150;
    for (unsigned acc_n = 0, db = 0; db < 161; db++) {
        acc_n += hist[db];
        if (acc_n * 10 >= (unsigned)g.bins) {
            floor_db = (int)db - 150;
            break;
        }
    }
    /* the composite in 500 kHz blocks, 16 per line */
    const int64_t first_khz = (int64_t)ceil(g.f0 / 500e3) * 500;
    const int blocks = (int)((g.f0 + g.bins * NM_BIN_HZ - first_khz * 1e3) / 500e3);
    for (int b0 = 0; b0 < blocks; b0 += 16) {
        int k = snprintf(t, sizeof(t), "CSPECP %lld 500", (long long)(first_khz + b0 * 500));
        for (int b = b0; b < b0 + 16 && b < blocks; b++) {
            const double lo = first_khz * 1e3 + b * 500e3;
            const int m_a = (int)ceil((lo - g.f0) / NM_BIN_HZ), m_b = (int)floor((lo + 500e3 - g.f0) / NM_BIN_HZ);
            int32_t sum = 0, cnt = 0;
            for (int m = m_a; m < m_b && m < g.bins; m++, cnt++) sum += S[m];
            k += snprintf(t + k, sizeof(t) - k, " %d", cnt ? (int)lroundf(sum / 100.0f / cnt) : 0);
        }
        snprintf(t + k, sizeof(t) - k, "\n");
        reply(t);
    }
    const int ne = nm_find_edges(S, E, g.bins);
    for (int e = 0; e < ne; e++) {
        snprintf(t, sizeof(t), "CEDGE %s %.0f %.1f %.1f %.1f\n", nm_edges[e].sign > 0 ? "rise" : "fall",
                 g.f0 + nm_edges[e].pos * NM_BIN_HZ, nm_edges[e].step / 100.0f, nm_edges[e].left / 100.0f,
                 nm_edges[e].right / 100.0f);
        reply(t);
    }
    const int nc = nm_pair_edges(ne, g.f0);
    for (int c = 0; c < nc; c++) {
        /* level: mean of the middle 80 % */
        const double w = nm_cars[c].high - nm_cars[c].low;
        const int m_a = (int)ceil((nm_cars[c].low + 0.1 * w - g.f0) / NM_BIN_HZ);
        const int m_b = (int)floor((nm_cars[c].high - 0.1 * w - g.f0) / NM_BIN_HZ);
        int32_t sum = 0, cnt = 0;
        for (int m = m_a; m <= m_b && m < g.bins; m++, cnt++)
            if (m >= 0) sum += S[m];
        nm_cars[c].level = (int16_t)(cnt ? sum / cnt : 0);
        snprintf(t, sizeof(t), "CARRIER %d %.0f %.1f %.0f %.0f %.1f %.1f %d\n", c, nm_cars[c].center, nm_cars[c].bw,
                 nm_cars[c].low, nm_cars[c].high, nm_cars[c].step / 100.0f, nm_cars[c].level / 100.0f, floor_db);
        reply(t);
    }
    nm_sw.f0 = g.f0;
    nm_sw.bins = g.bins;
    nm_sw.edges = ne;
    nm_sw.floor_cdb = floor_db * 100;
    nm_sw.blocks = nm_find_blocks(S, g.bins, g.f0, nm_sw.floor_cdb);
    for (int b = 0; b < nm_sw.blocks; b++) {
        snprintf(t, sizeof(t), "CBLOCK %d %.0f %.0f\n", b, nm_blocks[b].low, nm_blocks[b].high);
        reply(t);
    }
    snprintf(t, sizeof(t), "CSWEEP END %d %lld\n", nc, (long long)((esp_timer_get_time() - begin) / 1000));
    reply(t);
    return nc;
}

/* ---- CBAND: where to search ---- */

static int nm_dropped; /* places not queued because the queue was full */

static void nm_push(int *nq, int32_t raster_khz, int32_t tune_khz, float bw, int group, int kind) {
    if (*nq < NM_HYPQ)
        nm_hyps[(*nq)++] = (struct nm_hyp){raster_khz, tune_khz, bw, (int16_t)group, (uint8_t)kind};
    else
        nm_dropped++;
}

/* True when 70 % or more of the composite from lo to hi (Hz) is NM_ROOM_T or more over the floor. */
static bool nm_room(double lo, double hi) {
    int a = (int)((lo - nm_sw.f0) / NM_BIN_HZ), b = (int)((hi - nm_sw.f0) / NM_BIN_HZ);
    if (a < 0) a = 0;
    if (b > nm_sw.bins - 1) b = nm_sw.bins - 1;
    if (b <= a) return false;
    int n = 0;
    for (int m = a; m <= b; m++) n += nm_spec[m] >= nm_sw.floor_cdb + NM_ROOM_T;
    return n * 10 >= (b - a + 1) * 7;
}

/* Both ends of each occupied block: anchored at an edge within 1 MHz of the end if there is one, the widest LTE
 * bandwidth that fits (2 MHz allowed for weak edges), the raster point and the next one inwards (a block looks wider
 * than its carrier: leakage, or a wider signal around it). In a block with room for more carriers of that width, also
 * the places one, two, ... widths further in from each end, the same two raster points (tiles): when the cell at the
 * end is too weak to find, the carriers further in are still searched. */
static void nm_push_block_ends(int *nq, int ne) {
    for (int b = 0; b < nm_sw.blocks; b++) {
        double a = nm_blocks[b].low, z = nm_blocks[b].high, da = 1e6, dz = 1e6;
        const double a0 = a, z0 = z;
        for (int e = 0; e < ne; e++) {
            const double f = nm_sw.f0 + nm_edges[e].pos * NM_BIN_HZ;
            if (nm_edges[e].sign > 0 && fabs(f - a0) < da) {
                da = fabs(f - a0);
                a = f;
            }
            if (nm_edges[e].sign < 0 && fabs(f - z0) < dz) {
                dz = fabs(f - z0);
                z = f;
            }
        }
        int w = 0;
        while (w < 4 && nm_occ[w] > z - a + 2e6) w++;
        if (w == 4) continue;
        const int32_t low = (int32_t)llround((a + nm_occ[w] / 2) / 100e3) * 100;
        const int32_t high = (int32_t)llround((z - nm_occ[w] / 2) / 100e3) * 100;
        nm_push(nq, low, 0, nm_bw[w], 2 * b, NM_FROM_END);
        nm_push(nq, low + 100, 0, nm_bw[w], 2 * b, NM_FROM_END);
        nm_push(nq, high, 0, nm_bw[w], 2 * b + 1, NM_FROM_END);
        nm_push(nq, high - 100, 0, nm_bw[w], 2 * b + 1, NM_FROM_END);
        const int32_t step = (int32_t)lroundf(nm_bw[w] * 1000.0f), half = (int32_t)lround(nm_occ[w] / 2e3);
        const int32_t a_khz = (int32_t)lround(a / 1e3) - 2000, z_khz = (int32_t)lround(z / 1e3) + 2000;
        for (int32_t c = low + step; c + 100 + half <= z_khz; c += step) {
            nm_push(nq, c, 0, nm_bw[w], -1, NM_FROM_TILE);
            nm_push(nq, c + 100, 0, nm_bw[w], -1, NM_FROM_TILE);
        }
        for (int32_t c = high - step; c - 100 - half >= a_khz; c -= step) {
            nm_push(nq, c, 0, nm_bw[w], -1, NM_FROM_TILE);
            nm_push(nq, c - 100, 0, nm_bw[w], -1, NM_FROM_TILE);
        }
    }
}

static bool nm_cell_counts(const struct nm_cell *c) { return c->definite >= 1 || c->weak >= 2; }

static void nm_print_cells(const char *tag, int k, int32_t raster_khz, const struct nm_cell *cells, unsigned ncells) {
    char t[120];
    for (unsigned j = 0; j < ncells; j++) {
        const unsigned n = cells[j].definite + cells[j].weak;
        snprintf(t, sizeof(t), "%s %d %ld %d %u %u %.3f %.0f\n", tag, k, (long)raster_khz, cells[j].pci,
                 cells[j].definite, cells[j].weak, cells[j].best_sss, n ? cells[j].offset_sum / n : 0.0f);
        reply(t);
    }
}

/* CSWEEP, then the cell search (10 MS/s, BANDWIDTH 11, 4 bursts 1300 us apart per round) at the places a carrier can
 * be: the edge pairs; then next to each carrier with a cell, channel edge to channel edge (20, 15, 10, 5 MHz), where
 * the spectrum has room; then the ends of the occupied blocks; then the tiles of the long blocks. A place whose
 * channel overlaps a carrier with a cell is left out. Then the image check. */
static void nm_band(unsigned start_mhz, unsigned stop_mhz, unsigned rounds, unsigned shifts, unsigned caps,
                    bool info) {
    const int64_t begin = esp_timer_get_time();
    const struct nm_rx_state saved = nm_rx_save();
    char t[200];
    const int nc = nm_sweep(start_mhz, stop_mhz, caps);
    int nq = 0, searches = 0, ncar = 0, nfound = 0, images = 0;
    nm_dropped = 0;
    bool stop = nc < 0, group_found[2 * NM_BLOCKS];
    memset(group_found, 0, sizeof(group_found));
    int32_t *cars = nm_done + NM_SEARCHES; /* low, high (kHz) of the carriers with a cell */
    /* The LO error as the last cell showed it (to about 0.5 kHz), 0 before the first. Until then an edge pair is
     * tuned to its centre as the sweep measured it. Not the median of the pairs: one pair that is not an LTE carrier
     * (an NR edge with an LTE edge) can move it too far for shifts 2, and then no cell of the band is found. */
    float lo_err_hz = 0.0f;
    bool have_err = false;
    for (int c = 0; c < nc; c++)
        nm_push(&nq, (int32_t)llround(nm_cars[c].center / 100e3) * 100, (int32_t)llround(nm_cars[c].center / 1e3),
                nm_cars[c].bw, -1, NM_FROM_PAIR);
    if (nc >= 0) nm_push_block_ends(&nq, nm_sw.edges);
    while (!stop && searches < NM_SEARCHES) {
        int q = -1;
        for (int kind = NM_FROM_PAIR; kind <= NM_FROM_TILE && q < 0; kind++)
            for (int j = 0; j < nq; j++)
                if (nm_hyps[j].kind == kind) {
                    q = j;
                    break;
                }
        if (q < 0) break;
        const struct nm_hyp h = nm_hyps[q];
        nm_hyps[q].kind = NM_TAKEN;
        bool skip = h.group >= 0 && group_found[h.group];
        for (int j = 0; j < searches && !skip; j++) skip = nm_done[j] == h.raster_khz;
        /* The place's channel (its nominal bandwidth) against the occupied band of the others: neighbours channel
         * edge to channel edge do not overlap, a place 18 MHz from a 20 MHz carrier does. */
        const double half_khz = nm_occ_of(h.bw) / 2e3, chan_khz = h.bw * 500.0;
        for (int c = 0; c < ncar && !skip && h.kind != NM_FROM_PAIR; c++)
            skip = !(h.raster_khz + chan_khz <= cars[2 * c] || h.raster_khz - chan_khz >= cars[2 * c + 1]);
        /* Edge pairs without a cell do not count here: a pair that is not an LTE carrier would hide a real one 100 kHz
         * away. */
        const int32_t tune =
            h.tune_khz && !have_err ? h.tune_khz : h.raster_khz + (int32_t)lroundf(lo_err_hz / 1000.0f);
        if (skip || !frequency_valid((unsigned)((tune + 500) / 1000))) continue;
        const int k = searches;
        nm_done[searches++] = h.raster_khz;
        const int64_t t0 = esp_timer_get_time();
        nm_set_bandwidth(11);
        nm_tune_khz(tune);
        snprintf(t, sizeof(t), "CSEARCH %d %ld rounds %u shifts %u tune %ld bw %.1f from %s\n", k, (long)h.raster_khz,
                 rounds, shifts, (long)tune, h.bw, nm_from[h.kind]);
        reply(t);
        struct nm_cell cells[NM_CELLS];
        unsigned ncells = 0;
        stop = nm_scan(rounds, 3, 4, 1300, shifts, cells, &ncells, (float)(tune - h.raster_khz) * 1000.0f);
        nm_print_cells("CELL", k, h.raster_khz, cells, ncells);
        snprintf(t, sizeof(t), "CSEARCH END %d %ld %u %lld\n", k, (long)h.raster_khz, ncells,
                 (long long)((esp_timer_get_time() - t0) / 1000));
        reply(t);
        int best = -1;
        for (unsigned j = 0; j < ncells; j++) {
            if (nfound < NM_FOUND)
                nm_found[nfound++] = (struct nm_found){h.raster_khz, tune, cells[j].pci, cells[j].definite,
                                                       cells[j].weak, cells[j].best_sss};
            if (nm_cell_counts(&cells[j]) &&
                (best < 0 || cells[j].definite + cells[j].weak > cells[best].definite + cells[best].weak))
                best = (int)j;
        }
        if (best < 0) continue;
        const unsigned n = cells[best].definite + cells[best].weak;
        lo_err_hz = cells[best].offset_sum / (float)n;
        have_err = true;
        cars[2 * ncar] = (int32_t)(h.raster_khz - half_khz);
        cars[2 * ncar + 1] = (int32_t)(h.raster_khz + half_khz);
        ncar++;
        if (h.group >= 0) group_found[h.group] = true;
        for (int sign = 1; sign >= -1; sign -= 2)
            for (int w = 0; w < 4; w++) {
                const int32_t c2 = h.raster_khz + sign * (int32_t)lroundf((h.bw + nm_bw[w]) * 500.0f);
                if (nm_room(c2 * 1e3 - nm_occ[w] / 2, c2 * 1e3 + nm_occ[w] / 2))
                    nm_push(&nq, c2, 0, nm_bw[w], -1, NM_FROM_CHAIN);
            }
    }
    /* Images: 10 MS/s folds +-10 and +-20 MHz onto the tuning, and the narrowest filter (11 MHz) takes only 8 to 20 dB
     * off there (measured). A cell also found 10 or 20 MHz away is searched for again at both places at 8 MS/s, where
     * they do not fold onto each other, up to NM_LOOKS times until it is found (a weak real cell is often missed once).
     * One not found again where the other is, is an image ("likely") if its best SSS at 10 MS/s was below NM_IMAGE_SSS
     * of the other's: an image is 8 to 20 dB down, and on top of what is at its place. Otherwise it is left open
     * ("unsure"): a weak real cell that the image made easier to find at 10 MS/s, or the image of a very strong cell.
     * In our tests the images had 0.32 and 0.35 of the other's SSS, real cells 0.64 to 0.91. */
    bool suspect[NM_FOUND], again[NM_FOUND];
    memset(suspect, 0, sizeof(suspect));
    memset(again, 0, sizeof(again));
    for (int i = 0; i < nfound; i++)
        for (int j = i + 1; j < nfound; j++) {
            const int32_t d = labs((long)(nm_found[i].raster_khz - nm_found[j].raster_khz));
            if (nm_found[i].pci == nm_found[j].pci && (d == 10000 || d == 20000)) suspect[i] = suspect[j] = true;
        }
    for (int i = 0; i < nfound && !stop; i++) {
        bool first = suspect[i];
        for (int j = 0; j < i && first; j++)
            if (suspect[j] && nm_found[j].raster_khz == nm_found[i].raster_khz) first = false;
        if (!first) continue;
        for (int look = 0; look < NM_LOOKS && !stop; look++) {
            bool all = true;
            for (int j = 0; j < nfound; j++)
                if (suspect[j] && nm_found[j].raster_khz == nm_found[i].raster_khz && !again[j]) all = false;
            if (all) break;
            const int64_t t0 = esp_timer_get_time();
            nm_set_bandwidth(11);
            nm_tune_khz(nm_found[i].tune_khz);
            snprintf(t, sizeof(t), "CCHECK %ld rounds %u shifts %u tune %ld rate 8 look %d\n",
                     (long)nm_found[i].raster_khz, rounds, shifts, (long)nm_found[i].tune_khz, look);
            reply(t);
            struct nm_cell cells[NM_CELLS];
            unsigned ncells = 0;
            stop = nm_scan(rounds, 4, 3, 1700, shifts, cells, &ncells,
                           (float)(nm_found[i].tune_khz - nm_found[i].raster_khz) * 1000.0f);
            nm_print_cells("CCELL", -1, nm_found[i].raster_khz, cells, ncells);
            snprintf(t, sizeof(t), "CCHECK END %ld %u %lld\n", (long)nm_found[i].raster_khz, ncells,
                     (long long)((esp_timer_get_time() - t0) / 1000));
            reply(t);
            for (int j = 0; j < nfound; j++)
                if (suspect[j] && nm_found[j].raster_khz == nm_found[i].raster_khz)
                    for (unsigned c = 0; c < ncells; c++)
                        if (cells[c].pci == nm_found[j].pci) again[j] = true;
        }
    }
    for (int i = 0; i < nfound && !stop; i++) {
        if (!suspect[i] || again[i]) continue;
        for (int j = 0; j < nfound; j++) {
            const int32_t d = labs((long)(nm_found[i].raster_khz - nm_found[j].raster_khz));
            if (j != i && again[j] && nm_found[j].pci == nm_found[i].pci && (d == 10000 || d == 20000)) {
                const bool likely = nm_found[i].sss < NM_IMAGE_SSS * nm_found[j].sss;
                snprintf(t, sizeof(t), "CIMAGE %ld %d %ld %s\n", (long)nm_found[i].raster_khz, nm_found[i].pci,
                         (long)nm_found[j].raster_khz, likely ? "likely" : "unsure");
                reply(t);
                images += likely;
                break;
            }
        }
    }
    if (info && !stop) {
        /* The decoder borrows area A, where nm_found is: the places go to this task's stack first. Also places with
         * one weak identification (the MIB's CRC settles it) and likely images: an image has the SIB1 of the carrier it
         * comes from, a weak real carrier that the check missed has its own. */
        struct {
            int32_t raster_khz, tune_khz;
        } place[NM_FOUND];
        int places = 0;
        for (int i = 0; i < nfound; i++) {
            bool have = false;
            for (int j = 0; j < places; j++) have |= place[j].raster_khz == nm_found[i].raster_khz;
            if (have) continue;
            place[places].raster_khz = nm_found[i].raster_khz;
            place[places++].tune_khz = nm_found[i].tune_khz;
        }
        for (int i = 0; i < places && !stop; i++) {
            nm_tune_khz(place[i].tune_khz);
            stop = nm_info(rounds, shifts, -1, place[i].raster_khz, place[i].tune_khz);
        }
    }
    nm_rx_restore(&saved);
    if (nm_dropped) {
        snprintf(t, sizeof(t), "CBAND DROPPED %d\n", nm_dropped);
        reply(t);
    }
    snprintf(t, sizeof(t), "CBAND END %d %d %d %lld\n", searches, nfound, images,
             (long long)((esp_timer_get_time() - begin) / 1000));
    reply(t);
}

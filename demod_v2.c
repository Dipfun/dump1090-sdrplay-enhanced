// Part of dump1090, a Mode S / 1090ES receiver and decoder.
//
// demod_v2.c: Portable C11 coherent Mode S / ADS-B demodulator
// supporting native 8 Msps and 2.4 Msps (5x polyphase upsampled to 12 Msps).
//
// Processing stages:
//   - ICAO Annex 10 Vol. IV / RTCA DO-260B framing, PPM modulation, CRC-24
//   - 4-sample (8 Msps) / 6-sample (12 Msps) coherent-chip matched filtering
//   - Non-saturating uint16_t fixed-point log2 power envelope (> 100 dB range)
//   - Collision-tolerant preamble detection with trimmed quiet baseline and
//     optional differential-phase geometric coherence check
//   - Fast non-coherent PPM Stage C with +/-1 sample refinement and fast CRC
//   - Phase-coherent Stage D with 128-pt radix-2 FFT carrier estimation,
//     parabolic bin refinement, recursive phasor de-rotation, closed-form
//     half-to-half frequency polish, leave-one-out (LOO) LLR extraction,
//     optional quarter-segment de-chirping + forward-backward phase smoother,
//     and per-aircraft RF carrier-frequency cache
//   - Meet-in-the-Middle Chase-II syndrome hash soft-decision decoder
//     (Stage E) with per-half LLR normalization, semantic validation,
//     tracked-aircraft header hypotheses, and statistically guarded AP repair
//   - Conditional complex-I/Q successive interference cancellation (Stage F)
//   - Fine linear-magnitude MLAT timing refinement and deduplication (Stage G)
//
// Copyright (C) 2026 Dipfun
//
// Modifications: 2026-12-30 to 2027-01-02 by Dipfun (see CHANGELOG.md).
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.
//
// This file is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

#include "dump1090.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define V2_PI 3.14159265358979323846
#define V2_TWO_PI (2.0 * V2_PI)
#define V2_PI_F 3.14159265358979323846f
#define V2_TWO_PI_F (2.0f * V2_PI_F)

// Log-power envelope scale: 256 units per octave (log2(P) * 256).
// 1 dB = 256 / (10 * log10(2)) = 85.041 units.
// Peak SC16 4-chip coherent power (~3.4e10) maps to ~8960, well below 65535.
#define V2_LOG2_SCALE   256.0f
#define V2_DB_UNITS     85.04148f
#define V2_DB(x)        ((int)((x) * V2_DB_UNITS + 0.5f))

// 8 Msps physical-layer geometry (0.5 us chip = 4 samples, 1 bit = 8 samples).
#define V2_FS_8M          8000000.0f
#define V2_CHIP_RATE_HZ   2000000.0f
#define V2_PRE_LEN_8M     64
#define V2_LONG_LEN_8M    (V2_PRE_LEN_8M + 112 * 8)
#define V2_SHORT_LEN_8M   (V2_PRE_LEN_8M + 56 * 8)
#define V2_CHUNK_STEP_8M  32768
#define V2_GUARD_8M       (V2_LONG_LEN_8M + 32)
#define V2_CHUNK_MAX_8M   (V2_CHUNK_STEP_8M + V2_GUARD_8M)

// 2.4 Msps -> 12 Msps geometry (0.5 us chip = 6 samples, 1 bit = 12 samples).
#define V2_PRE_LEN_12M    96
#define V2_LONG_LEN_12M   (V2_PRE_LEN_12M + 112 * 12)
#define V2_SHORT_LEN_12M  (V2_PRE_LEN_12M + 56 * 12)
#define V2_FIR_TAPS       8
#define V2_FIR_PHASES     5
#define V2_CHUNK_IN_24M   4096
#define V2_GUARD_IN_24M   320
#define V2_CHUNK_OUT_12M  ((V2_CHUNK_IN_24M + V2_GUARD_IN_24M) * V2_FIR_PHASES)

// CRC-24 Mode S generator polynomial (ICAO Annex 10 Vol. IV).
#define V2_CRC24_POLY     0xFFF409u

// 128-point radix-2 FFT.
#define V2_FFT_N          128
#define V2_FFT_LOG2N      7

// Deduplication ring buffer.
#define V2_DEDUP_SIZE     64
#define V2_DEDUP_MASK     (V2_DEDUP_SIZE - 1)
#define V2_DEDUP_WIN_12M  2400u  // +/-200 us at 12 MHz

// Per-aircraft RF carrier-frequency memory cache.
#define V2_RF_CACHE_SIZE  512
#define V2_RF_CACHE_MASK  (V2_RF_CACHE_SIZE - 1)
#define V2_RF_MAX_AGE_12M (30ULL * 12000000ULL)  // 30 s

// Single-bit CRC-24 open-addressed lookup table.
#define V2_SYN1_HT_SIZE   256
#define V2_SYN1_HT_MASK   (V2_SYN1_HT_SIZE - 1)

// Meet-in-the-Middle Chase-II syndrome hash table.
#define V2_MITM_HT_SIZE   2048
#define V2_MITM_HT_MASK   (V2_MITM_HT_SIZE - 1)
#define V2_MITM_MAX_L     24
#define V2_MITM_MAX_HALF  12
#define V2_MITM_MAX_PAT   512

// SIC window cap (48 + 64 + 112*8 + 1008 + 16 = 2032).
#define V2_SIC_MAX_LEN    2048

// Strong signal threshold: -3 dBFS = 10^(-0.3).
#define V2_STRONG_SIG_PWR 0.5011872336272722

// =========================================================================
// Data Structures
// =========================================================================

struct v2_cf {
    float r;
    float i;
};

struct v2_dedup_entry {
    uint64_t ts12;
    uint8_t  msg[MODES_LONG_MSG_BYTES];
    uint8_t  msgbits;
    uint8_t  valid;
};

struct v2_rf_entry {
    uint32_t icao;
    double   freq_hz;
    double   freq_var;
    uint32_t n_obs;
    uint32_t clean_hits;
    uint64_t last_ts12;
    uint8_t  has_freq;
    uint8_t  valid;
};

struct v2_syn1_slot {
    uint32_t syn;
    int8_t   bit;
    uint8_t  used;
};

struct v2_mitm_slot {
    uint32_t syn;
    uint32_t mask_a;
    float    cost;
    uint16_t weight;
    uint16_t gen;
};

struct v2_mitm_pat {
    uint32_t syn;
    uint32_t mask;
    float    cost;
    uint8_t  weight;
};

struct v2_stats_local {
    uint64_t buffers;
    uint64_t preambles;
    uint64_t diffpre_hits;
    uint64_t stage_c_acc;
    uint64_t stage_d_trials;
    uint64_t stage_d_acc;
    uint64_t stage_d_timing_fb;
    uint64_t stage_d_split;
    uint64_t stage_d_chirp_trials;
    uint64_t stage_d_chirp_acc;
    uint64_t stage_d_rfmem_trials;
    uint64_t stage_d_rfmem_acc;
    uint64_t soft2_acc;
    uint64_t soft_df17_acc;
    uint64_t soft_hdr_acc;
    uint64_t soft_ap_acc;
    uint64_t sic_trials;
    uint64_t sic_acc;
    uint64_t dedup_drops;
    uint64_t eof_drops;
    double   time_env_s;
    double   time_pre_s;
    double   time_c_s;
    double   time_d_s;
    double   time_e_s;
    double   time_f_s;
    double   time_g_s;
};

// =========================================================================
// Static Module State & Lookup Tables
// =========================================================================

static int g_inited = 0;

// Lookup tables populated in v2_init().
static uint32_t            g_crc24_syn[112];
static struct v2_syn1_slot g_syn1_ht[V2_SYN1_HT_SIZE];
static uint8_t             g_fft_bitrev[V2_FFT_N];
static float               g_fft_tw_re[V2_FFT_N / 2];
static float               g_fft_tw_im[V2_FFT_N / 2];
static int16_t             g_fir24[V2_FIR_PHASES][V2_FIR_TAPS];

// DC tracker state (Q8 fixed-point: scaled by 256).
static int32_t g_dc_i = 0;
static int32_t g_dc_q = 0;
static int     g_dc_inited = 0;

// Contiguous stream state.
static uint64_t g_expected_ts = 0;
static int      g_have_expected_ts = 0;
static int      g_carry_skip = 0;

// Deduplication ring, RF cache, MITM table, and diagnostics.
static struct v2_dedup_entry g_dedup[V2_DEDUP_SIZE];
static uint32_t              g_dedup_next = 0;
static struct v2_rf_entry    g_rf_cache[V2_RF_CACHE_SIZE];
static uint16_t              g_rf_valid_idx[V2_RF_CACHE_SIZE];
static int                   g_rf_count = 0;
static uint64_t              g_rf_last_purge = 0;
static struct v2_mitm_slot   g_mitm_ht[V2_MITM_HT_SIZE];
static uint16_t              g_mitm_gen = 0;
static struct v2_stats_local g_v2s;

// Repair path behind the most recently accepted frame (see v2_emit_message).
enum v2_fix_method {
    V2_FIX_NONE = 0,  // CRC or known-address match without correction
    V2_FIX_CRC1,      // Hard-decision 1-bit repair
    V2_FIX_LOOKUP2,   // Soft 2-bit syndrome lookup
    V2_FIX_MITM,      // DF17/18 meet-in-the-middle search
    V2_FIX_HDR,       // Tracked-aircraft header-constrained search
    V2_FIX_AP1,       // 1-bit repair validated by a known address only
    V2_FIX_COUNT
};
static const char *const v2_fix_names[V2_FIX_COUNT] = {
    "none", "crc1", "lookup2", "mitm", "hdr", "ap1"
};
static enum v2_fix_method g_fix_method = V2_FIX_NONE;
static FILE *g_frame_log = NULL;

// Working chunk buffers (kept static to avoid large stack frames).
static uint16_t     g_env_8m[V2_CHUNK_MAX_8M];
static uint16_t     g_pre_score_8m[V2_CHUNK_MAX_8M];
static int16_t      g_iq_12m[V2_CHUNK_OUT_12M * 2];
static uint16_t     g_env_12m[V2_CHUNK_OUT_12M];
static struct v2_cf g_sic_erot[V2_SIC_MAX_LEN];
static int16_t      g_sic_iq_res[V2_SIC_MAX_LEN * 2];
static uint16_t     g_sic_env[V2_SIC_MAX_LEN];
static uint16_t     g_sic_score[V2_SIC_MAX_LEN];

// =========================================================================
// Timing & Utility Helpers
// =========================================================================

static inline double v2_now_sec(void) {
#ifdef CLOCK_MONOTONIC
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
    }
#endif
    return 0.0;
}

static inline int16_t v2_clamp_i16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return (int16_t)v;
}

// Branchless SIMD-vectorizable IEEE-754 log2(p) * 256 (max error < 0.009 dB).
// Exact at mantissa endpoints (0 -> 0, 1 -> 1):
//   log2(1 + m) ~= m * (1.4180 + m * (-0.5880 + 0.1700 * m))
static inline uint16_t v2_log2_q8(float p) {
    float v = (p > 1.0f) ? p : 1.0f;
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    int32_t exp_unbiased = (int32_t)(bits >> 23) - 127;
    uint32_t mant_bits = (bits & 0x007FFFFFu) | 0x3F800000u;
    float mant_f;
    memcpy(&mant_f, &mant_bits, sizeof(mant_f));
    float m = mant_f - 1.0f;
    float frac = m * (1.4180f + m * (-0.5880f + 0.1700f * m));
    float out = 256.0f * ((float)exp_unbiased + frac);
    int32_t iv = (int32_t)out;
    if (iv < 0) iv = 0;
    if (iv > 65535) iv = 65535;
    return (uint16_t)iv;
}

static inline float v2_log2_q8_to_pwr(uint16_t e) {
    return exp2f((float)e * (1.0f / V2_LOG2_SCALE));
}

static inline uint32_t v2_get_bit(const uint8_t *msg, int bit) {
    return (uint32_t)((msg[bit >> 3] >> (7 - (bit & 7))) & 1u);
}

static inline void v2_flip_bit(uint8_t *msg, int bit) {
    msg[bit >> 3] ^= (uint8_t)(1u << (7 - (bit & 7)));
}

static inline uint32_t v2_msg_addr(const uint8_t *msg) {
    return ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) | (uint32_t)msg[3];
}

static inline uint32_t v2_syn1_hash(uint32_t syn) {
    return ((syn * 2654435761u) >> 24) & V2_SYN1_HT_MASK;
}

static int v2_syn1_lookup(uint32_t syn) {
    uint32_t idx = v2_syn1_hash(syn);
    for (unsigned step = 0; step < V2_SYN1_HT_SIZE; step++) {
        const struct v2_syn1_slot *s = &g_syn1_ht[idx];
        if (!s->used) return -1;
        if (s->syn == syn) return (int)s->bit;
        idx = (idx + 1u) & V2_SYN1_HT_MASK;
    }
    return -1;
}

static inline uint32_t v2_mitm_hash(uint32_t syn) {
    return ((syn * 2654435761u) >> 21) & V2_MITM_HT_MASK;
}

static inline uint16_t v2_mitm_next_gen(void) {
    g_mitm_gen++;
    if (g_mitm_gen == 0) {
        memset(g_mitm_ht, 0, sizeof(g_mitm_ht));
        g_mitm_gen = 1;
    }
    return g_mitm_gen;
}

static void v2_pack_bits(const uint8_t *bits, int nbits, uint8_t *msg) {
    int nbytes = nbits >> 3;
    memset(msg, 0, (size_t)nbytes);
    for (int k = 0; k < nbits; k++) {
        if (bits[k]) {
            msg[k >> 3] |= (uint8_t)(1u << (7 - (k & 7)));
        }
    }
}

static int v2_all_zero_56(const uint8_t *msg) {
    return (msg[0] | msg[1] | msg[2] | msg[3] | msg[4] | msg[5] | msg[6]) == 0;
}

// DO-260B semantic validation for DF17 and DF18 Extended Squitter frames.
static int v2_df17_semantic_valid(const uint8_t *msg) {
    int df = msg[0] >> 3;
    int sub3 = msg[0] & 7;
    if (df == 17) {
        if (sub3 == 1 || sub3 == 2 || sub3 == 3) return 0;
    } else if (df == 18) {
        if (sub3 == 7) return 0;
    } else {
        return 0;
    }

    int tc = msg[4] >> 3;
    int sub = msg[4] & 7;
    if (tc == 25 || tc == 26 || tc == 27 || tc == 30) return 0;
    if (tc == 19 && (sub < 1 || sub > 4)) return 0;
    if (tc == 23 && (sub != 0 && sub != 7)) return 0;
    if (tc == 24 && sub != 1) return 0;
    if (tc == 28 && (sub != 1 && sub != 2)) return 0;
    // TC=29 (Target State & Status): 2-bit subtype is (msg[4] >> 1) & 3 in {0, 1};
    // bit 0 (msg[4] & 1) is the SIL supplement, so msg[4] & 7 spans 0..3.
    if (tc == 29 && ((msg[4] >> 1) & 3) > 1) return 0;
    if (tc == 31 && sub > 1) return 0;
    return 1;
}

// =========================================================================
// Public API: Initialization & DC Reset
// =========================================================================

void v2_reset_dc(void) {
    g_dc_i = 0;
    g_dc_q = 0;
    g_dc_inited = 0;
}

void v2_init(void) {
    if (g_inited) return;

    // 1. Compute single-bit CRC-24 syndromes directly from polynomial 0xFFF409.
    //    Bit 111 is the LSB of the 112-bit codeword (remainder 0x000001).
    memset(g_syn1_ht, 0, sizeof(g_syn1_ht));
    uint32_t rem = 1u;
    for (int k = 111; k >= 0; k--) {
        g_crc24_syn[k] = rem;
        uint32_t idx = v2_syn1_hash(rem);
        while (g_syn1_ht[idx].used) {
            idx = (idx + 1u) & V2_SYN1_HT_MASK;
        }
        g_syn1_ht[idx].syn = rem;
        g_syn1_ht[idx].bit = (int8_t)k;
        g_syn1_ht[idx].used = 1;

        if (rem & 0x800000u) {
            rem = ((rem << 1) ^ V2_CRC24_POLY) & 0xFFFFFFu;
        } else {
            rem = (rem << 1) & 0xFFFFFFu;
        }
    }

    // 2. 128-point radix-2 FFT bit-reversal and forward twiddle tables.
    for (int i = 0; i < V2_FFT_N; i++) {
        uint8_t r = 0;
        int x = i;
        for (int b = 0; b < V2_FFT_LOG2N; b++) {
            r = (uint8_t)((r << 1) | (x & 1));
            x >>= 1;
        }
        g_fft_bitrev[i] = r;
    }
    for (int k = 0; k < V2_FFT_N / 2; k++) {
        double ang = -V2_TWO_PI * (double)k / (double)V2_FFT_N;
        g_fft_tw_re[k] = (float)cos(ang);
        g_fft_tw_im[k] = (float)sin(ang);
    }

    // 3. Log2 envelope uses a branchless cubic IEEE-754 polynomial (no LUT).

    // 4. 5-phase 8-tap Hamming-windowed sinc fractional-delay FIR (Q7 sum = 128).
    //    For phase p in 0..4, fractional delay d = p / 5.0; tap t centered at 3.0.
    for (int p = 0; p < V2_FIR_PHASES; p++) {
        double d = (double)p / (double)V2_FIR_PHASES;
        double w[V2_FIR_TAPS];
        double sum = 0.0;
        for (int t = 0; t < V2_FIR_TAPS; t++) {
            double x = (double)(t - 3) - d;
            double sc;
            if (fabs(x) < 1e-12) {
                sc = 1.0;
            } else {
                double px = V2_PI * x;
                sc = sin(px) / px;
            }
            // Continuous Hamming window spanning [-4, +4].
            double win = 0.54 + 0.46 * cos(V2_PI * x / 4.0);
            if (win < 0.0) win = 0.0;
            w[t] = sc * win;
            sum += w[t];
        }
        int isum = 0;
        for (int t = 0; t < V2_FIR_TAPS; t++) {
            int q = (int)llround((w[t] / sum) * 128.0);
            g_fir24[p][t] = (int16_t)q;
            isum += q;
        }
        // Absorb rounding residual into the center tap for exact unity DC gain.
        g_fir24[p][3] = (int16_t)(g_fir24[p][3] + (128 - isum));
    }

    // 5. Reset runtime state.
    v2_reset_dc();
    g_expected_ts = 0;
    g_have_expected_ts = 0;
    g_carry_skip = 0;
    memset(g_dedup, 0, sizeof(g_dedup));
    g_dedup_next = 0;
    memset(g_rf_cache, 0, sizeof(g_rf_cache));
    g_rf_count = 0;
    g_rf_last_purge = 0;
    memset(g_mitm_ht, 0, sizeof(g_mitm_ht));
    g_mitm_gen = 0;
    memset(&g_v2s, 0, sizeof(g_v2s));

    g_inited = 1;
}

// =========================================================================
// Public API: SC16 / UC8 I/Q Conversion with Block-Averaged DC Removal
// =========================================================================

void v2_convert_sc16_iq(const void *raw_in, int16_t *iq_out, unsigned nsamples,
                        int input_format, double *out_power) {
    if (!g_inited) v2_init();

    const int want_power = (out_power != NULL && Modes.measure_noise);
    double power_sum = 0.0;

    if (nsamples == 0 || raw_in == NULL || iq_out == NULL) {
        if (out_power) *out_power = 0.0;
        return;
    }

    // Initialize DC estimate from mean of up to first 1024 samples.
    if (!g_dc_inited) {
        unsigned init_n = (nsamples < 1024u) ? nsamples : 1024u;
        int64_t si = 0, sq = 0;
        if (input_format == INPUT_UC8) {
            const uint8_t *u = (const uint8_t *)raw_in;
            for (unsigned n = 0; n < init_n; n++) {
                si += (int32_t)((int32_t)u[2 * n] << 4) - 2040;
                sq += (int32_t)((int32_t)u[2 * n + 1] << 4) - 2040;
            }
        } else {
            const uint8_t *b = (const uint8_t *)raw_in;
            for (unsigned n = 0; n < init_n; n++) {
                int16_t iv = (int16_t)((uint16_t)b[4 * n] | ((uint16_t)b[4 * n + 1] << 8));
                int16_t qv = (int16_t)((uint16_t)b[4 * n + 2] | ((uint16_t)b[4 * n + 3] << 8));
                si += iv;
                sq += qv;
            }
        }
        g_dc_i = (int32_t)((si * 256) / (int64_t)init_n);
        g_dc_q = (int32_t)((sq * 256) / (int64_t)init_n);
        g_dc_inited = 1;
    }

    // Process in 64-sample blocks holding DC constant so inner loops vectorize.
    // Corner frequency at 8 Msps: f_c = (8e6 / 64) * 2^-9 / (2*pi) ~= 38.9 Hz.
    const unsigned blk_sz = 64u;
    const uint8_t *raw_u8 = (const uint8_t *)raw_in;
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    const int16_t *raw_i16 = (const int16_t *)raw_in;
#endif

    unsigned pos = 0;
    while (pos < nsamples) {
        unsigned cnt = nsamples - pos;
        if (cnt > blk_sz) cnt = blk_sz;

        const int32_t dc_i_cur = g_dc_i >> 8;
        const int32_t dc_q_cur = g_dc_q >> 8;
        int32_t sum_i = 0;
        int32_t sum_q = 0;

        if (input_format == INPUT_UC8) {
            const uint8_t *src = raw_u8 + 2u * pos;
            int16_t *dst = iq_out + 2u * pos;
            for (unsigned k = 0; k < cnt; k++) {
                int32_t iv = ((int32_t)src[2u * k] << 4) - 2040;
                int32_t qv = ((int32_t)src[2u * k + 1u] << 4) - 2040;
                sum_i += iv;
                sum_q += qv;
                int32_t oi = iv - dc_i_cur;
                int32_t oq = qv - dc_q_cur;
                if (oi > 32767) oi = 32767; else if (oi < -32767) oi = -32767;
                if (oq > 32767) oq = 32767; else if (oq < -32767) oq = -32767;
                dst[2u * k] = (int16_t)oi;
                dst[2u * k + 1u] = (int16_t)oq;
                if (want_power) {
                    power_sum += (double)oi * (double)oi + (double)oq * (double)oq;
                }
            }
        } else {
            int16_t *dst = iq_out + 2u * pos;
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
            const int16_t *src = raw_i16 + 2u * pos;
            for (unsigned k = 0; k < cnt; k++) {
                int32_t iv = (int32_t)src[2u * k];
                int32_t qv = (int32_t)src[2u * k + 1u];
                sum_i += iv;
                sum_q += qv;
                int32_t oi = iv - dc_i_cur;
                int32_t oq = qv - dc_q_cur;
                if (oi > 32767) oi = 32767; else if (oi < -32767) oi = -32767;
                if (oq > 32767) oq = 32767; else if (oq < -32767) oq = -32767;
                dst[2u * k] = (int16_t)oi;
                dst[2u * k + 1u] = (int16_t)oq;
                if (want_power) {
                    power_sum += (double)oi * (double)oi + (double)oq * (double)oq;
                }
            }
#else
            const uint8_t *src = raw_u8 + 4u * pos;
            for (unsigned k = 0; k < cnt; k++) {
                int32_t iv = (int16_t)((uint16_t)src[4u * k] | ((uint16_t)src[4u * k + 1u] << 8));
                int32_t qv = (int16_t)((uint16_t)src[4u * k + 2u] | ((uint16_t)src[4u * k + 3u] << 8));
                sum_i += iv;
                sum_q += qv;
                int32_t oi = iv - dc_i_cur;
                int32_t oq = qv - dc_q_cur;
                if (oi > 32767) oi = 32767; else if (oi < -32767) oi = -32767;
                if (oq > 32767) oq = 32767; else if (oq < -32767) oq = -32767;
                dst[2u * k] = (int16_t)oi;
                dst[2u * k + 1u] = (int16_t)oq;
                if (want_power) {
                    power_sum += (double)oi * (double)oi + (double)oq * (double)oq;
                }
            }
#endif
        }

        // Update exponential DC estimate after each full block.
        if (cnt == blk_sz) {
            int32_t mean_q8_i = sum_i << 2;  // (sum / 64) * 256
            int32_t mean_q8_q = sum_q << 2;
            g_dc_i += (mean_q8_i - g_dc_i) >> 9;
            g_dc_q += (mean_q8_q - g_dc_q) >> 9;
        }
        pos += cnt;
    }

    if (out_power) {
        *out_power = want_power ? (power_sum / (32768.0 * 32768.0)) : 0.0;
    }
}

// =========================================================================
// 128-point Radix-2 Cooley-Tukey Complex FFT & Carrier Estimation
// =========================================================================

static void v2_fft128(struct v2_cf *x) {
    // Bit-reversal permutation.
    for (int i = 0; i < V2_FFT_N; i++) {
        int j = g_fft_bitrev[i];
        if (i < j) {
            struct v2_cf tmp = x[i];
            x[i] = x[j];
            x[j] = tmp;
        }
    }

    // Stage 1 (len = 2): twiddle = (1, 0).
    for (int i = 0; i < V2_FFT_N; i += 2) {
        float ur = x[i].r, ui = x[i].i;
        float vr = x[i + 1].r, vi = x[i + 1].i;
        x[i].r     = ur + vr;
        x[i].i     = ui + vi;
        x[i + 1].r = ur - vr;
        x[i + 1].i = ui - vi;
    }

    // Stage 2 (len = 4): twiddles = (1, 0) and (0, -1).
    for (int i = 0; i < V2_FFT_N; i += 4) {
        float u0r = x[i].r,     u0i = x[i].i;
        float v0r = x[i + 2].r, v0i = x[i + 2].i;
        x[i].r     = u0r + v0r;
        x[i].i     = u0i + v0i;
        x[i + 2].r = u0r - v0r;
        x[i + 2].i = u0i - v0i;

        float u1r = x[i + 1].r, u1i = x[i + 1].i;
        float v1r = x[i + 3].r, v1i = x[i + 3].i;
        x[i + 1].r = u1r + v1i;
        x[i + 1].i = u1i - v1r;
        x[i + 3].r = u1r - v1i;
        x[i + 3].i = u1i + v1r;
    }

    // Stages 3..7 (len = 8..128).
    for (int len = 8; len <= V2_FFT_N; len <<= 1) {
        int half = len >> 1;
        int stride = V2_FFT_N / len;
        for (int i = 0; i < V2_FFT_N; i += len) {
            // k = 0: twiddle = (1, 0).
            {
                float ur = x[i].r, ui = x[i].i;
                float vr = x[i + half].r, vi = x[i + half].i;
                x[i].r        = ur + vr;
                x[i].i        = ui + vi;
                x[i + half].r = ur - vr;
                x[i + half].i = ui - vi;
            }
            int tw_idx = stride;
            for (int k = 1; k < half; k++, tw_idx += stride) {
                float wr = g_fft_tw_re[tw_idx];
                float wi = g_fft_tw_im[tw_idx];
                float ur = x[i + k].r,        ui = x[i + k].i;
                float vr = x[i + k + half].r, vi = x[i + k + half].i;
                float tr = wr * vr - wi * vi;
                float ti = wr * vi + wi * vr;
                x[i + k].r        = ur + tr;
                x[i + k].i        = ui + ti;
                x[i + k + half].r = ur - tr;
                x[i + k + half].i = ui - ti;
            }
        }
    }
}

// Estimate carrier frequency offset (Hz) from a 128-slot chip array at 2 MHz
// chip rate (15.625 kHz/bin) using parabolic interpolation around the peak.
static float v2_fft128_peak_freq(struct v2_cf *x, float max_freq_hz, float chip_rate_hz) {
    v2_fft128(x);

    float bin_hz = chip_rate_hz / (float)V2_FFT_N;
    int max_bin = (int)(max_freq_hz / bin_hz);
    if (max_bin > V2_FFT_N / 2 - 2) max_bin = V2_FFT_N / 2 - 2;
    if (max_bin < 1) max_bin = 1;

    // Only compute power for bins within [-(max_bin+1), +(max_bin+1)].
    float pwr[V2_FFT_N];
    int hi = max_bin + 1;
    for (int b = 0; b <= hi; b++) {
        pwr[b] = x[b].r * x[b].r + x[b].i * x[b].i;
    }
    int neg_lo = V2_FFT_N - hi;
    for (int b = neg_lo; b < V2_FFT_N; b++) {
        pwr[b] = x[b].r * x[b].r + x[b].i * x[b].i;
    }

    int best_b = 0;
    float best_p = pwr[0];
    for (int s = 1; s <= max_bin; s++) {
        if (pwr[s] > best_p) {
            best_p = pwr[s];
            best_b = s;
        }
        int neg = V2_FFT_N - s;
        if (pwr[neg] > best_p) {
            best_p = pwr[neg];
            best_b = neg;
        }
    }

    float pm = pwr[(best_b - 1) & (V2_FFT_N - 1)];
    float p0 = pwr[best_b];
    float pp = pwr[(best_b + 1) & (V2_FFT_N - 1)];
    float denom = pm - 2.0f * p0 + pp;
    float delta = 0.0f;
    if (denom < -1e-6f) {
        delta = 0.5f * (pm - pp) / denom;
        if (delta > 0.5f) delta = 0.5f;
        else if (delta < -0.5f) delta = -0.5f;
    }

    int signed_b = (best_b > V2_FFT_N / 2) ? (best_b - V2_FFT_N) : best_b;
    float freq = ((float)signed_b + delta) * bin_hz;
    if (freq > max_freq_hz) freq = max_freq_hz;
    if (freq < -max_freq_hz) freq = -max_freq_hz;
    return freq;
}

// Compute 4-sample coherent chip at sample index idx (8 Msps).
static inline struct v2_cf v2_chip4(const int16_t *iq, int idx) {
    const int16_t *p = iq + 2 * idx;
    struct v2_cf c;
    c.r = (float)((int32_t)p[0] + p[2] + p[4] + p[6]);
    c.i = (float)((int32_t)p[1] + p[3] + p[5] + p[7]);
    return c;
}

// Compute 4-sample intra-chip steered sum for large carrier offsets.
static inline struct v2_cf v2_chip4_steered(const int16_t *iq, int idx, float wr, float wi) {
    const int16_t *p = iq + 2 * idx;
    float pr = 1.0f, pi = 0.0f;
    float sr = 0.0f, si = 0.0f;
    for (int m = 0; m < 4; m++) {
        float x = (float)p[2 * m];
        float y = (float)p[2 * m + 1];
        sr += x * pr - y * pi;
        si += x * pi + y * pr;
        float nr = pr * wr - pi * wi;
        float ni = pr * wi + pi * wr;
        pr = nr;
        pi = ni;
    }
    struct v2_cf c = {sr, si};
    return c;
}

// =========================================================================
// RF Carrier-Frequency Memory Cache
// =========================================================================

static inline uint32_t v2_rf_hash(uint32_t icao) {
    return ((icao * 2654435761u) >> 23) & V2_RF_CACHE_MASK;
}

// Forget aircraft that left the known-address filter (silent for 1 to 2 minutes).
// The header-constrained search below already ignores them, but would still walk them.
static void v2_rf_purge(uint64_t ts12) {
    if (ts12 >= g_rf_last_purge && ts12 - g_rf_last_purge < 12000000ULL) return;  // once per second
    g_rf_last_purge = ts12;
    int kept = 0;
    for (int i = 0; i < g_rf_count; i++) {
        uint16_t idx = g_rf_valid_idx[i];
        if (icaoFilterTest(g_rf_cache[idx].icao)) g_rf_valid_idx[kept++] = idx;
        else g_rf_cache[idx].valid = 0;
    }
    g_rf_count = kept;
}

static void v2_rf_update(uint32_t icao, uint64_t ts12, int has_freq, double freq_hz) {
    if (icao == 0) return;
    v2_rf_purge(ts12);
    uint32_t base = v2_rf_hash(icao);
    struct v2_rf_entry *slot = NULL;
    struct v2_rf_entry *oldest = NULL;

    for (int step = 0; step < 8; step++) {
        struct v2_rf_entry *e = &g_rf_cache[(base + (uint32_t)step) & V2_RF_CACHE_MASK];
        if (!e->valid) {
            if (!slot) slot = e;  // keep looking: a purge can leave holes before the entry
            continue;
        }
        if (e->icao == icao) {
            slot = e;
            break;
        }
        if (oldest == NULL || e->last_ts12 < oldest->last_ts12) {
            oldest = e;
        }
    }
    if (!slot) slot = oldest;

    if (!slot->valid || slot->icao != icao) {
        if (!slot->valid && g_rf_count < V2_RF_CACHE_SIZE) {
            g_rf_valid_idx[g_rf_count++] = (uint16_t)(slot - g_rf_cache);
        }
        slot->icao = icao;
        slot->clean_hits = 1;
        slot->last_ts12 = ts12;
        slot->valid = 1;
        if (has_freq) {
            slot->freq_hz = freq_hz;
            slot->freq_var = 4000.0 * 4000.0;
            slot->n_obs = 1;
            slot->has_freq = 1;
        } else {
            slot->freq_hz = 0.0;
            slot->freq_var = 1e12;
            slot->n_obs = 0;
            slot->has_freq = 0;
        }
        return;
    }

    slot->clean_hits++;
    slot->last_ts12 = ts12;
    if (has_freq) {
        if (!slot->has_freq || slot->n_obs == 0) {
            slot->freq_hz = freq_hz;
            slot->freq_var = 4000.0 * 4000.0;
            slot->n_obs = 1;
            slot->has_freq = 1;
        } else {
            double diff = freq_hz - slot->freq_hz;
            // Ignore extreme frequency outliers so single corrupt hits never poison cache.
            if (fabs(diff) < 40000.0) {
                double alpha = (slot->n_obs < 8u) ? (1.0 / (double)(slot->n_obs + 1u)) : 0.125;
                slot->freq_hz += alpha * diff;
                slot->freq_var = (1.0 - alpha) * (slot->freq_var + alpha * diff * diff);
                slot->n_obs++;
            }
        }
    }
}

// =========================================================================
// Deduplication Ring Buffer
// =========================================================================

static int v2_dedup_check(uint64_t ts12, const uint8_t *msg, int msgbits) {
    int nbytes = msgbits >> 3;
    for (int i = 0; i < V2_DEDUP_SIZE; i++) {
        const struct v2_dedup_entry *e = &g_dedup[i];
        if (!e->valid || e->msgbits != (uint8_t)msgbits) continue;
        uint64_t dt = (ts12 >= e->ts12) ? (ts12 - e->ts12) : (e->ts12 - ts12);
        if (dt <= V2_DEDUP_WIN_12M && memcmp(e->msg, msg, (size_t)nbytes) == 0) {
            return 1;
        }
    }
    return 0;
}

static void v2_dedup_insert(uint64_t ts12, const uint8_t *msg, int msgbits) {
    struct v2_dedup_entry *e = &g_dedup[g_dedup_next & V2_DEDUP_MASK];
    e->ts12 = ts12;
    e->msgbits = (uint8_t)msgbits;
    memcpy(e->msg, msg, (size_t)(msgbits >> 3));
    e->valid = 1;
    g_dedup_next++;
}

// =========================================================================
// Stage A: Coherent-Chip Matched Filter, Envelope & Noise Floor
// =========================================================================

static void v2_compute_env_8m(const int16_t * restrict iq, int nsamples,
                              int use_subband, uint16_t * restrict env_out) {
    int n_chips = nsamples - 3;
    if (n_chips <= 0) return;

    const int tile = 64;
    if (!use_subband) {
        for (int base = 0; base < n_chips; base += tile) {
            int cnt = n_chips - base;
            if (cnt > tile) cnt = tile;

            // De-interleave into L1-resident contiguous arrays so the coherent
            // sum and branchless cubic log2 auto-vectorize cleanly.
            float ti[68], tq[68];
            const int16_t * restrict src = iq + 2 * base;
            int n_load = cnt + 3;
            for (int k = 0; k < n_load; k++) {
                ti[k] = (float)src[2 * k];
                tq[k] = (float)src[2 * k + 1];
            }

            float pwr[64];
            for (int k = 0; k < cnt; k++) {
                float ic = ti[k] + ti[k + 1] + ti[k + 2] + ti[k + 3];
                float qc = tq[k] + tq[k + 1] + tq[k + 2] + tq[k + 3];
                pwr[k] = ic * ic + qc * qc + 1.0f;
            }

            uint16_t * restrict dst = env_out + base;
            for (int k = 0; k < cnt; k++) {
                float v = pwr[k];
                uint32_t bits;
                memcpy(&bits, &v, sizeof(bits));
                int32_t exp_unbiased = (int32_t)(bits >> 23) - 127;
                uint32_t mant_bits = (bits & 0x007FFFFFu) | 0x3F800000u;
                float mant_f;
                memcpy(&mant_f, &mant_bits, sizeof(mant_f));
                float m = mant_f - 1.0f;
                float frac = m * (1.4180f + m * (-0.5880f + 0.1700f * m));
                dst[k] = (uint16_t)(256.0f * ((float)exp_unbiased + frac));
            }
        }
    } else {
        // 3-subband chip filterbank: DC, +667 kHz, -667 kHz (30 deg/sample).
        const float c30 = 0.8660254f;
        const float s30 = 0.5f;
        for (int base = 0; base < n_chips; base += tile) {
            int cnt = n_chips - base;
            if (cnt > tile) cnt = tile;
            float ti[68], tq[68];
            const int16_t * restrict src = iq + 2 * base;
            int n_load = cnt + 3;
            for (int k = 0; k < n_load; k++) {
                ti[k] = (float)src[2 * k];
                tq[k] = (float)src[2 * k + 1];
            }
            float pwr[64];
            for (int k = 0; k < cnt; k++) {
                float i0 = ti[k],     q0 = tq[k];
                float i1 = ti[k + 1], q1 = tq[k + 1];
                float i2 = ti[k + 2], q2 = tq[k + 2];
                float i3 = ti[k + 3], q3 = tq[k + 3];

                float dc_r = i0 + i1 + i2 + i3;
                float dc_i = q0 + q1 + q2 + q3;
                float p0 = dc_r * dc_r + dc_i * dc_i;

                float ar = i0 + c30 * i1 + s30 * i2;
                float ai = q0 + c30 * q1 + s30 * q2;
                float br = s30 * i1 + c30 * i2 + i3;
                float bi = s30 * q1 + c30 * q2 + q3;

                float pp_r = ar + bi, pp_i = ai - br;
                float pm_r = ar - bi, pm_i = ai + br;
                float pp = pp_r * pp_r + pp_i * pp_i;
                float pm = pm_r * pm_r + pm_i * pm_i;

                float pmax = (pp > p0) ? pp : p0;
                pmax = (pm > pmax) ? pm : pmax;
                pwr[k] = pmax + 1.0f;
            }
            uint16_t * restrict dst = env_out + base;
            for (int k = 0; k < cnt; k++) {
                dst[k] = v2_log2_q8(pwr[k]);
            }
        }
    }
}

static uint16_t v2_estimate_noise_env(const uint16_t *env, int len, int stride) {
    if (len <= 0) return 1;
    if (stride < 1) stride = 1;
    // Bin by env >> 5 (320 bins cover 0..10239, ~0.38 dB per bin, 1.28 KB stack).
    uint32_t hist[320];
    memset(hist, 0, sizeof(hist));
    uint32_t total = 0;
    for (int k = 0; k < len; k += stride) {
        uint32_t b = env[k] >> 5;
        if (b >= 320u) b = 319u;
        hist[b]++;
        total++;
    }
    if (total == 0) return 1;
    uint32_t target = (total * 40u) / 100u;  // 40th percentile
    if (target == 0) target = 1;
    uint32_t acc = 0;
    for (uint32_t b = 0; b < 320u; b++) {
        acc += hist[b];
        if (acc >= target) {
            uint16_t v = (uint16_t)((b << 5) + 16u);
            return (v > 0) ? v : 1;
        }
    }
    return 1;
}

// =========================================================================
// Stage B: Two-Tier Collision-Tolerant Preamble Detector
// =========================================================================

// Tier 1: Pure branchless uint16_t SIMD scan (16 lanes/vec on AVX2, 8 on NEON).
// Splits the 12 floor-clamped quiet slots into 3 groups of 4 and drops the
// loudest group, giving zero-division collision tolerance (up to 4 contiguous
// collided slots) with non-saturating uint16_t SNR output.
static void v2_tier1_score_8m(const uint16_t * restrict env, int scan_start,
                              int scan_end, uint16_t noise_env,
                              int use_diffpre, uint16_t * restrict score_out) {
    if (scan_end <= scan_start) return;

    const uint16_t flr = noise_env;
    // Compensate for taking the 2 quieter groups of 4 while keeping weak DF17/DF11.
    const uint16_t t1_min = (uint16_t)(use_diffpre ? V2_DB(1.1f) : V2_DB(1.9f));
    const uint16_t t1_avg = (uint16_t)V2_DB(3.6f);

    for (int j = scan_start; j < scan_end; j++) {
        uint16_t p0 = env[j + 0];
        uint16_t p1 = env[j + 8];
        uint16_t p2 = env[j + 28];
        uint16_t p3 = env[j + 36];

        uint16_t pmin01 = (p0 < p1) ? p0 : p1;
        uint16_t pmin23 = (p2 < p3) ? p2 : p3;
        uint16_t p_min  = (pmin01 < pmin23) ? pmin01 : pmin23;
        uint16_t p_avg  = (uint16_t)((uint16_t)((uint16_t)(p0 + p1) + (uint16_t)(p2 + p3)) >> 2);

        // 12 quiet slots at 0.5, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 5.5, 6.0, 6.5, 7.0, 7.5 us.
        uint16_t g0  = env[j + 4];   g0  = (g0  > flr) ? g0  : flr;
        uint16_t g1  = env[j + 12];  g1  = (g1  > flr) ? g1  : flr;
        uint16_t g2  = env[j + 16];  g2  = (g2  > flr) ? g2  : flr;
        uint16_t g3  = env[j + 20];  g3  = (g3  > flr) ? g3  : flr;
        uint16_t g4  = env[j + 24];  g4  = (g4  > flr) ? g4  : flr;
        uint16_t g5  = env[j + 32];  g5  = (g5  > flr) ? g5  : flr;
        uint16_t g6  = env[j + 40];  g6  = (g6  > flr) ? g6  : flr;
        uint16_t g7  = env[j + 44];  g7  = (g7  > flr) ? g7  : flr;
        uint16_t g8  = env[j + 48];  g8  = (g8  > flr) ? g8  : flr;
        uint16_t g9  = env[j + 52];  g9  = (g9  > flr) ? g9  : flr;
        uint16_t g10 = env[j + 56];  g10 = (g10 > flr) ? g10 : flr;
        uint16_t g11 = env[j + 60];  g11 = (g11 > flr) ? g11 : flr;

        // Average each group of 4 (max sum < 36000, strictly fits uint16_t).
        uint16_t b0 = (uint16_t)((uint16_t)((uint16_t)(g0 + g1) + (uint16_t)(g2 + g3)) >> 2);
        uint16_t b1 = (uint16_t)((uint16_t)((uint16_t)(g4 + g5) + (uint16_t)(g6 + g7)) >> 2);
        uint16_t b2 = (uint16_t)((uint16_t)((uint16_t)(g8 + g9) + (uint16_t)(g10 + g11)) >> 2);

        uint16_t bmax01 = (b0 > b1) ? b0 : b1;
        uint16_t bmax   = (bmax01 > b2) ? bmax01 : b2;
        uint16_t q_est  = (uint16_t)((uint16_t)((uint16_t)(b0 + b1 + b2) - bmax) >> 1);

        uint16_t d_min = (p_min > q_est) ? (uint16_t)(p_min - q_est) : 0;
        uint16_t d_avg = (p_avg > q_est) ? (uint16_t)(p_avg - q_est) : 0;
        uint16_t ok    = (uint16_t)((d_min >= t1_min) & (d_avg >= t1_avg));
        score_out[j]   = ok ? (uint16_t)(d_min + d_avg) : 0;
    }
}

// Tier 2: Relaxed geometric sanity + optional differential-phase check on
// surviving local maxima only (protects weak/multipath/collided DF17 & DF11).
static int v2_tier2_preamble_8m(const uint16_t *env, const int16_t *iq,
                                int j, uint16_t noise_env,
                                int allow_diffpre, int *used_diffpre) {
    if (used_diffpre) *used_diffpre = 0;

    uint16_t p0 = env[j + 0];
    uint16_t p1 = env[j + 8];
    uint16_t p2 = env[j + 28];
    uint16_t p3 = env[j + 36];

    uint16_t ps[4] = {p0, p1, p2, p3};
    uint16_t p_min = ps[0], p_2min = ps[1], p_max = ps[0];
    if (p_min > p_2min) { uint16_t t = p_min; p_min = p_2min; p_2min = t; }
    if (ps[1] > p_max) p_max = ps[1];
    for (int i = 2; i < 4; i++) {
        uint16_t v = ps[i];
        if (v < p_min) { p_2min = p_min; p_min = v; }
        else if (v < p_2min) { p_2min = v; }
        if (v > p_max) p_max = v;
    }
    uint16_t p_avg = (uint16_t)(((uint32_t)p0 + p1 + p2 + p3) >> 2);

    static const uint8_t qoff[12] = {4, 12, 16, 20, 24, 32, 40, 44, 48, 52, 56, 60};
    uint32_t g_sum = 0;
    uint16_t g_max = 0, g_2max = 0;
    for (int i = 0; i < 12; i++) {
        uint16_t g = env[j + qoff[i]];
        if (g < noise_env) g = noise_env;
        g_sum += g;
        if (g > g_max) {
            g_2max = g_max;
            g_max = g;
        } else if (g > g_2max) {
            g_2max = g;
        }
    }
    uint16_t g_trim = (uint16_t)((g_sum - g_max) / 11u);
    int spread = (int)p_max - (int)p_min;

    // Gentle local chip-edge contrast: at least 2 of 4 pulses (or strong avg).
    int edge_ok = 0;
    if (p0 > env[j + 4] + V2_DB(0.5f)) edge_ok++;
    if (p1 > env[j + 4] + V2_DB(0.5f) && p1 > env[j + 12] + V2_DB(0.5f)) edge_ok++;
    if (p2 > env[j + 24] + V2_DB(0.5f) && p2 > env[j + 32] + V2_DB(0.5f)) edge_ok++;
    if (p3 > env[j + 32] + V2_DB(0.5f) && p3 > env[j + 40] + V2_DB(0.5f)) edge_ok++;

    int edge_pass = (edge_ok >= 2) || ((int)p_avg >= (int)g_trim + V2_DB(4.5f));
    if (spread <= V2_DB(20.0f) && edge_pass &&
        (int)p_min >= (int)g_trim + V2_DB(1.2f) &&
        (int)p_avg >= (int)g_trim + V2_DB(2.8f)) {
        int clean_quiet = ((int)g_max <= (int)p_min + V2_DB(0.5f));
        int one_coll    = ((int)g_2max <= (int)p_min + V2_DB(0.8f)) &&
                          ((int)g_trim + V2_DB(2.8f) <= (int)p_avg);
        if (clean_quiet || one_coll) return 1;
    }

    // Secondary differential-phase coherence preamble check (A2 / A6).
    if (allow_diffpre && iq != NULL && edge_ok >= 2 &&
        (int)p_2min >= (int)g_trim + V2_DB(3.2f) &&
        (int)g_2max <= (int)p_2min + V2_DB(0.8f) &&
        spread <= V2_DB(20.0f)) {
        struct v2_cf c0 = v2_chip4(iq, j + 0);
        struct v2_cf c1 = v2_chip4(iq, j + 8);
        struct v2_cf c2 = v2_chip4(iq, j + 28);
        struct v2_cf c3 = v2_chip4(iq, j + 36);

        float d01r = c1.r * c0.r + c1.i * c0.i;
        float d01i = c1.i * c0.r - c1.r * c0.i;
        float d23r = c3.r * c2.r + c3.i * c2.i;
        float d23i = c3.i * c2.r - c3.r * c2.i;
        float dot1 = d01r * d23r + d01i * d23i;
        float m1   = (d01r * d01r + d01i * d01i) * (d23r * d23r + d23i * d23i);

        float d02r = c2.r * c0.r + c2.i * c0.i;
        float d02i = c2.i * c0.r - c2.r * c0.i;
        float d13r = c3.r * c1.r + c3.i * c1.i;
        float d13i = c3.i * c1.r - c3.r * c1.i;
        float dot2 = d02r * d13r + d02i * d13i;
        float m2   = (d02r * d02r + d02i * d02i) * (d13r * d13r + d13i * d13i);

        if (m1 > 1.0f && m2 > 1.0f &&
            dot1 > 0.0f && dot1 * dot1 > 0.80f * m1 &&
            dot2 > 0.0f && dot2 * dot2 > 0.80f * m2) {
            if (used_diffpre) *used_diffpre = 1;
            return 1;
        }
    }

    return 0;
}

// =========================================================================
// Stage E: Meet-in-the-Middle Chase-II Soft-Decision Decoder
// =========================================================================

// Per-half reliability normalization so amplitude steps between halves do not
// bias bit-flip cost comparisons.
static void v2_normalize_weights(const float *raw_rel, int nbits, float *w_out) {
    float sum1 = 0.0f;
    for (int k = 0; k < 56; k++) sum1 += raw_rel[k];
    float mean1 = sum1 / 56.0f;
    if (mean1 < 1e-6f) mean1 = 1.0f;
    float inv1 = 1.0f / mean1;
    for (int k = 0; k < 56; k++) {
        float v = raw_rel[k] * inv1;
        w_out[k] = (v > 4.0f) ? 4.0f : (v < 0.0f ? 0.0f : v);
    }

    if (nbits > 56) {
        float sum2 = 0.0f;
        for (int k = 56; k < 112; k++) sum2 += raw_rel[k];
        float mean2 = sum2 / 56.0f;
        if (mean2 < 1e-6f) mean2 = 1.0f;
        float inv2 = 1.0f / mean2;
        for (int k = 56; k < 112; k++) {
            float v = raw_rel[k] * inv2;
            w_out[k] = (v > 4.0f) ? 4.0f : (v < 0.0f ? 0.0f : v);
        }
    }
}

// Select the L least-reliable bits not excluded by excl_mask[2] (112-bit mask).
static int v2_select_weak_bits(const float *w, const uint64_t excl[2],
                               int start_bit, int max_l, int *out_bits) {
    float out_cost[V2_MITM_MAX_L];
    int n = 0;
    if (max_l > V2_MITM_MAX_L) max_l = V2_MITM_MAX_L;

    for (int b = start_bit; b < 112; b++) {
        if (excl && ((excl[b >> 6] >> (b & 63)) & 1ULL)) continue;
        float c = w[b];
        if (n < max_l) {
            int pos = n++;
            while (pos > 0 && out_cost[pos - 1] > c) {
                out_cost[pos] = out_cost[pos - 1];
                out_bits[pos] = out_bits[pos - 1];
                pos--;
            }
            out_cost[pos] = c;
            out_bits[pos] = b;
        } else if (c < out_cost[n - 1]) {
            int pos = n - 1;
            while (pos > 0 && out_cost[pos - 1] > c) {
                out_cost[pos] = out_cost[pos - 1];
                out_bits[pos] = out_bits[pos - 1];
                pos--;
            }
            out_cost[pos] = c;
            out_bits[pos] = b;
        }
    }
    return n;
}

// Enumerate all subsets of size <= max_w over `bits[0..n-1]` whose cost <= cap.
static int v2_enum_patterns(const int *bits, int n, const float *w,
                            int max_w, float cost_cap,
                            struct v2_mitm_pat *out, int max_out) {
    int cnt = 0;
    if (cnt < max_out) {
        out[cnt].syn = 0;
        out[cnt].mask = 0;
        out[cnt].cost = 0.0f;
        out[cnt].weight = 0;
        cnt++;
    }
    if (max_w < 1 || n < 1) return cnt;

    // Weight 1 (bits are sorted ascending by cost -> break on cap)
    for (int i = 0; i < n && cnt < max_out; i++) {
        float c1 = w[bits[i]];
        if (c1 > cost_cap) break;
        uint32_t s1 = g_crc24_syn[bits[i]];
        uint32_t m1 = 1u << i;
        out[cnt].syn = s1;
        out[cnt].mask = m1;
        out[cnt].cost = c1;
        out[cnt].weight = 1;
        cnt++;
    }
    if (max_w < 2) return cnt;

    // Weight 2
    for (int i = 0; i < n && cnt < max_out; i++) {
        float c1 = w[bits[i]];
        if (c1 > cost_cap) break;
        uint32_t s1 = g_crc24_syn[bits[i]];
        uint32_t m1 = 1u << i;
        for (int j = i + 1; j < n && cnt < max_out; j++) {
            float c2 = c1 + w[bits[j]];
            if (c2 > cost_cap) break;
            out[cnt].syn = s1 ^ g_crc24_syn[bits[j]];
            out[cnt].mask = m1 | (1u << j);
            out[cnt].cost = c2;
            out[cnt].weight = 2;
            cnt++;
        }
    }
    if (max_w < 3) return cnt;

    // Weight 3
    for (int i = 0; i < n && cnt < max_out; i++) {
        float c1 = w[bits[i]];
        if (c1 > cost_cap) break;
        uint32_t s1 = g_crc24_syn[bits[i]];
        uint32_t m1 = 1u << i;
        for (int j = i + 1; j < n && cnt < max_out; j++) {
            float c2 = c1 + w[bits[j]];
            if (c2 > cost_cap) break;
            uint32_t s2 = s1 ^ g_crc24_syn[bits[j]];
            uint32_t m2 = m1 | (1u << j);
            for (int k = j + 1; k < n && cnt < max_out; k++) {
                float c3 = c2 + w[bits[k]];
                if (c3 > cost_cap) break;
                out[cnt].syn = s2 ^ g_crc24_syn[bits[k]];
                out[cnt].mask = m2 | (1u << k);
                out[cnt].cost = c3;
                out[cnt].weight = 3;
                cnt++;
            }
        }
    }
    return cnt;
}

// Meet-in-the-Middle Chase-II syndrome hash solver.
// Finds lowest-cost (and runner-up) valid error patterns of weight <= max_flips
// over candidate bits `cand[0..n_cand-1]` matching `target_syn`.
static void v2_mitm_search(const uint8_t *base, uint32_t target_syn,
                           const float *w, const int *cand, int n_cand,
                           int max_flips, float base_cost, int base_flips,
                           float max_cost_cap, int require_icao,
                           int *has_best, float *best_cost, uint8_t *best_msg, int *best_flips,
                           int *has_second, float *second_cost) {
    if (max_flips < 0 || base_cost > max_cost_cap) return;

    float rem_cap = max_cost_cap - base_cost;
    if (rem_cap < 0.0f) return;

    // Interleave candidate bits between Group A and Group B for balanced cost.
    int g_a[V2_MITM_MAX_HALF], n_a = 0;
    int g_b[V2_MITM_MAX_HALF], n_b = 0;
    for (int i = 0; i < n_cand; i++) {
        if ((i & 1) == 0 && n_a < V2_MITM_MAX_HALF) g_a[n_a++] = cand[i];
        else if (n_b < V2_MITM_MAX_HALF) g_b[n_b++] = cand[i];
    }

    int w_a = (max_flips > 3) ? 3 : max_flips;
    int w_b = (max_flips > 3) ? 3 : max_flips;

    struct v2_mitm_pat pat_a[V2_MITM_MAX_PAT];
    struct v2_mitm_pat pat_b[V2_MITM_MAX_PAT];
    int cnt_a = v2_enum_patterns(g_a, n_a, w, w_a, rem_cap, pat_a, V2_MITM_MAX_PAT);
    int cnt_b = v2_enum_patterns(g_b, n_b, w, w_b, rem_cap, pat_b, V2_MITM_MAX_PAT);

    uint16_t gen = v2_mitm_next_gen();
    for (int i = 0; i < cnt_a; i++) {
        uint32_t idx = v2_mitm_hash(pat_a[i].syn);
        while (g_mitm_ht[idx].gen == gen) {
            idx = (idx + 1u) & V2_MITM_HT_MASK;
        }
        g_mitm_ht[idx].syn = pat_a[i].syn;
        g_mitm_ht[idx].mask_a = pat_a[i].mask;
        g_mitm_ht[idx].cost = pat_a[i].cost;
        g_mitm_ht[idx].weight = pat_a[i].weight;
        g_mitm_ht[idx].gen = gen;
    }

    uint8_t trial[MODES_LONG_MSG_BYTES];
    for (int j = 0; j < cnt_b; j++) {
        uint32_t need = target_syn ^ pat_b[j].syn;
        uint32_t idx = v2_mitm_hash(need);
        while (g_mitm_ht[idx].gen == gen) {
            if (g_mitm_ht[idx].syn == need) {
                int tot_w = (int)g_mitm_ht[idx].weight + (int)pat_b[j].weight;
                if (tot_w <= max_flips) {
                    float tot_cost = base_cost + g_mitm_ht[idx].cost + pat_b[j].cost;
                    if (tot_cost <= max_cost_cap) {
                        memcpy(trial, base, MODES_LONG_MSG_BYTES);
                        uint32_t ma = g_mitm_ht[idx].mask_a;
                        for (int k = 0; k < n_a; k++) {
                            if (ma & (1u << k)) v2_flip_bit(trial, g_a[k]);
                        }
                        uint32_t mb = pat_b[j].mask;
                        for (int k = 0; k < n_b; k++) {
                            if (mb & (1u << k)) v2_flip_bit(trial, g_b[k]);
                        }
                        if (v2_df17_semantic_valid(trial) &&
                            (!require_icao || icaoFilterTest(v2_msg_addr(trial))) &&
                            modesChecksum(trial, 112) == 0) {
                            if (!*has_best || tot_cost < *best_cost) {
                                if (*has_best && memcmp(trial, best_msg, MODES_LONG_MSG_BYTES) != 0) {
                                    *has_second = 1;
                                    *second_cost = *best_cost;
                                }
                                *has_best = 1;
                                *best_cost = tot_cost;
                                *best_flips = base_flips + tot_w;
                                memcpy(best_msg, trial, MODES_LONG_MSG_BYTES);
                            } else if (memcmp(trial, best_msg, MODES_LONG_MSG_BYTES) != 0) {
                                if (!*has_second || tot_cost < *second_cost) {
                                    *has_second = 1;
                                    *second_cost = tot_cost;
                                }
                            }
                        }
                    }
                }
            }
            idx = (idx + 1u) & V2_MITM_HT_MASK;
        }
    }
}

// Helper to record a candidate solution into (best, second-best).
static inline void v2_record_sol(const uint8_t *cand, float cost, int flips,
                                 int *has_best, float *best_cost,
                                 uint8_t *best_msg, int *best_flips,
                                 int *has_second, float *second_cost) {
    if (!*has_best || cost < *best_cost) {
        if (*has_best && memcmp(cand, best_msg, MODES_LONG_MSG_BYTES) != 0) {
            *has_second = 1;
            *second_cost = *best_cost;
        }
        *has_best = 1;
        *best_cost = cost;
        *best_flips = flips;
        memcpy(best_msg, cand, MODES_LONG_MSG_BYTES);
    } else if (memcmp(cand, best_msg, MODES_LONG_MSG_BYTES) != 0) {
        if (!*has_second || cost < *second_cost) {
            *has_second = 1;
            *second_cost = cost;
        }
    }
}

// Searches over many bit flips (stages 2 and 3 below) nearly always find some
// codeword, so a wrong one is best told apart by how clean the slicing was.
// Thresholds were chosen with tools/bench-v2-truth.py, see docs/validation-v2.md.
static int v2_soft_quality_ok(int q_frame, int is_coherent, int flips) {
    if (Modes.v2_soft_quality <= 0) return 1;
    int need = Modes.v2_soft_quality - (is_coherent ? 0 : 100);
    if (flips > 3) need += 50 * (flips - 3);
    return q_frame >= need;
}

// Stage E orchestrator:
//   1. Fast exact 2-bit lookup via modesChecksumLookup2_112()
//   2. DF17/DF18 Meet-in-the-Middle Chase-II (up to 5 flips coherent / 4 non-coh)
//   3. Tracked-aircraft header-constrained repair (with RF frequency check)
//   4. Statistically guarded AP 1-bit repair (DF0, 4, 5, 16, 20, 21)
static int v2_soft_repair(const uint8_t *orig_msg, int have_112,
                          const float *raw_rel, int q_frame,
                          int is_coherent, int use_rfmem,
                          int has_freq, float frame_freq_hz,
                          uint8_t *out_msg, int *out_bits, int *out_corr) {
    if (Modes.v2_no_soft || !Modes.check_crc || Modes.nfix_crc < 1) return 0;

    int df = orig_msg[0] >> 3;
    int is_ap = (df == 0 || df == 4 || df == 5 || df == 16 || df == 20 || df == 21);
    if (!have_112 && (!is_ap || q_frame < 260)) return 0;

    float w[112];
    v2_normalize_weights(raw_rel, have_112 ? 112 : 56, w);

    // ------------------------------------------------------------------
    // E1 & E2: DF17 / DF18 fast 2-bit lookup + Meet-in-the-Middle Chase-II
    // ------------------------------------------------------------------
    if (have_112) {
        int max_flips = is_coherent ? 5 : 4;
        int cand_l    = is_coherent ? 24 : 20;
        float max_cost_2bit = is_coherent ? 1.25f : 1.00f;
        float max_cost_mitm = is_coherent ? 2.05f : 1.50f;
        float min_margin    = is_coherent ? 0.38f : 0.42f;
        float df_bit_cap    = is_coherent ? 0.95f : 0.85f;

        // Fast exact 2-bit lookup for DF17/18 (and 1-bit DF flip to 17/18).
        for (int target_df = 17; target_df <= 18; target_df++) {
            uint8_t base[MODES_LONG_MSG_BYTES];
            memcpy(base, orig_msg, MODES_LONG_MSG_BYTES);
            int df_flips = 0;
            float df_cost = 0.0f;
            int df_ok = 1;
            for (int b = 0; b < 5; b++) {
                uint32_t want = (uint32_t)((target_df >> (4 - b)) & 1);
                if (v2_get_bit(base, b) != want) {
                    if (w[b] > df_bit_cap) { df_ok = 0; break; }
                    v2_flip_bit(base, b);
                    df_flips++;
                    df_cost += w[b];
                }
            }
            if (!df_ok || df_flips > 2 || df_cost > max_cost_2bit) continue;
            uint32_t syn = modesChecksum(base, 112);
            if (syn == 0 && df_flips >= 1) {
                if (v2_df17_semantic_valid(base) && icaoFilterTest(v2_msg_addr(base))) {
                    memcpy(out_msg, base, MODES_LONG_MSG_BYTES);
                    *out_bits = 112;
                    *out_corr = df_flips;
                    g_v2s.soft2_acc++;
                    g_fix_method = V2_FIX_LOOKUP2;
                    return 1;
                }
            } else if (df_flips <= 1) {
                int b0 = -1, b1 = -1;
                if (df_flips == 0 && modesChecksumLookup2_112(syn, &b0, &b1) &&
                    b0 >= 5 && b1 >= 5) {
                    float c = w[b0] + w[b1];
                    if (c <= max_cost_2bit && w[b0] <= 0.90f && w[b1] <= 0.90f) {
                        v2_flip_bit(base, b0);
                        v2_flip_bit(base, b1);
                        if (v2_df17_semantic_valid(base) &&
                            icaoFilterTest(v2_msg_addr(base)) &&
                            modesChecksum(base, 112) == 0) {
                            memcpy(out_msg, base, MODES_LONG_MSG_BYTES);
                            *out_bits = 112;
                            *out_corr = 2;
                            g_v2s.soft2_acc++;
                            g_fix_method = V2_FIX_LOOKUP2;
                            return 1;
                        }
                    }
                } else if (df_flips == 1) {
                    int b = v2_syn1_lookup(syn);
                    if (b >= 5 && w[b] <= 0.90f && (df_cost + w[b]) <= max_cost_2bit) {
                        v2_flip_bit(base, b);
                        if (v2_df17_semantic_valid(base) &&
                            icaoFilterTest(v2_msg_addr(base)) &&
                            modesChecksum(base, 112) == 0) {
                            memcpy(out_msg, base, MODES_LONG_MSG_BYTES);
                            *out_bits = 112;
                            *out_corr = 2;
                            g_v2s.soft2_acc++;
                            g_fix_method = V2_FIX_LOOKUP2;
                            return 1;
                        }
                    }
                }
            }
        }

        // General DF17 / DF18 Meet-in-the-Middle Chase-II search (skip on low quality).
        // Skip before running the search if q_frame cannot pass v2_soft_quality_ok()
        // for any flip count (the threshold only increases with flips > 3).
        const int soft_q_possible = v2_soft_quality_ok(q_frame, is_coherent, 0);
        if (soft_q_possible && q_frame >= 305) {
            int has_best = 0, has_second = 0, best_flips = 0;
            float best_cost = 1e9f, second_cost = 1e9f;
            uint8_t best_msg[MODES_LONG_MSG_BYTES];

            uint64_t excl_df[2] = {0x1FULL, 0ULL};
            int cand_bits[V2_MITM_MAX_L];
            int n_cand = v2_select_weak_bits(w, excl_df, 5, cand_l, cand_bits);

            for (int target_df = 17; target_df <= 18; target_df++) {
                uint8_t base[MODES_LONG_MSG_BYTES];
                memcpy(base, orig_msg, MODES_LONG_MSG_BYTES);
                int df_flips = 0;
                float df_cost = 0.0f;
                int df_ok = 1;
                for (int b = 0; b < 5; b++) {
                    uint32_t want = (uint32_t)((target_df >> (4 - b)) & 1);
                    if (v2_get_bit(base, b) != want) {
                        if (w[b] > df_bit_cap) { df_ok = 0; break; }
                        v2_flip_bit(base, b);
                        df_flips++;
                        df_cost += w[b];
                    }
                }
                if (!df_ok || df_flips > max_flips || df_cost > max_cost_mitm) continue;
                uint32_t syn = modesChecksum(base, 112);
                v2_mitm_search(base, syn, w, cand_bits, n_cand,
                               max_flips - df_flips, df_cost, df_flips,
                               max_cost_mitm, /*require_icao=*/1,
                               &has_best, &best_cost, best_msg, &best_flips,
                               &has_second, &second_cost);
            }

            if (has_best && best_cost <= max_cost_mitm) {
                float need_m = (best_flips >= 5) ? 0.45f : min_margin;
                if (v2_soft_quality_ok(q_frame, is_coherent, best_flips) &&
                    (!has_second || (second_cost - best_cost) >= need_m)) {
                    memcpy(out_msg, best_msg, MODES_LONG_MSG_BYTES);
                    *out_bits = 112;
                    *out_corr = best_flips;
                    g_v2s.soft_df17_acc++;
                    g_fix_method = V2_FIX_MITM;
                    return 1;
                }
            }
        }

        // ------------------------------------------------------------------
        // E3: Tracked-aircraft header-constrained soft decoder (DF17 + ICAO)
        // ------------------------------------------------------------------
        if (soft_q_possible && g_rf_count > 0 && q_frame >= 255) {
            int max_hdr_flips = is_coherent ? 5 : 4;
            float max_hdr_cost = is_coherent ? 2.40f : 1.70f;
            float hdr_margin   = is_coherent ? 0.35f : 0.40f;

            // Precompute bitmask of weakest 32 bits for fast header prefilter.
            uint64_t weak_mask[2] = {0ULL, 0ULL};
            {
                float wtop[32];
                int itop[32];
                int nt = 0;
                for (int b = 0; b < 112; b++) {
                    float c = w[b];
                    if (nt < 32) {
                        int p = nt++;
                        while (p > 0 && wtop[p - 1] > c) {
                            wtop[p] = wtop[p - 1]; itop[p] = itop[p - 1]; p--;
                        }
                        wtop[p] = c; itop[p] = b;
                    } else if (c < wtop[31]) {
                        int p = 31;
                        while (p > 0 && wtop[p - 1] > c) {
                            wtop[p] = wtop[p - 1]; itop[p] = itop[p - 1]; p--;
                        }
                        wtop[p] = c; itop[p] = b;
                    }
                }
                for (int i = 0; i < nt; i++) {
                    weak_mask[itop[i] >> 6] |= (1ULL << (itop[i] & 63));
                }
            }

            // Exclude fixed header bits: DF (0..4) and ICAO (8..31). Leave CA (5..7) free.
            uint64_t excl_hdr[2] = {0xFFFFFF1FULL, 0ULL};
            int cand_body[V2_MITM_MAX_L];
            int n_body = v2_select_weak_bits(w, excl_hdr, 5, is_coherent ? 22 : 16, cand_body);

            int h_has_best = 0, h_has_second = 0, h_best_flips = 0;
            float h_best_cost = 1e9f, h_second_cost = 1e9f;
            uint8_t h_best_msg[MODES_LONG_MSG_BYTES];

            // Track up to 8 lowest-cost hypotheses that need >= 3 body flips (MITM).
            struct {
                uint8_t  hyp[MODES_LONG_MSG_BYTES];
                uint32_t syn;
                float    hcost;
                int      hflips;
            } mitm_cands[8];
            int n_mc = 0;

            for (int ri = 0; ri < g_rf_count; ri++) {
                const struct v2_rf_entry *e = &g_rf_cache[g_rf_valid_idx[ri]];
                if (!e->valid || e->clean_hits < 1 || !icaoFilterTest(e->icao)) continue;

                // RF frequency compatibility check when enabled.
                float rf_pen = 0.0f;
                if (use_rfmem && has_freq && e->has_freq &&
                    e->n_obs >= 2u && e->freq_var < (5000.0 * 5000.0)) {
                    double df_f = fabs((double)frame_freq_hz - e->freq_hz);
                    if (df_f > 25000.0) continue;
                    if (df_f > 8000.0) rf_pen = 0.25f;
                }

                uint8_t hyp[MODES_LONG_MSG_BYTES];
                memcpy(hyp, orig_msg, MODES_LONG_MSG_BYTES);
                int hflips = 0;
                float hcost = rf_pen;
                int hok = 1;

                // Apply DF=17 (bits 0..4).
                for (int b = 0; b < 5; b++) {
                    uint32_t want = (uint32_t)((17 >> (4 - b)) & 1);
                    if (v2_get_bit(hyp, b) != want) {
                        if (!((weak_mask[b >> 6] >> (b & 63)) & 1ULL)) { hok = 0; break; }
                        v2_flip_bit(hyp, b);
                        hflips++;
                        hcost += w[b];
                    }
                }
                if (!hok || hflips > max_hdr_flips || hcost > max_hdr_cost) continue;

                // Apply known ICAO (bits 8..31).
                for (int b = 8; b < 32; b++) {
                    uint32_t want = (e->icao >> (31 - b)) & 1u;
                    if (v2_get_bit(hyp, b) != want) {
                        if (!((weak_mask[b >> 6] >> (b & 63)) & 1ULL)) { hok = 0; break; }
                        v2_flip_bit(hyp, b);
                        hflips++;
                        hcost += w[b];
                    }
                }
                if (!hok || hflips > max_hdr_flips || hcost > max_hdr_cost) continue;

                uint32_t syn = modesChecksum(hyp, 112);
                if (syn == 0) {
                    if (v2_df17_semantic_valid(hyp)) {
                        v2_record_sol(hyp, hcost, hflips, &h_has_best, &h_best_cost,
                                      h_best_msg, &h_best_flips, &h_has_second, &h_second_cost);
                    }
                    continue;
                }

                int rem_flips = max_hdr_flips - hflips;
                if (rem_flips < 1) continue;

                // Fast 1-bit / 2-bit residual checks on all matching aircraft.
                int b1 = v2_syn1_lookup(syn);
                if (b1 >= 5 && !((excl_hdr[b1 >> 6] >> (b1 & 63)) & 1ULL)) {
                    float c = hcost + w[b1];
                    if (c <= max_hdr_cost) {
                        v2_flip_bit(hyp, b1);
                        if (v2_df17_semantic_valid(hyp) && modesChecksum(hyp, 112) == 0) {
                            v2_record_sol(hyp, c, hflips + 1, &h_has_best, &h_best_cost,
                                          h_best_msg, &h_best_flips, &h_has_second, &h_second_cost);
                        }
                        v2_flip_bit(hyp, b1);
                    }
                }

                if (rem_flips >= 2) {
                    int p0 = -1, p1 = -1;
                    if (modesChecksumLookup2_112(syn, &p0, &p1) &&
                        p0 >= 5 && p1 >= 5 &&
                        !((excl_hdr[p0 >> 6] >> (p0 & 63)) & 1ULL) &&
                        !((excl_hdr[p1 >> 6] >> (p1 & 63)) & 1ULL)) {
                        float c = hcost + w[p0] + w[p1];
                        if (c <= max_hdr_cost) {
                            v2_flip_bit(hyp, p0);
                            v2_flip_bit(hyp, p1);
                            if (v2_df17_semantic_valid(hyp) && modesChecksum(hyp, 112) == 0) {
                                v2_record_sol(hyp, c, hflips + 2, &h_has_best, &h_best_cost,
                                              h_best_msg, &h_best_flips, &h_has_second, &h_second_cost);
                            }
                            v2_flip_bit(hyp, p0);
                            v2_flip_bit(hyp, p1);
                        }
                    }
                }

                if (rem_flips >= 3) {
                    // Keep top 8 lowest-cost hypotheses for MITM body search.
                    if (n_mc < 8) {
                        int pos = n_mc++;
                        while (pos > 0 && mitm_cands[pos - 1].hcost > hcost) {
                            mitm_cands[pos] = mitm_cands[pos - 1];
                            pos--;
                        }
                        memcpy(mitm_cands[pos].hyp, hyp, MODES_LONG_MSG_BYTES);
                        mitm_cands[pos].syn = syn;
                        mitm_cands[pos].hcost = hcost;
                        mitm_cands[pos].hflips = hflips;
                    } else if (hcost < mitm_cands[7].hcost) {
                        int pos = 7;
                        while (pos > 0 && mitm_cands[pos - 1].hcost > hcost) {
                            mitm_cands[pos] = mitm_cands[pos - 1];
                            pos--;
                        }
                        memcpy(mitm_cands[pos].hyp, hyp, MODES_LONG_MSG_BYTES);
                        mitm_cands[pos].syn = syn;
                        mitm_cands[pos].hcost = hcost;
                        mitm_cands[pos].hflips = hflips;
                    }
                }
            }

            for (int m = 0; m < n_mc; m++) {
                int rem = max_hdr_flips - mitm_cands[m].hflips;
                if (rem >= 3) {
                    v2_mitm_search(mitm_cands[m].hyp, mitm_cands[m].syn, w,
                                   cand_body, n_body, rem,
                                   mitm_cands[m].hcost, mitm_cands[m].hflips,
                                   max_hdr_cost, /*require_icao=*/0,
                                   &h_has_best, &h_best_cost, h_best_msg, &h_best_flips,
                                   &h_has_second, &h_second_cost);
                }
            }

            if (h_has_best && h_best_cost <= max_hdr_cost &&
                v2_soft_quality_ok(q_frame, is_coherent, h_best_flips) &&
                (!h_has_second || (h_second_cost - h_best_cost) >= hdr_margin)) {
                memcpy(out_msg, h_best_msg, MODES_LONG_MSG_BYTES);
                *out_bits = 112;
                *out_corr = h_best_flips;
                g_v2s.soft_hdr_acc++;
                g_fix_method = V2_FIX_HDR;
                return 1;
            }
        }
    }

    // ------------------------------------------------------------------
    // E4: Statistically guarded AP 1-bit repair (DF0, 4, 5, 16, 20, 21)
    // ------------------------------------------------------------------
    if (is_ap && q_frame >= 260) {
        int nb = modesMessageLenByType(df);
        if (nb == 112 && !have_112) return 0;

        // Compute Coefficient of Variation (stddev / mean) over payload bits 5..nb-1.
        int cnt = nb - 5;
        float sum = 0.0f, sum2 = 0.0f;
        int widx[3] = {-1, -1, -1};
        float wval[3] = {1e9f, 1e9f, 1e9f};
        for (int b = 5; b < nb; b++) {
            float v = w[b];
            sum += v;
            sum2 += v * v;
            if (v < wval[0]) {
                wval[2] = wval[1]; widx[2] = widx[1];
                wval[1] = wval[0]; widx[1] = widx[0];
                wval[0] = v;       widx[0] = b;
            } else if (v < wval[1]) {
                wval[2] = wval[1]; widx[2] = widx[1];
                wval[1] = v;       widx[1] = b;
            } else if (v < wval[2]) {
                wval[2] = v;       widx[2] = b;
            }
        }
        float mean = sum / (float)cnt;
        float var = (sum2 / (float)cnt) - mean * mean;
        if (var < 0.0f) var = 0.0f;
        float cv = (mean > 1e-6f) ? (sqrtf(var) / mean) : 99.0f;

        // Require uniform reliability distribution (reject bursty noise) and
        // genuinely ambiguous weakest bit.
        if (cv < 0.70f && widx[0] >= 5 && wval[0] <= 0.50f && wval[2] <= 0.85f) {
            uint8_t tmp[MODES_LONG_MSG_BYTES];
            memcpy(tmp, orig_msg, (size_t)(nb >> 3));
            uint32_t crc0 = modesChecksum(tmp, nb);
            if (!icaoFilterTest(crc0)) {
                int shift = 112 - nb;
                int hit_bit = -1;
                int hit_cnt = 0;
                for (int t = 0; t < 3; t++) {
                    int b = widx[t];
                    if (b < 5) continue;
                    uint32_t cand_icao = crc0 ^ g_crc24_syn[b + shift];
                    if (icaoFilterTest(cand_icao)) {
                        hit_bit = b;
                        hit_cnt++;
                    }
                }
                if (hit_cnt == 1 && hit_bit >= 5) {
                    v2_flip_bit(tmp, hit_bit);
                    memcpy(out_msg, tmp, (size_t)(nb >> 3));
                    *out_bits = nb;
                    *out_corr = 1;
                    g_v2s.soft_ap_acc++;
                    g_fix_method = V2_FIX_AP1;
                    return 1;
                }
            }
        }
    }

    return 0;
}

// =========================================================================
// CRC Acceptance Helper (0-bit, 1-bit, 1-bit DF header flip)
// =========================================================================

static int v2_check_crc_fast(const uint8_t *msg_in, int have_112,
                             int allow_df_flip, int allow_ap_0bit,
                             uint8_t *out_msg, int *out_bits, int *out_corr) {
    if (v2_all_zero_56(msg_in)) return 0;

    // Any correction made below is a hard-decision single-bit repair.
    g_fix_method = V2_FIX_CRC1;

    int df = msg_in[0] >> 3;
    int msgbits = modesMessageLenByType(df);
    if (msgbits == 112 && !have_112) {
        // Still allow DF flip to short DF11? No, check below if allow_df_flip.
        return 0;
    }

    uint8_t buf[MODES_LONG_MSG_BYTES];
    memcpy(buf, msg_in, (size_t)(msgbits >> 3));
    uint32_t crc = modesChecksum(buf, msgbits);

    // 0-bit exact check.
    if (df == 11) {
        if ((crc & 0xFFFF80u) == 0) {
            if (crc == 0 || icaoFilterTest(v2_msg_addr(buf))) {
                memcpy(out_msg, buf, MODES_SHORT_MSG_BYTES);
                *out_bits = 56;
                *out_corr = 0;
                return 1;
            }
        }
    } else if (df == 17 || df == 18) {
        // Never reject an exact 0-bit CRC-24==0 DF17/18 frame on heuristics.
        if (crc == 0) {
            memcpy(out_msg, buf, MODES_LONG_MSG_BYTES);
            *out_bits = 112;
            *out_corr = 0;
            return 1;
        }
    } else if (df == 0 || df == 4 || df == 5 || df == 16 || df == 20 || df == 21) {
        if (allow_ap_0bit && icaoFilterTest(crc)) {
            memcpy(out_msg, buf, (size_t)(msgbits >> 3));
            *out_bits = msgbits;
            *out_corr = 0;
            return 1;
        }
    } else if (crc == 0 && Modes.check_crc == 0) {
        memcpy(out_msg, buf, (size_t)(msgbits >> 3));
        *out_bits = msgbits;
        *out_corr = 0;
        return 1;
    }

    if (!Modes.check_crc || Modes.nfix_crc < 1) return 0;

    // 1-bit error correction on DF17 / DF18 / DF11.
    if (df == 17 || df == 18) {
        int b = v2_syn1_lookup(crc);
        if (b >= 5) {
            v2_flip_bit(buf, b);
            if (v2_df17_semantic_valid(buf) && modesChecksum(buf, 112) == 0) {
                memcpy(out_msg, buf, MODES_LONG_MSG_BYTES);
                *out_bits = 112;
                *out_corr = 1;
                return 1;
            }
        }
    } else if (df == 11) {
        int b = v2_syn1_lookup(crc);
        if (b >= 56 + 5) {
            v2_flip_bit(buf, b - 56);
            uint32_t nc = modesChecksum(buf, 56);
            if (nc == 0 && icaoFilterTest(v2_msg_addr(buf))) {
                memcpy(out_msg, buf, MODES_SHORT_MSG_BYTES);
                *out_bits = 56;
                *out_corr = 1;
                return 1;
            }
            v2_flip_bit(buf, b - 56);
        }
        // Handle 1-bit DF11 errors when interrogator II/SI != 0 (lower 7 bits).
        // Require strictly one matching bit position whose ICAO passes icaoFilterTest().
        int hit_b = -1, hit_n = 0;
        for (int k = 5; k < 56; k++) {
            uint32_t syn = crc ^ g_crc24_syn[k + 56];
            if ((syn & 0xFFFF80u) == 0) {
                v2_flip_bit(buf, k);
                if (icaoFilterTest(v2_msg_addr(buf))) {
                    hit_b = k;
                    hit_n++;
                }
                v2_flip_bit(buf, k);
            }
        }
        if (hit_n == 1 && hit_b >= 5) {
            v2_flip_bit(buf, hit_b);
            memcpy(out_msg, buf, MODES_SHORT_MSG_BYTES);
            *out_bits = 56;
            *out_corr = 1;
            return 1;
        }
    }

    // 1-bit DF header flip to DF17, DF18, or DF11 (requires strict crc == 0 & known ICAO).
    if (allow_df_flip) {
        for (int b = 0; b < 5; b++) {
            uint8_t cand[MODES_LONG_MSG_BYTES];
            memcpy(cand, msg_in, have_112 ? MODES_LONG_MSG_BYTES : MODES_SHORT_MSG_BYTES);
            v2_flip_bit(cand, b);
            int ndf = cand[0] >> 3;
            if ((ndf == 17 || ndf == 18) && have_112) {
                if (v2_df17_semantic_valid(cand) &&
                    icaoFilterTest(v2_msg_addr(cand)) &&
                    modesChecksum(cand, 112) == 0) {
                    memcpy(out_msg, cand, MODES_LONG_MSG_BYTES);
                    *out_bits = 112;
                    *out_corr = 1;
                    return 1;
                }
            } else if (ndf == 11) {
                if (icaoFilterTest(v2_msg_addr(cand)) &&
                    modesChecksum(cand, 56) == 0) {
                    memcpy(out_msg, cand, MODES_SHORT_MSG_BYTES);
                    *out_bits = 56;
                    *out_corr = 1;
                    return 1;
                }
            }
        }
    }

    return 0;
}

// =========================================================================
// Stage D: Phase-Coherent 8 MHz Second Pass (LOO + De-Chirp + RF Memory)
// =========================================================================

// Project 56 bits starting at slot `start_slot` (or preamble + first 56 bits when `with_pre`).
static float v2_project_half_8m(const int16_t *iq, int pos, int start_bit,
                                int with_pre, float freq_hz, int allow_steer,
                                const uint8_t *init_bits, int n_iters,
                                uint8_t *out_bits, float *out_rel,
                                int *out_qcoh, float *out_freq_refined) {
    static const int pre_off[4] = {0, 8, 28, 36};

    int use_steer = (allow_steer && fabsf(freq_hz) > 400000.0f);
    float s_wr = 1.0f, s_wi = 0.0f;
    if (use_steer) {
        float ang = -V2_TWO_PI_F * freq_hz / V2_FS_8M;
        s_wr = cosf(ang);
        s_wi = sinf(ang);
    }

    float f_cur = freq_hz;
    float rho2 = 0.0f;
    struct v2_cf da[56], db[56], dpre[4] = {{0.0f, 0.0f}};
    struct v2_cf h = {0.0f, 0.0f};
    const int base_sidx = pos + V2_PRE_LEN_8M + start_bit * 8;

    for (int pass = 0; pass < 2; pass++) {
        float step_rad = -V2_TWO_PI_F * f_cur / V2_CHIP_RATE_HZ;
        float wr = cosf(step_rad);
        float wi = sinf(step_rad);
        // Double-angle powers of the 1-slot phasor (avoids extra cosf/sinf calls).
        float wr2 = wr * wr - wi * wi;
        float wi2 = 2.0f * wr * wi;
        float w4r = wr2 * wr2 - wi2 * wi2;
        float w4i = 2.0f * wr2 * wi2;
        float w8r = w4r * w4r - w4i * w4i;
        float w8i = 2.0f * w4r * w4i;
        float w16r = w8r * w8r - w8i * w8i;
        float w16i = 2.0f * w8r * w8i;

        h.r = 0.0f; h.i = 0.0f;
        float e_tot = 0.0f;
        struct v2_cf h1 = {0.0f, 0.0f}, h2 = {0.0f, 0.0f};
        int n_chips = 56;

        if (with_pre) {
            // Exact preamble slot phasors for slots {0, 2, 7, 9} via powers of w1.
            float w6r = w4r * wr2 - w4i * wi2;
            float w6i = w4r * wi2 + w4i * wr2;
            float w7r = w6r * wr - w6i * wi;
            float w7i = w6r * wi + w6i * wr;
            float w9r = w7r * wr2 - w7i * wi2;
            float w9i = w7r * wi2 + w7i * wr2;
            const float pcr[4] = {1.0f, wr2, w7r, w9r};
            const float pci[4] = {0.0f, wi2, w7i, w9i};
            for (int m = 0; m < 4; m++) {
                struct v2_cf pc = use_steer
                    ? v2_chip4_steered(iq, pos + pre_off[m], s_wr, s_wi)
                    : v2_chip4(iq, pos + pre_off[m]);
                float dr = pc.r * pcr[m] - pc.i * pci[m];
                float di = pc.r * pci[m] + pc.i * pcr[m];
                dpre[m].r = dr; dpre[m].i = di;
                h.r += dr; h.i += di;
                h1.r += dr; h1.i += di;
                e_tot += dr * dr + di * di;
            }
            n_chips += 4;
        }

        // Starting phasor at slot 16 + start_bit * 2.
        float pr, pi;
        if (start_bit == 0) {
            pr = w16r; pi = w16i;
        } else if (start_bit == 56) {
            // Slot 128 = 16 * 8 = 2^7.
            float w32r = w16r * w16r - w16i * w16i;
            float w32i = 2.0f * w16r * w16i;
            float w64r = w32r * w32r - w32i * w32i;
            float w64i = 2.0f * w32r * w32i;
            pr = w64r * w64r - w64i * w64i;
            pi = 2.0f * w64r * w64i;
        } else {
            float init_ang = step_rad * (float)(16 + start_bit * 2);
            pr = cosf(init_ang);
            pi = sinf(init_ang);
        }

        if (!use_steer) {
            for (int k = 0; k < 56; k++) {
                const int16_t *p = iq + 2 * (base_sidx + k * 8);
                float car = (float)((int32_t)p[0] + p[2] + p[4] + p[6]);
                float cai = (float)((int32_t)p[1] + p[3] + p[5] + p[7]);
                float cbr = (float)((int32_t)p[8] + p[10] + p[12] + p[14]);
                float cbi = (float)((int32_t)p[9] + p[11] + p[13] + p[15]);

                float dar = car * pr - cai * pi;
                float dai = car * pi + cai * pr;
                da[k].r = dar; da[k].i = dai;

                float br = pr * wr - pi * wi;
                float bi = pr * wi + pi * wr;
                float dbr = cbr * br - cbi * bi;
                float dbi = cbr * bi + cbi * br;
                db[k].r = dbr; db[k].i = dbi;

                float cwr = init_bits[k] ? dar : dbr;
                float cwi = init_bits[k] ? dai : dbi;
                h.r += cwr; h.i += cwi;
                if (k < 28) { h1.r += cwr; h1.i += cwi; }
                else        { h2.r += cwr; h2.i += cwi; }
                e_tot += cwr * cwr + cwi * cwi;

                float nr = pr * wr2 - pi * wi2;
                float ni = pr * wi2 + pi * wr2;
                pr = nr; pi = ni;
                if (k == 27) {
                    float mag2 = pr * pr + pi * pi;
                    if (mag2 > 1e-12f) {
                        float inv = 1.0f / sqrtf(mag2);
                        pr *= inv; pi *= inv;
                    }
                }
            }
        } else {
            for (int k = 0; k < 56; k++) {
                int sidx = base_sidx + k * 8;
                struct v2_cf ca = v2_chip4_steered(iq, sidx, s_wr, s_wi);
                struct v2_cf cb = v2_chip4_steered(iq, sidx + 4, s_wr, s_wi);

                float dar = ca.r * pr - ca.i * pi;
                float dai = ca.r * pi + ca.i * pr;
                da[k].r = dar; da[k].i = dai;

                float br = pr * wr - pi * wi;
                float bi = pr * wi + pi * wr;
                float dbr = cb.r * br - cb.i * bi;
                float dbi = cb.r * bi + cb.i * br;
                db[k].r = dbr; db[k].i = dbi;

                float cwr = init_bits[k] ? dar : dbr;
                float cwi = init_bits[k] ? dai : dbi;
                h.r += cwr; h.i += cwi;
                if (k < 28) { h1.r += cwr; h1.i += cwi; }
                else        { h2.r += cwr; h2.i += cwi; }
                e_tot += cwr * cwr + cwi * cwi;

                float nr = pr * wr2 - pi * wi2;
                float ni = pr * wi2 + pi * wr2;
                pr = nr; pi = ni;
                if (k == 27) {
                    float mag2 = pr * pr + pi * pi;
                    if (mag2 > 1e-12f) {
                        float inv = 1.0f / sqrtf(mag2);
                        pr *= inv; pi *= inv;
                    }
                }
            }
        }

        rho2 = (h.r * h.r + h.i * h.i) / ((float)n_chips * e_tot + 1e-6f);

        // Closed-form half-to-half residual frequency polish on pass 0.
        // Skip both rock-solid frames (>0.90) and low-coherence noise (<0.42).
        if (pass == 0 && rho2 >= 0.42f && rho2 <= 0.90f) {
            float cr_d = h2.r * h1.r + h2.i * h1.i;
            float ci_d = h2.i * h1.r - h2.r * h1.i;
            float dphi = atan2f(ci_d, cr_d);
            float dt = with_pre ? 30.1e-6f : 28.0e-6f;
            float df = dphi / (V2_TWO_PI_F * dt);
            if (fabsf(df) > 800.0f) {
                f_cur += df;
                float fmax = allow_steer ? 980000.0f : 480000.0f;
                if (f_cur > fmax) f_cur = fmax;
                if (f_cur < -fmax) f_cur = -fmax;
                continue;
            }
        }
        break;
    }

    // Early exit on clearly non-coherent trials before copy / LOO slicing / LLR math.
    if (rho2 < 0.38f) {
        if (out_qcoh) *out_qcoh = 0;
        if (out_freq_refined) *out_freq_refined = f_cur;
        return rho2;
    }

    memcpy(out_bits, init_bits, 56);

    // Optional decision-directed re-slicing iterations using Leave-One-Out reference.
    for (int it = 0; it < n_iters; it++) {
        float sr = 0.0f, si = 0.0f, e_tot = 0.0f;
        int n_chips = 56;
        if (with_pre) {
            for (int m = 0; m < 4; m++) {
                sr += dpre[m].r; si += dpre[m].i;
                e_tot += dpre[m].r * dpre[m].r + dpre[m].i * dpre[m].i;
            }
            n_chips += 4;
        }
        for (int k = 0; k < 56; k++) {
            struct v2_cf cw = out_bits[k] ? da[k] : db[k];
            float hr = h.r - cw.r;
            float hi = h.i - cw.i;
            float ya = da[k].r * hr + da[k].i * hi;
            float yb = db[k].r * hr + db[k].i * hi;
            uint8_t nb = (ya > yb) ? 1 : 0;
            out_bits[k] = nb;
            struct v2_cf ncw = nb ? da[k] : db[k];
            sr += ncw.r; si += ncw.i;
            e_tot += ncw.r * ncw.r + ncw.i * ncw.i;
        }
        h.r = sr; h.i = si;
        rho2 = (h.r * h.r + h.i * h.i) / ((float)n_chips * e_tot + 1e-6f);
    }

    // Final Leave-One-Out coherent LLR extraction.
    float num = 0.0f, den = 0.0f;
    for (int k = 0; k < 56; k++) {
        struct v2_cf cw = out_bits[k] ? da[k] : db[k];
        float hr = h.r - cw.r;
        float hi = h.i - cw.i;
        float ya = da[k].r * hr + da[k].i * hi;
        float yb = db[k].r * hr + db[k].i * hi;
        out_bits[k] = (ya > yb) ? 1 : 0;
        float diff = fabsf(ya - yb);
        out_rel[k] = diff;
        num += diff;
        den += fabsf(ya) + fabsf(yb);
    }
    if (out_qcoh) {
        *out_qcoh = (den > 1e-6f) ? (int)((num * 1000.0f) / den) : 0;
    }
    if (out_freq_refined) {
        *out_freq_refined = f_cur;
    }
    return rho2;
}

static float v2_est_freq_first56_8m(const int16_t *iq, int pos,
                                    const uint8_t *bits1, float max_freq_hz) {
    struct v2_cf fft_buf[V2_FFT_N];
    memset(fft_buf, 0, sizeof(fft_buf));

    static const int pre_off[4]  = {0, 8, 28, 36};
    static const int pre_slot[4] = {0, 2, 7, 9};
    for (int m = 0; m < 4; m++) {
        fft_buf[pre_slot[m]] = v2_chip4(iq, pos + pre_off[m]);
    }
    for (int k = 0; k < 56; k++) {
        int slot = 16 + 2 * k + (bits1[k] ? 0 : 1);
        int sidx = pos + V2_PRE_LEN_8M + 8 * k + (bits1[k] ? 0 : 4);
        fft_buf[slot] = v2_chip4(iq, sidx);
    }
    return v2_fft128_peak_freq(fft_buf, max_freq_hz, V2_CHIP_RATE_HZ);
}

static float v2_est_freq_second56_8m(const int16_t *iq, int pos,
                                     const uint8_t *bits2, float max_freq_hz) {
    struct v2_cf fft_buf[V2_FFT_N];
    memset(fft_buf, 0, sizeof(fft_buf));
    for (int k = 0; k < 56; k++) {
        int slot = 2 * k + (bits2[k] ? 0 : 1);
        int sidx = pos + V2_PRE_LEN_8M + 8 * (56 + k) + (bits2[k] ? 0 : 4);
        fft_buf[slot] = v2_chip4(iq, sidx);
    }
    return v2_fft128_peak_freq(fft_buf, max_freq_hz, V2_CHIP_RATE_HZ);
}

// Adaptive quarter-segment de-chirping + 2-pass forward-backward phase smoother (A4 / A6).
static int v2_coherent_chirp_smooth_8m(const int16_t *iq, int pos,
                                       const uint8_t *nc_bits, const float *nc_rel,
                                       float max_freq_hz, int use_rfmem,
                                       uint8_t *out_msg, int *out_bits, int *out_corr,
                                       float *out_freq) {
    g_v2s.stage_d_chirp_trials++;

    // Estimate carrier frequency independently on each 28-bit quarter.
    float fq[4];
    for (int q = 0; q < 4; q++) {
        struct v2_cf fb[V2_FFT_N];
        memset(fb, 0, sizeof(fb));
        int base = q * 28;
        for (int k = 0; k < 28; k++) {
            int bi = base + k;
            int slot = 2 * k + (nc_bits[bi] ? 0 : 1);
            int sidx = pos + V2_PRE_LEN_8M + 8 * bi + (nc_bits[bi] ? 0 : 4);
            fb[slot] = v2_chip4(iq, sidx);
        }
        fq[q] = v2_fft128_peak_freq(fb, max_freq_hz, V2_CHIP_RATE_HZ);
    }

    // Least-squares linear chirp fit over quarter centers x = {-1.5, -0.5, +0.5, +1.5}.
    static const float xc[4] = {-1.5f, -0.5f, 0.5f, 1.5f};
    float f0 = 0.25f * (fq[0] + fq[1] + fq[2] + fq[3]);
    float num = 0.0f;
    for (int q = 0; q < 4; q++) num += xc[q] * fq[q];
    float df_per_qtr = num / 5.0f;  // sum(xc^2) = 5.0
    float rate_hz_per_s = df_per_qtr / 28e-6f;
    // Cap chirp rate to physically plausible Doppler/LO drift.
    if (rate_hz_per_s > 4.0e9f) rate_hz_per_s = 4.0e9f;
    if (rate_hz_per_s < -4.0e9f) rate_hz_per_s = -4.0e9f;

    struct v2_cf da[112], db[112];
    for (int k = 0; k < 112; k++) {
        int sidx = pos + V2_PRE_LEN_8M + 8 * k;
        struct v2_cf ca = v2_chip4(iq, sidx);
        struct v2_cf cb = v2_chip4(iq, sidx + 4);

        float ta = ((float)k - 55.5f) * 1e-6f;
        float tb = ta + 0.5e-6f;
        float pha = -V2_TWO_PI_F * (f0 * ta + 0.5f * rate_hz_per_s * ta * ta);
        float phb = -V2_TWO_PI_F * (f0 * tb + 0.5f * rate_hz_per_s * tb * tb);
        float car = cosf(pha), cai = sinf(pha);
        float cbr = cosf(phb), cbi = sinf(phb);
        da[k].r = ca.r * car - ca.i * cai;
        da[k].i = ca.r * cai + ca.i * car;
        db[k].r = cb.r * cbr - cb.i * cbi;
        db[k].i = cb.r * cbi + cb.i * cbr;
    }

    uint8_t bits[112];
    float rel[112];
    memcpy(bits, nc_bits, 112);

    const float alpha = 0.25f;
    const float oma = 1.0f - alpha;
    struct v2_cf hf[112], hb[112];
    int qcoh = 0;

    for (int iter = 0; iter < 2; iter++) {
        struct v2_cf cw0 = bits[0] ? da[0] : db[0];
        hf[0] = cw0;
        for (int k = 1; k < 112; k++) {
            struct v2_cf cw = bits[k] ? da[k] : db[k];
            hf[k].r = oma * hf[k - 1].r + alpha * cw.r;
            hf[k].i = oma * hf[k - 1].i + alpha * cw.i;
        }
        struct v2_cf cwl = bits[111] ? da[111] : db[111];
        hb[111] = cwl;
        for (int k = 110; k >= 0; k--) {
            struct v2_cf cw = bits[k] ? da[k] : db[k];
            hb[k].r = oma * hb[k + 1].r + alpha * cw.r;
            hb[k].i = oma * hb[k + 1].i + alpha * cw.i;
        }

        float snum = 0.0f, sden = 0.0f;
        for (int k = 0; k < 112; k++) {
            float hr = 0.0f, hi = 0.0f;
            if (k > 0) { hr += hf[k - 1].r; hi += hf[k - 1].i; }
            if (k < 111) { hr += hb[k + 1].r; hi += hb[k + 1].i; }
            float ya = da[k].r * hr + da[k].i * hi;
            float yb = db[k].r * hr + db[k].i * hi;
            bits[k] = (ya > yb) ? 1 : 0;
            float d = fabsf(ya - yb);
            rel[k] = d;
            snum += d;
            sden += fabsf(ya) + fabsf(yb);
        }
        qcoh = (sden > 1e-6f) ? (int)((snum * 1000.0f) / sden) : 0;
    }

    (void)nc_rel;
    if (qcoh < 180) return 0;

    uint8_t msg[MODES_LONG_MSG_BYTES];
    v2_pack_bits(bits, 112, msg);
    if (v2_check_crc_fast(msg, 1, /*allow_df_flip=*/1, /*allow_ap_0bit=*/1,
                          out_msg, out_bits, out_corr)) {
        if (out_freq) *out_freq = f0;
        g_v2s.stage_d_chirp_acc++;
        return 1;
    }
    if (v2_soft_repair(msg, 1, rel, qcoh, /*is_coherent=*/1, use_rfmem,
                       1, f0, out_msg, out_bits, out_corr)) {
        if (out_freq) *out_freq = f0;
        g_v2s.stage_d_chirp_acc++;
        return 1;
    }
    return 0;
}

// Evaluate a full coherent decode at offset `pos` with given carrier frequency `f1`.
static int v2_try_coherent_at_freq(const int16_t *iq, int pos, int buf_n,
                                   const uint8_t *nc_bits, const float *nc_rel,
                                   int have_112, float f1, int is_forced_freq,
                                   int allow_steer, int n_iters, int use_rfmem,
                                   int *out_passed_rho, float *out_rho1,
                                   uint8_t *out_msg, int *out_bits, int *out_corr,
                                   float *out_f1_ref) {
    float rho_gate_0bit = is_forced_freq ? 0.38f : 0.41f;
    float rho_gate_full = is_forced_freq ? 0.46f : 0.50f;
    uint8_t cbits[112];
    float crel[112];
    int qcoh1 = 0;
    float f1_ref = f1;

    float rho1 = v2_project_half_8m(iq, pos, 0, /*with_pre=*/1, f1, allow_steer,
                                    nc_bits, n_iters, cbits, crel, &qcoh1, &f1_ref);
    if (out_f1_ref) *out_f1_ref = f1_ref;
    if (out_rho1) *out_rho1 = rho1;
    if (rho1 < rho_gate_0bit) {
        if (out_passed_rho) *out_passed_rho = 0;
        return 0;
    }
    int full_coh = (rho1 >= rho_gate_full);
    if (out_passed_rho) *out_passed_rho = full_coh;

    int qcoh2 = 0;
    int can_112 = have_112 && (pos + V2_LONG_LEN_8M <= buf_n);

    if (can_112) {
        // v2_project_half_8m leaves its outputs untouched when coherence is too
        // low: start from the non-coherent second half rather than stack contents.
        memcpy(cbits + 56, nc_bits + 56, 56);
        memcpy(crel + 56, nc_rel + 56, 56 * sizeof(float));
        float rho2 = v2_project_half_8m(iq, pos, 56, /*with_pre=*/0, f1_ref, allow_steer,
                                        nc_bits + 56, n_iters, cbits + 56, crel + 56,
                                        &qcoh2, NULL);
        // Smart second-half frequency handling: re-run FFT only if coherence drops.
        if (rho2 < 0.45f && !is_forced_freq) {
            float fmax = allow_steer ? 980000.0f : 480000.0f;
            float f2 = v2_est_freq_second56_8m(iq, pos, nc_bits + 56, fmax);
            uint8_t cb2b[56];
            float rel2b[56];
            memcpy(cb2b, nc_bits + 56, 56);
            memcpy(rel2b, nc_rel + 56, 56 * sizeof(float));
            int qcoh2b = 0;
            float rho2b = v2_project_half_8m(iq, pos, 56, /*with_pre=*/0, f2, allow_steer,
                                             nc_bits + 56, n_iters, cb2b, rel2b, &qcoh2b, NULL);
            if (rho2b > rho2) {
                memcpy(cbits + 56, cb2b, 56);
                memcpy(crel + 56, rel2b, 56 * sizeof(float));
                qcoh2 = qcoh2b;
            }
        }
    }

    uint8_t cmsg[MODES_LONG_MSG_BYTES];
    v2_pack_bits(cbits, can_112 ? 112 : 56, cmsg);
    int q_tot = can_112 ? ((qcoh1 + qcoh2) >> 1) : qcoh1;

    // Marginal-coherence tier: only accept exact 0-bit CRC-24 on DF17/18/11.
    if (!full_coh) {
        if (v2_all_zero_56(cmsg)) return 0;
        int df = cmsg[0] >> 3;
        if ((df == 17 || df == 18) && can_112) {
            if (modesChecksum(cmsg, 112) == 0) {
                memcpy(out_msg, cmsg, MODES_LONG_MSG_BYTES);
                *out_bits = 112;
                *out_corr = 0;
                return 1;
            }
        } else if (df == 11) {
            uint32_t crc = modesChecksum(cmsg, 56);
            if ((crc & 0xFFFF80u) == 0 && (crc == 0 || icaoFilterTest(v2_msg_addr(cmsg)))) {
                memcpy(out_msg, cmsg, MODES_SHORT_MSG_BYTES);
                *out_bits = 56;
                *out_corr = 0;
                return 1;
            }
        }
        return 0;
    }

    if (v2_check_crc_fast(cmsg, can_112, /*allow_df_flip=*/1, /*allow_ap_0bit=*/1,
                          out_msg, out_bits, out_corr)) {
        return 1;
    }

    // Stage E soft-decision repair on coherent frames with sufficient half quality.
    if (qcoh1 >= 255 && (!can_112 || qcoh2 >= 225)) {
        if (v2_soft_repair(cmsg, can_112, crel, q_tot, /*is_coherent=*/1, use_rfmem,
                           1, f1_ref, out_msg, out_bits, out_corr)) {
            return 1;
        }
    }

    // Optional split-half mixing when full coherent frame failed.
    if (can_112 && (qcoh1 >= 255 || qcoh2 >= 255)) {
        uint8_t mix_b[112];
        float mix_r[112];
        uint8_t mix_msg[MODES_LONG_MSG_BYTES];

        // Mix 1: coherent half 1 + non-coherent half 2.
        memcpy(mix_b, cbits, 56);
        memcpy(mix_b + 56, nc_bits + 56, 56);
        memcpy(mix_r, crel, 56 * sizeof(float));
        memcpy(mix_r + 56, nc_rel + 56, 56 * sizeof(float));
        v2_pack_bits(mix_b, 112, mix_msg);
        if (v2_check_crc_fast(mix_msg, 1, 1, 0, out_msg, out_bits, out_corr) ||
            v2_soft_repair(mix_msg, 1, mix_r, q_tot, 0, use_rfmem,
                           1, f1_ref, out_msg, out_bits, out_corr)) {
            g_v2s.stage_d_split++;
            return 1;
        }

        // Mix 2: non-coherent half 1 + coherent half 2.
        memcpy(mix_b, nc_bits, 56);
        memcpy(mix_b + 56, cbits + 56, 56);
        memcpy(mix_r, nc_rel, 56 * sizeof(float));
        memcpy(mix_r + 56, crel + 56, 56 * sizeof(float));
        v2_pack_bits(mix_b, 112, mix_msg);
        if (v2_check_crc_fast(mix_msg, 1, 1, 0, out_msg, out_bits, out_corr) ||
            v2_soft_repair(mix_msg, 1, mix_r, q_tot, 0, use_rfmem,
                           1, f1_ref, out_msg, out_bits, out_corr)) {
            g_v2s.stage_d_split++;
            return 1;
        }
    }

    return 0;
}

// =========================================================================
// Stage F: Conditional Complex-I/Q Successive Interference Cancellation
// =========================================================================

static void v2_demod_8m_window(const int16_t *iq, int buf_n,
                               uint64_t ts_base_12m, struct timespec sys_ts,
                               int is_sic_pass, int scan_start, int scan_end,
                               int end_of_input, int eof_limit_samples,
                               int arch, int *out_next_skip);

static void v2_try_sic_8m(const int16_t *iq, int buf_n, int tpos,
                          const uint8_t *msg, int msgbits, float noise_chip_pwr,
                          uint64_t ts_base_12m, struct timespec sys_ts,
                          int end_of_input, int eof_limit_samples, int arch) {
    if (tpos < 0 || tpos + V2_PRE_LEN_8M + msgbits * 8 > buf_n) return;

    static const int pre_off[4]  = {0, 8, 28, 36};
    static const int pre_slot[4] = {0, 2, 7, 9};
    static const int q_off[12]   = {4, 12, 16, 20, 24, 32, 40, 44, 48, 52, 56, 60};

    // Fast collision check: E_pulse >= 5*noise && E_empty >= 2.2*noise.
    // Save pulse chips and decoded bits so FFT and frequency polish reuse them.
    struct v2_cf pre_c[4];
    struct v2_cf p_chips[112];
    uint8_t msg_b[112];
    float e_pulse = 0.0f, e_empty = 0.0f;
    int n_pulse = 4 + msgbits;
    int n_empty = 12 + msgbits;

    for (int m = 0; m < 4; m++) {
        struct v2_cf c = v2_chip4(iq, tpos + pre_off[m]);
        pre_c[m] = c;
        e_pulse += c.r * c.r + c.i * c.i;
    }
    for (int m = 0; m < 12; m++) {
        struct v2_cf c = v2_chip4(iq, tpos + q_off[m]);
        e_empty += c.r * c.r + c.i * c.i;
    }
    for (int k = 0; k < msgbits; k++) {
        int b = (int)v2_get_bit(msg, k);
        msg_b[k] = (uint8_t)b;
        int base = tpos + V2_PRE_LEN_8M + 8 * k;
        struct v2_cf cp = v2_chip4(iq, base + (b ? 0 : 4));
        struct v2_cf ce = v2_chip4(iq, base + (b ? 4 : 0));
        p_chips[k] = cp;
        e_pulse += cp.r * cp.r + cp.i * cp.i;
        e_empty += ce.r * ce.r + ce.i * ce.i;
    }
    e_pulse /= (float)n_pulse;
    e_empty /= (float)n_empty;

    if (e_pulse < 5.0f * noise_chip_pwr || e_empty < 2.2f * noise_chip_pwr) return;

    g_v2s.sic_trials++;

    // Extract local window for residual subtraction.
    int w_start = (tpos - 48) & ~1;
    if (w_start < 0) w_start = 0;
    int w_end = tpos + V2_PRE_LEN_8M + msgbits * 8 + 1008;
    if (w_end > buf_n) w_end = buf_n;
    int w_len = w_end - w_start;
    if (w_len < V2_SHORT_LEN_8M + 16 || w_len > V2_SIC_MAX_LEN) return;
    int win_pos = tpos - w_start;

    // Carrier frequency estimate from known decoded bits via 128-pt FFT.
    struct v2_cf fb[V2_FFT_N];
    memset(fb, 0, sizeof(fb));
    for (int m = 0; m < 4; m++) {
        fb[pre_slot[m]] = pre_c[m];
    }
    for (int k = 0; k < 56; k++) {
        fb[16 + 2 * k + (msg_b[k] ? 0 : 1)] = p_chips[k];
    }
    float f_est = v2_fft128_peak_freq(fb, 480000.0f, V2_CHIP_RATE_HZ);

    // Closed-form half-to-half frequency polish using a recursive phasor (no per-bit cosf/sinf).
    float sr_d = -V2_TWO_PI_F * f_est / V2_FS_8M;
    float sr_chip = sr_d * 4.0f;
    float wr_c = cosf(sr_chip), wi_c = sinf(sr_chip);
    float wr_b = wr_c * wr_c - wi_c * wi_c;
    float wi_b = 2.0f * wr_c * wi_c;
    // Slot 16 = 4 * 4 = 2^4 chips from tpos.
    float w2r = wr_b * wr_b - wi_b * wi_b;
    float w2i = 2.0f * wr_b * wi_b;
    float w4r = w2r * w2r - w2i * w2i;
    float w4i = 2.0f * w2r * w2i;
    float pr_p = w4r * w4r - w4i * w4i;
    float pi_p = 2.0f * w4r * w4i;
    struct v2_cf h_a = {0.0f, 0.0f}, h_b = {0.0f, 0.0f};
    int half_bits = msgbits >> 1;
    for (int k = 0; k < msgbits; k++) {
        struct v2_cf c = p_chips[k];
        float pr = pr_p, pi = pi_p;
        if (!msg_b[k]) {
            pr = pr_p * wr_c - pi_p * wi_c;
            pi = pr_p * wi_c + pi_p * wr_c;
        }
        float dr = c.r * pr - c.i * pi;
        float di = c.r * pi + c.i * pr;
        if (k < half_bits) { h_a.r += dr; h_a.i += di; }
        else               { h_b.r += dr; h_b.i += di; }
        float nr = pr_p * wr_b - pi_p * wi_b;
        float ni = pr_p * wi_b + pi_p * wr_b;
        pr_p = nr; pi_p = ni;
        if (k == 27 || k == 83) {
            float m2 = pr_p * pr_p + pi_p * pi_p;
            if (m2 > 1e-12f) {
                float inv = 1.0f / sqrtf(m2);
                pr_p *= inv; pi_p *= inv;
            }
        }
    }
    float dphi = atan2f(h_b.i * h_a.r - h_b.r * h_a.i, h_b.r * h_a.r + h_b.i * h_a.i);
    f_est += dphi / (V2_TWO_PI_F * (float)half_bits * 1e-6f);
    if (f_est > 480000.0f) f_est = 480000.0f;
    if (f_est < -480000.0f) f_est = -480000.0f;

    // Build recursive oscillator ONLY over Frame 1's active pulse span.
    int erot_len = win_pos + V2_PRE_LEN_8M + msgbits * 8 + 8;
    if (erot_len > w_len) erot_len = w_len;
    sr_d = -V2_TWO_PI_F * f_est / V2_FS_8M;
    float cwr = cosf(sr_d);
    float cwi = sinf(sr_d);
    float init_ang = sr_d * (float)(-win_pos);
    float pr = cosf(init_ang), pi = sinf(init_ang);
    struct v2_cf *erot = g_sic_erot;
    for (int n = 0; n < erot_len; n++) {
        erot[n].r = pr;
        erot[n].i = pi;
        float nr = pr * cwr - pi * cwi;
        float ni = pr * cwi + pi * cwr;
        pr = nr; pi = ni;
        if ((n & 63) == 63) {
            float m2 = pr * pr + pi * pi;
            if (m2 > 1e-12f) {
                float inv = 1.0f / sqrtf(m2);
                pr *= inv; pi *= inv;
            }
        }
    }

    // Average 6-sample complex baseband pulse template over s in [-1..+4].
    struct v2_cf tpl[6];
    int tcnt[6];
    memset(tpl, 0, sizeof(tpl));
    memset(tcnt, 0, sizeof(tcnt));

    const int16_t *w_iq = iq + 2 * w_start;
    for (int m = 0; m < 4; m++) {
        int pc = win_pos + pre_off[m];
        for (int s = -1; s <= 4; s++) {
            int idx = pc + s;
            if (idx < 0 || idx >= w_len) continue;
            float x = (float)w_iq[2 * idx];
            float y = (float)w_iq[2 * idx + 1];
            tpl[s + 1].r += x * erot[idx].r - y * erot[idx].i;
            tpl[s + 1].i += x * erot[idx].i + y * erot[idx].r;
            tcnt[s + 1]++;
        }
    }
    for (int k = 0; k < msgbits; k++) {
        int pc = win_pos + V2_PRE_LEN_8M + 8 * k + (msg_b[k] ? 0 : 4);
        for (int s = -1; s <= 4; s++) {
            int idx = pc + s;
            if (idx < 0 || idx >= w_len) continue;
            float x = (float)w_iq[2 * idx];
            float y = (float)w_iq[2 * idx + 1];
            tpl[s + 1].r += x * erot[idx].r - y * erot[idx].i;
            tpl[s + 1].i += x * erot[idx].i + y * erot[idx].r;
            tcnt[s + 1]++;
        }
    }
    for (int j = 0; j < 6; j++) {
        if (tcnt[j] > 0) {
            float inv = 1.0f / (float)tcnt[j];
            tpl[j].r *= inv;
            tpl[j].i *= inv;
        }
    }

    // Verify reconstructed 4-sample core template power matches E_pulse.
    float cr = 0.0f, ci = 0.0f;
    for (int j = 1; j <= 4; j++) { cr += tpl[j].r; ci += tpl[j].i; }
    float tpl_pwr = cr * cr + ci * ci;
    if (tpl_pwr < 0.15f * e_pulse || tpl_pwr > 3.5f * e_pulse) return;

    // Subtract reconstructed complex waveform into static residual buffer.
    int16_t *iq_res = g_sic_iq_res;
    memcpy(iq_res, w_iq, (size_t)(w_len * 2) * sizeof(int16_t));

    for (int m = 0; m < 4; m++) {
        int pc = win_pos + pre_off[m];
        for (int s = -1; s <= 4; s++) {
            int idx = pc + s;
            if (idx < 0 || idx >= w_len) continue;
            float tr = tpl[s + 1].r, ti = tpl[s + 1].i;
            // Re-rotate by conj(erot[idx]) = (erot.r, -erot.i).
            float sr = tr * erot[idx].r + ti * erot[idx].i;
            float si = ti * erot[idx].r - tr * erot[idx].i;
            iq_res[2 * idx]     = v2_clamp_i16((int32_t)iq_res[2 * idx]     - (int32_t)lrintf(sr));
            iq_res[2 * idx + 1] = v2_clamp_i16((int32_t)iq_res[2 * idx + 1] - (int32_t)lrintf(si));
        }
    }
    for (int k = 0; k < msgbits; k++) {
        int pc = win_pos + V2_PRE_LEN_8M + 8 * k + (msg_b[k] ? 0 : 4);
        for (int s = -1; s <= 4; s++) {
            int idx = pc + s;
            if (idx < 0 || idx >= w_len) continue;
            float tr = tpl[s + 1].r, ti = tpl[s + 1].i;
            float sr = tr * erot[idx].r + ti * erot[idx].i;
            float si = ti * erot[idx].r - tr * erot[idx].i;
            iq_res[2 * idx]     = v2_clamp_i16((int32_t)iq_res[2 * idx]     - (int32_t)lrintf(sr));
            iq_res[2 * idx + 1] = v2_clamp_i16((int32_t)iq_res[2 * idx + 1] - (int32_t)lrintf(si));
        }
    }

    // Re-scan strictly within Frame 1's collision footprint.
    int s_start = 4;
    int s_end = win_pos + V2_PRE_LEN_8M + (msgbits - 12) * 8;
    int max_end = w_len - (V2_SHORT_LEN_8M + 4);
    if (s_end > max_end) s_end = max_end;
    if (s_end <= s_start) return;

    int res_eof_lim = (eof_limit_samples >= 0) ? (eof_limit_samples - w_start) : -1;
    uint64_t w_ts12 = ts_base_12m + ((uint64_t)w_start * 3ULL) / 2ULL;
    v2_demod_8m_window(iq_res, w_len, w_ts12, sys_ts, /*is_sic_pass=*/1,
                       s_start, s_end, end_of_input, res_eof_lim, arch, NULL);
}

// =========================================================================
// Stage G: Fine MLAT Timing Refinement & Message Emission
// =========================================================================

static double v2_measure_sig_power_8m(const int16_t *iq, int pos, int buf_n,
                                      const uint8_t *msg, int msgbits) {
    static const int pre_off[4] = {0, 8, 28, 36};
    double sum = 0.0;
    int cnt = 0;
    for (int m = 0; m < 4; m++) {
        int idx = pos + pre_off[m];
        if (idx >= 0 && idx + 4 <= buf_n) {
            struct v2_cf c = v2_chip4(iq, idx);
            sum += (double)c.r * (double)c.r + (double)c.i * (double)c.i;
            cnt++;
        }
    }
    for (int k = 0; k < msgbits; k++) {
        int b = (int)v2_get_bit(msg, k);
        int idx = pos + V2_PRE_LEN_8M + 8 * k + (b ? 0 : 4);
        if (idx >= 0 && idx + 4 <= buf_n) {
            struct v2_cf c = v2_chip4(iq, idx);
            sum += (double)c.r * (double)c.r + (double)c.i * (double)c.i;
            cnt++;
        }
    }
    if (cnt == 0) return 0.0;
    double avg_chip = sum / (double)cnt;
    // Normalize 4-sample coherent chip sum (gain = 16) to [0, 1] full-scale power.
    double pwr = avg_chip / (16.0 * 32768.0 * 32768.0);
    if (pwr > 1.0) pwr = 1.0;
    if (pwr < 0.0) pwr = 0.0;
    return pwr;
}

static int v2_refine_timing_8m(const int16_t *iq, int pos, int buf_n,
                               const uint8_t *msg, int msgbits) {
    int best_off = 0;
    float best_corr = -1e30f;

    for (int off = -2; off <= 2; off++) {
        int p = pos + off;
        if (p < 0 || p + V2_PRE_LEN_8M + msgbits * 8 > buf_n) continue;
        float corr = 0.0f;
        for (int k = 0; k < msgbits; k++) {
            int idx = p + V2_PRE_LEN_8M + 8 * k;
            struct v2_cf ca = v2_chip4(iq, idx);
            struct v2_cf cb = v2_chip4(iq, idx + 4);
            float ma = sqrtf(ca.r * ca.r + ca.i * ca.i);
            float mb = sqrtf(cb.r * cb.r + cb.i * cb.i);
            corr += v2_get_bit(msg, k) ? (ma - mb) : (mb - ma);
        }
        if (corr > best_corr) {
            best_corr = corr;
            best_off = off;
        }
    }
    return pos + best_off;
}

static int v2_emit_message(const int16_t *iq, int buf_n, int tpos,
                           uint64_t ts_base_12m, struct timespec sys_ts,
                           int is_8m, int end_of_input, int eof_limit_samples,
                           const uint8_t *msg, int msgbits, int corrected,
                           double sig_power, int has_freq, float freq_hz,
                           int use_rfmem, int is_sic_pass) {
    // Strict EOF guard: never emit a frame extending past real tail samples.
    if (is_8m && end_of_input && eof_limit_samples >= 0) {
        if (tpos + V2_PRE_LEN_8M + msgbits * 8 > eof_limit_samples) {
            g_v2s.eof_drops++;
            return 0;
        }
    }

    uint64_t tp_u = (tpos > 0) ? (uint64_t)tpos : 0ULL;
    uint64_t ts12 = is_8m ? (ts_base_12m + (tp_u * 3ULL) / 2ULL) : (ts_base_12m + tp_u);

    if (v2_dedup_check(ts12, msg, msgbits)) {
        g_v2s.dedup_drops++;
        return 0;
    }
    v2_dedup_insert(ts12, msg, msgbits);

    uint8_t msg_copy[MODES_LONG_MSG_BYTES];
    memset(msg_copy, 0, sizeof(msg_copy));
    memcpy(msg_copy, msg, (size_t)(msgbits >> 3));

    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.timestampMsg = ts12;
    mm.sysTimestampMsg = sys_ts;
    mm.signalLevel = sig_power;
    decodeModesMessageCorrected(&mm, msg_copy, corrected);
    mm.timestampMsg = ts12;
    mm.sysTimestampMsg = sys_ts;
    mm.signalLevel = sig_power;

    int cidx = (corrected <= 0) ? 0 : (corrected >= 2 ? 2 : corrected);
    Modes.stats_current.demod_accepted[cidx]++;
    int nbits = (corrected <= 0) ? 0
        : (corrected > MODES_V2_MAX_FIX ? MODES_V2_MAX_FIX : corrected);
    Modes.stats_current.v2_corrected[nbits]++;
    if (g_frame_log) {
        fprintf(g_frame_log, "%llu ", (unsigned long long)ts12);
        for (int k = 0; k < (msgbits >> 3); k++) fprintf(g_frame_log, "%02x", msg[k]);
        fprintf(g_frame_log, " %d %s %d\n", corrected,
                v2_fix_names[corrected > 0 ? g_fix_method : V2_FIX_NONE], is_sic_pass);
    }
    if (mm.msgtype == 17) {
        Modes.stats_current.df17_8m[cidx]++;
    }
    Modes.stats_current.signal_power_sum += sig_power;
    Modes.stats_current.signal_power_count++;
    if (sig_power > Modes.stats_current.peak_signal_power) {
        Modes.stats_current.peak_signal_power = sig_power;
    }
    if (sig_power > V2_STRONG_SIG_PWR) {
        Modes.stats_current.strong_signal_count++;
    }
    if (is_sic_pass) {
        g_v2s.sic_acc++;
    }

    // Update RF cache & known-aircraft table on clean DF17, DF18, or DF11 (iid==0).
    if (corrected == 0 && (mm.msgtype == 17 || mm.msgtype == 18 ||
                           (mm.msgtype == 11 && mm.iid == 0))) {
        int hf = has_freq;
        float f = freq_hz;
        if (is_8m && use_rfmem && !hf && iq != NULL && tpos >= 0 &&
            tpos + V2_SHORT_LEN_8M <= buf_n) {
            uint8_t b1[56];
            for (int k = 0; k < 56; k++) b1[k] = (uint8_t)v2_get_bit(msg, k);
            f = v2_est_freq_first56_8m(iq, tpos, b1, 480000.0f);
            hf = 1;
        }
        v2_rf_update(mm.addr, ts12, (use_rfmem && hf), (double)f);
    }

    useModesMessage(&mm);
    return 1;
}

// =========================================================================
// Core 8 Msps Window Demodulator (Primary Pass & SIC Re-Scan)
// =========================================================================

static void v2_demod_8m_window(const int16_t *iq, int buf_n,
                               uint64_t ts_base_12m, struct timespec sys_ts,
                               int is_sic_pass, int scan_start, int scan_end,
                               int end_of_input, int eof_limit_samples,
                               int arch, int *out_next_skip) {
    if (buf_n < V2_SHORT_LEN_8M + 8) {
        if (out_next_skip) *out_next_skip = 0;
        return;
    }

    const int use_diffpre = ((arch == V2_ARCH_A2_DIFFPRE || arch == V2_ARCH_A6_FUSION) &&
                             !Modes.v2_no_diffpre);
    const int use_subband = (arch == V2_ARCH_A3_SUBBAND);
    const int allow_steer = (arch == V2_ARCH_A3_SUBBAND || arch == V2_ARCH_A6_FUSION);
    const int use_iter    = (arch == V2_ARCH_A2_DIFFPRE || arch == V2_ARCH_A6_FUSION);
    const int use_chirp   = ((arch == V2_ARCH_A4_PHASETRK || arch == V2_ARCH_A6_FUSION) &&
                             !Modes.v2_no_chirp);
    const int use_sic     = ((arch == V2_ARCH_A5_SIC_RFMEM || arch == V2_ARCH_A6_FUSION) &&
                             !Modes.v2_no_sic);
    const int use_rfmem   = ((arch == V2_ARCH_A5_SIC_RFMEM || arch == V2_ARCH_A6_FUSION) &&
                             !Modes.v2_no_rfmem);

    const float max_freq_hz = allow_steer ? 980000.0f : 480000.0f;
    const int n_iters = use_iter ? 1 : 0;

    // SIC uses dedicated static buffers (single-level re-scan) so it never clobbers globals.
    uint16_t *env = is_sic_pass ? g_sic_env : g_env_8m;
    uint16_t *score = is_sic_pass ? g_sic_score : g_pre_score_8m;

    double t0 = Modes.v2_stats ? v2_now_sec() : 0.0;
    v2_compute_env_8m(iq, buf_n, use_subband && !is_sic_pass, env);
    int env_len = buf_n - 3;
    int noise_span = (end_of_input && eof_limit_samples > 3 && eof_limit_samples < env_len)
        ? eof_limit_samples : env_len;
    uint16_t noise_env = v2_estimate_noise_env(env, noise_span, is_sic_pass ? 8 : 32);
    float noise_chip_pwr = v2_log2_q8_to_pwr(noise_env);
    if (Modes.v2_stats && !is_sic_pass) g_v2s.time_env_s += v2_now_sec() - t0;

    int max_scan = env_len - (V2_SHORT_LEN_8M + 4);
    if (scan_end > max_scan) scan_end = max_scan;
    if (scan_start < 0) scan_start = 0;
    if (scan_end <= scan_start) {
        if (out_next_skip) *out_next_skip = 0;
        return;
    }

    // Tier 1: Pure branchless SIMD preamble scorer over [scan_start, scan_end).
    double tp0 = Modes.v2_stats ? v2_now_sec() : 0.0;
    v2_tier1_score_8m(env, scan_start, scan_end, noise_env, use_diffpre, score);
    if (Modes.v2_stats && !is_sic_pass) g_v2s.time_pre_s += v2_now_sec() - tp0;

    int j = scan_start;
    int accepted_skip_to = 0;

    while (j < scan_end) {
        // Fast 64-bit word (4 x uint16_t) zero-skipping across quiet regions.
        while (j + 4 <= scan_end) {
            uint64_t w;
            memcpy(&w, &score[j], sizeof(w));
            if (w != 0) break;
            j += 4;
        }
        if (j >= scan_end) break;

        uint16_t s = score[j];
        if (s == 0) {
            j++;
            continue;
        }

        // Radius-2 local maximum (tie-break favors earliest peak): suppresses
        // duplicate triggers on wide noise/collision bumps without erasing
        // nearby distinct DF17/DF11 preambles.
        if (j > scan_start && score[j - 1] >= s) {
            j++;
            continue;
        }
        if (j - 2 >= scan_start && score[j - 2] >= s) {
            j++;
            continue;
        }
        if (j + 1 < scan_end && score[j + 1] > s) {
            j++;
            continue;
        }
        if (j + 2 < scan_end && score[j + 2] > s) {
            j++;
            continue;
        }

        // Tier 2: Light geometric sanity + optional differential-phase check.
        int was_diffpre = 0;
        double tp1 = Modes.v2_stats ? v2_now_sec() : 0.0;
        int t2_ok = v2_tier2_preamble_8m(env, iq, j, noise_env, use_diffpre, &was_diffpre);
        if (Modes.v2_stats && !is_sic_pass) g_v2s.time_pre_s += v2_now_sec() - tp1;
        if (!t2_ok) {
            j++;
            continue;
        }

        int cand_j = j;
        if (!is_sic_pass) {
            Modes.stats_current.demod_preambles++;
            g_v2s.preambles++;
            if (was_diffpre) g_v2s.diffpre_hits++;
        }

        // ------------------------------------------------------------------
        // Stage C: Fast Non-Coherent PPM Stage
        // ------------------------------------------------------------------
        double tc0 = Modes.v2_stats ? v2_now_sec() : 0.0;
        int pos = cand_j;
        int best_off = 0;
        int32_t best_sum = -1;
        const int32_t clip_align = (int32_t)V2_DB(18.0f);

        for (int off = -1; off <= 1; off++) {
            int p = cand_j + off;
            if (p < 0 || p + V2_SHORT_LEN_8M > env_len) continue;
            int32_t sum = 0;
            for (int k = 0; k < 56; k++) {
                int base = p + V2_PRE_LEN_8M + 8 * k;
                int32_t d = (int32_t)env[base] - (int32_t)env[base + 4];
                int32_t ad = (d < 0) ? -d : d;
                if (ad > clip_align) ad = clip_align;
                sum += ad;
            }
            if (sum > best_sum) {
                best_sum = sum;
                best_off = off;
            }
        }
        pos = cand_j + best_off;

        int have_112 = (pos + V2_LONG_LEN_8M <= env_len);
        uint8_t nc_bits[112];
        float   nc_rel[112];
        int32_t q1_sum = 0, q2_sum = 0;
        const int32_t clip_q = (int32_t)V2_DB(12.0f);
        const int32_t flr_i = (int32_t)noise_env;

        // Hard slice uses raw chip difference; soft reliability and frame quality
        // clamp both chips at noise_env so deep noise fades do not inflate SNR.
        // Distribution check (clip=12 dB): noise p50=241 p90=278 p99=313;
        // 3 dB p50=333; 5 dB p50=383; 7 dB p50=460; 10 dB p50=635.
        for (int k = 0; k < 56; k++) {
            int base = pos + V2_PRE_LEN_8M + 8 * k;
            int32_t ea = (int32_t)env[base];
            int32_t eb = (int32_t)env[base + 4];
            nc_bits[k] = (ea > eb) ? 1 : 0;
            int32_t eac = (ea > flr_i) ? ea : flr_i;
            int32_t ebc = (eb > flr_i) ? eb : flr_i;
            int32_t d = eac - ebc;
            int32_t ad = (d < 0) ? -d : d;
            if (ad > clip_q) ad = clip_q;
            nc_rel[k] = (float)ad;
            q1_sum += ad;
        }
        int q56 = (int)((q1_sum * 1000) / (56 * clip_q));

        // Cheaply reject obvious noise peaks (noise clamped q56 median = 241).
        if (q56 < 245) {
            if (Modes.v2_stats && !is_sic_pass) g_v2s.time_c_s += v2_now_sec() - tc0;
            j++;
            continue;
        }

        int q56_2 = 0;
        if (have_112) {
            for (int k = 56; k < 112; k++) {
                int base = pos + V2_PRE_LEN_8M + 8 * k;
                int32_t ea = (int32_t)env[base];
                int32_t eb = (int32_t)env[base + 4];
                nc_bits[k] = (ea > eb) ? 1 : 0;
                int32_t eac = (ea > flr_i) ? ea : flr_i;
                int32_t ebc = (eb > flr_i) ? eb : flr_i;
                int32_t d = eac - ebc;
                int32_t ad = (d < 0) ? -d : d;
                if (ad > clip_q) ad = clip_q;
                nc_rel[k] = (float)ad;
                q2_sum += ad;
            }
            q56_2 = (int)((q2_sum * 1000) / (56 * clip_q));
        }

        uint8_t nc_msg[MODES_LONG_MSG_BYTES];
        v2_pack_bits(nc_bits, have_112 ? 112 : 56, nc_msg);

        uint8_t acc_msg[MODES_LONG_MSG_BYTES];
        int acc_bits = 0, acc_corr = 0;
        int accepted = 0;
        int has_freq = 0;
        float acc_freq = 0.0f;

        int df_nc = nc_msg[0] >> 3;
        int long_non_es_weak = (have_112 && modesMessageLenByType(df_nc) == 112 &&
                                df_nc != 17 && df_nc != 18 && q56_2 < 225);

        if (!long_non_es_weak) {
            if (v2_check_crc_fast(nc_msg, have_112, /*allow_df_flip=*/1,
                                  /*allow_ap_0bit=*/1, acc_msg, &acc_bits, &acc_corr)) {
                accepted = 1;
                g_v2s.stage_c_acc++;
            }
        }
        if (Modes.v2_stats && !is_sic_pass) g_v2s.time_c_s += v2_now_sec() - tc0;

        // ------------------------------------------------------------------
        // Stage D: Phase-Coherent 8 MHz Second Pass
        // ------------------------------------------------------------------
        const int d_q56_gate = is_sic_pass ? 296 : 282;
        if (!accepted && q56 >= d_q56_gate && pos + V2_SHORT_LEN_8M <= buf_n) {
            double td0 = Modes.v2_stats ? v2_now_sec() : 0.0;
            g_v2s.stage_d_trials++;

            float f1 = v2_est_freq_first56_8m(iq, pos, nc_bits, max_freq_hz);
            int passed_rho = 0;
            float free_rho1 = 0.0f;
            float f1_ref = f1;

            if (v2_try_coherent_at_freq(iq, pos, buf_n, nc_bits, nc_rel, have_112,
                                        f1, /*is_forced=*/0, allow_steer, n_iters,
                                        use_rfmem, &passed_rho, &free_rho1,
                                        acc_msg, &acc_bits, &acc_corr, &f1_ref)) {
                accepted = 1;
                has_freq = 1;
                acc_freq = f1_ref;
                g_v2s.stage_d_acc++;
            }

            // Sub-sample +/-1 timing fallback reusing f1 (no extra FFT).
            if (!accepted && passed_rho && (q56 >= 295 || free_rho1 >= 0.58f)) {
                for (int toff = -1; toff <= 1; toff += 2) {
                    int tp = pos + toff;
                    if (tp < 0 || tp + V2_SHORT_LEN_8M > buf_n) continue;
                    int h112_t = (tp + V2_LONG_LEN_8M <= buf_n);
                    if (v2_try_coherent_at_freq(iq, tp, buf_n, nc_bits, nc_rel, h112_t,
                                                f1_ref, /*is_forced=*/0, allow_steer, n_iters,
                                                use_rfmem, NULL, NULL, acc_msg, &acc_bits,
                                                &acc_corr, &f1_ref)) {
                        accepted = 1;
                        pos = tp;
                        has_freq = 1;
                        acc_freq = f1_ref;
                        g_v2s.stage_d_timing_fb++;
                        break;
                    }
                }
            }

            // Adaptive quarter-segment de-chirping + forward-backward phase smoother (A4 / A6).
            if (!accepted && !passed_rho && use_chirp && have_112 &&
                q56 >= 340 && q56_2 >= 300 &&
                pos + V2_LONG_LEN_8M <= buf_n) {
                if (v2_coherent_chirp_smooth_8m(iq, pos, nc_bits, nc_rel, max_freq_hz,
                                                use_rfmem, acc_msg, &acc_bits, &acc_corr,
                                                &acc_freq)) {
                    accepted = 1;
                    has_freq = 1;
                }
            }

            if (Modes.v2_stats && !is_sic_pass) g_v2s.time_d_s += v2_now_sec() - td0;
        }

        // Fallback Stage E soft repair on non-coherent frame if Stage D did not accept.
        if (!accepted && q56 >= 305 && (!have_112 || q56_2 >= 255)) {
            double te0 = Modes.v2_stats ? v2_now_sec() : 0.0;
            int q_nc = have_112 ? ((q56 + q56_2) >> 1) : q56;
            if (v2_soft_repair(nc_msg, have_112, nc_rel, q_nc, /*is_coherent=*/0,
                               use_rfmem, 0, 0.0f, acc_msg, &acc_bits, &acc_corr)) {
                accepted = 1;
            }
            if (Modes.v2_stats && !is_sic_pass) g_v2s.time_e_s += v2_now_sec() - te0;
        }

        if (accepted) {
            double tg0 = Modes.v2_stats ? v2_now_sec() : 0.0;
            int tpos = v2_refine_timing_8m(iq, pos, buf_n, acc_msg, acc_bits);
            double sig_pwr = v2_measure_sig_power_8m(iq, tpos, buf_n, acc_msg, acc_bits);
            int emitted = v2_emit_message(iq, buf_n, tpos, ts_base_12m, sys_ts,
                                          /*is_8m=*/1, end_of_input, eof_limit_samples,
                                          acc_msg, acc_bits, acc_corr, sig_pwr,
                                          has_freq, acc_freq, use_rfmem, is_sic_pass);
            if (Modes.v2_stats && !is_sic_pass) g_v2s.time_g_s += v2_now_sec() - tg0;

            // Trigger Stage F (SIC) only on clean colliding primary-pass frames.
            if (emitted && !is_sic_pass && use_sic && acc_corr <= 1) {
                double tf0 = Modes.v2_stats ? v2_now_sec() : 0.0;
                v2_try_sic_8m(iq, buf_n, tpos, acc_msg, acc_bits, noise_chip_pwr,
                              ts_base_12m, sys_ts, end_of_input, eof_limit_samples, arch);
                if (Modes.v2_stats) g_v2s.time_f_s += v2_now_sec() - tf0;
            }

            // Advance past accepted message body.
            int skip_to = cand_j + V2_PRE_LEN_8M + (acc_bits - 12) * 8;
            if (skip_to > accepted_skip_to) accepted_skip_to = skip_to;
            if (skip_to > j) j = skip_to;
            continue;
        }

        if (!is_sic_pass) {
            Modes.stats_current.demod_rejected_bad++;
        }
        j++;
    }

    if (out_next_skip) {
        *out_next_skip = (accepted_skip_to > scan_end) ? (accepted_skip_to - scan_end) : 0;
    }
}

// =========================================================================
// 2.4 Msps Path: 5x Polyphase FIR Upsampling to 12 Msps
// =========================================================================

static void v2_upsample_24_to_12(const int16_t *iq_in, int in_len, int n_out_base,
                                 int16_t *iq_out) {
    for (int n = 0; n < n_out_base; n++) {
        int out_base = n * V2_FIR_PHASES;
        for (int p = 0; p < V2_FIR_PHASES; p++) {
            const int16_t *coef = g_fir24[p];
            int32_t si = 0, sq = 0;
            for (int t = 0; t < V2_FIR_TAPS; t++) {
                int idx = n - 3 + t;
                if (idx < 0) idx = 0;
                else if (idx >= in_len) idx = in_len - 1;
                int32_t c = coef[t];
                si += c * (int32_t)iq_in[2 * idx];
                sq += c * (int32_t)iq_in[2 * idx + 1];
            }
            iq_out[2 * (out_base + p)]     = v2_clamp_i16((si + 64) >> 7);
            iq_out[2 * (out_base + p) + 1] = v2_clamp_i16((sq + 64) >> 7);
        }
    }
}

static void v2_compute_env_12m(const int16_t *iq, int nsamples, uint16_t *env_out) {
    int n_chips = nsamples - 5;
    if (n_chips <= 0) return;
    for (int k = 0; k < n_chips; k++) {
        const int16_t *p = iq + 2 * k;
        int32_t ic = (int32_t)p[0] + p[2] + p[4] + p[6] + p[8] + p[10];
        int32_t qc = (int32_t)p[1] + p[3] + p[5] + p[7] + p[9] + p[11];
        float r = (float)ic, i = (float)qc;
        env_out[k] = v2_log2_q8(r * r + i * i + 1.0f);
    }
}

static inline struct v2_cf v2_chip6(const int16_t *iq, int idx) {
    const int16_t *p = iq + 2 * idx;
    struct v2_cf c;
    c.r = (float)((int32_t)p[0] + p[2] + p[4] + p[6] + p[8] + p[10]);
    c.i = (float)((int32_t)p[1] + p[3] + p[5] + p[7] + p[9] + p[11]);
    return c;
}

static uint16_t v2_score_preamble_12m(const uint16_t *env, int j, uint16_t noise_env) {
    uint16_t p0 = env[j + 0];
    uint16_t p1 = env[j + 12];
    uint16_t p2 = env[j + 42];
    uint16_t p3 = env[j + 54];

    uint16_t p_min = p0, p_max = p0;
    if (p1 < p_min) p_min = p1;
    if (p1 > p_max) p_max = p1;
    if (p2 < p_min) p_min = p2;
    if (p2 > p_max) p_max = p2;
    if (p3 < p_min) p_min = p3;
    if (p3 > p_max) p_max = p3;
    uint16_t p_avg = (uint16_t)(((uint32_t)p0 + p1 + p2 + p3) >> 2);
    if (p_avg <= noise_env + (uint16_t)V2_DB(3.8f)) return 0;

    static const uint8_t qoff[12] = {6, 18, 24, 30, 36, 48, 60, 66, 72, 78, 84, 90};
    uint32_t g_sum = 0;
    uint16_t g_max = 0, g_2max = 0;
    for (int i = 0; i < 12; i++) {
        uint16_t g = env[j + qoff[i]];
        g_sum += g;
        if (g > g_max) { g_2max = g_max; g_max = g; }
        else if (g > g_2max) { g_2max = g; }
    }
    uint16_t g_trim = (uint16_t)((g_sum - g_max) / 11u);
    uint16_t floor_q = (g_trim > noise_env) ? g_trim : noise_env;

    int snr_min = (int)p_min - (int)floor_q;
    int snr_avg = (int)p_avg - (int)floor_q;
    if (snr_min >= V2_DB(2.8f) && snr_avg >= V2_DB(4.2f) && (int)(p_max - p_min) <= V2_DB(12.5f)) {
        int clean_quiet = (g_max + V2_DB(1.2f) <= p_min);
        int one_coll    = (g_2max + V2_DB(2.0f) <= p_min) && (g_trim + V2_DB(4.5f) <= p_avg);
        if (clean_quiet || one_coll) {
            uint32_t sc = (uint32_t)(snr_min + snr_avg);
            if (sc >= (uint32_t)V2_DB(8.0f)) {
                return (sc > 65535u) ? 65535u : (uint16_t)sc;
            }
        }
    }
    return 0;
}

static void demodulate_v2_2400(struct mag_buf *mag) {
    if (mag->end_of_input) return;

    int arch = Modes.v2_arch;
    int use_rfmem = ((arch == V2_ARCH_A5_SIC_RFMEM || arch == V2_ARCH_A6_FUSION) &&
                     !Modes.v2_no_rfmem);

    const int trailing = (int)Modes.trailing_samples;
    const int total_in = trailing + (int)mag->length;
    const int16_t *iq_in = mag->iq_data;

    int start_in = g_carry_skip;
    int next_skip_out = 0;

    for (int base_in = 0; base_in < (int)mag->length; base_in += V2_CHUNK_IN_24M) {
        int step_in = (int)mag->length - base_in;
        if (step_in > V2_CHUNK_IN_24M) step_in = V2_CHUNK_IN_24M;

        int win_in = step_in + V2_GUARD_IN_24M;
        if (base_in + win_in > total_in) win_in = total_in - base_in;
        if (win_in < 16) break;

        v2_upsample_24_to_12(iq_in + 2 * base_in, win_in, win_in, g_iq_12m);
        int out_len = win_in * V2_FIR_PHASES;
        if (out_len < V2_SHORT_LEN_12M + 12) continue;

        v2_compute_env_12m(g_iq_12m, out_len, g_env_12m);
        int env_len = out_len - 5;
        uint16_t noise_env = v2_estimate_noise_env(g_env_12m, env_len, 16);
        uint16_t fast_thr = (uint16_t)(noise_env + (uint16_t)V2_DB(2.5f));

        int scan_end = step_in * V2_FIR_PHASES;
        int max_scan = env_len - (V2_SHORT_LEN_12M + 6);
        if (scan_end > max_scan) scan_end = max_scan;

        int j = (base_in == 0) ? (start_in * V2_FIR_PHASES) : next_skip_out;
        if (j < 0) j = 0;
        int accepted_skip_to = 0;
        int pend_j = -100;
        uint16_t pend_score = 0;
        uint64_t ts_base_12m = mag->sampleTimestamp + (uint64_t)base_in * 5ULL;

        while (j <= scan_end + 5) {
            uint16_t cs = 0;
            if (j < scan_end && g_env_12m[j] > fast_thr) {
                cs = v2_score_preamble_12m(g_env_12m, j, noise_env);
            }
            int flush = (pend_score > 0 && j - pend_j > 4);
            int save_cur = 0;
            if (cs > 0) {
                if (pend_score == 0) {
                    pend_j = j; pend_score = cs; j++; continue;
                } else if (j - pend_j > 4) {
                    flush = 1;
                    save_cur = 1;
                } else if (cs > pend_score) {
                    pend_j = j; pend_score = cs; j++; continue;
                } else {
                    j++; continue;
                }
            }
            if (!flush) { j++; continue; }

            int cand_j = pend_j;
            if (save_cur) { pend_j = j; pend_score = cs; }
            else { pend_j = -100; pend_score = 0; }
            Modes.stats_current.demod_preambles++;
            g_v2s.preambles++;

            // +/-2 sample alignment refinement at 12 Msps.
            int pos = cand_j;
            int32_t best_sum = -1;
            const int32_t clip_q = (int32_t)V2_DB(12.0f);
            for (int off = -2; off <= 2; off++) {
                int p = cand_j + off;
                if (p < 0 || p + V2_SHORT_LEN_12M > env_len) continue;
                int32_t s = 0;
                for (int k = 0; k < 56; k++) {
                    int b = p + V2_PRE_LEN_12M + 12 * k;
                    int32_t d = (int32_t)g_env_12m[b] - (int32_t)g_env_12m[b + 6];
                    int32_t ad = (d < 0) ? -d : d;
                    if (ad > clip_q) ad = clip_q;
                    s += ad;
                }
                if (s > best_sum) { best_sum = s; pos = p; }
            }

            int have_112 = (pos + V2_LONG_LEN_12M <= env_len);
            uint8_t bits[112];
            float rel[112];
            int32_t q1_sum = 0, q2_sum = 0;
            for (int k = 0; k < 56; k++) {
                int b = pos + V2_PRE_LEN_12M + 12 * k;
                int32_t d = (int32_t)g_env_12m[b] - (int32_t)g_env_12m[b + 6];
                bits[k] = (d > 0) ? 1 : 0;
                int32_t ad = (d < 0) ? -d : d;
                rel[k] = (float)((ad > clip_q) ? clip_q : ad);
                q1_sum += (ad > clip_q) ? clip_q : ad;
            }
            int q56 = (int)((q1_sum * 1000) / (56 * clip_q));
            if (q56 < 160) { j++; continue; }

            int q56_2 = 0;
            if (have_112) {
                for (int k = 56; k < 112; k++) {
                    int b = pos + V2_PRE_LEN_12M + 12 * k;
                    int32_t d = (int32_t)g_env_12m[b] - (int32_t)g_env_12m[b + 6];
                    bits[k] = (d > 0) ? 1 : 0;
                    int32_t ad = (d < 0) ? -d : d;
                    rel[k] = (float)((ad > clip_q) ? clip_q : ad);
                    q2_sum += (ad > clip_q) ? clip_q : ad;
                }
                q56_2 = (int)((q2_sum * 1000) / (56 * clip_q));
            }

            uint8_t msg[MODES_LONG_MSG_BYTES], acc_msg[MODES_LONG_MSG_BYTES];
            int acc_bits = 0, acc_corr = 0;
            v2_pack_bits(bits, have_112 ? 112 : 56, msg);

            int accepted = 0;
            if (v2_check_crc_fast(msg, have_112, 1, 1, acc_msg, &acc_bits, &acc_corr)) {
                accepted = 1;
                g_v2s.stage_c_acc++;
            } else {
                // Coherent LOO pass at 12 Msps (same 128-pt FFT at 2 MHz chip rate).
                struct v2_cf fb[V2_FFT_N];
                memset(fb, 0, sizeof(fb));
                static const int po[4] = {0, 12, 42, 54};
                static const int ps[4] = {0, 2, 7, 9};
                for (int m = 0; m < 4; m++) fb[ps[m]] = v2_chip6(g_iq_12m, pos + po[m]);
                for (int k = 0; k < 56; k++) {
                    int slot = 16 + 2 * k + (bits[k] ? 0 : 1);
                    int idx = pos + V2_PRE_LEN_12M + 12 * k + (bits[k] ? 0 : 6);
                    fb[slot] = v2_chip6(g_iq_12m, idx);
                }
                float f1 = v2_fft128_peak_freq(fb, 480000.0f, V2_CHIP_RATE_HZ);
                float sr = -V2_TWO_PI_F * f1 / V2_CHIP_RATE_HZ;
                float wr = cosf(sr), wi = sinf(sr);
                float wr2 = wr * wr - wi * wi, wi2 = 2.0f * wr * wi;

                int n_use = have_112 ? 112 : 56;
                struct v2_cf da[112], db[112], h = {0.0f, 0.0f};
                float e_tot = 0.0f;
                for (int m = 0; m < 4; m++) {
                    struct v2_cf c = v2_chip6(g_iq_12m, pos + po[m]);
                    float a = sr * (float)ps[m];
                    float cr = cosf(a), ci = sinf(a);
                    float dr = c.r * cr - c.i * ci;
                    float di = c.r * ci + c.i * cr;
                    h.r += dr; h.i += di;
                    e_tot += dr * dr + di * di;
                }
                float a0 = sr * 16.0f;
                float pr = cosf(a0), pi = sinf(a0);
                for (int k = 0; k < n_use; k++) {
                    int idx = pos + V2_PRE_LEN_12M + 12 * k;
                    struct v2_cf ca = v2_chip6(g_iq_12m, idx);
                    struct v2_cf cb = v2_chip6(g_iq_12m, idx + 6);
                    da[k].r = ca.r * pr - ca.i * pi;
                    da[k].i = ca.r * pi + ca.i * pr;
                    float br = pr * wr - pi * wi;
                    float bi = pr * wi + pi * wr;
                    db[k].r = cb.r * br - cb.i * bi;
                    db[k].i = cb.r * bi + cb.i * br;
                    struct v2_cf cw = bits[k] ? da[k] : db[k];
                    h.r += cw.r; h.i += cw.i;
                    e_tot += cw.r * cw.r + cw.i * cw.i;
                    float nr = pr * wr2 - pi * wi2;
                    float ni = pr * wi2 + pi * wr2;
                    pr = nr; pi = ni;
                }
                float rho2 = (h.r * h.r + h.i * h.i) / ((float)(4 + n_use) * e_tot + 1e-6f);
                if (rho2 >= 0.54f) {
                    uint8_t cbits[112];
                    float crel[112];
                    for (int k = 0; k < n_use; k++) {
                        struct v2_cf cw = bits[k] ? da[k] : db[k];
                        float hr = h.r - cw.r, hi = h.i - cw.i;
                        float ya = da[k].r * hr + da[k].i * hi;
                        float yb = db[k].r * hr + db[k].i * hi;
                        cbits[k] = (ya > yb) ? 1 : 0;
                        crel[k] = fabsf(ya - yb);
                    }
                    uint8_t cmsg[MODES_LONG_MSG_BYTES];
                    v2_pack_bits(cbits, n_use, cmsg);
                    int q_tot = have_112 ? ((q56 + q56_2) >> 1) : q56;
                    if (v2_check_crc_fast(cmsg, have_112, 1, 1, acc_msg, &acc_bits, &acc_corr) ||
                        v2_soft_repair(cmsg, have_112, crel, q_tot, 1, use_rfmem,
                                       1, f1, acc_msg, &acc_bits, &acc_corr)) {
                        accepted = 1;
                        g_v2s.stage_d_acc++;
                    }
                }
                if (!accepted && q56 >= 200) {
                    int q_tot = have_112 ? ((q56 + q56_2) >> 1) : q56;
                    if (v2_soft_repair(msg, have_112, rel, q_tot, 0, use_rfmem,
                                       0, 0.0f, acc_msg, &acc_bits, &acc_corr)) {
                        accepted = 1;
                    }
                }
            }

            if (accepted) {
                double sum_p = 0.0;
                int cnt_p = 0;
                for (int k = 0; k < acc_bits; k++) {
                    int b = (int)v2_get_bit(acc_msg, k);
                    int idx = pos + V2_PRE_LEN_12M + 12 * k + (b ? 0 : 6);
                    if (idx + 6 <= out_len) {
                        struct v2_cf c = v2_chip6(g_iq_12m, idx);
                        sum_p += (double)c.r * (double)c.r + (double)c.i * (double)c.i;
                        cnt_p++;
                    }
                }
                double sig_pwr = (cnt_p > 0)
                    ? (sum_p / (double)cnt_p) / (36.0 * 32768.0 * 32768.0) : 0.0;
                if (sig_pwr > 1.0) sig_pwr = 1.0;

                v2_emit_message(NULL, 0, pos, ts_base_12m, mag->sysTimestamp,
                                /*is_8m=*/0, 0, -1, acc_msg, acc_bits, acc_corr,
                                sig_pwr, 0, 0.0f, use_rfmem, 0);
                int skip_to = cand_j + V2_PRE_LEN_12M + (acc_bits - 12) * 12;
                if (skip_to > accepted_skip_to) accepted_skip_to = skip_to;
                pend_j = -100;
                pend_score = 0;
                if (skip_to > j) j = skip_to;
                continue;
            }
            Modes.stats_current.demod_rejected_bad++;
            j++;
        }

        next_skip_out = (accepted_skip_to > scan_end) ? (accepted_skip_to - scan_end) : 0;
    }

    g_carry_skip = next_skip_out / V2_FIR_PHASES;
}

// =========================================================================
// Public API: Main Entry Point & Diagnostics
// =========================================================================

void demodulate_v2(struct mag_buf *mag) {
    if (!g_inited) v2_init();
    if (mag == NULL || mag->iq_data == NULL) return;

    g_v2s.buffers++;

    // Noise floor power accumulation for stats (exclude EOF tail).
    if (Modes.measure_noise && !mag->end_of_input && mag->length > 0) {
        Modes.stats_current.noise_power_sum += mag->total_power;
        Modes.stats_current.noise_power_count += mag->length;
    }

    const int is_2400 = (Modes.sample_rate > 0.0 && Modes.sample_rate < 4000000.0);

    // Track stream continuity and reset carry skip on drops/discontinuities.
    if (mag->discontinuous || mag->dropped || !g_have_expected_ts ||
        mag->sampleTimestamp != g_expected_ts) {
        g_carry_skip = 0;
        if (mag->discontinuous || mag->dropped) {
            v2_reset_dc();
        }
    }

    if (is_2400) {
        demodulate_v2_2400(mag);
        if (!mag->end_of_input) {
            g_expected_ts = mag->sampleTimestamp + (uint64_t)mag->length * 5ULL;
            g_have_expected_ts = 1;
        }
        return;
    }

    // Native 8 Msps processing.
    int arch = Modes.v2_arch;
    if (arch < V2_ARCH_A1_COHCHIP || arch > V2_ARCH_A6_FUSION) {
        arch = V2_ARCH_A5_SIC_RFMEM;
    }

    const int trailing = (int)Modes.trailing_samples;
    if (mag->end_of_input) {
        // readDataFromFile() provides 2 * trailing_samples (real tail + zero guard).
        int total_n = 2 * trailing;
        int scan_end = trailing - V2_PRE_LEN_8M - 56 * 8 + 4;
        if (scan_end > g_carry_skip) {
            v2_demod_8m_window(mag->iq_data, total_n, mag->sampleTimestamp,
                               mag->sysTimestamp, /*is_sic_pass=*/0,
                               g_carry_skip, scan_end,
                               /*end_of_input=*/1, /*eof_limit_samples=*/trailing,
                               arch, NULL);
        }
        g_carry_skip = 0;
        g_have_expected_ts = 0;
        return;
    }

    const int total_n = trailing + (int)mag->length;
    int carry = g_carry_skip;
    int last_next_skip = 0;

    for (int base = 0; base < (int)mag->length; base += V2_CHUNK_STEP_8M) {
        int step = (int)mag->length - base;
        if (step > V2_CHUNK_STEP_8M) step = V2_CHUNK_STEP_8M;

        int win_n = step + V2_GUARD_8M;
        if (base + win_n > total_n) win_n = total_n - base;
        if (win_n < V2_SHORT_LEN_8M + 8) break;

        int s_start = (base == 0) ? carry : last_next_skip;
        if (s_start < 0) s_start = 0;
        int s_end = step;
        uint64_t ts_base = mag->sampleTimestamp + ((uint64_t)base * 3ULL) / 2ULL;

        int next_skip = 0;
        v2_demod_8m_window(mag->iq_data + 2 * base, win_n, ts_base,
                           mag->sysTimestamp, /*is_sic_pass=*/0,
                           s_start, s_end, /*end_of_input=*/0, /*eof_limit=*/-1,
                           arch, &next_skip);
        last_next_skip = next_skip;
    }

    g_carry_skip = last_next_skip;
    g_expected_ts = mag->sampleTimestamp + ((uint64_t)mag->length * 3ULL) / 2ULL;
    g_have_expected_ts = 1;
}

int v2_open_frame_log(const char *path) {
    g_frame_log = fopen(path, "w");
    if (!g_frame_log) return -1;
    fprintf(g_frame_log, "# ts12 message corrected_bits method sic\n");
    return 0;
}

int v2_close_frame_log(void) {
    if (!g_frame_log) return 0;
    int failed = ferror(g_frame_log);
    if (fclose(g_frame_log) != 0) failed = 1;
    g_frame_log = NULL;
    return failed ? -1 : 0;
}

void v2_print_stats(void) {
    if (!Modes.v2_stats) return;
    double rate_m = (Modes.sample_rate > 0.0) ? (Modes.sample_rate * 1e-6) : 8.0;
    fprintf(stderr,
            "V2 stats (arch=A%d rate=%.1fM)\n"
            "  buffers=%llu preambles=%llu (diffpre=%llu)\n"
            "  stage_c_acc=%llu stage_d_trials=%llu stage_d_acc=%llu "
            "(timing_fb=%llu split=%llu chirp=%llu/%llu rfmem=%llu/%llu)\n"
            "  soft: lookup2=%llu mitm_df17=%llu hdr=%llu ap=%llu\n"
            "  sic: trials=%llu acc=%llu dedup_drops=%llu eof_drops=%llu\n"
            "  time(s): env=%.3f pre=%.3f c=%.3f d=%.3f e=%.3f f=%.3f g=%.3f\n",
            Modes.v2_arch,
            rate_m,
            (unsigned long long)g_v2s.buffers,
            (unsigned long long)g_v2s.preambles,
            (unsigned long long)g_v2s.diffpre_hits,
            (unsigned long long)g_v2s.stage_c_acc,
            (unsigned long long)g_v2s.stage_d_trials,
            (unsigned long long)g_v2s.stage_d_acc,
            (unsigned long long)g_v2s.stage_d_timing_fb,
            (unsigned long long)g_v2s.stage_d_split,
            (unsigned long long)g_v2s.stage_d_chirp_acc,
            (unsigned long long)g_v2s.stage_d_chirp_trials,
            (unsigned long long)g_v2s.stage_d_rfmem_acc,
            (unsigned long long)g_v2s.stage_d_rfmem_trials,
            (unsigned long long)g_v2s.soft2_acc,
            (unsigned long long)g_v2s.soft_df17_acc,
            (unsigned long long)g_v2s.soft_hdr_acc,
            (unsigned long long)g_v2s.soft_ap_acc,
            (unsigned long long)g_v2s.sic_trials,
            (unsigned long long)g_v2s.sic_acc,
            (unsigned long long)g_v2s.dedup_drops,
            (unsigned long long)g_v2s.eof_drops,
            g_v2s.time_env_s, g_v2s.time_pre_s, g_v2s.time_c_s,
            g_v2s.time_d_s, g_v2s.time_e_s, g_v2s.time_f_s, g_v2s.time_g_s);
}

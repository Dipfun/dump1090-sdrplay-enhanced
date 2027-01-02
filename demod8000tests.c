// Part of dump1090, a Mode S message decoder for SDR devices.
//
// demod8000tests.c: Unit tests for the 8MHz demodulator and RSSI alignment.
//
// Copyright (C) 2026 Dipfun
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int test_preamble_single, test_extra, test_wide, test_shape;
static struct modesMessage last_queued_mm;
static struct modesMessage queued_mms[8];
static int queued_mm_count = 0;

// Stubs required by mode_s.c / track.c when linking without net_io.c / dump1090.c
void modesQueueOutput(struct modesMessage *mm, struct aircraft *a) {
    MODES_NOTUSED(a);
    if (mm) {
        last_queued_mm = *mm;
        if (queued_mm_count < 8)
            queued_mms[queued_mm_count] = *mm;
        queued_mm_count++;
    }
}

static void reset_demod_state(int buf_samples) {
    MODES_NOTUSED(buf_samples);
    memset(&last_queued_mm, 0, sizeof(last_queued_mm));
    memset(queued_mms, 0, sizeof(queued_mms));
    queued_mm_count = 0;
    trackReset();

    memset(&Modes, 0, sizeof(Modes));
    Modes.net_send_all = 1; // These tests observe the demodulator through the output queue.
    Modes.soft2_shape = test_shape;
    Modes.soft2_candidates = test_shape ? 6 : 0;
    Modes.filter_extra = test_extra;
    Modes.phase_wide = test_wide;
    Modes.quiet = 1;
    Modes.preamble_single = test_preamble_single;
    Modes.preamble_contrast_adaptive = 1;
    Modes.check_crc = 1;
    Modes.nfix_crc = 0;
    Modes.sample_rate = 8000000.0;
    Modes.maxRange = 1852 * 300;

    modesChecksumInit(0);
    icaoFilterInit();
}

static void encode_modes_8msps(uint16_t *mag, int msg_start, const unsigned char *msg, int msg_bits,
                               uint16_t high_amp, uint16_t low_amp) {
    // 8 us Mode-S preamble immediately before msg_start (64 samples at 8 Msps)
    int pre_start = msg_start - 64;
    static const int preamble_pulses[4] = { 0, 8, 28, 36 };
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            mag[pre_start + preamble_pulses[p] + s] = high_amp;
        }
    }

    // Manchester-encoded data bits: 8 samples per bit (4 high + 4 low)
    for (int bit = 0; bit < msg_bits; ++bit) {
        int val = (msg[bit / 8] >> (7 - (bit % 8))) & 1;
        uint16_t first_half = val ? high_amp : low_amp;
        uint16_t second_half = val ? low_amp : high_amp;
        int base = msg_start + bit * D8M_NUM_PHASES;
        for (int s = 0; s < 4; ++s) {
            mag[base + s] = first_half;
            mag[base + 4 + s] = second_half;
        }
    }
}

static int run_case(const char *name, const unsigned char *payload, int msg_bits,
                    uint32_t expected_icao, uint16_t high_amp, int add_post_spike) {
    const int buf_samples = 16384;
    const int trailing = 256;
    const int msg_start = 4096;
    const int signal_len = msg_bits * D8M_NUM_PHASES;

    reset_demod_state(buf_samples);

    unsigned char msg[MODES_LONG_MSG_BYTES];
    memset(msg, 0, sizeof(msg));
    int msg_bytes = msg_bits / 8;
    memcpy(msg, payload, (size_t)msg_bytes);
    uint32_t crc = modesChecksum(msg, msg_bits);
    msg[msg_bytes - 3] ^= (unsigned char)((crc >> 16) & 0xff);
    msg[msg_bytes - 2] ^= (unsigned char)((crc >> 8) & 0xff);
    msg[msg_bytes - 1] ^= (unsigned char)(crc & 0xff);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) {
        fprintf(stderr, "Out of memory\n");
        return 1;
    }

    encode_modes_8msps(samples, msg_start, msg, msg_bits, high_amp, 0);

    // Optional post-message constant sentinel starting 8 samples after the last bit.
    // Its flat interior produces zero 4-sample diffs (so peak detection stays on the
    // message), while a +64 sample shift in sample_start would include 56 samples of
    // this 30000 plateau and inflate RSSI by >20% (112-bit) or >40% (56-bit).
    if (add_post_spike) {
        for (int k = 8; k < 64; ++k) {
            samples[msg_start + signal_len + k] = 30000;
        }
    }

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int failed = 0;
    if (Modes.stats_current.demod_accepted[0] != 1) {
        fprintf(stderr, "FAIL [%s]: expected demod_accepted[0] == 1, got %u\n",
                name, Modes.stats_current.demod_accepted[0]);
        failed = 1;
    }

    if (!Modes.aircrafts || Modes.aircrafts->addr != expected_icao) {
        fprintf(stderr, "FAIL [%s]: expected ICAO %06X, got %06X\n",
                name, expected_icao, Modes.aircrafts ? Modes.aircrafts->addr : 0);
        failed = 1;
    }

    if (Modes.stats_current.signal_power_count != (uint64_t)signal_len) {
        fprintf(stderr, "FAIL [%s]: expected signal_power_count == %d, got %llu\n",
                name, signal_len, (unsigned long long)Modes.stats_current.signal_power_count);
        failed = 1;
    }

    // Ideal Manchester bit has 4 samples at high_amp and 4 samples at 0 -> mean power = 0.5 * (high_amp/65535)^2
    double expected_power = 0.5 * ((double)high_amp / 65535.0) * ((double)high_amp / 65535.0);
    double measured_power = Modes.aircrafts ? Modes.aircrafts->signalLevel[0] : 0.0;
    double rel_err = fabs(measured_power - expected_power) / expected_power;

    // Allow <= 2% tolerance (phase alignment can be 0..3 samples into bit 0, i.e. <= 0.7% on 56-bit)
    if (rel_err > 0.02) {
        fprintf(stderr, "FAIL [%s]: RSSI power mismatch: expected %.6f (%.2f dBFS), got %.6f (%.2f dBFS), rel_err=%.2f%%\n",
                name,
                expected_power, 10.0 * log10(expected_power),
                measured_power, 10.0 * log10(measured_power > 0 ? measured_power : 1e-12),
                rel_err * 100.0);
        failed = 1;
    } else {
        printf("PASS [%s]: ICAO=%06X signal=%.6f (%.2f dBFS, expected %.2f dBFS, err=%.2f%%)\n",
               name, expected_icao, measured_power,
               10.0 * log10(measured_power), 10.0 * log10(expected_power),
               rel_err * 100.0);
    }

    free(samples);
    return failed;
}

static void build_crc_msg(unsigned char *out, const unsigned char *payload, int msg_bits) {
    memset(out, 0, MODES_LONG_MSG_BYTES);
    int msg_bytes = msg_bits / 8;
    memcpy(out, payload, (size_t)msg_bytes);
    uint32_t crc = modesChecksum(out, msg_bits);
    out[msg_bytes - 3] ^= (unsigned char)((crc >> 16) & 0xff);
    out[msg_bytes - 2] ^= (unsigned char)((crc >> 8) & 0xff);
    out[msg_bytes - 1] ^= (unsigned char)(crc & 0xff);
}

static int run_closely_spaced_case(const unsigned char *df17_payload, const unsigned char *df11_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;

    unsigned char msg1[MODES_LONG_MSG_BYTES];
    unsigned char msg2[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg1, df17_payload, 112);
    build_crc_msg(msg2, df11_payload, 56);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Place DF17 at 4096 (ends at 4096 + 112*8 = 4992), and DF11 preamble just 16 samples later (msg_start = 5072)
    encode_modes_8msps(samples, 4096, msg1, 112, 20000, 0);
    encode_modes_8msps(samples, 5072, msg2, 56, 12000, 0);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int failed = 0;
    if (Modes.stats_current.demod_accepted[0] != 2) {
        fprintf(stderr, "FAIL [closely_spaced_two_aircraft]: expected 2 accepted messages, got %u\n",
                Modes.stats_current.demod_accepted[0]);
        failed = 1;
    } else {
        printf("PASS [closely_spaced_two_aircraft]: decoded 2 back-to-back messages\n");
    }

    free(samples);
    return failed;
}

static int run_weak_noisy_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;

    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Baseline noise floor around 4000 with deterministic jitter +-300, weak signal +3500 (7500 total)
    uint32_t rng = 0x12345678u;
    for (int i = 0; i < buf_samples + trailing; i++) {
        rng = rng * 1664525u + 1013904223u;
        int jitter = (int)(rng % 601u) - 300;
        samples[i] = (uint16_t)(4000 + jitter);
    }
    encode_modes_8msps(samples, 4096, msg, 112, 7500, 4000);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int failed = 0;
    if (Modes.stats_current.demod_accepted[0] != 1) {
        fprintf(stderr, "FAIL [weak_signal_noisy_floor]: expected 1 accepted message, got %u\n",
                Modes.stats_current.demod_accepted[0]);
        failed = 1;
    } else {
        printf("PASS [weak_signal_noisy_floor]: decoded weak signal over 4000-level noise floor\n");
    }

    free(samples);
    return failed;
}

static int run_block_boundary_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;

    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Preamble starts at buf_samples - 32, so message straddles into trailing_samples
    encode_modes_8msps(samples, buf_samples - 32 + 64, msg, 112, 20000, 0);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int failed = 0;
    if (Modes.stats_current.demod_accepted[0] != 1) {
        fprintf(stderr, "FAIL [block_boundary_straddle]: expected 1 accepted message, got %u\n",
                Modes.stats_current.demod_accepted[0]);
        failed = 1;
    } else {
        printf("PASS [block_boundary_straddle]: decoded message straddling mag->length\n");
    }

    free(samples);
    return failed;
}

static int narrow_diff4_at(const uint16_t *m, int idx) {
    return (int)m[idx] - (int)m[idx + 4];
}

static int narrow_decode_at(const uint16_t *m, int bit_start, struct modesMessage *mm_out) {
    unsigned char msg[MODES_LONG_MSG_BYTES];
    int dptr = bit_start + 1;

    unsigned char first_byte = 0;
    for (int b = 0; b < 8; b++) {
        int sum = narrow_diff4_at(m, dptr - 1) + narrow_diff4_at(m, dptr) + narrow_diff4_at(m, dptr + 1);
        first_byte = (unsigned char)((first_byte << 1) | ((sum >= 0) ? 1 : 0));
        dptr += D8M_NUM_PHASES;
    }
    msg[0] = first_byte;

    int msg_bits = modesMessageLenByType(first_byte >> 3);
    int msg_bytes = msg_bits / 8;
    for (int i = 1; i < msg_bytes; i++) {
        unsigned char data_byte = 0;
        for (int b = 0; b < 8; b++) {
            int sum = narrow_diff4_at(m, dptr - 1) + narrow_diff4_at(m, dptr) + narrow_diff4_at(m, dptr + 1);
            data_byte = (unsigned char)((data_byte << 1) | ((sum >= 0) ? 1 : 0));
            dptr += D8M_NUM_PHASES;
        }
        msg[i] = data_byte;
    }

    int score = scoreModesMessage(msg, msg_bits);
    if (score < 0)
        return -1;
    memset(mm_out, 0, sizeof(*mm_out));
    mm_out->score = score;
    return decodeModesMessage(mm_out, msg);
}

static int run_matched_filter_edge_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;

    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Encode with baseline 5000 / high 8000, then degrade inner samples (1..3, 5..7)
    // on several bits so only the full 8-sample matched filter (including m[0] and m[4])
    // preserves the correct bit decisions across the whole frame.
    for (int i = 0; i < buf_samples + trailing; i++) {
        samples[i] = 5000;
    }
    encode_modes_8msps(samples, 4096, msg, 112, 8000, 5000);

    for (int bit = 8; bit < 40; bit += 4) {
        int val = (msg[bit / 8] >> (7 - (bit % 8))) & 1;
        int base = 4096 + bit * D8M_NUM_PHASES;
        // Slightly invert samples 0..2 and 4..6 (which the narrow slicer's 3-diff4 sum uses) while
        // keeping strong signal on m[3] and m[7] (which it ignores, but 8-sample matched filter uses).
        for (int s = 0; s <= 2; s++) {
            samples[base + s] = val ? 6400 : 6600;
            samples[base + 4 + s] = val ? 6600 : 6400;
        }
        samples[base + 3] = val ? 9000 : 4000;
        samples[base + 7] = val ? 4000 : 9000;
    }

    struct modesMessage narrow_mm;
    int narrow_res = narrow_decode_at(samples, 4096, &narrow_mm);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int failed = 0;
    if (narrow_res >= 0) {
        fprintf(stderr, "FAIL [matched_filter_8samples]: expected the narrow 3-sample slicer to fail, but it passed\n");
        failed = 1;
    }
    if (Modes.stats_current.demod_accepted[0] != 1 || !Modes.aircrafts || Modes.aircrafts->messages != 1) {
        fprintf(stderr, "FAIL [matched_filter_8samples]: expected 1 accepted message (no duplicates), got %u\n",
                Modes.stats_current.demod_accepted[0]);
        failed = 1;
    } else if (!failed) {
        printf("PASS [matched_filter_8samples]: matched filter recovered edge-dependent frame that narrow slicer failed\n");
    }

    free(samples);
    return failed;
}

static int run_matched_filter_snr_gain_case(const unsigned char *df17_payload) {
    const int buf_samples = 4096;
    const int trailing = 1088;
    const int num_trials = 100;
    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    int narrow_ok = 0;
    int matched_ok = 0;
    uint32_t rng = 0x9E3779B9u;

    for (int t = 0; t < num_trials; t++) {
        reset_demod_state(buf_samples);
        Modes.trailing_samples = (unsigned)trailing;

        // Baseline 4000, uniform noise +/-2200, signal +2100 (low=4000, high=6100)
        // At this low per-sample SNR, averaging all 8 samples clearly beats 3-sample diff4.
        for (int i = 0; i < buf_samples + trailing; i++) {
            rng = rng * 1664525u + 1013904223u;
            int noise = (int)(rng % 4401u) - 2200;
            samples[i] = (uint16_t)(4000 + noise);
        }

        // Add clean preamble (high enough to trigger consistently) + weak noisy payload
        int msg_start = 1024;
        int pre_start = msg_start - 64;
        static const int preamble_pulses[4] = { 0, 8, 28, 36 };
        for (int p = 0; p < 4; ++p) {
            for (int s = 0; s < 4; ++s) {
                samples[pre_start + preamble_pulses[p] + s] = 12000;
            }
        }
        for (int bit = 0; bit < 112; ++bit) {
            int val = (msg[bit / 8] >> (7 - (bit % 8))) & 1;
            int base = msg_start + bit * D8M_NUM_PHASES;
            int hi_off = val ? 0 : 4;
            for (int s = 0; s < 4; ++s) {
                samples[base + hi_off + s] = (uint16_t)(samples[base + hi_off + s] + 2100);
            }
        }

        struct modesMessage narrow_mm;
        if (narrow_decode_at(samples, msg_start, &narrow_mm) >= 0)
            narrow_ok++;

        struct mag_buf mag;
        memset(&mag, 0, sizeof(mag));
        mag.data = samples;
        mag.length = (unsigned)buf_samples;
        demodulate8000(&mag);

        if (Modes.stats_current.demod_accepted[0] == 1)
            matched_ok++;
        if (Modes.stats_current.demod_accepted[0] > 1) {
            fprintf(stderr, "FAIL [matched_filter_snr_gain]: duplicate accepted message (%u)\n",
                    Modes.stats_current.demod_accepted[0]);
            free(samples);
            return 1;
        }
    }

    free(samples);
    if (matched_ok <= narrow_ok) {
        fprintf(stderr, "FAIL [matched_filter_snr_gain]: expected matched filter (%d/%d) > narrow slicer (%d/%d)\n",
                matched_ok, num_trials, narrow_ok, num_trials);
        return 1;
    }

    printf("PASS [matched_filter_snr_gain]: matched filter decoded %d/%d noisy frames vs narrow slicer %d/%d\n",
           matched_ok, num_trials, narrow_ok, num_trials);
    return 0;
}

static int run_phase_fallback_case(const char *name, const unsigned char *df17_payload, int preamble_shift) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;

    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Encode data bits at 4096, but shift the preamble by preamble_shift (-1 or +1 sample)
    // so the primary alignment j + 64 is off by 1 sample and fallback must recover it.
    encode_modes_8msps(samples, 4096, msg, 112, 20000, 0);
    // Clear default preamble at 4032..4095 and re-write shifted preamble
    memset(&samples[4032], 0, 64 * sizeof(uint16_t));
    int pre_start = 4096 - 64 + preamble_shift;
    static const int preamble_pulses[4] = { 0, 8, 28, 36 };
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            samples[pre_start + preamble_pulses[p] + s] = 20000;
        }
    }

    // Corrupt outer edge of the misaligned window and slightly invert inner samples
    // so both the narrow slicer and the matched filter at delta=0 fail CRC while ±1 fallback succeeds.
    for (int bit = 8; bit < 40; bit += 4) {
        int val = (msg[bit / 8] >> (7 - (bit % 8))) & 1;
        int base = 4096 + bit * D8M_NUM_PHASES;
        if (preamble_shift == 1) {
            samples[base + 8] = val ? 0 : 60000;
            for (int s = 1; s < 8; s++) {
                samples[base + s] = (s < 4) ? (val ? 4900 : 5100) : (val ? 5100 : 4900);
            }
            samples[base] = val ? 20000 : 0;
        } else {
            samples[base - 1] = val ? 0 : 60000;
            for (int s = 0; s < 7; s++) {
                samples[base + s] = (s < 4) ? (val ? 4900 : 5100) : (val ? 5100 : 4900);
            }
            samples[base + 7] = val ? 0 : 20000;
        }
    }

    // Verify the narrow slicer (single alignment at pre_start + 64) fails on this buffer
    struct modesMessage narrow_mm;
    int narrow_res = narrow_decode_at(samples, pre_start + 64, &narrow_mm);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int failed = 0;
    if (narrow_res >= 0) {
        fprintf(stderr, "FAIL [%s]: expected narrow slicer single-phase to fail, but it passed\n", name);
        failed = 1;
    }
    if (Modes.stats_current.demod_accepted[0] != 1 ||
        !Modes.aircrafts ||
        Modes.aircrafts->addr != 0x4840D6 ||
        Modes.aircrafts->messages != 1) {
        fprintf(stderr, "FAIL [%s]: expected 1 accepted message for 4840D6 (no duplicates), got %u\n",
                name, Modes.stats_current.demod_accepted[0]);
        failed = 1;
    } else if (!failed) {
        printf("PASS [%s]: recovered message shifted by %+d sample (narrow slicer failed, 0 duplicates)\n",
               name, preamble_shift);
    }

    free(samples);
    return failed;
}

static int run_no_false_messages_case(const unsigned char *df17_payload) {
    const int buf_samples = 131072;
    const int trailing = 1088;
    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    static const int floors[3][2] = { {500, 400}, {4000, 1500}, {10000, 4000} };
    uint32_t rng = 0xDEADBEEFu;

    for (int f = 0; f < 3; f++) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
        Modes.fix_soft2 = 1;
        Modes.trailing_samples = (unsigned)trailing;

        int base_lvl = floors[f][0];
        int amp = floors[f][1];
        for (int i = 0; i < buf_samples + trailing; i++) {
            rng = rng * 1664525u + 1013904223u;
            int noise = (int)(rng % (uint32_t)(2 * amp + 1)) - amp;
            samples[i] = (uint16_t)(base_lvl + noise);
        }

        struct mag_buf mag;
        memset(&mag, 0, sizeof(mag));
        mag.data = samples;
        mag.length = (unsigned)buf_samples;
        demodulate8000(&mag);

        unsigned total_acc = Modes.stats_current.demod_accepted[0] +
                             Modes.stats_current.demod_accepted[1] +
                             Modes.stats_current.demod_accepted[2];
        if (total_acc != 0 || Modes.aircrafts != NULL) {
            fprintf(stderr, "FAIL [no_false_messages]: floor %d produced %u false messages\n",
                    base_lvl, total_acc);
            free(samples);
            return 1;
        }
    }

    // Also verify a 2-bit corrupted frame (with nfix_crc = 0) is rejected at most once, never accepted.
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 0;
    Modes.trailing_samples = (unsigned)trailing;
    memset(samples, 0, (size_t)(buf_samples + trailing) * sizeof(uint16_t));

    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);
    msg[5] ^= 0x03; // flip 2 bits in ME payload
    encode_modes_8msps(samples, 4096, msg, 112, 20000, 0);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;
    demodulate8000(&mag);

    if (Modes.stats_current.demod_accepted[0] != 0 || Modes.stats_current.demod_rejected_bad > 1) {
        fprintf(stderr, "FAIL [no_false_messages]: corrupted frame accepted=%u rejected_bad=%u\n",
                Modes.stats_current.demod_accepted[0], Modes.stats_current.demod_rejected_bad);
        free(samples);
        return 1;
    }

    free(samples);
    printf("PASS [no_false_messages]: 0 false messages across 393k noise samples and 2-bit CRC error\n");
    return 0;
}

static void set_bit_8msps(uint16_t *samples, int msg_start, int bit, int val, uint16_t hi, uint16_t lo) {
    int base = msg_start + bit * D8M_NUM_PHASES;
    uint16_t first_half = val ? hi : lo;
    uint16_t second_half = val ? lo : hi;
    for (int s = 0; s < 4; ++s) {
        samples[base + s] = first_half;
        samples[base + 4 + s] = second_half;
    }
}

static int run_soft_decision_2bit_recovery_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.trailing_samples = (unsigned)trailing;

    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Strong signal (15000 / 5000) on 108 bits, and 4 genuinely uncertain bits:
    // 2 barely right (margin +40), 2 barely flipped (margin -40) in ME payload (bits 38, 74).
    for (int i = 0; i < buf_samples + trailing; i++) {
        samples[i] = 5000;
    }
    encode_modes_8msps(samples, 4096, msg, 112, 15000, 5000);

    static const int weak_ok[2] = { 19, 84 };
    static const int weak_bad[2] = { 38, 74 };
    for (int k = 0; k < 2; k++) {
        int b = weak_ok[k];
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples, 4096, b, val, 5040, 5000);
    }
    for (int k = 0; k < 2; k++) {
        int b = weak_bad[k];
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples, 4096, b, !val, 5040, 5000);
    }

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    // 1. Unknown ICAO must be rejected even though the 2 flipped bits are NOT in the ICAO field.
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[2] != 0 ||
        icaoFilterTest(0x4840D6) != 0 ||
        Modes.aircrafts != NULL) {
        fprintf(stderr, "FAIL [soft_decision_2bit_recovery]: unknown ICAO should be rejected even without addr change\n");
        free(samples);
        return 1;
    }

    // 2. Verify decodeModesMessageCorrected(..., 2) NEVER adds to icaoFilter even on a crc==0 DF17 frame.
    reset_demod_state(buf_samples);
    struct modesMessage direct_mm;
    memset(&direct_mm, 0, sizeof(direct_mm));
    if (decodeModesMessageCorrected(&direct_mm, msg, 2) < 0 ||
        direct_mm.correctedbits != 2 ||
        icaoFilterTest(0x4840D6) != 0) {
        fprintf(stderr, "FAIL [soft_decision_2bit_recovery]: decodeModesMessageCorrected(...,2) polluted icaoFilter\n");
        free(samples);
        return 1;
    }

    // 3. Once ICAO is known via an initial clean frame (a->messages=1), 2-bit recovery succeeds on the
    //    second frame (triggering modesQueueOutput), and exact decoded bytes match original msg.
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.net = 1;
    Modes.trailing_samples = (unsigned)trailing;

    uint16_t *clean_samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!clean_samples) {
        free(samples);
        return 1;
    }
    encode_modes_8msps(clean_samples, 4096, msg, 112, 15000, 0);
    struct mag_buf clean_mag;
    memset(&clean_mag, 0, sizeof(clean_mag));
    clean_mag.data = clean_samples;
    clean_mag.length = (unsigned)buf_samples;
    demodulate8000(&clean_mag);
    free(clean_samples);

    demodulate8000(&mag);

    int failed = 0;
    if (Modes.stats_current.demod_accepted[0] != 1 ||
        Modes.stats_current.demod_accepted[2] != 1 ||
        queued_mm_count != 2 ||
        last_queued_mm.correctedbits != 2 ||
        memcmp(last_queued_mm.msg, msg, MODES_LONG_MSG_BYTES) != 0 ||
        !Modes.aircrafts ||
        Modes.aircrafts->addr != 0x4840D6 ||
        Modes.aircrafts->messages != 2) {
        fprintf(stderr, "FAIL [soft_decision_2bit_recovery]: acc0=%u acc2=%u queued=%d corrected=%d addr=%06X msgs=%ld\n",
                Modes.stats_current.demod_accepted[0],
                Modes.stats_current.demod_accepted[2],
                queued_mm_count,
                last_queued_mm.correctedbits,
                Modes.aircrafts ? Modes.aircrafts->addr : 0,
                Modes.aircrafts ? Modes.aircrafts->messages : 0);
        failed = 1;
    } else {
        printf("PASS [soft_decision_2bit_recovery]: exact DF17 recovered for known ICAO, unknown rejected, filter not polluted\n");
    }

    free(samples);
    return failed;
}

static int run_soft_decision_guards_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    // 1. Two errors on CLEAR (high-confidence) bits of a known ICAO must NOT be repaired
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.trailing_samples = (unsigned)trailing;
    icaoFilterAdd(0x4840D6);
    for (int i = 0; i < buf_samples + trailing; i++) samples[i] = 5000;
    encode_modes_8msps(samples, 4096, msg, 112, 15000, 5000);
    // Slightly lower bits 19, 84 and flip bits 38, 74, but all remain >= 8000 margin (> 25% of ~9900 mean)
    for (int k = 0; k < 2; k++) {
        int b = (k == 0) ? 19 : 84;
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples, 4096, b, val, 13000, 5000);
    }
    for (int k = 0; k < 2; k++) {
        int b = (k == 0) ? 38 : 74;
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples, 4096, b, !val, 13000, 5000);
    }
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[2] != 0 || Modes.aircrafts != NULL) {
        fprintf(stderr, "FAIL [soft_decision_guards]: clear-signal 2-bit error should not be repaired\n");
        free(samples);
        return 1;
    }

    // 2. Respect Modes.nfix_crc == 0 (--no-fix) even for known ICAO and weak bits
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 0;
    Modes.trailing_samples = (unsigned)trailing;
    icaoFilterAdd(0x4840D6);
    for (int i = 0; i < buf_samples + trailing; i++) samples[i] = 5000;
    encode_modes_8msps(samples, 4096, msg, 112, 15000, 5000);
    for (int k = 0; k < 2; k++) {
        int b = (k == 0) ? 38 : 74;
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples, 4096, b, !val, 5040, 5000);
    }
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[2] != 0 || Modes.aircrafts != NULL) {
        fprintf(stderr, "FAIL [soft_decision_guards]: nfix_crc=0 must disable 2-bit recovery\n");
        free(samples);
        return 1;
    }

    // 3. Conservative ICAO guard: 2 weak errors in ICAO field (bits 10, 20) for unknown target ICAO rejected
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.trailing_samples = (unsigned)trailing;
    for (int i = 0; i < buf_samples + trailing; i++) samples[i] = 5000;
    encode_modes_8msps(samples, 4096, msg, 112, 15000, 5000);
    for (int k = 0; k < 2; k++) {
        int b = (k == 0) ? 10 : 20;
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples, 4096, b, !val, 5040, 5000);
    }
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[2] != 0 || Modes.aircrafts != NULL) {
        fprintf(stderr, "FAIL [soft_decision_guards]: unknown ICAO address change should be rejected\n");
        free(samples);
        return 1;
    }

    // 4. Prefer clean neighboring phase (-1) over 2-bit soft-decision repair at primary phase (0)
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.trailing_samples = (unsigned)trailing;
    icaoFilterAdd(0x4840D6);
    memset(samples, 0, (size_t)(buf_samples + trailing) * sizeof(uint16_t));
    encode_modes_8msps(samples, 4096, msg, 112, 20000, 0);
    // Shift preamble by +1 sample so primary phase j+64 reads [base+1..base+8] while delta=-1 reads clean [base..base+7]
    memset(&samples[4032], 0, 64 * sizeof(uint16_t));
    static const int preamble_pulses[4] = { 0, 8, 28, 36 };
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            samples[4033 + preamble_pulses[p] + s] = 20000;
        }
    }
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 1 ||
        Modes.stats_current.demod_accepted[2] != 0 ||
        !Modes.aircrafts ||
        Modes.aircrafts->messages != 1) {
        fprintf(stderr, "FAIL [soft_decision_guards]: expected clean phase (-1) preferred over 2-bit repair (acc0=%u acc2=%u)\n",
                Modes.stats_current.demod_accepted[0], Modes.stats_current.demod_accepted[2]);
        free(samples);
        return 1;
    }

    free(samples);
    printf("PASS [soft_decision_guards]: clear-signal, nfix_crc=0, unknown-ICAO, and clean-phase-priority all passed\n");
    return 0;
}

static int run_random_corruption_and_noise_case(const unsigned char *df17_payload) {
    const int buf_samples = 131072;
    const int trailing = 1088;
    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // 1. Prolonged pure noise: 16 x 131k = 2,097,152 samples across 3 noise floors
    uint32_t rng = 0x13572468u;
    static const int floors[3][2] = { {500, 400}, {4000, 1500}, {10000, 4000} };
    for (int iter = 0; iter < 16; iter++) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);

        int base_lvl = floors[iter % 3][0];
        int amp = floors[iter % 3][1];
        for (int i = 0; i < buf_samples + trailing; i++) {
            rng = rng * 1664525u + 1013904223u;
            int noise = (int)(rng % (uint32_t)(2 * amp + 1)) - amp;
            samples[i] = (uint16_t)(base_lvl + noise);
        }

        struct mag_buf mag;
        memset(&mag, 0, sizeof(mag));
        mag.data = samples;
        mag.length = (unsigned)buf_samples;
        demodulate8000(&mag);

        unsigned total_acc = Modes.stats_current.demod_accepted[0] +
                             Modes.stats_current.demod_accepted[1] +
                             Modes.stats_current.demod_accepted[2];
        if (total_acc != 0 || Modes.aircrafts != NULL) {
            fprintf(stderr, "FAIL [prolonged_noise_and_corruption]: noise iter %d produced %u false msgs\n",
                    iter, total_acc);
            free(samples);
            return 1;
        }
    }

    // 2. 200 randomly corrupted DF17 frames (3 or 4 strong bit errors on a known ICAO) -> 0 accepted
    unsigned char base_msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(base_msg, df17_payload, 112);

    const int small_buf = 4096;
    for (int t = 0; t < 200; t++) {
        reset_demod_state(small_buf);
        Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);

        unsigned char corrupt[MODES_LONG_MSG_BYTES];
        memcpy(corrupt, base_msg, MODES_LONG_MSG_BYTES);
        int nflips = 3 + (t % 2); // 3 or 4 flips
        for (int f = 0; f < nflips; f++) {
            rng = rng * 1664525u + 1013904223u;
            int b = 5 + (int)(rng % 107u);
            corrupt[b / 8] ^= (unsigned char)(1u << (7 - (b % 8)));
        }

        memset(samples, 0, (size_t)(small_buf + trailing) * sizeof(uint16_t));
        encode_modes_8msps(samples, 1024, corrupt, 112, 15000, 5000);

        struct mag_buf mag;
        memset(&mag, 0, sizeof(mag));
        mag.data = samples;
        mag.length = (unsigned)small_buf;
        demodulate8000(&mag);

        unsigned total_acc = Modes.stats_current.demod_accepted[0] +
                             Modes.stats_current.demod_accepted[1] +
                             Modes.stats_current.demod_accepted[2];
        if (total_acc != 0) {
            fprintf(stderr, "FAIL [prolonged_noise_and_corruption]: corrupted trial %d accepted %u msgs\n",
                    t, total_acc);
            free(samples);
            return 1;
        }
    }

    free(samples);
    printf("PASS [prolonged_noise_and_corruption]: 0 false msgs across 1.05M noise samples and 200 corrupted frames\n");
    return 0;
}

static int run_pass1_best_score_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    // Find a bit '1' followed by a bit '0' in the payload so we can induce exactly 1 flipped bit on phase delta=0.
    int target_bit = -1;
    for (int b = 16; b < 80; b++) {
        int v0 = (msg[b / 8] >> (7 - (b % 8))) & 1;
        int v1 = (msg[(b + 1) / 8] >> (7 - ((b + 1) % 8))) & 1;
        if (v0 == 1 && v1 == 0) {
            target_bit = b;
            break;
        }
    }
    if (target_bit < 0) {
        fprintf(stderr, "FAIL [pass1_best_score]: could not find 1->0 bit transition\n");
        return 1;
    }

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Encode clean DF17 at 4096 (high=20000, low=0), then shift preamble to 4033 (j=4033 -> delta=0 is 4097, delta=-1 is 4096).
    encode_modes_8msps(samples, 4096, msg, 112, 20000, 0);
    memset(&samples[4032], 0, 64 * sizeof(uint16_t));
    static const int preamble_pulses[4] = { 0, 8, 28, 36 };
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            samples[4033 + preamble_pulses[p] + s] = 20000;
        }
    }

    // Degrade target_bit so delta=-1 stays strongly '1' (diff=+53000) while delta=0 flips to '0' (diff=-4000).
    int base = 4096 + target_bit * D8M_NUM_PHASES;
    samples[base + 0] = 60000;
    samples[base + 1] = 4000;
    samples[base + 2] = 4000;
    samples[base + 3] = 4000;
    samples[base + 4] = 4000;
    samples[base + 5] = 5000;
    samples[base + 6] = 5000;
    samples[base + 7] = 5000;
    // Bit target_bit+1 is '0', so samples[base + 8] is 0 (delta=0's second half = 15000 < 16000).
    // Set samples[base + 8] = 5000 (keeps bit target_bit+1 strongly '0' in delta=-1, flips target_bit in delta=0).
    samples[base + 8] = 5000;

    // Sanity check: phase delta=0 alone scores as a 1-bit corrected DF17 (700 unknown / 900 known).
    unsigned char d0_msg[MODES_LONG_MSG_BYTES];
    for (int i = 0; i < MODES_LONG_MSG_BYTES; i++) {
        unsigned char byte = 0;
        for (int b = 0; b < 8; b++) {
            const uint16_t *p = &samples[4097 + (i * 8 + b) * D8M_NUM_PHASES];
            int fh = (int)p[0] + p[1] + p[2] + p[3];
            int sh = (int)p[4] + p[5] + p[6] + p[7];
            byte = (unsigned char)((byte << 1) | ((fh - sh >= 0) ? 1 : 0));
        }
        d0_msg[i] = byte;
    }

    int failed = 0;
    for (int known_icao = 0; known_icao <= 1; known_icao++) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
        modesChecksumInit(Modes.nfix_crc);
        Modes.net = 1;
        Modes.net_verbatim = 1;
        Modes.trailing_samples = (unsigned)trailing;
        if (known_icao)
            icaoFilterAdd(0x4840D6);

        int d0_score = scoreModesMessage(d0_msg, 112);
        int expected_d0_score = known_icao ? 900 : 700;
        if (d0_score != expected_d0_score) {
            fprintf(stderr, "FAIL [pass1_best_score known=%d]: expected delta=0 score %d, got %d\n",
                    known_icao, expected_d0_score, d0_score);
            failed = 1;
            continue;
        }

        struct mag_buf mag;
        memset(&mag, 0, sizeof(mag));
        mag.data = samples;
        mag.length = (unsigned)buf_samples;

        demodulate8000(&mag);

        int expected_win_score = known_icao ? 1800 : 1400;
        if (Modes.stats_current.demod_accepted[0] != 1 ||
            Modes.stats_current.demod_accepted[1] != 0 ||
            Modes.stats_current.demod_accepted[2] != 0 ||
            queued_mm_count != 1 ||
            last_queued_mm.correctedbits != 0 ||
            last_queued_mm.score != expected_win_score ||
            memcmp(last_queued_mm.msg, msg, MODES_LONG_MSG_BYTES) != 0 ||
            icaoFilterTest(0x4840D6) != 1) {
            fprintf(stderr, "FAIL [pass1_best_score known=%d]: acc=[%u,%u,%u] score=%d corrected=%d icao=%d\n",
                    known_icao,
                    Modes.stats_current.demod_accepted[0],
                    Modes.stats_current.demod_accepted[1],
                    Modes.stats_current.demod_accepted[2],
                    last_queued_mm.score,
                    last_queued_mm.correctedbits,
                    icaoFilterTest(0x4840D6));
            failed = 1;
        }
    }

    free(samples);
    if (!failed) {
        printf("PASS [pass1_best_score]: phase -1 (0-bit, 1400/1800) beat phase 0 (1-bit, 700/900) and refreshed icaoFilter\n");
    }
    return failed;
}

static void encode_dual_phase_bits(uint16_t *samples, int base_start,
                                   const unsigned char *dm1_msg, int dm1_bits,
                                   const unsigned char *d0_msg, int d0_bits) {
    // At every 8-sample bit boundary, hold m[base+0] = 10000 so delta=-1 ([base..base+7])
    // and delta=0 ([base+1..base+8]) have completely independent sign decisions via m[base+4].
    int max_bits = (dm1_bits > d0_bits) ? dm1_bits : d0_bits;
    for (int b = 0; b <= max_bits; b++) {
        samples[base_start + b * D8M_NUM_PHASES] = 10000;
    }
    for (int b = 0; b < max_bits; b++) {
        int b_m1 = (b < dm1_bits) ? ((dm1_msg[b / 8] >> (7 - (b % 8))) & 1) : 0;
        int b_0  = (b < d0_bits)  ? ((d0_msg[b / 8]  >> (7 - (b % 8))) & 1) : 0;
        int base = base_start + b * D8M_NUM_PHASES;
        if (b_m1 == 1 && b_0 == 1) {
            samples[base + 1] = 10000; samples[base + 2] = 10000; samples[base + 3] = 10000;
            samples[base + 4] = 10000;
            samples[base + 5] = 6666;  samples[base + 6] = 6667;  samples[base + 7] = 6667;
        } else if (b_m1 == 0 && b_0 == 0) {
            samples[base + 1] = 6666;  samples[base + 2] = 6667;  samples[base + 3] = 6667;
            samples[base + 4] = 10000;
            samples[base + 5] = 10000; samples[base + 6] = 10000; samples[base + 7] = 10000;
        } else if (b_m1 == 1 && b_0 == 0) {
            samples[base + 1] = 10000; samples[base + 2] = 10000; samples[base + 3] = 10000;
            samples[base + 4] = 0;
            samples[base + 5] = 10000; samples[base + 6] = 10000; samples[base + 7] = 10000;
        } else {
            samples[base + 1] = 10000; samples[base + 2] = 10000; samples[base + 3] = 10000;
            samples[base + 4] = 20000;
            samples[base + 5] = 10000; samples[base + 6] = 10000; samples[base + 7] = 10000;
        }
    }
}

static int run_pass1_best_score_reject_fallback_case(const unsigned char *df17_payload,
                                                     const unsigned char *df11_payload_2) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    modesChecksumInit(Modes.nfix_crc);
    Modes.net = 1;
    Modes.net_verbatim = 1;
    Modes.trailing_samples = (unsigned)trailing;

    // Known ICAO only for the DF11 candidate on phase -1.
    const uint32_t known_addr = 0x3944EF;
    const uint32_t unknown_addr = 0xABCDE0;
    icaoFilterAdd(known_addr);

    // Phase 0: DF17 with unknown ICAO and 1-bit error inside ICAO field.
    // scoreModesMessage returns 700, but decodeModesMessage rejects it (-1) because addr1 != addr2 and addr2 is unknown.
    unsigned char d0_payload[MODES_LONG_MSG_BYTES];
    memcpy(d0_payload, df17_payload, MODES_LONG_MSG_BYTES);
    d0_payload[1] = (unsigned char)((unknown_addr >> 16) & 0xff);
    d0_payload[2] = (unsigned char)((unknown_addr >> 8) & 0xff);
    d0_payload[3] = (unsigned char)(unknown_addr & 0xff);
    unsigned char d0_msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(d0_msg, d0_payload, 112);
    d0_msg[1] ^= 0x20; // flip bit 10 inside ICAO field
    uint32_t d0_corrupt_addr = ((uint32_t)d0_msg[1] << 16) | ((uint32_t)d0_msg[2] << 8) | d0_msg[3];

    // Phase -1: DF11 (IID=5 != 0) for known ICAO with 1-bit payload error.
    // scoreModesMessage returns 500 (< 700), and decodeModesMessage accepts it (0).
    unsigned char dm1_clean[MODES_LONG_MSG_BYTES];
    build_crc_msg(dm1_clean, df11_payload_2, 56);
    dm1_clean[6] ^= 0x05; // IID = 5 (non-zero)
    unsigned char dm1_msg[MODES_LONG_MSG_BYTES];
    memcpy(dm1_msg, dm1_clean, MODES_LONG_MSG_BYTES);
    dm1_msg[2] ^= 0x04; // flip 1 bit in ICAO field -> corrected back to known_addr

    int s0 = scoreModesMessage(d0_msg, 112);
    int sm1 = scoreModesMessage(dm1_msg, 56);
    struct modesMessage tmp_mm;
    unsigned char d0_copy[MODES_LONG_MSG_BYTES];
    memcpy(d0_copy, d0_msg, MODES_LONG_MSG_BYTES);
    memset(&tmp_mm, 0, sizeof(tmp_mm));
    int r0 = decodeModesMessage(&tmp_mm, d0_copy);
    if (s0 != 700 || r0 >= 0 || sm1 != 500) {
        fprintf(stderr, "FAIL [pass1_reject_fallback]: preconditions failed (s0=%d r0=%d sm1=%d)\n",
                s0, r0, sm1);
        return 1;
    }

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // Preamble at 4033 (j=4033 -> delta=0 reads 4097, delta=-1 reads 4096).
    static const int preamble_pulses[4] = { 0, 8, 28, 36 };
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            samples[4033 + preamble_pulses[p] + s] = 20000;
        }
    }
    encode_dual_phase_bits(samples, 4096, dm1_msg, 56, d0_msg, 112);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;
    mag.sampleTimestamp = 10000;

    demodulate8000(&mag);

    uint64_t expected_ts = mag.sampleTimestamp + (uint64_t)(4033 - 1) * 12 / 8;
    int failed = 0;
    if (Modes.stats_current.demod_accepted[0] != 0 ||
        Modes.stats_current.demod_accepted[1] != 1 ||
        Modes.stats_current.demod_accepted[2] != 0 ||
        queued_mm_count != 1 ||
        last_queued_mm.score != 500 ||
        last_queued_mm.msgtype != 11 ||
        last_queued_mm.addr != known_addr ||
        last_queued_mm.timestampMsg != expected_ts ||
        memcmp(last_queued_mm.msg, dm1_clean, 7) != 0 ||
        icaoFilterTest(unknown_addr) != 0 ||
        icaoFilterTest(d0_corrupt_addr) != 0) {
        fprintf(stderr, "FAIL [pass1_reject_fallback]: acc=[%u,%u,%u] queued=%d score=%d df=%d addr=%06X ts=%llu (exp %llu) unk=%d cor=%d\n",
                Modes.stats_current.demod_accepted[0],
                Modes.stats_current.demod_accepted[1],
                Modes.stats_current.demod_accepted[2],
                queued_mm_count,
                last_queued_mm.score,
                last_queued_mm.msgtype,
                last_queued_mm.addr,
                (unsigned long long)last_queued_mm.timestampMsg,
                (unsigned long long)expected_ts,
                icaoFilterTest(unknown_addr),
                icaoFilterTest(d0_corrupt_addr));
        failed = 1;
    } else {
        printf("PASS [pass1_reject_fallback]: after score 700 failed validation (-1), phase -1 (score 500) recovered DF11 with exact timestamp and clean icaoFilter\n");
    }

    free(samples);
    return failed;
}

static int run_overlap_scenario(const char *name,
                                const unsigned char *p1_base, int bits1, uint16_t amp1,
                                const unsigned char *p2_base, int bits2, uint16_t amp2,
                                int overlap_bits, int msg1_start) {
    const int buf_samples = 16384;
    const int trailing = 1280;
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    modesChecksumInit(Modes.nfix_crc);
    Modes.net = 1;
    Modes.net_verbatim = 1;
    Modes.trailing_samples = (unsigned)trailing;

    int bytes1 = bits1 / 8;
    int bytes2 = bits2 / 8;

    unsigned char p1[MODES_LONG_MSG_BYTES];
    unsigned char msg1[MODES_LONG_MSG_BYTES];
    unsigned char msg2[MODES_LONG_MSG_BYTES];
    memset(p1, 0, sizeof(p1));
    memcpy(p1, p1_base, (size_t)bytes1);
    build_crc_msg(msg2, p2_base, bits2);

    // Build msg1 whose overlapped CRC tail bits match msg2's preamble pulses/first bits
    // so both frames pass strict CRC checks with zero relaxation.
    static const int pre_pulses[4] = { 0, 8, 28, 36 };
    int found = 0;
    int max_v = (bits1 == 112) ? 65536 : 256;
    int msg1_end_rel = bits1 * D8M_NUM_PHASES;
    int msg2_pre_rel = msg1_end_rel - overlap_bits * D8M_NUM_PHASES;
    for (int v = 0; v < max_v; v++) {
        if (bits1 == 112) {
            p1[9]  = (unsigned char)((v >> 8) & 0xff);
            p1[10] = (unsigned char)(v & 0xff);
        } else {
            p1[3]  = (unsigned char)(v & 0xff);
        }
        build_crc_msg(msg1, p1, bits1);
        int ok = 1;
        for (int b = bits1 - overlap_bits; b < bits1; b++) {
            int bit_rel = b * D8M_NUM_PHASES;
            int offset_in_msg2_pre = bit_rel - msg2_pre_rel;
            int want = -1;
            if (offset_in_msg2_pre < 64) {
                for (int pp = 0; pp < 4; pp++) {
                    if (offset_in_msg2_pre == pre_pulses[pp])
                        want = 1;
                    else if (offset_in_msg2_pre + 4 == pre_pulses[pp])
                        want = 0;
                }
            } else {
                int b2 = (offset_in_msg2_pre - 64) / D8M_NUM_PHASES;
                if (b2 >= 0 && b2 < bits2)
                    want = (msg2[b2 / 8] >> (7 - (b2 % 8))) & 1;
            }
            if (want >= 0) {
                int got = (msg1[b / 8] >> (7 - (b % 8))) & 1;
                if (got != want) {
                    ok = 0;
                    break;
                }
            }
        }
        if (ok) {
            found = 1;
            break;
        }
    }
    if (!found) {
        fprintf(stderr, "FAIL [%s]: could not construct aligned CRC tail\n", name);
        return 1;
    }

    uint32_t addr1 = ((uint32_t)msg1[1] << 16) | ((uint32_t)msg1[2] << 8) | msg1[3];
    uint32_t addr2 = ((uint32_t)msg2[1] << 16) | ((uint32_t)msg2[2] << 8) | msg2[3];
    if (addr1 == addr2) {
        fprintf(stderr, "FAIL [%s]: overlapping frames must have distinct ICAOs\n", name);
        return 1;
    }

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    uint16_t *samples2 = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples || !samples2) {
        free(samples);
        free(samples2);
        return 1;
    }

    int msg1_end = msg1_start + bits1 * D8M_NUM_PHASES;
    int msg2_start = msg1_end - overlap_bits * D8M_NUM_PHASES + 64;
    encode_modes_8msps(samples, msg1_start, msg1, bits1, amp1, 0);
    encode_modes_8msps(samples2, msg2_start, msg2, bits2, amp2, 0);
    for (int i = msg2_start - 64; i < msg2_start + bits2 * D8M_NUM_PHASES; i++) {
        uint32_t sum = (uint32_t)samples[i] + (uint32_t)samples2[i];
        samples[i] = (uint16_t)(sum > 65535 ? 65535 : sum);
    }
    free(samples2);

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    demodulate8000(&mag);

    int seen1 = 0, seen2 = 0, total_ac = 0;
    for (struct aircraft *a = Modes.aircrafts; a; a = a->next) {
        total_ac++;
        if (a->addr == addr1 && a->messages == 1) seen1 = 1;
        if (a->addr == addr2 && a->messages == 1) seen2 = 1;
    }

    int exact1 = 0, exact2 = 0;
    for (int i = 0; i < queued_mm_count && i < 8; i++) {
        if (queued_mms[i].addr == addr1 &&
            queued_mms[i].msgbits == bits1 &&
            memcmp(queued_mms[i].msg, msg1, (size_t)bytes1) == 0)
            exact1 = 1;
        if (queued_mms[i].addr == addr2 &&
            queued_mms[i].msgbits == bits2 &&
            memcmp(queued_mms[i].msg, msg2, (size_t)bytes2) == 0)
            exact2 = 1;
    }

    unsigned total_acc = Modes.stats_current.demod_accepted[0] +
                         Modes.stats_current.demod_accepted[1] +
                         Modes.stats_current.demod_accepted[2];
    int failed = 0;
    if (total_acc != 2 || queued_mm_count != 2 || total_ac != 2 ||
        !seen1 || !seen2 || !exact1 || !exact2) {
        fprintf(stderr, "FAIL [%s]: acc=[%u,%u,%u] queued=%d ac=%d seen=(%d,%d) exact=(%d,%d)\n",
                name,
                Modes.stats_current.demod_accepted[0],
                Modes.stats_current.demod_accepted[1],
                Modes.stats_current.demod_accepted[2],
                queued_mm_count, total_ac, seen1, seen2, exact1, exact2);
        failed = 1;
    } else {
        printf("PASS [%s]: overlap=%db amps=%u/%u exact=(%d,%d) 0 duplicates\n",
               name, overlap_bits, amp1, amp2, exact1, exact2);
    }

    free(samples);
    return failed;
}

static int run_overlapping_matrix_case(const unsigned char *df17_payload,
                                       const unsigned char *df11_payload,
                                       const unsigned char *df11_payload_2) {
    unsigned char df17_payload_2[14];
    memcpy(df17_payload_2, df17_payload, sizeof(df17_payload_2));
    df17_payload_2[1] = 0x39;
    df17_payload_2[2] = 0x44;
    df17_payload_2[3] = 0xEF;

    int failed = 0;
    // Varying power ratios (including 1.6x near the ~1.5x preamble SNR margin)
    failed += run_overlap_scenario("overlap_df17_df11_8b_1p6x", df17_payload, 112, 10000,
                                   df11_payload_2, 56, 16000, 8, 4096);
    failed += run_overlap_scenario("overlap_df17_df11_8b_2p0x", df17_payload, 112, 12000,
                                   df11_payload_2, 56, 24000, 8, 4096);
    // Varying overlap lengths (4, 8, 12 bits inside the 16-bit rewind window)
    failed += run_overlap_scenario("overlap_df17_df11_4b_1p6x", df17_payload, 112, 10000,
                                   df11_payload_2, 56, 16000, 4, 4096);
    failed += run_overlap_scenario("overlap_df17_df11_12b_2p0x", df17_payload, 112, 10000,
                                   df11_payload_2, 56, 20000, 12, 4096);
    // Short/long frame combinations
    failed += run_overlap_scenario("overlap_df17_df17_8b_2p0x", df17_payload, 112, 10000,
                                   df17_payload_2, 112, 20000, 8, 4096);
    failed += run_overlap_scenario("overlap_df11_df17_8b_2p0x", df11_payload, 56, 10000,
                                   df17_payload_2, 112, 20000, 8, 4096);
    failed += run_overlap_scenario("overlap_df11_df11_4b_2p0x", df11_payload, 56, 10000,
                                   df11_payload_2, 56, 20000, 4, 4096);
    // Block boundaries (msg2 preamble near mag->length, payload inside trailing_samples)
    failed += run_overlap_scenario("overlap_df17_df11_8b_boundary", df17_payload, 112, 10000,
                                   df11_payload_2, 56, 20000, 8, 16384 - 112 * 8 + 16);
    failed += run_overlap_scenario("overlap_df11_df17_8b_boundary", df11_payload, 56, 10000,
                                   df17_payload_2, 112, 20000, 8, 16384 - 56 * 8 - 8);
    return failed;
}

static double compute_window_total_power(const uint16_t *samples, int trailing, int len) {
    double total = 0.0;
    for (int i = trailing; i < trailing + len; i++) {
        double v = (double)samples[i] / 65535.0;
        total += v * v;
    }
    return total;
}

static int run_sc16_rssi_and_metrics_case(const unsigned char *df17_payload,
                                          const unsigned char *df11_payload_2) {
    const unsigned nsamples = 4096;
    int16_t *iq = calloc((size_t)nsamples * 2, sizeof(int16_t));
    uint16_t *mag_int = calloc(nsamples, sizeof(uint16_t));
    uint16_t *mag_flt = calloc(nsamples, sizeof(uint16_t));
    if (!iq || !mag_int || !mag_flt) {
        free(iq); free(mag_int); free(mag_flt);
        return 1;
    }

    // Generate a zero-mean quadrature tone (amplitude ~16000) so DC blocking has negligible impact.
    for (unsigned i = 0; i < nsamples; i++) {
        double angle = 2.0 * M_PI * (double)i / 64.0;
        iq[i * 2]     = (int16_t)lrint(16000.0 * cos(angle));
        iq[i * 2 + 1] = (int16_t)lrint(16000.0 * sin(angle));
    }

    struct converter_state *st_int = NULL;
    struct converter_state *st_flt = NULL;
    iq_convert_fn fn_int = init_converter(INPUT_SC16, 8000000.0, 0, 1, &st_int);
    iq_convert_fn fn_flt = init_converter(INPUT_SC16, 8000000.0, 1, 1, &st_flt);
    if (!fn_int || !fn_flt) {
        fprintf(stderr, "FAIL [sc16_rssi_and_metrics]: init_converter failed\n");
        free(iq); free(mag_int); free(mag_flt);
        cleanup_converter(st_int); cleanup_converter(st_flt);
        return 1;
    }

    double pwr_int = 0.0, pwr_flt = 0.0;
    fn_int(iq, mag_int, nsamples, st_int, &pwr_int);
    fn_flt(iq, mag_flt, nsamples, st_flt, &pwr_flt);

    // Compare mean magnitude and total power over the steady-state tail (skip DC-block transient).
    double sum_int = 0.0, sum_flt = 0.0;
    for (unsigned i = 512; i < nsamples; i++) {
        sum_int += (double)mag_int[i] * (double)mag_int[i];
        sum_flt += (double)mag_flt[i] * (double)mag_flt[i];
    }
    double db_mag_diff = fabs(10.0 * log10(sum_int / sum_flt));
    double db_pwr_diff = (pwr_int > 0.0 && pwr_flt > 0.0)
                       ? fabs(10.0 * log10(pwr_int / pwr_flt))
                       : 999.0;

    // Verify SC16 integer converter saturation clamps cleanly to 65535 without wraparound.
    int16_t sat_iq[8] = { 32767, 32767, -32768, -32768, 32767, 0, 0, -32768 };
    uint16_t sat_mag[4] = { 0, 0, 0, 0 };
    double sat_pwr = 0.0;
    fn_int(sat_iq, sat_mag, 4, st_int, &sat_pwr);
    cleanup_converter(st_int);
    cleanup_converter(st_flt);
    free(iq); free(mag_int); free(mag_flt);

    int failed = 0;
    if (sat_mag[0] != 65535 || sat_mag[1] != 65535 ||
        sat_mag[2] < 64500 || sat_mag[3] < 64500 ||
        sat_pwr < 3.9 || sat_pwr > 4.01) {
        fprintf(stderr, "FAIL [sc16_saturation]: mag=[%u,%u,%u,%u] pwr=%.4f\n",
                sat_mag[0], sat_mag[1], sat_mag[2], sat_mag[3], sat_pwr);
        failed = 1;
    }

    const int buf_samples = 16384;
    const int trailing = 1088;
    const uint16_t floor_amp = 2000;
    const double expected_noise = ((double)floor_amp / 65535.0) * ((double)floor_amp / 65535.0);
    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // 1. Pure noise only -> full buf_samples retained, exact noise floor.
    reset_demod_state(buf_samples);
    Modes.measure_noise = 1;
    Modes.trailing_samples = (unsigned)trailing;
    for (int i = 0; i < buf_samples + trailing; i++)
        samples[i] = floor_amp;
    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;
    mag.total_power = compute_window_total_power(samples, trailing, buf_samples);
    demodulate8000(&mag);
    double noise_only = (Modes.stats_current.noise_power_count > 0)
                      ? (Modes.stats_current.noise_power_sum / Modes.stats_current.noise_power_count)
                      : 0.0;
    if (Modes.stats_current.noise_power_count != (uint64_t)buf_samples ||
        Modes.stats_current.demod_preambles != 0 ||
        fabs(10.0 * log10(noise_only / expected_noise)) > 0.01) {
        fprintf(stderr, "FAIL [noise_only]: cnt=%llu preambles=%u noise=%.6f (exp %.6f)\n",
                (unsigned long long)Modes.stats_current.noise_power_count,
                Modes.stats_current.demod_preambles, noise_only, expected_noise);
        failed = 1;
    }

    // 2. Strong signal (amp 60000) -> preamble + data excluded, exact remaining noise floor.
    reset_demod_state(buf_samples);
    Modes.measure_noise = 1;
    Modes.trailing_samples = (unsigned)trailing;
    for (int i = 0; i < buf_samples + trailing; i++)
        samples[i] = floor_amp;
    unsigned char msg1[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg1, df17_payload, 112);
    encode_modes_8msps(samples, 4096, msg1, 112, 60000, floor_amp);
    mag.length = (unsigned)buf_samples;
    mag.total_power = compute_window_total_power(samples, trailing, buf_samples);
    demodulate8000(&mag);
    uint64_t exp_cnt_single = (uint64_t)(buf_samples - (64 + 112 * D8M_NUM_PHASES));
    double noise_strong = (Modes.stats_current.noise_power_count > 0)
                        ? (Modes.stats_current.noise_power_sum / Modes.stats_current.noise_power_count)
                        : 0.0;
    if (Modes.stats_current.demod_accepted[0] != 1 ||
        Modes.stats_current.demod_preambles == 0 ||
        Modes.stats_current.noise_power_count != exp_cnt_single ||
        fabs(10.0 * log10(noise_strong / expected_noise)) > 0.01) {
        fprintf(stderr, "FAIL [noise_strong_signal]: acc0=%u pre=%u cnt=%llu (exp %llu) noise=%.6f (exp %.6f)\n",
                Modes.stats_current.demod_accepted[0],
                Modes.stats_current.demod_preambles,
                (unsigned long long)Modes.stats_current.noise_power_count,
                (unsigned long long)exp_cnt_single,
                noise_strong, expected_noise);
        failed = 1;
    }

    // 3. Two overlapping messages (DF17 + DF11, 8-bit overlap) -> union excluded once, no double counting.
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    modesChecksumInit(Modes.nfix_crc);
    Modes.measure_noise = 1;
    Modes.trailing_samples = (unsigned)trailing;
    unsigned char p1[MODES_LONG_MSG_BYTES];
    unsigned char ov1[MODES_LONG_MSG_BYTES];
    unsigned char ov2[MODES_LONG_MSG_BYTES];
    memcpy(p1, df17_payload, MODES_LONG_MSG_BYTES);
    build_crc_msg(ov2, df11_payload_2, 56);
    static const int pre_pulses[4] = { 0, 8, 28, 36 };
    for (int v = 0; v < 256; v++) {
        p1[10] = (unsigned char)v;
        build_crc_msg(ov1, p1, 112);
        int ok = 1;
        for (int b = 104; b < 112; b++) {
            int off = (b - 104) * D8M_NUM_PHASES;
            for (int pp = 0; pp < 4; pp++) {
                if (off == pre_pulses[pp] && (((ov1[b / 8] >> (7 - (b % 8))) & 1) != 1)) ok = 0;
                if (off + 4 == pre_pulses[pp] && (((ov1[b / 8] >> (7 - (b % 8))) & 1) != 0)) ok = 0;
            }
        }
        if (ok) break;
    }
    for (int i = 0; i < buf_samples + trailing; i++)
        samples[i] = floor_amp;
    const int ov1_start = 4096;
    const int ov1_end = ov1_start + 112 * D8M_NUM_PHASES;
    const int ov2_start = ov1_end; // preamble at ov1_end - 64 (8-bit overlap)
    encode_modes_8msps(samples, ov1_start, ov1, 112, 12000, floor_amp);
    uint16_t *samples2 = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples2) { free(samples); return 1; }
    encode_modes_8msps(samples2, ov2_start, ov2, 56, 24000, 0);
    for (int i = ov2_start - 64; i < ov2_start + 56 * D8M_NUM_PHASES; i++) {
        uint32_t sum = (uint32_t)samples[i] + (uint32_t)samples2[i];
        samples[i] = (uint16_t)(sum > 65535 ? 65535 : sum);
    }
    free(samples2);
    mag.length = (unsigned)buf_samples;
    mag.total_power = compute_window_total_power(samples, trailing, buf_samples);
    demodulate8000(&mag);
    int union_len = (ov2_start + 56 * D8M_NUM_PHASES) - (ov1_start - 64);
    uint64_t exp_cnt_ov = (uint64_t)(buf_samples - union_len);
    double noise_ov = (Modes.stats_current.noise_power_count > 0)
                    ? (Modes.stats_current.noise_power_sum / Modes.stats_current.noise_power_count)
                    : 0.0;
    if ((Modes.stats_current.demod_accepted[0] + Modes.stats_current.demod_accepted[1]) != 2 ||
        Modes.stats_current.noise_power_count != exp_cnt_ov ||
        fabs(10.0 * log10(noise_ov / expected_noise)) > 0.01) {
        fprintf(stderr, "FAIL [noise_overlap_union]: acc=[%u,%u] cnt=%llu (exp %llu) noise=%.6f (exp %.6f)\n",
                Modes.stats_current.demod_accepted[0], Modes.stats_current.demod_accepted[1],
                (unsigned long long)Modes.stats_current.noise_power_count,
                (unsigned long long)exp_cnt_ov,
                noise_ov, expected_noise);
        failed = 1;
    }

    // 4. Block boundary: DF17 straddling trailing_samples (starts at trailing - 200).
    reset_demod_state(buf_samples);
    Modes.measure_noise = 1;
    Modes.trailing_samples = (unsigned)trailing;
    for (int i = 0; i < buf_samples + trailing; i++)
        samples[i] = floor_amp;
    int b_start = trailing - 200; // preamble at trailing - 264, data ends at trailing + 696
    encode_modes_8msps(samples, b_start, msg1, 112, 20000, floor_amp);
    mag.length = (unsigned)buf_samples;
    mag.total_power = compute_window_total_power(samples, trailing, buf_samples);
    demodulate8000(&mag);
    uint64_t exp_cnt_bnd = (uint64_t)(buf_samples - 696);
    double noise_bnd = (Modes.stats_current.noise_power_count > 0)
                     ? (Modes.stats_current.noise_power_sum / Modes.stats_current.noise_power_count)
                     : 0.0;
    if (Modes.stats_current.demod_accepted[0] != 1 ||
        Modes.stats_current.noise_power_count != exp_cnt_bnd ||
        fabs(10.0 * log10(noise_bnd / expected_noise)) > 0.01) {
        fprintf(stderr, "FAIL [noise_block_boundary]: acc0=%u cnt=%llu (exp %llu) noise=%.6f (exp %.6f)\n",
                Modes.stats_current.demod_accepted[0],
                (unsigned long long)Modes.stats_current.noise_power_count,
                (unsigned long long)exp_cnt_bnd,
                noise_bnd, expected_noise);
        failed = 1;
    }

    // 5. No usable noise left (noise_power <= 0.0 and EOF empty block) -> explicitly skipped (count=0, sum=0).
    reset_demod_state(buf_samples);
    Modes.measure_noise = 1;
    Modes.trailing_samples = (unsigned)trailing;
    for (int i = 0; i < buf_samples + trailing; i++)
        samples[i] = 0;
    encode_modes_8msps(samples, 4096, msg1, 112, 20000, 0);
    mag.length = (unsigned)buf_samples;
    mag.total_power = compute_window_total_power(samples, trailing, buf_samples);
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 1 ||
        Modes.stats_current.noise_power_count != 0 ||
        Modes.stats_current.noise_power_sum != 0.0) {
        fprintf(stderr, "FAIL [noise_zero_remaining]: acc0=%u cnt=%llu sum=%.6f\n",
                Modes.stats_current.demod_accepted[0],
                (unsigned long long)Modes.stats_current.noise_power_count,
                Modes.stats_current.noise_power_sum);
        failed = 1;
    }
    mag.length = 0;
    mag.total_power = 1.0;
    demodulate8000(&mag);
    if (Modes.stats_current.noise_power_count != 0 ||
        Modes.stats_current.noise_power_sum != 0.0) {
        fprintf(stderr, "FAIL [noise_zero_length]: cnt=%llu sum=%.6f\n",
                (unsigned long long)Modes.stats_current.noise_power_count,
                Modes.stats_current.noise_power_sum);
        failed = 1;
    }

    free(samples);

    if (db_mag_diff >= 0.2 || db_pwr_diff >= 0.2) {
        fprintf(stderr, "FAIL [sc16_rssi_and_metrics]: mag_diff=%.3fdB pwr_diff=%.3fdB\n",
                db_mag_diff, db_pwr_diff);
        failed = 1;
    } else if (!failed) {
        printf("PASS [sc16_rssi_and_metrics]: mag_diff=%.3fdB pwr_diff=%.3fdB sat=65535 noise_union/boundary/strong/zero_rem all exact\n",
               db_mag_diff, db_pwr_diff);
    }
    return failed;
}

static int run_fix_soft2_flags_case(const unsigned char *df17_payload) {
    const int buf_samples = 16384;
    const int trailing = 1088;
    unsigned char msg[MODES_LONG_MSG_BYTES];
    build_crc_msg(msg, df17_payload, 112);

    uint16_t *samples_1bit = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    uint16_t *samples_2bit = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples_1bit || !samples_2bit) {
        free(samples_1bit); free(samples_2bit);
        return 1;
    }

    // 1-bit corrupted DF17 (strong signal, bit 38 flipped)
    unsigned char msg_1bit[MODES_LONG_MSG_BYTES];
    memcpy(msg_1bit, msg, MODES_LONG_MSG_BYTES);
    msg_1bit[38 / 8] ^= (unsigned char)(1u << (7 - (38 % 8)));
    encode_modes_8msps(samples_1bit, 4096, msg_1bit, 112, 20000, 0);

    // 2-bit weak corrupted DF17 (same setup as run_soft_decision_2bit_recovery_case)
    for (int i = 0; i < buf_samples + trailing; i++)
        samples_2bit[i] = 5000;
    encode_modes_8msps(samples_2bit, 4096, msg, 112, 15000, 5000);
    static const int weak_ok[2] = { 19, 84 };
    static const int weak_bad[2] = { 38, 74 };
    for (int k = 0; k < 2; k++) {
        int b = weak_ok[k];
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples_2bit, 4096, b, val, 5040, 5000);
    }
    for (int k = 0; k < 2; k++) {
        int b = weak_bad[k];
        int val = (msg[b / 8] >> (7 - (b % 8))) & 1;
        set_bit_8msps(samples_2bit, 4096, b, !val, 5040, 5000);
    }

    static const struct {
        const char *label;
        int nfix;
        int soft2;
        unsigned exp_acc1;
        unsigned exp_acc2;
    } modes[4] = {
        { "--no-fix",             0, 0, 0, 0 },
        { "--no-fix --fix-soft2", 0, 1, 0, 0 },
        { "--fix --no-fix-soft2", 1, 0, 1, 0 },
        { "--fix --fix-soft2",    1, 1, 1, 1 },
    };

    int failed = 0;
    for (int i = 0; i < 4; i++) {
        struct mag_buf mag;
        memset(&mag, 0, sizeof(mag));
        mag.length = (unsigned)buf_samples;

        // Test 1-bit error frame
        reset_demod_state(buf_samples);
        Modes.nfix_crc = modes[i].nfix;
        Modes.fix_soft2 = modes[i].soft2;
        modesChecksumInit(Modes.nfix_crc);
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);
        mag.data = samples_1bit;
        demodulate8000(&mag);
        unsigned got1 = Modes.stats_current.demod_accepted[1];

        // Test 2-bit weak error frame
        reset_demod_state(buf_samples);
        Modes.nfix_crc = modes[i].nfix;
        Modes.fix_soft2 = modes[i].soft2;
        modesChecksumInit(Modes.nfix_crc);
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);
        mag.data = samples_2bit;
        demodulate8000(&mag);
        unsigned got2 = Modes.stats_current.demod_accepted[2];

        if (got1 != modes[i].exp_acc1 || got2 != modes[i].exp_acc2) {
            fprintf(stderr, "FAIL [fix_soft2_flags %s]: got acc1=%u (exp %u) acc2=%u (exp %u)\n",
                    modes[i].label, got1, modes[i].exp_acc1, got2, modes[i].exp_acc2);
            failed = 1;
        }
    }

    free(samples_1bit);
    free(samples_2bit);
    if (!failed)
        printf("PASS [fix_soft2_flags]: --no-fix, --fix --no-fix-soft2, and --fix --fix-soft2 all behave as expected\n");
    return failed;
}

// Exercise every mask bit and the scalar remainder with exact-size buffers.
// Dropping the fourth pulse still passes the aggregate SNR test. Requiring
// that pulse individually would silently lose these valid frames.
static int run_scan_edges(const unsigned char *payload)
{
    unsigned char msg[14];
    memcpy(msg, payload, sizeof(msg));
    reset_demod_state(0);
    uint32_t crc = modesChecksum(msg, 112);
    msg[11] = crc >> 16;
    msg[12] = crc >> 8;
    msg[13] = crc;

    for (int test = 0; test < 193; ++test) {
        int j = test < 130 ? test : test - 130;
        int n = test < 64 ? 64 : j + 1;
        reset_demod_state(n);
        Modes.net = 1;
        Modes.net_verbatim = 1; // Capture even the first frame in the queue stub.
        Modes.trailing_samples = (j & 1) ? 964 : 0;
        uint16_t *storage = calloc(n + 964 + 1, sizeof(*storage));
        if (!storage)
            return 1;
        struct mag_buf mag = { .data = storage + 1,
                               .length = n + 964 - Modes.trailing_samples };
        encode_modes_8msps(mag.data, j + 64, msg, 112, j & 2 ? 65535 : 3, 0);
        memset(mag.data + j + 36, 0, 4 * sizeof(uint16_t));
        demodulate8000(&mag);
        free(storage);
        if (Modes.stats_current.demod_accepted[0] != 1 ||
            last_queued_mm.timestampMsg != (uint64_t)j * 12 / 8 ||
            memcmp(last_queued_mm.msg, msg, sizeof(msg))) {
            fprintf(stderr, "FAIL [scan_edges] start=%d length=%d\n", j, n);
            return 1;
        }
    }
    puts("PASS [scan_edges] mask, scalar tail, weak and saturated pulses");
    return 0;
}

// Independent scalar oracle for the original quadrant converter.
static uint16_t reference_sc16(uint32_t i, uint32_t q)
{
    uint32_t sum;
    if (i < q)
        sum = i < ((106 * q) >> 8) ? 12868 * i + 64692 * q : 36646 * i + 54842 * q;
    else
        sum = i < ((618 * q) >> 8) ? 54842 * i + 36646 * q : 64692 * i + 12868 * q;
    uint32_t mag = (sum >> 16) * 2;
    return mag > 65535 ? 65535 : mag;
}

static int run_sc16_edges(void)
{
    struct converter_state *state = NULL;
    iq_convert_fn fn = init_converter(INPUT_SC16, 8000000, 0, 1, &state);
    if (!fn)
        return 1;
    int failed = 0;
    for (int q = 0; q <= 32768 && !failed; ++q) {
        int t1 = 106 * q >> 8, t2 = 618 * q >> 8;
        int cases[] = { 0, 1, t1-1, t1, t1+1, q-1, q, q+1, t2-1, t2, t2+1, 32767, 32768 };
        uint16_t iq[1 + 2 * sizeof(cases)/sizeof(int)], out[1 + sizeof(cases)/sizeof(int)];
        unsigned n = 0;
        double expected = 0, power = -1;
        for (unsigned k = 0; k < sizeof(cases)/sizeof(int); ++k) {
            int i = cases[k];
            if (i < 0 || i > 32768)
                continue;
            iq[1 + 2*n] = le16toh((uint16_t)(q & 1 ? -i : i));
            iq[2 + 2*n] = le16toh((uint16_t)(k & 1 ? -q : q));
            double m = reference_sc16(i, q);
            expected += m * m;
            ++n;
        }
        for (int measure = 0; measure <= 1; ++measure) {
            memset(out, 0, sizeof(out));
            fn(iq + 1, out + 1, n, state, measure ? &power : NULL);
            for (unsigned k = 0; k < n; ++k) {
                int i = abs((int16_t)le16toh(iq[1 + 2*k]));
                if (out[k+1] != reference_sc16(i, q))
                    failed = 1;
            }
        }
        if (power != expected / (65535.0 * 65535.0))
            failed = 1;
        if (failed)
            fprintf(stderr, "FAIL [sc16_edges] Q=%d\n", q);
    }
    cleanup_converter(state);
    if (!failed)
        puts("PASS [sc16_edges] exact magnitudes and power");
    return failed;
}

// Compare complete decoded frames, counts and timestamps against strict mode.
// A known ICAO is seeded to exercise only the preamble experiment.
static int run_single_interference(const unsigned char *payload)
{
    static const int quiet[] = {16,20,24,44,48,52,56,60,4,12,32,40};
    const int size = 4096;
    int failures = 0, recovered = 0, cases = 0;
    unsigned char msg[14];
    memcpy(msg, payload, 14);
    reset_demod_state(size);
    uint32_t crc = modesChecksum(msg, 112);
    msg[11] = crc >> 16; msg[12] = crc >> 8; msg[13] = crc;
    uint16_t *samples = calloc(size, sizeof(*samples));
    if (!samples) return 1;
    for (int kind = 0; kind < 22; ++kind)
    for (int phase = 0; phase < 4; ++phase)
    for (int level = 0; level < 3; ++level)
    for (int edge = 0; edge < 3; ++edge) {
        int start = edge == 0 ? 0 : edge == 1 ? 127 : size - 964 - 1;
        int amp = level == 0 ? 12 : level == 1 ? 12000 : 60000;
        memset(samples, 0, size * sizeof(*samples));
        encode_modes_8msps(samples, start+64, msg, 112, amp, 0);
        if (kind < 12) {
            for (int k = 0; k < 4; ++k) samples[start+quiet[kind]+k] = amp;
        } else if (kind == 12) { // two parasites
            for (int k = 0; k < 4; ++k) {
                samples[start+20+k] = amp; samples[start+52+k] = amp;
            }
        } else if (kind == 13) { // original accepts a missing fourth pulse
            for (int k = 0; k < 4; ++k) samples[start+36+k] = 0;
        } else if (kind == 14) { // giant pulse, other pulses too weak for fallback
            for (int k = 0; k < 4; ++k) {
                samples[start+k] = 65535; samples[start+20+k] = 65535;
            }
        } else if (kind == 15) { // no message: just one giant pulse
            memset(samples, 0, size * sizeof(*samples));
            for (int k = 0; k < 4; ++k) samples[start+k] = 65535;
        } else if (kind == 16) { // fallback shape but corrupted data
            for (int k = 0; k < 4; ++k) samples[start+20+k] = amp;
            for (int k = 0; k < 8; ++k) samples[start+64+40*8+k] ^= amp;
        } else if (kind >= 18) {
            for (int k = 0; k < 4; ++k) samples[start+20+k] = amp;
            if (kind == 19)
                for (int k = 0; k < 4; ++k) samples[start+28+k] = 0;
            if (kind == 20)
                for (int k = 0; k < 4; ++k) samples[start+52+k] = amp*3/4;
            if (kind == 21)
                for (int k = 0; k < 8; ++k) samples[start+64+40*8+k] ^= amp;
        }
        // Fractional sample onset, linear interpolation; data and preamble alike.
        for (int k = size-1; k > 0; --k)
            samples[k] = (samples[k]*(4-phase) + samples[k-1]*phase)/4;
        samples[0] = samples[0]*(4-phase)/4;
        struct modesMessage strict_msg[8];
        int counts[2];
        unsigned preambles[2];
        for (int mode = 0; mode < 2; ++mode) {
            reset_demod_state(size);
            Modes.preamble_single = mode;
            Modes.net = Modes.net_verbatim = 1;
            if (kind != 18) icaoFilterAdd(0x4840D6);
            if (kind == 21) {
                Modes.nfix_crc = 1; Modes.fix_soft2 = 1;
                modesChecksumInit(1);
            }
            struct mag_buf mag = {.data=samples, .length=size};
            demodulate8000(&mag);
            counts[mode] = queued_mm_count;
            preambles[mode] = Modes.stats_current.demod_preambles;
            if (!mode) memcpy(strict_msg, queued_mms, sizeof(strict_msg));
            else {
                for (int i = 0; i < counts[0] && i < 8; ++i) {
                    int found = 0;
                    for (int j = 0; j < queued_mm_count && j < 8; ++j)
                        found |= strict_msg[i].timestampMsg == queued_mms[j].timestampMsg &&
                                 !memcmp(strict_msg[i].msg, queued_mms[j].msg, 14) &&
                                 strict_msg[i].correctedbits == queued_mms[j].correctedbits;
                    if (!found) ++failures;
                }
                if (counts[1] > 1 || (counts[1] && memcmp(queued_mms[0].msg,msg,14)))
                    ++failures;
                if ((kind == 12 || kind == 15 || kind == 16 || kind >= 18) && counts[1] > counts[0])
                    ++failures;
                if (counts[1] > counts[0]) ++recovered;
                if (kind < 8 && phase == 0 && edge < 2 && counts[1] != 1) {
                    fprintf(stderr,"FAIL [single] slot=%d level=%d edge=%d counts=%d/%d pre=%u/%u\n",
                            quiet[kind],level,edge,counts[0],counts[1],preambles[0],preambles[1]);
                    ++failures;
                }
            }
        }
        ++cases;
    }
    free(samples);
    printf("%s [single_interference] %d cases, %d additional intact frames, failures=%d\n",
           failures ? "FAIL" : "PASS", cases, recovered, failures);
    return failures != 0;
}

static int run_single_overlap(const unsigned char *payload)
{
    const int overlap = 1088, size = 4096;
    const int starts[] = {0, 8, 1080, 1088, 1096, 4095};
    uint16_t *samples = calloc(size + overlap, sizeof(*samples));
    if (!samples) return 1;
    unsigned char msg[14];
    memcpy(msg, payload, 14);
    reset_demod_state(size);
    uint32_t crc = modesChecksum(msg, 112);
    msg[11] = crc >> 16; msg[12] = crc >> 8; msg[13] = crc;
    int failed = 0;
    for (unsigned i = 0; i < sizeof(starts)/sizeof(starts[0]); ++i)
    for (int parasite = 0; parasite < 2; ++parasite) {
        memset(samples, 0, (size+overlap)*sizeof(*samples));
        int start = starts[i];
        encode_modes_8msps(samples, start+64, msg, 112, 12000, 0);
        if (parasite)
            for (int k = 0; k < 4; ++k) samples[start+20+k] = 12000;
        reset_demod_state(size);
        Modes.preamble_single = 1;
        Modes.trailing_samples = overlap;
        Modes.net = Modes.net_verbatim = 1;
        icaoFilterAdd(0x4840D6);
        struct mag_buf mag = {.data=samples, .length=size};
        demodulate8000(&mag);
        int expected = !parasite || start >= overlap;
        if (queued_mm_count != expected ||
            (expected && memcmp(last_queued_mm.msg,msg,14))) {
            fprintf(stderr,"FAIL [single_overlap] start=%d parasite=%d count=%d\n",
                    start,parasite,queued_mm_count);
            failed = 1;
        }
    }
    free(samples);
    if (!failed) puts("PASS [single_overlap] strict overlap retained; fallback excluded; final scan position safe");
    return failed;
}

// Deterministic differential stress: independently varying pulse strength,
// pedestal, quiet slots and starts, including shapes the strict path accepts
// despite a missing or very weak original pulse.
static int run_single_differential(const unsigned char *payload)
{
    uint32_t rng = 0x6b8000;
    int kept = 0, extra = 0;
    uint16_t samples[2048];
    unsigned char msg[14];
    memcpy(msg,payload,14);
    reset_demod_state(0);
    uint32_t crc = modesChecksum(msg,112);
    msg[11]=crc>>16; msg[12]=crc>>8; msg[13]=crc;
    for (int test=0; test<4096; ++test) {
        for (int k=0;k<2048;++k) {
            rng=rng*1664525u+1013904223u;
            samples[k]=(rng>>24)&31;
        }
        int start=test%129;
        encode_modes_8msps(samples,start+64,msg,112,10000,0);
        for (int k=0;k<64;++k) {
            rng=rng*1664525u+1013904223u;
            if (test&1) samples[start+k] += (rng>>24)*8;
        }
        const int pulses[]={0,8,28,36};
        for (int p=0;p<4;++p) {
            rng=rng*1664525u+1013904223u;
            int amp=(rng>>16)%20001;
            for(int k=0;k<4;++k) samples[start+pulses[p]+k]=amp;
        }
        rng=rng*1664525u+1013904223u;
        if(test&2) for(int k=0;k<4;++k) samples[start+20+k]=rng>>16;
        struct modesMessage reference;
        int count=0;
        for(int mode=0;mode<2;++mode) {
            reset_demod_state(0);
            Modes.preamble_single=mode;
            Modes.net=Modes.net_verbatim=1;
            icaoFilterAdd(0x4840D6);
            struct mag_buf mag={.data=samples,.length=2048};
            demodulate8000(&mag);
            if(!mode) {count=queued_mm_count;reference=last_queued_mm;}
            else {
                if(queued_mm_count>1 || queued_mm_count<count ||
                   (queued_mm_count && memcmp(last_queued_mm.msg,msg,14)) ||
                   (count && (reference.timestampMsg!=last_queued_mm.timestampMsg ||
                              reference.correctedbits!=last_queued_mm.correctedbits))) {
                    fprintf(stderr,"FAIL [single_differential] test=%d counts=%d/%d\n",test,count,queued_mm_count);
                    return 1;
                }
                kept+=count; extra+=queued_mm_count-count;
            }
        }
    }
    printf("PASS [single_differential] 4096 shapes, %d strict kept, %d additional intact frames\n",kept,extra);
    return 0;
}

static void fill_preamble_ratio_8msps(uint16_t *samples, int msg_start, const unsigned char *msg,
                                      uint16_t high_amp, uint16_t quiet_amp) {
    int pre_start = msg_start - 64;
    static const int pulses[4] = { 0, 8, 28, 36 };
    static const int adj_quiet[4] = { 4, 12, 32, 40 };
    for (int i = 0; i < 64; ++i)
        samples[pre_start + i] = 0;
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            samples[pre_start + pulses[p] + s] = high_amp;
            samples[pre_start + adj_quiet[p] + s] = quiet_amp;
        }
    }
    for (int bit = 0; bit < MODES_LONG_MSG_BITS; ++bit) {
        int val = (msg[bit / 8] >> (7 - (bit % 8))) & 1;
        uint16_t first_half = val ? high_amp : 0;
        uint16_t second_half = val ? 0 : high_amp;
        int base = msg_start + bit * D8M_NUM_PHASES;
        for (int s = 0; s < 4; ++s) {
            samples[base + s] = first_half;
            samples[base + 4 + s] = second_half;
        }
    }
}

static int run_preamble_contrast_and_shedding_case(const unsigned char *df17_payload) {
    const int buf_samples = 8192;
    const int trailing = 1088;
    const int msg_start = 2048;
    unsigned char msg[MODES_LONG_MSG_BYTES];

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = samples;
    mag.length = (unsigned)buf_samples;

    // 1. Default fallback (Modes.preamble_contrast == 0 -> 150 %).
    reset_demod_state(buf_samples);
    build_crc_msg(msg, df17_payload, 112);
    if (demod8000_effective_preamble_contrast() != D8M_PREAMBLE_CONTRAST_DEFAULT) {
        fprintf(stderr, "FAIL [preamble_contrast]: expected default %d, got %d\n",
                D8M_PREAMBLE_CONTRAST_DEFAULT, demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // 2. Boundary: ratio 1.40 -> accepted at 125, rejected at 150.
    memset(samples, 0, (size_t)(buf_samples + trailing) * sizeof(uint16_t));
    fill_preamble_ratio_8msps(samples, msg_start, msg, 14000, 10000);

    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;
    Modes.preamble_contrast = 125;
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 1) {
        fprintf(stderr, "FAIL [preamble_contrast]: ratio 1.40 should pass contrast 125\n");
        free(samples);
        return 1;
    }

    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;
    Modes.preamble_contrast = 150;
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 0) {
        fprintf(stderr, "FAIL [preamble_contrast]: ratio 1.40 should fail contrast 150\n");
        free(samples);
        return 1;
    }

    // 3. Exact equality: ratio 1.50 -> rejected at 150, accepted at 149.
    memset(samples, 0, (size_t)(buf_samples + trailing) * sizeof(uint16_t));
    fill_preamble_ratio_8msps(samples, msg_start, msg, 15000, 10000);

    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;
    Modes.preamble_contrast = 150;
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 0) {
        fprintf(stderr, "FAIL [preamble_contrast]: exact ratio 1.50 should fail strict > 150 %%\n");
        free(samples);
        return 1;
    }

    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;
    Modes.preamble_contrast = 149;
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 1) {
        fprintf(stderr, "FAIL [preamble_contrast]: exact ratio 1.50 should pass 149 %%\n");
        free(samples);
        return 1;
    }

    // 4. Adaptive CPU shedding on mag.dropped > 0:
    //    Step up by +10 per dropped buffer, cap at base+100 (250), reject ratio 2.0 while shed,
    //    cool down after D8M_PREAMBLE_SHED_COOLDOWN_BUFS clean buffers per step.
    memset(samples, 0, (size_t)(buf_samples + trailing) * sizeof(uint16_t));
    fill_preamble_ratio_8msps(samples, msg_start, msg, 20000, 10000);

    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;
    Modes.preamble_contrast = 150;
    demod8000_reset_preamble_contrast();

    // Before drops, ratio 2.0 passes at 150.
    mag.dropped = 0;
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 1 || demod8000_effective_preamble_contrast() != 150) {
        fprintf(stderr, "FAIL [preamble_shedding]: baseline ratio 2.0 should pass at 150\n");
        free(samples);
        return 1;
    }

    // First drop steps 150 -> 160.
    mag.dropped = 2048;
    demodulate8000(&mag);
    if (demod8000_effective_preamble_contrast() != 160 || Modes.preamble_shed_events != 1) {
        fprintf(stderr, "FAIL [preamble_shedding]: expected 160 after 1st drop, got %d (events=%llu)\n",
                demod8000_effective_preamble_contrast(), (unsigned long long)Modes.preamble_shed_events);
        free(samples);
        return 1;
    }

    // 10 more drops cap at 150 + 100 = 250.
    for (int i = 0; i < 10; ++i) {
        demod8000_update_preamble_contrast(4096);
    }
    if (demod8000_effective_preamble_contrast() != 250 ||
        Modes.preamble_contrast_offset != D8M_PREAMBLE_SHED_MAX_OFFSET) {
        fprintf(stderr, "FAIL [preamble_shedding]: expected cap at 250, got %d\n",
                demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // At effective contrast 250 (2.5x), ratio 2.0 frame is shed (rejected).
    Modes.stats_current.demod_accepted[0] = 0;
    mag.dropped = 0;
    demodulate8000(&mag);
    if (Modes.stats_current.demod_accepted[0] != 0) {
        fprintf(stderr, "FAIL [preamble_shedding]: ratio 2.0 should be rejected while shed to 250\n");
        free(samples);
        return 1;
    }

    // Already consumed 1 clean buffer above; next (COOLDOWN - 2) must keep contrast at 250.
    for (int i = 1; i < D8M_PREAMBLE_SHED_COOLDOWN_BUFS - 1; ++i) {
        demod8000_update_preamble_contrast(0);
    }
    if (demod8000_effective_preamble_contrast() != 250) {
        fprintf(stderr, "FAIL [preamble_shedding]: stepped down prematurely to %d\n",
                demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // The COOLDOWN-th clean buffer steps down 250 -> 240.
    demod8000_update_preamble_contrast(0);
    if (demod8000_effective_preamble_contrast() != 240) {
        fprintf(stderr, "FAIL [preamble_shedding]: expected 240 after cooldown, got %d\n",
                demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // A drop resets cooldown and steps back up 240 -> 250.
    demod8000_update_preamble_contrast(512);
    if (demod8000_effective_preamble_contrast() != 250 || Modes.preamble_shed_clean_bufs != 0) {
        fprintf(stderr, "FAIL [preamble_shedding]: expected reset to 250 on new drop, got %d\n",
                demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // Full recovery after 10 cooldown intervals returns to 150 and accepts ratio 2.0 again.
    for (int i = 0; i < 10 * D8M_PREAMBLE_SHED_COOLDOWN_BUFS; ++i) {
        demod8000_update_preamble_contrast(0);
    }
    Modes.stats_current.demod_accepted[0] = 0;
    mag.dropped = 0;
    demodulate8000(&mag);
    if (demod8000_effective_preamble_contrast() != 150 || Modes.stats_current.demod_accepted[0] != 1) {
        fprintf(stderr, "FAIL [preamble_shedding]: expected full recovery to 150, got %d (acc0=%u)\n",
                demod8000_effective_preamble_contrast(), Modes.stats_current.demod_accepted[0]);
        free(samples);
        return 1;
    }

    // 5. Max clamp: base 295 + drop -> clamped at 300 (D8M_PREAMBLE_CONTRAST_MAX).
    reset_demod_state(buf_samples);
    Modes.preamble_contrast = 295;
    demod8000_reset_preamble_contrast();
    demod8000_update_preamble_contrast(100);
    demod8000_update_preamble_contrast(100);
    if (demod8000_effective_preamble_contrast() != D8M_PREAMBLE_CONTRAST_MAX) {
        fprintf(stderr, "FAIL [preamble_contrast]: expected max clamp 300, got %d\n",
                demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // 6. Min clamp: base below 110 -> clamped at 110 (D8M_PREAMBLE_CONTRAST_MIN).
    reset_demod_state(buf_samples);
    Modes.preamble_contrast = 100;
    if (demod8000_effective_preamble_contrast() != D8M_PREAMBLE_CONTRAST_MIN) {
        fprintf(stderr, "FAIL [preamble_contrast]: expected min clamp 110, got %d\n",
                demod8000_effective_preamble_contrast());
        free(samples);
        return 1;
    }

    // 7. Fixed mode (--no-preamble-contrast-adaptive): never shifts on dropped samples.
    memset(samples, 0, (size_t)(buf_samples + trailing) * sizeof(uint16_t));
    fill_preamble_ratio_8msps(samples, msg_start, msg, 20000, 10000);
    reset_demod_state(buf_samples);
    Modes.trailing_samples = (unsigned)trailing;
    Modes.preamble_contrast = 150;
    Modes.preamble_contrast_adaptive = 0;
    demod8000_reset_preamble_contrast();
    for (int i = 0; i < 12; ++i) {
        mag.dropped = 8192;
        Modes.stats_current.demod_accepted[0] = 0;
        demodulate8000(&mag);
        if (demod8000_effective_preamble_contrast() != 150 ||
            Modes.preamble_contrast_offset != 0 ||
            Modes.preamble_shed_events != 0 ||
            Modes.stats_current.demod_accepted[0] != 1) {
            fprintf(stderr, "FAIL [preamble_fixed]: fixed mode mutated state on iter %d (eff=%d off=%d ev=%llu acc0=%u)\n",
                    i, demod8000_effective_preamble_contrast(), Modes.preamble_contrast_offset,
                    (unsigned long long)Modes.preamble_shed_events, Modes.stats_current.demod_accepted[0]);
            free(samples);
            return 1;
        }
    }

    // 8. Disabling adaptive mode overrides any previously accumulated offset.
    Modes.preamble_contrast_offset = 50;
    if (demod8000_effective_preamble_contrast() != 150) {
        fprintf(stderr, "FAIL [preamble_fixed]: fixed mode must ignore stale offset\n");
        free(samples);
        return 1;
    }

    free(samples);
    printf("PASS [preamble_contrast_and_shedding]: fixed mode, boundaries (125/149/150/300), drop step-up, cap, cooldown recovery all passed\n");
    return 0;
}

// Both words come from --no-fix --raw --ifile testfiles/modes1.bin.
// Only the modulation and the explicitly injected errors are synthetic.
static int run_df17_header_cases(void)
{
    static const unsigned char clean[] = {
        0x8f,0x4d,0x20,0x23,0x58,0x7f,0x34,0x5e,0x35,0x83,0x7e,0x22,0x18,0xb2
    };
    static const unsigned char other[] = {
        0x8d,0x4d,0x20,0x23,0x99,0x10,0x94,0xad,0x48,0x7c,0x14,0xfc,0x9e,0x3d
    };
    enum scenario { REPAIR, UNKNOWN, DISABLED, NOCRC, EXTRA, TWO_DF, SHORT,
                    RELAXED, NATIVE_AP, CLEAN_PHASE, CONFLICT };
    int failures = 0;
    for (int bit = 0; bit < 5; bit++) {
        for (int scenario = REPAIR; scenario <= CONFLICT; scenario++) {
            unsigned char raw[14], adjacent[14];
            memcpy(raw, clean, sizeof(raw));
            raw[0] ^= 0x80 >> bit;
            int df = raw[0] >> 3;
            if (scenario == NATIVE_AP && df != 16 && df != 21) continue;
            if (scenario == SHORT && df != 1) continue;
            if (scenario == EXTRA) raw[13] ^= 1;
            if (scenario == TWO_DF) raw[0] ^= 0x80 >> ((bit + 1) % 5);

            uint16_t samples[8192] = {0};
            reset_demod_state(8192);
            Modes.net = Modes.net_verbatim = 1;
            Modes.nfix_crc = scenario != DISABLED;
            Modes.check_crc = scenario != NOCRC;
            Modes.fix_soft2 = 1;
            modesChecksumInit(Modes.nfix_crc);
            if (scenario != UNKNOWN) icaoFilterAdd(0x4d2023);
            if (scenario == NATIVE_AP) icaoFilterAdd(modesChecksum(raw, 112));
            icaoFilterExpire(); // move entries to inactive table to detect refreshes

            encode_modes_8msps(samples, 4097, raw, scenario == SHORT ? 56 : 112, 20000, 0);
            if (scenario == RELAXED) {
                Modes.preamble_single = 1;
                for (int k = 0; k < 4; k++) samples[4033 + 20 + k] = 20000;
            }
            if (scenario == CLEAN_PHASE || scenario == CONFLICT) {
                memcpy(adjacent, other, sizeof(adjacent));
                if (scenario == CONFLICT) adjacent[0] ^= 0x80 >> bit;
                encode_dual_phase_bits(samples, 4096, adjacent, 112, raw, 112);
            }

            struct mag_buf mag = {.data = samples, .length = 8192};
            demodulate8000(&mag);
            uint32_t active;
            icaoFilterGetStats(NULL, &active, NULL, NULL);
            int expected = scenario == REPAIR || scenario == NATIVE_AP || scenario == CLEAN_PHASE;
            const unsigned char *word = scenario == CLEAN_PHASE ? other : scenario == NATIVE_AP ? raw : clean;
            int bad = queued_mm_count != expected ||
                      Modes.stats_current.demod_accepted[0] != (unsigned)(expected && scenario != REPAIR) ||
                      Modes.stats_current.demod_accepted[1] != (unsigned)(scenario == REPAIR) ||
                      Modes.stats_current.demod_accepted[2] ||
                      (scenario != CLEAN_PHASE && active != 0);
            if (expected)
                bad |= last_queued_mm.msgtype != (word[0] >> 3) ||
                       last_queued_mm.correctedbits != (scenario == REPAIR) ||
                       memcmp(last_queued_mm.msg, word, sizeof(raw)) ||
                       memcmp(last_queued_mm.verbatim, scenario == CLEAN_PHASE ? other : raw, sizeof(raw));
            if (bad) {
                fprintf(stderr, "FAIL [DF17 header] bit=%d scenario=%d queued=%d DF=%d active=%u\n",
                        bit, scenario, queued_mm_count, last_queued_mm.msgtype, active);
                failures++;
            }
        }
    }
    if (!failures) puts("PASS [DF17 header] five bits, CRC, ICAO, AP and phase priority");
    return failures;
}

// Half-bit amplitudes form a chain: each comparison defines the sign
// for one outer phase, then the next comparison defines the other.
// Alternating zero-sum ripple spoils both adjacent native alignments.
static int run_outer_conflict(const unsigned char *payload)
{
    unsigned char left[14], right[14], changed[14];
    build_crc_msg(left, payload, 112);
    memcpy(changed, payload, 14);
    changed[6] ^= 1;
    build_crc_msg(right, changed, 112);
    uint16_t samples[965] = {0};
    reset_demod_state(965);
    Modes.phase_wide = 1;
    icaoFilterAdd(0x4840d6);
    encode_modes_8msps(samples, 64, left, 112, 60000, 0);
    int level = 10000;
    for (int half = 0; half <= 224; ++half) {
        int ripple = half % 2 ? 100 : -100;
        for (int i = 0; i < 4; ++i)
            samples[62 + 4 * half + i] = level + (i == 0 || i == 3 ? ripple : -ripple);
        if (half < 224) {
            unsigned char *word = half % 2 ? right : left;
            int bit = half / 2;
            level += (word[bit / 8] & (128 >> (bit % 8))) ? -1 : 1;
        }
    }
    struct mag_buf mag = { .data = samples, .length = 965 };
    demodulate8000(&mag);
    if (Modes.stats_current.wide_conflicts != 1 || Modes.stats_current.demod_accepted[0]) {
        fprintf(stderr, "FAIL [phase_weights] conflicting outer phases\n");
        return 1;
    }
    return 0;
}

// One scan position, with exactly the original look-ahead. A three-sample
// data skew leaves only the nearest outer phase within one sample of lock.
static int run_filter_grid(const unsigned char *payload)
{
    enum { CLEAN, ROUNDED, CENTER2, CENTER3, LEFT, RIGHT, UNKNOWN, DROPPED, NOCRC, DAMAGED, SHED };
    unsigned char msg[14];
    build_crc_msg(msg, payload, 112);
    for (int extra = 0; extra <= 2; ++extra) {
        for (int wide = 0; wide <= 1; ++wide) {
            for (int test = CLEAN; test <= SHED; ++test) {
                uint16_t samples[965] = {0};
                reset_demod_state(965);
                Modes.net = Modes.net_verbatim = 1;
                Modes.filter_extra = extra;
                Modes.phase_wide = wide;
                Modes.check_crc = test != NOCRC;
                if (test == SHED) Modes.preamble_contrast_offset = 10;
                if (test != UNKNOWN) icaoFilterAdd(0x4840d6);
                Modes.trailing_samples = wide ? 964 : 0;
                struct mag_buf mag = { .data = samples, .length = 965 - Modes.trailing_samples,
                                       .dropped = test == DROPPED };
                encode_modes_8msps(samples, 64, msg, 112, 65535, 0);
                if (test == ROUNDED) {
                    // Weak rounded pulses above a nonzero DC floor.
                    for (int i = 64; i < 960; ++i)
                        samples[i] = 9000 + (samples[i] ? ((i % 4 == 1 || i % 4 == 2) ? 70 : 20) : 0);
                } else if (test == CENTER2 || test == CENTER3) {
                    // Bit 38 is zero. At phase 0 the two margins are
                    // 1-w and 4-2w (w = 1+extra). A tie slices as one.
                    static const int shape[2][10] = {
                        {0, 3,-2, 3,-4, 2, 0, 2,-4, 0},
                        {0, 4, 0, 2,-1, 2, 2, 2,-3, 0}
                    };
                    for (int i = 0; i < 10; ++i)
                        samples[64 + 38 * 8 - 1 + i] = 9000 + shape[test - CENTER2][i];
                } else if (test >= LEFT) {
                    int shift = test == LEFT ? -3 : 3;
                    if (test == DAMAGED)
                        set_bit_8msps(samples, 64, 38, !((msg[4] >> 1) & 1), 65535, 0);
                    memmove(samples + 64 + shift, samples + 64, 896 * sizeof(*samples));
                    memset(samples + (shift < 0 ? 957 : 64), 0, 3 * sizeof(*samples));
                }
                demodulate8000(&mag);
                int outer = wide && (test == LEFT || test == RIGHT);
                int expected = test <= ROUNDED || outer || (test == CENTER2 && extra >= 1) ||
                               (test == CENTER3 && extra == 2);
                int trials = wide && test >= CENTER2 && !expected && test != DROPPED && test != NOCRC && test != SHED;
                if (queued_mm_count != expected || Modes.stats_current.df17_8m[0] != (unsigned)expected ||
                    Modes.stats_current.wide_trials != 2u * (trials || outer) ||
                    Modes.stats_current.wide_accepted != (unsigned)outer ||
                    (expected && (memcmp(last_queued_mm.msg, msg, sizeof(msg)) ||
                                  last_queued_mm.timestampMsg != (unsigned)(test == RIGHT ? 3 : 0)))) {
                    fprintf(stderr, "FAIL [phase_weights] extra=%d wide=%d test=%d queued=%d trials=%u ok=%u\n",
                            extra, wide, test, queued_mm_count, Modes.stats_current.wide_trials,
                            Modes.stats_current.wide_accepted);
                    return 1;
                }
            }
        }
    }
    puts("PASS [phase_weights] weights, phase limits, CRC, known address, load shedding");
    return 0;
}

// The CRC helper stops at the first matching pair. Verify uniqueness
// over the entire search domain, including the 24 parity bits.
static int compare_syndromes(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

static int run_soft_pair_uniqueness(void)
{
    uint32_t syndromes[107 * 106 / 2];
    unsigned char word[14] = {0};
    int count = 0;
    for (int i = 5; i < 112; i++) {
        word[i/8] ^= 128 >> (i%8);
        for (int j = i + 1; j < 112; j++) {
            word[j/8] ^= 128 >> (j%8);
            syndromes[count++] = modesChecksum(word, 112);
            word[j/8] ^= 128 >> (j%8);
        }
        word[i/8] ^= 128 >> (i%8);
    }
    qsort(syndromes, count, sizeof(*syndromes), compare_syndromes);
    for (int i = 0; i < count; i++) {
        if (!syndromes[i] || (i && syndromes[i] == syndromes[i-1])) {
            fprintf(stderr, "FAIL [soft2_overlap] ambiguous CRC pair\n");
            return 1;
        }
    }
    puts("PASS [soft2_overlap] 5671 distinct nonzero pair syndromes");
    return 0;
}

// One preamble, exactly the minimum scan buffer. Samples 1 and 5
// remain in the same halves for all native phases. Sample 3 changes
// sides at -1, allowing two independent CRC-valid targets.
static int run_soft_overlap(const unsigned char *payload)
{
    enum scenario { CONTROL, FIVE, STRONG, NORMAL_LOW, ADDRESS, UNKNOWN, DROPPED, SHED, RELAXED, THIRD, HEADER,
                    NOFIX, NOSOFT, NOCRC, CONFLICT, TOO_STRONG, INVALID_LIMIT };
    unsigned char word[14], other[14], changed[14];
    reset_demod_state(965);
    build_crc_msg(word, payload, 112);
    memcpy(changed, payload, 14);
    changed[6] ^= 1;
    build_crc_msg(other, changed, 112);
    for (int scenario = CONTROL; scenario <= INVALID_LIMIT; scenario++) {
        for (int shape = 0; shape <= 2; shape++) {
            for (int limit = 4; limit <= 6; limit++) {
                uint16_t samples[965] = {0};
                reset_demod_state(965);
                Modes.net = Modes.net_verbatim = 1;
                Modes.phase_wide = Modes.preamble_single = 1;
                Modes.nfix_crc = scenario != NOFIX;
                Modes.fix_soft2 = scenario != NOSOFT;
                Modes.check_crc = scenario != NOCRC;
                Modes.soft2_shape = shape;
                Modes.soft2_candidates = scenario == INVALID_LIMIT ? 7 : limit;
                if (scenario == SHED) Modes.preamble_contrast_offset = 10;
                if (scenario != UNKNOWN) icaoFilterAdd(0x4840d6);
                encode_modes_8msps(samples, 64, word, 112, 60000, 0);
                if (scenario == RELAXED)
                    for (int i = 20; i < 24; i++) samples[i] = 60000;
                for (int k = 0; k < 112; k++) {
                    int mask = 128 >> (k % 8);
                    int wrong = k == (scenario == ADDRESS ? 12 : 38) || k == 74 || (scenario == THIRD && k == 85) ||
                                (scenario == HEADER && k == 4);
                    int sign = ((!!(word[k/8] & mask)) ^ wrong) ? 1 : -1;
                    int strong = scenario == STRONG || scenario == NORMAL_LOW || scenario == ADDRESS;
                    int decoy = !strong && k >= 50 && k <= (scenario == FIVE ? 52 : 53);
                    int delta = decoy ? 400 : wrong && scenario != TOO_STRONG ? (strong ? 9000 : 1000) : 24000;
                    uint16_t *p = samples + 64 + k * 8;
                    for (int i = 0; i < 8; i++) p[i] = 10000;
                    if (scenario == CONFLICT && ((other[k/8] ^ word[k/8]) & mask)) {
                        p[3] = 10000 + sign * 8000;
                    } else {
                        p[sign > 0 ? 1 : 5] += delta;
                    }
                    if (wrong && scenario != NORMAL_LOW) {
                        p[1] += 20000;
                        p[5] += 20000;
                    }
                }
                struct mag_buf mag = {.data = samples, .length = 965, .dropped = scenario == DROPPED};
                demodulate8000(&mag);
                int expect = (scenario == CONTROL && (shape || limit == 6)) ||
                             (scenario == FIVE && (shape || limit >= 5)) ||
                             (scenario == STRONG && shape == 2);
                if (Modes.stats_current.demod_accepted[2] != (unsigned)expect ||
                    (scenario != NOCRC && queued_mm_count != expect) ||
                    (expect && (memcmp(last_queued_mm.msg, word, 14) ||
                                last_queued_mm.correctedbits != 2 ||
                                !memcmp(last_queued_mm.verbatim, word, 14)))) {
                    fprintf(stderr, "FAIL [soft2_overlap] scenario=%d shape=%d limit=%d queued=%d repaired=%u\n",
                            scenario, shape, limit, queued_mm_count, Modes.stats_current.demod_accepted[2]);
                    return 1;
                }
            }
        }
    }
    puts("PASS [soft2_overlap] low-half interference, bounds, duplicate phases, conflicts and guards");
    return 0;
}

static int run_syndrome_lookup_tests(void)
{
    reset_demod_state(1024);
    Modes.nfix_crc = 1;
    modesChecksumInit(Modes.nfix_crc);

    if (modesChecksumLookup1_112(0) != -1) {
        fprintf(stderr, "FAIL [M2_lookup]: zero syndrome matched in lookup1\n");
        return 1;
    }
    int b0 = -1, b1 = -1;
    if (modesChecksumLookup2_112(0, &b0, &b1) != 0) {
        fprintf(stderr, "FAIL [M2_lookup]: zero syndrome matched in lookup2\n");
        return 1;
    }

    unsigned char word[MODES_LONG_MSG_BYTES];
    // Verify header bits 0..4 are excluded from [5..111] lookup1 table.
    for (int i = 0; i < 5; ++i) {
        memset(word, 0, sizeof(word));
        word[i >> 3] ^= (unsigned char)(128u >> (i & 7));
        uint32_t syn = modesChecksum(word, MODES_LONG_MSG_BITS);
        if (modesChecksumLookup1_112(syn) != -1) {
            fprintf(stderr, "FAIL [M2_lookup]: header bit %d unexpectedly in lookup1\n", i);
            return 1;
        }
    }

    // Verify all 107 1-bit syndromes in [5..111] resolve identically and never collide with lookup2.
    for (int i = 5; i < MODES_LONG_MSG_BITS; ++i) {
        memset(word, 0, sizeof(word));
        word[i >> 3] ^= (unsigned char)(128u >> (i & 7));
        uint32_t syn = modesChecksum(word, MODES_LONG_MSG_BITS);
        if (modesChecksumLookup1_112(syn) != i) {
            fprintf(stderr, "FAIL [M2_lookup]: lookup1 mismatch for bit %d (got %d)\n",
                    i, modesChecksumLookup1_112(syn));
            return 1;
        }
        if (modesChecksumLookup2_112(syn, &b0, &b1) != 0) {
            fprintf(stderr, "FAIL [M2_lookup]: 1-bit syndrome %d collided with lookup2 (%d,%d)\n",
                    i, b0, b1);
            return 1;
        }
    }

    // Exhaustively verify all 5,671 2-bit syndromes in [5..111] match modesChecksumSoftDiagnose2.
    for (int i = 5; i < MODES_LONG_MSG_BITS; ++i) {
        memset(word, 0, sizeof(word));
        word[i >> 3] ^= (unsigned char)(128u >> (i & 7));
        for (int j = i + 1; j < MODES_LONG_MSG_BITS; ++j) {
            word[j >> 3] ^= (unsigned char)(128u >> (j & 7));
            uint32_t syn = modesChecksum(word, MODES_LONG_MSG_BITS);
            b0 = b1 = -1;
            if (!modesChecksumLookup2_112(syn, &b0, &b1) || b0 != i || b1 != j) {
                fprintf(stderr, "FAIL [M2_lookup]: lookup2 mismatch for (%d,%d) -> (%d,%d)\n",
                        i, j, b0, b1);
                return 1;
            }
            int pair[2] = { i, j };
            struct errorinfo ei;
            if (!modesChecksumSoftDiagnose2(syn, MODES_LONG_MSG_BITS, pair, 2, &ei) ||
                ei.bit[0] != i || ei.bit[1] != j) {
                fprintf(stderr, "FAIL [M2_lookup]: SoftDiagnose2 mismatch for (%d,%d)\n", i, j);
                return 1;
            }
            word[j >> 3] ^= (unsigned char)(128u >> (j & 7));
        }
    }

    puts("PASS [M2_lookup]: 107 single-bit and 5671 pair syndromes verified O(1) vs SoftDiagnose2");
    return 0;
}

static int run_phys6_recovery_and_guards(const unsigned char *payload)
{
    const int buf_samples = 4096;
    const int trailing = 1088;
    unsigned char word[MODES_LONG_MSG_BYTES];
    build_crc_msg(word, payload, MODES_LONG_MSG_BITS);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // 1. 3-bit single-sample impulse spikes -> recovered by phys6 (drop_max), missed by overlap5.
    for (int use_phys6 = 0; use_phys6 <= 1; ++use_phys6) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
        Modes.fix_soft2 = 1;
        Modes.soft2_shape = use_phys6 ? 3 : 2;
        Modes.soft2_candidates = use_phys6 ? 6 : 5;
        Modes.net = Modes.net_verbatim = 1;
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);

        for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
        encode_modes_8msps(samples, 1024, word, MODES_LONG_MSG_BITS, 12000, 2000);
        static const int spike_bits[3] = { 35, 58, 95 };
        for (int s = 0; s < 3; ++s) {
            int b = spike_bits[s];
            int val = (word[b >> 3] >> (7 - (b & 7))) & 1;
            int low_off = val ? 5 : 1; // put a single giant spike in the low half
            samples[1024 + b * 8 + low_off] = 60000;
        }

        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples };
        demodulate8000(&mag);
        int exp = use_phys6 ? 1 : 0;
        if (queued_mm_count != exp ||
            (exp && memcmp(last_queued_mm.msg, word, MODES_LONG_MSG_BYTES) != 0)) {
            fprintf(stderr, "FAIL [phys6_spike] use_phys6=%d queued=%d\n", use_phys6, queued_mm_count);
            free(samples);
            return 1;
        }
    }

    // 2. Strong dual-high FRUIT collision affecting payload bit 38 and parity bit 96 (|A-B| > D/2).
    //    Use interior samples p[1..2]/p[5..6] so all 3 native phases see identical margins.
    //    Recovered by phys6; missed by overlap5 (which restricts overlap to ME 32..87 and c <= D/2).
    for (int use_phys6 = 0; use_phys6 <= 1; ++use_phys6) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
        modesChecksumInit(Modes.nfix_crc);
        Modes.fix_soft2 = 1;
        Modes.soft2_shape = use_phys6 ? 3 : 2;
        Modes.soft2_candidates = use_phys6 ? 6 : 5;
        Modes.net = Modes.net_verbatim = 1;
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);

        for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
        encode_modes_8msps(samples, 1024, word, MODES_LONG_MSG_BITS, 12000, 2000);
        for (int k = 0; k < MODES_LONG_MSG_BITS; ++k) {
            int val = (word[k >> 3] >> (7 - (k & 7))) & 1;
            uint16_t *bp = samples + 1024 + k * 8;
            for (int i = 0; i < 8; ++i) bp[i] = 2000;
            if (k == 38 || k == 96) {
                int flipped = !val;
                bp[flipped ? 1 : 5] = bp[flipped ? 2 : 6] = 20000;
                bp[flipped ? 5 : 1] = bp[flipped ? 6 : 2] = 14000;
            } else {
                bp[val ? 1 : 5] = bp[val ? 2 : 6] = 12000;
            }
        }

        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples };
        demodulate8000(&mag);
        int exp = use_phys6 ? 1 : 0;
        if (queued_mm_count != exp ||
            Modes.stats_current.demod_accepted[2] != (unsigned)exp ||
            (exp && memcmp(last_queued_mm.msg, word, MODES_LONG_MSG_BYTES) != 0)) {
            fprintf(stderr, "FAIL [phys6_parity_collision] use_phys6=%d queued=%d acc2=%u\n",
                    use_phys6, queued_mm_count, Modes.stats_current.demod_accepted[2]);
            free(samples);
            return 1;
        }
    }

    // 3. Guarded header+1 (DF bit 0 + weak body bit 42): recovered by phys6, missed by overlap5.
    //    Use interior samples p[1..2]/p[5..6] so all 3 native phases see both flipped bits.
    for (int use_phys6 = 0; use_phys6 <= 1; ++use_phys6) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
        modesChecksumInit(Modes.nfix_crc);
        Modes.fix_soft2 = 1;
        Modes.soft2_shape = use_phys6 ? 3 : 2;
        Modes.soft2_candidates = use_phys6 ? 6 : 5;
        Modes.net = Modes.net_verbatim = 1;
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);

        for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
        encode_modes_8msps(samples, 1024, word, MODES_LONG_MSG_BITS, 12000, 2000);
        for (int k = 0; k < MODES_LONG_MSG_BITS; ++k) {
            int val = (word[k >> 3] >> (7 - (k & 7))) & 1;
            uint16_t *bp = samples + 1024 + k * 8;
            for (int i = 0; i < 8; ++i) bp[i] = 2000;
            if (k == 0 || k == 42) {
                int flipped = !val;
                bp[flipped ? 1 : 5] = bp[flipped ? 2 : 6] = 2400;
            } else {
                bp[val ? 1 : 5] = bp[val ? 2 : 6] = 12000;
            }
        }

        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples };
        demodulate8000(&mag);
        int exp = use_phys6 ? 1 : 0;
        if (queued_mm_count != exp ||
            Modes.stats_current.demod_accepted[2] != (unsigned)exp ||
            (exp && memcmp(last_queued_mm.msg, word, MODES_LONG_MSG_BYTES) != 0)) {
            fprintf(stderr, "FAIL [phys6_header_plus1] use_phys6=%d queued=%d acc2=%u\n",
                    use_phys6, queued_mm_count, Modes.stats_current.demod_accepted[2]);
            free(samples);
            return 1;
        }
    }

    // 4. Guards on phys6: nofix, nosoft, unknown ICAO, dropped, shedding, relaxed, clear-2bit, bad-TC.
    enum { G_NOFIX, G_NOSOFT, G_UNKNOWN, G_DROPPED, G_SHED, G_RELAXED, G_CLEAR, G_BADTC };
    for (int g = G_NOFIX; g <= G_BADTC; ++g) {
        unsigned char gword[MODES_LONG_MSG_BYTES];
        unsigned char gpay[MODES_LONG_MSG_BYTES];
        memcpy(gpay, payload, sizeof(gpay));
        if (g == G_BADTC) gpay[4] = (25u << 3); // Reserved DO-260B TC=25
        build_crc_msg(gword, gpay, MODES_LONG_MSG_BITS);

        reset_demod_state(buf_samples);
        Modes.nfix_crc = (g != G_NOFIX);
        Modes.fix_soft2 = (g != G_NOSOFT);
        Modes.soft2_shape = 3;
        Modes.soft2_candidates = 6;
        Modes.preamble_single = (g == G_RELAXED);
        if (g == G_SHED) Modes.preamble_contrast_offset = 10;
        Modes.net = Modes.net_verbatim = 1;
        Modes.trailing_samples = (unsigned)trailing;
        modesChecksumInit(Modes.nfix_crc);
        if (g != G_UNKNOWN) icaoFilterAdd(0x4840D6);

        for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
        encode_modes_8msps(samples, 1024, gword, MODES_LONG_MSG_BITS, 12000, 2000);
        if (g == G_RELAXED) {
            for (int i = 20; i < 24; ++i) samples[1024 - 64 + i] = 12000;
        }
        int hi_bad = (g == G_CLEAR) ? 9000 : 2400;
        for (int k = 0; k < MODES_LONG_MSG_BITS; ++k) {
            int val = (gword[k >> 3] >> (7 - (k & 7))) & 1;
            uint16_t *bp = samples + 1024 + k * 8;
            for (int i = 0; i < 8; ++i) bp[i] = 2000;
            if (k == 38 || k == 74) {
                int flipped = !val;
                bp[flipped ? 1 : 5] = bp[flipped ? 2 : 6] = (uint16_t)hi_bad;
            } else {
                bp[val ? 1 : 5] = bp[val ? 2 : 6] = 12000;
            }
        }

        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples,
                               .dropped = (g == G_DROPPED) ? 1u : 0u };
        demodulate8000(&mag);
        if (queued_mm_count != 0 || (g == G_UNKNOWN && icaoFilterTest(0x4840D6) != 0)) {
            fprintf(stderr, "FAIL [phys6_guards] guard=%d queued=%d icao=%d\n",
                    g, queued_mm_count, icaoFilterTest(0x4840D6));
            free(samples);
            return 1;
        }
    }

    free(samples);
    puts("PASS [phys6]: spike drop_max, parity collision, header+1, and all 8 safety guards");
    return 0;
}

static int run_soft1_guard_cases(const unsigned char *payload)
{
    const int buf_samples = 4096;
    const int trailing = 1088;
    unsigned char word[MODES_LONG_MSG_BYTES];
    build_crc_msg(word, payload, MODES_LONG_MSG_BITS);

    uint16_t *samples = calloc((size_t)(buf_samples + trailing), sizeof(uint16_t));
    if (!samples) return 1;

    // 1. High-confidence 1-bit flip (u=1000 > 650): accepted by default (soft1_guard=0), rejected when soft1_guard=1.
    for (int guard = 0; guard <= 1; ++guard) {
        reset_demod_state(buf_samples);
        Modes.nfix_crc = 1;
        modesChecksumInit(Modes.nfix_crc);
        Modes.soft1_guard = guard;
        Modes.net = Modes.net_verbatim = 1;
        Modes.trailing_samples = (unsigned)trailing;
        icaoFilterAdd(0x4840D6);

        for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
        encode_modes_8msps(samples, 1024, word, MODES_LONG_MSG_BITS, 12000, 2000);
        int b = 45;
        int val = (word[b >> 3] >> (7 - (b & 7))) & 1;
        set_bit_8msps(samples, 1024, b, !val, 12000, 2000);

        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples };
        demodulate8000(&mag);
        int exp = guard ? 0 : 1;
        if (queued_mm_count != exp || Modes.stats_current.demod_accepted[1] != (unsigned)exp) {
            fprintf(stderr, "FAIL [soft1_guard_strong] guard=%d queued=%d acc1=%u\n",
                    guard, queued_mm_count, Modes.stats_current.demod_accepted[1]);
            free(samples);
            return 1;
        }
    }

    // 2. Weak 1-bit flip (u=200 <= 650) with soft1_guard=1: accepted cleanly.
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    modesChecksumInit(Modes.nfix_crc);
    Modes.soft1_guard = 1;
    Modes.net = Modes.net_verbatim = 1;
    Modes.trailing_samples = (unsigned)trailing;
    icaoFilterAdd(0x4840D6);
    for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
    encode_modes_8msps(samples, 1024, word, MODES_LONG_MSG_BITS, 12000, 2000);
    {
        int b = 45;
        int val = (word[b >> 3] >> (7 - (b & 7))) & 1;
        set_bit_8msps(samples, 1024, b, !val, 4000, 2000);
    }
    {
        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples };
        demodulate8000(&mag);
        if (queued_mm_count != 1 || Modes.stats_current.demod_accepted[1] != 1 ||
            memcmp(last_queued_mm.msg, word, MODES_LONG_MSG_BYTES) != 0) {
            fprintf(stderr, "FAIL [soft1_guard_weak] queued=%d acc1=%u\n",
                    queued_mm_count, Modes.stats_current.demod_accepted[1]);
            free(samples);
            return 1;
        }
    }

    // 3. Single-sample impulse spike 1-bit flip (strong total margin, drop_max sign reversal -> u=35 <= 650): accepted.
    reset_demod_state(buf_samples);
    Modes.nfix_crc = 1;
    modesChecksumInit(Modes.nfix_crc);
    Modes.soft1_guard = 1;
    Modes.net = Modes.net_verbatim = 1;
    Modes.trailing_samples = (unsigned)trailing;
    icaoFilterAdd(0x4840D6);
    for (int i = 0; i < buf_samples + trailing; ++i) samples[i] = 2000;
    encode_modes_8msps(samples, 1024, word, MODES_LONG_MSG_BITS, 12000, 2000);
    {
        int b = 45;
        int val = (word[b >> 3] >> (7 - (b & 7))) & 1;
        int low_off = val ? 5 : 1;
        samples[1024 + b * 8 + low_off] = 60000;
    }
    {
        struct mag_buf mag = { .data = samples, .length = (unsigned)buf_samples };
        demodulate8000(&mag);
        if (queued_mm_count != 1 || Modes.stats_current.demod_accepted[1] != 1 ||
            memcmp(last_queued_mm.msg, word, MODES_LONG_MSG_BYTES) != 0) {
            fprintf(stderr, "FAIL [soft1_guard_spike] queued=%d acc1=%u\n",
                    queued_mm_count, Modes.stats_current.demod_accepted[1]);
            free(samples);
            return 1;
        }
    }

    free(samples);
    puts("PASS [soft1_guard]: default off, rejects strong 1-bit flip, accepts weak and impulse-spiked bits");
    return 0;
}

static void encode_sc16_df17_8msps(int16_t *iq, int msg_start, const unsigned char *msg,
                                   int16_t hi_i, int16_t lo_i, int16_t dc_i, int16_t dc_q) {
    int pre = msg_start - 64;
    static const int pulses[4] = { 0, 8, 28, 36 };
    for (int p = 0; p < 4; ++p) {
        for (int s = 0; s < 4; ++s) {
            iq[2 * (pre + pulses[p] + s)]     = (int16_t)(dc_i + hi_i);
            iq[2 * (pre + pulses[p] + s) + 1] = dc_q;
        }
    }
    for (int bit = 0; bit < MODES_LONG_MSG_BITS; ++bit) {
        int val = (msg[bit / 8] >> (7 - (bit % 8))) & 1;
        int16_t first = val ? hi_i : lo_i;
        int16_t second = val ? lo_i : hi_i;
        int base = msg_start + bit * D8M_NUM_PHASES;
        for (int s = 0; s < 4; ++s) {
            iq[2 * (base + s)]         = (int16_t)(dc_i + first);
            iq[2 * (base + s) + 1]     = dc_q;
            iq[2 * (base + 4 + s)]     = (int16_t)(dc_i + second);
            iq[2 * (base + 4 + s) + 1] = dc_q;
        }
    }
}

static int run_weak_detect_p5_tests(const unsigned char *df17_payload) {
    // 1. Converter activation guard & exact chunk-boundary filter continuity.
    reset_demod_state(16384);
    Modes.weak_detect = 1;

    unsigned char msg[MODES_LONG_MSG_BYTES];
    memcpy(msg, df17_payload, MODES_LONG_MSG_BYTES);
    uint32_t crc = modesChecksum(msg, MODES_LONG_MSG_BITS);
    msg[11] ^= (unsigned char)((crc >> 16) & 0xff);
    msg[12] ^= (unsigned char)((crc >> 8) & 0xff);
    msg[13] ^= (unsigned char)(crc & 0xff);
    struct converter_state *st_guard = NULL;
    iq_convert_fn fn_2m = init_converter(INPUT_SC16, 2000000.0, 0, 0, &st_guard);
    if (!fn_2m || Modes.iq_bandmatch_active != 0) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: 2 MHz mode must not activate iq_bandmatch\n");
        cleanup_converter(st_guard);
        return 1;
    }
    cleanup_converter(st_guard);

    iq_convert_fn fn_dc = init_converter(INPUT_SC16, 8000000.0, 1, 0, &st_guard);
    if (!fn_dc || Modes.iq_bandmatch_active != 0) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: --dcfilter must not activate iq_bandmatch\n");
        cleanup_converter(st_guard);
        return 1;
    }
    cleanup_converter(st_guard);

    const unsigned n_cont = 16384;
    int16_t *iq = calloc((size_t)n_cont * 2u, sizeof(int16_t));
    uint16_t *mag_one = calloc(n_cont, sizeof(uint16_t));
    uint16_t *mag_split = calloc(n_cont, sizeof(uint16_t));
    if (!iq || !mag_one || !mag_split) {
        free(iq); free(mag_one); free(mag_split);
        return 1;
    }

    uint32_t rng = 0x12345678u;
    for (unsigned i = 0; i < n_cont; ++i) {
        rng = rng * 1664525u + 1013904223u;
        int16_t ni = (int16_t)(((int)(rng >> 16) % 241) - 120);
        rng = rng * 1664525u + 1013904223u;
        int16_t nq = (int16_t)(((int)(rng >> 16) % 241) - 120);
        iq[2 * i]     = (int16_t)(3200 + ni);
        iq[2 * i + 1] = (int16_t)(-2100 + nq);
    }
    encode_sc16_df17_8msps(iq, 4096, msg, 1400, 0, 3200, -2100);

    struct converter_state *st1 = NULL, *st2 = NULL;
    iq_convert_fn fn1 = init_converter(INPUT_SC16, 8000000.0, 0, 1, &st1);
    iq_convert_fn fn2 = init_converter(INPUT_SC16, 8000000.0, 0, 1, &st2);
    if (!fn1 || !fn2 || Modes.iq_bandmatch_active != 1) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: 8 MHz SC16 did not activate iq_bandmatch\n");
        cleanup_converter(st1); cleanup_converter(st2);
        free(iq); free(mag_one); free(mag_split);
        return 1;
    }

    double p1 = 0.0, p2_sum = 0.0;
    fn1(iq, mag_one, n_cont, st1, &p1);
    static const unsigned chunks[] = { 1024, 1537, 2111, 3001, 4096, 4615 };
    unsigned off = 0;
    for (unsigned c = 0; c < sizeof(chunks) / sizeof(chunks[0]); ++c) {
        double pc = 0.0;
        fn2(iq + 2u * off, mag_split + off, chunks[c], st2, &pc);
        p2_sum += pc;
        off += chunks[c];
    }
    cleanup_converter(st1);
    cleanup_converter(st2);
    if (off != n_cont || memcmp(mag_one, mag_split, n_cont * sizeof(uint16_t)) != 0 ||
        fabs(p1 - p2_sum) > 1e-6) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: I/Q filter continuity mismatch across chunk boundaries\n");
        free(iq); free(mag_one); free(mag_split);
        return 1;
    }

    // 2. DC immunity + exact 0-tick FIR group-delay timestamp alignment (pre-CRC --no-fix).
    Modes.net = 1;
    Modes.net_verbatim = 1;
    struct mag_buf mag;
    memset(&mag, 0, sizeof(mag));
    mag.data = mag_one;
    mag.length = n_cont;
    mag.sampleTimestamp = 12000;
    demodulate8000(&mag);
    uint64_t expected_ts = 12000 + (uint64_t)(4096 - 64) * 12 / 8;
    if (queued_mm_count != 1 || last_queued_mm.addr != 0x4840D6 ||
        last_queued_mm.correctedbits != 0 || last_queued_mm.timestampMsg != expected_ts) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: DC-biased DF17 count=%d addr=%06x fix=%d ts=%llu exp=%llu\n",
                queued_mm_count, last_queued_mm.addr, last_queued_mm.correctedbits,
                (unsigned long long)last_queued_mm.timestampMsg, (unsigned long long)expected_ts);
        free(iq); free(mag_one); free(mag_split);
        return 1;
    }
    free(iq); free(mag_one); free(mag_split);

    // 3. Cross-buffer scan boundary (mlen-2, mlen-1, mlen) + 0 duplicates + contrast shedding after drop.
    const unsigned b_len = 8192;
    const unsigned tr = 1088;
    const unsigned n_tot = b_len * 3 + tr;
    int16_t *iq_b = calloc((size_t)n_tot * 2u, sizeof(int16_t));
    uint16_t *mag_all = calloc(n_tot, sizeof(uint16_t));
    uint16_t *buf_win = calloc(b_len + tr, sizeof(uint16_t));
    if (!iq_b || !mag_all || !buf_win) {
        free(iq_b); free(mag_all); free(buf_win);
        return 1;
    }
    // Place frames directly on scan boundary of buffer 0->1 (pre at b_len-1-tr) and 1->2 (pre at 2*b_len-tr).
    // Remember buffer k's data[0..tr-1] is previous tail, so input index pos lands at j = pos + tr - k*b_len.
    int b_pre0 = (int)b_len - 1 - (int)tr;       // j = b_len - 1 in buffer 0
    int b_pre1 = 2 * (int)b_len - (int)tr;       // j = b_len in buffer 1 == j = 0 in buffer 2
    encode_sc16_df17_8msps(iq_b, b_pre0 + 64, msg, 9000, 0, 500, -500);
    encode_sc16_df17_8msps(iq_b, b_pre1 + 64, msg, 9000, 0, 500, -500);

    reset_demod_state((int)b_len);
    Modes.weak_detect = 1;
    Modes.trailing_samples = tr;
    Modes.nfix_crc = 1;
    Modes.net = 1;
    Modes.net_verbatim = 1;
    struct converter_state *st_b = NULL;
    iq_convert_fn fn_b = init_converter(INPUT_SC16, 8000000.0, 0, 0, &st_b);
    fn_b(iq_b, mag_all, n_tot, st_b, NULL);
    cleanup_converter(st_b);

    for (unsigned blk = 0; blk < 3; ++blk) {
        memset(buf_win, 0, (b_len + tr) * sizeof(uint16_t));
        if (blk == 0) {
            memcpy(buf_win + tr, mag_all, b_len * sizeof(uint16_t));
        } else {
            memcpy(buf_win, mag_all + blk * b_len - tr, (b_len + tr) * sizeof(uint16_t));
        }
        struct mag_buf mb;
        memset(&mb, 0, sizeof(mb));
        mb.data = buf_win;
        mb.length = b_len;
        mb.sampleTimestamp = (uint64_t)blk * b_len * 12 / 8;
        demodulate8000(&mb);
    }
    uint64_t exp0 = (uint64_t)(b_pre0 + (int)tr) * 12 / 8;
    uint64_t exp1 = (uint64_t)(b_pre1 + (int)tr) * 12 / 8;
    if (queued_mm_count != 2 || queued_mms[0].timestampMsg != exp0 || queued_mms[1].timestampMsg != exp1) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: boundary count=%d ts0=%llu(exp %llu) ts1=%llu(exp %llu)\n",
                queued_mm_count,
                (unsigned long long)queued_mms[0].timestampMsg, (unsigned long long)exp0,
                (unsigned long long)queued_mms[1].timestampMsg, (unsigned long long)exp1);
        free(iq_b); free(mag_all); free(buf_win);
        return 1;
    }

    // Verify adaptive load shedding remains active under p5_iq_hybrid.
    {
        struct mag_buf drop_mb;
        memset(&drop_mb, 0, sizeof(drop_mb));
        drop_mb.data = buf_win;
        drop_mb.length = b_len;
        drop_mb.dropped = 512;
        drop_mb.sampleTimestamp = (uint64_t)(3 * b_len + 512) * 12 / 8;
        demodulate8000(&drop_mb);
        if (demod8000_effective_preamble_contrast() <= D8M_PREAMBLE_CONTRAST_DEFAULT) {
            fprintf(stderr, "FAIL [p5_iq_hybrid]: load shedding did not raise threshold on dropped > 0\n");
            free(iq_b); free(mag_all); free(buf_win);
            return 1;
        }
    }
    free(iq_b); free(mag_all); free(buf_win);

    // 4. 2-bit recovery (overlap6) & DF17 header repair under p5_iq_hybrid.
    reset_demod_state(16384);
    Modes.weak_detect = 1;
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.soft2_shape = 2;      // overlap
    Modes.soft2_candidates = 6; // overlap6
    Modes.trailing_samples = 1088;
    modesChecksumInit(1);
    icaoFilterAdd(0x4840D6);

    uint16_t *ov_mag = calloc(16384 + 1088, sizeof(uint16_t));
    if (!ov_mag) return 1;
    for (int i = 0; i < 16384 + 1088; ++i) ov_mag[i] = 5000;
    // Frame A at 2048: 2-bit corrupted DF17 with dual-high overlap on bits 38 and 74 (overlap6).
    encode_modes_8msps(ov_mag, 2048, msg, MODES_LONG_MSG_BITS, 16000, 5000);
    for (int k = 0; k < 2; ++k) {
        int b = (k == 0) ? 38 : 74;
        int val = ((msg[b / 8] >> (7 - (b % 8))) & 1) ^ 1;
        int base = 2048 + b * 8;
        for (int s = 0; s < 4; ++s) {
            ov_mag[base + s]     = val ? 19500 : 14500;
            ov_mag[base + 4 + s] = val ? 14500 : 19500;
        }
    }
    // Frame B at 6144: 1-bit DF header flip.
    unsigned char hdr_bad[MODES_LONG_MSG_BYTES];
    memcpy(hdr_bad, msg, MODES_LONG_MSG_BYTES);
    hdr_bad[0] ^= 0x80; // DF17 -> DF1
    encode_modes_8msps(ov_mag, 6144, hdr_bad, MODES_LONG_MSG_BITS, 16000, 5000);

    struct mag_buf ov_mb;
    memset(&ov_mb, 0, sizeof(ov_mb));
    ov_mb.data = ov_mag;
    ov_mb.length = 16384;
    ov_mb.sampleTimestamp = 50000;
    demodulate8000(&ov_mb);
    free(ov_mag);
    if (Modes.stats_current.demod_accepted[2] != 1 || Modes.stats_current.demod_accepted[1] != 1) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: repair check acc1=%u acc2=%u\n",
                Modes.stats_current.demod_accepted[1], Modes.stats_current.demod_accepted[2]);
        return 1;
    }

    // 5. Prolonged complex SC16 noise: 0 false positives under p5_iq_hybrid + overlap6.
    const unsigned n_noise = 500000;
    int16_t *iq_n = malloc((size_t)n_noise * 2u * sizeof(int16_t));
    uint16_t *mag_n = calloc(n_noise + 1088, sizeof(uint16_t));
    if (!iq_n || !mag_n) {
        free(iq_n); free(mag_n);
        return 1;
    }
    rng = 0xCAFEBABEu;
    for (unsigned i = 0; i < n_noise; ++i) {
        rng = rng * 1664525u + 1013904223u;
        iq_n[2 * i]     = (int16_t)(((int)(rng >> 16) % 1201) - 600);
        rng = rng * 1664525u + 1013904223u;
        iq_n[2 * i + 1] = (int16_t)(((int)(rng >> 16) % 1201) - 600);
    }
    reset_demod_state((int)n_noise);
    Modes.weak_detect = 1;
    Modes.nfix_crc = 1;
    Modes.fix_soft2 = 1;
    Modes.soft2_shape = 2;
    Modes.soft2_candidates = 6;
    Modes.trailing_samples = 1088;
    Modes.net = 1;
    Modes.net_verbatim = 1;
    modesChecksumInit(1);
    icaoFilterAdd(0x4840D6);
    struct converter_state *st_n = NULL;
    iq_convert_fn fn_n = init_converter(INPUT_SC16, 8000000.0, 0, 0, &st_n);
    fn_n(iq_n, mag_n + 1088, n_noise, st_n, NULL);
    cleanup_converter(st_n);
    struct mag_buf n_mb;
    memset(&n_mb, 0, sizeof(n_mb));
    n_mb.data = mag_n;
    n_mb.length = n_noise;
    n_mb.sampleTimestamp = 999000;
    demodulate8000(&n_mb);
    free(iq_n); free(mag_n);
    if (queued_mm_count != 0) {
        fprintf(stderr, "FAIL [p5_iq_hybrid]: expected 0 false msgs on 500k noise, got %d\n", queued_mm_count);
        return 1;
    }

    puts("PASS [p5_iq_hybrid]: filter continuity, DC immunity, 0-tick MLAT alignment, boundary 0-dup, repairs and shedding, 0 noise FP");
    return 0;
}

int main(int argc, char **argv) {
    MODES_NOTUSED(argv);
    test_preamble_single = argc > 1;
    int failures = 0;

    // Valid DF17 (112-bit ADS-B) payload for ICAO 4840D6 (CRC bytes filled by run_case)
    static const unsigned char df17_payload[14] = {
        0x8D, 0x48, 0x40, 0xD6, 0x20, 0x2C, 0xC3, 0x71, 0xC3, 0x2C, 0xE0, 0x00, 0x00, 0x00
    };

    // Valid DF11 (56-bit All-Call) payload for ICAO 4840D6 (CRC bytes filled by run_case)
    static const unsigned char df11_payload[7] = {
        0x5D, 0x48, 0x40, 0xD6, 0x00, 0x00, 0x00
    };

    // Valid DF11 (56-bit All-Call) payload for ICAO 3944EF
    static const unsigned char df11_payload_2[7] = {
        0x5D, 0x39, 0x44, 0xEF, 0x00, 0x00, 0x00
    };

    failures += run_weak_detect_p5_tests(df17_payload);
    failures += run_syndrome_lookup_tests();
    failures += run_phys6_recovery_and_guards(df17_payload);
    failures += run_soft1_guard_cases(df17_payload);
    failures += run_soft_overlap(df17_payload);
    failures += run_soft_pair_uniqueness();
    failures += run_df17_header_cases();
    failures += run_preamble_contrast_and_shedding_case(df17_payload);
    failures += run_single_interference(df17_payload);
    failures += run_single_overlap(df17_payload);
    failures += run_single_differential(df17_payload);
    failures += run_scan_edges(df17_payload);
    failures += run_sc16_edges();
    failures += run_case("DF17_112bit_clean", df17_payload, 112, 0x4840D6, 30000, 0);
    failures += run_case("DF11_56bit_clean", df11_payload, 56, 0x4840D6, 25000, 0);
    failures += run_case("DF17_112bit_post_spike_alignment", df17_payload, 112, 0x4840D6, 20000, 1);
    failures += run_case("DF11_56bit_post_spike_alignment", df11_payload, 56, 0x4840D6, 20000, 1);
    failures += run_closely_spaced_case(df17_payload, df11_payload_2);
    failures += run_overlapping_matrix_case(df17_payload, df11_payload, df11_payload_2);
    failures += run_weak_noisy_case(df17_payload);
    failures += run_block_boundary_case(df17_payload);
    failures += run_matched_filter_edge_case(df17_payload);
    failures += run_matched_filter_snr_gain_case(df17_payload);
    failures += run_phase_fallback_case("phase_fallback_minus1", df17_payload, 1);
    failures += run_phase_fallback_case("phase_fallback_plus1", df17_payload, -1);
    failures += run_pass1_best_score_case(df17_payload);
    failures += run_pass1_best_score_reject_fallback_case(df17_payload, df11_payload_2);
    failures += run_soft_decision_2bit_recovery_case(df17_payload);
    failures += run_soft_decision_guards_case(df17_payload);
    failures += run_random_corruption_and_noise_case(df17_payload);
    failures += run_no_false_messages_case(df17_payload);
    failures += run_sc16_rssi_and_metrics_case(df17_payload, df11_payload_2);
    failures += run_fix_soft2_flags_case(df17_payload);

    failures += run_filter_grid(df17_payload);
    failures += run_outer_conflict(df17_payload);
    for (test_extra = 0; test_extra <= 2; ++test_extra) {
        test_wide = 1;
        failures += run_no_false_messages_case(df17_payload);
        failures += run_fix_soft2_flags_case(df17_payload);
        failures += run_overlapping_matrix_case(df17_payload, df11_payload, df11_payload_2);
        failures += run_df17_header_cases();
        failures += run_pass1_best_score_case(df17_payload);
        failures += run_weak_noisy_case(df17_payload);
    }
    test_shape = 2;
    test_extra = 0;
    failures += run_random_corruption_and_noise_case(df17_payload);
    failures += run_df17_header_cases();
    failures += run_single_interference(df17_payload);
    for (test_extra = 0; test_extra <= 2; ++test_extra) {
        failures += run_soft_decision_guards_case(df17_payload);
        failures += run_soft_decision_2bit_recovery_case(df17_payload);
        failures += run_weak_noisy_case(df17_payload);
        failures += run_overlapping_matrix_case(df17_payload, df11_payload, df11_payload_2);
    }
    trackReset();
    modesChecksumCleanup();

    return failures ? 1 : 0;
}

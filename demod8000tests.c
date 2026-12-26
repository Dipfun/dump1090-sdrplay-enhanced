// Modified for dump1090-sdrplay-enhanced on 2026-12-25 (AI-assisted development, maintained by Dipfun).
// Experimental preamble detector; published for review on 2026-12-26. See README.md and LICENSE.
// Part of dump1090, a Mode S message decoder for SDR devices.
//
// demod8000tests.c: Unit tests for the 8MHz demodulator and RSSI alignment.

#include "dump1090.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Stubs required by mode_s.c / track.c when linking without net_io.c / dump1090.c
void modesQueueOutput(struct modesMessage *mm, struct aircraft *a) {
    MODES_NOTUSED(mm);
    MODES_NOTUSED(a);
}

static void reset_demod_state(int buf_samples) {
    free(Modes.d8m_dbuf);
    free(Modes.d8m_match_ar);
    free(Modes.d8m_phase_ar);
    while (Modes.aircrafts) {
        struct aircraft *next = Modes.aircrafts->next;
        free(Modes.aircrafts);
        Modes.aircrafts = next;
    }

    memset(&Modes, 0, sizeof(Modes));
    Modes.quiet = 1;
    Modes.check_crc = 1;
    Modes.nfix_crc = 0;
    Modes.sample_rate = 8000000.0;
    Modes.maxRange = 1852 * 300;
    Modes.d8m_dbuf = calloc((size_t)(D8M_BUF_OVERLAP + buf_samples), sizeof(int));
    Modes.d8m_match_ar = calloc(D8M_WIN_LEN, sizeof(int));
    Modes.d8m_phase_ar = calloc(D8M_WIN_LEN, sizeof(int));
    if (!Modes.d8m_dbuf || !Modes.d8m_match_ar || !Modes.d8m_phase_ar) {
        fprintf(stderr, "Out of memory allocating demod8000 test buffers\n");
        exit(1);
    }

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

int main(void) {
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

    failures += run_case("DF17_112bit_clean", df17_payload, 112, 0x4840D6, 30000, 0);
    failures += run_case("DF11_56bit_clean", df11_payload, 56, 0x4840D6, 25000, 0);
    failures += run_case("DF17_112bit_post_spike_alignment", df17_payload, 112, 0x4840D6, 20000, 1);
    failures += run_case("DF11_56bit_post_spike_alignment", df11_payload, 56, 0x4840D6, 20000, 1);
    failures += run_closely_spaced_case(df17_payload, df11_payload_2);
    failures += run_weak_noisy_case(df17_payload);
    failures += run_block_boundary_case(df17_payload);

    free(Modes.d8m_dbuf);
    free(Modes.d8m_match_ar);
    free(Modes.d8m_phase_ar);
    while (Modes.aircrafts) {
        struct aircraft *next = Modes.aircrafts->next;
        free(Modes.aircrafts);
        Modes.aircrafts = next;
    }

    return failures ? 1 : 0;
}

// Part of dump1090, a Mode S message decoder for SDR devices.
//
// callback_overlap_test.c: Hardware-free test of the magnitude buffer publisher.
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

// Compile in place of dump1090.o with the same flags and dependencies.
#define main dump1090_program_main
#include "dump1090.c"
#undef main

static int check_block(unsigned n, unsigned dropped, unsigned seq)
{
    static int16_t iq[2 * MODES_MAG_BUF_SAMPLES];
    const unsigned slot = Modes.first_free_buffer;
    struct mag_buf *out = &Modes.mag_buffers[slot];
    struct mag_buf *prev = &Modes.mag_buffers[(slot + MODES_MAG_BUFFERS - 1) % MODES_MAG_BUFFERS];
    const unsigned t = Modes.trailing_samples;
    uint64_t stamp = prev->sampleTimestamp + (prev->length + dropped) * 12ULL / 8;
    for (unsigned i = 0; i < n; ++i) {
        iq[2*i] = (i * 31 + seq * 73) % 24000 + 100;
        iq[2*i+1] = 0;
    }
    // Match sdrplayCallbackA's handoff in 16-bit elements.
    out->dropped = dropped;
    rtlsdrCallback((unsigned char *)iq, 2*n, NULL);
    if (out->length != n || out->sampleTimestamp != stamp ||
        out->dropped != dropped || Modes.first_free_buffer != (slot+1)%MODES_MAG_BUFFERS)
        return 1;
    const uint16_t *previous_payload = prev->data + t;
    for (unsigned k = 0; k < t; ++k) {
        unsigned expected = (!dropped && prev->length >= t)
            ? previous_payload[prev->length - t + k] : 0;
        if (out->data[k] != expected) {
            fprintf(stderr, "block %u, prefix %u: got %u, expected %u\n",
                    seq, k, out->data[k], expected);
            return 1;
        }
    }
    if (!out->data[t] || !out->data[t+n-1]) return 1;
    Modes.first_filled_buffer = Modes.first_free_buffer;
    return 0;
}

static int check_p5_gap(void)
{
    static int16_t iq[2 * MODES_MAG_BUF_SAMPLES];
    cleanup_converter(Modes.converter_state);
    Modes.weak_detect = 1;
    Modes.converter_function = init_converter(INPUT_SC16, 8000000, 0, 1, &Modes.converter_state);
    if (!Modes.converter_function || !Modes.iq_bandmatch_active) return 1;
    // A constant new DC level immediately after a gap must look like cold start.
    for (unsigned pass = 0; pass < 3; pass++) {
        struct mag_buf *out = &Modes.mag_buffers[Modes.first_free_buffer];
        for (unsigned k = 0; k < MODES_MAG_BUF_SAMPLES; k++)
            iq[2*k] = pass == 0 ? 1000 : pass == 1 ? 2000 : -9000;
        out->dropped = pass == 2 ? 100 : 0;
        rtlsdrCallback((unsigned char *)iq, MODES_RSP_BUF_SIZE, NULL);
        if (pass == 1 && out->total_power == 0) return 1; // preserve continuous state
        if (pass == 2 && out->total_power != 0) {
            fprintf(stderr, "P5 history leaked across dropped samples\n");
            return 1;
        }
        Modes.first_filled_buffer = Modes.first_free_buffer;
    }
    puts("PASS: P5 preserves contiguous history and restarts after loss");
    return 0;
}

#ifdef SDRPLAY
static int check_radio_reset(void)
{
    static short i[4096], q[4096];
    Modes.rsp_gain_mode = RSP_GAIN_MODE_MANUAL;
    Modes.sdrplay_data = calloc(MODES_RSP_BUF_SIZE * MODES_RSP_BUFFERS, sizeof(short));
    if (!Modes.sdrplay_data) return 1;
    for (unsigned pass = 0; pass < 2; pass++) {
        struct mag_buf *out = &Modes.mag_buffers[Modes.first_free_buffer];
        if (!pass) sdrplayCallbackA(i, q, NULL, 97, 0, NULL);
        for (unsigned k = 0; k < 4096; k++) i[k] = pass ? 5000 : -5000;
        for (unsigned k = 0; k < MODES_MAG_BUF_SAMPLES; k += 4096)
            sdrplayCallbackA(i, q, NULL, 4096, k == 0, NULL);
        if (!out->discontinuous || out->dropped != (pass ? 0u : 97u) ||
            out->length != MODES_MAG_BUF_SAMPLES || out->total_power != 0 ||
            (Modes.data_index & (MODES_RSP_BUF_SIZE - 1))) return 1;
        for (unsigned k = 0; k < Modes.trailing_samples; k++)
            if (out->data[k] != 0) return 1;
        Modes.first_filled_buffer = Modes.first_free_buffer;
    }
    free(Modes.sdrplay_data);
    Modes.sdrplay_data = NULL;
    sdrplay_api_EventT events[] = {sdrplay_api_DeviceRemoved, sdrplay_api_DeviceFailure};
    for (unsigned k = 0; k < 2; k++) {
        Modes.exit = Modes.input_error = 0;
        sdrplayEventCallback(events[k], sdrplay_api_Tuner_A, NULL, NULL);
        if (!Modes.exit || !Modes.input_error) return 1;
    }
    puts("PASS: SDRplay partial and aligned resets, device removal and failure");
    return 0;
}
#endif

static int check_v2_block(unsigned n, unsigned dropped, unsigned seq)
{
    static int16_t iq[2 * MODES_MAG_BUF_SAMPLES];
    const unsigned slot = Modes.first_free_buffer;
    struct mag_buf *out = &Modes.mag_buffers[slot];
    struct mag_buf *prev = &Modes.mag_buffers[(slot + MODES_MAG_BUFFERS - 1) % MODES_MAG_BUFFERS];
    const unsigned t = Modes.trailing_samples;
    uint64_t stamp = prev->sampleTimestamp + (prev->length + dropped) * 12ULL / 8;
    for (unsigned i = 0; i < n; ++i) {
        iq[2*i] = (int16_t)(((i * 31 + seq * 73) % 24000) - 12000);
        iq[2*i+1] = (int16_t)(((i * 17 + seq * 41) % 20000) - 10000);
    }
    out->dropped = dropped;
    rtlsdrCallback((unsigned char *)iq, 2*n, NULL);
    if (out->length != n || out->sampleTimestamp != stamp ||
        out->dropped != dropped || Modes.first_free_buffer != (slot+1)%MODES_MAG_BUFFERS)
        return 1;
    const int16_t *previous_payload = prev->iq_data + (size_t)t * 2u;
    for (unsigned k = 0; k < t * 2u; ++k) {
        int16_t expected = (!dropped && prev->length >= t)
            ? previous_payload[(size_t)(prev->length - t) * 2u + k] : 0;
        if (out->iq_data[k] != expected) {
            fprintf(stderr, "V2 block %u, prefix %u: got %d, expected %d\n",
                    seq, k, out->iq_data[k], expected);
            return 1;
        }
    }
    Modes.first_filled_buffer = Modes.first_free_buffer;
    return 0;
}

static int check_v2_gap(void)
{
    static int16_t iq[2 * MODES_MAG_BUF_SAMPLES];
    const unsigned t = Modes.trailing_samples;
    Modes.measure_noise = 1;
    v2_reset_dc();
    for (unsigned pass = 0; pass < 3; pass++) {
        struct mag_buf *out = &Modes.mag_buffers[Modes.first_free_buffer];
        int16_t val = pass == 0 ? 1000 : pass == 1 ? 2000 : -9000;
        for (unsigned k = 0; k < MODES_MAG_BUF_SAMPLES; k++) {
            iq[2*k] = val;
            iq[2*k+1] = 0;
        }
        out->dropped = pass == 2 ? 100 : 0;
        rtlsdrCallback((unsigned char *)iq, MODES_RSP_BUF_SIZE, NULL);
        if (pass == 1 && out->total_power == 0.0) {
            fprintf(stderr, "V2 DC state did not preserve contiguous history\n");
            return 1;
        }
        if (pass == 2 && out->total_power != 0.0) {
            fprintf(stderr, "V2 DC history leaked across dropped samples (power=%f)\n", out->total_power);
            return 1;
        }
        if (pass == 2) {
            for (unsigned k = 0; k < t * 2u; ++k) {
                if (out->iq_data[k] != 0) {
                    fprintf(stderr, "V2 overlap not zeroed after drop\n");
                    return 1;
                }
            }
        }
        Modes.first_filled_buffer = Modes.first_free_buffer;
    }
    Modes.measure_noise = 0;
    puts("PASS: V2-A5 preserves contiguous I/Q overlap/DC and resets cleanly after loss");
    return 0;
}

#ifdef SDRPLAY
static int check_v2_radio_reset(void)
{
    static short i[4096], q[4096];
    Modes.rsp_gain_mode = RSP_GAIN_MODE_MANUAL;
    Modes.measure_noise = 1;
    Modes.sdrplay_data = calloc(MODES_RSP_BUF_SIZE * MODES_RSP_BUFFERS, sizeof(short));
    if (!Modes.sdrplay_data) return 1;
    for (unsigned pass = 0; pass < 2; pass++) {
        struct mag_buf *out = &Modes.mag_buffers[Modes.first_free_buffer];
        if (!pass) sdrplayCallbackA(i, q, NULL, 97, 0, NULL);
        for (unsigned k = 0; k < 4096; k++) { i[k] = pass ? 5000 : -5000; q[k] = 0; }
        for (unsigned k = 0; k < MODES_MAG_BUF_SAMPLES; k += 4096)
            sdrplayCallbackA(i, q, NULL, 4096, k == 0, NULL);
        if (!out->discontinuous || out->dropped != (pass ? 0u : 97u) ||
            out->length != MODES_MAG_BUF_SAMPLES || out->total_power != 0.0 ||
            (Modes.data_index & (MODES_RSP_BUF_SIZE - 1))) return 1;
        for (unsigned k = 0; k < Modes.trailing_samples * 2u; k++)
            if (out->iq_data[k] != 0) return 1;
        Modes.first_filled_buffer = Modes.first_free_buffer;
    }
    free(Modes.sdrplay_data);
    Modes.sdrplay_data = NULL;
    Modes.measure_noise = 0;
    puts("PASS: SDRplay V2-A5 partial and aligned resets");
    return 0;
}
#endif

static void free_test_buffers(void)
{
    cleanup_converter(Modes.converter_state);
    Modes.converter_state = NULL;
    modesChecksumCleanup();
    free(Modes.maglut);
    free(Modes.log10lut);
    free(Modes.net_input_raw_ports);
    free(Modes.net_output_raw_ports);
    free(Modes.net_output_sbs_ports);
    free(Modes.net_input_beast_ports);
    free(Modes.net_output_beast_ports);
    free(Modes.net_http_ports);
    for (int i = 0; i < MODES_MAG_BUFFERS; ++i) {
        free(Modes.mag_buffers[i].data);
        free(Modes.mag_buffers[i].iq_data);
    }
}

int main(void)
{
    // 1. Default 8 MHz path must select V2-A5 automatically
    modesInitConfig();
    Modes.use_rtlsdr = 0;
    Modes.use_sdrplay = 1;
    Modes.oversample = 1;
    modesInit();
    if (Modes.v2_arch != V2_ARCH_A5_SIC_RFMEM ||
        Modes.input_format != INPUT_SC16 || Modes.trailing_samples != 1088)
        return 1;
    start_cpu_timing(&reader_thread_start);
    for (unsigned i = 0; i < 32; ++i) {
        unsigned n = i == 7 ? 512 : i == 14 ? 1088 : i == 23 ? 8192 : MODES_MAG_BUF_SAMPLES;
        if (check_v2_block(n, i == 4 ? 512 : 0, i)) return 1;
    }
    if (check_v2_gap()) return 1;
#ifdef SDRPLAY
    if (check_v2_radio_reset()) return 1;
#endif
    puts("PASS: V2-A5 SC16 rtlsdrCallback, 32 blocks, timestamps, ring wrap, gap, short blocks");
    free_test_buffers();

    // 2. Explicit V1 fallback (--demod v1) preserves full V1.2.2 callback behavior
    modesInitConfig();
    Modes.use_rtlsdr = 0;
    Modes.use_sdrplay = 1;
    Modes.oversample = 1;
    Modes.demod_v2_select = 0;
    modesInit();
    if (Modes.v2_arch != V2_ARCH_NONE ||
        Modes.input_format != INPUT_SC16 || Modes.trailing_samples != 1088)
        return 1;
    start_cpu_timing(&reader_thread_start);
    for (unsigned i = 0; i < 32; ++i) {
        unsigned n = i == 7 ? 512 : i == 14 ? 1088 : i == 23 ? 8192 : MODES_MAG_BUF_SAMPLES;
        if (check_block(n, i == 4 ? 512 : 0, i)) return 1;
    }
    if (check_p5_gap()) return 1;
#ifdef SDRPLAY
    if (check_radio_reset()) return 1;
#endif
    puts("PASS: V1 SC16 rtlsdrCallback, 32 blocks, timestamps, ring wrap, gap, short blocks");
    free_test_buffers();
    return 0;
}

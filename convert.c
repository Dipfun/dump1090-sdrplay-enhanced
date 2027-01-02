// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// convert.c: support for various IQ -> magnitude conversions
//
// Modifications: 2026-12-27 to 2027-01-02 by Dipfun (see CHANGELOG.md).
//
// Copyright (c) 2015 Oliver Jowett <oliver@mutability.co.uk>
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

struct converter_state {
    float dc_a;
    float dc_b;
    float z1_I;
    float z1_Q;
    int32_t idc_i;      // Q12 fixed-point DC estimate for I
    int32_t idc_q;      // Q12 fixed-point DC estimate for Q
    int32_t prev1_i;    // n-1 DC-removed I sample
    int32_t prev1_q;    // n-1 DC-removed Q sample
    int32_t prev2_i;    // n-2 DC-removed I sample
    int32_t prev2_q;    // n-2 DC-removed Q sample
    int     iq_init;    // 0 until first sample initializes DC tracker
};

static void convert_uc8_nodc_nopower(void *iq_data,
                                     uint16_t *mag_data,
                                     unsigned nsamples,
                                     struct converter_state *state,
                                     double *out_power)
{
    uint16_t *in = iq_data;
    unsigned i;

    MODES_NOTUSED(state);

    // unroll this a bit
    for (i = 0; i < (nsamples>>3); ++i) {
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
        *mag_data++ = Modes.maglut[*in++];
    }

    for (i = 0; i < (nsamples&7); ++i) {
        *mag_data++ = Modes.maglut[*in++];
    }

    if (out_power)
        *out_power = 0.0; // not measured
}

static void convert_uc8_nodc_power(void *iq_data,
                                   uint16_t *mag_data,
                                   unsigned nsamples,
                                   struct converter_state *state,
                                   double *out_power)
{
    uint16_t *in = iq_data;
    unsigned i;
    uint64_t power = 0;
    uint16_t mag;

    MODES_NOTUSED(state);

    // unroll this a bit
    for (i = 0; i < (nsamples>>3); ++i) {
        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;

        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;
    }

    for (i = 0; i < (nsamples&7); ++i) {
        mag = Modes.maglut[*in++];
        *mag_data++ = mag;
        power += (uint32_t)mag * (uint32_t)mag;
    }

    if (out_power) {
        *out_power = power / 65535.0 / 65535.0;
    }
}

static void convert_uc8_generic(void *iq_data,
                                uint16_t *mag_data,
                                unsigned nsamples,
                                struct converter_state *state,
                                double *out_power)
{
    uint8_t *in = iq_data;
    float power = 0.0;
    float z1_I = state->z1_I;
    float z1_Q = state->z1_Q;
    const float dc_a = state->dc_a;
    const float dc_b = state->dc_b;

    unsigned i;
    uint8_t I, Q;
    float fI, fQ, magsq;

    for (i = 0; i < nsamples; ++i) {
        I = *in++;
        Q = *in++;
        fI = (I - 127.5) / 127.5;
        fQ = (Q - 127.5) / 127.5;

        // DC block
        z1_I = fI * dc_a + z1_I * dc_b;
        z1_Q = fQ * dc_a + z1_Q * dc_b;
        fI -= z1_I;
        fQ -= z1_Q;

        magsq = fI * fI + fQ * fQ;
        if (magsq > 1)
            magsq = 1;

        power += magsq;
        *mag_data++ = (uint16_t)(sqrtf(magsq) * 65535.0 + 0.5);
    }

    state->z1_I = z1_I;
    state->z1_Q = z1_Q;

    if (out_power)
        *out_power = power;
}

static void convert_sc16_generic(void *iq_data,
                                 uint16_t *mag_data,
                                 unsigned nsamples,
                                 struct converter_state *state,
                                 double *out_power)
{
    uint16_t *in = iq_data;
    float power = 0.0;
    float z1_I = state->z1_I;
    float z1_Q = state->z1_Q;
    const float dc_a = state->dc_a;
    const float dc_b = state->dc_b;

    unsigned i;
    int16_t I, Q;
    float fI, fQ, magsq;

    for (i = 0; i < nsamples; ++i) {
        I = (int16_t)le16toh(*in++);
        Q = (int16_t)le16toh(*in++);
        fI = I / 32768.0;
        fQ = Q / 32768.0;

        // DC block
        z1_I = fI * dc_a + z1_I * dc_b;
        z1_Q = fQ * dc_a + z1_Q * dc_b;
        fI -= z1_I;
        fQ -= z1_Q;

        magsq = fI * fI + fQ * fQ;
        if (magsq > 1)
            magsq = 1;

        power += magsq;
        *mag_data++ = (uint16_t)(sqrtf(magsq) * 65535.0 + 0.5);
    }

    state->z1_I = z1_I;
    state->z1_Q = z1_Q;

    if (out_power)
        *out_power = power;
}

static void convert_sc16q11_generic(void *iq_data,
                                    uint16_t *mag_data,
                                    unsigned nsamples,
                                    struct converter_state *state,
                                    double *out_power)
{
    uint16_t *in = iq_data;
    float power = 0.0;
    float z1_I = state->z1_I;
    float z1_Q = state->z1_Q;
    const float dc_a = state->dc_a;
    const float dc_b = state->dc_b;

    unsigned i;
    int16_t I, Q;
    float fI, fQ, magsq;

    for (i = 0; i < nsamples; ++i) {
        I = (int16_t)le16toh(*in++);
        Q = (int16_t)le16toh(*in++);
        fI = I / 2048.0;
        fQ = Q / 2048.0;

        // DC block
        z1_I = fI * dc_a + z1_I * dc_b;
        z1_Q = fQ * dc_a + z1_Q * dc_b;
        fI -= z1_I;
        fQ -= z1_Q;

        magsq = fI * fI + fQ * fQ;
        if (magsq > 1)
            magsq = 1;

        power += magsq;
        *mag_data++ = (uint16_t)(sqrtf(magsq) * 65535.0 + 0.5);
    }

    state->z1_I = z1_I;
    state->z1_Q = z1_Q;

    if (out_power)
        *out_power = power;
}


#define C1 12868
#define C2 36646
#define C3 54842
#define C4 64692
#define T1 106
#define T2 618


static void convert_sc16_nodc_nopower (void *iq_data,
                                 uint16_t *mag_data,
                                 unsigned nsamples,
                                 struct converter_state *state,
                                 double *out_power)
{
    uint16_t *in = iq_data;

    unsigned i;
    uint32_t I, Q, mag;
    double power_sum = 0.0;

    MODES_NOTUSED(state);

    for (i = 0; i < nsamples; ++i)
    {
        I = abs ((int16_t) le16toh(*in++));
        Q = abs ((int16_t) le16toh(*in++));

        // Keep both original, asymmetric floor thresholds (even at I == Q).
        // Select the coefficient pair with unsigned masks, then multiply once.
        // Worst case: (C2 + C3) * 32768 < 2^32, including INT16_MIN.
        uint32_t swap = 0u - (I < Q);
        uint32_t hi = (I & ~swap) | (Q & swap);
        uint32_t lo = (Q & ~swap) | (I & swap);
        uint32_t threshold = (((T1 & swap) | (T2 & ~swap)) * Q) >> 8;
        uint32_t outer = swap ^ (0u - (I >= threshold));
        uint32_t a = (C4 & outer) | (C3 & ~outer);
        uint32_t b = (C1 & outer) | (C2 & ~outer);
        mag = (a * hi + b * lo) >> 16;

        // Scale from [0..32768] up to full [0..65535] range to match float converters (fixes -6 dB RSSI bias).
        mag <<= 1;
        if (mag > 65535)
            mag = 65535;

        if (out_power)
            power_sum += (double)mag * (double)mag;

        *mag_data++ = (uint16_t) mag;
    }

    if (out_power)
        *out_power = power_sum / (65535.0 * 65535.0);
}

/*
 * Native 8 MHz SC16 symmetric 3-tap [1,2,1]/4 coherent I/Q pre-filter + integer DC blocker
 * (Prototype P5_iq_hybrid).
 *  - Q15 1-pole integer DC tracker (fc ~ 39 Hz at 8 Msps, 1024-sample warmup) eliminates
 *    complex DC bias BEFORE the non-linear magnitude detector (zero burst droop on 120 us frames).
 *  - Symmetric linear-phase 3-tap [1,2,1]/4 filter (zero fractional phase shift,
 *    pure shifts/adds, no multiplies) delivers ~2.3 dB noise reduction on RSP1B
 *    5 MHz IF noise while preserving 0.5 us pulse symmetry (-0.34 dB @ +/-0.5 MHz,
 *    -1.37 dB @ +/-1.0 MHz).
 */
// Permit a vector loop with a scalar tail at -O2 on GCC.
#if defined(__GNUC__) && !defined(__clang__) && __GNUC__ >= 12
__attribute__((optimize("vect-cost-model=dynamic")))
#endif
static void convert_sc16_iq_bandmatch(void *iq_data,
                                      uint16_t *mag_data,
                                      unsigned nsamples,
                                      struct converter_state *state,
                                      double *out_power)
{
    uint16_t *in = iq_data;
    unsigned i;
    double power_sum = 0.0;

    if (!state->iq_init && nsamples > 0) {
        unsigned init_n = nsamples < 1024u ? nsamples : 1024u;
        int64_t sum_i = 0, sum_q = 0;
        for (unsigned k = 0; k < init_n; ++k) {
            sum_i += (int16_t)le16toh(in[2 * k]);
            sum_q += (int16_t)le16toh(in[2 * k + 1]);
        }
        int32_t mean_i = (int32_t)(sum_i / (int64_t)init_n);
        int32_t mean_q = (int32_t)(sum_q / (int64_t)init_n);
        state->idc_i = mean_i * 32768;
        state->idc_q = mean_q * 32768;
        int32_t c0_i = (int32_t)(int16_t)le16toh(in[0]) - mean_i;
        int32_t c0_q = (int32_t)(int16_t)le16toh(in[1]) - mean_q;
        state->prev1_i = c0_i;
        state->prev2_i = c0_i;
        state->prev1_q = c0_q;
        state->prev2_q = c0_q;
        state->iq_init = 1;
    }

    int32_t idc_i = state->idc_i;
    int32_t idc_q = state->idc_q;
    int32_t prev1_i = state->prev1_i;
    int32_t prev2_i = state->prev2_i;
    int32_t prev1_q = state->prev1_q;
    int32_t prev2_q = state->prev2_q;

    // Keep the DC recurrence sequential. Batch independent magnitudes
    // in a small stack buffer so the compiler can vectorize them.
    enum { BATCH = 64 };
    int32_t filtered_i[BATCH], filtered_q[BATCH];
    while (nsamples) {
        unsigned n = nsamples < BATCH ? nsamples : BATCH;
        for (i = 0; i < n; ++i) {
            int32_t s_i = (int16_t)le16toh(*in++);
            int32_t s_q = (int16_t)le16toh(*in++);

            int32_t dc_i = idc_i >> 15;
            int32_t dc_q = idc_q >> 15;
            idc_i += s_i - dc_i;
            idc_q += s_q - dc_q;

            int32_t ci = s_i - dc_i;
            int32_t cq = s_q - dc_q;

            int32_t fi = (prev2_i + 2 * prev1_i + ci + 2) >> 2;
            int32_t fq = (prev2_q + 2 * prev1_q + cq + 2) >> 2;
            prev2_i = prev1_i;
            prev1_i = ci;
            prev2_q = prev1_q;
            prev1_q = cq;

            filtered_i[i] = fi;
            filtered_q[i] = fq;
        }

        for (i = 0; i < n; ++i) {
            int32_t fi = filtered_i[i], fq = filtered_q[i];
            uint32_t I = (uint32_t)(fi < 0 ? -fi : fi);
            uint32_t Q = (uint32_t)(fq < 0 ? -fq : fq);
            if (I > 32768u) I = 32768u;
            if (Q > 32768u) Q = 32768u;

            uint32_t swap = 0u - (I < Q);
            uint32_t hi = (I & ~swap) | (Q & swap);
            uint32_t lo = (Q & ~swap) | (I & swap);
            uint32_t threshold = (((T1 & swap) | (T2 & ~swap)) * Q) >> 8;
            uint32_t outer = swap ^ (0u - (I >= threshold));
            uint32_t a = (C4 & outer) | (C3 & ~outer);
            uint32_t b = (C1 & outer) | (C2 & ~outer);
            uint32_t mag = (a * hi + b * lo) >> 16;

            mag <<= 1;
            if (mag > 65535u)
                mag = 65535u;

            mag_data[i] = (uint16_t)mag;
        }
        if (out_power) {
            for (i = 0; i < n; ++i)
                power_sum += (double)mag_data[i] * (double)mag_data[i];
        }
        mag_data += n;
        nsamples -= n;
    }

    state->idc_i = idc_i;
    state->idc_q = idc_q;
    state->prev1_i = prev1_i;
    state->prev2_i = prev2_i;
    state->prev1_q = prev1_q;
    state->prev2_q = prev2_q;

    if (out_power)
        *out_power = power_sum / (65535.0 * 65535.0);
}


static struct {
    input_format_t format;
    int can_filter_dc;
    int can_compute_power;
    iq_convert_fn fn;
    const char *description;
} converters_table[] = {
    // In order of preference
    { INPUT_UC8,     0, 0, convert_uc8_nodc_nopower, "UC8, integer/table path" },
    { INPUT_UC8,     0, 1, convert_uc8_nodc_power,   "UC8, integer/table path, with power measurement" },
    { INPUT_UC8,     1, 1, convert_uc8_generic,      "UC8, float path" },
    { INPUT_SC16,    0, 1, convert_sc16_nodc_nopower,"SC16, integer path" },
    { INPUT_SC16,    1, 1, convert_sc16_generic,     "SC16, float path" },
    { INPUT_SC16Q11, 1, 1, convert_sc16q11_generic,  "SC16Q11, float path" },
    { 0, 0, 0, NULL, NULL }
};

iq_convert_fn init_converter(input_format_t format,
                             double sample_rate,
                             int filter_dc,
                             int compute_power,
                             struct converter_state **out_state)
{
    int i;
    int use_iq_bandmatch = (format == INPUT_SC16 && sample_rate >= 7000000.0 &&
                            !filter_dc && Modes.weak_detect == 1);
    Modes.iq_bandmatch_active = use_iq_bandmatch;

    if (!use_iq_bandmatch) {
        for (i = 0; converters_table[i].fn; ++i) {
            if (converters_table[i].format != format)
                continue;
            if (filter_dc && !converters_table[i].can_filter_dc)
                continue;
            if (compute_power && !converters_table[i].can_compute_power)
                continue;
            break;
        }

        if (!converters_table[i].fn) {
            fprintf(stderr, "no suitable converter for format=%d power=%d dc=%d\n",
                    format, compute_power, filter_dc);
            return NULL;
        }
        fprintf(stderr, "Using sample converter: %s\n", converters_table[i].description);
    } else {
        i = 0;
        fprintf(stderr, "Using sample converter: SC16, 8MHz coherent [1,2,1]/4 I/Q + Q15 int DC path\n");
    }

    *out_state = calloc(1, sizeof(struct converter_state));
    if (! *out_state) {
        fprintf(stderr, "can't allocate converter state\n");
        return NULL;
    }

    (*out_state)->z1_I = 0;
    (*out_state)->z1_Q = 0;

    if (filter_dc) {
        // init DC block @ 1Hz
        (*out_state)->dc_b = exp(-2.0 * M_PI * 1.0 / sample_rate);
        (*out_state)->dc_a = 1.0 - (*out_state)->dc_b;
    } else {
        // if the converter does filtering, make sure it has no effect
        (*out_state)->dc_b = 1.0;
        (*out_state)->dc_a = 0.0;
    }

    return use_iq_bandmatch ? convert_sc16_iq_bandmatch : converters_table[i].fn;
}

// At EOF drain the one-sample FIR delay with zero input relative to DC.
// This output represents the last received sample and adds no input power.
uint16_t flush_iq_bandmatch(struct converter_state *state)
{
    uint16_t in[2] = { htole16((uint16_t)(state->idc_i >> 15)),
                       htole16((uint16_t)(state->idc_q >> 15)) };
    uint16_t mag;
    convert_sc16_iq_bandmatch(in, &mag, 1, state, NULL);
    return mag;
}

// Forget sample history after a gap. Keep the configured filter coefficients.
void reset_converter(struct converter_state *state)
{
    state->z1_I = state->z1_Q = 0;
    // The first non-empty P5 block reinitializes both DC and FIR delays.
    state->iq_init = 0;
}

void cleanup_converter(struct converter_state *state)
{
    free(state);
}

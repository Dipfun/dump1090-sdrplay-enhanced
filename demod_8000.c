// Modified for dump1090-sdrplay-enhanced on 2026-12-25 (AI-assisted development, maintained by Dipfun).
// Experimental preamble detector; published for review on 2026-12-26. See README.md and LICENSE.
// Part of dump1090, a Mode S message decoder for SDR devices.
//
// demod_8000.c: 8MHz Mode S demodulator.
//
// Author: Tim Thorpe, tim.thorpe@islanddsp.com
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


void pick_peak (int *match, int *peak_short, int *peak_long); 	
void shift_bytes (unsigned char *msg, int len);

/*
 * Demodulator for 16-bit, 8MHz magnitude array.
 *
 * Step 1: 8 MHz Mode S preamble detection.
 *
 * At 8 Msps, each 0.5 us half-bit is 4 samples and the 8 us Mode S preamble
 * spans 64 samples with 4 high pulses at offsets:
 *   0..3, 8..11, 28..31, 36..39
 * surrounded by quiet 4-sample slots at:
 *   4..7, 12..27, 32..35, 40..63.
 *
 * We scan for preambles whose pulse sum exceeds the adjacent quiet slots by
 * a minimum SNR margin and whose quiet middle/tail slots stay below the pulse
 * average. When a local correlation peak is found, bits are sliced starting at
 * j + 64 using the existing 3-sample 4-sample-diff sum.
 */

static inline int preamble_score_8000(const uint16_t *p, int *high_out, int *low_out)
{
    int p0 = p[0]  + p[1]  + p[2]  + p[3];
    int p1 = p[8]  + p[9]  + p[10] + p[11];
    int p2 = p[28] + p[29] + p[30] + p[31];
    int p3 = p[36] + p[37] + p[38] + p[39];
    int high_sum = p0 + p1 + p2 + p3;

    int q0 = p[4]  + p[5]  + p[6]  + p[7];
    int q1 = p[12] + p[13] + p[14] + p[15];
    int q3 = p[32] + p[33] + p[34] + p[35];
    int q4 = p[40] + p[41] + p[42] + p[43];
    int low_sum = q0 + q1 + q3 + q4;

    *high_out = high_sum;
    *low_out = low_sum;
    return high_sum - low_sum;
}

static inline int preamble_valid_8000(const uint16_t *p, int *score_out)
{
    int high_sum, low_sum;

    // Fast rejection: inner samples of pulses 0 and 1 must exceed adjacent quiet slots.
    if (p[1] + p[2] <= p[5] + p[6] || p[9] + p[10] <= p[13] + p[14])
        return 0;

    int score = preamble_score_8000(p, &high_sum, &low_sum);

    // Require ~3.5 dB SNR (high_sum > 1.5 * low_sum), matching demod_2400.c.
    if (high_sum * 2 <= low_sum * 3)
        return 0;

    // Verify quiet preamble slots (16..27 and 44..63) do not contain a pulse >= average pulse.
    int pulse_avg = high_sum >> 2;
    if ((p[16] + p[17] + p[18] + p[19]) >= pulse_avg ||
        (p[20] + p[21] + p[22] + p[23]) >= pulse_avg ||
        (p[24] + p[25] + p[26] + p[27]) >= pulse_avg ||
        (p[44] + p[45] + p[46] + p[47]) >= pulse_avg ||
        (p[48] + p[49] + p[50] + p[51]) >= pulse_avg ||
        (p[52] + p[53] + p[54] + p[55]) >= pulse_avg ||
        (p[56] + p[57] + p[58] + p[59]) >= pulse_avg ||
        (p[60] + p[61] + p[62] + p[63]) >= pulse_avg)
        return 0;

    *score_out = score;
    return 1;
}

static inline int diff4_at(const uint16_t *m, int idx)
{
    return (int)m[idx] - (int)m[idx + 4];
}

void demodulate8000(struct mag_buf *mag)
{
    struct modesMessage mm;
    unsigned char       msg[MODES_LONG_MSG_BYTES];

    uint16_t *m = mag->data;
    int mlen = (int)mag->length;

    // Maximum samples read ahead from preamble start j: 64 (preamble) + 112*8 (msg) + 4 (diff4)
    const int max_read_ahead = 64 + MODES_LONG_MSG_BITS * D8M_NUM_PHASES + 4;
    int scan_len = ((int)Modes.trailing_samples >= max_read_ahead)
                 ? mlen
                 : (mlen - max_read_ahead);
    if (scan_len < 0)
        scan_len = 0;

    memset(&mm, 0, sizeof(mm));

    for (int j = 0; j < scan_len; j++)
    {
        int score = 0;
        if (!preamble_valid_8000(&m[j], &score))
            continue;

        // Wait for the local correlation peak so each preamble is aligned cleanly.
        if (j + 1 < scan_len) {
            int next_high, next_low;
            int next_score = preamble_score_8000(&m[j + 1], &next_high, &next_low);
            if (next_score > score && preamble_valid_8000(&m[j + 1], &next_score))
                continue;
        }

        // Bit 0 starts immediately after the 64-sample preamble.
        // Center the 3-sample diff window at bit_start + 1 (samples 0, 1, 2 of the 4-sample half-bit).
        int bit_start = j + 64;
        int dptr = bit_start + 1;

        // Decode first byte to determine message length (56 or 112 bits).
        unsigned char first_byte = 0;
        for (int b = 0; b < 8; b++) {
            int sum = diff4_at(m, dptr - 1) + diff4_at(m, dptr) + diff4_at(m, dptr + 1);
            first_byte = (unsigned char)((first_byte << 1) | ((sum >= 0) ? 1 : 0));
            dptr += D8M_NUM_PHASES;
        }
        msg[0] = first_byte;

        int msg_bits = modesMessageLenByType(first_byte >> 3);
        int msg_bytes = msg_bits / 8;

        for (int i = 1; i < msg_bytes; i++) {
            unsigned char data_byte = 0;
            for (int b = 0; b < 8; b++) {
                int sum = diff4_at(m, dptr - 1) + diff4_at(m, dptr) + diff4_at(m, dptr + 1);
                data_byte = (unsigned char)((data_byte << 1) | ((sum >= 0) ? 1 : 0));
                dptr += D8M_NUM_PHASES;
            }
            msg[i] = data_byte;
        }

        int msg_score = scoreModesMessage(msg, msg_bits);
        if (msg_score < 0)
            continue;

        mm.score = msg_score;
        mm.bFlags = mm.correctedbits = 0;

        // Set initial mm structure details (12 MHz clock = 1.5x 8 MHz sample rate)
        mm.timestampMsg = mag->sampleTimestamp + (uint64_t)j * 12 / 8;

        // Compute message receive time as block-start-time + difference in the 12 MHz clock
        mm.sysTimestampMsg = mag->sysTimestamp;
        mm.sysTimestampMsg.tv_nsec += receiveclock_ns_elapsed(mag->sampleTimestamp, mm.timestampMsg);
        normalize_timespec(&mm.sysTimestampMsg);

        int message_result = decodeModesMessage(&mm, msg);

        if (message_result < 0) {
            if (message_result == -1)
                Modes.stats_current.demod_rejected_unknown_icao++;
            else
                Modes.stats_current.demod_rejected_bad++;
        } else {
            Modes.stats_current.demod_accepted[mm.correctedbits]++;
        }

        if ((mm.addr) && (message_result >= 0)) {
            int signal_len = mm.msgbits * D8M_NUM_PHASES;
            int sample_start = bit_start;
            int sample_end = sample_start + signal_len;
            if (sample_start < 0) sample_start = 0;
            if (sample_end > mlen + (int)Modes.trailing_samples)
                sample_end = mlen + (int)Modes.trailing_samples;

            uint64_t scaled_signal_power = 0;
            int samples_measured = 0;
            for (int k = sample_start; k < sample_end; ++k) {
                uint32_t mag_sample = m[k];
                scaled_signal_power += (uint64_t)mag_sample * (uint64_t)mag_sample;
                samples_measured++;
            }

            if (samples_measured > 0) {
                double signal_power = scaled_signal_power / 65535.0 / 65535.0;
                mm.signalLevel = signal_power / samples_measured;
                Modes.stats_current.signal_power_sum += signal_power;
                Modes.stats_current.signal_power_count += samples_measured;

                if (mm.signalLevel > Modes.stats_current.peak_signal_power)
                    Modes.stats_current.peak_signal_power = mm.signalLevel;
                if (mm.signalLevel > 0.50119)
                    Modes.stats_current.strong_signal_count++; // signal power above -3dBFS
            }

            useModesMessage(&mm);

            // Skip past the decoded message so we do not re-trigger inside its data bits.
            j += 64 + signal_len - 1;
        }
    }
}

/******************************************************************************************/

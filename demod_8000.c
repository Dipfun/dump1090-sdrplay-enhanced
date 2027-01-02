// Part of dump1090, a Mode S message decoder for SDR devices.
//
// demod_8000.c: 8MHz Mode S demodulator.
//
// Modifications: 2026-12-25 to 2027-01-02 by Dipfun (see CHANGELOG.md).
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

/*
 * Demodulator for 16-bit, 8MHz magnitude array.
 *
 * Soft-decision 2-bit CRC recovery over the 8-sample matched filter.
 *
 * At 8 Msps, each 0.5 us half-bit is 4 samples and the 8 us Mode S preamble
 * spans 64 samples with 4 high pulses at offsets:
 *   0..3, 8..11, 28..31, 36..39
 * surrounded by quiet 4-sample slots at:
 *   4..7, 12..27, 32..35, 40..63.
 *
 * We scan for preambles whose pulse sum exceeds the adjacent quiet slots by
 * a minimum SNR margin and whose quiet middle/tail slots stay below the pulse
 * average. When a local correlation peak is found, each 8-sample Manchester bit
 * is sliced with a full 8-sample matched filter (4 high - 4 low) while keeping
 * its confidence margin |score|. If standard 0/1-bit decoding fails on a
 * 112-bit DF17/DF18 frame, we test pairs among the 4 weakest bits in [5..111]
 * using modesChecksumSoftDiagnose2. Native phases are 0, -1, +1. Optional
 * outer phases run only after all native passes, without any repairs.
 */

#define D8M_SOFT_WEAK_BITS 4
#define D8M_SOFT_MAX 6
#define D8M_POST_MSG_REWIND_BITS 16

static const int d8m_phase_offsets[3] = { 0, -1, 1 };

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

static int preamble_single_8000(const uint16_t *p, int high);

static int preamble_base_contrast_8000(void)
{
    int base = Modes.preamble_contrast;
    if (base <= 0)
        return D8M_PREAMBLE_CONTRAST_DEFAULT;
    if (base < D8M_PREAMBLE_CONTRAST_MIN)
        return D8M_PREAMBLE_CONTRAST_MIN;
    if (base > D8M_PREAMBLE_CONTRAST_MAX)
        return D8M_PREAMBLE_CONTRAST_MAX;
    return base;
}

int demod8000_effective_preamble_contrast(void)
{
    int base = preamble_base_contrast_8000();
    if (!Modes.preamble_contrast_adaptive)
        return base;
    int effective = base + Modes.preamble_contrast_offset;
    if (effective < D8M_PREAMBLE_CONTRAST_MIN)
        return D8M_PREAMBLE_CONTRAST_MIN;
    if (effective > D8M_PREAMBLE_CONTRAST_MAX)
        return D8M_PREAMBLE_CONTRAST_MAX;
    return effective;
}

void demod8000_reset_preamble_contrast(void)
{
    Modes.preamble_contrast_offset = 0;
    Modes.preamble_shed_clean_bufs = 0;
    Modes.preamble_shed_events = 0;
}

void demod8000_update_preamble_contrast(uint64_t dropped_samples)
{
    if (!Modes.preamble_contrast_adaptive)
        return;

    const int base = preamble_base_contrast_8000();

    if (dropped_samples > 0) {
        Modes.preamble_shed_clean_bufs = 0;
        int max_offset = D8M_PREAMBLE_SHED_MAX_OFFSET;
        if (base + max_offset > D8M_PREAMBLE_CONTRAST_MAX)
            max_offset = D8M_PREAMBLE_CONTRAST_MAX - base;
        if (max_offset < 0)
            max_offset = 0;

        if (Modes.preamble_contrast_offset < max_offset) {
            int next_offset = Modes.preamble_contrast_offset + D8M_PREAMBLE_SHED_STEP;
            if (next_offset > max_offset)
                next_offset = max_offset;
            Modes.preamble_contrast_offset = next_offset;
            Modes.preamble_shed_events++;
            if (!Modes.quiet) {
                fprintf(stderr, "demod_8000: %llu samples dropped, raising preamble contrast to %d%% (base %d%%)\n",
                        (unsigned long long)dropped_samples, base + next_offset, base);
            }
        }
        return;
    }

    if (Modes.preamble_contrast_offset > 0) {
        Modes.preamble_shed_clean_bufs++;
        if (Modes.preamble_shed_clean_bufs >= D8M_PREAMBLE_SHED_COOLDOWN_BUFS) {
            Modes.preamble_shed_clean_bufs = 0;
            int next_offset = Modes.preamble_contrast_offset - D8M_PREAMBLE_SHED_STEP;
            if (next_offset < 0)
                next_offset = 0;
            Modes.preamble_contrast_offset = next_offset;
            if (!Modes.quiet) {
                fprintf(stderr, "demod_8000: load recovered, lowering preamble contrast to %d%% (base %d%%)\n",
                        base + next_offset, base);
            }
        }
    }
}

// 0: reject, 1: original strict detector, 2: experimental fallback.
static inline int preamble_confirm_8000(const uint16_t *p, int *score_out,
                                        int allow_single, int contrast)
{
    int high_sum, low_sum;

    int score = preamble_score_8000(p, &high_sum, &low_sum);

    // The pulses must exceed the quiet slots by the contrast (150 % = 1.5x, ~3.5 dB).
    // Largest product: 16 * 65535 * 300, which fits a signed 32-bit int.
    if (high_sum * 100 <= low_sum * contrast)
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
        (p[60] + p[61] + p[62] + p[63]) >= pulse_avg) {
        if (!allow_single || !preamble_single_8000(p, high_sum))
            return 0;
        *score_out = score;
        return 2;
    }

    *score_out = score;
    return 1;
}

static inline int preamble_valid_8000(const uint16_t *p, int *score_out, int contrast)
{
    if (p[1] + p[2] <= p[5] + p[6] || p[9] + p[10] <= p[13] + p[14])
        return 0;
    return preamble_confirm_8000(p, score_out, 0, contrast);
}

// Experimental fallback, reached only after the original detector rejected.
// Keep the adjacent-slot SNR and the exact two-pulse precheck. Trim only the eight
// individually vetoed slots, not the four adjacent slots used by the score.
static int preamble_single_8000(const uint16_t *p, int high)
{
    static const int quiet[8] = {16, 20, 24, 44, 48, 52, 56, 60};
    static const int pulse[4] = {0, 8, 28, 36};
    int avg = high >> 2, sum = 0, largest = 0, second = 0, vetoes = 0;
    for (int i = 0; i < 8; ++i) {
        int q = quiet[i];
        int v = p[q] + p[q+1] + p[q+2] + p[q+3];
        sum += v;
        vetoes += v >= avg;
        if (v > largest) {
            second = largest;
            largest = v;
        } else if (v > second) {
            second = v;
        }
    }
    // Exactly one original veto; no second elevated quiet slot, even if its
    // amplitude was just below the old veto. Products fit signed 32-bit int.
    if (vetoes != 1 || second * 2 >= avg)
        return 0;
    int trimmed = sum - largest; // seven quiet slot sums, no integer division
    for (int i = 0; i < 4; ++i) {
        int k = pulse[i];
        int v = p[k] + p[k+1] + p[k+2] + p[k+3];
        // Each pulse >= half the mean; each > 3 times trimmed quiet mean.
        // This rejects one giant pulse + three weak pulses. Applies ONLY here.
        if (v * 8 < high || v * 7 <= trimmed * 3)
            return 0;
    }
    return 1;
}

// Reserve nearby strict alignments (one full bit on either side). The
// fallback never advances the strict scan cursor after a decoded message;
// strict candidates farther away therefore retain their original opportunity.
static int preamble_strict_reserved_8000(const uint16_t *m, int j, int contrast)
{
    int begin = j > 8 ? j - 8 : 0;
    for (int k = begin; k <= j + 8; ++k) {
        int score;
        if (preamble_valid_8000(m + k, &score, contrast))
            return 1;
    }
    return 0;
}

// Exactly the two necessary comparisons above. No individual requirement
// on pulses 2 or 3. Last read is p[63+14], inside the normal lookahead.
static inline uint64_t precheck_mask_8000(const uint16_t *p)
{
    uint8_t pass[64];
    for (int i = 0; i < 64; ++i) {
        const uint16_t *s = p + i;
        pass[i] = (s[1] + s[2] > s[5] + s[6]) &
                  (s[9] + s[10] > s[13] + s[14]);
    }

    // Pack eight 0/1 bytes at a time. Each set byte contributes a
    // different bit to the top byte of the product, without carries.
    uint64_t mask = 0;
    for (int i = 0; i < 64; i += 8) {
        uint64_t bytes;
        memcpy(&bytes, pass + i, sizeof(bytes));
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        bytes = __builtin_bswap64(bytes);
#endif
        mask |= ((bytes * UINT64_C(0x0102040810204080)) >> 56) << i;
    }
    return mask;
}

static inline int slice_bit_8000(const uint16_t *p, int extra)
{
    int first_half  = (int)p[0] + (int)p[1] + (int)p[2] + (int)p[3];
    int second_half = (int)p[4] + (int)p[5] + (int)p[6] + (int)p[7];
    // Opposite half-bit weights cancel DC. Peak |diff| <= 8*65535,
    // so even the x4 confidence test below fits in a 32-bit int.
    return first_half - second_half + extra * (p[1] + p[2] - p[5] - p[6]);
}

static inline unsigned char slice_weighted_byte_8000(const uint16_t *p, int *conf_out, int *diff_out, int extra)
{
    unsigned char byte = 0;
    for (int b = 0; b < 8; b++) {
        int diff = slice_bit_8000(p, extra);
        if (diff_out) diff_out[b] = diff;
        conf_out[b] = (diff >= 0) ? diff : -diff;
        byte = (unsigned char)((byte << 1) | ((diff >= 0) ? 1 : 0));
        p += D8M_NUM_PHASES;
    }
    return byte;
}

// Select once per byte so the uniform loop needs no extra multiplication.
static inline unsigned char slice_byte_soft_8000(const uint16_t *p, int *conf_out, int *diff_out, int extra)
{
    if (!extra)
        return slice_weighted_byte_8000(p, conf_out, diff_out, 0);
    return slice_weighted_byte_8000(p, conf_out, diff_out, extra);
}

// Same half-bit weights as slice_bit_8000(). Given |A-B|, min(A,B) = (A+B-|A-B|)/2.
static inline int low_half_8000(const uint16_t *p, int margin, int extra)
{
    int centers = p[1] + p[2] + p[5] + p[6];
    return (p[0] + p[3] + p[4] + p[7] + (1 + extra) * centers - margin) / 2;
}

// Experimental phys6 (M6a_safe_r6) and --soft1-guard calibrated thresholds.
#define D8M_PHYS6_COL_EX_THRESH   680
#define D8M_PHYS6_COL_HI_MIN      950
#define D8M_PHYS6_U_SINGLE_MAX    250
#define D8M_PHYS6_U_JOINT_MAX     360
#define D8M_PHYS6_MAX_PAIR_RANK   6
#define D8M_PHYS6_MAX_WEAK_FRAME  16
#define D8M_SOFT1_GUARD_U_MAX     650

static inline int slice_bit_drop_max_8000(const uint16_t *p)
{
    int a0 = p[0], a1 = p[1], a2 = p[2], a3 = p[3], amax = a0;
    if (a1 > amax) amax = a1;
    if (a2 > amax) amax = a2;
    if (a3 > amax) amax = a3;
    int b0 = p[4], b1 = p[5], b2 = p[6], b3 = p[7], bmax = b0;
    if (b1 > bmax) bmax = b1;
    if (b2 > bmax) bmax = b2;
    if (b3 > bmax) bmax = b3;
    return (a0 + a1 + a2 + a3 - amax) - (b0 + b1 + b2 + b3 - bmax);
}

static inline int slice_bit_inner2_8000(const uint16_t *p)
{
    return ((int)p[1] + (int)p[2]) - ((int)p[5] + (int)p[6]);
}

static int quickselect_int_8000(int *arr, int n, int k)
{
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        int pivot = arr[lo + ((hi - lo) >> 1)];
        int i = lo, j = hi;
        while (i <= j) {
            while (arr[i] < pivot) i++;
            while (arr[j] > pivot) j--;
            if (i <= j) {
                int tmp = arr[i];
                arr[i] = arr[j];
                arr[j] = tmp;
                i++;
                j--;
            }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else break;
    }
    return arr[k];
}

// Conservative DO-260B semantic check on DF17/18 CA/CF and ME type/subtype
// used only by the experimental phys6 recovery paths.
static int df17_semantic_valid_8000(const unsigned char *msg)
{
    int df = msg[0] >> 3;
    int ca_cf = msg[0] & 7;
    if (df == 17 && (ca_cf == 1 || ca_cf == 2 || ca_cf == 3))
        return 0;
    if (df == 18 && ca_cf == 7)
        return 0;
    int tc = msg[4] >> 3;
    int sub = msg[4] & 7;
    if (tc == 25 || tc == 26 || tc == 27 || tc == 30)
        return 0;
    if (tc == 19 && (sub < 1 || sub > 4))
        return 0;
    if (tc == 23 && sub != 0 && sub != 7)
        return 0;
    if (tc == 24 && sub != 1)
        return 0;
    if (tc == 28 && sub != 1 && sub != 2)
        return 0;
    if ((tc == 29 || tc == 31) && sub > 1)
        return 0;
    return 1;
}

static int check_phys6_pair_gate_8000(const int u[MODES_LONG_MSG_BITS], int b0, int b1)
{
    int u0 = u[b0], u1 = u[b1];
    if (u0 > D8M_PHYS6_U_SINGLE_MAX || u1 > D8M_PHYS6_U_SINGLE_MAX)
        return 0;
    int joint = u0 + u1;
    if (joint > D8M_PHYS6_U_JOINT_MAX)
        return 0;

    int elig[107], nelig = 0;
    for (int k = 5; k < MODES_LONG_MSG_BITS; ++k) {
        if (u[k] <= D8M_PHYS6_U_SINGLE_MAX)
            elig[nelig++] = u[k];
    }
    if (nelig > D8M_PHYS6_MAX_WEAK_FRAME)
        return 0;

    int better_or_eq = 0;
    for (int i = 0; i < nelig; ++i) {
        int ui = elig[i];
        if (ui > joint) continue;
        for (int j = i + 1; j < nelig; ++j) {
            if (ui + elig[j] <= joint) {
                if (++better_or_eq > D8M_PHYS6_MAX_PAIR_RANK)
                    return 0;
            }
        }
    }
    return 1;
}

static int slice_df17_drop_max_known_8000(const uint16_t *data, unsigned char out[MODES_LONG_MSG_BYTES])
{
    unsigned char b0 = 0;
    for (int b = 0; b < 8; ++b)
        b0 = (unsigned char)((b0 << 1) | (slice_bit_drop_max_8000(data + b * 8) >= 0 ? 1 : 0));
    int df = b0 >> 3;
    if (df != 17 && df != 18)
        return 0;
    out[0] = b0;

    for (int i = 1; i < 4; ++i) {
        unsigned char byte = 0;
        const uint16_t *p = data + i * 64;
        for (int b = 0; b < 8; ++b)
            byte = (unsigned char)((byte << 1) | (slice_bit_drop_max_8000(p + b * 8) >= 0 ? 1 : 0));
        out[i] = byte;
    }
    uint32_t addr = ((uint32_t)out[1] << 16) | ((uint32_t)out[2] << 8) | out[3];
    if (!icaoFilterTest(addr))
        return 0;

    for (int i = 4; i < MODES_LONG_MSG_BYTES; ++i) {
        unsigned char byte = 0;
        const uint16_t *p = data + i * 64;
        for (int b = 0; b < 8; ++b)
            byte = (unsigned char)((byte << 1) | (slice_bit_drop_max_8000(p + b * 8) >= 0 ? 1 : 0));
        out[i] = byte;
    }
    return 1;
}

static int find_weakest_bits_8000(const int *conf, int *weak_bits_out, int max_weak,
                                  const uint16_t *shape, int extra)
{
    int64_t conf_sum = 0;
    const int repairable_bits = MODES_LONG_MSG_BITS - 5;
    for (int k = 5; k < MODES_LONG_MSG_BITS; k++) {
        conf_sum += conf[k];
    }
    int avg_conf = (int)(conf_sum / repairable_bits);
    if (avg_conf <= 0)
        return 0;

    if (max_weak < 2 || max_weak > D8M_SOFT_MAX)
        return 0;
    int low = 0;
    if (shape) {
        // At most 107 * 8 * 65535. Mean high = mean low + mean margin.
        for (int k = 5; k < MODES_LONG_MSG_BITS; k++)
            low += low_half_8000(shape + k * 8, conf[k], extra);
        low /= repairable_bits;
    }
    int best_conf[D8M_SOFT_MAX];
    for (int i = 0; i < max_weak; i++) {
        weak_bits_out[i] = -1;
        best_conf[i] = 0x7fffffff;
    }

    int found = 0;
    for (int k = 5; k < MODES_LONG_MSG_BITS; k++) {
        int c = conf[k];
        // A high low-half can signal a second pulse. Shape mode only
        // changes ranking. Overlap also admits a moderate margin in ME
        // if BOTH halves are high. Never enlarge eligibility in DF/CA,
        // ICAO or parity. Keep these new candidates behind weak bits.
        if (c * 4 > avg_conf) {
            if (Modes.soft2_shape != 2 || k < 32 || k >= 88 || c * 2 > avg_conf)
                continue;
            int excess = low_half_8000(shape + k * 8, c, extra) - low;
            if (4 * excess < 3 * avg_conf || excess + c < avg_conf)
                continue;
        } else if (shape && 2 * (low_half_8000(shape + k * 8, c, extra) - low) >= avg_conf) {
            c /= 4;
        }
        if (found < max_weak)
            found++;
        if (c >= best_conf[max_weak - 1])
            continue;
        int pos = max_weak - 1;
        while (pos > 0 && c < best_conf[pos - 1]) {
            best_conf[pos] = best_conf[pos - 1];
            weak_bits_out[pos] = weak_bits_out[pos - 1];
            pos--;
        }
        best_conf[pos] = c;
        weak_bits_out[pos] = k;
    }
    return found;
}

static inline int try_decode_phase_8000(struct mag_buf *mag, int j, int delta,
                                        unsigned char *msg, int msg_score, int corrected,
                                        struct modesMessage *mm, int *bit_start_out)
{
    int bit_start = j + 64 + delta;
    // A speculative long interpretation must never consume EOF padding.
    if (mag->end_of_input &&
        j + 64 + (delta > 0 ? delta : 0) + modesMessageLenByType(msg[0] >> 3) * D8M_NUM_PHASES >
            (int)Modes.trailing_samples + Modes.iq_bandmatch_active)
        return -2;
    int64_t preamble_idx = (int64_t)j + (int64_t)delta;
    if (Modes.iq_bandmatch_active) {
        // Symmetric 3-tap [1,2,1]/4 FIR in convert_sc16_iq_bandmatch has an exact
        // 1-sample group delay (125 ns at 8 Msps); shift timestamp back to RF arrival.
        preamble_idx -= 1;
    } else if (preamble_idx < 0) {
        preamble_idx = 0;
    }

    memset(mm, 0, sizeof(*mm));
    mm->score = msg_score;
    if (preamble_idx >= 0) {
        mm->timestampMsg = mag->sampleTimestamp + (uint64_t)preamble_idx * 12 / 8;
    } else {
        uint64_t back_ticks = (uint64_t)((-preamble_idx) * 12 + 7) / 8;
        mm->timestampMsg = (mag->sampleTimestamp > back_ticks) ? (mag->sampleTimestamp - back_ticks) : 0;
    }
    mm->sysTimestampMsg = mag->sysTimestamp;
    if (mm->timestampMsg >= mag->sampleTimestamp) {
        mm->sysTimestampMsg.tv_nsec += receiveclock_ns_elapsed(mag->sampleTimestamp, mm->timestampMsg);
    } else {
        mm->sysTimestampMsg.tv_nsec -= receiveclock_ns_elapsed(mm->timestampMsg, mag->sampleTimestamp);
    }
    normalize_timespec(&mm->sysTimestampMsg);

    int message_result = decodeModesMessageCorrected(mm, msg, corrected);
    if (message_result >= 0) {
        *bit_start_out = bit_start;
    }
    return message_result;
}

struct d8m_phase_candidates_8000 {
    unsigned char msg[3][MODES_LONG_MSG_BYTES];
    int bits[3];
    int conf[3][MODES_LONG_MSG_BITS];
    int diff[3][MODES_LONG_MSG_BITS];
    int sliced[3];
    int tried[3];
    int score[3];
};

struct d8m_candidate_state_8000 {
    int accepted;
    int winning_bit_start;
    int last_reject;
};

struct d8m_noise_state_8000 {
    int win_start;
    int win_end;
    int excl_cursor;
    uint64_t excl_scaled_power;
    uint64_t excl_count;
};

static int compute_phys_costs_8000(const struct d8m_phase_candidates_8000 *ph,
                                   const uint16_t *data, int extra,
                                   int cur_p, int include_header,
                                   int u_out[MODES_LONG_MSG_BITS])
{
    const int *conf = ph->conf[cur_p];
    const int *diff = ph->diff[cur_p];
    const int n = MODES_LONG_MSG_BITS - 5;
    int tmp_c[107], tmp_l[107], low_arr[MODES_LONG_MSG_BITS];

    for (int k = 5; k < MODES_LONG_MSG_BITS; ++k) {
        int c = conf[k];
        int lh = low_half_8000(data + k * 8, c, extra);
        low_arr[k] = lh;
        tmp_c[k - 5] = c;
        tmp_l[k - 5] = lh;
    }

    int D_rob = quickselect_int_8000(tmp_c, n, n / 2);
    int L_rob = quickselect_int_8000(tmp_l, n, n / 2);
    if (D_rob <= 0)
        return 0;

    if (include_header) {
        for (int k = 0; k < 5; ++k)
            low_arr[k] = low_half_8000(data + k * 8, conf[k], extra);
    }

    int xphase_ok = ph->sliced[0] && ph->sliced[1] && ph->sliced[2] &&
                    ph->bits[0] == MODES_LONG_MSG_BITS &&
                    ph->bits[1] == MODES_LONG_MSG_BITS &&
                    ph->bits[2] == MODES_LONG_MSG_BITS;

    const int col_span = 1000 - D8M_PHYS6_COL_EX_THRESH;
    int start_k = include_header ? 0 : 5;

    for (int k = start_k; k < MODES_LONG_MSG_BITS; ++k) {
        int c = conf[k];
        int u = (int)(((int64_t)c * 1000) / D_rob);
        if (u > 1000) u = 1000;

        // Dual-high collision excess (unbounded margin, full [5..111] incl. parity).
        int excess = low_arr[k] - L_rob;
        if (excess > 0) {
            int r_ex = (int)(((int64_t)excess * 1000) / D_rob);
            int r_hi = (int)(((int64_t)(excess + c) * 1000) / D_rob);
            if (r_ex >= D8M_PHYS6_COL_EX_THRESH && r_hi >= D8M_PHYS6_COL_HI_MIN) {
                int u_col = (r_ex >= 1000) ? 40 : (40 + ((1000 - r_ex) * 240) / col_span);
                if (u_col < u) u = u_col;
            } else if (r_ex >= 500 && u <= 250) {
                u /= 2;
            }
        }

        // Intra-half spike / partial-chip sign reversal.
        const uint16_t *bp = data + k * 8;
        int s_orig = (diff[k] >= 0);
        int d_trim = slice_bit_drop_max_8000(bp);
        int d_in2  = slice_bit_inner2_8000(bp);
        if ((d_trim >= 0) != s_orig) {
            if (35 < u) u = 35;
        } else if ((d_in2 >= 0) != s_orig) {
            if (80 < u) u = 80;
        } else {
            int a_trim = d_trim >= 0 ? d_trim : -d_trim;
            if (c * 4 > D_rob && a_trim * 4 < c && 110 < u)
                u = 110;
        }

        // Cross-phase instability boost on already-fragile bits only.
        if (xphase_ok && u <= 320) {
            int byte_i = k >> 3;
            unsigned char mask = (unsigned char)(1u << (7 - (k & 7)));
            int b_cur = (ph->msg[cur_p][byte_i] & mask) != 0;
            for (int q = 0; q < 3; ++q) {
                if (q != cur_p && (((ph->msg[q][byte_i] & mask) != 0) != b_cur)) {
                    u = (u * 75) / 100;
                    break;
                }
            }
        }

        u_out[k] = u;
    }
    return 1;
}

// Experimental opt-in physical confidence guard on 8 MHz DF17/18 1-bit repairs.
// Rejects blind 1-bit flips on strongly supported bits (u > D8M_SOFT1_GUARD_U_MAX).
static int apply_soft1_guard_8000(const struct d8m_phase_candidates_8000 *ph,
                                  const uint16_t *m, int j, int delta, int extra,
                                  int p, int msg_score)
{
    int df = ph->msg[p][0] >> 3;
    if (ph->bits[p] != MODES_LONG_MSG_BITS || (df != 17 && df != 18) ||
        (msg_score != 700 && msg_score != 900))
        return msg_score;

    uint32_t syn = modesChecksum((uint8_t *)ph->msg[p], MODES_LONG_MSG_BITS);
    int bfix = modesChecksumLookup1_112(syn);
    if (bfix < 5)
        return msg_score;

    int u[MODES_LONG_MSG_BITS];
    if (!compute_phys_costs_8000(ph, m + j + 64 + delta, extra, p, 0, u) ||
        u[bfix] > D8M_SOFT1_GUARD_U_MAX)
        return -2;

    return msg_score;
}

// Slice one phase-aligned candidate into bytes and keep each bit's confidence
// margin (and signed diff when physical soft scoring is enabled).
static void slice_phase_candidate_8000(const uint16_t *m, int j, int delta, int extra,
                                       unsigned char *msg, int *bits_out,
                                       int *conf, int *diff)
{
    int bit_start = j + 64 + delta;
    const uint16_t *dptr = &m[bit_start];

    unsigned char first_byte = slice_byte_soft_8000(dptr, &conf[0], diff ? &diff[0] : NULL, extra);
    msg[0] = first_byte;
    dptr += 8 * D8M_NUM_PHASES;

    int msg_bits = modesMessageLenByType(first_byte >> 3);
    *bits_out = msg_bits;
    int msg_bytes = msg_bits / 8;

    for (int i = 1; i < msg_bytes; i++) {
        msg[i] = slice_byte_soft_8000(dptr, &conf[i * 8], diff ? &diff[i * 8] : NULL, extra);
        dptr += 8 * D8M_NUM_PHASES;
    }
}

// Decode candidates on the native phases (0, -1, +1). A clean known-ICAO
// candidate with score >= 1600 may fast-exit; all other candidates are tried
// in descending score order while preserving phase order on ties.
static void decode_native_phases_8000(struct mag_buf *mag, const uint16_t *m, int j,
                                      int extra, int strict, int need_diff,
                                      struct d8m_phase_candidates_8000 *ph,
                                      struct modesMessage *mm,
                                      struct d8m_candidate_state_8000 *state)
{
    state->accepted = 0;
    state->winning_bit_start = 0;
    state->last_reject = 0;
    for (int p = 0; p < 3; p++) {
        ph->sliced[p] = 0;
        ph->tried[p] = 0;
        ph->score[p] = -1;
    }
    memset(ph->bits, 0, sizeof(ph->bits));

    // Pass 1: score phases and keep the best candidate before decoding.
    // Only take the fast exit when a clean known-ICAO score (>= 1600) is
    // definitively validated by decodeModesMessage().
    for (int p = 0; p < 3; p++) {
        int delta = d8m_phase_offsets[p];
        slice_phase_candidate_8000(m, j, delta, extra, ph->msg[p], &ph->bits[p],
                                   ph->conf[p], need_diff ? ph->diff[p] : NULL);
        ph->sliced[p] = 1;

        // A relaxed preamble may only recover an intact DF17/18 for an
        // already-known ICAO. No added correction attempts or new ICAOs.
        if (!strict) {
            int df = ph->msg[p][0] >> 3;
            uint32_t addr = ((uint32_t)ph->msg[p][1] << 16) |
                            ((uint32_t)ph->msg[p][2] << 8) | ph->msg[p][3];
            if ((df != 17 && df != 18) || modesChecksum(ph->msg[p], ph->bits[p]) ||
                !icaoFilterTest(addr))
                continue;
        }

        int msg_score = scoreModesMessage(ph->msg[p], ph->bits[p]);
        if (Modes.soft1_guard && strict)
            msg_score = apply_soft1_guard_8000(ph, m, j, delta, extra, p, msg_score);
        ph->score[p] = msg_score;
        if (msg_score < 0)
            continue;

        if (msg_score >= 1600) {
            ph->tried[p] = 1;
            int message_result = try_decode_phase_8000(mag, j, delta, ph->msg[p],
                                                       msg_score, 0, mm,
                                                       &state->winning_bit_start);
            if (message_result >= 0) {
                Modes.stats_current.demod_accepted[mm->correctedbits]++;
                state->accepted = 1;
                break;
            }
            if (state->last_reject == 0)
                state->last_reject = message_result;
        }
    }

    // If no fast-exit candidate succeeded, submit remaining scored candidates
    // in descending score order (ties preserve phase order: 0, -1, +1).
    while (!state->accepted) {
        int best_p = -1;
        int best_score = -1;
        for (int p = 0; p < 3; p++) {
            if (ph->sliced[p] && !ph->tried[p] && ph->score[p] > best_score) {
                best_score = ph->score[p];
                best_p = p;
            }
        }
        if (best_p < 0)
            break;

        ph->tried[best_p] = 1;
        int message_result = try_decode_phase_8000(mag, j, d8m_phase_offsets[best_p],
                                                   ph->msg[best_p], best_score, 0, mm,
                                                   &state->winning_bit_start);
        if (message_result >= 0) {
            Modes.stats_current.demod_accepted[mm->correctedbits]++;
            state->accepted = 1;
        } else if (state->last_reject == 0) {
            state->last_reject = message_result;
        }
    }
}

// Experimental phys6 pre-CRC re-slicer (3-phase majority + drop-max impulse filter).
// Active only with --fix --fix-soft2 --soft2-8m phys6 on strict, known-ICAO frames.
static void recover_reslice_phys6_8000(struct mag_buf *mag, const uint16_t *m, int j,
                                       int phys6, int strict, int soft_allowed,
                                       int *soft_retry_at, int *header_retry_at,
                                       const struct d8m_phase_candidates_8000 *ph,
                                       struct modesMessage *mm,
                                       struct d8m_candidate_state_8000 *state)
{
    if (!phys6 || !strict || state->accepted || !Modes.check_crc || Modes.nfix_crc < 1 ||
        !Modes.fix_soft2 || !soft_allowed || j < *soft_retry_at)
        return;

    unsigned char rs_winner[MODES_LONG_MSG_BYTES];
    int rs_valid = 0;

    if (ph->sliced[0] && ph->sliced[1] && ph->sliced[2] &&
        ph->bits[0] == MODES_LONG_MSG_BITS &&
        ph->bits[1] == MODES_LONG_MSG_BITS &&
        ph->bits[2] == MODES_LONG_MSG_BITS) {
        unsigned char maj[MODES_LONG_MSG_BYTES];
        for (int i = 0; i < MODES_LONG_MSG_BYTES; ++i)
            maj[i] = (unsigned char)((ph->msg[0][i] & ph->msg[1][i]) |
                                     (ph->msg[0][i] & ph->msg[2][i]) |
                                     (ph->msg[1][i] & ph->msg[2][i]));
        int df = maj[0] >> 3;
        if ((df == 17 || df == 18) &&
            memcmp(maj, ph->msg[0], MODES_LONG_MSG_BYTES) != 0 &&
            memcmp(maj, ph->msg[1], MODES_LONG_MSG_BYTES) != 0 &&
            memcmp(maj, ph->msg[2], MODES_LONG_MSG_BYTES) != 0) {
            uint32_t addr = ((uint32_t)maj[1] << 16) | ((uint32_t)maj[2] << 8) | maj[3];
            if (icaoFilterTest(addr) && modesChecksum(maj, MODES_LONG_MSG_BITS) == 0 &&
                df17_semantic_valid_8000(maj)) {
                memcpy(rs_winner, maj, MODES_LONG_MSG_BYTES);
                rs_valid = 1;
            }
        }
    }

    unsigned char dm[MODES_LONG_MSG_BYTES];
    if (slice_df17_drop_max_known_8000(m + j + 64, dm) &&
        modesChecksum(dm, MODES_LONG_MSG_BITS) == 0 &&
        df17_semantic_valid_8000(dm)) {
        if (!rs_valid) {
            memcpy(rs_winner, dm, MODES_LONG_MSG_BYTES);
            rs_valid = 1;
        } else if (memcmp(rs_winner, dm, MODES_LONG_MSG_BYTES) != 0) {
            rs_valid = 0;
            *soft_retry_at = *header_retry_at = j + 3;
        }
    }

    if (rs_valid) {
        int sc = scoreModesMessage(rs_winner, MODES_LONG_MSG_BITS);
        if (sc >= 0 && try_decode_phase_8000(mag, j, 0, rs_winner,
                                             sc / 2, 1, mm,
                                             &state->winning_bit_start) >= 0) {
            if (Modes.net_verbatim && ph->sliced[0])
                memcpy(mm->verbatim, ph->msg[0], MODES_LONG_MSG_BYTES);
            Modes.stats_current.demod_accepted[1]++;
            state->accepted = 1;
        }
    }
}

// Pass 2: Syndrome-first O(1) soft-decision 2-bit recovery on DF17/DF18.
// For existing modes (legacy, margin4/5/6, shape4/5/6, overlap4/5/6), checking
// the unique 2-bit syndrome hash table first skips weak-bit ranking on ~99.97%
// of uncorrectable frames without altering decoded messages or rejection stats.
// Experimental phys6 mode uses physical bit costs + pair ranking instead.
static void recover_soft2_8000(struct mag_buf *mag, const uint16_t *m, int j, int extra,
                               int strict, int soft_allowed, int experiment, int phys6, int limit,
                               int *soft_retry_at, int *header_retry_at,
                               struct d8m_phase_candidates_8000 *ph,
                               struct modesMessage *mm,
                               struct d8m_candidate_state_8000 *state)
{
    if (!strict || state->accepted || !Modes.check_crc || Modes.nfix_crc < 1 ||
        !Modes.fix_soft2 || !soft_allowed || j < *soft_retry_at)
        return;

    unsigned char winner_msg[MODES_LONG_MSG_BYTES];
    int winner = -1, winner_score = 0;
    for (int p = 0; p < 3; p++) {
        if (!ph->sliced[p])
            continue;
        int msgtype = ph->msg[p][0] >> 3;
        if (ph->bits[p] != MODES_LONG_MSG_BITS || (msgtype != 17 && msgtype != 18))
            continue;

        int b0 = -1, b1 = -1;
        uint32_t raw_crc = modesChecksum(ph->msg[p], MODES_LONG_MSG_BITS);
        if (!modesChecksumLookup2_112(raw_crc, &b0, &b1))
            continue;

        if (!phys6) {
            int weak_bits[D8M_SOFT_MAX];
            const uint16_t *shape = Modes.soft2_shape ? m + j + 64 + d8m_phase_offsets[p] : NULL;
            int nweak = find_weakest_bits_8000(ph->conf[p], weak_bits, limit, shape, extra);
            if (nweak < 2)
                continue;
            int got0 = 0, got1 = 0;
            for (int wi = 0; wi < nweak; ++wi) {
                if (weak_bits[wi] == b0) got0 = 1;
                if (weak_bits[wi] == b1) got1 = 1;
            }
            if (!got0 || !got1)
                continue;
        }

        unsigned char fixed_msg[MODES_LONG_MSG_BYTES];
        memcpy(fixed_msg, ph->msg[p], MODES_LONG_MSG_BYTES);
        fixed_msg[b0 >> 3] ^= (unsigned char)(1u << (7 - (b0 & 7)));
        fixed_msg[b1 >> 3] ^= (unsigned char)(1u << (7 - (b1 & 7)));

        if (experiment && modesChecksum(fixed_msg, MODES_LONG_MSG_BITS))
            continue;

        // Require the target ICAO to already be known in icaoFilter (even if addr was not modified).
        uint32_t addr2 = ((uint32_t)fixed_msg[1] << 16) |
                         ((uint32_t)fixed_msg[2] << 8) |
                         (uint32_t)fixed_msg[3];
        if (!icaoFilterTest(addr2)) {
            if (state->last_reject == 0)
                state->last_reject = -1;
            continue;
        }

        if (phys6) {
            if (!df17_semantic_valid_8000(fixed_msg))
                continue;
            int u[MODES_LONG_MSG_BITS];
            if (!compute_phys_costs_8000(ph, m + j + 64 + d8m_phase_offsets[p], extra, p, 0, u) ||
                !check_phys6_pair_gate_8000(u, b0, b1))
                continue;
        }

        int fixed_score = scoreModesMessage(fixed_msg, MODES_LONG_MSG_BITS);
        if (fixed_score < 0)
            continue;

        if (experiment) {
            // Compare before decoding (which can change state).
            if (winner < 0) {
                memcpy(winner_msg, fixed_msg, sizeof(winner_msg));
                winner = p;
                winner_score = fixed_score;
            } else if (memcmp(winner_msg, fixed_msg, sizeof(winner_msg))) {
                winner = -1;
                *soft_retry_at = *header_retry_at = j + 3;
                break;
            }
            continue;
        }

        int message_result = try_decode_phase_8000(mag, j, d8m_phase_offsets[p], fixed_msg,
                                                   fixed_score / 3, 2, mm,
                                                   &state->winning_bit_start);
        if (message_result >= 0) {
            if (Modes.net_verbatim)
                memcpy(mm->verbatim, ph->msg[p], MODES_LONG_MSG_BYTES);
            Modes.stats_current.demod_accepted[2]++;
            state->accepted = 1;
            break;
        }

        if (state->last_reject == 0)
            state->last_reject = message_result;
    }

    if (winner >= 0 &&
        try_decode_phase_8000(mag, j, d8m_phase_offsets[winner], winner_msg,
                              winner_score / 3, 2, mm,
                              &state->winning_bit_start) >= 0) {
        if (Modes.net_verbatim)
            memcpy(mm->verbatim, ph->msg[winner], sizeof(winner_msg));
        Modes.stats_current.demod_accepted[2]++;
        state->accepted = 1;
    }
}

// Last resort after native and soft2 handling: try changing exactly one top
// DF bit to recover a DF17 header. In experimental phys6 mode with
// --fix-soft2, also allows one guarded body bit repair (header+1).
static void recover_df_header_8000(struct mag_buf *mag, const uint16_t *m, int j, int extra,
                                   int strict, int phys6, int soft_allowed, int need_diff,
                                   int *header_retry_at,
                                   struct d8m_phase_candidates_8000 *ph,
                                   struct modesMessage *mm,
                                   struct d8m_candidate_state_8000 *state)
{
    if (!strict || state->accepted || !Modes.check_crc || Modes.nfix_crc < 1 ||
        j < *header_retry_at)
        return;

    unsigned char fixed[MODES_LONG_MSG_BYTES];
    int winner = -1;
    int winner_bits_fixed = 0;
    for (int p = 0; p < 3; p++) {
        unsigned char *raw = ph->msg[p];
        int diff = (raw[0] >> 3) ^ 17;
        if (!diff || (diff & (diff - 1)))
            continue;

        uint32_t addr = (raw[1] << 16) | (raw[2] << 8) | raw[3];
        if (!icaoFilterTest(addr))
            continue;

        // Only DF1 was sliced short. The scan bound reserves a full
        // long frame at every phase, including the +1 sample offset.
        if (ph->bits[p] == MODES_SHORT_MSG_BITS) {
            const uint16_t *data = m + j + 64 + d8m_phase_offsets[p];
            for (int i = MODES_SHORT_MSG_BYTES; i < MODES_LONG_MSG_BYTES; i++)
                raw[i] = slice_byte_soft_8000(data + i * 8 * D8M_NUM_PHASES,
                                              ph->conf[p] + i * 8,
                                              need_diff ? ph->diff[p] + i * 8 : NULL, extra);
            ph->bits[p] = MODES_LONG_MSG_BITS;
        }

        // Recheck the exact 112-bit word; in default modes only the single
        // differing DF bit is allowed to change.
        unsigned char candidate[MODES_LONG_MSG_BYTES];
        memcpy(candidate, raw, sizeof(candidate));
        candidate[0] ^= diff << 3;
        uint32_t syn = modesChecksum(candidate, MODES_LONG_MSG_BITS);
        int nfix = 1;
        if (syn != 0) {
            if (!phys6 || !Modes.fix_soft2 || !soft_allowed)
                continue;
            int b1 = modesChecksumLookup1_112(syn);
            if (b1 < 5)
                continue;
            int hbit = 4 - __builtin_ctz((unsigned)diff);
            int u[MODES_LONG_MSG_BITS];
            if (!compute_phys_costs_8000(ph, m + j + 64 + d8m_phase_offsets[p], extra, p, 1, u))
                continue;
            if (u[hbit] > D8M_PHYS6_U_SINGLE_MAX || u[b1] > D8M_PHYS6_U_SINGLE_MAX ||
                u[hbit] + u[b1] > D8M_PHYS6_U_JOINT_MAX)
                continue;
            int nweak_hdr = 0;
            for (int k = 0; k < MODES_LONG_MSG_BITS; ++k) {
                if (u[k] <= D8M_PHYS6_U_SINGLE_MAX) nweak_hdr++;
            }
            if (nweak_hdr > D8M_PHYS6_MAX_WEAK_FRAME)
                continue;
            candidate[b1 >> 3] ^= (unsigned char)(1u << (7 - (b1 & 7)));
            uint32_t addr2 = ((uint32_t)candidate[1] << 16) |
                             ((uint32_t)candidate[2] << 8) |
                             (uint32_t)candidate[3];
            if (!icaoFilterTest(addr2) || !df17_semantic_valid_8000(candidate))
                continue;
            nfix = 2;
        }
        if (winner >= 0) {
            if (memcmp(candidate, fixed, sizeof(fixed))) {
                // Adjacent scan positions share phases j-1..j+1.
                // Suppress only header retries on overlapping windows.
                *header_retry_at = j + 3;
                winner = -1; // conflicting valid repairs
                break;
            }
            if (nfix < winner_bits_fixed)
                winner_bits_fixed = nfix;
            continue;
        }
        memcpy(fixed, candidate, sizeof(fixed));
        winner = p;
        winner_bits_fixed = nfix;
    }

    if (winner >= 0) {
        // Known DF17 score divided by two for 1-bit header, or four for header+1.
        int sc = (winner_bits_fixed == 1) ? 900 : 450;
        int result = try_decode_phase_8000(mag, j, d8m_phase_offsets[winner], fixed,
                                           sc, winner_bits_fixed, mm, &state->winning_bit_start);
        if (result >= 0) {
            if (Modes.net_verbatim)
                memcpy(mm->verbatim, ph->msg[winner], sizeof(fixed));
            Modes.stats_current.demod_accepted[winner_bits_fixed]++;
            state->accepted = 1;
        }
    }
}

// Wide outer phases (+/-2) are tried only after every native interpretation
// and repair failed. They can only accept a clean DF17 with a known ICAO and
// must agree on both sides when both sides decode.
static void recover_wide_phases_8000(struct mag_buf *mag, const uint16_t *m, int j, int extra,
                                     int wide, int strict, int *header_retry_at,
                                     struct d8m_phase_candidates_8000 *ph,
                                     struct modesMessage *mm,
                                     struct d8m_candidate_state_8000 *state)
{
    if (!wide || !strict || state->accepted || j < *header_retry_at)
        return;

    int winner = -1;
    for (int p = 0; p < 2; ++p) {
        const uint16_t *data = m + j + 64 + (p ? 2 : -2);
        unsigned char *raw = ph->msg[p];
        Modes.stats_current.wide_trials++;
        raw[0] = slice_byte_soft_8000(data, ph->conf[p], NULL, extra);
        if ((raw[0] >> 3) != 17)
            continue;
        for (int i = 1; i < MODES_LONG_MSG_BYTES; ++i)
            raw[i] = slice_byte_soft_8000(data + i * 64, ph->conf[p] + i * 8, NULL, extra);
        uint32_t addr = (raw[1] << 16) | (raw[2] << 8) | raw[3];
        if (modesChecksum(raw, MODES_LONG_MSG_BITS) || !icaoFilterTest(addr))
            continue;
        if (winner < 0) {
            winner = p;
        } else if (memcmp(raw, ph->msg[winner], MODES_LONG_MSG_BYTES)) {
            Modes.stats_current.wide_conflicts++;
            winner = -1;
        }
    }
    if (winner >= 0) {
        unsigned char *raw = ph->msg[winner];
        int score = scoreModesMessage(raw, MODES_LONG_MSG_BITS);
        if (score >= 0 && try_decode_phase_8000(mag, j, winner ? 2 : -2, raw,
                                                score, 0, mm,
                                                &state->winning_bit_start) >= 0) {
            Modes.stats_current.wide_accepted++;
            Modes.stats_current.demod_accepted[0]++;
            state->accepted = 1;
        }
    }
}

// Exclude preamble + data clipped to the exact mag->total_power window:
// [Modes.trailing_samples, Modes.trailing_samples + mag->length).
// Because j advances monotonically, clamping to noise->excl_cursor yields the exact union.
static void update_noise_exclusion_8000(struct d8m_noise_state_8000 *noise,
                                        const uint16_t *m, int winning_bit_start,
                                        int sample_end)
{
    int excl_start = winning_bit_start - 64;
    if (excl_start < noise->win_start)
        excl_start = noise->win_start;
    int excl_end = sample_end;
    if (excl_end > noise->win_end)
        excl_end = noise->win_end;
    if (excl_start < noise->excl_cursor)
        excl_start = noise->excl_cursor;
    if (excl_end > excl_start) {
        for (int k = excl_start; k < excl_end; ++k) {
            uint32_t mag_sample = m[k];
            noise->excl_scaled_power += (uint64_t)mag_sample * (uint64_t)mag_sample;
        }
        noise->excl_count += (uint64_t)(excl_end - excl_start);
        noise->excl_cursor = excl_end;
    }
}

// Record accepted-message power/noise statistics, hand the message to the
// decoder pipeline, and advance the scan cursor past most of its payload while
// leaving the final 16 bits in view for overlapping preambles.
static void emit_accepted_message_8000(struct mag_buf *mag, const uint16_t *m, int mlen,
                                       struct modesMessage *mm, int winning_bit_start,
                                       struct d8m_noise_state_8000 *noise,
                                       int strict, int *single_until,
                                       int *scan_j, int *block_end)
{
    if (!mm->addr)
        return;

    int signal_len = mm->msgbits * D8M_NUM_PHASES;
    int sample_start = winning_bit_start;
    int sample_end = sample_start + signal_len;
    if (sample_start < 0) sample_start = 0;
    int available = mlen + (int)Modes.trailing_samples + (mag->end_of_input && Modes.iq_bandmatch_active);
    if (sample_end > available)
        sample_end = available;

    uint64_t scaled_signal_power = 0;
    int samples_measured = 0;
    for (int k = sample_start; k < sample_end; ++k) {
        uint32_t mag_sample = m[k];
        scaled_signal_power += (uint64_t)mag_sample * (uint64_t)mag_sample;
        samples_measured++;
    }

    if (samples_measured > 0) {
        double signal_power = scaled_signal_power / 65535.0 / 65535.0;
        mm->signalLevel = signal_power / samples_measured;
        Modes.stats_current.signal_power_sum += signal_power;
        Modes.stats_current.signal_power_count += samples_measured;

        if (mm->signalLevel > Modes.stats_current.peak_signal_power)
            Modes.stats_current.peak_signal_power = mm->signalLevel;
        if (mm->signalLevel > 0.50119)
            Modes.stats_current.strong_signal_count++; // signal power above -3dBFS
    }

    if (Modes.measure_noise && mag->total_power > 0)
        update_noise_exclusion_8000(noise, m, winning_bit_start, sample_end);

    if (mm->msgtype == 17 && mm->correctedbits >= 0 && mm->correctedbits <= 2)
        Modes.stats_current.df17_8m[mm->correctedbits]++;
    useModesMessage(mm);

    // Skip most of the decoded message while leaving the final 16 bits (128 samples / 16 us)
    // in view so an overlapping preamble at the tail can still be detected.
    int skip_to = winning_bit_start + signal_len - (D8M_POST_MSG_REWIND_BITS * D8M_NUM_PHASES) - 1;
    if (!strict) {
        *single_until = winning_bit_start + signal_len;
    } else if (skip_to > *scan_j) {
        *scan_j = skip_to;
        *block_end = 0; // Restart at the exact post-message position.
    }
}

static void finish_noise_measurement_8000(struct mag_buf *mag, int mlen,
                                          const struct d8m_noise_state_8000 *noise)
{
    if (Modes.measure_noise && mag->total_power > 0 && mlen > 0) {
        if ((uint64_t)mlen > noise->excl_count) {
            uint64_t noise_samples = (uint64_t)mlen - noise->excl_count;
            double excl_power = noise->excl_scaled_power / 65535.0 / 65535.0;
            double noise_power = mag->total_power - excl_power;
            if (noise_power > 0.0) {
                Modes.stats_current.noise_power_sum += noise_power;
                Modes.stats_current.noise_power_count += noise_samples;
            }
        }
    }
}

/*
 * ============================================================================
 * Chosen 8 MHz Weak-Signal Preamble Detector: P5_iq_hybrid (opt-in)
 *   - Paired with 8 MHz SC16 Q15 DC blocker + [1,2,1]/4 coherent I/Q pre-filter
 *     in convert.c.
 *   - O(1) modular uint32_t prefix sum S[n].
 *   - Stage 1: 64-sample zero-mean Winsorized matched filter C64_rob +
 *     division-free GO-L1-CFAR (7x-scaled internal trimmed MAD + causal
 *     burst-immune 64-sample block MAD tracker) + soft 2nd-slot guard.
 *   - Stage 2 (weak Tier B only): early 8-bit Manchester PPM contrast M8 +
 *     valid Mode-S DF gate (including 1-bit DF17 neighbors) + joint test.
 *   - Symmetric +1/+2 local peak lock.
 * ============================================================================
 */

static uint32_t *d8m_prefix_buf = NULL;
static size_t d8m_prefix_cap = 0;

static uint32_t *ensure_prefix_sum_8000(const uint16_t *m, int total_len)
{
    size_t need = (size_t)total_len + 1u;
    if (need > d8m_prefix_cap) {
        uint32_t *nb = realloc(d8m_prefix_buf, need * sizeof(uint32_t));
        if (!nb)
            return NULL;
        d8m_prefix_buf = nb;
        d8m_prefix_cap = need;
    }
    uint32_t acc = 0;
    d8m_prefix_buf[0] = 0;
    for (int i = 0; i < total_len; ++i) {
        acc += (uint32_t)m[i];
        d8m_prefix_buf[i + 1] = acc;
    }
    return d8m_prefix_buf;
}

#define D8M_BOX4(S, idx)  ((int)((uint32_t)((S)[(idx) + 4] - (S)[(idx)])))
#define D8M_WIN64(S, idx) ((int)((uint32_t)((S)[(idx) + 64] - (S)[(idx)])))

// Bitmask of valid Mode-S DFs (0,4,5,11,16,17,18,20,21) plus 1-bit neighbors of DF17 (1,16,19,21,25)
#define D8M_VALID_DF_MASK ( (1u << 0)  | (1u << 1)  | (1u << 4)  | (1u << 5)  | \
                            (1u << 11) | (1u << 16) | (1u << 17) | (1u << 18) | \
                            (1u << 19) | (1u << 20) | (1u << 21) | (1u << 25) )

// Fast Winsorized 4-pulse extraction (zero quiet-slot reads until c64_rob passes).
static inline int winsor_c64_8000(const uint32_t *S, int j,
                                  int p_out[4], int *h_rob_out, int *q12_out)
{
    int p0 = D8M_BOX4(S, j);
    int p1 = D8M_BOX4(S, j + 8);
    int p2 = D8M_BOX4(S, j + 28);
    int p3 = D8M_BOX4(S, j + 36);
    p_out[0] = p0; p_out[1] = p1; p_out[2] = p2; p_out[3] = p3;

    int a_hi = p0 > p1 ? p0 : p1, a_lo = p0 > p1 ? p1 : p0;
    int b_hi = p2 > p3 ? p2 : p3, b_lo = p2 > p3 ? p3 : p2;
    int pmax = a_hi > b_hi ? a_hi : b_hi;
    int mid1 = a_hi > b_hi ? b_hi : a_hi;
    int mid2 = a_lo > b_lo ? a_lo : b_lo;
    int p2nd = mid1 > mid2 ? mid1 : mid2;

    int h_raw = p0 + p1 + p2 + p3;
    int cap = p2nd + (p2nd >> 1);
    int h_rob = (pmax > cap) ? (h_raw - pmax + cap) : h_raw;

    int w64 = D8M_WIN64(S, j);
    int q12 = w64 - h_raw;
    *h_rob_out = h_rob;
    *q12_out = q12;
    return 3 * h_rob - q12;
}

// Extract trimmed 7-slot distant quiet floor & zero-division 7x-scaled L1 MAD.
static inline void extract_quiet7_8000(const uint32_t *S, int j,
                                       const int p[4],
                                       int *q7_trim_out, int *q8_2nd_out,
                                       int *q7_mad7_out, int *pulses_above_out)
{
    static const int qoff[8] = { 16, 20, 24, 44, 48, 52, 56, 60 };
    int qv[8];
    int q8_sum = 0, q8_max = -1, q8_2nd = -1;
    for (int k = 0; k < 8; ++k) {
        int v = D8M_BOX4(S, j + qoff[k]);
        qv[k] = v;
        q8_sum += v;
        int smaller = v < q8_max ? v : q8_max;
        q8_2nd = smaller > q8_2nd ? smaller : q8_2nd;
        q8_max = v > q8_max ? v : q8_max;
    }
    int q7_trim = q8_sum - q8_max;
    *q7_trim_out = q7_trim;
    *q8_2nd_out = q8_2nd;
    *pulses_above_out = (p[0] * 7 > q7_trim) + (p[1] * 7 > q7_trim) +
                        (p[2] * 7 > q7_trim) + (p[3] * 7 > q7_trim);

    int mad7 = 0;
    for (int k = 0; k < 8; ++k) {
        int d = 7 * qv[k] - q7_trim;
        mad7 += (d >= 0) ? d : -d;
    }
    // Remove one maximum after summing all eight deviations. Its
    // deviation is nonnegative since the other seven are <= q8_max.
    *q7_mad7_out = mad7 - (7 * q8_max - q7_trim);
}

static inline uint64_t pack64_bytes_8000(const uint8_t pass[64])
{
    uint64_t mask = 0;
    for (int i = 0; i < 64; i += 8) {
        uint64_t bytes;
        memcpy(&bytes, pass + i, sizeof(bytes));
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        bytes = __builtin_bswap64(bytes);
#endif
        mask |= ((bytes * UINT64_C(0x0102040810204080)) >> 56) << i;
    }
    return mask;
}

static inline uint64_t precheck_mf64_c64_mask_8000(const uint32_t *S, int j, int min_c64)
{
    uint8_t pass[64];
    for (int i = 0; i < 64; ++i) {
        int k = j + i;
        int h = D8M_BOX4(S, k) + D8M_BOX4(S, k + 8) +
                D8M_BOX4(S, k + 28) + D8M_BOX4(S, k + 36);
        int w = D8M_WIN64(S, k);
        pass[i] = (uint8_t)((4 * h - w) > min_c64);
    }
    return pack64_bytes_8000(pass);
}

// Causal burst-immune block L1 dispersion tracker (7x-scaled MAD, zero division)
// plus contiguous-buffer cursor handoff to prevent scan-boundary duplicates.
struct d8m_cfar_tracker {
    int bg_mad7_q8;          // EWMA of 7x-scaled trimmed 7-slot L1 MAD in Q8
    int consec_high;
    int initialized;
    uint64_t expected_next_ts;
    int carry_skip;          // Samples past previous contiguous buffer end already covered
};

static inline int block_mad7_scaled_8000(const uint32_t *S, int j)
{
    int v[8], sum = 0, vmax = -1;
    for (int k = 0; k < 8; ++k) {
        int x = D8M_BOX4(S, j + k * 8);
        v[k] = x;
        sum += x;
        vmax = x > vmax ? x : vmax;
    }
    int trim = sum - vmax;
    int mad7 = 0;
    for (int k = 0; k < 8; ++k) {
        int d = 7 * v[k] - trim;
        mad7 += (d >= 0) ? d : -d;
    }
    // Same one-maximum trim as extract_quiet7_8000, including ties.
    return mad7 - (7 * vmax - trim);
}

static inline void cfar_tracker_update_8000(struct d8m_cfar_tracker *tr,
                                            const uint32_t *S, int j)
{
    int mad7 = block_mad7_scaled_8000(S, j);
    if (!tr->initialized) {
        tr->bg_mad7_q8 = (mad7 > 56 ? mad7 : 56) << 8;
        tr->consec_high = 0;
        tr->initialized = 1;
        return;
    }
    int cur = tr->bg_mad7_q8 >> 8;
    if (mad7 <= cur * 2 + 112) {
        tr->bg_mad7_q8 += ((mad7 << 8) - tr->bg_mad7_q8) >> 4;
        tr->consec_high = 0;
    } else if (++tr->consec_high >= 6) {
        tr->bg_mad7_q8 += ((mad7 << 8) - tr->bg_mad7_q8) >> 2;
    }
}

// How far to move the noise margins below, in 1/32, when the contrast is not the default.
static inline int noise_margin_step_8000(int contrast)
{
    return (contrast - D8M_PREAMBLE_CONTRAST_DEFAULT) * 32 / 100;
}

// Two-stage hybrid validator: Stage 1 MF64+GO-L1-CFAR + Stage 2 Early-8-bit M8 & DF gate.
static inline int confirm_p5_hybrid_8000(const uint32_t *S, int j, int contrast,
                                         int bg_mad7, int *score_out)
{
    int p[4], h_rob, q12;
    int c64_rob = winsor_c64_8000(S, j, p, &h_rob, &q12);
    if (c64_rob <= 0)
        return 0;

    int adj = noise_margin_step_8000(contrast);
    int kz_strong8 = 42 + (adj >> 1); // z_mad >= 5.25 -> Tier A fast accept (all DFs)
    int kz_weak8   = 26 + (adj >> 1); // z_mad >= 3.25 -> Tier B enters Stage 2 M8 + DF gate
    if (kz_strong8 < 28) kz_strong8 = 28;
    if (kz_weak8 < 18)   kz_weak8 = 18;

    // Fast reject against causal background dispersion BEFORE reading 8 quiet slots.
    if ((int64_t)c64_rob * 56 <= (int64_t)bg_mad7 * kz_weak8)
        return 0;

    int q7_trim, q8_2nd, q7_mad7, pa;
    extract_quiet7_8000(S, j, p, &q7_trim, &q8_2nd, &q7_mad7, &pa);
    if (pa < 3 || q8_2nd * 4 >= h_rob)
        return 0;

    int sigma7 = (q7_mad7 > bg_mad7) ? q7_mad7 : bg_mad7;
    if (sigma7 < 56) sigma7 = 56;

    if ((int64_t)c64_rob * 56 <= (int64_t)sigma7 * kz_weak8)
        return 0;

    // Tier A: strong/clear preamble passes immediately.
    if ((int64_t)c64_rob * 56 >= (int64_t)sigma7 * kz_strong8) {
        *score_out = c64_rob;
        return 1;
    }

    // Tier B (Weak-Signal Recovery): Stage 2 Early-8-bit Manchester PPM contrast (M8)
    // + valid Mode-S DF gate (all computed from prefix sum S[], DC-invariant).
    int m8 = 0;
    uint8_t b0 = 0;
    const int d0 = j + 64;
    for (int b = 0; b < 8; ++b) {
        int a = D8M_BOX4(S, d0 + b * 8);
        int c = D8M_BOX4(S, d0 + b * 8 + 4);
        int diff = a - c;
        m8 += (diff >= 0) ? diff : -diff;
        b0 = (uint8_t)((b0 << 1) | (diff >= 0 ? 1 : 0));
    }

    int df = b0 >> 3;
    if (!(D8M_VALID_DF_MASK & (1u << df)))
        return 0;

    int km8_8   = 22 + (adj >> 2); // M8 >= 2.75x sigma_mad
    int kjoint8 = 66 + (adj >> 1); // (c64_rob + m8) >= 8.25x sigma_mad
    if ((int64_t)m8 * 56 <= (int64_t)sigma7 * km8_8)
        return 0;
    if ((int64_t)(c64_rob + m8) * 56 <= (int64_t)sigma7 * kjoint8)
        return 0;

    *score_out = c64_rob + (m8 >> 1);
    return 1;
}

static void demodulate8000_p5_hybrid(struct mag_buf *mag)
{
    struct modesMessage mm;
    struct d8m_phase_candidates_8000 phases;
    struct d8m_candidate_state_8000 candidate;
    struct d8m_noise_state_8000 noise;

    uint16_t *m = mag->data;
    int mlen = (int)mag->length;
    noise.win_start = (int)Modes.trailing_samples;
    noise.win_end = noise.win_start + mlen;
    noise.excl_cursor = noise.win_start;
    noise.excl_scaled_power = 0;
    noise.excl_count = 0;

    const int extra = Modes.filter_extra;
    const int max_read_ahead = 64 + MODES_LONG_MSG_BITS * D8M_NUM_PHASES + 4;
    const int has_trailing = ((int)Modes.trailing_samples >= max_read_ahead);
    int scan_len = has_trailing ? mlen : (mlen - max_read_ahead);
    if (mag->end_of_input)
        scan_len = (int)Modes.trailing_samples - 64 - MODES_SHORT_MSG_BITS * D8M_NUM_PHASES
                   + 1 + Modes.iq_bandmatch_active;
    if (scan_len < 0)
        scan_len = 0;

    int total_len = mlen + (int)Modes.trailing_samples;
    uint32_t *S = ensure_prefix_sum_8000(m, total_len);
    if (!S) {
        fprintf(stderr, "Cannot allocate 8 MHz prefix sums\n");
        Modes.input_error = 1;
        Modes.exit = 1;
        finish_noise_measurement_8000(mag, mlen, &noise);
        return;
    }

    if (!mag->end_of_input)
        demod8000_update_preamble_contrast(mag->dropped);
    const int contrast = demod8000_effective_preamble_contrast();
    const int wide = Modes.phase_wide && Modes.check_crc && !mag->dropped &&
                     contrast == preamble_base_contrast_8000();
    const int phys6 = (Modes.soft2_shape == 3);
    const int experiment = Modes.soft2_candidates != 0;
    const int limit = experiment ? Modes.soft2_candidates : D8M_SOFT_WEAK_BITS;
    const int soft_allowed = !experiment || (!mag->dropped && contrast == preamble_base_contrast_8000());
    const int need_diff = (phys6 && Modes.fix_soft2) || Modes.soft1_guard;

    static struct d8m_cfar_tracker cfar_tr = { 0, 0, 0, 0, 0 };
    uint64_t ts_diff = (mag->sampleTimestamp >= cfar_tr.expected_next_ts)
                     ? (mag->sampleTimestamp - cfar_tr.expected_next_ts)
                     : (cfar_tr.expected_next_ts - mag->sampleTimestamp);
    const int contiguous = cfar_tr.initialized &&
                           !mag->discontinuous && mag->dropped == 0 &&
                           ts_diff <= 1u;
    if (!contiguous) {
        cfar_tr.initialized = 0;
        cfar_tr.carry_skip = 0;
    }

    if (!cfar_tr.initialized && scan_len >= 64) {
        int seed_mads[9];
        int nseed = 0;
        for (int b = 0; b < 9 && b * 64 + 64 <= total_len; ++b)
            seed_mads[nseed++] = block_mad7_scaled_8000(S, b * 64);
        if (nseed > 0) {
            int med = quickselect_int_8000(seed_mads, nseed, nseed / 2);
            cfar_tr.bg_mad7_q8 = (med > 56 ? med : 56) << 8;
            cfar_tr.consec_high = 0;
            cfar_tr.initialized = 1;
        }
    }

    const int adj = noise_margin_step_8000(contrast);

    int start_j = 0;
    int next_carry = 0;
    if (has_trailing && cfar_tr.carry_skip > 0) {
        if (cfar_tr.carry_skip >= scan_len) {
            start_j = scan_len;
            next_carry = cfar_tr.carry_skip - scan_len;
        } else {
            start_j = cfar_tr.carry_skip;
        }
    }

    uint64_t pending = 0;
    int block_end = 0;
    int single_until = (int)Modes.trailing_samples;
    int header_retry_at = 0;
    int soft_retry_at = 0;
    int cur_bg_mad7 = cfar_tr.initialized ? (cfar_tr.bg_mad7_q8 >> 8) : 448;

    for (int j = start_j; j < scan_len; j++)
    {
        int score = 0;

        if (j >= block_end && scan_len - j >= 64) {
            cfar_tracker_update_8000(&cfar_tr, S, j);
            cur_bg_mad7 = cfar_tr.bg_mad7_q8 >> 8;
            if (cur_bg_mad7 < 56) cur_bg_mad7 = 56;
            int pre_k8 = 26 + (adj >> 1);
            if (pre_k8 < 18) pre_k8 = 18;
            int min_c64 = (int)(((int64_t)cur_bg_mad7 * pre_k8) / 56);
            pending = precheck_mf64_c64_mask_8000(S, j, min_c64);
            block_end = j + 64;
        }

        if (j < block_end) {
            if (!pending) {
                j = block_end - 1;
                continue;
            }
            j = block_end - 64 + __builtin_ctzll(pending);
            pending &= pending - 1;
        }

        if (!confirm_p5_hybrid_8000(S, j, contrast, cur_bg_mad7, &score))
            continue;

        // Symmetric lookahead (+1, +2) extending across the scan boundary into trailing_samples
        // so rising flanks at mlen-2/mlen-1 cleanly defer to the true peak in the next buffer.
        int better_ahead = 0;
        for (int off = 1; off <= 2 && j + off + 128 <= total_len; ++off) {
            int nscore = 0;
            if (confirm_p5_hybrid_8000(S, j + off, contrast, cur_bg_mad7, &nscore) && nscore > score) {
                better_ahead = 1;
                break;
            }
        }
        if (better_ahead)
            continue;

        Modes.stats_current.demod_preambles++;

        const int strict = 1;
        decode_native_phases_8000(mag, m, j, extra, strict, need_diff, &phases, &mm, &candidate);

        recover_reslice_phys6_8000(mag, m, j, phys6, strict, soft_allowed,
                                   &soft_retry_at, &header_retry_at, &phases, &mm, &candidate);

        recover_soft2_8000(mag, m, j, extra, strict, soft_allowed, experiment, phys6, limit,
                           &soft_retry_at, &header_retry_at, &phases, &mm, &candidate);

        recover_df_header_8000(mag, m, j, extra, strict, phys6, soft_allowed, need_diff,
                               &header_retry_at, &phases, &mm, &candidate);

        recover_wide_phases_8000(mag, m, j, extra, wide, strict, &header_retry_at,
                                 &phases, &mm, &candidate);

        if (!candidate.accepted) {
            if (candidate.last_reject < 0) {
                if (candidate.last_reject == -1)
                    Modes.stats_current.demod_rejected_unknown_icao++;
                else
                    Modes.stats_current.demod_rejected_bad++;
            }
            continue;
        }

        emit_accepted_message_8000(mag, m, mlen, &mm, candidate.winning_bit_start,
                                   &noise, strict, &single_until, &j, &block_end);
        if (has_trailing && j + 1 > mlen) {
            next_carry = (j + 1) - mlen;
        }
    }

    cfar_tr.expected_next_ts = mag->sampleTimestamp + (uint64_t)mlen * 12 / 8;
    cfar_tr.carry_skip = next_carry;

    finish_noise_measurement_8000(mag, mlen, &noise);
}

void demodulate8000(struct mag_buf *mag)
{
    if (Modes.weak_detect == 1) {
        demodulate8000_p5_hybrid(mag);
        return;
    }

    struct modesMessage mm;
    struct d8m_phase_candidates_8000 phases;
    struct d8m_candidate_state_8000 candidate;
    struct d8m_noise_state_8000 noise;

    uint16_t *m = mag->data;
    int mlen = (int)mag->length;
    noise.win_start = (int)Modes.trailing_samples;
    noise.win_end = noise.win_start + mlen;
    noise.excl_cursor = noise.win_start;
    noise.excl_scaled_power = 0;
    noise.excl_count = 0;

    const int extra = Modes.filter_extra;
    // Keep the original scan bound. Even at +2 the last index is j+961,
    // and at -2 the first data index is j+62.
    const int max_read_ahead = 64 + MODES_LONG_MSG_BITS * D8M_NUM_PHASES + 4;
    int scan_len = ((int)Modes.trailing_samples >= max_read_ahead)
                 ? mlen
                 : (mlen - max_read_ahead);
    if (mag->end_of_input)
        scan_len = (int)Modes.trailing_samples - 64 - MODES_SHORT_MSG_BITS * D8M_NUM_PHASES
                   + 1 + Modes.iq_bandmatch_active;
    if (scan_len < 0)
        scan_len = 0;

    if (!mag->end_of_input)
        demod8000_update_preamble_contrast(mag->dropped);
    const int contrast = demod8000_effective_preamble_contrast();
    const int allow_single = Modes.preamble_single && Modes.check_crc;
    const int wide = Modes.phase_wide && Modes.check_crc && !mag->dropped &&
                     contrast == preamble_base_contrast_8000();
    uint64_t pending = 0;
    int block_end = 0;
    // Be conservative in the copied overlap: it can contain an already-scanned
    // preamble. Leave it entirely to the original detector, without adding a
    // cross-buffer deduplication cache or changing the reader's buffer contract.
    int single_until = (int)Modes.trailing_samples;
    const int phys6 = (Modes.soft2_shape == 3);
    const int experiment = Modes.soft2_candidates != 0;
    const int limit = experiment ? Modes.soft2_candidates : D8M_SOFT_WEAK_BITS;
    const int soft_allowed = !experiment || (!mag->dropped && contrast == preamble_base_contrast_8000());
    const int need_diff = (phys6 && Modes.fix_soft2) || Modes.soft1_guard;
    int header_retry_at = 0;
    int soft_retry_at = 0;
    // Preserve the strict post-message skip across a contiguous block
    // boundary. Fallback success must never advance this cursor.
    int start_j = (!mag->discontinuous && !mag->dropped && mag->sampleTimestamp == Modes.d8m_expected_ts)
                    ? Modes.d8m_carry_skip : 0;
    Modes.d8m_expected_ts = mag->sampleTimestamp + (uint64_t)mlen * 12 / 8;
    Modes.d8m_carry_skip = start_j > scan_len ? start_j - scan_len : 0;
    for (int j = start_j; j < scan_len; j++)
    {
        int score = 0;
        int kind;
        if (j >= block_end && scan_len - j >= 64) {
            pending = precheck_mask_8000(m + j);
            block_end = j + 64;
        }
        if (j < block_end) {
            if (!pending) {
                j = block_end - 1;
                continue;
            }
            j = block_end - 64 + __builtin_ctzll(pending);
            pending &= pending - 1;
            kind = preamble_confirm_8000(m + j, &score, allow_single && j >= single_until, contrast);
        } else {
            // Scalar tail must retain the exact precheck comparisons too.
            if (m[j+1] + m[j+2] <= m[j+5] + m[j+6] ||
                m[j+9] + m[j+10] <= m[j+13] + m[j+14])
                continue;
            kind = preamble_confirm_8000(m + j, &score, allow_single && j >= single_until, contrast);
        }
        if (!kind)
            continue;
        int strict = kind == 1;
        if (!strict && preamble_strict_reserved_8000(m, j, contrast))
            continue;

        // Wait for the local correlation peak so each preamble is aligned cleanly.
        // At EOF a stronger peak one sample later can still be measured,
        // even though its payload would be incomplete.
        if (j + 1 < scan_len || mag->end_of_input) {
            int next_score = 0;
            if (strict && preamble_valid_8000(&m[j + 1], &next_score, contrast) && next_score > score)
                continue;
        }

        Modes.stats_current.demod_preambles++;

        decode_native_phases_8000(mag, m, j, extra, strict, need_diff, &phases, &mm, &candidate);

        // Experimental phys6 pre-CRC deterministic re-slicer (no-op unless --soft2-8m phys6).
        recover_reslice_phys6_8000(mag, m, j, phys6, strict, soft_allowed,
                                   &soft_retry_at, &header_retry_at, &phases, &mm, &candidate);

        // Pass 2: syndrome-first O(1) soft-decision 2-bit recovery on DF17/DF18.
        recover_soft2_8000(mag, m, j, extra, strict, soft_allowed, experiment, phys6, limit,
                           &soft_retry_at, &header_retry_at, &phases, &mm, &candidate);

        // Last resort after native interpretations and existing repairs.
        recover_df_header_8000(mag, m, j, extra, strict, phys6, soft_allowed, need_diff,
                               &header_retry_at, &phases, &mm, &candidate);

        // Reuse phase storage only after native, soft2 and header retries finished.
        recover_wide_phases_8000(mag, m, j, extra, wide, strict, &header_retry_at,
                                 &phases, &mm, &candidate);

        if (!candidate.accepted) {
            if (candidate.last_reject < 0) {
                if (candidate.last_reject == -1)
                    Modes.stats_current.demod_rejected_unknown_icao++;
                else
                    Modes.stats_current.demod_rejected_bad++;
            }
            continue;
        }

        emit_accepted_message_8000(mag, m, mlen, &mm, candidate.winning_bit_start,
                                   &noise, strict, &single_until, &j, &block_end);
        if (strict && j + 1 > scan_len && Modes.trailing_samples >= (unsigned)max_read_ahead)
            Modes.d8m_carry_skip = j + 1 - scan_len;
    }

    finish_noise_measurement_8000(mag, mlen, &noise);
}

/******************************************************************************************/

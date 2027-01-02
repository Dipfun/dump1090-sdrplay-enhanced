// Part of dump1090, a Mode S / 1090ES receiver and decoder.
//
// demod_v2.h: V2 coherent 8 MHz / 2.4 MHz Mode S demodulator prototypes.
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

#ifndef DUMP1090_DEMOD_V2_H
#define DUMP1090_DEMOD_V2_H

#include <stdint.h>

struct mag_buf;

// V2 8 MHz / 2.4 MHz demodulator architecture IDs
#define V2_ARCH_NONE         0  // Legacy V1.2.2 (demod_8000)
#define V2_ARCH_A1_COHCHIP   1  // A1: Coherent-chip MF + coherent 2nd pass + LOO + soft-decision repair
#define V2_ARCH_A2_DIFFPRE   2  // A2: A1 + differential-phase preamble trigger + iterative coherent pass
#define V2_ARCH_A3_SUBBAND   3  // A3: A1 + 3-subband filterbank + +/-1 MHz intra-chip de-rotation
#define V2_ARCH_A4_PHASETRK  4  // A4: A1 + quarter-segment de-chirping + bidirectional phase smoother
#define V2_ARCH_A5_SIC_RFMEM 5  // A5: A1 + conditional complex-I/Q SIC + per-aircraft RF carrier memory
#define V2_ARCH_A6_FUSION    6  // A6: Combined configuration (A5 + A2 + A3 steering + A4 smoother)

void v2_init(void);
void v2_reset_dc(void);
void v2_convert_sc16_iq(const void *raw_in, int16_t *iq_out, unsigned nsamples,
                        int input_format, double *out_power);
void demodulate_v2(struct mag_buf *mag);
void v2_print_stats(void);

// Optional per-frame audit log (--v2-frame-log). Both return 0 on success.
int v2_open_frame_log(const char *path);
int v2_close_frame_log(void);

// Default minimum slicing quality (0..1000) for multi-bit soft repairs.
#define V2_SOFT_QUALITY_DEFAULT 600

#endif

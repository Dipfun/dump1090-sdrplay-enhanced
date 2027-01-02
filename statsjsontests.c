// Part of dump1090, a Mode S message decoder for SDR devices.
//
// statsjsontests.c: Unit test for generateStatsJson() dynamic buffer growth
// with large counters, networking enabled, all optional fields, and contrast shedding state.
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

#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void fill_huge_stats(struct stats *st, uint64_t seed) {
    memset(st, 0, sizeof(*st));
    st->start = UINT64_C(1735300000000) + seed;
    st->end   = UINT64_C(1735399999999) + seed;
    st->samples_processed = UINT64_C(18000000000000000000) + seed;
    st->samples_dropped   = UINT64_C(17000000000000000000) + seed;
    st->demod_modeac      = UINT_MAX - (unsigned)seed;
    st->demod_preambles   = UINT_MAX - (unsigned)(seed + 1);
    st->demod_rejected_bad = UINT_MAX - (unsigned)(seed + 2);
    st->demod_rejected_unknown_icao = UINT_MAX - (unsigned)(seed + 3);
    for (int i = 0; i <= MODES_MAX_BITERRORS; ++i)
        st->demod_accepted[i] = UINT_MAX - (unsigned)(seed + 10 + i);
    st->signal_power_sum   = 1.0e12;
    st->signal_power_count = UINT64_C(1000000000000);
    st->noise_power_sum    = 1.0e10;
    st->noise_power_count  = UINT64_C(1000000000000);
    st->peak_signal_power  = 0.99;
    st->strong_signal_count = INT_MAX - (int)seed;

    st->remote_received_modeac = UINT_MAX - (unsigned)(seed + 20);
    st->remote_received_modes  = UINT_MAX - (unsigned)(seed + 21);
    st->remote_rejected_bad    = UINT_MAX - (unsigned)(seed + 22);
    st->remote_rejected_unknown_icao = UINT_MAX - (unsigned)(seed + 23);
    for (int i = 0; i <= MODES_MAX_BITERRORS; ++i)
        st->remote_accepted[i] = UINT_MAX - (unsigned)(seed + 30 + i);
    st->http_requests = UINT_MAX - (unsigned)(seed + 40);
    for (int i = 0; i <= MODES_V2_MAX_FIX; ++i)
        st->net_sent[i] = st->net_unverifiable[i] = st->net_inconsistent[i] = UINT_MAX - (unsigned)(seed + 50 + i);

    st->cpr_surface = UINT_MAX - 1;
    st->cpr_airborne = UINT_MAX - 2;
    st->cpr_global_ok = UINT_MAX - 3;
    st->cpr_global_bad = UINT_MAX - 4;
    st->cpr_global_range_checks = UINT_MAX - 5;
    st->cpr_global_speed_checks = UINT_MAX - 6;
    st->cpr_global_skipped = UINT_MAX - 7;
    st->cpr_local_ok = UINT_MAX - 8;
    st->cpr_local_aircraft_relative = UINT_MAX - 9;
    st->cpr_local_receiver_relative = UINT_MAX - 10;
    st->cpr_local_skipped = UINT_MAX - 11;
    st->cpr_local_range_checks = UINT_MAX - 12;
    st->cpr_local_speed_checks = UINT_MAX - 13;
    st->cpr_filtered = UINT_MAX - 14;
    st->suppressed_altitude_messages = UINT_MAX - 15;
    st->demod_cpu.tv_sec = 99999999; st->demod_cpu.tv_nsec = 999000000;
    st->reader_cpu.tv_sec = 88888888; st->reader_cpu.tv_nsec = 888000000;
    st->background_cpu.tv_sec = 77777777; st->background_cpu.tv_nsec = 777000000;
    st->unique_aircraft = UINT_MAX - 16;
    st->single_message_aircraft = UINT_MAX - 17;
    st->messages_total = UINT_MAX - 18;
}

int main(void) {
    memset(&Modes, 0, sizeof(Modes));
    Modes.quiet = 1;
    Modes.net = 1;
    Modes.net_only = 0;
    Modes.nfix_crc = MODES_MAX_BITERRORS;
    Modes.fix_soft2 = 1;
    Modes.preamble_contrast = D8M_PREAMBLE_CONTRAST_DEFAULT;
    Modes.preamble_contrast_adaptive = 1;
    Modes.preamble_contrast_offset = 50;
    Modes.preamble_shed_events = UINT64_MAX;

    fill_huge_stats(&Modes.stats_current, 0);
    fill_huge_stats(&Modes.stats_1min[0], 1);
    fill_huge_stats(&Modes.stats_5min, 2);
    fill_huge_stats(&Modes.stats_15min, 3);
    fill_huge_stats(&Modes.stats_alltime, 4);

    int len = 0;
    char *json = generateStatsJson(NULL, &len);
    if (!json) {
        fprintf(stderr, "FAIL [statsjsontests]: generateStatsJson returned NULL\n");
        return 1;
    }
    if (len <= 4096) {
        fprintf(stderr, "FAIL [statsjsontests]: expected JSON > 4096 bytes, got %d\n", len);
        free(json);
        return 1;
    }
    if ((size_t)len != strlen(json)) {
        fprintf(stderr, "FAIL [statsjsontests]: length mismatch len=%d strlen=%zu\n", len, strlen(json));
        free(json);
        return 1;
    }

    if (fputs(json, stdout) == EOF) {
        free(json);
        return 1;
    }
    free(json);
    return 0;
}

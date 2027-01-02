// Part of dump1090, a Mode S message decoder for SDR devices.
//
// tracktests.c: Unit tests for aircraft tracking and CPR helpers.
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

static uint64_t test_clock_ms = 1000000;

uint64_t mstime(void) {
    return test_clock_ms;
}

void modesQueueOutput(struct modesMessage *mm, struct aircraft *a) {
    MODES_NOTUSED(mm);
    MODES_NOTUSED(a);
}

static void reset_test_state(void) {
    trackReset();
    icaoFilterDestroy();
    memset(&Modes, 0, sizeof(Modes));
    Modes.quiet = 1;
    Modes.nfix_crc = 1;
    test_clock_ms = 1000000;
    icaoFilterInit();
}

static int count_list_aircrafts(void) {
    int n = 0;
    for (struct aircraft *a = Modes.aircrafts; a; a = a->next)
        n++;
    return n;
}

static int test_aircraft_hash_and_non_icao(void) {
    reset_test_state();

    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.msgtype = 17;
    mm.signalLevel = 0.01;

    uint32_t icao = 0x4840D6;
    uint32_t non_icao = 0x4840D6 | MODES_NON_ICAO_ADDRESS;

    mm.addr = icao;
    struct aircraft *a1 = trackUpdateFromMessage(&mm);
    mm.addr = non_icao;
    struct aircraft *a2 = trackUpdateFromMessage(&mm);

    if (!a1 || !a2 || a1 == a2) {
        fprintf(stderr, "FAIL [hash_non_icao]: expected distinct aircraft records\n");
        return 1;
    }
    if (trackFindAircraft(icao) != a1 || trackFindAircraft(non_icao) != a2) {
        fprintf(stderr, "FAIL [hash_non_icao]: lookup returned wrong record\n");
        return 1;
    }
    if (count_list_aircrafts() != 2) {
        fprintf(stderr, "FAIL [hash_non_icao]: expected 2 in list, got %d\n", count_list_aircrafts());
        return 1;
    }

    // Update again: must reuse existing records, no duplicates
    mm.addr = icao;
    struct aircraft *a1b = trackUpdateFromMessage(&mm);
    mm.addr = non_icao;
    struct aircraft *a2b = trackUpdateFromMessage(&mm);
    if (a1b != a1 || a2b != a2 || a1->messages != 2 || a2->messages != 2 || count_list_aircrafts() != 2) {
        fprintf(stderr, "FAIL [hash_non_icao]: duplicate or wrong message count\n");
        return 1;
    }

    size_t buckets = 0, count = 0, max_chain = 0, resizes = 0;
    trackGetHashStats(&buckets, &count, &max_chain, &resizes);
    if (count != 2 || buckets < 1024) {
        fprintf(stderr, "FAIL [hash_non_icao]: unexpected hash stats buckets=%zu count=%zu\n", buckets, count);
        return 1;
    }

    printf("PASS [hash_non_icao]: ICAO and non-ICAO addresses strictly distinct, zero duplicates\n");
    return 0;
}

static int test_hash_collisions_expiry_reappear(void) {
    reset_test_state();

    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.msgtype = 17;
    mm.signalLevel = 0.01;

    // Insert 4000 aircraft to guarantee many bucket collisions and dynamic resizes
    const int N = 4000;
    for (int i = 0; i < N; i++) {
        mm.addr = (uint32_t)(0x300001 + i * 31) & 0xFFFFFF;
        if (i % 7 == 0)
            mm.addr |= MODES_NON_ICAO_ADDRESS;
        struct aircraft *a = trackUpdateFromMessage(&mm);
        if (!a) {
            fprintf(stderr, "FAIL [hash_lifecycle]: failed to create aircraft %d\n", i);
            return 1;
        }
    }

    // Give even-indexed aircraft a 2nd message so they survive ONEHIT TTL (60s)
    test_clock_ms += 1000;
    for (int i = 0; i < N; i += 2) {
        mm.addr = (uint32_t)(0x300001 + i * 31) & 0xFFFFFF;
        if (i % 7 == 0)
            mm.addr |= MODES_NON_ICAO_ADDRESS;
        trackUpdateFromMessage(&mm);
    }

    size_t buckets = 0, count = 0, max_chain = 0, resizes = 0;
    trackGetHashStats(&buckets, &count, &max_chain, &resizes);
    if (count != (size_t)N || count_list_aircrafts() != N || resizes == 0) {
        fprintf(stderr, "FAIL [hash_lifecycle]: before expiry count=%zu list=%d resizes=%zu\n",
                count, count_list_aircrafts(), resizes);
        return 1;
    }

    // Advance past TRACK_AIRCRAFT_ONEHIT_TTL (60s) but below TRACK_AIRCRAFT_TTL (300s)
    test_clock_ms += 65000;
    trackPeriodicUpdate();

    trackGetHashStats(&buckets, &count, &max_chain, &resizes);
    if (count != (size_t)(N / 2) || count_list_aircrafts() != N / 2) {
        fprintf(stderr, "FAIL [hash_lifecycle]: after 1-hit expiry count=%zu list=%d expected=%d\n",
                count, count_list_aircrafts(), N / 2);
        return 1;
    }

    // Verify odd aircraft are gone and even aircraft are still intact
    for (int i = 0; i < N; i++) {
        uint32_t addr = (uint32_t)(0x300001 + i * 31) & 0xFFFFFF;
        if (i % 7 == 0)
            addr |= MODES_NON_ICAO_ADDRESS;
        struct aircraft *found = trackFindAircraft(addr);
        if ((i % 2 == 1 && found != NULL) || (i % 2 == 0 && (found == NULL || found->addr != addr))) {
            fprintf(stderr, "FAIL [hash_lifecycle]: wrong state for i=%d addr=%07x\n", i, addr);
            return 1;
        }
    }

    // Reappear a deleted odd aircraft: must allocate cleanly with messages == 1
    uint32_t reappear_addr = (uint32_t)(0x300001 + 1 * 31) & 0xFFFFFF;
    mm.addr = reappear_addr;
    struct aircraft *re = trackUpdateFromMessage(&mm);
    if (!re || re->messages != 1 || trackFindAircraft(reappear_addr) != re) {
        fprintf(stderr, "FAIL [hash_lifecycle]: reappear failed\n");
        return 1;
    }

    // Advance past TRACK_AIRCRAFT_TTL (300s): everything must expire cleanly
    test_clock_ms += 305000;
    trackPeriodicUpdate();
    trackGetHashStats(&buckets, &count, &max_chain, &resizes);
    if (count != 0 || count_list_aircrafts() != 0 || Modes.aircrafts != NULL) {
        fprintf(stderr, "FAIL [hash_lifecycle]: after full TTL count=%zu list=%d\n",
                count, count_list_aircrafts());
        return 1;
    }

    printf("PASS [hash_lifecycle]: collisions, resizes=%zu (max_chain=%zu), expiry, deletion, and reappear clean\n",
           resizes, max_chain);
    return 0;
}

static int test_icao_filter_dynamic_50k(void) {
    reset_test_state();

    uint32_t act_sz = 0, act_cnt = 0, inact_sz = 0, inact_cnt = 0;
    icaoFilterGetStats(&act_sz, &act_cnt, &inact_sz, &inact_cnt);
    if (act_sz != 256 || inact_sz != 256) {
        fprintf(stderr, "FAIL [icao_filter_50k]: unexpected init sizes %u/%u\n", act_sz, inact_sz);
        return 1;
    }

    // Verify addr == 0 is safely ignored
    icaoFilterAdd(0);
    icaoFilterGetStats(&act_sz, &act_cnt, &inact_sz, &inact_cnt);
    if (act_cnt != 0 || icaoFilterTest(0) != 0) {
        fprintf(stderr, "FAIL [icao_filter_50k]: addr 0 was not ignored\n");
        return 1;
    }

    // Verify NO dead addr & 0x00ffff double storage (adding 1 addr increments count by 1, not 2)
    icaoFilterAdd(0x4840D6);
    icaoFilterGetStats(&act_sz, &act_cnt, &inact_sz, &inact_cnt);
    if (act_cnt != 1) {
        fprintf(stderr, "FAIL [icao_filter_50k]: expected count=1 after 1 add, got %u\n", act_cnt);
        return 1;
    }
    if (icaoFilterTest(0x4840D6) != 1 || icaoFilterTest(0x0040D6) != 0) {
        fprintf(stderr, "FAIL [icao_filter_50k]: dead partial address matched\n");
        return 1;
    }

    // Flip once to establish initial timestamp, then test 50,000 simulated ICAOs
    // split across two 60s windows (25,000 per window -> stays comfortably below 65536)
    icaoFilterExpire();
    const uint32_t half = 25000;
    for (uint32_t i = 1; i <= half; i++) {
        uint32_t addr = ((i * 2654435761u) & 0xFFFFFFu);
        if (addr == 0) addr = 1;
        icaoFilterAdd(addr);
    }
    icaoFilterGetStats(&act_sz, &act_cnt, &inact_sz, &inact_cnt);
    if (act_sz != 65536) {
        fprintf(stderr, "FAIL [icao_filter_50k]: expected resized active table 65536, got %u (count=%u)\n",
                act_sz, act_cnt);
        return 1;
    }
    // Check load factor check <= 33% before reaching max size
    if ((uint64_t)act_cnt * 3 > act_sz && act_sz < 65536) {
        fprintf(stderr, "FAIL [icao_filter_50k]: occupancy exceeded 33%% before max size\n");
        return 1;
    }
    for (uint32_t i = 1; i <= half; i++) {
        uint32_t addr = ((i * 2654435761u) & 0xFFFFFFu);
        if (addr == 0) addr = 1;
        if (!icaoFilterTest(addr)) {
            fprintf(stderr, "FAIL [icao_filter_50k]: missing first-half addr %06x\n", addr);
            return 1;
        }
    }

    // Rotate A/B: old table becomes inactive, new empty table starts at 256
    test_clock_ms += 61000;
    icaoFilterExpire();
    icaoFilterGetStats(&act_sz, &act_cnt, &inact_sz, &inact_cnt);
    if (act_sz != 256 || act_cnt != 0 || inact_sz != 65536) {
        fprintf(stderr, "FAIL [icao_filter_50k]: unexpected stats after flip1 act=%u/%u inact=%u/%u\n",
                act_sz, act_cnt, inact_sz, inact_cnt);
        return 1;
    }

    // Second wave of 25,000 ICAOs (total 50,000 simulated)
    for (uint32_t i = half + 1; i <= 50000; i++) {
        uint32_t addr = ((i * 2654435761u) & 0xFFFFFFu);
        if (addr == 0) addr = 1;
        icaoFilterAdd(addr);
    }
    // First wave is still visible in inactive table
    uint32_t sample1 = ((12345u * 2654435761u) & 0xFFFFFFu);
    uint32_t sample2 = ((34567u * 2654435761u) & 0xFFFFFFu);
    if (!icaoFilterTest(sample1) || !icaoFilterTest(sample2)) {
        fprintf(stderr, "FAIL [icao_filter_50k]: expected both waves visible before 2nd flip\n");
        return 1;
    }

    // Flip again: first wave expires, table shrinks back to 256
    test_clock_ms += 61000;
    icaoFilterExpire();
    if (icaoFilterTest(sample1) || !icaoFilterTest(sample2)) {
        fprintf(stderr, "FAIL [icao_filter_50k]: A/B expiry failed (s1=%d s2=%d)\n",
                icaoFilterTest(sample1), icaoFilterTest(sample2));
        return 1;
    }
    icaoFilterGetStats(&act_sz, &act_cnt, &inact_sz, &inact_cnt);
    if (act_sz != 256 || act_cnt != 0) {
        fprintf(stderr, "FAIL [icao_filter_50k]: expected shrink to 256 after flip2, got %u\n", act_sz);
        return 1;
    }

    printf("PASS [icao_filter_50k]: 50k ICAOs, dynamic 256->65536->256, no dead double storage, A/B expiry OK\n");
    return 0;
}

static void append_modes_crc(unsigned char *msg, int nbytes) {
    uint32_t crc = modesChecksum(msg, nbytes * 8);
    msg[nbytes - 3] ^= (crc >> 16) & 0xff;
    msg[nbytes - 2] ^= (crc >> 8) & 0xff;
    msg[nbytes - 1] ^= crc & 0xff;
}

static int test_icao_filter_add_policy(void) {
    reset_test_state();

    struct modesMessage mm;
    unsigned char msg[MODES_LONG_MSG_BYTES];

    // 1. DF18 clean (should NOT add to icaoFilter)
    memset(msg, 0, sizeof(msg));
    msg[0] = (18 << 3) | 0; // DF18 CF=0
    msg[1] = 0xAA; msg[2] = 0xBB; msg[3] = 0xCC;
    msg[4] = 0x20; // TC4 callsign
    append_modes_crc(msg, 14);
    memset(&mm, 0, sizeof(mm));
    if (decodeModesMessageCorrected(&mm, msg, 0) != 0) {
        fprintf(stderr, "FAIL [icao_policy]: DF18 decode failed\n");
        return 1;
    }
    if (icaoFilterTest(0xAABBCC) != 0) {
        fprintf(stderr, "FAIL [icao_policy]: DF18 polluted icaoFilter!\n");
        return 1;
    }

    // 2. DF17 with correctedbits=1 (should NOT add)
    memset(msg, 0, sizeof(msg));
    msg[0] = (17 << 3) | 5;
    msg[1] = 0x11; msg[2] = 0x22; msg[3] = 0x33;
    msg[4] = 0x20;
    append_modes_crc(msg, 14);
    memset(&mm, 0, sizeof(mm));
    decodeModesMessageCorrected(&mm, msg, 1);
    if (icaoFilterTest(0x112233) != 0) {
        fprintf(stderr, "FAIL [icao_policy]: corrected DF17 polluted icaoFilter!\n");
        return 1;
    }

    // 3. DF17 with correctedbits=2 (should NOT add)
    memset(&mm, 0, sizeof(mm));
    decodeModesMessageCorrected(&mm, msg, 2);
    if (icaoFilterTest(0x112233) != 0) {
        fprintf(stderr, "FAIL [icao_policy]: soft2 DF17 polluted icaoFilter!\n");
        return 1;
    }

    // 4. DF17 with correctedbits=0 (MUST add)
    memset(&mm, 0, sizeof(mm));
    if (decodeModesMessageCorrected(&mm, msg, 0) != 0 || icaoFilterTest(0x112233) != 1) {
        fprintf(stderr, "FAIL [icao_policy]: clean DF17 did not add to icaoFilter!\n");
        return 1;
    }

    // 5. DF11 with IID != 0 (should NOT add)
    memset(msg, 0, sizeof(msg));
    msg[0] = (11 << 3) | 5;
    msg[1] = 0x44; msg[2] = 0x55; msg[3] = 0x66;
    append_modes_crc(msg, 7);
    msg[6] ^= 0x05; // IID = 5
    memset(&mm, 0, sizeof(mm));
    decodeModesMessageCorrected(&mm, msg, 0);
    if (icaoFilterTest(0x445566) != 0) {
        fprintf(stderr, "FAIL [icao_policy]: DF11 (IID!=0) polluted icaoFilter!\n");
        return 1;
    }

    // 6. DF11 with IID == 0 and correctedbits == 1 (should NOT add)
    memset(msg, 0, sizeof(msg));
    msg[0] = (11 << 3) | 5;
    msg[1] = 0x44; msg[2] = 0x55; msg[3] = 0x66;
    append_modes_crc(msg, 7);
    memset(&mm, 0, sizeof(mm));
    decodeModesMessageCorrected(&mm, msg, 1);
    if (icaoFilterTest(0x445566) != 0) {
        fprintf(stderr, "FAIL [icao_policy]: corrected DF11 polluted icaoFilter!\n");
        return 1;
    }

    // 7. DF11 with IID == 0 and correctedbits == 0 (MUST add)
    memset(&mm, 0, sizeof(mm));
    if (decodeModesMessageCorrected(&mm, msg, 0) != 0 || icaoFilterTest(0x445566) != 1) {
        fprintf(stderr, "FAIL [icao_policy]: clean DF11 (IID==0) did not add to icaoFilter!\n");
        return 1;
    }

    // 8. Verify DF4 (Mode S AP) for a DF18-only address is intentionally rejected (-1/-2).
    // Compute CRC with zeroed parity field, then XOR target ICAO 0xAABBCC into AP bytes.
    unsigned char df4[MODES_LONG_MSG_BYTES];
    memset(df4, 0, sizeof(df4));
    df4[0] = (4 << 3) | 0; // DF4
    df4[1] = 0x00; df4[2] = 0x00; df4[3] = 0x00;
    uint32_t crc4 = modesChecksum(df4, 56);
    uint32_t ap4  = crc4 ^ 0xAABBCCu;
    df4[4] = (ap4 >> 16) & 0xff;
    df4[5] = (ap4 >> 8) & 0xff;
    df4[6] = ap4 & 0xff;
    if (modesChecksum(df4, 56) != 0xAABBCCu) {
        fprintf(stderr, "FAIL [icao_policy]: DF4 AP syndrome mismatch (got %06x, expected aabbcc)\n",
                modesChecksum(df4, 56));
        return 1;
    }
    memset(&mm, 0, sizeof(mm));
    if (decodeModesMessageCorrected(&mm, df4, 0) == 0) {
        fprintf(stderr, "FAIL [icao_policy]: DF4 AP for DF18-only address was unexpectedly accepted!\n");
        return 1;
    }

    // 9. Positive control: after learning 0xAABBCC from a clean DF17, the exact same DF4 MUST be accepted.
    memset(msg, 0, sizeof(msg));
    msg[0] = (17 << 3) | 5;
    msg[1] = 0xAA; msg[2] = 0xBB; msg[3] = 0xCC;
    msg[4] = 0x20;
    append_modes_crc(msg, 14);
    memset(&mm, 0, sizeof(mm));
    if (decodeModesMessageCorrected(&mm, msg, 0) != 0 || icaoFilterTest(0xAABBCC) != 1) {
        fprintf(stderr, "FAIL [icao_policy]: clean DF17 control failed to learn 0xAABBCC\n");
        return 1;
    }
    memset(&mm, 0, sizeof(mm));
    if (decodeModesMessageCorrected(&mm, df4, 0) != 0 || mm.addr != 0xAABBCC) {
        fprintf(stderr, "FAIL [icao_policy]: DF4 AP positive control rejected after clean DF17 (addr=%06x)\n", mm.addr);
        return 1;
    }

    printf("PASS [icao_policy]: only clean DF17 and DF11(IID=0) add; DF18-only DF4 AP rejected, DF17+DF4 positive control OK\n");
    return 0;
}

#ifdef TRACK_TESTING
extern void trackSetAllocFailCountdown(int count);

static int test_hash_alloc_failure_and_periodic_reset(void) {
    reset_test_state();
    Modes.net = 1;
    Modes.net_verbatim = 0;

    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.msgtype = 17;
    mm.addr = 0x4840D6;
    mm.signalLevel = 0.01;

    // 1. Force initial hash table allocation failure
    trackSetAllocFailCountdown(1);
    struct aircraft *failed = trackUpdateFromMessage(&mm);
    if (failed != NULL || Modes.aircrafts != NULL || Modes.stats_current.unique_aircraft != 0) {
        fprintf(stderr, "FAIL [hash_alloc]: expected clean failure with no linked aircraft\n");
        return 1;
    }

    // 2. Verify useModesMessage does not crash when trackUpdateFromMessage fails
    trackSetAllocFailCountdown(1);
    useModesMessage(&mm);
    if (Modes.aircrafts != NULL || Modes.stats_current.unique_aircraft != 0) {
        fprintf(stderr, "FAIL [hash_alloc]: useModesMessage left inconsistent state\n");
        return 1;
    }

    // 3. Recovery once allocation succeeds
    struct aircraft *ok = trackUpdateFromMessage(&mm);
    if (!ok || trackFindAircraft(mm.addr) != ok || count_list_aircrafts() != 1) {
        fprintf(stderr, "FAIL [hash_alloc]: recovery after alloc failure failed\n");
        return 1;
    }

    // 4. Populate 1024 aircraft so next insert triggers a resize, and fail that resize
    for (int i = 1; i < 1024; i++) {
        mm.addr = (uint32_t)(0x500000 + i * 17) & 0xFFFFFF;
        if (!trackUpdateFromMessage(&mm)) {
            fprintf(stderr, "FAIL [hash_alloc]: setup insert %d failed\n", i);
            return 1;
        }
    }
    size_t buckets_before = 0, count_before = 0;
    trackGetHashStats(&buckets_before, &count_before, NULL, NULL);
    trackSetAllocFailCountdown(1);
    mm.addr = 0x5FFFFF;
    struct aircraft *extra = trackUpdateFromMessage(&mm);
    size_t buckets_after = 0, count_after = 0;
    trackGetHashStats(&buckets_after, &count_after, NULL, NULL);
    if (!extra || trackFindAircraft(0x5FFFFF) != extra ||
        trackFindAircraft(0x4840D6) != ok ||
        buckets_after != buckets_before || count_after != count_before + 1 ||
        count_list_aircrafts() != (int)count_after) {
        fprintf(stderr, "FAIL [hash_alloc]: failed grow-resize broke index/list consistency\n");
        return 1;
    }

    // 5. Verify trackReset() resets periodic timer even when clock jumps to a smaller value
    test_clock_ms = 5000000;
    trackPeriodicUpdate();
    reset_test_state(); // resets test_clock_ms to 1000000 (< 5001000)
    mm.addr = 0x600001;
    trackUpdateFromMessage(&mm);
    test_clock_ms += 65000; // past 60s one-hit TTL, still < 5001000
    trackPeriodicUpdate();
    if (Modes.aircrafts != NULL || trackFindAircraft(0x600001) != NULL) {
        fprintf(stderr, "FAIL [hash_alloc]: trackPeriodicUpdate did not run after trackReset()\n");
        return 1;
    }

    printf("PASS [hash_alloc]: alloc failure rollback, useModesMessage NULL-safe, resize fallback, periodic reset OK\n");
    return 0;
}
#endif

// Standard CPR encoder helper for unit tests (airborne: surface=0, surface: surface=1)
static double cpr_mod(double a, double b) {
    double res = fmod(a, b);
    if (res < 0) res += b;
    return res;
}

static int cpr_nl(double lat) {
    if (lat < 0) lat = -lat;
    if (lat == 0.0) return 59;
    if (lat == 87.0) return 2;
    if (lat > 87.0) return 1;
    double a = 1.0 - cos(M_PI / (2.0 * 15.0));
    double b = cos(M_PI * lat / 180.0);
    double nl = floor(2.0 * M_PI / acos(1.0 - a / (b * b)));
    return (int)nl;
}

static void encode_cpr(double lat, double lon, int fflag, int surface, int *out_lat, int *out_lon) {
    double dlat = (surface ? 90.0 : 360.0) / (double)(4 * 15 - fflag);
    double yz = floor(131072.0 * cpr_mod(lat, dlat) / dlat + 0.5);
    double rlat = dlat * (yz / 131072.0 + floor(lat / dlat));
    int nl = cpr_nl(rlat) - fflag;
    if (nl < 1) nl = 1;
    double dlon = (surface ? 90.0 : 360.0) / (double)nl;
    double xz = floor(131072.0 * cpr_mod(lon, dlon) / dlon + 0.5);
    *out_lat = ((int)yz) & 0x1FFFF;
    *out_lon = ((int)xz) & 0x1FFFF;
}

static struct modesMessage make_cpr_msg(uint32_t addr, double lat, double lon, int is_odd, int surface,
                                        int speed, int track, int correctedbits) {
    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.msgtype = 17;
    mm.addr = addr;
    mm.nuc_p = 8;
    mm.correctedbits = correctedbits;
    mm.signalLevel = 0.01;
    mm.bFlags = is_odd ? MODES_ACFLAGS_LLODD_VALID : MODES_ACFLAGS_LLEVEN_VALID;
    mm.bFlags |= MODES_ACFLAGS_AOG_VALID;
    if (surface) mm.bFlags |= MODES_ACFLAGS_AOG;
    if (speed >= 0) {
        mm.velocity = speed;
        mm.bFlags |= MODES_ACFLAGS_SPEED_VALID;
    }
    if (track >= 0) {
        mm.heading = track;
        mm.bFlags |= MODES_ACFLAGS_HEADING_VALID;
        if (speed >= 0)
            mm.bFlags |= MODES_ACFLAGS_NSEWSPD_VALID;
    }
    encode_cpr(lat, lon, is_odd, surface, &mm.raw_latitude, &mm.raw_longitude);
    return mm;
}

static int test_cpr_legit_and_reliability(void) {
    reset_test_state();
    Modes.fUserLat = 48.8566;
    Modes.fUserLon = 2.3522;
    Modes.bUserFlags = MODES_USER_LATLON_VALID;
    Modes.maxRange = 300e3;

    // Straight northbound flight near Paris at ~450 kt (~231 m/s ≈ 0.00208 deg lat/s)
    struct modesMessage m1 = make_cpr_msg(0x3944EF, 48.8000, 2.3500, 0, 0, 450, 0, 0);
    struct aircraft *a = trackUpdateFromMessage(&m1);
    test_clock_ms += 1000;
    struct modesMessage m2 = make_cpr_msg(0x3944EF, 48.8021, 2.3500, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&m2);
    test_clock_ms += 1000;
    struct modesMessage m3 = make_cpr_msg(0x3944EF, 48.8042, 2.3500, 0, 0, 450, 0, 0);
    trackUpdateFromMessage(&m3);
    test_clock_ms += 1000;
    struct modesMessage m4 = make_cpr_msg(0x3944EF, 48.8063, 2.3500, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&m4);

    if (!(a->bFlags & MODES_ACFLAGS_LATLON_VALID) ||
        fabs(a->lat - 48.8063) > 0.01 || fabs(a->lon - 2.3500) > 0.01 ||
        !trackPositionConfirmed(a)) {
        fprintf(stderr, "FAIL [cpr_legit]: lat=%.4f lon=%.4f agreeing=%u formats=%u\n",
                a->lat, a->lon, a->agreeing_positions, a->agreeing_formats);
        return 1;
    }

    // Gentle turn (legitimate) should also be accepted
    test_clock_ms += 5000;
    struct modesMessage m5 = make_cpr_msg(0x3944EF, 48.8140, 2.3560, 0, 0, 450, 30, 0);
    trackUpdateFromMessage(&m5);
    if (fabs(a->lat - 48.8140) > 0.01) {
        fprintf(stderr, "FAIL [cpr_legit]: legitimate turn rejected (lat=%.4f)\n", a->lat);
        return 1;
    }

    printf("PASS [cpr_legit]: airborne trajectory + turn accepted, agreeing=%u formats=%u\n",
           a->agreeing_positions, a->agreeing_formats);
    return 0;
}

static int test_position_confirmation_rule(void) {
    static const struct { int needed; unsigned positions, formats; int shown; } cases[] = {
        {0, 2, 3, 0}, {0, 3, 1, 0}, {0, 3, 2, 0}, {0, 3, 3, 1}, // default: 3 positions, both formats
        {1, 0, 0, 0}, {1, 1, 1, 1}, {1, 1, 2, 1},               // 1: the first position is enough
        {5, 4, 3, 0}, {5, 5, 3, 1}, {5, 9, 1, 0},
    };
    struct aircraft a;
    memset(&a, 0, sizeof(a));
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        Modes.position_confirm = cases[i].needed;
        a.agreeing_positions = cases[i].positions;
        a.agreeing_formats = cases[i].formats;
        if (trackPositionConfirmed(&a) != cases[i].shown) {
            fprintf(stderr, "FAIL [position_confirm]: case %zu\n", i);
            Modes.position_confirm = 0;
            return 1;
        }
    }
    Modes.position_confirm = 0;
    printf("PASS [position_confirm]: count and even/odd rule\n");
    return 0;
}

static int test_cpr_aberrant_refused_recovery(void) {
    reset_test_state();
    Modes.fUserLat = 48.8566;
    Modes.fUserLon = 2.3522;
    Modes.bUserFlags = MODES_USER_LATLON_VALID;
    Modes.maxRange = 300e3;

    // Establish valid global reference near Paris (both odd and even globally confirmed)
    struct modesMessage m1 = make_cpr_msg(0x3944EF, 48.8000, 2.3500, 0, 0, 400, 0, 0);
    struct aircraft *a = trackUpdateFromMessage(&m1);
    test_clock_ms += 1000;
    struct modesMessage m2 = make_cpr_msg(0x3944EF, 48.8020, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&m2);
    test_clock_ms += 1000;
    struct modesMessage m3 = make_cpr_msg(0x3944EF, 48.8040, 2.3500, 0, 0, 400, 0, 0);
    trackUpdateFromMessage(&m3);

    double ref_lat = a->lat, ref_lon = a->lon;
    uint64_t ref_time = a->seenLatLon;
    unsigned agreeing_before = a->agreeing_positions;

    // Inject aberrant global jump (~150 km south in 1s) from a soft-decision 2-bit message.
    // bad1 (even) pairs with m2 (odd) -> fails global speed_check (-2) and restarts the agreement count.
    test_clock_ms += 1000;
    struct modesMessage bad1 = make_cpr_msg(0x3944EF, 47.4500, 2.3500, 0, 0, 400, 0, 2);
    struct modesMessage bad2 = make_cpr_msg(0x3944EF, 47.4500, 2.3500, 1, 0, 400, 0, 2);
    trackUpdateFromMessage(&bad1);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&bad2);

    if (fabs(a->lat - ref_lat) > 1e-6 || fabs(a->lon - ref_lon) > 1e-6 || a->seenLatLon != ref_time) {
        fprintf(stderr, "FAIL [cpr_aberrant]: rejected position contaminated reference!\n");
        return 1;
    }
    if (agreeing_before == 0 || a->agreeing_positions != 0) {
        fprintf(stderr, "FAIL [cpr_aberrant]: agreement count was not restarted (%u -> %u)\n",
                agreeing_before, a->agreeing_positions);
        return 1;
    }
    if (Modes.stats_current.cpr_soft2_rejected == 0) {
        fprintf(stderr, "FAIL [cpr_aberrant]: cpr_soft2_rejected was not incremented!\n");
        return 1;
    }

    // V2 soft repairs may correct up to five bits: their rejections count too.
    unsigned int prev_soft = Modes.stats_current.cpr_soft2_rejected;
    test_clock_ms += 1000;
    struct modesMessage bad5 = make_cpr_msg(0x3944EF, 47.4500, 2.3500, 0, 0, 400, 0, 5);
    struct modesMessage bad6 = make_cpr_msg(0x3944EF, 47.4500, 2.3500, 1, 0, 400, 0, 5);
    trackUpdateFromMessage(&bad5);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&bad6);
    if (Modes.stats_current.cpr_soft2_rejected <= prev_soft) {
        fprintf(stderr, "FAIL [cpr_aberrant]: rejected 5-bit repair was not counted!\n");
        return 1;
    }

    // Re-send same bad position: the refused place must be rejected again
    unsigned int prev_filtered = Modes.stats_current.cpr_filtered;
    test_clock_ms += 1000;
    struct modesMessage bad3 = make_cpr_msg(0x3944EF, 47.4500, 2.3500, 0, 0, 400, 0, 0);
    struct modesMessage bad4 = make_cpr_msg(0x3944EF, 47.4500, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&bad3);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&bad4);
    if (Modes.stats_current.cpr_filtered <= prev_filtered) {
        fprintf(stderr, "FAIL [cpr_aberrant]: refused places did not catch repeated bad position!\n");
        return 1;
    }

    // Now send a fresh legitimate pair near the real trajectory: MUST recover cleanly!
    test_clock_ms += 2000;
    struct modesMessage good1 = make_cpr_msg(0x3944EF, 48.8080, 2.3500, 0, 0, 400, 0, 0);
    struct modesMessage good2 = make_cpr_msg(0x3944EF, 48.8100, 2.3500, 1, 0, 400, 0, 0);
    struct modesMessage good3 = make_cpr_msg(0x3944EF, 48.8120, 2.3500, 0, 0, 400, 0, 0);
    trackUpdateFromMessage(&good1);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&good2);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&good3);
    if (fabs(a->lat - 48.8120) > 0.01 || !(a->bFlags & MODES_ACFLAGS_LATLON_REL_OK)) {
        fprintf(stderr, "FAIL [cpr_aberrant]: failed to recover legitimate trajectory (lat=%.4f)\n", a->lat);
        return 1;
    }

    printf("PASS [cpr_aberrant]: jump rejected, ref untouched, refused places hit, soft2_rejected=%u, recovery OK\n",
           Modes.stats_current.cpr_soft2_rejected);
    return 0;
}

static int test_cpr_null_island_stale_range_and_bearing(void) {
    reset_test_state();
    Modes.fUserLat = 48.8566;
    Modes.fUserLon = 2.3522;
    Modes.bUserFlags = MODES_USER_LATLON_VALID;
    Modes.maxRange = 200e3; // 200 km

    // 1. Out-of-range aircraft (~260 km south, beyond 200 km maxRange and inside 333 km half-cell)
    struct modesMessage far1 = make_cpr_msg(0x395001, 46.5000, 2.3522, 0, 0, 450, 0, 0);
    struct aircraft *af = trackUpdateFromMessage(&far1);
    test_clock_ms += 1000;
    struct modesMessage far2 = make_cpr_msg(0x395001, 46.5020, 2.3522, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&far2);
    if ((af->bFlags & MODES_ACFLAGS_LATLON_VALID) || Modes.stats_current.cpr_global_range_checks == 0) {
        fprintf(stderr, "FAIL [cpr_guards]: out-of-range position was accepted!\n");
        return 1;
    }

    // 1b. Very far aircraft (~540 km south, wraps inside receiver-relative cell):
    // must be rejected by global range check and stay unconfirmed (never emitted in JSON)
    struct modesMessage vfar1 = make_cpr_msg(0x395009, 44.0000, 2.3522, 0, 0, 450, 0, 0);
    struct aircraft *avf = trackUpdateFromMessage(&vfar1);
    test_clock_ms += 1000;
    struct modesMessage vfar2 = make_cpr_msg(0x395009, 44.0020, 2.3522, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&vfar2);
    if (trackPositionConfirmed(avf)) {
        fprintf(stderr, "FAIL [cpr_guards]: very-far wrapped aircraft was confirmed!\n");
        return 1;
    }

    // 2. Null Island (0, 0) must be rejected even with receiver near (0, 0)
    Modes.fUserLat = 0.0;
    Modes.fUserLon = 0.0;
    Modes.maxRange = 200e3;
    struct modesMessage ni1 = make_cpr_msg(0x395002, 0.0, 0.0, 0, 0, 400, 0, 0);
    struct aircraft *an = trackUpdateFromMessage(&ni1);
    test_clock_ms += 1000;
    struct modesMessage ni2 = make_cpr_msg(0x395002, 0.0, 0.0, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&ni2);
    if (an->bFlags & MODES_ACFLAGS_LATLON_VALID) {
        fprintf(stderr, "FAIL [cpr_guards]: Null Island (0,0) was accepted!\n");
        return 1;
    }

    // 3. Stale/backward timestamp must be rejected without touching valid ref
    Modes.fUserLat = 48.8566;
    Modes.fUserLon = 2.3522;
    struct modesMessage s1 = make_cpr_msg(0x395003, 48.8500, 2.3500, 0, 0, 450, 0, 0);
    struct aircraft *as = trackUpdateFromMessage(&s1);
    test_clock_ms += 1000;
    struct modesMessage s2 = make_cpr_msg(0x395003, 48.8520, 2.3500, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&s2);
    double keep_lat = as->lat;
    uint64_t saved_clock = test_clock_ms;
    test_clock_ms -= 5000; // jump backward in time
    struct modesMessage stale = make_cpr_msg(0x395003, 48.9000, 2.3500, 0, 0, 450, 0, 0);
    trackUpdateFromMessage(&stale);
    test_clock_ms = saved_clock;
    if (fabs(as->lat - keep_lat) > 1e-6) {
        fprintf(stderr, "FAIL [cpr_guards]: stale message corrupted position!\n");
        return 1;
    }

    // 4. Opposite bearing jump (aircraft heading North 0 deg, jumps ~3.3 km South in 9s -> course_gap=180)
    // Normal speed range in 9s at 450*4/3=600 kt is ~3.59 km, weighted x0.45 -> ~2.0 km -> rejected!
    test_clock_ms += 9000;
    struct modesMessage opp1 = make_cpr_msg(0x395003, 48.8220, 2.3500, 0, 0, 450, 0, 0);
    struct modesMessage opp2 = make_cpr_msg(0x395003, 48.8220, 2.3500, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&opp1);
    test_clock_ms += 500;
    trackUpdateFromMessage(&opp2);
    if (fabs(as->lat - keep_lat) > 1e-6) {
        fprintf(stderr, "FAIL [cpr_guards]: opposite-bearing jump was accepted (lat=%.4f vs %.4f)!\n",
                as->lat, keep_lat);
        return 1;
    }

    printf("PASS [cpr_guards]: out-of-range, Null Island (0,0), stale timestamp, and bearing check all passed\n");
    return 0;
}

static int test_cpr_ground_air_transition(void) {
    reset_test_state();
    Modes.fUserLat = 49.0097; // LFPG
    Modes.fUserLon = 2.5479;
    Modes.bUserFlags = MODES_USER_LATLON_VALID;
    Modes.maxRange = 200e3;

    // Ground taxi at 15 kt
    struct modesMessage g1 = make_cpr_msg(0x396001, 49.0090, 2.5470, 0, 1, 15, 90, 0);
    struct aircraft *a = trackUpdateFromMessage(&g1);
    test_clock_ms += 2000;
    struct modesMessage g2 = make_cpr_msg(0x396001, 49.0090, 2.5472, 1, 1, 15, 90, 0);
    trackUpdateFromMessage(&g2);
    if (!(a->bFlags & MODES_ACFLAGS_LATLON_VALID) || !(a->bFlags & MODES_ACFLAGS_AOG)) {
        fprintf(stderr, "FAIL [cpr_aog]: surface position failed\n");
        return 1;
    }

    // Takeoff transition: airborne messages must clear old surface CPR pair & re-acquire cleanly
    test_clock_ms += 10000;
    struct modesMessage air1 = make_cpr_msg(0x396001, 49.0150, 2.5600, 0, 0, 180, 80, 0);
    trackUpdateFromMessage(&air1);
    test_clock_ms += 1000;
    struct modesMessage air2 = make_cpr_msg(0x396001, 49.0160, 2.5620, 1, 0, 185, 80, 0);
    trackUpdateFromMessage(&air2);

    if ((a->bFlags & MODES_ACFLAGS_AOG) || !(a->bFlags & MODES_ACFLAGS_LATLON_VALID) ||
        fabs(a->lat - 49.0160) > 0.01) {
        fprintf(stderr, "FAIL [cpr_aog]: airborne transition failed (flags=%x lat=%.4f)\n",
                a->bFlags, a->lat);
        return 1;
    }

    printf("PASS [cpr_aog]: surface->airborne transition cleared stale CPR pair and re-acquired cleanly\n");
    return 0;
}

static int test_cpr_review_guards(void) {
    reset_test_state();
    Modes.fUserLat = 48.8566;
    Modes.fUserLon = 2.3522;
    Modes.bUserFlags = MODES_USER_LATLON_VALID;
    Modes.maxRange = 200e3;

    // 1. Repeated same-parity receiver-relative local CPR must NOT set LATLON_REL_OK or count as agreeing
    struct modesMessage e1 = make_cpr_msg(0x397101, 48.8500, 2.3500, 0, 0, 400, 0, 0);
    struct aircraft *a1 = trackUpdateFromMessage(&e1);
    test_clock_ms += 1000;
    struct modesMessage e2 = make_cpr_msg(0x397101, 48.8518, 2.3500, 0, 0, 400, 0, 0);
    trackUpdateFromMessage(&e2);
    test_clock_ms += 1000;
    struct modesMessage e3 = make_cpr_msg(0x397101, 48.8536, 2.3500, 0, 0, 400, 0, 0);
    trackUpdateFromMessage(&e3);
    if ((a1->bFlags & MODES_ACFLAGS_LATLON_REL_OK) || a1->agreeing_positions != 0) {
        fprintf(stderr, "FAIL [cpr_review]: unconfirmed same-parity local CPR counted as agreeing (flags=%x agreeing=%u formats=%u)\n",
                a1->bFlags, a1->agreeing_positions, a1->agreeing_formats);
        return 1;
    }

    // 2. Confirm via global pair, then verify retrograde AOG flip does NOT erase CPR state or reliability
    test_clock_ms += 1000;
    struct modesMessage o1 = make_cpr_msg(0x397101, 48.8554, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&o1);
    if (!(a1->bFlags & MODES_ACFLAGS_LATLON_REL_OK) || !(a1->agreeing_formats & 2u)) {
        fprintf(stderr, "FAIL [cpr_review]: global confirmation failed\n");
        return 1;
    }
    uint64_t saved_clock = test_clock_ms;
    test_clock_ms -= 5000; // retrograde
    struct modesMessage retro_aog = make_cpr_msg(0x397101, 48.8554, 2.3500, 0, 1, 50, 0, 0);
    trackUpdateFromMessage(&retro_aog);
    test_clock_ms = saved_clock;
    if (!(a1->bFlags & MODES_ACFLAGS_LATLON_REL_OK) || !(a1->agreeing_formats & 2u)) {
        fprintf(stderr, "FAIL [cpr_review]: retrograde AOG message cleared valid CPR state!\n");
        return 1;
    }

    // 3. Position expiry (60s) must restart the agreement count
    test_clock_ms += 65000;
    trackPeriodicUpdate();
    if ((a1->bFlags & MODES_ACFLAGS_LATLON_VALID) || a1->agreeing_positions != 0 || a1->agreeing_formats != 0) {
        fprintf(stderr, "FAIL [cpr_review]: position expiry did not restart the count (flags=%x agreeing=%u formats=%u)\n",
                a1->bFlags, a1->agreeing_positions, a1->agreeing_formats);
        return 1;
    }

    // 4. refused places must NOT extend the deadline on a repeated hit; after 60s expiry, a legitimate point must be accepted
    struct modesMessage d1 = make_cpr_msg(0x397102, 48.8000, 2.3500, 0, 0, 400, 0, 0);
    struct aircraft *ad = trackUpdateFromMessage(&d1);
    test_clock_ms += 1000;
    struct modesMessage d2 = make_cpr_msg(0x397102, 48.8020, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&d2);
    // Reject bad jump at 47.4500 (use odd first so it pairs with even? Use d1/d2 -> d2 is odd, send even+odd:
    // even=47.4500 fails zone-cross with d2 and clears pair; then fresh even+odd pair at 47.4500 makes 47.4500 a refused place!)
    test_clock_ms += 1000;
    struct modesMessage db_clear = make_cpr_msg(0x397102, 47.4500, 2.3500, 0, 0, 400, 0, 0);
    trackUpdateFromMessage(&db_clear);
    test_clock_ms += 1000;
    struct modesMessage db1a = make_cpr_msg(0x397102, 47.4500, 2.3500, 0, 0, 400, 0, 0);
    struct modesMessage db1b = make_cpr_msg(0x397102, 47.4500, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&db1a);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&db1b);
    uint64_t refused_until = 0;
    for (int i = 0; i < TRACK_REFUSED_PLACES; i++) {
        if (ad->refused_places[i].expires != 0 && fabs(ad->refused_places[i].lat - 47.4500) < 0.05) {
            refused_until = ad->refused_places[i].expires;
            break;
        }
    }
    if (refused_until == 0) {
        fprintf(stderr, "FAIL [cpr_review]: 47.4500 was not remembered as refused\n");
        return 1;
    }
    // Repeat bad point at t0 + 30s (must NOT refresh refused_until!)
    test_clock_ms += 30000;
    struct modesMessage db2 = make_cpr_msg(0x397102, 47.4500, 2.3500, 0, 0, 400, 0, 0);
    struct modesMessage db3 = make_cpr_msg(0x397102, 47.4500, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&db2);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&db3);
    int still_same_t0 = 0;
    for (int i = 0; i < TRACK_REFUSED_PLACES; i++) {
        if (ad->refused_places[i].expires != 0 && fabs(ad->refused_places[i].lat - 47.4500) < 0.05) {
            if (ad->refused_places[i].expires != refused_until) {
                fprintf(stderr, "FAIL [cpr_review]: refused places hit extended the deadline (%llu -> %llu)\n",
                        (unsigned long long)refused_until, (unsigned long long)ad->refused_places[i].expires);
                return 1;
            }
            still_same_t0 = 1;
        }
    }
    if (!still_same_t0) {
        fprintf(stderr, "FAIL [cpr_review]: refused places entry disappeared prematurely\n");
        return 1;
    }
    // Advance past t0 + 61s (still < 61s after repeat!) -> legitimate point accepted
    test_clock_ms = refused_until + 2000;
    trackPeriodicUpdate();
    struct modesMessage dgood1 = make_cpr_msg(0x397102, 47.4500, 2.3500, 0, 0, 400, 0, 0);
    struct modesMessage dgood2 = make_cpr_msg(0x397102, 47.4520, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&dgood1);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&dgood2);
    if (fabs(ad->lat - 47.4520) > 0.01) {
        fprintf(stderr, "FAIL [cpr_review]: refused places did not expire after 60s (lat=%.4f, expected 47.4520)\n", ad->lat);
        return 1;
    }

    // 5. Bearing check must NOT apply when NSEWSPD_VALID is absent (magnetic heading != ground track)
    struct modesMessage m1 = make_cpr_msg(0x397103, 48.8500, 2.3500, 0, 0, 450, 0, 0);
    m1.bFlags &= ~MODES_ACFLAGS_NSEWSPD_VALID;
    struct aircraft *am = trackUpdateFromMessage(&m1);
    test_clock_ms += 1000;
    struct modesMessage m2 = make_cpr_msg(0x397103, 48.8520, 2.3500, 1, 0, 450, 0, 0);
    m2.bFlags &= ~MODES_ACFLAGS_NSEWSPD_VALID;
    trackUpdateFromMessage(&m2);
    test_clock_ms += 10000;
    struct modesMessage m3 = make_cpr_msg(0x397103, 48.8220, 2.3500, 0, 0, 450, 0, 0);
    m3.bFlags &= ~MODES_ACFLAGS_NSEWSPD_VALID;
    trackUpdateFromMessage(&m3);
    if (fabs(am->lat - 48.8220) > 0.01) {
        fprintf(stderr, "FAIL [cpr_review]: bearing check falsely applied without NSEWSPD_VALID (lat=%.4f)\n", am->lat);
        return 1;
    }

    // 6. Provisional unconfirmed local position must NOT serve as speed_check reference
    //    for a first valid global pair (e.g., far-away provisional vs true global pair ~20 km away).
    struct modesMessage p1 = make_cpr_msg(0x397104, 48.5000, 2.3500, 0, 0, 400, 0, 0);
    struct aircraft *ap = trackUpdateFromMessage(&p1); // receiver-relative provisional only
    if (!(ap->bFlags & MODES_ACFLAGS_LATLON_VALID) || (ap->bFlags & MODES_ACFLAGS_LATLON_REL_OK)) {
        fprintf(stderr, "FAIL [cpr_review]: expected provisional position without REL_OK\n");
        return 1;
    }
    test_clock_ms += 1000;
    struct modesMessage pg1 = make_cpr_msg(0x397104, 49.0000, 2.3500, 0, 0, 400, 0, 0);
    struct modesMessage pg2 = make_cpr_msg(0x397104, 49.0020, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&pg1);
    test_clock_ms += 1000;
    trackUpdateFromMessage(&pg2);
    if (fabs(ap->lat - 49.0020) > 0.01 || !(ap->bFlags & MODES_ACFLAGS_LATLON_REL_OK)) {
        fprintf(stderr, "FAIL [cpr_review]: provisional local pos blocked valid first global pair (lat=%.4f)\n", ap->lat);
        return 1;
    }

    // 7. After global rejection invalidates REL_OK, the agreement count MUST restart from 0
    //    so a subsequent provisional position cannot be displayed as trusted.
    test_clock_ms += 1000;
    struct modesMessage pg3 = make_cpr_msg(0x397104, 49.0040, 2.3500, 0, 0, 400, 0, 0);
    trackUpdateFromMessage(&pg3);
    if (ap->agreeing_formats != 3u) {
        fprintf(stderr, "FAIL [cpr_review]: expected both formats to agree before reject\n");
        return 1;
    }
    test_clock_ms += 1000;
    struct modesMessage rej = make_cpr_msg(0x397104, 47.0000, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&rej);
    if ((ap->bFlags & MODES_ACFLAGS_LATLON_REL_OK) || ap->agreeing_positions != 0 || ap->agreeing_formats != 0) {
        fprintf(stderr, "FAIL [cpr_review]: global reject did not restart the count (rel_ok=%d agreeing=%u formats=%u)\n",
                (ap->bFlags & MODES_ACFLAGS_LATLON_REL_OK) != 0, ap->agreeing_positions, ap->agreeing_formats);
        return 1;
    }

    // 8. Retrograde AOG frame must NOT alter AOG/AOG_VALID or CPR flags via final OR (both directions).
    // 8a. Airborne aircraft receives retrograde ground frame -> must stay airborne (AOG=0).
    struct modesMessage ab1 = make_cpr_msg(0x397105, 48.8500, 2.3500, 0, 0, 400, 0, 0);
    struct aircraft *aab = trackUpdateFromMessage(&ab1);
    test_clock_ms += 1000;
    struct modesMessage ab2 = make_cpr_msg(0x397105, 48.8520, 2.3500, 1, 0, 400, 0, 0);
    trackUpdateFromMessage(&ab2);
    int flags_before = aab->bFlags;
    saved_clock = test_clock_ms;
    test_clock_ms -= 5000;
    struct modesMessage retro_gnd = make_cpr_msg(0x397105, 48.8500, 2.3500, 0, 1, 10, 0, 0);
    trackUpdateFromMessage(&retro_gnd);
    test_clock_ms = saved_clock;
    if ((aab->bFlags & MODES_ACFLAGS_AOG) != 0 || (aab->bFlags != flags_before)) {
        fprintf(stderr, "FAIL [cpr_review]: retrograde ground frame polluted airborne flags (%x -> %x)\n",
                flags_before, aab->bFlags);
        return 1;
    }
    // 8b. Ground aircraft receives retrograde airborne frame -> must stay on ground (AOG=1).
    struct modesMessage gn1 = make_cpr_msg(0x397106, 48.8500, 2.3500, 0, 1, 15, 0, 0);
    struct aircraft *agn = trackUpdateFromMessage(&gn1);
    test_clock_ms += 1000;
    struct modesMessage gn2 = make_cpr_msg(0x397106, 48.8502, 2.3500, 1, 1, 15, 0, 0);
    trackUpdateFromMessage(&gn2);
    int gflags_before = agn->bFlags;
    saved_clock = test_clock_ms;
    test_clock_ms -= 5000;
    struct modesMessage retro_air = make_cpr_msg(0x397106, 48.8500, 2.3500, 0, 0, 250, 0, 0);
    trackUpdateFromMessage(&retro_air);
    test_clock_ms = saved_clock;
    if (!(agn->bFlags & MODES_ACFLAGS_AOG) || (agn->bFlags != gflags_before)) {
        fprintf(stderr, "FAIL [cpr_review]: retrograde air frame polluted ground flags (%x -> %x)\n",
                gflags_before, agn->bFlags);
        return 1;
    }

    // 9. Ground track followed by magnetic heading (no NSEWSPD_VALID):
    //    track_is_ground must become 0 so bearing weighting is NOT applied.
    struct modesMessage gtr1 = make_cpr_msg(0x397107, 48.8500, 2.3500, 0, 0, 450, 0, 0); // has NSEWSPD_VALID
    struct aircraft *agt = trackUpdateFromMessage(&gtr1);
    test_clock_ms += 1000;
    struct modesMessage gtr2 = make_cpr_msg(0x397107, 48.8520, 2.3500, 1, 0, 450, 0, 0);
    trackUpdateFromMessage(&gtr2);
    if (!agt->track_is_ground) {
        fprintf(stderr, "FAIL [cpr_review]: expected track_is_ground=1 after ground track\n");
        return 1;
    }
    test_clock_ms += 1000;
    struct modesMessage mag_hdg = make_cpr_msg(0x397107, 48.8520, 2.3500, 0, 0, 450, 0, 0);
    mag_hdg.bFlags &= ~(MODES_ACFLAGS_NSEWSPD_VALID | MODES_ACFLAGS_LLEITHER_VALID);
    trackUpdateFromMessage(&mag_hdg);
    if (agt->track_is_ground != 0) {
        fprintf(stderr, "FAIL [cpr_review]: track_is_ground stayed 1 after magnetic heading!\n");
        return 1;
    }
    test_clock_ms += 8000;
    struct modesMessage mag_opp = make_cpr_msg(0x397107, 48.8220, 2.3500, 0, 0, 450, 0, 0);
    mag_opp.bFlags &= ~MODES_ACFLAGS_NSEWSPD_VALID;
    trackUpdateFromMessage(&mag_opp);
    if (fabs(agt->lat - 48.8220) > 0.01) {
        fprintf(stderr, "FAIL [cpr_review]: bearing check falsely applied after ground->magnetic heading (lat=%.4f)\n",
                agt->lat);
        return 1;
    }

    printf("PASS [cpr_review]: provisional ref, reset on reject, bidir retro AOG, ground->magnetic track, refused places TTL all OK\n");
    return 0;
}

static struct modesMessage make_alt_msg(uint32_t addr, int msgtype, int altitude, int is_hae,
                                        int correctedbits, int is_mlat) {
    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.msgtype = msgtype;
    mm.addr = addr;
    mm.correctedbits = correctedbits;
    mm.signalLevel = 0.01;
    if (is_hae) {
        mm.altitude_hae = altitude;
        mm.bFlags = MODES_ACFLAGS_ALTITUDE_HAE_VALID;
    } else {
        mm.altitude = altitude;
        mm.bFlags = MODES_ACFLAGS_ALTITUDE_VALID;
    }
    if (is_mlat)
        mm.bFlags |= MODES_ACFLAGS_FROM_MLAT;
    return mm;
}

static int test_alt_approach_spike_and_recovery(void) {
    reset_test_state();
    uint32_t addr = 0x397001;

    // Aircraft on final approach at ~300 m (~1000 ft)
    struct modesMessage m1 = make_alt_msg(addr, 17, 1000, 0, 0, 0);
    struct aircraft *a = trackUpdateFromMessage(&m1);
    if (!a || a->altitude != 1000 || a->altitude_source != SOURCE_ADSB) {
        fprintf(stderr, "FAIL [alt_approach]: initial 1000 ft failed\n");
        return 1;
    }

    // Sudden aberrant jump from ~300 m to 41,000 ft 2 seconds later
    test_clock_ms += 2000;
    struct modesMessage spike = make_alt_msg(addr, 17, 41000, 0, 0, 0);
    trackUpdateFromMessage(&spike);
    if (a->altitude != 1000 || !a->pending_altitude_valid || a->pending_altitude != 41000) {
        fprintf(stderr, "FAIL [alt_approach]: 41000 ft spike was not held pending (alt=%d pending=%d/%d)\n",
                a->altitude, a->pending_altitude_valid, a->pending_altitude);
        return 1;
    }
    if (Modes.stats_current.suppressed_altitude_messages != 1) {
        fprintf(stderr, "FAIL [alt_approach]: expected 1 suppressed altitude message, got %u\n",
                Modes.stats_current.suppressed_altitude_messages);
        return 1;
    }

    // Returns to coherent approach altitude (900 ft) 2 seconds later: accepted & pending cleared
    test_clock_ms += 2000;
    struct modesMessage ok = make_alt_msg(addr, 17, 900, 0, 0, 0);
    trackUpdateFromMessage(&ok);
    if (a->altitude != 900 || a->pending_altitude_valid != 0) {
        fprintf(stderr, "FAIL [alt_approach]: recovery to 900 ft failed (alt=%d pending=%d)\n",
                a->altitude, a->pending_altitude_valid);
        return 1;
    }

    printf("PASS [alt_approach]: 1000 ft (~300m) -> 41000 ft held pending -> 900 ft recovered cleanly\n");
    return 0;
}

static int test_alt_jump_confirmation_and_legit_rates(void) {
    reset_test_state();
    uint32_t addr = 0x397002;

    // 1. Legitimate climb & descent (+3000 ft/min, -4000 ft/min)
    struct modesMessage m1 = make_alt_msg(addr, 17, 10000, 0, 0, 0);
    struct aircraft *a = trackUpdateFromMessage(&m1);
    test_clock_ms += 20000; // +20s -> +1000 ft = +3000 ft/min
    struct modesMessage m2 = make_alt_msg(addr, 17, 11000, 0, 0, 0);
    trackUpdateFromMessage(&m2);
    test_clock_ms += 15000; // +15s -> -1000 ft = -4000 ft/min
    struct modesMessage m3 = make_alt_msg(addr, 17, 10000, 0, 0, 0);
    trackUpdateFromMessage(&m3);
    if (a->altitude != 10000 || Modes.stats_current.suppressed_altitude_messages != 0) {
        fprintf(stderr, "FAIL [alt_rates]: legitimate climb/descent was suppressed (alt=%d sup=%u)\n",
                a->altitude, Modes.stats_current.suppressed_altitude_messages);
        return 1;
    }

    // 2. Isolated +15,000 ft spike in 2s MUST be rejected
    test_clock_ms += 2000;
    struct modesMessage sp = make_alt_msg(addr, 17, 25000, 0, 0, 0);
    trackUpdateFromMessage(&sp);
    if (a->altitude != 10000 || !a->pending_altitude_valid) {
        fprintf(stderr, "FAIL [alt_rates]: isolated +15000 ft spike was accepted!\n");
        return 1;
    }

    // 3. Second concordant message (25,100 ft within 15s and ±500 ft) confirms the real change
    test_clock_ms += 2000;
    struct modesMessage confirm = make_alt_msg(addr, 17, 25100, 0, 0, 0);
    trackUpdateFromMessage(&confirm);
    if (a->altitude != 25100 || a->pending_altitude_valid != 0) {
        fprintf(stderr, "FAIL [alt_rates]: 2nd concordant message did not confirm jump (alt=%d pending=%d)\n",
                a->altitude, a->pending_altitude_valid);
        return 1;
    }

    printf("PASS [alt_rates]: legit climb/descent OK, isolated +15k ft held, 2nd concordant message accepted\n");
    return 0;
}

static int test_alt_source_priority_and_hae(void) {
    reset_test_state();
    uint32_t addr = 0x397003;

    // DF17 (SOURCE_ADSB) sets baro altitude 35,000 ft
    struct modesMessage adsb = make_alt_msg(addr, 17, 35000, 0, 0, 0);
    struct aircraft *a = trackUpdateFromMessage(&adsb);

    // Recent DF4 (SOURCE_MODE_S_CHECKED) MUST NOT overwrite DF17
    test_clock_ms += 3000;
    struct modesMessage df4 = make_alt_msg(addr, 4, 34000, 0, 0, 0);
    trackUpdateFromMessage(&df4);
    if (a->altitude != 35000 || a->altitude_source != SOURCE_ADSB) {
        fprintf(stderr, "FAIL [alt_source]: DF4 overwrote recent DF17 (alt=%d src=%d)\n",
                a->altitude, a->altitude_source);
        return 1;
    }

    // Recent MLAT MUST NOT overwrite DF17
    test_clock_ms += 2000;
    struct modesMessage mlat = make_alt_msg(addr, 17, 36000, 0, 0, 1);
    trackUpdateFromMessage(&mlat);
    if (a->altitude != 35000 || a->altitude_source != SOURCE_ADSB) {
        fprintf(stderr, "FAIL [alt_source]: MLAT overwrote recent DF17 (alt=%d src=%d)\n",
                a->altitude, a->altitude_source);
        return 1;
    }

    // After >15s TTL expires, DF4 IS accepted
    test_clock_ms += 16000;
    struct modesMessage df4_late = make_alt_msg(addr, 4, 34000, 0, 0, 0);
    trackUpdateFromMessage(&df4_late);
    if (a->altitude != 34000 || a->altitude_source != SOURCE_MODE_S_CHECKED) {
        fprintf(stderr, "FAIL [alt_source]: DF4 after TTL was not accepted (alt=%d src=%d)\n",
                a->altitude, a->altitude_source);
        return 1;
    }

    // Stale backward timestamp MUST be rejected
    uint64_t saved = test_clock_ms;
    test_clock_ms -= 5000;
    struct modesMessage stale = make_alt_msg(addr, 17, 33000, 0, 0, 0);
    trackUpdateFromMessage(&stale);
    test_clock_ms = saved;
    if (a->altitude != 34000) {
        fprintf(stderr, "FAIL [alt_source]: stale altitude overwrote valid altitude!\n");
        return 1;
    }

    // Independent geometric (HAE) altitude jump filter
    test_clock_ms += 2000;
    struct modesMessage hae1 = make_alt_msg(addr, 17, 34500, 1, 0, 0);
    trackUpdateFromMessage(&hae1);
    if (!(a->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) || a->altitude_hae != 34500 ||
        a->altitude_hae_source != SOURCE_ADSB) {
        fprintf(stderr, "FAIL [alt_source]: initial HAE altitude failed\n");
        return 1;
    }
    test_clock_ms += 2000;
    struct modesMessage hae_spike = make_alt_msg(addr, 17, 60000, 1, 0, 0);
    trackUpdateFromMessage(&hae_spike);
    if (a->altitude_hae != 34500 || !a->pending_altitude_hae_valid) {
        fprintf(stderr, "FAIL [alt_source]: HAE spike was not held pending!\n");
        return 1;
    }

    printf("PASS [alt_source]: ADSB > MODE_S_CHECKED > MLAT, TTL expiry, stale guard, independent HAE OK\n");
    return 0;
}

static int test_alt_review_guards(void) {
    reset_test_state();
    uint32_t addr = 0x397201;

    // 1. Two IDENTICAL copies of a 41,000 ft spike MUST NOT confirm the jump.
    //    Construct BOTH frames BEFORE the first trackUpdateFromMessage call so dup2
    //    keeps MODES_ACFLAGS_ALTITUDE_VALID set!
    struct modesMessage base = make_alt_msg(addr, 17, 1000, 0, 0, 0);
    base.msgbits = 112; base.msg[0] = 0x8D; base.msg[5] = 0x01; base.timestampMsg = 10000;
    struct aircraft *a = trackUpdateFromMessage(&base);

    struct modesMessage dup1 = make_alt_msg(addr, 17, 41000, 0, 0, 0);
    dup1.msgbits = 112; dup1.msg[0] = 0x8D; dup1.msg[5] = 0xAA; dup1.timestampMsg = 20000;
    struct modesMessage dup2 = dup1;
    dup2.timestampMsg = 30000;

    test_clock_ms += 2000;
    trackUpdateFromMessage(&dup1);
    unsigned int sup_after_dup1 = Modes.stats_current.suppressed_altitude_messages;
    if (sup_after_dup1 != 1 || a->altitude != 1000 || !a->pending_altitude_valid) {
        fprintf(stderr, "FAIL [alt_review]: dup1 not held pending (sup=%u alt=%d)\n", sup_after_dup1, a->altitude);
        return 1;
    }

    // Exact same payload sent 2s later (even with a newer clock/timestampMsg)
    if (!(dup2.bFlags & MODES_ACFLAGS_ALTITUDE_VALID)) {
        fprintf(stderr, "FAIL [alt_review]: dup2 missing ALTITUDE_VALID before call\n");
        return 1;
    }
    test_clock_ms += 2000;
    trackUpdateFromMessage(&dup2);
    if (a->altitude != 1000 || !a->pending_altitude_valid ||
        Modes.stats_current.suppressed_altitude_messages != sup_after_dup1 + 1) {
        fprintf(stderr, "FAIL [alt_review]: identical 41000 ft duplicate confirmed jump or skipped filter (alt=%d sup=%u)\n",
                a->altitude, Modes.stats_current.suppressed_altitude_messages);
        return 1;
    }

    // 2. A bit-corrected DF17 (correctedbits=1 -> SOURCE_MODE_S_CHECKED < SOURCE_ADSB) MUST NOT confirm jump
    test_clock_ms += 2000;
    struct modesMessage corr = make_alt_msg(addr, 17, 41000, 0, 1, 0);
    corr.msgbits = 112; corr.msg[0] = 0x8D; corr.msg[5] = 0xBB; corr.timestampMsg = 40000;
    trackUpdateFromMessage(&corr);
    if (a->altitude != 1000) {
        fprintf(stderr, "FAIL [alt_review]: bit-corrected DF17 confirmed jump over clean DF17 (alt=%d)!\n", a->altitude);
        return 1;
    }

    // 2b. A genuinely DISTINCT clean DF17 at 41,000 ft MUST confirm the pending jump
    test_clock_ms += 2000;
    struct modesMessage dist_confirm = make_alt_msg(addr, 17, 41000, 0, 0, 0);
    dist_confirm.msgbits = 112; dist_confirm.msg[0] = 0x8D; dist_confirm.msg[5] = 0xDD; dist_confirm.timestampMsg = 45000;
    trackUpdateFromMessage(&dist_confirm);
    if (a->altitude != 41000 || a->pending_altitude_valid != 0) {
        fprintf(stderr, "FAIL [alt_review]: distinct clean DF17 failed to confirm jump (alt=%d pending=%d)\n",
                a->altitude, a->pending_altitude_valid);
        return 1;
    }

    // 3. Alternating baro -> HAE -> baro(41000) MUST NOT bypass the barometric jump filter
    reset_test_state();
    struct modesMessage alt_b1 = make_alt_msg(addr, 17, 1000, 0, 0, 0);
    alt_b1.msgbits = 112; alt_b1.msg[0] = 0x8D; alt_b1.msg[5] = 0x01; alt_b1.timestampMsg = 45000;
    a = trackUpdateFromMessage(&alt_b1);

    test_clock_ms += 2000;
    struct modesMessage hae_mid = make_alt_msg(addr, 17, 1500, 1, 0, 0);
    hae_mid.msgbits = 112; hae_mid.msg[0] = 0x8D; hae_mid.msg[5] = 0x02; hae_mid.timestampMsg = 50000;
    trackUpdateFromMessage(&hae_mid);

    test_clock_ms += 2000;
    struct modesMessage baro_jump = make_alt_msg(addr, 17, 41000, 0, 0, 0);
    baro_jump.msgbits = 112; baro_jump.msg[0] = 0x8D; baro_jump.msg[5] = 0xCC; baro_jump.timestampMsg = 60000;
    trackUpdateFromMessage(&baro_jump);
    if (a->altitude != 1000 || !a->pending_altitude_valid) {
        fprintf(stderr, "FAIL [alt_review]: baro/HAE alternation bypassed baro jump filter (alt=%d)!\n", a->altitude);
        return 1;
    }

    // 4. Stale hae_delta (>15s old) MUST NOT fabricate altitude_hae on a fresh baro altitude
    reset_test_state();
    uint32_t addr2 = 0x397202;
    struct modesMessage dmsg = make_alt_msg(addr2, 17, 10000, 0, 0, 0);
    dmsg.hae_delta = 500;
    dmsg.bFlags |= MODES_ACFLAGS_HAE_DELTA_VALID;
    dmsg.msgbits = 112; dmsg.msg[0] = 0x8D; dmsg.msg[5] = 0x10;
    struct aircraft *a2 = trackUpdateFromMessage(&dmsg);
    if (!(a2->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) || a2->altitude_hae != 10500 ||
        a2->altitude_hae_source != SOURCE_ADSB || !a2->altitude_hae_derived) {
        fprintf(stderr, "FAIL [alt_review]: fresh baro+delta failed to derive HAE\n");
        return 1;
    }
    // Derived HAE expires cleanly after 15s via trackPeriodicUpdate()
    test_clock_ms += 20000;
    trackPeriodicUpdate();
    if (a2->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) {
        fprintf(stderr, "FAIL [alt_review]: expired derived HAE was not cleared!\n");
        return 1;
    }
    struct modesMessage b_only = make_alt_msg(addr2, 17, 11000, 0, 0, 0);
    b_only.msgbits = 112; b_only.msg[0] = 0x8D; b_only.msg[5] = 0x11;
    trackUpdateFromMessage(&b_only);
    if (a2->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) {
        fprintf(stderr, "FAIL [alt_review]: stale hae_delta fabricated altitude_hae!\n");
        return 1;
    }

    // 5. Lower-priority derived HAE MUST NOT overwrite a recent explicit ADSB HAE,
    //    and an aberrant hae_delta jump MUST be held pending just like explicit HAE.
    reset_test_state();
    uint32_t addr3 = 0x397203;
    struct modesMessage exp_hae = make_alt_msg(addr3, 17, 12000, 1, 0, 0);
    exp_hae.msgbits = 112; exp_hae.msg[0] = 0x8D; exp_hae.msg[5] = 0x20;
    struct aircraft *a3 = trackUpdateFromMessage(&exp_hae);
    test_clock_ms += 2000;
    struct modesMessage df4_baro_d = make_alt_msg(addr3, 4, 11500, 0, 0, 0);
    df4_baro_d.hae_delta = 300;
    df4_baro_d.bFlags |= MODES_ACFLAGS_HAE_DELTA_VALID;
    df4_baro_d.msgbits = 56;
    trackUpdateFromMessage(&df4_baro_d);
    if (a3->altitude_hae != 12000 || a3->altitude_hae_source != SOURCE_ADSB ||
        !(a3->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) || a3->altitude_hae_derived != 0) {
        fprintf(stderr, "FAIL [alt_review]: lower-priority derived HAE overwrote explicit ADSB HAE (hae=%d src=%d drv=%d)\n",
                a3->altitude_hae, a3->altitude_hae_source, a3->altitude_hae_derived);
        return 1;
    }
    // Aberrant ADSB hae_delta (+20,000 ft jump in 2s) must be held pending, not accepted!
    test_clock_ms += 2000;
    struct modesMessage bad_delta = make_alt_msg(addr3, 17, 11600, 0, 0, 0);
    bad_delta.hae_delta = 20000;
    bad_delta.bFlags |= MODES_ACFLAGS_HAE_DELTA_VALID;
    bad_delta.msgbits = 112; bad_delta.msg[0] = 0x8D; bad_delta.msg[5] = 0x21;
    trackUpdateFromMessage(&bad_delta);
    if (a3->altitude_hae != 12000 || !a3->pending_altitude_hae_valid) {
        fprintf(stderr, "FAIL [alt_review]: aberrant hae_delta bypassed HAE jump filter (hae=%d pending=%d)\n",
                a3->altitude_hae, a3->pending_altitude_hae_valid);
        return 1;
    }
    // Advancing 20s must NOT expire a valid EXPLICIT HAE via the derived-HAE expiry check
    test_clock_ms += 20000;
    trackPeriodicUpdate();
    if (!(a3->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) || a3->altitude_hae != 12000) {
        fprintf(stderr, "FAIL [alt_review]: explicit HAE was erroneously cleared by derived expiry!\n");
        return 1;
    }

    // 6. Derived HAE provenance must be min(altitude_source, hae_delta_source)
    reset_test_state();
    uint32_t addr4 = 0x397204;
    struct modesMessage df4_baro = make_alt_msg(addr4, 4, 11200, 0, 0, 0); // SOURCE_MODE_S_CHECKED
    df4_baro.msgbits = 56;
    struct aircraft *a4 = trackUpdateFromMessage(&df4_baro);
    test_clock_ms += 1000;
    struct modesMessage delta_only;
    memset(&delta_only, 0, sizeof(delta_only));
    delta_only.msgtype = 17; delta_only.addr = addr4; delta_only.hae_delta = 400;
    delta_only.bFlags = MODES_ACFLAGS_HAE_DELTA_VALID;
    delta_only.msgbits = 112; delta_only.msg[0] = 0x8D; delta_only.msg[5] = 0x12; delta_only.timestampMsg = 99999;
    trackUpdateFromMessage(&delta_only); // fresh ADSB delta
    if (!(a4->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) ||
        a4->altitude_hae != 11600 ||
        a4->altitude_hae_source != SOURCE_MODE_S_CHECKED) {
        fprintf(stderr, "FAIL [alt_review]: derived HAE provenance wrong (hae=%d src=%d)\n",
                a4->altitude_hae, a4->altitude_hae_source);
        return 1;
    }

    printf("PASS [alt_review]: dup1/dup2 (sup++), distinct confirm, corrected DF17, baro/HAE indep, aberrant/lower-prio delta & expiry OK\n");
    return 0;
}

static int test_alt_diagnostics_and_quality(void) {
    reset_test_state();

    // 1. Source label mapping
    if (strcmp(trackAltSourceName(SOURCE_ADSB), "adsb") != 0 ||
        strcmp(trackAltSourceName(SOURCE_MODE_S_CHECKED), "mode_s_checked") != 0 ||
        strcmp(trackAltSourceName(SOURCE_MODE_S), "mode_s") != 0 ||
        strcmp(trackAltSourceName(SOURCE_MLAT), "mlat") != 0 ||
        strcmp(trackAltSourceName(SOURCE_NONE), "none") != 0) {
        fprintf(stderr, "FAIL [alt_diag]: trackAltSourceName mismatch\n");
        return 1;
    }

    // 2. Two distinct bit-corrected SOURCE_MODE_S frames must NEVER confirm a brutal jump
    //    even over a SOURCE_MODE_S baseline.
    uint32_t addr = 0xAB1100;
    struct modesMessage base = make_alt_msg(addr, 17, 10000, 0, 2, 0); // message_source() -> SOURCE_MODE_S
    base.msgbits = 112; base.msg[0] = 0x8D; base.msg[1] = 0x01; base.timestampMsg = 1000;
    struct aircraft *a = trackUpdateFromMessage(&base);
    if (!a || a->altitude != 10000 || a->altitude_source != SOURCE_MODE_S) {
        fprintf(stderr, "FAIL [alt_diag]: baseline MODE_S not accepted\n");
        return 1;
    }

    test_clock_ms += 1000;
    struct modesMessage corr1 = make_alt_msg(addr, 17, 35000, 0, 2, 0);
    corr1.msgbits = 112; corr1.msg[0] = 0x8D; corr1.msg[1] = 0x02; corr1.timestampMsg = 2000;
    trackUpdateFromMessage(&corr1);

    test_clock_ms += 1000;
    struct modesMessage corr2 = make_alt_msg(addr, 17, 35000, 0, 2, 0);
    corr2.msgbits = 112; corr2.msg[0] = 0x8D; corr2.msg[1] = 0x03; corr2.timestampMsg = 3000;
    trackUpdateFromMessage(&corr2);

    if (a->altitude != 10000 || a->pending_altitude_valid != 0 ||
        Modes.stats_current.altitude_rejected_jump != 2 ||
        Modes.stats_current.altitude_confirmed != 0) {
        fprintf(stderr, "FAIL [alt_diag]: bit-corrected frames confirmed jump over MODE_S (alt=%d pending=%d rej_jump=%u conf=%u)\n",
                a->altitude, a->pending_altitude_valid,
                Modes.stats_current.altitude_rejected_jump,
                Modes.stats_current.altitude_confirmed);
        return 1;
    }

    // 3. Lower-priority pending frame must NOT combine with 1 reliable frame to confirm a brutal jump
    uint32_t addr2 = 0xAB1101;
    struct modesMessage adsb_ok = make_alt_msg(addr2, 17, 12000, 0, 0, 0);
    adsb_ok.msgbits = 112; adsb_ok.msg[0] = 0x8D; adsb_ok.msg[1] = 0x10; adsb_ok.timestampMsg = 4000;
    struct aircraft *a2 = trackUpdateFromMessage(&adsb_ok);
    // Simulate a weaker pending jump already stored (e.g. from earlier lower-priority state)
    a2->pending_altitude = 38000;
    a2->pending_altitude_time = test_clock_ms + 1000;
    a2->pending_altitude_tsmsg = 4500;
    a2->pending_altitude_source = SOURCE_MODE_S_CHECKED;
    a2->pending_altitude_msglen = 0;
    a2->pending_altitude_valid = 1;

    test_clock_ms += 2000;
    struct modesMessage single_adsb = make_alt_msg(addr2, 17, 38000, 0, 0, 0);
    single_adsb.msgbits = 112; single_adsb.msg[0] = 0x8D; single_adsb.msg[1] = 0x11; single_adsb.timestampMsg = 5000;
    trackUpdateFromMessage(&single_adsb);
    if (a2->altitude != 12000 || Modes.stats_current.altitude_confirmed != 0 ||
        Modes.stats_current.altitude_pending != 1) {
        fprintf(stderr, "FAIL [alt_diag]: weak pending + 1 ADSB confirmed jump (alt=%d conf=%u pend=%u)\n",
                a2->altitude, Modes.stats_current.altitude_confirmed, Modes.stats_current.altitude_pending);
        return 1;
    }

    // 4. Second distinct clean ADSB confirms jump and increments altitude_confirmed
    test_clock_ms += 1000;
    struct modesMessage second_adsb = make_alt_msg(addr2, 17, 38000, 0, 0, 0);
    second_adsb.msgbits = 112; second_adsb.msg[0] = 0x8D; second_adsb.msg[1] = 0x12; second_adsb.timestampMsg = 6000;
    trackUpdateFromMessage(&second_adsb);
    if (a2->altitude != 38000 || Modes.stats_current.altitude_confirmed != 1) {
        fprintf(stderr, "FAIL [alt_diag]: second distinct clean ADSB failed to confirm (alt=%d conf=%u)\n",
                a2->altitude, Modes.stats_current.altitude_confirmed);
        return 1;
    }

    // 5. Lower-priority frame inside source TTL increments altitude_rejected_source
    test_clock_ms += 1000;
    struct modesMessage low_src = make_alt_msg(addr2, 4, 38100, 0, 0, 0);
    trackUpdateFromMessage(&low_src);
    if (Modes.stats_current.altitude_rejected_source != 1) {
        fprintf(stderr, "FAIL [alt_diag]: altitude_rejected_source=%u (expected 1)\n",
                Modes.stats_current.altitude_rejected_source);
        return 1;
    }

    // 6. Reception gap resumption: +8,000 ft after 40s silence is legitimate (12,000 ft/min < 12,500 ft/min)
    unsigned int pend_before = Modes.stats_current.altitude_pending;
    unsigned int rej_before  = Modes.stats_current.altitude_rejected_jump;
    test_clock_ms += 40000;
    struct modesMessage after_gap = make_alt_msg(addr2, 17, 30000, 0, 0, 0);
    after_gap.msgbits = 112; after_gap.msg[0] = 0x8D; after_gap.msg[1] = 0x13; after_gap.timestampMsg = 7000;
    trackUpdateFromMessage(&after_gap);
    if (a2->altitude != 30000 ||
        Modes.stats_current.altitude_pending != pend_before ||
        Modes.stats_current.altitude_rejected_jump != rej_before) {
        fprintf(stderr, "FAIL [alt_diag]: legitimate climb/descent after 40s gap rejected (alt=%d)\n", a2->altitude);
        return 1;
    }

    printf("PASS [alt_diag]: source labels, corrected MODE_S block, weak-pending block, counters & gap resume OK\n");
    return 0;
}

int main(void) {
    int failures = 0;
    if (modesChecksumInit(1) != 0) {
        fprintf(stderr, "FAIL: modesChecksumInit(1) failed\n");
        return 1;
    }
    failures += test_aircraft_hash_and_non_icao();
    failures += test_hash_collisions_expiry_reappear();
    failures += test_icao_filter_dynamic_50k();
    failures += test_icao_filter_add_policy();
#ifdef TRACK_TESTING
    failures += test_hash_alloc_failure_and_periodic_reset();
#endif
    failures += test_cpr_legit_and_reliability();
    failures += test_position_confirmation_rule();
    failures += test_cpr_aberrant_refused_recovery();
    failures += test_cpr_null_island_stale_range_and_bearing();
    failures += test_cpr_ground_air_transition();
    failures += test_cpr_review_guards();
    failures += test_alt_approach_spike_and_recovery();
    failures += test_alt_jump_confirmation_and_legit_rates();
    failures += test_alt_source_priority_and_hae();
    failures += test_alt_review_guards();
    failures += test_alt_diagnostics_and_quality();

    trackReset();
    icaoFilterDestroy();
    modesChecksumCleanup();

    if (failures == 0)
        printf("All tracktests passed!\n");
    return failures ? 1 : 0;
}

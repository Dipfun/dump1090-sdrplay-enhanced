// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Dipfun
//
// demodv2tests.c: the V2 aircraft cache must forget aircraft that have left.

#include "demod_v2.c"

#define SECOND 12000000ULL

static void check(int ok, const char *what) {
    if (!ok) {
        fprintf(stderr, "FAIL [v2_aircraft_cache]: %s\n", what);
        exit(1);
    }
}

static void hear(uint32_t icao, uint64_t ts12) {
    icaoFilterAdd(icao);
    v2_rf_update(icao, ts12, 1, 1000.0);
}

// Every live entry is listed exactly once, and no address is stored twice.
static void check_consistent(void) {
    int valid = 0;
    for (int i = 0; i < V2_RF_CACHE_SIZE; i++) valid += g_rf_cache[i].valid ? 1 : 0;
    check(valid == g_rf_count, "list and table disagree");
    for (int i = 0; i < g_rf_count; i++) {
        check(g_rf_cache[g_rf_valid_idx[i]].valid, "listed entry is empty");
        for (int j = 0; j < i; j++)
            check(g_rf_cache[g_rf_valid_idx[i]].icao != g_rf_cache[g_rf_valid_idx[j]].icao, "address stored twice");
    }
}

static const struct v2_rf_entry *find(uint32_t icao) {
    for (int i = 0; i < g_rf_count; i++)
        if (g_rf_cache[g_rf_valid_idx[i]].icao == icao) return &g_rf_cache[g_rf_valid_idx[i]];
    return NULL;
}

int main(void) {
    const uint32_t stays = 0x4840D6, returns = 0x380001;
    uint64_t now = SECOND;

    // Waves of aircraft pass through; only one stays. Count after each has left.
    icaoFilterInit();
    for (uint32_t wave = 0; wave < 20; wave++) {
        for (uint32_t i = 0; i < 300; i++) hear(0x380001 + wave * 300 + i, now);
        hear(stays, now);
        check_consistent();
        check(g_rf_count > 200, "aircraft still heard must be kept");

        icaoFilterInit();       // what two filter expiries do to silent aircraft
        now += 120 * SECOND;
        hear(stays, now);
        check_consistent();
        check(g_rf_count == 1, "departed aircraft are still searched");
        check(find(stays) != NULL, "the aircraft still heard was forgotten");
    }

    // An aircraft that comes back is usable from its first message, without its old frequency.
    check(find(returns) == NULL, "departed aircraft still present");
    icaoFilterAdd(returns);
    v2_rf_update(returns, now + SECOND, 1, 90000.0);
    const struct v2_rf_entry *e = find(returns);
    check(e && e->clean_hits == 1 && e->n_obs == 1 && e->freq_hz == 90000.0, "returning aircraft not learned again");

    // A hole left before an entry in its probe sequence must not create a duplicate.
    uint32_t a = 0x400000, b = a + 1;
    while (v2_rf_hash(b) != v2_rf_hash(a)) b++;
    icaoFilterInit();
    now += 120 * SECOND;
    hear(a, now);
    hear(b, now);
    icaoFilterInit();
    icaoFilterAdd(b);
    now += 2 * SECOND;
    hear(b, now);               // purges a, which sat in front of b
    hear(b, now + 1);
    check_consistent();
    check(g_rf_count == 1 && find(b)->clean_hits == 3, "collision entry lost after a purge");

    printf("PASS [v2_aircraft_cache]: departed aircraft forgotten, returning aircraft learned again\n");
    return 0;
}

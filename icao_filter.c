// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// icao_filter.c: hashtable for ICAO addresses
//
// Modifications: 2026-12-27 to 2027-01-02 by Dipfun (see CHANGELOG.md).
//
// Copyright (c) 2014,2015 Oliver Jowett <oliver@mutability.co.uk>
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

// Initial and maximum hash table sizes (must be powers of two):
#define ICAO_FILTER_INIT_SIZE 256
#define ICAO_FILTER_MAX_SIZE  65536

// Millis between filter expiry flips:
#define MODES_ICAO_FILTER_TTL 60000

// Open-addressed hash table with linear probing.
// Maintain two dynamic tables and switch between them to age out entries.
struct icao_table {
    uint32_t *entries;
    uint32_t size;
    uint32_t count;
};

static struct icao_table icao_filter_a;
static struct icao_table icao_filter_b;
static struct icao_table *icao_filter_active;
static uint64_t icao_next_flip = 0;

static uint32_t icaoHash(uint32_t a, uint32_t size)
{
    // Jenkins one-at-a-time hash, unrolled for 3 bytes
    uint32_t hash = 0;

    hash += a & 0xff;
    hash += hash << 10;
    hash ^= hash >> 6;

    hash += (a >> 8) & 0xff;
    hash += (hash << 10);
    hash ^= (hash >> 6);

    hash += (a >> 16) & 0xff;
    hash += (hash << 10);
    hash ^= (hash >> 6);

    hash += (hash << 3);
    hash ^= (hash >> 11);
    hash += (hash << 15);

    return hash & (size - 1);
}

static int icaoTableAlloc(struct icao_table *t, uint32_t size)
{
    uint32_t *entries = (uint32_t *) calloc(size, sizeof(*entries));
    if (!entries)
        return 0;
    free(t->entries);
    t->entries = entries;
    t->size = size;
    t->count = 0;
    return 1;
}

static int icaoTableResize(struct icao_table *t, uint32_t new_size)
{
    uint32_t *new_entries = (uint32_t *) calloc(new_size, sizeof(*new_entries));
    if (!new_entries)
        return 0;

    for (uint32_t i = 0; i < t->size; i++) {
        uint32_t addr = t->entries[i];
        if (!addr)
            continue;
        uint32_t h = icaoHash(addr, new_size);
        while (new_entries[h])
            h = (h + 1) & (new_size - 1);
        new_entries[h] = addr;
    }

    free(t->entries);
    t->entries = new_entries;
    t->size = new_size;
    return 1;
}

static void icaoTableClear(struct icao_table *t)
{
    if (!t->entries) {
        (void) icaoTableAlloc(t, ICAO_FILTER_INIT_SIZE);
        return;
    }
    if (t->size > ICAO_FILTER_INIT_SIZE) {
        // Shrink back to initial size on flip so transient bursts don't pin RAM forever
        if (icaoTableAlloc(t, ICAO_FILTER_INIT_SIZE))
            return;
    }
    memset(t->entries, 0, t->size * sizeof(*t->entries));
    t->count = 0;
}

void icaoFilterDestroy(void)
{
    free(icao_filter_a.entries);
    free(icao_filter_b.entries);
    memset(&icao_filter_a, 0, sizeof(icao_filter_a));
    memset(&icao_filter_b, 0, sizeof(icao_filter_b));
    icao_filter_active = NULL;
    icao_next_flip = 0;
}

void icaoFilterInit()
{
    icaoFilterDestroy();
    (void) icaoTableAlloc(&icao_filter_a, ICAO_FILTER_INIT_SIZE);
    (void) icaoTableAlloc(&icao_filter_b, ICAO_FILTER_INIT_SIZE);
    icao_filter_active = &icao_filter_a;
    icao_next_flip = 0;
}

void icaoFilterGetStats(uint32_t *active_size, uint32_t *active_count,
                        uint32_t *inactive_size, uint32_t *inactive_count)
{
    struct icao_table *active = icao_filter_active ? icao_filter_active : &icao_filter_a;
    struct icao_table *inactive = (active == &icao_filter_a) ? &icao_filter_b : &icao_filter_a;
    if (active_size) *active_size = active->size;
    if (active_count) *active_count = active->count;
    if (inactive_size) *inactive_size = inactive->size;
    if (inactive_count) *inactive_count = inactive->count;
}

void icaoFilterAdd(uint32_t addr)
{
    if (!addr)
        return;

    if (!icao_filter_active || !icao_filter_active->entries) {
        icaoFilterInit();
        if (!icao_filter_active || !icao_filter_active->entries)
            return;
    }

    struct icao_table *t = icao_filter_active;

    // Resize before inserting if occupancy would exceed 33%
    if ((uint64_t)(t->count + 1) * 3 > t->size && t->size < ICAO_FILTER_MAX_SIZE) {
        uint32_t new_size = t->size * 2;
        if (new_size > ICAO_FILTER_MAX_SIZE)
            new_size = ICAO_FILTER_MAX_SIZE;
        (void) icaoTableResize(t, new_size);
    }

    uint32_t h0, h;
    h0 = h = icaoHash(addr, t->size);
    while (t->entries[h] && t->entries[h] != addr) {
        h = (h + 1) & (t->size - 1);
        if (h == h0) {
            fprintf(stderr, "ICAO hash table full (size=%u)\n", t->size);
            return;
        }
    }
    if (!t->entries[h]) {
        t->entries[h] = addr;
        t->count++;
    }
}

static int icaoTableTest(const struct icao_table *t, uint32_t addr)
{
    if (!t || !t->entries || t->size == 0)
        return 0;

    uint32_t h0, h;
    h0 = h = icaoHash(addr, t->size);
    while (t->entries[h] && t->entries[h] != addr) {
        h = (h + 1) & (t->size - 1);
        if (h == h0)
            return 0;
    }
    return t->entries[h] == addr;
}

int icaoFilterTest(uint32_t addr)
{
    if (!addr)
        return 0;
    if (icaoTableTest(&icao_filter_a, addr))
        return 1;
    if (icaoTableTest(&icao_filter_b, addr))
        return 1;
    return 0;
}

static uint32_t icaoTableTestFuzzy(const struct icao_table *t, uint32_t partial)
{
    if (!t || !t->entries || t->size == 0)
        return 0;

    for (uint32_t i = 0; i < t->size; i++) {
        uint32_t entry = t->entries[i];
        if (entry && (entry & 0x00ffff) == partial)
            return entry;
    }
    return 0;
}

uint32_t icaoFilterTestFuzzy(uint32_t partial)
{
    uint32_t match;
    partial &= 0x00ffff;
    if ((match = icaoTableTestFuzzy(&icao_filter_a, partial)) != 0)
        return match;
    if ((match = icaoTableTestFuzzy(&icao_filter_b, partial)) != 0)
        return match;
    return 0;
}

// call this periodically:
void icaoFilterExpire()
{
    uint64_t now = mstime();

    if (now >= icao_next_flip) {
        if (!icao_filter_active) {
            icaoFilterInit();
        } else if (icao_filter_active == &icao_filter_a) {
            icaoTableClear(&icao_filter_b);
            icao_filter_active = &icao_filter_b;
        } else {
            icaoTableClear(&icao_filter_a);
            icao_filter_active = &icao_filter_a;
        }
        icao_next_flip = now + MODES_ICAO_FILTER_TTL;
    }
}

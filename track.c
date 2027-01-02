// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// track.c: aircraft state tracking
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

// This file incorporates work covered by the following copyright and  
// permission notice:
//
//   Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
//
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are
//   met:
//
//    *  Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//    *  Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
//   "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
//   LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
//   A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
//   HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
//   SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
//   LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
//   DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
//   THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
//   (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
//   OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "dump1090.h"

/* #define DEBUG_CPR_CHECKS */

#define TRACK_HASH_INIT_SIZE 1024
#define TRACK_HASH_MAX_SIZE  65536

//
//=========================================================================
//
// Aircraft registry and hash index
//

static struct aircraft **track_hash_buckets = NULL;
static size_t track_hash_size = 0;
static size_t track_hash_count = 0;
static size_t track_hash_resizes = 0;
static uint64_t track_next_update = 0;

#ifdef TRACK_TESTING
static int track_fail_alloc_countdown = 0;
void trackSetAllocFailCountdown(int count) {
    track_fail_alloc_countdown = count;
}
static int track_should_fail_alloc(void) {
    if (track_fail_alloc_countdown > 0) {
        track_fail_alloc_countdown--;
        return 1;
    }
    return 0;
}
#else
static int track_should_fail_alloc(void) {
    return 0;
}
#endif

// Mix all 32 bits of addr (including bit 24 MODES_NON_ICAO_ADDRESS)
// so ICAO and non-ICAO addresses with the same 24-bit suffix stay distinct.
static uint32_t spreadAddress(uint32_t addr) {
    uint32_t h = addr;
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    h ^= h >> 16;
    return h;
}

static int trackHashResize(size_t new_size) {
    if (track_should_fail_alloc())
        return 0;

    struct aircraft **new_buckets = (struct aircraft **) calloc(new_size, sizeof(*new_buckets));
    if (!new_buckets)
        return 0;

    size_t mask = new_size - 1;
    for (size_t i = 0; i < track_hash_size; i++) {
        struct aircraft *a = track_hash_buckets[i];
        while (a) {
            struct aircraft *next = a->next_hash;
            size_t b = spreadAddress(a->addr) & mask;
            a->next_hash = new_buckets[b];
            new_buckets[b] = a;
            a = next;
        }
    }

    free(track_hash_buckets);
    track_hash_buckets = new_buckets;
    track_hash_size = new_size;
    track_hash_resizes++;
    return 1;
}

// Returns 1 if inserted into the hash index, 0 if initial allocation failed.
// On a failed grow-resize, the existing table remains valid and insertion proceeds.
static int trackHashInsert(struct aircraft *a) {
    if (!track_hash_buckets) {
        if (!trackHashResize(TRACK_HASH_INIT_SIZE))
            return 0;
        track_hash_resizes = 0;
    } else if (track_hash_count >= track_hash_size && track_hash_size < TRACK_HASH_MAX_SIZE) {
        (void) trackHashResize(track_hash_size * 2);
    }

    size_t b = spreadAddress(a->addr) & (track_hash_size - 1);
    a->next_hash = track_hash_buckets[b];
    track_hash_buckets[b] = a;
    track_hash_count++;
    return 1;
}

static void trackHashRemove(struct aircraft *a) {
    if (!track_hash_buckets || track_hash_size == 0)
        return;

    size_t b = spreadAddress(a->addr) & (track_hash_size - 1);
    struct aircraft **pp = &track_hash_buckets[b];
    while (*pp) {
        if (*pp == a) {
            *pp = a->next_hash;
            a->next_hash = NULL;
            if (track_hash_count > 0)
                track_hash_count--;
            return;
        }
        pp = &(*pp)->next_hash;
    }
}

static uint64_t alt_debug_last_ms = 0;

void trackReset(void) {
    struct aircraft *a = Modes.aircrafts;
    while (a) {
        struct aircraft *next = a->next;
        free(a);
        a = next;
    }
    Modes.aircrafts = NULL;

    free(track_hash_buckets);
    track_hash_buckets = NULL;
    track_hash_size = 0;
    track_hash_count = 0;
    track_hash_resizes = 0;
    track_next_update = 0;
    alt_debug_last_ms = 0;
}

void trackGetHashStats(size_t *buckets, size_t *count, size_t *max_chain, size_t *resizes) {
    if (buckets) *buckets = track_hash_size;
    if (count) *count = track_hash_count;
    if (resizes) *resizes = track_hash_resizes;
    if (max_chain) {
        size_t mc = 0;
        for (size_t i = 0; i < track_hash_size; i++) {
            size_t len = 0;
            for (struct aircraft *a = track_hash_buckets[i]; a; a = a->next_hash)
                len++;
            if (len > mc)
                mc = len;
        }
        *max_chain = mc;
    }
}

//
// Return a new aircraft structure for the linked list of tracked
// aircraft
//
struct aircraft *trackCreateAircraft(struct modesMessage *mm) {
    static struct aircraft zeroAircraft;
    struct aircraft *a = (struct aircraft *) malloc(sizeof(*a));
    int i;

    if (!a)
        return NULL;

    // Default everything to zero/NULL
    *a = zeroAircraft;

    // Now initialise things that should not be 0/NULL to their defaults
    a->addr = mm->addr;
    for (i = 0; i < 8; ++i)
        a->signalLevel[i] = 1e-5;
    a->signalNext = 0;

    // mm->msgtype 32 is used to represent Mode A/C. These values can never change, so 
    // set them once here during initialisation, and don't bother to set them every 
    // time this ModeA/C is received again in the future
    if (mm->msgtype == 32) {
        int modeC      = ModeAToModeC(mm->modeA | mm->fs);
        a->modeACflags = MODEAC_MSG_FLAG;
        if (modeC < -12) {
            a->modeACflags |= MODEAC_MSG_MODEA_ONLY;
        } else {
            mm->altitude = modeC * 100;
            mm->bFlags  |= MODES_ACFLAGS_ALTITUDE_VALID;
        }
    }

    // Copy the first message so we can emit it later when a second message arrives.
    a->first_message = *mm;

    Modes.stats_current.unique_aircraft++;

    return (a);
}

//
//=========================================================================
//
// Return the aircraft with the specified address, or NULL if no aircraft
// exists with this address.
//
struct aircraft *trackFindAircraft(uint32_t addr) {
    if (!track_hash_buckets || track_hash_size == 0)
        return NULL;

    size_t b = spreadAddress(addr) & (track_hash_size - 1);
    struct aircraft *a = track_hash_buckets[b];
    while (a) {
        if (a->addr == addr)
            return a;
        a = a->next_hash;
    }
    return NULL;
}

//
//=========================================================================
//
// Shared consistency helpers: geometry, coordinates, speed and refused places
//

// Distance between points on a spherical earth.
// This has up to 0.5% error because the earth isn't actually spherical
// (but we don't use it in situations where that matters)
static double greatcircle(double lat0, double lon0, double lat1, double lon1)
{
    lat0 = lat0 * M_PI / 180.0;
    lon0 = lon0 * M_PI / 180.0;
    lat1 = lat1 * M_PI / 180.0;
    lon1 = lon1 * M_PI / 180.0;

    // avoid NaN
    if (fabs(lat0 - lat1) < 0.0001 && fabs(lon0 - lon1) < 0.0001)
        return 0.0;

    return 6371e3 * acos(sin(lat0) * sin(lat1) + cos(lat0) * cos(lat1) * cos(fabs(lon0 - lon1)));
}

static void update_range_histogram(double lat, double lon)
{
    if (Modes.stats_range_histo && (Modes.bUserFlags & MODES_USER_LATLON_VALID)) {
        double range = greatcircle(Modes.fUserLat, Modes.fUserLon, lat, lon);
        int bucket = round(range / Modes.maxRange * RANGE_BUCKET_COUNT);

        if (bucket < 0)
            bucket = 0;
        else if (bucket >= RANGE_BUCKET_COUNT)
            bucket = RANGE_BUCKET_COUNT-1;

        ++Modes.stats_current.range_histogram[bucket];
    }
}

// Validate geographic coordinates and reject NaN/Inf, out-of-range, and Null Island (0, 0).
static int coords_valid(double lat, double lon)
{
    if (!isfinite(lat) || !isfinite(lon))
        return 0;
    if (fabs(lat) > 90.0 || fabs(lon) > 180.0)
        return 0;
    if (fabs(lat) < 1e-6 && fabs(lon) < 1e-6)
        return 0;
    return 1;
}

// Initial great-circle bearing from (lat0, lon0) to (lat1, lon1) in degrees [0, 360).
static double bearing_deg(double lat0, double lon0, double lat1, double lon1)
{
    double rlat0 = lat0 * M_PI / 180.0;
    double rlat1 = lat1 * M_PI / 180.0;
    double dlon  = (lon1 - lon0) * M_PI / 180.0;

    double y = sin(dlon) * cos(rlat1);
    double x = cos(rlat0) * sin(rlat1) - sin(rlat0) * cos(rlat1) * cos(dlon);
    double brg = atan2(y, x) * 180.0 / M_PI;
    if (brg < 0.0)
        brg += 360.0;
    return brg;
}

static int place_is_refused(const struct aircraft *a, double lat, double lon, uint64_t now)
{
    for (int i = 0; i < TRACK_REFUSED_PLACES; i++) {
        const struct refused_place *r = &a->refused_places[i];
        // Skip lapsed places, and those noted in the future after a clock step back.
        if (now > r->expires || r->expires - now > TRACK_AIRCRAFT_POSITION_TTL)
            continue;
        if (greatcircle(r->lat, r->lon, lat, lon) < TRACK_REFUSED_RADIUS_M)
            return 1;
    }
    return 0;
}

// Remember a place for one position lifetime. A place already refused keeps its
// deadline: an aircraft that really is there must not be shut out for longer.
static void refuse_place(struct aircraft *a, double lat, double lon, uint64_t now)
{
    if (!isfinite(lat) || !isfinite(lon) || place_is_refused(a, lat, lon, now))
        return;

    struct refused_place *slot = a->refused_places;
    for (int i = 1; i < TRACK_REFUSED_PLACES; i++) {
        if (a->refused_places[i].expires < slot->expires)
            slot = &a->refused_places[i];
    }
    slot->lat = lat;
    slot->lon = lon;
    slot->expires = now + TRACK_AIRCRAFT_POSITION_TTL;
}

static void count_agreeing_position(struct aircraft *a, int is_odd)
{
    if (a->agreeing_positions < TRACK_CONFIRM_MAX)
        a->agreeing_positions++;
    a->agreeing_formats |= is_odd ? 2u : 1u;
}

static void forget_agreeing_positions(struct aircraft *a)
{
    a->agreeing_positions = 0;
    a->agreeing_formats = 0;
}

// The even and odd formats place an aircraft on two different grids, so a decoding
// mistake rarely agrees with both. Unless a single position is enough, require both.
int trackPositionConfirmed(const struct aircraft *a)
{
    unsigned needed = Modes.position_confirm > 0 ? (unsigned) Modes.position_confirm : TRACK_CONFIRM_DEFAULT;

    if (a->agreeing_positions < needed)
        return 0;
    return needed == 1 || a->agreeing_formats == 3u;
}

// Estimate the conservative speed allowance used by the position consistency check.
static int speed_check_speed_limit(const struct aircraft *a, const struct modesMessage *mm,
                                   uint64_t now, int surface)
{
    int speed;

    if ((mm->bFlags & MODES_ACFLAGS_SPEED_VALID) && (a->bFlags & MODES_ACFLAGS_SPEED_VALID))
        speed = (mm->velocity + a->speed) / 2;
    else if (mm->bFlags & MODES_ACFLAGS_SPEED_VALID)
        speed = mm->velocity;
    else if ((a->bFlags & MODES_ACFLAGS_SPEED_VALID) && now >= a->seenSpeed && (now - a->seenSpeed) < 30000)
        speed = a->speed;
    else
        speed = surface ? 100 : 600; // guess

    // Work out a reasonable speed to use:
    //  current speed + 1/3
    //  surface speed min 20kt, max 150kt
    //  airborne speed min 200kt, no max
    speed = speed * 4 / 3;
    if (surface) {
        if (speed < 20)
            speed = 20;
        if (speed > 150)
            speed = 150;
    } else {
        if (speed < 200)
            speed = 200;
    }

    return speed;
}

// return true if it's OK for the aircraft to have travelled from its last known position
// to a new position at (lat,lon,surface) at a time of now.
static int speed_check(struct aircraft *a, struct modesMessage *mm, double lat, double lon, uint64_t now, int surface)
{
    uint64_t elapsed;
    double distance;
    double range;
    int speed;
    int inrange;

    // Never use an unconfirmed/provisional local position as a speed-check reference.
    if (!a->has_validated_ref)
        return 1; // no validated reference, assume OK

    // Reject stale/backward timestamps
    if (now < a->seenRefLatLon)
        return 0;

    elapsed = now - a->seenRefLatLon;
    speed = speed_check_speed_limit(a, mm, now, surface);

    // 100m (surface) or 500m (airborne) base distance to allow for minor errors,
    // plus distance covered at the given speed for the elapsed time + 1 second.
    range = (surface ? 0.1e3 : 0.5e3) + ((elapsed + 1000.0) / 1000.0) * (speed * 1852.0 / 3600.0);

    // find actual distance against validated reference
    distance = greatcircle(a->ref_lat, a->ref_lon, lat, lon);

    // Weight airborne speed check by agreement between bearing and ground track.
    // Only apply when the LATEST track came from ground velocity (a->track_is_ground),
    // recent (<10s), non-MLAT, above 2 km, and clearly opposing (>110 deg).
    if (!surface && distance > 2000.0 &&
        (a->bFlags & MODES_ACFLAGS_HEADING_VALID) &&
        a->track_is_ground &&
        !(a->bFlags & MODES_ACFLAGS_FROM_MLAT) &&
        now >= a->seenTrack && (now - a->seenTrack) < 10000 &&
        speed >= 150) {
        double brg = bearing_deg(a->ref_lat, a->ref_lon, lat, lon);
        double course_gap = fabs(brg - (double)a->track);
        if (course_gap > 180.0)
            course_gap = 360.0 - course_gap;
        if (course_gap > 110.0) {
            range *= 0.45;
            if (range < 2000.0)
                range = 2000.0;
        }
    }

    inrange = (distance <= range);
#ifdef DEBUG_CPR_CHECKS
    if (!inrange) {
        fprintf(stderr, "Speed check failed: %06x: %.3f,%.3f -> %.3f,%.3f in %.1f seconds, max speed %d kt, range %.1fkm, actual %.1fkm\n",
                a->addr, a->lat, a->lon, lat, lon, elapsed/1000.0, speed, range/1000.0, distance/1000.0);
    }
#endif

    return inrange;
}

//
//=========================================================================
//
// CPR position tracking
//

// Reject invalid coordinates and positions already discarded for this aircraft.
// Shared by global and local CPR validation; each caller maps rejection to its own error code.
static int position_rejected_by_validation(const struct aircraft *a, double lat, double lon, uint64_t now)
{
    // reject (0, 0), NaN/Inf, and out-of-bounds coordinates
    if (!coords_valid(lat, lon)) {
        Modes.stats_current.cpr_filtered++;
        return 1;
    }

    // reject positions recently discarded for this aircraft
    if (place_is_refused(a, lat, lon, now)) {
        Modes.stats_current.cpr_filtered++;
        return 1;
    }

    return 0;
}

static int global_cpr_surface_reference(const struct aircraft *a, unsigned *nuc,
                                        double *reflat, double *reflon)
{
    if (a->bFlags & MODES_ACFLAGS_LATLON_REL_OK) { // Ok to try aircraft relative first
        *reflat = a->lat;
        *reflon = a->lon;
        if (a->pos_nuc < *nuc)
            *nuc = a->pos_nuc;
        return 0;
    }
    if (Modes.bUserFlags & MODES_USER_LATLON_VALID) {
        *reflat = Modes.fUserLat;
        *reflon = Modes.fUserLon;
        return 0;
    }
    // No local reference, give up
    return -1;
}

static int global_cpr_validate_position(struct aircraft *a, struct modesMessage *mm, uint64_t now,
                                        double *lat, double *lon, unsigned nuc, int surface)
{
    if (position_rejected_by_validation(a, *lat, *lon, now))
        return -2;

    // check max range
    if (Modes.maxRange > 0 && (Modes.bUserFlags & MODES_USER_LATLON_VALID)) {
        double range = greatcircle(Modes.fUserLat, Modes.fUserLon, *lat, *lon);
        if (range > Modes.maxRange) {
#ifdef DEBUG_CPR_CHECKS
            fprintf(stderr, "Global range check failed: %06x: %.3f,%.3f, max range %.1fkm, actual %.1fkm\n",
                    a->addr, *lat, *lon, Modes.maxRange/1000.0, range/1000.0);
#endif
            Modes.stats_current.cpr_global_range_checks++;
            return (-2); // we consider an out-of-range value to be bad data
        }
    }

    // for mlat results, skip the speed check
    if (mm->bFlags & MODES_ACFLAGS_FROM_MLAT)
        return 0;

    // check speed limit
    if ((a->bFlags & MODES_ACFLAGS_LATLON_VALID) && a->pos_nuc >= nuc &&
        !speed_check(a, mm, *lat, *lon, now, surface)) {
        Modes.stats_current.cpr_global_speed_checks++;
        return -2;
    }

    return 0;
}

static int doGlobalCPR(struct aircraft *a, struct modesMessage *mm, uint64_t now, double *lat, double *lon, unsigned *nuc)
{
    int result;
    int fflag = (mm->bFlags & MODES_ACFLAGS_LLODD_VALID) != 0;
    int surface = (mm->bFlags & MODES_ACFLAGS_AOG) != 0;

    *nuc = (a->even_cprnuc < a->odd_cprnuc ? a->even_cprnuc : a->odd_cprnuc); // worst of the two positions

    if (surface) {
        // surface global CPR: find a reference location first
        double reflat, reflon;
        if (global_cpr_surface_reference(a, nuc, &reflat, &reflon) < 0)
            return (-1);

        result = decodeCPRsurface(reflat, reflon,
                                  a->even_cprlat, a->even_cprlon,
                                  a->odd_cprlat, a->odd_cprlon,
                                  fflag,
                                  lat, lon);
    } else {
        // airborne global CPR
        result = decodeCPRairborne(a->even_cprlat, a->even_cprlon,
                                   a->odd_cprlat, a->odd_cprlon,
                                   fflag,
                                   lat, lon);
    }

    if (result < 0) {
#ifdef DEBUG_CPR_CHECKS
        if (mm->bFlags & MODES_ACFLAGS_FROM_MLAT) {
            fprintf(stderr, "CPR: decode failure from MLAT (%06X) (%d).\n", a->addr, result);
            fprintf(stderr, "  even: %d %d   odd: %d %d  fflag: %s\n",
                    a->even_cprlat, a->even_cprlon,
                    a->odd_cprlat, a->odd_cprlon,
                    fflag ? "odd" : "even");
        }
#endif
        return result;
    }

    return global_cpr_validate_position(a, mm, now, lat, lon, *nuc, surface);
}

static int local_cpr_reference(const struct aircraft *a, int surface,
                               unsigned *nuc, double *reflat, double *reflon, double *range_limit)
{
    *range_limit = 0;

    if (a->bFlags & MODES_ACFLAGS_LATLON_REL_OK) {
        *reflat = a->lat;
        *reflon = a->lon;

        if (a->pos_nuc < *nuc)
            *nuc = a->pos_nuc;
        return 0;
    }

    if (!surface && (Modes.bUserFlags & MODES_USER_LATLON_VALID)) {
        *reflat = Modes.fUserLat;
        *reflon = Modes.fUserLon;

        // The cell size is at least 360NM, giving a nominal
        // max range of 180NM (half a cell).
        //
        // If the receiver range is more than half a cell
        // then we must limit this range further to avoid
        // ambiguity. (e.g. if we receive a position report
        // at 200NM distance, this may resolve to a position
        // at (200-360) = 160NM in the wrong direction)

        if (Modes.maxRange <= 1852*180) {
            *range_limit = Modes.maxRange;
        } else if (Modes.maxRange < 1852*360) {
            *range_limit = (1852*360) - Modes.maxRange;
        } else {
            return (-1); // Can't do receiver-centered checks at all
        }
        return 0;
    }

    // No local reference, give up
    return (-1);
}

static int doLocalCPR(struct aircraft *a, struct modesMessage *mm, uint64_t now, double *lat, double *lon, unsigned *nuc)
{
    // relative CPR
    // find reference location
    double reflat, reflon;
    double range_limit;
    int result;
    int fflag = (mm->bFlags & MODES_ACFLAGS_LLODD_VALID) != 0;
    int surface = (mm->bFlags & MODES_ACFLAGS_AOG) != 0;

    *nuc = mm->nuc_p;
    if (local_cpr_reference(a, surface, nuc, &reflat, &reflon, &range_limit) < 0)
        return (-1);

    result = decodeCPRrelative(reflat, reflon,
                               mm->raw_latitude,
                               mm->raw_longitude,
                               fflag, surface,
                               lat, lon);
    if (result < 0)
        return result;

    if (position_rejected_by_validation(a, *lat, *lon, now))
        return (-1);

    // check range limit
    if (range_limit > 0) {
        double range = greatcircle(reflat, reflon, *lat, *lon);
        if (range > range_limit) {
            Modes.stats_current.cpr_local_range_checks++;
            return (-1);
        }
    }

    // check speed limit
    if ((a->bFlags & MODES_ACFLAGS_LATLON_VALID) && a->pos_nuc >= *nuc &&
        !speed_check(a, mm, *lat, *lon, now, surface)) {
        Modes.stats_current.cpr_local_speed_checks++;
        return -1;
    }

    return 0;
}

static void position_reject_message(struct modesMessage *mm, int clear_mask)
{
    Modes.stats_current.cpr_filtered++;
    if (mm->correctedbits >= 2)
        Modes.stats_current.cpr_soft2_rejected++;
    mm->bFlags &= ~clear_mask;
}

static uint64_t position_max_pair_elapsed(const struct modesMessage *mm)
{
    if (mm->bFlags & MODES_ACFLAGS_AOG) {
        // Surface: 25 seconds if >25kt or speed unknown, 50 seconds otherwise
        if ((mm->bFlags & MODES_ACFLAGS_SPEED_VALID) && mm->velocity <= 25)
            return 50000;
        return 25000;
    }
    // Airborne: 10 seconds
    return 10000;
}

static int position_store_cpr_sample(struct aircraft *a, struct modesMessage *mm,
                                     uint64_t now, int is_odd)
{
    if (is_odd) {
        if ((a->bFlags & MODES_ACFLAGS_LLODD_VALID) && now < a->odd_cprtime) {
            position_reject_message(mm, MODES_ACFLAGS_LATLON_VALID | MODES_ACFLAGS_LLODD_VALID);
            return 0;
        }
        a->odd_cprnuc  = mm->nuc_p;
        a->odd_cprlat  = mm->raw_latitude;
        a->odd_cprlon  = mm->raw_longitude;
        a->odd_cprtime = now;
    } else {
        if ((a->bFlags & MODES_ACFLAGS_LLEVEN_VALID) && now < a->even_cprtime) {
            position_reject_message(mm, MODES_ACFLAGS_LATLON_VALID | MODES_ACFLAGS_LLEVEN_VALID);
            return 0;
        }
        a->even_cprnuc  = mm->nuc_p;
        a->even_cprlat  = mm->raw_latitude;
        a->even_cprlon  = mm->raw_longitude;
        a->even_cprtime = now;
    }
    return 1;
}

static void position_handle_global_failure(struct aircraft *a, struct modesMessage *mm,
                                           uint64_t now, double new_lat, double new_lon)
{
#ifdef DEBUG_CPR_CHECKS
    if (mm->bFlags & MODES_ACFLAGS_FROM_MLAT) {
        fprintf(stderr, "CPR failure from MLAT (%06X).\n", a->addr);
    }
#endif
    // Global CPR failed because the position produced implausible results.
    // Remember the refused place, start counting agreeing positions again, discard both
    // odd/even buffers, and do NOT contaminate the stored reference lat/lon/seenLatLon.
    Modes.stats_current.cpr_global_bad++;
    if (mm->correctedbits >= 2)
        Modes.stats_current.cpr_soft2_rejected++;
    refuse_place(a, new_lat, new_lon, now);
    forget_agreeing_positions(a);
    a->bFlags &= ~(MODES_ACFLAGS_LATLON_REL_OK | MODES_ACFLAGS_LLODD_VALID | MODES_ACFLAGS_LLEVEN_VALID);

    // Also discard the current message's data as it is suspect - we don't want
    // to update any of the aircraft state from this.
    mm->bFlags &= ~(MODES_ACFLAGS_LATLON_VALID | MODES_ACFLAGS_LLODD_VALID | MODES_ACFLAGS_LLEVEN_VALID |
                    MODES_ACFLAGS_ALTITUDE_VALID |
                    MODES_ACFLAGS_SPEED_VALID |
                    MODES_ACFLAGS_HEADING_VALID |
                    MODES_ACFLAGS_NSEWSPD_VALID |
                    MODES_ACFLAGS_VERTRATE_VALID |
                    MODES_ACFLAGS_AOG_VALID |
                    MODES_ACFLAGS_AOG);
}

static int position_try_local_update(struct aircraft *a, struct modesMessage *mm, uint64_t now,
                                     double *new_lat, double *new_lon, unsigned *new_nuc,
                                     int was_rel_ok)
{
    int result = doLocalCPR(a, mm, now, new_lat, new_lon, new_nuc);

    if (result == -1) {
        Modes.stats_current.cpr_local_skipped++;
        if (mm->correctedbits >= 2)
            Modes.stats_current.cpr_soft2_rejected++;
    } else {
        Modes.stats_current.cpr_local_ok++;
        if (was_rel_ok)
            Modes.stats_current.cpr_local_aircraft_relative++;
        else
            Modes.stats_current.cpr_local_receiver_relative++;
        mm->bFlags |= MODES_ACFLAGS_REL_CPR_USED;
    }
    return result;
}

static void position_apply_decoded(struct aircraft *a, struct modesMessage *mm, uint64_t now,
                                   int used_global, int was_rel_ok, int is_odd,
                                   double new_lat, double new_lon, unsigned new_nuc)
{
    // If we successfully decoded, back copy the results to mm so that we can print them in list output
    mm->bFlags |= MODES_ACFLAGS_LATLON_VALID;
    mm->fLat    = new_lat;
    mm->fLon    = new_lon;

    // Update aircraft state.
    // Only global CPR or already-confirmed aircraft-relative CPR updates the validated reference,
    // maintains LATLON_REL_OK, and counts as an agreeing position.
    // A provisional receiver-relative local CPR never overwrites an existing validated reference.
    if (used_global || was_rel_ok) {
        a->bFlags |= (MODES_ACFLAGS_LATLON_VALID | MODES_ACFLAGS_LATLON_REL_OK);
        a->lat = new_lat;
        a->lon = new_lon;
        a->pos_nuc = new_nuc;
        a->seenLatLon = now;
        a->ref_lat = new_lat;
        a->ref_lon = new_lon;
        a->ref_nuc = new_nuc;
        a->seenRefLatLon = now;
        a->has_validated_ref = 1;
        count_agreeing_position(a, is_odd);
    } else if (!a->has_validated_ref) {
        a->bFlags |= MODES_ACFLAGS_LATLON_VALID;
        a->lat = new_lat;
        a->lon = new_lon;
        a->pos_nuc = new_nuc;
        a->seenLatLon = now;
    }

    update_range_histogram(new_lat, new_lon);
}

static void updatePosition(struct aircraft *a, struct modesMessage *mm, uint64_t now)
{
    int location_result = -1;
    double new_lat = 0, new_lon = 0;
    unsigned new_nuc = 0;
    int is_odd = (mm->bFlags & MODES_ACFLAGS_LLODD_VALID) != 0;

    if (mm->bFlags & MODES_ACFLAGS_AOG)
        ++Modes.stats_current.cpr_surface;
    else
        ++Modes.stats_current.cpr_airborne;

    // Guard against stale/backward timestamps so old frames never contaminate state
    if ((a->bFlags & MODES_ACFLAGS_LATLON_VALID) && now < a->seenLatLon) {
        position_reject_message(mm, MODES_ACFLAGS_LATLON_VALID |
                                    MODES_ACFLAGS_LLODD_VALID |
                                    MODES_ACFLAGS_LLEVEN_VALID);
        return;
    }

    uint64_t max_elapsed = position_max_pair_elapsed(mm);
    if (!position_store_cpr_sample(a, mm, now, is_odd))
        return;

    // If we have enough recent data, try global CPR (unsigned delta avoids int overflow)
    uint64_t pair_dt = (a->even_cprtime >= a->odd_cprtime)
                           ? (a->even_cprtime - a->odd_cprtime)
                           : (a->odd_cprtime - a->even_cprtime);
    int used_global = 0;
    int was_rel_ok = ((a->bFlags & MODES_ACFLAGS_LATLON_REL_OK) != 0);

    if (((mm->bFlags | a->bFlags) & MODES_ACFLAGS_LLEITHER_VALID) == MODES_ACFLAGS_LLBOTH_VALID && pair_dt <= max_elapsed) {
        location_result = doGlobalCPR(a, mm, now, &new_lat, &new_lon, &new_nuc);

        if (location_result == -2) {
            position_handle_global_failure(a, mm, now, new_lat, new_lon);
            return;
        } else if (location_result == -1) {
#ifdef DEBUG_CPR_CHECKS
            if (mm->bFlags & MODES_ACFLAGS_FROM_MLAT) {
                fprintf(stderr, "CPR skipped from MLAT (%06X).\n", a->addr);
            }
#endif
            // No local reference for surface position available, or the two messages crossed a zone.
            // Nonfatal, try again later.
            Modes.stats_current.cpr_global_skipped++;
        } else {
            used_global = 1;
            Modes.stats_current.cpr_global_ok++;
        }
    }

    // Otherwise try relative CPR.
    if (location_result == -1)
        location_result = position_try_local_update(a, mm, now, &new_lat, &new_lon,
                                                    &new_nuc, was_rel_ok);

    if (location_result == 0)
        position_apply_decoded(a, mm, now, used_global, was_rel_ok, is_odd,
                               new_lat, new_lon, new_nuc);
}

//
//=========================================================================
//
// Message provenance and altitude jump validation
//

static data_source_t message_source(const struct modesMessage *mm)
{
    if (mm->bFlags & MODES_ACFLAGS_FROM_MLAT)
        return SOURCE_MLAT;
    if ((mm->msgtype == 17 || mm->msgtype == 18) && !(mm->bFlags & MODES_ACFLAGS_FROM_TISB)) {
        // Only uncorrected DF17/18 earns SOURCE_ADSB; bit-corrected frames are downgraded.
        if (mm->correctedbits == 0)
            return SOURCE_ADSB;
        if (mm->correctedbits == 1)
            return SOURCE_MODE_S_CHECKED;
        return SOURCE_MODE_S;
    }
    if (mm->correctedbits == 0 &&
        (mm->msgtype == 0 || mm->msgtype == 4 || mm->msgtype == 5 ||
         mm->msgtype == 16 || mm->msgtype == 20 || mm->msgtype == 21))
        return SOURCE_MODE_S_CHECKED;
    return SOURCE_MODE_S;
}

static int accept_source(data_source_t existing_src, uint64_t existing_time,
                         data_source_t new_src, uint64_t now)
{
    if (existing_src == SOURCE_NONE)
        return 1;
    if (now < existing_time)
        return 0; // stale backward timestamp
    if ((now - existing_time) >= TRACK_ALT_SOURCE_TTL)
        return 1; // existing source aged out
    return (new_src >= existing_src);
}

static int message_is_duplicate_of_pending(const struct modesMessage *mm,
                                           uint64_t now,
                                           uint64_t pending_time,
                                           uint64_t pending_tsmsg,
                                           const unsigned char *pending_msg,
                                           int pending_msglen)
{
    if (now <= pending_time)
        return 1; // same reception instant (or retrograde) is not an independent confirmation
    if (pending_tsmsg != 0 && mm->timestampMsg != 0 && mm->timestampMsg == pending_tsmsg)
        return 1; // identical RF sample timestamp
    int msglen = (mm->msgbits > 0) ? (mm->msgbits / 8) : 0;
    if (msglen > MODES_LONG_MSG_BYTES)
        msglen = MODES_LONG_MSG_BYTES;
    if (pending_msglen > 0 && msglen == pending_msglen &&
        memcmp(pending_msg, mm->msg, (size_t)msglen) == 0)
        return 1; // exact duplicate payload
    return 0;
}

static void save_pending_jump(int new_alt, uint64_t now, const struct modesMessage *mm, data_source_t src,
                              int *pending_val, uint64_t *pending_time, uint64_t *pending_tsmsg,
                              data_source_t *pending_src, unsigned char *pending_msg,
                              int *pending_msglen, int *pending_valid)
{
    *pending_val   = new_alt;
    *pending_time  = now;
    *pending_tsmsg = mm->timestampMsg;
    *pending_src   = src;
    int msglen = (mm->msgbits > 0) ? (mm->msgbits / 8) : 0;
    if (msglen > MODES_LONG_MSG_BYTES)
        msglen = MODES_LONG_MSG_BYTES;
    *pending_msglen = msglen;
    if (msglen > 0)
        memcpy(pending_msg, mm->msg, (size_t)msglen);
    *pending_valid = 1;
}

const char *trackAltSourceName(data_source_t src)
{
    switch (src) {
    case SOURCE_ADSB:           return "adsb";
    case SOURCE_MODE_S_CHECKED: return "mode_s_checked";
    case SOURCE_MODE_S:         return "mode_s";
    case SOURCE_MLAT:           return "mlat";
    default:                    return "none";
    }
}

static void alt_debug_log(uint32_t addr, const char *alt_kind, const char *event,
                          int prev_alt, data_source_t prev_src,
                          int new_alt, data_source_t new_src,
                          int correctedbits, uint64_t now, uint64_t prev_time,
                          int64_t max_delta, int pending_valid, int pending_alt)
{
    if (!Modes.debug_alt)
        return;
    if (alt_debug_last_ms != 0 && now >= alt_debug_last_ms && (now - alt_debug_last_ms) < 250)
        return; // rate-limit to max ~4 lines/s to avoid saturating the Raspberry Pi
    alt_debug_last_ms = now;
    double dt = (now >= prev_time && prev_time > 0) ? (double)(now - prev_time) / 1000.0 : -1.0;
    fprintf(stderr,
            "[ALT] hex=%06x type=%s event=%s prev=%d(%s) new=%d(%s,corr=%d) dt=%.1fs max_d=%lld pending=%d(%d)\n",
            addr & 0xFFFFFF, alt_kind, event,
            prev_alt, trackAltSourceName(prev_src),
            new_alt, trackAltSourceName(new_src), correctedbits,
            dt, (long long)max_delta, pending_valid, pending_alt);
}

// Validate vertical rate against ±TRACK_MAX_VERT_RATE_FPM (±12,500 ft/min).
// A brutal jump is held pending confirmation until 2 DISTINCT, concordant,
// sufficiently reliable uncorrected messages arrive within TRACK_ALT_CONFIRM_WINDOW_MS and TRACK_ALT_CONFIRM_TOL_FT.
static int altitude_jump_check(uint32_t addr, const char *alt_kind,
                               int prev_alt, uint64_t prev_time, data_source_t prev_src,
                               int new_alt, uint64_t now, const struct modesMessage *mm, data_source_t new_src,
                               int *pending_val, uint64_t *pending_time, uint64_t *pending_tsmsg,
                               data_source_t *pending_src, unsigned char *pending_msg,
                               int *pending_msglen, int *pending_valid)
{
    if (now < prev_time) {
        Modes.stats_current.altitude_rejected_jump++;
        alt_debug_log(addr, alt_kind, "reject_retro", prev_alt, prev_src,
                      new_alt, new_src, mm->correctedbits, now, prev_time, 0,
                      *pending_valid, *pending_val);
        return 0; // stale backward timestamp
    }

    uint64_t elapsed = now - prev_time;
    int64_t max_delta = (int64_t)TRACK_ALT_JUMP_GRACE_FT +
                        (int64_t)((elapsed * (uint64_t)TRACK_MAX_VERT_RATE_FPM) / 60000ULL);
    int64_t delta = llabs((int64_t)new_alt - (int64_t)prev_alt);

    if (delta <= max_delta) {
        *pending_valid = 0;
        return 1;
    }

    // Never allow a less reliable or bit-corrected frame to initiate or confirm a brutal jump
    // over an existing altitude (even if prev_src is SOURCE_MODE_S).
    if (new_src < prev_src || mm->correctedbits > 0) {
        Modes.stats_current.altitude_rejected_jump++;
        alt_debug_log(addr, alt_kind, "reject_quality", prev_alt, prev_src,
                      new_alt, new_src, mm->correctedbits, now, prev_time, max_delta,
                      *pending_valid, *pending_val);
        return 0;
    }

    if (*pending_valid &&
        now >= *pending_time &&
        (now - *pending_time) <= TRACK_ALT_CONFIRM_WINDOW_MS &&
        *pending_src >= prev_src &&
        new_src >= *pending_src &&
        llabs((int64_t)new_alt - (int64_t)*pending_val) <= TRACK_ALT_CONFIRM_TOL_FT &&
        !message_is_duplicate_of_pending(mm, now, *pending_time, *pending_tsmsg, pending_msg, *pending_msglen)) {
        // Two distinct, concordant, sufficiently reliable messages confirm the jump
        Modes.stats_current.altitude_confirmed++;
        alt_debug_log(addr, alt_kind, "confirm", prev_alt, prev_src,
                      new_alt, new_src, mm->correctedbits, now, prev_time, max_delta,
                      1, *pending_val);
        *pending_valid = 0;
        return 1;
    }

    // Hold suspect jump pending confirmation; never invent or overwrite altitude.
    // Do not refresh an existing pending entry on an exact duplicate copy.
    if (!*pending_valid ||
        llabs((int64_t)new_alt - (int64_t)*pending_val) > TRACK_ALT_CONFIRM_TOL_FT ||
        !message_is_duplicate_of_pending(mm, now, *pending_time, *pending_tsmsg, pending_msg, *pending_msglen)) {
        save_pending_jump(new_alt, now, mm, new_src,
                          pending_val, pending_time, pending_tsmsg,
                          pending_src, pending_msg, pending_msglen, pending_valid);
        Modes.stats_current.altitude_pending++;
        alt_debug_log(addr, alt_kind, "pending", prev_alt, prev_src,
                      new_alt, new_src, mm->correctedbits, now, prev_time, max_delta,
                      *pending_valid, *pending_val);
    } else {
        Modes.stats_current.altitude_rejected_jump++;
        alt_debug_log(addr, alt_kind, "reject_dup", prev_alt, prev_src,
                      new_alt, new_src, mm->correctedbits, now, prev_time, max_delta,
                      *pending_valid, *pending_val);
    }
    return 0;
}

//
//=========================================================================
//
// Altitude state updates and consistency checks
//

static void update_barometric_altitude(struct aircraft *a, struct modesMessage *mm,
                                       uint64_t now, data_source_t src)
{
    if (!(mm->bFlags & MODES_ACFLAGS_ALTITUDE_VALID))
        return;

    // Validate source priority and vertical rate against the independent barometric
    // history (a->seenAltitude > 0).
    int accept_baro = accept_source(a->altitude_source, a->seenAltitude, src, now);
    if (!accept_baro) {
        Modes.stats_current.altitude_rejected_source++;
        alt_debug_log(a->addr, "baro", "reject_src", a->altitude, a->altitude_source,
                      mm->altitude, src, mm->correctedbits, now, a->seenAltitude, 0,
                      a->pending_altitude_valid, a->pending_altitude);
    } else if (a->seenAltitude > 0) {
        accept_baro = altitude_jump_check(a->addr, "baro",
                                          a->altitude, a->seenAltitude, a->altitude_source,
                                          mm->altitude, now, mm, src,
                                          &a->pending_altitude,
                                          &a->pending_altitude_time,
                                          &a->pending_altitude_tsmsg,
                                          &a->pending_altitude_source,
                                          a->pending_altitude_msg,
                                          &a->pending_altitude_msglen,
                                          &a->pending_altitude_valid);
    }

    if (!accept_baro) {
        Modes.stats_current.suppressed_altitude_messages++;
        mm->bFlags &= ~MODES_ACFLAGS_ALTITUDE_VALID;
    } else {
        if ((a->modeCcount) && (a->altitude != mm->altitude)) {
            a->modeCcount   = 0;
            a->modeACflags &= ~MODEAC_MSG_MODEC_HIT;
        }

        a->altitude = mm->altitude;
        a->modeC    = (mm->altitude + 49) / 100;
        a->seenAltitude = now;
        a->altitude_source = src;

        // Keep explicit HAE history/validity intact; only clear a stale/derived HAE.
        if (a->altitude_hae_derived) {
            a->bFlags &= ~MODES_ACFLAGS_ALTITUDE_HAE_VALID;
            a->altitude_hae_derived = 0;
        }
    }
}

static void update_hae_altitude(struct aircraft *a, struct modesMessage *mm,
                                uint64_t now, data_source_t src)
{
    if (!(mm->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID))
        return;

    // Validate independently from baro against the independent HAE history (a->seenAltitudeHAE > 0).
    int accept_hae = accept_source(a->altitude_hae_source, a->seenAltitudeHAE, src, now);
    if (!accept_hae) {
        Modes.stats_current.altitude_rejected_source++;
        alt_debug_log(a->addr, "hae", "reject_src", a->altitude_hae, a->altitude_hae_source,
                      mm->altitude_hae, src, mm->correctedbits, now, a->seenAltitudeHAE, 0,
                      a->pending_altitude_hae_valid, a->pending_altitude_hae);
    } else if (a->seenAltitudeHAE > 0) {
        accept_hae = altitude_jump_check(a->addr, "hae",
                                         a->altitude_hae, a->seenAltitudeHAE, a->altitude_hae_source,
                                         mm->altitude_hae, now, mm, src,
                                         &a->pending_altitude_hae,
                                         &a->pending_altitude_hae_time,
                                         &a->pending_altitude_hae_tsmsg,
                                         &a->pending_altitude_hae_source,
                                         a->pending_altitude_hae_msg,
                                         &a->pending_altitude_hae_msglen,
                                         &a->pending_altitude_hae_valid);
    }

    if (!accept_hae) {
        Modes.stats_current.suppressed_altitude_messages++;
        mm->bFlags &= ~MODES_ACFLAGS_ALTITUDE_HAE_VALID;
    } else {
        a->altitude_hae = mm->altitude_hae;
        a->seenAltitudeHAE = now;
        a->altitude_hae_source = src;
        a->altitude_hae_derived = 0;

        // reporting of HAE and baro altitudes is mutually exclusive for display,
        // but keep baro history/pending state intact so alternating types never bypass filtering.
        a->bFlags &= ~(MODES_ACFLAGS_ALTITUDE_VALID | MODES_ACFLAGS_HAE_DELTA_VALID);
    }
}

static void update_hae_delta(struct aircraft *a, struct modesMessage *mm,
                             uint64_t now, data_source_t src)
{
    if (!(mm->bFlags & MODES_ACFLAGS_HAE_DELTA_VALID))
        return;

    if (accept_source(a->hae_delta_source, a->seenHAEDelta, src, now)) {
        a->hae_delta = mm->hae_delta;
        a->seenHAEDelta = now;
        a->hae_delta_source = src;
        // Only clear derived HAE; never erase a valid explicit HAE.
        if (a->altitude_hae_derived) {
            a->bFlags &= ~MODES_ACFLAGS_ALTITUDE_HAE_VALID;
            a->altitude_hae_derived = 0;
        }
    } else {
        mm->bFlags &= ~MODES_ACFLAGS_HAE_DELTA_VALID;
    }
}

static void update_derived_hae(struct aircraft *a, const struct modesMessage *mm, uint64_t now)
{
    // Derive HAE altitude from baro + hae_delta ONLY when both are fresh (not stale)
    // and the current message actually updated baro or delta. Apply the SAME source priority
    // and ±12,500 ft/min jump validation as explicit HAE so derived HAE never overwrites a
    // fresher/more reliable explicit HAE or introduces an aberrant spike.
    if ((mm->bFlags & (MODES_ACFLAGS_ALTITUDE_VALID | MODES_ACFLAGS_HAE_DELTA_VALID)) &&
        (a->bFlags & MODES_ACFLAGS_ALTITUDE_VALID) &&
        (a->bFlags & MODES_ACFLAGS_HAE_DELTA_VALID) &&
        a->seenAltitude > 0 && a->seenHAEDelta > 0 &&
        now >= a->seenAltitude && (now - a->seenAltitude) < TRACK_ALT_SOURCE_TTL &&
        now >= a->seenHAEDelta && (now - a->seenHAEDelta) < TRACK_ALT_SOURCE_TTL) {
        int derived_hae = a->altitude + a->hae_delta;
        uint64_t derived_time = (a->seenAltitude < a->seenHAEDelta) ? a->seenAltitude : a->seenHAEDelta;
        data_source_t derived_src = (a->altitude_source < a->hae_delta_source) ? a->altitude_source : a->hae_delta_source;

        int accept_derived = accept_source(a->altitude_hae_source, a->seenAltitudeHAE, derived_src, derived_time);
        if (!accept_derived) {
            Modes.stats_current.altitude_rejected_source++;
            alt_debug_log(a->addr, "derived", "reject_src", a->altitude_hae, a->altitude_hae_source,
                          derived_hae, derived_src, mm->correctedbits, derived_time, a->seenAltitudeHAE, 0,
                          a->pending_altitude_hae_valid, a->pending_altitude_hae);
        } else if (a->seenAltitudeHAE > 0) {
            accept_derived = altitude_jump_check(a->addr, "derived",
                                                 a->altitude_hae, a->seenAltitudeHAE, a->altitude_hae_source,
                                                 derived_hae, derived_time, mm, derived_src,
                                                 &a->pending_altitude_hae,
                                                 &a->pending_altitude_hae_time,
                                                 &a->pending_altitude_hae_tsmsg,
                                                 &a->pending_altitude_hae_source,
                                                 a->pending_altitude_hae_msg,
                                                 &a->pending_altitude_hae_msglen,
                                                 &a->pending_altitude_hae_valid);
        }
        if (accept_derived) {
            a->altitude_hae = derived_hae;
            a->seenAltitudeHAE = derived_time;
            a->altitude_hae_source = derived_src;
            a->altitude_hae_derived = 1;
            a->bFlags |= MODES_ACFLAGS_ALTITUDE_HAE_VALID;
        } else {
            Modes.stats_current.suppressed_altitude_messages++;
        }
    }
}

//
//=========================================================================
//
// Aircraft lookup, state bookkeeping and message field updates
//

static struct aircraft *trackFindOrCreateAircraft(struct modesMessage *mm)
{
    struct aircraft *a = trackFindAircraft(mm->addr);
    if (a)
        return a;

    // If it's a currently unknown aircraft....
    a = trackCreateAircraft(mm); // ., create a new record for it,
    if (!a)
        return NULL;
    if (!trackHashInsert(a)) { // .. index it BEFORE linking so list & index stay strictly consistent
        free(a);
        if (Modes.stats_current.unique_aircraft > 0)
            Modes.stats_current.unique_aircraft--;
        return NULL;
    }
    a->next = Modes.aircrafts; // .. and put it at the head of the list
    Modes.aircrafts = a;
    return a;
}

static void record_message_activity(struct aircraft *a, const struct modesMessage *mm, uint64_t now)
{
    if (mm->signalLevel > 0) {
        a->signalLevel[a->signalNext] = mm->signalLevel;
        a->signalNext = (a->signalNext + 1) & 7;
    }
    if (now >= a->seen)
        a->seen = now;
    a->messages++;
}

static void protect_position_state_transition(struct aircraft *a, struct modesMessage *mm, uint64_t now)
{
    // Protect ground/air and CPR flags against retrograde messages.
    // Strip AOG/CPR flags from mm->bFlags so the final `a->bFlags |= mm->bFlags;`
    // cannot contaminate valid state in either direction (air->ground or ground->air).
    int is_retro_pos = (now < a->seenLatLon || now < a->odd_cprtime || now < a->even_cprtime);
    if (is_retro_pos) {
        mm->bFlags &= ~(MODES_ACFLAGS_AOG_VALID | MODES_ACFLAGS_AOG |
                        MODES_ACFLAGS_LLODD_VALID | MODES_ACFLAGS_LLEVEN_VALID |
                        MODES_ACFLAGS_LATLON_VALID | MODES_ACFLAGS_REL_CPR_USED);
    } else if ((mm->bFlags & MODES_ACFLAGS_AOG_VALID) && ((a->bFlags ^ mm->bFlags) & MODES_ACFLAGS_AOG)) {
        a->bFlags &= ~(MODES_ACFLAGS_LLBOTH_VALID | MODES_ACFLAGS_LATLON_REL_OK | MODES_ACFLAGS_AOG);
        a->has_validated_ref = 0;
        forget_agreeing_positions(a);
    }
}

static void update_callsign(struct aircraft *a, const struct modesMessage *mm)
{
    if (mm->bFlags & MODES_ACFLAGS_CALLSIGN_VALID)
        memcpy(a->flight, mm->flight, sizeof(a->flight));
}

static void update_squawk(struct aircraft *a, struct modesMessage *mm,
                          uint64_t now, data_source_t src)
{
    if (!(mm->bFlags & MODES_ACFLAGS_SQUAWK_VALID))
        return;

    if (accept_source(a->squawk_source, a->seenSquawk, src, now)) {
        if (a->modeA != mm->modeA) {
            a->modeAcount   = 0; // Squawk has changed, so zero the hit count
            a->modeACflags &= ~MODEAC_MSG_MODEA_HIT;
        }
        a->modeA = mm->modeA;
        a->seenSquawk = now;
        a->squawk_source = src;
    } else {
        mm->bFlags &= ~MODES_ACFLAGS_SQUAWK_VALID;
    }
}

static void update_heading(struct aircraft *a, const struct modesMessage *mm, uint64_t now)
{
    if (!(mm->bFlags & MODES_ACFLAGS_HEADING_VALID))
        return;

    if (now >= a->seenTrack) {
        a->track = mm->heading;
        a->track_is_ground = ((mm->bFlags & MODES_ACFLAGS_NSEWSPD_VALID) != 0);
        a->seenTrack = now;
    }
}

static void update_speed(struct aircraft *a, struct modesMessage *mm,
                         uint64_t now, data_source_t src)
{
    if (!(mm->bFlags & MODES_ACFLAGS_SPEED_VALID))
        return;

    if (accept_source(a->speed_source, a->seenSpeed, src, now)) {
        a->speed = mm->velocity;
        a->seenSpeed = now;
        a->speed_source = src;
    } else {
        mm->bFlags &= ~MODES_ACFLAGS_SPEED_VALID;
    }
}

static void update_mlat_tisb_flags(struct aircraft *a, const struct modesMessage *mm)
{
    // Update mlat flags. The mlat flags indicate which bits in bFlags
    // were last set based on a mlat-derived message.
    if (mm->bFlags & MODES_ACFLAGS_FROM_MLAT)
        a->mlatFlags = (a->mlatFlags & a->bFlags) | mm->bFlags;
    else
        a->mlatFlags = (a->mlatFlags & a->bFlags) & ~mm->bFlags;

    // Same for TIS-B
    if (mm->bFlags & MODES_ACFLAGS_FROM_TISB)
        a->tisbFlags = (a->tisbFlags & a->bFlags) | mm->bFlags;
    else
        a->tisbFlags = (a->tisbFlags & a->bFlags) & ~mm->bFlags;
}

static void handle_modeac_state_reset(struct aircraft *a, const struct modesMessage *mm)
{
    if (mm->msgtype != 32)
        return;

    int flags = a->modeACflags;
    if ((flags & (MODEAC_MSG_MODEC_HIT | MODEAC_MSG_MODEC_OLD)) == MODEAC_MSG_MODEC_OLD) {
        //
        // This Mode-C doesn't currently hit any known Mode-S, but it used to because MODEAC_MSG_MODEC_OLD is
        // set  So the aircraft it used to match has either changed altitude, or gone out of our receiver range
        //
        // We've now received this Mode-A/C again, so it must be a new aircraft. It could be another aircraft
        // at the same Mode-C altitude, or it could be a new airctraft with a new Mods-A squawk.
        //
        // To avoid masking this aircraft from the interactive display, clear the MODEAC_MSG_MODES_OLD flag
        // and set messages to 1;
        //
        a->modeACflags = flags & ~MODEAC_MSG_MODEC_OLD;
        a->messages    = 1;
    }
}

//
//=========================================================================
//
// Receive new messages and update tracked aircraft state
//

struct aircraft *trackUpdateFromMessage(struct modesMessage *mm)
{
    // Reception/synthetic clock (Mode S RF frames carry no airborne UTC timestamp).
    uint64_t now = mstime();
    data_source_t src = message_source(mm);

    // Lookup our aircraft or create a new one
    struct aircraft *a = trackFindOrCreateAircraft(mm);
    if (!a)
        return NULL;

    if (Modes.net) {
        // Decide before the fields below are altered by the tracking logic.
        mm->send_verdict = sendFilterCheck(&a->send, mm);
        if (a->messages == 0)
            a->first_message.send_verdict = mm->send_verdict;
    }

    record_message_activity(a, mm, now);
    protect_position_state_transition(a, mm, now);

    // If we've got a new cprlat or cprlon
    if (mm->bFlags & MODES_ACFLAGS_LLEITHER_VALID) {
        updatePosition(a, mm, now);
        if (mm->bFlags & MODES_ACFLAGS_LATLON_VALID)
            a->position_source = src;
    }
    update_callsign(a, mm);

    update_barometric_altitude(a, mm, now, src);

    update_hae_altitude(a, mm, now, src);
    update_hae_delta(a, mm, now, src);
    update_squawk(a, mm, now, src);
    update_heading(a, mm, now);
    update_speed(a, mm, now, src);

    // If a (new) Vertical Descent rate has been received, copy it to the aircraft structure
    if (mm->bFlags & MODES_ACFLAGS_VERTRATE_VALID) {
        a->vert_rate = mm->vert_rate;
    }

    // If a (new) category has been received, copy it to the aircraft structure
    if (mm->bFlags & MODES_ACFLAGS_CATEGORY_VALID) {
        a->category = mm->category;
    }

    // Update the aircrafts a->bFlags to reflect the newly received mm->bFlags;
    a->bFlags |= mm->bFlags;

    update_derived_hae(a, mm, now);
    update_mlat_tisb_flags(a, mm);
    handle_modeac_state_reset(a, mm);

    return a;
}

//
// Periodic updates of tracking state
//

//
//=========================================================================
//
// Periodically search through the list of known Mode-S aircraft and tag them if this
// Mode A/C  matches their known Mode S Squawks or Altitudes(+/- 50feet).
//
// A Mode S equipped aircraft may also respond to Mode A and Mode C SSR interrogations.
// We can't tell if this is a Mode A or C, so scan through the entire aircraft list
// looking for matches on Mode A (squawk) and Mode C (altitude). Flag in the Mode S
// records that we have had a potential Mode A or Mode C response from this aircraft. 
//
// If an aircraft responds to Mode A then it's highly likely to be responding to mode C 
// too, and vice verca. Therefore, once the mode S record is tagged with both a Mode A
// and a Mode C flag, we can be fairly confident that this Mode A/C frame relates to that
// Mode S aircraft.
//
// Mode C's are more likely to clash than Mode A's; There could be several aircraft 
// cruising at FL370, but it's less likely (though not impossible) that there are two 
// aircraft on the same squawk. Therefore, give precidence to Mode A record matches
//
// Note : It's theoretically possible for an aircraft to have the same value for Mode A 
// and Mode C. Therefore we have to check BOTH A AND C for EVERY S.
//
static void trackUpdateAircraftModeA(struct aircraft *a)
{
    struct aircraft *b = Modes.aircrafts;

    while(b) {
        if ((b->modeACflags & MODEAC_MSG_FLAG) == 0) {  // skip any fudged ICAO records 

            // If both (a) and (b) have valid squawks...
            if ((a->bFlags & b->bFlags) & MODES_ACFLAGS_SQUAWK_VALID) {
                // ...check for Mode-A == Mode-S Squawk matches
                if (a->modeA == b->modeA) { // If a 'real' Mode-S ICAO exists using this Mode-A Squawk
                    b->modeAcount   = a->messages;
                    b->modeACflags |= MODEAC_MSG_MODEA_HIT;
                    a->modeACflags |= MODEAC_MSG_MODEA_HIT;
                    if ( (b->modeAcount > 0) &&
                       ( (b->modeCcount > 1)
                      || (a->modeACflags & MODEAC_MSG_MODEA_ONLY)) ) // Allow Mode-A only matches if this Mode-A is invalid Mode-C
                        {a->modeACflags |= MODEAC_MSG_MODES_HIT;}    // flag this ModeA/C probably belongs to a known Mode S                    
                }
            }

            // If both (a) and (b) have valid altitudes...
            if ((a->bFlags & b->bFlags) & MODES_ACFLAGS_ALTITUDE_VALID) {
                // ... check for Mode-C == Mode-S Altitude matches
                if (  (a->modeC     == b->modeC    )     // If a 'real' Mode-S ICAO exists at this Mode-C Altitude
                   || (a->modeC     == b->modeC + 1)     //          or this Mode-C - 100 ft
                   || (a->modeC + 1 == b->modeC    ) ) { //          or this Mode-C + 100 ft
                    b->modeCcount   = a->messages;
                    b->modeACflags |= MODEAC_MSG_MODEC_HIT;
                    a->modeACflags |= MODEAC_MSG_MODEC_HIT;
                    if ( (b->modeAcount > 0) &&
                         (b->modeCcount > 1) )
                        {a->modeACflags |= (MODEAC_MSG_MODES_HIT | MODEAC_MSG_MODEC_OLD);} // flag this ModeA/C probably belongs to a known Mode S                    
                }
            }
        }
        b = b->next;
    }
}
//
//=========================================================================
//
static void trackUpdateAircraftModeS()
{
    struct aircraft *a = Modes.aircrafts;

    while(a) {
        int flags = a->modeACflags;
        if (flags & MODEAC_MSG_FLAG) { // find any fudged ICAO records

            // clear the current A,C and S hit bits ready for this attempt
            a->modeACflags = flags & ~(MODEAC_MSG_MODEA_HIT | MODEAC_MSG_MODEC_HIT | MODEAC_MSG_MODES_HIT);

            trackUpdateAircraftModeA(a);  // and attempt to match them with Mode-S
        }
        a = a->next;
    }
}

//
//=========================================================================
//
// If we don't receive new nessages within TRACK_AIRCRAFT_TTL
// we remove the aircraft from the list.
//
static void trackRemoveStaleAircraft(uint64_t now)
{
    struct aircraft *a = Modes.aircrafts;
    struct aircraft *prev = NULL;
    
    while(a) {
        if ((now - a->seen) > TRACK_AIRCRAFT_TTL ||
            (a->messages == 1 && (now - a->seen) > TRACK_AIRCRAFT_ONEHIT_TTL)) {
            // Count aircraft where we saw only one message before reaping them.
            // These are likely to be due to messages with bad addresses.
            if (a->messages == 1)
                Modes.stats_current.single_message_aircraft++;

            // Remove from hash index before freeing to prevent stale pointers
            trackHashRemove(a);

            // Remove the element from the linked list, with care
            // if we are removing the first element
            if (!prev) {
                Modes.aircrafts = a->next; free(a); a = Modes.aircrafts;
            } else {
                prev->next = a->next; free(a); a = prev->next;
            }
        } else {
            if ((a->bFlags & MODES_ACFLAGS_LATLON_VALID) && (now - a->seenLatLon) > TRACK_AIRCRAFT_POSITION_TTL) {
                /* Position is too old and no longer valid */
                a->bFlags &= ~(MODES_ACFLAGS_LATLON_VALID | MODES_ACFLAGS_LATLON_REL_OK | MODES_ACFLAGS_LLBOTH_VALID);
                a->has_validated_ref = 0;
                forget_agreeing_positions(a);
            }
            if (a->altitude_hae_derived &&
                (a->bFlags & MODES_ACFLAGS_ALTITUDE_HAE_VALID) &&
                now >= a->seenAltitudeHAE &&
                (now - a->seenAltitudeHAE) >= TRACK_ALT_SOURCE_TTL) {
                a->bFlags &= ~MODES_ACFLAGS_ALTITUDE_HAE_VALID;
                a->altitude_hae_derived = 0;
            }
            prev = a; a = a->next;
        }
    }
}


//
// Entry point for periodic updates
//

void trackPeriodicUpdate()
{
    uint64_t now = mstime();

    // Only do updates once per second
    if (now >= track_next_update) {
        track_next_update = now + 1000;
        trackRemoveStaleAircraft(now);
        trackUpdateAircraftModeS();
    }
}

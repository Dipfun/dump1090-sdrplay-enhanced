// send_filter.c: consistency check applied before a message is sent to network clients.
//
// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2027 Dipfun
//
// Undamaged messages, and DF11/17/18 with a single repaired bit, are trusted: they are
// sent and become the reference for their aircraft. An extended squitter with more
// repaired bits is sent only if it agrees with a recent reference. It never becomes a
// reference itself and is never modified.

#include "dump1090.h"

#define TICKS_PER_S     12000000.0
#define REFERENCE_MAX_S 5.0             // oldest usable position, velocity or altitude
#define CPR_PAIR_MAX_S  10.0
#define POSITION_MAX_S  60.0            // oldest position used to decode a trusted one
#define KT_TO_MS        0.514444
#define DEG_TO_M        111195.0        // one degree of latitude
#define NM_TO_M         1852.0

#define CPR_FLAGS (MODES_ACFLAGS_LLEVEN_VALID | MODES_ACFLAGS_LLODD_VALID)

static uint64_t message_time(const struct modesMessage *mm)
{
    // The timestamp of a remote message comes from another clock.
    if (mm->remote)
        return (uint64_t)mm->sysTimestampMsg.tv_sec * 12000000u +
               (uint64_t)mm->sysTimestampMsg.tv_nsec * 12u / 1000u;
    return mm->timestampMsg;
}

// Messages can be delivered slightly out of order, so ages are signed.
static double age_s(uint64_t now, uint64_t then)
{
    return (double)(int64_t)(now - then) / TICKS_PER_S;
}

static int recent(int known, uint64_t now, uint64_t then, double max_s)
{
    return known && fabs(age_s(now, then)) <= max_s;
}

// Offsets in metres from (lat0,lon0) to (lat1,lon1), for short distances.
static double distance_m(double lat0, double lon0, double lat1, double lon1)
{
    double dlon = fabs(lon1 - lon0);
    if (dlon > 180.0)
        dlon = 360.0 - dlon;
    double north = (lat1 - lat0) * DEG_TO_M;
    double east = dlon * DEG_TO_M * cos(lat0 * M_PI / 180.0);
    return sqrt(north * north + east * east);
}

static void position_flags(const struct modesMessage *mm, unsigned char out[2])
{
    out[0] = mm->msg[4];            // type, surveillance status, accuracy supplement
    out[1] = mm->msg[6] & 0x08;     // time synchronisation
}

static void velocity_flags(const struct modesMessage *mm, unsigned char out[4])
{
    out[0] = mm->msg[4];            // type and subtype
    out[1] = mm->msg[5] & 0xF8;     // intent, capability, accuracy
    out[2] = mm->msg[8] & 0x10;     // vertical rate source
    out[3] = mm->msg[9] & 0x03;     // reserved
}

static int has_velocity(const struct modesMessage *mm)
{
    const int need = MODES_ACFLAGS_NSEWSPD_VALID | MODES_ACFLAGS_VERTRATE_VALID;
    return mm->metype == 19 && (mm->bFlags & need) == need;
}

static send_verdict_t check_altitude(const struct send_filter *f, const struct modesMessage *mm, uint64_t now)
{
    if (!(mm->bFlags & MODES_ACFLAGS_ALTITUDE_VALID) ||
        !recent(f->has_alt, now, f->alt_time, REFERENCE_MAX_S))
        return SEND_UNVERIFIABLE;

    double dt = age_s(now, f->alt_time);
    double expected = f->altitude;
    if (recent(f->has_vel, now, f->vel_time, REFERENCE_MAX_S))
        expected += f->vert_rate * dt / 60.0;
    return fabs(mm->altitude - expected) <= 100.0 + 25.0 * fabs(dt) ? SEND_OK : SEND_INCONSISTENT;
}

static send_verdict_t check_position(const struct send_filter *f, struct modesMessage *mm, uint64_t now)
{
    send_verdict_t altitude = check_altitude(f, mm, now);
    if (altitude == SEND_INCONSISTENT)
        return altitude;
    if (!recent(f->has_pos, now, f->pos_time, REFERENCE_MAX_S) ||
        !recent(f->has_vel, now, f->vel_time, REFERENCE_MAX_S))
        return SEND_UNVERIFIABLE;

    double dt = age_s(now, f->pos_time);
    double coslat = cos(f->lat * M_PI / 180.0);
    if (coslat < 0.01)
        return SEND_UNVERIFIABLE;
    double lat = f->lat + f->north * dt / DEG_TO_M;
    double lon = f->lon + f->east * dt / (DEG_TO_M * coslat);
    if (decodeCPRrelative(lat, lon, mm->raw_latitude, mm->raw_longitude,
                          (mm->bFlags & MODES_ACFLAGS_LLODD_VALID) != 0, 0,
                          &mm->send_lat, &mm->send_lon) < 0)
        return SEND_UNVERIFIABLE;
    if (distance_m(lat, lon, mm->send_lat, mm->send_lon) > 150.0 + 3.5 * dt * dt)
        return SEND_INCONSISTENT;

    unsigned char flags[2];
    position_flags(mm, flags);
    if (altitude != SEND_OK || memcmp(flags, f->pos_flags, sizeof(flags)) != 0)
        return SEND_UNVERIFIABLE;
    mm->send_has_pos = 1;
    return SEND_OK;
}

static send_verdict_t check_velocity(const struct send_filter *f, const struct modesMessage *mm, uint64_t now)
{
    if (!has_velocity(mm) || !recent(f->has_vel, now, f->vel_time, REFERENCE_MAX_S))
        return SEND_UNVERIFIABLE;

    double dt = fabs(age_s(now, f->vel_time));
    double east = mm->ew_velocity * KT_TO_MS;
    double north = mm->ns_velocity * KT_TO_MS;
    double speed_change = hypot(east, north) - hypot(f->east, f->north);
    if (hypot(east - f->east, north - f->north) > 4.0 + 7.0 * dt ||
        fabs(speed_change) > 4.0 + 3.0 * dt ||
        abs(mm->vert_rate - f->vert_rate) > 500.0 + 400.0 * dt)
        return SEND_INCONSISTENT;

    unsigned has_delta = (mm->bFlags & MODES_ACFLAGS_HAE_DELTA_VALID) != 0;
    if (has_delta && f->has_delta && abs(mm->hae_delta - f->hae_delta) > 100.0 + 10.0 * dt)
        return SEND_INCONSISTENT;

    unsigned char flags[4];
    velocity_flags(mm, flags);
    if (has_delta != f->has_delta || memcmp(flags, f->vel_flags, sizeof(flags)) != 0)
        return SEND_UNVERIFIABLE;
    return SEND_OK;
}

static send_verdict_t check_repaired(const struct send_filter *f, struct modesMessage *mm, uint64_t now)
{
    if ((mm->msgtype != 17 && mm->msgtype != 18) || !f->address_ok)
        return SEND_UNVERIFIABLE;

    send_verdict_t verdict = SEND_UNVERIFIABLE;
    if (mm->metype >= 1 && mm->metype <= 4) {
        if (f->has_ident)
            verdict = memcmp(f->ident, mm->msg + 4, sizeof(f->ident)) == 0 ? SEND_OK : SEND_INCONSISTENT;
    } else if (mm->metype >= 9 && mm->metype <= 18 && (mm->bFlags & CPR_FLAGS)) {
        verdict = check_position(f, mm, now);
    } else if (mm->metype == 19) {
        verdict = check_velocity(f, mm, now);
    }

    // The first byte is repairable too, and nothing else protects its capability field.
    if (verdict == SEND_OK && mm->msg[0] != f->head) {
        mm->send_has_pos = 0;
        return SEND_UNVERIFIABLE;
    }
    return verdict;
}

// Decode a trusted position without any help from untrusted messages.
static int decode_trusted_position(const struct send_filter *f, const struct modesMessage *mm,
                                   uint64_t now, int odd, int surface, double *lat, double *lon)
{
    if (!surface && f->has_cpr == 3 &&
        fabs(age_s(f->cpr_time[0], f->cpr_time[1])) <= CPR_PAIR_MAX_S &&
        decodeCPRairborne(f->cpr_lat[0], f->cpr_lon[0], f->cpr_lat[1], f->cpr_lon[1], odd, lat, lon) == 0)
        return 1;

    if (recent(f->has_pos, now, f->pos_time, POSITION_MAX_S))
        return decodeCPRrelative(f->lat, f->lon, mm->raw_latitude, mm->raw_longitude,
                                 odd, surface, lat, lon) == 0;

    if (!(Modes.bUserFlags & MODES_USER_LATLON_VALID) ||
        decodeCPRrelative(Modes.fUserLat, Modes.fUserLon, mm->raw_latitude, mm->raw_longitude,
                          odd, surface, lat, lon) < 0)
        return 0;
    if (surface)
        return 1;
    // One airborne message repeats every 360 NM at least: keep only the unambiguous part.
    double limit = fmin(Modes.maxRange, 360.0 * NM_TO_M - Modes.maxRange);
    return distance_m(Modes.fUserLat, Modes.fUserLon, *lat, *lon) <= limit;
}

static void learn_position(struct send_filter *f, struct modesMessage *mm, uint64_t now)
{
    int odd = (mm->bFlags & MODES_ACFLAGS_LLODD_VALID) != 0;
    int surface = mm->metype <= 8;

    if (surface) {
        f->has_cpr = 0;
    } else {
        f->cpr_lat[odd] = mm->raw_latitude;
        f->cpr_lon[odd] = mm->raw_longitude;
        f->cpr_time[odd] = now;
        f->has_cpr |= 1u << odd;
    }

    double lat, lon;
    if (!decode_trusted_position(f, mm, now, odd, surface, &lat, &lon))
        return;
    f->lat = mm->send_lat = lat;
    f->lon = mm->send_lon = lon;
    f->pos_time = now;
    f->has_pos = mm->send_has_pos = 1;
    position_flags(mm, f->pos_flags);
}

static void learn(struct send_filter *f, struct modesMessage *mm, uint64_t now)
{
    if (mm->bFlags & MODES_ACFLAGS_ALTITUDE_VALID) {
        f->altitude = mm->altitude;
        f->alt_time = now;
        f->has_alt = 1;
    }
    if (mm->msgtype != 17 && mm->msgtype != 18)
        return;

    f->head = mm->msg[0];
    if (mm->metype >= 1 && mm->metype <= 4) {
        memcpy(f->ident, mm->msg + 4, sizeof(f->ident));
        f->has_ident = 1;
    } else if (mm->bFlags & CPR_FLAGS) {
        learn_position(f, mm, now);
    } else if (has_velocity(mm)) {
        f->east = mm->ew_velocity * KT_TO_MS;
        f->north = mm->ns_velocity * KT_TO_MS;
        f->vert_rate = mm->vert_rate;
        f->has_delta = (mm->bFlags & MODES_ACFLAGS_HAE_DELTA_VALID) != 0;
        f->hae_delta = f->has_delta ? mm->hae_delta : 0;
        f->vel_time = now;
        f->has_vel = 1;
        velocity_flags(mm, f->vel_flags);
    }
}

send_verdict_t sendFilterCheck(struct send_filter *f, struct modesMessage *mm)
{
    mm->send_has_pos = 0;

    // Mode A/C has no checksum to repair, and multilateration results are computed elsewhere.
    if (mm->msgtype == 32 || (mm->bFlags & MODES_ACFLAGS_FROM_MLAT))
        return SEND_OK;

    uint64_t now = message_time(mm);
    int announced = mm->msgtype == 11 || mm->msgtype == 17 || mm->msgtype == 18;

    if (mm->correctedbits > 1 || (mm->correctedbits == 1 && !announced))
        return check_repaired(f, mm, now);

    if (mm->correctedbits == 0) {
        if (mm->msgtype == 17 || mm->msgtype == 18 || (mm->msgtype == 11 && mm->iid == 0))
            f->address_ok = 1;
    } else if (!f->address_ok && !icaoFilterTest(mm->addr)) {
        // The repair may have invented this address: wait for an undamaged message.
        return SEND_UNVERIFIABLE;
    }

    learn(f, mm, now);
    return SEND_OK;
}

void sendFilterPosition(struct modesMessage *mm)
{
    if ((mm->bFlags & MODES_ACFLAGS_LATLON_VALID) && !(mm->bFlags & MODES_ACFLAGS_FROM_MLAT) &&
        !(mm->send_has_pos && distance_m(mm->send_lat, mm->send_lon, mm->fLat, mm->fLon) < 10.0))
        mm->bFlags &= ~MODES_ACFLAGS_LATLON_VALID;
}

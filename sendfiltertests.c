// sendfiltertests.c: checks which messages reach the network outputs.
//
// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2027 Dipfun

#include "dump1090.h"

#define ADDR 0x3C6444
#define SECOND 12000000ull

static int queued;
static struct modesMessage last;

void modesQueueOutput(struct modesMessage *mm, struct aircraft *a)
{
    MODES_NOTUSED(a);
    queued++;
    last = *mm;
}

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); failures++; } \
} while (0)

static void put(unsigned char *m, int first, int count, unsigned value)
{
    for (int i = 0; i < count; i++) {
        int bit = first + i, on = (value >> (count - 1 - i)) & 1;
        m[bit / 8] = (m[bit / 8] & ~(0x80 >> (bit % 8))) | (on ? 0x80 >> (bit % 8) : 0);
    }
}

static void finish(unsigned char *m, int bytes, uint32_t address)
{
    m[bytes - 3] = m[bytes - 2] = m[bytes - 1] = 0;
    uint32_t crc = modesChecksum(m, bytes * 8) ^ address;
    m[bytes - 3] = crc >> 16;
    m[bytes - 2] = crc >> 8;
    m[bytes - 1] = crc;
}

static void squitter(unsigned char *m, uint32_t addr, int type)
{
    memset(m, 0, MODES_LONG_MSG_BYTES);
    m[0] = 0x8D;
    put(m, 8, 24, addr);
    put(m, 32, 5, type);
}

static int zones(double lat)
{
    if (fabs(lat) >= 87.0)
        return fabs(lat) > 87.0 ? 1 : 2;
    double c = cos(lat * M_PI / 180.0);
    return floor(2 * M_PI / acos(1 - (1 - cos(M_PI / 30)) / (c * c)));
}

static double wrap(double v, double m) { return v - m * floor(v / m); }

static void position(unsigned char *m, uint32_t addr, double lat, double lon, int alt, int odd)
{
    double dlat = 360.0 / (60 - odd);
    int y = (int)floor(131072 * wrap(lat, dlat) / dlat + 0.5);
    double rlat = dlat * (y / 131072.0 + floor(lat / dlat));
    int n = zones(rlat) - odd;
    double dlon = 360.0 / (n > 1 ? n : 1);
    int x = (int)floor(131072 * wrap(lon, dlon) / dlon + 0.5);
    int code = (alt + 1000) / 25;

    squitter(m, addr, 11);
    put(m, 40, 7, code >> 4);
    put(m, 47, 1, 1);
    put(m, 48, 4, code & 15);
    put(m, 53, 1, odd);
    put(m, 54, 17, y & 0x1FFFF);
    put(m, 71, 17, x & 0x1FFFF);
    finish(m, 14, 0);
}

static void velocity(unsigned char *m, uint32_t addr, int east, int north, int climb)
{
    squitter(m, addr, 19);
    put(m, 37, 3, 1);
    put(m, 45, 1, east < 0);
    put(m, 46, 10, abs(east) + 1);
    put(m, 56, 1, north < 0);
    put(m, 57, 10, abs(north) + 1);
    put(m, 68, 1, climb < 0);
    put(m, 69, 9, abs(climb) / 64 + 1);
    put(m, 81, 7, 9);
    finish(m, 14, 0);
}

static void name(unsigned char *m, uint32_t addr, const char *text)
{
    squitter(m, addr, 4);
    for (int i = 0; i < 8; i++)
        put(m, 40 + 6 * i, 6, text[i] & 0x3F);
    finish(m, 14, 0);
}

static void altitude_reply(unsigned char *m, uint32_t addr, int alt)
{
    int code = (alt + 1000) / 25;
    memset(m, 0, MODES_LONG_MSG_BYTES);
    m[0] = 4 << 3;
    put(m, 19, 6, code >> 5);
    put(m, 26, 1, (code >> 4) & 1);
    put(m, 27, 1, 1);
    put(m, 28, 4, code & 15);
    finish(m, 7, addr);
}

static void all_call(unsigned char *m, uint32_t addr)
{
    memset(m, 0, MODES_LONG_MSG_BYTES);
    m[0] = (11 << 3) | 5;
    put(m, 8, 24, addr);
    finish(m, 7, 0);
}

// Feed one message and return how many were sent.
static int feed(unsigned char *m, uint64_t ts, int fixed)
{
    struct modesMessage mm;
    memset(&mm, 0, sizeof(mm));
    mm.timestampMsg = ts;
    mm.signalLevel = 0.1;
    clock_gettime(CLOCK_REALTIME, &mm.sysTimestampMsg);
    if (decodeModesMessageCorrected(&mm, m, fixed) < 0) {
        fprintf(stderr, "FAIL: test message not decoded\n");
        failures++;
        return -1;
    }
    queued = 0;
    useModesMessage(&mm);
    return queued;
}

static void reset(void)
{
    trackReset();
    icaoFilterDestroy();
    icaoFilterInit();
    memset(&Modes.stats_current, 0, sizeof(Modes.stats_current));
    Modes.net_send_all = Modes.net_verbatim = Modes.forward_mlat = 0;
    Modes.bUserFlags = 0;
}

// Airliner at 48N 2E, 300 kt east and 300 kt north, climbing 1280 ft/min.
#define LAT0 48.0
#define LON0 2.0
#define ALT0 20000
static double lat_at(double t) { return LAT0 + 300 * 0.514444 * t / 111195.0; }
static double lon_at(double t) { return LON0 + 300 * 0.514444 * t / (111195.0 * cos(LAT0 * M_PI / 180)); }
static int alt_at(double t) { return ALT0 + 25 * (int)(1280 * t / 60 / 25); }

#define START (100 * SECOND)
#define AT(t) (START + (int64_t)((t) * 12e6))

static void known_aircraft(void)
{
    unsigned char m[14];
    reset();
    name(m, ADDR, "ABC123  ");
    feed(m, AT(-0.8), 0);
    velocity(m, ADDR, 300, 300, 1280);
    feed(m, AT(-0.6), 0);
    position(m, ADDR, lat_at(-0.4), lon_at(-0.4), alt_at(-0.4), 0);
    feed(m, AT(-0.4), 0);
    position(m, ADDR, lat_at(0), lon_at(0), alt_at(0), 1);
    CHECK(feed(m, AT(0), 0) == 1);
    CHECK((last.bFlags & MODES_ACFLAGS_LATLON_VALID) && fabs(last.fLat - LAT0) < 1e-3);
}

static void test_positions(void)
{
    unsigned char m[14];
    for (int bits = 2; bits <= 5; bits++) {
        known_aircraft();
        position(m, ADDR, lat_at(1), lon_at(1), alt_at(1), 0);
        CHECK(feed(m, AT(1), bits) == 1);
        CHECK((last.bFlags & MODES_ACFLAGS_LATLON_VALID) && fabs(last.fLat - lat_at(1)) < 1e-3);
        CHECK(Modes.stats_current.net_sent[bits] == 1);
    }

    // 200 m in one millisecond is impossible.
    known_aircraft();
    position(m, ADDR, lat_at(0) + 200 / 111195.0, lon_at(0), alt_at(0), 0);
    CHECK(feed(m, AT(0.001), 3) == 0);
    CHECK(Modes.stats_current.net_inconsistent[3] == 1);

    // Wrong altitude.
    position(m, ADDR, lat_at(1), lon_at(1), alt_at(1) + 800, 0);
    CHECK(feed(m, AT(1), 3) == 0);
    CHECK(Modes.stats_current.net_inconsistent[3] == 2);

    // Reference slightly too old, then refreshed.
    position(m, ADDR, lat_at(4.9), lon_at(4.9), alt_at(4.9), 0);
    CHECK(feed(m, AT(4.9), 2) == 0); // velocity is 5.5 s old
    CHECK(Modes.stats_current.net_unverifiable[2] == 1);
    velocity(m, ADDR, 300, 300, 1280);
    CHECK(feed(m, AT(4.9), 0) == 1);
    position(m, ADDR, lat_at(4.95), lon_at(4.95), alt_at(4.95), 0);
    CHECK(feed(m, AT(4.95), 2) == 1);
    position(m, ADDR, lat_at(5.1), lon_at(5.1), alt_at(5.1), 0);
    CHECK(feed(m, AT(5.1), 2) == 0); // accepted repairs did not renew the reference
    CHECK(Modes.stats_current.net_unverifiable[2] == 2);

    // Bits that cannot be predicted must match the reference.
    known_aircraft();
    position(m, ADDR, lat_at(1), lon_at(1), alt_at(1), 0);
    put(m, 37, 2, 1); // emergency status
    finish(m, 14, 0);
    CHECK(feed(m, AT(1), 2) == 0);
    position(m, ADDR, lat_at(1), lon_at(1), alt_at(1), 0);
    m[0] = 0x8C; // on ground capability
    finish(m, 14, 0);
    CHECK(feed(m, AT(1), 2) == 0);

    // Messages delivered slightly out of order, and a clock that restarts.
    position(m, ADDR, lat_at(-0.01), lon_at(-0.01), alt_at(0), 0);
    CHECK(feed(m, AT(-0.01), 2) == 1);
    CHECK(feed(m, 1 * SECOND, 2) == 0);
}

static void test_poisoning(void)
{
    // A false repaired position stays on the local map only, and must not
    // disturb the position sent with the next undamaged message.
    unsigned char m[14];
    known_aircraft();
    position(m, ADDR, lat_at(0.5) + 0.3, lon_at(0.5) + 0.3, alt_at(0.5), 0);
    CHECK(feed(m, AT(0.5), 4) == 0);
    position(m, ADDR, lat_at(1), lon_at(1), alt_at(1), 1);
    CHECK(feed(m, AT(1), 0) == 1);
    CHECK(!(last.bFlags & MODES_ACFLAGS_LATLON_VALID) || fabs(last.fLat - lat_at(1)) < 1e-3);

    // Same thing when the tracker has no earlier position to compare with.
    reset();
    velocity(m, ADDR, 300, 300, 1280);
    feed(m, AT(0), 0);
    position(m, ADDR, lat_at(0) + 0.3, lon_at(0) + 0.3, alt_at(0), 0);
    CHECK(feed(m, AT(0.1), 4) == 1 && last.correctedbits == 0); // only the first message
    position(m, ADDR, lat_at(0.5), lon_at(0.5), alt_at(0.5), 1);
    CHECK(feed(m, AT(0.5), 0) == 1);
    CHECK(!(last.bFlags & MODES_ACFLAGS_LATLON_VALID));
    CHECK(memcmp(last.msg, m, 14) == 0);
}

static void test_velocity_and_name(void)
{
    unsigned char m[14];
    known_aircraft();
    velocity(m, ADDR, 302, 298, 1344);
    CHECK(feed(m, AT(0.2), 3) == 1);
    velocity(m, ADDR, 300 - 128, 300, 1280);
    CHECK(feed(m, AT(0.2), 3) == 0);
    velocity(m, ADDR, -300, 300, 1280);
    CHECK(feed(m, AT(0.2), 3) == 0);
    velocity(m, ADDR, 300, 300, -1280);
    CHECK(feed(m, AT(0.2), 3) == 0);
    CHECK(Modes.stats_current.net_inconsistent[3] == 3);

    name(m, ADDR, "ABC123  ");
    CHECK(feed(m, AT(40), 5) == 1); // a name does not expire after 5 seconds
    name(m, ADDR, "ACC123  ");
    CHECK(feed(m, AT(40), 2) == 0);
    CHECK(feed(m, AT(40), 2) == 0); // repeating it does not make it true
    CHECK(Modes.stats_current.net_inconsistent[2] == 2);
    CHECK(feed(m, AT(41), 0) == 1); // an undamaged message may change the name
    CHECK(feed(m, AT(42), 2) == 1);

    squitter(m, ADDR, 31); // nothing to compare an operational status with
    finish(m, 14, 0);
    CHECK(feed(m, AT(42), 2) == 0);
}

static void test_simple_rules(void)
{
    unsigned char m[14];

    // Radar replies: intact ones are sent, repaired ones never.
    known_aircraft();
    altitude_reply(m, ADDR, alt_at(1));
    CHECK(feed(m, AT(1), 0) == 1);
    CHECK(feed(m, AT(1), 1) == 0);
    CHECK(Modes.stats_current.net_unverifiable[1] == 1);

    // One repaired bit in DF11 and DF17 is trusted for a known address.
    all_call(m, ADDR);
    CHECK(feed(m, AT(1), 1) == 1);
    velocity(m, ADDR, 310, 300, 1280);
    CHECK(feed(m, AT(1), 1) == 1);

    // ... but not when the repair may have invented the address.
    for (int verbatim = 0; verbatim <= 1; verbatim++) {
        reset();
        Modes.net_verbatim = verbatim;
        velocity(m, ADDR, 300, 300, 1280);
        CHECK(feed(m, AT(0), 1) == 0);
        CHECK(feed(m, AT(1), 1) == 0);
        CHECK(trackFindAircraft(ADDR) != NULL); // still on the local map
        CHECK(feed(m, AT(2), 3) == 0);
        CHECK(feed(m, AT(3), 0) == 1);
        CHECK(feed(m, AT(4), 1) == 1);
        CHECK(feed(m, AT(4), 3) == 1);
    }

    // The first message is sent with the second one only if it was allowed itself.
    reset();
    velocity(m, ADDR, 300, 300, 1280);
    CHECK(feed(m, AT(0), 1) == 0);
    CHECK(feed(m, AT(1), 0) == 1);
    reset();
    CHECK(feed(m, AT(0), 0) == 0);
    CHECK(feed(m, AT(1), 0) == 2);

    // --net-send-all sends everything and still counts.
    known_aircraft();
    Modes.net_send_all = 1;
    name(m, ADDR, "ACC123  ");
    CHECK(feed(m, AT(1), 4) == 1);
    altitude_reply(m, ADDR, alt_at(1));
    CHECK(feed(m, AT(1), 1) == 1);
    CHECK(Modes.stats_current.net_inconsistent[4] == 1 && Modes.stats_current.net_sent[4] == 1);
    CHECK(Modes.stats_current.net_unverifiable[1] == 1 && Modes.stats_current.net_sent[1] == 1);
}

static unsigned rng = 1;
static unsigned rnd(unsigned n)
{
    rng = rng * 1103515245u + 12345u;
    return (rng >> 16) % n;
}

// Random flights: true repaired messages must pass, altered ones must not go far.
static void test_random(void)
{
    unsigned char m[14];
    int good = 0, good_sent = 0, bad = 0, bad_sent = 0;
    for (int flight = 0; flight < 300; flight++) {
        reset();
        double lat0 = (int)rnd(140) - 70 + rnd(1000) / 1000.0, lon0 = (int)rnd(358) - 179 + rnd(1000) / 1000.0;
        int ve = (int)rnd(900) - 450, vn = (int)rnd(900) - 450, vz = ((int)rnd(60) - 30) * 64;
        double kx = 0.514444 / (111195.0 * cos(lat0 * M_PI / 180)), ky = 0.514444 / 111195.0;
        for (int i = 0; i < 40; i++) {
            double t = i * 0.5;
            velocity(m, ADDR, ve, vn, vz);
            feed(m, AT(t), 0);
            position(m, ADDR, lat0 + vn * ky * t, lon0 + ve * kx * t, 20000 + 25 * (int)(vz * t / 1500), i & 1);
            if (i < 4 || i % 3 == 0) {
                feed(m, AT(t), 0);
                continue;
            }
            unsigned char altered[14];
            memcpy(altered, m, 14);
            for (int k = 0; k < 3; k++)
                altered[4 + rnd(7)] ^= 1 << rnd(8);
            finish(altered, 14, 0);
            if (memcmp(altered, m, 14) != 0 && altered[4] >> 3 != 31) {
                bad++;
                bad_sent += feed(altered, AT(t), 3) > 0;
            }
            good++;
            good_sent += feed(m, AT(t), 3) > 0;
        }
    }
    printf("random flights: %d of %d true repairs sent, %d of %d altered ones sent\n",
           good_sent, good, bad_sent, bad);
    CHECK(good_sent >= good * 99 / 100);
    CHECK(bad_sent * 20 < bad);
}

int main(void)
{
    memset(&Modes, 0, sizeof(Modes));
    Modes.net = 1;
    Modes.quiet = 1;
    Modes.check_crc = 1;
    Modes.nfix_crc = 1;
    Modes.maxRange = 1852 * 300;
    modesChecksumInit(1);
    icaoFilterInit();

    test_positions();
    test_poisoning();
    test_velocity_and_name();
    test_simple_rules();
    test_random();

    trackReset();
    icaoFilterDestroy();
    if (failures)
        return 1;
    printf("PASS [sendfiltertests]\n");
    return 0;
}

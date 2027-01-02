// Part of dump1090, a Mode S message decoder for SDR devices.
//
// altitudetests.c: Regression tests for decoded TC19 offsets and SBS field 12.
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

static char output[MODES_OUT_BUF_SIZE + 1];
static int failures;

static void check_offset(unsigned char code, int valid, int value)
{
    // DF17 airborne velocity, subtype 1. Recompute parity after changing ME bits 49-56.
    unsigned char msg[14] = {0x8d, 0x40, 0x62, 0x1d, 0x99, 0, 1, 1, 0x20, 0, code};
    uint32_t crc = modesChecksum(msg, 112);
    msg[11] = crc >> 16;
    msg[12] = crc >> 8;
    msg[13] = crc;
    struct modesMessage mm = {0};
    if (decodeModesMessage(&mm, msg) != 0 ||
        !!(mm.bFlags & MODES_ACFLAGS_HAE_DELTA_VALID) != valid ||
        (valid && mm.hae_delta != value)) {
        fprintf(stderr, "FAIL: unexpected HAE offset for TC19 code 0x%02x\n", code);
        failures++;
    }
}

static void check_sbs(struct aircraft *a, int baro, const char *expected)
{
    struct modesMessage mm = {.msgtype = 17, .metype = 11, .addr = 0x40621d,
                              .altitude = baro, .bFlags = MODES_ACFLAGS_ALTITUDE_VALID};
    Modes.sbs_out.dataUsed = 0;
    modesQueueOutput(&mm, a);
    output[Modes.sbs_out.dataUsed] = '\0';
    const char *field = output;
    for (int i = 0; i < 11 && field; ++i) {
        field = strchr(field, ',');
        if (field)
            ++field;
    }
    if (!field || strncmp(field, expected, strlen(expected)) || field[strlen(expected)] != ',') {
        fprintf(stderr, "FAIL: expected SBS altitude %s, got %s\n", expected, output);
        failures++;
    }
}

int main(void)
{
    Modes.check_crc = 1;
    if (modesChecksumInit(0) != 0)
        return 1;
    icaoFilterInit();
    check_offset(0x00, 0, 0);
    check_offset(0x80, 0, 0);
    check_offset(0x01, 1, 0);
    check_offset(0x02, 1, 25);
    check_offset(0x82, 1, -25);
    icaoFilterDestroy();
    modesChecksumCleanup();

    struct net_service service = {.connections = 1};
    Modes.sbs_out.service = &service;
    Modes.sbs_out.data = output;
    Modes.net_output_flush_size = MODES_OUT_BUF_SIZE;
    Modes.use_hae = 1;
    struct aircraft a = {.altitude = 10000, .hae_delta = 2500,
                         .bFlags = MODES_ACFLAGS_ALTITUDE_VALID | MODES_ACFLAGS_HAE_DELTA_VALID};
    check_sbs(&a, 10000, "10000");  // stale or rejected derivation
    a.bFlags |= MODES_ACFLAGS_ALTITUDE_HAE_VALID;
    a.altitude_hae = 10100;
    check_sbs(&a, 10000, "10000");  // explicit HAE, weaker delta rejected
    a.hae_delta = 100;
    a.altitude_hae_derived = 1;
    check_sbs(&a, 10000, "10000"); // difference not confirmed by a trusted message
    a.send.has_delta = 1;
    a.send.hae_delta = 100;
    check_sbs(&a, 10000, "10100H");
    check_sbs(&a, 9900, "9900");    // replay of a different first altitude
    Modes.use_hae = 0;
    check_sbs(&a, 10000, "10000");

    if (failures)
        return 1;
    puts("PASS: TC19 offsets and validated SBS altitudes");
    return 0;
}

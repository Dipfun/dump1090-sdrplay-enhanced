// send_filter.h: consistency check applied before a message is sent to network clients.
//
// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2027 Dipfun

#ifndef DUMP1090_SEND_FILTER_H
#define DUMP1090_SEND_FILTER_H

#include <stdint.h>

struct modesMessage;

typedef enum {
    SEND_OK = 0,           // trusted, or repaired and consistent with what is known
    SEND_UNVERIFIABLE,     // repaired, nothing recent and trusted to compare it with
    SEND_INCONSISTENT      // repaired, and contradicts what is known
} send_verdict_t;

// What trusted messages said about one aircraft. Times are in 12 MHz ticks.
// Zero-initialised state means "nothing known".
struct send_filter {
    uint64_t pos_time, alt_time, vel_time;
    uint64_t cpr_time[2];          // [0] even, [1] odd
    double   lat, lon;
    int      cpr_lat[2], cpr_lon[2];
    int      altitude;             // ft
    float    east, north;          // m/s
    int      vert_rate;            // ft/min
    int      hae_delta;            // ft
    unsigned char ident[7];        // ME field of the last identification
    unsigned char head;            // first byte of the last extended squitter
    unsigned char pos_flags[2];    // position bits that are compared as they are
    unsigned char vel_flags[4];    // velocity bits that are compared as they are
    unsigned address_ok : 1;       // address seen in an undamaged message
    unsigned has_pos    : 1;
    unsigned has_alt    : 1;
    unsigned has_vel    : 1;
    unsigned has_delta  : 1;
    unsigned has_ident  : 1;
    unsigned has_cpr    : 2;       // bit 0 even, bit 1 odd
};

// Judge a decoded message, before the tracker modifies it, and learn from it if it is trusted.
// Sets mm->send_has_pos, mm->send_lat and mm->send_lon when its position is known from
// trusted messages only.
send_verdict_t sendFilterCheck(struct send_filter *f, struct modesMessage *mm);

// Remove a decoded position that trusted messages alone do not confirm.
void sendFilterPosition(struct modesMessage *mm);

#endif

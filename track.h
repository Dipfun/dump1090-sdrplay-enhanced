// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// track.h: aircraft state tracking prototypes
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

#ifndef DUMP1090_TRACK_H
#define DUMP1090_TRACK_H

/* Maximum age of tracked aircraft in milliseconds */
#define TRACK_AIRCRAFT_TTL 300000

/* Maximum age of a tracked aircraft with only 1 message received, in milliseconds */
#define TRACK_AIRCRAFT_ONEHIT_TTL 60000

/* Maximum validity of an aircraft position */
#define TRACK_AIRCRAFT_POSITION_TTL 60000

/* Agreeing positions needed before an aircraft is placed on the map */
#define TRACK_CONFIRM_DEFAULT      3
#define TRACK_CONFIRM_MAX          21

/* Places an aircraft was recently refused at: the same wrong position often comes back */
#define TRACK_REFUSED_PLACES       8
#define TRACK_REFUSED_RADIUS_M     1000.0

struct refused_place {
    double   lat;
    double   lon;
    uint64_t expires;   // Time (millis) until which the place stays refused, 0 if unused
};

/* Source confidence hierarchy & altitude jump filter */
typedef enum {
    SOURCE_NONE           = 0,
    SOURCE_MLAT           = 1,
    SOURCE_MODE_S         = 2,
    SOURCE_MODE_S_CHECKED = 3,
    SOURCE_ADSB           = 4
} data_source_t;

#define TRACK_MAX_VERT_RATE_FPM       12500
#define TRACK_ALT_SOURCE_TTL          15000
#define TRACK_ALT_JUMP_GRACE_FT       500
#define TRACK_ALT_CONFIRM_TOL_FT      500
#define TRACK_ALT_CONFIRM_WINDOW_MS   15000

/* Structure used to describe the state of one tracked aircraft */
struct aircraft {
    uint32_t      addr;           // ICAO address
    char          flight[16];     // Flight number
    double        signalLevel[8]; // Last 8 Signal Amplitudes
    int           signalNext;     // next index of signalLevel to use
    int           altitude;       // Altitude (Baro)
    int           altitude_hae;   // Altitude (HAE / geometric)
    int           hae_delta;      // Difference between HAE and Baro altitudes
    int           speed;          // Velocity
    int           track;          // Angle of flight
    int           track_is_ground;// 1 if latest track came from ground velocity (NSEWSPD_VALID), 0 otherwise
    int           vert_rate;      // Vertical rate.

    uint64_t      seen;           // Time (millis) at which the last packet was received
    uint64_t      seenLatLon;     // Time (millis) at which lat, lon was measured
    uint64_t      seenAltitude;   // Time (millis) at which baro altitude was measured
    uint64_t      seenAltitudeHAE;// Time (millis) at which HAE/geometric altitude was measured
    int           altitude_hae_derived; // 1 if altitude_hae was derived from baro + hae_delta, 0 if explicit
    uint64_t      seenHAEDelta;   // Time (millis) at which HAE/baro delta was measured
    uint64_t      seenSpeed;      // Time (millis) at which speed was measured
    uint64_t      seenTrack;      // Time (millis) at which track was measured
    uint64_t      seenSquawk;     // Time (millis) at which squawk was measured

    // Per-field source priority. Note: position_source records provenance
    // for observability; position acceptance stays governed by the CPR checks.
    data_source_t altitude_source;
    data_source_t altitude_hae_source;
    data_source_t hae_delta_source;
    data_source_t position_source;
    data_source_t speed_source;
    data_source_t squawk_source;

    // Pending confirmation state for brutal altitude jumps
    int           pending_altitude;
    uint64_t      pending_altitude_time;
    uint64_t      pending_altitude_tsmsg;
    data_source_t pending_altitude_source;
    unsigned char pending_altitude_msg[MODES_LONG_MSG_BYTES];
    int           pending_altitude_msglen;
    int           pending_altitude_valid;

    int           pending_altitude_hae;
    uint64_t      pending_altitude_hae_time;
    uint64_t      pending_altitude_hae_tsmsg;
    data_source_t pending_altitude_hae_source;
    unsigned char pending_altitude_hae_msg[MODES_LONG_MSG_BYTES];
    int           pending_altitude_hae_msglen;
    int           pending_altitude_hae_valid;

    int           mlatFlags;      // Data derived from mlat messages
    int           tisbFlags;      // Data derived from TIS-B messages

    long          messages;       // Number of Mode S messages received
    int           modeA;          // Squawk
    int           modeC;          // Altitude
    long          modeAcount;     // Mode A Squawk hit Count
    long          modeCcount;     // Mode C Altitude hit Count
    int           modeACflags;    // Flags for mode A/C recognition

    int           fatsv_emitted_altitude;  // last FA emitted altitude
    int           fatsv_emitted_track;     // last FA emitted track
    int           fatsv_emitted_speed;     // last FA emitted speed
    uint64_t      fatsv_last_emitted;      // time (millis) aircraft was last FA emitted

    // Encoded latitude and longitude as extracted by odd and even CPR encoded messages
    uint64_t      odd_cprtime;
    int           odd_cprlat;
    int           odd_cprlon;
    unsigned      odd_cprnuc;

    uint64_t      even_cprtime;
    int           even_cprlat;
    int           even_cprlon;
    unsigned      even_cprnuc;

    double        lat, lon;       // Coordinates obtained from CPR encoded data
    unsigned      pos_nuc;        // NUCp of last computed position
    double        ref_lat, ref_lon; // Last validated (global/aircraft-relative) reference position
    uint64_t      seenRefLatLon;    // Reception time of validated reference
    unsigned      ref_nuc;          // NUCp of validated reference
    int           has_validated_ref;// 1 if ref_lat/ref_lon is a validated position (never provisional local)
    unsigned      agreeing_positions; // Validated positions in a row since the last doubt
    unsigned      agreeing_formats;   // CPR formats among them: bit 0 = even, bit 1 = odd
    struct refused_place refused_places[TRACK_REFUSED_PLACES];

    unsigned      category;       // Aircraft category A0 - D7 encoded as a single hex byte

    int           bFlags;         // Flags related to valid fields in this structure
    struct aircraft *next;        // Next aircraft in our linked list
    struct aircraft *next_hash;   // Next aircraft in hash bucket chain

    struct send_filter send;    // What trusted messages said, used to filter network output

    struct modesMessage first_message;  // A copy of the first message we received for this aircraft.
};



/* Update aircraft state from data in the provided mesage.
 * Return the tracked aircraft.
 */
struct modesMessage;
struct aircraft *trackUpdateFromMessage(struct modesMessage *mm);

/* Lookup an aircraft by full address (including MODES_NON_ICAO_ADDRESS). */
struct aircraft *trackFindAircraft(uint32_t addr);

/* Call periodically */
void trackPeriodicUpdate();

/* Free all tracked aircraft and reset the hash table index. */
void trackReset(void);

/* Query current hash table statistics for diagnostics and tests. */
void trackGetHashStats(size_t *buckets, size_t *count, size_t *max_chain, size_t *resizes);

/* Return a stable lowercase label for a data_source_t provenance value. */
/* 1 if enough positions agree for this one to be shown (see --position-confirm) */
int trackPositionConfirmed(const struct aircraft *a);
const char *trackAltSourceName(data_source_t src);

#endif

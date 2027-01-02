// Part of dump1090, a Mode S message decoder for SDR devices.
//
// sdrplay_autogain.h: SDRplay IFGR auto-gain state machine.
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

#ifndef SDRPLAY_AUTOGAIN_H
#define SDRPLAY_AUTOGAIN_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <time.h>

/*
 * Dynamic IFGR-only auto-gain state machine for SDRplay.
 *
 * Key guarantees:
 * - Adjusts IFGR (gRdB) ONLY within [20, 59] dB. LNAstate, Bias-T and all
 *   other hardware parameters are never modified.
 * - Thresholds and delays:
 *     window_ms=500, min_samples=100000, high=1000 ppm (0.10%), low=50 ppm
 *     (0.005%), consecutive_windows=2, overload_step=+3 dB, sat_step=+2 dB,
 *     reduce_cooldown=1000 ms, ack_cooldown=250 ms, recovery_quiet=20000 ms,
 *     recovery_interval=15000 ms, recovery_step=1 dB, IFGR=[20, 59] dB.
 * - Overload state transitions are applied IMMEDIATELY from the lock-free FIFO
 *   event queue, independently of ACK API success.
 * - Pending ACKs live in a separate FIFO retry queue (ackq) so transitions are
 *   never applied twice. Successful ACKs are NOT rate-delayed; cooldown applies
 *   ONLY after an ACK failure.
 * - Queue overflow tracks per-tuner pending ACK bits atomically (never cleared
 *   for bits set concurrently during an API call) and enters a conservative
 *   overflow_degraded state that forbids any gain recovery.
 * - Gain recovery is strictly forbidden while: overload_active, any event
 *   pending in evq, any ACK pending in ackq/overflow, overflow_degraded,
 *   invalid/absent window, monotonic clock error, or quiet timer < 20 s.
 * - Persistent hardware overload schedules progressive +3 dB reductions
 *   (rate-limited by reduce_cooldown_ms) until Overload_Corrected or 59 dB.
 * - Absent/insufficient measurements are logged as "N/A", never "0.000%".
 */

/* -3 dBFS squared magnitude threshold for signed 16-bit full-scale (32767). */
#define RSP_AUTOGAIN_SAT_MAG_SQ_THRESH  ((int64_t)23197 * (int64_t)23197)

#define RSP_AUTOGAIN_DEFAULT_WINDOW_MS            500U
#define RSP_AUTOGAIN_DEFAULT_MIN_SAMPLES          100000U
#define RSP_AUTOGAIN_DEFAULT_SAT_HIGH_PPM         1000U   /* 0.10% >= -3 dBFS */
#define RSP_AUTOGAIN_DEFAULT_SAT_LOW_PPM          50U     /* 0.005% hysteresis floor */
#define RSP_AUTOGAIN_DEFAULT_SAT_WINDOWS_REDUCE   2U      /* ~1.0s sustained saturation */
#define RSP_AUTOGAIN_DEFAULT_REDUCE_COOLDOWN_MS   1000U   /* min 1.0s between reductions */
#define RSP_AUTOGAIN_DEFAULT_ACK_COOLDOWN_MS      250U    /* retry backoff ONLY after ACK failure */
#define RSP_AUTOGAIN_DEFAULT_REDUCE_OVERLOAD_DB   3       /* fast step on PowerOverload */
#define RSP_AUTOGAIN_DEFAULT_REDUCE_SAT_DB        2       /* step on repeated saturation */
#define RSP_AUTOGAIN_DEFAULT_RECOVERY_QUIET_MS    20000U  /* 20s overload-free quiet period */
#define RSP_AUTOGAIN_DEFAULT_RECOVERY_INTERVAL_MS 15000U  /* 15s between +1 dB gain steps */
#define RSP_AUTOGAIN_DEFAULT_RECOVERY_STEP_DB     1       /* gentle 1 dB recovery step */
#define RSP_AUTOGAIN_DEFAULT_MIN_IFGR             20
#define RSP_AUTOGAIN_DEFAULT_MAX_IFGR             59

#define RSP_AG_EVENT_QUEUE_CAP                    64U     /* power of 2 */
#define RSP_AG_EVENT_QUEUE_MASK                   (RSP_AG_EVENT_QUEUE_CAP - 1U)
#define RSP_AG_ACK_QUEUE_CAP                      64U     /* power of 2 */
#define RSP_AG_ACK_QUEUE_MASK                     (RSP_AG_ACK_QUEUE_CAP - 1U)

typedef enum {
    RSP_AG_REASON_NONE = 0,
    RSP_AG_REASON_POWER_OVERLOAD = 1,
    RSP_AG_REASON_REPEATED_SAT = 2,
    RSP_AG_REASON_SLOW_RECOVERY = 3
} rsp_autogain_reason_t;

typedef enum {
    RSP_AG_LIMIT_NONE = 0,
    RSP_AG_LIMIT_MAX  = 1,
    RSP_AG_LIMIT_MIN  = 2
} rsp_autogain_limit_t;

typedef struct {
    int tuner;
    int is_detected; /* 1 = Overload_Detected, 0 = Overload_Corrected */
} rsp_ag_event_t;

/* Map a SDRplay tuner enum (bitmask value, e.g. 1=A, 2=B) to a stable bit index [0..30]. */
static inline uint32_t rsp_ag_tuner_bit(int tuner) {
    if (tuner > 0 && tuner <= 0x40000000) {
        return (uint32_t)tuner;
    }
    return 1U;
}

/* Lock-free SPSC FIFO ring buffer for PowerOverloadChange events. */
typedef struct {
    rsp_ag_event_t    slots[RSP_AG_EVENT_QUEUE_CAP];
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t dropped_events;
    volatile uint32_t overflow_ack_tuner_mask;
    volatile int      overflow_degraded;
} rsp_ag_event_queue_t;

/* Consumer-only FIFO retry queue for pending OverloadMsgAck calls. */
typedef struct {
    rsp_ag_event_t slots[RSP_AG_ACK_QUEUE_CAP];
    uint32_t       head;
    uint32_t       tail;
    uint32_t       dropped_acks;
    uint32_t       overflow_ack_tuner_mask;
} rsp_ag_ack_queue_t;

/* Packed 64-bit atomic window counter: upper 32 bits = sat, lower 32 bits = total. */
typedef struct {
    volatile uint64_t packed;
} rsp_ag_window_acc_t;

typedef struct {
    uint32_t window_ms;
    uint32_t min_samples;
    uint32_t sat_ratio_high_ppm;
    uint32_t sat_ratio_low_ppm;
    uint32_t sat_windows_to_reduce;
    uint32_t reduce_cooldown_ms;
    uint32_t ack_cooldown_ms;
    int      reduce_step_overload_db;
    int      reduce_step_sat_db;
    uint32_t recovery_quiet_ms;
    uint32_t recovery_step_interval_ms;
    int      recovery_step_db;
    int      min_ifgr;
    int      max_ifgr;
} rsp_autogain_config_t;

typedef struct {
    int                   should_update;
    int                   proposed_ifgr;
    rsp_autogain_reason_t reason;
    uint32_t              sat_ratio_ppm;
    int                   sat_ratio_valid;
    uint32_t              consecutive_sat_windows;
    rsp_autogain_limit_t  limit_reached;
} rsp_autogain_decision_t;

typedef struct {
    int (*ack_overload)(void *ctx, int tuner);  /* returns 0 on success */
    int (*set_ifgr)(void *ctx, int new_ifgr);   /* returns 0 on success */
    void (*log_msg)(void *ctx, const char *msg);
    void *ctx;
} rsp_autogain_ops_t;

typedef struct {
    rsp_autogain_config_t cfg;
    int                   current_ifgr;
    int                   fixed_lna_state;
    int                   overload_active;
    int                   overflow_degraded;
    int                   clock_ok;
    int                   clock_error_logged;
    int                   pending_reduce_db;
    rsp_autogain_reason_t pending_reduce_reason;
    uint32_t              pending_reduce_sat_ppm;
    int                   pending_reduce_sat_valid;
    uint32_t              consecutive_sat_windows;
    int                   last_window_valid;
    uint32_t              last_sat_ratio_ppm;
    uint64_t              last_window_ms;
    uint64_t              recovery_quiet_start_ms; /* 0 until valid clean post-overload window */
    uint64_t              last_reduce_ms;
    uint64_t              last_recovery_ms;
    uint64_t              last_update_attempt_ms;
    uint64_t              last_ack_fail_ms;        /* cooldown applies ONLY after ACK failure */
    uint64_t              windows_evaluated;
    uint64_t              windows_absent;
    uint64_t              total_overload_events;
    uint64_t              total_correction_events;
    uint64_t              total_acks_ok;
    uint64_t              total_acks_failed;
    uint64_t              total_sat_windows;
    uint64_t              total_updates_ok;
    uint64_t              total_api_errors;
    int                   limit_max_logged;
    int                   limit_min_logged;
    int                   overflow_logged;
    int                   initialized;
} rsp_autogain_state_t;

/* Returns 0 on success with *out_ms populated from CLOCK_MONOTONIC, -1 on failure. */
static inline int rsp_monotonic_ms_checked(uint64_t *out_ms) {
#if defined(CLOCK_MONOTONIC)
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0) {
        *out_ms = (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
        return 0;
    }
#endif
    if (out_ms) *out_ms = 0ULL;
    return -1;
}

static inline uint64_t rsp_monotonic_ms(void) {
    uint64_t ms = 0ULL;
    (void)rsp_monotonic_ms_checked(&ms);
    return ms;
}

static inline const char *rsp_autogain_reason_name(rsp_autogain_reason_t reason) {
    switch (reason) {
        case RSP_AG_REASON_POWER_OVERLOAD: return "power_overload";
        case RSP_AG_REASON_REPEATED_SAT:   return "repeated_saturation";
        case RSP_AG_REASON_SLOW_RECOVERY:  return "slow_recovery";
        case RSP_AG_REASON_NONE:
        default:                           return "none";
    }
}

static inline int rsp_autogain_clamp_ifgr(const rsp_autogain_config_t *cfg, int ifgr) {
    if (ifgr < cfg->min_ifgr) return cfg->min_ifgr;
    if (ifgr > cfg->max_ifgr) return cfg->max_ifgr;
    return ifgr;
}

/* ---- Lock-free event queue ---- */

static inline void rsp_ag_eq_init(rsp_ag_event_queue_t *q) {
    __atomic_store_n(&q->head, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&q->tail, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&q->dropped_events, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&q->overflow_ack_tuner_mask, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&q->overflow_degraded, 0, __ATOMIC_RELAXED);
}

/* Non-blocking push from event callback. Returns 1 if enqueued, 0 on overflow. */
static inline int rsp_ag_eq_push(rsp_ag_event_queue_t *q, int tuner, int is_detected) {
    uint32_t head = __atomic_load_n(&q->head, __ATOMIC_RELAXED);
    uint32_t tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    if ((head - tail) >= RSP_AG_EVENT_QUEUE_CAP) {
        __atomic_fetch_add(&q->dropped_events, 1U, __ATOMIC_RELAXED);
        __atomic_fetch_or(&q->overflow_ack_tuner_mask, rsp_ag_tuner_bit(tuner), __ATOMIC_RELEASE);
        __atomic_store_n(&q->overflow_degraded, 1, __ATOMIC_RELEASE);
        return 0;
    }
    q->slots[head & RSP_AG_EVENT_QUEUE_MASK].tuner = tuner;
    q->slots[head & RSP_AG_EVENT_QUEUE_MASK].is_detected = is_detected ? 1 : 0;
    __atomic_store_n(&q->head, head + 1U, __ATOMIC_RELEASE);
    return 1;
}

static inline int rsp_ag_eq_empty(const rsp_ag_event_queue_t *q) {
    uint32_t tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    uint32_t head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    return (tail == head);
}

static inline int rsp_ag_eq_pop_item(rsp_ag_event_queue_t *q, rsp_ag_event_t *out) {
    uint32_t tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    uint32_t head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    if (tail == head) {
        return 0;
    }
    *out = q->slots[tail & RSP_AG_EVENT_QUEUE_MASK];
    __atomic_store_n(&q->tail, tail + 1U, __ATOMIC_RELEASE);
    return 1;
}

/* ---- Consumer-only ACK retry queue ---- */

static inline void rsp_ag_ackq_init(rsp_ag_ack_queue_t *aq) {
    aq->head = 0U;
    aq->tail = 0U;
    aq->dropped_acks = 0U;
    aq->overflow_ack_tuner_mask = 0U;
}

static inline int rsp_ag_ackq_empty(const rsp_ag_ack_queue_t *aq) {
    return (aq->tail == aq->head) && (aq->overflow_ack_tuner_mask == 0U);
}

static inline int rsp_ag_ackq_push(rsp_ag_ack_queue_t *aq, int tuner, int is_detected) {
    if ((aq->head - aq->tail) >= RSP_AG_ACK_QUEUE_CAP) {
        aq->dropped_acks++;
        aq->overflow_ack_tuner_mask |= rsp_ag_tuner_bit(tuner);
        return 0;
    }
    aq->slots[aq->head & RSP_AG_ACK_QUEUE_MASK].tuner = tuner;
    aq->slots[aq->head & RSP_AG_ACK_QUEUE_MASK].is_detected = is_detected ? 1 : 0;
    aq->head++;
    return 1;
}

static inline int rsp_ag_ackq_peek(const rsp_ag_ack_queue_t *aq, rsp_ag_event_t *out) {
    if (aq->tail == aq->head) return 0;
    *out = aq->slots[aq->tail & RSP_AG_ACK_QUEUE_MASK];
    return 1;
}

static inline void rsp_ag_ackq_pop(rsp_ag_ack_queue_t *aq) {
    if (aq->tail != aq->head) aq->tail++;
}

/* ---- Packed atomic window accumulator ---- */

static inline void rsp_ag_win_init(rsp_ag_window_acc_t *acc) {
    __atomic_store_n(&acc->packed, 0ULL, __ATOMIC_RELAXED);
}

static inline void rsp_ag_win_add(rsp_ag_window_acc_t *acc, uint32_t total, uint32_t sat) {
    uint64_t delta;
    if (total == 0U) return;
    if (sat > total) sat = total;
    uint64_t cur = __atomic_load_n(&acc->packed, __ATOMIC_RELAXED);
    uint32_t cur_tot = (uint32_t)(cur & 0xFFFFFFFFULL);
    uint32_t cur_sat = (uint32_t)(cur >> 32);
    if (cur_tot > 0xF0000000U || cur_sat > 0xF0000000U) {
        return;
    }
    delta = ((uint64_t)sat << 32) | (uint64_t)total;
    __atomic_fetch_add(&acc->packed, delta, __ATOMIC_RELAXED);
}

static inline void rsp_ag_win_drain(rsp_ag_window_acc_t *acc, uint32_t *total, uint32_t *sat) {
    uint64_t val = __atomic_exchange_n(&acc->packed, 0ULL, __ATOMIC_ACQ_REL);
    *total = (uint32_t)(val & 0xFFFFFFFFULL);
    *sat   = (uint32_t)(val >> 32);
}

/* ---- State machine ---- */

static inline void rsp_autogain_default_config(rsp_autogain_config_t *cfg) {
    cfg->window_ms                 = RSP_AUTOGAIN_DEFAULT_WINDOW_MS;
    cfg->min_samples               = RSP_AUTOGAIN_DEFAULT_MIN_SAMPLES;
    cfg->sat_ratio_high_ppm        = RSP_AUTOGAIN_DEFAULT_SAT_HIGH_PPM;
    cfg->sat_ratio_low_ppm         = RSP_AUTOGAIN_DEFAULT_SAT_LOW_PPM;
    cfg->sat_windows_to_reduce     = RSP_AUTOGAIN_DEFAULT_SAT_WINDOWS_REDUCE;
    cfg->reduce_cooldown_ms        = RSP_AUTOGAIN_DEFAULT_REDUCE_COOLDOWN_MS;
    cfg->ack_cooldown_ms           = RSP_AUTOGAIN_DEFAULT_ACK_COOLDOWN_MS;
    cfg->reduce_step_overload_db   = RSP_AUTOGAIN_DEFAULT_REDUCE_OVERLOAD_DB;
    cfg->reduce_step_sat_db        = RSP_AUTOGAIN_DEFAULT_REDUCE_SAT_DB;
    cfg->recovery_quiet_ms         = RSP_AUTOGAIN_DEFAULT_RECOVERY_QUIET_MS;
    cfg->recovery_step_interval_ms = RSP_AUTOGAIN_DEFAULT_RECOVERY_INTERVAL_MS;
    cfg->recovery_step_db          = RSP_AUTOGAIN_DEFAULT_RECOVERY_STEP_DB;
    cfg->min_ifgr                  = RSP_AUTOGAIN_DEFAULT_MIN_IFGR;
    cfg->max_ifgr                  = RSP_AUTOGAIN_DEFAULT_MAX_IFGR;
}

static inline void rsp_autogain_init(rsp_autogain_state_t *st,
                                     const rsp_autogain_config_t *cfg,
                                     int initial_ifgr,
                                     int fixed_lna_state,
                                     uint64_t now_ms) {
    if (cfg) {
        st->cfg = *cfg;
    } else {
        rsp_autogain_default_config(&st->cfg);
    }
    st->current_ifgr             = rsp_autogain_clamp_ifgr(&st->cfg, initial_ifgr);
    st->fixed_lna_state          = fixed_lna_state;
    st->overload_active          = 0;
    st->overflow_degraded        = 0;
    st->clock_ok                 = 1;
    st->clock_error_logged       = 0;
    st->pending_reduce_db        = 0;
    st->pending_reduce_reason    = RSP_AG_REASON_NONE;
    st->pending_reduce_sat_ppm   = 0;
    st->pending_reduce_sat_valid = 0;
    st->consecutive_sat_windows  = 0;
    st->last_window_valid        = 0;
    st->last_sat_ratio_ppm       = 0;
    st->last_window_ms           = now_ms;
    st->recovery_quiet_start_ms  = 0;
    st->last_reduce_ms           = 0;
    st->last_recovery_ms         = 0;
    st->last_update_attempt_ms   = 0;
    st->last_ack_fail_ms         = 0;
    st->windows_evaluated        = 0;
    st->windows_absent           = 0;
    st->total_overload_events    = 0;
    st->total_correction_events  = 0;
    st->total_acks_ok            = 0;
    st->total_acks_failed        = 0;
    st->total_sat_windows        = 0;
    st->total_updates_ok         = 0;
    st->total_api_errors         = 0;
    st->limit_max_logged         = 0;
    st->limit_min_logged         = 0;
    st->overflow_logged          = 0;
    st->initialized              = 1;
}

static inline uint32_t rsp_autogain_ratio_ppm(uint64_t sat_samples, uint64_t total_samples) {
    if (total_samples == 0) return 0;
    if (sat_samples >= total_samples) return 1000000U;
    return (uint32_t)((sat_samples * 1000000ULL) / total_samples);
}

static inline void rsp_autogain_log(const rsp_autogain_ops_t *ops, const char *msg) {
    if (ops && ops->log_msg && msg) {
        ops->log_msg(ops->ctx, msg);
    }
}

static inline int rsp_autogain_can_send_ack(const rsp_autogain_state_t *st, uint64_t now_ms) {
    /* Cooldown applies ONLY after an ACK failure. */
    return (st->last_ack_fail_ms == 0) ||
           (now_ms >= st->last_ack_fail_ms + st->cfg.ack_cooldown_ms);
}

static inline void rsp_autogain_record_ack_attempt(rsp_autogain_state_t *st,
                                                   uint64_t now_ms,
                                                   int success) {
    if (success) {
        st->last_ack_fail_ms = 0;
        st->total_acks_ok++;
    } else {
        st->last_ack_fail_ms = now_ms;
        st->total_acks_failed++;
        st->total_api_errors++;
    }
}

static inline void rsp_autogain_queue_reduction(rsp_autogain_state_t *st,
                                                int step_db,
                                                rsp_autogain_reason_t reason,
                                                uint32_t sat_ppm,
                                                int sat_valid) {
    if (step_db > st->pending_reduce_db) {
        st->pending_reduce_db = step_db;
    }
    if (reason == RSP_AG_REASON_POWER_OVERLOAD || st->pending_reduce_reason == RSP_AG_REASON_NONE) {
        st->pending_reduce_reason = reason;
    }
    if (sat_valid) {
        if (!st->pending_reduce_sat_valid || sat_ppm > st->pending_reduce_sat_ppm) {
            st->pending_reduce_sat_ppm = sat_ppm;
            st->pending_reduce_sat_valid = 1;
        }
    }
}

static inline void rsp_autogain_on_overload_event(rsp_autogain_state_t *st,
                                                  int is_detected,
                                                  int tuner,
                                                  const rsp_autogain_ops_t *ops) {
    char msg[256];
    if (is_detected) {
        st->overload_active = 1;
        st->total_overload_events++;
        st->recovery_quiet_start_ms = 0;
        st->last_recovery_ms = 0;
        rsp_autogain_queue_reduction(st, st->cfg.reduce_step_overload_db,
                                     RSP_AG_REASON_POWER_OVERLOAD,
                                     st->last_sat_ratio_ppm,
                                     st->last_window_valid);
        snprintf(msg, sizeof(msg),
                 "SDRplay auto-dynamic: PowerOverload DETECTED (tuner=%d, IFGR=%d dB, pending_reduce=+%d dB, events=%llu)",
                 tuner, st->current_ifgr, st->pending_reduce_db,
                 (unsigned long long)st->total_overload_events);
        rsp_autogain_log(ops, msg);
    } else {
        st->overload_active = 0;
        st->total_correction_events++;
        /* Start the 20 s recovery quiet period strictly AFTER effective end of overload
         * and only once a valid clean sample window closes. */
        st->recovery_quiet_start_ms = 0;
        st->last_recovery_ms = 0;
        st->limit_min_logged = 0;
        if (st->pending_reduce_reason == RSP_AG_REASON_POWER_OVERLOAD) {
            st->pending_reduce_db = 0;
            st->pending_reduce_reason = RSP_AG_REASON_NONE;
            st->pending_reduce_sat_ppm = 0;
            st->pending_reduce_sat_valid = 0;
        }
        snprintf(msg, sizeof(msg),
                 "SDRplay auto-dynamic: PowerOverload CORRECTED (tuner=%d, IFGR=%d dB, recovery_timer=waiting_valid_clean_window, corrections=%llu)",
                 tuner, st->current_ifgr,
                 (unsigned long long)st->total_correction_events);
        rsp_autogain_log(ops, msg);
    }
}

static inline void rsp_autogain_close_window(rsp_autogain_state_t *st,
                                             uint64_t now_ms,
                                             rsp_ag_window_acc_t *win_acc) {
    uint32_t total = 0;
    uint32_t sat = 0;
    uint32_t ratio_ppm = 0;

    if (now_ms < st->last_window_ms + st->cfg.window_ms) {
        return;
    }
    st->last_window_ms = now_ms;
    rsp_ag_win_drain(win_acc, &total, &sat);

    if (total < st->cfg.min_samples) {
        /* Absent or insufficient measurement: NEVER treat as 0% saturation. */
        st->windows_absent++;
        st->last_window_valid = 0;
        st->consecutive_sat_windows = 0;
        st->recovery_quiet_start_ms = 0;
        return;
    }

    st->windows_evaluated++;
    st->last_window_valid = 1;
    ratio_ppm = rsp_autogain_ratio_ppm(sat, total);
    st->last_sat_ratio_ppm = ratio_ppm;

    if (ratio_ppm >= st->cfg.sat_ratio_high_ppm) {
        st->consecutive_sat_windows++;
        st->total_sat_windows++;
        st->recovery_quiet_start_ms = 0;
        st->last_recovery_ms = 0;
        st->limit_min_logged = 0;
        if (st->consecutive_sat_windows >= st->cfg.sat_windows_to_reduce) {
            rsp_autogain_queue_reduction(st, st->cfg.reduce_step_sat_db,
                                         RSP_AG_REASON_REPEATED_SAT, ratio_ppm, 1);
        }
    } else if (ratio_ppm <= st->cfg.sat_ratio_low_ppm) {
        st->consecutive_sat_windows = 0;
        if (!st->overload_active && !st->overflow_degraded && st->clock_ok &&
            st->recovery_quiet_start_ms == 0) {
            st->recovery_quiet_start_ms = now_ms;
        }
    } else {
        /* Hysteresis dead-band: breaks consecutive streak and resets quiet timer. */
        st->consecutive_sat_windows = 0;
        st->recovery_quiet_start_ms = 0;
    }
}

static inline int rsp_autogain_next_action(rsp_autogain_state_t *st,
                                           uint64_t now_ms,
                                           int has_pending_events_or_acks,
                                           rsp_autogain_decision_t *dec) {
    int can_reduce;
    int can_recover;

    dec->should_update           = 0;
    dec->proposed_ifgr           = st->current_ifgr;
    dec->reason                  = RSP_AG_REASON_NONE;
    dec->sat_ratio_ppm           = st->last_sat_ratio_ppm;
    dec->sat_ratio_valid         = st->last_window_valid;
    dec->consecutive_sat_windows = st->consecutive_sat_windows;
    dec->limit_reached           = RSP_AG_LIMIT_NONE;

    if (!st->initialized) {
        return 0;
    }

    /* While hardware overload persists, keep scheduling progressive reductions. */
    if (st->overload_active && st->pending_reduce_db == 0 && st->current_ifgr < st->cfg.max_ifgr) {
        rsp_autogain_queue_reduction(st, st->cfg.reduce_step_overload_db,
                                     RSP_AG_REASON_POWER_OVERLOAD,
                                     st->last_sat_ratio_ppm,
                                     st->last_window_valid);
    }

    can_reduce = !st->clock_ok ? 1 :
                 ((st->last_update_attempt_ms == 0) ||
                  (now_ms >= st->last_update_attempt_ms + st->cfg.reduce_cooldown_ms));

    /* Priority 1: Pending gain reduction (survives cooldowns and API errors). */
    if (st->pending_reduce_db > 0) {
        if (st->current_ifgr >= st->cfg.max_ifgr) {
            dec->limit_reached = RSP_AG_LIMIT_MAX;
            st->pending_reduce_db = 0;
            st->pending_reduce_reason = RSP_AG_REASON_NONE;
            st->pending_reduce_sat_ppm = 0;
            st->pending_reduce_sat_valid = 0;
            return 0;
        }
        if (can_reduce) {
            int target = rsp_autogain_clamp_ifgr(&st->cfg,
                                                 st->current_ifgr + st->pending_reduce_db);
            if (target != st->current_ifgr) {
                dec->should_update   = 1;
                dec->proposed_ifgr   = target;
                dec->reason          = st->pending_reduce_reason;
                dec->sat_ratio_ppm   = st->pending_reduce_sat_ppm;
                dec->sat_ratio_valid = st->pending_reduce_sat_valid;
                return 1;
            }
        }
        return 0;
    }

    /* Priority 2: Slow recovery strictly forbidden if ANY safety guard is active. */
    if (st->overload_active ||
        has_pending_events_or_acks ||
        st->overflow_degraded ||
        !st->clock_ok ||
        !st->last_window_valid ||
        st->last_sat_ratio_ppm > st->cfg.sat_ratio_low_ppm ||
        st->recovery_quiet_start_ms == 0) {
        return 0;
    }

    if (now_ms >= st->recovery_quiet_start_ms + st->cfg.recovery_quiet_ms) {
        if (st->current_ifgr <= st->cfg.min_ifgr) {
            dec->limit_reached = RSP_AG_LIMIT_MIN;
            return 0;
        }
        can_recover = (st->last_recovery_ms == 0) ||
                      (now_ms >= st->last_recovery_ms + st->cfg.recovery_step_interval_ms);
        if (can_recover && can_reduce) {
            int target = rsp_autogain_clamp_ifgr(&st->cfg,
                                                 st->current_ifgr - st->cfg.recovery_step_db);
            if (target != st->current_ifgr) {
                dec->should_update = 1;
                dec->proposed_ifgr = target;
                dec->reason        = RSP_AG_REASON_SLOW_RECOVERY;
                return 1;
            }
        }
    }

    return 0;
}

static inline void rsp_autogain_commit_update(rsp_autogain_state_t *st,
                                              uint64_t now_ms,
                                              int applied_ifgr,
                                              rsp_autogain_reason_t reason) {
    st->current_ifgr = rsp_autogain_clamp_ifgr(&st->cfg, applied_ifgr);
    st->last_update_attempt_ms = now_ms;
    st->total_updates_ok++;
    if (reason == RSP_AG_REASON_POWER_OVERLOAD || reason == RSP_AG_REASON_REPEATED_SAT) {
        st->last_reduce_ms = now_ms;
        st->last_recovery_ms = now_ms;
        st->pending_reduce_db = 0;
        st->pending_reduce_reason = RSP_AG_REASON_NONE;
        st->pending_reduce_sat_ppm = 0;
        st->pending_reduce_sat_valid = 0;
        st->consecutive_sat_windows = 0;
        st->limit_min_logged = 0;
        if (st->current_ifgr >= st->cfg.max_ifgr) {
            st->limit_max_logged = 0;
        }
    } else if (reason == RSP_AG_REASON_SLOW_RECOVERY) {
        st->last_recovery_ms = now_ms;
        st->limit_max_logged = 0;
        if (st->current_ifgr <= st->cfg.min_ifgr) {
            st->limit_min_logged = 0;
        }
    }
}

static inline void rsp_autogain_record_api_error(rsp_autogain_state_t *st,
                                                 uint64_t now_ms) {
    /* Preserve current_ifgr and pending_reduce_* so the reduction retries after cooldown. */
    st->last_update_attempt_ms = now_ms;
    st->total_api_errors++;
}

static inline void rsp_autogain_format_sat(char *buf, size_t len, int valid, uint32_t ratio_ppm) {
    if (!valid) {
        snprintf(buf, len, "N/A");
    } else {
        snprintf(buf, len, "%.3f%%", (double)ratio_ppm / 10000.0);
    }
}

/*
 * Full periodic step using caller-supplied API ops (shared by dump1090.c and unit tests).
 * Caller MUST hold sdrplay_api_mutex and verify receiver is active.
 */
static inline void rsp_autogain_step(rsp_autogain_state_t *st,
                                     rsp_ag_event_queue_t *evq,
                                     rsp_ag_ack_queue_t *ackq,
                                     rsp_ag_window_acc_t *win_acc,
                                     uint64_t now_ms,
                                     const rsp_autogain_ops_t *ops) {
    char msg[288];
    char sat_buf[32];
    rsp_ag_event_t ev;
    rsp_autogain_decision_t dec;

    if (!st->initialized || !evq || !ackq || !win_acc || !ops) {
        return;
    }

    /* 1) Immediately drain ALL queued PowerOverload events into state + separate ACK retry FIFO.
     *    State transitions happen immediately, independent of ACK API success, and EXACTLY once. */
    while (rsp_ag_eq_pop_item(evq, &ev)) {
        rsp_autogain_on_overload_event(st, ev.is_detected, ev.tuner, ops);
        if (!rsp_ag_ackq_push(ackq, ev.tuner, ev.is_detected)) {
            st->overflow_degraded = 1;
            st->recovery_quiet_start_ms = 0;
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic: ACK queue OVERFLOW (tuner=%d, dropped_acks=%u); entering conservative no-recovery state",
                     ev.tuner, (unsigned)ackq->dropped_acks);
            rsp_autogain_log(ops, msg);
        }
    }

    /* Check if producer event queue overflowed -> conservative no-recovery state. */
    if (__atomic_load_n(&evq->overflow_degraded, __ATOMIC_ACQUIRE)) {
        st->overflow_degraded = 1;
        st->recovery_quiet_start_ms = 0;
        if (!st->overflow_logged) {
            uint32_t dropped = __atomic_load_n(&evq->dropped_events, __ATOMIC_RELAXED);
            st->overflow_logged = 1;
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic: event queue OVERFLOW (dropped=%u); entering conservative no-recovery state",
                     (unsigned)dropped);
            rsp_autogain_log(ops, msg);
        }
    }

    /* 2) Process ACK retry queue. Cooldown applies ONLY after a failure; successes drain fast. */
    while (rsp_ag_ackq_peek(ackq, &ev)) {
        if (!rsp_autogain_can_send_ack(st, now_ms)) {
            break;
        }
        int rc = ops->ack_overload ? ops->ack_overload(ops->ctx, ev.tuner) : -1;
        if (rc == 0) {
            rsp_autogain_record_ack_attempt(st, now_ms, 1);
            rsp_ag_ackq_pop(ackq);
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic: OverloadMsgAck OK (tuner=%d, type=%s)",
                     ev.tuner, ev.is_detected ? "Detected" : "Corrected");
            rsp_autogain_log(ops, msg);
        } else {
            rsp_autogain_record_ack_attempt(st, now_ms, 0);
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic: OverloadMsgAck FAILED rc=%d (tuner=%d, type=%s); kept in ack retry queue",
                     rc, ev.tuner, ev.is_detected ? "Detected" : "Corrected");
            rsp_autogain_log(ops, msg);
            break;
        }
    }

    /* 3) Process per-tuner overflow ACK bitmasks without clearing bits added concurrently. */
    {
        uint32_t ev_mask = __atomic_load_n(&evq->overflow_ack_tuner_mask, __ATOMIC_ACQUIRE);
        uint32_t combined = ev_mask | ackq->overflow_ack_tuner_mask;
        uint32_t bit;
        for (bit = 1U; combined != 0U && bit != 0U; bit <<= 1U) {
            if ((combined & bit) == 0U) continue;
            combined &= ~bit;
            if (!rsp_autogain_can_send_ack(st, now_ms)) break;
            int from_ev = (ev_mask & bit) != 0U;
            int from_aq = (ackq->overflow_ack_tuner_mask & bit) != 0U;
            if (from_ev) {
                __atomic_fetch_and(&evq->overflow_ack_tuner_mask, ~bit, __ATOMIC_ACQ_REL);
            }
            if (from_aq) {
                ackq->overflow_ack_tuner_mask &= ~bit;
            }
            int rc = ops->ack_overload ? ops->ack_overload(ops->ctx, (int)bit) : -1;
            if (rc == 0) {
                rsp_autogain_record_ack_attempt(st, now_ms, 1);
                snprintf(msg, sizeof(msg),
                         "SDRplay auto-dynamic: overflow OverloadMsgAck OK (tuner=%u)", (unsigned)bit);
                rsp_autogain_log(ops, msg);
            } else {
                if (from_ev) {
                    __atomic_fetch_or(&evq->overflow_ack_tuner_mask, bit, __ATOMIC_RELEASE);
                }
                if (from_aq) {
                    ackq->overflow_ack_tuner_mask |= bit;
                }
                rsp_autogain_record_ack_attempt(st, now_ms, 0);
                snprintf(msg, sizeof(msg),
                         "SDRplay auto-dynamic: overflow OverloadMsgAck FAILED rc=%d (tuner=%u); will retry",
                         rc, (unsigned)bit);
                rsp_autogain_log(ops, msg);
                break;
            }
        }
    }

    /* Drain any events pushed while ACKs were executing before evaluating gain action. */
    while (rsp_ag_eq_pop_item(evq, &ev)) {
        rsp_autogain_on_overload_event(st, ev.is_detected, ev.tuner, ops);
        if (!rsp_ag_ackq_push(ackq, ev.tuner, ev.is_detected)) {
            st->overflow_degraded = 1;
            st->recovery_quiet_start_ms = 0;
        }
    }

    /* 4) Always close elapsed measurement windows when monotonic clock is valid. */
    if (st->clock_ok) {
        rsp_autogain_close_window(st, now_ms, win_acc);
    }

    /* 5) Compute whether ANY event or ACK is still pending (strictly forbids recovery). */
    int has_pending = !rsp_ag_eq_empty(evq) ||
                      !rsp_ag_ackq_empty(ackq) ||
                      (__atomic_load_n(&evq->overflow_ack_tuner_mask, __ATOMIC_ACQUIRE) != 0U);

    if (!rsp_autogain_next_action(st, now_ms, has_pending, &dec)) {
        if (dec.limit_reached == RSP_AG_LIMIT_MAX && !st->limit_max_logged) {
            st->limit_max_logged = 1;
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic: IFGR limit reached (%d dB max, LNAstate=%d fixed)",
                     st->cfg.max_ifgr, st->fixed_lna_state);
            rsp_autogain_log(ops, msg);
        } else if (dec.limit_reached == RSP_AG_LIMIT_MIN && !st->limit_min_logged) {
            st->limit_min_logged = 1;
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic: IFGR limit reached (%d dB min, LNAstate=%d fixed)",
                     st->cfg.min_ifgr, st->fixed_lna_state);
            rsp_autogain_log(ops, msg);
        }
        return;
    }

    if (dec.should_update && ops->set_ifgr) {
        int old_ifgr = st->current_ifgr;
        int rc = ops->set_ifgr(ops->ctx, dec.proposed_ifgr);
        rsp_autogain_format_sat(sat_buf, sizeof(sat_buf), dec.sat_ratio_valid, dec.sat_ratio_ppm);
        if (rc == 0) {
            rsp_autogain_commit_update(st, now_ms, dec.proposed_ifgr, dec.reason);
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic IFGR: %d -> %d dB (reason=%s, LNAstate=%d fixed, sat=%s, consec_sat=%u, overload_events=%llu)",
                     old_ifgr, st->current_ifgr,
                     rsp_autogain_reason_name(dec.reason),
                     st->fixed_lna_state,
                     sat_buf,
                     (unsigned)dec.consecutive_sat_windows,
                     (unsigned long long)st->total_overload_events);
            rsp_autogain_log(ops, msg);
        } else {
            rsp_autogain_record_api_error(st, now_ms);
            snprintf(msg, sizeof(msg),
                     "SDRplay auto-dynamic IFGR update FAILED rc=%d [kept=%d dB, wanted=%d dB, reason=%s, sat=%s, pending=+%d dB]; will retry",
                     rc, old_ifgr, dec.proposed_ifgr,
                     rsp_autogain_reason_name(dec.reason),
                     sat_buf,
                     st->pending_reduce_db);
            rsp_autogain_log(ops, msg);
        }
    }
}

#endif /* SDRPLAY_AUTOGAIN_H */

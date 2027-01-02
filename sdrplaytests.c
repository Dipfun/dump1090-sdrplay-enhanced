// Part of dump1090, a Mode S message decoder for SDR devices.
//
// sdrplaytests.c: Unit tests for SDRplay configuration and auto-gain helpers.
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

#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

#ifdef SDRPLAY

#include "sdrplay_config.h"
#include "sdrplay_autogain.h"

static void test_defaults_match_original(void) {
    sdrplay_config_input_t in;
    sdrplay_config_resolved_t out;

    /* RSP1B ZIF + oversample=1 -> effective original adsbMode=0 (DECIMATION) */
    memset(&in, 0, sizeof(in));
    in.ifMode = 0; in.bwMode = 1; in.oversample = 1; in.adsbMode = 1; in.fsHz = 8000000.0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 0 && out.bwMode == 1 && out.adsbMode == 0);
    assert(out.decimationEnable == 0);

    /* RSP1B ZIF + oversample=0 -> effective original adsbMode=1 + decimation=4 */
    in.oversample = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 0 && out.bwMode == 1 && out.adsbMode == 1);
    assert(out.decimationEnable == 1 && out.decimationFactor == 4);

    /* RSP1B LIF + oversample=1 (default omitted) -> effective original adsbMode=1 */
    in.ifMode = 1; in.oversample = 1;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 1 && out.adsbMode == 1 && out.decimationEnable == 0);

    /* RSPduo Master LIF + oversample=1 -> adsbMode=2 */
    memset(&in, 0, sizeof(in));
    in.isRspDuo = 1; in.isRspDuoMasterOrSlave = 1; in.oversample = 1; in.fsHz = 8000000.0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 1 && out.bwMode == 1 && out.adsbMode == 2);

    /* RSPduo Master LIF + oversample=0 -> adsbMode=0 */
    in.oversample = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 1 && out.bwMode == 1 && out.adsbMode == 0);

    /* RSPduo Slave LIF + oversample=1 -> adsbMode=2 */
    in.isRspDuoSlave = 1; in.oversample = 1;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 1 && out.bwMode == 1 && out.adsbMode == 2);

    /* RSPduo Slave LIF + oversample=0 -> adsbMode=0 */
    in.oversample = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 1 && out.bwMode == 1 && out.adsbMode == 0);

    /* RSPduo Single Tuner (ZIF) + oversample=1 -> effective original adsbMode=0 */
    memset(&in, 0, sizeof(in));
    in.isRspDuo = 1; in.oversample = 1; in.fsHz = 8000000.0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 0 && out.bwMode == 1 && out.adsbMode == 0);

    /* RSPduo Single Tuner (ZIF) + oversample=0 -> adsbMode=1 + decimation=4 */
    in.oversample = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0);
    assert(out.ifMode == 0 && out.bwMode == 1 && out.adsbMode == 1);
    assert(out.decimationEnable == 1 && out.decimationFactor == 4);

    printf("PASS [sdrplay_defaults_match_original]\n");
}

static void test_explicit_modes_and_compatibility(void) {
    sdrplay_config_input_t in;
    sdrplay_config_resolved_t out;

    /* ZIF + oversample=1: explicit 0 and 1 OK; 2 and 3 rejected */
    memset(&in, 0, sizeof(in));
    in.ifMode = 0; in.bwMode = 1; in.oversample = 1; in.adsbModeExplicit = 1; in.fsHz = 8000000.0;
    in.adsbMode = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.adsbMode == 0);
    in.adsbMode = 1;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.adsbMode == 1);
    in.adsbMode = 2;
    assert(sdrplay_resolve_config(&in, &out) != 0);
    assert(strstr(out.error, "LIF") != NULL);
    in.adsbMode = 3;
    assert(sdrplay_resolve_config(&in, &out) != 0);
    assert(strstr(out.error, "LIF") != NULL);

    /* LIF + oversample=1: explicit 0, 2, 3 OK; 1 rejected */
    in.ifMode = 1;
    in.adsbMode = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.adsbMode == 0);
    in.adsbMode = 1;
    assert(sdrplay_resolve_config(&in, &out) != 0);
    assert(strstr(out.error, "ZIF") != NULL);
    in.adsbMode = 2;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.adsbMode == 2);
    in.adsbMode = 3;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.adsbMode == 3);

    /* LIF + oversample=0 (2 MHz): explicit 2/3 rejected; 0 OK */
    in.oversample = 0;
    in.adsbMode = 2;
    assert(sdrplay_resolve_config(&in, &out) != 0);
    assert(strstr(out.error, "8 MHz") != NULL);
    in.adsbMode = 0;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.adsbMode == 0);

    /* RSPduo Slave: explicit mode 3 honored at 8 MHz; non-8 MHz rejected */
    memset(&in, 0, sizeof(in));
    in.isRspDuo = 1; in.isRspDuoMasterOrSlave = 1; in.isRspDuoSlave = 1;
    in.oversample = 1; in.adsbModeExplicit = 1; in.adsbMode = 3; in.fsHz = 8000000.0;
    assert(sdrplay_resolve_config(&in, &out) == 0 && out.ifMode == 1 && out.adsbMode == 3);
    in.fsHz = 6000000.0;
    assert(sdrplay_resolve_config(&in, &out) != 0);
    assert(strstr(out.error, "8000000") != NULL);

    /* Out-of-range explicit values rejected */
    memset(&in, 0, sizeof(in));
    in.fsHz = 8000000.0; in.adsbModeExplicit = 1; in.adsbMode = 4;
    assert(sdrplay_resolve_config(&in, &out) != 0);
    in.adsbMode = -1;
    assert(sdrplay_resolve_config(&in, &out) != 0);

    printf("PASS [sdrplay_explicit_modes_and_compatibility]\n");
}

static void test_log_format_null_devparams(void) {
    char buf[256];
    sdrplay_api_DeviceT dev;
    sdrplay_api_DeviceParamsT dp;
    sdrplay_api_DevParamsT devParams;
    sdrplay_api_RxChannelParamsT ch;

    memset(&dev, 0, sizeof(dev));
    memset(&dp, 0, sizeof(dp));
    memset(&devParams, 0, sizeof(devParams));
    memset(&ch, 0, sizeof(ch));

    /* Case 1: RSPduo Slave with devParams == NULL */
    dev.hwVer = SDRPLAY_RSPduo_ID;
    dev.rspDuoMode = sdrplay_api_RspDuoMode_Slave;
    dev.rspDuoSampleFreq = 8000000.0;
    dp.devParams = NULL;
    ch.tunerParams.ifType = sdrplay_api_IF_2_048;
    ch.tunerParams.bwType = sdrplay_api_BW_5_000;
    ch.ctrlParams.adsbMode = sdrplay_api_ADSB_NO_DECIMATION_BANDPASS_2MHZ;
    ch.tunerParams.gain.LNAstate = 0;
    ch.tunerParams.gain.gRdB = 30;
    ch.rspDuoTunerParams.rfNotchEnable = 1;
    ch.rspDuoTunerParams.rfDabNotchEnable = 0;

    assert(sdrplay_format_config_log(buf, sizeof(buf), &dev, &dp, &ch, 0, RSP_GAIN_MODE_AUTO) > 0);
    assert(strstr(buf, "fsHz=8000000(rspDuoSlave)") != NULL);
    assert(strstr(buf, "adsbMode=2 (ADSB_NO_DECIMATION_BANDPASS_2MHZ, default)") != NULL);
    assert(strstr(buf, "gainMode=auto") != NULL);
    assert(strstr(buf, "rfNotch=on dabNotch=off") != NULL);

    /* Case 2: Defensive RSP1B with devParams == NULL */
#ifdef SDRPLAY_RSP1B_ID
    dev.hwVer = SDRPLAY_RSP1B_ID;
#else
    dev.hwVer = SDRPLAY_RSP1A_ID;
#endif
    dev.rspDuoMode = sdrplay_api_RspDuoMode_Unknown;
    dev.rspDuoSampleFreq = 0.0;
    assert(sdrplay_format_config_log(buf, sizeof(buf), &dev, &dp, &ch, 1, RSP_GAIN_MODE_MANUAL) > 0);
    assert(strstr(buf, "rfNotch=n/a dabNotch=n/a") != NULL);
    assert(strstr(buf, "gainMode=manual") != NULL);
    assert(strstr(buf, "explicit") != NULL);

    /* Case 3: Normal RSP1B with devParams populated */
    devParams.fsFreq.fsHz = 8000000.0;
    devParams.rsp1aParams.rfNotchEnable = 1;
    devParams.rsp1aParams.rfDabNotchEnable = 1;
    dp.devParams = &devParams;
    ch.tunerParams.ifType = sdrplay_api_IF_Zero;
    ch.ctrlParams.adsbMode = sdrplay_api_ADSB_NO_DECIMATION_LOWPASS;
    assert(sdrplay_format_config_log(buf, sizeof(buf), &dev, &dp, &ch, 1, RSP_GAIN_MODE_MANUAL) > 0);
    assert(strstr(buf, "fsHz=8000000(devParams)") != NULL);
    assert(strstr(buf, "adsbMode=1 (ADSB_NO_DECIMATION_LOWPASS, explicit)") != NULL);
    assert(strstr(buf, "gainMode=manual") != NULL);
    assert(strstr(buf, "rfNotch=on dabNotch=on") != NULL);

    printf("PASS [sdrplay_log_format_null_devparams]\n");
}

static void test_gain_controls_and_bounds(void) {
    sdrplay_gain_input_t in;
    sdrplay_gain_resolved_t out;
#ifdef SDRPLAY_RSP1B_ID
    unsigned char rsp1b = SDRPLAY_RSP1B_ID;
#else
    unsigned char rsp1b = SDRPLAY_RSP1A_ID;
#endif

    /* Default (no flags): legacy auto mode, LNAstate=0, IFGR=20, callback enabled */
    memset(&in, 0, sizeof(in));
    in.hwVer = rsp1b;
    in.ifgr = 20;
    assert(sdrplay_resolve_gain(&in, &out) == 0);
    assert(out.gainMode == RSP_GAIN_MODE_AUTO);
    assert(out.callbackAdjustEnabled == 1);
    assert(out.lnaState == 0 && out.ifgr == 20);
    assert(out.maxLnaState == 8);

    /* Explicit LNAstate / IFGR without --rsp-gain-mode -> manual (locked) */
    memset(&in, 0, sizeof(in));
    in.hwVer = rsp1b;
    in.lnaState = 3; in.lnaStateExplicit = 1;
    in.ifgr = 35; in.ifgrExplicit = 1;
    assert(sdrplay_resolve_gain(&in, &out) == 0);
    assert(out.gainMode == RSP_GAIN_MODE_MANUAL);
    assert(out.callbackAdjustEnabled == 0);
    assert(out.lnaState == 3 && out.ifgr == 35);

    /* Explicit --rsp-gain-mode auto overrides default-to-manual */
    in.gainMode = RSP_GAIN_MODE_AUTO; in.gainModeExplicit = 1;
    assert(sdrplay_resolve_gain(&in, &out) == 0);
    assert(out.gainMode == RSP_GAIN_MODE_AUTO);
    assert(out.callbackAdjustEnabled == 1);

    /* Explicit --rsp-gain-mode manual without LNA/IFGR locks defaults */
    memset(&in, 0, sizeof(in));
    in.hwVer = rsp1b; in.ifgr = 20;
    in.gainMode = RSP_GAIN_MODE_MANUAL; in.gainModeExplicit = 1;
    assert(sdrplay_resolve_gain(&in, &out) == 0);
    assert(out.gainMode == RSP_GAIN_MODE_MANUAL);
    assert(out.callbackAdjustEnabled == 0);

    /* IFGR bounds: 20 and 59 OK; 19 and 60 rejected */
    memset(&in, 0, sizeof(in));
    in.hwVer = rsp1b; in.ifgrExplicit = 1;
    in.ifgr = 20; assert(sdrplay_resolve_gain(&in, &out) == 0 && out.ifgr == 20);
    in.ifgr = 59; assert(sdrplay_resolve_gain(&in, &out) == 0 && out.ifgr == 59);
    in.ifgr = 19; assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.ifgr = 60; assert(sdrplay_resolve_gain(&in, &out) != 0);

    /* Model-aware LNAstate bounds at 1090 MHz (SDRplay API 3.15, pages 38-39) */
    memset(&in, 0, sizeof(in));
    in.lnaStateExplicit = 1;
    in.hwVer = SDRPLAY_RSP1_ID;   in.lnaState = 3;  assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = SDRPLAY_RSP1_ID;   in.lnaState = 4;  assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.hwVer = SDRPLAY_RSP1A_ID;  in.lnaState = 8;  assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = SDRPLAY_RSP1A_ID;  in.lnaState = 9;  assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.hwVer = rsp1b;             in.lnaState = 8;  assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = rsp1b;             in.lnaState = 9;  assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.hwVer = SDRPLAY_RSPduo_ID; in.lnaState = 8;  assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = SDRPLAY_RSPduo_ID; in.lnaState = 9;  assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.hwVer = SDRPLAY_RSP2_ID;   in.lnaState = 5;  assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = SDRPLAY_RSP2_ID;   in.lnaState = 6;  assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.hwVer = SDRPLAY_RSPdx_ID;  in.lnaState = 18; assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = SDRPLAY_RSPdx_ID;  in.lnaState = 19; assert(sdrplay_resolve_gain(&in, &out) != 0);
#ifdef SDRPLAY_RSPdxR2_ID
    in.hwVer = SDRPLAY_RSPdxR2_ID; in.lnaState = 18; assert(sdrplay_resolve_gain(&in, &out) == 0);
    in.hwVer = SDRPLAY_RSPdxR2_ID; in.lnaState = 19; assert(sdrplay_resolve_gain(&in, &out) != 0);
#endif
    in.hwVer = rsp1b;             in.lnaState = -1; assert(sdrplay_resolve_gain(&in, &out) != 0);
    in.hwVer = 0x42;              in.lnaState = 0;  assert(sdrplay_resolve_gain(&in, &out) != 0);
    assert(strstr(out.error, "unsupported") != NULL);

    /* Unknown hwVer without explicit LNAstate still preserves legacy auto mode */
    memset(&in, 0, sizeof(in));
    in.hwVer = 0x42; in.ifgr = 20;
    assert(sdrplay_resolve_gain(&in, &out) == 0);
    assert(out.gainMode == RSP_GAIN_MODE_AUTO && out.lnaState == 0);

    printf("PASS [sdrplay_gain_controls_and_bounds]\n");
}

typedef struct {
    rsp_ag_event_queue_t *evq;
    int ack_fail_remaining;
    int ifgr_fail_remaining;
    int ack_calls;
    int ack_tuners[16];
    int ifgr_calls;
    int last_ifgr;
    int inject_during_ack;
    int inject_tuner;
    int inject_is_detected;
    int log_count;
    char logs[256][256];
} sim_ag_api_t;

static int sim_ack_cb(void *ctx, int tuner) {
    sim_ag_api_t *sim = (sim_ag_api_t *)ctx;
    if (sim->ack_calls < 16) {
        sim->ack_tuners[sim->ack_calls] = tuner;
    }
    sim->ack_calls++;
    /* Simulate a new PowerOverload event arriving while the ACK API call is in flight. */
    if (sim->inject_during_ack && sim->evq) {
        sim->inject_during_ack = 0;
        rsp_ag_eq_push(sim->evq, sim->inject_tuner, sim->inject_is_detected);
    }
    if (sim->ack_fail_remaining > 0) {
        sim->ack_fail_remaining--;
        return -1;
    }
    return 0;
}

static int sim_set_ifgr_cb(void *ctx, int new_ifgr) {
    sim_ag_api_t *sim = (sim_ag_api_t *)ctx;
    sim->ifgr_calls++;
    if (sim->ifgr_fail_remaining > 0) {
        sim->ifgr_fail_remaining--;
        return -2;
    }
    sim->last_ifgr = new_ifgr;
    return 0;
}

static void sim_log_cb(void *ctx, const char *msg) {
    sim_ag_api_t *sim = (sim_ag_api_t *)ctx;
    if (sim->log_count < 256) {
        snprintf(sim->logs[sim->log_count], sizeof(sim->logs[0]), "%s", msg);
    }
    sim->log_count++;
}

static int sim_has_log(const sim_ag_api_t *sim, const char *needle) {
    int i;
    for (i = 0; i < sim->log_count && i < 256; i++) {
        if (strstr(sim->logs[i], needle) != NULL) return 1;
    }
    return 0;
}

static void test_autogain_dynamic(void) {
    rsp_autogain_state_t st;
    rsp_ag_event_queue_t evq;
    rsp_ag_window_acc_t acc;
    sim_ag_api_t sim;
    rsp_autogain_ops_t ops;
    sdrplay_gain_input_t gin;
    sdrplay_gain_resolved_t gout;
    uint32_t tot = 0, sat = 0;
    uint64_t t1, t2;

    /* 0) Monotonic clock helper is usable and non-decreasing */
    t1 = rsp_monotonic_ms();
    t2 = rsp_monotonic_ms();
    assert(t2 >= t1);

    /* 0b) Mode resolution: manual & auto-dynamic keep callback disabled; auto keeps legacy */
    memset(&gin, 0, sizeof(gin));
    gin.hwVer = SDRPLAY_RSP1B_ID;
    gin.ifgr = 35; gin.ifgrExplicit = 1;
    gin.lnaState = 2; gin.lnaStateExplicit = 1;
    gin.gainMode = RSP_GAIN_MODE_AUTO_DYNAMIC; gin.gainModeExplicit = 1;
    assert(sdrplay_resolve_gain(&gin, &gout) == 0);
    assert(gout.gainMode == RSP_GAIN_MODE_AUTO_DYNAMIC);
    assert(gout.callbackAdjustEnabled == 0);
    assert(gout.lnaState == 2 && gout.ifgr == 35);

    gin.gainMode = RSP_GAIN_MODE_MANUAL;
    assert(sdrplay_resolve_gain(&gin, &gout) == 0);
    assert(gout.gainMode == RSP_GAIN_MODE_MANUAL);
    assert(gout.callbackAdjustEnabled == 0);

    /* 0c) Packed 64-bit window accumulator preserves exact pair atomically */
    rsp_ag_win_init(&acc);
    rsp_ag_win_add(&acc, 1000000U, 2500U);
    rsp_ag_win_add(&acc, 500000U, 1500U);
    rsp_ag_win_drain(&acc, &tot, &sat);
    assert(tot == 1500000U && sat == 4000U);
    rsp_ag_win_drain(&acc, &tot, &sat);
    assert(tot == 0U && sat == 0U);

    /* 1) Immediate state transition decoupled from ACK; ACK failure retries without
     *    applying transition twice; successful ACKs drain immediately without cooldown. */
    rsp_ag_ack_queue_t ackq;
    memset(&sim, 0, sizeof(sim));
    sim.evq = &evq;
    sim.last_ifgr = 35;
    sim.ack_fail_remaining = 1;     /* first ACK fails, must stay in ackq */
    sim.inject_during_ack = 1;      /* while ACK #1 runs, a Detected(tuner=2) arrives */
    sim.inject_tuner = 2;
    sim.inject_is_detected = 1;
    ops.ack_overload = sim_ack_cb;
    ops.set_ifgr = sim_set_ifgr_cb;
    ops.log_msg = sim_log_cb;
    ops.ctx = &sim;

    rsp_ag_eq_init(&evq);
    rsp_ag_ackq_init(&ackq);
    rsp_ag_win_init(&acc);
    rsp_autogain_init(&st, NULL, 35, 2, 1000);
    assert(rsp_ag_eq_push(&evq, 1, 1) == 1); /* Detected on tuner 1 */

    rsp_autogain_step(&st, &evq, &ackq, &acc, 1100, &ops);
    assert(sim.ack_calls == 1 && sim.ack_tuners[0] == 1);
    assert(st.total_acks_failed == 1 && st.total_acks_ok == 0);
    /* State transition applied IMMEDIATELY even though ACK failed! */
    assert(st.overload_active == 1);
    assert(st.current_ifgr == 38 && sim.last_ifgr == 38);
    assert(st.total_overload_events == 2); /* tuner 1 + tuner 2 injected during ACK */
    assert(evq.head == evq.tail);          /* evq fully drained */
    assert(ackq.head - ackq.tail == 2);    /* both ACKs waiting in ackq */
    assert(sim_has_log(&sim, "sat=N/A"));  /* absent measurement never logged as 0.000% */

    /* Before ACK cooldown (1100 + 250 = 1350), ACK is not retried */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 1200, &ops);
    assert(sim.ack_calls == 1);

    /* At 1400: ACK #1 (tuner 1) succeeds -> NO cooldown after success, so ACK #2 (tuner 2)
     * drains immediately in the SAME step! Neither transition is applied a second time. */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 1400, &ops);
    assert(sim.ack_calls == 3 && sim.ack_tuners[1] == 1 && sim.ack_tuners[2] == 2);
    assert(st.total_acks_ok == 2 && rsp_ag_ackq_empty(&ackq));
    assert(st.total_overload_events == 2);

    /* 2) Persistent overload schedules progressive +3 dB reductions every 1000 ms,
     *    and retries automatically on API failure until success. */
    sim.ifgr_fail_remaining = 1;
    rsp_autogain_step(&st, &evq, &ackq, &acc, 2200, &ops); /* fails at 2200 (kept 38, pending=+3) */
    assert(st.current_ifgr == 38 && st.pending_reduce_db == 3 && st.total_api_errors == 2);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 3300, &ops); /* retry succeeds: 38 -> 41 */
    assert(st.current_ifgr == 41 && sim.last_ifgr == 41 && st.pending_reduce_db == 0);
    /* Still overload_active -> progressive reduction: 41 -> 44 at 4400 */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 4400, &ops);
    assert(st.current_ifgr == 44 && sim.last_ifgr == 44 && st.fixed_lna_state == 2);

    /* 3) Prolonged overload + ACK failure when recovery would otherwise be allowed:
     *    recovery is STRICTLY forbidden while ACK is pending! */
    assert(rsp_ag_eq_push(&evq, 1, 0) == 1); /* Corrected at 34000 */
    sim.ack_fail_remaining = 1;
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 34000, &ops);
    assert(st.overload_active == 0 && st.current_ifgr == 44);
    assert(st.recovery_quiet_start_ms == 34000);
    assert(!rsp_ag_ackq_empty(&ackq)); /* Corrected ACK failed and stays pending */

    /* Even 30 s later (64000 >= 34000 + 20000) if ACK still fails, recovery MUST be forbidden! */
    sim.ack_fail_remaining = 1;
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 64000, &ops);
    assert(!rsp_ag_ackq_empty(&ackq));
    assert(st.current_ifgr == 44); /* strictly forbidden! */

    /* Once ACK succeeds at 65000, recovery proceeds (44 -> 43) */
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 65000, &ops);
    assert(rsp_ag_ackq_empty(&ackq));
    assert(st.current_ifgr == 43 && sim.last_ifgr == 43);

    /* 4) Absent window and clock failure strictly forbid recovery */
    uint64_t absent_before = st.windows_absent;
    rsp_ag_win_add(&acc, 5000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 90000, &ops);
    assert(st.windows_absent == absent_before + 1 && st.last_window_valid == 0);
    assert(st.recovery_quiet_start_ms == 0 && st.current_ifgr == 43);

    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 91000, &ops);
    assert(st.recovery_quiet_start_ms == 91000);
    st.clock_ok = 0; /* simulated CLOCK_MONOTONIC failure */
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 130000, &ops);
    assert(st.current_ifgr == 43); /* forbidden when clock failed */
    st.clock_ok = 1;

    /* 5) Two truly consecutive saturated windows; dead-band breaks streak;
     *    window still closes even when a PowerOverload event fires on the same tick. */
    memset(&sim, 0, sizeof(sim));
    sim.evq = &evq;
    sim.last_ifgr = 35;
    rsp_ag_eq_init(&evq);
    rsp_ag_ackq_init(&ackq);
    rsp_ag_win_init(&acc);
    rsp_autogain_init(&st, NULL, 35, 3, 1000);

    rsp_ag_win_add(&acc, 4000000U, 8000U); /* 0.20%: sat #1 */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 1500, &ops);
    assert(st.consecutive_sat_windows == 1 && st.current_ifgr == 35);

    rsp_ag_win_add(&acc, 4000000U, 800U); /* 0.02%: dead-band breaks consecutive streak */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 2000, &ops);
    assert(st.consecutive_sat_windows == 0 && st.current_ifgr == 35);

    rsp_ag_win_add(&acc, 4000000U, 8000U); /* sat #1 */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 2500, &ops);
    assert(st.consecutive_sat_windows == 1);
    rsp_ag_win_add(&acc, 4000000U, 8000U); /* sat #2 consecutive -> +2 dB (35 -> 37) */
    rsp_autogain_step(&st, &evq, &ackq, &acc, 3000, &ops);
    assert(st.current_ifgr == 37 && sim.last_ifgr == 37 && st.fixed_lna_state == 3);

    /* Window closes even when PowerOverload event fires on same tick */
    rsp_ag_win_add(&acc, 4000000U, 8000U);
    assert(rsp_ag_eq_push(&evq, 1, 1) == 1);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 3500, &ops);
    assert(st.last_window_ms == 3500 && st.consecutive_sat_windows == 1);
    rsp_ag_win_drain(&acc, &tot, &sat);
    assert(tot == 0U && sat == 0U);

    /* 6) Strict clamping at 59 dB and 20 dB + limit logs */
    memset(&sim, 0, sizeof(sim));
    sim.evq = &evq;
    sim.last_ifgr = 58;
    rsp_ag_eq_init(&evq);
    rsp_ag_ackq_init(&ackq);
    rsp_ag_win_init(&acc);
    rsp_autogain_init(&st, NULL, 58, 4, 1000);
    assert(rsp_ag_eq_push(&evq, 1, 1) == 1);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 2000, &ops);
    assert(st.current_ifgr == 59 && sim.last_ifgr == 59 && st.fixed_lna_state == 4);
    assert(rsp_ag_eq_push(&evq, 1, 1) == 1);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 3500, &ops);
    assert(st.current_ifgr == 59 && sim_has_log(&sim, "59 dB max"));

    memset(&sim, 0, sizeof(sim));
    sim.evq = &evq;
    sim.last_ifgr = 20;
    rsp_ag_eq_init(&evq);
    rsp_ag_ackq_init(&ackq);
    rsp_ag_win_init(&acc);
    rsp_autogain_init(&st, NULL, 20, 4, 1000);
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 2000, &ops);
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 25000, &ops);
    assert(st.current_ifgr == 20 && sim_has_log(&sim, "20 dB min"));

    /* 7) Queue overflow during ACK enters conservative no-recovery state and
     *    preserves per-tuner overflow ACK bit added concurrently. */
    memset(&sim, 0, sizeof(sim));
    sim.evq = &evq;
    sim.last_ifgr = 40;
    rsp_ag_eq_init(&evq);
    rsp_ag_ackq_init(&ackq);
    rsp_ag_win_init(&acc);
    rsp_autogain_init(&st, NULL, 40, 2, 1000);
    for (int i = 0; i < (int)RSP_AG_EVENT_QUEUE_CAP; i++) {
        assert(rsp_ag_eq_push(&evq, 1, 0) == 1);
    }
    assert(rsp_ag_eq_push(&evq, 2, 1) == 0);
    assert(evq.dropped_events == 1 && evq.overflow_degraded == 1);
    assert((evq.overflow_ack_tuner_mask & 2U) != 0U);

    /* Step drains events, ACKs overflow tuner 2, enters overflow_degraded */
    sim.inject_during_ack = 1;
    sim.inject_tuner = 1;
    sim.inject_is_detected = 1;
    rsp_autogain_step(&st, &evq, &ackq, &acc, 2000, &ops);
    assert(st.overflow_degraded == 1 && sim_has_log(&sim, "OVERFLOW"));
    /* The Detected event injected during ACK was NOT lost -> IFGR reduced 40 -> 43 */
    assert(st.current_ifgr == 43 && sim.last_ifgr == 43);

    /* Now clear overload explicitly; even after 60 s of clean windows,
     * recovery MUST remain strictly forbidden in overflow_degraded. */
    assert(rsp_ag_eq_push(&evq, 1, 0) == 1);
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 3000, &ops);
    assert(st.overload_active == 0 && st.overflow_degraded == 1);
    rsp_ag_win_add(&acc, 4000000U, 0U);
    rsp_autogain_step(&st, &evq, &ackq, &acc, 65000, &ops);
    assert(st.current_ifgr == 43);

    printf("PASS [sdrplay_autogain_dynamic]\n");
}

typedef struct {
    pthread_mutex_t mu;
    volatile int active;
    volatile int freed;
    volatile int stop;
    volatile int api_calls_after_free;
    rsp_autogain_state_t st;
    rsp_ag_event_queue_t evq;
    rsp_ag_ack_queue_t ackq;
    rsp_ag_window_acc_t acc;
} teardown_ctx_t;

static int td_ack_cb(void *ctx, int tuner) {
    teardown_ctx_t *td = (teardown_ctx_t *)ctx;
    (void)tuner;
    if (td->freed) td->api_calls_after_free++;
    return 0;
}

static int td_set_ifgr_cb(void *ctx, int new_ifgr) {
    teardown_ctx_t *td = (teardown_ctx_t *)ctx;
    (void)new_ifgr;
    if (td->freed) td->api_calls_after_free++;
    return 0;
}

static void *td_worker(void *arg) {
    teardown_ctx_t *td = (teardown_ctx_t *)arg;
    rsp_autogain_ops_t ops;
    ops.ack_overload = td_ack_cb;
    ops.set_ifgr = td_set_ifgr_cb;
    ops.log_msg = NULL;
    ops.ctx = td;
    while (!__atomic_load_n(&td->stop, __ATOMIC_ACQUIRE)) {
        if (__atomic_load_n(&td->active, __ATOMIC_ACQUIRE)) {
            pthread_mutex_lock(&td->mu);
            if (__atomic_load_n(&td->active, __ATOMIC_ACQUIRE) && td->st.initialized) {
                rsp_ag_eq_push(&td->evq, 1, 1);
                rsp_autogain_step(&td->st, &td->evq, &td->ackq, &td->acc, 2000, &ops);
            }
            pthread_mutex_unlock(&td->mu);
        }
    }
    return NULL;
}

static void test_concurrent_teardown(void) {
    teardown_ctx_t td;
    pthread_t th;

    memset(&td, 0, sizeof(td));
    pthread_mutex_init(&td.mu, NULL);
    rsp_ag_eq_init(&td.evq);
    rsp_ag_ackq_init(&td.ackq);
    rsp_ag_win_init(&td.acc);
    rsp_autogain_init(&td.st, NULL, 35, 2, 1000);
    __atomic_store_n(&td.active, 1, __ATOMIC_RELEASE);

    assert(pthread_create(&th, NULL, td_worker, &td) == 0);
    for (int i = 0; i < 50; i++) {
        rsp_ag_eq_push(&td.evq, 1, (i & 1) ? 0 : 1);
    }

    /* Synchronized teardown matching dump1090.c reader thread */
    pthread_mutex_lock(&td.mu);
    __atomic_store_n(&td.active, 0, __ATOMIC_RELEASE);
    td.st.initialized = 0;
    td.freed = 1;
    pthread_mutex_unlock(&td.mu);

    __atomic_store_n(&td.stop, 1, __ATOMIC_RELEASE);
    pthread_join(th, NULL);
    pthread_mutex_destroy(&td.mu);

    assert(td.api_calls_after_free == 0);
    printf("PASS [sdrplay_concurrent_teardown]\n");
}

int main(void) {
    test_defaults_match_original();
    test_explicit_modes_and_compatibility();
    test_log_format_null_devparams();
    test_gain_controls_and_bounds();
    test_autogain_dynamic();
    test_concurrent_teardown();
    return 0;
}

#else

int main(void) {
    printf("SKIP [sdrplaytests]: SDRPLAY=0\n");
    return 0;
}

#endif

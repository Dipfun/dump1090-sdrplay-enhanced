// Part of dump1090, a Mode S message decoder for SDR devices.
//
// sdrplay_config.h: SDRplay configuration resolution and validation.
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

#ifndef SDRPLAY_CONFIG_H
#define SDRPLAY_CONFIG_H

#ifdef SDRPLAY

#include <stdio.h>
#include <stddef.h>
#include <sdrplay_api.h>

typedef struct {
    int ifMode;
    int bwMode;
    int oversample;
    int adsbMode;
    int adsbModeExplicit;
    int isRspDuo;
    int isRspDuoMasterOrSlave;
    int isRspDuoSlave;
    double fsHz;
} sdrplay_config_input_t;

typedef struct {
    int ifMode;
    int bwMode;
    int adsbMode;
    int decimationEnable;
    unsigned int decimationFactor;
    double fsHz;
    char error[192];
} sdrplay_config_resolved_t;

static inline const char *sdrplay_if_name(sdrplay_api_If_kHzT ifType) {
    switch (ifType) {
        case sdrplay_api_IF_Zero:  return "ZIF (0 kHz)";
        case sdrplay_api_IF_2_048: return "LIF (2.048 MHz)";
        default:                   return "other";
    }
}

static inline const char *sdrplay_bw_name(sdrplay_api_Bw_MHzT bwType) {
    switch (bwType) {
        case sdrplay_api_BW_1_536: return "1.536 MHz";
        case sdrplay_api_BW_5_000: return "5.000 MHz";
        default:                   return "other";
    }
}

static inline const char *sdrplay_adsb_mode_name(int adsbMode) {
    switch (adsbMode) {
        case sdrplay_api_ADSB_DECIMATION:                  return "ADSB_DECIMATION";
        case sdrplay_api_ADSB_NO_DECIMATION_LOWPASS:       return "ADSB_NO_DECIMATION_LOWPASS";
        case sdrplay_api_ADSB_NO_DECIMATION_BANDPASS_2MHZ: return "ADSB_NO_DECIMATION_BANDPASS_2MHZ";
        case sdrplay_api_ADSB_NO_DECIMATION_BANDPASS_3MHZ: return "ADSB_NO_DECIMATION_BANDPASS_3MHZ";
        default:                                           return "unknown";
    }
}

static inline int sdrplay_resolve_config(const sdrplay_config_input_t *in,
                                         sdrplay_config_resolved_t *out) {
    out->error[0] = '\0';
    out->decimationEnable = 0;
    out->decimationFactor = 0;
    out->fsHz = in->fsHz;

    if (in->isRspDuo) {
        if (in->isRspDuoMasterOrSlave) {
            out->ifMode = 1;
            out->bwMode = 1;
        } else {
            out->ifMode = 0;
            out->bwMode = 1;
        }
    } else {
        out->ifMode = in->ifMode;
        out->bwMode = in->bwMode;
    }

    if (out->fsHz != 8000000.0) {
        snprintf(out->error, sizeof(out->error),
                 "unsupported sample rate %.0f Hz (expected 8000000 Hz)", out->fsHz);
        return -1;
    }

    if (!in->adsbModeExplicit) {
        /* Keep the original effective mode when --adsbMode is omitted. */
        if (in->isRspDuo && in->isRspDuoMasterOrSlave) {
            out->adsbMode = in->oversample ? 2 : 0;
        } else if (out->ifMode == 0) {
            out->adsbMode = in->oversample ? 0 : 1;
        } else {
            out->adsbMode = 1;
        }
    } else {
        if (in->adsbMode < 0 || in->adsbMode > 3) {
            snprintf(out->error, sizeof(out->error),
                     "invalid adsbMode %d (expected 0, 1, 2, or 3)", in->adsbMode);
            return -1;
        }
        if (out->ifMode == 0 && (in->adsbMode == 2 || in->adsbMode == 3)) {
            snprintf(out->error, sizeof(out->error),
                     "adsbMode %d (%s) requires LIF (ifMode=1), incompatible with ZIF (ifMode=0)",
                     in->adsbMode, sdrplay_adsb_mode_name(in->adsbMode));
            return -1;
        }
        if (out->ifMode == 1 && in->adsbMode == 1) {
            snprintf(out->error, sizeof(out->error),
                     "adsbMode 1 (%s) requires ZIF (ifMode=0), incompatible with LIF (ifMode=1)",
                     sdrplay_adsb_mode_name(1));
            return -1;
        }
        if (out->ifMode == 1 && !in->oversample && in->adsbMode != 0) {
            snprintf(out->error, sizeof(out->error),
                     "adsbMode %d (%s) requires --oversample (8 MHz) in LIF mode; use --adsbMode 0 for 2 MHz",
                     in->adsbMode, sdrplay_adsb_mode_name(in->adsbMode));
            return -1;
        }
        out->adsbMode = in->adsbMode;
    }

    if (out->ifMode == 0 && !in->oversample) {
        out->decimationEnable = 1;
        out->decimationFactor = 4;
    }

    return 0;
}

#define RSP_GAIN_MODE_AUTO         0
#define RSP_GAIN_MODE_MANUAL       1
#define RSP_GAIN_MODE_AUTO_DYNAMIC 2
#define RSP_IFGR_MIN               20
#define RSP_IFGR_MAX               59

typedef struct {
    unsigned char hwVer;
    int lnaState;
    int lnaStateExplicit;
    int ifgr;
    int ifgrExplicit;
    int gainMode;
    int gainModeExplicit;
} sdrplay_gain_input_t;

typedef struct {
    int lnaState;
    int ifgr;
    int gainMode;
    int maxLnaState;
    int callbackAdjustEnabled;
    char error[192];
} sdrplay_gain_resolved_t;

static inline const char *sdrplay_gain_mode_name(int gainMode) {
    switch (gainMode) {
        case RSP_GAIN_MODE_MANUAL:       return "manual";
        case RSP_GAIN_MODE_AUTO_DYNAMIC: return "auto-dynamic";
        case RSP_GAIN_MODE_AUTO:
        default:                         return "auto";
    }
}

/* Maximum LNAstate index at 1090 MHz (L-band) per SDRplay API 3.15 tables (pages 38-39).
 * Returns -1 for unknown/unsupported device versions. */
static inline int sdrplay_max_lna_state_1090(unsigned char hwVer) {
    if (hwVer == SDRPLAY_RSP1_ID)   return 3;   /* 4 states: 0..3 */
    if (hwVer == SDRPLAY_RSP1A_ID)  return 8;   /* 9 states: 0..8 */
#ifdef SDRPLAY_RSP1B_ID
    if (hwVer == SDRPLAY_RSP1B_ID)  return 8;   /* 9 states: 0..8 */
#endif
    if (hwVer == SDRPLAY_RSP2_ID)   return 5;   /* 6 states: 0..5 */
    if (hwVer == SDRPLAY_RSPduo_ID) return 8;   /* 9 states: 0..8 */
    if (hwVer == SDRPLAY_RSPdx_ID)  return 18;  /* 19 states: 0..18 */
#ifdef SDRPLAY_RSPdxR2_ID
    if (hwVer == SDRPLAY_RSPdxR2_ID) return 18; /* 19 states: 0..18 */
#endif
    return -1;
}

static inline int sdrplay_resolve_gain(const sdrplay_gain_input_t *in,
                                       sdrplay_gain_resolved_t *out) {
    out->error[0] = '\0';
    out->maxLnaState = sdrplay_max_lna_state_1090(in->hwVer);

    if (in->gainModeExplicit) {
        if (in->gainMode != RSP_GAIN_MODE_AUTO &&
            in->gainMode != RSP_GAIN_MODE_MANUAL &&
            in->gainMode != RSP_GAIN_MODE_AUTO_DYNAMIC) {
            snprintf(out->error, sizeof(out->error),
                     "invalid gain mode %d (expected auto, manual, or auto-dynamic)", in->gainMode);
            return -1;
        }
        out->gainMode = in->gainMode;
    } else if (in->lnaStateExplicit || in->ifgrExplicit) {
        /* Explicit LNA/IFGR defaults to manual so the requested gain stays locked. */
        out->gainMode = RSP_GAIN_MODE_MANUAL;
    } else {
        /* Preserve legacy auto behavior when no gain flag is specified. */
        out->gainMode = RSP_GAIN_MODE_AUTO;
    }

    if (in->lnaStateExplicit) {
        if (out->maxLnaState < 0) {
            snprintf(out->error, sizeof(out->error),
                     "unsupported RSP hardware version 0x%02x for explicit --rsp-lna-state %d at 1090 MHz",
                     (unsigned)in->hwVer, in->lnaState);
            return -1;
        }
        if (in->lnaState < 0 || in->lnaState > out->maxLnaState) {
            snprintf(out->error, sizeof(out->error),
                     "invalid --rsp-lna-state %d for hwVer=0x%02x (expected 0..%d)",
                     in->lnaState, (unsigned)in->hwVer, out->maxLnaState);
            return -1;
        }
        out->lnaState = in->lnaState;
    } else {
        out->lnaState = 0;
    }

    if (in->ifgrExplicit) {
        if (in->ifgr < RSP_IFGR_MIN || in->ifgr > RSP_IFGR_MAX) {
            snprintf(out->error, sizeof(out->error),
                     "invalid --rsp-ifgr %d (expected %d..%d)",
                     in->ifgr, RSP_IFGR_MIN, RSP_IFGR_MAX);
            return -1;
        }
        out->ifgr = in->ifgr;
    } else {
        out->ifgr = in->ifgr;
    }

    out->callbackAdjustEnabled = (out->gainMode == RSP_GAIN_MODE_AUTO) ? 1 : 0;
    return 0;
}

static inline int sdrplay_format_config_log(char *buf, size_t len,
                                            const sdrplay_api_DeviceT *dev,
                                            const sdrplay_api_DeviceParamsT *deviceParams,
                                            const sdrplay_api_RxChannelParamsT *chParams,
                                            int adsbModeExplicit,
                                            int gainMode) {
    double fsHz = 0.0;
    const char *fsSource = "unknown";
    int rfNotch = -1;
    int dabNotch = -1;

    if (deviceParams && deviceParams->devParams) {
        fsHz = deviceParams->devParams->fsFreq.fsHz;
        fsSource = "devParams";
    } else if (dev && dev->hwVer == SDRPLAY_RSPduo_ID &&
               (dev->rspDuoMode & sdrplay_api_RspDuoMode_Slave)) {
        fsHz = dev->rspDuoSampleFreq;
        fsSource = "rspDuoSlave";
    } else if (dev && dev->rspDuoSampleFreq > 0.0) {
        fsHz = dev->rspDuoSampleFreq;
        fsSource = "device";
    }

    if (dev && (dev->hwVer == SDRPLAY_RSP1A_ID
#ifdef SDRPLAY_RSP1B_ID
                || dev->hwVer == SDRPLAY_RSP1B_ID
#endif
    )) {
        if (deviceParams && deviceParams->devParams) {
            rfNotch = deviceParams->devParams->rsp1aParams.rfNotchEnable;
            dabNotch = deviceParams->devParams->rsp1aParams.rfDabNotchEnable;
        }
    } else if (dev && dev->hwVer == SDRPLAY_RSP2_ID) {
        if (chParams) {
            rfNotch = chParams->rsp2TunerParams.rfNotchEnable;
        }
    } else if (dev && (dev->hwVer == SDRPLAY_RSPdx_ID
#ifdef SDRPLAY_RSPdxR2_ID
                       || dev->hwVer == SDRPLAY_RSPdxR2_ID
#endif
    )) {
        if (deviceParams && deviceParams->devParams) {
            rfNotch = deviceParams->devParams->rspDxParams.rfNotchEnable;
            dabNotch = deviceParams->devParams->rspDxParams.rfDabNotchEnable;
        }
    } else if (dev && dev->hwVer == SDRPLAY_RSPduo_ID) {
        if (chParams) {
            rfNotch = chParams->rspDuoTunerParams.rfNotchEnable;
            dabNotch = chParams->rspDuoTunerParams.rfDabNotchEnable;
        }
    }

    return snprintf(buf, len,
                    "SDRplay config: fsHz=%.0f(%s) ifType=%s bwType=%s adsbMode=%d (%s, %s) "
                    "gainMode=%s LNAstate=%d gRdB=%d decimation=%s(%u) rfNotch=%s dabNotch=%s",
                    fsHz,
                    fsSource,
                    chParams ? sdrplay_if_name(chParams->tunerParams.ifType) : "n/a",
                    chParams ? sdrplay_bw_name(chParams->tunerParams.bwType) : "n/a",
                    chParams ? (int)chParams->ctrlParams.adsbMode : -1,
                    chParams ? sdrplay_adsb_mode_name((int)chParams->ctrlParams.adsbMode) : "n/a",
                    adsbModeExplicit ? "explicit" : "default",
                    sdrplay_gain_mode_name(gainMode),
                    chParams ? (int)chParams->tunerParams.gain.LNAstate : -1,
                    chParams ? (int)chParams->tunerParams.gain.gRdB : -1,
                    (chParams && chParams->ctrlParams.decimation.enable) ? "on" : "off",
                    chParams ? (unsigned)chParams->ctrlParams.decimation.decimationFactor : 0u,
                    (rfNotch < 0) ? "n/a" : (rfNotch ? "on" : "off"),
                    (dabNotch < 0) ? "n/a" : (dabNotch ? "on" : "off"));
}

#endif /* SDRPLAY */
#endif /* SDRPLAY_CONFIG_H */

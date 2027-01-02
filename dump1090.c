// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// dump1090.c: main program & miscellany
//
// Modifications: 2026-12-25 to 2027-01-02 by Dipfun (see CHANGELOG.md).
//
// Copyright (c) 2014-2016 Oliver Jowett <oliver@mutability.co.uk>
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

#include <rtl-sdr.h>

#include <stdarg.h>
#ifndef _WIN32
#include <poll.h>
#endif

#ifdef SDRPLAY
#include "sdrplay_config.h"
#include "sdrplay_autogain.h"
#define MAX_RSP_DEVS           16
sdrplay_api_DeviceT devs[MAX_RSP_DEVS];
static rsp_autogain_state_t sdrplayAutogainState;
static rsp_ag_event_queue_t ag_event_queue;
static rsp_ag_ack_queue_t ag_ack_queue;
static rsp_ag_window_acc_t ag_window_acc;
static pthread_mutex_t sdrplay_api_mutex = PTHREAD_MUTEX_INITIALIZER;
static volatile int sdrplay_device_active = 0;
static volatile int sdrplay_fatal_exit = 0;
#endif
static int verbose_device_search(char *s);

//
// ============================= Utility functions ==========================
//

static void log_with_timestamp(const char *format, ...) __attribute__((format (printf, 1, 2) ));

static void log_with_timestamp(const char *format, ...)
{
    char timebuf[128];
    char msg[1024];
    time_t now;
    struct tm local;
    va_list ap;

    now = time(NULL);
    localtime_r(&now, &local);
    strftime(timebuf, 128, "%c %Z", &local);
    timebuf[127] = 0;

    va_start(ap, format);
    vsnprintf(msg, 1024, format, ap);
    va_end(ap);
    msg[1023] = 0;

    fprintf(stderr, "%s  %s\n", timebuf, msg);
}

static void sigintHandler(int dummy) {
    MODES_NOTUSED(dummy);
#ifdef SDRPLAY
    if (slaveAttached == 1) {
        const char msg[] =
            "\nUnable to close this application: another application is currently using the slave tuner.\n"
            "Please close the slave application before stopping dump1090.\n";
        ssize_t r = write(STDERR_FILENO, msg, sizeof(msg) - 1);
        MODES_NOTUSED(r);
        return;
    }
#endif
    signal(SIGINT, SIG_DFL);  // reset signal handler - bit extra safety
    Modes.exit = 1;           // Signal to threads that we are done
}

static void sigtermHandler(int dummy) {
    MODES_NOTUSED(dummy);
    signal(SIGTERM, SIG_DFL); // reset signal handler - bit extra safety
    Modes.exit = 1;           // Signal to threads that we are done
}
//
// =============================== Terminal handling ========================
//
#ifndef _WIN32
// Get the number of rows after the terminal changes size.
int getTermRows() { 
    struct winsize w; 
    ioctl(STDOUT_FILENO, TIOCGWINSZ, &w); 
    return w.ws_row; 
} 

// Handle resizing terminal
void sigWinchCallback() {
    signal(SIGWINCH, SIG_IGN);
    Modes.interactive_rows = getTermRows();
    interactiveShowData();
    signal(SIGWINCH, sigWinchCallback); 
}
#else 
int getTermRows() { return MODES_INTERACTIVE_ROWS;}
#endif

static void start_cpu_timing(struct timespec *start_time)
{
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, start_time);
}

static void end_cpu_timing(const struct timespec *start_time, struct timespec *add_to)
{
    struct timespec end_time;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &end_time);
    add_to->tv_sec += (end_time.tv_sec - start_time->tv_sec - 1);
    add_to->tv_nsec += (1000000000L + end_time.tv_nsec - start_time->tv_nsec);
    add_to->tv_sec += add_to->tv_nsec / 1000000000L;
    add_to->tv_nsec = add_to->tv_nsec % 1000000000L;
}

//
// =============================== Initialization ===========================
//
void modesInitConfig(void) {
    // Default everything to zero/NULL
    memset(&Modes, 0, sizeof(Modes));

    // Now initialise things that should not be 0/NULL to their defaults
    Modes.use_rtlsdr              = 1;
    Modes.gr                      = MODES_RSP_INITIAL_GR;
    Modes.max_sig                 = RSP_MIN_GAIN_THRESH << RSP_ACC_SHIFT;
    Modes.gain                    = MODES_MAX_GAIN;
    Modes.freq                    = MODES_DEFAULT_FREQ;
    Modes.ppm_error               = MODES_DEFAULT_PPM;
    Modes.check_crc               = 1;
    Modes.nfix_crc                = 1;
    Modes.fix_soft2               = 0;
    Modes.v2_soft_quality         = V2_SOFT_QUALITY_DEFAULT;
    Modes.soft1_guard             = 0;
    Modes.preamble_contrast          = D8M_PREAMBLE_CONTRAST_DEFAULT;
    Modes.preamble_contrast_adaptive = 1;
    Modes.position_confirm            = TRACK_CONFIRM_DEFAULT;
    Modes.debug_alt                   = 0;
    Modes.demod_v2_select             = -1;
    Modes.v2_arch                     = V2_ARCH_NONE;
    Modes.net_heartbeat_interval  = MODES_NET_HEARTBEAT_INTERVAL;
    Modes.net_input_raw_ports     = strdup("30001");
    Modes.net_output_raw_ports    = strdup("30002");
    Modes.net_output_sbs_ports    = strdup("30003");
    Modes.net_input_beast_ports   = strdup("30004,30104");
    Modes.net_output_beast_ports  = strdup("30005");
    Modes.net_http_ports          = strdup("8080");
    Modes.interactive_rows        = getTermRows();
    Modes.interactive_display_ttl = MODES_INTERACTIVE_DISPLAY_TTL;
    Modes.html_dir                = HTMLPATH;
    Modes.json_interval           = 1000;
    Modes.json_location_accuracy  = 1;
    Modes.maxRange                = 1852 * 300; // 300NM default max range
#ifdef SDRPLAY
    Modes.antenna_port            = sdrplay_api_Rsp2_ANTENNA_B;
    Modes.Dxantenna_port          = sdrplay_api_RspDx_ANTENNA_B;
    Modes.tuner                   = sdrplay_api_Tuner_B; // RSPduo default
    Modes.mode                    = sdrplay_api_RspDuoMode_Master; // RSPduo default
    Modes.bwMode                  = 1; // 5 MHz
    Modes.adsbMode                = 1; // for ZIF
    Modes.adsbModeExplicit        = 0;
    Modes.rsp_lna_state           = 0; // LNA_STATE_FOR_MAX_GAIN
    Modes.rsp_lna_state_explicit  = 0;
    Modes.rsp_ifgr                = MODES_RSP_INITIAL_GR;
    Modes.rsp_ifgr_explicit       = 0;
    Modes.rsp_gain_mode           = RSP_GAIN_MODE_AUTO;
    Modes.rsp_gain_mode_explicit  = 0;
#endif
}
//
//=========================================================================
//

void modesInit(void) {
    int i, q;

    pthread_mutex_init(&Modes.data_mutex,NULL);
    pthread_cond_init(&Modes.data_cond,NULL);
    pthread_mutex_init(&Modes.exit_mutex,NULL);
    pthread_cond_init(&Modes.exit_cond,NULL);

    // Resolve 8 MHz demodulator: V2-A5 is the default at 8 MHz in V2.
    // Explicit --demod v1 / --v2-arch none selects legacy V1 demod_8000.
    // Explicit V1-only --weak-detect p5_iq_hybrid without --demod v2 keeps V1.
    if (Modes.demod_v2_select < 0) {
        if (Modes.oversample && !Modes.use_rtlsdr && !Modes.weak_detect) {
            Modes.v2_arch = V2_ARCH_A5_SIC_RFMEM;
        } else {
            Modes.v2_arch = V2_ARCH_NONE;
        }
    } else if (Modes.demod_v2_select == 0) {
        Modes.v2_arch = V2_ARCH_NONE;
    } else if (Modes.v2_arch == V2_ARCH_NONE) {
        Modes.v2_arch = V2_ARCH_A5_SIC_RFMEM;
    }

    if (Modes.v2_arch > 0) {
        Modes.sample_rate = (Modes.v2_rate == 2400000) ? 2400000.0 : 8000000.0;
    } else if (Modes.oversample)
        Modes.sample_rate = (Modes.use_rtlsdr) ? 2400000 : 8000000;
    else
        Modes.sample_rate = 2000000.0;

    // Allocate the various buffers used by Modes
    Modes.trailing_samples = (MODES_PREAMBLE_US + MODES_LONG_MSG_BITS + 16) * 1e-6 * Modes.sample_rate;

    if ( ((Modes.maglut     = (uint16_t *) malloc(sizeof(uint16_t) * 256 * 256)                                 ) == NULL) ||
         ((Modes.log10lut   = (uint16_t *) malloc(sizeof(uint16_t) * 256 * 256)                                 ) == NULL) )
    {
        fprintf(stderr, "Out of memory allocating data buffer.\n");
        exit(1);
    }

    for (i = 0; i < MODES_MAG_BUFFERS; ++i) {
        if ( (Modes.mag_buffers[i].data = calloc(MODES_MAG_BUF_SAMPLES+Modes.trailing_samples, sizeof(uint16_t))) == NULL ) {
            fprintf(stderr, "Out of memory allocating magnitude buffer.\n");
            exit(1);
        }
        if (Modes.v2_arch > 0) {
            if ( (Modes.mag_buffers[i].iq_data = calloc((size_t)(MODES_MAG_BUF_SAMPLES + Modes.trailing_samples) * 2u, sizeof(int16_t))) == NULL ) {
                fprintf(stderr, "Out of memory allocating V2 I/Q buffer.\n");
                exit(1);
            }
        } else {
            Modes.mag_buffers[i].iq_data = NULL;
        }

        Modes.mag_buffers[i].length = 0;
        Modes.mag_buffers[i].dropped = 0;
        Modes.mag_buffers[i].sampleTimestamp = 0;
    }
    if (Modes.v2_arch > 0) {
        v2_init();
    }

    // Validate the users Lat/Lon home location inputs
    if ( (Modes.fUserLat >   90.0)  // Latitude must be -90 to +90
      || (Modes.fUserLat <  -90.0)  // and 
      || (Modes.fUserLon >  360.0)  // Longitude must be -180 to +360
      || (Modes.fUserLon < -180.0) ) {
        Modes.fUserLat = Modes.fUserLon = 0.0;
    } else if (Modes.fUserLon > 180.0) { // If Longitude is +180 to +360, make it -180 to 0
        Modes.fUserLon -= 360.0;
    }
    // If both Lat and Lon are 0.0 then the users location is either invalid/not-set, or (s)he's in the 
    // Atlantic ocean off the west coast of Africa. This is unlikely to be correct. 
    // Set the user LatLon valid flag only if either Lat or Lon are non zero. Note the Greenwich meridian 
    // is at 0.0 Lon,so we must check for either fLat or fLon being non zero not both. 
    // Testing the flag at runtime will be much quicker than ((fLon != 0.0) || (fLat != 0.0))
    Modes.bUserFlags &= ~MODES_USER_LATLON_VALID;
    if ((Modes.fUserLat != 0.0) || (Modes.fUserLon != 0.0)) {
        Modes.bUserFlags |= MODES_USER_LATLON_VALID;
    }

    // Limit the maximum requested raw output size to less than one Ethernet Block 
    if (Modes.net_output_flush_size > (MODES_OUT_FLUSH_SIZE))
      {Modes.net_output_flush_size = MODES_OUT_FLUSH_SIZE;}
    if (Modes.net_output_flush_interval > (MODES_OUT_FLUSH_INTERVAL))
      {Modes.net_output_flush_interval = MODES_OUT_FLUSH_INTERVAL;}
    if (Modes.net_sndbuf_size > (MODES_NET_SNDBUF_MAX))
      {Modes.net_sndbuf_size = MODES_NET_SNDBUF_MAX;}

    // compute UC8 magnitude lookup table
    for (i = 0; i <= 255; i++) {
        for (q = 0; q <= 255; q++) {
            float fI, fQ, magsq;

            fI = (i - 127.5) / 127.5;
            fQ = (q - 127.5) / 127.5;
            magsq = fI * fI + fQ * fQ;
            if (magsq > 1)
                magsq = 1;

            Modes.maglut[le16toh((i*256)+q)] = (uint16_t) round(sqrtf(magsq) * 65535.0);
        }
    }

    // Prepare the log10 lookup table: 100log10(x)
    Modes.log10lut[0] = 0; // poorly defined..
    for (i = 1; i <= 65535; i++) {
        Modes.log10lut[i] = (uint16_t) round(100.0 * log10(i));
    }

    // Prepare error correction tables
    if (modesChecksumInit(Modes.nfix_crc) != 0) {
        fprintf(stderr, "Can't initialize CRC error correction tables, giving up.\n");
        exit(1);
    }
    icaoFilterInit();

    if (Modes.show_only)
        icaoFilterAdd(Modes.show_only);

    // Prepare sample conversion
    if (!Modes.net_only) {
        if (Modes.filename == NULL) {
            if (Modes.use_sdrplay)
                Modes.input_format = INPUT_SC16;
            else
                // using a real RTLSDR, use UC8 input always
                Modes.input_format = INPUT_UC8;
        }

        if (Modes.v2_arch > 0) {
            Modes.converter_function = NULL;
            Modes.converter_state = NULL;
            fprintf(stderr, "Using V2 demodulator: A%d (%.1f MHz native I/Q)\n",
                    Modes.v2_arch, Modes.sample_rate / 1e6);
        } else {
            Modes.converter_function = init_converter(Modes.input_format,
                                                      Modes.sample_rate,
                                                      Modes.dc_filter,
                                                      Modes.measure_noise, /* total power is interesting if we want noise */
                                                      &Modes.converter_state);
            if (!Modes.converter_function) {
                fprintf(stderr, "Can't initialize sample converter, giving up.\n");
                exit(1);
            }
        }
    }
}

static void convert_samples(void *iq,
                            uint16_t *mag,
                            unsigned nsamples,
                            double *power)
{
    Modes.converter_function(iq, mag, nsamples, Modes.converter_state, power);
}

//
// =============================== RTLSDR handling ==========================
//
int modesInitRTLSDR(void) {
    int j;
    int device_count, dev_index = 0;
    char vendor[256], product[256], serial[256];

    if (Modes.dev_name) {
        if ( (dev_index = verbose_device_search(Modes.dev_name)) < 0 )
            return -1;
    }

    device_count = rtlsdr_get_device_count();
    if (!device_count) {
        fprintf(stderr, "No supported RTLSDR devices found.\n");
        return -1;
    }

    fprintf(stderr, "Found %d device(s):\n", device_count);
    for (j = 0; j < device_count; j++) {
        rtlsdr_get_device_usb_strings(j, vendor, product, serial);
        fprintf(stderr, "%d: %s, %s, SN: %s %s\n", j, vendor, product, serial,
            (j == dev_index) ? "(currently selected)" : "");
    }

    if (rtlsdr_open(&Modes.dev, dev_index) < 0) {
        fprintf(stderr, "Error opening the RTLSDR device: %s\n",
            strerror(errno));
        return -1;
    }

    // Set gain, frequency, sample rate, and reset the device
    rtlsdr_set_tuner_gain_mode(Modes.dev,
        (Modes.gain == MODES_AUTO_GAIN) ? 0 : 1);
    if (Modes.gain != MODES_AUTO_GAIN) {
        int *gains;
        int numgains;

        numgains = rtlsdr_get_tuner_gains(Modes.dev, NULL);
        if (numgains <= 0) {
            fprintf(stderr, "Error getting tuner gains\n");
            return -1;
        }

        gains = malloc(numgains * sizeof(int));
        if (rtlsdr_get_tuner_gains(Modes.dev, gains) != numgains) {
            fprintf(stderr, "Error getting tuner gains\n");
            free(gains);
            return -1;
        }
        
        if (Modes.gain == MODES_MAX_GAIN) {
            int highest = -1;
            int i;

            for (i = 0; i < numgains; ++i) {
                if (gains[i] > highest)
                    highest = gains[i];
            }

            Modes.gain = highest;
            fprintf(stderr, "Max available gain is: %.2f dB\n", Modes.gain/10.0);
        } else {
            int closest = -1;
            int i;

            for (i = 0; i < numgains; ++i) {
                if (closest == -1 || abs(gains[i] - Modes.gain) < abs(closest - Modes.gain))
                    closest = gains[i];
            }

            if (closest != Modes.gain) {
                Modes.gain = closest;
                fprintf(stderr, "Closest available gain: %.2f dB\n", Modes.gain/10.0);
            }
        }

        free(gains);

        fprintf(stderr, "Setting gain to: %.2f dB\n", Modes.gain/10.0);
        if (rtlsdr_set_tuner_gain(Modes.dev, Modes.gain) < 0) {
            fprintf(stderr, "Error setting tuner gains\n");
            return -1;
        }
    } else {
        fprintf(stderr, "Using automatic gain control.\n");
    }
    rtlsdr_set_freq_correction(Modes.dev, Modes.ppm_error);
    if (Modes.enable_agc) rtlsdr_set_agc_mode(Modes.dev, 1);
    rtlsdr_set_center_freq(Modes.dev, Modes.freq);
    rtlsdr_set_sample_rate(Modes.dev, (unsigned)Modes.sample_rate);

    rtlsdr_reset_buffer(Modes.dev);
    fprintf(stderr, "Gain reported by device: %.2f dB\n",
        rtlsdr_get_tuner_gain(Modes.dev)/10.0);

    return 0;
}

/* =============================== SDRplay handling ========================== */

#ifdef SDRPLAY

#define LNA_STATE_FOR_MAX_GAIN 0

void sdrplayCallbackA(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params, unsigned int numSamples, unsigned int reset, void *cbContext);
void sdrplayCallbackB(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params, unsigned int numSamples, unsigned int reset, void *cbContext);
void sdrplayEventCallback(sdrplay_api_EventT eventId, sdrplay_api_TunerSelectT tuner, sdrplay_api_EventParamsT *params, void *cbContext);

// Track which API resources actually need unwinding on startup failure.
enum rsp_stage { RSP_CLOSED, RSP_OPEN, RSP_SELECTED, RSP_STREAMING };
static int modesInitSDRplay(enum rsp_stage *stage) {

    sdrplay_api_ErrT err;
    float ver;
    unsigned int ndevs = 0;
    unsigned int i;
    unsigned int devIdx;
    int reint = 0;
    
    slaveAttached = 0;

    /* Allocate data buffers */
    Modes.sdrplay_data = malloc(MODES_RSP_BUF_SIZE * MODES_RSP_BUFFERS * sizeof(short));

    if (Modes.sdrplay_data == NULL){
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "Insufficient memory for buffers\n");
        return 1;
    }  

    err = sdrplay_api_Open();
    if(err != sdrplay_api_Success) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: Open error (%s)\n", sdrplay_api_GetErrorString(err));
        return 1;
    }
#if 0
    err = sdrplay_api_DebugEnable(NULL, 1);
    if (err != sdrplay_api_Success) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: DebugEnable error (%s)\n", sdrplay_api_GetErrorString(err));
        return 1;
    }
#endif

    /* Check API version */
    *stage = RSP_OPEN;
    err = sdrplay_api_ApiVersion(&ver);
    if (err != sdrplay_api_Success) {
        fprintf(stderr, "dump1090: ApiVersion error (%s)\n", sdrplay_api_GetErrorString(err));
        return 1;
    }
    if (ver <  (float)(3.06)) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "Incorrect API version %.2f\n", ver);
        return 1;
    }       

    err = sdrplay_api_LockDeviceApi();
    if (err != sdrplay_api_Success) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: LockDeviceApi error (%s)\n", sdrplay_api_GetErrorString(err));
        return 1;
    }

    err = sdrplay_api_GetDevices(devs, &ndevs, MAX_RSP_DEVS);
    if (err != sdrplay_api_Success) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: GetDevices error (%s)\n", sdrplay_api_GetErrorString(err));
        sdrplay_api_UnlockDeviceApi();
        return 1;
    }

    if (ndevs == 1)
    {
        // only 1 device found, so use it
        chosenDev = &devs[0];
        if (chosenDev->hwVer == SDRPLAY_RSPduo_ID) {
            if (chosenDev->rspDuoMode & sdrplay_api_RspDuoMode_Master) {
                chosenDev->tuner = Modes.tuner;
                chosenDev->rspDuoMode = Modes.mode;
                chosenDev->rspDuoSampleFreq = 8000000.0;
            }
            else
            {
                if(chosenDev->rspDuoMode != sdrplay_api_RspDuoMode_Single_Tuner) {
                    chosenDev->rspDuoMode = sdrplay_api_RspDuoMode_Slave;
                }
            }
        }
#if 0
        err = sdrplay_api_DebugEnable(chosenDev->dev, 1);
        if (err != sdrplay_api_Success) {
            if(Modes.interactive) {
                Modes.interactive = 0;
            }
            fprintf(stderr, "dump1090: DebugEnable error (%s)\n", sdrplay_api_GetErrorString(err));
            return 1;
        }
#endif

        if (chosenDev->hwVer != SDRPLAY_RSPduo_ID) {
            chosenDev->tuner = sdrplay_api_Tuner_A;
        }

        err = sdrplay_api_SelectDevice(chosenDev);
        if (err != sdrplay_api_Success) {
            if(Modes.interactive) {
                Modes.interactive = 0;
            }
            fprintf(stderr, "dump1090: SelectDevice-1 error (%s)\n", sdrplay_api_GetErrorString(err));
            sdrplay_api_UnlockDeviceApi();
            return 1;
        }
    }
    else if ((ndevs > 1) && (Modes.device_serno == NULL))
    {
        if(Modes.interactive) {
            Modes.interactive = 0;
            reint = 1;
        }
        /* List RSP devices if device serial number not specfied */

        fprintf(stdout, "Please select a RSP device from the following list:\n\n");
        for (i = 0; i < ndevs; i++)
        {
            if (devs[i].hwVer == SDRPLAY_RSP1A_ID)
                fprintf(stdout, "Device Index %d: RSP1A   - SerialNumber = %s\n", i, devs[i].SerNo);
#ifdef SDRPLAY_RSP1B_ID
            else if (devs[i].hwVer == SDRPLAY_RSP1B_ID)
                fprintf(stdout, "Device Index %d: RSP1B   - SerialNumber = %s\n", i, devs[i].SerNo);
#endif
            else if (devs[i].hwVer == SDRPLAY_RSPduo_ID)
                fprintf(stdout, "Device Index %d: RSPduo  - SerialNumber = %s\n", i, devs[i].SerNo);
            else if (devs[i].hwVer == SDRPLAY_RSPdx_ID)
                fprintf(stdout, "Device Index %d: RSPdx   - SerialNumber = %s\n", i, devs[i].SerNo);
#ifdef SDRPLAY_RSPdxR2_ID
            else if (devs[i].hwVer == SDRPLAY_RSPdxR2_ID)
                fprintf(stdout, "Device Index %d: RSPdxR2 - SerialNumber = %s\n", i, devs[i].SerNo);
#endif
            else
                fprintf(stdout, "Device Index %d: RSP%d   - SerialNumber = %s\n", i, devs[i].hwVer, devs[i].SerNo);
        }
        fprintf(stdout, "\nEnter Device Index number [0:%d] >> ", ndevs - 1);
        int choice = fscanf(stdin, "%u", &devIdx);
        if (choice == EOF) {
            // Nobody can answer when running as a service: use the first device.
            devIdx = 0;
            fprintf(stderr, "No keyboard input: using the first RSP (serial number %s). "
                            "Use --rsp-device-serNo to choose another one.\n", devs[0].SerNo);
        } else if (choice != 1) {
            fprintf(stderr, "Missing or invalid SDRplay device index\n");
            sdrplay_api_UnlockDeviceApi();
            return 1;
        }
        if (devIdx < ndevs)
        {
            chosenDev = &devs[devIdx];
        }
        else
        {
            fprintf(stderr, "Device index %u is out of range [0:%u]\n", devIdx, ndevs - 1);
            sdrplay_api_UnlockDeviceApi();
            return 1;
        }

        if (reint == 1) {
            Modes.interactive = 1;
            reint = 0;
        }

        if (chosenDev->hwVer == SDRPLAY_RSPduo_ID) {
            if (chosenDev->rspDuoMode & sdrplay_api_RspDuoMode_Master) {
                chosenDev->tuner = Modes.tuner;
                chosenDev->rspDuoMode = Modes.mode;
                chosenDev->rspDuoSampleFreq = 8000000.0;
            }
        }
    
        if (chosenDev->hwVer != SDRPLAY_RSPduo_ID) {
            chosenDev->tuner = sdrplay_api_Tuner_A;
        }

        err = sdrplay_api_SelectDevice(chosenDev);
        if (err != sdrplay_api_Success) {
            if(Modes.interactive) {
                Modes.interactive = 0;
            }
            fprintf(stderr, "dump1090: SelectDevice-2 error (%s)\n", sdrplay_api_GetErrorString(err));
            sdrplay_api_UnlockDeviceApi();
            return 1;
        }
    }
    else if (ndevs > 1)
    {
        /* Otherwise find corresponding device and use that */
        for (i = 0; i < ndevs; i++)
        {
            if (!strcasecmp(Modes.device_serno, devs[i].SerNo))
            {
                chosenDev = &devs[i];
                if (chosenDev->hwVer == SDRPLAY_RSPduo_ID) {
                    if (chosenDev->rspDuoMode & sdrplay_api_RspDuoMode_Master) {
                        chosenDev->tuner = Modes.tuner;
                        chosenDev->rspDuoMode = Modes.mode;
                        chosenDev->rspDuoSampleFreq = 8000000.0;
                    }
                }
    
                if (chosenDev->hwVer != SDRPLAY_RSPduo_ID) {
                    chosenDev->tuner = sdrplay_api_Tuner_A;
                }

                err = sdrplay_api_SelectDevice(chosenDev);
                if (err != sdrplay_api_Success) {
                    sdrplay_api_UnlockDeviceApi();
                    if(Modes.interactive) {
                        Modes.interactive = 0;
                    }
                    fprintf(stderr, "dump1090: SelectDevice-3 error (%s)\n", sdrplay_api_GetErrorString(err));
                    return 1;
                }
                break;
            }
        }
        if (i == ndevs)
        {
            if(Modes.interactive) {
                Modes.interactive = 0;
            }
            fprintf(stderr, "Couldn't find a RSP with serial number %s\n", Modes.device_serno);
            sdrplay_api_UnlockDeviceApi();
            return 1;
        }
    }
    else if (ndevs == 0)
    {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "Couldn't find a RSP\n");
        sdrplay_api_UnlockDeviceApi();
        return 1;
    }

    *stage = RSP_SELECTED;
    err = sdrplay_api_UnlockDeviceApi();
    if (err != sdrplay_api_Success) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: UnlockDeviceApi error (%s)\n", sdrplay_api_GetErrorString(err));
        return 1;
    }

    err = sdrplay_api_GetDeviceParams(chosenDev->dev, &deviceParams);
    if (err != sdrplay_api_Success) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: GetDeviceParams error (%s)\n", sdrplay_api_GetErrorString(err));
        return 1;
    }

    if (deviceParams == NULL) {
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: deviceParams == NULL\n");
        return 1;
    }

    chParams = (chosenDev->tuner == sdrplay_api_Tuner_A)? deviceParams->rxChannelA: deviceParams->rxChannelB;

    chParams->ctrlParams.dcOffset.IQenable = 0;
    chParams->ctrlParams.dcOffset.DCenable = 1;

//#if defined(__arm__) || defined(__aarch64__)
//    deviceParams->devParams->mode = 1; // Bulk mode
//#else
//    deviceParams->devParams->mode = 0; // Isochronous mode
//#endif

    sdrplay_config_input_t cfgIn;
    sdrplay_config_resolved_t cfgOut;
    int isRspDuo = (chosenDev->hwVer == SDRPLAY_RSPduo_ID);
    int isRspDuoMasterOrSlave = isRspDuo &&
        (chosenDev->rspDuoMode == sdrplay_api_RspDuoMode_Master ||
         chosenDev->rspDuoMode == sdrplay_api_RspDuoMode_Slave);
    int isRspDuoSlave = isRspDuo &&
        ((chosenDev->rspDuoMode & sdrplay_api_RspDuoMode_Slave) != 0);

    cfgIn.ifMode = Modes.ifMode;
    cfgIn.bwMode = Modes.bwMode;
    cfgIn.oversample = Modes.oversample;
    cfgIn.adsbMode = Modes.adsbMode;
    cfgIn.adsbModeExplicit = Modes.adsbModeExplicit;
    cfgIn.isRspDuo = isRspDuo;
    cfgIn.isRspDuoMasterOrSlave = isRspDuoMasterOrSlave;
    cfgIn.isRspDuoSlave = isRspDuoSlave;
    cfgIn.fsHz = isRspDuoSlave ? chosenDev->rspDuoSampleFreq : 8.0 * 1e6;

    if (sdrplay_resolve_config(&cfgIn, &cfgOut) != 0) {
        if (Modes.interactive) {
            Modes.interactive = 0;
        }
        if (isRspDuoSlave && chosenDev->rspDuoSampleFreq != 8000000.0) {
            fprintf(stderr, "\nError: RSPduo Master tuner in use and is not running in ADS-B compatible mode.\nSet the Master tuner to ADS-B compatible mode and restart dump1090\n\n");
        } else {
            fprintf(stderr, "dump1090: incompatible SDRplay config: %s\n", cfgOut.error);
        }
        return 1;
    }

    Modes.ifMode = cfgOut.ifMode;
    Modes.bwMode = cfgOut.bwMode;
    Modes.adsbMode = cfgOut.adsbMode;

    sdrplay_api_If_kHzT ifType = (Modes.ifMode == 0) ? sdrplay_api_IF_Zero : sdrplay_api_IF_2_048;
    sdrplay_api_Bw_MHzT bwType = (Modes.bwMode == 0) ? sdrplay_api_BW_1_536 : sdrplay_api_BW_5_000;

    chParams->tunerParams.ifType = ifType;
    chParams->tunerParams.bwType = bwType;

    chParams->tunerParams.rfFreq.rfHz = 1090.0 * 1e6;

    sdrplay_gain_input_t gainIn;
    sdrplay_gain_resolved_t gainOut;
    gainIn.hwVer = chosenDev->hwVer;
    gainIn.lnaState = Modes.rsp_lna_state;
    gainIn.lnaStateExplicit = Modes.rsp_lna_state_explicit;
    gainIn.ifgr = Modes.rsp_ifgr_explicit ? Modes.rsp_ifgr : Modes.gr;
    gainIn.ifgrExplicit = Modes.rsp_ifgr_explicit;
    gainIn.gainMode = Modes.rsp_gain_mode;
    gainIn.gainModeExplicit = Modes.rsp_gain_mode_explicit;

    if (sdrplay_resolve_gain(&gainIn, &gainOut) != 0) {
        if (Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: invalid SDRplay gain config: %s\n", gainOut.error);
        return 1;
    }

    Modes.rsp_lna_state = gainOut.lnaState;
    Modes.rsp_ifgr = gainOut.ifgr;
    Modes.gr = gainOut.ifgr;
    Modes.rsp_gain_mode = gainOut.gainMode;

    if (chosenDev->hwVer != SDRPLAY_RSP1_ID) {
        chParams->tunerParams.gain.minGr = sdrplay_api_EXTENDED_MIN_GR;
    }
    chParams->tunerParams.gain.gRdB = gainOut.ifgr;
    chParams->tunerParams.gain.LNAstate = (unsigned char)gainOut.lnaState;

    chParams->ctrlParams.agc.enable = 0;

    chParams->tunerParams.dcOffsetTuner.dcCal = 4;
    chParams->tunerParams.dcOffsetTuner.speedUp = 0;
    chParams->tunerParams.dcOffsetTuner.trackTime = 63;

    if (!isRspDuoSlave && deviceParams->devParams != NULL) {
        deviceParams->devParams->fsFreq.fsHz = cfgOut.fsHz;
    }

    if (chosenDev->hwVer == SDRPLAY_RSP1A_ID
#ifdef SDRPLAY_RSP1B_ID
        || chosenDev->hwVer == SDRPLAY_RSP1B_ID
#endif
    ) {
        chParams->rsp1aTunerParams.biasTEnable = Modes.enable_biasT;
        if (deviceParams->devParams != NULL) {
            deviceParams->devParams->rsp1aParams.rfNotchEnable = (1 - Modes.disableBroadcastNotch);
            deviceParams->devParams->rsp1aParams.rfDabNotchEnable = (1 - Modes.disableDabNotch);
        }
    }
    else if (chosenDev->hwVer == SDRPLAY_RSP2_ID) {
        chParams->rsp2TunerParams.biasTEnable = Modes.enable_biasT;
        chParams->rsp2TunerParams.rfNotchEnable = (1 - Modes.disableBroadcastNotch);
        chParams->rsp2TunerParams.amPortSel = sdrplay_api_Rsp2_AMPORT_2;
        chParams->rsp2TunerParams.antennaSel = Modes.antenna_port;
    }
    else if (chosenDev->hwVer == SDRPLAY_RSPdx_ID
#ifdef SDRPLAY_RSPdxR2_ID
        || chosenDev->hwVer == SDRPLAY_RSPdxR2_ID
#endif
    ) {
        if (deviceParams->devParams != NULL) {
            deviceParams->devParams->rspDxParams.biasTEnable = Modes.enable_biasT;
            deviceParams->devParams->rspDxParams.rfNotchEnable = (1 - Modes.disableBroadcastNotch);
            deviceParams->devParams->rspDxParams.antennaSel = Modes.Dxantenna_port;
            deviceParams->devParams->rspDxParams.rfDabNotchEnable = (1 - Modes.disableDabNotch);
        }
    }
    else if (chosenDev->hwVer == SDRPLAY_RSPduo_ID) {
        chParams->rspDuoTunerParams.biasTEnable = Modes.enable_biasT;
        chParams->rspDuoTunerParams.rfNotchEnable = (1 - Modes.disableBroadcastNotch);
        chParams->rspDuoTunerParams.rfDabNotchEnable = (1 - Modes.disableDabNotch);
    }

    chParams->ctrlParams.adsbMode = (sdrplay_api_AdsbModeT)Modes.adsbMode;

    if (cfgOut.decimationEnable) {
        chParams->ctrlParams.decimation.enable = 1;
        chParams->ctrlParams.decimation.decimationFactor = (unsigned char)cfgOut.decimationFactor;
    }

    pthread_mutex_lock(&sdrplay_api_mutex);
    __atomic_store_n(&sdrplay_device_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&sdrplay_fatal_exit, 0, __ATOMIC_RELEASE);
    rsp_ag_eq_init(&ag_event_queue);
    rsp_ag_ackq_init(&ag_ack_queue);
    rsp_ag_win_init(&ag_window_acc);
    if (Modes.rsp_gain_mode == RSP_GAIN_MODE_AUTO_DYNAMIC) {
        uint64_t init_ms = 0ULL;
        int clk_ok = (rsp_monotonic_ms_checked(&init_ms) == 0);
        rsp_autogain_init(&sdrplayAutogainState, NULL,
                          chParams->tunerParams.gain.gRdB,
                          (int)chParams->tunerParams.gain.LNAstate,
                          init_ms);
        if (!clk_ok) {
            sdrplayAutogainState.clock_ok = 0;
            sdrplayAutogainState.clock_error_logged = 1;
            log_with_timestamp("SDRplay auto-dynamic: CLOCK_MONOTONIC unavailable at init; gain recovery disabled");
        }
    } else {
        sdrplayAutogainState.initialized = 0;
    }

    err = sdrplay_api_Init(chosenDev->dev, &cbFns, NULL);
    if (err) {
        sdrplayAutogainState.initialized = 0;
        pthread_mutex_unlock(&sdrplay_api_mutex);
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        if(err == sdrplay_api_StartPending) {
            fprintf(stderr, "\ndump1090 run as a slave will only begin to receive data when the master\nstream is running. Please start the master stream (e.g. press PLAY in SDRuno)\nand then restart dump1090.\n\n");
            return 1;
        }
        fprintf(stderr, "dump1090: Init error %d (%s) [ifMode=%d bwMode=%d adsbMode=%d explicit=%d]\n",
                (int)err, sdrplay_api_GetErrorString(err),
                Modes.ifMode, Modes.bwMode, Modes.adsbMode, Modes.adsbModeExplicit);
        return 1;
    }

    *stage = RSP_STREAMING;
    chParams->tunerParams.rfFreq.rfHz = 1090.0 * 1e6;
    err = sdrplay_api_Update(chosenDev->dev, chosenDev->tuner, sdrplay_api_Update_Tuner_Frf, sdrplay_api_Update_Ext1_None);
    if (err != sdrplay_api_Success) {
        sdrplayAutogainState.initialized = 0;
        pthread_mutex_unlock(&sdrplay_api_mutex);
        if(Modes.interactive) {
            Modes.interactive = 0;
        }
        fprintf(stderr, "dump1090: Frf update error %d (%s)\n", (int)err, sdrplay_api_GetErrorString(err));
        return 1;
    }

    if (Modes.rsp_lna_state_explicit || Modes.rsp_ifgr_explicit) {
        err = sdrplay_api_Update(chosenDev->dev, chosenDev->tuner, sdrplay_api_Update_Tuner_Gr, sdrplay_api_Update_Ext1_None);
        if (err != sdrplay_api_Success) {
            sdrplayAutogainState.initialized = 0;
            pthread_mutex_unlock(&sdrplay_api_mutex);
            if (Modes.interactive) {
                Modes.interactive = 0;
            }
            fprintf(stderr, "dump1090: Gr/LNAstate update error %d (%s) [LNAstate=%d gRdB=%d]\n",
                    (int)err, sdrplay_api_GetErrorString(err),
                    (int)chParams->tunerParams.gain.LNAstate,
                    (int)chParams->tunerParams.gain.gRdB);
            return 1;
        }
    }

    __atomic_store_n(&sdrplay_device_active, 1, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&sdrplay_api_mutex);

    {
        char cfgLog[256];
        sdrplay_format_config_log(cfgLog, sizeof(cfgLog), chosenDev, deviceParams, chParams,
                                  Modes.adsbModeExplicit, Modes.rsp_gain_mode);
        log_with_timestamp("%s", cfgLog);
    }

    return 0;
}

#endif


//
//=========================================================================
//
// We use a thread reading data in background, while the main thread
// handles decoding and visualization of data to the user.
//
// The reading thread calls the RTLSDR API to read data asynchronously, and
// uses a callback to populate the data buffer.
//
// A Mutex is used to avoid races with the decoding thread.
//

static struct timespec reader_thread_start;

void rtlsdrCallback(unsigned char *buf, uint32_t len, void *ctx) {
    struct mag_buf *outbuf;
    struct mag_buf *lastbuf;
    uint32_t slen;
    unsigned next_free_buffer;
    unsigned free_bufs;
    unsigned block_duration;

    static int was_odd = 0; // paranoia!!
    static int dropping = 0;

    MODES_NOTUSED(ctx);

    // Lock the data buffer variables before accessing them
    pthread_mutex_lock(&Modes.data_mutex);
    if (Modes.exit) {


        if (Modes.use_rtlsdr)
            rtlsdr_cancel_async(Modes.dev); // ask our caller to exit
    }

    next_free_buffer = (Modes.first_free_buffer + 1) % MODES_MAG_BUFFERS;
    outbuf = &Modes.mag_buffers[Modes.first_free_buffer];
    lastbuf = &Modes.mag_buffers[(Modes.first_free_buffer + MODES_MAG_BUFFERS - 1) % MODES_MAG_BUFFERS];
    free_bufs = (Modes.first_filled_buffer - next_free_buffer + MODES_MAG_BUFFERS) % MODES_MAG_BUFFERS;

    // Paranoia! Unlikely, but let's go for belt and suspenders here

    if (len != MODES_RTL_BUF_SIZE) {
        fprintf(stderr, "weirdness: rtlsdr gave us a block with an unusual size (got %u bytes, expected %u bytes)\n",
                (unsigned)len, (unsigned)MODES_RTL_BUF_SIZE);

        if (len > MODES_RTL_BUF_SIZE) {
            // wat?! Discard the start.
            unsigned discard = (len - MODES_RTL_BUF_SIZE + 1) / 2;
            outbuf->dropped += discard;
            buf += discard*2;
            len -= discard*2;
        }
    }

    if (was_odd) {
        // Drop a sample so we are in sync with I/Q samples again (hopefully)
        ++buf;
        --len;
        ++outbuf->dropped;
    }

    was_odd = (len & 1);
    slen = len/2;

    if (free_bufs == 0 || (dropping && free_bufs < MODES_MAG_BUFFERS/2)) {
        // FIFO is full. Drop this block.
        dropping = 1;
        outbuf->dropped += slen;
        pthread_mutex_unlock(&Modes.data_mutex);
        return;
    }

    dropping = 0;
    pthread_mutex_unlock(&Modes.data_mutex);

    // Compute the sample timestamp and system timestamp for the start of the block
    outbuf->sampleTimestamp = lastbuf->sampleTimestamp + 12e6 * (lastbuf->length + outbuf->dropped) / Modes.sample_rate;
    block_duration = 1e9 * slen / Modes.sample_rate;

    // Get the approx system time for the start of this block
    clock_gettime(CLOCK_REALTIME, &outbuf->sysTimestamp);
    outbuf->sysTimestamp.tv_nsec -= block_duration;
    normalize_timespec(&outbuf->sysTimestamp);

    // Data starts after the prefix, so the final prefix-sized slice starts at length.
    if (outbuf->dropped || outbuf->discontinuous) {
        if (Modes.v2_arch > 0)
            v2_reset_dc();
        else
            reset_converter(Modes.converter_state);
    }
    if (Modes.v2_arch > 0) {
        if (!outbuf->dropped && !outbuf->discontinuous && lastbuf->length >= Modes.trailing_samples) {
            memcpy(outbuf->iq_data, lastbuf->iq_data + (size_t)lastbuf->length * 2u,
                   (size_t)Modes.trailing_samples * 2u * sizeof(int16_t));
        } else {
            memset(outbuf->iq_data, 0, (size_t)Modes.trailing_samples * 2u * sizeof(int16_t));
        }

        // Convert the new data (DC-removed interleaved I/Q)
        outbuf->length = slen;
        v2_convert_sc16_iq(buf, &outbuf->iq_data[(size_t)Modes.trailing_samples * 2u],
                           slen, Modes.input_format, &outbuf->total_power);
    } else {
        if (!outbuf->dropped && !outbuf->discontinuous && lastbuf->length >= Modes.trailing_samples) {
            memcpy(outbuf->data, lastbuf->data + lastbuf->length, Modes.trailing_samples * sizeof(uint16_t));
        } else {
            memset(outbuf->data, 0, Modes.trailing_samples * sizeof(uint16_t));
        }

        // Convert the new data
        outbuf->length = slen;
        convert_samples(buf, &outbuf->data[Modes.trailing_samples], slen, &outbuf->total_power);
    }

    // Push the new data to the demodulation thread
    pthread_mutex_lock(&Modes.data_mutex);

    Modes.mag_buffers[next_free_buffer].discontinuous = 0;
    Modes.mag_buffers[next_free_buffer].dropped = 0;
    Modes.mag_buffers[next_free_buffer].length = 0;  // just in case
    Modes.first_free_buffer = next_free_buffer;

    // accumulate CPU while holding the mutex, and restart measurement
    end_cpu_timing(&reader_thread_start, &Modes.reader_cpu_accumulator);
    start_cpu_timing(&reader_thread_start);

    pthread_cond_signal(&Modes.data_cond);
    pthread_mutex_unlock(&Modes.data_mutex);
}
//
//=========================================================================
//
// This is used when --ifile is specified in order to read data from file
// instead of using an RTLSDR device
//
void readDataFromFile(void) {
    int eof = 0;
    struct timespec next_buffer_delivery;
    void *readbuf;
    int bytes_per_sample = 0;

    switch (Modes.input_format) {
    case INPUT_UC8:
        bytes_per_sample = 2;
        break;
    case INPUT_SC16:
    case INPUT_SC16Q11:
        bytes_per_sample = 4;
        break;
    }

    if (!(readbuf = malloc(MODES_MAG_BUF_SAMPLES * bytes_per_sample))) {
        fprintf(stderr, "failed to allocate read buffer\n");
        exit(1);
    }

    clock_gettime(CLOCK_MONOTONIC, &next_buffer_delivery);

    pthread_mutex_lock(&Modes.data_mutex);
    while (!Modes.exit && !eof) {
        ssize_t nread, toread;
        void *r;
        struct mag_buf *outbuf, *lastbuf;
        unsigned next_free_buffer;
        unsigned slen;

        next_free_buffer = (Modes.first_free_buffer + 1) % MODES_MAG_BUFFERS;
        if (next_free_buffer == Modes.first_filled_buffer) {
            // no space for output yet
            pthread_cond_wait(&Modes.data_cond, &Modes.data_mutex);
            continue;
        }

        outbuf = &Modes.mag_buffers[Modes.first_free_buffer];
        lastbuf = &Modes.mag_buffers[(Modes.first_free_buffer + MODES_MAG_BUFFERS - 1) % MODES_MAG_BUFFERS];
        pthread_mutex_unlock(&Modes.data_mutex);

        // Compute the sample timestamp and system timestamp for the start of the block
        outbuf->sampleTimestamp = lastbuf->sampleTimestamp + 12e6 * lastbuf->length / Modes.sample_rate;

        // Data starts after the prefix, so the final prefix-sized slice starts at length.
        if (Modes.v2_arch > 0) {
            if (lastbuf->length >= Modes.trailing_samples) {
                memcpy(outbuf->iq_data, lastbuf->iq_data + (size_t)lastbuf->length * 2u,
                       (size_t)Modes.trailing_samples * 2u * sizeof(int16_t));
            } else {
                memset(outbuf->iq_data, 0, (size_t)Modes.trailing_samples * 2u * sizeof(int16_t));
            }
        } else if (lastbuf->length >= Modes.trailing_samples) {
            memcpy(outbuf->data, lastbuf->data + lastbuf->length, Modes.trailing_samples * sizeof(uint16_t));
        } else {
            memset(outbuf->data, 0, Modes.trailing_samples * sizeof(uint16_t));
        }

        // Get the system time for the start of this block
        clock_gettime(CLOCK_REALTIME, &outbuf->sysTimestamp);

        size_t total_read = 0;
        toread = MODES_MAG_BUF_SAMPLES * bytes_per_sample;
        r = readbuf;
        while (toread && !Modes.exit) {
#ifndef _WIN32
            struct pollfd pfd;
            int pret;
            pfd.fd = Modes.fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            pret = poll(&pfd, 1, 100);
            if (pret == 0) {
                continue; // Timeout: re-check Modes.exit
            }
            if (pret < 0) {
                if (errno == EINTR)
                    continue;
                fprintf(stderr, "Error waiting for input data: %s\n", strerror(errno));
                Modes.input_error = 1;
                eof = 1;
                break;
            }
#endif
            nread = read(Modes.fd, r, toread);
            if (nread == 0) {
                // Clean EOF.
                eof = 1;
                break;
            }
            if (nread < 0) {
                if (errno == EINTR)
                    continue;
                fprintf(stderr, "Error reading input data: %s\n", strerror(errno));
                Modes.input_error = 1;
                eof = 1;
                break;
            }
            r = (char *)r + nread;
            toread -= nread;
            total_read += (size_t)nread;
        }

        if (total_read == 0 && (Modes.exit || eof)) {
            pthread_mutex_lock(&Modes.data_mutex);
            break;
        }

        if (total_read % bytes_per_sample != 0) {
            size_t remainder = total_read % bytes_per_sample;
            fprintf(stderr,
                    "Warning: truncated input: %zu trailing byte(s) ignored (expected multiple of %u bytes per sample).\n",
                    remainder, bytes_per_sample);
            if (!Modes.exit) {
                Modes.input_error = 1;
            }
        }

        slen = outbuf->length = (unsigned)(total_read / bytes_per_sample);
        if (slen == 0) {
            pthread_mutex_lock(&Modes.data_mutex);
            break;
        }

        // Convert the new data
        if (Modes.v2_arch > 0) {
            v2_convert_sc16_iq(readbuf, &outbuf->iq_data[(size_t)Modes.trailing_samples * 2u],
                               slen, Modes.input_format, &outbuf->total_power);
        } else {
            convert_samples(readbuf, &outbuf->data[Modes.trailing_samples], slen, &outbuf->total_power);
        }

        if (Modes.throttle) {
            // Wait until we are allowed to release this buffer to the main thread
            while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_buffer_delivery, NULL) == EINTR)
                ;

            // compute the time we can deliver the next buffer.
            next_buffer_delivery.tv_nsec += outbuf->length * 1e9 / Modes.sample_rate;
            normalize_timespec(&next_buffer_delivery);
        }

        // Push the new data to the main thread
        pthread_mutex_lock(&Modes.data_mutex);
        Modes.first_free_buffer = next_free_buffer;
        // accumulate CPU while holding the mutex, and restart measurement
        end_cpu_timing(&reader_thread_start, &Modes.reader_cpu_accumulator);
        start_cpu_timing(&reader_thread_start);
        pthread_cond_signal(&Modes.data_cond);
    }

    free(readbuf);

    // The 8 MHz / V2 scan defers the final overlap to the next block. At clean EOF
    // publish it once without charging any synthetic samples to the receiver.
    if (eof && !Modes.input_error && (Modes.sample_rate == 8000000 || Modes.v2_arch > 0)) {
        unsigned next = (Modes.first_free_buffer + 1) % MODES_MAG_BUFFERS;
        while (!Modes.exit && next == Modes.first_filled_buffer)
            pthread_cond_wait(&Modes.data_cond, &Modes.data_mutex);
        struct mag_buf *last = &Modes.mag_buffers[(Modes.first_free_buffer + MODES_MAG_BUFFERS - 1) % MODES_MAG_BUFFERS];
        if (!Modes.exit && last->length) {
            struct mag_buf *tail = &Modes.mag_buffers[Modes.first_free_buffer];
            unsigned t = Modes.trailing_samples;
            if (Modes.v2_arch > 0) {
                // A short final block already includes its own previous overlap.
                memcpy(tail->iq_data, last->iq_data + (size_t)last->length * 2u, (size_t)t * 2u * sizeof(int16_t));
                // Long speculative reads for short frames need initialized guard space.
                memset(tail->iq_data + (size_t)t * 2u, 0, (size_t)t * 2u * sizeof(int16_t));
            } else {
                // A short final block already includes its own previous overlap.
                memcpy(tail->data, last->data + last->length, t * sizeof(uint16_t));
                // Long speculative reads for short frames need initialized guard space.
                memset(tail->data + t, 0, t * sizeof(uint16_t));
                if (Modes.iq_bandmatch_active)
                    tail->data[t] = flush_iq_bandmatch(Modes.converter_state);
            }
            tail->length = 0;
            tail->dropped = 0;
            tail->discontinuous = 0;
            tail->total_power = 0;
            tail->end_of_input = 1;
            tail->sampleTimestamp = last->sampleTimestamp + (uint64_t)(12e6 * last->length / Modes.sample_rate);
            tail->sysTimestamp = last->sysTimestamp;
            tail->sysTimestamp.tv_nsec += (long)(last->length * 1e9 / Modes.sample_rate);
            normalize_timespec(&tail->sysTimestamp);
            Modes.first_free_buffer = next;
            pthread_cond_signal(&Modes.data_cond);
        }
    }

    // Wait for the main thread to consume all data
    while (!Modes.exit && Modes.first_filled_buffer != Modes.first_free_buffer)
        pthread_cond_wait(&Modes.data_cond, &Modes.data_mutex);

    pthread_mutex_unlock(&Modes.data_mutex);
}


#ifdef SDRPLAY

/*
    16-bit data is received from RSP at 2MHz. It is interleaved into a circular buffer.
    Each time the pointer passes a multiple of MODES_RSP_BUF_SIZE, that segment of buffer
    is handed off to the routine which normally receives data from the RTL device.

    For each packet from the RSP, the maximum I signal value is recorded. This is
    entered into a slow, exponentially decaying filter. The output from this filter
    is occasionally checked and a decision made whether to step the RSP gain by
    plus or minus 1dB.
*/

void sdrplayEventCallback(sdrplay_api_EventT eventId, sdrplay_api_TunerSelectT tuner, sdrplay_api_EventParamsT *params, void *cbContext)
{
    MODES_NOTUSED(cbContext);
    sdrplay_api_ErrT err;

    switch(eventId)
    {
        case sdrplay_api_GainChange:
//            fprintf(stderr, "sdrplay_api_EventCb: %s, tuner=%s gRdB=%d lnaGRdB=%d systemGain=%.2f\n", "sdrplay_api_GainChange", (tuner == sdrplay_api_Tuner_A)? "sdrplay_api_Tuner_A": "sdrplay_api_Tuner_B", params->gainParams.gRdB, params->gainParams.lnaGRdB, params->gainParams.currGain);
            break;
        case sdrplay_api_PowerOverloadChange:
            if (Modes.rsp_gain_mode == RSP_GAIN_MODE_AUTO_DYNAMIC) {
                int is_detected = (params->powerOverloadParams.powerOverloadChangeType == sdrplay_api_Overload_Detected) ? 1 : 0;
                rsp_ag_eq_push(&ag_event_queue, (int)tuner, is_detected);
            } else {
                if ((err = sdrplay_api_Update(chosenDev->dev, tuner, sdrplay_api_Update_Ctrl_OverloadMsgAck, sdrplay_api_Update_Ext1_None)) != sdrplay_api_Success)
                {
//                    fprintf(stderr, "sdrplay_api_Update sdrplay_api_Update_Ctrl_OverloadMsgAck failed %s\n", sdrplay_api_GetErrorString(err));
                }
            }
            break;
        case sdrplay_api_RspDuoModeChange:
//            fprintf(stderr, "sdrplay_api_EventCb: %s, tuner=%s modeChangeType=%s\n", "sdrplay_api_RspDuoModeChange", (tuner == sdrplay_api_Tuner_A)? "sdrplay_api_Tuner_A": "sdrplay_api_Tuner_B", (params->rspDuoModeParams.modeChangeType == sdrplay_api_MasterInitialised)? "sdrplay_api_MasterInitialised": (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveUninitialised)? "sdrplay_api_SlaveUninitialised": (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveAttached)? "sdrplay_api_SlaveAttached": (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveDetached)? "sdrplay_api_SlaveDetached": "unknown type");
            if (params->rspDuoModeParams.modeChangeType == sdrplay_api_MasterInitialised)
            {
                masterInitialised = 1;
            }
            else if (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveUninitialised)
            {
                slaveUninitialised = 1;
            }
            else if (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveAttached)
            {
                slaveAttached = 1;
            }
            else if (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveDetached)
            {
                slaveAttached = 0;
            }
            else if (params->rspDuoModeParams.modeChangeType == sdrplay_api_MasterDllDisappeared)
            {
                Modes.input_error = 1;
                __atomic_store_n(&sdrplay_fatal_exit, 1, __ATOMIC_RELEASE);
                __atomic_store_n(&sdrplay_device_active, 0, __ATOMIC_RELEASE);
                Modes.exit = 1;
            }
            else if (params->rspDuoModeParams.modeChangeType == sdrplay_api_SlaveDllDisappeared)
            {
                slaveAttached = 0;
            }
            break;
        case sdrplay_api_DeviceRemoved:
        case sdrplay_api_DeviceFailure:
            __atomic_store_n(&sdrplay_device_active, 0, __ATOMIC_RELEASE);
            Modes.input_error = 1;
            Modes.exit = 1;
            fprintf(stderr, "SDRplay input lost (event %d)\n", (int)eventId);
            break;
        default:
//            fprintf(stderr, "sdrplay_api_EventCb: %d, unknown event\n", eventId);
            break;
    }
}

void sdrplayCallbackA(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params, unsigned int numSamples, unsigned int reset, void *cbContext)
{
    MODES_NOTUSED(params);
    MODES_NOTUSED(cbContext);

    // Never combine the partial block before a device reset with the new stream.
    if (reset) {
        unsigned partial = Modes.data_index & (MODES_RSP_BUF_SIZE - 1);
        Modes.data_index -= partial;
        struct mag_buf *next = &Modes.mag_buffers[Modes.first_free_buffer];
        next->dropped += partial / 2;
        next->discontinuous = 1;
    }
    if (!numSamples)
        return;

    int i, count1, count2, new_buf_flag;
    int sig_i, sig_q, max_sig;
    unsigned int end, input_index;

    // Initialise heavily-used locals from Modes struct
    short *dptr = Modes.sdrplay_data;
    
    int max_sig_acc = Modes.max_sig;
    unsigned int data_index = Modes.data_index;

    // Assumptions; numSamples * 2 is smaller than MODES_RSP_BUF_SIZE, so either 0 or 1 buffers handed off
    // Think about what's going to happen, will we overrun end, will we fill a buffer?
        
    /* count1 is lesser of input samples and samples to end of buffer */
    /* count2 is the remainder, generally zero */

    end = data_index + (numSamples << 1);
    count2 = end - (MODES_RSP_BUF_SIZE * MODES_RSP_BUFFERS);
    if (count2 < 0) count2 = 0;            /* count2 is samples wrapping around to start of buf */

    count1 = (numSamples << 1) - count2;   /* count1 is samples fitting before the end of buf */

    /* flag is set if this packet takes us past a multiple of MODES_RSP_BUF_SIZE */

    new_buf_flag = ((data_index & (MODES_RSP_BUF_SIZE-1)) < (end & (MODES_RSP_BUF_SIZE-1)))? 0 : 1;

    /* now interleave data from I/Q into circular buffer, and note max I value */
    
    input_index = 0;
    max_sig = 0;
    int autogain_dynamic = (Modes.rsp_gain_mode == RSP_GAIN_MODE_AUTO_DYNAMIC);
    uint64_t local_sat = 0;

    for (i = (count1 >> 1) - 1; i >= 0; i--)
    {
        sig_i = xi[input_index];
        if(dptr != NULL)
            dptr[data_index++] = sig_i;

        sig_q = xq[input_index++];
        if(dptr != NULL)
            dptr[data_index++] = sig_q;

        if (autogain_dynamic) {
            int64_t mag_sq = (int64_t)sig_i * (int64_t)sig_i + (int64_t)sig_q * (int64_t)sig_q;
            if (mag_sq >= RSP_AUTOGAIN_SAT_MAG_SQ_THRESH) {
                local_sat++;
            }
        } else if (sig_i > max_sig) {
            max_sig = sig_i;
        }
    }

    /* apply slowly decaying filter to max signal value */

    max_sig -= 127;
    max_sig_acc += max_sig;
    max_sig = max_sig_acc >> RSP_ACC_SHIFT;
    max_sig_acc -= max_sig;

    /* this code is triggered as we reach the end of our circular buffer */

    if (data_index >= (MODES_RSP_BUF_SIZE * MODES_RSP_BUFFERS))
    {
        data_index = 0;  // pointer back to start of buffer */

        /* adjust gain if required (disabled in manual and auto-dynamic modes) */
        if (Modes.rsp_gain_mode == RSP_GAIN_MODE_AUTO) {
            if (max_sig > RSP_MAX_GAIN_THRESH) {
                chParams->tunerParams.gain.gRdB += 1;
                if (chParams->tunerParams.gain.gRdB > RSP_IFGR_MAX) chParams->tunerParams.gain.gRdB = RSP_IFGR_MAX;
                sdrplay_api_Update(chosenDev->dev, chosenDev->tuner, sdrplay_api_Update_Tuner_Gr, sdrplay_api_Update_Ext1_None);
            }
            if (max_sig < RSP_MIN_GAIN_THRESH) {
                chParams->tunerParams.gain.gRdB -= 1;
                if (chParams->tunerParams.gain.gRdB < 0) chParams->tunerParams.gain.gRdB = 0;
                sdrplay_api_Update(chosenDev->dev, chosenDev->tuner, sdrplay_api_Update_Tuner_Gr, sdrplay_api_Update_Ext1_None);
            }
        }
    }

    /* insert any remaining signal at start of buffer */

    for (i = (count2 >> 1) - 1; i >= 0; i--)
    {
        sig_i = xi[input_index];
        dptr[data_index++] = sig_i;

        sig_q = xq[input_index++];
        dptr[data_index++] = sig_q;

        if (autogain_dynamic) {
            int64_t mag_sq = (int64_t)sig_i * (int64_t)sig_i + (int64_t)sig_q * (int64_t)sig_q;
            if (mag_sq >= RSP_AUTOGAIN_SAT_MAG_SQ_THRESH) {
                local_sat++;
            }
        }
    }

    if (autogain_dynamic && numSamples > 0) {
        rsp_ag_win_add(&ag_window_acc, numSamples, (uint32_t)local_sat);
    }

    /* send buffer downstream if enough available */

    if (new_buf_flag)
    {
        /* go back by one buffer length, then round down further to start of buffer */
        end = data_index + MODES_RSP_BUF_SIZE * (MODES_RSP_BUFFERS-1);
        end &= MODES_RSP_BUF_SIZE * MODES_RSP_BUFFERS - 1;
        end &= ~(MODES_RSP_BUF_SIZE-1);

        /* now pretend this came from an rtlsdr device */
        rtlsdrCallback((unsigned char *)&Modes.sdrplay_data[end], MODES_RSP_BUF_SIZE, NULL);
    }

    /* stash static values in Modes struct */
    Modes.max_sig = max_sig_acc;
    Modes.data_index = data_index;
}

void sdrplayCallbackB(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params, unsigned int numSamples, unsigned int reset, void *cbContext)
{
    MODES_NOTUSED(xi);
    MODES_NOTUSED(xq);
    MODES_NOTUSED(params);
    MODES_NOTUSED(numSamples);
    MODES_NOTUSED(reset);
    MODES_NOTUSED(cbContext);
}

#endif


//
//=========================================================================
//
// We read data using a thread, so the main thread only handles decoding
// without caring about data acquisition
//

void *readerThreadEntryPoint(void *arg) {
    MODES_NOTUSED(arg);

    start_cpu_timing(&reader_thread_start); // we accumulate in rtlsdrCallback() or readDataFromFile()

    if (Modes.filename == NULL)
    {
        if (Modes.use_rtlsdr)
        {
            while (!Modes.exit)
            {
                rtlsdr_read_async(Modes.dev, rtlsdrCallback, NULL,
                              MODES_RTL_BUFFERS,
                              MODES_RTL_BUF_SIZE);
                if (!Modes.exit)
                {
                    log_with_timestamp("Warning: lost the connection to the RTLSDR device.");
                    rtlsdr_close(Modes.dev);
                    Modes.dev = NULL;

                    do
                    {
                        sleep(5);
                        log_with_timestamp("Trying to reconnect to the RTLSDR device..");
                    } while (!Modes.exit && modesInitRTLSDR() < 0);
                }
            }

            if (Modes.dev != NULL)
            {
                rtlsdr_close(Modes.dev);
                Modes.dev = NULL;
            }
        }
#ifdef SDRPLAY
        else // use_sdrplay
        {
            sdrplay_api_ErrT err;
            enum rsp_stage stage = RSP_CLOSED;
            if (modesInitSDRplay(&stage) == 0)
            {
                while (!Modes.exit)
                {
                    usleep(100000);
                }

                pthread_mutex_lock(&sdrplay_api_mutex);
                __atomic_store_n(&sdrplay_device_active, 0, __ATOMIC_RELEASE);
                sdrplayAutogainState.initialized = 0;

                if (chosenDev != NULL)
                {
                    err = sdrplay_api_Uninit(chosenDev->dev);
                    if (err != sdrplay_api_Success) {
                        if (Modes.interactive) {
                            Modes.interactive = 0;
                        }
                        fprintf(stderr, "sdrplay_api_Uninit error: %s\n", sdrplay_api_GetErrorString(err));
                    }
                    err = sdrplay_api_ReleaseDevice(chosenDev);
                    if (err != sdrplay_api_Success) {
                        if (Modes.interactive) {
                            Modes.interactive = 0;
                        }
                        fprintf(stderr, "sdrplay_api_ReleaseDevice error: %s\n", sdrplay_api_GetErrorString(err));
                    }
                    chosenDev = NULL;
                }
                err = sdrplay_api_Close();
                if (err != sdrplay_api_Success) {
                    if (Modes.interactive) {
                        Modes.interactive = 0;
                    }
                    fprintf(stderr, "sdrplay_api_Close error: %s\n", sdrplay_api_GetErrorString(err));
                }
                pthread_mutex_unlock(&sdrplay_api_mutex);
                if (__atomic_load_n(&sdrplay_fatal_exit, __ATOMIC_ACQUIRE)) {
                    if (Modes.interactive) {
                        Modes.interactive = 0;
                    }
                    fprintf(stderr, "\nThe master stream no longer exists, which means that this slave stream has been\nstopped and the slave application will need to be closed before the stream can\nbe restarted. This has probably occurred because the master application has\neither been closed or has crashed. Please always ensure that the slave\napplication is closed before closing down or killing the master application.\n\nThis application will now exit\n");
                }
            }
            else
            {
                Modes.input_error = 1;
                pthread_mutex_lock(&sdrplay_api_mutex);
                __atomic_store_n(&sdrplay_device_active, 0, __ATOMIC_RELEASE);
                sdrplayAutogainState.initialized = 0;

                if (stage == RSP_STREAMING) {
                    err = sdrplay_api_Uninit(chosenDev->dev);
                    if (err != sdrplay_api_Success)
                        fprintf(stderr, "sdrplay_api_Uninit error: %s\n", sdrplay_api_GetErrorString(err));
                }
                if (stage >= RSP_SELECTED) {
                    err = sdrplay_api_ReleaseDevice(chosenDev);
                    if (err != sdrplay_api_Success)
                        fprintf(stderr, "sdrplay_api_ReleaseDevice error: %s\n", sdrplay_api_GetErrorString(err));
                }
                chosenDev = NULL;
                if (stage >= RSP_OPEN) {
                    err = sdrplay_api_Close();
                    if (err != sdrplay_api_Success)
                        fprintf(stderr, "sdrplay_api_Close error: %s\n", sdrplay_api_GetErrorString(err));
                }
                pthread_mutex_unlock(&sdrplay_api_mutex);
            }
        }
#endif
    }
    else
    {
        readDataFromFile();
    }

    // Wake the main thread (if it's still waiting)
    pthread_mutex_lock(&Modes.data_mutex);
    Modes.exit = 1; // just in case
    pthread_cond_signal(&Modes.data_cond);
    pthread_mutex_unlock(&Modes.data_mutex);

#ifndef _WIN32
    pthread_exit(NULL);
#else
    return NULL;
#endif
}
//
// ============================== Snip mode =================================
//
// Get raw IQ samples and filter everything is < than the specified level
// for more than 256 samples in order to reduce example file size
//
void snipMode(int level) {
    int i, q;
    uint64_t c = 0;

    while ((i = getchar()) != EOF && (q = getchar()) != EOF) {
        if (abs(i-127) < level && abs(q-127) < level) {
            c++;
            if (c > MODES_PREAMBLE_SIZE) continue;
        } else {
            c = 0;
        }
        putchar(i);
        putchar(q);
    }
}
//
// ================================ Main ====================================
//
void showHelp(void) {
    printf(
"-------------------------------------------------------------------------------\n"
"| dump1090 ModeS Receiver     %45s |\n"
"-------------------------------------------------------------------------------\n"
#ifdef SDRPLAY
"--dev-sdrplay              Use an SDRplay RSP receiver instead of an RTL-SDR\n"
#endif
"--oversample               Use the 2.4MHz(RTL) / 8MHz(RSP) demodulator (recommended)\n"
"--interactive              Show a live aircraft table in the terminal\n"
"--net                      Enable the web map and the network outputs\n"
"--net-http-port <port>     Web map port (default: 8080)\n"
"--net-send-all             Also send repaired messages that could not be confirmed (default: keep them local)\n"
"--lat <latitude>           Antenna latitude, to centre the map and show distances (optional)\n"
"--lon <longitude>          Antenna longitude (optional)\n"
#ifdef SDRPLAY
"--rsp2-antenna-portA       Select Antenna Port A on RSP2 (default Antenna Port B)\n"
"--rspdx-antenna-portA      Select Antenna Port A on RSPdx (default Antenna Port B)\n"
"--rspduo-tuner1            Select Tuner 1 on RSPduo (default Tuner 2 if Master or Single Tuner)\n"
"--enable-biasT             Power an antenna amplifier through the antenna cable\n"
#endif
"--quiet                    Disable output to stdout. Use for daemon applications\n"
"--help                     Show this help\n"
"--help-all                 Show every option, including advanced and testing ones\n",
MODES_DUMP1090_VARIANT " " MODES_DUMP1090_VERSION
    );
}

void showHelpAll(void) {
    printf(
"-------------------------------------------------------------------------------\n"
"| dump1090 ModeS Receiver     %45s |\n"
"-------------------------------------------------------------------------------\n"
"--device-index <index>     Select RTL device (default: 0)\n"
#ifdef SDRPLAY
"--dev-sdrplay              use RSP device instead of RTL device (default: RTL).\n"
"--ifMode                   IF Mode (0: ZIF, 1: LIF) (default: 0).\n"
"--bwMode                   BW Mode (0: 1.536MHz, 1: 5MHz) (default: 1).\n"
#endif
"--gain <db>                Set gain (default: max gain. Use -10 for auto-gain)\n"
"--enable-agc               Enable the Automatic Gain Control (default: RTL:off, RSP:on)\n"
"--freq <hz>                Set frequency (default: 1090 Mhz)\n"
"--ifile <filename>         Read data from file (use '-' for stdin)\n"
"--iformat <format>         Sample format for --ifile: UC8 (default), SC16, or SC16Q11\n"
"--throttle                 When reading from a file, play back in realtime, not at max speed\n"
"--interactive              Interactive mode refreshing data on screen. Implies --throttle\n"
"--interactive-rows <num>   Max number of rows in interactive mode (default: 15)\n"
"--interactive-ttl <sec>    Remove from list if idle for <sec> (default: 60)\n"
"--interactive-rtl1090      Display flight table in RTL1090 format\n"
"--raw                      Show only messages hex values\n"
"--net                      Enable networking\n"
"--modeac                   Enable decoding of SSR Modes 3/A & 3/C\n"
"--net-only                 Enable just networking, no SDR device or file used\n"
"--net-bind-address <ip>    IP address to bind to (default: Any; Use 127.0.0.1 for private)\n"
"--net-http-port <ports>    HTTP server ports (default: 8080)\n"
"--net-ri-port <ports>      TCP raw input listen ports  (default: 30001)\n"
"--net-ro-port <ports>      TCP raw output listen ports (default: 30002)\n"
"--net-sbs-port <ports>     TCP BaseStation output listen ports (default: 30003)\n"
"--net-bi-port <ports>      TCP Beast input listen ports  (default: 30004,30104)\n"
"--net-bo-port <ports>      TCP Beast output listen ports (default: 30005)\n"
"--net-ro-size <size>       TCP output minimum size (default: 0)\n"
"--net-ro-interval <rate>   TCP output memory flush rate in seconds (default: 0)\n"
"--net-heartbeat <rate>     TCP heartbeat rate in seconds (default: 60 sec; 0 to disable)\n"
"--net-buffer <n>           TCP buffer size 64Kb * (2^n) (default: n=0, 64Kb)\n"
"--net-send-all             Also send repaired messages that could not be confirmed (default: keep them local)\n"
"--forward-mlat             Allow forwarding of received mlat results to output ports\n"
"--lat <latitude>           Reference/receiver latitude for surface posn (opt)\n"
"--lon <longitude>          Reference/receiver longitude for surface posn (opt)\n"
"--max-range <distance>     Absolute maximum range for position decoding (in nm, default: 300)\n"
"--fix                      Enable 1-bit CRC error correction only (default)\n"
"--no-fix                   Disable CRC error correction (clears --fix and --fix-soft2)\n"
#ifdef ALLOW_AGGRESSIVE
"--aggressive               More CPU for more messages (two bits fixes, ...)\n"
#endif
"--mlat                     display raw messages in Beast ascii mode\n"
"--stats                    With --ifile print stats at exit. No other output\n"
"--stats-range              Collect/show range histogram\n"
"--stats-every <seconds>    Show and reset stats every <seconds> seconds\n"
"--metric                   Use metric units (meters, km/h, ...)\n"
"--hae                      Show altitudes as HAE (with H suffix) when available\n"
"--debug <flags>            Debug mode (verbose), see README for details\n"
"--quiet                    Disable output to stdout. Use for daemon applications\n"
"--show-only <addr>         Show only messages from the given ICAO on stdout\n"
"--ppm <error>              Set receiver error in parts per million (default 0)\n"
"--html-dir <dir>           Use <dir> as base directory for the internal HTTP server. Defaults to " HTMLPATH "\n"
"--write-json <dir>         Periodically write json output to <dir> (for serving by a separate webserver)\n"
"--write-json-every <t>     Write json output every t seconds (default 1)\n"
"--json-location-accuracy   <n>  Accuracy of receiver location in json metadata: 0=no location, 1=approximate, 2=exact\n"
"--oversample               Use the 2.4MHz(RTL) / 8MHz(RSP) demodulator\n"
"--dcfilter                 Apply a 1Hz DC filter to input data (requires lots more CPU)\n"
"--measure-noise            Measure noise power (requires slightly more CPU)\n"
#ifdef SDRPLAY
"--rsp-device-serNo <serNo> Used to select between multiple devices when more than one RSP device is present\n"
"--rsp2-antenna-portA       Select Antenna Port A on RSP2 (default Antenna Port B)\n"
"--rspdx-antenna-portA      Select Antenna Port A on RSPdx (default Antenna Port B)\n"
"--rspduo-tuner1            Select Tuner 1 on RSPduo (default Tuner 2 if Master or Single Tuner)\n"
"--rspduo-single            Use Single Tuner mode for RSPduo if available (default Master/Slave mode)\n"
"--adsbMode <0-3>           Set SDRplay ADSB mode (default 1 for ZIF, 2 for RSPduo LIF)\n"
"--rsp-lna-state <N>        Set SDRplay LNA state (0..max for device; RSP1B: 0..8 at 1090 MHz)\n"
"--rsp-ifgr <20-59>         Set SDRplay IF gain reduction in dB (default: 20)\n"
"--rsp-gain-mode <mode>     Set SDRplay gain mode: manual, auto, or auto-dynamic (default: auto, or manual if LNA/IFGR given)\n"
"--enable-biasT             Enable BiasT network on RSP2/RSPdx Antenna Port B or RSP1A or RSPduo Tuner 2\n"
"--disable-broadcast-notch  Disable Broadcast notch filter (RSP1A/RSP2/RSPdx/RSPduo)\n"
"--disable-dab-notch        Disable DAB notch filter (RSP1A/RSPdx/RSPduo)\n"
#endif
"--help                     Show the main options\n"
"--help-all                 Show this complete list\n"
"\n"
"Development and testing options (not needed for normal use):\n"
"--fix-soft2                Enable experimental 8 MHz soft-decision 2-bit recovery (requires --fix)\n"
"--no-fix-soft2             Disable 8 MHz soft-decision 2-bit recovery (default)\n"
"--no-crc-check             Disable messages with broken CRC (discouraged)\n"
"--phase-enhance            Enable phase enhancement\n"
"--soft2-8m <mode>          With --fix-soft2: legacy (default), margin4/5/6, shape4/5/6, overlap4/5/6 or phys6 (experimental)\n"
"--soft1-guard              Experimental physical confidence guard on 8 MHz DF17/18 1-bit fixes (default off)\n"
"--no-soft1-guard           Disable 8 MHz DF17/18 1-bit physical confidence guard (default)\n"
"--filter-8m <name>         Experimental weights: uniform (default), center2, center3\n"
"--phase-8m <n>             Phase radius: 1 (default), 2 (strict clean known DF17 fallback)\n"
"--stats-8m                 Include 8 MHz calibration counters in --stats\n"
"--preamble-single          Experimental 8 MHz single-interference preamble (default off)\n"
"--no-preamble-single       Use only the original strict preamble detector\n"
"--preamble-contrast <n>   8 MHz pulse level over quiet slots, in percent, 110..300 (default: 150)\n"
"--preamble-contrast-adaptive     Enable adaptive 8 MHz contrast shedding on samples_dropped (default)\n"
"--no-preamble-contrast-adaptive  Keep fixed 8 MHz preamble contrast even on samples_dropped\n"
"--weak-detect <mode>       8 MHz V1 weak-signal preamble detector: none (default, V1.1.0) or p5_iq_hybrid (experimental)\n"
"--demod <v2|v1>            8 MHz demodulator: v2 (default, coherent A5 + RF memory + SIC) or v1 (legacy demod_8000)\n"
"--v2-arch <arch>           V2 8 MHz architecture: a5 (default), a1..a6, or none (legacy V1)\n"
"--v2-soft-quality <n>      Minimum signal quality for V2 multi-bit repairs, 0..1000 (default: 600, 0 = no check)\n"
"--v2-stats                 Print detailed V2 coherent/SIC internal counters at exit\n"
"--v2-frame-log <file>      Write every V2 message with its corrected bit count and repair method\n"
"--position-confirm <n>     Agreeing positions required before JSON lat/lon is published, 1..21 (default: 3)\n"
"--debug-alt                Log rate-limited altitude jump decisions to stderr\n"
"--net-verbatim             Do not apply CRC corrections to messages we forward; send unchanged\n"
"--onlyaddr                 Show only ICAO addresses (testing purposes)\n"
"--snip <level>             Strip IQ file removing samples < level\n"
"\n"
"ADSB Modes 0 = ADSB_DECIMATION, 1 = ADSB_NO_DECIMATION_LOWPASS, 2 = ADSB_NO_DECIMATION_BANDPASS_2MHZ\n"
"           3 = ADSB_NO_DECIMATION_BANDPASS_3MHZ\n"
"\n"
"Debug mode flags: d = Log frames decoded with errors\n"
"                  D = Log frames decoded with zero errors\n"
"                  c = Log frames with bad CRC\n"
"                  C = Log frames with good CRC\n"
"                  p = Log frames with bad preamble\n"
"                  n = Log network debugging info\n"
"                  j = Log frames to frames.js, loadable by debug.html\n",
MODES_DUMP1090_VARIANT " " MODES_DUMP1090_VERSION
    );
}

static void display_total_stats(void)
{
    struct stats added;
    add_stats(&Modes.stats_alltime, &Modes.stats_current, &added);
    display_stats(&added);
}

//
//=========================================================================
//
// This function is called a few times every second by main in order to
// perform tasks we need to do continuously, like accepting new clients
// from the net, refreshing the screen in interactive mode, and so forth
//
#ifdef SDRPLAY
static int sdrplay_ag_ack_cb(void *ctx, int tuner) {
    MODES_NOTUSED(ctx);
    sdrplay_api_ErrT err = sdrplay_api_Update(chosenDev->dev,
                                              (sdrplay_api_TunerSelectT)tuner,
                                              sdrplay_api_Update_Ctrl_OverloadMsgAck,
                                              sdrplay_api_Update_Ext1_None);
    return (err == sdrplay_api_Success) ? 0 : (int)err;
}

static int sdrplay_ag_set_ifgr_cb(void *ctx, int new_ifgr) {
    MODES_NOTUSED(ctx);
    int old_ifgr = chParams->tunerParams.gain.gRdB;
    chParams->tunerParams.gain.gRdB = new_ifgr;
    sdrplay_api_ErrT err = sdrplay_api_Update(chosenDev->dev,
                                              chosenDev->tuner,
                                              sdrplay_api_Update_Tuner_Gr,
                                              sdrplay_api_Update_Ext1_None);
    if (err == sdrplay_api_Success) {
        Modes.gr = new_ifgr;
        Modes.rsp_ifgr = new_ifgr;
        return 0;
    }
    chParams->tunerParams.gain.gRdB = old_ifgr;
    return (int)err;
}

static void sdrplay_ag_log_cb(void *ctx, const char *msg) {
    MODES_NOTUSED(ctx);
    log_with_timestamp("%s", msg);
}

static void sdrplayAutogainPeriodic(void) {
    if (Modes.rsp_gain_mode != RSP_GAIN_MODE_AUTO_DYNAMIC) {
        return;
    }
    if (!__atomic_load_n(&sdrplay_device_active, __ATOMIC_ACQUIRE)) {
        return;
    }

    pthread_mutex_lock(&sdrplay_api_mutex);
    if (__atomic_load_n(&sdrplay_device_active, __ATOMIC_ACQUIRE) &&
        sdrplayAutogainState.initialized &&
        chosenDev != NULL &&
        chParams != NULL) {
        uint64_t now_ms = 0ULL;
        if (rsp_monotonic_ms_checked(&now_ms) != 0) {
            sdrplayAutogainState.clock_ok = 0;
            sdrplayAutogainState.recovery_quiet_start_ms = 0;
            if (!sdrplayAutogainState.clock_error_logged) {
                sdrplayAutogainState.clock_error_logged = 1;
                log_with_timestamp("SDRplay auto-dynamic: CLOCK_MONOTONIC failed; gain recovery disabled");
            }
        }
        rsp_autogain_ops_t ops;
        ops.ack_overload = sdrplay_ag_ack_cb;
        ops.set_ifgr     = sdrplay_ag_set_ifgr_cb;
        ops.log_msg      = sdrplay_ag_log_cb;
        ops.ctx          = NULL;
        rsp_autogain_step(&sdrplayAutogainState,
                          &ag_event_queue,
                          &ag_ack_queue,
                          &ag_window_acc,
                          now_ms,
                          &ops);
    }
    pthread_mutex_unlock(&sdrplay_api_mutex);
}
#endif

void backgroundTasks(void) {
    static uint64_t next_stats_display;
    static uint64_t next_stats_update;
    static uint64_t next_json, next_history;

    uint64_t now = mstime();

#ifdef SDRPLAY
    sdrplayAutogainPeriodic();
#endif

    icaoFilterExpire();
    trackPeriodicUpdate();

    if (Modes.net) {
        modesNetPeriodicWork();
    }    


    // Refresh screen when in interactive mode
    if (Modes.interactive) {
        interactiveShowData();
    }

    // always update end time so it is current when requests arrive
    Modes.stats_current.end = now;

    if (now >= next_stats_update) {
        int i;

        if (next_stats_update == 0) {
            next_stats_update = now + 60000;
        } else {
            Modes.stats_latest_1min = (Modes.stats_latest_1min + 1) % 15;
            Modes.stats_1min[Modes.stats_latest_1min] = Modes.stats_current;
            
            add_stats(&Modes.stats_current, &Modes.stats_alltime, &Modes.stats_alltime);
            add_stats(&Modes.stats_current, &Modes.stats_periodic, &Modes.stats_periodic);
            
            reset_stats(&Modes.stats_5min);
            for (i = 0; i < 5; ++i)
                add_stats(&Modes.stats_1min[(Modes.stats_latest_1min - i + 15) % 15], &Modes.stats_5min, &Modes.stats_5min);
            
            reset_stats(&Modes.stats_15min);
            for (i = 0; i < 15; ++i)
                add_stats(&Modes.stats_1min[i], &Modes.stats_15min, &Modes.stats_15min);
            
            reset_stats(&Modes.stats_current);
            Modes.stats_current.start = Modes.stats_current.end = now;
            
            if (Modes.json_dir)
                writeJsonToFile("stats.json", generateStatsJson);

            next_stats_update += 60000;
        }
    }

    if (Modes.stats && now >= next_stats_display) {
        if (next_stats_display == 0) {
            next_stats_display = now + Modes.stats;
        } else {
            add_stats(&Modes.stats_periodic, &Modes.stats_current, &Modes.stats_periodic);
            display_stats(&Modes.stats_periodic);
            reset_stats(&Modes.stats_periodic);

            next_stats_display += Modes.stats;
            if (next_stats_display <= now) {
                /* something has gone wrong, perhaps the system clock jumped */
                next_stats_display = now + Modes.stats;
            }
        }
    }

    if (Modes.json_dir && now >= next_json) {
        writeJsonToFile("aircraft.json", generateAircraftJson);
        next_json = now + Modes.json_interval;
    }

    if (now >= next_history) {
        int rewrite_receiver_json = (Modes.json_dir && Modes.json_aircraft_history[HISTORY_SIZE-1].content == NULL);

        free(Modes.json_aircraft_history[Modes.json_aircraft_history_next].content); // might be NULL, that's OK.
        Modes.json_aircraft_history[Modes.json_aircraft_history_next].content =
            generateAircraftJson("/data/aircraft.json", &Modes.json_aircraft_history[Modes.json_aircraft_history_next].clen);

        if (Modes.json_dir) {
            char filebuf[PATH_MAX];
            snprintf(filebuf, PATH_MAX, "history_%d.json", Modes.json_aircraft_history_next);
            writeJsonToFile(filebuf, generateHistoryJson);
        }

        Modes.json_aircraft_history_next = (Modes.json_aircraft_history_next+1) % HISTORY_SIZE;

        if (rewrite_receiver_json)
            writeJsonToFile("receiver.json", generateReceiverJson); // number of history entries changed

        next_history = now + HISTORY_INTERVAL;
    }
}

//
//=========================================================================
//
int verbose_device_search(char *s)
{
        int i, device_count, device, offset;
        char *s2;
        char vendor[256], product[256], serial[256];
        device_count = rtlsdr_get_device_count();
        if (!device_count) {
                fprintf(stderr, "No supported devices found.\n");
                return -1;
        }
        fprintf(stderr, "Found %d device(s):\n", device_count);
        for (i = 0; i < device_count; i++) {
                rtlsdr_get_device_usb_strings(i, vendor, product, serial);
                fprintf(stderr, "  %d:  %s, %s, SN: %s\n", i, vendor, product, serial);
        }
        fprintf(stderr, "\n");
        /* does string look like raw id number */
        device = (int)strtol(s, &s2, 0);
        if (s2[0] == '\0' && device >= 0 && device < device_count) {
                fprintf(stderr, "Using device %d: %s\n",
                        device, rtlsdr_get_device_name((uint32_t)device));
                return device;
        }
        /* does string exact match a serial */
        for (i = 0; i < device_count; i++) {
                rtlsdr_get_device_usb_strings(i, vendor, product, serial);
                if (strcmp(s, serial) != 0) {
                        continue;}
                device = i;
                fprintf(stderr, "Using device %d: %s\n",
                        device, rtlsdr_get_device_name((uint32_t)device));
                return device;
        }
        /* does string prefix match a serial */
        for (i = 0; i < device_count; i++) {
                rtlsdr_get_device_usb_strings(i, vendor, product, serial);
                if (strncmp(s, serial, strlen(s)) != 0) {
                        continue;}
                device = i;
                fprintf(stderr, "Using device %d: %s\n",
                        device, rtlsdr_get_device_name((uint32_t)device));
                return device;
        }
        /* does string suffix match a serial */
        for (i = 0; i < device_count; i++) {
                rtlsdr_get_device_usb_strings(i, vendor, product, serial);
                offset = strlen(serial) - strlen(s);
                if (offset < 0) {
                        continue;}
                if (strncmp(s, serial+offset, strlen(s)) != 0) {
                        continue;}
                device = i;
                fprintf(stderr, "Using device %d: %s\n",
                        device, rtlsdr_get_device_name((uint32_t)device));
                return device;
        }
        fprintf(stderr, "No matching devices found.\n");
        return -1;
}
//
//=========================================================================
//
int main(int argc, char **argv) {
    int j;

#ifdef SDRPLAY
    cbFns.StreamACbFn = sdrplayCallbackA;
    cbFns.StreamBCbFn = sdrplayCallbackB;
    cbFns.EventCbFn = sdrplayEventCallback;
#endif

    // Set sane defaults
    modesInitConfig();

    // signal handlers:
    signal(SIGINT, sigintHandler);
    signal(SIGTERM, sigtermHandler);

    // Parse the command line options
    for (j = 1; j < argc; j++) {
        int more = j+1 < argc; // There are more arguments

        if (!strcmp(argv[j],"--device-index") && more) {
            free(Modes.dev_name);
            Modes.dev_name = strdup(argv[++j]);
            if (!Modes.dev_name) {
                fprintf(stderr, "Failed to allocate memory for --device-index\n");
                exit(1);
            }
#ifdef SDRPLAY
        } else if (!strcmp(argv[j],"--dev-sdrplay")) {
            Modes.use_sdrplay = 1; Modes.use_rtlsdr = 0;
#endif
        } else if (!strcmp(argv[j],"--gain") && more) {
            Modes.gain = (int) (atof(argv[++j])*10); // Gain is in tens of DBs
        } else if (!strcmp(argv[j],"--enable-agc")) {
            Modes.enable_agc++;
        } else if (!strcmp(argv[j],"--freq") && more) {
            Modes.freq = (int) strtoll(argv[++j],NULL,10);
        } else if (!strcmp(argv[j],"--ifile") && more) {
            free(Modes.filename);
            Modes.filename = strdup(argv[++j]);
            if (!Modes.filename) {
                fprintf(stderr, "Failed to allocate memory for --ifile\n");
                exit(1);
            }
            Modes.use_sdrplay = 0; Modes.use_rtlsdr = 0;
        } else if (!strcmp(argv[j],"--iformat") && more) {
            ++j;
            if (!strcasecmp(argv[j], "uc8")) {
                Modes.input_format = INPUT_UC8;
            } else if (!strcasecmp(argv[j], "sc16")) {
                Modes.input_format = INPUT_SC16;
            } else if (!strcasecmp(argv[j], "sc16q11")) {
                Modes.input_format = INPUT_SC16Q11;
            } else {
                fprintf(stderr, "Input format '%s' not understood (supported values: UC8, SC16, SC16Q11)\n",
                        argv[j]);
                exit(1);
            }
        } else if (!strcmp(argv[j],"--dcfilter")) {
            Modes.dc_filter = 1;
        } else if (!strcmp(argv[j],"--measure-noise")) {
            Modes.measure_noise = 1;
        } else if (!strcmp(argv[j],"--fix")) {
            Modes.nfix_crc = 1;
        } else if (!strcmp(argv[j],"--no-fix")) {
            Modes.nfix_crc = 0;
            Modes.fix_soft2 = 0;
        } else if (!strcmp(argv[j],"--fix-soft2")) {
            Modes.fix_soft2 = 1;
        } else if (!strcmp(argv[j],"--no-fix-soft2")) {
            Modes.fix_soft2 = 0;
        } else if (!strcmp(argv[j],"--no-crc-check")) {
            Modes.check_crc = 0;
        } else if (!strcmp(argv[j],"--phase-enhance")) {
            Modes.phase_enhance = 1;
        } else if (!strcmp(argv[j],"--raw")) {
            Modes.raw = 1;
        } else if (!strcmp(argv[j],"--net")) {
            Modes.net = 1;
        } else if (!strcmp(argv[j],"--modeac")) {
            Modes.mode_ac = 1;
        } else if (!strcmp(argv[j],"--net-beast")) {
            fprintf(stderr, "--net-beast ignored, use --net-bo-port to control where Beast output is generated\n");
        } else if (!strcmp(argv[j],"--net-only")) {
            Modes.net = 1;
            Modes.net_only = 1;
       } else if (!strcmp(argv[j],"--net-heartbeat") && more) {
            Modes.net_heartbeat_interval = (uint64_t)(1000 * atof(argv[++j]));
       } else if (!strcmp(argv[j],"--net-ro-size") && more) {
            Modes.net_output_flush_size = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--net-ro-rate") && more) {
            Modes.net_output_flush_interval = 1000 * atoi(argv[++j]) / 15; // backwards compatibility
        } else if (!strcmp(argv[j],"--net-ro-interval") && more) {
            Modes.net_output_flush_interval = (uint64_t)(1000 * atof(argv[++j]));
        } else if (!strcmp(argv[j],"--net-ro-port") && more) {
            free(Modes.net_output_raw_ports);
            Modes.net_output_raw_ports = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-ri-port") && more) {
            free(Modes.net_input_raw_ports);
            Modes.net_input_raw_ports = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-bo-port") && more) {
            free(Modes.net_output_beast_ports);
            Modes.net_output_beast_ports = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-bi-port") && more) {
            free(Modes.net_input_beast_ports);
            Modes.net_input_beast_ports = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-bind-address") && more) {
            free(Modes.net_bind_address);
            Modes.net_bind_address = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-http-port") && more) {
            free(Modes.net_http_ports);
            Modes.net_http_ports = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-sbs-port") && more) {
            free(Modes.net_output_sbs_ports);
            Modes.net_output_sbs_ports = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--net-buffer") && more) {
            Modes.net_sndbuf_size = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--net-verbatim")) {
            Modes.net_verbatim = 1;
        } else if (!strcmp(argv[j],"--net-send-all")) {
            Modes.net_send_all = 1;
        } else if (!strcmp(argv[j],"--forward-mlat")) {
            Modes.forward_mlat = 1;
        } else if (!strcmp(argv[j],"--onlyaddr")) {
            Modes.onlyaddr = 1;
        } else if (!strcmp(argv[j],"--metric")) {
            Modes.metric = 1;
        } else if (!strcmp(argv[j],"--hae")) {
            Modes.use_hae = 1;
        } else if (!strcmp(argv[j],"--aggressive")) {
#ifdef ALLOW_AGGRESSIVE
            Modes.nfix_crc = MODES_MAX_BITERRORS;
#else
            fprintf(stderr, "warning: --aggressive not supported in this build, option ignored.\n");
#endif
        } else if (!strcmp(argv[j],"--interactive")) {
            Modes.interactive = Modes.throttle = 1;
        } else if (!strcmp(argv[j],"--throttle")) {
            Modes.throttle = 1;
        } else if (!strcmp(argv[j],"--interactive-rows") && more) {
            Modes.interactive_rows = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--interactive-ttl") && more) {
            Modes.interactive_display_ttl = (uint64_t)(1000 * atof(argv[++j]));
        } else if (!strcmp(argv[j],"--lat") && more) {
            Modes.fUserLat = atof(argv[++j]);
        } else if (!strcmp(argv[j],"--lon") && more) {
            Modes.fUserLon = atof(argv[++j]);
        } else if (!strcmp(argv[j],"--max-range") && more) {
            Modes.maxRange = atof(argv[++j]) * 1852.0; // convert to metres
        } else if (!strcmp(argv[j],"--debug") && more) {
            char *f = argv[++j];
            while(*f) {
                switch(*f) {
                case 'D': Modes.debug |= MODES_DEBUG_DEMOD; break;
                case 'd': Modes.debug |= MODES_DEBUG_DEMODERR; break;
                case 'C': Modes.debug |= MODES_DEBUG_GOODCRC; break;
                case 'c': Modes.debug |= MODES_DEBUG_BADCRC; break;
                case 'p': Modes.debug |= MODES_DEBUG_NOPREAMBLE; break;
                case 'n': Modes.debug |= MODES_DEBUG_NET; break;
                case 'j': Modes.debug |= MODES_DEBUG_JS; break;
                default:
                    fprintf(stderr, "Unknown debugging flag: %c\n", *f);
                    exit(1);
                    break;
                }
                f++;
            }
        } else if (!strcmp(argv[j],"--stats")) {
            if (!Modes.stats)
                Modes.stats = (uint64_t)1 << 60; // "never"
        } else if (!strcmp(argv[j],"--stats-range")) {
            Modes.stats_range_histo = 1;
        } else if (!strcmp(argv[j],"--stats-every") && more) {
            Modes.stats = (uint64_t) (1000 * atof(argv[++j]));
        } else if (!strcmp(argv[j],"--snip") && more) {
            snipMode(atoi(argv[++j]));
            exit(0);
        } else if (!strcmp(argv[j],"--help")) {
            showHelp();
            exit(0);
        } else if (!strcmp(argv[j],"--help-all")) {
            showHelpAll();
            exit(0);
        } else if (!strcmp(argv[j],"--ppm") && more) {
            Modes.ppm_error = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--quiet")) {
            Modes.quiet = 1;
        } else if (!strcmp(argv[j],"--show-only") && more) {
            Modes.show_only = (uint32_t) strtoul(argv[++j], NULL, 16);
        } else if (!strcmp(argv[j],"--mlat")) {
            Modes.mlat = 1;
        } else if (!strcmp(argv[j],"--interactive-rtl1090")) {
            Modes.interactive = 1;
            Modes.interactive_rtl1090 = 1;
        } else if (!strcmp(argv[j],"--soft2-8m") && more) {
            const char *mode = argv[++j];
            const char *suffix = NULL;
            Modes.soft2_shape = 0;
            if (!strcmp(mode, "phys6")) {
                Modes.soft2_shape = 3;
                Modes.soft2_candidates = 6;
            } else {
                if (!strncmp(mode, "margin", 6)) {
                    suffix = mode + 6;
                } else if (!strncmp(mode, "shape", 5)) {
                    suffix = mode + 5;
                    Modes.soft2_shape = 1;
                } else if (!strncmp(mode, "overlap", 7)) {
                    suffix = mode + 7;
                    Modes.soft2_shape = 2;
                }
                if (!strcmp(mode, "legacy")) {
                    Modes.soft2_candidates = 0;
                } else if (suffix && strlen(suffix) == 1 && strchr("456", *suffix)) {
                    Modes.soft2_candidates = *suffix - '0';
                } else {
                    fprintf(stderr, "Invalid --soft2-8m (expected legacy, margin4/5/6, shape4/5/6, overlap4/5/6 or phys6)\n");
                    exit(1);
                }
            }
        } else if (!strcmp(argv[j],"--soft1-guard")) {
            Modes.soft1_guard = 1;
        } else if (!strcmp(argv[j],"--no-soft1-guard")) {
            Modes.soft1_guard = 0;
        } else if (!strcmp(argv[j],"--filter-8m") && more) {
            const char *name = argv[++j];
            if (!strcmp(name, "uniform")) Modes.filter_extra = 0;
            else if (!strcmp(name, "center2")) Modes.filter_extra = 1;
            else if (!strcmp(name, "center3")) Modes.filter_extra = 2;
            else {
                fprintf(stderr, "Invalid --filter-8m (expected uniform, center2 or center3)\n");
                return 1;
            }
        } else if (!strcmp(argv[j],"--phase-8m") && more) {
            const char *radius = argv[++j];
            if (strcmp(radius, "1") && strcmp(radius, "2")) {
                fprintf(stderr, "Invalid --phase-8m (expected 1 or 2)\n");
                return 1;
            }
            Modes.phase_wide = radius[0] == '2';
        } else if (!strcmp(argv[j],"--stats-8m")) {
            Modes.stats_8m = 1;
        } else if (!strcmp(argv[j],"--preamble-single")) {
            Modes.preamble_single = 1;
        } else if (!strcmp(argv[j],"--no-preamble-single")) {
            Modes.preamble_single = 0;
        } else if (!strcmp(argv[j],"--preamble-contrast") && more) {
            char *endptr = NULL;
            const char *arg = argv[++j];
            long val = strtol(arg, &endptr, 10);
            if (*arg == '\0' || (endptr && *endptr != '\0') ||
                val < D8M_PREAMBLE_CONTRAST_MIN || val > D8M_PREAMBLE_CONTRAST_MAX) {
                fprintf(stderr, "Invalid value '%s' for --preamble-contrast (expected %d..%d percent, default %d).\n\n",
                        arg, D8M_PREAMBLE_CONTRAST_MIN, D8M_PREAMBLE_CONTRAST_MAX,
                        D8M_PREAMBLE_CONTRAST_DEFAULT);
                showHelp();
                exit(1);
            }
            Modes.preamble_contrast = (int)val;
        } else if (!strcmp(argv[j],"--preamble-contrast-adaptive")) {
            Modes.preamble_contrast_adaptive = 1;
        } else if (!strcmp(argv[j],"--no-preamble-contrast-adaptive")) {
            Modes.preamble_contrast_adaptive = 0;
        } else if (!strcmp(argv[j],"--weak-detect") && more) {
            const char *mode = argv[++j];
            if (!strcmp(mode, "none")) Modes.weak_detect = 0;
            else if (!strcmp(mode, "p5_iq_hybrid")) Modes.weak_detect = 1;
            else {
                fprintf(stderr, "Invalid value '%s' for --weak-detect (expected none or p5_iq_hybrid).\n\n", mode);
                return 1;
            }
        } else if (!strcmp(argv[j],"--demod") && more) {
            const char *dm = argv[++j];
            if (!strcmp(dm, "v2")) {
                Modes.demod_v2_select = 1;
                if (Modes.v2_arch == V2_ARCH_NONE)
                    Modes.v2_arch = V2_ARCH_A5_SIC_RFMEM;
            } else if (!strcmp(dm, "v1")) {
                Modes.demod_v2_select = 0;
                Modes.v2_arch = V2_ARCH_NONE;
            } else {
                fprintf(stderr, "Invalid value '%s' for --demod (expected v2 or v1).\n\n", dm);
                return 1;
            }
        } else if (!strcmp(argv[j],"--v2-arch") && more) {
            const char *a = argv[++j];
            if (!strcmp(a, "none")) {
                Modes.demod_v2_select = 0;
                Modes.v2_arch = V2_ARCH_NONE;
            } else if (!strcmp(a, "a1")) {
                Modes.demod_v2_select = 1;
                Modes.v2_arch = V2_ARCH_A1_COHCHIP;
            } else if (!strcmp(a, "a2")) {
                Modes.demod_v2_select = 1;
                Modes.v2_arch = V2_ARCH_A2_DIFFPRE;
            } else if (!strcmp(a, "a3")) {
                Modes.demod_v2_select = 1;
                Modes.v2_arch = V2_ARCH_A3_SUBBAND;
            } else if (!strcmp(a, "a4")) {
                Modes.demod_v2_select = 1;
                Modes.v2_arch = V2_ARCH_A4_PHASETRK;
            } else if (!strcmp(a, "a5")) {
                Modes.demod_v2_select = 1;
                Modes.v2_arch = V2_ARCH_A5_SIC_RFMEM;
            } else if (!strcmp(a, "a6")) {
                Modes.demod_v2_select = 1;
                Modes.v2_arch = V2_ARCH_A6_FUSION;
            } else {
                fprintf(stderr, "Invalid value '%s' for --v2-arch (expected none, a1, a2, a3, a4, a5, or a6).\n\n", a);
                return 1;
            }
        } else if (!strcmp(argv[j],"--v2-rate") && more) {
            Modes.v2_rate = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--v2-no-soft")) {
            Modes.v2_no_soft = 1;
        } else if (!strcmp(argv[j],"--v2-soft-quality") && more) {
            char *endptr = NULL;
            const char *arg = argv[++j];
            long val = strtol(arg, &endptr, 10);
            if (*arg == '\0' || (endptr && *endptr != '\0') || val < 0 || val > 1000) {
                fprintf(stderr, "Invalid value '%s' for --v2-soft-quality (expected 0..1000, default %d).\n\n",
                        arg, V2_SOFT_QUALITY_DEFAULT);
                showHelp();
                exit(1);
            }
            Modes.v2_soft_quality = (int)val;
        } else if (!strcmp(argv[j],"--v2-no-sic")) {
            Modes.v2_no_sic = 1;
        } else if (!strcmp(argv[j],"--v2-no-rfmem")) {
            Modes.v2_no_rfmem = 1;
        } else if (!strcmp(argv[j],"--v2-no-diffpre")) {
            Modes.v2_no_diffpre = 1;
        } else if (!strcmp(argv[j],"--v2-no-chirp")) {
            Modes.v2_no_chirp = 1;
        } else if (!strcmp(argv[j],"--v2-stats")) {
            Modes.v2_stats = 1;
        } else if (!strcmp(argv[j],"--v2-frame-log") && more) {
            Modes.v2_frame_log = argv[++j];
        } else if (!strcmp(argv[j],"--position-confirm") && more) {
            char *endptr = NULL;
            const char *arg = argv[++j];
            long val = strtol(arg, &endptr, 10);
            if (*arg == '\0' || (endptr && *endptr != '\0') ||
                val < 1 || val > TRACK_CONFIRM_MAX) {
                fprintf(stderr, "Invalid value '%s' for --position-confirm (expected 1..%d, default %d).\n\n",
                        arg, TRACK_CONFIRM_MAX, TRACK_CONFIRM_DEFAULT);
                showHelp();
                exit(1);
            }
            Modes.position_confirm = (int)val;
        } else if (!strcmp(argv[j],"--debug-alt")) {
            Modes.debug_alt = 1;
        } else if (!strcmp(argv[j],"--oversample")) {
            Modes.oversample = 1;
#ifdef SDRPLAY
        } else if (!strcmp(argv[j], "--ifMode") && more) {
            Modes.ifMode = atoi(argv[++j]);
        } else if (!strcmp(argv[j], "--bwMode") && more) {
            Modes.bwMode = atoi(argv[++j]);
        } else if (!strcmp(argv[j], "--enable-biasT")) {
            Modes.enable_biasT = 1;
        } else if (!strcmp(argv[j], "--disable-broadcast-notch")) {
            Modes.disableBroadcastNotch = 1;
        } else if (!strcmp(argv[j], "--disable-dab-notch")) {
            Modes.disableDabNotch = 1;
        } else if (!strcmp(argv[j], "--rsp2-antenna-portA")) {
            Modes.antenna_port = sdrplay_api_Rsp2_ANTENNA_A;
        } else if (!strcmp(argv[j], "--rspdx-antenna-portA")) {
            Modes.Dxantenna_port = sdrplay_api_RspDx_ANTENNA_A;
        } else if (!strcmp(argv[j], "--rspduo-tuner1")) {
            Modes.tuner = sdrplay_api_Tuner_A;
        } else if (!strcmp(argv[j], "--adsbMode") && more) {
            char *endptr = NULL;
            const char *arg = argv[++j];
            long val = strtol(arg, &endptr, 10);
            if (*arg == '\0' || (endptr && *endptr != '\0') || val < 0 || val > 3) {
                fprintf(stderr, "Invalid value '%s' for --adsbMode (expected 0, 1, 2, or 3).\n\n", arg);
                showHelp();
                exit(1);
            }
            Modes.adsbMode = (int)val;
            Modes.adsbModeExplicit = 1;
        } else if (!strcmp(argv[j], "--rsp-lna-state") && more) {
            char *endptr = NULL;
            const char *arg = argv[++j];
            long val = strtol(arg, &endptr, 10);
            if (*arg == '\0' || (endptr && *endptr != '\0') || val < 0 || val > 18) {
                fprintf(stderr, "Invalid value '%s' for --rsp-lna-state (expected 0..18; exact max depends on RSP model at 1090 MHz).\n\n", arg);
                showHelp();
                exit(1);
            }
            Modes.rsp_lna_state = (int)val;
            Modes.rsp_lna_state_explicit = 1;
        } else if (!strcmp(argv[j], "--rsp-ifgr") && more) {
            char *endptr = NULL;
            const char *arg = argv[++j];
            long val = strtol(arg, &endptr, 10);
            if (*arg == '\0' || (endptr && *endptr != '\0') || val < RSP_IFGR_MIN || val > RSP_IFGR_MAX) {
                fprintf(stderr, "Invalid value '%s' for --rsp-ifgr (expected %d..%d).\n\n",
                        arg, RSP_IFGR_MIN, RSP_IFGR_MAX);
                showHelp();
                exit(1);
            }
            Modes.rsp_ifgr = (int)val;
            Modes.rsp_ifgr_explicit = 1;
        } else if (!strcmp(argv[j], "--rsp-gain-mode") && more) {
            const char *arg = argv[++j];
            if (!strcmp(arg, "manual")) {
                Modes.rsp_gain_mode = RSP_GAIN_MODE_MANUAL;
            } else if (!strcmp(arg, "auto")) {
                Modes.rsp_gain_mode = RSP_GAIN_MODE_AUTO;
            } else if (!strcmp(arg, "auto-dynamic")) {
                Modes.rsp_gain_mode = RSP_GAIN_MODE_AUTO_DYNAMIC;
            } else {
                fprintf(stderr, "Invalid value '%s' for --rsp-gain-mode (expected 'manual', 'auto', or 'auto-dynamic').\n\n", arg);
                showHelp();
                exit(1);
            }
            Modes.rsp_gain_mode_explicit = 1;
        } else if (!strcmp(argv[j], "--rspduo-single")) {
            Modes.mode = sdrplay_api_RspDuoMode_Single_Tuner;
        } else if (!strcmp(argv[j], "--rsp-device-serNo")) {
            if (argv[j + 1] != NULL)
            {
                Modes.device_serno = strdup(argv[++j]);
            }
#endif
        } else if (!strcmp(argv[j], "--html-dir") && more) {
            Modes.html_dir = strdup(argv[++j]);
#ifndef _WIN32
        } else if (!strcmp(argv[j], "--write-json") && more) {
            Modes.json_dir = strdup(argv[++j]);
        } else if (!strcmp(argv[j], "--write-json-every") && more) {
            Modes.json_interval = (uint64_t)(1000 * atof(argv[++j]));
            if (Modes.json_interval < 100) // 0.1s
                Modes.json_interval = 100;
        } else if (!strcmp(argv[j], "--json-location-accuracy") && more) {
            Modes.json_location_accuracy = atoi(argv[++j]);
#endif
        } else {
            fprintf(stderr,
                "Unknown or not enough arguments for option '%s'.\n"
                "Use --help for the main options or --help-all for the complete list.\n",
                argv[j]);
            exit(1);
        }
    }

#ifdef _WIN32
    // Try to comply with the Copyright license conditions for binary distribution
    if (!Modes.quiet) {showCopyright();}
#endif

#ifndef _WIN32
    // Setup for SIGWINCH for handling lines
    if (Modes.interactive) {signal(SIGWINCH, sigWinchCallback);}
#endif

    if (Modes.mode_ac && Modes.oversample) {
        fprintf(stderr,
                "Warning: --modeac is currently ignored when --oversample is used;\n"
                "         no ModeA/C messages will be decoded.\n");
    }

    // Initialization
    log_with_timestamp("%s %s starting up.", MODES_DUMP1090_VARIANT, MODES_DUMP1090_VERSION);
    modesInit();

    if (Modes.net_only)
    {
        fprintf(stderr,"Net-only mode, no SDR device or file open.\n");
    } 
    else if (Modes.filename == NULL)
    {
        if (Modes.use_rtlsdr)   // SDRplay init left till later
        {
            if (modesInitRTLSDR() < 0)
            {
                exit(1);
            }
        }
    } else {
        if (Modes.filename[0] == '-' && Modes.filename[1] == '\0') {
            Modes.fd = STDIN_FILENO;
        } else if ((Modes.fd = open(Modes.filename,
#ifdef _WIN32
                                    (O_RDONLY | O_BINARY)
#else
                                    (O_RDONLY)
#endif
                                    )) == -1) {
            perror("Opening data file");
            exit(1);
        }
    }
    if (Modes.net) modesInitNet();

    if (Modes.v2_frame_log && v2_open_frame_log(Modes.v2_frame_log) < 0) {
        perror("Opening V2 frame log");
        exit(1);
    }

    // init stats:
    Modes.stats_current.start = Modes.stats_current.end =
        Modes.stats_alltime.start = Modes.stats_alltime.end =
        Modes.stats_periodic.start = Modes.stats_periodic.end =
        Modes.stats_5min.start = Modes.stats_5min.end =
        Modes.stats_15min.start = Modes.stats_15min.end = mstime();

    for (j = 0; j < 15; ++j)
        Modes.stats_1min[j].start = Modes.stats_1min[j].end = Modes.stats_current.start;

    // write initial json files so they're not missing
    writeJsonToFile("receiver.json", generateReceiverJson);
    writeJsonToFile("stats.json", generateStatsJson);
    writeJsonToFile("aircraft.json", generateAircraftJson);

    // If the user specifies --net-only, just run in order to serve network
    // clients without reading data from the RTL device
    if (Modes.net_only) {
        while (!Modes.exit) {
            struct timespec start_time;

            start_cpu_timing(&start_time);
            backgroundTasks();
            end_cpu_timing(&start_time, &Modes.stats_current.background_cpu);

            usleep(100000);
        }
    }
    else
    {
        // Create the thread that will read the data from the device.
        // SDRplay stream_init creates it's own thread which immediately becomes active, which is why it is left this late to invoke it.

        pthread_mutex_lock(&Modes.data_mutex);

        int reader_error = pthread_create(&Modes.reader_thread, NULL, readerThreadEntryPoint, NULL);
        if (reader_error) {
            fprintf(stderr, "Cannot start input thread: %s\n", strerror(reader_error));
            Modes.input_error = 1;
            Modes.exit = 1;
        }


        while (Modes.exit == 0) {
            struct timespec start_time;

            if (Modes.first_free_buffer == Modes.first_filled_buffer) {
                /* wait for more data.
                 * we should be getting data every 50-60ms. wait for max 100ms before we give up and do some background work.
                 * this is fairly aggressive as all our network I/O runs out of the background work!
                 */

                struct timespec ts;
                clock_gettime(CLOCK_REALTIME, &ts);
                ts.tv_nsec += 100000000;
                normalize_timespec(&ts);

                pthread_cond_timedwait(&Modes.data_cond, &Modes.data_mutex, &ts); // This unlocks Modes.data_mutex, and waits for Modes.data_cond
            }

            // Modes.data_mutex is locked, and possibly we have data.

            // copy out reader CPU time and reset it
            add_timespecs(&Modes.reader_cpu_accumulator, &Modes.stats_current.reader_cpu, &Modes.stats_current.reader_cpu);
            Modes.reader_cpu_accumulator.tv_sec = 0;
            Modes.reader_cpu_accumulator.tv_nsec = 0;

            if (Modes.first_free_buffer != Modes.first_filled_buffer) {
                // FIFO is not empty, process one buffer.

                struct mag_buf *buf;

                start_cpu_timing(&start_time);
                buf = &Modes.mag_buffers[Modes.first_filled_buffer];

                // Process data after releasing the lock, so that the capturing
                // thread can read data while we perform computationally expensive
                // stuff at the same time.
                pthread_mutex_unlock(&Modes.data_mutex);

                if (Modes.v2_arch > 0) {
                    demodulate_v2(buf);
                } else if (Modes.oversample) {
                    if (Modes.use_rtlsdr)
                        demodulate2400(buf);
                    else
                        demodulate8000(buf);
                } else {
                    demodulate2000(buf);
                }


                Modes.stats_current.samples_processed += buf->length;
                Modes.stats_current.samples_dropped += buf->dropped;
                end_cpu_timing(&start_time, &Modes.stats_current.demod_cpu);

                // Mark the buffer we just processed as completed.
                pthread_mutex_lock(&Modes.data_mutex);
                Modes.first_filled_buffer = (Modes.first_filled_buffer + 1) % MODES_MAG_BUFFERS;
                pthread_cond_signal(&Modes.data_cond);
                pthread_mutex_unlock(&Modes.data_mutex);
            } else {
                // Nothing to process this time around.
                pthread_mutex_unlock(&Modes.data_mutex);
            }

            start_cpu_timing(&start_time);
            backgroundTasks();
            end_cpu_timing(&start_time, &Modes.stats_current.background_cpu);

            pthread_mutex_lock(&Modes.data_mutex);
        }

        // The file reader may be asleep on a full FIFO when a signal arrives.
        pthread_cond_broadcast(&Modes.data_cond);
        pthread_mutex_unlock(&Modes.data_mutex);

        if (!reader_error)
            pthread_join(Modes.reader_thread, NULL);


        pthread_cond_destroy(&Modes.data_cond);     // Thread cleanup - only after the reader thread is dead!
        pthread_mutex_destroy(&Modes.data_mutex);
        pthread_cond_destroy(&Modes.exit_cond);
        pthread_mutex_destroy(&Modes.exit_mutex);
    }

    // If --stats were given, print statistics
    if (Modes.stats) {
        display_total_stats();
        writeJsonToFile("stats.json", generateStatsJson);
    }
    if (Modes.v2_stats && Modes.v2_arch > 0) {
        v2_print_stats();
    }
    int frame_log_error = v2_close_frame_log();
    if (frame_log_error)
        log_with_timestamp("Error: could not write the whole V2 frame log.");

    cleanup_converter(Modes.converter_state);
    modesChecksumCleanup();
    for (j = 0; j < MODES_MAG_BUFFERS; ++j) {
        free(Modes.mag_buffers[j].iq_data);
        Modes.mag_buffers[j].iq_data = NULL;
    }
    free(Modes.dev_name);
    Modes.dev_name = NULL;
    free(Modes.filename);
    Modes.filename = NULL;
    if (Modes.input_error || Modes.json_write_error || frame_log_error) {
        log_with_timestamp("Exiting with errors.");
        return 1;
    }
    log_with_timestamp("Normal exit.");

//#ifndef _WIN32
//    pthread_exit(0);
//#else
    return 0;
//#endif
}
//
//=========================================================================
//


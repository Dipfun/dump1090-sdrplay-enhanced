// Part of dump1090, a Mode S message decoder for SDR devices.
//
// input_failure_test.c: Startup and cleanup failure-path test harness.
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
static int fail_thread;
#define pthread_create(t,a,f,p) (fail_thread ? EAGAIN : pthread_create(t,a,f,p))
#define main dump1090_program_main
#include "dump1090.c"
#undef main

#ifdef SDRPLAY
static const char *stage;
static char events[32];
static unsigned nevents;
static sdrplay_api_ErrT step(char id)
{
    if (nevents >= sizeof(events)-1) abort();
    events[nevents++] = id;
    return stage[strlen(stage)-1] == id ? sdrplay_api_Fail : sdrplay_api_Success;
}

sdrplay_api_ErrT sdrplay_api_Open(void) { return step('O'); }
sdrplay_api_ErrT sdrplay_api_Close(void) { return step('C'); }
sdrplay_api_ErrT sdrplay_api_ApiVersion(float *v) { *v = 3.15f; return step('V'); }
sdrplay_api_ErrT sdrplay_api_LockDeviceApi(void) { return step('L'); }
sdrplay_api_ErrT sdrplay_api_UnlockDeviceApi(void) { return step('U'); }
sdrplay_api_ErrT sdrplay_api_GetDevices(sdrplay_api_DeviceT *d, unsigned *n, unsigned max)
{
    if (max < 2) abort();
    *n = (*stage == 'I' || *stage == '2') ? 2 : 1;
    d[0].hwVer = SDRPLAY_RSP1B_ID;
    return step('D');
}
sdrplay_api_ErrT sdrplay_api_SelectDevice(sdrplay_api_DeviceT *d)
{ (void)d; return step('S'); }
sdrplay_api_ErrT sdrplay_api_ReleaseDevice(sdrplay_api_DeviceT *d)
{ (void)d; return step('R'); }
sdrplay_api_ErrT sdrplay_api_GetDeviceParams(HANDLE h, sdrplay_api_DeviceParamsT **p)
{
    static sdrplay_api_DeviceParamsT params;
    static sdrplay_api_RxChannelParamsT channel;
    (void)h;
    params.rxChannelA = &channel;
    *p = &params;
    return step('P');
}
sdrplay_api_ErrT sdrplay_api_Init(HANDLE h, sdrplay_api_CallbackFnsT *cb, void *ctx)
{ (void)h; (void)cb; (void)ctx; return step('A'); }
sdrplay_api_ErrT sdrplay_api_Update(HANDLE h, sdrplay_api_TunerSelectT t,
                                  sdrplay_api_ReasonForUpdateT r, sdrplay_api_ReasonForUpdateExtension1T e)
{ (void)h; (void)t; (void)r; (void)e; return step('F'); }
sdrplay_api_ErrT sdrplay_api_Uninit(HANDLE h) { (void)h; return step('X'); }
#endif

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "thread")) {
        fail_thread = 1;
        char *args[] = {"dump1090", "--ifile", "/dev/null", "--oversample", NULL};
        return !(dump1090_program_main(4, args) == 1 && Modes.input_error);
    }
#ifdef SDRPLAY
    if (argc == 3) {
        stage = argv[1];
        char *args[] = {"dump1090", "--dev-sdrplay", "--oversample", NULL};
        int rc = dump1090_program_main(3, args);
        if (rc == 1 && Modes.input_error && !strcmp(events, argv[2])) return 0;
        fprintf(stderr, "Stage %s returned %d with API order %s, expected 1 and %s\n",
                stage, rc, events, argv[2]);
    }
#endif
    return 1;
}

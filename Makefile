# Modifications: 2026-12-25 to 2027-01-02 by Dipfun (see CHANGELOG.md).
#
# When building a package or installing otherwise in the system, make
# sure that the variable PREFIX is defined, e.g. make PREFIX=/usr/local
#
PROGNAME=dump1090
SDRPLAY?=1
DUMP1090_VERSION?=V2.1

# Path to rtlsdr library (set PKG_CONFIG_PATH in environment if librtlsdr.pc is in a custom location)
LIBS_RTL=`pkg-config --libs librtlsdr`

ifndef DUMP1090_VERSION
DUMP1090_VERSION=$(shell git describe --tags --match=v*)
endif

ifdef PREFIX
BINDIR=$(PREFIX)/bin
SHAREDIR=$(PREFIX)/share/$(PROGNAME)
EXTRACFLAGS=-DHTMLPATH=\"$(SHAREDIR)\"
endif

ifneq ($(filter-out 0,$(SDRPLAY)),)
SDRPLAY_CFLAGS=-DSDRPLAY
SDRPLAY_LIBS+=-lsdrplay_api
# path to API files
# the following is for building on Windows under CygWin
# uncomment as necessary
#SDRPLAY_LIBS+=-L"/cygdrive/c/program files/sdrplay/api/x86"
#SDRPLAY_CFLAGS+=-I"/cygdrive/c/program files/sdrplay/api/inc"
endif

CPPFLAGS+=-fcommon
CPPFLAGS+=-DMODES_DUMP1090_VERSION=\"$(DUMP1090_VERSION)\"
CFLAGS+= -O2 -g -Wall -Werror -W
CFLAGS+=$(SDRPLAY_CFLAGS)
LIBS=$(SDRPLAY_LIBS) $(LIBS_RTL) -lpthread -lm -lrtlsdr
CC=gcc

UNAME := $(shell uname)
UNAME_M := $(shell uname -m)

# Portable V2 DSP flags: -O3 -ffast-math enables NEON auto-vectorization on ARM64
# (Raspberry Pi 4) and AVX2 on capable x86_64 hosts; override via V2_SIMD_FLAGS=.
V2_CFLAGS ?= -O3 -ffast-math
ifeq ($(UNAME_M), x86_64)
ifneq ($(shell grep -qw avx2 /proc/cpuinfo 2>/dev/null && echo 1),)
V2_SIMD_FLAGS ?= -mavx2
endif
endif

ifeq ($(UNAME), Linux)
LIBS+=-lrt
CFLAGS+=-std=c11 -D_DEFAULT_SOURCE
endif
ifeq ($(UNAME), Darwin)
UNAME_R := $(shell uname -r)
ifeq ($(shell expr "$(UNAME_R)" : '1[012345]\.'),3)
CFLAGS+=-std=c11 -DMISSING_GETTIME -DMISSING_NANOSLEEP
COMPAT+=compat/clock_gettime/clock_gettime.o compat/clock_nanosleep/clock_nanosleep.o
else
# Darwin 16 (OS X 10.12) supplies clock_gettime() and clockid_t
CFLAGS+=-std=c11 -DMISSING_NANOSLEEP -DCLOCKID_T
COMPAT+=compat/clock_nanosleep/clock_nanosleep.o
endif
endif

ifeq ($(UNAME), OpenBSD)
CFLAGS+= -DMISSING_NANOSLEEP
COMPAT+= compat/clock_nanosleep/clock_nanosleep.o
endif

all: dump1090 view1090

%.o: %.c *.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -c $< -o $@

dump1090.o: CFLAGS += `pkg-config --cflags librtlsdr`
demod_v2.o: CFLAGS += $(V2_CFLAGS) $(V2_SIMD_FLAGS)

DUMP1090_COMMON_OBJS = anet.o interactive.o mode_ac.o mode_s.o net_io.o crc.o demod_2000.o demod_2400.o demod_8000.o demod_v2.o stats.o cpr.o icao_filter.o track.o send_filter.o util.o convert.o $(COMPAT)
dump1090: dump1090.o $(DUMP1090_COMMON_OBJS)
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS) 

view1090: view1090.o anet.o interactive.o mode_ac.o mode_s.o net_io.o crc.o stats.o cpr.o icao_filter.o track.o send_filter.o util.o $(COMPAT)
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS)

faup1090: faup1090.o anet.o mode_ac.o mode_s.o net_io.o crc.o stats.o cpr.o icao_filter.o track.o send_filter.o util.o $(COMPAT)
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS)

clean:
	rm -f *.o compat/clock_gettime/*.o compat/clock_nanosleep/*.o dump1090 view1090 faup1090 callback_overlap_test input_failure_test cprtests crctests demod8000tests sdrplaytests statsjsontests tracktests altitudetests demodv2tests sendfiltertests

test: dump1090 callback_overlap_test input_failure_test cprtests crctests demod8000tests sdrplaytests statsjsontests tracktests altitudetests demodv2tests sendfiltertests
	bash tools/run-tests.sh

cprtests: cpr.o cprtests.o
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -o $@ $^ -lm

crctests: crc.c crc.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -DCRCDEBUG -o $@ $<

demod8000tests: demod8000tests.o demod_8000.o mode_s.o mode_ac.o crc.o icao_filter.o track.o send_filter.o cpr.o util.o convert.o $(COMPAT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -o $@ $^ -lm

sdrplaytests: sdrplaytests.c sdrplay_config.h sdrplay_autogain.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -o $@ sdrplaytests.c -lpthread

statsjsontests: statsjsontests.o net_io.o anet.o mode_ac.o mode_s.o crc.o demod_8000.o stats.o cpr.o icao_filter.o track.o send_filter.o util.o convert.o $(COMPAT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -o $@ $^ -lpthread -lm -lrt

altitudetests: altitudetests.o $(DUMP1090_COMMON_OBJS)
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS)

demodv2tests.o: demod_v2.c
demodv2tests: demodv2tests.o $(filter-out demod_v2.o,$(DUMP1090_COMMON_OBJS))
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS)

tracktests: tracktests.c track.c send_filter.c icao_filter.c mode_s.c mode_ac.c crc.c cpr.c $(COMPAT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(EXTRACFLAGS) -DTRACK_TESTING -o $@ $^ -lm -lrt

sendfiltertests: sendfiltertests.o send_filter.o track.o icao_filter.o mode_s.o mode_ac.o crc.o cpr.o util.o $(COMPAT)
	$(CC) -o $@ $^ -lm -lrt

.PHONY: test-overlap
test-overlap: dump1090 callback_overlap_test
	./callback_overlap_test
	python3 tools/test-sc16-overlap.py --strict ./dump1090
	python3 tools/test-sc16-overlap.py --strict --demod v1 ./dump1090
	python3 tools/test-sc16-overlap.py --strict --demod v1 --weak-detect p5_iq_hybrid ./dump1090

input_failure_test: input_failure_test.o $(DUMP1090_COMMON_OBJS)
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS)

input_failure_test.o callback_overlap_test.o: dump1090.c
input_failure_test.o callback_overlap_test.o: CFLAGS += $(shell pkg-config --cflags librtlsdr)
callback_overlap_test: callback_overlap_test.o $(DUMP1090_COMMON_OBJS)
	$(CC) -o $@ $^ $(LIBS) $(LDFLAGS)

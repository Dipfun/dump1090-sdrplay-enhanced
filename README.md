# dump1090-sdrplay-enhanced

> **EXPERIMENTAL BRANCH — not a stable release.** This branch contains the proposed 8 MHz preamble detector. Validation is ongoing; use the `master` branch for the stable maintenance version. Avoid forwarding experimental output to external ADS-B feeds or MLAT until message integrity and timing have been independently validated.

An independent, unofficial continuation of [SDRplay/dump1090](https://github.com/SDRplay/dump1090), based on upstream commit `db1c518`.

## Initial maintenance update — 2026-12-25

- RSP1B and RSPdx-R2 device handling and modern GCC build fixes.
- Safer shutdown, optional SDRplay builds, and HTTP server hardening.
- Web interface and map layer updates.
- 8 MHz signal-strength/statistics reporting, Python 3 tooling, and automated tests.

For the full description of this and subsequent updates, see [CHANGELOG.md](CHANGELOG.md).

Development is AI-assisted (Google Gemini), with maintenance and hardware validation by Dipfun. This update was tested on a Raspberry Pi with an RSP1B; other configurations have not been independently hardware-tested. Experimental decoder changes are not part of this update.

## Credits and license

This project retains the original authors' copyright notices and licensing. Thanks to the original dump1090, mutability, and SDRplay developers, and to [pantgr](https://github.com/pantgr) for the upstream [RSSI proposal](https://github.com/SDRplay/dump1090/pull/15). The original SDRplay issues 16 and 17 also informed this maintenance work.

Modified files are marked with the date of the changes. The project is distributed under the GNU GPL version 2 or later; see [LICENSE](LICENSE), [COPYING](COPYING), and [license.txt](license.txt) for the full terms and retained notices. This project is not affiliated with or endorsed by SDRplay.

## Original documentation

The latest version number of this particular build of `dump1090` is `1.47`

This build supports all RSPs and requires API `3.x` which can be downloaded from the `SDRplay`

Downloads page: https://www.sdrplay.com/downloads

This build also still supports the `RTL-SDR` device and so the `RTL-SDR` library needs to be installed also.

## Build from source

    $ git clone https://github.com/Dipfun/dump1090-sdrplay-enhanced
    $ cd dump1090-sdrplay-enhanced

NOTE: BEFORE BUILDING CHECK PATHS IN THE Makefile...

PKG_CONFIG_PATH: add the path to the librtlsdr.pc file<br />
SDRPLAY_CFLAGS: If you have problems including the API header files, add the path to the API inc directory here<br />
SDRPLAY_LIBS: If you have problems with linking to the API dll, add the path here<br />

There are examples of the SDRPlay variables if building on Cygwin,n the Makefile. They may not be required if building on Linux

    $ SDRPLAY=1 make dump1090

To build on Windows, use Cygwin - note: after building under Cygwin you may need to specify the path to the API dll,
or add the API dll path to your system path. An example of how to do this on the command line is...

    $ PATH="/cygdrive/c/program files/sdrplay/api/x86":$PATH ./dump1090.exe

## Usage example 

You should specify SDRPlay at start:

    $ ./dump1090 --dev-sdrplay


-------------------------------------------------

This is a fork of mutability's version of dump1090 (https://github.com/mutability/dump1090)

This version is licensed under the GPL (v2 or later). See the file COPYING for details.

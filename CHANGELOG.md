# Changelog

## V2.1

What changes compared with V2.0.1:

- **Safer corrections:** correcting several bits now requires a minimum signal quality, adjustable with `--v2-soft-quality`. On simulated signals, this produces [fewer wrong messages](docs/validation-v2.md#results).
- **Simpler installation:** a single optional question, automatic receiver detection and a clear final message. [Five settings](docs/INSTALL.md#station-settings-optional) are enough, and `--help` now shows only the essentials (`--help-all` shows everything).
- **Check before sending:** a heavily repaired message is sent to other applications only if it agrees with recent, reliable data about the aircraft. Unconfirmed messages stay on the local map. The `--net-send-all` option sends everything. See [how the check works](docs/guide-v2.md#check-before-sending).
- **Processor load:** the decoder no longer runs repair searches whose result would be refused for lack of quality. It also forgets aircraft that have been silent for one to two minutes, instead of scanning a list that kept growing over the hours. The measurements are in the [test results](#v21-tests).
- **Repeatable decoding:** phase decoding no longer uses uninitialized memory. The same recording now always gives the same result.
- **Two advanced settings renamed:** `--position-confirm` replaces `--pos-reliable` and directly counts the agreeing positions needed before an aircraft is displayed (3 by default, same behavior as before). `--preamble-contrast` replaces `--preamble-threshold` and is given in percent (150 by default, the same value as before). The old names are no longer accepted.
- **Accuracy measurement:** the statistics separate messages by the exact number of corrected bits. The `--v2-frame-log` option records each message with its correction, so that you can [check corrected messages](docs/validation-v2.md).
- **English everywhere:** the installer, the uninstaller, the settings file and the documentation are now in English.

### V2.1 tests

On a real station (Raspberry Pi and RSP1B), the programs being compared received the same signal at the same time:

- **Reception, 13 h 15 min with no signal loss:** 23.9 million distinct messages, compared with 15.9 million for the official SDRplay program, or about 50% more. Counting only messages received intact, the difference is about 35%. The others are damaged messages that the decoder repaired. This test was run before the unnecessary repair searches were removed.
- **Processor use over the hours, same test:** at equal traffic (500 to 600 messages per second), V2.1 stayed at about 45% of one core. V2.0.1 went from 49% to 56%.
- **Unnecessary searches removed, 20 minutes:** 51.9% of one core instead of 64.7%, with exactly the same 1,417,657 messages. The official program used 30.3%.

## V2.0.1

What V2 adds compared with V1:

- **SDRplay decoding at 8 MHz:** V2 uses a new decoder, active by default at this sample rate. It uses the phase of the signal to read difficult messages again. The older decoder is still available with `--demod v1`.
- **Overlapping messages:** when two transmissions overlap, the decoder can subtract the first one and try to read the second.
- **Repair of damaged messages:** V2 can correct up to 5 bits in an ADS-B message, compared with 1 by default in V1. The `--no-fix` option turns corrections off.
- **Signal interruptions:** after losing data, the decoder restarts cleanly without mixing two pieces of signal. If the SDRplay receiver is unplugged, the program stops and reports the error.
- **Playing back recordings:** at 8 MHz, the last messages of a file are no longer missed.
- **Aircraft tracking:** as in V1, the decoder checks that successive positions are consistent, taking into account the time elapsed and the speed of movement.
- **Installation:** a single command installs or updates the program. The previous version is restored if replacing the files fails.
- **Diagnostics:** the `--v2-stats` option details the 8 MHz decoding steps when the program stops.

[Installation and first start](README.md) · [User guide](docs/guide-v2.md)

## Initial maintenance update — 2026-12-26

This is the first public maintenance update of dump1090-sdrplay-enhanced, based on the original SDRplay/dump1090 revision `db1c518`. It includes the following changes implemented with AI assistance, reviewed and tested on a Raspberry Pi with an RSP1B.

### SDRplay compatibility and reception statistics

- Handle RSP1B and RSPdx-R2 device identifiers and display the correct model names.
- Preserve compatibility with older SDRplay API headers using conditional compilation.
- Fix the spinner string initialization for GCC 15 and later (upstream issue 16).
- Add per-message RSSI reporting and accepted/rejected message statistics for the 8 MHz decoder (upstream proposal [#15](https://github.com/SDRplay/dump1090/pull/15)).
- Do not change the experimental preamble detection algorithm in this update.

### Stability, build and HTTP server

- Avoid unsafe operations in the interrupt handler and perform SDRplay cleanup after leaving the signal handler, with null checks.
- Fix shutdown handling for RTL-SDR, file-input and network-only mode.
- Make SDRplay support optional at build time and respect the existing pkg-config search path.
- Harden the built-in HTTP server's path handling and regular-file checks.
- Handle incomplete file reads and allocation failures safely.
- Add content types for additional image and font formats.

### Web interface

- Replace unavailable map layers with HTTPS-backed CARTO, OpenStreetMap and Esri options, and update the weather overlay.
- Add a responsive dark/light layout, mobile sidebar, live search and filtering.
- Add live switching between imperial and metric units.
- Improve history loading and null handling; update external links to HTTPS.

### Tooling and automated tests

- Migrate the VRS database conversion tool to Python 3.
- Add regression tests for the 8 MHz decoder and reporting.
- Add tests for CPR, CRC, offline decoding, clean shutdown and HTTP handling.
- Add a GitHub Actions workflow for builds with and without SDRplay support, plus JavaScript and Python syntax checks.

### Validation

- The public maintenance commit passed its GitHub Actions CI workflow.
- Hardware testing was performed on a Raspberry Pi with an RSP1B. This does not establish a reception improvement or guarantee compatibility with every supported model.
- The validation and comparison tools for experimental changes are not included in this release.

### Attribution

Original copyright notices and GPL v2-or-later licensing are retained. The changes were developed with Google Gemini assistance and maintained and hardware-tested by Dipfun. Upstream SDRplay issues 16 and 17 and RSSI proposal 15 informed this work.

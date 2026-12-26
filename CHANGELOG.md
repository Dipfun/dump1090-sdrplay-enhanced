# Changelog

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

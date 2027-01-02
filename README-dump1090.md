<!-- Modifications: 2026-12-31 to 2027-01-02 by Dipfun (see CHANGELOG.md). -->

Dump1090 README
===

> This technical document comes from dump1090. For the commands, default
> settings and map of dump1090-sdrplay, see the [README](README.md) and the
> [user guide](docs/guide-v2.md).

Dump 1090 is a Mode S decoder specifically designed for RTLSDR devices.

The main features are:

* Network support: TCP30003 stream (MSG5...), Raw packets, HTTP.
* Embedded HTTP server with a live map.
* Single bit errors correction using the 24 bit CRC.
* Ability to decode DF11, DF17 messages.
* Ability to decode DF formats like DF0, DF4, DF5, DF16, DF20 and DF21
  where the checksum is xored with the ICAO address by brute forcing the
  checksum field using recently seen ICAO addresses.
* Decode raw IQ samples from file (using --ifile command line switch).
* Interactive command-line interface mode where aircrafts currently detected
  are shown as a list refreshing as more data arrives.
* CPR coordinates decoding and track calculation from velocity.
* TCP server streaming and receiving raw data to/from connected clients
  (using --net).

Installation
---

See the [build instructions](README.md#install-on-raspberry-pi-os-or-debian).

Normal usage
---

To capture traffic directly from your RTL device and show the captured traffic
on standard output, just run the program without options at all:

    ./dump1090

To just output hexadecimal messages:

    ./dump1090 --raw

To run the program in interactive mode:

    ./dump1090 --interactive

To run the program in interactive mode, with networking support, and connect
with your browser to http://127.0.0.1:8080 to see live traffic:

    ./dump1090 --interactive --net --net-bind-address 127.0.0.1

Using files as source of data
---

To decode data from file, use:

    ./dump1090 --ifile /path/to/binfile

The binary file should be created using `rtl_sdr` like this (or with any other
program that is able to output 8-bit unsigned IQ samples at 2 MHz sample rate).

    rtl_sdr -f 1090000000 -s 2000000 -g 50 output.bin

The gain of 50 is an example. Adjust it for your tuner and installation.

It is possible to feed the program with data via standard input using
the --ifile option with "-" as argument.

Additional options
---

Dump1090 can be called with other command line options to set a different
gain, frequency, and so forth. For a list of options use:

    ./dump1090 --help

Reliability
---

Dump1090 uses the 24-bit CRC to check messages where applicable.
The single-bit correction logic uses precomputed CRC differences to
identify a candidate bit to correct. Use `--no-fix` to disable error
correction while retaining CRC checks.

Network server features
---

By enabling the networking support with --net Dump1090 starts listening
for clients connections on port 30002 and 30001 (you can change both the
ports if you want, see --help-all output).

Port 30002
---

Connected clients are served with data ASAP as they arrive from the device
(or from file if --ifile is used) in the raw format similar to the following:

    *8D451E8B99019699C00B0A81F36E;

Every entry is separated by a simple newline (LF character, hex 0x0A).

Port 30001
---

Port 30001 is the raw input port, and can be used to feed Dump1090 with
data in the same format as specified above, with hex messages starting with
a `*` and ending with a `;` character.

So for instance if there is another remote Dump1090 instance collecting data
it is possible to sum the output to a local Dump1090 instance doing something
like this:

    nc remote-dump1090.example.net 30002 | nc localhost 30001

It is important to note that what is received via port 30001 is also
broadcasted to clients listening to port 30002.

In general everything received from port 30001 is handled exactly like the
normal traffic from RTL devices or from file when --ifile is used.

To receive messages from local clients without a radio or file, use

    ./dump1090 --net-only --net-bind-address 127.0.0.1

Add `--interactive` to display the aircraft table.

Port 30003
---

Connected clients are served with messages in SBS1 (BaseStation) format,
similar to:

    MSG,4,,,738065,,,,,,,,420,179,,,0,,0,0,0,0
    MSG,3,,,738065,,,,,,,35000,,,34.81609,34.07810,,,0,0,0,0

This can be used to feed data to various sharing sites without the need to use another decoder.

Antenna
---

For an example of a 1090 MHz antenna, see
[Salvatore Sanfilippo’s antenna notes](https://antirez.com/news/46).

Debug mode
---

The Debug mode is a visual help to improve the detection algorithm or to
understand why the program is not working for a given input.

In this mode messages are displayed in an ASCII-art style graphical
representation, where the individual magnitude bars sampled at 2 MHz are
displayed.

An index shows the sample number, where 0 is the sample where the first
Mode S peak was found. Some additional background noise is also added
before the first peak to provide some context.

To enable debug mode and check what combinations of packets you can
log, use `./dump1090 --help-all` to obtain a list of available debug flags.

To visualize the debug output for 2 MHz samples, place the generated
`frames.js` alongside `tools/debug.html` and open that page in a browser.

How to test the program?
---

If you have an RTLSDR device and you happen to be in an area where there
are aircrafts flying over your head, just run the program and check for signals.

However if you don't have an RTLSDR device, or if in your area the presence
of aircrafts is very limited, you may want to try the sample file distributed
with the Dump1090 distribution under the "testfiles" directory.

Just run it like this:

    ./dump1090 --ifile testfiles/modes1.bin

What is --snip mode?
---

This filter shortens quiet runs of unsigned 8-bit IQ samples. The level is
the threshold for the absolute deviation of each component from 127.

Use it like this:

    cat big.bin | ./dump1090 --snip 25 > small.bin

I used it in order to create a small test file to include inside this
program source code distribution.

Credits
---

The original version of dump1090 was written by Salvatore Sanfilippo
<antirez@gmail.com> and was released under the BSD three clause license.

This modified version of dump1090 is maintained by Oliver Jowett
<oliver@mutability.co.uk> and is released under the GPL (v2 or later).

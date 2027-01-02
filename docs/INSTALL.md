# Installing dump1090-sdrplay (V2.1)

This guide explains how to install, update and uninstall **dump1090-sdrplay V2.1** on **Raspberry Pi OS** or **Debian** (`arm64`, `armhf` or `x86_64`) without complex configuration.

## One-command installation

Copy the command from the [README](../README.md#install-on-raspberry-pi-os-or-debian) into a terminal.

Only one question is asked: do you want to place your antenna on the map? Press **Enter** to skip it. Otherwise, answer `y` and type the latitude and longitude, for example `48.8566, 2.3522`. You still have to accept the SDRplay driver license if the driver is missing.

### Useful options

| Option | Effect |
| --- | --- |
| *(none)* | Downloads and installs the latest published stable release. |
| `--version v2.1` | Installs a specific published version (Git tag). |
| `--local [folder]` | Builds and installs from a local folder instead of downloading from GitHub. |
| `--dry-run` | Checks the machine and the sources, then shows the planned actions without changing anything. |
| `--help` | Shows the full help. |

With the command from the README, replace `sudo bash` with `sudo bash -s -- --dry-run` to pass an option.

Example from a local clone of the repository:

```bash
sudo ./install.sh --local
```

## Requirements

- **Raspberry Pi OS** (Lite or Desktop, 64-bit recommended) or **Debian** (`arm64`, `armhf`, `x86_64`) with `systemd`.
- `sudo` access and an Internet connection (for `apt`, the SDRplay driver if it is missing, and GitHub).
- An **SDRplay RSP** receiver (RSP1B, RSP1A, RSP2, RSPduo, RSPdx…) connected by USB (or an RTL-SDR dongle).
- No other ADS-B decoder installed or enabled (older SDRplay `dump1090`, `dump1090-fa`, `readsb`, `dump1090-mutability`). Otherwise, [disable it first](#another-decoder-blocks-the-installation). PiAware can stay: it reads messages on port `30005`.

## What the installer does

1. **Checks the system and conflicts:** verifies the distribution, the architecture and that there is no conflicting decoder. If port `8080` is in use during the first installation, the map uses the next one and keeps it afterwards.
2. **Checks the sources before any change:** finds the latest stable release (or the `--version` version, or the `--local` folder), then downloads the archive and checks that it is valid **before** installing `apt` packages or the SDRplay driver.
3. **Keeps dependencies light (`apt`):** installs only the missing packages, with `--no-install-recommends` (`build-essential`, `pkg-config`, `librtlsdr-dev`, `libusb-1.0-0-dev`, `libudev-dev`, `curl`, `ca-certificates`, `iproute2`, `tar`).
4. **Official SDRplay API 3.x driver:** not installed if only an RTL-SDR dongle is connected. Otherwise, if it is missing, downloads the official Linux installer from the SDRplay website and runs it **interactively** so that you can read and accept the license yourself. The license is never bypassed.
5. **Backup and V2 build:** backs up the existing installation (when updating), builds `dump1090-sdrplay` with `SDRPLAY=1` (8 MHz V2 demodulator active by default), checks the new binary, then installs:
   - the binary in `/usr/local/bin/dump1090-sdrplay`;
   - the launcher in `/usr/local/lib/dump1090-sdrplay/launch.sh`;
   - the web interface in `/usr/local/share/dump1090-sdrplay`.
6. **Dedicated user, settings and `systemd` service:**
   - creates the system user `dump1090-sdrplay`, without a shell (member of the `plugdev` group);
   - creates `/etc/default/dump1090-sdrplay` if it does not exist yet (an existing file is never overwritten);
   - installs and enables `dump1090-sdrplay.service` (starts at boot after `sdrplay.service`, and tries again every 15 seconds if the RSP receiver is plugged in later).
7. **Final check:** waits up to 20 seconds for the first messages, then shows "It is receiving!" with the address of the map, or what is missing.
8. **Automatic restore:** if an update fails, or if the new version does not start although the old one was running, the old one is put back.

## Open the web map

At the end of the installation, the address of the map is shown in the terminal:

```text
http://<raspberry-pi-ip-address>:8080/
```

By default:
- the web map is available on **port `8080`** from your local network;
- the **network input ports** (`RAW_INPUT_PORT` and `BEAST_INPUT_PORT`) are **turned off (`0`)** so that no unnecessary input port is exposed;
- the read-only output ports (`30002`, `30003`, `30005`) can be changed in `/etc/default/dump1090-sdrplay`.

## Station settings (optional)

No setting is required. To change one:

```bash
sudo nano /etc/default/dump1090-sdrplay
```

| Setting | Default | What it is for |
| --- | --- | --- |
| `LAT` and `LON` | empty | Position of the antenna, to center the map and show distances. Example: `LAT="48.8566"` and `LON="2.3522"`. |
| `HTTP_PORT` | `8080` | Map port. `0` turns the map off. |
| `ANTENNA_PORT` | `B` | Antenna input `A` or `B` on the RSP2 or RSPdx. On the RSPduo, `A` is tuner 1 and `B` is tuner 2. |
| `ANTENNA_POWER` | `no` | `yes` powers the antenna or its amplifier through the cable. On an RSP2 or RSPdx, only input B can do this; on an RSPduo, only tuner 2. |
| `SEND_ALL` | `no` | `yes` also sends [unconfirmed](guide-v2.md#check-before-sending) repaired messages to other applications. |

Apply your changes by restarting the service:

```bash
sudo systemctl restart dump1090-sdrplay
```

### Advanced settings

These are not in the initial file. Add a line only if you need it.

| Setting | Default | Values |
| --- | --- | --- |
| `RECEIVER_TYPE` | `auto` | `sdrplay` or `rtlsdr`, if your receiver is not recognized. |
| `RSP_GAIN_MODE` | automatic | `auto`, `auto-dynamic` or `manual` (with `RSP_LNA_STATE` and `RSP_IFGR`). |
| `RTL_GAIN` | `max` | `max`, `auto` or a value in dB, for an RTL-SDR dongle. |
| `OVERSAMPLE` | `yes` | `no` lowers the sample rate to 2 MHz. |
| `NET_BIND_ADDRESS` | empty | `127.0.0.1` restricts access to the machine itself. |
| `JSON_LOCATION_ACCURACY` | `1` | Position published by the map: `0` hidden, `1` approximate, `2` exact. |
| `RAW_OUTPUT_PORT`, `SBS_OUTPUT_PORT`, `BEAST_OUTPUT_PORT` | `30002`, `30003`, `30005` | Outputs for other applications. `0` closes the output. |
| `RAW_INPUT_PORT`, `BEAST_INPUT_PORT` | `0` | Network inputs, closed by default. |
| `EXTRA_OPTIONS` | empty | Other program options, for example `--rsp-device-serNo 12345678` if several RSPs are connected. The full list is shown by `dump1090-sdrplay --help-all`. |

## Updating and changing version

Run the [installation command](../README.md#update) again. For a specific version, replace `sudo bash` with `sudo bash -s -- --version v2.1`.

**Your `/etc/default/dump1090-sdrplay` file is never overwritten by an update.**

## Uninstalling

Use the [uninstall command from the README](../README.md#uninstall).

Or from a local clone:

```bash
sudo ./uninstall.sh
```

The `uninstall.sh` script:
- stops, disables and removes `dump1090-sdrplay.service`;
- removes `/usr/local/bin/dump1090-sdrplay`, `/usr/local/lib/dump1090-sdrplay` and `/usr/local/share/dump1090-sdrplay`;
- removes the `dump1090-sdrplay` system user;
- asks before removing `/etc/default/dump1090-sdrplay` (options `--keep-config`, `--purge` and `--dry-run`);
- **never changes or removes** the SDRplay API or `sdrplay.service`.

## Quick troubleshooting

- **Follow the log live:**
  ```bash
  sudo journalctl -u dump1090-sdrplay -f
  ```
- **Check the state of the services:**
  ```bash
  sudo systemctl status sdrplay dump1090-sdrplay
  ```
- **RSP receiver not detected after the driver is first installed:**
  Reboot the machine (`sudo reboot`) to activate the USB `udev` rules, then check `lsusb` (identifier `1df7:xxxx`). If the receiver is plugged in after startup, the service detects it automatically within 15 seconds.
- **Restart the SDRplay driver after unplugging the USB cable:**
  ```bash
  sudo systemctl restart sdrplay
  sudo systemctl restart dump1090-sdrplay
  ```
- **The SDRplay driver cannot be downloaded automatically:**
  Download the API 3.x Linux installer from <https://www.sdrplay.com/downloads>, run `chmod +x SDRplay_RSP_API-Linux-*.run && sudo ./SDRplay_RSP_API-Linux-*.run`, then run `install.sh` again.
- **Wrong setting:**
  A mistake in an option stops the service, and the log says what to fix. An invalid position is ignored, with a warning.

### Another decoder blocks the installation

The installer shows the name of the program it found and the command to disable it, then stops without changing anything. Stopping that program is not enough: it must no longer start with the machine.

| Message shown | Command to type |
| --- | --- |
| `Conflicting systemd service enabled: dump1090.service` (or `running`) | `sudo systemctl disable --now dump1090` |
| `Conflicting package already installed: dump1090-fa` | `sudo apt remove dump1090-fa` |

For another name, replace `dump1090` or `dump1090-fa` with the one in the message. The first command does not remove anything: `sudo systemctl enable --now dump1090` turns the older program back on, once dump1090-sdrplay is uninstalled. The second one uninstalls the older program.

Then run the installation command again.

## Building and starting by hand

This method is optional and is meant for users who want to build and start the software themselves. If you used the automatic installer, the service is already set up; do not run two decoders on the same receiver.

To build by hand on Debian or Raspberry Pi OS, install the build tools and the required libraries. The program uses `librtlsdr` even if you only connect an SDRplay.

```sh
sudo apt update
sudo apt install build-essential pkg-config librtlsdr-dev libusb-1.0-0-dev libudev-dev
```

In the repository's **Code** menu, choose **Download ZIP**. Extract the archive and open a terminal in the folder that contains the `Makefile`. Choose **only one** of the two builds.

**With an SDRplay**, first install the [SDRplay hardware API for Linux](https://sdrplay.com/hardware-api/) by following the manufacturer's instructions. Choose a 3.x version suited to your model and system. At startup, the program checks that the API is at least version 3.06.

```sh
make clean && make SDRPLAY=1 all
```

**Without the SDRplay API**, for an RTL-SDR dongle, a file or a network source, use this command.

```sh
make clean && make SDRPLAY=0 all
```

After building, try the sample provided to check decoding without a receiver. The `total usable messages` line of the statistics must show a number greater than zero.

```sh
./dump1090 --ifile testfiles/modes1.bin --quiet --stats
```

To play back your own SDRplay recording at 8 million samples per second (SC16 format), add `--iformat SC16 --oversample`:

```sh
./dump1090 --ifile capture.sc16 --iformat SC16 --oversample --quiet --stats
```

### Starting by hand

Connect the antenna and the receiver. From the source folder, start the 8 MHz SDRplay reception table.

```sh
./dump1090 --dev-sdrplay --oversample --interactive
```

If several RSPs are connected, type the number shown for the one you want to use. For an RTL-SDR dongle, simply run `./dump1090 --interactive`.

To use the map, stop reception with **Ctrl+C**, then start the decoder again with its built-in web server. With an RTL-SDR dongle, remove `--dev-sdrplay` from the following command.

```sh
./dump1090 --dev-sdrplay --oversample --net --net-bind-address 127.0.0.1 --quiet
```

Leave the program running and open [http://127.0.0.1:8080/](http://127.0.0.1:8080/) on the same machine. This command restricts connections to the station. To view the map from another computer, follow the instructions in the [guide](guide-v2.md#view-the-map-remotely).

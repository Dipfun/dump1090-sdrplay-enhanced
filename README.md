# dump1090 for SDRplay, V2

With an SDRplay receiver and an antenna suited to 1090 MHz, follow the aircraft within range of your station. **dump1090-sdrplay** decodes Mode S and ADS-B messages in real time. Depending on the data received, the table shows the callsign, altitude, speed and position of each aircraft.

At 8 million samples per second, V2 uses both the amplitude and the phase of the signal. When two transmissions overlap, it can subtract the first one after decoding it and try to read the second.

## Results on a real station

![V2.1 compared with the official SDRplay program: 50% more distinct messages, and 35% more when counting only messages received intact, on a single station over 13 h 15 min](docs/images/results.png)

Both programs received the same signal at the same time for 13 h 15 min, on a Raspberry Pi 4 with an RSP1B:

| | Official SDRplay program | V2.1 | Difference |
|---|---:|---:|---:|
| Distinct messages received | 15.9 million | **23.9 million** | **+50%** |
| Of which received intact | 15.5 million | **20.9 million** | **+35%** |
| Signal lost | none | none | n/a |
| Peak processor use (100% = one core) | 30% | 66% | +36 points |

This is a single test on a single station, so your gain may be different. The remaining 3 million messages were damaged and V2.1 repaired them. It [checks repaired messages](docs/guide-v2.md#check-before-sending) before sending them to other applications. Since this test, an optimization has cut processor load by about 20% without changing the messages received. Details are in the [changelog](CHANGELOG.md#v21-tests).

## What you can do

- **In the terminal**, watch the aircraft received and the number of messages from each one.
- **On the web map**, search for a flight, show its track and follow its movements.
- **In another application**, receive messages in raw, SBS or Beast format, or read the JSON data.
- **Without a receiver**, play back a radio recording or receive messages from another decoder over the network.

## Hardware

Live reception has been tested with an **SDRplay RSP1B on a Raspberry Pi**. The software also supports the RSP1, RSP1A, RSP2, RSPduo, RSPdx and RSPdxR2, depending on the SDRplay API version. These other models have not been tested here on real hardware.

You can also use an RTL-SDR dongle.

## Install on Raspberry Pi OS or Debian

Plug in your SDRplay receiver and its antenna. Open a terminal on the Raspberry Pi and run this command:

```bash
curl -fsSL https://raw.githubusercontent.com/Dipfun/dump1090-sdrplay-enhanced/master/install.sh | sudo bash
```

You are asked only one question: do you want to place your antenna on the map? This is optional. Everything else is set up automatically. If the SDRplay driver has to be installed, you will also need to accept its license, and a reboot may be needed.

The connected receiver is recognized automatically, whether it is an SDRplay or a common RTL-SDR dongle. With an RTL-SDR dongle, the SDRplay driver is not installed.

### If another decoder is already installed

The installer stops without changing anything if it finds another decoder, even a stopped one, because it could start again with the Raspberry Pi. To disable the older SDRplay program without removing it, run this command, then run the installer again:

```bash
sudo systemctl disable --now dump1090
```

For `dump1090-fa`, `readsb` or `dump1090-mutability`, follow the [installation guide](docs/INSTALL.md#another-decoder-blocks-the-installation).

## Open the map

At the end, the installer tells you whether aircraft are being received and shows the address of the map. Open it from a device on the same local network:

```text
http://<raspberry-pi-ip-address>:8080/
```

If port 8080 is already in use, the installer picks the next one and keeps it afterwards.

The service starts automatically every time the Raspberry Pi boots. No other setting is needed. You can change the [five useful settings](docs/INSTALL.md#station-settings-optional) at any time.

Network outputs are available for compatible applications (Beast TCP on port 30005 by default). Sharing data with ADS-B networks is optional and requires their own feeder program.

## Good to know

- **Processor:** V2 does more work than the official program: about 55% of one Raspberry Pi 4 core, compared with 30%, during a 20-minute test. The load increases with traffic.
- **Opening the map remotely:** over a slow connection, opening the map can interrupt reception for about one second. The official program has the same problem.
- **First installation:** the complete installation, including the SDRplay driver, has been tested on a Raspberry Pi 4 with a freshly installed system (64-bit Debian 13) and an RSP1B.

## Update

Run the same installation command again to get the latest stable version. Your settings are kept. The previous version is restored if the new one does not start.

## Uninstall

```bash
curl -fsSL https://raw.githubusercontent.com/Dipfun/dump1090-sdrplay-enhanced/master/uninstall.sh | sudo bash
```

The SDRplay driver is kept. The script asks whether you also want to remove the configuration.

## Documentation

- [Installation, settings and troubleshooting](docs/INSTALL.md)
- [Building and starting by hand](docs/INSTALL.md#building-and-starting-by-hand)
- [User guide: map, other applications, remote access](docs/guide-v2.md)
- [Changelog](CHANGELOG.md)
- [Licenses and acknowledgments](NOTICE.md)

## License

This project is an independent, unofficial continuation of [SDRplay/dump1090](https://github.com/SDRplay/dump1090), in the line of dump1090 and dump1090-mutability. It is not affiliated with or endorsed by SDRplay.

It is distributed under the [GNU GPL version 2 or later](COPYING), except where stated otherwise for some components. The original credits and licenses are kept.

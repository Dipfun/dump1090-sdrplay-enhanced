# Licenses and acknowledgments

Copyright © 2026 Dipfun, for original contributions to the project.

## License

This project is distributed under the GNU General Public License, version 2 or
later (GPL-2.0-or-later), except where stated otherwise for a component.
See [COPYING](COPYING). The original BSD notices in [LICENSE](LICENSE)
and [license.txt](license.txt) still apply to the code they cover.

## Origins of the project

This project is a fork of [SDRplay/dump1090](https://github.com/SDRplay/dump1090).
It builds in particular on the following work.

- [dump1090](https://github.com/antirez/dump1090): Salvatore Sanfilippo.
- [Malcolm Robb's fork](https://github.com/MalcolmRobb/dump1090).
- [dump1090-mutability](https://github.com/mutability/dump1090): Oliver Jowett and contributors.
- SDRplay Limited and contributors: support for SDRplay receivers.
- [pantgr](https://github.com/pantgr): upstream [RSSI proposal](https://github.com/SDRplay/dump1090/pull/15).

The original copyright and license notices are kept.
The compatibility libraries in `compat/` keep their own licenses.

## Technical references and development

Thanks to the ADS-B community for its published work, in particular
[Dump1090X](https://github.com/CharlesBaud/dump1090x) (Charles Baud),
[Stream1090](https://github.com/mgrone/stream1090) (Martin Gronemann and
contributors, including Enrico Lorenzoni for erasure correction),
[readsb](https://github.com/wiedehopf/readsb) (Matthias Wirth, Michael Wolf and
contributors) and [dump1090-fa](https://github.com/flightaware/dump1090)
(FlightAware and contributors). This work informed the development of this
project or shares common origins with it.

V2 was developed with the help of AI programming tools and tested on a real
SDRplay receiver. Any missing attribution or license information can be
reported in the project's issue tracker.

## Third-party components

| Component | License and notice |
|---|---|
| jQuery 3.0.0 | [MIT](LICENSES/MIT-jQuery.txt) |
| jQuery UI 1.11.4 | [MIT](LICENSES/MIT-jQuery-UI.txt) |
| OpenLayers 3.17.1 | [BSD-2-Clause](LICENSES/BSD-2-Clause-OpenLayers.txt) |
| OpenLayers 3 Layer Switcher | [MIT](LICENSES/MIT-ol3-layerswitcher.txt) |
| CoolClock 2.1.4 | [BSD-3-Clause](LICENSES/BSD-3-Clause-CoolClock.txt) |
| excanvas | [Apache-2.0](LICENSES/Apache-2.0.txt) |
| National flags | [CC BY-SA 3.0](LICENSES/CC-BY-SA-3.0.txt), see the [credits](public_html/flags-tiny/README.txt) |
| Aircraft icons | Credits and terms for each icon in [markers.js](public_html/markers.js) and [associated licenses](LICENSES/) |

External dependencies (SDRplay API, librtlsdr, libusb, Python and NumPy)
are installed separately and keep their own licenses. The proprietary SDRplay
API is not distributed with this repository.

## Before redistributing

The redistribution terms of the inherited aircraft metadata
(`public_html/db/`, from Virtual Radar Server) still need to be clarified.
Before distributing executables linked with the proprietary SDRplay API, check
the terms that apply.

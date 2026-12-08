# sondeshow

A small RTL-SDR receiver with a web interface, made for receiving and decoding weather
radiosondes. It runs on a PC or a small ARM board (tested on an Orange Pi Lite) and is used
from a browser: waterfall, demodulated audio, and live sonde telemetry.

## Features

- **Receiver:** waterfall and demodulated audio (NFM, WFM, AM, USB, LSB) streamed to the
  browser over HTTP, with frequency bookmarks.
- **Radiosonde decoding:** uses the decoders of [rs1729/RS](https://github.com/rs1729/RS), fed
  with IQ. Supported sondes: RS41, M10/M20, DFM, iMet-54, LMS6, Meisei, MRZ-H1, MTS01 and CF-06.
  Types are detected automatically.
- **Telemetry log:** frames are written in the
  [SondeHub telemetry format](https://github.com/projecthorus/sondehub-infra/wiki/SondeHub-Telemetry-Format),
  one JSON object per line, and uploaded to SondeHub with `sondehub = 1` (collected and sent
  together every 30 s, as auto_rx does). SondeHub accepts data only from software on its list.
  Only RS41, M10/M20 and DFM (incl. PS-15) frames are logged and uploaded, to SondeHub and APRS.
- **radiosondy.info:** sondes are reported over APRS-IS.
- **Scanning:** cycles through the sondes flying nearby, using the SondeHub list. It can skip
  sondes below the local horizon, using a terrain and buildings mask in 1° steps.
- **Antenna rotator:** azimuth control through hamlib `rotctld`.
- **systemd service:** installed with `sudo make install`.

## Build

You need gcc, make and librtlsdr (`sudo apt install build-essential librtlsdr-dev`).
Scanning also needs `curl` at runtime.

```sh
make
cp sondeshow.conf.example sondeshow.conf   # then edit it
./sondeshow
```

Then open `http://<host>:8080/`. For all options, see `./sondeshow -h` and
`sondeshow.conf.example`.

`sudo make install` installs a systemd service that runs sondeshow from the build directory.
Follow its log with `journalctl -u sondeshow -f`.

`shcompare.py` compares a sondeshow telemetry log with the data that SondeHub holds for the
same sonde from other stations:

```sh
python3 shcompare.py sondehub.log
```

`sondelos.html` is a stand-alone page (open it in a browser, it is not served by sondeshow) for
radio line of sight between the receiver and a sonde from SondeHub or a fixed transmitter: terrain
profile with the Fresnel zone, and the horizon around the receiver from a GeoTIFF elevation file
plus buildings from OpenStreetMap. Its "Horizon file" button writes the `horizon_position`,
`horizon_k`, `elev_terrain` and `elev_build` lines for `sondeshow.conf`. With "live" it follows the sonde
through [SondeHub MQTT over WebSockets](https://github.com/projecthorus/sondehub-infra/wiki/MQTT-Websockets)
(topic `sondes/<serial>`, with [MQTT.js](https://github.com/mqttjs/MQTT.js)); if that cannot be
loaded, it asks SondeHub every 15 s. It loads data from SondeHub, Open-Meteo, the Overpass API
and map tile servers.

## License

sondeshow is free software under the GNU General Public License v3.0 or later (see `LICENSE`).

The radiosonde decoders in `rs1729/` are by zilog80 and contributors
([rs1729/RS](https://github.com/rs1729/RS)), also under GPL-3.0. They are a copy with one
small change, described in `rs1729/README.md`.

Copyright (C) 2026 Momchil Uzunov

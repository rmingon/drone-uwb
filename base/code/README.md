# Base station firmware

ESP32 anchor: ranges against the drones over UWB (DW1000) and reports to
`code/server` over UDP.

Built with **ESP-IDF** through PlatformIO (`framework = espidf`).

## Build

```sh
pio run              # build
pio run -t upload    # flash
pio device monitor   # 115200 baud
```

Wifi credentials, the server host and the pin assignment live in `src/config.h`.

## Updating over wifi

Once an anchor runs this firmware it never needs the serial cable again. From
`code/server`, with the server running:

```sh
bun run ota
```

builds this project and pushes the image to every anchor that does not already
run it, one at a time, the main anchor last. The interface has the same thing
as a button. `code/server/README.md` has the options.

On the anchor, the image is downloaded over plain http from whoever sent the
command and written to the app slot that is not running (`partitions.csv` has
two). A download that breaks leaves the running firmware alone. A new image
runs on probation: it is kept once the anchor is back on wifi, and if that has
not happened after 90 seconds the board restarts into the previous image.
Ranging stops on that anchor for the 30 seconds or so the download takes.

All anchors run the same image. What tells them apart, the address, the place
in the chain and the survey peers, is stored in NVS: seeded from `src/config.h`
the first time a board boots, kept across updates. So `config.h` only matters
for a board's first flash. To change an anchor afterwards:

```sh
echo -n '{"identity": {"address": 2, "main": false, "next": 3, "peers": [1, 3]}}' | nc -u -w1 <anchor ip> 7051
```

It stores the identity and restarts.

Moving a board from an older firmware to this one takes one flash over serial,
because the partition table changes. Set its identity in `config.h` first.

## Layout

| Path | |
| --- | --- |
| `src/main.cpp` | setup, main loop, UDP reporting and commands |
| `src/ranging.cpp` | two way ranging, median filter, line of sight check |
| `src/uwb_profile.h` | radio settings, shared with the drone |
| `src/identity.c` | address and place in the chain, kept in NVS |
| `src/ota.c` | firmware update over wifi, with rollback |
| `src/uwb_telemetry.h` | what a drone reports about itself, shared with the drone |
| `src/wifi.c` | station bring-up, reconnects on its own |
| `src/led.c` | WS2812 status LEDs over RMT |
| `components/DW1000Ng/` | DW1000 driver, see its README |
| `partitions.csv` | two app slots, for updates over wifi |
| `sdkconfig.defaults` | project-wide ESP-IDF settings, `sdkconfig` is generated |

## Ranging

Distance comes from two way ranging (time of flight), not from signal strength.
The anchors form a chain that a tag walks through on every cycle:

    tag blinks -> main anchor answers with a short address -> anchor 1 ranges
    -> anchor 2 ranges -> ... -> last anchor sends the tag back to blinking

Each board has an address, knows whether it is the main anchor, and knows who
comes next; the last anchor of the chain has 0 as its next. See "Updating over
wifi" above for where that is kept.

### Telemetry

A drone has no network link, but it sends a final message to every anchor on
every cycle. It can append a few bytes about itself to that frame, today its
barometric height and its battery voltage, and the anchor forwards them to the
server with the distance. The layout is in
[`src/uwb_telemetry.h`](src/uwb_telemetry.h), kept identical to the copy in
`drone_2s/firmware/src/`. A tag that appends nothing, and an anchor that does
not know about the extra bytes, both keep working.

Each anchor reports its own distance, so the server sees one measurement per
anchor per cycle. Reported distances are the median of the last 5 exchanges,
which removes the occasional multipath outlier, and carry a `los` flag that is
false when the first path power sits more than 6 dB below the total receive
power, the usual sign of an obstructed direct path.

### Radio profile

Every radio setting lives in [`src/uwb_profile.h`](src/uwb_profile.h), which is
kept byte for byte identical to `code/drone/src/uwb_profile.h` because both ends
of a link have to agree on all of it. The default is the long range profile
(110 kbps, preamble 2048, PRF 64 MHz, Decawave SFD); flip the two defines at the
top of the file to go back to the faster one. The repository README has the
trade off in full.

### Calibration

Antenna delay is the dominant constant error, about 4.7 mm per unit, so an
uncalibrated board can be half a meter off. Put two boards at a known distance
in clear line of sight, read what the anchor reports, and push a corrected
value. A longer delay reports a shorter range, so increase it when the anchor
reads long, by about 213 units per metre of error:

```sh
echo -n '{"antenna_delay": 16450}' | nc -u -w1 <anchor ip> 7051
```

The value is stored in NVS under a per profile key, so switching radio profile
never reuses a calibration made for the other one, and survives reboots.
`DW1000_ANTENNA_DELAY` in `src/config.h` is only the fallback for a board that
has never been calibrated.

## Protocol

The anchor binds UDP `7051` and sends to `SERVER_HOST_NAME:7051`, matching
`code/server/src/index.ts`.

Outgoing, all wrapped in `{"uniq": "<anchor mac>", "type": ..., "data": {...}}`:

| type | data |
| --- | --- |
| `anchor` | `{"address": 1, "main": true, "next": 2, "peers": [2, 3], "version": "80da543", "built": "Dec  1 2026 22:06:00", "hash": "440309c9ed5ced8c"}` at boot, then every few seconds |
| `tag` | `{"eui": "aabbccddeeff0001", "address": 5}`, main anchor only, when it hands a short address to a tag |
| `range` | `{"address": 5, "range": 3.42, "raw_range": 3.51, "rx_power": -82.3, "fp_power": -85.1, "los": true}`, plus `"altitude": 0.42` (m) and `"battery": 7.61` (V) when the tag sent telemetry |
| `peer` | same as `range`, for a distance to another anchor |
| `ota` | `{"state": "start" \| "progress" \| "done" \| "failed", "progress": 40, "error": "..."}` while it updates |

Incoming:

| | |
| --- | --- |
| `{"reboot": true}` | restarts the board |
| `{"antenna_delay": N}` | stores a calibration |
| `{"identity": {"address": 2, "main": false, "next": 3, "peers": [1, 3]}}` | stores who the anchor is, then restarts |
| `{"ota": {"port": 7052, "path": "/firmware.bin"}}` | fetches that image from the sender over http and restarts into it |

## Moving from Arduino

The Arduino libraries were replaced rather than shimmed:

| Was | Now |
| --- | --- |
| `f-army/DW1000-ng` | `components/DW1000Ng`, same driver ported to ESP-IDF |
| receive quality as a distance proxy | real two way ranging, see above |
| `xylopyrographer/LiteLED` | `src/led.c`, RMT WS2812 driver |
| `bblanchon/ArduinoJson` | `espressif/cjson` managed component |
| `WiFi` / `WiFiUDP` | `esp_wifi` + lwip BSD sockets |
| `Serial.print` | `ESP_LOG*` |

`uniq` is still built with `%x` per MAC byte, leading zeros dropped, so anchors
keep the identity the server already knows.

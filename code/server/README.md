# Drone UWB server

Collects what the anchors measure, works out where the anchors and the drones
are, feeds the web interface, and updates the anchors.

```sh
bun install
bun run start
bun test
```

| Port | |
| --- | --- |
| udp 7051 | anchors, both ways |
| ws 1227 | the web interface, a full snapshot four times a second |
| http 7052 | anchor firmware and its update controls |

## Updating the anchors

```sh
bun run ota               # build base/code, then update every anchor that is behind
bun run ota 2 3           # only anchors 2 and 3
bun run ota --force       # also the ones that already run this image
bun run ota --no-build    # push what is already built
```

The server has to be running. It serves `base/code/.pio/build/esp32dev/firmware.bin`
as it is on disk, set `ANCHOR_FIRMWARE` to point it elsewhere. The interface has
the same thing as a button.

Anchors are updated one at a time, the main one last, and an anchor counts as
done when it comes back announcing the new image. The first failure stops the
run and leaves the remaining anchors on what they had. An anchor that cannot
get back on wifi with a new image goes back to the previous one by itself after
90 seconds.

Each anchor reports the hash of the build it runs, and every image carries its
own, so "up to date" means the very same build, not the same version number.

```
GET  /firmware.bin   the image
GET  /status         what is on offer, what each anchor runs, the update
POST /update         {"addresses": [2, 3], "force": false}, both optional
```

There is no authentication: the server trusts the local network it sits on.

## Layout

| Path | |
| --- | --- |
| `src/index.ts` | UDP intake, routes each message type to its store |
| `src/network.ts` | the anchors and the distances between them |
| `src/layout.ts` | anchor coordinates from those distances |
| `src/ranging.ts` | distances from anchors to drones |
| `src/position.ts` | drone position from those distances |
| `src/telemetry.ts` | what a drone reports about itself: height, battery |
| `src/snapshot.ts` | everything above, as the interface wants it |
| `src/ws.ts` | websocket feed |
| `src/firmware.ts` | reads the anchor image and what build it is |
| `src/update.ts` | the update of the anchors, one at a time |
| `src/http.ts` | serves the image, starts and reports updates |
| `scripts/ota.ts` | `bun run ota` |

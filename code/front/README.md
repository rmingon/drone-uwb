# Interface

Live view of the anchor network: who is connected, how far apart the anchors
are, and where the drones are.

```sh
bun install
bun run dev
```

It connects to the server's websocket, `ws://<same host>:1227` by default.
Override with `VITE_SERVER_WS`. The button that updates the anchors talks to
`http://<same host>:7052`, override with `VITE_SERVER_HTTP`.

With no hardware running there is nothing to look at, so `?demo=1` feeds the
view a generated installation, including a drone flying laps and an anchor that
loses line of sight now and then.

`?view=3d` opens on the 3D view and `?circles` with the range circles on.

## What is on screen

The left side is a drawing of the installation on graph paper, one fine line
every 10 cm. The right side is the same thing as numbers.

| | |
| --- | --- |
| Black triangle | an anchor; the main one, which tags blink at, is circled |
| Black line | a measured distance between two anchors, written on it in metres |
| Blue crosshair | a drone, at the position solved from its distances |
| Blue lines | an anchor's distance to that drone |
| Dashed line | the same measurement, taken without a clear line of sight |
| Blue dots | where the drone was over the last ten seconds |
| Blue circles | with "Range circles" on: where each distance alone says the drone can be |
| Dotted vertical | the height of an anchor or a drone above the floor |

Range circles are the quickest way to see a bad distance: with good ones the
circles cross at the drone, with a biased one they miss each other.

Under a drone's position come its barometric height, counted from where it was
switched on, and its battery voltage. The drone sends both over UWB and the
anchors pass them on. The barometer is shown as it is, it does not feed the
position.

The anchor table says which firmware build each anchor runs. When the server
has a newer one, "Update anchors" pushes it, one anchor at a time.

Next to each number, the spread is its standard deviation over the last ten
seconds, one minute for the distances between anchors since those are only
measured every few seconds.

Anchor coordinates are not configured anywhere: they come from the anchors
measuring each other. The frame is therefore arbitrary but stable, with the
first anchor at the origin and the second on the X axis. The solver works Z up
and three.js is Y up, so points are rotated on the way in.

## Layout

| Path | |
| --- | --- |
| `src/stores/state.ts` | websocket connection, reconnects on its own |
| `src/stores/history.ts` | the last seconds of every reading: spread and trails |
| `src/stores/demo.ts` | the generated installation behind `?demo=1` |
| `src/components/PlanView.vue` | the drawing, and everything written on it |
| `src/components/ReadingsPanel.vue` | the tables |
| `src/three/plan.ts` | the canvas: graph paper and strokes, drawn with three.js |

The server sends a full snapshot four times a second, so there is no state to
merge here: the last message is the truth.

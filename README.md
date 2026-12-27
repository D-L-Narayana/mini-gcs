# mini-gcs

[![CI](https://github.com/D-L-Narayana/mini-gcs/actions/workflows/ci.yml/badge.svg)](https://github.com/D-L-Narayana/mini-gcs/actions/workflows/ci.yml)

A multi-vehicle MAVLink ground control station in Qt 6 / QML and C++17: live telemetry for a
fleet, mission planning on a map, and command execution with acknowledgement tracking. It runs on
Linux, Windows and macOS, and the same code compiles to WebAssembly.

**Live demo (runs in the browser, built-in simulator): https://mini-gcs.vercel.app/demo/** · [project page](https://mini-gcs.vercel.app)

![Three simulated vehicles: a survey mission in progress, a loitering fixed-wing and a guided copter](docs/img/fleet-sim.jpg)

The backend is my own telemetry engine,
[mavlink-telemetry-engine](https://github.com/D-L-Narayana/mavlink-telemetry-engine): a lock-free,
multithreaded MAVLink pipeline with no dependencies. This repository is the application on top of
it: links, the QML-facing object model, the map and chart renderers, and the interface.

## Flown against a real autopilot

The picture below is not the simulator. It is ArduPilot's own flight code (ArduCopter 4.7.3,
software-in-the-loop) connected over TCP. The survey area was outlined by clicking on the map, the
pattern generated, uploaded, read back and verified, and the vehicle was armed, launched and
switched to the mission from the buttons on the right. The log on the right is the autopilot's
own account of it.

![ArduPilot SITL flying a survey planned and commanded from the interface](docs/img/ardupilot-sitl.jpg)

That session: 38,756 MAVLink frames at about 335 messages per second, 0 CRC errors, 0 dropped
chunks, median time from bytes arriving to vehicle state updated about 55 to 60 µs. The whole flight was
recorded to a `.tlog` that Mission Planner, MAVProxy and QGroundControl can open.

## What it does

| Area | Details |
|---|---|
| Fleet | Up to 16 vehicles on one link, each with its own colour, trail, home and state. Click a card or a marker to choose which vehicle commands go to. |
| Instruments | Artificial horizon, altitude, speeds, battery, GPS, mission progress, flight time and distance, altitude and speed history charts. |
| Map | Satellite, dark and street styles. Pan, wheel and pinch zoom at fractional zoom levels, follow mode, fit-to-fleet, scale bar. |
| Mission planning | Click to add waypoints, drag to move them. Outline a polygon and generate a lawn-mower survey with a chosen spacing and angle. Upload, download, read-back verification. |
| Commands | Arm, disarm, take-off, land, return, hold, mode changes, fly-to-point. Dangerous actions are press-and-hold. Every command waits for `COMMAND_ACK` and is sent again if none arrives; multi-step actions (GUIDED, arm, take-off) run as a sequence that stops at the first refusal. |
| Messages | Autopilot status texts, command results and state changes for the whole fleet, by severity. |
| MAVLink inspector | Every (system, message) stream on the link with its live rate and count. |
| Links | UDP, TCP, a built-in three-vehicle simulator, and replay of `.tlog` files at 1x to 16x. Network links are recorded to a `.tlog` automatically. |

<table>
<tr>
<td><img src="docs/img/mission.jpg" alt="Mission planning tab with a generated survey"></td>
<td><img src="docs/img/inspector.jpg" alt="MAVLink inspector showing per-stream rates"></td>
</tr>
<tr>
<td><img src="docs/img/pipeline.jpg" alt="Link tab with telemetry pipeline statistics"></td>
<td><img src="docs/img/dark-map.jpg" alt="Dark map style and the message log"></td>
</tr>
</table>

Below 1100 px the same components rearrange into a single column, with the instruments as a tab:

![Narrow layout at phone size](docs/img/phone.jpg)

## How it is built

### Threads

```
 link thread            engine threads                         GUI thread
 -----------            --------------                         ----------
 QUdpSocket /           parser ──► dispatcher ──► logger       30 Hz timer:
 QTcpSocket /             │            │                         snapshot every vehicle (lock-free)
 simulator / replay       │            ├─ vehicle registry ────► Vehicle objects ──► QML bindings
   │                      │            │   (SeqLock)             drain the event ring
   └─► chunk ring ────────┘            └─ event ring ──────────► command and mission state machines
       (SPSC, wait-free)                  (SPSC, wait-free)
```

* The **link thread** is a `QThread` that owns the socket, simulator or log reader. It writes
  received bytes straight into the engine's ingress ring. Commands go the other way as queued calls.
* The **engine** parses, checks and dispatches on its own threads and keeps one consistent state
  per vehicle.
* The **GUI thread** never waits for telemetry and telemetry never waits for the GUI. Thirty times
  a second it takes a lock-free snapshot of each vehicle and compares it with what QML already
  shows. The few message types the interface reacts to (status text, acknowledgements, mission
  protocol) are forwarded by value through a wait-free ring: no allocation, no queued signal per
  message, no lock shared between the threads.

Telemetry can arrive at hundreds of messages per second per vehicle. The interface does not need
to, and must not, re-evaluate bindings at that rate. `Vehicle::apply()` emits one change signal per
*group* of properties (attitude, position, flight data, system, status) and only when a value in
that group moved by a visible amount, so the QML engine does bounded work per frame whatever the
link rate is.

### Rendering

Three things redraw constantly in a ground station: the map, the lines on it, and the charts.
All three are drawn directly on Qt Quick's scene graph (GPU geometry on the render thread) instead
of with `Canvas`, `QPainter` or QtLocation:

* **`TileLayer`** (`src/TileLayer.cpp`): a slippy-map raster layer. The GUI thread decides which
  tiles the view needs, fetches at most six at a time nearest the centre first, aborts requests
  that scrolled out of view, retries failures with exponential backoff and keeps an LRU cache.
  The render thread draws one textured quad per tile; a tile that has not arrived is drawn from a
  cached ancestor or from cached children, so the map never flashes empty. Fractional zoom scales
  the nearest integer level. QtLocation is not used: it is not available for WebAssembly.
* **`PolylineItem`** (`src/SceneItems.cpp`): trails, routes and the survey polygon as triangle
  strips with mitred joins, dashes laid out by index, and ear-clipped polygon fill. Points are
  projected in double precision because a `float` cannot hold a world position at zoom 20.
* **`ChartItem`**: area and line from a down-sampled history (largest-triangle-three-buckets, in
  the engine), with an axis that snaps to round numbers so labels do not flicker.

Nothing is redrawn while nothing changes.

### Protocol behaviour

* Commands are tracked until acknowledged, sent up to four times one second apart, and reported
  with the autopilot's result when refused.
* Mission upload is verified by reading the mission back and comparing every field. This is what
  resolves the case where the final acknowledgement is lost, which real autopilots answer
  differently (details in the engine's `docs/sitl-acceptance.md`).
* The station sends its heartbeat once a second and asks each new vehicle for its telemetry
  streams, which is what ArduPilot expects from a ground station.

## Measured

Shared 2-vCPU cloud VM, no GPU: Qt Quick rendered in software (Mesa llvmpipe) under Xvfb, which is
the worst case for the interface.

| | Simulator, 3 vehicles | ArduPilot SITL over TCP |
|---|---|---|
| Message rate | about 147 msg/s | about 335 msg/s |
| Bytes in to vehicle state, median | 43 to 47 µs | 45 to 63 µs |
| Bytes in to vehicle state, p99 | 0.43 to 0.62 ms | 0.49 to 0.66 ms |
| CRC errors / dropped chunks | 0 / 0 | 0 / 0 |
| GUI poll (snapshots, events, state machines), mean | 0.22 to 0.30 ms per 33 ms frame | - |

These figures are read from the application's own Link tab (see the screenshot above). The tails
are scheduling noise: the worst single sample in the simulator run was 60 ms while the software
renderer held both cores. Engine throughput and latency on their own are in the engine
repository's benchmarks.

## How it was verified

* **Real autopilot**: ArduPilot SITL over TCP, from a cold boot, driven through the interface.
* **Scripted input**: the screenshots of planning and flying were produced by driving the real
  application with synthetic mouse input (`xdotool`): click waypoints, drag one, upload, hold
  take-off, start the mission. That is how a wrong default map centre was found and fixed.
* **Continuous integration**: builds on Linux, Windows and macOS and for WebAssembly; on Linux the
  application is started headless, flies the scripted scenario, and the window capture is kept as
  a build artifact.
* **The engine** has its own tests (unit, cross-validation against the reference MAVLink library,
  sanitizers).

Two bugs worth mentioning, because of how they were found:

1. The dashed-line generator advanced along a segment by accumulating floats. Adding a sub-pixel
   remainder to a large coordinate does not change it, so the loop never ended and the render
   thread hung. A debugger backtrace of all threads showed it; dashes are now placed by integer
   index and clipped to the viewport.
2. A tile server answered the first burst of requests with HTTP 502. The tiles were marked failed
   and never asked for again unless the map moved. Failures are now retried on a timer with
   backoff.

## Build

Requirements: CMake 3.21+, a C++17 compiler, Qt 6.8 or newer (developed and tested with 6.10.2;
modules Quick and Network). The telemetry engine is vendored under `third_party/`.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/path/to/Qt/6.10.2/gcc_64
cmake --build build --parallel
./build/mini-gcs
```

```text
mini-gcs                          built-in simulator: two copters and a fixed-wing
mini-gcs --demo                   simulator plus a scripted survey flight
mini-gcs --link udp:14550         a vehicle, SITL or MAVProxy sending to this port
mini-gcs --link tcp:127.0.0.1:5760    ArduPilot SITL's native port
mini-gcs --link replay            replay the bundled SITL flight log
mini-gcs --link replay:flight.tlog
```

With ArduPilot SITL (see the engine's `docs/sitl-acceptance.md` for where to get the binary):

```bash
./arducopter --model + --defaults copter.parm --home 17.5110,78.2752,545,0
./build/mini-gcs --link tcp:127.0.0.1:5760
```

### WebAssembly

```bash
source /path/to/emsdk/emsdk_env.sh            # Emscripten 4.0.7 for Qt 6.10
/path/to/Qt/6.10.2/wasm_singlethread/bin/qt-cmake -S . -B build-wasm -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DQT_HOST_PATH=/path/to/Qt/6.10.2/gcc_64
cmake --build build-wasm --parallel
```

A browser cannot open UDP or TCP sockets, so the web build offers the simulator and log replay.
It is single-threaded: the engine runs in its inline mode and the links live on the main thread.
Everything else is the same code.

The hosted copy is this build behind the small loader page in [`web/demo/`](web/demo/index.html);
[`web/`](web/) is the static site it is served from.

## Layout

```
src/GcsController.*    application core: links, 30 Hz poll, command and mission state machines
src/Vehicle.*          QML-facing vehicle with grouped change signals, trail and histories
src/Links.*            UDP, TCP, simulator and log replay behind one interface
src/MissionModel.*     the plan being edited, survey generation
src/Models.*           fleet, event log and MAVLink inspector models
src/TileLayer.*        map tiles on the scene graph
src/SceneItems.*       polylines and charts on the scene graph
qml/                   the interface (23 files)
third_party/           vendored telemetry engine (tools/sync-engine.sh refreshes it)
assets/                Inter typeface, a recorded SITL flight for replay
web/                   project page and loader page for the WebAssembly build
```

## Limits

* No parameter editor, no geofence or rally points, no joystick input, no video (video is a
  separate project: [lowlatency-video-viewer](https://github.com/D-L-Narayana/lowlatency-video-viewer)).
* Serial links are not implemented; a telemetry radio is reached through MAVProxy or a UDP bridge.
* Tested with ArduCopter SITL and the built-in simulator. PX4 mode names are decoded but PX4 was
  not flown.
* Map tiles are not available offline until they have been viewed once (desktop builds keep a
  disk cache).
* Pinch zoom is implemented but was not tested on a touch screen.

## Credits

* Map imagery: Esri World Imagery (Esri, Maxar, Earthstar Geographics). Street and dark styles:
  © OpenStreetMap contributors. Each provider has its own terms of use; attribution is shown on
  the map and the URL templates are in `qml/MapPanel.qml`.
* Typeface: Inter, SIL Open Font License 1.1 (`assets/fonts/LICENSE.txt`).
* ArduPilot, for a simulator that is the real flight code.

MIT licence. See [LICENSE](LICENSE).

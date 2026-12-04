# Local sensor dashboard

From `BOTticelli/`, with the virtual environment active:

```bash
python -m botticelli dashboard --host YOUR_BOT_IP
python -m botticelli dashboard --host YOUR_BOT_IP --record recordings/session.jsonl
python -m botticelli dashboard --replay recordings/session.jsonl
```

The TFT token is prompted privately. `--token-file FILE`, `--port`, `--http-port`,
`--timeout`, `--geomag-rate-format`, and `BOTTICELLI_HOST` work as in the hardware
client. No chassis configuration or calibration file is needed. Use `--no-open`
to suppress opening a browser and `--web-port PORT` to change port 8765. Open the
printed `http://127.0.0.1:PORT` address; the server binds only to that interface.

The dashboard registers one `Robot` session, starts the existing independent
25 ms heartbeat sender, and enables distance/intensity LiDAR at 8 Hz, IMU and
compass at 10 Hz, and HuskyLens at 8 Hz. Impacts use the IMU stream. Battery
readings are requested every five seconds. A bounded HTTP worker fetches rolling firmware logs every 0.5 seconds. Live K10
camera capture is disabled until the service is repaired. Recorded camera images
remain available during replay. Build information and sensor metrics are
fetched once at startup; reported metrics are metadata, not an inferred list of
hardware capabilities. See the [documented HTTP routes](../communication.md) and
[sensor prerequisites](../ai-sensors.md).

The observation heartbeat runs in a spawned process that shares the same UDP
socket and sends heartbeats, configured servo stop/home frames plus a DC stop
on a heartbeat gap or expired motion lease, and best-effort unregister if its
parent dies. The parent remains
the sole receiver. This isolates sending from chart/history serialization and
Python interpreter stalls; the 25 ms interval and 50 ms fault cutoff remain
unchanged. The child exits if its parent dies and is joined during cleanup.
Sensor sessions permit only explicit browser servo actions; DC motor motion
remains disabled. Sessions without configured servos send no servo commands.
Driving sessions retain their existing heartbeat implementation. Browser tabs
share one encoded snapshot per refresh, and stored history entries are immutable.
All tabs share the same connection and recording. Closing a tab leaves the CLI
running. Ctrl+C or SIGTERM ends the session. The client disables its streams,
zeros every configured continuous servo individually, best-effort stops DC
motors, returns positional servos to their configured cleanup home, and
unregisters. Servos are configured only when added explicitly in the Servos tab. `STOP_ALL_MOTORS` and heartbeat timeout stop DC motors
only; neither guarantees physical safety or releases master ownership.

The default **Sensors** view shows the raw LiDAR scan, sensor summaries and
HuskyLens. Select **Range profile** or the **LiDAR** tab to see the detailed scan.
The header keeps the battery and
connection indicators in view. **Logs** and **Connection** contain the firmware
logs and diagnostics.

## LiDAR

**LiDAR raw scan** opens both **Sensors** and **LiDAR**. The two 64×8 maps use
SensorsScreen's original color ramps. Distance maps 300–1900 mm from red to
white, with dark gray for closer valid returns and black for invalid readings.
The 0.1–5 m scale shows variation across the full nominal range. Return strength
uses **Auto contrast** by default, with blue-to-cyan colors spanning the
2nd–98th percentile of nonzero readings. Choose **Fixed** for 0–255 raw units.

Hover a map or use the arrow keys for the exact measured cell. Click or press
Enter to pin it. **Matched pair** selects the most recent distance and strength
frames with the same ID and device timestamp. **Freeze scan** holds the
displayed frames and matching pair while acquisition continues. **Resume
scan** returns to current measurements. Switching tabs keeps the selection
and color scales. At the bottom of **LiDAR**, expand **Raw values** for a
table of all 512 received integers of the selected channel. Each **Info**
button explains the controls, colors and measurements in English.

### Thermal view

The thermal map emphasizes the outline of nearby obstacles. A nearer surface
appears warm where it occludes a cooler background. The color range runs
from 0.1 m to a selected far limit, with 1.2 m as the default. Valid returns
past that limit use the far color. Invalid distances stay black.

**Distance + strength** colors by distance and uses matched return intensity
to vary brightness from 72% to 100%. If **Latest** shows different scans, the
thermal map uses the newest matching pair and identifies its source. Without
a match it can show the available distance frame alone. **Distance only**
uses the distance displayed in the raw map.

**Denoise** offers **Gated median** for spikes, **Bilateral** for small
fluctuations on continuous surfaces and **Local surface** for sloped faces.
**Compare → Unfiltered** shows the same scan, palette and strength
contrast with the filter bypassed. **Denoise changes** shows the filtered
range minus the measured range. Cyan is a negative change, amber is positive
and gray is a change smaller than 0.5 mm. The footer gives the number of
changed cells and the peak absolute change. The readout reports the original
measurement and any displayed correction. All views use the original 64×8
grid and leave invalid cells black. A missing return has no known distance.
See [Dashboard methods and online references](DASHBOARD-METHODS.md#lidar).

### Arena preview

From `BOTticelli/`, generate an offline preview and serve it using the
dashboard replay mode.

```sh
python examples/arena_lidar_replay.py /tmp/arena-lidar.jsonl
python -m botticelli dashboard --replay /tmp/arena-lidar.jsonl --web-port 8766
```

The scene is a 1.5 × 1.5 m square with two scripted bot paths, a floor and
walls. The opponent is a 30 × 20 × 20 cm box. Sensor height is 15 cm with
12° downward tilt. The 120° × 20° grid uses nominal beam directions.
**Arena preview** draws the square, chassis, sensor origin and a sample of the
upper-row beam paths from above. The modeled sensor-to-chassis gap is below
10 cm at 7 s and 10.5 s. The purple beam paths hit the opponent inside this
minimum. The first hit occludes the wall behind it and gives an invalid
measurement in the model. The simulated sensor frames have illustrative noise
and strength. Compare filters on the numbered frames around 4–6 s.

### Object candidates and range

**Object candidates** groups adjacent returns of similar depth. Use it to see
the location and extent of nearby obstructions in the sensor grid. Each card
shows the closest measured range, sector, column span and number of cells.
Click to highlight a group and inspect its closest cell. The default view
checks distances up to 2 m and caps neighbor jumps at 180 mm. At short range,
the cap tightens to 25% of the nearer range with a 60 mm floor.
Components need at least four cells. The six closest groups have distinct
colors. Other valid cells within the chosen range are gray. A group can be part
of a wall, an object or surfaces joined by the depth threshold. IDs and colors
describe one scan. Large patches of invalid cells appear in purple. The
dashboard reports possible near-field occlusion when a patch has nearby
valid measurements along its rim. These patches have unknown distance.

HuskyLens provides recognition IDs when its selected mode and learned models
support the target. **HuskyLens detections** opens that view. An automatic
association would require spatial calibration and time synchronization between
HuskyLens and LiDAR. See [the manufacturer guide](https://wiki.dfrobot.com/sen0305/).

**Range by column** shows distance in meters across the 64 sensor columns.
Choose the 1, 2 or 5 m scale. An off-scale count reports valid returns beyond
the selected range. The three summary cards show the closest return for the
left, center and right sectors and the number of columns with a valid return.
Select a sector to inspect the cell behind its distance. Change **Row selection**
to focus the profile and sector summaries on a section of the sensor grid.

Each teal dot is the closest qualifying return in a column. Gray dots show the
other measured returns. The default **Neighbor-backed** view requires two
other valid samples within 100 mm in the surrounding 3×3 grid. An amber ring
marks a closer isolated reading. A sector with only isolated readings marks
its closest return in amber. **Any valid return** shows the raw minimum. These
distance summaries use original measurements within 100–5000 mm. The column
axis is an index and the distance is the range reported by the sensor.

**Range history** shows eight seconds of the closest valid distance in each
of the 64 columns across all rows. Each line shows the last scan received in
a 0.25-second interval. Bright cells indicate close returns, and black marks
missing scans or columns without a valid return. Hover for the exact range,
frame ID and time, or click a row in replay to seek and pause. The history
follows the session or replay clock while **Freeze scan** holds the current
inspection. See the [literature and project comparison](DASHBOARD-RESEARCH.md#lidar-visual-analysis).

### Compare distance and return strength

Open **Compare distance and return strength** in **LiDAR**. All three views
use one exact pair of frames. If **Latest** shows different frames, select
**Use latest matched pair** to align the raw grids, profile and comparison.
Click a point or cell to pin its corresponding row and column in the raw
grids. Use **Freeze scan** to inspect a frame while collection continues.

| View | What it shows |
|---|---|
| **Distance vs strength** | One point per valid distance cell. Horizontal position gives meters and vertical position gives raw return strength. Switch to the `log(1 + strength)` axis to separate weak returns while retaining zeros and raw labels. The strength ceiling includes the strongest return and rounds up to 255, 511, 1023, and so on. |
| **Combined map** | Each cell belongs to one of nine distance and strength classes. The distance boundaries are 1 and 2 m. Two strength cuts divide the current intensity contrast range into thirds. The legend shows the actual cuts, colors and counts. Invalid distances are black. |
| **Compare edges** | Colored boundaries distinguish neighboring cells with a depth step, a strength step or both. Adjust the depth threshold in mm and the strength threshold as a fraction of the current contrast range. The panel displays the resulting raw threshold. Boundaries require two valid distances. The dim background shows the original distances. |

The panel uses the 512 native cells. The profile's neighborhood rule
provides an optional way to reduce the influence of isolated returns on
the per-column summary while keeping them visible.

### Diagnosing stale data

**Connection** reports the time of the last UDP datagram from the expected
sender. A missed battery reply affects only the battery reading if fresh,
validated telemetry continues and there is no active motion lease. Motion
requires a fresh battery reading. If the receive stream goes silent and a
request times out, the session performs shutdown cleanup and shows the
transport error. Restart the CLI when bot connectivity is restored.

The most recent live session available for inspection lost LiDAR, intensity,
IMU, compass and HuskyLens at about 80 s. HTTP log polling also timed out.
The next battery check failed with zero UDP replies, after a last reading of
72%. The dashboard recorded a maximum local heartbeat interval of 31.9 ms
and had received board logs reporting heartbeat timeouts. The latest
shutdown requests were unacknowledged. These observations establish loss of
communication. They do not isolate Wi-Fi, a firmware fault or a power interruption.

HuskyLens boxes and arrows use sensor pixel coordinates. IMU and compass
histories retain 60 seconds. Logs retain 500 displayed rows with logger
and level filters.

HuskyLens supports tag recognition (algorithm 5 in the
[protocol reference](../binary-protocol.md#service-0x07--huskylensservice)). Select
Tag Recognition in **Device** or on the sensor. Detected result IDs appear as badges
and box/arrow labels. The stream does not carry the active algorithm or decoded
tag text, so the page labels IDs without assuming every box is a tag. **Tags?**
opens brief guidance without changing the sensor configuration.

See [sensor project research](DASHBOARD-RESEARCH.md) for reviewed implementations
and task-oriented directions grounded in existing projects.
The [method reference](DASHBOARD-METHODS.md) lists online resources for every
implemented filter, contrast transform and supporting method.

Panels distinguish `WAITING`, `LIVE`, `STALE`, `UNAVAILABLE`, and `ERROR`. Default
freshness is 0.5 seconds for streams, 2.5 seconds for camera, and 10 seconds for
battery. Stale measurements remain visible. An empty detection frame and absence
of impacts are normal. The last impact retains its timestamp and count; impact
stream availability follows IMU freshness. Live camera capture remains disabled. A failed HTTP service affects its panel. A UDP
session fault triggers cleanup and leaves the page displaying its last data and
fault explanation; restart the CLI to reconnect. A persistent notice above all
tabs explains when acquisition stopped and why. Battery cutoff notices retain
the reported stop percentage and distinguish retained data from live updates.

Connection details distinguish local heartbeat gaps and matched-reply latency
from **reported** board watchdog messages. The latter counts matching deduplicated
firmware log rows, including rows already present at startup; it does not infer
physical health from silence. Firmware logs are rolling windows, so events
overwritten between polls cannot be recovered. Sound playback pauses LiDAR,
HuskyLens, UI refresh, and the shock watcher; shock events are not detected.
See the [sound tutorial](../ai-udp-client.md#sound-convert-store-and-play).

## Explicit servo controls

The **Servos** tab starts empty. Add channels S0–S5, selecting 180°, 270° or
continuous. Positional channels require safe minimum, maximum and cleanup-home
angles. Add sends the documented type configuration; it does not move a
positional servo to a target. Adding a continuous channel also confirms speed
zero. See the [servo protocol](../binary-protocol.md#service-0x02--motorservoservice)
and [wiring](../ai-wiring.md) before attaching hardware.

Enter a target and press **Apply** for a positional channel. Positional
commands hold their acknowledged angle until changed or cleanup. Continuous
channels default to **Continuous**. Hold **Hold to run** to maintain the
configured speed, from −100 to +100%. Release it to stop. A single-use renewal
expires after 300 ms if browser updates stop. An independent sender also
tracks a stop deadline. In **Timed** mode, enter any positive finite duration
in seconds and press **Start**. The timer begins when the motion command is
acknowledged. **Stop continuous servos** interrupts either run mode. **Remove**
zeroes or returns home before removing a channel.

Readings show acknowledged commands. Servo actions and driving share an
exclusive lock across tabs. Motion waiting more than 250 ms for the UDP
request lock expires. A fresh battery reading of at least 5% is required for
a target command. Live monitoring checks every five seconds and ends the
session below 5%, retaining the explanation and last data.

The independent heartbeat process shares servo stop masks, home targets and the
motion deadline. A delayed sender, expired pulse lease or dead parent attempts
individual continuous zeros and configured homes as well as the DC stop. Normal
cleanup waits for an active action's bounded stop before unregistering. Network
cleanup remains best-effort. Replay shows recorded acknowledged commands and
disables all servo writes. Automated tests use loopback; no live servo motion
has been exercised as part of this UI change.

## Device and driving controls

**Device** offers the documented TFT screens, K10/board LED colors, the six
HuskyLens algorithms, learned-ID readback, supported lamp control and stored
WAV list/play/stop. Commands go through the registered session on user input.
Sound playback pauses LiDAR, HuskyLens and shock polling in the firmware.
SensorsScreen also lists a diagnostic screen at index 7. The published protocol
allows indices 0–6, so the dashboard exposes those seven. HuskyLens V1 RGB/LCD
controls report unsupported.

**Drive** uses a standard browser gamepad. In **Servos**, explicitly configure
the two continuous channels actually wired to the tracks. In **Drive**, select
left/right channels, set each direction and choose the speed limit (initially
25%). Enable the gamepad, release A with the left stick centred, then hold A
and steer. For the first direction check, raise the tracks. A release, loss of
focus, tab change or gamepad disconnect disarms the control. A server-side
300 ms renewal deadline also stops both tracks if input stops arriving. A
second tab can stop the drive. Individual servo commands and driving share one
exclusive lock. Drive uses continuous servos only and records acknowledged
track speeds. Replay disables device and motion commands.

Acceleration includes magnitude and an XY arrow with 1 g at the radius.
Compass shows reported heading with north up. Recent impacts highlight the
overview for 1.5 seconds. **Connection** includes a bounded monitor for received
and sent UDP action/size, client events and decoded sensor frame IDs. Use its
source filter, pause and clear controls for a local view. The **Logs** tab has
its own pause/clear controls. Clearing either view affects only that browser.

## Recording and offline replay

Record/Stop controls create unique files under `recordings/`. `--record FILE`
starts immediately; an existing file is never overwritten. Recording captures
each validated update accepted by the dispatcher, fetched JPEG, deduplicated log
row, acknowledged servo-state transition, and session/health update independently of browser refresh. The receiver
uses a bounded handoff and never writes to disk. A handoff/recording queue overflow
or writer failure stops recording and displays an incomplete/error state while
monitoring continues.

Sensor recordings use JSONL schema 3. The metadata contains the timing origin,
software versions, models, and requested rates. Startup identity/metrics updates
are recorded as session metadata. Measurements include relative local receive
times and device/frame timestamps where the protocol supplies them. JPEGs live
in the adjacent `<recording>.frames/` directory, referenced with relative paths;
keep that directory beside the JSONL when moving a recording. A successful
`recording_end` marks completion. Missing/failed completion means incomplete;
an `.incomplete` marker is also written when disk access permits it. Tokens are
never sent to the browser or recorder. Credential-bearing firmware text is
redacted before storage or display; browser text is rendered without HTML.

Replay constructs no `Robot` or bot network connection. Play/Pause, seek, and
0.5×/1×/2× speed use the replay clock for values, histories, images, and freshness.
Pausing freezes age. At the end of a recording, **Restart** plays from the beginning. Existing schema-1 driving recordings are supported; missing
camera, intensity, logs, or other historical channels say **not recorded**.
The pygame and battle replay commands retain their existing behavior. Validate
a sensor recording without a browser using:

```bash
python -m botticelli replay recordings/session.jsonl --headless
```

## Development verification

The HTTP server and acquisition runtime use the standard library. HTML/CSS/JS
and the pinned Plotly.js Cartesian 4.2.0 bundle are packaged locally, with its
MIT license; there is no frontend build or runtime Internet dependency.
The [bundle documentation](https://github.com/plotly/plotly.js/blob/master/dist/README.md)
describes the Cartesian trace types. The vendored files come from
`https://cdn.plot.ly/plotly-cartesian-4.2.0.min.js` and the `v4.2.0` source license.

```bash
python -m pip install -e '.[dashboard-test]'
python -m playwright install chromium
python -m pytest tests/test_sensor_web.py tests/test_sensor_web_browser.py
python -m pytest
```

Browser tests are marked `browser` and skip when Playwright or a browser is
unavailable. Set `BOTTICELLI_BROWSER` to a Chromium executable if needed. All
automated hardware tests use loopback, mocks, or recordings. Tests cover safe
shutdown, unsupported services, malformed traffic, event trailers and duplicates,
recording failure, JPEG round trips, replay freshness, multiple tabs, all 512
LiDAR hover coordinates, resizing, and text rendering.

Live verification on 2026-11-13 reproduced the original failure: the threaded
sender exceeded 50 ms and closed acquisition. After isolation and snapshot
sharing, a 211-second recorded run kept distance, intensity, IMU, compass, and
HuskyLens live, including three expanded browser tabs. Largest local heartbeat
gap was 31.15 ms. The completed 17,703-record file replayed with sockets disabled.
Battery was checked every five seconds; testing stopped when it reported 0%,
below the user's 5% cutoff. Cleanup confirmed stream disables, DC stop, and
unregister. No motion or servo configuration was sent.

The camera service returned HTTP 503/timeouts. Fresh board watchdog messages
appeared despite timely local sends; pausing failed camera capture was followed
by 49 seconds without new watchdog rows. Camera retry backoff was added and
tested against mocks. These firmware/delivery failures are not resolved by the
client timing fix. A full five-minute session with a working camera remains
pending after recharge; inspect fresh board logs as well as local timing.

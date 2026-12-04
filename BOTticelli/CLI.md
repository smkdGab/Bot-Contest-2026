# CLI reference

Run from `BOTticelli/` with the virtual environment active. Commands use
`python -m botticelli COMMAND [OPTIONS]`. Every command and subcommand supports
`-h` and `--help`. Help lists the current command's arguments, options and
immediate subcommands grouped by task. Use a subcommand's help for its details. UPPERCASE names
are placeholders; `[brackets]` mark optional arguments. Replace placeholders
and omit brackets when entering a command.

```bash
python -m botticelli --help
python -m botticelli drive -h
python -m botticelli hardware servo positional angle --help
python -m botticelli hardware sensor imu configure -h
```

## Commands

| Command | Device / environment | Purpose |
|---|---|---|
| `hardware --host HOST shell` | UniHiker K10 and connected devices below | Register once and test interactively |
| `drive` | IR-SIM (default backend) | Practice gamepad driving offline |
| `drive --backend real` | UniHiker K10 / DFR1216 | Drive using calibrated `config/bot.yaml` |
| `gamepad-check` | Connected gamepad; detected name shown in the window | Inspect buttons and axes offline |
| `battle` | Offline simulation | Balloon battle; see [controls](BATTLE.md) |
| `replay FILE.jsonl` | Recorded devices; no hardware connection | View a recording; `--headless` validates it |
| `dashboard --host HOST` | K10 sensors, logs, device and servo controls | Local dashboard with optional two-track gamepad driving |
| `dashboard --replay FILE.jsonl` | Recorded sensors or schema-1 driving data | Offline browser replay with seek and speed controls |

`drive` and `battle` accept `--config FILE`, `--record FILE.jsonl`,
`--seconds SECONDS` and `--screenshot FILE`. `--headless` requires `--seconds`;
headless driving is simulation-only. Recordings never overwrite existing files.
Use each command's help for complete options.

The [sensor dashboard guide](DASHBOARD.md) covers private token entry, local
serving on port 8765, recording/JPEG sidecars, freshness, and replay. Browser
Record/Stop creates unique files in `recordings/`; `--record FILE` starts one
immediately. `--no-open` suppresses opening the browser. Multiple tabs share one
connection; Ctrl+C ends acquisition and cleanup.

## Set WiFi credentials

Connect your computer to the bot's **current network**. Read its current IP
and five-character token from the TFT App Info screen. Activate your virtual
environment and run from `BOTticelli/`:

```bash
python -m botticelli hardware --host YOUR_BOT_IP wifi set 'YOUR_SSID'
```

Replace `YOUR_BOT_IP` with the current bot address and `YOUR_SSID` with the
target network name. Quote names containing spaces. Enter the TFT token and
the target network's WiFi password at the hidden prompts. For an open
network, append `--open`; this stores an empty password. Passwords are never
accepted as command-line arguments. SSIDs and passwords are omitted from
command output and redacted in packet traces. `--dry-run` validates the SSID
offline without prompting or opening a socket.

This uses documented [SET_WIFI](../binary-protocol.md#service-0x04--amakerbotservice)
with UTF-8 byte lengths, after registration with an independent heartbeat.
Firmware may reject credentials that exceed its own network limits. Success
confirms the command acknowledgment, not a working connection to the new
network. The CLI does not reboot the bot or retry an uncertain write; a timeout
requires checking the bot before trying again. Cleanup attempts stop and
unregister even if the network becomes unavailable.

Open network (no password prompt):

```bash
python -m botticelli hardware --host YOUR_BOT_IP wifi set 'YOUR_SSID' --open
```

Offline syntax check (no prompts or network traffic):

```bash
python -m botticelli hardware --dry-run wifi set 'YOUR_SSID'
```

Connection options (`--host`, `--token`, `--dry-run`) work anywhere in a hardware invocation.
In the hardware shell, use `wifi set 'YOUR_SSID'` or append `--open`.
For detailed help, run `python -m botticelli hardware wifi set --help`.
Password entry requires an interactive terminal. The SSID in command arguments
can appear in shell history and process listings. After a network change,
check the display for the bot's current address before reconnecting.

## Hardware shell

```bash
python -m botticelli hardware --host HOST shell
```

The token is prompted privately before the first shell prompt unless supplied
as `hardware --host HOST --token TOKEN shell`. Inside the shell:

```text
help
help servo positional angle
clear
servo positional angle -h
servo positional angle CHANNEL ANGLE [--seconds SECONDS]
servo continuous speed CHANNEL PERCENT [--seconds SECONDS]
dc-motor speed CHANNEL PERCENT [--seconds SECONDS]
sensor imu read
sensor imu bump watch [--seconds SECONDS]
sensor lidar intensity read
exit
```

Hardware commands also work directly. Connection options work before or after the
component command; use `--dry-run` to validate without connecting:

```bash
python -m botticelli hardware --host HOST sensor imu read
python -m botticelli hardware --dry-run servo positional angle CHANNEL ANGLE [--seconds SECONDS]
```

Connection options: `--host HOST`, `--token TOKEN` (optional), `--port PORT` (24642), `--http-port PORT` (80),
`--timeout SECONDS` (1), `--geomag-rate-format u16be|u8` (u8), `--debug`.
Live reads and sound register too. `capabilities`, help and dry-run stay offline.
`--token` skips hidden entry; `drive --backend real` accepts it too. Tokens are
excluded from program output, but command-line values may appear in shell history
or process arguments. Omit the option for private entry.
See [hardware setup and cleanup](HARDWARE.md) before motion.
Reply timeout, motion duration (`--seconds`) and the 25 ms heartbeat are separate.
Timeouts include UDP receive/ignored-packet counts; timed-out motion is never retried.

Use `--debug` anywhere in the command, including at the end, for readable
commands, acknowledgments, hold/cleanup steps and a heartbeat summary every second.
Only requested sensor streams show readings/errors; unsolicited sensor traffic
is counted at exit. Use `--debug-wire` instead for every packet's full bytes,
every heartbeat and all background sensor traffic, including rejected frames.
HTTP operations include request/response bytes in wire mode. Times are elapsed seconds;
`rx_seq` and `server_ms` are the bot's packet counter and clock from UDP diagnostics.
`DROP` explains rejected packets; `WATCHDOG` explains an automatic stop.
Tokens and Wi-Fi command contents are redacted. Capture stderr to keep the tables readable:

```bash
python -m botticelli hardware --host HOST --debug servo continuous speed CHANNEL PERCENT --seconds SECONDS 2>TRACE.log
python -m botticelli hardware --host HOST --debug sensor lidar watch --seconds SECONDS 2>TRACE.log
```

Debug watches print snapshots. Trace output uses a bounded background queue;
slow output drops trace lines with a warning and never waits in the heartbeat sender.
`--debug-wire` also works anywhere. In the shell, either flag enables tracing
for the rest of the session.

Use `hardware --host HOST logs --seconds SECONDS` to read live firmware logs
without motion. Add `--logs` to capture firmware logs
alongside that command and its cleanup, using the same registered session:

```bash
python -m botticelli hardware --host HOST --logs servo continuous speed CHANNEL PERCENT --seconds SECONDS --debug
```

Rows show board uptime in milliseconds, level, logger, source and message.
Snapshots are polled every half second and deduplicated; credentials and terminal
controls are redacted/escaped. The initial snapshot includes recent history.
Logs are rolling buffers, so fast bursts can overwrite entries between polls.
The HTTP log API is checked before motion; subsequent capture failures are reported.

## Hardware commands

The examples below are shell commands; outside the shell, prefix them with
`python -m botticelli hardware --host HOST`.

| Group | Physical device | Operations / example |
|---|---|---|
| `wifi` | UniHiker K10 | `wifi set SSID [--open]`; see [WiFi setup](#set-wifi-credentials) |
| Diagnostics | UniHiker K10; battery via DFR1216 | `capabilities`, `ping`, `name`, `battery` |
| `servo positional` | DFRobot DFR1216 outputs S0..S5 | angle, increment, configure, read, reset; `servo positional angle CHANNEL ANGLE [--seconds SECONDS]` |
| `servo continuous` | DFRobot DFR1216 outputs S0..S5 | speed, configure, reset; `servo continuous speed CHANNEL PERCENT [--seconds SECONDS]` |
| `dc-motor` | DFRobot DFR1216 DC outputs M1..M4 | speed, read, reset; `dc-motor speed CHANNEL PERCENT [--seconds SECONDS]` |
| `reset` | DFR1216 actuators | zero speeds and home configured positional channels; optional `--continuous CHANNEL ... --positional CHANNEL ...` |
| `led` | K10 NeoPixels and DFR1216 WS2812 LEDs | set, read, off; `led set CHANNEL --rgb R G B`; board service: `led board read` |
| `screen` | UniHiker K10 TFT | `screen SCREEN [--seconds SECONDS]`; instantaneous unless a session hold is specified |
| `sensor lidar` | DFRobot SEN0682 64x8 DTOF LiDAR | read, watch; intensity: `sensor lidar intensity read` or `sensor lidar intensity watch` |
| `sensor imu` | DFRobot SEN0409 LIS2DW12 accelerometer | read, watch, config, configure, reset; impacts: `sensor imu bump watch`, `sensor imu bump config`, `sensor imu bump configure -h` |
| `sensor compass` | DFRobot SEN0619 BMM350 magnetometer | `sensor compass read`; `sensor compass watch` |
| `sensor huskylens` | DFRobot SEN0305 HuskyLens K210 | read, watch, algorithm, set-algorithm, controls, illumination; `sensor huskylens set-algorithm ALGORITHM` |
| `sensor all` | All four sensors above | `sensor all watch [--seconds SECONDS]` includes distance, intensity, acceleration and impacts |
| `sound` | UniHiker K10 speaker | list, status, play, stop, upload, delete, volume; `sound play FILENAME`; `sound upload FILENAME PATH`; `sound volume PERCENT` |

Models follow the [sensor reference](../ai-sensors.md). Servo and motor models
depend on your build; DFR1216 is their controller. LED addresses L0..L2 are K10
NeoPixels; L3/L4 are the two DFR1216 WS2812 LEDs. `led board` uses separate
board-service indexes 0..2, with set/read/off operations.

Positional servos default to **270 degrees, home 0**, with limits 0..270.
Only CHANNEL and ANGLE/DELTA are required for movement; `configure` needs only CHANNEL.
Override with `--type 180`, `--home N`, `--min-angle N` or `--max-angle N` per command.
Target and home must stay within limits. Only selected positional channels are homed.
Continuous servos use S0..S5; DC motors use M1..M4. Both speed commands need CHANNEL
and PERCENT (-100..100). Without a duration, standalone CLI stays connected until
Ctrl+C; the shell returns to its prompt while maintaining the commanded state.
`--duration SECONDS` (alias `--seconds`) resets only that channel after the hold.
Continuous `configure` needs only CHANNEL.

Use `servo continuous reset CHANNEL`, `servo positional reset CHANNEL`, or
`dc-motor reset CHANNEL` for an instantaneous reset. Positional reset uses its
configured safe home; a new session defaults to type 270/home 0. Global `reset`
zeros speeds and homes configured positional channels. Optional `--continuous`
and `--positional` select additional channels. Session exit still resets outputs.
Watches and logs run until Ctrl+C unless a duration is supplied. Single sensor
reads retain a bounded read timeout. Other setters are instantaneous.
Readback is commanded state, not physical feedback.
`command held s` reports the client wait time, not measured physical movement.
Motion commands accept `--screen SCREEN` to select a TFT log screen before moving,
using the same registration and heartbeat throughout. For example:

```bash
python -m botticelli hardware --host HOST servo continuous speed CHANNEL PERCENT --seconds SECONDS --screen svc-log --debug
python -m botticelli hardware --host HOST screen svc-log --seconds SECONDS
```

This selects the board's display; it does not download TFT logs to the computer.
For interactive inspection between tests, use `screen svc-log` inside `shell`;
the shell stays registered until `exit`.

Each sensor has one group. `sensor imu read/watch` gives XYZ acceleration (mg);
`sensor imu bump watch` gives impact events from the same LIS2DW12 and stream.
No bump events is normal. `sensor lidar read/watch` gives distance (mm);
`sensor lidar intensity read/watch` gives signal strength (raw) from the same SEN0682.
Compass readings contain heading (degrees) and magnetic field (microteslas).
HuskyLens returns detections, not camera images. All views support `watch`;
impact events and `all` have no `read` operation.
Streamed reads/watch accept `--seconds` and `--hz`. LiDAR uses a fixed color
heatmap in color terminals, with the closest in-range distance in metres/mm.
Use `--cell ROW COL` to inspect a row/column, or `--full` for all exact values.
Pipes and `NO_COLOR=1` use ASCII. All 512 cells retain wire order; narrow terminals
split columns into labeled blocks. Sound uploads require PCM WAV files no larger
than 300 KiB.

Help and successful commands return 0; parser errors return 2; validation and
operational errors return 1; interruption returns 130. Text results use terminal tables; `--output json` produces machine-readable results. Sensor
watches refresh in this terminal at up to 4 fps; oversized views and pipes use
complete plain-text snapshots. IDs, device timestamps, units, age and stale state
accompany readings. Errors go to stderr. Ctrl+C or `exit` runs shell cleanup.
Cleanup errors identify the failed stop/home/stream/unregister step, channel,
action code and timeout or firmware status; confirmed later stops clear earlier stop errors.

In the graphical driving/replay dashboard, hover over a LiDAR cell to highlight
it and read its row, column and exact range. Gray means no return; pink X means
out of range. Stale frames are dimmed. Grid coordinates are not world coordinates.

## Shared CLI behavior

After installation, `botticelli` is equivalent to `python -m botticelli`.
Run without arguments for help, or use `--version` for the installed version.
Bare groups such as `hardware`, `hardware servo`, and `hardware wifi` show
available commands and their descriptions, without connecting to the bot.
Incomplete leaf commands still report missing required arguments.
`--connection-help` lists advanced connection and credential options; ordinary
help focuses on the current task. Option abbreviations are not accepted.

Connection flags can appear anywhere in a hardware invocation. `--hostname`
is an alias for `--host`:

```bash
botticelli hardware ping --host YOUR_BOT_IP
botticelli hardware sensor imu read --host YOUR_BOT_IP --output json
```

Set `BOTTICELLI_HOST` to reuse a bot address across hardware commands and real
driving. Explicit `--host` takes precedence; real driving falls back to
`hardware.host` in its YAML configuration. Calibration and safety confirmations
remain in that file.

Use `--token-file PATH` for private token input without an interactive terminal.
WiFi setup also accepts `--password-file PATH`. Files contain the exact secret;
one trailing line ending is removed, and surrounding spaces are preserved.
Protect these files with local filesystem permissions. File contents are never
printed. `--token` and `--token-file` are mutually exclusive. Omit credential
options for hidden prompts on the controlling terminal.

`--output text` is the default. `--output json` and `--output jsonl` emit one
JSON object per result; streaming commands emit JSON Lines in either mode.
JSON field names remain stable regardless of terminal width. Presentation-only
fields are omitted. Diagnostic traces and accompanying firmware logs go to
stderr, keeping stdout available for result processing.

Sensor watches accept `--duration`; streamed reads accept `--read-timeout`.
Motion commands accept `--duration` for their hold time. Existing `--seconds`
spellings remain aliases. Direct IMU and LiDAR reads do not accept `--hz`,
because they do not configure a stream. Network reply timeouts remain separate.

The interactive shell provides tab completion and in-memory line editing/history
when Python's readline module is available. It does not write history to disk.
Validation errors keep the session open; communication failures end a faulted
session and run cleanup. `exit` or EOF closes normally; Ctrl+C cleans up and
returns status 130. Usage errors return 2, operational failures return 1.

Inside the hardware shell, `clear` clears the terminal while keeping the bot
session connected. It sends no bot commands and emits no terminal escape codes
when output is redirected. Use `help clear` for its description.

Command help groups related operations under task headings at every level.
For example, `hardware` separates information, connection/settings, diagnostics,
motion/safety, sensors, outputs and session commands; `sound` separates
information, file management and playback. These headings do not change the
command syntax. The interactive shell uses the same grouping.

Overview help is compact: short command descriptions, related operations grouped
together, and no repeated option reference. Use `COMMAND --help` for full
command-specific options and `--connection-help` for connection details.

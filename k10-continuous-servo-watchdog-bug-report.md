# Bug report: continuous servo stops before requested duration

See the [current diagnostic report](diagnostics/k10-watchdog-report.md) for later radio measurements and the 200 ms bench results. The notes below record the initial investigation.

**Hardware:** UniHiker K10 + DFR1216; S0 continuous servo, S1 positional servo; sensors connected per contest wiring guide.

**Firmware:** `k10-bot`, branch `lightercode`, commit `8341ec4268bdc373f8b9bce1ba15127a2eeccdf9`, dirty build; build timestamp 2026-07-02.

**Controller:** Python CLI, UDP port 24642; laptop Wi-Fi. Exact failing command:

```sh
python -m botticelli --host K10_IP --token <redacted> hardware servo continuous speed S0 100 --seconds 10
```

**Expected:** S0 rotates continuously for 10 seconds, then receives zero speed.

**Actual:** S0 sometimes stops after roughly 1–5 seconds. A few runs complete 10 seconds. Failures recur with different Wi-Fi networks and after a clean K10 reboot.

## Evidence

- Board debug log during failures: `AmakerBot: heartbeat timeout`, followed by `MotorServoService: all motors stopped`.
- Failures recorded with host heartbeat maximum gaps of 25–33 ms, within the documented 25–30 ms send interval in most runs and well below the 50 ms watchdog threshold. Cleanup then successfully sent zero speed, stop, and unregister.
- During one failure, K10 PING reply diagnostics showed a 58 ms gap in processed UDP packets, with no intervening received packet sequence; watchdog fired during that gap. Host still sent heartbeats regularly. In a separate run, a 71 ms HTTP PING overlapped a 62 ms UDP gap. The router comparison was a third experiment.
- The failure reproduced at zero servo speed, so mechanical load is not required. It reproduced after clean boot and with display on the splash screen, without HTTP log polling, and with host Wi-Fi power saving off.
- Isolated heartbeat process and IP packet priority did not eliminate failures. A dual UDP/HTTP heartbeat trial aborted because HTTP heartbeat timed out.
- Passive USB serial capture while idle shows regular IMU diagnostics and periodic heap/uptime reports, but no watchdog event. Serial interface is now accessible at `/dev/ttyACM0`; no commands were sent during the capture.

## Request

Please investigate why the K10 stops processing incoming UDP heartbeats for intervals exceeding the 50 ms watchdog while the host is transmitting every 25–30 ms. In particular, please check the Wi-Fi/UDP receive task scheduling and watchdog timestamp handling in the running firmware. Please advise whether this dirty build has a known receive or watchdog issue and provide a source revision or firmware build for retesting.

The client was not changed based on these observations. Acceptance criterion (10 consecutive 10-second runs, followed by five consecutive 60-second runs) remains unmet.

## Independent reproduction with the minimal UDP client

The operator observed S0 stop early in runs 1 and 3 of `diagnostics/servo_s0.py`. Read-only retrieval of the retained K10 debug log matched all three runs. Times below are offsets from the board's nonzero SET_SERVOS_SPEED log entry, using its uptime clock. The physical stop was observed, not independently timestamped.

| Run | K10 start uptime (ms) | First heartbeat timeout | First all-motors-stopped log | Client zero logged |
|---|---:|---:|---:|---:|
| 1 — 60 s, manually interrupted | 2506463 | +3.604 s | +3.608 s | +16.911 s |
| 2 — 10 s | 2531856 | none before zero | during cleanup | +10.006 s |
| 3 — 10 s | 2545512 | +1.132 s | +1.136 s | +10.006 s |

Largest local heartbeat gaps were 26.7, 25.7 and 25.7 ms respectively. This reproduces the early stop independently of BOTticelli. The traces do not yet separate network delivery delay from firmware scheduling before the heartbeat timestamp is updated.

The operator also observed the early stop on S0 with the contest's original SensorsScreen client, after disconnecting the positional servo. No board log has been matched to this run. The watchdog correlation above comes from the minimal client runs.

## Firmware readback finding

The extracted ESP32-S3 application matches build `8341ec4` and code hash `5a0debfdd910cc38669bb52eb7681224f22ac3d5`. The watchdog samples `millis()` at `0x42011c11`, loads the shared last-seen timestamp at `0x42011c17`, then subtracts and compares the result against 50 using an unsigned comparison at `0x42011c1a–0x42011c1f`. The receive path publishes a fresh timestamp at `0x42011489`.

If the receive path stores a timestamp one millisecond newer than the watchdog's sampled time, the subtraction yields `0xffffffff`. The watchdog then reports a timeout even though a heartbeat just arrived. This failure mode follows from the binary and is reproducible with the same arithmetic offline. The available live logs lack the two operands needed to determine which recorded events were false timeouts. The binary's stop routine at `0x4201b21c` also zeros continuous servos configured as type `2`.

Please take a consistent snapshot of the heartbeat timestamp and watchdog state before making the timeout decision. Keep the 50 ms threshold and log the sampled clock, last-seen timestamp and computed elapsed time on timeout in a diagnostic build. This will distinguish the race from genuine gaps in heartbeat processing. The readback involved no writes to the device flash.

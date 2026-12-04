# K10 watchdog diagnostic capture

The diagnostic firmware logs the exact values used for each timeout decision. The watchdog keeps its 50 ms threshold. It requests the stop before formatting and recording the diagnostic line.

```text
AmakerBot: heartbeat timeout now_ms=<clock> last_seen_ms=<saved time> elapsed_ms=<calculated gap>
```

The values above are field names and placeholders. The next bench capture will supply measured values. `last_seen_ms` is the firmware's master activity timestamp. The dispatcher can refresh it for other traffic from the registered controller, so it should not be treated as a count or timestamp of UDP heartbeat packets exclusively.

## Capture a 10-second test

With the diagnostic build running, start the read-only board capture from the repository root.

```sh
python3 diagnostics/k10_capture.py K10_IP k10-board.jsonl --seconds 25
```

In a second terminal, run the same S0 test used to reproduce the fault.

```sh
python3 diagnostics/servo_s0.py K10_IP --seconds 10 --trace k10-host.jsonl
```

The host trace records heartbeat send times, command action codes, ACK sequence numbers and timestamps from the K10. The board trace records the four firmware logs and the available network, task, I²C, sensor and actuator metrics. Both files use the host's monotonic clock. Board events and ACKs also carry the K10 uptime, which is the better clock for comparing events within the same run. The HTTP capture flags a read failure or loss of overlap in the board's rolling log. Its polling adds HTTP traffic to the test.

## What remains to distinguish

- An elapsed time a little above 50 ms indicates a stale timestamp at the check. Comparing the host send trace with the board's log and network counters helps narrow the location of the delay. The current telemetry lacks a hardware timestamp for each received heartbeat.
- The stop decision is made before acquiring the lock used by the dispatch path. The installed code does not recheck the decision after acquiring that lock. A later heartbeat can arrive while a stop is already pending. This is a separate concurrency concern identified in the disassembly. It has not been tied to an observed stop.
- A nominal 25 ms interval leaves little margin for one missed update. This is a protocol design constraint, and changing the timeout would also change the safety behavior.

[k10-watchdog-observability.patch](k10-watchdog-observability.patch) is the source form of the watchdog change. The diagnostic binary was built from the verified July application image. It requires a bench boot and a test of the stop on deliberate loss of heartbeat before its measurements are used as evidence.

## Separate network delivery from the AsyncUDP queue

The [timing patch](k10-asyncudp-timing.patch) applies to the Arduino ESP32 2.0.14 AsyncUDP reference. The installed application has the same receive-to-queue structure in its compiled code. The exact SDK revision and full build inputs for the installed application are still unavailable. The queue probe passed a local check with simulated delivery. It has yet to run on a K10.

The probe records the K10's clock at entry to the lwIP receive callback, immediately before the queue send, and after dequeue. It records only one-byte heartbeats for UDP port 24642 and reports unusual gaps over the SDK log after handing the packet off. Compare `dequeue - enqueue` with the gap between successive receive callbacks. A long receive gap with a short queue delay points to a stage before the AsyncUDP queue. A long queue delay identifies time in the queue handoff or waiting for the receiver task. The watchdog threshold and command behavior are unchanged.

A second implementation instruments the compiled K10 application directly. It adds one timestamp word to each allocated AsyncUDP event and measures the same heartbeat before the queue send and immediately after the queue receive. It emits a serial line after the original receive handler returns when the queue wait is at least 8 ms or the gap between queue entries is at least 40 ms.

```text
K10 HB queue enq=<clock> deq=<clock> wait=<difference> prev=<previous enqueue clock>
```

The application image and the original backup passed offline integrity checks. The image retains the watchdog and application callback logs from the prior diagnostic build. The queue timestamps begin immediately before enqueue, after the network stack has prepared the event. A deliberate-gap control on the K10 verified that the serial probe reports the next heartbeat after a 51 ms watchdog timeout. Five spontaneous timeouts in later bench captures were each followed by a heartbeat with a queue wait of 0 ms at millisecond resolution. The [bug report](k10-watchdog-report.md#timing-inside-the-asyncudp-queue) links the serial, host, and board traces.

## Radio capture while the PC uses Ethernet

`k10_radio_capture.sh` uses the unused Wi-Fi adapter as a monitor while the PC communicates with the K10 over Ethernet. It expects one visible 2.4 GHz BSSID for the specified router SSID and the PC's Wi-Fi to be disabled initially. It prints timestamped summaries of frames involving the K10 and ACK frames addressed to that router BSSID. It restores the adapter to its initial configuration on exit. The output contains no packet payload dumps.

During capture, start a stationary heartbeat run and collect Ethernet driver timestamps and the K10 serial and watchdog logs. Match the times on the PC and use the register and unregister acknowledgements to bound the clock offset to the K10. A legacy Wi-Fi ACK contains the receiver address only. Use its timing and the preceding data frame to correlate it, and treat missing or ambiguous radio observations as inconclusive.

The laptop's QCA6174 monitor received no frames in the first attempt. A later check found the router's 2.4 GHz network during scanning, but the adapter captured no beacon from it in monitor mode. This also happened after switching the physical interface itself to monitor mode. Do not use any of these captures to infer transmission or reception at the K10. A monitor adapter that captures the router's beacon is required before repeating this measurement.

## Wi-Fi driver handoff

The newer binary probe intercepts the ESP-IDF 4.4.4 station and access-point receive callbacks. On matching Ethernet/IPv4 UDP heartbeats for port 24642 it timestamps the frame immediately before invoking the original callback. The return code and buffer ownership are preserved. It emits only `K10 RX ms=<clock>` over USB serial after the original callback returns. It retains the existing AsyncUDP and watchdog probes.

Before interpreting a spontaneous timeout, check the per-heartbeat line count and run the intentional-pause control. A gap at this point includes the link and in-driver processing. Regular arrivals here during a watchdog gap would put the delay further down the K10 receive path. Serial output can add work in the Wi-Fi task even though it runs after forwarding each frame, so compare the instrumented run to the earlier captures before inferring a cause. An on-board control recorded all nine heartbeats and the intentional gap. Two subsequent runs recorded every heartbeat handoff and six watchdog decisions. See the [report and traces](k10-watchdog-report.md#timing-at-the-k10-wi-fi-driver-handoff).

## Radio timestamp from the existing receive buffer

The later probe reads the hardware receive time in microseconds from the existing Wi-Fi frame metadata. It adds `radio_us` to `K10 RX ms=...` after forwarding the frame. It keeps normal Wi-Fi mode and rejects metadata pointers outside the expected buffer layout. A test with a deliberate pause verified the units and correspondence. Treat values such as 0 or 1 as unavailable if they are inconsistent with adjacent frames. Compare elapsed intervals for the same pair of heartbeats with their driver timestamps. The [first measured spontaneous timeout](k10-watchdog-report.md#radio-receive-timestamp) showed the same gap at radio receipt and at the driver handoff.

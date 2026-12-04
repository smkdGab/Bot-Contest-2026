# K10 can stop a continuous servo before the requested time

A continuous rotation servo on S0 sometimes stops after a few seconds during a 10-second run. The controller sends the speed command once and keeps sending short messages called heartbeats. The K10 normally keeps the servo turning until it receives a stop command or its safety timer detects a gap in heartbeats. In the failed runs, the safety timer fired before the controller asked the servo to stop.

## Setup and reproduction

- UniHiker K10 with a DFR1216 expansion board and a continuous rotation servo on S0. The computer and K10 are on the same Wi-Fi network.
- K10 firmware `8341ec4`, branch `lightercode`, compiled on July 2, 2026 with local changes. Code hash `5a0debfdd910cc38669bb52eb7681224f22ac3d5`.
- With the servo unloaded and free to turn, run this command from the repository root. Replace `K10_IP` with the board's IP address and enter the token shown on its display when prompted.

```sh
python3 diagnostics/servo_s0.py K10_IP --seconds 10
```

The [standalone script](servo_s0.py) sends one command to run S0 at full speed, sends a heartbeat about every 25 ms, then sends speed zero after 10 seconds. Watch the servo shaft. If the first run succeeds, repeat the command. Check `http://K10_IP/api/logs/debug` immediately after the run because the board keeps only the most recent log entries.

**Expected.** S0 keeps turning until the controller sends speed zero, provided the K10 keeps receiving and processing heartbeats within the 50 ms safety window.

## Observed on the bench

The operator saw S0 stop early in two runs of the standalone script. Below are selected entries from the K10 debug log for one of those runs. The left column is the board's time in milliseconds since boot. The labels in brackets identify the two speed commands from the script's command order.

```text
2545512  SET_SERVOS_SPEED                     [+100% requested]
2546644  AmakerBot: heartbeat timeout
2546648  MotorServoService: all motors stopped
2547862  AmakerBot: heartbeat timeout
2549161  AmakerBot: heartbeat timeout
2555518  SET_SERVOS_SPEED                     [zero requested]
```

The first timeout came **1.132 seconds** after the speed command. The board logged the stop **4 ms** later, and the controller's zero-speed command arrived **10.006 seconds** after the start. The PC measured a longest gap of **25.7 ms** between its own sends. We observed the physical stop, but did not time the shaft independently. The PC measurement shows when the messages were sent. The heartbeat protocol does not acknowledge each message, so it does not show when each heartbeat reached the board.

The early stop also occurred with BOTticelli and the contest's original SensorsScreen client. A second K10 with the same firmware logged the same timeout and stop sequence. In a separate test with the servo stationary, the K10 reported a timeout within three seconds in **50 of 70 trials** across seven heartbeat intervals. That shows the timeout can also occur without servo motion.

## What the firmware does

The watchdog is the board's safety timer. It checks how long it has been since the last heartbeat. In the affected firmware, it reads the current time first and then reads the saved time of the last heartbeat. A new heartbeat can update the saved time between those two reads.

**Illustrative example, not a measurement from the log.** Suppose the watchdog reads the clock at **1,000 ms**. A heartbeat then arrives and records **1,001 ms** before the watchdog reads the saved value. The watchdog subtracts 1,001 from 1,000. Because this calculation uses a counter that cannot represent negative numbers, the result wraps from −1 to **4,294,967,295 ms**. The firmware reads that as a gap longer than 50 ms and issues a stop.

**Confirmed in the firmware.** The installed binary reads the clock first, reads the saved heartbeat time second, then compares the unsigned difference against 50 ms. This order permits the failure in the example. The logs from the bench show when the watchdog acted. They omit the two values used in the calculation, so the cause of each recorded timeout is still unconfirmed.

## Proposed fix and verification

In `AmakerBotService::checkHeartbeatTimeout()`, read the saved heartbeat time first, then sample the clock. The watchdog still stops the servo when the elapsed time exceeds **50 ms**.

```diff
-    const unsigned long elapsed = millis() - getMasterLastSeen();
+    const unsigned long last_seen = getMasterLastSeen();
+    const unsigned long elapsed = millis() - last_seen;
```

Repeat the 10-second servo test after applying the patch. Also check, on the unloaded bench, that intentionally withholding heartbeats while a session is active still triggers the safety stop. If early stops persist, record the sampled clock, saved heartbeat time and calculated difference at the moment the watchdog fires. Those three values can distinguish the illustrated arithmetic error from a real gap in heartbeat processing.

## Follow-up with the diagnostic build

We applied the proposed ordering change and added the three values to the timeout log. With the servo stationary, deliberately withholding heartbeats still produced a timeout at a measured gap of **51 ms**.

During a separate 10-second run on S0, two more timeouts occurred. These are measurements from the K10 log. Timestamps are milliseconds since boot.

```text
55759  MotorServoService: all motors stopped
55760  AmakerBot: heartbeat timeout now_ms=55755 last_seen_ms=55704 elapsed_ms=51
58375  MotorServoService: all motors stopped
58375  AmakerBot: heartbeat timeout now_ms=58370 last_seen_ms=58319 elapsed_ms=51
```

The first stop was logged about **0.31 s** after the drive command. The controller's zero-speed command was acknowledged after **10.009 s**. Using the command acknowledgements to align the two clocks, we found two PC heartbeat sends inside each 51 ms gap. The K10 counted 404 received UDP packets across the session, matching the 397 heartbeat sends plus seven commands. The matching totals are consistent with delayed processing or delivery. They do not establish the arrival time of any individual heartbeat.

The original arithmetic bug was absent from these two decisions. Both decisions used a real **51 ms gap in updates to the firmware's last-seen timestamp**. A 10-second control with the servo stationary and no log polling during the session also produced `now_ms=183676 last_seen_ms=183625 elapsed_ms=51`. In that control, the PC sent 395 heartbeats and measured a maximum send gap of 26.45 ms.

The remaining question is where that wait occurred. A timestamp taken when the UDP receive callback starts, paired with the timestamp recorded after the firmware accepts the heartbeat, would distinguish a delay before the callback from a delay inside the firmware's receive path.

## Transport check with the servo stationary

Three further 12-second sessions sent a heartbeat every 25 ms. On the PC we recorded each send and the Linux transmit-scheduler timestamp. We captured six watchdog timeouts, all at 51 ms. Using the session acknowledgements to bound the offset between the two clocks, we found at least one heartbeat at the Linux scheduler within each timeout window. Every session sent 481 heartbeats and two session commands. The K10 receive count increased by 483 each time.

The two sessions with concurrent ICMP probes showed no consistent router stall at the time of a timeout. A K10 ping response took 31.7 ms around one timeout and 7.81 ms around another. The probes use ICMP, so these results do not establish the delivery time of a UDP heartbeat. The Wi-Fi interface provides no hardware transmit timestamp. The six events therefore localize the delay to the path after the Linux scheduler and before the firmware updates the watchdog timestamp.

Three additional sessions used the documented HTTP heartbeat instead of UDP, with the servo stationary. Each session showed watchdog timeouts. The longest HTTP heartbeat round trips were 512–518 ms, and one request had to finish before the next could start. This makes HTTP unsuitable as a replacement at the current 50 ms watchdog setting. The HTTP request delays alone do not identify the cause of the UDP gaps.

## Timing at the UDP application callback

A follow-up build recorded when a heartbeat entered the application's UDP callback and when it updated the watchdog timestamp. As a control, we deliberately paused heartbeats with the servo stationary. The watchdog fired at 51 ms, and the first heartbeat after the pause updated the timestamp about 1 ms after entering the callback.

We then ran three 12-second sessions at a 25 ms interval with the servo stationary. The watchdog fired seven times, each at a gap of 51 ms. In five cases the next heartbeat entered the callback 4–53 ms after the watchdog decision. In the other two, the callback and decision had the same millisecond timestamp. Once in the callback, the heartbeat refreshed the saved time within 0–3 ms in all seven cases.

One recorded event shows the order on the K10 clock.

```text
71617  Previous heartbeat updated the saved time
71668  Watchdog detected a 51 ms gap
71721  Next heartbeat entered the UDP application callback
71722  That heartbeat updated the saved time
```

For each timeout, the PC recorded at least one heartbeat at the Linux transmit scheduler during the 51 ms window. For each session, the K10's receive counter increased by 483, matching the 481 heartbeats and two session commands sent. These are session totals. They do not establish when a particular packet arrived. The three captures are available [with the diagnostic data](watchdog-transport-20261130-094821/).

The delay in these runs accumulated before the application callback. The next measurement should timestamp each heartbeat at the entrance to the K10's UDP stack and again when the firmware takes that same packet out of the AsyncUDP queue. That can show whether the wait is in the queue or was already present at the UDP receive callback. The latter still covers PC transmission, Wi-Fi delivery, and the board's network stack before AsyncUDP.

## Timing inside the AsyncUDP queue

The next diagnostic build added two timestamps to the same UDP event. It recorded the time immediately before handing the event to the queue and immediately after taking it out. The watchdog threshold stayed at 50 ms. In the deliberate-pause control, the watchdog fired after 51 ms and the first heartbeat after the pause entered and left the queue at the same recorded millisecond.

Three more 12-second sessions used a 25 ms heartbeat interval with the servo stationary. Two spontaneous timeouts occurred. The table gives measured K10 times in milliseconds since boot. A queue wait of 0 ms means both readings fell in the same millisecond.

| Last update | Watchdog decision | Next queue entry | Next queue exit | Application callback entry | Next update |
|---:|---:|---:|---:|---:|---:|
| 79649 | 79700 | 79699 | 79699 | 79699 | 79702 |
| 94570 | 94621 | 94668 | 94668 | 94669 | 94670 |

The first heartbeat entered the queue only 1 ms before the watchdog decision and updated the saved time 2 ms after it. The second heartbeat entered the queue 47 ms after the decision. At least one heartbeat reached the Linux transmit scheduler during each gap, using the session acknowledgements to bound the clock offset. The queue wait does not account for either gap. These two cases place the main delay between the Linux transmit scheduler and the K10 queue entry. That interval still includes PC driver and radio transmission, Wi-Fi forwarding, and packet reception and handling on the K10 before enqueue.

[Serial measurements and correlation](watchdog-queue-20261130-102650/) · [PC sends and K10 logs](watchdog-transport-20261130-102706/)

A one-minute follow-up ran with the servo stationary, with no diagnostic pings or HTTP requests during the heartbeat window. It produced three further 51 ms timeouts. Each was followed by a heartbeat with 0 ms measured queue wait. At two timeouts the next heartbeat entered the queue in the same millisecond as the watchdog decision. At the third, it entered 43 ms later. Two heartbeats reached the Linux transmit scheduler in each 51 ms gap. The largest gap between the PC's sends was 26.84 ms. The K10's UDP receive counter increased by 2,403, matching the 2,401 heartbeats and two session commands sent. These measurements reproduce the delay without the diagnostic network traffic and give no evidence that changing the AsyncUDP queue would address it.

[One-minute host and board trace](watchdog-transport-20261130-102811/quiet-60s.json) · [Correlated serial measurements](watchdog-queue-20261130-102650/quiet-correlation.txt)

## Direct Wi-Fi comparison

With the same diagnostic firmware, we first ran a one-minute stationary test with the PC and K10 connected through a home access point. The K10 recorded at least two 51 ms timeouts. The rolling log may have overwritten earlier entries. We then restarted the K10 in its own access-point mode and connected the PC directly to it. USB tethering carried the PC's Internet traffic. The K10 test packets used the direct Wi-Fi link at `192.168.4.1`.

Three 12-second runs and the first one-minute run completed without a logged timeout. The second one-minute run reproduced the watchdog stop decision. There were no diagnostic pings or HTTP reads during the heartbeat window, and the servo stayed stationary. The table gives measured K10 times in milliseconds since boot.

| Last heartbeat update | Watchdog decision | Next UDP application callback | Next heartbeat update |
|---:|---:|---:|---:|
| 604432 | 604483 | 604485 | 604486 |

During that run the longest gap between the PC's heartbeat sends was 25.34 ms. Two heartbeats reached the Linux transmit scheduler inside the 51 ms window. The K10 counted 2,403 UDP receives, matching 2,401 heartbeats plus the two session commands. The log capture reported no gaps. The K10 serial connection was unavailable for this test, so we recorded the UDP application callback and did not measure the AsyncUDP queue for this event.

The home router is unnecessary to reproduce the timeout. This direct test still uses the PC's Wi-Fi driver and radio, the wireless link, and the K10's network software. The measurements do not identify which of those stages supplied the delay.

[Home router trace](watchdog-transport-20261130-103925/quiet-60s.json) · [Direct Wi-Fi trace with timeout](watchdog-transport-20261130-105340/quiet-60s-2.json)

## PC connected by Ethernet

We reconnected the K10 to the home Wi-Fi and connected the PC to the same router by Ethernet. The PC's Wi-Fi was off, and the route to the K10 selected the Ethernet interface. Three stationary 12-second runs produced two watchdog decisions. Both used a 51 ms gap, and the next heartbeat entered the application callback 28 ms and 9 ms after the decisions, respectively.

The Ethernet driver produced a software transmit timestamp in addition to the Linux scheduler timestamp. At least one heartbeat had a driver timestamp inside the first timeout window, and two had driver timestamps inside the second. Across the three runs, the largest measured scheduler-to-driver delay was 0.023 ms for sends with both timestamps. The driver timestamp is a software measurement close to the handoff to the Ethernet adapter. It does not show when a frame reached the router. Together with the direct Wi-Fi comparison, these results show that neither the PC's Wi-Fi interface nor forwarding by the home router is required to reproduce the symptom.

[Three Ethernet trials](watchdog-transport-20261130-230625/)

A further 60-second stationary run with Ethernet produced two more 51 ms timeouts. The next heartbeat entered the application callback 10 ms and 21 ms after the respective decisions. The driver recorded one and two heartbeats inside the two timeout windows, respectively. Across the run, the largest measured scheduler-to-driver delay was 0.030 ms and the PC's longest gap between sends was 28.10 ms. The K10 receive count increased by 2,403, matching the 2,401 heartbeats and two session commands. The Ethernet trials used the remote logs because the USB serial port was present but inaccessible to the test process.

[One-minute Ethernet trial](watchdog-transport-20261130-230732/quiet-60s-1.json)

With USB serial access restored, two more one-minute Ethernet runs produced one further watchdog decision at K10 time 1,222,835 ms. One heartbeat had reached the PC's Ethernet driver within the 51 ms window. The next heartbeat entered and left the K10 queue at 1,222,853 ms, 18 ms after the decision. The PC's monitor interface was configured for the router's channel but its receive counter stayed at zero. This event confirms the earlier queue result under Ethernet and supplies no radio-level evidence.

[Ethernet trial](watchdog-transport-20261130-222001/quiet-60s-2.json) · [K10 USB serial trace](watchdog-radio-20261130-222001/serial.jsonl)

## Timing at the K10 Wi-Fi driver handoff

The next diagnostic build timestamps each heartbeat when the Wi-Fi driver invokes its network receive callback. The board keeps the existing queue and watchdog probes. The PC used Ethernet, the K10 used the home Wi-Fi, and the expansion board was off. The deliberate-pause control recorded all nine heartbeats. After the pause, the heartbeat reached the driver handoff and entered the UDP queue at the same recorded millisecond, then left the queue 1 ms later.

In two one-minute runs at a 25 ms interval, the board recorded exactly 2,401 driver handoffs per run, matching the number of PC heartbeat sends. Each run produced three watchdog decisions, all at 51 ms. At least one heartbeat had reached the PC's Ethernet driver within every decision window. The table shows milliseconds since K10 boot.

| Last watchdog update | Decision | Next Wi-Fi driver handoff | Handoff relative to decision | UDP queue wait |
|---:|---:|---:|---:|---:|
| 363452 | 363503 | 363503 | 0 ms | 0 ms |
| 372153 | 372204 | 372207 | +3 ms | 0 ms |
| 416429 | 416480 | 416484 | +4 ms | 0 ms |
| 455329 | 455380 | 455383 | +3 ms | 0 ms |
| 461230 | 461281 | 461286 | +5 ms | 0 ms |
| 472780 | 472831 | 472830 | −1 ms | 0 ms |

The first heartbeat after each gap reached the handoff within 0–1 ms of its arrival in the UDP application callback. In four cases the handoff happened after the decision. In the other two, its timestamp was within 1 ms of the decision. The main gap is already present at the Wi-Fi driver's handoff to the K10 network stack. The probe does not record physical reception time and therefore cannot distinguish wireless delivery from processing within the Wi-Fi driver. Reproduction with the expansion board off shows that the expansion and actuator load are unnecessary for these timeouts.

[Serial and correlation](watchdog-wifi-rx-20261130-225404/) · [Both host and K10 traces](watchdog-transport-20261130-225501/)

## Radio receive timestamp

The next diagnostic build reads the radio's per-frame microsecond timestamp from the receive buffer that the driver hands to the network stack. The Wi-Fi interface stayed in its existing station mode. The PC used Ethernet and the expansion board was off. The deliberate-pause control recorded all nine heartbeats. For the final pair, the radio timestamps were 165.380 ms apart and the driver handoffs were 165 ms apart.

Two subsequent one-minute runs sent 2,401 heartbeats each. The driver logged all 4,802. One raw timestamp had the value 1 during the first run and was excluded as unusable. The first run had no watchdog timeout. The second had one, at 167,829 ms since boot, after the last watchdog update at 167,778 ms.

| Event | Radio timestamp | Driver handoff |
|---|---:|---:|
| Last heartbeat before the timeout | 167,778,212 µs | 167,778 ms |
| First heartbeat after the timeout | 167,835,264 µs | 167,835 ms |
| Interval | 57.052 ms | 57 ms |

Two heartbeats had PC Ethernet driver timestamps inside the 51 ms watchdog window. The next packet entered and left the K10 UDP queue at 167,836 ms. The gap was already present in the radio receive timestamp for this event. It did not accumulate after that timestamp in the K10 receive path. This does not distinguish an Ethernet or access-point forwarding delay, a delay in sending the frame over the air, or a retry before successful reception. We have one fully instrumented spontaneous timeout with this build.

[Radio serial trace and correlation](watchdog-wifi-radio-20261130-230729/) · [Host and watchdog trace](watchdog-transport-20261130-230847/quiet-60s-2.json)

## Bench result with a 200 ms threshold

The K10 now runs a variant of the original July application with a 200 ms watchdog threshold. This is the source-equivalent change. The heartbeat cadence remains 25 ms in these tests.

```diff
-constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 50;
+constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 200;
```

With the expansion board off and no motion commands, three deliberate pauses of about 150 ms produced no watchdog timeout. Three pauses of about 275 ms produced one timeout each. Correlation with the PC send times placed those watchdog log entries roughly 194–207 ms after the last send before each pause. This range includes clock-alignment and delivery uncertainty. The K10 did not report a physical stop time.

A further one-minute run sent 2,401 regular heartbeats and recorded no watchdog timeout or log gap. The K10 received 2,403 UDP packets, matching the heartbeats and the two session commands. The longer threshold adds 150 ms to the watchdog's nominal loss-of-link detection delay. The bench checks verify the threshold and leave the physical stopping time and sustained servo rotation unverified. This change gives late heartbeats more time to arrive. The intermittent delay measured earlier remains a separate issue.

[Deliberate-pause traces](watchdog-200ms-20261130-233208/) · [One-minute run](watchdog-transport-20261130-233438/quiet-60s-1.json)

## S0 trials with the 200 ms threshold

With the expansion board enabled, a deliberate heartbeat interruption triggered a watchdog log entry. The motor service reported the stop 4 ms later, before the PC sent its explicit zero-speed command.

The K10 acknowledged the start and zero-speed commands in ten 10-second runs and two 60-second runs. The logs show no watchdog timeouts in those twelve runs. The remaining minute runs and the proposed three-minute run were canceled. The largest measured interval between PC heartbeat sends was 39.74 ms. This build did not record individual heartbeat arrival times. Command acknowledgements and firmware logs leave shaft rotation and physical stopping time unmeasured.

[S0 trial traces](watchdog-200ms-motion-20261130-233948/) · [Reviewed application images and checksums](firmware/)

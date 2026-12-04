# K10 heartbeat watchdog investigation

The [watchdog report](k10-watchdog-report.md) describes the early S0 stops, the timing measurements, and the bench results with a 200 ms threshold. The [capture notes](k10-observability.md) explain the measurement points. The [firmware index](firmware/) describes each application image.

`servo_s0.py` reproduces the S0 run. `k10_capture.py` reads board logs and metrics. `k10_radio_capture.sh` sets up a temporary monitor interface while Ethernet carries the test traffic. The three `.patch` files show the watchdog timestamp ordering change, watchdog logging, and AsyncUDP queue timing, respectively.

The `heartbeat-sweep*` files record the initial heartbeat-interval sweep and recovered or extended trials. The `heartbeat-timestamp*` files contain the timestamped trial inputs, timeout events, and comparison plots.

| Capture folder suffix | Measurement |
| --- | --- |
| `bench-20261130-102124` | Host and board logs for the S0 reproduction |
| `http-20261130-103156` | Three trials sending heartbeats over HTTP |
| `transport-20261130-102743`, `transport-20261130-102858` | PC transmit scheduler and ICMP comparisons |
| `transport-20261130-094821` | UDP application callback timing |
| `queue-20261130-102650`, `transport-20261130-102706`, `transport-20261130-102811` | Queue timestamps with serial correlation and a quiet one-minute trial |
| `transport-20261130-103925` | Home access-point baseline |
| `transport-20261130-105251`, `transport-20261130-105340` | Direct K10 Wi-Fi comparison |
| `transport-20261130-230625`, `transport-20261130-230732` | Three short and one longer Ethernet trial |
| `radio-20261130-222001`, `transport-20261130-222001` | Queue serial log and Ethernet trials alongside the unsuccessful laptop monitor capture |
| `wifi-rx-20261130-225404`, `transport-20261130-225501` | Driver-handoff timestamps, pause control, and two regular runs |
| `wifi-radio-20261130-230729`, `transport-20261130-230847` | Hardware receive timestamps, pause control, and two regular runs |
| `200ms-20261130-233208`, `transport-20261130-233438` | Six deliberate pauses and one regular run at the 200 ms threshold |
| `200ms-motion-20261130-233948` | S0 watchdog stop control and timed motion trials |

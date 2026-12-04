# K10 firmware application images

These ESP32-S3 application images are from the K10 watchdog investigation. They target the contest K10 and use the original July 2026 application, build `8341ec4`, as their base. The [watchdog report](../k10-watchdog-report.md) explains the observations and bench results. [SHA256SUMS](SHA256SUMS) records the image hashes.

| Image | Purpose |
| --- | --- |
| `watchdog-original-app.bin` | Original 50 ms application extracted from the factory partition |
| `watchdog-original-100ms-app.bin` | Original application with a 100 ms threshold, verified offline |
| `watchdog-original-200ms-app.bin` | Original application with a 200 ms threshold, tested on the bench |
| `watchdog-snapshot-first-app.bin` | Reads the last heartbeat time before sampling the clock |
| `watchdog-observe-app.bin` | Adds watchdog timing logs |
| `watchdog-udp-ingress-app.bin` | Adds UDP callback timing |
| `watchdog-udp-queue-app.bin` | Adds AsyncUDP queue timing |
| `watchdog-wifi-rx-app.bin` | Adds timing at the Wi-Fi driver handoff |
| `watchdog-wifi-radio-app.bin` | Adds the radio receive timestamp |

The published files contain the verified application image. The full raw flash readback remains in the local diagnostic archive.

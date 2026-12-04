"""Capture read-only K10 logs and metrics as timestamped JSON Lines."""
import argparse
import gzip
import json
import re
import time
from datetime import datetime, timezone
from urllib.request import ProxyHandler, build_opener


PRIVATE = re.compile(r"(?i)token|password|passwd|ssid|credential|\bwi-?fi\b|RX\s*(41|47|48)")
LOGS = ("debug", "svc", "bot", "esp")


def capture(host, output, duration, interval):
    opener = build_opener(ProxyHandler({}))
    previous = {}
    seen = {name: set() for name in LOGS}

    def emit(kind, **fields):
        item = {
            "utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "host_monotonic_ns": time.monotonic_ns(),
            "kind": kind,
            **fields,
        }
        print(json.dumps(item), file=output, flush=True)

    def read(path):
        with opener.open(f"http://{host}/api/{path}", timeout=1) as response:
            data = response.read(262145)
        if len(data) > 262144:
            raise ValueError("Response too large")
        if data.startswith(b"\x1f\x8b"):
            data = gzip.decompress(data)
        return json.loads(data)

    def snapshot(path):
        try:
            return read(path)
        except (OSError, ValueError) as exc:
            emit("read_error", endpoint=path, error=type(exc).__name__)
            return None

    start = time.monotonic()
    emit("capture_start", host=host, duration_s=duration, debug_interval_s=interval)
    build = snapshot("buildinfo.json")
    if isinstance(build, dict):
        emit("build", data=build)
    next_status = start
    next_poll = start
    last_uptime = None
    while time.monotonic() - start < duration:
        now = time.monotonic()
        record_status = now >= next_status
        if record_status:
            metrics = snapshot("metrics/sensors")
            if isinstance(metrics, dict):
                uptime = metrics.get("uptime_ms")
                if isinstance(uptime, int):
                    if last_uptime is not None and uptime < last_uptime:
                        emit("board_restart", previous_uptime_ms=last_uptime, uptime_ms=uptime)
                        previous.clear()
                        for keys in seen.values():
                            keys.clear()
                    last_uptime = uptime
                emit("metrics", data=metrics)
            next_status = now + 2
        for name in LOGS if record_status else ("debug",):
            rows = snapshot(f"logs/{name}")
            if not isinstance(rows, list):
                continue
            keys = {(row["ts"], row["level"], row.get("source"), row["message"]) for row in rows}
            if len(rows) == 40 and previous.get(name) and keys.isdisjoint(previous[name]):
                emit("possible_log_overwrite", logger=name)
            previous[name] = keys
            for row in rows:
                ts, level, source, message = row["ts"], row["level"], row.get("source"), row["message"]
                key = (ts, level, source, message)
                if key in seen[name]:
                    continue
                emit("log", logger=name, k10_uptime_ms=ts, level=level,
                     source="<redacted>" if PRIVATE.search(source or "") else source,
                     message="<redacted>" if PRIVATE.search(message) else message)
            seen[name] = keys
        next_poll = max(next_poll + interval, time.monotonic())
        time.sleep(max(0, next_poll - time.monotonic()))
    emit("capture_end")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host")
    parser.add_argument("output")
    parser.add_argument("--seconds", type=int, default=20)
    parser.add_argument("--poll-ms", type=int, default=350)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 600 or not 100 <= args.poll_ms <= 2000:
        parser.error("use 1–600 seconds and a polling interval of 100–2000 ms")
    with open(args.output, "x", encoding="utf-8") as output:
        capture(args.host, output, args.seconds, args.poll_ms / 1000)

"""One S0 continuous-speed command over UDP. Run only on an unloaded bench."""
import argparse
import getpass
import json
import signal
import socket
import struct
import sys
import threading
import time


def run(host, token, seconds, trace=None):
    if len(token) != 5 or not token.isascii() or not token.isprintable():
        raise ValueError("Expected five printable ASCII characters from the TFT")
    end = threading.Event()
    fault = threading.Event()
    largest_gap = 0.0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, 24642))  # kernel filters replies by source IP and port

        def command(frame):
            if trace is not None:
                trace.append({"kind": "command_send", "host_monotonic_ns": time.monotonic_ns(),
                              "action": frame[0]})
            sock.send(frame)
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                sock.settimeout(max(0.0001, deadline - time.monotonic()))
                reply = sock.recv(2048)
                if reply[:1] != frame[:1]:
                    continue
                if len(reply) != 10 or reply[1] != 0:
                    raise RuntimeError(f"Action {frame[0]:02x}: invalid or rejected ACK")
                seq, ms = struct.unpack(">II", reply[2:])
                if trace is not None:
                    trace.append({"kind": "command_ack", "host_monotonic_ns": time.monotonic_ns(),
                                  "action": frame[0], "k10_uptime_ms": ms, "rx_seq": seq})
                print(f"K10 {ms:>10} ms  seq {seq}  ACK {frame[0]:02x}", flush=True)
                return
            raise TimeoutError(f"Missing ACK for action {frame[0]:02x}")

        def heartbeat():
            nonlocal largest_gap
            last = time.monotonic()
            try:
                while not end.is_set():
                    now = time.monotonic()
                    largest_gap = max(largest_gap, now - last)
                    if now - last >= 0.050:
                        break
                    if trace is None:
                        sock.send(b'\x43')
                    else:
                        before = time.monotonic_ns()
                        sock.send(b'\x43')
                        trace.append({"kind": "heartbeat_send", "host_monotonic_ns": before,
                                      "send_finished_ns": time.monotonic_ns()})
                    last = now
                    end.wait(0.025)
                else:
                    return
            except OSError:
                pass
            fault.set()

        worker = threading.Thread(target=heartbeat)
        registered = configured = False
        try:
            command(b'\x41' + token.encode('ascii'))
            registered = True
            worker.start()
            configured = True  # configuration may execute even if its ACK is lost
            command(bytes.fromhex('22 01 02'))
            command(bytes.fromhex('23 01 00'))
            if fault.is_set():
                raise RuntimeError("Heartbeat failed before motion")
            command(bytes.fromhex('23 01 64'))
            if fault.wait(seconds):
                raise RuntimeError("Local heartbeat failed during hold")
        finally:
            frames = ([bytes.fromhex('23 01 00')] if configured else [])
            if registered:
                frames.append(b'\x28')
            frames.append(b'\x42')
            errors = []
            try:
                for frame in frames:
                    try:
                        command(frame)
                    except (RuntimeError, OSError) as exc:
                        errors.append(f"{frame[0]:02x}: {exc}")
            finally:
                end.set()
                if worker.ident is not None:
                    worker.join()
            print(f"Maximum local heartbeat gap {largest_gap * 1000:.1f} ms")
            if errors:
                raise RuntimeError("Cleanup unconfirmed: " + ", ".join(errors))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host")
    parser.add_argument("--seconds", type=int, choices=(10, 60), default=10)
    parser.add_argument("--trace", help="Save host send times and K10 ACK metadata to a new JSONL file")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    token = getpass.getpass("TFT token: ")
    if args.trace is None:
        run(args.host, token, args.seconds)
    else:
        with open(args.trace, "x", encoding="utf-8") as output:
            trace = []
            try:
                run(args.host, token, args.seconds, trace)
            finally:
                for item in sorted(trace, key=lambda item: item["host_monotonic_ns"]):
                    print(json.dumps(item), file=output)

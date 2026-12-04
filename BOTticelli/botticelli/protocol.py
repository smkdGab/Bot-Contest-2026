"""K10 wire replies, sensor frames and the single UDP dispatcher."""
from dataclasses import dataclass
from collections import deque
import json
import multiprocessing
import queue
import socket
import struct
import sys
import threading
import time


STATUS = {1:'invalid parameters', 2:'invalid values', 3:'operation failed / device unsupported',
          4:'service not started', 5:'unknown service', 6:'unknown command', 7:'not master'}
ACTION_NAMES = {0x41:'register (token hidden)', 0x42:'unregister', 0x28:'stop DC motors',
                0x22:'configure servo', 0x24:'set servo angle', 0x23:'set servo speed'}


class DebugTrace:
    """Bounded asynchronous stderr output; control threads never write to a terminal."""
    def __init__(self, stream=None, *, wire=False):
        self.wire = wire
        self.beats, self.last_beat, self.max_gap = 0, 0., 0.
        self.stream = stream if stream is not None else sys.stderr
        self.started = time.monotonic()
        self.lines = queue.Queue(maxsize=256)
        self.done = threading.Event()
        self.dropped = 0
        self.thread = threading.Thread(target=self._write, name='k10-debug', daemon=True)
        self.thread.start()

    def __call__(self, event, detail='', packet=None):
        if self.done.is_set():
            return
        if not self.wire:
            if event == 'MATCH':
                event = 'ACK'
                for action, name in ACTION_NAMES.items():
                    detail = detail.replace(f'action=0x{action:02x}', name)
                detail = detail.replace('status=0x00', 'OK')
            if event in ('RX', 'WAIT') or event == 'DATA' and detail == 'ok=True':
                return
            if event == 'TX' and packet == b'\x43':
                self.beats += 1
                now = time.monotonic()
                if self.last_beat:
                    self.max_gap = max(self.max_gap, now-self.last_beat)
                self.last_beat = now
                if self.beats % 40:
                    return
                event, detail, packet = 'HEARTBEAT', f'{self.beats} sent; largest gap {self.max_gap*1000:.1f} ms', None
            elif packet:
                action = packet[0]
                name = ACTION_NAMES.get(action, f'action 0x{action:02x}')
                if action in (0x22, 0x23, 0x24) and len(packet) >= 3:
                    channels = ', '.join(f'S{i}' for i in range(6) if packet[1] & (1 << i))
                    value = ({0:'180-degree', 1:'270-degree', 2:'continuous'}.get(packet[2], '?')
                             if action == 0x22 else f'{struct.unpack_from(">h", packet, 2)[0]} degrees'
                             if action == 0x24 and len(packet) == 4 else f'{struct.unpack_from("b", packet, 2)[0]}%')
                    name += f': {channels} → {value}'
                detail, packet = f'{detail}: {name}', None
            if len(detail) > 220:
                detail = detail[:220] + ' … (use --debug-wire for full data)'
        wire = ''
        if packet is not None:
            # Register may echo a token on old firmware; Wi-Fi frames contain credentials.
            hex_bytes = f'{packet[0]:02x} <redacted>' if packet and packet[0] in (0x41, 0x47, 0x48) else packet.hex(' ')
            wire = f' bytes={len(packet)} hex={hex_bytes}'
        line = f'DEBUG +{time.monotonic()-self.started:09.3f}s {event:<10} {detail}{wire}\n'
        try:
            self.lines.put_nowait(line)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        while not self.done.is_set() or not self.lines.empty():
            try:
                line = self.lines.get(timeout=.05)
            except queue.Empty:
                continue
            try:
                if self.dropped:
                    dropped, self.dropped = self.dropped, 0
                    self.stream.write(f'DEBUG dropped {dropped} trace lines: output is too slow\n')
                self.stream.write(line)
                self.stream.flush()
            except (OSError, ValueError):
                self.done.set()
                return

    def close(self):
        self.done.set()
        self.thread.join(timeout=.5)


@dataclass(frozen=True)
class LidarFrame:
    frame_id: int
    timestamp_ms: int
    received_at: float  # local monotonic seconds, never the bot's clock
    values_mm: tuple[int, ...]

    def fresh(self, now: float, threshold: float) -> bool:
        return 0 <= now - self.received_at <= threshold


def decode_frame(body: bytes, received_at: float) -> LidarFrame:
    """Decode after diagnostics removal, with exact full-matrix length validation."""
    if len(body) != 1034:
        raise ValueError(f'Invalid LiDAR length: {len(body)} payload bytes; expected 1034 (1042 UDP bytes including diagnostics)')
    if body[0] != 0x8F or body[1] != 0:
        raise ValueError(f'Invalid LiDAR action 0x{body[0]:02x} or status 0x{body[1]:02x}')
    frame_id, timestamp, count = struct.unpack_from('<HIH', body, 2)
    if count != 512:
        raise ValueError('Expected full 64 x 8 LiDAR frame')
    return LidarFrame(frame_id, timestamp, received_at, struct.unpack_from('<512H', body, 10))


@dataclass(frozen=True)
class SensorReading:
    name: str
    received_at: float
    values: dict


def decode_sensor(body: bytes, now: float) -> SensorReading:
    if len(body) < 2 or body[1] != 0:
        raise ValueError("Invalid sensor status")
    action = body[0]
    if action == 0x9F and len(body) == 12:
        frame, heading, x, y, z = struct.unpack_from("<HHhhh", body, 2)
        return SensorReading("compass", now, dict(frame_id=frame, heading_deg=heading,
                                                  field_ut=[x, y, z]))
    if action == 0xAF and len(body) == 12:
        frame, x, y, z = struct.unpack_from("<Ihhh", body, 2)
        return SensorReading("imu", now, dict(frame_id=frame, accel_mg=[x, y, z]))
    if action == 0xA0 and len(body) == 13:
        frame, direction, x, y, z = struct.unpack_from("<IBhhh", body, 2)
        if direction > 5:
            raise ValueError("Invalid bump direction")
        return SensorReading("bump", now, dict(frame_id=frame, direction=direction, accel_mg=[x, y, z]))
    if action == 0x7F and len(body) >= 10:
        frame, width, height, blocks, arrows = struct.unpack_from("<HHHBB", body, 2)
        if blocks > 8 or arrows > 8 or not width or not height or len(body) != 10+10*(blocks+arrows):
            raise ValueError("Invalid HuskyLens frame")
        items = [list(struct.unpack_from("<HHHHBB", body, 10+i*10)) for i in range(blocks+arrows)]
        return SensorReading("vision", now, dict(frame_id=frame, width=width, height=height,
                                                 blocks=items[:blocks], arrows=items[blocks:]))
    raise ValueError("Invalid sensor action or exact payload length")


def decode_reply(kind, body):
    if kind=='raw': return body
    if kind=='ack': return {'ok':True}
    if kind=='ping': return {'pong':True}
    if kind=='name': return {'name':body[2:].decode('utf8')}
    if kind=='battery':
        if body[2]>100: raise ValueError('Invalid battery percentage')
        return {'battery_percent':body[2]}
    if kind in ('servo','motor','led'):
        m=body[2]; count=6 if kind=='servo' else 4 if kind=='motor' else 5
        if not m or m>=1<<count: raise ValueError('Invalid echoed channel mask')
        size=2 if kind=='servo' else 1 if kind=='motor' else 4
        if len(body)!=3+m.bit_count()*size: raise ValueError('Invalid channel readback length')
        values={}; offset=3
        for ch in range(count):
            if not m & (1<<ch): continue
            if kind=='servo': value=struct.unpack_from('>h',body,offset)[0]
            elif kind=='motor': value=struct.unpack_from('b',body,offset)[0]
            else: value=dict(zip(('red','green','blue','brightness'),body[offset:offset+4]))
            values[f'{"S" if kind=="servo" else "M" if kind=="motor" else "L"}{ch+(kind=="motor")}']=value
            offset+=size
        return {'commanded_degrees' if kind=='servo' else 'commanded_percent' if kind=='motor' else 'leds':values}
    if kind=='board-led': return {'board_leds':json.loads(body[2:].decode('utf8'))}
    if kind=='accel': return {'accel_mg':list(struct.unpack_from('<hhh',body,2))}
    if kind=='imu-config':
        a,b,c,d=struct.unpack_from('<BHBB',body,2)
        return dict(range_code=a,rate_hz=b,power_code=c,hpf_code=d)
    if kind=='bump-config':
        a,b=struct.unpack_from('<HH',body,2); return dict(threshold_mg=a,debounce_ms=b)
    if kind=='algorithm': return dict(algorithm_code=body[2],learned_id_count=struct.unpack_from('<H',body,3)[0])
    if kind=='controls': return dict(zip(('illumination','illumination_supported','rgb','rgb_supported','display','display_supported','sensor_command'),body[2:]))
    if kind=='lidar':
        frame=decode_frame(b'\x8f'+body[1:],time.monotonic())
        return dict(frame_id=frame.frame_id,timestamp_ms=frame.timestamp_ms,distance_mm=frame.values_mm)
    raise ValueError('Unknown response decoder')


def _isolated_stop_frames(motion):
    continuous, positional = int(motion[1]), int(motion[2])
    return (tuple(bytes([0x23, 1 << c, 0]) for c in range(6) if continuous & (1 << c)) +
            (b'\x28',) + tuple(bytes([0x24, 1 << c]) + struct.pack('>h', int(motion[3+c]))
                              for c in range(6) if positional & (1 << c)))


def _observation_heartbeat(sock, address, stop, ready, metrics, motion):
    """Spawn-safe sender: same UDP socket, no receiver, no sensor/UI Python work."""
    last = deadline = time.monotonic()
    parent = multiprocessing.parent_process()
    try:
        while not stop.is_set():
            if parent is not None and not parent.is_alive():
                for frame in _isolated_stop_frames(motion) + (b'\x42',):
                    try:
                        sock.sendto(frame, address)
                    except OSError:
                        pass
                return
            now = time.monotonic()
            gap = (now-last)*1000
            metrics[0], metrics[1] = gap, max(metrics[1], gap)
            if gap > 50 or now >= motion[0]:
                metrics[3] = 1 if gap > 50 else 3
                for frame in _isolated_stop_frames(motion):
                    try:
                        sock.sendto(frame, address)
                    except OSError:
                        pass
                return
            sock.sendto(b'\x43', address)
            metrics[2] += 1
            if metrics[2] == 1:
                ready.set()
            last = now
            deadline += .025
            stop.wait(max(0, deadline-time.monotonic()))
    except OSError:
        metrics[3] = 2
    finally:
        sock.close()  # closes only the child's duplicated descriptor


class K10Transport:
    def __init__(self, host: str, port: int = 24642, timeout: float = 1.0, *, debug=False, event_queue=None):
        self.address = (socket.gethostbyname(host), port)
        self.timeout = timeout
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('', 0))
        self.sock.settimeout(0.02)
        self.done = threading.Event()
        self.heartbeat_done = threading.Event()
        self.fault = threading.Event()
        self.fault_reason = ''
        self.reply_ready = threading.Event()
        self.request_lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.lock = threading.Lock()
        self.pending = None
        self.reply = None
        self.error = None
        self.received = self.other_sender = self.other_action = 0
        self.last_packet_at = self.last_stream_at = None
        self.invalid_events, self.last_event_error = 0, ''
        self.malformed_replies = 0
        self.reply_latency_ms = None
        self.request_started = None
        self.heartbeat_gap_ms = self.heartbeat_max_gap_ms = 0.
        self.heartbeat_count = 0
        # Optional bounded handoff; the sole receiver never calls consumer code.
        self.event_queue = event_queue
        self.activity = deque(maxlen=200) if event_queue is not None else None
        self.activity_lock = threading.Lock()
        self.event_overflow = threading.Event()
        self.lidar = None
        self.lidar_intensity = None
        self.sensors = {}
        self.trace = DebugTrace(wire=debug == 'wire') if debug else None
        self.event_actions, self.background_events = set(), 0
        self.log('OPEN', f'UDP local={self.sock.getsockname()} remote={self.address} timeout={timeout:g}s')
        self.receiver = threading.Thread(target=self._receive, name="k10-receiver", daemon=True)
        self.receiver.start()
        self.heartbeat = None
        self.heartbeat_process = None
        self._isolated_motion = None
        self.motion_deadline = float('inf')
        self.emergency_frames = (b'\x28',)

    @property
    def motion_deadline(self):
        return self._motion_deadline

    @motion_deadline.setter
    def motion_deadline(self, value):
        self._motion_deadline = value
        if self._isolated_motion is not None:
            self._isolated_motion[0] = value

    @property
    def emergency_frames(self):
        return self._emergency_frames

    @emergency_frames.setter
    def emergency_frames(self, frames):
        self._emergency_frames = tuple(frames)
        motion = self._isolated_motion
        if motion is not None:
            continuous = positional = 0
            for frame in self._emergency_frames:
                if frame[0] == 0x23:
                    continuous |= frame[1]
                elif frame[0] == 0x24:
                    channel = frame[1].bit_length()-1
                    motion[3+channel] = struct.unpack('>h', frame[2:])[0]
                    positional |= frame[1]
            # Home targets are published before their masks. No lock in the
            # independent sender can be stranded by a stalled/dead parent.
            motion[1], motion[2] = continuous, positional

    def log(self, event, detail='', packet=None):
        if self.activity is not None:
            # Only numeric wire metadata enters the local monitor. Payloads can
            # contain credentials even in otherwise ordinary device responses.
            if event in ('RX','TX') and packet and packet != b'\x43':
                item = (time.monotonic(), event, f'0x{packet[0]:02X} · {len(packet)} bytes')
            elif event in ('SESSION','CLEANUP','STOP','DROP','FAIL','UNMATCHED','RX-ERROR','TX-ERROR','WATCHDOG'):
                item = (time.monotonic(), 'Client', event)
            else:
                item = None
            if item is not None:
                with self.activity_lock:
                    self.activity.append(item)
        if self.trace is not None:
            self.trace(event, detail, packet)

    def _send(self, frame, detail):
        with self.send_lock:
            try:
                self.sock.sendto(frame, self.address)
            except OSError as error:
                self.log('TX-ERROR', f'{detail}: {error}', frame)
                raise
            self.log('TX', detail, frame)

    def _diagnostics(self, packet):
        return 'rx_seq=%d server_ms=%d' % struct.unpack('>II', packet[-8:])

    def _publish(self, name, reading):
        self.last_stream_at = reading.received_at
        if self.event_queue is not None:
            try:
                self.event_queue.put_nowait((name, reading))
            except queue.Full:
                self.event_overflow.set()

    def _invalid_event(self, packet, error):
        self.invalid_events += 1
        self.last_event_error = f'action 0x{packet[0]:02x}, wire bytes={len(packet)}: {error}'
        if self.trace is not None and (self.trace.wire or packet[0] in self.event_actions):
            self.log('DROP', self.last_event_error)

    def _event_body(self, packet):
        # Verified on running 8341ec4: events omit trailers, ACKs include them.
        size = {0x8F:1034, 0x8E:1034, 0x9F:12, 0xAF:12, 0xA0:13}.get(packet[0])
        if packet[0] == 0x7F and len(packet) >= 10:
            size = 10 + 10*(packet[8]+packet[9])
        if len(packet) == size:
            return packet, 'diagnostics=absent'
        if size is not None and len(packet) == size+8:
            return packet[:-8], self._diagnostics(packet)
        raise ValueError(f'Invalid event length: {len(packet)} bytes; expected {size} or {size+8 if size is not None else "unknown"}')

    def _receive(self):
        while not self.done.is_set():
            try:
                packet, sender = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError as error:
                if not self.done.is_set():
                    self.fault_reason = f'UDP receive failed: {error}'
                    self.log('RX-ERROR', self.fault_reason)
                    self.fault.set()
                    self.reply_ready.set()
                return
            self.log('RX', f'from={sender}', packet)
            if not packet:
                if sender == self.address:
                    self.malformed_replies += 1
                self.log('DROP', 'empty UDP datagram')
                continue
            if sender != self.address:
                self.other_sender += 1
                self.log('DROP', f'unexpected sender={sender}; expected={self.address}')
                continue
            self.received += 1
            self.last_packet_at = time.monotonic()
            if packet[0] in (0x9F, 0xAF, 0xA0, 0x7F, 0x8F, 0x8E) and packet[0] not in self.event_actions:
                self.background_events += 1
            if packet[0] in (0x9F, 0xAF, 0xA0, 0x7F):
                try:
                    body, diagnostics = self._event_body(packet)
                    reading = decode_sensor(body, time.monotonic())
                except ValueError as error:
                    self._invalid_event(packet, error)
                    continue
                with self.lock:
                    previous = self.sensors.get(reading.name)
                    if previous and "frame_id" in previous.values:
                        modulus = 2**32 if reading.name in ("imu", "bump") else 2**16
                        delta = (reading.values["frame_id"]-previous.values["frame_id"]) % modulus
                        if not 0 < delta < modulus//2:
                            if self.trace is not None and (self.trace.wire or packet[0] in self.event_actions):
                                self.log('DROP', f'{reading.name} stale/duplicate frame={reading.values["frame_id"]} previous={previous.values["frame_id"]}')
                            continue
                    self.sensors[reading.name] = reading
                self._publish(reading.name, reading)
                if self.trace is not None and (self.trace.wire or packet[0] in self.event_actions):
                    values = ' '.join(f'{key}={value!r}' for key, value in reading.values.items())
                    self.log('READ', f'{reading.name} {diagnostics} {values}')
                continue
            if packet[0] in (0x8F, 0x8E):
                try:
                    body, diagnostics = self._event_body(packet)
                    frame = decode_frame(b"\x8f"+body[1:], time.monotonic())
                except ValueError as error:
                    self._invalid_event(packet, error)
                    continue
                with self.lock:
                    name = "lidar" if packet[0] == 0x8F else "lidar_intensity"
                    previous = getattr(self, name)
                    if previous is None or 0 < ((frame.frame_id-previous.frame_id) & 0xFFFF) < 0x8000:
                        setattr(self, name, frame)
                    else:
                        if self.trace is not None and (self.trace.wire or packet[0] in self.event_actions):
                            self.log('DROP', f'{name} stale/duplicate frame={frame.frame_id} previous={previous.frame_id}')
                        continue
                self._publish(name, frame)
                if self.trace is not None and (self.trace.wire or packet[0] in self.event_actions):
                    values = f'values={frame.values_mm}' if self.trace.wire else f'{len(frame.values_mm)} cells; min={min(frame.values_mm)} max={max(frame.values_mm)}'
                    self.log('READ', f'{name} frame={frame.frame_id} device_ms={frame.timestamp_ms} {diagnostics} {values}')
                continue
            with self.lock:
                if self.pending is None or packet[0] != self.pending[0]:
                    self.other_action += 1
                    self.log('UNMATCHED', f'action=0x{packet[0]:02x} pending={self.pending}')
                    continue
                action, length = self.pending
                body = packet[:-8]
                # A standard ACK is 2 bytes, PING 5; both append UDP diagnostics.
                short_error = action != 0x44 and len(body) == 2 and 1 <= body[1] <= 7
                valid_length = (length[0] <= len(body) <= length[1]) if isinstance(length, tuple) else len(body) == length
                if not valid_length and not short_error:
                    self.malformed_replies += 1
                    self.error = RuntimeError(f'Malformed reply for action 0x{action:02x}: received {len(packet)} bytes; expected {length} payload bytes plus 8 diagnostics bytes')
                    self.log('DROP', str(self.error))
                else:
                    self.reply = body
                    self.reply_latency_ms = (time.monotonic()-self.request_started)*1000
                    if self.trace is not None:
                        status = 'PING (no status byte)' if action == 0x44 else f'status=0x{body[1]:02x}'
                        self.log('MATCH', f'action=0x{action:02x} {status} {self._diagnostics(packet)}')
                self.pending = None
                self.reply_ready.set()

    def request(self, frame: bytes, *, cleanup: bool = False, length: int | tuple[int, int] = 2,
                allow_status: bool = False, send_before=None, cancelled=None, optional_battery=False) -> bytes | None:
        with self.request_lock:
            if cancelled is not None and cancelled.is_set():
                raise ValueError('Drive input cancelled before transmission')
            if send_before is not None and time.monotonic() > send_before:
                raise ValueError('Servo request expired while waiting; no command sent')
            events = {0x83:(0x8F,), 0x89:(0x8E,), 0x93:(0x9F,), 0xA2:(0xAF, 0xA0), 0x72:(0x7F,)}.get(frame[0], ())
            if events and len(frame) > 1:
                (self.event_actions.update if frame[1] else self.event_actions.difference_update)(events)
            if self.fault.is_set() and not cleanup:
                raise RuntimeError("K10 session failed; start a new session, never replay motion")
            received, other_sender, other_action = self.received, self.other_sender, self.other_action
            with self.lock:
                self.reply_ready.clear()
                self.reply = self.error = None
                self.pending = (frame[0], length)
                self.request_started = time.monotonic()
            try:
                self.log('WAIT', f'action=0x{frame[0]:02x} expected={length} timeout={self.timeout:g}s cleanup={cleanup}')
                self._send(frame, 'cleanup' if cleanup else 'request')
                if not self.reply_ready.wait(self.timeout):
                    last_stream = self.last_stream_at
                    if (optional_battery and frame == b'\x29' and self.motion_deadline == float('inf')
                            and not self.fault.is_set() and last_stream is not None
                            and last_stream >= self.request_started and time.monotonic()-last_stream <= .5):
                        self.log('FAIL', 'Battery reply timed out while validated telemetry continued')
                        return None
                    raise TimeoutError(f'K10 action 0x{frame[0]:02x}: no reply within {self.timeout:g}s; command outcome uncertain. '
                        f'UDP during this request: {self.received-received} packets from bot, '
                        f'{self.other_sender-other_sender} ignored sender, {self.other_action-other_action} unmatched replies'
                        + (f'; {self.fault_reason}' if self.fault_reason else ''))
                if self.fault.is_set() and not cleanup:
                    raise RuntimeError(self.fault_reason or 'K10 receiver failed during request')
                with self.lock:
                    if self.error:
                        raise self.error
                    if self.reply is None:
                        raise RuntimeError("K10 receive dispatcher failed")
                    if frame[0] != 0x44 and self.reply[1] != 0 and not allow_status:
                        raise RuntimeError(f'K10 action 0x{frame[0]:02x}: {STATUS.get(self.reply[1], "unknown status")} (status 0x{self.reply[1]:02x})')
                    if frame[0] != 0x44 and self.reply[1] > 7:
                        self.malformed_replies += 1
                        raise RuntimeError("Unknown K10 response status")
                    if frame[0] == 0x44 and self.reply != frame:
                        self.malformed_replies += 1
                        raise RuntimeError("PING identifier mismatch")
                    return self.reply
            except (OSError, RuntimeError) as error:
                self.log('FAIL', str(error))
                self.fault.set()
                raise
            finally:
                with self.lock:
                    self.pending = None

    def start_heartbeat(self, *, isolated=False):
        if isolated:
            return self._start_observation_heartbeat()
        self.log('HEARTBEAT', 'start interval=25ms limit=50ms; no reply expected')
        def run():
            last = time.monotonic()
            deadline = last
            while not self.heartbeat_done.is_set():
                now = time.monotonic()
                self.heartbeat_gap_ms = (now-last)*1000
                self.heartbeat_max_gap_ms = max(self.heartbeat_max_gap_ms, self.heartbeat_gap_ms)
                if now - last > 0.050 or now >= self.motion_deadline:
                    self.fault_reason = (f'Heartbeat sender gap {(now-last)*1000:.1f} ms exceeded 50 ms; stop/home attempted'
                        if now-last > 0.050 else 'Motion lease expired; stop/home attempted')
                    self.fault.set()
                    self.log('WATCHDOG', self.fault_reason)
                    # No ACK waits here: the sole receiver remains the dispatcher.
                    # Only known stops/home targets, never the expired command.
                    for frame in self.emergency_frames:
                        try:
                            self._send(frame, 'watchdog stop/home')
                        except OSError:
                            pass
                    return  # let the board watchdog expire as well
                if self.fault.is_set():
                    self.log('HEARTBEAT', 'stopped: session faulted')
                    return
                try:
                    self._send(b'\x43', f'heartbeat gap={(now-last)*1000:.2f}ms')
                except OSError as error:
                    self.fault_reason = f'Heartbeat send failed: {error}'
                    self.fault.set()
                    return
                last = now
                self.heartbeat_count += 1
                deadline += 0.025
                self.heartbeat_done.wait(max(0, deadline-time.monotonic()))
        self.heartbeat = threading.Thread(target=run, name="k10-heartbeat", daemon=True)
        self.heartbeat.start()

    def _start_observation_heartbeat(self):
        self.log('HEARTBEAT', 'isolated observation sender interval=25ms limit=50ms')
        ctx = multiprocessing.get_context('spawn')
        stop, ready = ctx.Event(), ctx.Event()
        metrics = ctx.Array('d', 4, lock=False)
        self._isolated_motion = ctx.Array('d', 9, lock=False)
        self.motion_deadline = self.motion_deadline
        self.emergency_frames = self.emergency_frames
        process = ctx.Process(target=_observation_heartbeat,
            args=(self.sock, self.address, stop, ready, metrics, self._isolated_motion), name='k10-observation-heartbeat', daemon=True)
        self.heartbeat_process, self.heartbeat_process_stop = process, stop
        process.start()
        if not ready.wait(3):
            stop.set()
            process.join(timeout=1)
            self.fault.set()
            raise RuntimeError('Observation heartbeat process did not start')
        self.heartbeat_gap_ms, self.heartbeat_max_gap_ms = metrics[0], metrics[1]
        self.heartbeat_count = int(metrics[2])

        def monitor():
            while not self.heartbeat_done.wait(.01):
                self.heartbeat_gap_ms, self.heartbeat_max_gap_ms = metrics[0], metrics[1]
                self.heartbeat_count = int(metrics[2])
                if metrics[3] or not process.is_alive():
                    self.fault_reason = (f'Heartbeat sender gap {metrics[1]:.1f} ms exceeded 50 ms; stop/home attempted'
                        if metrics[3] == 1 else 'Motion lease expired; stop/home attempted'
                        if metrics[3] == 3 else 'Observation heartbeat process failed')
                    self.fault.set()
                    stop.set()
                    return
                if self.fault.is_set():
                    stop.set()
                    return
        self.heartbeat = threading.Thread(target=monitor, name='k10-heartbeat-monitor', daemon=True)
        self.heartbeat.start()

    def close(self):
        self.heartbeat_done.set()
        if self.heartbeat_process is not None and self.heartbeat_process.pid is not None:
            self.heartbeat_process_stop.set()
            self.heartbeat_process.join(timeout=1)
            if self.heartbeat_process.is_alive():
                self.heartbeat_process.terminate()
                self.heartbeat_process.join(timeout=1)
        if self.heartbeat is not None:
            self.heartbeat.join()
        self.done.set()
        self.sock.close()
        self.receiver.join()
        self.log('CLOSE', f'UDP received={self.received} wrong_sender={self.other_sender} unmatched={self.other_action} invalid_events={self.invalid_events}'
                 if self.trace is not None and self.trace.wire else f'{self.received} packets received; {self.background_events} unsolicited sensor packets hidden')
        if self.trace is not None:
            self.trace.close()

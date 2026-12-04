"""Sensor acquisition, explicit servo controls and replay; no driving adapter."""
from collections import Counter, deque
from collections.abc import Mapping
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import copy
import json
import math
from pathlib import Path
import queue
import re
import struct
import sys
import threading
import time
from types import MappingProxyType
from uuid import uuid4

from .primitives import ALGORITHMS, Robot, STREAMS, integer, read_http, read_logs
from .protocol import LidarFrame, STATUS, decode_frame, decode_sensor
from .recording import Recorder, read


SERVO_RENEWAL = .30

RATES = dict(lidar=8, intensity=8, imu=10, compass=10, camera=8)
LIDAR_HISTORY_SECONDS = 8
UNITS = dict(lidar='mm', intensity='raw', imu='mg', bump='mg', compass='deg / µT',
             vision='pixels', camera='JPEG', battery='%', logs='board uptime ms', connection='ms')
MODELS = dict(lidar='SEN0682 64×8 DTOF', intensity='SEN0682', imu='LIS2DW12',
              bump='LIS2DW12', compass='BMM350', vision='HuskyLens K210', camera='K10 GC2145', battery='DFR1216')
SENSITIVE = re.compile(r'(?i)(token|password|passwd|ssid|credential|wi-?fi|RX\s*(?:41|47|48))')


def plain(value):
    """JSON-compatible copy of a frozen snapshot."""
    if isinstance(value, Mapping):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, deque)):
        return [plain(v) for v in value]
    return value


def frozen(value):
    if isinstance(value, MappingProxyType):
        return value
    if isinstance(value, Mapping):
        return MappingProxyType({k: frozen(v) for k, v in value.items()})
    if isinstance(value, (list, tuple, deque)):
        return tuple(frozen(v) for v in value)
    return value


def scrub(value, secrets=()):
    """Sanitize device-controlled data before state, recordings, or browser delivery."""
    if isinstance(value, Mapping):
        return {str(k): '<credentials redacted>' if SENSITIVE.search(str(k)) else scrub(v, secrets)
                for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [scrub(v, secrets) for v in value]
    if isinstance(value, str):
        if SENSITIVE.search(value) or any(secret and secret in value for secret in secrets):
            return '<credentials redacted>'
        return ''.join(c if c.isprintable() else f'\\x{ord(c):02x}' for c in value)
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def validate_measurement(name, values):
    """Validate replay measurements with the same wire decoders as live acquisition."""
    try:
        if name in ('lidar', 'intensity'):
            wire = b'\x8f\0' + struct.pack('<HIH', values['frame_id'], values['timestamp_ms'], 512)
            decode_frame(wire + struct.pack('<512H', *values['values_mm']), 0)
        elif name == 'battery':
            value = values['battery_percent']
            if type(value) is not int or not 0 <= value <= 100:
                raise ValueError('Invalid battery value')
        else:
            if name == 'imu':
                wire = b'\xaf\0' + struct.pack('<Ihhh', values['frame_id'], *values['accel_mg'])
            elif name == 'bump':
                wire = b'\xa0\0' + struct.pack('<IBhhh', values['frame_id'], values['direction'], *values['accel_mg'])
            elif name == 'compass':
                wire = b'\x9f\0' + struct.pack('<HHhhh', values['frame_id'], values['heading_deg'], *values['field_ut'])
            elif name == 'vision':
                wire = b'\x7f\0' + struct.pack('<HHHBB', values['frame_id'], values['width'], values['height'], len(values['blocks']), len(values['arrows']))
                wire += b''.join(struct.pack('<HHHHBB', *item) for item in values['blocks']+values['arrows'])
            else:
                raise ValueError('Unknown sensor')
            decode_sensor(wire, 0)
    except (KeyError, TypeError, struct.error) as error:
        raise ValueError(f'Malformed recorded {name} measurement') from error


class SensorState:
    """Shared state reducer; all receive times are seconds from the session origin."""
    def __init__(self):
        self.lock = threading.RLock()
        self.reset()

    def reset(self, *, replay=False):
        self.panels = {name: dict(status='UNAVAILABLE' if replay else 'WAITING', values=None,
            units=unit, received_at=None, error='not recorded' if replay else None, last_error=None, count=0, rate_hz=0)
            for name, unit in UNITS.items()}
        self.histories = {name: deque() for name in ('imu', 'compass', 'bump')}
        self.logs = deque(maxlen=500)
        self.metadata = dict(models=MODELS, requested_rates=RATES)
        self.session = dict(state='WAITING', error=None, cleanup_errors=[])
        self.servos = dict(channels=[], busy=False, error=None)
        self.health = {}
        self.activity = deque(maxlen=200)
        self.board_watchdog_events = 0
        self.jpeg = None
        self.lidar_pair = None
        self.lidar_columns = deque(maxlen=128)
        self.pending_scans = {name: {} for name in ('lidar', 'intensity')}
        self.camera_enabled = False
        self.recording = dict(active=False, file=None, error=None, complete=None)

    def apply(self, kind, data, stamp):
        if kind in ('sensor', 'camera'):
            name = 'camera' if kind == 'camera' else data['name']
            if name not in self.panels:
                raise ValueError('Unknown sensor in recording')
            panel = self.panels[name]
            previous = panel['received_at']
            received = data.get('received_at', stamp)
            if kind == 'sensor':
                self.activity.append((received, name, data['values'].get('frame_id')))
            rate = 1/(received-previous) if previous is not None and received > previous else panel['rate_hz']
            panel.update(values=data['values'], received_at=received, status=data.get('status', 'LIVE'),
                         error=data.get('error'), count=panel['count']+1, rate_hz=rate)
            if data.get('error'):
                panel['last_error'] = data['error']
            if name in self.histories:
                self.histories[name].append(frozen(dict(time=received, values=data['values'])))
            if name in ('lidar', 'intensity'):
                self._pair_lidar(name)
            if name == 'lidar':
                self._remember_lidar_columns(panel)
        elif kind == 'logs':
            self.logs.extend(frozen(row) for row in data['rows'])
            self.board_watchdog_events += sum(bool(re.search(r'(?i)(watchdog|heartbeat.*(?:timeout|expired))', str(row.get('message', '')))) for row in data['rows'])
            self.panels['logs'].update(status='LIVE', received_at=stamp, error=None,
                                       values=dict(rows=len(self.logs)))
        elif kind == 'health':
            self.health = data
            self.panels['connection'].update(status='LIVE', received_at=stamp, values=data)
        elif kind == 'session':
            if 'servos' in data:
                self.servos = copy.deepcopy(data['servos'])
            if 'panel' in data:
                self.panels[data['panel']].update(status=data['status'], error=data.get('error'))
                if data.get('error'):
                    self.panels[data['panel']]['last_error'] = data['error']
            if 'state' in data or 'stop_reason' in data:
                self.session.update(data)
            if 'metadata' in data:
                self.metadata.update(data['metadata'])
        elif kind == 'snapshot':
            self.panels = copy.deepcopy(data['panels'])
            self.lidar_columns.clear()
            if self.panels['lidar']['values'] is not None:
                self._remember_lidar_columns(self.panels['lidar'])
            self.histories = {k: deque(v) for k, v in data['histories'].items()}
            self.logs = deque(data['logs'], maxlen=500)
            self.session = copy.deepcopy(data['session'])
            self.servos = copy.deepcopy(data.get('servos', dict(channels=[], busy=False, error=None)))
            self.health = copy.deepcopy(data['health'])
            self.metadata = copy.deepcopy(data['metadata'])
            self.lidar_pair = frozen(data.get('lidar_pair'))
            for name, cache in self.pending_scans.items():
                cache.clear()
            if 'pending_scans' in data:
                for name, cache in self.pending_scans.items():
                    for received, frame in data['pending_scans'].get(name, [])[-8:]:
                        cache[frame['frame_id'], frame['timestamp_ms']] = (received, frame)
            else:
                for name in self.pending_scans:
                    if self.panels[name]['values'] is not None:
                        self._pair_lidar(name)
            self.board_watchdog_events = self.health.get('board_watchdog_events', 0)
        self.trim(stamp)

    def _remember_lidar_columns(self, panel):
        frame = panel['values']
        minimums = [None] * 64
        for index, distance in enumerate(frame['values_mm']):
            if 100 <= distance <= 5000:
                column = index % 64
                previous = minimums[column]
                if previous is None or distance < previous:
                    minimums[column] = distance
        self.lidar_columns.append((panel['received_at'], frame['frame_id'], tuple(minimums)))

    def _lidar_history(self, now):
        return dict(time=now, scans=[
            scan for scan in self.lidar_columns if scan[0] is not None and now-LIDAR_HISTORY_SECONDS < scan[0] <= now
        ])

    def _pair_lidar(self, name):
        panel = self.panels[name]
        frame = panel['values']
        key = frame['frame_id'], frame['timestamp_ms']
        cache = self.pending_scans[name]
        cache[key] = (panel['received_at'], frame)
        if len(cache) > 8:
            del cache[next(iter(cache))]
        if not all(key in scans for scans in self.pending_scans.values()):
            return
        distance_at, distance = self.pending_scans['lidar'].pop(key)
        intensity_at, intensity = self.pending_scans['intensity'].pop(key)
        if self.lidar_pair:
            old = self.lidar_pair['distance']
            if (key == (old['frame_id'], old['timestamp_ms'])
                    or distance_at < self.lidar_pair['distance_received_at']):
                return
        self.lidar_pair = frozen(dict(distance=distance, intensity=intensity,
            distance_received_at=distance_at, intensity_received_at=intensity_at))

    def trim(self, now):
        for history in self.histories.values():
            while history and history[0]['time'] < now-60:
                history.popleft()

    def view(self, now):
        panels = copy.deepcopy(self.panels)
        for name, panel in panels.items():
            stamp = panel['received_at']
            age = max(0, now-stamp) if stamp is not None else None
            panel['age'] = age
            threshold = 10 if name == 'battery' else 2.5 if name == 'camera' else 1.5 if name == 'logs' else .5
            if panel['status'] == 'LIVE' and age is not None and age > threshold:
                panel['status'] = 'STALE'
        # An impact is an event, not a periodic sample: its absence is normal.
        bump = panels['bump']
        imu = panels['imu']
        if imu['status'] in ('LIVE', 'STALE'):
            bump['status'] = imu['status']
            if not bump['count']:
                bump['values'] = dict(events=0, message='No impacts received')
        if self.session['state'] == 'ERROR':
            panels['connection'].update(status='ERROR', error=self.session['error'])
        elif self.session['state'] == 'CLOSED' and panels['connection']['values'] is not None:
            panels['connection']['status'] = 'STALE'
        histories = {k: [row for row in v if row['time'] >= now-60] for k, v in self.histories.items()}
        return dict(time=now, panels=panels, histories=histories, logs=list(self.logs),
                    lidar_pair=self.lidar_pair,
                    metadata=self.metadata, session=self.session, health=dict(self.health, board_watchdog_events=self.board_watchdog_events),
                    camera_enabled=self.camera_enabled, camera_available=getattr(self, 'camera_available', False), recording=self.recording,
                    servos=self.servos, servo_control_available=False)


class SensorSession(SensorState):
    def __init__(self, robot: Robot, *, secrets=(), recording=None, http_timeout=1, camera_available=False):
        super().__init__()
        self.robot = robot
        self.robot.observation_only = True
        self.secrets = tuple(secrets) + (robot._token,)
        self.origin = time.monotonic()
        self.done = threading.Event()
        self.events = queue.Queue(maxsize=1024)
        self.robot.event_queue = self.events
        self.workers = []
        self.thread = threading.Thread(target=self._run, name='sensor-session', daemon=True)
        self.recorder = None
        self.http_timeout = http_timeout
        self.initial_recording = recording
        self.image_id = 0
        self.servo_lock = threading.Lock()
        self.servo_gate = threading.Lock()
        self.servo_cancel = threading.Event()
        self.device_lock = threading.Lock()
        self.drive_gate = threading.Lock()
        self.drive_key = None
        self.hold_id = None
        self.hold_speed = 0
        self.drive_deadline = 0.
        self.drive_channels = ()
        self.drive_target = (0, 0)
        self.monitor_transport = None
        # Production capture stays disabled until the camera service is fixed.
        # Explicit opt-in exists only for library/mock verification; the CLI
        # and browser expose no override for the known-broken service.
        self.camera_available = camera_available
        self.camera_enabled = camera_available
        if not camera_available:
            self.panels['camera'].update(status='UNAVAILABLE', error='Camera disabled until service fix')

    def start(self):
        if self.initial_recording:
            try:
                self.start_recording(self.initial_recording)
            except FileExistsError:
                raise
            except (OSError, RuntimeError) as error:
                self._recording_failed(str(error))
        self.thread.start()

    def _emit(self, kind, data, stamp=None, jpeg=None):
        stamp = time.monotonic()-self.origin if stamp is None else stamp
        data = scrub(data, self.secrets)
        with self.lock:
            self.apply(kind, data, stamp)
            if jpeg is not None:
                self.jpeg = jpeg
            if self.recorder is not None and self.recording['active']:
                try:
                    if jpeg is None:
                        self.recorder.emit(kind, data, self.origin+stamp)
                    else:
                        self.recorder.emit_image(data, jpeg, self.origin+stamp)
                except (RuntimeError, OSError) as error:
                    self._recording_failed(str(error.__cause__ or '') or str(error))

    def _recording_failed(self, error):
        self.recording.update(active=False, complete=False, error=self.recording['error'] or scrub(error, self.secrets))
        if self.recorder:
            self.recorder.error = self.recorder.error or RuntimeError('Recording incomplete')
            self.recorder.closing.set()

    def _panel_error(self, name, error, status='UNAVAILABLE'):
        self._emit('session', dict(panel=name, status=status, error=str(error)))

    def _worker(self, target, name):
        worker = threading.Thread(target=target, name=name, daemon=True)
        self.workers.append(worker)
        worker.start()

    def _metadata(self):
        info = {}
        for key, paths in (('firmware', ('/api/buildinfo.json', '/buildinfo.json')),
                           ('reported_sensors', ('/api/metrics/sensors',))):
            for path in paths:
                try:
                    value = json.loads(read_http(self.robot.host, path, port=self.robot.http_port,
                        timeout=self.http_timeout, limit=128*1024))
                    if not isinstance(value, (dict, list)):
                        raise ValueError('Expected JSON object or array')
                    info[key] = value
                    break
                except Exception as error:
                    info[key] = dict(error=str(error), status='UNAVAILABLE')
        self._emit('session', dict(metadata=info))

    def _run(self):
        transport = None
        battery_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='sensor-battery')
        battery_request = None
        try:
            self._emit('session', dict(state='CONNECTING', error=None))
            self.robot.connect()
            transport = self.robot.transport
            self.monitor_transport = transport
            transport.event_queue = self.events
            for name, hz in RATES.items():
                if self.done.is_set():
                    return
                status = self.robot.stream(name, hz=hz, allow_status=True)
                if status:
                    self.robot.streams.pop(STREAMS[name][0], None)  # a definite rejection did not enable it
                    panel = 'vision' if name == 'camera' else name
                    self._panel_error(panel, STATUS.get(status, 'Unsupported stream'))
                    if name == 'imu':
                        self._panel_error('bump', STATUS.get(status, 'Unsupported stream'))
            self._emit('session', dict(metadata=self.robot.name()))
            self._emit('session', dict(state='LIVE', error=None))
            if self.camera_available:
                self._worker(self._camera, 'sensor-camera')
            self._worker(self._logs, 'sensor-logs')
            self._worker(self._metadata, 'sensor-metadata')
            battery_at = health_at = 0
            while not self.done.is_set():
                self._drain(transport)
                now = time.monotonic()
                if battery_request is not None and battery_request.done():
                    result = battery_request.result()
                    battery_request = None
                    if 'error' in result:
                        self._panel_error('battery', result['error'])
                    else:
                        self._emit('sensor', dict(name='battery', values=result))
                        if result['battery_percent'] < 5:
                            stamp = time.monotonic()-self.origin
                            self._emit('session', dict(stop_reason='low_battery', stopped_at=stamp,
                                battery_percent_at_stop=result['battery_percent']))
                            raise RuntimeError(f"Battery below 5%; session stopped (reported {result['battery_percent']}% at {stamp:.1f} s)")
                if transport.fault.is_set():
                    raise RuntimeError(transport.fault_reason or 'UDP session fault; restart the CLI to reconnect')
                if now >= battery_at and battery_request is None:
                    # Waiting for the matched reply must not hold up stream updates.
                    battery_request = battery_worker.submit(self.robot.battery, optional=True)
                    battery_at = now+5
                if now >= health_at:
                    self._health(transport)
                    health_at = now+.1
                self.done.wait(.01)
        except Exception as error:
            failure = dict(state='ERROR', error=str(error))
            if isinstance(error, TimeoutError) and transport is not None and transport.request_started is not None:
                last = transport.last_packet_at
                if last is None or last < transport.request_started:
                    failure.update(stop_reason='udp_silent', last_udp_at=None if last is None else last-self.origin,
                                   stopped_at=time.monotonic()-self.origin)
            self._emit('session', failure)
            self._panel_error('connection', error, 'ERROR')
        finally:
            self.done.set()
            if transport is not None:
                self._drain(transport)
                self._health(transport)
            self.servo_cancel.set()
            battery_worker.shutdown(wait=True, cancel_futures=True)
            # An accepted browser action must finish its bounded stop before
            # shared cleanup disables streams and unregisters the master.
            with self.device_lock, self.servo_lock:
                self.robot.close()
            if transport is not None:
                self._drain(transport)
            for worker in self.workers:
                worker.join(timeout=self.http_timeout*3+1)
            self._emit('session', dict(state='ERROR' if self.session['state'] == 'ERROR' else 'CLOSED',
                error=self.session['error'], cleanup_errors=self.robot.cleanup_errors))

    def _drain(self, transport):
        if transport.event_overflow.is_set():
            with self.lock:
                if self.recorder:
                    self._recording_failed('Sensor event handoff overflow; recording incomplete')
            transport.event_overflow.clear()
        while True:
            try:
                name, reading = self.events.get_nowait()
            except queue.Empty:
                break
            stamp = reading.received_at-self.origin
            if isinstance(reading, LidarFrame):
                values = asdict(reading)
                values.pop('received_at')
                name = 'intensity' if name == 'lidar_intensity' else name
            else:
                values = reading.values
            self._emit('sensor', dict(name=name, values=values, received_at=stamp), stamp)

    def _health(self, transport):
        self._emit('health', dict(reply_latency_ms=transport.reply_latency_ms,
            heartbeat_gap_ms=transport.heartbeat_gap_ms, heartbeat_max_gap_ms=transport.heartbeat_max_gap_ms,
            heartbeat_count=transport.heartbeat_count, packets=transport.received,
            last_udp_at=None if transport.last_packet_at is None else transport.last_packet_at-self.origin,
            wrong_sender=transport.other_sender, wrong_action=transport.other_action,
            malformed_packets=transport.invalid_events+transport.malformed_replies,
            last_packet_error=transport.last_event_error))

    def _camera(self):
        failures = 0
        while not self.done.is_set():
            started = time.monotonic()
            interval = 1
            if self.camera_enabled:
                try:
                    jpeg = read_http(self.robot.host, '/cam/snapshot', port=self.robot.http_port,
                                     timeout=self.http_timeout, limit=2*1024*1024)
                    if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
                        raise ValueError('Camera did not return a complete JPEG')
                    self.image_id += 1
                    self._emit('camera', dict(values=dict(image_id=str(self.image_id))), jpeg=jpeg)
                    failures = 0
                except Exception as error:
                    failures += 1
                    interval = min(30, 2**min(failures-1, 5))
                    self._panel_error('camera', f'{error}; retry in {interval} s', 'ERROR')
            self.done.wait(max(0, interval-(time.monotonic()-started)))

    def _logs(self):
        previous = {}
        while not self.done.is_set():
            started = time.monotonic()
            try:
                names = read_logs(self.robot.host, port=self.robot.http_port, timeout=self.http_timeout)
                batch = []
                for logger in names[:16]:
                    if self.done.is_set():
                        break
                    name = logger['name']
                    rows = read_logs(self.robot.host, name, port=self.robot.http_port, timeout=self.http_timeout)
                    # Keep multiplicity of identical rows in each rolling window.
                    rows = scrub(rows, self.secrets)
                    keys = [json.dumps(row, sort_keys=True) for row in rows]
                    current = Counter(keys)
                    fresh = current-previous.get(name, Counter())
                    for row, key in zip(rows, keys):
                        if fresh[key]:
                            batch.append(dict(row, logger=name))
                            fresh[key] -= 1
                    previous[name] = current
                self._emit('logs', dict(rows=batch))
            except Exception as error:
                self._panel_error('logs', error)
            self.done.wait(max(0, .5-(time.monotonic()-started)))

    def snapshot(self):
        with self.lock:
            if self.recorder and self.recorder.error and self.recording['active']:
                self._recording_failed(f'Recording writer failed: {self.recorder.error}; recording incomplete')
            state = self.view(time.monotonic()-self.origin)
            state['servo_control_available'] = self.session['state'] == 'LIVE' and not self.done.is_set()
            return frozen(state)

    def lidar_history(self):
        with self.lock:
            return self._lidar_history(time.monotonic()-self.origin)

    def _require_live(self):
        if self.done.is_set() or self.session['state'] != 'LIVE' or self.robot.transport.fault.is_set():
            raise ValueError('A healthy live session is required')

    def _require_battery(self):
        battery = self.panels['battery']
        if (battery['status'] != 'LIVE' or battery['received_at'] is None
                or time.monotonic()-self.origin-battery['received_at'] > 10
                or battery['values']['battery_percent'] < 5):
            raise ValueError('A fresh battery reading of at least 5% is required')

    def device_command(self, data):
        """UI, lights, and stored audio share the registered observation connection."""
        action = data.get('action')
        fields = {'screen': {'name'}, 'algorithm': {'name'}, 'vision-info': set(),
                  'illumination': {'enabled'}, 'led': {'red', 'green', 'blue'},
                  'sounds': set(), 'play': {'name'}, 'silence': set()}
        if action not in fields or set(data) != fields[action] | {'action'}:
            raise ValueError('Unknown device action or fields')
        if not self.device_lock.acquire(blocking=False):
            raise ValueError('Another device request is in progress')
        try:
            self._require_live()
            if action == 'screen':
                self.robot.screen(data['name'])
            elif action == 'algorithm':
                self.robot.set_camera_algorithm(data['name'])
            elif action == 'vision-info':
                info = self.robot.camera_algorithm()
                name = next((k for k, v in ALGORITHMS.items() if v == info['algorithm_code']), 'unknown')
                return dict(mode=name, learned=info['learned_id_count'],
                            illumination=self.robot.camera_controls()['illumination_supported'])
            elif action == 'illumination':
                self.robot.camera_illumination(data['enabled'])
            elif action == 'led':
                self.robot.led_set(range(5), data['red'], data['green'], data['blue'])
            elif action == 'sounds':
                catalog = self.robot.sound_list()
                return dict(sounds=scrub(catalog.get('sounds', []), self.secrets),
                            playback=scrub(catalog.get('playback_state', 'unknown'), self.secrets))
            elif action == 'play':
                self.robot.sound_play(data['name'])
            else:
                self.robot.sound_stop()
            return dict(ok=True)
        finally:
            self.device_lock.release()

    def drive_command(self, data):
        """A single tab may renew the two-track lease once per returned ticket."""
        action = data.get('action')
        with self.drive_gate:
            if action == 'stop' and set(data) == {'action'}:
                if self.drive_key and self.hold_id is None:
                    self.servo_cancel.set()
                return dict(ok=True)
            self._require_live()
            self._require_battery()
            now = time.monotonic()
            if action == 'arm' and set(data) == {'action', 'left', 'right'}:
                channels = tuple(integer(data[k], 0, 5) for k in ('left', 'right'))
                self._start_servo_lease(channels, (0, 0), now)
            elif action == 'update' and set(data) == {'action', 'ticket', 'left', 'right'}:
                self._validate_servo_lease(None, data['ticket'], now)
                self.drive_target = tuple(integer(data[k], -100, 100) for k in ('left', 'right'))
                self.drive_deadline = now + SERVO_RENEWAL
                self.drive_key = uuid4().hex
            else:
                raise ValueError('Unknown drive action or fields')
            return dict(ticket=self.drive_key)

    def _start_servo_lease(self, channels, speeds, now, hold_id=None):
        with self.servo_gate:
            if not self.servo_lock.acquire(blocking=False):
                raise ValueError('Servo controls are busy')
            configured = {row['channel'] for row in self.servos['channels'] if row['kind'] == 'continuous'}
            if len(set(channels)) != len(channels) or not set(channels) <= configured:
                self.servo_lock.release()
                raise ValueError('Select distinct, configured continuous servo channels')
            self.servo_cancel.clear()
        self.hold_id = hold_id
        self.drive_channels = channels
        self.drive_target = speeds
        self.drive_deadline = now + SERVO_RENEWAL
        self.drive_key = uuid4().hex
        try:
            threading.Thread(target=self._leased_servo_loop, name='leased-servo', daemon=True).start()
        except RuntimeError:
            self.drive_key = self.hold_id = None
            self.servo_lock.release()
            raise

    def _validate_servo_lease(self, hold_id, ticket, now):
        if (self.hold_id != hold_id or not self.drive_key or self.servo_cancel.is_set()
                or now >= self.drive_deadline or ticket != self.drive_key):
            raise ValueError('Servo lease expired. Release the control, then try again.')

    def hold_command(self, data):
        action = data.get('action')
        hold_id = data.get('id')
        fields = {'hold': {'action', 'id', 'channel', 'value'},
                  'hold-renew': {'action', 'id', 'ticket'}, 'hold-release': {'action', 'id'}}
        if (action not in fields or set(data) != fields[action]
                or not isinstance(hold_id, str) or not re.fullmatch(r'[a-f0-9]{32}', hold_id)):
            raise ValueError('Invalid servo hold request')
        with self.drive_gate:
            if action == 'hold-release':
                if self.hold_id == hold_id:
                    self.servo_cancel.set()
                return dict(ok=True)
            self._require_live()
            self._require_battery()
            now = time.monotonic()
            if action == 'hold':
                channel = integer(data['channel'], 0, 5)
                speed = integer(data['value'], -100, 100)
                if speed == 0:
                    raise ValueError('Set a nonzero target speed')
                self._start_servo_lease((channel,), (0,), now, hold_id)
                self.hold_speed = speed
            else:
                self._validate_servo_lease(hold_id, data['ticket'], now)
                self.drive_target = (self.hold_speed,)
                self.drive_deadline = now + SERVO_RENEWAL
                self.drive_key = uuid4().hex
            return dict(ticket=self.drive_key)

    def _leased_servo_loop(self):
        channels = self.drive_channels
        rows = plain(self.servos['channels'])
        previous = None
        error = None
        try:
            self.robot.servo_control_enabled = True
            while not self.done.is_set() and not self.servo_cancel.is_set():
                with self.drive_gate:
                    deadline, target = self.drive_deadline, self.drive_target
                if time.monotonic() >= deadline:
                    break
                self._require_live()
                self._require_battery()
                self.robot.transport.motion_deadline = deadline + .10
                if target != previous:
                    self.robot.leased_servo_speeds(channels, target, deadline, self.servo_cancel)
                    for row in rows:
                        if row['channel'] in channels:
                            row['value'] = target[channels.index(row['channel'])]
                    self._emit('session', dict(servos=dict(channels=rows, busy=True, error=None)))
                    previous = target
                self.servo_cancel.wait(.02)
        except (ValueError, RuntimeError, OSError) as exc:
            error = str(exc)
        finally:
            with self.drive_gate:
                self.drive_key = self.hold_id = None
            try:
                # Keep the independent stop deadline armed while awaiting both zeros.
                for ch in channels:
                    confirmed = self.robot._cleanup(bytes([0x23, 1 << ch, 0]))
                    row = next(r for r in rows if r['channel'] == ch)
                    row['value'] = 0 if confirmed else None
                    if not confirmed:
                        error = 'Continuous servo stop was not confirmed'
                        self.robot.transport.fault.set()
                self.robot.transport.motion_deadline = float('inf')
                self._emit('session', dict(servos=dict(channels=rows, busy=False, error=error)))
            finally:
                self.robot.servo_control_enabled = False
                self.servo_lock.release()

    def servo_command(self, data):
        """Serialize explicit browser actions; busy requests never queue motion."""
        from .primitives import integer, servo_limits
        send_before = time.monotonic()+.25
        if not isinstance(data, dict):
            raise ValueError('Expected a servo action')
        action = data.get('action')
        fields = {'add': {'action', 'channel', 'kind', 'home', 'minimum', 'maximum'},
                  'set': {'action', 'channel', 'value', 'duration'},
                  'remove': {'action', 'channel'}, 'stop': {'action'}}
        if action not in fields or set(data)-fields[action]:
            raise ValueError('Unknown servo action or fields')
        with self.servo_gate:
            if action == 'stop':
                self.servo_cancel.set()
                if self.servo_lock.locked():
                    return  # interrupts the one active pulse; its finally sends zero
            if not self.servo_lock.acquire(blocking=False):
                raise ValueError('Servo action in progress; request was not queued')
            self.servo_cancel.clear()
        try:
            transport = self.robot.transport
            if self.done.is_set() or self.session['state'] != 'LIVE' or not transport or transport.fault.is_set():
                raise ValueError('Servo controls require a healthy live session')
            channel = integer(data.get('channel'), 0, 5) if action != 'stop' else None
            rows = plain(self.servos['channels'])
            row = next((r for r in rows if r['channel'] == channel), None)
            if action == 'add':
                if row is not None:
                    raise ValueError('Remove this channel before configuring it again')
                kind = data.get('kind')
                if type(kind) is not int and kind != 'continuous':
                    raise ValueError('Select 180, 270 or continuous')
                limits = servo_limits(kind, data.get('home'), data.get('minimum', 0), data.get('maximum'))
            elif action in ('set', 'remove') and row is None:
                raise ValueError('Add and configure the channel first')
            if action == 'set':
                continuous = row['kind'] == 'continuous'
                value = integer(data.get('value'), -100 if continuous else row['minimum'],
                                100 if continuous else row['maximum'])
                duration = data.get('duration', .5)
                if continuous and (type(duration) not in (int, float) or duration <= 0
                                   or duration > sys.float_info.max or not math.isfinite(duration)):
                    raise ValueError('Pulse duration must be a positive finite number of seconds')
                self._require_battery()
            self._emit('session', dict(servos=dict(channels=rows, busy=True, error=None)))
            self.robot.servo_control_enabled = True
            try:
                if action != 'stop' and (self.servo_cancel.is_set() or self.done.is_set()):
                    raise ValueError('Servo action cancelled; no motion sent')
                if action == 'add':
                    self.robot.configure_servo(channel, kind, home=data.get('home'),
                        minimum=data.get('minimum', 0), maximum=data.get('maximum'))
                    row = dict(channel=channel, kind=kind, value=None)
                    if limits:
                        row.update(zip(('home', 'minimum', 'maximum'), limits))
                    else:
                        self.robot.servo_reset(channel, bounded=True)  # confirm zero after type configuration
                        row['value'] = 0
                    rows.append(row)
                    rows.sort(key=lambda r: r['channel'])
                elif action == 'set':
                    if continuous:
                        try:
                            transport.motion_deadline = time.monotonic() + self.robot.timeout + .25
                            self.robot.leased_servo_speeds((channel,), (value,), send_before, self.servo_cancel)
                            row['value'] = value
                            self._emit('session', dict(servos=dict(channels=rows, busy=True, error=None)))
                            started = time.monotonic()
                            while not self.servo_cancel.is_set():
                                self._require_live()
                                self._require_battery()
                                now = time.monotonic()
                                remaining = duration - (now - started)
                                if remaining <= 0:
                                    break
                                transport.motion_deadline = now + min(remaining, SERVO_RENEWAL) + .10
                                self.servo_cancel.wait(min(remaining, .05))
                        finally:
                            row['value'] = None
                            self.robot.servo_reset(channel, bounded=True)
                            row['value'] = 0
                    else:
                        self.robot.servo_angle(channel, value, send_before=send_before)
                        self.robot.transport.motion_deadline = float('inf')
                        row['value'] = value
                elif action == 'remove':
                    self.robot.servo_reset(channel, bounded=True)
                    self.robot.continuous.discard(channel)
                    self.robot.homes.pop(channel, None)
                    self.robot.transport.emergency_frames = self.robot._emergency_frames()
                    rows.remove(row)
                else:
                    self.robot.stop()
                    for row in rows:
                        if row['kind'] == 'continuous':
                            row['value'] = 0
                self._emit('session', dict(servos=dict(channels=rows, busy=False, error=None)))
            except Exception as error:
                self._emit('session', dict(servos=dict(channels=rows, busy=False, error=str(error))))
                raise
            finally:
                self.robot.servo_control_enabled = False
        finally:
            self.servo_lock.release()

    def image(self, image_id=None):
        with self.lock:
            values = self.panels['camera']['values']
            if image_id is not None and (not values or str(values.get('image_id')) != image_id):
                return None
            return self.jpeg

    def set_camera(self, enabled):
        if type(enabled) is not bool:
            raise ValueError('Camera enabled must be boolean')
        if enabled and not self.camera_available:
            raise ValueError('Camera disabled until service fix')
        self.camera_enabled = enabled
        self._emit('session', dict(panel='camera', status='WAITING' if enabled else 'UNAVAILABLE',
                                   error=None if enabled else 'Camera disabled until service fix' if not self.camera_available else 'Capture paused by browser'))

    def start_recording(self, path=None):
        with self.lock:
            if self.recording['active']:
                raise ValueError('Recording is already active')
            self.stop_recording()
            path = Path(path) if path else Path('recordings') / (time.strftime('sensors-%Y%m%d-%H%M%S-')+uuid4().hex[:8]+'.jsonl')
            self.recording = dict(active=False, file=scrub(path.name, self.secrets), error=None, complete=None)
            try:
                self.recorder = Recorder(str(path), None, 'sensors', sensor_metadata=scrub(self.metadata, self.secrets), origin=self.origin)
            except (OSError, RuntimeError) as error:
                self._recording_failed(str(error))
                raise
            self.recording['active'] = True
            stamp = time.monotonic()-self.origin
            seed = plain(self.view(stamp))
            seed['pending_scans'] = {name: plain(list(cache.values())) for name, cache in self.pending_scans.items()}
            self.recorder.emit('snapshot', seed, self.origin+stamp)
            if self.jpeg is not None:
                self.recorder.emit_image(dict(values=self.panels['camera']['values'],
                    received_at=self.panels['camera']['received_at']), self.jpeg, self.origin+stamp)

    def stop_recording(self):
        with self.lock:
            recorder, self.recorder = self.recorder, None
            if recorder:
                try:
                    recorder.close()
                    self.recording.update(active=False, complete=not bool(self.recording['error']))
                except RuntimeError as error:
                    self._recording_failed(str(error))

    def close(self):
        self.done.set()
        try:
            if self.thread.ident is not None:
                budget = (len(RATES)+len(self.robot.continuous)+len(self.robot.homes)+5)*self.robot.timeout + 3*self.http_timeout + 3
                self.thread.join(timeout=budget)
                if self.thread.is_alive():
                    raise RuntimeError('Sensor session cleanup did not finish within its bounded deadline')
            else:
                self.robot.close()
        finally:
            self.stop_recording()


class ReplaySession(SensorState):
    """Network-free replay reducer; seeking reconstructs state using recorded time."""
    def __init__(self, path, *, clock=time.monotonic):
        super().__init__()
        self.path = Path(path)
        self.clock = clock
        records = iter(read(path))
        self.header = next(records, {})
        schema = self.header.get('schema')
        if self.header.get('type') != 'metadata' or schema not in (1, 3):
            raise ValueError('Web replay expects sensor schema 3 or driving schema 1')
        self.records = []
        self.duration = 0.
        for record in records:
            stamp = record.get('time')
            if not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or stamp < 0:
                raise ValueError('Invalid recording timestamp')
            if schema == 3:
                kind, data = record['type'], record.get('data')
                if kind not in ('sensor', 'camera', 'logs', 'health', 'session', 'snapshot', 'recording_end') or not isinstance(data, dict):
                    raise ValueError('Invalid sensor recording record')
                if kind == 'sensor':
                    validate_measurement(data.get('name'), data.get('values'))
                elif kind == 'snapshot':
                    if not isinstance(data.get('panels'), dict) or set(data['panels']) != set(UNITS):
                        raise ValueError('Invalid recorded snapshot panels')
                    for name, panel in data['panels'].items():
                        if name in MODELS and name != 'camera' and panel.get('values') is not None and panel.get('count'):
                            validate_measurement(name, panel['values'])
                received = data.get('received_at', stamp)
                if not isinstance(received, (int, float)) or not math.isfinite(received) or received < 0:
                    raise ValueError('Invalid recorded receive time')
            self.duration = max(self.duration, stamp)
            self.records.append(record)
        # Event receive times can precede a health update queued just before draining.
        self.complete = schema == 1 or bool(self.records and self.records[-1]['type'] == 'recording_end' and self.records[-1]['data'].get('complete'))
        if self.path.with_name(self.path.name+'.incomplete').exists():
            self.complete = False
        self.records.sort(key=lambda row: row['time'])
        self.start_time = next((r['time'] for r in self.records if r['type'] == 'snapshot'),
                               self.records[0]['time'] if self.records else 0.)
        self.position = 0.
        self.speed = 1.
        self.playing = False
        self.anchor = clock()
        self.cursor = 0
        self._seek(self.start_time)

    def _seek(self, position):
        self.reset(replay=True)
        self.metadata.update(scrub(self.header.get('session', {})))
        self.cursor = 0
        self.position = position
        self.anchor = self.clock()
        self._advance(position)

    def _advance(self, position):
        while self.cursor < len(self.records) and self.records[self.cursor]['time'] <= position:
            record = self.records[self.cursor]
            stamp, kind, data = record['time'], record['type'], scrub(record.get('data'))
            if self.header['schema'] == 1:
                origin = self.header.get('monotonic_origin', 0)
                if kind == 'lidar':
                    from .recording import lidar_from_dict
                    lidar_from_dict(data)
                    self.apply('sensor', dict(name='lidar', values=data,
                        received_at=data.get('received_at', origin+stamp)-origin), stamp)
                elif kind == 'observation':
                    from .recording import observation_from_dict
                    observation = observation_from_dict(data)
                    if observation.lidar is not None:
                        frame = observation.lidar
                        previous = self.panels['lidar']['received_at']
                        received = frame.received_at-origin
                        if previous is None or received > previous:
                            self.apply('sensor', dict(name='lidar', values=asdict(frame), received_at=received), stamp)
                    for sensor in observation.sensors:
                        # Legacy observations repeat the latest value; keep unique samples.
                        old = self.panels.get(sensor.name, {}).get('received_at')
                        received = sensor.received_at-origin
                        if old is None or received > old:
                            if 'error' in sensor.values:
                                self.apply('session', dict(panel=sensor.name, status='UNAVAILABLE', error=sensor.values['error']), stamp)
                            else:
                                values = dict(battery_percent=sensor.values['percent']) if sensor.name == 'battery' else sensor.values
                                self.apply('sensor', dict(name=sensor.name, values=values, received_at=received), stamp)
                elif kind == 'state':
                    self.session.update(state=str(data))
            elif kind in ('sensor', 'camera', 'logs', 'health', 'session', 'snapshot'):
                if kind == 'camera':
                    self._frame_path(data.get('image'))  # validate all referenced sidecars
                    data['values']['image_id'] = data.get('image')
                self.apply(kind, data, stamp)
                if kind == 'camera':
                    self.panels['camera']['values']['image'] = data.get('image')
            self.cursor += 1
        self.trim(position)

    def _frame_path(self, image):
        if not isinstance(image, str):
            raise ValueError('Missing camera sidecar reference')
        candidate = (self.path.parent / image).resolve()
        root = self.path.with_name(self.path.name+'.frames').resolve()
        if candidate.parent != root or not re.fullmatch(r'\d{8}\.jpg', candidate.name):
            raise ValueError('Invalid camera sidecar path')
        if not candidate.is_file():
            raise ValueError('Missing camera sidecar')
        if candidate.stat().st_size > 2*1024*1024:
            raise ValueError('Camera sidecar exceeds size limit')
        return candidate

    def _now(self):
        return min(self.duration, self.position + (self.clock()-self.anchor)*self.speed) if self.playing else self.position

    def control(self, *, playing=None, position=None, speed=None):
        with self.lock:
            if playing is not None and type(playing) is not bool:
                raise ValueError('Replay playing must be boolean')
            if speed is not None and speed not in (.5, 1, 2):
                raise ValueError('Replay speed must be 0.5, 1, or 2')
            if position is not None and (not isinstance(position, (int, float)) or not math.isfinite(position) or not 0 <= position <= self.duration):
                raise ValueError('Replay position outside duration')
            now = self._now() if position is None else position
            self._seek(now)
            if speed is not None:
                self.speed = speed
            if playing is not None:
                self.playing = playing

    def snapshot(self):
        with self.lock:
            now = self._now()
            self._advance(now)
            result = self.view(now)
            result['replay'] = dict(position=now, start_time=self.start_time, duration=self.duration, speed=self.speed,
                playing=self.playing and now < self.duration, complete=self.complete)
            return frozen(result)

    def lidar_history(self):
        with self.lock:
            now = self._now()
            self._advance(now)
            return self._lidar_history(now)

    def image(self, image_id=None):
        with self.lock:
            if image_id is not None:
                return self._frame_path(image_id).read_bytes()
            values = self.panels['camera']['values']
            if values and values.get('image'):
                return self._frame_path(values['image']).read_bytes()

    def close(self):
        pass

"""Small K10 operations. Units and payloads follow binary-protocol.md."""
import io
import getpass
import gzip
import json
import math
import re
import secrets
import signal
import struct
import sys
import threading
import time
import warnings
import wave
from contextlib import contextmanager
from urllib.request import Request, urlopen
from urllib.error import HTTPError

from .protocol import K10Transport, decode_reply


def read_logs(host, name=None, *, port=80, timeout=1):
    """Read the public log API exposed by the installed logservice.html page."""
    if name is not None and not re.fullmatch(r'[A-Za-z0-9_-]+', name):
        raise ValueError('Invalid logger name')
    path = '/api/logs' + ('/' + name if name is not None else '')
    body = read_http(host, path, port=port, timeout=timeout)
    if body.startswith(b'\x1f\x8b'):
        with gzip.GzipFile(fileobj=io.BytesIO(body)) as compressed:
            body = compressed.read(1024*1024+1)
        if len(body) > 1024*1024:
            raise ValueError('Decompressed log response exceeds size limit')
    rows = json.loads(body)
    required = ('name',) if name is None else ('ts', 'level', 'source', 'message')
    if not isinstance(rows, list) or any(not isinstance(row, dict) or any(k not in row for k in required) for row in rows):
        raise ValueError('Malformed firmware log response')
    # Never expose raw registration frames or credential-related firmware messages.
    for row in rows:
        for key in ('source', 'message'):
            if key in row:
                text = str(row[key])
                row[key] = ('<credentials redacted>' if re.search(
                    r'(?i)(RX\s*(?:41|47|48)|token|password|passwd|ssid|credential|\bwi-?fi\b)', text)
                    else ''.join(c if c.isprintable() else f'\\x{ord(c):02x}' for c in text))
    return rows


def read_http(host, path, *, port=80, timeout=1, limit=1024*1024):
    """Bound both total HTTP read time and size, including slow trickle responses."""
    deadline = time.monotonic() + timeout
    try:
        response = urlopen(f'http://{host}:{port}{path}', timeout=timeout)
    except HTTPError as error:
        # HTTPError owns the response socket too. Release failed camera/log
        # connections immediately rather than waiting for cyclic GC.
        error.close()
        raise
    with response:
        chunks, size = [], 0
        while True:
            if response.isclosed():
                return b''.join(chunks)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('HTTP read deadline exceeded')
            response.fp.raw._sock.settimeout(remaining)
            chunk = response.read1(min(65536, limit + 1 - size))
            if not chunk:
                return b''.join(chunks)
            chunks.append(chunk)
            size += len(chunk)
            if size > limit:
                raise ValueError('HTTP response exceeds size limit')


def read_secret(path, label):
    try:
        with open(path, encoding='utf8') as stream:
            value = stream.read(4097)
    except (OSError, UnicodeError):
        raise ValueError(f'Cannot read {label} file') from None
    if len(value) > 4096:
        raise ValueError(f'{label} file is too large')
    return value.removesuffix('\n').removesuffix('\r')


def private_entry(prompt):
    # getpass uses the controlling terminal even when stdin is redirected.
    with warnings.catch_warnings():
        warnings.simplefilter('error', getpass.GetPassWarning)
        try:
            return getpass.getpass(prompt)
        except (getpass.GetPassWarning, EOFError):
            raise ValueError('Private entry unavailable; use a credential file in noninteractive sessions') from None


def private_token():
    token = private_entry('Five-character TFT token (hidden): ')
    if len(token) != 5 or any(not 33 <= ord(c) <= 126 for c in token):
        raise ValueError('Use five printable ASCII characters shown on the TFT')
    return token


def private_wifi_password():
    return private_entry('WiFi password (hidden): ')


def wifi_frame(ssid, password):
    """Encode the length-prefixed UTF-8 fields documented for SET_WIFI."""
    try:
        network, secret = ssid.encode('utf8'), password.encode('utf8')
    except (AttributeError, UnicodeError):
        raise ValueError('WiFi credentials must be valid UTF-8 strings') from None
    if not 1 <= len(network) <= 255 or len(secret) > 255 or b'\0' in network + secret:
        raise ValueError('WiFi SSID must be 1..255 UTF-8 bytes and password 0..255 bytes, without NUL')
    return b'\x48' + bytes([len(network)]) + network + bytes([len(secret)]) + secret


@contextmanager
def termination_cleanup():
    """Unwind finally blocks on SIGTERM/Ctrl+C; repeated signals allow cleanup."""
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    signals = (signal.SIGINT, signal.SIGTERM)
    previous = {s: signal.getsignal(s) for s in signals}
    def interrupt(signum, frame):
        for s in signals:
            signal.signal(s, signal.SIG_IGN)
        if signum == signal.SIGINT:
            raise KeyboardInterrupt
        raise SystemExit(128 + signum)
    try:
        for s in signals:
            signal.signal(s, interrupt)
        yield
    finally:
        for s, handler in previous.items():
            signal.signal(s, handler)


@contextmanager
def finish_cleanup():
    """Do not interrupt an already-running, bounded network cleanup."""
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    previous = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        for s in previous:
            signal.signal(s, signal.SIG_IGN)
        yield
    finally:
        for s, handler in previous.items():
            signal.signal(s, handler)


STREAMS = {'lidar':(0x83,'lidar',8), 'intensity':(0x89,'lidar_intensity',8),
           'imu':(0xA2,'imu',400), 'compass':(0x93,'compass',50), 'camera':(0x72,'vision',20),
           'bump':(0xA2,'bump',400)}
ALGORITHMS = {'face':0,'tracking':1,'recognition':2,'line':3,'color':4,'tag':5}
SCREENS = {'splash':0,'app-info':1,'huskylens':2,'app-log':3,'svc-log':4,'debug-log':5,'esp-log':6}


def filename(text):
    if not re.fullmatch(r'[A-Za-z0-9_-][A-Za-z0-9_.-]*\.wav',text) or '..' in text or len(text)>48:
        raise ValueError('Use a simple ASCII filename ending in lowercase .wav, at most 48 bytes, without paths or ..')
    return text


def stream_frame(name,hz,fmt,enabled=True):
    action=STREAMS[name][0]
    prefix=bytes([action,int(enabled)])
    if name in ('lidar','intensity'): return prefix+bytes([hz,0])
    if name in ('imu','bump') or name=='compass' and fmt=='u16be': return prefix+struct.pack('>H',hz)
    return prefix+bytes([hz])


def integer(value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'Expected integer {low}..{high}')
    return value


def mask(channels, count):
    value = sum(1 << c for c in {integer(c, 0, count-1) for c in channels})
    if not value:
        raise ValueError('Select at least one channel')
    return value


def servo_limits(kind, home, minimum=0, maximum=None):
    if kind not in (180, 270, 'continuous'):
        raise ValueError('Servo type must be 180, 270 or continuous')
    if kind == 'continuous':
        if home is not None:
            raise ValueError('Continuous servos use speed zero, not a home angle')
        return None
    maximum = kind if maximum is None else maximum
    integer(minimum, 0, kind); integer(maximum, 0, kind)
    if minimum >= maximum or home is None or not minimum <= integer(home, 0, kind) <= maximum:
        raise ValueError('Home and safe limits must satisfy min <= home <= max within servo range')
    return home, minimum, maximum


def wav_bytes(data):
    if len(data) > 300*1024:
        raise ValueError('WAV must be at most 300 KiB including headers')
    try:
        with wave.open(io.BytesIO(data), 'rb') as wav:
            if wav.getcomptype() != 'NONE' or wav.getsampwidth() not in (1, 2) or wav.getnchannels() not in (1, 2) or not 8000 <= wav.getframerate() <= 48000:
                raise ValueError('WAV must be PCM, 8/16-bit, mono/stereo, 8000..48000 Hz')
            if len(wav.readframes(wav.getnframes())) != wav.getnframes()*wav.getnchannels()*wav.getsampwidth():
                raise ValueError('Truncated WAV data')
    except (wave.Error, EOFError) as error:
        raise ValueError('Unsupported or malformed PCM WAV') from error
    return data


class Robot:
    """One registered session; configure selected servos before using them.

    Motion has a bounded lease (default 0.5 s). Repeat motion calls to renew it.
    Cleanup is best-effort; ACKs are not physical position feedback.
    """
    def __init__(self, host, token, *, port=24642, timeout=1.0, http_port=80, geomag_rate_format='u8', debug=False):
        if not host or not re.fullmatch(r'[A-Za-z0-9.-]+', host):
            raise ValueError('Set host to the K10 IP or hostname')
        integer(port, 1, 65535); integer(http_port, 1, 65535)
        if not math.isfinite(timeout) or not .03 <= timeout <= 2:
            raise ValueError('Timeout must be in 0.03..2 seconds')
        if geomag_rate_format not in ('u16be', 'u8'):
            raise ValueError('Unknown compass rate format')
        self.host, self.port, self.timeout = host, port, timeout
        self.http_port, self.geomag_rate_format = http_port, geomag_rate_format
        self.debug = debug
        self._token = token
        self.transport = None
        self.observation_only = False
        self.servo_control_enabled = False
        self.event_queue = None
        self.attempted = self.registered = False
        self.continuous, self.homes, self.streams = set(), {}, {}
        self.cleanup_errors = []

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, kind, value, traceback):
        self.close()
        if kind is None and self.cleanup_errors:
            raise RuntimeError('Cleanup not confirmed: ' + '; '.join(self.cleanup_errors))

    def connect(self):
        if self.registered:
            if self.transport.fault.is_set():
                raise RuntimeError('Session failed; do not reconnect or replay motion')
            return
        if self.attempted:
            raise RuntimeError('Session ended; create a new Robot')
        token, self._token = self._token, ''
        if not isinstance(token, str) or len(token) != 5 or any(not 33 <= ord(c) <= 126 for c in token):
            raise ValueError('Use five printable ASCII characters from the TFT')
        self.transport = K10Transport(self.host, self.port, self.timeout, debug=self.debug, event_queue=self.event_queue)
        try:
            self.attempted = True
            self.transport.log('SESSION', 'register master')
            self.transport.request(b'\x41' + token.encode('ascii'))
            self.registered = True
            self.transport.log('SESSION', 'registration confirmed')
            self.transport.start_heartbeat(isolated=True) if self.observation_only else self.transport.start_heartbeat()
        except BaseException:
            self.close()
            raise
        finally:
            token = ''

    def _request(self, frame, length=2, decoder='ack', **kwargs):
        if not self.registered:
            raise RuntimeError('Open a registered Robot session first')
        optional_device = self.observation_only and frame[0] in (0x51, 0x63, 0x71, 0x74, 0x75, 0x78)
        if optional_device:
            kwargs['allow_status'] = True
        body = self.transport.request(frame, length=length, **kwargs)
        if body is None and decoder == 'raw' and frame == b'\x29':
            return None
        if optional_device and body[1]:
            from .protocol import STATUS
            raise ValueError(f'Device rejected action 0x{frame[0]:02x}: {STATUS[body[1]]}')
        try:
            if decoder in ('servo', 'motor', 'led') and body[2] != frame[1]:
                raise ValueError('Reply channel mask does not match requested channels')
            result = decode_reply(decoder, body)
            if self.debug and isinstance(result, dict):
                self.transport.log('DATA', ' '.join(f'{key}={value!r}' for key, value in result.items()))
            return result
        except (ValueError, struct.error, UnicodeError) as error:
            self.transport.log('DECODE', f'{decoder}: {error}')
            self.transport.fault.set()
            raise ValueError(f'Malformed component reply: {error}') from error

    def _emergency_frames(self):
        return (tuple(bytes([0x23, 1 << c, 0]) for c in sorted(self.continuous)) + (b'\x28',) +
                tuple(bytes([0x24, 1 << c]) + struct.pack('>h', h[0]) for c, h in sorted(self.homes.items())))

    def _lease(self, seconds):
        if self.observation_only and not self.servo_control_enabled:
            raise RuntimeError('Motion is disabled for observation-only sessions')
        if not math.isfinite(seconds) or not 0 < seconds <= 60:
            raise ValueError('Motion lease must be in (0, 60] seconds')
        if not self.registered:
            raise RuntimeError('Open a registered Robot session first')
        self.transport.motion_deadline = time.monotonic() + seconds

    def _motion(self, frame, ttl, send_before=None):
        if self.observation_only and frame[0] not in (0x23, 0x24):
            raise RuntimeError('Only explicitly enabled servo controls are available in the sensor session')
        self._lease(ttl)
        self.transport.log('MOTION', f'action=0x{frame[0]:02x} ACK budget={self.timeout:g}s hold lease={ttl:g}s')
        self.transport.motion_deadline += self.timeout  # bounded ACK wait, heartbeat stays independent
        try:
            result = self._request(frame, **({'send_before': send_before} if send_before is not None else {}))
        except ValueError:
            if not self.transport.fault.is_set():
                self.transport.motion_deadline = float('inf')
            raise
        self._lease(ttl)  # hold duration starts only after a valid, timely ACK
        self.transport.log('MOTION', f'ACK confirmed; hold lease={ttl:g}s started')
        return result

    def configure_servo(self, channel, kind, *, home=None, minimum=0, maximum=None):
        if self.observation_only and not self.servo_control_enabled:
            raise RuntimeError('Servo configuration is disabled for observation-only sessions')
        integer(channel, 0, 5)
        limits = servo_limits(kind, home, minimum, maximum)
        if kind == 'continuous':
            self.continuous.add(channel)  # uncertain type writes still need a stop
        self.homes.pop(channel, None)
        if self.transport is not None:
            self.transport.emergency_frames = self._emergency_frames()
        self._request(bytes([0x22, 1 << channel, {180:0, 270:1, 'continuous':2}[kind]]))
        if limits is not None:
            self.continuous.discard(channel)
            self.homes[channel] = limits
        self.transport.emergency_frames = self._emergency_frames()

    def servo_angle(self, channel, degrees, *, ttl=.5, send_before=None):
        integer(channel, 0, 5)
        if channel not in self.homes:
            raise ValueError('Configure a positional servo with a safe home first')
        _, low, high = self.homes[channel]
        integer(degrees, low, high)
        return self._motion(bytes([0x24, 1 << channel]) + struct.pack('>h', degrees), ttl, send_before)

    def servo_increment(self, channel, delta, *, ttl=.5):
        integer(delta, -270, 270)
        if channel not in self.homes:
            raise ValueError('Configure a positional servo with a safe home first')
        current = self.servo_read(channel)['commanded_degrees'][f'S{channel}']
        _, low, high = self.homes[channel]
        if not low <= current <= high or not low <= current + delta <= high:
            raise ValueError('Reported angle or increment target exceeds safe limits')
        self.servo_angle(channel, current + delta, ttl=ttl)
        return dict(previous_commanded_degrees=current, target_degrees=current+delta)

    def servo_speed(self, channel, percent, *, ttl=.5, send_before=None):
        integer(channel, 0, 5); integer(percent, -100, 100)
        if channel not in self.continuous:
            raise ValueError('Configure a continuous servo first')
        return self._motion(bytes([0x23, 1 << channel, percent & 255]), ttl, send_before)

    def servo_read(self, *channels):
        m = mask(channels, 6)
        return self._request(bytes([0x27, m]), 3 + 2*m.bit_count(), 'servo')

    def leased_servo_speeds(self, channels, speeds, deadline, cancelled):
        """Send continuous speeds under an independent stop deadline."""
        if not self.servo_control_enabled or not 1 <= len(channels) <= 2 or len(speeds) != len(channels):
            raise ValueError('Enable the selected continuous servo channels')
        if len(set(channels)) != len(channels) or not set(channels) <= self.continuous:
            raise ValueError('Select distinct, configured continuous servo channels')
        targets = [integer(speed, -100, 100) for speed in speeds]
        for channel, speed in zip(channels, targets):
            self._request(bytes([0x23, 1 << channel, speed & 255]),
                          send_before=deadline, cancelled=cancelled)

    def motor_speed(self, channel, percent, *, ttl=.5):
        integer(channel, 1, 4); integer(percent, -100, 100)
        return self._motion(bytes([0x21, 1 << (channel-1), percent & 255]), ttl)

    def motor_read(self, *channels):
        m = mask([integer(c, 1, 4)-1 for c in channels], 4)
        return self._request(bytes([0x26, m]), 3 + m.bit_count(), 'motor')

    def ping(self):
        return self._request(b'\x44' + secrets.token_bytes(4), 5, 'ping')

    def set_wifi(self, ssid, password):
        return self._request(wifi_frame(ssid, password))

    def name(self):
        return self._request(b'\x45', (2, 130), 'name')

    def battery(self, *, optional=False):
        if optional:
            reply = self._request(b'\x29', 3, 'raw', allow_status=True, optional_battery=self.observation_only)
            if reply is None:
                return {'error': 'Battery reply timed out while sensor data was arriving'}
            return {'battery_percent': reply[2]} if reply[1] == 0 and reply[2] <= 100 else {'error': 'Battery unavailable'}
        return self._request(b'\x29', 3, 'battery')

    def led_set(self, channels, red, green, blue, brightness=64):
        color = [integer(v, 0, 255) for v in (red, green, blue, brightness)]
        return self._request(bytes([0x51, mask(channels, 5), *color]))

    def led_off(self, *channels):
        return self._request(bytes([0x52, mask(channels, 5)]))

    def led_read(self, *channels):
        m = mask(channels, 5)
        return self._request(bytes([0x54, m]), 3 + 4*m.bit_count(), 'led')

    def board_led_set(self, index, red, green, blue, brightness=64):
        return self._request(bytes([0x31, integer(index, 0, 2),
            *[integer(v, 0, 255) for v in (red, green, blue, brightness)]]))

    def board_led_off(self, index):
        return self._request(bytes([0x32, integer(index, 0, 2)]))

    def board_led_read(self):
        return self._request(b'\x34', (3, 1024), 'board-led')

    def screen(self, name):
        if name not in (*SCREENS, 'next', 'previous'):
            raise ValueError('Unknown screen')
        return self._request(b'\x61' if name == 'next' else b'\x62' if name == 'previous' else bytes([0x63, SCREENS[name]]))

    def read_lidar(self):
        return self._request(b'\x81', 1034, 'lidar')

    def read_imu(self):
        return self._request(b'\xa1', 8, 'accel')

    def imu_config(self):
        return self._request(b'\xa5', 7, 'imu-config')

    def configure_imu(self, range_code, rate_hz, power_code, hpf_code):
        values = [integer(v, 1 if i == 1 else 0, 65535 if i == 1 else 255)
                  for i, v in enumerate((range_code, rate_hz, power_code, hpf_code))]
        return self._request(b'\xa4' + struct.pack('>BHBB', *values))

    def reset_imu(self):
        return self._request(b'\xa6')

    def bump_config(self):
        return self._request(b'\xa8', 6, 'bump-config')

    def configure_bump(self, threshold_mg, debounce_ms):
        return self._request(b'\xa7' + struct.pack('>HH', integer(threshold_mg, 0, 65535), integer(debounce_ms, 0, 65535)))

    def camera_algorithm(self):
        return self._request(b'\x75', 5, 'algorithm')

    def set_camera_algorithm(self, name):
        if name not in ALGORITHMS:
            raise ValueError('Unknown camera algorithm')
        return self._request(bytes([0x74, ALGORITHMS[name]]))

    def camera_controls(self):
        return self._request(b'\x78', 9, 'controls')

    def camera_illumination(self, enabled):
        if type(enabled) is not bool:
            raise ValueError('Use a boolean for illumination')
        if not self.camera_controls()['illumination_supported']:
            raise ValueError('HuskyLens illumination is unsupported by the installed firmware')
        return self._request(bytes([0x71, int(enabled)]))

    def imu_stream_state(self):
        body = self._request(b'\xa3', 5, 'raw')
        if body[2] not in (0, 1) or not 1 <= struct.unpack_from('<H', body, 3)[0] <= 400:
            self.transport.fault.set()
            raise ValueError('Invalid IMU stream state')
        return dict(enabled=bool(body[2]), hz=struct.unpack_from('<H', body, 3)[0])

    def camera_stream_state(self):
        body = self._request(b'\x73', 4, 'raw')
        if body[2] not in (0, 1) or not 1 <= body[3] <= 20:
            self.transport.fault.set()
            raise ValueError('Invalid camera stream state')
        return dict(enabled=bool(body[2]), hz=body[3])

    def reset_lidar(self):
        return self._request(b'\x87')

    def stream(self, name, enabled=True, hz=8, *, allow_status=False):
        if name not in STREAMS:
            raise ValueError('Unknown sensor')
        integer(hz, 1, STREAMS[name][2])
        if type(enabled) is not bool:
            raise ValueError('Use a boolean for stream enable')
        frame = stream_frame(name, hz, self.geomag_rate_format, enabled)
        if self.transport is not None:
            self.transport.log('STREAM', f'{name} enabled={enabled} hz={hz}')
        if enabled:
            self.streams[frame[0]] = frame  # include uncertain enables in cleanup
        reply = self._request(frame, decoder='raw', allow_status=allow_status)
        if not enabled and reply[1] == 0:
            self.streams.pop(frame[0], None)
        return reply[1]

    def latest(self, name, *, max_age=.5):
        if not self.registered:
            raise RuntimeError('Open a registered Robot session first')
        if name not in STREAMS:
            raise ValueError('Unknown sensor')
        if not math.isfinite(max_age) or max_age <= 0:
            raise ValueError('Sensor maximum age must be positive and finite')
        key = STREAMS[name][1]
        with self.transport.lock:
            reading = getattr(self.transport, key) if name in ('lidar', 'intensity') else self.transport.sensors.get(key)
        return reading if reading is not None and time.monotonic()-reading.received_at <= max_age else None

    def read_sensor(self, name, *, timeout=2, hz=8):
        if not self.registered:
            raise RuntimeError('Open a registered Robot session first')
        if name not in STREAMS:
            raise ValueError('Unknown sensor')
        integer(hz, 1, STREAMS[name][2])
        if not math.isfinite(timeout) or not 0 < timeout <= 60:
            raise ValueError('Sensor timeout must be in (0, 60]')
        started = time.monotonic()
        was_enabled = STREAMS[name][0] in self.streams
        try:
            if not was_enabled:
                self.stream(name, hz=hz)
            while time.monotonic()-started < timeout:
                if self.transport.fault.is_set():
                    raise RuntimeError('Sensor session failed')
                reading = self.latest(name)
                if reading is not None and reading.received_at >= started:
                    return reading
                self.transport.done.wait(.01)
            if name == 'bump':
                return None  # no impact is an ordinary result
            self.transport.fault.set()
            raise TimeoutError('No fresh sensor frame before deadline')
        finally:
            if not was_enabled:
                frame = self.streams.get(STREAMS[name][0])
                if frame:
                    self._cleanup(frame[:1] + b'\x00' + frame[2:])
                    self.streams.pop(frame[0], None)

    def read_compass(self, **kwargs):
        return self.read_sensor('compass', **kwargs)

    def read_camera(self, **kwargs):
        return self.read_sensor('camera', **kwargs)

    def read_intensity(self, **kwargs):
        return self.read_sensor('intensity', **kwargs)

    def read_bump(self, **kwargs):
        return self.read_sensor('bump', **kwargs)

    def _http(self, path, method='GET', data=None):
        if not self.registered or self.transport.fault.is_set():
            raise RuntimeError('Open a healthy registered Robot session first')
        url = f'http://{self.host}:{self.http_port}{path}'
        self.transport.log('HTTP-TX', f'{method} {url}', data)
        try:
            headers = {'Content-Type':'audio/wav'} if data is not None else {}
            with urlopen(Request(url, data=data, method=method, headers=headers), timeout=30 if data is not None or method == 'DELETE' else max(2, self.timeout)) as response:
                body = response.read(1024*1024)
                self.transport.log('HTTP-RX', f'status={response.status} {path}', body)
                return body
        except HTTPError as error:
            detail = error.read(1024).decode('utf8', errors='replace').strip()
            self.transport.log('HTTP-ERROR', f'{method} {path}: HTTP {error.code} {detail!r}')
            raise RuntimeError(f'HTTP {error.code} {path}: {detail!r}') from None
        except Exception as error:
            self.transport.log('HTTP-ERROR', f'{method} {path}: {error}')
            raise

    def sound_status(self):
        return json.loads(self._http('/sounds'))

    def sound_list(self):
        return self.sound_status()

    def _sound_idle(self):
        catalog = self.sound_status()
        if catalog.get('playback_state') in ('starting', 'playing', 'stopping') or catalog.get('playing'):
            raise ValueError('Wait for inactive sound playback before this operation')
        return catalog

    def sound_play(self, name):
        filename(name)
        if name not in self._sound_idle().get('sounds', []):
            raise ValueError('Sound is not in the bot catalog; upload it first')
        self._http('/sounds/' + name + '/play', 'POST')

    def sound_upload(self, name, data):
        filename(name); wav_bytes(data)
        if self._sound_idle().get('free_bytes', 0) < len(data) + 128*1024:
            raise ValueError('Upload must leave 128 KiB free')
        self._http('/sounds/' + name, 'POST', data)

    def sound_delete(self, name):
        filename(name); self._sound_idle()
        self._http('/sounds/' + name, 'DELETE')

    def sound_volume(self, percent):
        self._http('/sounds/volume?value=' + str(integer(percent, 0, 100)), 'POST')

    def sound_stop(self):
        self._http('/sounds/stop', 'POST')
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            state = self.sound_status()
            if state.get('playback_state') not in ('starting', 'playing', 'stopping') and not state.get('playing'):
                return
            self.transport.done.wait(.1)
        raise TimeoutError('Sound stop not confirmed within ten seconds')

    def _cleanup(self, frame):
        action = frame[0]
        step = {0x23:'zero continuous servo', 0x28:'stop DC motors', 0x24:'home positional servo',
                0x42:'unregister', 0x83:'disable LiDAR distance stream', 0x89:'disable LiDAR intensity stream',
                0xA2:'disable IMU stream', 0x93:'disable compass stream', 0x72:'disable HuskyLens stream'}[action]
        if action in (0x23, 0x24):
            step += ' ' + ','.join(f'S{ch}' for ch in range(6) if frame[1] & (1 << ch))
        if action == 0x24:
            step += f' to {struct.unpack_from(">h", frame, 2)[0]} degrees'
        prefix = f'{step} (0x{action:02x}): '
        self.transport.log('CLEANUP', step)
        try:
            self.transport.request(frame, cleanup=True)
        except Exception as error:
            self.cleanup_errors[:] = [e for e in self.cleanup_errors if not e.startswith(prefix)] + [prefix + str(error)]
            return False
        self.cleanup_errors[:] = [e for e in self.cleanup_errors if not e.startswith(prefix)]
        return True

    def stop(self):
        if self.transport is None or not self.registered:
            return
        self.transport.motion_deadline = float('inf')
        self.transport.log('STOP', f'continuous={sorted(self.continuous)}; DC motors')
        confirmed = [self._cleanup(bytes([0x23, 1 << ch, 0])) for ch in sorted(self.continuous)]
        confirmed.append(self._cleanup(b'\x28'))
        if not all(confirmed):
            raise RuntimeError('Stop not confirmed: ' + '; '.join(self.cleanup_errors))

    def servo_reset(self, channel, *, bounded=False):
        integer(channel, 0, 5)
        if channel not in self.continuous and channel not in self.homes:
            raise ValueError('Configure the servo before resetting it')
        self.transport.motion_deadline = (time.monotonic()+2*self.timeout+.1 if bounded else float('inf'))
        frame = (bytes([0x23, 1 << channel, 0]) if channel in self.continuous else
                 bytes([0x24, 1 << channel]) + struct.pack('>h', self.homes[channel][0]))
        if not self._cleanup(frame):
            raise RuntimeError('Reset not confirmed: ' + '; '.join(self.cleanup_errors))
        self.transport.motion_deadline = float('inf')
        return {'ok':True}

    def motor_reset(self, channel):
        integer(channel, 1, 4)
        self.transport.motion_deadline = float('inf')
        self._request(bytes([0x21, 1 << (channel-1), 0]), cleanup=True)
        return {'ok':True}

    def reset(self):
        self.stop()
        for channel in sorted(self.homes):
            self.servo_reset(channel)
        return {'ok':True}

    @finish_cleanup()
    def close(self):
        if self.transport is None:
            self._token = ''
            return
        self.transport.motion_deadline = float('inf')
        self.transport.log('SESSION', 'close begin')
        try:
            if self.registered:
                try:
                    self.stop()
                except RuntimeError:
                    pass
                for ch, (home, _, _) in sorted(self.homes.items()):
                    self._cleanup(bytes([0x24, 1 << ch]) + struct.pack('>h', home))
            for frame in self.streams.values():
                self._cleanup(frame[:1] + b'\x00' + frame[2:])
            if self.attempted:
                self._cleanup(b'\x42')
        finally:
            self.transport.close()
            self.transport = None
            self.registered = False
            self._token = ''

"""Loopback-only HTTP/SSE presentation. Browsers never own a bot connection."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import threading
import time
from collections.abc import Mapping
from urllib.parse import parse_qs, urlsplit
import webbrowser

from .primitives import Robot, private_token, read_secret, termination_cleanup, finish_cleanup
from .sensor_session import ReplaySession, SensorSession
from .cli_ui import UsageError


ASSETS = Path(__file__).with_name('web')
FILES = {'/': ('index.html', 'text/html; charset=utf-8'),
         '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
         '/lidar.js': ('lidar.js', 'text/javascript; charset=utf-8'),
         '/lidar-compare.js': ('lidar-compare.js', 'text/javascript; charset=utf-8'),
         '/lidar-thermal.js': ('lidar-thermal.js', 'text/javascript; charset=utf-8'),
         '/lidar-arena.js': ('lidar-arena.js', 'text/javascript; charset=utf-8'),
         '/lidar-objects.js': ('lidar-objects.js', 'text/javascript; charset=utf-8'),
         '/lidar-info.js': ('lidar-info.js', 'text/javascript; charset=utf-8'),
         '/lidar-history.js': ('lidar-history.js', 'text/javascript; charset=utf-8'),
         '/instruments.js': ('instruments.js', 'text/javascript; charset=utf-8'),
         '/device.js': ('device.js', 'text/javascript; charset=utf-8'),
         '/style.css': ('style.css', 'text/css; charset=utf-8'),
         '/plotly.js': ('plotly-cartesian-4.2.0.min.js', 'text/javascript; charset=utf-8'),
         '/PLOTLY-LICENSE': ('PLOTLY-LICENSE', 'text/plain; charset=utf-8')}


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    block_on_close = False

    def __init__(self, session, port=8765):
        self.session = session
        self.stopped = threading.Event()
        self.clients = threading.BoundedSemaphore(16)
        self.snapshot_lock = threading.Lock()
        self.snapshot_at = float('-inf')
        self.snapshot_data = b''
        super().__init__(('127.0.0.1', port), DashboardHandler)
        self.origin = f'http://127.0.0.1:{self.server_port}'

    def snapshot_bytes(self):
        """Share one encoding per refresh across tabs; never hold a bot lock on I/O."""
        with self.snapshot_lock:
            now = time.monotonic()
            if now-self.snapshot_at >= .1:
                snapshot = self.session.snapshot()
                self.snapshot_data = json.dumps(snapshot, allow_nan=False, separators=(',', ':'),
                    default=lambda value: dict(value) if isinstance(value, Mapping) else value).encode()
                self.snapshot_at = now
            return self.snapshot_data

    def server_close(self):
        self.stopped.set()
        super().server_close()


class DashboardHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # No device strings, query parameters, or request bodies in access logs.

    def setup(self):
        super().setup()
        self.connection.settimeout(2)

    def _local(self):
        # Reject DNS rebinding and cross-origin browser writes to this local service.
        if self.headers.get('Host') != f'127.0.0.1:{self.server.server_port}':
            self.send_error(403)
            return False
        return True

    def _headers(self, status, mime, size=None):
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self' 'unsafe-eval'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'self'; frame-ancestors 'none'; object-src 'none'")
        if size is not None:
            self.send_header('Content-Length', str(size))
        self.end_headers()

    def _send(self, body, mime='application/json', status=200):
        self._headers(status, mime, len(body))
        self.wfile.write(body)

    def do_GET(self):
        if not self._local():
            return
        path = urlsplit(self.path).path
        try:
            if path in FILES:
                filename, mime = FILES[path]
                return self._send((ASSETS / filename).read_bytes(), mime)
            if path == '/snapshot':
                return self._send(self.server.snapshot_bytes())
            if path == '/lidar-history':
                history = self.server.session.lidar_history()
                return self._send(json.dumps(history, separators=(',', ':')).encode())
            if path == '/activity':
                session = self.server.session
                with session.lock:
                    rows = list(session.activity)
                transport = getattr(session, 'monitor_transport', None)
                if transport is not None and transport.activity is not None:
                    with transport.activity_lock:
                        wire = list(transport.activity)
                    rows.extend((stamp-session.origin, name, detail) for stamp, name, detail in wire)
                    rows = sorted(rows, key=lambda row: row[0])[-200:]
                return self._send(json.dumps(rows).encode())
            if path == '/frame':
                image_id = parse_qs(urlsplit(self.path).query).get('id', [None])[0]
                data = self.server.session.image(image_id)
                if data is None:
                    return self.send_error(404, 'No recorded camera image')
                return self._send(data, 'image/jpeg')
            if path == '/events':
                return self._events()
            self.send_error(404)
        except (BrokenPipeError, ConnectionError, TimeoutError):
            pass
        except (OSError, ValueError):
            self.send_error(500, 'Dashboard data unavailable')

    def _events(self):
        if not self.server.clients.acquire(blocking=False):
            return self.send_error(503, 'Too many dashboard tabs')
        try:
            self._headers(200, 'text/event-stream; charset=utf-8')
            while not self.server.stopped.is_set():
                # Latest state only: no per-tab event queue, and bounded socket writes.
                self.wfile.write(b'data: '+self.server.snapshot_bytes()+b'\n\n')
                self.wfile.flush()
                self.server.stopped.wait(.1)
        finally:
            self.server.clients.release()

    def do_POST(self):
        if not self._local():
            return
        if self.headers.get('Origin') != self.server.origin or self.headers.get('Content-Type') != 'application/json':
            return self.send_error(403)
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 1024:
                raise ValueError('Invalid request size')
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError('Expected a control object')
            session = self.server.session
            path = urlsplit(self.path).path
            if isinstance(session, ReplaySession):
                if path != '/replay' or set(data)-{'playing', 'position', 'speed'}:
                    raise ValueError('Replay controls only')
                session.control(**data)
            elif path == '/camera' and set(data) == {'enabled'}:
                session.set_camera(data['enabled'])
            elif path == '/servo':
                if data.get('action') in ('hold', 'hold-renew', 'hold-release'):
                    return self._send(json.dumps(session.hold_command(data)).encode())
                session.servo_command(data)
            elif path == '/device':
                return self._send(json.dumps(session.device_command(data)).encode())
            elif path == '/drive':
                return self._send(json.dumps(session.drive_command(data)).encode())
            elif path == '/record' and data == {'active': True}:
                session.start_recording()  # Filename is never supplied by the browser.
            elif path == '/record' and data == {'active': False}:
                session.stop_recording()
            else:
                raise ValueError('Unknown dashboard control')
            self._send(b'{"ok":true}')
        except (ValueError, TypeError, OSError, RuntimeError) as error:
            # Errors contain no request bodies or connection credentials.
            from .sensor_session import scrub
            self._send(json.dumps(dict(error=scrub(str(error), getattr(self.server.session, 'secrets', ())))).encode(), status=400)


@termination_cleanup()
def run(args):
    token = getattr(args, 'token', None)
    args.token = None
    if args.replay:
        if args.record or token is not None or args.token_file:
            raise UsageError('--replay cannot be combined with recording or credentials')
        session = ReplaySession(args.replay)
    else:
        host = args.host or os.environ.get('BOTTICELLI_HOST')
        if not host:
            raise UsageError('Set --host or BOTTICELLI_HOST for a live dashboard')
        if not math.isfinite(args.timeout) or not .03 <= args.timeout <= 2:
            raise UsageError('--timeout must be in 0.03..2 seconds')
        if args.token_file:
            if token is not None:
                raise UsageError('Use either --token or --token-file')
            token = read_secret(args.token_file, 'token')
        if token is None:
            token = private_token()
        robot = Robot(host, token, port=args.port, timeout=args.timeout, http_port=args.http_port,
                      geomag_rate_format=args.geomag_rate_format, debug=args.debug)
        session = SensorSession(robot, secrets=(token,), recording=args.record)
        token = ''
    server = None
    try:
        # Bind before registration; port errors must not claim master ownership.
        server = DashboardServer(session, args.web_port)
        if isinstance(session, SensorSession):
            session.start()
        print(f'Sensor dashboard: {server.origin}  (Ctrl+C ends the session)', flush=True)
        if not args.no_open:
            webbrowser.open(server.origin)
        server.serve_forever(poll_interval=.1)
    finally:
        with finish_cleanup():
            if server:
                server.server_close()
            session.close()
            for error in session.session.get('cleanup_errors', []):
                print(f'Cleanup not confirmed: {error}', file=__import__('sys').stderr)


def add_parser(commands):
    from .hardware import command, integer_between, tft_token
    parser = command(commands, 'dashboard', 'View sensors, control devices and drive configured tracks with a gamepad, or replay offline.')
    parser.add_argument('--host', '--hostname', dest='host', help='K10 address; defaults to BOTTICELLI_HOST')
    parser.add_argument('--port', type=integer_between(1, 65535), default=24642, help='bot UDP port')
    parser.add_argument('--http-port', type=integer_between(1, 65535), default=80, help='bot HTTP port')
    parser.add_argument('--timeout', type=float, default=1., help='UDP reply deadline in seconds, 0.03..2')
    parser.add_argument('--geomag-rate-format', choices=('u8', 'u16be'), default='u8', help='explicit compass rate encoding')
    parser.add_argument('--token', type=tft_token, help='TFT token; omit for a private prompt')
    parser.add_argument('--token-file', type=Path, help='read TFT token from a private file')
    parser.add_argument('--record', metavar='FILE', help='start a new sensor recording; never overwrite')
    parser.add_argument('--replay', metavar='FILE', help='offline sensor or schema-1 driving recording')
    parser.add_argument('--web-port', type=integer_between(1, 65535), default=8765, help='local dashboard port')
    parser.add_argument('--no-open', action='store_true', help='do not automatically open the browser')
    parser.set_defaults(run=run)

"""Sensor dashboard acceptance uses loopback services and offline recordings only."""
from argparse import Namespace
from contextlib import contextmanager
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
import queue
import socket
import sys
import subprocess
import struct
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from botticelli.__main__ import build_parser, replay
from botticelli.config import Config
from botticelli.control import Observation
from botticelli.primitives import Robot, read_http
from botticelli.protocol import SensorReading
from botticelli.recording import Recorder, read
from botticelli.sensor_session import SensorSession, ReplaySession, SensorState, plain
from botticelli.web_dashboard import DashboardServer
from test_hardware import bot  # loopback UDP fixture
from test_runtime_recording import wait_for


@pytest.fixture
def services():
    from PIL import Image
    image = io.BytesIO()
    Image.new('RGB', (2, 2), (50, 100, 150)).save(image, 'JPEG')
    state = dict(jpeg=image.getvalue(), camera_fail=False, logs_fail=False, delay=0,
                 rows=[dict(ts=5, level='ERROR', source='bot', message='heartbeat timeout')], calls=[])
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            state['calls'].append((time.monotonic(), self.path))
            if self.path == '/cam/snapshot':
                time.sleep(state['delay'])
                if state['camera_fail']:
                    return self.send_error(503)
                body = state['jpeg']
            elif self.path == '/api/logs':
                if state['logs_fail']:
                    return self.send_error(404)
                body = json.dumps([dict(name='bot')]).encode()
            elif self.path == '/api/logs/bot':
                body = json.dumps(state['rows']).encode()
            elif self.path == '/api/buildinfo.json':
                body = b'{"version":"loopback", "token":"secret"}'
            elif self.path == '/api/metrics/sensors':
                body = b'{"imu":{"model":"LIS2DW12"}}'
            else:
                return self.send_error(404)
            self.send_response(200)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionError):
                pass
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server.server_port, state
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


@contextmanager
def live(bot, services, **kwargs):
    port, _ = services
    robot = Robot('127.0.0.1', 'test!', port=bot.address[1], http_port=port, timeout=.1)
    kwargs.setdefault('camera_available', True)  # mock camera tests only
    session = SensorSession(robot, secrets=('test!',), **kwargs)
    session.start()
    try:
        wait_for(lambda: session.snapshot()['session']['state'] in ('LIVE', 'ERROR'))
        assert session.snapshot()['session']['state'] == 'LIVE', plain(session.snapshot())
        yield session
    finally:
        session.close()


@contextmanager
def web(session):
    server = DashboardServer(session, 0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def post(server, path, data, *, origin=True):
    headers = {'Content-Type': 'application/json'}
    if origin:
        headers['Origin'] = server.origin
    return urlopen(Request(server.origin+path, data=json.dumps(data).encode(), headers=headers))


def test_live_all_streams_health_camera_metadata_and_cleanup(bot, services):
    with live(bot, services) as session:
        names = ('lidar', 'intensity', 'imu', 'compass', 'vision', 'camera', 'battery')
        wait_for(lambda: 'reported_sensors' in session.snapshot()['metadata'])
        def all_sampled():
            panels = session.snapshot()['panels']
            return all(panels[name]['count'] for name in names)
        wait_for(all_sampled)
        snapshot = session.snapshot()
        for name in names:
            assert snapshot['panels'][name]['status'] == 'LIVE', name
        assert snapshot['panels']['bump']['values']['events'] == 0
        assert snapshot['panels']['vision']['values']['blocks'] == ()
        assert snapshot['metadata']['firmware']['version'] == 'loopback'
        assert snapshot['health']['heartbeat_count'] > 0
        assert snapshot['health']['reply_latency_ms'] is not None
        with pytest.raises(TypeError):
            snapshot['panels']['imu']['values']['accel_mg'][0] = 99
        assert 'secret' not in json.dumps(plain(snapshot))
        assert session.image() == services[1]['jpeg']
    frames = bot.frames()
    assert sum(p[0] == 0x41 for p in frames) == 1
    assert not any(p[0] in (0x21, 0x22, 0x23, 0x24, 0x74, 0xA4, 0xA7) for p in frames)
    assert not bot.active
    assert frames[-1] == b'\x42'
    assert b'\x28' in frames
    assert len([p for p in frames if p[0] == 0xA2 and p[1]]) == 1
    assert all(not worker.is_alive() for worker in session.workers)


@pytest.mark.parametrize('failure', ['reject', 'drop', 'wrong', 'malformed'])
def test_registration_failure_dashboard_retains_explanation_and_cleans_up(bot, failure):
    getattr(bot, failure).add(0x41)
    session = SensorSession(Robot('127.0.0.1', 'test!', port=bot.address[1], timeout=.05))
    session.start()
    wait_for(lambda: session.snapshot()['session']['state'] == 'ERROR')
    session.close()
    assert session.snapshot()['session']['error']
    assert bot.frames()[-1] == b'\x42'
    assert not any(p[0] in (0x21, 0x22, 0x23, 0x24) for p in bot.frames())


def test_unsupported_and_http_failures_are_panel_local_stale_values_preserved(bot, services, monkeypatch):
    bot.reject.add(0x93)
    services[1].update(camera_fail=True, logs_fail=True)
    with live(bot, services) as session:
        wait_for(lambda: session.snapshot()['panels']['camera']['status'] == 'ERROR')
        assert session.snapshot()['panels']['compass']['status'] == 'UNAVAILABLE'
        assert session.snapshot()['session']['state'] == 'LIVE'
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > 1)
        monkeypatch.setattr(bot, 'emit', lambda: None)
        time.sleep(.6)
        assert session.snapshot()['panels']['imu']['status'] == 'STALE'
        assert session.snapshot()['panels']['imu']['values']['accel_mg'] == (1, -2, 1000)
        assert session.snapshot()['panels']['bump']['status'] == 'STALE'
    assert not session.robot.cleanup_errors


def test_logs_deduplicate_with_multiplicity_rollover_and_redaction(bot, services):
    row = dict(ts=10, level='INFO', source='bot', message='<script>window.hacked=1</script>')
    services[1]['rows'] = [row, row, dict(ts=11, level='INFO', source='bot', message='ordinary test! value')]
    with live(bot, services) as session:
        wait_for(lambda: len(session.snapshot()['logs']) == 3)
        time.sleep(.6)
        assert len(session.snapshot()['logs']) == 3
        services[1]['rows'] = [dict(row, ts=12, message='new row')]
        wait_for(lambda: len(session.snapshot()['logs']) == 4)
        assert session.snapshot()['logs'][2]['message'] == '<credentials redacted>'


def test_bounded_handoff_overflow_and_writer_failure_only_stop_recording(bot, services, tmp_path):
    path = tmp_path/'overflow.jsonl'
    with live(bot, services, recording=path) as session:
        session.robot.transport.event_overflow.set()
        wait_for(lambda: session.snapshot()['recording']['complete'] is False)
        before = session.snapshot()['panels']['imu']['count']
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > before)
        assert session.snapshot()['session']['state'] == 'LIVE'
        assert session.snapshot()['recording']['error']
    replay = ReplaySession(path)
    assert not replay.complete
    assert path.with_name(path.name+'.incomplete').exists()


def test_record_roundtrip_jpeg_every_event_pause_seek_and_no_bot_network(bot, services, tmp_path, monkeypatch):
    path = tmp_path/'session.jsonl'
    with live(bot, services, recording=path) as session:
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > 5)
        wait_for(lambda: session.image() is not None)
    rows = list(read(path))
    assert rows[0]['schema'] == 3
    assert rows[-1]['type'] == 'recording_end' and rows[-1]['data']['complete']
    assert 'test!' not in path.read_text() and 'secret' not in path.read_text()
    sensors = [r for r in rows if r['type'] == 'sensor' and r['data']['name'] == 'imu']
    assert len(sensors) >= 6
    camera = next(r for r in rows if r['type'] == 'camera')
    assert (path.parent / camera['data']['image']).read_bytes() == services[1]['jpeg']
    monkeypatch.setattr(socket, 'socket', lambda *a, **k: pytest.fail('Replay opened a network socket'))
    clock = [100.]
    offline = ReplaySession(path, clock=lambda: clock[0])
    offline.control(position=offline.duration)
    snapshot = offline.snapshot()
    assert snapshot['panels']['imu']['values']['accel_mg'] == (1, -2, 1000)
    assert offline.image() == services[1]['jpeg']
    offline.control(position=camera['time'], playing=False)
    frozen_time = offline.snapshot()['time']
    clock[0] += 200
    assert offline.snapshot()['time'] == frozen_time
    offline.control(position=0, playing=True, speed=2)
    clock[0] += .03
    assert offline.snapshot()['time'] == pytest.approx(min(.06, offline.duration))
    offline.control(position=0)
    assert not offline.snapshot()['histories']['imu']
    replay(Namespace(path=path, headless=True))


def test_legacy_replay_missing_channels_and_replay_clock_freshness(tmp_path, monkeypatch):
    path = tmp_path/'legacy.jsonl'
    recorder = Recorder(str(path), Config(), 'real')
    origin = recorder.origin
    recorder.emit('observation', asdict(Observation(sensors=(
        SensorReading('imu', origin+.1, dict(frame_id=1, accel_mg=[1,2,3])),
        SensorReading('battery', origin+.1, dict(percent=85)),
        SensorReading('vision', origin+.1, dict(error='Stream rejected'))))), now=origin+.1)
    recorder.emit('state', 'Disconnected', now=origin+5)
    recorder.close()
    monkeypatch.setattr(socket, 'socket', lambda *a, **k:pytest.fail('Legacy replay opened socket'))
    session = ReplaySession(path)
    session.control(position=.2)
    assert session.snapshot()['panels']['imu']['status'] == 'LIVE'
    assert session.snapshot()['panels']['battery']['values']['battery_percent'] == 85
    assert session.snapshot()['panels']['vision']['status'] == 'UNAVAILABLE'
    session.control(position=3)
    assert session.snapshot()['panels']['imu']['status'] == 'STALE'
    for name in ('camera', 'intensity', 'logs'):
        assert session.snapshot()['panels'][name]['error'] == 'not recorded'


def test_history_and_log_windows_are_bounded():
    state = SensorState()
    for i in range(800):
        state.apply('sensor', dict(name='imu', values=dict(accel_mg=[0,0,1000])), i)
        state.apply('logs', dict(rows=[dict(ts=i, message='row')]), i)
    assert len(state.histories['imu']) == 61
    assert len(state.logs) == 500


def test_multiple_tabs_sse_safe_controls_and_slow_http_do_not_block_bot(bot, services):
    services[1]['delay'] = .3
    with live(bot, services) as session, web(session) as server:
        streams = [urlopen(server.origin+'/events', timeout=2) for _ in range(3)]
        try:
            for stream in streams:
                assert stream.readline().startswith(b'data: ')
            assert sum(p[0] == 0x41 for p in bot.frames()) == 1
            receivers = [t for t in threading.enumerate() if t.name == 'k10-receiver']
            assert len(receivers) == 1
            before = session.snapshot()['panels']['imu']['count']
            time.sleep(.6)  # browsers leave their SSE bodies unread
            assert session.snapshot()['panels']['imu']['count'] > before+5
            assert session.snapshot()['session']['state'] == 'LIVE', plain(session.snapshot())['session']
            with pytest.raises(HTTPError) as error:
                post(server, '/camera', dict(enabled=False), origin=False)
            assert error.value.code == 403
            post(server, '/camera', dict(enabled=False)).close()
            assert not session.camera_enabled
            with pytest.raises(HTTPError):
                post(server, '/motion', dict(speed=10))
            body = urlopen(server.origin+'/snapshot').read()
            assert b'test!' not in body
            assert urlopen(server.origin+'/plotly.js').read(120).startswith(b'/**')
        finally:
            for stream in streams:
                stream.close()


def test_schema3_missing_sidecar_and_path_traversal_rejected(tmp_path):
    path = tmp_path/'bad.jsonl'
    for image in ('../escape.jpg', 'bad.jsonl.frames/00000001.jpg'):
        path.write_text(json.dumps(dict(type='metadata', schema=3))+'\n'+json.dumps(dict(type='camera', time=0, data=dict(image=image, values={})))+'\n')
        with pytest.raises(ValueError, match='sidecar'):
            ReplaySession(path)


def test_cli_dashboard_modes_and_options():
    args = build_parser().parse_args(['dashboard', '--host', '127.0.0.1', '--no-open', '--web-port', '8900'])
    assert args.port == 24642 and args.web_port == 8900 and args.no_open
    assert build_parser().parse_args(['dashboard', '--replay', 'session.jsonl']).replay == 'session.jsonl'


def test_recording_existing_file_never_overwritten(bot, services, tmp_path):
    path = tmp_path/'keep.jsonl'
    path.write_text('keep')
    session = SensorSession(Robot('127.0.0.1', 'test!', port=bot.address[1]), recording=path)
    with pytest.raises(FileExistsError):
        session.start()
    session.close()
    assert path.read_text() == 'keep'
    assert not bot.frames()


def test_dispatch_handoff_only_accepts_valid_unique_events_with_optional_trailers(bot, monkeypatch):
    monkeypatch.setattr(bot, 'emit', lambda: None)
    robot = Robot('127.0.0.1', 'test!', port=bot.address[1], timeout=.1)
    events = robot.event_queue = queue.Queue(maxsize=4)
    robot.connect()
    try:
        target = robot.transport.sock.getsockname()
        target = ('127.0.0.1', target[1])
        frame = b'\xaf\0' + struct.pack('<Ihhh', 1, -10, 20, 1000)
        bot.sock.sendto(frame, target)
        bot.send(frame, target)  # duplicate with a trailer
        bot.send(frame[:2]+struct.pack('<Ihhh', 2, -20, 40, 999), target)
        bot.sock.sendto(frame[:-1], target)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
            other.sendto(frame[:2]+struct.pack('<Ihhh', 3, 0, 0, 0), target)
        wait_for(lambda: events.qsize() == 2 and robot.transport.invalid_events == 1 and robot.transport.other_sender == 1)
        assert events.get_nowait()[1].values['accel_mg'] == [-10,20,1000]
        assert events.get_nowait()[1].values['frame_id'] == 2
        # Saturation is explicit and nonblocking; the receiver still processes ACKs.
        for i in range(3, 10):
            bot.send(frame[:2]+struct.pack('<Ihhh', i, 0,0,1000), target)
        wait_for(robot.transport.event_overflow.is_set)
        assert robot.ping() == dict(pong=True)
        assert events.qsize() == 4
    finally:
        robot.close()


def test_slow_camera_requests_are_bounded_and_do_not_overlap(bot, services):
    services[1]['delay'] = .35
    with live(bot, services, http_timeout=.08) as session:
        wait_for(lambda: session.snapshot()['panels']['camera']['status'] == 'ERROR')
        before = session.snapshot()['panels']['imu']['count']
        time.sleep(1.15)
        assert session.snapshot()['panels']['imu']['count'] > before
        assert session.snapshot()['session']['state'] == 'LIVE'
        calls = [stamp for stamp, path in services[1]['calls'] if path == '/cam/snapshot']
        assert len(calls) == 2 and calls[1]-calls[0] >= .95


def test_disk_failure_is_visible_while_acquisition_continues(bot, services, tmp_path):
    path = tmp_path/'disk.jsonl'
    with live(bot, services) as session:
        session.start_recording(path)
        recorder = session.recorder
        # A file object reporting a disk failure exercises the actual asynchronous writer.
        class FailedFile:
            def write(self, value):
                raise OSError('disk full')
            def close(self):
                recorder_file.close()
        recorder_file = recorder.file
        recorder.file = FailedFile()
        before = session.snapshot()['panels']['imu']['count']
        wait_for(lambda: session.snapshot()['recording']['complete'] is False)
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > before)
        assert session.snapshot()['recording']['error']
        assert session.snapshot()['session']['state'] == 'LIVE'
    assert path.with_name(path.name+'.incomplete').exists()


def test_browser_record_controls_unique_names_and_tab_close_does_not_stop_recording(bot, services, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with live(bot, services) as session, web(session) as server:
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > 1)
        post(server, '/record', dict(active=True)).close()
        tab = urlopen(server.origin+'/events')
        tab.readline()
        tab.close()
        before = session.snapshot()['panels']['imu']['count']
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > before+2)
        assert session.snapshot()['recording']['active']
        post(server, '/record', dict(active=False)).close()
        post(server, '/record', dict(active=True)).close()
        post(server, '/record', dict(active=False)).close()
        recordings = list((tmp_path/'recordings').glob('*.jsonl'))
        assert len(recordings) == 2
        assert all(list(read(path))[-1]['data']['complete'] for path in recordings)
        for path in recordings:
            offline = ReplaySession(path)
            assert offline.snapshot()['panels']['imu']['values'] is not None
            assert offline.snapshot()['time'] == offline.start_time


def test_initial_recording_disk_failure_leaves_live_monitoring_available(bot, services, tmp_path, monkeypatch):
    from botticelli import sensor_session
    def failed(*args, **kwargs):
        raise OSError('disk full')
    monkeypatch.setattr(sensor_session, 'Recorder', failed)
    with live(bot, services, recording=tmp_path/'failed.jsonl') as session:
        assert session.snapshot()['recording']['complete'] is False
        assert 'disk full' in session.snapshot()['recording']['error']
        wait_for(lambda: session.snapshot()['panels']['imu']['count'] > 2)


def test_recording_queue_overflow_is_visible_and_does_not_stop_monitoring(bot, services, tmp_path, monkeypatch):
    release = threading.Event()
    write = Recorder._write
    def delayed(recorder):
        release.wait(2)
        write(recorder)
    monkeypatch.setattr(Recorder, '_write', delayed)
    with live(bot, services) as session:
        try:
            session.start_recording(tmp_path/'queue.jsonl')
            for i in range(260):
                session._emit('health', dict(packets=i))
            assert not session.snapshot()['recording']['active']
            assert 'overflow' in session.snapshot()['recording']['error']
            assert session.snapshot()['session']['state'] == 'LIVE'
        finally:
            release.set()


def test_headless_validation_rejects_malformed_schema3_measurements(tmp_path):
    path = tmp_path/'malformed.jsonl'
    path.write_text(json.dumps(dict(type='metadata', schema=3))+'\n'+json.dumps(dict(type='sensor', time=1,
        data=dict(name='lidar', values=dict(frame_id=1, timestamp_ms=1, values_mm=[1]))))+'\n')
    with pytest.raises(ValueError, match='Malformed recorded lidar'):
        replay(Namespace(path=path, headless=True))


def test_replay_camera_selection_and_frame_requests_remain_exact_across_seeks(tmp_path, services):
    path = tmp_path/'images.jsonl'
    first = services[1]['jpeg']
    second = first[:2]+b'\xff\xfe\x00\x05two'+first[2:]
    recorder = Recorder(str(path), None, 'sensors', sensor_metadata={})
    for stamp, jpeg in ((0, first), (1, second)):
        recorder.emit_image(dict(values=dict(image_id=str(stamp))), jpeg, now=recorder.origin+stamp)
    recorder.close()
    offline = ReplaySession(path)
    initial_id = offline.snapshot()['panels']['camera']['values']['image_id']
    assert offline.image() == first
    offline.control(position=1)
    assert offline.snapshot()['panels']['camera']['values']['image_id'] != initial_id
    assert offline.image() == second
    with web(offline) as server:
        assert urlopen(server.origin+'/frame?id='+initial_id).read() == first
    offline.control(position=0)
    assert offline.image() == first


def test_observation_heartbeat_survives_parent_gil_stall(bot):
    robot = Robot('127.0.0.1', 'test!', port=bot.address[1], timeout=.5)
    robot.observation_only = True
    robot.connect()
    transport = robot.transport
    process = transport.heartbeat_process
    previous = sys.getswitchinterval()
    try:
        with pytest.raises(RuntimeError, match='disabled'):
            robot.configure_servo(0, 'continuous')
        sys.setswitchinterval(.25)
        end = time.monotonic()+.15
        while time.monotonic() < end:
            pass
        sys.setswitchinterval(previous)
        wait_for(lambda: transport.heartbeat_count >= 5)
        assert not transport.fault.is_set(), transport.fault_reason
        assert transport.heartbeat_max_gap_ms < 50
    finally:
        sys.setswitchinterval(previous)
        robot.close()
    assert not process.is_alive()
    assert bot.frames()[-1] == b'\x42'


def test_server_reuses_encoded_snapshot_across_tabs():
    class Session:
        calls = 0
        def snapshot(self):
            self.calls += 1
            return SensorState().view(0)
    session = Session()
    server = DashboardServer(session, 0)
    try:
        first = server.snapshot_bytes()
        assert all(server.snapshot_bytes() is first for _ in range(10))
        assert session.calls == 1
    finally:
        server.server_close()


def test_observation_sender_stops_and_unregisters_if_parent_dies(bot, tmp_path):
    script = tmp_path/'parent.py'
    script.write_text('''from botticelli.protocol import K10Transport
import time
if __name__ == '__main__':
    client = K10Transport('127.0.0.1', PORT)
    client.start_heartbeat(isolated=True)
    client.emergency_frames = (bytes([0x23,4,0]), bytes([0x28]), bytes([0x24,8,0,100]))
    print('ready', flush=True)
    time.sleep(30)
'''.replace('PORT', str(bot.address[1])))
    parent = subprocess.Popen([sys.executable, str(script)], stdout=subprocess.PIPE, text=True)
    try:
        assert parent.stdout.readline().strip() == 'ready'
        parent.terminate()
        parent.wait(timeout=3)
        wait_for(lambda: b'\x42' in bot.frames())
        assert bot.frames()[-4:] == [b'\x23\x04\x00', b'\x28', b'\x24\x08\x00d', b'\x42']
        count = len(bot.packets)
        time.sleep(.1)
        assert len(bot.packets) == count
    finally:
        if parent.poll() is None:
            parent.terminate()
            parent.wait(timeout=3)


def test_camera_failure_backoff_resets_after_recovery(monkeypatch):
    from types import SimpleNamespace
    from botticelli import sensor_session as module
    session = SensorSession(Robot('127.0.0.1', 'test!'), camera_available=True)
    session.origin = 0
    failures = iter([True, True, True, False, True, False])
    def fetch(*args, **kwargs):
        if next(failures):
            raise OSError('Camera unavailable')
        return b'\xff\xd8\xff\xd9'
    waits = []
    session.done = SimpleNamespace(is_set=lambda:len(waits)>=6, wait=lambda seconds:waits.append(seconds))
    monkeypatch.setattr(module, 'read_http', fetch)
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda:0))
    session._camera()
    assert waits == [1, 2, 4, 1, 1, 1]
    assert session.panels['camera']['status'] == 'LIVE'


def test_http_error_response_is_closed_before_it_reaches_the_worker(services):
    port, state = services
    state['camera_fail'] = True
    with pytest.raises(HTTPError) as failure:
        read_http('127.0.0.1', '/cam/snapshot', port=port)
    assert failure.value.code == 503
    assert failure.value.closed


def test_lidar_pair_requires_both_identifiers_and_retains_last_matched_sample():
    state = SensorState()
    def update(name, frame, device, stamp):
        state.apply('sensor', dict(name=name, values=dict(frame_id=frame,
            timestamp_ms=device, values_mm=[100 if name=='lidar' else 1021]*512)), stamp)
    update('lidar', 4, 100, 0)
    update('intensity', 5, 200, .1)
    assert state.lidar_pair is None
    update('intensity', 4, 101, .2)
    assert state.lidar_pair is None
    update('intensity', 4, 100, .3)
    pair = state.lidar_pair
    assert pair['distance']['frame_id'] == 4
    with pytest.raises(TypeError):
        pair['distance']['values_mm'][0] = 999
    update('lidar', 5, 200, .4)
    assert state.lidar_pair['distance']['frame_id'] == 5  # counterpart arrived one frame early
    update('intensity', 5, 200, .5)
    assert state.lidar_pair['distance']['frame_id'] == 5
    seeded = SensorState()
    seeded.apply('snapshot', plain(state.view(.6)), .6)
    assert seeded.lidar_pair == state.lidar_pair


def test_servo_channels_types_limits_pulses_and_cleanup(bot, services, tmp_path):
    path=tmp_path/'servos.jsonl'
    with live(bot, services, recording=path) as session:
        wait_for(lambda: session.snapshot()['panels']['battery']['count'])
        assert not any(f[0] in (0x22,0x23,0x24) for f in bot.frames())
        for channel in range(6):
            session.servo_command(dict(action='add', channel=channel, kind='continuous' if channel==5 else 180,
                **({} if channel==5 else dict(home=90, minimum=20, maximum=160))))
        assert len(session.snapshot()['servos']['channels']) == 6
        before=list(bot.frames())
        for action in [dict(action='add',channel=0,kind=180,home=90),
                       dict(action='add',channel=6,kind=180,home=90),
                       dict(action='set',channel=0,value=161),dict(action='set',channel=5,value=101),
                       dict(action='set',channel=5,value=20,duration=0)]:
            with pytest.raises(ValueError): session.servo_command(action)
        assert bot.frames() == before
        session.servo_command(dict(action='set',channel=0,value=120))
        session.servo_command(dict(action='set',channel=5,value=-30,duration=.1))
        frames=bot.frames()
        assert frames.index(bytes([0x22,1,0])) < frames.index(b'\x24\x01\x00x')
        assert frames.index(bytes([0x22,32,2])) < frames.index(bytes([0x23,32,226]))
        assert frames[frames.index(bytes([0x23,32,226]))+1] == bytes([0x23,32,0])
        assert session.snapshot()['servos']['channels'][-1]['value'] == 0
        with pytest.raises(RuntimeError): session.robot.motor_speed(1,10)
        session.servo_command(dict(action='remove',channel=0))
        assert bot.angles[0] == 90
    frames=bot.frames()
    assert bytes([0x23,32,0]) in frames[:frames.index(b'\x42')]
    replay=ReplaySession(path)
    replay.control(position=replay.duration)
    assert replay.snapshot()['servos']['channels'][-1]['value'] == 0
    assert replay.snapshot()['servo_control_available'] is False
    with web(replay) as server:
        with pytest.raises(HTTPError): post(server,'/servo',dict(action='set',channel=1,value=30))


def test_servo_busy_stop_and_fresh_battery_guard(bot, services):
    with live(bot, services) as session, web(session) as server:
        wait_for(lambda: session.snapshot()['panels']['battery']['count'])
        with pytest.raises(HTTPError): post(server,'/servo',dict(action='add',channel=0,kind='continuous'),origin=False)
        post(server,'/servo',dict(action='add',channel=0,kind='continuous')).close()
        errors=[]
        def pulse():
            try: session.servo_command(dict(action='set',channel=0,value=40,duration=1))
            except Exception as error: errors.append(error)
        worker=threading.Thread(target=pulse)
        worker.start()
        wait_for(lambda: b'\x23\x01\x28' in bot.frames())
        with pytest.raises(ValueError,match='not queued'):
            session.servo_command(dict(action='set',channel=0,value=50))
        session.servo_command(dict(action='stop'))
        worker.join(timeout=.5)
        assert not worker.is_alive() and not errors
        assert bot.frames()[-1] == b'\x23\x01\x00'
        session._emit('sensor',dict(name='battery',values=dict(battery_percent=4)))
        with pytest.raises(ValueError,match='battery'):
            session.servo_command(dict(action='set',channel=0,value=10))


def test_isolated_sender_enforces_servo_lease_independently(bot):
    robot=Robot('127.0.0.1','test!',port=bot.address[1],timeout=.1)
    robot.observation_only=True
    robot.servo_control_enabled=True
    try:
        robot.connect()
        robot.configure_servo(2,'continuous')
        robot.configure_servo(3,270,home=100)
        robot.servo_speed(2,25,ttl=.1)
        wait_for(lambda: robot.transport.fault.is_set())
        frames=bot.frames()
        start=frames.index(bytes([0x23,4,25]))
        assert frames[start+1:start+4] == [bytes([0x23,4,0]),b'\x28',b'\x24\x08\x00d']
        assert 'lease expired' in robot.transport.fault_reason
    finally:
        robot.close()


def test_servo_expired_request_does_not_send_or_retry(bot):
    robot=Robot('127.0.0.1','test!',port=bot.address[1],timeout=.1)
    try:
        robot.connect()
        robot.configure_servo(0,180,home=90)
        with pytest.raises(ValueError,match='expired'):
            robot.servo_angle(0,120,send_before=time.monotonic()-1)
        assert b'\x24\x01\x00x' not in bot.frames()
        assert not robot.transport.fault.is_set()
    finally:
        robot.close()


def test_low_battery_ends_session_and_cleans_up(bot, services, monkeypatch):
    monkeypatch.setattr(Robot,'battery',lambda self,**kwargs:dict(battery_percent=4))
    robot=Robot('127.0.0.1','test!',port=bot.address[1],http_port=services[0],timeout=.1)
    session=SensorSession(robot)
    try:
        session.start()
        wait_for(lambda: session.snapshot()['session']['state']=='ERROR')
        session.close()
        assert 'Battery below 5%' in session.snapshot()['session']['error']
        assert session.snapshot()['session']['battery_percent_at_stop']==4
        assert session.snapshot()['session']['stop_reason']=='low_battery'
        assert session.snapshot()['session']['stopped_at'] >= 0
        assert bot.frames()[-1] == b'\x42'
        assert not any(f[0] in (0x22,0x23,0x24) for f in bot.frames())
    finally:
        session.close()


def test_camera_disabled_until_fix_never_queries_service_or_allows_enable(bot,services):
    with live(bot,services,camera_available=False) as session, web(session) as server:
        wait_for(lambda:session.snapshot()['panels']['lidar']['count']>5)
        assert not session.snapshot()['camera_enabled']
        assert not session.snapshot()['camera_available']
        assert session.snapshot()['panels']['camera']['status']=='UNAVAILABLE'
        assert not any(name=='/cam/snapshot' for _,name in services[1]['calls'])
        assert not any(worker.name=='sensor-camera' for worker in session.workers)
        with pytest.raises(HTTPError) as error: post(server,'/camera',dict(enabled=True))
        assert error.value.code==400
        assert not session.snapshot()['camera_enabled']


def test_drive_exclusive_renewal_and_expiry_stop_both_tracks(bot, services):
    with live(bot, services) as session:
        wait_for(lambda: session.snapshot()['panels']['battery']['count'])
        for channel in (0, 3):
            session.servo_command(dict(action='add', channel=channel, kind='continuous'))
        lease = session.drive_command(dict(action='arm', left=0, right=3))
        with pytest.raises(ValueError, match='busy'):
            session.drive_command(dict(action='arm', left=0, right=3))
        update = dict(action='update', ticket=lease['ticket'], left=10, right=-20)
        session.drive_command(update)
        with pytest.raises(ValueError, match='expired'):
            session.drive_command(update)
        wait_for(lambda: bytes([0x23, 8, 236]) in bot.frames())
        wait_for(lambda: not session.servo_lock.locked())
        motions = [frame for frame in bot.frames() if frame[0] == 0x23]
        assert motions[-2:] == [bytes([0x23, 1, 0]), bytes([0x23, 8, 0])]
        assert session.snapshot()['session']['state'] == 'LIVE'


def test_drive_and_device_controls_rejected_in_replay(tmp_path):
    path = tmp_path/'offline.jsonl'
    recorder = Recorder(str(path), None, 'sensors', sensor_metadata={})
    recorder.close()
    with web(ReplaySession(path)) as server:
        for route, action in [('drive', dict(action='arm', left=0, right=1)),
                              ('device', dict(action='screen', name='splash'))]:
            with pytest.raises(HTTPError):
                post(server, '/'+route, action)


def test_slow_battery_read_does_not_hold_stream_updates(bot, services, monkeypatch):
    entered, release = threading.Event(), threading.Event()

    def slow_read(robot, **kwargs):
        entered.set()
        release.wait(3)
        return dict(battery_percent=75)

    monkeypatch.setattr(Robot, 'battery', slow_read)
    with live(bot, services) as session:
        try:
            assert entered.wait(1)
            start = session.snapshot()['panels']['lidar']['count']
            wait_for(lambda: session.snapshot()['panels']['lidar']['count'] >= start + 3)
            assert session.snapshot()['panels']['battery']['count'] == 0
        finally:
            release.set()


def test_missing_battery_reply_preserves_active_telemetry(bot, services):
    bot.drop.add(0x29)
    with live(bot, services, camera_available=False) as session:
        wait_for(lambda: session.snapshot()['panels']['battery']['status']=='UNAVAILABLE')
        snapshot=session.snapshot()
        assert snapshot['session']['state']=='LIVE'
        assert snapshot['panels']['lidar']['status']=='LIVE'
        assert 'sensor data was arriving' in snapshot['panels']['battery']['error']
        with pytest.raises(ValueError,match='battery'):
            session._require_battery()


def test_silent_udp_during_battery_check_stops_session(bot, services, monkeypatch):
    bot.drop.add(0x29)
    monkeypatch.setattr(bot,'emit',lambda:None)
    session=SensorSession(Robot('127.0.0.1','test!',port=bot.address[1],http_port=services[0],timeout=.1))
    try:
        session.start()
        wait_for(lambda: session.snapshot()['session']['state']=='ERROR')
        failure=session.snapshot()['session']
        assert failure['stop_reason']=='udp_silent'
        assert failure['last_udp_at'] < failure['stopped_at']
        assert '0 packets from bot' in failure['error']
    finally:
        session.close()



def test_servo_continuous_renews_only_for_active_hold_and_stops(bot, services):
    with live(bot, services) as session:
        wait_for(lambda: session.snapshot()['panels']['battery']['count'])
        session.servo_command(dict(action='add', channel=3, kind='continuous'))
        operation = 'a'*32
        lease = session.hold_command(dict(action='hold', id=operation, channel=3, value=-20))
        assert bytes([0x23,8,236]) not in bot.frames()
        renew = dict(action='hold-renew', id=operation, ticket=lease['ticket'])
        session.hold_command(renew)
        with pytest.raises(ValueError, match='expired'):
            session.hold_command(renew)
        wait_for(lambda: bytes([0x23,8,236]) in bot.frames())
        wait_for(lambda: not session.servo_lock.locked())
        assert bytes([0x23,8,0]) == [f for f in bot.frames() if f[0]==0x23][-1]


def test_servo_accepts_long_timed_pulse_and_stop_interrupts_it(bot, services):
    with live(bot, services) as session:
        wait_for(lambda: session.snapshot()['panels']['battery']['count'])
        session.servo_command(dict(action='add', channel=0, kind='continuous'))
        errors = []
        def run():
            try:
                session.servo_command(dict(action='set', channel=0, value=25, duration=3600))
            except Exception as exc:
                errors.append(exc)
        pulse = threading.Thread(target=run)
        pulse.start()
        wait_for(lambda: bytes([0x23,1,25]) in bot.frames())
        assert pulse.is_alive()
        session.servo_command(dict(action='stop'))
        pulse.join(1)
        assert not pulse.is_alive() and not errors
        assert bytes([0x23,1,0]) == [f for f in bot.frames() if f[0]==0x23][-1]

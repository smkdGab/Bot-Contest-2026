"""Hardware bench integration uses ephemeral loopback UDP/HTTP servers only."""
import argparse
from contextlib import contextmanager
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import shlex
import socket
import struct
import threading
import time
import wave

import pytest

from botticelli import hardware as hw
from botticelli.protocol import K10Transport
from botticelli.primitives import stream_frame


def parse(command, server=None, *, dry=False, token=None):
    parser=hw.Parser()
    commands=parser.add_subparsers(dest='command',required=True)
    hw.add_parser(commands)
    prefix='hardware '+('--dry-run ' if dry else '')
    if server: prefix+=f'--host 127.0.0.1 --port {server.address[1]} '
    if token is not None: prefix+='--token '+shlex.quote(token)+' '
    return parser.parse_args(shlex.split(prefix+command))


class Bot:
    def __init__(self):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',0)); self.sock.settimeout(.005)
        self.address=self.sock.getsockname()
        self.packets=[]; self.drop=set(); self.reject=set(); self.wrong=set(); self.malformed=set()
        self.angles=[90]*6; self.types=[0]*6; self.active={}; self.bump=False
        self.done=threading.Event(); self.target=None; self.serial=0
        self.thread=threading.Thread(target=self.run,daemon=True); self.thread.start()

    def send(self,body,target):
        self.sock.sendto(body+struct.pack('>II',self.serial,123456),target)

    def emit(self):
        if not self.target: return
        self.serial+=1; n=self.serial & 65535
        for action in list(self.active):
            if action in (0x83,0x89):
                self.send(bytes([0x8F if action==0x83 else 0x8E,0])+struct.pack('<HIH',n,1234,512)+struct.pack('<512H',*([123]*512)),self.target)
            elif action==0xA2:
                self.send(b'\xaf\x00'+struct.pack('<Ihhh',self.serial,1,-2,1000),self.target)
                if self.bump: self.send(b'\xa0\x00'+struct.pack('<IBhhh',self.serial,1,100,200,1000),self.target)
            elif action==0x93: self.send(b'\x9f\x00'+struct.pack('<HHhhh',n,270,1,-2,45),self.target)
            elif action==0x72: self.send(b'\x7f\x00'+struct.pack('<HHHBB',n,320,240,0,0),self.target)

    def run(self):
        next_emit=time.monotonic()
        while not self.done.is_set():
            if time.monotonic()>=next_emit:
                self.emit(); next_emit=time.monotonic()+.025
            try: packet,sender=self.sock.recvfrom(2048)
            except socket.timeout: continue
            except OSError: return
            self.packets.append((time.monotonic(),packet)); self.target=sender
            a=packet[0]
            if a==0x43: continue
            if a in self.wrong:
                self.send(b'\x45\x00wrong',sender)
                with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as other:
                    other.sendto(bytes([a,0])+bytes(8),sender)
                continue
            if a in self.reject:
                self.send(bytes([a,3]),sender); continue
            reply=bytes([a,0])
            if a==0x22:
                for i in range(6):
                    if packet[1] & 1<<i: self.types[i]=packet[2]
            elif a==0x24:
                for i in range(6):
                    if packet[1] & 1<<i: self.angles[i]=struct.unpack_from('>h',packet,2)[0]
            elif a==0x27: reply+=packet[1:2]+b''.join(struct.pack('>h',self.angles[i]) for i in range(6) if packet[1]&1<<i)
            elif a==0x26: reply+=packet[1:2]+bytes(packet[1].bit_count())
            elif a==0x54: reply+=packet[1:2]+bytes([10,20,30,64])*packet[1].bit_count()
            elif a==0x34: reply+=b'{"leds":[]}'
            elif a==0x44: reply=packet
            elif a==0x45: reply+=b'loopback'
            elif a==0x29: reply+=bytes([85])
            elif a==0xA1: reply+=struct.pack('<hhh',1,-2,1000)
            elif a==0xA5: reply+=struct.pack('<BHBB',1,100,0,1)
            elif a==0xA8: reply+=struct.pack('<HH',500,100)
            elif a==0xA3: reply+=bytes([1])+struct.pack('<H',100)
            elif a==0x73: reply+=bytes([1,8])
            elif a==0x75: reply+=bytes([4])+struct.pack('<H',3)
            elif a==0x78: reply+=bytes([1,1,0,0,1,0,0x31])
            elif a==0x81: reply+=struct.pack('<HIH',4,1234,512)+struct.pack('<512H',*([123]*512))
            elif a in (0x83,0x89,0x93,0xA2,0x72):
                if packet[1]: self.active[a]=True; self.emit()  # event before ACK
                else: self.active.pop(a,None)
            if a in self.drop: continue
            if a in self.malformed: reply=bytes([a])
            self.send(reply,sender)

    def frames(self): return [p for _,p in self.packets if p[0]!=0x43]
    def close(self):
        self.done.set(); self.thread.join(timeout=1); self.sock.close()


@pytest.fixture
def bot():
    b=Bot()
    try: yield b
    finally: b.close()


@pytest.fixture
def delayed_acks(bot, monkeypatch):
    """Delay selected replies while the mock keeps receiving heartbeats."""
    delays, timers = {}, []
    send = bot.send
    def reply(body, target):
        if body[0] in delays:
            timer = threading.Timer(delays[body[0]], send, args=(body, target))
            timers.append(timer)
            timer.start()
        else:
            send(body, target)
    monkeypatch.setattr(bot, 'send', reply)
    try:
        yield delays
    finally:
        for timer in timers:
            timer.cancel()
            timer.join()


@contextmanager
def bench(args):
    b=hw.Bench(args,token_provider=lambda:'test!')
    try: yield b
    finally: b.close()


@pytest.mark.parametrize('channel',range(6))
def test_positional_defaults_configure_270_and_home_only_selected_servo(bot, channel):
    args = parse(f'servo positional angle S{channel} 45 --seconds .001', bot)
    with bench(args) as b:
        b.execute(args)
    assert bot.frames()[:3] == [b'\x41test!', bytes([0x22, 1 << channel, 1]), bytes([0x24, 1 << channel, 0, 45])]
    assert bot.frames()[-3:] == [b'\x28', bytes([0x24, 1 << channel, 0, 0]), b'\x42']
    assert not b.cleanup_errors


@pytest.mark.parametrize('command, action, delay', [
    ('servo continuous speed S0 20 --seconds .02', 0x22, .35),
    ('servo continuous speed S0 20 --seconds .02', 0x23, .65),
    ('servo positional angle S0 45 --seconds .02', 0x24, .35),
    ('dc-motor speed M1 20 --seconds .02', 0x21, .35),
    ('servo continuous speed S0 20 --seconds .02', 0x28, .35),
    ('sensor lidar read', 0x81, .35),
    ('sensor lidar watch --seconds .05', 0x83, .35),
    ('sensor lidar intensity read --seconds .1', 0x89, .35),
])
def test_delayed_device_acks_do_not_timeout_or_expire_motion(bot, delayed_acks, command, action, delay):
    delayed_acks[action] = delay
    args = parse(command, bot)
    assert args.timeout == 1
    with bench(args) as client:
        client.execute(args)
        assert not client.transport.fault.is_set(), client.transport.fault_reason
    assert not client.cleanup_errors
    assert sum(p[0] == 0x41 for p in bot.frames()) == 1
    assert bot.frames()[-1] == b'\x42'


def test_udp_socket_is_bound_before_any_request(bot):
    transport = K10Transport(*bot.address)
    try:
        assert transport.sock.getsockname()[1] != 0
        assert transport.received == 0
        assert transport.request(b'\x44\x01\x02\x03\x04', length=5) == b'\x44\x01\x02\x03\x04'
    finally:
        transport.close()


def test_screen_session_stays_registered_with_heartbeats(bot):
    with bench(parse('screen svc-log --seconds .1', bot)) as client:
        client.execute(client.args)
    selected = next(t for t, p in bot.packets if p == b'\x63\x04')
    unregistered = next(t for t, p in bot.packets if p == b'\x42')
    assert unregistered-selected >= .1
    assert sum(p == b'\x43' for _, p in bot.packets) >= 4
    assert not any(p[0] in (0x22, 0x23, 0x24) for p in bot.frames())


def test_motion_selects_log_screen_before_servo_configuration_in_one_session(bot):
    args = parse('servo continuous speed S0 90 --seconds .03 --screen svc-log', bot)
    with bench(args) as client:
        client.execute(args)
    assert bot.frames()[:5] == [b'\x41test!', b'\x63\x04', b'\x22\x01\x02', b'\x23\x01\x00', b'\x23\x01\x5a']
    assert sum(p[0] == 0x41 for p in bot.frames()) == 1
    assert bot.frames()[-1] == b'\x42' and not client.cleanup_errors


def test_rejected_screen_selection_prevents_motion(bot):
    bot.reject.add(0x63)
    args = parse('servo continuous speed S0 90 --seconds .03 --screen svc-log', bot)
    with bench(args) as client:
        with pytest.raises(RuntimeError, match='device unsupported'):
            client.execute(args)
    assert not any(p[0] in (0x22, 0x23, 0x24) for p in bot.frames())


def test_timeout_distinguishes_wrong_sender_and_unrelated_reply(bot):
    bot.wrong.add(0x22)
    transport = K10Transport(*bot.address, timeout=.08)
    try:
        with pytest.raises(TimeoutError) as result:
            transport.request(b'\x22\x01\x02')
        for term in ('1 packets from bot', '1 ignored sender', '1 unmatched replies'):
            assert term in str(result.value)
        assert transport.fault.is_set()
    finally:
        transport.close()


@pytest.mark.parametrize('channel',range(6))
def test_every_servo_channel_configures_before_absolute_angle_and_cleans_up(bot,channel):
    args=parse(f'servo positional angle S{channel} 120 --type 180 --home 90 --seconds .001',bot)
    with bench(args) as b: b.execute(hw.validate(args))
    assert bot.frames()[:3]==[b'\x41test!',bytes([0x22,1<<channel,0]),bytes([0x24,1<<channel,0,120])]
    assert bot.frames()[-3:]==[b'\x28',bytes([0x24,1<<channel,0,90]),b'\x42']
    assert not b.cleanup_errors


def test_increment_reads_then_validates_and_uses_configured_angle_command(bot):
    args=parse('servo positional increment S4 15 --type 270 --home 90 --min-angle 30 --max-angle 150 --seconds .001',bot)
    with bench(args) as b: b.execute(hw.validate(args))
    assert bot.frames()[1:4]==[b'\x22\x10\x01',b'\x27\x10',b'\x24\x10\x00\x69']
    args=parse('servo positional increment S4 100 --type 270 --home 90 --max-angle 150 --seconds .001',bot)
    before=len(bot.frames())
    with bench(args) as b:
        with pytest.raises(ValueError,match='safe limits'): b.execute(hw.validate(args))
    angles = [p for p in bot.frames()[before:] if p[0]==0x24]
    assert angles and set(angles) == {b'\x24\x10\x00\x5a'}


@pytest.mark.parametrize('failure',['reject','drop'])
def test_failed_registration_never_configures_or_moves(bot,failure):
    getattr(bot,failure).add(0x41)
    args=parse('servo positional angle S0 90 --type 180 --home 90',bot)
    with bench(args) as b:
        with pytest.raises((RuntimeError,TimeoutError)): b.execute(hw.validate(args))
    assert bot.frames()==[b'\x41test!',b'\x42']


@pytest.mark.parametrize('failure',['drop','wrong','malformed','reject'])
def test_bad_reply_stops_session_without_motion_retry(bot,failure):
    getattr(bot,failure).add(0x24)
    args=parse('servo positional angle S2 120 --type 180 --home 90 --seconds .001',bot)
    with bench(args) as b:
        with pytest.raises((RuntimeError,TimeoutError)): b.execute(hw.validate(args))
        with pytest.raises(RuntimeError): b.execute(hw.validate(parse('servo continuous speed S0 10 --seconds .001',bot)))
    assert sum(p==b'\x24\x04\x00\x78' for p in bot.frames())==1
    assert not any(p[0]==0x23 and p[2] for p in bot.frames())
    assert bot.frames()[-3:]==[b'\x28',b'\x24\x04\x00\x5a',b'\x42']


def test_uncertain_continuous_type_is_individually_zeroed_before_dc_stop_and_unregister(bot):
    bot.drop.add(0x22)
    args=parse('servo continuous speed S5 -25 --seconds .001',bot)
    with bench(args) as b:
        with pytest.raises(TimeoutError): b.execute(hw.validate(args))
    assert bot.frames()[-3:]==[b'\x23\x20\x00',b'\x28',b'\x42']
    assert not any(p[0]==0x23 and p[2]!=0 for p in bot.frames())


def test_continuous_speed_is_timed_heartbeat_independent_and_interruption_stops(bot,monkeypatch):
    args=parse('servo continuous speed S5 -25 --seconds .09',bot)
    with bench(args) as b:
        b.execute(hw.validate(args))
        assert bot.frames()[-1] == b'\x23\x20\x00'
        times=[t for t,p in bot.packets if p[0]==0x43]
        assert len(times)>=3 and max(y-x for x,y in zip(times,times[1:]))<.05
        assert b'\x23\x20\xe7' in bot.frames()
        def interrupted(seconds): raise KeyboardInterrupt
        monkeypatch.setattr(b,'wait',interrupted)
        with pytest.raises(KeyboardInterrupt): b.execute(hw.validate(args))
        assert bot.frames()[-1] == b'\x23\x20\x00'
    assert bot.frames()[-3:]==[b'\x23\x20\x00',b'\x28',b'\x42']


def test_seconds_holds_continuous_speed_past_default_lease(bot, capsys):
    args = parse('servo continuous speed s0 100 --seconds 1.1', bot)
    with bench(args) as b:
        b.execute(args)
    start = next(t for t,p in bot.packets if p == b'\x23\x01\x64')
    end = next(t for t,p in bot.packets if t > start and p == b'\x23\x01\x00')
    assert 1.1 <= end-start < 1.6
    assert sum(p == b'\x23\x01\x64' for _,p in bot.packets) == 1
    assert sum(p == b'\x43' for t,p in bot.packets if start <= t <= end) >= 30
    assert not b.cleanup_errors
    assert 'command held s' in capsys.readouterr().out


def test_motion_wait_reports_the_actual_watchdog_reason(bot):
    args = parse('servo continuous speed s0 100 --seconds 10', bot)
    with bench(args) as b:
        b.connect()
        b.transport.fault_reason = 'Heartbeat sender gap 75 ms exceeded 50 ms; stop/home attempted'
        b.transport.fault.set()
        with pytest.raises(RuntimeError, match='Heartbeat sender gap 75 ms'):
            b.wait(args.seconds)


def test_stop_failure_does_not_hide_the_original_motion_error(bot, monkeypatch):
    args = parse('servo continuous speed s0 100 --seconds 10', bot)
    with bench(args) as b:
        def failed_wait(seconds):
            bot.reject.add(0x23)
            raise RuntimeError('Heartbeat sender gap 75 ms exceeded 50 ms')
        monkeypatch.setattr(b, 'wait', failed_wait)
        with pytest.raises(RuntimeError, match='Heartbeat sender gap 75 ms'):
            b.execute(args)
    assert any('zero continuous servo S0' in error for error in b.cleanup_errors)
    assert bot.frames()[-1] == b'\x42'


@pytest.mark.parametrize('heartbeat_gap', [False, True])
def test_multiple_continuous_cleanup_and_retyping_positionals(bot, monkeypatch, heartbeat_gap):
    monkeypatch.setattr(hw, 'output', lambda data:None)
    args=parse('servo continuous configure S0',bot)
    args.timeout = .05  # this test deliberately loses an ACK
    with bench(args) as b:
        b.execute(hw.validate(args))
        b.execute(hw.validate(parse('servo continuous configure S4',bot)))
        b.execute(hw.validate(parse('servo positional configure S0 --type 180 --home 90',bot)))
        assert b.continuous=={4}
        transport = b.transport
        cleanup_start = len(bot.frames())
        bot.drop.add(0x23)
        if heartbeat_gap:
            from types import SimpleNamespace
            from botticelli import protocol
            clock = time.monotonic
            monkeypatch.setattr(protocol, 'time', SimpleNamespace(monotonic=lambda:
                clock() + (.06 if threading.current_thread().name == 'k10-heartbeat' else 0)))
    expected = [b'\x23\x10\x00', b'\x28', b'\x24\x01\x00\x5a', b'\x42']
    tail = bot.frames()[cleanup_start:]
    index = -1
    for frame in expected:
        index = tail.index(frame, index+1)
    assert set(tail) <= set(expected)  # additional watchdog stop/home frames are valid
    assert tail[-1] == b'\x42'
    assert b.cleanup_errors
    if heartbeat_gap:
        assert 'Heartbeat sender gap' in transport.fault_reason


@pytest.mark.parametrize('command,frame',[
    ('dc-motor speed M4 -20 --seconds .001',b'\x21\x08\xec'),
    ('led set L0 L4 --rgb 10 20 30 --brightness 64',b'\x51\x11\x0a\x14\x1e\x40'),
    ('led off L2',b'\x52\x04'),('led board set 2 --rgb 1 2 3 --brightness 4',b'\x31\x02\x01\x02\x03\x04'),
    ('led board off 1',b'\x32\x01'),('screen app-info --seconds .001',b'\x63\x01'),('screen next --seconds .001',b'\x61'),
    ('sensor imu configure --range-code 1 --rate-hz 100 --power-code 0 --hpf-code 1',b'\xa4\x01\x00\x64\x00\x01'),
    ('sensor imu reset',b'\xa6'),('sensor imu bump configure --threshold-mg 500 --debounce-ms 100',b'\xa7\x01\xf4\x00\x64'),
    ('sensor huskylens set-algorithm color',b'\x74\x04'),('sensor huskylens illumination off',b'\x71\x00'),
])
def test_output_and_configuration_frames(bot,command,frame):
    args=parse(command,bot)
    with bench(args) as b: b.execute(hw.validate(args))
    assert bot.frames()[0]==b'\x41test!' and frame in bot.frames()


@pytest.mark.parametrize('command,key',[
    ('ping','pong'),('name','loopback'),('battery','battery percent'),('servo positional read S0 S5','DEG (commanded)'),
    ('dc-motor read M1 M4','% (commanded)'),('led read L0 L4','BRIGHTNESS'),('led board read','no board LED readings'),
    ('sensor imu read','X mg'),('sensor imu config','rate hz'),('sensor imu bump config','threshold mg'),
    ('sensor huskylens algorithm','learned id count'),('sensor huskylens controls','illumination supported'),
    ('sensor lidar read','8x64 mm'), ('sensor lidar intensity read --seconds .1','8x64 raw'),
    ('sensor compass read --seconds .1','BMM350'), ('sensor huskylens read --seconds .1','HuskyLens'),
])
def test_read_only_queries_register_first_without_configuring_servos(bot,command,key,capsys):
    args=parse(command,bot)
    with bench(args) as b: b.execute(hw.validate(args))
    text=capsys.readouterr().out
    assert key in text and not text.lstrip().startswith('{')
    assert bot.frames()[0]==b'\x41test!'
    assert bot.frames()[-2:]==[b'\x28',b'\x42']
    assert not any(p[0] in (0x22,0x23,0x24) for p in bot.frames())


@pytest.mark.parametrize('name',['lidar','intensity','imu','compass','camera','bump','all'])
def test_streams_separate_events_from_ack_and_disable_on_exit(bot,name,capsys):
    bot.bump=True
    path={'intensity':'lidar intensity', 'bump':'imu bump', 'camera':'huskylens'}.get(name,name)
    args=parse(f'sensor {path} watch --hz 8 --seconds .06',bot)
    with bench(args) as b: b.execute(hw.validate(args))
    text=capsys.readouterr().out
    expected={'lidar':'8x64 mm','intensity':'8x64 raw','imu':'X mg','compass':'HEADING deg',
              'camera':'320x240 px','bump':'impact 1 X+'}
    for key in expected if name=='all' else [name]:
        assert expected[key] in text
        model={'lidar':'SEN0682', 'intensity':'SEN0682', 'imu':'LIS2DW12',
               'bump':'LIS2DW12', 'compass':'BMM350', 'camera':'HuskyLens'}[key]
        assert model in text
    assert '\x1b' not in text
    enables=[p for p in bot.frames() if p[0] in (0x83,0x89,0xA2,0x93,0x72) and p[1]]
    assert len(enables)==5 if name=='all' else len(enables)==1
    for enable in enables: assert enable[:1]+b'\x00'+enable[2:] in bot.frames()
    assert not b.cleanup_errors


def test_compass_rate_format_explicit_and_no_automatic_fallback(bot,capsys):
    args=parse('--geomag-rate-format u16be sensor compass read --hz 10',bot)
    assert stream_frame('compass',10,'u16be')==b'\x93\x01\x00\x0a'
    assert stream_frame('compass',10,'u8')==b'\x93\x01\x0a'
    bot.reject.add(0x93)
    with bench(args) as b:
        with pytest.raises(RuntimeError,match='rejected'): b.execute(hw.validate(args))
    assert [p for p in bot.frames() if p[0]==0x93]==[b'\x93\x01\x00\x0a']
    assert 'unsupported' in capsys.readouterr().out


def test_bump_without_impact_is_not_transport_failure(bot,capsys):
    args=parse('sensor imu bump watch --seconds .04',bot)
    with bench(args) as b:
        b.execute(hw.validate(args))
        assert not b.transport.fault.is_set()
    text=capsys.readouterr().out
    assert 'NO EVENTS' in text and 'events received' in text


@pytest.mark.parametrize('command',[
    'servo positional angle S6 90 --type 180 --home 90','servo positional angle S0 181 --type 180 --home 90','servo positional angle S0',
    'servo positional angle S0 20 --type 180 --home 90 --min-angle 30','servo continuous speed S0 101',
    'dc-motor speed M0 10','dc-motor speed M5 10','dc-motor speed M1 1 --seconds nan',
    'dc-motor speed M1 1 --seconds 0','led set L5 --rgb 0 0 0',
    'sensor lidar watch --hz 9', 'sensor lidar intensity watch --hz 9',
    'sensor imu bump watch --hz 401', 'sound play ../bad.wav',
    'servo positional speed S0 20', 'servo continuous angle S0 45',
    'servo continuous configure S0 --home 0', 'servo continuous speed M1 20',
    'dc-motor speed S0 20', 'servo positional configure S0 --type continuous',
])
def test_invalid_values_fail_before_sockets(command,monkeypatch):
    monkeypatch.setattr(socket,'socket',lambda *a,**k:pytest.fail('Invalid input opened a socket'))
    with pytest.raises((ValueError,SystemExit)):
        hw.run(parse(command))


def test_dry_run_never_prompts_or_connects(monkeypatch,capsys):
    monkeypatch.setattr(socket,'socket',lambda *a,**k:pytest.fail('Dry run opened socket'))
    monkeypatch.setattr(hw,'private_token',lambda:pytest.fail('Dry run prompted for token'))
    args=parse('servo positional angle S3 90 --type 270 --home 90',dry=True)
    hw.run(args)
    text=capsys.readouterr().out
    assert 'DRY RUN: SERVO POSITIONAL ANGLE' in text and 'parameters.home' in text and '90' in text


@pytest.mark.parametrize('failure', [None, 'drop', 'reject'])
def test_supplied_token_skips_prompt_and_is_never_printed(bot, monkeypatch, capsys, failure):
    secret = 'Q7z!9'  # synthetic token accepted by the loopback mock
    monkeypatch.setattr(hw, 'private_token', lambda:pytest.fail('Supplied token prompted'))
    args = parse('ping', bot, token=secret)
    args.timeout = .05
    if failure:
        getattr(bot, failure).add(0x41)
        with pytest.raises((TimeoutError, RuntimeError)) as result:
            hw.run(args)
        assert secret not in str(result.value)
    else:
        hw.run(args)
    assert args.token is None
    assert bot.frames()[0] == b'\x41' + secret.encode('ascii')
    assert bot.frames()[-1] == b'\x42'
    captured = capsys.readouterr()
    assert secret not in captured.out + captured.err


def test_dry_run_with_token_opens_no_socket_and_redacts_output(monkeypatch, capsys):
    secret = 'Q7z!9'
    monkeypatch.setattr(socket, 'socket', lambda *a, **k:pytest.fail('Dry run opened socket'))
    monkeypatch.setattr(hw, 'private_token', lambda:pytest.fail('Dry run prompted'))
    args = parse('sensor lidar read', dry=True, token=secret)
    hw.run(args)
    assert args.token is None
    captured = capsys.readouterr()
    assert secret not in captured.out + captured.err
    assert 'request.token' not in captured.out


@pytest.mark.parametrize('token', ['', '1234', '123456', 'ab cd', 'ab\ncd', 'abcdé'])
def test_invalid_cli_token_is_rejected_without_echo_or_sockets(monkeypatch, capsys, token):
    monkeypatch.setattr(socket, 'socket', lambda *a, **k:pytest.fail('Invalid token opened socket'))
    with pytest.raises(SystemExit) as result:
        parse('ping', token=token)
    assert result.value.code == 2
    text = capsys.readouterr().err
    assert 'five printable ASCII characters' in text
    if token:
        assert token not in text


@pytest.mark.parametrize('command,model', [
    ('sensor imu bump watch', 'LIS2DW12'),
    ('sensor lidar intensity read', 'SEN0682'),
    ('sensor compass read', 'BMM350'),
    ('sensor huskylens controls', 'HuskyLens'),
    ('led board read', 'DFR1216'),
])
def test_grouped_commands_dry_run_with_device_names(command, model, monkeypatch, capsys):
    monkeypatch.setattr(socket, 'socket', lambda *a, **k:pytest.fail('Dry run opened socket'))
    monkeypatch.setattr(hw, 'private_token', lambda:pytest.fail('Dry run prompted for token'))
    hw.run(parse(command, dry=True))
    text = capsys.readouterr().out
    assert 'DRY RUN: '+command.upper() in text
    assert model in text


def test_capabilities_is_offline_and_omits_unavailable_inventory(monkeypatch,capsys):
    monkeypatch.setattr(socket,'socket',lambda *a,**k:pytest.fail('Capabilities opened a socket'))
    monkeypatch.setattr(hw,'private_token',lambda:pytest.fail('Capabilities prompted for token'))
    hw.run(parse('capabilities'))
    text=capsys.readouterr().out.lower()
    for feature in ('servo','motor','battery','lidar','compass','imu','huskylens','leds','display','sound'):
        assert feature in text
    for item in ('unavailable','unsupported','temperature','humidity','microphone','ultrasonic',
                 'geomag discrepancy','protocol gaps','dry-run','shell'):
        assert item not in text


def test_lidar_cell_probe_is_formatted_with_exact_distance(bot,capsys):
    args=parse('sensor lidar read --cell 3 31',bot)
    with bench(args) as b: b.execute(hw.validate(args))
    text=capsys.readouterr().out
    assert 'Cell row 3, col 31: 0.123 m (123 mm)' in text


@pytest.mark.parametrize('position',['8 0','0 64','-1 0','0 -1'])
def test_invalid_lidar_cell_is_rejected_before_connection(position,monkeypatch):
    monkeypatch.setattr(socket,'socket',lambda *a,**k:pytest.fail('Invalid cell opened a socket'))
    with pytest.raises(ValueError,match='Cell'):
        hw.validate(parse('sensor lidar read --cell '+position))


def test_private_token_nonterminal_rejected_without_exposure(monkeypatch):
    monkeypatch.setattr('sys.stdin.isatty',lambda:False)
    with pytest.raises(ValueError,match='credential file'): hw.private_token()


def test_readback_wrong_echoed_mask_poisons_session(bot,monkeypatch):
    args=parse('servo positional read S0',bot)
    with bench(args) as b:
        b.connect()
        monkeypatch.setattr(b.transport,'request',lambda *a,**k:b'\x27\x00\x02\x00\x5a')
        with pytest.raises(ValueError,match='mask'): b.execute(hw.validate(args))
        assert b.transport.fault.is_set()


@pytest.fixture
def http_bot():
    state={'sounds':['beep.wav'],'playback_state':'idle','playing':False,'free_bytes':1000000}
    calls=[]
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def do_GET(self):
            calls.append(('GET',self.path,b''))
            data=json.dumps(state).encode(); self.send_response(200); self.end_headers(); self.wfile.write(data)
        def do_POST(self):
            data=self.rfile.read(int(self.headers.get('Content-Length','0')))
            if data and self.headers.get('Content-Type') != 'audio/wav':
                self.send_error(415)
                return
            if data: time.sleep(state.get('write_delay', 0))
            calls.append(('POST',self.path,data))
            if self.path=='/sounds/stop': state.update(playback_state='idle',playing=False)
            self.send_response(200); self.end_headers(); self.wfile.write(b'OK')
        def do_DELETE(self):
            time.sleep(state.get('write_delay', 0))
            calls.append(('DELETE',self.path,b'')); self.send_response(200); self.end_headers()
    server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
    thread=threading.Thread(target=server.serve_forever,daemon=True); thread.start()
    try: yield server.server_address[1],state,calls
    finally: server.shutdown(); server.server_close(); thread.join(timeout=1)


def test_slow_sound_file_operations_preserve_heartbeats(http_bot, bot, tmp_path):
    port, state, calls = http_bot
    state['write_delay'] = 2.1  # exceeds the previous two-second HTTP deadline
    path = tmp_path/'short.wav'
    with wave.open(str(path), 'wb') as sound:
        sound.setparams((1, 1, 11025, 0, 'NONE', 'not compressed'))
        sound.writeframes(bytes([128])*100)
    args = parse(f'sound upload short.wav {path}', bot)
    args.http_port = port
    with bench(args) as client:
        client.execute(args)
        client.execute(parse('sound delete short.wav', bot))
        assert not client.transport.fault.is_set(), client.transport.fault_reason
    assert not client.cleanup_errors
    assert sum(p == b'\x43' for _, p in bot.packets) >= 160


def test_unsupported_illumination_is_reported_without_sending_a_write(bot, monkeypatch):
    send = bot.send
    def controls(body, target):
        if body[0] == 0x78:
            body = body[:3] + b'\x00' + body[4:]
        send(body, target)
    monkeypatch.setattr(bot, 'send', controls)
    args = parse('sensor huskylens illumination off', bot)
    with bench(args) as client:
        with pytest.raises(ValueError, match='illumination is unsupported'):
            client.execute(args)
        assert not client.transport.fault.is_set()
    assert not any(p[0] == 0x71 for p in bot.frames())


def test_sound_http_operations_register_first(http_bot,bot,monkeypatch,tmp_path):
    port,state,calls=http_bot
    monkeypatch.setattr(hw,'private_token',lambda:'test!')
    path=tmp_path/'beep.wav'
    with wave.open(str(path),'wb') as wav:
        wav.setparams((1,1,11025,0,'NONE','not compressed')); wav.writeframes(bytes([128])*100)
    for command in ('sound list','sound status','sound play beep.wav','sound volume 25','sound stop',
                    f'sound upload new.wav {path}','sound delete beep.wav'):
        args=parse(command,bot); args.http_port=port
        hw.run(args)
    assert ('POST','/sounds/beep.wav/play',b'') in calls
    assert ('POST','/sounds/volume?value=25',b'') in calls
    assert ('DELETE','/sounds/beep.wav',b'') in calls
    uploaded=[data for method,path,data in calls if path=='/sounds/new.wav']
    assert uploaded==[path.read_bytes()]
    state.update(playback_state='playing',playing=True)
    args=parse(f'sound upload new.wav {path}',bot); args.http_port=port
    with pytest.raises(ValueError,match='inactive'): hw.run(args)
    assert sum(p[0]==0x41 for p in bot.frames())==8
    assert bot.frames()[-1]==b'\x42'


def test_timed_motion_stops_before_output_can_block(bot,monkeypatch):
    args=parse('servo continuous speed S2 10 --seconds .001',bot)
    def blocked_output(value):
        assert bot.frames()[-1] == b'\x23\x04\x00'
        raise BrokenPipeError('closed output')
    monkeypatch.setattr(hw,'output',blocked_output)
    with bench(args) as b:
        with pytest.raises(BrokenPipeError): b.execute(hw.validate(args))
    assert bot.frames()[-3:]==[b'\x23\x04\x00',b'\x28',b'\x42']


def test_no_sensor_frames_times_out_and_disables_stream(bot,monkeypatch):
    monkeypatch.setattr(bot,'emit',lambda:None)
    args=parse('sensor huskylens read --seconds .04',bot)
    with bench(args) as b:
        with pytest.raises(TimeoutError,match='fresh'): b.execute(hw.validate(args))
        assert b.transport.fault.is_set()
    assert b'\x72\x00\x08' in bot.frames() and bot.frames()[-1]==b'\x42'


def test_watch_output_failure_still_disables_streams_and_unregisters(bot,monkeypatch):
    from botticelli.display import Watch
    def broken_output(*args):
        raise BrokenPipeError('closed output')
    monkeypatch.setattr(Watch,'update',broken_output)
    args=parse('sensor all watch --seconds .05',bot)
    with bench(args) as b:
        with pytest.raises(BrokenPipeError): b.execute(hw.validate(args))
    assert not bot.active
    assert bot.frames()[-2:]==[b'\x28',b'\x42']


def test_shell_prompts_once_and_recovers_from_invalid_command(bot,monkeypatch,capsys):
    lines=iter(['servo positional angle S0 999 --type 180 --home 90','servo continuous configure S0',
                'servo positional angle S1 90 --type 180 --home 90 --seconds .001','exit'])
    def prompt(text):
        assert bot.frames()[0]==b'\x41test!'
        return next(lines)
    monkeypatch.setattr('builtins.input',prompt)
    monkeypatch.setattr('sys.stdin.isatty',lambda:True)
    prompts=[]
    monkeypatch.setattr(hw,'private_token',lambda:prompts.append(True) or 'test!')
    hw.run(parse('shell',bot))
    assert len(prompts)==1
    assert sum(p[0]==0x41 for p in bot.frames())==1
    assert b'\x24\x02\x00\x5a' in bot.frames()
    assert bot.frames()[-4:]==[b'\x23\x01\x00',b'\x28',b'\x24\x02\x00\x5a',b'\x42']
    captured=capsys.readouterr()
    assert 'test!' not in captured.out+captured.err


def test_shell_supplied_token_registers_once_before_prompt(bot, monkeypatch, capsys):
    secret = 'Q7z!9'
    lines = iter(['ping', 'name', 'exit'])
    def prompt(text):
        assert bot.frames()[0] == b'\x41' + secret.encode('ascii')
        return next(lines)
    monkeypatch.setattr('builtins.input', prompt)
    monkeypatch.setattr('sys.stdin.isatty', lambda:True)
    monkeypatch.setattr(hw, 'private_token', lambda:pytest.fail('Supplied token prompted'))
    args = parse('shell', bot, token=secret)
    hw.run(args)
    assert args.token is None
    assert sum(p[0] == 0x41 for p in bot.frames()) == 1
    assert bot.frames()[-2:] == [b'\x28', b'\x42']
    captured = capsys.readouterr()
    assert secret not in captured.out + captured.err


def test_shell_help_accepts_unix_flags_and_help_command(bot,monkeypatch,capsys):
    lines=iter(['help servo positional angle', 'sensor imu configure -h', 'servo continuous speed --help',
                'help sensor imu bump', 'sensor lidar intensity read --help',
                'sensor huskylens controls -h', 'led board set --help', 'exit'])
    monkeypatch.setattr('builtins.input',lambda prompt:next(lines))
    monkeypatch.setattr('sys.stdin.isatty',lambda:True)
    monkeypatch.setattr(hw,'private_token',lambda:'test!')
    hw.run(parse('shell',bot))
    captured=capsys.readouterr()
    assert captured.out.count('usage:')==7
    assert 'EXAMPLE:' not in captured.out
    assert 'K10 bench.' in captured.err
    assert bot.frames()==[b'\x41test!',b'\x28',b'\x42']


def test_shell_recovers_from_unsafe_increment_without_reregistering(bot, monkeypatch, capsys):
    lines = iter(['servo positional increment S0 100 --max-angle 100',
                  'servo positional angle S0 45 --seconds .001', 'exit'])
    monkeypatch.setattr('builtins.input', lambda prompt:next(lines))
    monkeypatch.setattr('sys.stdin.isatty', lambda:True)
    monkeypatch.setattr(hw, 'private_token', lambda:'test!')
    hw.run(parse('shell', bot))
    captured = capsys.readouterr()
    assert 'safe limits' in captured.err and 'Example:' not in captured.err
    assert sum(p[0] == 0x41 for p in bot.frames()) == 1
    assert b'\x24\x01\x00\x2d' in bot.frames()
    assert bot.frames()[-2:] == [b'\x24\x01\x00\x00', b'\x42']

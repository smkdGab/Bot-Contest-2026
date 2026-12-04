"""Offline regression checks for the shared CLI interaction contract."""
import json
from argparse import Namespace
from types import SimpleNamespace
import pytest
from botticelli.__main__ import build_parser
from botticelli import __main__ as cli, display
from botticelli.primitives import private_entry, read_secret

@pytest.mark.parametrize('position', range(4))
def test_connection_options_anywhere(position):
    words = ['hardware', 'wifi', 'set', 'network', '--open']
    words[position:position] = ['--host', 'example.invalid']
    args = build_parser().parse_args(words)
    assert args.host == 'example.invalid' and args.ssid == 'network'

def test_end_of_options_preserves_ssid():
    assert build_parser().parse_args(['hardware','wifi','set','--','--host']).ssid == '--host'

@pytest.mark.parametrize('words', [[], ['--version'], ['hardware', '--connection-help']])
def test_offline_entry_points(words):
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args(words)
    assert result.value.code == 0

def test_interrupt_status(monkeypatch):
    def cancel(args): raise KeyboardInterrupt
    monkeypatch.setattr(cli, 'build_parser', lambda:SimpleNamespace(parse_args=lambda:Namespace(run=cancel)))
    with pytest.raises(SystemExit) as result: cli.main()
    assert result.value.code == 130

def test_private_eof(monkeypatch):
    import getpass
    def eof(prompt): raise EOFError
    monkeypatch.setattr(getpass, 'getpass', eof)
    with pytest.raises(ValueError, match='credential file'): private_entry('hidden')

def test_secret_file(tmp_path):
    path = tmp_path / 'secret'
    path.write_text(' password \n')
    assert read_secret(path, 'password') == ' password '

def test_json_output_and_stream(capsys):
    try:
        display.set_output_format('json')
        display.output({'test':'wifi set', 'ok':True, '_private':1})
        assert json.loads(capsys.readouterr().out) == {'operation':'wifi set','ok':True}
        display.Watch().update({'imu':{'sensor':'imu','accel_mg':[1,2,3],'_received_at':1}})
        assert json.loads(capsys.readouterr().out) == {'sensor':'imu','accel_mg':[1,2,3]}
    finally: display.set_output_format('text')

def test_direct_read_rejects_ignored_rate():
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args(['hardware','sensor','imu','read','--hz','5'])
    assert result.value.code == 2

def test_duration_aliases():
    for flag in ('--duration','--seconds'):
        assert build_parser().parse_args(['hardware','sensor','imu','watch',flag,'3']).seconds == 3
    assert build_parser().parse_args(['hardware','sensor','compass','read','--read-timeout','3']).seconds == 3

def test_wifi_credential_files_use_loopback(tmp_path, monkeypatch, capsys):
    from test_hardware import Bot, parse
    from botticelli import hardware as hw
    token = tmp_path / 'token'
    password = tmp_path / 'password'
    token.write_text('test!\n')
    password.write_text('private-password\n')
    server = Bot()
    try:
        args = parse(f'wifi set private-network --token-file {token} --password-file {password}', server)
        monkeypatch.setattr(hw, 'private_token', lambda:pytest.fail('prompted'))
        monkeypatch.setattr(hw, 'private_wifi_password', lambda:pytest.fail('prompted'))
        hw.run(args)
        assert server.frames() == [b'\x41test!', hw.wifi_frame('private-network','private-password'), b'\x28',b'\x42']
        result = capsys.readouterr()
        assert 'credentials saved' in result.out
        assert 'private-password' not in result.out + result.err
        assert str(token) not in result.out + result.err
    finally: server.close()


def test_reported_shell_invocation_parses_without_connecting():
    args = build_parser().parse_args(['hardware','shell','--token','test!','--hostname','192.0.2.1'])
    assert args.component == 'shell' and args.host == '192.0.2.1' and args.token == 'test!'


def test_shell_clear_keeps_connection_and_sends_no_extra_frames(monkeypatch, capsys):
    from test_hardware import Bot, parse
    from botticelli import hardware as hw
    server = Bot()
    try:
        commands = iter(['clear','help clear','exit'])
        monkeypatch.setattr('builtins.input', lambda prompt:next(commands))
        monkeypatch.setattr('sys.stdin.isatty', lambda:True)
        cleared = []
        monkeypatch.setattr(hw, 'clear_terminal', lambda:cleared.append(True))
        hw.run(parse('shell',server,token='test!'))
        assert cleared == [True]
        assert server.frames() == [b'\x41test!',b'\x28',b'\x42']
        assert 'Clear this terminal' in capsys.readouterr().out
    finally:
        server.close()

"""WiFi configuration uses loopback only; no real bot credentials."""
import io

import pytest

from botticelli import hardware as hw
from botticelli.primitives import wifi_frame
from botticelli.protocol import DebugTrace
from test_hardware import bot, bench, parse


def test_wifi_encoding_uses_byte_lengths():
    assert wifi_frame('café', 'clé') == b'\x48\x05caf\xc3\xa9\x04cl\xc3\xa9'


@pytest.mark.parametrize('ssid,password', [('', ''), ('x'*256, ''), ('é'*128, ''),
                                            ('x', 'p'*256), ('x\0', ''), ('x', '\ud800')])
def test_wifi_validation_never_echoes_credentials(ssid, password):
    with pytest.raises(ValueError, match='WiFi'):
        wifi_frame(ssid, password)


@pytest.mark.parametrize('open_network', [False, True])
def test_wifi_set_lifecycle(bot, monkeypatch, capsys, open_network):
    monkeypatch.setattr(hw, 'private_wifi_password', lambda:'secret-value')
    args = parse('wifi set private-network' + (' --open' if open_network else ''), bot)
    with bench(args) as b:
        b.execute(args)
    assert bot.frames() == [b'\x41test!', wifi_frame('private-network', '' if open_network else 'secret-value'),
                            b'\x28', b'\x42']
    output = capsys.readouterr()
    assert 'private-network' not in output.out + output.err
    assert 'secret-value' not in output.out + output.err
    assert not b.cleanup_errors


@pytest.mark.parametrize('action', [0x41, 0x48])
def test_wifi_rejection_cleans_up(bot, action):
    bot.reject.add(action)
    args = parse('wifi set network --open', bot)
    with bench(args) as b, pytest.raises(RuntimeError):
        b.execute(args)
    assert bot.frames()[-1] == b'\x42'
    if action == 0x41:
        assert not any(frame[0] == 0x48 for frame in bot.frames())
    else:
        assert bot.frames()[-2] == b'\x28'


@pytest.mark.parametrize('failure', ['drop', 'wrong', 'malformed'])
def test_wifi_bad_reply_no_retry_and_cleanup(bot, failure):
    getattr(bot, failure).add(0x48)
    args = parse('wifi set network --open', bot)
    args.timeout = .08
    with bench(args) as b, pytest.raises((RuntimeError, TimeoutError)):
        b.execute(args)
    assert sum(frame[0] == 0x48 for frame in bot.frames()) == 1
    assert bot.frames()[-2:] == [b'\x28', b'\x42']


def test_wifi_dry_run_does_not_prompt(monkeypatch, capsys):
    monkeypatch.setattr(hw, 'private_wifi_password', lambda:pytest.fail('prompted'))
    args = parse('wifi set private-network', dry=True)
    hw.run(args)
    assert 'private-network' not in capsys.readouterr().out


def test_wifi_wire_trace_redacts_credentials():
    stream = io.StringIO()
    trace = DebugTrace(stream, wire=True)
    trace('TX', 'request', wifi_frame('private-network', 'secret-value'))
    trace.close()
    text = stream.getvalue()
    assert '<redacted>' in text
    assert 'private-network' not in text and 'secret-value' not in text
    assert wifi_frame('private-network', 'secret-value').hex(' ') not in text

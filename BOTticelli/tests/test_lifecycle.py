"""Persistent CLI state and explicit resets, tested only on loopback."""
import time

import pytest

from botticelli import hardware
from test_hardware import bot, bench, parse


@pytest.fixture(autouse=True)
def packet_tests_do_not_measure_terminal_rendering(monkeypatch):
    monkeypatch.setattr(hardware, 'output', lambda data:None)


@pytest.mark.parametrize('command', [
    'servo continuous speed S0 20', 'servo positional angle S1 45',
    'dc-motor speed M1 20', 'sensor lidar watch', 'logs', 'screen svc-log',
])
def test_duration_is_optional_and_has_no_implicit_default(command):
    assert parse(command).seconds is None


def test_shell_state_survives_old_motion_lease_and_resets_explicitly(bot):
    with bench(parse('shell', bot)) as client:
        client.execute(parse('servo continuous speed S0 20', bot))
        started = len(bot.frames())
        client.transport.done.wait(.65)
        client.execute(parse('ping', bot))
        assert b'\x23\x01\x00' not in bot.frames()[started:]
        assert not client.transport.fault.is_set()
        client.execute(parse('servo continuous reset S0', bot))
        assert bot.frames()[-1] == b'\x23\x01\x00'
    assert bot.frames()[-1] == b'\x42'


def test_timed_position_resets_only_its_channel_and_keeps_continuous_state(bot):
    with bench(parse('shell', bot)) as client:
        client.execute(parse('servo continuous speed S0 20', bot))
        started = len(bot.frames())
        client.execute(parse('servo positional angle S1 45 --duration .02', bot))
        tail = bot.frames()[started:]
        assert b'\x24\x02\x00\x00' in tail
        assert b'\x23\x01\x00' not in tail and b'\x28' not in tail
        assert not client.transport.fault.is_set()


def test_positional_reset_uses_existing_safe_home(bot):
    with bench(parse('shell', bot)) as client:
        client.execute(parse('servo positional configure S1 --type 180 --home 90', bot))
        client.execute(parse('servo positional reset S1', bot))
        assert bot.frames()[-1] == b'\x24\x02\x00\x5a'


def test_global_reset_zeros_speeds_and_homes_positions(bot):
    with bench(parse('shell', bot)) as client:
        client.execute(parse('servo continuous speed S0 20', bot))
        client.execute(parse('servo positional angle S1 45', bot))
        start = len(bot.frames())
        client.execute(parse('reset', bot))
        assert bot.frames()[start:] == [b'\x23\x01\x00', b'\x28', b'\x24\x02\x00\x00']


def test_standalone_motion_waits_until_interrupted_then_resets(bot, monkeypatch):
    args = parse('servo continuous speed S0 20', bot)
    with bench(args) as client:
        def interrupt(seconds):
            assert seconds is None
            assert client.transport.motion_deadline == float('inf')
            raise KeyboardInterrupt
        monkeypatch.setattr(client, 'wait', interrupt)
        with pytest.raises(KeyboardInterrupt):
            client.execute(args)
        assert bot.frames()[-1] == b'\x23\x01\x00'
    assert bot.frames()[-1] == b'\x42' and not client.cleanup_errors


def test_screen_selection_does_not_wait_without_explicit_duration(bot, monkeypatch):
    args = parse('screen svc-log', bot)
    with bench(args) as client:
        monkeypatch.setattr(client, 'wait', lambda seconds:pytest.fail('Implicit screen delay'))
        client.execute(args)


def test_maximum_duration_has_cleanup_margin(bot, monkeypatch):
    args = parse('servo continuous speed S0 20 --duration 60', bot)
    with bench(args) as client:
        def check(seconds):
            assert seconds == 60
            assert client.transport.motion_deadline-time.monotonic() > 60
            raise KeyboardInterrupt
        monkeypatch.setattr(client, 'wait', check)
        with pytest.raises(KeyboardInterrupt):
            client.execute(args)
        assert bot.frames()[-1] == b'\x23\x01\x00'


@pytest.mark.parametrize('command,frame', [
    ('servo continuous reset S0', b'\x23\x01\x00'),
    ('servo positional reset S1', b'\x24\x02\x00\x00'),
    ('dc-motor reset M1', b'\x21\x01\x00'),
])
def test_per_channel_reset_is_instantaneous(bot, monkeypatch, command, frame):
    with bench(parse(command, bot)) as client:
        monkeypatch.setattr(client, 'wait', lambda seconds:pytest.fail('Reset waited'))
        client.execute(client.args)
        assert bot.frames()[-1] == frame

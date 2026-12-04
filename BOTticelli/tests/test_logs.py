"""Firmware log capture uses a local HTTP server and the loopback bot only."""
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
from urllib.error import HTTPError

import pytest

from botticelli import hardware as hw
from botticelli.primitives import read_logs
from test_hardware import bot, bench, parse


@pytest.fixture
def log_server(bot):
    state = dict(rows=[dict(ts=123, level='ERROR', source='bot', message='heartbeat timeout')],
                 fail=False, compressed=False)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if state['fail']:
                self.send_error(404)
                return
            if self.path == '/api/logs':
                data = [dict(name='debug', count=len(state['rows']), max_rows=40)]
            elif self.path == '/api/logs/debug':
                data = state['rows'] + [dict(ts=1000+i, level='INFO', source='bot',
                    message='unregistered') for i, p in enumerate(bot.frames()) if p == b'\x42']
            else:
                self.send_error(404)
                return
            body = json.dumps(data).encode()
            if state['compressed']:
                body = gzip.compress(body)
            self.send_response(200)
            self.end_headers()
            self.wfile.write(body)
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server.server_port, state
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def test_read_logs_discovers_names_and_handles_gzip(log_server):
    port, state = log_server
    state['compressed'] = True
    assert read_logs('127.0.0.1', port=port)[0]['name'] == 'debug'
    assert read_logs('127.0.0.1', 'debug', port=port)[0]['message'] == 'heartbeat timeout'


@pytest.mark.parametrize('message', ['RX 413034333434', 'token: secret', 'WiFi password: secret', 'RX 47010203'])
def test_log_credentials_are_redacted_before_returning_or_printing(log_server, message):
    port, state = log_server
    state['rows'][0]['message'] = message
    assert read_logs('127.0.0.1', 'debug', port=port)[0]['message'] == '<credentials redacted>'


def test_log_terminal_controls_are_escaped(log_server):
    port, state = log_server
    state['rows'][0]['message'] = '\x1b[2J\nreset'
    assert read_logs('127.0.0.1', 'debug', port=port)[0]['message'] == '\\x1b[2J\\x0areset'


@pytest.mark.parametrize('name', ['../sounds/stop', 'debug?x=1', '', 'debug\n'])
def test_invalid_logger_name_never_opens_a_connection(name):
    with pytest.raises(ValueError, match='logger name'):
        read_logs('127.0.0.1', name, port=1)


def test_capture_runs_alongside_motion_and_includes_unregister(bot, log_server, capsys):
    port, state = log_server
    args = parse('--logs servo continuous speed S0 90 --seconds .03', bot)
    args.http_port = port
    with bench(args) as client:
        client.execute(args)
    captured = capsys.readouterr()
    assert 'heartbeat timeout' in captured.err
    assert 'unregistered' in captured.err
    assert 'BOT MS' in captured.err and 'BOT MS' not in captured.out
    assert not client.log_error and not client.log_thread.is_alive()
    assert sum(p[0] == 0x41 for p in bot.frames()) == 1
    assert bot.frames()[-1] == b'\x42' and not client.cleanup_errors


def test_log_command_has_no_motion(bot, log_server, capsys):
    port, state = log_server
    args = parse('logs --seconds .03', bot, token='test!')
    args.http_port = port
    hw.run(args)
    assert 'heartbeat timeout' in capsys.readouterr().out
    assert not any(p[0] in (0x21, 0x22, 0x23, 0x24) for p in bot.frames())
    assert bot.frames()[-1] == b'\x42'


def test_missing_log_api_fails_before_motion_and_unregisters(bot, log_server):
    port, state = log_server
    state['fail'] = True
    args = parse('--logs servo continuous speed S0 90 --seconds .03', bot)
    args.http_port = port
    with bench(args) as client:
        with pytest.raises(HTTPError):
            client.execute(args)
    assert not any(p[0] in (0x22, 0x23, 0x24) for p in bot.frames())
    assert bot.frames()[-1] == b'\x42'


def test_overlapping_windows_keep_identical_entries_but_do_not_reprint_them(bot, log_server, capsys):
    port, state = log_server
    state['rows'] *= 2
    args = parse('name', bot)
    args.http_port = port
    with bench(args) as client:
        client.log_names = ['debug']
        client.poll_logs()
        client.poll_logs()
    assert capsys.readouterr().err.count('heartbeat timeout') == 2

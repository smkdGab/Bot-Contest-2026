"""Audit every help page, group entry point and documented argument offline."""
import argparse
import re
import socket

import pytest

from botticelli.__main__ import build_parser
from botticelli import hardware
from botticelli.hardware import Parser, add_components


def tree(parser, path=()):
    yield path, parser
    for action in parser._actions:
        if isinstance(action, argparse._SubParsersAction):
            for name, child in action.choices.items():
                yield from tree(child, path + (name,))


PAGES = list(tree(build_parser()))
GROUPS = [(path, parser) for path, parser in PAGES
          if any(isinstance(a, argparse._SubParsersAction) for a in parser._actions)]


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    monkeypatch.setattr(socket, 'socket', lambda *a, **k:pytest.fail('Help opened a socket'))
    monkeypatch.setattr(hardware, 'private_token', lambda:pytest.fail('Help requested a token'))
    monkeypatch.setattr(hardware, 'private_wifi_password', lambda:pytest.fail('Help requested a password'))


def normalize(text):
    return ' '.join(text.split())


@pytest.mark.parametrize('width', [40, 80, 120])
@pytest.mark.parametrize('path,page', PAGES, ids=[' '.join(p) or 'root' for p, _ in PAGES])
def test_every_help_page_explains_its_arguments(path, page, width, monkeypatch, capsys):
    monkeypatch.setenv('COLUMNS', str(width))
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args([*path, '--help'])
    assert result.value.code == 0
    captured = capsys.readouterr()
    assert not captured.err
    text = normalize(captured.out)
    assert normalize(page.description.split('. ', 1)[0]) in text
    assert 'before the component command' not in text
    assert 'None' not in text and '==SUPPRESS==' not in text
    is_overview = any(isinstance(a, argparse._SubParsersAction) for a in page._actions)
    for action in page._actions:
        if is_overview and not isinstance(action, argparse._SubParsersAction):
            continue
        if isinstance(action, argparse._SubParsersAction):
            for choice in action._choices_actions:
                assert normalize(choice.help.split('. ', 1)[0]) in text
            continue
        if action.help == argparse.SUPPRESS:
            continue
        # Advanced connection arguments live in their own tested help topic.
        if page.connection is page and action.dest in {
            'port','http_port','geomag_rate_format','timeout','logs','token_file','password_file'
        }:
            continue
        assert action.help, (path, action.dest)
        assert normalize(action.help) in text
        for option in action.option_strings:
            assert option in text
    # No option may be broken across lines at a hyphen.
    assert not re.search(r'--[\w-]+-\n\s+\w', captured.out)


@pytest.mark.parametrize('path,page', GROUPS, ids=[' '.join(p) or 'root' for p, _ in GROUPS])
def test_bare_groups_show_choices_and_descriptions(path, page, capsys):
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args(list(path))
    assert result.value.code == 0
    captured = capsys.readouterr()
    assert not captured.err
    text = normalize(captured.out)
    assert normalize(page.description.split('. ', 1)[0]) in text
    assert 'required: component' not in text
    for action in page._actions:
        if isinstance(action, argparse._SubParsersAction):
            for choice in action._choices_actions:
                assert normalize(choice.help.split('. ', 1)[0]) in text


@pytest.mark.parametrize('path,page', GROUPS, ids=[' '.join(p) or 'root' for p, _ in GROUPS])
def test_group_typos_are_errors(path, page, capsys):
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args([*path, '--unknown-option'])
    assert result.value.code == 2
    captured = capsys.readouterr()
    assert '--unknown-option' in captured.err and '--help' in captured.err
    assert not captured.out


def test_connection_help_matches_real_arguments(capsys):
    page = dict(PAGES)[('hardware',)]
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args(['hardware', '--connection-help'])
    assert result.value.code == 0
    text = normalize(capsys.readouterr().out)
    for action in page._actions:
        if action.dest in {'host','port','http_port','timeout','token','token_file',
                           'password_file','dry_run','logs','geomag_rate_format'}:
            assert normalize(action.help) in text
            assert action.option_strings[0] in text
    assert f'(default: {page.get_default("geomag_rate_format")})' in text


@pytest.mark.parametrize('words', [
    ['hardware', '--host', 'example.invalid'],
    ['hardware', '--token', 'Q7z!9', 'servo'],
    ['hardware', 'wifi', '--dry-run'],
])
def test_group_help_with_connection_flags_is_offline_and_private(words, capsys):
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args(words)
    assert result.value.code == 0
    captured = capsys.readouterr()
    assert not captured.err
    assert 'Details:' in captured.out
    assert 'Q7z!9' not in captured.out


def test_shell_bare_group_shows_help(capsys):
    parser = Parser(prog='k10')
    add_components(parser, shell=False)
    with pytest.raises(SystemExit) as result:
        parser.parse_args(['servo', 'continuous'])
    assert result.value.code == 0
    text = capsys.readouterr().out
    assert 'speed' in text and 'configure' in text


def test_incomplete_leaf_remains_an_argument_error(capsys):
    with pytest.raises(SystemExit) as result:
        build_parser().parse_args(['hardware','wifi','set'])
    assert result.value.code == 2
    text = capsys.readouterr().err
    assert 'ssid' in text.lower() and 'wifi set --help' in text


def test_shell_clear_help_is_offline(capsys):
    parser = Parser(prog='k10')
    add_components(parser, shell=False)
    with pytest.raises(SystemExit) as result:
        parser.parse_args(['clear','--help'])
    assert result.value.code == 0
    assert 'keep the bot session connected' in capsys.readouterr().out


def test_clear_does_not_emit_escape_codes_to_a_pipe(monkeypatch, capsys):
    import sys
    from botticelli.cli_ui import clear_terminal
    monkeypatch.setattr(sys.stdout, 'isatty', lambda:False)
    clear_terminal()
    assert not capsys.readouterr().out


@pytest.mark.parametrize('path,page', GROUPS, ids=[' '.join(p) or 'root' for p, _ in GROUPS])
def test_every_command_is_grouped_exactly_once(path, page):
    from botticelli.cli_ui import command_sections
    for action in page._actions:
        if not isinstance(action, argparse._SubParsersAction):
            continue
        sections = list(command_sections(action))
        assert all(title != 'other commands' for title, _ in sections)
        shown = [row.dest for _, rows in sections for row in rows]
        assert len(shown) == len(set(shown))
        assert set(shown) == set(action.choices)
        text = page.format_help()
        for title, rows in sections:
            assert title.removesuffix(' commands') + ':' in text
            for row in rows:
                assert len(re.findall(r'^\s+' + re.escape(row.dest) + r'\s{2,}', text, re.M)) == 1


def test_hardware_groups_distinguish_common_tasks(capsys):
    with pytest.raises(SystemExit):
        build_parser().parse_args(['hardware'])
    text = capsys.readouterr().out
    assert 'information:' in text
    assert 'settings and session:' in text
    assert 'motion and safety:' in text
    assert 'sensor:' in text
    assert 'settings and session:' in text


def test_shell_groups_include_clear():
    parser = Parser(prog='k10')
    add_components(parser, shell=False)
    text = parser.format_help()
    section = text.split('settings and session:', 1)[1]
    assert 'clear' in section


def test_hardware_overview_stays_compact(monkeypatch):
    monkeypatch.setenv('COLUMNS', '80')
    text = dict(PAGES)[('hardware',)].format_help()
    assert len(text.splitlines()) <= 45
    assert 'options:' not in text
    assert '--debug-wire' not in text
    assert '--connection-help' in text

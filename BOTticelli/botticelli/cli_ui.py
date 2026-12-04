"""Shared argument parsing and interactive shell support."""
import argparse
import copy
from functools import partial
import re
import shlex
import sys


class UsageError(ValueError):
    """An invalid invocation, as opposed to a failed operation."""


class HelpFormatter(argparse.ArgumentDefaultsHelpFormatter):
    def _get_help_string(self, action):
        if action.default is None or isinstance(action.default, bool):
            return action.help
        return super()._get_help_string(action)


def command_sections(action):
    """Presentation categories only; command routing remains owned by argparse."""
    names = set(action.choices)
    if 'hardware' in names:
        categories = [
            ('control commands', ('hardware', 'drive', 'gamepad-check', 'dashboard')),
            ('practice and recording commands', ('battle', 'replay')),
        ]
    elif 'capabilities' in names:
        categories = [
            ('information commands', ('capabilities', 'name', 'battery', 'ping', 'logs')),
            ('motion and safety commands', ('stop', 'reset', 'servo', 'dc-motor')),
            ('sensor commands', ('sensor',)),
            ('lights, display and sound commands', ('led', 'screen', 'sound')),
            ('settings and session commands', ('wifi', 'shell', 'clear')),
        ]
    elif 'upload' in names:
        categories = [
            ('information commands', ('list', 'status')),
            ('file commands', ('upload', 'delete')),
            ('playback commands', ('play', 'stop', 'volume')),
        ]
    else:
        categories = [
            ('reading commands', ('read', 'watch', 'list', 'status', 'config', 'controls', 'algorithm')),
            ('configuration commands', ('configure', 'set', 'reset', 'set-algorithm', 'illumination')),
            ('motion commands', ('angle', 'increment', 'speed')),
            ('output commands', ('off', 'play', 'stop', 'volume')),
            ('servo commands', ('positional', 'continuous')),
            ('sensor commands', ('lidar', 'imu', 'compass', 'huskylens', 'all')),
            ('sensor view commands', ('intensity', 'bump')),
            ('device commands', ('board',)),
        ]
    rows = {row.dest: row for row in action._choices_actions}
    shown = set()
    for title, commands in categories:
        selected = [rows[name] for name in commands if name in rows and name not in shown]
        if selected:
            shown.update(row.dest for row in selected)
            yield title, selected
    remaining = [row for row in action._choices_actions if row.dest not in shown]
    if remaining:
        yield 'other commands', remaining


class Parser(argparse.ArgumentParser):
    def __init__(self, *args, parent=None, **kwargs):
        self.parent = parent
        self.connection = getattr(parent, 'connection', None)
        kwargs.setdefault('formatter_class', HelpFormatter)
        kwargs.setdefault('allow_abbrev', False)
        super().__init__(*args, **kwargs)
        if parent is None:
            self.set_defaults(debug=False, output_format='text', token_file=None, password_file=None)
        self.add_argument('--debug', action='store_true', default=argparse.SUPPRESS,
                          help='show diagnostic trace on stderr')
        self.add_argument('--debug-wire', dest='debug', action='store_const', const='wire',
                          default=argparse.SUPPRESS, help='show packet trace on stderr; credentials are redacted')
        self.add_argument('--output', dest='output_format', choices=('text', 'json', 'jsonl'),
                          default=argparse.SUPPRESS, help='result format; streams use JSON Lines in either JSON mode')
        self.add_argument('--connection-help', action='store_true', default=argparse.SUPPRESS,
                          help='show all connection and credential options')

    def add_subparsers(self, **kwargs):
        kwargs.setdefault('title', 'commands')
        kwargs.setdefault('metavar', 'COMMAND')
        kwargs.setdefault('parser_class', partial(type(self), parent=self))
        return super().add_subparsers(**kwargs)

    def synopsis(self):
        # Kept for callers that store the invocation in their Namespace.
        return self.format_usage().strip().removeprefix('usage: ')

    def parse_args(self, args=None, namespace=None):
        words = list(sys.argv[1:] if args is None else args)
        if self.parent is None:
            if not words:
                self.print_help()
                self.exit(0)
            option_words = words[:words.index('--')] if '--' in words else words
            if '--connection-help' in option_words:
                connection = self.connection
                if connection is None:
                    for action in self._actions:
                        if isinstance(action, argparse._SubParsersAction):
                            connection = action.choices.get('hardware')
                            if connection is not None:
                                break
                if connection is not None:
                    print(connection.format_connection_help(), end='')
                else:
                    print('Connection settings are fixed for this shell session.')
                self.exit(0)
            words = self._normalize(words)
        result, unknown = self.parse_known_args(words, namespace)
        if unknown:
            getattr(result, '_parser', self).error('unrecognized arguments: ' + ' '.join(unknown))
        return result

    def _normalize(self, words):
        # Move only shared hardware flags. Never inspect credential values as commands.
        if 'hardware' not in words:
            return words
        valued = {'--host', '--hostname', '--port', '--http-port', '--timeout', '--token',
                  '--geomag-rate-format', '--token-file', '--password-file'}
        switches = {'--dry-run', '--logs'}
        common, rest = [], []
        i = 0
        while i < len(words):
            word = words[i]
            if word == '--':
                rest.extend(words[i:]); break
            key = word.split('=', 1)[0]
            if key in valued | switches:
                common.append(word)
                if key in valued and '=' not in word:
                    if i + 1 >= len(words):
                        self.error(f'{key} requires a value')
                    i += 1
                    common.append(words[i])
            else:
                rest.append(word)
            i += 1
        index = rest.index('hardware') + 1
        return rest[:index] + common + rest[index:]

    def parse_known_args(self, args=None, namespace=None):
        self._current_words = list(sys.argv[1:] if args is None else args)
        self.set_defaults(example=self.format_usage().strip().removeprefix('usage: '), _parser=self)
        return super().parse_known_args(self._current_words, namespace)

    def format_help(self):
        if any(isinstance(a, argparse._SubParsersAction) for a in self._actions):
            return self.format_overview()
        # Parent connection options have a dedicated help topic; leaf help stays focused.
        hidden = []
        if self.connection is self:
            for action in self._actions:
                if action.dest in ('port', 'http_port', 'geomag_rate_format', 'timeout', 'logs', 'token_file', 'password_file'):
                    hidden.append((action, action.help))
                    action.help = argparse.SUPPRESS
        try:
            formatter = self._get_formatter()
            formatter.add_usage(self.usage, self._actions, self._mutually_exclusive_groups)
            formatter.add_text(self.description)
            for group in self._action_groups:
                arguments = [a for a in group._group_actions
                             if not isinstance(a, argparse._SubParsersAction)]
                if arguments:
                    formatter.start_section(group.title)
                    formatter.add_text(group.description)
                    formatter.add_arguments(arguments)
                    formatter.end_section()
                for action in group._group_actions:
                    if isinstance(action, argparse._SubParsersAction):
                        for title, rows in command_sections(action):
                            formatter.start_section(title)
                            formatter.add_arguments(rows)
                            formatter.end_section()
            formatter.add_text(self.epilog)
            text = formatter.format_help()
        finally:
            for action, help_text in hidden:
                action.help = help_text
        if any(isinstance(a, argparse._SubParsersAction) for a in self._actions):
            text += f'\nChoose a command above. Run {self.prog} COMMAND --help for its arguments and options.\n'
        if self.connection is not None and self.connection is not self:
            text += '\nConnection: --host HOST; use --connection-help for all connection options.\n'
        return text

    def format_overview(self):
        formatter = self._get_formatter()
        if self.description:
            formatter.add_text(self.description.split('. ', 1)[0].rstrip('.') + '.')
        for action in self._actions:
            if not isinstance(action, argparse._SubParsersAction):
                continue
            for title, rows in command_sections(action):
                formatter.start_section(title.removesuffix(' commands'))
                short_rows = []
                for row in rows:
                    short = copy.copy(row)
                    short.help = row.help.split('. ', 1)[0].rstrip('.') + '.'
                    short_rows.append(short)
                formatter.add_arguments(short_rows)
                formatter.end_section()
        return (f'usage: {self.prog} [OPTIONS] COMMAND\n\n' + formatter.format_help() +
                f'\nDetails: {self.prog} COMMAND --help\n'
                'Options: -h, --help; --connection-help for connection settings.\n')

    def format_connection_help(self):
        formatter = self._get_formatter()
        formatter.add_text('Connection options work anywhere in a hardware command. '
                           'Set BOTTICELLI_HOST to reuse a bot address. Omit credentials '
                           'for private prompts, or use credential files without a terminal.')
        formatter.start_section('connection options')
        names = {'host', 'port', 'http_port', 'timeout', 'token', 'token_file',
                 'password_file', 'dry_run', 'logs', 'geomag_rate_format'}
        formatter.add_arguments(a for a in self._actions if a.dest in names)
        formatter.end_section()
        return formatter.format_help()

    def error(self, message):
        groups = [a for a in self._actions if isinstance(a, argparse._SubParsersAction)]
        for group in groups:
            if message == f'the following arguments are required: {group.metavar or group.dest}':
                # A bare group is a discovery request. Still reject unknown flags
                # rather than hiding a typo behind a successful help page.
                required = group.required
                group.required = False
                try:
                    _, unknown = argparse.ArgumentParser.parse_known_args(
                        self, getattr(self, '_current_words', []))
                finally:
                    group.required = required
                if not unknown:
                    self.print_help()
                    self.exit(0)
                message = 'unrecognized arguments: ' + ' '.join(unknown)
        message = re.sub(r'(--token(?:=|\s+))\S+', r'\1<redacted>', message)
        self.exit(2, f'{self.prog}: error: {message}\nRun {self.prog} --help for usage.\n')


def configure_shell(parser):
    """In-memory completion only: credential-bearing commands never persist to disk."""
    try:
        import readline
    except ImportError:
        return lambda: None
    previous = readline.get_completer()
    def complete(text, state):
        try:
            words = shlex.split(readline.get_line_buffer()[:readline.get_begidx()])
        except ValueError:
            return None
        current = parser
        for word in words:
            groups = [a for a in current._actions if isinstance(a, argparse._SubParsersAction)]
            if groups and word in groups[0].choices:
                current = groups[0].choices[word]
        choices = ['exit', 'help'] if current is parser else []
        for action in current._actions:
            choices.extend(action.option_strings)
            if isinstance(action, argparse._SubParsersAction):
                choices.extend(action.choices)
        matches = sorted(c for c in set(choices) if c.startswith(text))
        return matches[state] if state < len(matches) else None
    readline.set_completer(complete)
    readline.parse_and_bind('tab: complete')
    return lambda: readline.set_completer(previous)


def clear_terminal():
    """Clear an interactive terminal; emit no escape codes into redirected output."""
    if sys.stdout.isatty():
        from rich.console import Console
        Console().clear(home=True)

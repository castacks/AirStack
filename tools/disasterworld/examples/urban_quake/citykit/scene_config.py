"""JSON scene settings for world.py. File paths and process controls stay on the CLI."""
import argparse
import json
from math import isfinite
from pathlib import Path
import sys


_TEXT = {'locality', 'terrain', 'disaster', 'appearance', 'occupancy_period'}
_INTS = {'layout', 'level', 'seed', 'terrain_seed', 'survivor_seed'}
_NUMBERS = {'width', 'depth', 'wind_heading', 'collapse_rate', 'injury_scale', 'workload_scale'}
_FLAGS = {'no_glass', 'no_embedding'}


def _count(value):
    if value == 'auto':
        return value
    if not (value.isascii() and value.isdecimal()):
        raise argparse.ArgumentTypeError('expected auto or a nonnegative integer')
    return int(value)


def _unique(pairs):
    settings = {}
    for key, value in pairs:
        if key in settings:
            raise ValueError(f'duplicate setting {key!r}')
        settings[key] = value
    return settings


def _settings(path):
    settings = json.loads(path.read_text(encoding='utf-8'), object_pairs_hook=_unique)
    if not isinstance(settings, dict):
        raise ValueError('expected a JSON object')
    settings.setdefault('survivor_count', 'auto')
    for key, value in settings.items():
        option = '--' + key.replace('_', '-')
        if key in _FLAGS:
            if type(value) is not bool:
                raise ValueError(f'{key} requires true or false')
            if value:
                yield option
            continue
        if key == 'survivor_count':
            if value != 'auto' and (type(value) is not int or value < 0):
                raise ValueError('survivor_count requires "auto" or a nonnegative integer')
        elif key in _INTS:
            if type(value) is not int:
                raise ValueError(f'{key} requires an integer')
        elif key in _NUMBERS:
            if type(value) not in (float, int) or not isfinite(value):
                raise ValueError(f'{key} requires a finite number')
        elif key in _TEXT:
            if not isinstance(value, str):
                raise ValueError(f'{key} requires a string')
        else:
            raise ValueError(f'unknown scene setting {key!r}')
        # Keep the value attached to its option even if it begins with "--".
        yield f'{option}={value}'


def parse(parser, argv=None):
    """Parse world options, with explicit CLI values overriding the scene file."""
    parser.add_argument('--config', type=Path, help='Custom scene JSON. Survivor count defaults to auto.')
    parser.add_argument('--survivor-count', type=_count, metavar='auto|N',
                        help='Use the scenario target or request N injured survivors. Zero disables people.')
    for flag in sorted(_FLAGS):
        option = flag.removeprefix('no_')
        parser.add_argument('--allow-' + option, dest=flag, action='store_false',
                            default=argparse.SUPPRESS, help=f'Override {flag} in the scene file')
    argv = list(sys.argv[1:] if argv is None else argv)
    args = parser.parse_args(argv)
    if args.config is not None:
        if args.from_plan or args.survivor_bank:
            parser.error('--config describes a new scene and cannot be combined with --from-plan or --survivor-bank')
        try:
            defaults = list(_settings(args.config))
        except (OSError, ValueError, OverflowError) as exc:
            parser.error(f'{args.config} — {exc}')
        # Reuse the existing option converters and choice lists, including
        # the set of available terrain profiles and supported disasters.
        args = parser.parse_args(defaults + argv)
    if args.survivor_count is not None and args.survivors is not None:
        parser.error('Use survivor_count or --survivor-count for custom counts. --survivors is a legacy cap.')
    for key in _NUMBERS:
        value = getattr(args, key, None)
        if value is None:
            continue
        if not isfinite(value):
            parser.error(f'{key} must be finite')
        if key in ('width', 'depth') and value <= 0:
            parser.error(f'{key} must be positive')
        if key == 'collapse_rate' and not 0 <= value <= 1:
            parser.error(f'{key} must be between 0 and 1')
        if key == 'injury_scale' and value < 0:
            parser.error('workload_scale must be nonnegative')
    return args

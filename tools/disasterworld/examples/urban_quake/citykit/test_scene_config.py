"""Exercise the scene settings without generating geometry or running Blender."""
import argparse
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest

import scene_config


def parse(*argv):
    parser = argparse.ArgumentParser()
    parser.add_argument('--width', type=float, default=1000)
    parser.add_argument('--layout', type=int, choices=(1, 2, 3))
    parser.add_argument('--locality', choices=('urban', 'suburban'))
    parser.add_argument('--survivors', type=int)
    parser.add_argument('--survivor-seed', type=int)
    parser.add_argument('--survivor-bank', type=Path)
    parser.add_argument('--from-plan', type=Path)
    parser.add_argument('--no-glass', action='store_true')
    parser.add_argument('--no-embedding', action='store_true')
    parser.add_argument('--blender')
    return scene_config.parse(parser, argv)


class SceneConfigTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'scene.json'

    def config(self, **settings):
        self.path.write_text(json.dumps(settings))
        return '--config', str(self.path)

    def reject(self, *argv):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            parse(*argv)
        self.assertEqual(error.exception.code, 2)

    def test_defaults(self):
        self.assertIsNone(parse().survivor_count)
        self.assertEqual(parse('--survivors', '0').survivors, 0)
        self.assertEqual(parse(*self.config()).survivor_count, 'auto')
        self.assertEqual(parse(*self.config(survivor_count=0)).survivor_count, 0)
        self.assertEqual(parse('--survivor-count', 'auto').survivor_count, 'auto')

    def test_cli_overrides_file_in_any_order(self):
        args = parse('--width', '800', *self.config(width=500, locality='urban',
                     survivor_seed=12, survivor_count=23, no_glass=True, no_embedding=False),
                     '--survivor-count', '75', '--allow-glass', '--no-embedding')
        self.assertEqual((args.width, args.locality, args.survivor_seed), (800, 'urban', 12))
        self.assertEqual(args.survivor_count, 75)
        self.assertFalse(args.no_glass)
        self.assertTrue(args.no_embedding)

    def test_conflicts_and_replay(self):
        for option in ('--survivor-bank', '--from-plan'):
            self.reject(*self.config(), option, 'old.json')
            self.assertEqual(parse(option, 'old.json', '--survivor-count', '3').survivor_count, 3)
        self.reject(*self.config(), '--survivors', '0')
        self.reject('--survivor-count', 'auto', '--survivors', '10')

    def test_invalid_inputs(self):
        for settings in (dict(blender='other'), dict(locality='--blender=other'),
                         dict(layout=4), dict(layout=True), dict(width=float('nan')),
                         dict(width=False), dict(width=0), dict(no_glass='false'),
                         dict(survivor_count='4'), dict(survivor_count=True),
                         dict(survivor_count=-1), dict(survivor_count=3.5)):
            with self.subTest(settings=settings):
                self.reject(*self.config(**settings))
        for raw in ('[]', '{"width":400,"width":500}', '{'):
            self.path.write_text(raw)
            self.reject('--config', str(self.path))
        for value in ('-1', '3.0', 'all'):
            self.reject('--survivor-count', value)
        self.reject('--width', 'inf')


if __name__ == '__main__':
    unittest.main()

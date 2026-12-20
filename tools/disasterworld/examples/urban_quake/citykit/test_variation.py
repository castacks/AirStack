"""Run with python3 -m unittest test_variation from the citykit directory."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import district
import plan
from variation import spans, stream


class FractureTests(unittest.TestCase):
    models = plan.designs()

    def test_stream_isolation(self):
        m = next(m for m in self.models if m.style=='cafe')
        keys = [(m, 'window', 1, 0), (m, 'window', 1, 1), (m, 'window', 0, 0),
                (m, 'awning', 0, 0), (self.models[0], 'window', 1, 0)]
        values = [stream(*k).random() for k in keys]
        self.assertEqual(len(set(values)), len(values))
        # Drawing extra values from a different part has no effect.
        stream(m,'contents').getrandbits(256)
        self.assertEqual(values[::-1], [stream(*k).random() for k in reversed(keys)])

    def test_bay_boundaries(self):
        for seed in (0, 42, 1051):
            with patch.object(district,'DAMAGE_SEED',seed):
                for m in self.models:
                    damage = spans(m)
                    self.assertEqual(set(damage), {l for l in range(m.levels) if m.hit(l)})
                    for level, (a,b) in damage.items():
                        bays = m.bays + int(not level and m.bays%2 == 0)
                        pitch = m.span(level)/bays
                        self.assertTrue(0<=a<b<=m.span(level),m)
                        self.assertAlmostEqual(a/pitch,round(a/pitch))
                        self.assertAlmostEqual(b/pitch,round(b/pitch))
                        if not level:
                            self.assertLessEqual(b, (bays//2)*pitch)
                        self.assertEqual(a>0,m.failure=='infill')

    def test_seed_changes_damage_only(self):
        cafes = [m for m in self.models if m.style=='cafe']
        with patch.object(district, 'DAMAGE_SEED', 0):
            original = [spans(m) for m in cafes]
        with patch.object(district, 'DAMAGE_SEED', 42):
            self.assertEqual(self.models,plan.designs())
            self.assertNotEqual(original, [spans(m) for m in cafes])
        with patch.object(district, 'DAMAGE_SEED', 0):
            self.assertEqual(original, [spans(m) for m in cafes])

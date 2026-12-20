"""Small, Blender-free validation of the benchmark summaries."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import hazard_visibility as report
from survivors import bank


def fixture():
    rows = []
    for i, seen in enumerate([5, 10, 20, 21, 40, 60, 80, 81, 100]):
        rows.append(dict(candidate=i, location=str(i//2), site='A', floor=1, pose='seated' if i%2 else 'guarded',
                         zone='window', visibility='direct' if seen > 20 else 'partial',
                         visible_part='left_hand' if seen <= 20 else '', exposure_class='trace' if seen < 20 else 'clear',
                         weight=1, embedded=False, access='outside_ground', conflicts=[],
                         visible_samples=seen, silhouette_samples=100, visible_fraction=seen/100))
    return dict(schema=bank.HAZARD_SCHEMA, world_key='test', disaster='fire', locality='urban', level=1,
                base='scene.blend', period='day', scale=1, target=3, multiplier=10,
                sites={'A':dict(mass=1., occupants=2, state='affected')}, rows=rows)


def record(data):
    with TemporaryDirectory() as folder:
        path = Path(folder) / 'scene.bank.json'
        path.write_text(json.dumps(data))
        return report.inspect(path, 'fire', 'urban', 1)


class HazardVisibility(unittest.TestCase):
    def test_gallery_matches_cast_and_exposure(self):
        data = dict(fixture(), level=3)
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'scene.bank.json'
            path.write_text(json.dumps(data))
            for name in ('urban_S0001', 'urban_S0001_ev4', 'urban_seed26_S0001'):
                path.with_name(name+'.jpg').write_bytes(b'review')
            scene = report.inspect(path, 'fire', 'urban', 3)
            self.assertEqual([(p['seed'], p['ev']) for p in scene['examples']],
                             [(23, 0), (23, 4), (26, 0)])
            for p in scene['examples']:
                self.assertEqual(p['fraction'], bank.draw(data, p['seed'])[0]['visible_fraction'])
            path.with_name('urban_S9999.jpg').write_bytes(b'unmatched')
            with self.assertRaisesRegex(ValueError, 'no matching survivor'):
                report.inspect(path, 'fire', 'urban', 3)

    def test_flood_depths_are_local_to_the_pose(self):
        data = fixture()
        data['disaster'] = 'hurricane'
        for row, depth in zip(data['rows'], [.42, 1.21, .09]):
            row.update(zone='flood_float' if depth >= .4 else 'flood_seated',
                       water_depth_m=depth, floor=0)
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'scene.bank.json'
            path.write_text(json.dumps(data))
            scene = report.inspect(path, 'hurricane', 'urban', 1)
        summary, _ = next(report.summaries([scene], ('hurricane',)))
        self.assertEqual(summary['flood_float_min_m'], .42)
        self.assertEqual(summary['flood_float_max_m'], 1.21)
        self.assertEqual(summary['flood_float_options'], 2)
        self.assertEqual(summary['flood_seated_min_m'], .09)
        self.assertIsNone(summary['flood_standing_min_m'])
        with self.assertRaises(ValueError):
            report.flood_depths([dict(zone='flood_float', water_depth_m=float('nan'))])

    def test_inclusive_pixel_endpoints(self):
        scene = record(fixture())
        self.assertEqual([scene['options']['visible_pct'][b] for b in report.BANDS], [3, 2, 1, 1, 2])
        self.assertEqual(scene['options']['detail']['at_most_10_pct'], 2)
        self.assertEqual(scene['options']['detail']['fully_visible'], 1)

    def test_actual_shortfall_and_denominators(self):
        data = fixture()
        data['audit'] = bank.audit(data)
        scene = record(data)
        summary, frequencies = next(report.summaries([scene], ('fire',)))
        self.assertEqual((summary['variants'], summary['locations']), (9, 5))
        self.assertEqual((summary['target'], summary['seed23_placed'], summary['sampled']), (3, 2, 200))
        self.assertEqual((summary['placed_min'], summary['placed_max'], summary['complete_seeds']), (2, 2, 0))
        for basis, total in zip(report.BASES, (9, 200, 2)):
            bins = [r for r in frequencies if r['metric']=='visible_pct' and r['basis']==basis]
            self.assertEqual(len(bins), 5)
            self.assertEqual(sum(r['count'] for r in bins), total)
            self.assertAlmostEqual(sum(r['share_pct'] for r in bins), 100., places=5)

    def test_low_visibility_counts_by_hazard(self):
        fire = record(fixture())
        extra = fixture()
        extra['rows'][0].update(visible_fraction=.11, visible_samples=11)
        tornado = dict(record(extra),disaster='tornado')
        output = list(report.summaries([fire,tornado], ('fire','tornado')))
        by_event = {s['disaster']:s for s,_ in output if s['locality']==s['level']=='all'}
        self.assertEqual(by_event['fire']['options_at_most_10_pct_count'], 2)
        self.assertEqual(by_event['tornado']['options_at_most_10_pct_count'], 1)
        self.assertEqual(by_event['all']['options_at_most_10_pct_count'], 3)
        for summary, categories in output:
            for row in categories:
                if row['category'] == 'at_most_10_pct':
                    self.assertEqual(summary[row['basis']+'_at_most_10_pct_count'], row['count'])

    def test_no_rows(self):
        scene = record(dict(fixture(), rows=[], target=0))
        summary, frequencies = next(report.summaries([scene], ('fire',)))
        self.assertEqual(summary['sampled'], 0)
        self.assertTrue(all(r['share_pct'] is None for r in frequencies))

    def test_stale_or_ineligible(self):
        data = fixture()
        data['rows'][0]['visible_fraction'] = .15
        with self.assertRaises(ValueError):
            record(data)
        data = fixture()
        data['sites']['A']['mass'] = 0.
        with self.assertRaises(ValueError):
            record(data)


if __name__ == '__main__':
    unittest.main()

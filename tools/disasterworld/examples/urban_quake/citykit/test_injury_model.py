"""Pure-Python checks. Run python3 -m unittest test_injury_model from citykit."""
from copy import deepcopy
import json
import unittest

from injury_model import estimate, stream
import parcel_catalog
import plan
import world_plan


def building(uid='a', kind='ranch', **fields):
    base = dict(id=uid, kind=kind, grade=2, width=20, depth=24,
                hazard={}, rule={'levels': 1})
    return {**base, **fields}


def world(*items, event='earthquake'):
    return dict(disaster=event, level=3, seed=23, buildings=items)


class Occupancy(unittest.TestCase):
    def test_library_fitouts(self):
        buildings = [building(kind, kind, category=category, rule={'levels': high})
                     for category, kind, _, low, high, *_ in plan.TYPES]
        buildings += [building(kind, kind) for kind in parcel_catalog.COUNTS]
        buildings.append(building('service', 'workshop', lot={'seed': 1040}))
        scene = world(*buildings)
        def rows(period):
            return {r['site']: r for r in estimate(scene, period=period)['sites']}
        day, night = rows('day'), rows('night')
        self.assertEqual(len(day), len(buildings))
        self.assertEqual(day['Bakery and flats']['uses'], ['retail', 'flat', 'flat', 'flat'])
        self.assertEqual(day['Glass high-rise']['uses'], ['lobby'] + ['office']*21)
        self.assertEqual(day['workshop']['uses'], ['industry'])
        self.assertEqual(day['service']['uses'], ['retail'])
        for uid in ('School', 'Glass high-rise', 'school', 'clinic', 'market'):
            self.assertGreater(day[uid]['occupants'], night[uid]['occupants'])
        for uid in ('Grand hotel', 'Residential tower'):
            self.assertGreater(night[uid]['occupants'], day[uid]['occupants'])
        self.assertEqual(night['clinic']['occupants'], 0)

    def test_household_units_and_overrides(self):
        rule = dict(levels=3, loss=[[0, 0, 0]]*4)
        scene = world(building('h'), building('d', 'duplex'),
                      building('t', 'terrace', rule=rule), building('a', 'apartments', rule=rule),
                      building('e', occupants=dict(day=60, night=0)), building('z', dwelling_units=0))
        rows = {r['site']: r['occupants'] for r in estimate(scene, period='night')['sites']}
        for uid, units in [('h', 1), ('d', 2), ('t', 4), ('a', 12)]:
            self.assertLess(abs(rows[uid] - 2.53*units), 1)
        self.assertEqual((rows['e'], rows['z']), (0, 0))
        self.assertEqual(estimate(scene)['sites'][2]['occupants'], 60)

    def test_real_plans_and_accounting(self):
        for locality in ('urban', 'suburban'):
            scene = world_plan.create(locality, 160, 160, 'earthquake', 3, 23, 1)
            before = deepcopy(scene)
            report = estimate(scene, limit=4)
            self.assertEqual(scene, before)
            self.assertEqual(json.loads(json.dumps(report)), report)
            self.assertEqual(len(report['sites']), len(scene['buildings']))
            self.assertEqual(report['count'], len(report['cases']))
            for key, total in report['totals'].items():
                self.assertEqual(total, sum(b[key] for b in report['sites']))
            for b in report['sites']:
                self.assertLessEqual(b['injured'], b['occupants'])
                self.assertEqual(b['injured'], b['excluded'] + b['proposed'] + b['capped'])


class Proposals(unittest.TestCase):
    def test_cap_is_a_stable_subset(self):
        a, b = building('a', occupants=14), building('b', occupants=25)
        scene = world(a, b)
        full = estimate(scene, scale=100)
        self.assertEqual(full, estimate(world(b, a), scale=100))
        self.assertNotEqual(full['cases'], estimate(scene, seed=77, scale=100)['cases'])
        self.assertEqual(estimate(scene, scale=100, limit=4)['cases'], full['cases'][:4])
        self.assertEqual(estimate(scene, scale=100, limit=0)['totals']['capped'], 39)
        self.assertEqual(estimate(world(a), scale=100)['cases'],
                         [c for c in full['cases'] if c['site'] == 'a'])
        for c in full['cases']:
            self.assertEqual(c['floor'] == 0, c['zone'] == 'debris_edge')
            self.assertIn(c['pose'], ('guarded', 'seated', 'supine'))
            self.assertIn(c['pose_seed'], range(2**31))

    def test_no_forcing_or_invented_exposure(self):
        for event in ('earthquake', 'fire', 'tornado', 'hurricane'):
            scene = world(building(occupants=100), event=event)
            self.assertEqual(estimate(scene, scale=0)['count'], 0)
            scene['level'] = 0
            self.assertEqual(estimate(scene, scale=100, limit=8)['count'], 0)
            for b in (building(grade=0), building(occupants=0)):
                self.assertEqual(estimate(world(b, event=event), scale=100)['count'], 0)

    def test_earthquake_and_hidden_loss(self):
        scene = world(building('a', grade=1), building('b', grade=1, hazard={'response': .6}),
                      building('c'), building('d', damage_state='complete'),
                      building('e', collapse=True, occupants=30))
        report = estimate(scene, scale=100)
        for row, risk in zip(report['sites'], (.0005, .0028, .01101, .0601, .65)):
            self.assertAlmostEqual(row['base_rate'], risk)
        collapse = report['sites'][-1]
        self.assertTrue(0 < collapse['proposed'] < 30)
        self.assertEqual(collapse['excluded'], 30 - collapse['proposed'])
        ordinary = estimate(world(*scene['buildings'][:-1]), scale=100)['cases']
        self.assertEqual(ordinary, report['cases'][:len(ordinary)])
        for c in report['cases'][len(ordinary):]:
            self.assertEqual((c['site'], c['zone'], c['floor']), ('e', 'rubble_void', 0))
            self.assertIn(c['pose'], ('supine','supine_reach'))
            self.assertIn(c['case'], range(30))
            self.assertIn(c['pose_seed'], range(2**31))

    def test_void_slots_follow_the_occupied_frontage(self):
        from suburb_homes import plan as house_plan
        for kind, width, lot in [('School', 28., None), ('ranch', 16., {'seed': 1045})]:
            site = building('fallen', kind, collapse=True, width=width, occupants=500)
            if lot:
                site['lot'] = lot
                width = house_plan(kind, lot['seed'])[0]
            n = round(width/5)
            full = estimate(world(site), scale=100)
            self.assertEqual(full, estimate(world(site), scale=100))
            self.assertNotEqual(full['cases'], estimate(world(site), scale=100, seed=33)['cases'])
            # High occupancy exercises deduplication when many people draw one bay.
            self.assertEqual(sorted(c['frontage'] for c in full['cases']),
                             [(j+.5)/n for j in range(n)])
            self.assertEqual(full['totals']['excluded'], 500 - n)
            self.assertEqual(estimate(world(dict(site, occupants=0)))['cases'], [])
            self.assertEqual(estimate(world(site), scale=0)['cases'], [])
        single = building('one', collapse=True, occupants=1, depth=12.)
        counts = {estimate(world(single), seed=i, scale=100)['count'] for i in range(80)}
        self.assertEqual(counts, {0, 1})  # never force a visible survivor

    def test_void_candidates_share_cap_and_keep_site_identity(self):
        a = building('a', occupants=2)
        b = building('b', 'School', collapse=True, occupants=500)
        scene = world(a, b)
        full = estimate(scene, scale=100)
        self.assertEqual(full, estimate(world(b, a), scale=100))
        self.assertEqual(full['cases'][:2], estimate(world(a), scale=100)['cases'])
        self.assertEqual(full['cases'][2:], estimate(world(b), scale=100)['cases'])
        before = set()
        for limit in range(full['count'] + 1):
            report = estimate(scene, scale=100, limit=limit)
            kept = {(c['site'], c['case']) for c in report['cases']}
            self.assertTrue(before <= kept)
            self.assertEqual(len(kept), limit)
            self.assertEqual(report['totals']['capped'], full['count'] - limit)
            self.assertEqual(report['totals']['excluded'], full['totals']['excluded'])
            before = kept
        winners = {estimate(scene, scale=100, seed=i, limit=1)['cases'][0]['site']
                   for i in range(12)}
        self.assertEqual(winners, {'a', 'b'})

    def test_swept_slab_has_no_interior(self):
        scene = world(building(occupants=50), event='tornado')
        scene['sources'] = [dict(building='a', structure='slab')]
        report = estimate(scene, scale=100)
        self.assertTrue(0 < report['count'] < 50)
        self.assertEqual(report['totals']['excluded'], 50 - report['count'])
        self.assertTrue(all(c['zone'] == 'debris_edge' for c in report['cases']))

    def test_fire_injuries_are_per_incident(self):
        scene = world(building('a', occupants=1), building('b', 'school', occupants=900),
                      building('c', occupants=3, fire_damage={'burnout': True}), event='fire')
        report = estimate(scene, scale=100)
        a, b, c = report['sites']
        self.assertEqual((a['base_rate'], b['base_rate']), (.0455, .0169))
        self.assertEqual(a['injured'], 1)
        self.assertIn(b['injured'], (1, 2, 4))
        self.assertTrue(c['injured'] <= 3)
        self.assertFalse(any(c['site'] == 'c' and c['floor'] for c in report['cases']))

    def test_wet_curb_is_not_a_flooded_room(self):
        def site(uid, depth, levels):
            return building(uid, grade=0, occupants=30, rule={'levels': levels},
                            hazard=dict(frontage_depth_m=1., floor_depth_m=depth))
        scene = world(site('a', 0, 1), site('b', .9143, 1), site('c', .9144, 3), event='hurricane')
        report = estimate(scene, acute=1., scale=100)
        for row, risk in zip(report['sites'], (23/771, 28/243, (24/95 + 2*23/771)/3)):
            self.assertAlmostEqual(row['base_rate'], risk)
        self.assertGreater(report['sites'][1]['excluded'], 0)
        self.assertEqual({c['floor'] for c in report['cases'] if c['site'] == 'b'}, {0})
        self.assertEqual({c['floor'] for c in report['cases'] if c['site'] == 'c'}, {0, 2, 3})
        self.assertEqual(estimate(scene, acute=0)['count'], 0)

    def test_flooded_lobby_does_not_expose_the_whole_tower(self):
        tower = building(kind='Glass high-rise', occupants=564, grade=0,
                         hazard=dict(floor_depth_m=1.), rule=dict(levels=22))
        scene = world(tower, event='hurricane')
        report = estimate(scene)
        self.assertEqual(report['sites'][0]['state'], 'deep')
        self.assertAlmostEqual(report['sites'][0]['base_rate'], .2*23/771)
        self.assertEqual(report, estimate(json.loads(json.dumps(scene))))
        # At saturation, all dry upper floors should be reachable by the draw.
        cases = estimate(scene, acute=1., scale=100)['cases']
        self.assertEqual({c['floor'] for c in cases}, {0, *range(2, 23)})
        self.assertTrue(all(c['zone'] == ('upper_refuge' if c['floor'] else 'dry_exit')
                            for c in cases))

    def test_flood_height_matches_the_asset_floors(self):
        # Use pad depth to exercise the sill adjustment on legacy plans.
        for kind, sill, pitch in [('Brick walk-up', .003, 3.6), ('colonial', .33, 2.99),
                                  ('apartments', .443, 3.10), ('school', .114, 3.75)]:
            with self.subTest(kind=kind):
                rule = dict(levels=2)
                site = building(kind=kind, grade=0, rule=rule, occupants=60)
                if kind != 'Brick walk-up':
                    site['lot'] = dict(seed=1)
                if kind == 'school':
                    rule['height'] = pitch
                scene = world(site, event='hurricane')
                for above, upper_rate in ((0., 23/771), (.91439, 28/243), (.9144, 24/95)):
                    site['hazard']['frontage_depth_m'] = sill + pitch + above
                    report = estimate(scene, acute=1., scale=100)
                    row = report['sites'][0]
                    self.assertAlmostEqual(row['base_rate'], (24/95 + upper_rate)/2)
                    floors = {c['floor'] for c in report['cases']}
                    self.assertEqual(floors, {0} if above else {0, 2})
                    self.assertEqual(row['excluded'] > 0, above > 0)

    def test_mixed_flood_exposure_tracks_use_and_caps_each_floor(self):
        shop = building(kind='Bakery and flats', rule=dict(levels=2), occupants=180,
                        hazard=dict(floor_depth_m=1.))
        for period, (ground, upstairs) in [('day', (167, 461)), ('night', (8333, 323))]:
            report = estimate(world(shop, event='hurricane'), period=period, acute=1., scale=5)
            # Occupant loads are inverse to square feet per person.
            wet = upstairs / (ground + upstairs)
            expected = wet*24/95 + (1-wet)*23/771
            self.assertAlmostEqual(report['sites'][0]['base_rate'], expected)
            probability = wet + (1-wet)*5*23/771
            rng = stream(23, 'a', 'injury')
            self.assertEqual(report['totals']['injured'],
                             sum(rng.random() < probability for _ in range(180)))

    def test_invalid_controls_and_stream(self):
        for options in (dict(scale=-1), dict(scale=float('nan')), dict(acute=1.01),
                        dict(period='early'), dict(limit=-1), dict(limit=1.5)):
            with self.assertRaises(ValueError):
                estimate(world(), **options)
        with self.assertRaises(ValueError):
            estimate(world(building(), building()))
        self.assertEqual(stream(42, 'a', 'pose').random(), stream(42, 'a', 'pose').random())
        self.assertNotEqual(stream(42, 'a', 'pose').random(), stream(42, 'a', 'floor').random())


if __name__ == '__main__':
    unittest.main()

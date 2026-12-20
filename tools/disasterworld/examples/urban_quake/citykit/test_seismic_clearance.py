"""Regression tests for earthquake runout against urban party walls."""
from math import pi
import json
import unittest

import impact
import seismic
import urban_collapse
import world_plan


class Clearance(unittest.TestCase):
    def pair(self):
        a = dict(id='a', block='u', slot=0, width=26, origin=[0,0,0], yaw=pi/2,
                 collapse=True, asset_grade=2)
        b = dict(id='b', block='u', slot=1, width=26, origin=[0,30,0], yaw=pi/2)
        fan = dict(impact.source('s', -3, 13, pi/2, 1, 6, 9, 'concrete'),
                   building='a', face=1, mesh_reach=5.)
        away = dict(fan, key='away', y=-13, angle=-pi/2, face=-1)
        return dict(seed=41, buildings=[a,b], sources=[fan,away])

    def test_contact_survives_confinement_and_reload(self):
        d = self.pair()
        seismic.side_contacts(d)
        seismic.confine_runout(d)
        a, b = d['buildings']
        hit, away = d['sources']
        self.assertEqual([(h['wall'], h['bay']) for h in b['wall_impacts']], [(-1,2)])
        self.assertEqual(hit['blocked_by'], b['id'])
        self.assertEqual(hit['unblocked_reach'], 6)
        self.assertEqual(hit['reach'], 4)
        self.assertEqual(hit['mesh_reach'], 4)
        self.assertEqual(a['side_stop']['gap'], 4)
        self.assertEqual(away, self.pair()['sources'][1])
        self.assertIsNone(impact.resolve([hit], -3, 18, 0., 1., 1., 'bench'))
        loaded = json.loads(json.dumps(d))
        seismic.side_contacts(loaded)
        seismic.confine_runout(loaded)
        self.assertEqual(d, loaded)

    def test_only_loose_fragments_reach_the_wall(self):
        d = self.pair()
        b = d['buildings'][0]
        b.pop('collapse')
        hit = d['sources'][0]
        hit['mesh_reach'] = 2.6
        seismic.side_contacts(d)
        seismic.confine_runout(d)
        self.assertNotIn('side_stop', b)
        self.assertEqual(hit['reach'], 4)
        self.assertEqual(hit['mesh_reach'], 2.6)
        self.assertEqual(hit['blocked_by'], 'b')

    def test_unobstructed_pair(self):
        for collapsed in (False, True):
            d = self.pair()
            if collapsed:
                d['buildings'][1]['collapse'] = True
            else:
                d['buildings'].pop()
            seismic.confine_runout(d)
            self.assertNotIn('side_stop', d['buildings'][0])
            self.assertEqual(d['sources'], self.pair()['sources'])

    def test_authoring_and_saved_plan_match(self):
        if not (world_plan.DEFAULT/'city'/'urban-sources.json').exists():
            self.skipTest('Urban source index unavailable')
        d = world_plan.create('urban', 320, 320, 'earthquake', 3, 23, 1, collapse_rate=.55)
        confined = [b for b in d['buildings'] if b.get('side_stop') and b.get('collapse')]
        self.assertTrue(confined)
        for b in confined:
            fans = [dict(impact.transform(s, *b['origin'][:2], b['yaw'], b['id']+'/'),
                         building=b['id']) for s in urban_collapse.sources(b)]
            self.assertEqual(fans, [s for s in d['sources'] if s['building'] == b['id']])

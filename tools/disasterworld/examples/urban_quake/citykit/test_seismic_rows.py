"""Shared loss tables for standing apartment, terrace and business frontages."""
import json
from math import pi
import unittest
from unittest.mock import patch

import impact
import seismic_rows
import suburb_plan
from survivors import breach
import world_plan


def fixture(kind='school', design=6, yaw=0., grade=2):
    width,depth,setback = suburb_plan.SIZES[kind]
    d = dict(seed=23,locality='suburban',disaster='earthquake',level=3,buildings=[],sources=[])
    lot = dict(kind=kind,seed=design,x=34.,y=-66.,angle=yaw,w=width,d=depth,
               setback=setback,id='lot-X',road=-1)
    h = dict(grade=grade,shaking=.94,response=.99,direction=yaw,intensity=.94)
    with patch.object(world_plan,'exposure',return_value=h):
        world_plan.parcel(d,lot)
    return d


class RowFailures(unittest.TestCase):
    def test_only_affected_standing_earthquake_sites(self):
        for field,value in [('level',0),('disaster','hurricane'),('locality','urban'),
                            ('asset_grade',0),('collapse',True)]:
            d = fixture()
            target = d if field in d else d['buildings'][0]
            target[field] = value
            saved = json.dumps(d)
            seismic_rows.prepare(d)
            self.assertEqual(json.dumps(d),saved)

    def test_lost_rooms_and_sources_survive_replay(self):
        for kind,design in [('apartments',5),('terrace',1),('school',6),('clinic',2),
                            ('market',3),('diner',7),('workshop',1000)]:
            with self.subTest(kind=kind):
                d = fixture(kind,design)
                b = d['buildings'][0]
                previous = b['rule']
                d['seed'] = next(seed for seed in range(100) if any(
                    r['severity']=='major' for r in seismic_rows._select(b,seed,3)))
                primary = [s for s in d['sources'] if s['grade']==2]
                seismic_rows.prepare(d)
                self.assertTrue(b['seismic_rows'])
                if not b.get('seismic_base_grade'):
                    for s in primary:
                        self.assertIn(s,d['sources'])
                rule = b['rule']
                self.assertEqual(rule['focus'],previous['focus'])
                attached = kind in seismic_rows.ATTACHED
                if attached:
                    self.assertEqual(rule['origin_floor'],previous['origin_floor'])
                columns = previous['loss'] if attached else list(zip(*previous['loss']))
                new = [r for r in b['seismic_regions'] if r['severity']=='major']
                for col,floor in seismic_rows._panels(new):
                    self.assertEqual(columns[col][floor],0)
                    self.assertTrue(all(abs(i-col)+abs(j-floor)>1 for i,c in enumerate(columns)
                                        for j,value in enumerate(c) if value==2))
                    if attached:
                        self.assertIn(col+1,breach.units(b,floor+1))
                        bay, = breach.bays(dict(b,_unit=col+1),floor+1)
                    else:
                        self.assertNotIn(col,(0,len(columns)-1))
                        self.assertGreater(abs(col-len(columns)//2),1)
                        x = 2+(col-len(columns)//2)*rule['span']
                        bay, = [q for q in breach.bays(b,floor+1) if abs(q.x-x)<.001]
                        self.assertEqual(bay.cut,rule['floor_cut'][col] if floor else 0.)
                        if floor+1==rule['levels']:
                            self.assertGreater(rule['roof_cut'][col],0.)
                    # At yaw zero the source must line up with this room.
                    source, = [s for s in d['sources'] if s['grade']==2 and
                               abs(s['x']-b['origin'][0]-bay.x)<.001]
                    self.assertAlmostEqual(source['y'],b['origin'][1]+bay.y)
                    self.assertGreater(source['height'],bay.z)
                copied = json.loads(json.dumps(d))
                seismic_rows.prepare(copied)
                self.assertEqual(d,copied)
                recipe = seismic_rows._recipe(copied['buildings'][0])
                self.assertEqual(d['sources'],[impact.transform(s,34.,-66.,0.,'lot-X/')
                                                for s in recipe.pop('sources')])
                self.assertEqual(rule,recipe)

    def test_rotation_carries_fallout_with_the_frontage(self):
        d = fixture()
        turned = fixture(yaw=pi/2)
        for plan in (d,turned):
            seismic_rows.prepare(plan)
        self.assertEqual(d['buildings'][0]['seismic_rows'],turned['buildings'][0]['seismic_rows'])
        for src,dst in zip(d['sources'],turned['sources']):
            self.assertEqual(src['key'],dst['key'])
            self.assertAlmostEqual(dst['x']-34.,-(src['y']+66.))
            self.assertAlmostEqual(dst['y']+66.,src['x']-34.)
            self.assertAlmostEqual(dst['angle'],src['angle']+pi/2)

    def test_more_exposure_can_add_losses_without_moving_primary(self):
        b = fixture()['buildings'][0]
        weak = dict(b,hazard=dict(b['hazard'],shaking=.53,response=.68))
        low = [seismic_rows._select(weak,i,2) for i in range(80)]
        mid = [seismic_rows._select(b,i,2) for i in range(80)]
        high = [seismic_rows._select(b,i,3) for i in range(80)]
        self.assertLess(sum(map(len,low)),sum(map(len,mid)))
        self.assertLess(sum(map(len,mid)),sum(map(len,high)))
        self.assertGreater(max(map(len,high)),3)
        self.assertTrue(any(len({r['severity'] for r in hits})==3 for hits in high))
        self.assertGreater(len({hits[0]['column'] for hits in high if hits}),2)
        for a,m,h in zip(low,mid,high):
            self.assertLessEqual(len(a),len(m))
            self.assertLessEqual(len(m),len(h))
            self.assertEqual([r['column'] for r in m],[r['column'] for r in h[:len(m)]])

    def test_severity_controls_sources_and_apertures(self):
        for kind,design in [('apartments',5),('school',6)]:
            template=fixture(kind,design,grade=1)
            b=template['buildings'][0]
            rows=seismic_rows._select
            severities={r['severity'] for seed in range(100) for r in rows(b,seed,3)}
            self.assertEqual(severities,{'minor','moderate'})
            for severity in severities:
                d=json.loads(json.dumps(template))
                site=d['buildings'][0]
                with patch('seismic_regions.draw',return_value=[severity]):
                    seismic_rows.prepare(d)
                col,floor=site['seismic_rows'][0]
                rule=site['rule']
                self.assertEqual(breach.bays(site,floor+1),())
                if severity=='minor':
                    self.assertEqual(rule['surface_cracks'],[[col,floor]])
                    self.assertEqual(rule['loss'],b['rule']['loss'])
                    self.assertEqual(d['sources'],template['sources'])
                else:
                    loss=rule['loss'] if kind=='apartments' else list(zip(*rule['loss']))
                    self.assertEqual(loss[col][floor],1)
                    self.assertTrue(all(s['grade']==1 for s in d['sources']))

    def test_disconnected_storeys_and_consistent_grade(self):
        b=fixture('apartments',5)['buildings'][0]
        tall=fixture('school',6)['buildings'][0]
        x=2*(tall['width']+tall['depth'])*tall['height']
        with patch('seismic_regions.draw',return_value=[]) as draw:
            seismic_rows._select(tall,1,3)
            self.assertEqual(draw.call_args.args[3],x)
        stacked=False
        for seed in range(80):
            groups=seismic_rows._select(b,seed,3)
            self.assertEqual(groups,seismic_rows._select(b,seed,3))
            for i,g in enumerate(groups):
                for other in groups[i+1:]:
                    for a,h in seismic_rows._panels([g]):
                        for c,z in seismic_rows._panels([other]):
                            self.assertGreater(abs(a-c)+abs(h-z),1)
                            stacked |= a==c
        self.assertTrue(stacked)

    def test_lighter_primary_preserves_only_actual_new_openings(self):
        for kind,design in [('apartments',5),('school',6)]:
            d=fixture(kind,design)
            b=d['buildings'][0]
            d['seed']=0
            with patch('seismic_regions.local_base',return_value=True):
                seismic_rows.prepare(d)
            self.assertEqual(b['asset_grade'],2)
            self.assertEqual(b['seismic_base_grade'],1)
            rule=b['rule']
            columns=rule['loss'] if kind=='apartments' else list(zip(*rule['loss']))
            self.assertLess(max(columns[rule['focus']]),2)
            lost={(i,j) for i,col in enumerate(columns) for j,g in enumerate(col) if g==2}
            expected={tuple(p) for p in seismic_rows._panels(
                a for a in b['seismic_regions'] if a['severity']=='major')}
            self.assertEqual(lost,expected)
            self.assertGreater(len(lost),0)
            self.assertEqual(len({i for i,_ in lost}),sum(s['grade']==2 for s in d['sources']))
            for i,j in lost:
                self.assertTrue(breach.bays(b,j+1))
            if kind=='school':
                self.assertEqual(set(rule['failed_roof_bays']),{i for i,j in lost if j==1})

    def test_legacy_rows_still_open_only_the_recorded_bay(self):
        b=fixture()['buildings'][0]
        b['seismic_rows']=[[12,1]]
        recipe=seismic_rows._recipe(b)
        self.assertEqual(recipe['loss'][1][12],2)
        self.assertNotIn('surface_cracks',recipe)


if __name__=='__main__':
    unittest.main()

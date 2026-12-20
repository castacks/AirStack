"""Pure Python regression checks for the earthquake location bank."""
from collections import Counter
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from survivors import bank,budget


def item(x, z=0., pose='prone', floor=0, site='A', zone='collapse_edge', visibility='direct'):
    return dict(site=site,floor=floor,position=(x,0,z),pose=pose,zone=zone,
                visibility=visibility,embedded=zone=='rubble_embedded',exposure_class='partial')


def fixture():
    pool=bank.Locations()
    sites={'A':dict(mass=2.,load=[4.],occupants=2),'B':dict(mass=1.,load=[5.],occupants=1)}
    for i in range(12):
        pool.add(item(i*3.,site='A' if i<8 else 'B'))
    pool.add(item(.2,pose='curled',zone='rubble_embedded'))
    rows=bank.prepare(pool.groups,sites)
    for i,r in enumerate(rows):
        r.update(candidate=i,conflicts=[])
    rows[0]['conflicts']=[2]
    rows[2]['conflicts']=[0]
    return dict(schema=bank.SCHEMA,world_key='abc',sites=sites,rows=rows,target=3,multiplier=10)


class BankTests(unittest.TestCase):
    def test_open_deck(self):
        self.assertFalse(bank.sheltered_surface(dict(zone='rubble_surface',visible_fraction=1.)))
        self.assertTrue(bank.sheltered_surface(dict(zone='rubble_surface',visible_fraction=.8)))
        self.assertTrue(bank.sheltered_surface(dict(zone='collapse_edge',visible_fraction=1.)))

    def test_replay_saved_cast(self):
        import world
        scene=dict(schema='disasterworld.scene/1',seed=23)
        data=dict(fixture(),base='fixed.blend',sampling_key=bank.fingerprint(scene))
        scene['population']=dict(model='disasterworld.quake-search/1',bank='fixed.bank.json',
                                 world_key='abc',seed=41,limit=2,glass=False,embedded=False)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'saved.json'
            path.write_text(json.dumps(scene))
            path.with_name('fixed.bank.json').write_text(json.dumps(data))
            cmd=['world.py','--from-plan',str(path),'--plan-only']
            for seed,override in [(41,[]),(0,['--survivor-seed','0'])]:
                with patch('sys.argv',cmd+override):
                    world.main()
                out=path.with_name(f'fixed-cast{seed}-n2-opaque-strict.draw.json')
                draw=json.loads(out.read_text())
                self.assertEqual(draw['seed'],seed)
                expected=bank.draw(data,seed,2,glass=False,embedded=False)
                self.assertEqual(draw['survivors'],json.loads(json.dumps(expected)))

    def test_unique_space(self):
        locs=bank.Locations()
        locs.add(item(-.1))
        locs.add(item(.3,pose='curled',zone='rubble_embedded'))
        locs.add(item(.3,pose='curled',zone='rubble_embedded'))
        locs.add(item(.3,z=3.6,floor=2))
        self.assertEqual([len(g) for g in locs.groups],[2,1])

    def test_seed_and_budget(self):
        d=fixture()
        fingerprint=bank.fingerprint(d)
        draws=[]
        for seed in range(100):
            selected=bank.draw(d,seed)
            self.assertEqual(selected,bank.draw(d,seed))
            self.assertEqual(len({s['location'] for s in selected}),3)
            self.assertEqual(Counter(s['site'] for s in selected),dict(A=2,B=1))
            self.assertTrue(all(s['injured'] and s['alive'] for s in selected))
            self.assertFalse({0,2}<={s['candidate'] for s in selected})
            draws.append(tuple(s['candidate'] for s in selected))
        self.assertGreater(len(set(draws)),60)
        self.assertEqual(fingerprint,bank.fingerprint(d))
        self.assertEqual(len(bank.draw(d,0,99)),3)
        self.assertEqual(bank.draw(d,0,0),[])
        self.assertEqual(bank.audit(d)['locations'],12)

    def test_options(self):
        d=fixture()
        for r in d['rows']:
            if r['site']=='B':
                r['visibility']='through_glass'
        for i in range(40):
            rows=bank.draw(d,i,glass=False,embedded=False)
            self.assertEqual(len(rows),2)
            self.assertTrue(all(not r['embedded'] and r['site']=='A' for r in rows))

    def test_locality_loads(self):
        from survivors import workload
        site=dict(id='A',kind='office',grade=1,occupants=500,width=40,depth=20)
        scene=dict(width=1000,depth=1000,disaster='earthquake',seed=23,buildings=[site])
        for locality,counts in [('urban',(110,219,438)),('suburban',(50,100,200))]:
            for level,n in enumerate(counts,1):
                d=dict(scene,level=level,locality=locality)
                self.assertEqual(budget.targets(d,workload.exposure(d)),n)
                self.assertEqual(budget.targets(d,workload.exposure(d,scale=0)),0)
                small=dict(d,buildings=[dict(site,occupants=2)])
                self.assertEqual(budget.targets(small,workload.exposure(small)),2)

    def test_medical_estimates_rejected(self):
        old=dict(sites=[dict(site='A',state='collapse',base_rate=.65,occupants=300,denominator='person')],scale=1.)
        with self.assertRaisesRegex(ValueError,'search workload'):
            budget.targets({},old)


if __name__=='__main__':
    unittest.main()

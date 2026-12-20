"""House racking tests run in Python and Blender, including facade ray checks."""
from math import cos, hypot, pi, sin
from pathlib import Path
from random import Random
import sys
import unittest

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
from residential_failure import detached_failure
import seismic_homes as seismic
import suburb_fences
import suburb_homes as homes
import suburb_plan

try:
    import bpy
except ImportError:
    bpy=None


def _site(kind='estate',seed=1145,grade=2):
    w,d,setback=suburb_plan.SIZES[kind]
    return dict(kind=kind,id='house7',asset_grade=grade,
                lot=dict(seed=seed,w=w,d=d,setback=setback),
                rule=detached_failure(kind,seed,grade,setback),
                origin=(20.,15.,2.),yaw=pi/2,
                hazard=dict(direction=pi/2,shaking=.94,response=.97))


class HousePlans(unittest.TestCase):
    def test_replay_and_demand(self):
        site=_site()
        def sample(level):
            return [seismic._choose(site,i,level) for i in range(120)]
        severe=sample(3)
        self.assertEqual(severe,sample(3))
        self.assertGreater(max(map(len,severe)),2)
        self.assertIn(0,map(len,severe))
        self.assertTrue(any(len({b['severity'] for b in group})==3 for group in severe))
        self.assertLess(sum(map(len,sample(1))),sum(map(len,sample(2))))
        self.assertLess(sum(map(len,sample(2))),sum(map(len,severe)))
        small=_site('cottage')
        self.assertLess(sum(len(seismic._choose(small,i,3)) for i in range(120)),
                        sum(map(len,severe)))
        site['hazard']['direction']=0.
        self.assertNotEqual(severe,sample(3))
        site['hazard'].update(shaking=.62,response=.67)
        self.assertLess(sum(map(len,sample(3))),sum(map(len,severe)))

    def test_actual_window_bays_and_separation(self):
        for kind in homes.ENVELOPE:
            for seed in range(1000,1060):
                site=_site(kind,seed)
                w,d,levels,wing,c,_,_,side=homes.plan(kind,seed)
                lot=site['lot']
                bays=seismic._choose(site,seed,3)
                for i,b in enumerate(bays):
                    for a in bays[:i]:
                        self.assertGreaterEqual(hypot(a['x']-b['x'],a['y']-b['y']),
                                                (a['width']+b['width'])/2+.84)
                    self.assertIn(b['floor'],range(1,levels+1))
                    wall,u,v,yaw,span,windows=next(p for p in homes.returns(
                        w,d,b['floor']-1,wing,side) if p[0]==b['wall'])
                    t,width,event=windows[b['index']]
                    self.assertEqual(event,'window')
                    if b['severity']=='minor':self.assertEqual(b['width'],width)
                    else:self.assertGreater(b['width'],width)
                    self.assertLess(abs(t)+b['width']/2,span/2)
                    self.assertAlmostEqual(b['x'],c+u+t*cos(yaw))
                    self.assertAlmostEqual(b['y'],lot['setback']+v+t*sin(yaw))
                    self.assertGreaterEqual(hypot(b['x']-site['rule']['breach'],
                                                  b['y']-lot['setback']),5.25)
                    if wall and b['floor']==1:
                        gate=suburb_fences._front(d,lot['setback'])
                        self.assertGreater(abs(b['y']-gate),b['width']/2+.19)
                    self.assertLess(abs(b['x']+b['nx']*b['reach']),lot['w']/2)
                    self.assertLess(b['y']+b['ny']*b['reach'],lot['d'])

    def test_local_grade_never_opens_a_wall(self):
        for level in (1,2,3):
            observed=set()
            for seed in range(60):
                site=_site(grade=1)
                plan=dict(locality='suburban',level=level,seed=seed,disaster='earthquake',
                          sources=[],buildings=[site])
                seismic.prepare(plan)
                self.assertFalse(site.get('seismic_openings'))
                observed.update(b['severity'] for b in site.get('seismic_bays',[]))
                self.assertTrue(all(s['grade']==1 for s in plan['sources']))
            self.assertEqual(observed,{'minor','moderate'})

    def test_move_major_loss_off_the_street(self):
        for seed in range(120):
            site=_site(seed=1147)
            # The unmodified major design includes both porch and garage
            # losses. Replacing the street front must remove both sources.
            sources=[dict(src,key=site['id']+'/'+src['key']) for src in site['rule'].pop('sources')]
            self.assertEqual(len(sources),3)
            plan=dict(locality='suburban',level=3,seed=seed,disaster='earthquake',
                      sources=sources,buildings=[site])
            seismic.prepare(plan)
            if site.get('seismic_base_grade')==1:break
        else:self.fail('Expected a major side or rear loss with light street damage')
        self.assertEqual(site['asset_grade'],2)
        self.assertTrue(site['seismic_openings'])
        self.assertFalse(site['rule']['garage'] or site['rule']['porch'] or site['rule']['upper'])
        front,=[src for src in plan['sources'] if '/return-' not in src['key']]
        self.assertEqual((front['key'],front['grade'],front['material']),('house7/wall',1,'glass'))
        self.assertAlmostEqual(front['y'],15+site['rule']['breach'])
        self.assertTrue(any(s['grade']==2 for s in plan['sources']))

    def test_plan_filters_and_world_sources(self):
        site=_site()
        seed=next(i for i in range(120) if len({b['severity'] for b in seismic._choose(site,i,3)})==3)
        plan=dict(locality='suburban',level=3,seed=seed,disaster='earthquake',
                  sources=[],buildings=[site,dict(site,collapse=True),dict(site,asset_grade=0)])
        for setting in [dict(locality='urban'),dict(disaster='fire'),dict(level=0)]:
            seismic.prepare(dict(plan,**setting))
            self.assertFalse(plan['sources'])
        seismic.prepare(plan)
        seismic.prepare(plan)
        bays=site['seismic_bays']
        self.assertEqual(len(site['seismic_regions']),len(bays))
        self.assertEqual([p['group'] for p in site['seismic_openings']],
                         [p['group'] for p in bays if p['severity']=='major'])
        sources=[b for b in bays if b['severity']!='minor']
        fans=[src for src in plan['sources'] if '/return-' in src['key']]
        self.assertEqual(len(fans),len(sources))
        for b,src in zip(sources,fans):
            self.assertAlmostEqual(src['x'],20-b['y'])
            self.assertAlmostEqual(src['y'],15+b['x'])
            self.assertAlmostEqual(cos(src['angle']),-b['ny'])
            self.assertAlmostEqual(sin(src['angle']),b['nx'])
            self.assertEqual(src['width'],b['width'])
            self.assertEqual(src['grade'],2 if b['severity']=='major' else 1)


@unittest.skipIf(bpy is None,'Requires Blender mesh API')
class FacadeMesh(unittest.TestCase):
    def test_opening_and_independent_random_streams(self):
        import geo
        from mathutils.bvhtree import BVHTree
        def draw(seed,grade,severity):
            rng,shock=Random(35),Random(seed)
            geo.cache.clear()
            widths={'minor':1.66,'moderate':2.11,'major':2.75}
            failures={1:dict(seed=seed,width=widths[severity],severity=severity)} if severity else None
            homes.facade(8.,[(-2.,1.28,'window'),(2.,1.66,'window')],
                         'brick2','trim','accent',rng,shock,grade,failures=failures)
            vs,fs,_,_=geo.cache[(geo.tag,False)]
            mesh=BVHTree.FromPolygons(vs,fs)
            def touches(x,z):
                return mesh.ray_cast((x,-.4,z),(0,1,0),.8)[0] is not None
            self.assertTrue(touches(-2.,.31))
            self.assertEqual(touches(2.,.31),severity!='major')
            # A moderate loss leaves the sill in place but loses the
            # original mullions and glass without qualifying as a breach.
            if severity=='moderate':
                self.assertFalse(touches(2.,1.55))
                self.assertTrue(touches(2.,2.63))
            if severity=='minor':
                self.assertTrue(touches(2.,1.55))
                panes=geo.cache[(geo.tag,True)]
                self.assertTrue(any(len(face)==3 and panes[0][face[0]][0]>0 for face in panes[1]))
            return rng.getstate(),shock.getstate()
        self.addCleanup(geo.cache.clear)
        for seed in range(12):
            for grade in (1,2):
                baseline=draw(seed,grade,None)
                for severity in (['minor','moderate','major'] if grade==2 else ['minor','moderate']):
                    self.assertEqual(draw(seed,grade,severity),baseline)


if __name__=='__main__':
    unittest.main(argv=[__file__])

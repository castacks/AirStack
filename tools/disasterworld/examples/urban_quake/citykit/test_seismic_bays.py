"""Seeded upper and side wall failures. Mesh tests also run inside Blender."""
from math import cos, pi, sin
from dataclasses import replace
from pathlib import Path
import sys
import unittest

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import plan
import seismic_bays as damage
import seismic_regions
from survivors import breach

try:
    import bpy
except ImportError:
    bpy=None


class Infill(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.school=next(m for m in plan.designs() if m.code=='B1018')

    def setUp(self):
        self.site=dict(id='U0001-0000/1',asset='B1018 School major',asset_grade=2,
                       yaw=.14,origin=(1.,2.,0.),rule=dict(style='school'),
                       hazard=dict(shaking=.84,response=.84,direction=.72))

    def choose(self,seed,level=3):
        return damage.select(self.site,self.school,seed,level)

    def test_seed_level_and_local_shaking(self):
        draws=[self.choose(i) for i in range(100)]
        self.assertEqual(draws,[self.choose(i) for i in range(100)])
        counts={len({p['group'] for p in v}) for v in draws}
        self.assertLessEqual(min(counts),1)
        self.assertGreater(max(counts),2)
        self.assertTrue(any(len({p['severity'] for p in v})==3 for v in draws))
        for run in draws:
            for p in run:
                self.assertIn(p['floor'],range(1,self.school.levels+1))
                for q in run:
                    if p['group']!=q['group']:
                        self.assertTrue(damage.separated(p,q))
        self.site['yaw']+=pi/2
        self.site['hazard']['direction']+=pi/2
        self.assertEqual(draws,[self.choose(i) for i in range(100)])
        strong=sum(map(len,draws))
        self.assertLess(sum(len(self.choose(i,1)) for i in range(100)),strong)
        self.site['hazard'].update(shaking=.5,response=.5)
        self.assertLess(sum(len(self.choose(i)) for i in range(100)),strong)

    def test_vertical_spacing_and_adaptive_size(self):
        small=replace(self.school,levels=1,first=0)
        tall=replace(self.school,levels=18,first=0)
        def counts(design):
            return [len({p['group'] for p in damage.select(self.site,design,i,3)}) for i in range(50)]
        self.assertGreater(min(counts(tall)),0)
        self.assertGreater(sum(counts(tall)),3*sum(counts(small)))
        self.assertGreater(max(counts(tall)),6)
        p=next(damage._bays(tall))
        self.assertFalse(damage.separated(p,dict(p,floor=2)))
        self.assertTrue(damage.separated(p,dict(p,floor=3)))

    def test_intact_and_collapsed_skip_sampling_and_local_walls_stay_closed(self):
        self.site.update(asset_grade=1)
        self.assertEqual({p['severity'] for i in range(80) for p in self.choose(i)},
                         {'minor','moderate'})
        for grade,collapse in ((0,False),(2,True)):
            self.site.update(asset_grade=grade,collapse=collapse)
            self.assertFalse(any(self.choose(i) for i in range(12)))

    def test_rotated_sources_identify_actual_openings_once(self):
        seed=next(i for i in range(100) if len(self.choose(i))>=3)
        d=dict(buildings=[self.site],sources=[],level=3,seed=seed,disaster='fire',locality='urban')
        damage.prepare(d,[self.school])
        self.assertFalse(d['sources'])
        d['disaster']='earthquake'
        for _ in range(2):
            damage.prepare(d,[self.school])
        panels=[p for p in self.choose(seed) if p['severity']!='minor']
        self.assertEqual(sum(len(s['floors']) for s in d['sources']),len(panels))
        self.assertEqual(len(set(s['key'] for s in d['sources'])),len(d['sources']))
        c,s=cos(self.site['yaw']),sin(self.site['yaw'])
        for p in panels:
            fan,=[f for f in d['sources'] if (f['face'],f['band'],f['severity'])==
                  (p['nx'],p['bay'],p['severity'])]
            if p['severity']=='moderate':
                self.assertEqual((fan['grade'],fan['material']),(1,'glass'))
            self.assertIn(p['floor'],fan['floors'])
            self.assertAlmostEqual(fan['x'],1+c*p['x']-s*p['y'])
            self.assertAlmostEqual(fan['y'],2+s*p['x']+c*p['y'])
            self.assertAlmostEqual(cos(fan['angle']),c*p['nx']-s*p['ny'])
            self.assertAlmostEqual(sin(fan['angle']),s*p['nx']+c*p['ny'])

    def test_lighter_front_replaces_old_source_and_breach(self):
        self.site.update(kind='School',rule=dict(style='school',levels=self.school.levels))
        seed=next(i for i in range(80) if seismic_regions.local_base(
            dict(self.site,seismic_regions=self.choose(i)),i))
        old=dict(building=self.site['id'],key='removed')
        d=dict(seed=seed,buildings=[self.site],sources=[old],level=3,locality='urban',disaster='earthquake')
        damage.prepare(d,[self.school],{self.school.code+'/local':[(0.,-7.,-pi/2,1.,.1,0,0)]})
        self.assertNotIn(old,d['sources'])
        local,=[s for s in d['sources'] if not s.get('secondary_bay')]
        self.assertEqual(local['grade'],1)
        self.assertEqual(self.site['seismic_base_asset'],'B1018 School local')
        self.assertEqual(self.site['asset_grade'],2)
        bays=[p for floor in range(1,4) for p in breach.bays(self.site,floor)]
        self.assertEqual(len(bays),len(self.site['seismic_openings']))
        self.assertTrue(all(p.opening for p in bays))
        self.assertEqual(seismic_regions.metrics(self.site)['quake_secondary_bays'],len(bays))

    def test_count_bounds_and_severity_are_monotone_for_fixed_load(self):
        rank={'minor':0,'moderate':1,'major':2}
        for seed in range(100):
            previous=[]
            for level in range(4):
                low,high=seismic_regions.limits(self.site,level,3800.,20)
                choices=seismic_regions.draw(self.site,seed,level,3800.,20)
                self.assertLessEqual(low,len(choices))
                self.assertLessEqual(len(choices),high)
                self.assertGreaterEqual(len(choices),len(previous))
                self.assertTrue(all(rank[a]<=rank[b] for a,b in zip(previous,choices)))
                previous=choices
            self.assertLessEqual(len(seismic_regions.draw(self.site,seed,3,50000.,2)),2)

    @unittest.skipIf(bpy is None,'Requires Blender mesh API')
    def test_wall_and_glass_removed_only_in_selected_bay(self):
        import fronts,geo,landscape,seismic_envelope
        geo.init()
        fronts.init()
        sides=landscape.template(('infill test',),fronts.skin,24,'brick0','school',False,0)
        base=bpy.data.collections.new('Test school')
        ob=bpy.data.objects.new('L02 sides',None)
        ob.instance_type='COLLECTION'
        ob.instance_collection=sides
        ob.location.z=3.6
        base.objects.link(ob)
        self.site.update(width=24,seismic_openings=[dict(x=12.,y=3.,nx=1,ny=0,width=4.,floor=2)])
        variant=seismic_envelope.variant(base,self.site,23)
        changed=variant.objects[0].instance_collection
        from mathutils.bvhtree import BVHTree
        trees={o:BVHTree.FromPolygons([v.co for v in o.data.vertices],
                                      [p.vertices for p in o.data.polygons])
               for part in (sides,changed) for o in part.objects if o.type=='MESH'}
        def blocked(part,y,z):
            return any(trees[o].ray_cast((12.5,y+.39,z),(-1.,0.,0.),1.)[0] is not None
                       for o in part.objects if o.type=='MESH')
        for z in (.45,1.43,3.07):
            self.assertTrue(blocked(sides,3,z))
            self.assertFalse(blocked(changed,3,z))
            self.assertTrue(blocked(changed,-1,z))
        self.assertGreater(sum(len(p.vertices)==7 and .965<p.normal.z<.992
                               for o in changed.objects for p in o.data.polygons),2)
        self.assertEqual(base.objects[0].instance_collection,sides)


if __name__=='__main__':
    unittest.main(argv=[__file__])

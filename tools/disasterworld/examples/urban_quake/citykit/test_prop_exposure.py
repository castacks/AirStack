"""Run without Blender. No asset downloads, camera setup or baked sites."""
import unittest
from math import pi
from unittest.mock import patch

from impact import source, resolve
from prop_exposure import Exposure, pool_style, structural_grade


def plan(event,level=3,**kwargs):
    return dict(disaster=event,seed=23,width=1000,depth=1000,level=level,**kwargs)


class FixtureExposure(unittest.TestCase):
    def test_local_wind_order_and_track(self):
        sample=Exposure(plan('tornado'))
        pts=[(a,b) for a in range(-450,451,50) for b in range(-450,451,50)]
        def get(p):
            return sample.sample('shed',*p,0.,0.,1.78,1.46,3.)
        states=[get(p) for p in pts]
        self.assertEqual(states,[get(p) for p in reversed(pts)][::-1])
        self.assertEqual({0,1,2,3},{x['grade'] for x in states})
        for p in pts[::15]:
            grades=[Exposure(plan('tornado',n)).sample('shed',*p,0.,0.,1.78,1.46,3.)['grade']
                    for n in range(4)]
            self.assertEqual(grades,sorted(grades))

    def test_ember_gap_and_hot_edge(self):
        # One side of an otherwise cool yard touches the burned fence.
        heat=lambda x,y,z:(.86,'fence',pi) if x>1.68 else None
        ex=Exposure(plan('fire'),heat)
        damage=ex.sample('shed',0,0,0,0.,1.78,1.46,3.)
        self.assertGreater(damage['grade'],1)
        self.assertEqual(damage['source'],'fence')
        self.assertAlmostEqual(damage['angle'],0.)
        self.assertEqual(0,ex.sample('shed',0,0,0,pi/2,1.78,1.46,3.)['grade'])
        self.assertEqual(0,ex.sample('shed',-5,0,0,0.,1.78,1.46,3.)['grade'])

    def test_pool_rim_and_separate_materials(self):
        def f(x,y,z):return (.58,'ash',0.) if y>4.05 else None
        hit=Exposure(plan('fire'),f).sample('recess',0,0,0,0,3,4,.05)
        self.assertGreater(hit['grade'],0)
        with patch('hazards.wind_at',return_value=dict(direction=.1,intensity=.42)):
            gust=Exposure(plan('hurricane'))
            self.assertEqual(1,gust.sample('shed',0,0,0,0,1.78,1.46,3.)['grade'])
            self.assertEqual(0,gust.sample('lamp',0,0,0,0,.2,.2,5.)['grade'])
            gust.water=lambda x,y:.85
            flood=gust.sample('condenser',0,0,0,0,.6,.6,1.)
            self.assertEqual((3,'water'),(flood['grade'],flood['source']))

    def test_actual_contact_overrides_low_load(self):
        s=source('roof',-.4,0,0,1.2,1.1,4,'timber')
        s.update(wind=True,bearing=.52)
        def check(**fields):
            return Exposure(plan('tornado',sources=[dict(s,**fields)])).sample(
                'garden',0,0,0,.27,1.5,1.6,.5)
        with patch('hazards.wind_at',return_value=dict(direction=0,intensity=.02)):
            self.assertEqual(0,check()['grade'])
            hit=check(landing=[0,0,0,1.2,1.1])
            self.assertEqual('roof',hit['contact']['source'])
            self.assertGreater(hit['grade'],0)
            self.assertAlmostEqual(hit['angle'],.25)
            self.assertEqual(0,check(landing=[0,0,0,1.2,1.1],material='shingle')['grade'])

    def test_pool_choice_setbacks_and_relief(self):
        site=dict(id='house',kind='ranch',lot=dict(seed=1051,w=24,d=35,setback=7))
        def pick(seed,g=None):return pool_style(seed,site,-7.37,30.16,g)
        self.assertEqual({'rect','oval','round'},{pick(i) for i in range(50)})
        class Bank:
            def offset(self,x,y):return .19*x
        for i in range(50):
            self.assertEqual('round',pick(i,Bank()))
            self.assertEqual('round',pool_style(i,site,9.2,30.16))
            self.assertEqual(pick(i),pick(i))

    def test_ash_can_cross_cool_ground(self):
        cool=lambda *p:None
        ex=Exposure(plan('fire'),cool,lambda x,y:('other yard',.21))
        state=ex.sample('recess',0,0,0,0,3,4,.05)
        self.assertEqual((1,True,'other yard'),(state['grade'],state['ash_only'],state['source']))
        self.assertEqual(0,ex.sample('shed',0,0,0,0,1.7,1.5,3)['grade'])

    def test_flooded_yard_is_not_a_wind_source(self):
        ex=Exposure(plan('hurricane'))
        ex.water=lambda x,y:.91
        with patch('hazards.wind_at',return_value=dict(direction=.21,intensity=.015)):
            shed=ex.sample('shed',0,0,0,0.,1.78,1.46,3.)
            tank=ex.sample('round',0,0,0,0.,2.56,2.56,1.19)
            self.assertEqual((2,0,'water'),(shed['grade'],structural_grade(shed),shed['source']))
            self.assertEqual((1,0),(tank['grade'],structural_grade(tank)))
        with patch('hazards.wind_at',return_value=dict(direction=.21,intensity=.42)):
            shed=ex.sample('shed',0,0,0,0.,1.78,1.46,3.)
            self.assertEqual((2,1),(shed['grade'],structural_grade(shed)))

    def test_round_pool_corners_are_lawn(self):
        plank=dict(source('roof',2.15,2.4,0,.5,.6,4,'timber'),
                   wind=True,landing=[2.45,2.4,pi/2,.5,.6])
        self.assertTrue(resolve([plank],0,0,0,5.12,5.12,'prop'))
        self.assertIsNone(resolve([plank],0,0,0,5.12,5.12,'round'))
        self.assertTrue(resolve([plank],0,2.4,.7,5.12,5.12,'round'))

    def test_landing_edges_and_weak_overlapping_contact(self):
        panel=dict(source('roof',0,-.5,pi/2,1.7,1.,5.,'timber',1),
                   wind=True,landing=[0.,0.,0.,2.,1.],bearing=1.1)
        # Both ends of a landed board have the same width.
        for y in (-.44,.44):
            self.assertTrue(resolve([panel],.95,y,0,.1,.1,'prop'))
        self.assertFalse(resolve([panel],1.08,.44,0,.1,.1,'prop'))
        ex=Exposure(plan('hurricane',sources=[panel]))
        ex.water=lambda x,y:.91
        with patch('hazards.wind_at',return_value=dict(direction=.51,intensity=.01)):
            flooded=ex.sample('shed',0,0,0,.0,1.78,1.46,3.)
            self.assertEqual(('water',2,1,'roof'),(flooded['source'],flooded['grade'],
                              structural_grade(flooded),flooded['contact']['source']))
        with patch('hazards.wind_at',return_value=dict(direction=.51,intensity=.98)):
            blown=ex.sample('shed',0,0,0,.0,1.78,1.46,3.)
            self.assertEqual(('wind',3,'roof'),(blown['source'],blown['grade'],blown['contact']['source']))
            self.assertAlmostEqual(blown['angle'],.51)

    def test_flood_depth_follows_inclined_vehicle(self):
        # Front wheels are dry. The downhill end sits 0.30 m lower
        # than the centre of the car and meets a 0.25 m flood.
        ex=Exposure(plan('hurricane'))
        ex.water=lambda u,v:4.95 if v<-1 else None
        pose=((0.,-1.,0.),(1.,0.,0.),(.15,0.,1.))
        with patch('hazards.wind_at',return_value=dict(direction=.1,intensity=.01)):
            wet=ex.sample('car',0,0,5.,pi/2,2.,1.,1.4,pose=pose)
            self.assertAlmostEqual(wet['water_depth_m'],.25)
            self.assertEqual((1,'water',0),(wet['grade'],wet['source'],structural_grade(wet)))
            high=ex.sample('car',0,0,5.5,pi/2,2.,1.,1.4,pose=pose)
            self.assertNotIn('water_depth_m',high)
            self.assertEqual(0,high['grade'])

    def test_shallow_street_water_does_not_crush_vehicle(self):
        ex=Exposure(plan('hurricane'))
        ex.water=lambda x,y:.08 if x>1 else None
        with patch('hazards.wind_at',return_value=dict(direction=.1,intensity=.01)):
            wet=ex.sample('car',0,0,0.,0,2.,1.,1.4)
            self.assertAlmostEqual(wet['water_depth_m'],.08)
            self.assertEqual((0,0),(wet['grade'],structural_grade(wet)))
            ex.water=lambda x,y:2.4
            deep=ex.sample('car',0,0,0.,0,2.,1.,1.4)
            self.assertEqual((2,'water',0),(deep['grade'],deep['source'],structural_grade(deep)))

    def test_vehicle_silt_stays_on_partially_submerged_panels(self):
        try:
            import bpy
        except ImportError:
            self.skipTest("Requires Blender mesh data")
        from mathutils import Matrix
        from types import SimpleNamespace
        from pathlib import Path
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
        try:
            import public_damage
        finally:
            sys.path.pop(0)
        panel=bpy.data.meshes.new("Vehicle door")
        paint=bpy.data.materials.new("Vehicle paint test")
        try:
            panel.from_pydata([(-1,.83,.2),(1,.83,.2),(1,.83,.95),(-1,.83,.95)],[],[(0,1,2,3)])
            panel.materials.append(paint)
            panel.update()
            part=SimpleNamespace(data=panel,matrix_basis=Matrix.Identity(4),type='MESH')
            obj=SimpleNamespace(instance_collection=SimpleNamespace(objects=[part]))
            pose=Matrix.Translation((17,-8,3))@Matrix.Rotation(.12,4,'Y')
            marks=[]
            for height in (2.,5.):
                public_damage._silt(obj,pose,[height],lambda x,y:height,marks)
            public_damage._silt(obj,pose,[3.57],lambda x,y:None,marks)
            self.assertFalse(marks)
            for slope in (0.,.018):
                def water(x,y):
                    return 3.57+slope*(x-17)
                marks=[]
                public_damage._silt(obj,pose,[3.57],water,marks)
                self.assertTrue(marks)
                for poly in marks:
                    for x,y,h in poly:
                        self.assertTrue(-.004<h-water(x,y)<.038)
                        self.assertAlmostEqual(y,-8+.83+.0015,places=5)
        finally:
            bpy.data.meshes.remove(panel)
            bpy.data.materials.remove(paint)

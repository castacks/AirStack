"""Radiation and surface propagation from independent fire regions."""
from math import pi
from pathlib import Path
import sys
import unittest

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import fire_ground

try:
    import bpy
except ImportError:
    bpy=None
else:
    from mathutils import Matrix
    import fire_trees


def building():
    return dict(id='region test',width=40,origin=[0.,0.,4.],yaw=0.,height=28.,
                fire_damage=dict(region_model=1,strength=.95,direction=0.,
                                 local_focus=[0,-7],normal=[0,-1],transfer='origin'))


class SurfaceFire(unittest.TestCase):
    def front(self,points,terrain=4.,transfer='origin'):
        b=building()
        b['fire_damage']['transfer']=transfer
        plan=dict(locality='suburban',buildings=[b],seed=101)
        front=fire_ground.prepare(plan,lambda x,y:terrain)
        front.fuels.add(0,-8,1,0,24,1,1.36)
        front.ignite([(x,-7,4+z,0,-1,0,.8,.95,1,0,b['id']) for x,z in points])
        return front.values

    def test_height_at_receiver_and_independent_ignitions(self):
        left,right=(-17,2),(17,2)
        both=self.front([left,right])
        self.assertIn((-17,-8),both)
        self.assertIn((17,-8),both)
        self.assertEqual(both,self.front([right,left,right]))
        self.assertFalse(self.front([(17,20)]))
        # The same vent above a rising bank can now reach it.
        self.assertTrue(self.front([(17,20)],terrain=12.))

    def test_ember_probes_once_per_site(self):
        low=(-17,2)
        self.assertEqual(self.front([low],transfer='ember'),
                         self.front([(17,20),low,low],transfer='ember'))


@unittest.skipIf(bpy is None,'Requires Blender')
class Radiation(unittest.TestCase):
    def setUp(self):
        self.b=building()
        self.plan=dict(locality='urban',buildings=[self.b],seed=101)
        self.part=bpy.data.collections.new('Test fire')
        self.addCleanup(bpy.data.collections.remove,self.part)
        owner=bpy.data.objects.new('Test facade',None)
        owner.instance_collection=self.part
        owner.instance_type='COLLECTION'
        owner['id']=self.b['id']
        bpy.context.scene.collection.objects.link(owner)
        self.addCleanup(bpy.data.objects.remove,owner)

    def cells(self,*regions):
        self.part['fire_region_sources']=[float(v) for row in regions for v in row]
        return fire_trees._sources(self.plan)

    def test_no_spanning_intact_bays_or_stacking_heat(self):
        left=(-17,-7,2,0,-1,.95,1)
        right=(17,-7,2,0,-1,.8,1)
        self.part['fire_openings']=[*left[:3],*right[:3]]
        cells=self.cells(left,right)
        self.assertIsNone(fire_trees._incident(cells,0,-8,4.2))
        self.assertIsNone(fire_trees._incident(cells,17,-5,4.2))
        for x in (-17,17):
            crown=Matrix.Translation((x,-8,4))
            self.assertIsNotNone(fire_trees._exposure(cells,crown,101))
            self.assertGreater(fire_trees._incident(cells,x,-8,4.2,ground=True)[0],.5)
        overlap=self.cells(left,(-16.8,-7,2,0,-1,.7,1))
        self.assertEqual(fire_trees._incident(cells,-17,-8,4.2),
                         fire_trees._incident(overlap,-17,-8,4.2))

    def test_high_vent_warms_crown_more_than_lawn(self):
        cells=self.cells((17,-7,12,0,-1,.95,1))
        near=fire_trees._incident(cells,17,-8,16.)
        low=fire_trees._incident(cells,17,-8,4.2,ground=True)
        self.assertGreater(near[0],.8)
        self.assertTrue(low is None or low[0]<.3)

    def test_rotated_soot_does_not_ignite_fuel_or_emit_ash(self):
        self.plan['locality']='suburban'
        self.b['yaw']=pi/2
        cells=self.cells((17,-7,2,0,-1,1.,0))
        self.assertFalse(cells['front'].values)
        self.assertIsNone(fire_trees.pool_ash(cells,11,17))
        self.assertLess(fire_trees._incident(cells,8,17,4.2)[0],.4)
        self.assertIsNone(fire_trees._incident(cells,6,17,4.2))

    def test_legacy_and_burnout_still_use_existing_sources(self):
        self.part['fire_vent']=[0.,-7.,2.]
        self.b['fire_damage'].pop('region_model')
        cells=self.cells((17,-7,2,0,-1,.9,1))
        self.assertGreater(fire_trees._incident(cells,0,-8,4.2)[0],.6)
        self.b['fire_damage'].update(region_model=1,burnout=True)
        cells=fire_trees._sources(self.plan)
        for x,y in ((0,-8),(0,18),(-21,0),(21,0)):
            self.assertGreater(fire_trees._incident(cells,x,y,4.2)[0],.6)


if __name__=='__main__':
    unittest.main(argv=[__file__])

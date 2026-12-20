"""Portable elevation checks and Blender water-contact regressions."""
import sys
from pathlib import Path
import unittest
from math import pi

try:
    import bpy
except ImportError:
    bpy=None

here=Path(__file__).resolve().parent
if bpy is not None:
    sys.path[:0]=[str(here),str(here.parent)]
    import wind_assets
import flood_buildings as flood


class FirstFloor(unittest.TestCase):
    def test_pad_is_not_floor(self):
        for kind,z in (('ranch',.330),('duplex',.330),('terrace',.443),
                       ('apartments',.443),('market',.114),('school',.114)):
            b=dict(kind=kind,lot={'seed':8},hazard=dict(frontage_depth_m=z))
            self.assertEqual(flood.floor_offset(b),z)
            self.assertEqual(flood.floor_depth(b),0.)
            b['hazard']['frontage_depth_m']+=.17
            self.assertEqual(flood.floor_depth(b),.17)
        self.assertEqual(flood.floor_depth(dict(hazard=dict(frontage_depth_m=.76))),.757)

    def test_street_only_and_recorded_depth(self):
        # A wet road or a submerged attached garage can coexist with a dry floor.
        b=dict(kind='colonial',lot={'seed':1},hazard=dict(street_depth_m=1.9,frontage_depth_m=.203))
        self.assertEqual(flood.floor_depth(b),0.)
        b['hazard']['floor_depth_m']=.05
        self.assertEqual(flood.floor_depth(b),.05)


@unittest.skipIf(bpy is None,'Requires Blender')
class FloodGeometry(unittest.TestCase):
    def setUp(self):
        self.part=bpy.data.collections.new('Flooded room')
        self.addCleanup(bpy.data.collections.remove,self.part)
        self.b=dict(id='B',width=16,origin=[35.,-12.,6.],yaw=pi/2,grade=0,
                    hazard=dict(frontage_depth_m=2.5))

    def wall(self,x1,x2,y,bottom=0,glass=False):
        mesh=bpy.data.meshes.new('Face')
        mesh.from_pydata([(x1,y,bottom),(x2,y,bottom),(x2,y,3.),(x1,y,3.)],[],[(0,1,2,3)])
        o=bpy.data.objects.new('Wall',mesh)
        self.part.objects.link(o)
        o['transparency']=glass

    def test_marks_on_wet_walls_only(self):
        self.wall(-7.,-1.,-7.)
        self.wall(1.,7.,-7.)
        self.wall(-1.,1.,-7.,glass=True)
        self.wall(-7.,7.,1.)
        self.wall(-7.,7.,8.,bottom=2.7)
        def water(x,y):
            return 8.5 if y<-9 else None
        n=flood._marks(self.part,self.b,water,23)
        self.assertGreater(n,0)
        marks=next(o for o in self.part.objects if o.name.startswith('Flood sediment'))
        # Test both front and interior faces. Leave the glass and the
        # above-water portion of a raised wall free of hanging sediment.
        for vertex in marks.data.vertices:
            x,y,z=vertex.co
            self.assertLess(x,3)
            self.assertTrue(abs(y+7.)<.002 or abs(y-1.)<.002)
            self.assertTrue(2.48<z<2.58)
            if y<0:self.assertGreaterEqual(abs(x),1.-1e-5)
        self.assertEqual(flood._marks(self.part,self.b,lambda x,y:None,23),0)

    def test_marks_follow_sloped_sheet_and_stop_at_shoreline(self):
        self.wall(-7.,7.,-7.)
        self.b['hazard']['frontage_depth_m']=1.16
        def water(x,y):
            return 7.+.02*(y+12) if abs(y+12)>1.0 else None
        n=flood._marks(self.part,self.b,water,23)
        self.assertGreater(n,0)
        marks=next(o for o in self.part.objects if o.name.startswith('Flood sediment'))
        for f in marks.data.polygons:
            self.assertGreater(abs(f.center.x),1.)
            for i in f.vertices[:2]:
                p=marks.data.vertices[i].co
                self.assertAlmostEqual(p.z+.018,water(42.,p.x-12.)-6.,places=5)

    def test_power_and_isolation(self):
        lamp=bpy.data.objects.new('Light',bpy.data.lights.new('Lamp','POINT'))
        self.part.objects.link(lamp)
        wet=wind_assets.variant(self.part,self.b)
        self.addCleanup(bpy.data.collections.remove,wet)
        self.assertTrue(wet.get('flood_power_off'))
        self.assertNotIn(lamp.name,wet.objects)
        self.assertIn(lamp.name,self.part.objects)
        self.b['hazard']['frontage_depth_m']=.08
        shallow=wind_assets.variant(self.part,self.b)
        self.addCleanup(bpy.data.collections.remove,shallow)
        self.assertIn(lamp.name,shallow.objects)
        self.b['hazard']['frontage_depth_m']=0.
        self.assertEqual(wind_assets.variant(self.part,self.b),self.part)


if __name__=='__main__':
    unittest.main(argv=[__file__])

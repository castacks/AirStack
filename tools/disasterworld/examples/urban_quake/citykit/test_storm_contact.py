"""Blender checks for depth-dependent hurricane damage on real sheets."""
import sys
import unittest
from math import pi
from pathlib import Path

try:
    import bpy
except ImportError:
    bpy=None

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import flood_buildings as wet


@unittest.skipIf(bpy is None,'Requires Blender')
class Contacts(unittest.TestCase):
    def setUp(self):
        self.scene=bpy.context.scene
        self.base=bpy.data.collections.new('Dry room')
        self.addCleanup(bpy.data.collections.remove,self.base)
        self.b=dict(id='Flood A',width=16,origin=[5.,8.,3.],yaw=pi/2,grade=0,
                    hazard=dict(frontage_depth_m=0))
        self.plan=dict(wind_region_model=1,buildings=[self.b],seed=715)
        self.owner=bpy.data.objects.new('Flooded house',None)
        self.owner.instance_type='COLLECTION'
        self.owner.instance_collection=self.base
        self.owner['id']=self.b['id']
        self.owner['asset_key']='Shared room'
        self.scene.collection.objects.link(self.owner)
        self.addCleanup(bpy.data.objects.remove,self.owner)
        self.dry=self.owner.copy()
        self.dry['id']='Other'
        self.scene.collection.objects.link(self.dry)
        self.addCleanup(bpy.data.objects.remove,self.dry)

    def wall(self,x0,x1,y,bottom=0.,top=3.,tilt=0.,transparent=False):
        m=bpy.data.meshes.new('Wall')
        m.from_pydata([(x0,y,bottom),(x1,y,bottom),(x1,y+tilt,top),(x0,y+tilt,top)],[],[(0,1,2,3)])
        o=bpy.data.objects.new('Panel',m)
        o['transparency']=transparent
        self.base.objects.link(o)

    def plane(self,lo,hi,z,slope=.0,mat='suspended silt'):
        m=bpy.data.meshes.new('Overbank')
        m.from_pydata([(x,y,z+(y-8)*slope) for x,y in ((-14,8+lo),(14,8+lo),(14,8+hi),(-14,8+hi))],
                      [],[(0,1,2),(0,2,3)])
        m.materials.append(bpy.data.materials.new(mat))
        obj=bpy.data.objects.new('Static sheet',m)
        self.scene.collection.objects.link(obj)
        self.addCleanup(bpy.data.objects.remove,obj)
        obj['static_flood_water']=True

    def test_dynamic_contact_tracks_footprint_and_preserves_dry_instance(self):
        self.wall(-7.,7.,1.)
        self.wall(-7.,7.,1.)  # duplicate stock contributes only once
        self.wall(-7.,7.,3.,bottom=2.)
        self.wall(-7.,7.,6.,transparent=True)
        self.plane(-8.,-1.,3.08)
        self.plane(1.,8.,4.35,.013)
        self.plane(-1.,1.,3.66,mat='storm pool')
        wet.apply(self.plan,self.scene)
        self.assertEqual(self.scene['flood_contact_sites'],1)
        self.assertGreater(self.owner['flood_wet_wall_m'],11.)
        self.assertLess(self.owner['flood_wet_wall_m'],12.01)
        self.assertEqual(self.dry.instance_collection,self.base)
        self.assertFalse(any(o.name.startswith('Flood contact') for o in self.base.objects))
        contact=next(o for o in self.owner.instance_collection.objects if o.name.startswith('Flood contact'))
        self.addCleanup(bpy.data.collections.remove,self.owner.instance_collection)
        short=[];deep=[]
        for v in contact.data.vertices:
            x,y,z=v.co
            self.assertGreaterEqual(abs(x),.999)
            self.assertAlmostEqual(y,1.,delta=.002)
            if x<0: short.append(z-.08)
            else: deep.append(z-(1.35+.013*x))
        self.assertGreater(max(deep),2*max(short))
        self.assertLess(max(deep),.26)
        self.assertAlmostEqual(min(deep),-.023,delta=.0001)
        self.assertAlmostEqual(min(short),-.023,delta=.0001)

    def test_dry_above_sheet_and_no_roads(self):
        self.wall(-7.,7.,1.)
        self.plane(-8.,8.,2.95)
        self.plane(-8.,8.,4.55,mat='storm pool')
        wet.apply(self.plan,self.scene)
        self.assertEqual(self.scene['flood_contact_sites'],0)
        self.assertEqual(self.owner.instance_collection,self.base)

    def test_garage_wets_before_occupied_rooms(self):
        from suburb_homes import plan
        self.b.update(kind='ranch',lot=dict(seed=0,setback=2.))
        _,_,_,_,room,_,garage,_=plan('ranch',0)
        self.wall(garage-1.,garage+1.,2.)
        self.wall(room-1.,room+1.,2.)
        self.plane(-9.,9.,3.22)
        wet.apply(self.plan,self.scene)
        self.addCleanup(bpy.data.collections.remove,self.owner.instance_collection)
        self.assertAlmostEqual(self.owner['flood_wet_wall_m'],2.,places=5)
        self.assertAlmostEqual(self.owner['flood_contact_depth_m'],.113,places=5)
        contact=next(o for o in self.owner.instance_collection.objects if o.name.startswith('Flood contact'))
        for v in contact.data.vertices:
            self.assertLess(abs(v.co.x-garage),1.001)

    def test_lap_board_contact_follows_shell(self):
        self.wall(-7.,7.,1.,.78,.955,.016)
        self.plane(-8.,8.,3.81)
        sheet=wet._Water(self.scene)
        a,n,h=wet._contact_marks(self.base,self.b,sheet,19)
        self.assertAlmostEqual(n,14.)
        self.assertAlmostEqual(h,.807,places=5)
        for v in a.data.vertices:
            x,y,z=v.co
            self.assertAlmostEqual(y,1.+(z-.78)*.016/.175-.0014,places=5)
            self.assertLessEqual(z,.95501)
        b,_,_=wet._contact_marks(self.base,self.b,sheet,19)
        self.assertEqual([v.co[:] for v in a.data.vertices],[v.co[:] for v in b.data.vertices])
        c,_,_=wet._contact_marks(self.base,self.b,sheet,28)
        self.assertNotEqual([v.co[:] for v in a.data.vertices],[v.co[:] for v in c.data.vertices])


if __name__=='__main__':
    unittest.main(argv=[__file__])

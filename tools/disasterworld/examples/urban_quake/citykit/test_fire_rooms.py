"""Run with Blender -b --factory-startup --python-exit-code 1 -P test_fire_rooms.py."""
from pathlib import Path
import sys
import unittest

try:
    import bpy
except ImportError:
    bpy = None

if bpy is not None:
    here = Path(__file__).resolve().parent
    sys.path[:0] = [str(here), str(here.parent)]
    from mathutils import Vector
    import fire_rooms
    import geo
    import interiors


@unittest.skipIf(bpy is None, 'Requires Blender mesh API')
class FireRooms(unittest.TestCase):
    def setUp(self):
        geo.init()
        self.site = dict(width=20.,fire_damage=dict(seed='test'))

    def region(self,x,y,z,strength):
        return (Vector((x,y,z)),dict(normal=(0,-1),rise=3.2,width=2.2,draft=0.,
                                      major=strength>=.67,strength=strength,level=3))

    def apply(self,result,regions):
        anchor,p = regions[0]
        fire_rooms.apply(result,self.site,anchor,p['normal'],p,regions=regions)

    def tower(self,regions):
        result = bpy.data.collections.new('Tower')
        for level in range(3):
            geo.start('Fire module office')
            with geo.group('East'):
                for x in (-5.,0.,5.):
                    geo.box((x,-4.35,.35),(.42,.52,.7),'oak')
            geo.flush()
            geo.parent['module'] = "('rooms', 'office')"
            owner = bpy.data.objects.new(f'L{level} rooms',None)
            owner.location.z = level*3.6
            owner.instance_type = 'COLLECTION'
            owner.instance_collection = geo.parent
            result.objects.link(owner)
        self.apply(result,regions)
        self.assertEqual(result['fire_consumed_parts'],2)
        self.assertEqual(result['fire_lost_fittings'],0)
        surviving = {}
        for module in result.objects:
            if not module.instance_collection:continue
            mesh = module.instance_collection.objects[0].data
            surviving[round(module.location.z/3.6)] = {round(v.co.x) for v in mesh.vertices}
        self.assertEqual(surviving,{0:{-5,0},1:{-5,0,5},2:{0,5}})
        return [tuple(v.co) for ob in result.objects if ob.type=='MESH' for v in ob.data.vertices]

    def test_multiple_floors_overlap_and_order_preserve_cold_rooms(self):
        primary = self.region(0,-7,1.7,.42)
        lower = self.region(5,-7,1.7,.58)
        upper = self.region(-5,-7,8.9,.94)
        first = self.tower([primary,lower,upper,lower])
        self.assertTrue(first)
        self.assertEqual(first,self.tower([upper,lower,primary]))

    def test_detached_house_desk_loss_preserves_neighbouring_shell(self):
        geo.material('Test shingles','#444444')
        geo.start('Detached house')
        with geo.frame((0,0,.33)):
            interiors.desk(2,2.5,1.434,1.011)
            geo.box((2,3.08,1.4),(8.,.12,2.8),'white')
            geo.box((2,2.5,3.),(8.,7.,.2),'Test shingles')
        geo.flush()
        mesh = geo.parent.objects[0].data
        self.site.update(kind='colonial',lot={})
        moderate = self.region(2,0,1.85,.60)
        self.apply(geo.parent,[moderate,moderate])
        self.assertEqual(geo.parent['fire_consumed_parts'],9)
        self.assertEqual(geo.parent['fire_lost_fittings'],0)
        self.assertEqual(len(mesh.polygons),12)
        self.assertEqual({mesh.materials[p.material_index].name for p in mesh.polygons},
                         {'Test shingles','white'})

    def test_apartment_lamp_removed_once_only_at_an_existing_mount(self):
        geo.start("Shared ('_room', (0, False))")
        geo.rod((0,2.67,2.90),(0,2.67,2.42),.012,'steel',5)
        geo.rod((0,2.67,2.42),(0,2.67,2.23),.124,'oak',12,.29)
        geo.rod((0,2.67,2.23),(0,2.67,2.22),.251,'warm',12)
        geo.box((3.,2.67,.5),(.45,.45,1.),'oak')
        geo.flush()
        owner = bpy.data.objects.new('Apartment',None)
        owner.location = (10.,4.,3.)
        source = geo.parent.objects[0].data
        region = self.region(10,4,4.7,.95)
        count = fire_rooms.tenant(geo.parent,owner,*region,'test',regions=[region,region])
        self.assertEqual(count,0)
        self.assertEqual(geo.parent['fire_lost_fittings'],1)
        self.assertEqual(len(source.polygons),6)

    def test_commercial_strip_leaves_mount_and_unheated_fitting_intact(self):
        geo.start('Diner')
        for x in (0,5):
            interiors.strip_light(x,4.3,3.564,1.27,.57,.083,'cool')
        geo.flush()
        mesh = geo.parent.objects[0].data
        original = len(mesh.polygons)
        self.site.update(kind='diner',lot={})
        hot = self.region(0,0,1.8,.96)
        self.apply(geo.parent,[hot,hot])
        self.assertEqual(geo.parent['fire_lost_fittings'],1)
        self.assertEqual(original-len(mesh.polygons),12)
        self.assertTrue(any(abs(v.co.x)<.7 and v.co.z>3.54 for v in mesh.vertices))


if __name__ == '__main__':
    unittest.main(argv=[__file__])

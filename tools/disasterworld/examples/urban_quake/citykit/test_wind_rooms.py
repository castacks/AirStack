"""Run in Blender with -b --factory-startup --python-exit-code 1 -P test_wind_rooms.py."""
import sys
import unittest
from math import pi
from pathlib import Path

try:
    import bpy
except ImportError:
    bpy = None

if bpy is not None:
    here = Path(__file__).resolve().parent
    sys.path[:0] = [str(here), str(here.parent)]
    import geo
    import wind_rooms


@unittest.skipIf(bpy is None, 'Requires the Blender mesh API')
class WindRooms(unittest.TestCase):
    def setUp(self):
        geo.init()
        geo.material('crazed safety glass', '#779499', .21, .36)
        self.result = bpy.data.collections.new('Test storm')
        self.site = dict(id='test', width=20, yaw=0, grade=2, hazard=dict(rainfall=.95),
                         wind_damage=dict(event='hurricane', region_model=1, level=3,
                                          seed='gust', strength=.97, direction=pi/2))

    def openings(self, points, tiers):
        self.result['wind_points'] = [float(v) for p in points for v in p]
        self.result['wind_severities'] = tiers

    def repeat(self, part, label, count):
        for level in range(count):
            module = bpy.data.objects.new(f'L{level:02d} {label}', None)
            module.instance_collection = part
            module.instance_type = 'COLLECTION'
            module.location.z = level*3.6
            self.result.objects.link(module)

    def tornado(self):
        self.site['origin'] = (0.,0.,0.)
        self.site['wind_damage'].update(
            event='tornado', seed='tornado/2/a', level=2,
            field=dict(seed=2,disaster='tornado',level=2,width=120.,depth=120.,wind_heading_deg=90))

    def slabs(self, count):
        geo.start('Test slab')
        geo.box((0,5,-.127), (20,24,.26), 'concrete')
        geo.flush()
        self.repeat(geo.parent, 'floor', count)

    def test_storm_relative_direction_and_severity(self):
        self.openings([(4,-7,1.7),(6,-7,1.7),(4,17,1.7)], [1,3,3])
        minor, severe, rear = wind_rooms._entries(self.result,self.site)[0].values()
        for key in (0,2):  # force and wind-driven rain
            self.assertLess(minor[key],severe[key])
            self.assertLess(rear[key],severe[key])
        self.site['yaw'] = pi
        _, front, back = wind_rooms._entries(self.result,self.site)[0].values()
        self.assertLess(front[2],back[2])

    def test_shards_follow_each_wall_and_stop_at_the_last_slab(self):
        self.slabs(4)
        self.openings([(0,-6.9,1.5),(-9.9,-4,5.1),(9.9,3,8.7),(-5,16.9,12.3),
                       (5,-6.9,15.9)], [1,2,2,3,3])
        duplicate = self.result.copy()
        for result in (self.result,duplicate):
            wind_rooms.inward_glass(result,self.site)
            self.assertEqual(result['wind_shard_floors'],4)
        def glass(result):
            return [tuple(v.co) for ob in result.objects if ob.type=='MESH' for v in ob.data.vertices]
        points = glass(self.result)
        self.assertEqual(points,glass(duplicate))
        for x,y,z in points:
            level = round(z/3.6)
            self.assertLess(level,4)
            self.assertTrue(0 < z-level*3.6 < .02)
            self.assertTrue((-7<y<0, -10<x<-4, 4<x<10, 10<y<17)[level])

    def test_local_rain_and_wind_do_not_modify_other_rooms_or_the_pack(self):
        geo.start('Test offices')
        with geo.group('East'):
            for x in (4,-4):
                geo.box((x,-5.88,.04),(.23,.3,.034),'oak')
        geo.flush()
        part = geo.parent
        part['module'] = "('rooms', 'office')"
        self.repeat(part,'rooms',5)
        self.openings([(4,-6.87,1.7+3.6*l) for l in (0,1,3,4)], [3]*4)
        dry = self.result.copy()
        wind_rooms.apply(self.result,self.site)
        self.assertEqual(self.result['wind_wet_contents'],4)
        self.assertGreater(self.result['wind_displaced'],0)
        self.assertEqual(len(part.objects[0].data.materials),1)
        for module in self.result.objects:
            if round(module.location.z / 3.6) == 2:
                self.assertEqual(module.instance_collection,part)
            else:
                mesh = module.instance_collection.objects[0].data
                self.assertTrue(all(face.material_index==int(i<6) for i,face in enumerate(mesh.polygons)))
        self.site['hazard']['rainfall'] = 0
        wind_rooms.apply(dry,self.site)
        self.assertNotIn('wind_wet_contents',dry)
        self.assertEqual(dry['wind_displaced'],self.result['wind_displaced'])

    def test_tornado_crossing_bends_opposite_ends_of_the_same_frontage(self):
        self.tornado()
        self.openings([(-8,-6.87,1.7),(8,-6.87,1.7),(-8,-6.87,5.3)], [3,3,1])
        floors = wind_rooms._entries(self.result,self.site)
        left,right = floors[0].values()
        minor, = floors[1].values()
        self.assertLess(left[1],0)
        self.assertGreater(right[1],0)
        self.assertGreater(left[0],right[0])
        self.assertGreater(left[0],minor[0])
        self.assertEqual((left[2],right[2],minor[2]),(0.,0.,0.))

    def test_tornado_moves_actual_contents_only_on_supported_floors(self):
        self.tornado()
        self.slabs(4)
        geo.start('Test tornado rooms')
        with geo.group('West'):
            geo.box((-8,-5.88,.04),(.23,.3,.034),'oak')
        geo.flush()
        part = geo.parent
        part['module'] = "('rooms', 'office')"
        self.repeat(part,'rooms',5)
        self.openings([(-8,-6.87,1.7+3.6*l) for l in range(5)], [3]*5)
        wind_rooms.inward_glass(self.result,self.site)
        wind_rooms.apply(self.result,self.site)
        self.assertEqual(self.result['wind_shard_floors'],4)
        self.assertNotIn('wind_wet_contents',self.result)
        moved = 0
        for ob in self.result.objects:
            if ob.type=='MESH':
                self.assertTrue(all(v.co.z<14.4 for v in ob.data.vertices))
            elif 'rooms' in ob.name and ob.instance_collection != part:
                self.assertLess(ob.location.z,14.)
                mesh = ob.instance_collection.objects[0].data
                self.assertGreater(sum(v.co.y for v in mesh.vertices)/8,-5.88)
                self.assertEqual(len(mesh.materials),1)
                moved += 1
        self.assertGreater(moved,0)
        self.assertEqual(moved,self.result['wind_displaced'])

    def test_tornado_outflow_leaves_less_indoor_glass(self):
        self.tornado()
        del self.site['wind_damage']['field']
        self.slabs(1)
        self.openings([(-5,-6.87,1.7)], [3])
        other = self.result.copy()
        self.site['hazard'].update(wind=.9, direction=pi/2)
        wind_rooms.inward_glass(self.result,self.site)
        self.site['yaw'] = pi
        wind_rooms.inward_glass(other,self.site)
        self.assertGreater(self.result['indoor_shards'],other['indoor_shards'])


if __name__ == '__main__':
    unittest.main(argv=[__file__])

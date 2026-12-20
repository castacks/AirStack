"""Run in Blender with -b --factory-startup --python-exit-code 1 -P test_fire_anchors.py."""
import sys
import unittest
from pathlib import Path

try:
    import bpy
except ImportError:
    bpy = None

if bpy is not None:
    here = Path(__file__).resolve().parent
    sys.path[:0] = [str(here), str(here.parent)]
    import fire_assets
    import fire_debris
    import geo


@unittest.skipIf(bpy is None, 'Requires the Blender mesh API')
class FireGeometry(unittest.TestCase):
    def setUp(self):
        self.base = bpy.data.collections.new('Fire placement test')
        self.site = dict(id='blank rear', kind='Market', width=10, yaw=0, grade=1,
                         fire_damage=dict(seed='test', strength=.54, direction=0,
                                          local_focus=[0,17], normal=[0,1]))

    def quad(self, corners, glass=False):
        mesh = bpy.data.meshes.new('Panel')
        mesh.from_pydata(corners, [], [(0,1,2,3)])
        mesh.materials.append(geo.getmat('#998866'))
        ob = bpy.data.objects.new('Panel', mesh)
        self.base.objects.link(ob)
        ob['transparency'] = glass
        return ob

    def test_blank_rear_does_not_ignite_opposite_storefront(self):
        self.quad([(-5,16.8,0),(5,16.8,0),(5,16.8,4),(-5,16.8,4)])
        self.quad([(-1,-7,1),(1,-7,1),(1,-7,3),(-1,-7,3)], glass=True)
        part = fire_assets.variant(self.base, self.site)
        self.assertAlmostEqual(part['fire_focus'][1],16.8,places=4)
        self.assertEqual(tuple(part['fire_normal']), (0,1))
        self.assertGreater(part['fire_scorched'],0)
        self.assertEqual(part['fire_panes'],0)
        self.assertNotIn('fire_vent',part)

    def test_windowless_building_still_scorches(self):
        self.quad([(-5,16.8,0),(5,16.8,0),(5,16.8,4),(-5,16.8,4)])
        part = fire_assets.variant(self.base, self.site)
        self.assertGreater(part['fire_scorched'],0)
        self.assertNotIn('fire_vent',part)

    def test_windows_still_emit_from_actual_broken_panes(self):
        self.quad([(-1,16.8,1),(1,16.8,1),(1,16.8,3),(-1,16.8,3)], glass=True)
        part = fire_assets.variant(self.base, self.site)
        self.assertEqual(part['fire_panes'],1)
        self.assertEqual(tuple(part['fire_vent']), tuple(part['fire_failed_glazing'][:3]))

    def test_broad_wall_heat_vents_only_at_nearby_failed_glass(self):
        self.site['fire_damage'].update(strength=1., level=3)
        self.site['width'] = 12
        self.quad([(-6,16.8,0),(6,16.8,0),(6,16.8,4),(-6,16.8,4)])
        self.quad([(6,14,1),(6,16,1),(6,16,3),(6,14,3)], glass=True)
        part = fire_assets.variant(self.base, self.site)
        self.assertEqual(part['fire_panes'],1)
        self.assertEqual(tuple(part['fire_vent']), (6,15,2))
        self.assertEqual(tuple(part['fire_normal']), (1,0))

    def test_fallout_caught_by_intact_neighbour(self):
        self.quad([(-2,-2,0),(2,-2,0),(2,2,0),(-2,2,0)])
        awning = bpy.data.objects.new('Intact neighbour', None)
        self.addCleanup(bpy.data.objects.remove, awning, do_unlink=True)
        awning.instance_collection = self.base
        awning.instance_type = 'COLLECTION'
        awning['asset_key'] = 'intact'
        awning.location = (80,80,2)
        bpy.context.scene.collection.objects.link(awning)
        source = bpy.data.collections.new('Broken windows')
        source['fire_failed_glazing'] = [78,80,4,1,0,2,4]
        owner = bpy.data.objects.new('Burning neighbour', None)
        owner.instance_collection = source
        owner.instance_type = 'COLLECTION'
        support = fire_debris._Support([owner])
        self.assertEqual(support.below(80,80,4,5),(2,0,0))


if __name__ == '__main__':
    unittest.main(argv=[__file__])

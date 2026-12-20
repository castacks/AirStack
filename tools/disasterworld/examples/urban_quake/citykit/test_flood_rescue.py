"""Small, static flood geometry regressions for Blender, without world assets."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

try:
    import bpy
except ImportError:
    bpy = None

if bpy:
    from mathutils import Matrix, Vector
    from mathutils.bvhtree import BVHTree
    from survivors import access, contact, flood_rescue as rescue


@unittest.skipUnless(bpy, 'Requires Blender')
class FloodRescue(unittest.TestCase):
    def setUp(self):
        # Keep the fixture away from the startup file's objects.
        self.p = Vector((80.,40.,0.))
        self.floor = self.sheet('tarmac',5.)
        self.water = self.sheet('storm pool',3.)
        self.water['static_flood_water'] = True

    def sheet(self,name,r):
        mesh=bpy.data.meshes.new(name)
        mesh.from_pydata([(-r,-r,0),(r,-r,0),(r,r,0),(-r,r,0)],[],[(0,1,2,3)])
        mat=bpy.data.materials.new(name)
        mesh.materials.append(mat)
        ob=bpy.data.objects.new(name,mesh)
        bpy.context.scene.collection.objects.link(ob)
        ob.location=self.p
        self.addCleanup(bpy.data.materials.remove,mat)
        self.addCleanup(bpy.data.meshes.remove,mesh)
        self.addCleanup(bpy.data.objects.remove,ob,do_unlink=True)
        return ob

    def world(self,depth):
        self.water.location.z=depth
        bpy.context.view_layer.update()
        return contact.World(bpy.context.evaluated_depsgraph_get())

    def test_dry_and_immersed_ground(self):
        # Contact rays can see the bed. Observation rays still hit the water.
        w=self.world(.31)
        ray=(self.p+contact.UP,-contact.UP*2)
        self.assertAlmostEqual(w.cast(*ray)[0].z,.31,places=4)
        self.assertAlmostEqual(rescue.Solids(w).cast(*ray)[0].z,0.,places=4)
        body=SimpleNamespace(contact=[Vector((0,0,0))],head=Vector((0,0,.75)),
            chest=Vector((0,0,.36)),bounds=(Vector((0,0,.4)),.42),
            tree=BVHTree.FromPolygons([(0,0,.02),(.1,0,.42),(0,.1,.25)],[(0,1,2)]))
        q=dict(zone='flood_seated')
        self.assertEqual(rescue.fit(w,body,self.p,0,q)[1],'ok')
        self.assertAlmostEqual(q['water_depth_m'],.31,places=4)
        self.assertEqual(rescue.fit(self.world(.34),body,self.p,0,q)[1],'submerged_torso')
        self.assertEqual(rescue.fit(self.world(.02),body,self.p,0,q)[1],'too_shallow')

    def test_float_needs_water_under_the_edges(self):
        stage=.68
        xf=Matrix.Translation(self.p+contact.UP*(stage+rescue.FREEBOARD))
        size=(1.,2.,0.,0.)
        self.assertAlmostEqual(rescue.clearance(self.world(stage),stage,xf,size),stage,places=4)
        self.water.scale.y=.2
        self.assertIsNone(rescue.clearance(self.world(stage),stage,xf,size))

    def test_step_does_not_move_witness(self):
        with patch.object(access,'_standing',return_value=[self.p+contact.UP*.41]):
            self.assertFalse(access.supported_route(None,[tuple(self.p)],access.X,None))
        with patch.object(access,'_standing',return_value=[self.p]):
            self.assertTrue(access.supported_route(None,[tuple(self.p)],access.X,None))

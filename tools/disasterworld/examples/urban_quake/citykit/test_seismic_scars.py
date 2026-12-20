"""Blender checks for graded racking, glazing and shared facade geometry."""
from pathlib import Path
import sys
import unittest

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
try:
    import bpy
except ImportError:
    bpy=None


@unittest.skipIf(bpy is None,'Requires Blender mesh API')
class Scars(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import fronts,geo
        geo.init()
        fronts.init()

    def source(self,style):
        import fronts,landscape
        wall,shape={'school':('brick0','punched'),'deco':('cast1','punched'),
                    'glass':('panel3','glass')}[style]
        sides=landscape.template(('scar test',style),fronts.skin,24,wall,shape,False,0)
        base=bpy.data.collections.new('Test block')
        ob=bpy.data.objects.new('L02 sides',None)
        ob.instance_type='COLLECTION'
        ob.instance_collection=sides
        ob.location.z=3.6
        base.objects.link(ob)
        return base,dict(width=24.,id='scar-test',rule=dict(style=style),
                         hazard=dict(shaking=.82,response=.81))

    @staticmethod
    def bay(y,severity,side=1):
        return dict(x=12.*side,y=y,nx=side,ny=0,floor=2,width=4.,severity=severity)

    @staticmethod
    def mesh(base,glass=False):
        part=base.objects[0].instance_collection
        return next(o.data for o in part.objects if bool(o.get('transparency'))==glass)

    @staticmethod
    def hits(mesh,y,z):
        from mathutils.bvhtree import BVHTree
        tree=BVHTree.FromPolygons([v.co for v in mesh.vertices],[p.vertices for p in mesh.polygons])
        return tree.ray_cast((12.35,y,z),(-1.,0.,0.),.7)[0] is not None

    def test_grades_preserve_support_with_only_moderate_shattering(self):
        import seismic_envelope,bmesh
        for style in ('school','deco','glass'):
            with self.subTest(style=style):
                base,site=self.source(style)
                site['seismic_scars']=[self.bay(-1.,'minor'),self.bay(7.,'moderate')]
                changed=seismic_envelope.variant(base,site,17)
                opaque,glass=self.mesh(changed),self.mesh(changed,True)
                self.assertFalse(opaque.validate())
                self.assertFalse(glass.validate())
                self.assertTrue(self.hits(self.mesh(base,True),7.,1.73))
                self.assertTrue(self.hits(glass,-1.,1.73))
                self.assertFalse(self.hits(glass,7.,1.73))
                self.assertTrue(self.hits(glass,3.,1.73))
                for y in (-1.,7.):
                    self.assertTrue(self.hits(opaque,y,.11))
                # The new surface remains stitched to the old facing.
                bm=bmesh.new()
                try:
                    bm.from_mesh(opaque)
                    marks=[f for f in bm.faces if opaque.materials[f.material_index].name.startswith(
                        ('Racking fissure','Kinked sheet','Spalled brick','Exposed aggregate'))]
                    self.assertTrue(marks)
                    self.assertTrue(all(e.is_manifold and e.is_contiguous for f in marks for e in f.edges))
                    self.assertTrue(all(f.normal.x>0 and f.calc_area()>0 for f in marks))
                finally:
                    bm.free()

    def test_replay_with_major_breach_on_same_module(self):
        import seismic_envelope
        base,site=self.source('school')
        site['seismic_scars']=[self.bay(-1.,'minor')]
        site['seismic_openings']=[self.bay(7.,'major')]
        def points(seed):
            changed=seismic_envelope.variant(base,site,seed)
            wall=self.mesh(changed)
            self.assertFalse(self.hits(wall,7.38,.41))
            self.assertTrue(self.hits(wall,-.62,.41))
            return [tuple(v.co) for v in wall.vertices]
        self.assertEqual(points(6),points(6))
        self.assertNotEqual(points(7),points(6))
        self.assertTrue(self.hits(self.mesh(base),7.38,.41))


if __name__=='__main__':
    unittest.main(argv=[__file__])

"""Mesh checks for local wind loads, shared city modules and roof seams."""
from math import pi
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
class Envelope(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import fronts,geo
        geo.init()
        fronts.init()

    @staticmethod
    def site(style='glass',direction=pi):
        return dict(id='test',grade=2,yaw=0.,width=24.,
                    rule=dict(style=style,roof='flat',bays=6),
                    wind_damage=dict(seed='hurricane/test',event='hurricane',region_model=1,
                                     strength=1.,direction=direction,level=3))

    @staticmethod
    def module(part,name,z):
        base=bpy.data.collections.new('Test block')
        ob=bpy.data.objects.new(name,None)
        ob.instance_type='COLLECTION'
        ob.instance_collection=part
        ob.location.z=z
        base.objects.link(ob)
        return base

    def sides(self,style='glass'):
        import fronts,landscape
        wall,shape=('panel3','glass') if style=='glass' else ('brick0','punched')
        part=landscape.template(('storm wall',style),fronts.skin,24,wall,shape,False,0)
        base=self.module(part,'L02 sides',3.6)
        base['wind_points']=[v for y in (-5,-1,3,11) for v in (11.886,y,5.4)]
        base['wind_severities']=[1,2,3,3]
        return base

    @staticmethod
    def mesh(base):
        return next(o.data for o in base.objects[0].instance_collection.objects
                    if not o.get('transparency'))

    @staticmethod
    def vertices(mesh,y=None):
        return [tuple(v.co) for v in mesh.vertices
                if y is None or (v.co.x>11.1 and abs(v.co.y-y)<1.95)]

    @staticmethod
    def sill(mesh,y):
        from mathutils.bvhtree import BVHTree
        tree=BVHTree.FromPolygons([v.co for v in mesh.vertices],[p.vertices for p in mesh.polygons])
        return tree.ray_cast((12.35,y+.32,.115),(-1.,0.,0.),.77)[0] is not None

    def test_mixed_patches_preserve_piers_and_service_bay(self):
        import wind_envelope
        base=self.sides()
        original=self.vertices(self.mesh(base))
        new=base.copy()
        wind_envelope.apply(new,self.site())
        old=self.mesh(base)
        mesh=self.mesh(new)
        self.assertEqual(original,self.vertices(old))
        self.assertEqual(self.vertices(old,-5),self.vertices(mesh,-5))
        self.assertNotEqual(self.vertices(old,-1),self.vertices(mesh,-1))
        self.assertEqual([self.sill(mesh,y) for y in (-5,-1,3,7,11)], [True,True,False,True,True])
        self.assertEqual(new.get('wind_open_bays',0),1)
        self.assertIn(3.,list(new['envelope_points'])[1::3])
        repeat=base.copy()
        wind_envelope.apply(repeat,self.site())
        self.assertEqual(self.vertices(mesh),self.vertices(self.mesh(repeat)))

    def test_masonry_and_minor_hits(self):
        import wind_envelope
        base=self.sides('school')
        wind_envelope.apply(base,self.site('school'))
        self.assertFalse(base.get('wind_open_bays'))
        self.assertTrue(self.sill(self.mesh(base),3))
        base=self.sides()
        base['wind_severities']=[1]*4
        before=self.mesh(base)
        wind_envelope.apply(base,self.site())
        self.assertEqual(before,self.mesh(base))
        self.assertNotIn('envelope_points',base)

    def test_opening_requires_exposed_face_and_significant_load(self):
        import wind_envelope
        for direction,strength in ((0.,1.),(pi,.42)):
            base=self.sides()
            site=self.site(direction=direction)
            site['wind_damage']['strength']=strength
            wind_envelope.apply(base,site)
            self.assertFalse(base.get('wind_open_bays'))
            self.assertTrue(self.sill(self.mesh(base),3))

    def test_bad_cardinality_and_old_plan(self):
        import wind_envelope
        base=self.sides()
        del base['wind_severities']
        site=self.site()
        with self.assertRaises(ValueError):
            wind_envelope.apply(base,site)
        del site['wind_damage']['region_model']
        wind_envelope.apply(base,site)
        self.assertFalse(base.get('wind_open_bays'))

    def test_roof_seam_area_and_sources(self):
        import wind_envelope,landscape,geo
        part=landscape.template(('storm slab',),geo.box,(0,2.75,-.127),(24,19.5,.26),'concrete')
        base=self.module(part,'Roof slab',10.8)
        base['roof_points']=[-10.,-6.95,11.5,10.,-6.95,11.5]
        base['wind_roof_severities']=[1,3]
        roof=base.copy()
        site=self.site(direction=pi/2)
        wind_envelope.apply(roof,site)
        areas=list(roof['wind_cover_areas'])
        self.assertGreaterEqual(len(areas),2)
        self.assertGreater(areas[1],areas[0])
        self.assertEqual(len(areas),roof['wind_cover_regions'])
        self.assertEqual(list(roof['wind_roof_severities'])[:4],[1,3,1,3])
        self.assertEqual(len(roof['roof_points']),3*(2+len(areas)))
        self.assertTrue(all(abs(y+7)<.01 for y in list(roof['roof_points'])[7::3]))
        self.assertTrue(all(abs(z-10.803)<.01 for z in list(roof['roof_points'])[8::3]))
        self.assertLess(sum(areas),24*19.5)
        mesh=self.mesh(roof)
        exposed=sum(p.area for p in mesh.polygons
                    if mesh.materials[p.material_index].name=='Exposed roof board')
        self.assertAlmostEqual(sum(areas),exposed,places=3)
        repeat=base.copy()
        wind_envelope.apply(repeat,site)
        self.assertEqual(self.vertices(mesh),self.vertices(self.mesh(repeat)))


    def test_tornado_groups_required_only_for_adaptive_plans(self):
        import wind_envelope
        base=self.sides()
        site=self.site()
        site['wind_damage'].update(event='tornado',seed='tornado/legacy')
        with self.assertRaises(ValueError):
            wind_envelope.apply(base,site)
        del site['wind_damage']['region_model']
        del base['wind_severities']
        wind_envelope.apply(base,site)
        self.assertGreater(base['wind_open_bays'],0)
        self.assertFalse(self.sill(self.mesh(base),-5))

    def test_tornado_multiple_cores_follow_local_load(self):
        import wind_envelope
        from unittest.mock import patch
        base=self.sides()
        base['wind_points']=[v for y in (-5,-1,3,7) for v in (11.886,y,5.4)]
        base['wind_region_origins']=list(base['wind_points'])
        base['wind_groups']=[0,1,2,3]
        base['wind_severities']=[3,1,2,3]
        site=self.site()
        site['wind_damage'].update(event='tornado',field={},seed='tornado/test')
        def local_flow(b,x,y):
            return dict(wind=1.,direction=pi,track_distance=0.,track_radius=22.)
        close=base.copy()
        with patch('wind_regions.field',side_effect=local_flow):
            wind_envelope.apply(close,site)
        self.assertEqual(close['wind_open_bays'],2)
        self.assertEqual([self.sill(self.mesh(close),y) for y in (-5,-1,3,7)],
                         [False,True,True,False])
        def passing_flow(b,x,y):
            if y<0:return local_flow(b,x,y)
            return dict(wind=.14,direction=.0,track_distance=33.,track_radius=22.)
        crossing=base.copy()
        with patch('wind_regions.field',side_effect=passing_flow):
            wind_envelope.apply(crossing,site)
        self.assertEqual(crossing['wind_open_bays'],1)
        self.assertTrue(self.sill(self.mesh(crossing),7))
        self.assertFalse(self.sill(self.mesh(crossing),-5))

    def test_tornado_opposite_seams_and_slopes(self):
        import wind_envelope,landscape,geo,fronts
        from types import SimpleNamespace
        site=self.site(direction=pi/2)
        site['wind_damage'].update(event='tornado',seed='tornado/roof')
        for roof in ('flat','gable'):
            with self.subTest(roof=roof):
                if roof=='flat':
                    part=landscape.template(('storm slab',),geo.box,(0,2.75,-.127),(24,19.5,.26),'concrete')
                    base=self.module(part,'Roof slab',10.8)
                    front,back=-7.,12.5
                else:
                    m=SimpleNamespace(style='school',roof=roof,finish=1,rhythm=1,hand=1,accent=0)
                    part=landscape.template(('storm slope',),fronts.crown,m,24,False)
                    base=self.module(part,'Roofline',10.8)
                    front,back=-7.23,9.53
                site['rule']['roof']=roof
                base['roof_points']=[-7.5,front,11.5,7.5,back,11.5]
                base['wind_roof_severities']=[3,3]
                variant=base.copy()
                wind_envelope.apply(variant,site)
                centres=list(variant['roof_points'])[7::3]
                self.assertEqual(len(centres),variant['wind_cover_regions'])
                self.assertTrue(any(abs(f-front)<.01 for f in centres))
                self.assertTrue(any(abs(f-back)<.01 for f in centres))
                self.assertEqual(len(centres),len(variant['wind_cover_areas']))
                mesh=self.mesh(variant)
                exposed=sum(p.area for p in mesh.polygons if mesh.materials[p.material_index].name
                            in ('Exposed roof board','Pitched deck felt'))
                self.assertAlmostEqual(sum(variant['wind_cover_areas']),exposed,places=3)

if __name__=='__main__':
    unittest.main(argv=[__file__])

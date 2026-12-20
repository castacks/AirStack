"""Run in Python, or in Blender with -b --factory-startup -P test_seismic_glazing.py."""
import sys
import unittest
from math import pi
from pathlib import Path

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import seismic_glazing as glass

try:
    import bpy
except ImportError:
    bpy=None


class Racking(unittest.TestCase):
    def setUp(self):
        self.site=dict(id='A',asset_grade=2,yaw=0,origin=(4.,9.,20.),rule={},
                       hazard=dict(shaking=.86,response=.84,direction=0.))
        self.sources=[dict(x=4.,y=3.,height=3.4)]
        self.panes=[]
        for i in (-5,-3,-1,1,3,5):
            for z in (1.75,5.):
                for side in (-1,1):
                    self.panes.extend(((i,6.*side,z,0,side,1,1),(6.*side,i,z,side,0,1,1)))

    def choose(self,seed=23,level=3):
        return glass.select(self.panes,self.site,self.sources,seed,level)

    def test_skip_unrelated_sites(self):
        self.assertFalse(self.choose(level=0))
        for site in (dict(self.site,asset_grade=0),dict(self.site,collapse=True)):
            self.assertFalse(glass.select(self.panes,site,self.sources,23,3))
        self.assertFalse(glass.select(self.panes,self.site,[],23,3))
        self.sources[0]['x']+=100
        self.assertFalse(self.choose())

    def test_repeat_seed_and_rotate_about_pad(self):
        chosen=self.choose()
        self.assertTrue(chosen)
        self.assertEqual(chosen[0][3:5],(0,-1))
        self.panes.reverse()
        self.assertEqual(chosen,self.choose())
        # Rotate the source and shaking together, changing terrain elevation.
        self.site.update(yaw=pi/2,origin=(4.,9.,-10.))
        self.site['hazard']['direction']=pi/2
        self.sources[0].update(x=10.,y=9.)
        self.assertEqual(chosen,self.choose())
        self.assertNotEqual(chosen,self.choose(seed=24))

    def test_side_count_and_load_vary(self):
        def run(level):
            return [self.choose(i,level) for i in range(128)]
        major=run(3)
        self.assertEqual({len({p[3:5] for p in group}) for group in major},{1,2,3,4})
        self.assertLessEqual(max(map(len,major)),round(len(self.panes)**.5*1.51))
        self.assertGreater(sum(map(len,major)),sum(map(len,run(2))))
        self.site['hazard']['direction']=pi/2
        self.assertNotEqual(major,run(3))
        self.site['hazard'].update(direction=0.,shaking=.67,response=.68)
        self.assertGreater(sum(map(len,major)),sum(map(len,run(3))))


    def test_glazing_budget_tracks_available_panes_and_retains_legacy_selection(self):
        panes=[(x*.55,-6.,z,0,-1,.5,1.) for x in range(-20,21) for z in range(1,15)]
        full=glass.select(panes,self.site,self.sources,23,3)
        old=glass.select(panes,self.site,self.sources,23,3,adaptive=False)
        self.assertGreater(len(full),14)
        self.assertEqual(old,full[:14])
        self.assertLess(len(glass.select(panes,self.site,self.sources,23,1)),len(full))


@unittest.skipIf(bpy is None,'Requires Blender mesh API')
class GlazingGeometry(unittest.TestCase):
    def test_copy_on_write_contact_and_shard_support(self):
        import geo,hazard_effects
        geo.init()
        geo.getmat('glass')['glazed']=True
        scene=bpy.context.scene
        def instance(name,part,parent):
            ob=bpy.data.objects.new(name,None)
            ob.instance_type='COLLECTION'
            ob.instance_collection=part
            parent.objects.link(ob)
            return ob

        base=bpy.data.collections.new('Original')
        wall=bpy.data.collections.new('Facade')
        contact=bpy.data.collections.new("Shared ('wall', 1)")
        instance('L01 facade',wall,base)
        instance('L01 sides',contact,base)
        # A clear window, a retained triangle and a second non-pane material.
        mesh=bpy.data.meshes.new('Window')
        coords=[(-1,-7,1),(1,-7,1),(1,-7,3),(-1,-7,3)]
        mesh.from_pydata(coords+[(x+3,y,z) for x,y,z in coords]+[(x-3,y,z) for x,y,z in coords],
                         [],[(0,1,2,3),(4,5,6),(8,9,10,11)])
        mesh.materials.append(geo.getmat('glass'))
        mesh.materials.append(geo.getmat('steel'))
        mesh.polygons[2].material_index=1
        panel=bpy.data.objects.new('Glass',mesh)
        panel['transparency']=1.
        wall.objects.link(panel)
        contact.objects.link(panel)
        floor=bpy.data.meshes.new('Floor')
        floor.from_pydata([(-6,-11,.31),(6,-11,.31),(6,0,.31),(-6,0,.31)],[],[(0,1,2,3)])
        base.objects.link(bpy.data.objects.new('Floor',floor))
        owner=instance('Test parcel',base,scene.collection)
        owner['asset_key']='testing'
        owner['id']='A'
        owner.location=(80.,40.,12.)
        b=dict(id='A',kind='Shop',width=12,origin=(80.,40.,12.),yaw=0,asset_grade=2,
               rule={},wall_impacts=[{'wall':1}],hazard=dict(shaking=.87,response=.84,direction=0))
        plan=dict(disaster='earthquake',level=3,seed=23,buildings=[b],
                  sources=[dict(building='A',x=80.,y=33.,height=3.6)])
        hazard_effects.apply(plan)
        self.assertEqual(owner.instance_collection,base)  # Legacy plan
        hazard_effects.apply(dict(plan,seismic_glazing_model=1))
        result=owner.instance_collection
        self.assertNotEqual(result,base)
        self.assertEqual(result['quake_panes'],1)
        self.assertEqual(len(mesh.polygons),3)
        self.assertEqual(result.objects['L01 sides'].instance_collection,contact)
        changed=next(o for o in result.objects if o.name.startswith('L01 facade'))
        altered=changed.instance_collection.objects[0].data
        self.assertGreater(len(altered.polygons),3)
        self.assertFalse(altered.validate())
        self.assertGreater(owner['quake_inside_glass'],0)
        self.assertGreater(owner['quake_outside_glass'],0)
        shards=[v.co.z for ob in geo.parent.objects for v in ob.data.vertices]
        self.assertTrue(shards)
        self.assertGreater(min(shards),12.31)
        self.assertLess(max(shards),12.35)


if __name__=='__main__':
    unittest.main(argv=[__file__])

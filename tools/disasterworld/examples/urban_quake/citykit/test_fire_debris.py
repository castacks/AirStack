"""Blender checks for graded fallout and smoke attached to measured glazing."""
from math import pi
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
try:
    import bpy
except ImportError:
    bpy=None


@unittest.skipIf(bpy is None,'Requires Blender mesh API')
class FireEffects(unittest.TestCase):
    def setUp(self):
        import geo
        geo.init()
        self.part=bpy.data.collections.new('Fire effects source')
        self.addCleanup(bpy.data.collections.remove,self.part,do_unlink=True)
        self.site=dict(id='F',origin=(110.,-75.,.25),height=14.,yaw=pi/2,grade=2,
                       hazard=dict(spread_cost_m=0.),
                       fire_damage=dict(seed='fire/23/F',strength=1.,direction=0.,region_model=1))
        self.owner=self.place(self.site)
        self.sources([(-7.,1.,1),(-3.,.89,1),(7.,.8,1),(17.,.59,1),(31.,1.,0)])

    def place(self,site):
        owner=bpy.data.objects.new('Fire instance',None)
        self.addCleanup(bpy.data.objects.remove,owner,do_unlink=True)
        owner.instance_type='COLLECTION'
        owner.instance_collection=self.part
        owner.location=site['origin']
        owner.rotation_euler.z=site['yaw']
        owner['asset_key']='fixture'
        owner['id']=site['id']
        owner['fire_vent']=[110.,-82.,2.25]
        owner['fire_normal']=[1.,0.]
        bpy.context.scene.collection.objects.link(owner)
        return owner

    def sources(self,spec):
        records=[(x,0.,2.,0.,-1.,heat,flag) for x,heat,flag in spec]
        panes=[(*r[:5],2.,4.) for r in records if r[-1]]
        self.part['fire_region_sources']=[v for r in records for v in r]
        self.part['fire_failed_glazing']=[v for p in panes for v in p]
        self.part['fire_groups']=[i for i,r in enumerate(records) if r[-1]]
        self.part['fire_pane_strengths']=[r[5] for r in records if r[-1]]
        self.part['fire_panes']=self.owner['fire_panes']=len(panes)

    def receiver(self):
        mesh=bpy.data.meshes.new('Floor')
        self.addCleanup(bpy.data.meshes.remove,mesh,do_unlink=True)
        mesh.from_pydata([(-34,-7,0),(34,-7,0),(34,7,0),(-34,7,0)],[],[(0,1,2,3)])
        floor=bpy.data.objects.new('Slab',mesh)
        self.addCleanup(bpy.data.objects.remove,floor,do_unlink=True)
        self.part.objects.link(floor)

    def test_real_plumes_and_fallout_on_rotated_site(self):
        import hazard_effects,geo
        self.receiver()
        plan=dict(disaster='fire',level=3,fire_spread={'ignition':'F'},buildings=[self.site])
        old=geo.parent,geo.local_root,geo.warp
        try:
            group=hazard_effects.apply(plan)
        finally:
            geo.parent,geo.local_root,geo.warp=old
        self.addCleanup(bpy.data.collections.remove,group,do_unlink=True)
        for ob in group.objects:
            self.addCleanup(bpy.data.meshes.remove,ob.data,do_unlink=True)
            self.addCleanup(bpy.data.objects.remove,ob,do_unlink=True)
        self.assertEqual(bpy.context.scene['fire_vents'],1)
        self.assertEqual(bpy.context.scene['fire_plumes'],2)
        self.assertEqual(self.owner['fire_plumes'],2)
        self.assertEqual(sum(bool(o.get('volume_envelope')) for o in group.objects),24)
        self.assertEqual(list(self.owner['fire_vent']),[110.,-82.,2.25])
        self.assertEqual(list(self.owner['fire_plume_sources']),[110.,-82.,2.25,110.,-68.,2.25])
        self.assertGreater(self.owner['fire_inside_glass'],0)
        self.assertGreater(self.owner['fire_outside_glass'],0)
        self.assertGreater(self.owner['fire_loose_ash'],0)

    def test_separated_vents_budget_and_repeat(self):
        import fire_debris
        sites=[]
        placed={}
        for i in range(20):
            b=dict(self.site,id=str(i),origin=(i*42.,0.,0.),hazard=dict(spread_cost_m=i*8.))
            sites.append(b)
            placed[b['id']]=self.place(b)
        plumes=fire_debris.smoke_sources(sites,placed)
        self.assertEqual(plumes,fire_debris.smoke_sources(sites[::-1],placed))
        self.assertEqual(len(plumes),12)
        self.assertEqual(plumes[0][0]['id'],'0')
        self.assertAlmostEqual(plumes[0][2][0],1.)
        self.assertAlmostEqual(plumes[0][2][1],0.,places=6)
        self.assertEqual(len({(p[0]['id'],p[1]) for p in plumes}),12)

    def test_severe_nearby_buildings_use_real_column_separation(self):
        import fire_debris
        self.sources([(0.,1.,1)])
        sites=[dict(self.site,id=str(i),origin=(x,0.,0.),hazard=dict(spread_cost_m=i*6.))
               for i,x in enumerate((0.,9.,21.))]
        placed={b['id']:self.place(b) for b in sites}
        columns=fire_debris.smoke_sources(sites,placed)
        self.assertEqual([s[0]['id'] for s in columns],['0','2'])

    def test_orphan_vent_and_unaligned_heat_rejected(self):
        import fire_debris
        self.part['fire_region_sources'][0]+=1
        with self.assertRaisesRegex(ValueError,'vent without a failed pane'):
            fire_debris.smoke_sources([self.site],{'F':self.owner})
        self.part['fire_pane_strengths']=[.59]
        with self.assertRaisesRegex(ValueError,'inconsistent fire pane'):
            fire_debris.scatter([self.site],{'F':self.owner})

    def test_local_heat_changes_ash_independently_of_glass(self):
        import fire_debris
        self.receiver()
        def fallout(left,right):
            self.sources([(-7.,left,1),(7.,right,1)])
            glass=[]
            ash=[0,0]
            def record(x,y,hit,length,mat,r,shard):
                if shard:glass.append((x,y,length))
                else:ash[int(y>-75.)]+=1
            with patch.object(fire_debris,'_piece',record),patch.object(fire_debris,'_dust'):
                fire_debris.scatter([self.site],{'F':self.owner})
            return glass,ash
        a,counts=fallout(.51,1.)
        b,swapped=fallout(1.,.51)
        self.assertEqual(a,b)
        self.assertEqual(counts,swapped[::-1])
        self.assertGreater(counts[1],3*counts[0])

    def test_legacy_vent_and_soot_only(self):
        import fire_debris
        self.sources([(0.,1.,0)])
        self.assertFalse(fire_debris.smoke_sources([self.site],{'F':self.owner}))
        self.sources([(-7.,1.,1)])
        del self.part['fire_region_sources']
        del self.site['fire_damage']['region_model']
        [(site,point,normal,suffix)]=fire_debris.smoke_sources([self.site],{'F':self.owner})
        self.assertEqual(point,tuple(self.owner['fire_vent']))
        self.assertEqual(normal,tuple(self.owner['fire_normal']))
        self.assertEqual(suffix,'')


if __name__=='__main__':
    unittest.main(argv=[__file__])

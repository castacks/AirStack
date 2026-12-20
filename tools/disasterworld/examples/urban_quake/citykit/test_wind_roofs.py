"""Blender tests exercising the same gable and hip surfaces as the house library."""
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
class PitchedWind(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import architecture,geo,landscape,fronts,finishes
        geo.init()
        architecture.finishes()
        landscape.init()
        fronts.init()
        finishes.building()
        for name in ('Composition shingles test','asphalt roof','zinc'):
            geo.material(name,'#536171')

    def sample(self,width=11,depth=14,seed=23,level=3,direction=0,hip=False,version=1,
               tornado_x=None):
        import landscape,suburb_homes,wind_roofs
        part=landscape.template(('uplift test',width,depth,hip),suburb_homes.roof,
                                width,depth,2.4,'Composition shingles test','white','concrete',hip)
        original=part.objects[0]
        count=len(original.data.polygons)
        result=part.copy()
        info=dict(event='hurricane',strength=(0.,.4,.66,.87)[level],level=level,
                  seed=f'hurricane/{seed}/test',direction=direction,region_model=version)
        site=dict(kind='estate',lot={},grade=1 if level==1 else 2,yaw=0.,wind_damage=info)
        if tornado_x is not None:
            info.update(event='tornado',seed=f'tornado/{seed}/test',strength=(0.,.35,.63,.71)[level],
                        field=dict(disaster='tornado',width=250,depth=250,seed=23,
                                   wind_heading_deg=90.,level=level))
            site['origin']=(tornado_x,0.,0.)
        wind_roofs.apply(result,site)
        self.assertEqual(len(original.data.polygons),count)
        self.assertNotEqual(result.objects[0].data,original.data)
        self.assertFalse(result.objects[0].data.validate())
        if version:
            sizes=list(result['wind_roof_areas'])
            holes=list(result['wind_roof_holes'])
            tiers=list(result['wind_roof_severities'])
            self.assertAlmostEqual(sum(sizes),result['cover_loss_m2'],4)
            self.assertAlmostEqual(sum(holes),result['deck_loss_m2'],4)
            self.assertEqual(len(result['roof_points']),3*len(tiers))
            self.assertEqual(len(tiers),len(sizes))
            self.assertEqual(len(tiers),len(holes))
            self.assertTrue(all(area>0. and 0.<=hole<=area and (hole>0.)==(tier==3)
                                for area,hole,tier in zip(sizes,holes,tiers)))
        return result

    def test_repeat_and_direction(self):
        a=self.sample()
        b=self.sample()
        c=self.sample(direction=3.14159)
        for key in ('roof_points','wind_roof_severities','wind_roof_areas'):
            self.assertEqual(list(a[key]),list(b[key]))
        self.assertNotEqual(list(a['roof_points']),list(c['roof_points']))
        self.assertLess(a['roof_points'][0],0.)
        self.assertGreater(c['roof_points'][-3],0.)

    def test_scale_and_strength(self):
        for hip in (False,True):
            levels=[self.sample(level=l,hip=hip) for l in (1,2,3)]
            loss=[p['cover_loss_m2'] for p in levels]
            self.assertEqual(loss,sorted(loss))
            self.assertFalse(levels[0]['deck_loss_m2'])
            self.assertTrue(levels[-1]['deck_loss_m2'])
            large=self.sample(width=16,depth=30,hip=hip)
            self.assertGreater(len(large['wind_roof_areas']),len(levels[-1]['wind_roof_areas']))
            self.assertGreater(len(large['wind_roof_areas']),3)
            self.assertGreater(len(set(large['wind_roof_severities'])),1)

    def test_actual_launch_areas(self):
        import wind
        part = self.sample()
        lot = dict(seed=1019,w=26.,d=36.,setback=7.)
        b = dict(id='test',origin=(0.,0.,0.),yaw=.3,lot=lot,kind='estate',
                 wind_damage=dict(seed='test',region_model=1,direction=.3,event='hurricane',strength=.87))
        sources = list(wind.fragments(b,[],part['wind_roof'],part['roof_origin'],
                                      part['roof_points'],heavy=True,measured=part))
        self.assertEqual(len(sources),len(part['wind_roof_areas']))
        for src,size,hole in zip(sources,part['wind_roof_areas'],part['wind_roof_holes']):
            self.assertAlmostEqual(src['cover_m2'],size)
            self.assertEqual(src['material'],'timber' if hole else 'shingle')

    def test_legacy_plan(self):
        p=self.sample(version=None)
        self.assertNotIn('wind_roof_areas',p)
        self.assertTrue(p['cover_loss_m2'])
        p=self.sample(version=None,tornado_x=12)
        self.assertNotIn('wind_roof_areas',p)
        self.assertTrue(p['cover_loss_m2'])

    def test_curved_track(self):
        import wind_regions
        # Long roof across a narrow track. Move the same building between
        # the two flanks without moving the storm or changing material seeds.
        a=self.sample(width=34,tornado_x=-2,level=1)
        b=self.sample(width=34,tornado_x=27,level=1)
        self.assertGreater(min(list(a['roof_points'])[::3]),-8.)
        self.assertLess(max(list(b['roof_points'])[::3]),8.)
        c=self.sample(width=34,tornado_x=-2,level=3)
        d=self.sample(width=34,tornado_x=-2,level=3)
        self.assertEqual(list(c['roof_points']),list(d['roof_points']))
        self.assertGreater(c['cover_loss_m2'],a['cover_loss_m2'])
        self.assertGreater(len(c['wind_roof_areas']),len(a['wind_roof_areas']))
        self.assertGreater(wind_regions.metrics(c)['wind_roof_major'],0)

    def test_structural_release(self):
        import geo,landscape,suburb_homes,wind_assets,wind_regions
        def dwelling():
            with geo.frame((0,7,0)):
                suburb_homes.draw('estate',1019,0)
        base=landscape.template('tornado dwelling',dwelling)
        for seed,strength,condition in ((0,.91,'roof removed'),(4,.96,'wall failure'),(8,1.,'slab')):
            hazard=dict(wind=strength,direction=0.,track_distance=0.,track_radius=32.)
            info=dict(event='tornado',region_model=1,level=3,strength=strength,direction=0.,
                      seed=f'tornado/{seed}/test')
            site=dict(kind='estate',id='test',lot=dict(seed=1019,w=26.,d=36.,setback=7.),
                      x=0.,y=7.,origin=(0.,0.,0.),height=9.,depth=14.,grade=2,
                      yaw=0.,wind_damage=info,hazard=hazard)
            part=wind_assets.variant(base,site)
            self.assertEqual(condition,part['wind_structure'])
            self.assertEqual(wind_regions.metrics(part)['wind_roof_major'],2)
            self.assertAlmostEqual(sum(part['wind_roof_areas']),part['cover_loss_m2'],4)
            self.assertEqual(list(part['wind_roof_holes']),list(part['wind_roof_areas']))
            if condition=='slab':
                self.assertEqual(part['wind_panes'],0)
            else:
                self.assertGreater(part['wind_panes'],0)
                if condition=='wall failure':
                    self.assertLess(max(list(part['wind_points'])[2::3]),suburb_homes.SILL+suburb_homes.FLOOR)


if __name__=='__main__':
    result=unittest.TextTestRunner().run(unittest.defaultTestLoader.loadTestsFromTestCase(PitchedWind))
    if not result.wasSuccessful():raise RuntimeError('Roof regression')

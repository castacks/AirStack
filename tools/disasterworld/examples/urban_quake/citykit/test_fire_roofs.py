"""Check attic mesh coverage using the original pitched-house roof builder."""
import sys
import unittest
from pathlib import Path

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
try:
    import bpy
except ImportError:
    bpy=None


@unittest.skipIf(bpy is None,'Requires Blender mesh API')
class AtticFire(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import geo
        geo.init()
        for name in ('Composition shingles attic','asphalt roof','zinc'):
            geo.material(name,'#536171')

    @staticmethod
    def vent(side=-1,y=-2.5,z=4.9,**overrides):
        from mathutils import Vector
        params=dict(width=4.1,rise=5.5,draft=.05,strength=.89,major=True,
                    normal=(side,0),level=3)
        params.update(overrides)
        return Vector((side*5.5,y,z)),params

    @staticmethod
    def area(mesh,names):
        indices={i for i,m in enumerate(mesh.materials) if m.name in names}
        return sum(p.area for p in mesh.polygons if p.material_index in indices and p.normal.z>.6)

    def burn(self,vents,hip=False,legacy=False,seed='fire/23/house',burnout=False):
        import fire_roofs,geo,landscape,suburb_homes
        def draw():
            with geo.frame((0,0,6.31)):
                suburb_homes.roof(11.,14.,2.4,'Composition shingles attic','white','concrete',hip)
        stock=landscape.template(('attic test',hip),draw)
        original=stock.objects[0].data
        panels=len(original.polygons)
        result=stock.copy()
        site=dict(kind='estate',fire_damage=dict(seed=seed,burnout=burnout))
        p,spec=vents[0]
        fire_roofs.apply(result,site,p,spec['normal'],spec,regions=None if legacy else vents)
        self.assertEqual(len(original.polygons),panels)
        mesh=result.objects[0].data
        loss=result.get('fire_roof_loss_m2',0.)
        soot=result.get('fire_roof_scorched_m2',0.)
        if loss or soot:
            self.assertIsNot(mesh,original)
            self.assertFalse(mesh.validate())
            stock_area=self.area(original,{'Composition shingles attic'})
            clean=self.area(mesh,{'Composition shingles attic'})
            marked=self.area(mesh,{'Scorched shingles','Burned decking'})
            self.assertAlmostEqual(stock_area-clean-marked,loss,delta=.002)
            self.assertAlmostEqual(marked,soot,delta=.002)
        else:
            self.assertEqual(mesh,original)
        return loss,soot

    def test_union_and_repeat(self):
        a,b,c=self.vent(),self.vent(y=-1.3),self.vent(1,y=3.)
        for hip in (False,True):
            first=self.burn([a],hip)
            self.assertGreater(first[0],0.)
            self.assertEqual(first,self.burn([a,a],hip))
            overlap=self.burn([a,b],hip)
            self.assertGreater(overlap[0],first[0])
            self.assertLess(overlap[0],first[0]+self.burn([b],hip)[0])
            both=self.burn([a,c],hip)
            self.assertAlmostEqual(both[0],first[0]+self.burn([c],hip)[0],delta=.002)
            self.assertEqual(both,self.burn([c,a],hip))
            self.assertNotEqual(both,self.burn([a,c],hip,seed='fire/42/house'))

    def test_reach_and_severity(self):
        short=self.vent(z=1.75,width=18.,rise=3.5)
        self.assertEqual(self.burn([short]),(0.,0.))
        self.assertEqual(self.burn([self.vent(z=10.)]),(0.,0.))
        self.assertEqual(self.burn([self.vent()],burnout=True),(0.,0.))
        exposed=self.vent(1,2.3)
        self.assertEqual(self.burn([short,exposed]),self.burn([exposed]))
        scorch=self.vent(major=False,strength=.61)
        loss,marked=self.burn([scorch])
        self.assertEqual(loss,0.)
        self.assertGreater(marked,0.)
        self.assertAlmostEqual(self.burn([scorch,exposed])[0],self.burn([exposed])[0],delta=.002)
        self.assertLess(self.burn([self.vent(level=2)])[0],self.burn([self.vent()])[0])

    def test_legacy_vent(self):
        self.assertGreater(self.burn([self.vent()],legacy=True)[0],0.)
        self.assertEqual(self.burn([self.vent(major=False)],legacy=True),(0.,0.))

    def test_cut_preserves_soot_coordinates(self):
        import fire_roofs,geo,landscape,suburb_homes
        def draw():
            with geo.frame((0,0,6.31)):
                suburb_homes.roof(11.,14.,2.4,'Composition shingles attic','white','concrete')
        stock=landscape.template('attic soot attributes',draw)
        result=stock.copy()
        mesh=stock.objects[0].data
        for layer,domain in (('Room heat','POINT'),('Rising soot','CORNER')):
            attr=mesh.attributes.new(layer,'FLOAT_VECTOR',domain)
            for value in attr.data:
                value.vector=(.25,.5,4.)
        a,b=self.vent(),self.vent(1,2.)
        site=dict(kind='estate',fire_damage=dict(seed='soot'))
        fire_roofs.apply(result,site,a[0],a[1]['normal'],a[1],regions=[a,b])
        mesh=result.objects[0].data
        self.assertGreater(result['fire_roof_loss_m2'],0.)
        for poly in mesh.polygons:
            if mesh.materials[poly.material_index].name!='Composition shingles attic':
                continue
            for i,j in zip(poly.vertices,poly.loop_indices):
                self.assertAlmostEqual(mesh.attributes['Room heat'].data[i].vector.z,4.,4)
                self.assertAlmostEqual(mesh.attributes['Rising soot'].data[j].vector.z,4.,4)


if __name__=='__main__':
    result=unittest.TextTestRunner().run(unittest.defaultTestLoader.loadTestsFromTestCase(AtticFire))
    if not result.wasSuccessful():raise RuntimeError('Attic mesh regression')

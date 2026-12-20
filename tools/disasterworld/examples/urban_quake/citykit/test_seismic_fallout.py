"""Run directly in Python or in Blender with -b --factory-startup -P."""
import sys
import unittest
from math import cos, sin, pi
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent)]
import seismic_fallout as fallout

try:
    import bpy
except ImportError:
    bpy = None


def source(**overrides):
    src = dict(key='A/infill/1/3', x=90., y=90., z=11., angle=0., width=3.4,
               height=7.2, reach=3.3, mesh_reach=3.3, face=1, floors=[2],
               secondary_bay=True, material='brick')
    return dict(src, **overrides)


class Fallout(unittest.TestCase):
    def test_seed_material_and_column(self):
        def sample(seed=21, **kwargs):
            return list(fallout._pieces(source(**kwargs),seed))

        brick = sample()
        self.assertEqual(brick,sample())
        self.assertNotEqual(brick,sample(22))
        self.assertNotEqual(brick,sample(key='B/infill/1/3'))
        self.assertGreater(sum(x<91.65 for _,x,*_ in brick),.55*len(brick))
        self.assertGreater(max(x for _,x,*_ in brick),93.)
        self.assertIn('Clay spall',{p[4] for p in brick})
        self.assertIn('Cement spall',{p[4] for p in sample(material='concrete')})
        curtain = {p[4] for p in sample(material='glass')}
        self.assertEqual(curtain,{'Glazing flake','Frosted flake','Steel sash','Alloy sash'})
        stack = sample(floors=[1,2])
        self.assertGreater(len(stack),len(brick))
        self.assertEqual({round(p[3],2) for p in stack},{3.05,6.65})

    def test_moderate_glass_loss_does_not_emit_large_frames_or_masonry(self):
        small=list(fallout._pieces(source(material='glass',severity='moderate'),27))
        major=list(fallout._pieces(source(material='glass',severity='major'),27))
        self.assertTrue(small)
        self.assertLess(len(small),len(major))
        self.assertEqual({p[4] for p in small},{'Glazing flake','Frosted flake'})

    def test_rotated_clipped_fan_includes_whole_pieces(self):
        for angle in (-pi/2,0.,.673,pi):
            src = source(angle=angle,blocked_by='B',reach=.91,mesh_reach=.91)
            pieces = list(fallout._pieces(src,33))
            self.assertTrue(pieces)
            for _,x,y,_,_,offsets in pieces:
                for dx,dy,_ in offsets:
                    u,v = x+dx-src['x'], y+dy-src['y']
                    depth = u*cos(angle)+v*sin(angle)
                    lateral = v*cos(angle)-u*sin(angle)
                    self.assertGreaterEqual(depth,.14)
                    self.assertLess(depth,src['reach'])
                    self.assertLess(abs(lateral),src['width']/2+.15*depth)

    def test_existing_piles_not_duplicated(self):
        self.assertEqual(fallout.scatter(dict(sources=[source(secondary_bay=False)]),None),0)

    @unittest.skipIf(bpy is None,'Requires Blender')
    def test_actual_grade_and_car_roof_receive_fragments(self):
        import geo
        def ground(x,y):
            return 11.+.08*(x-90.)-.05*(y-90.)

        geo.start('Receivers')
        for x0,x1,height in ((89.,95.,ground),(91.,92.,lambda x,y:12.5)):
            points = [(x,y,height(x,y)) for x,y in ((x0,87),(x1,87),(x1,93),(x0,93))]
            geo.poly(points,[(0,1,2,3)],'#aaaaaa')
        geo.flush()
        scene = dict(seed=21,sources=[source(building='A'),source(key='B',x=200.)],
                     buildings=[dict(id='A',rule=dict(finish=4))])
        n = fallout.scatter(scene,ground)
        self.assertGreater(n,60)
        self.assertEqual(n,bpy.context.scene['quake_fallout_pieces'])
        points = [v.co for ob in geo.parent.objects for v in ob.data.vertices]
        self.assertTrue(all(90.14<=p.x<=93.3 for p in points))
        offsets = [p.z-ground(p.x,p.y) for p in points]
        self.assertAlmostEqual(min(offsets),0.,places=4)
        self.assertTrue(any(.15<z<.5 for z in offsets))
        self.assertTrue(any(91.<p.x<92. and abs(p.z-12.5)<1e-4 for p in points))
        self.assertIn('Clay spall 4',{m.name for ob in geo.parent.objects for m in ob.data.materials})
        for ob in geo.parent.objects:
            self.assertFalse(ob.data.validate())


if __name__=='__main__':
    unittest.main(argv=[__file__])

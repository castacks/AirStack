"""Excavation tests without Blender or the asset library."""
import math
import unittest

try:
    import numpy as np
except ImportError:
    np=None

from terrain import Surface
from yard_ground import cut_ground,PoolGrade


@unittest.skipIf(np is None,'Terrain clipping requires NumPy')
class PoolGround(unittest.TestCase):
    def test_rotated_excavations_cross_tiles(self):
        # Each flat span can be much wider than a pool, even when none of
        # its vertices lies in the excavation. Both pools cross tile edges.
        c,s=math.cos(.69),math.sin(.69)
        holes=[(0,0,c,s,3,4),(28,0,1,0,3,4)]
        total=0
        for lo,hi in ((-16,0),(0,28),(28,55)):
            x=np.array([lo,hi,hi,lo])
            y=np.array([-9,-9,9,9])
            xyz=np.column_stack((x,y,.13*x-.17*y))
            tri=np.array([[0,1,2],[0,2,3]],dtype=np.int32)
            pts,faces=cut_ground(xyz,tri,holes)
            np.testing.assert_allclose(pts[:,2],pts[:,0]*.13-pts[:,1]*.17,atol=1e-9)
            a,b,d=pts[faces].transpose(1,0,2)
            area=.5*np.cross(b-a,d-a)[:,2]
            self.assertTrue(np.all(area>0))
            total+=area.sum()
            for x,y,c,s,w,h in holes:
                u,v=pts[:,0]-x,pts[:,1]-y
                self.assertFalse(((abs(c*u+s*v)<w-1e-8)&(abs(c*v-s*u)<h-1e-8)).any())
        self.assertAlmostEqual(total,71*18-2*6*8,places=7)

    def test_level_deck_and_unchanged_fence(self):
        site=dict(id='test',kind='colonial',origin=[0.,-17.5,0.],yaw=0.,
                  width=14.,depth=15.,lot=dict(w=21.,d=35.,setback=7.8,seed=1078))
        surface=Surface(dict(width=60.,depth=60.,locality='suburban',roads=[],buildings=[site],
                            terrain=dict(version=1,terms=[[.005,-.002,0,13.6]],
                                         pads=[[0.,0.,1.,0.,10.5,17.5,0.]])))
        base=surface.fronts['test']
        for side in (-1,1):
            g=PoolGrade(base,side*5.87,30.16)
            x,y=np.meshgrid(np.linspace(-3,3,17)+g.px,np.linspace(-4,4,19)+g.py)
            np.testing.assert_allclose(g.offset(x,y),g.deck,atol=1e-8)
            self.assertGreater(np.ptp(base.offset(x,y)),.01)
            np.testing.assert_allclose(g.offset(x,34.83),base.offset(x,34.83))
            np.testing.assert_allclose(g.offset(side*10.33,y),base.offset(side*10.33,y))
            self.assertEqual(g.offset(2.3*side,26.55),0.)
            tank=PoolGrade(base,side*5.87,30.16,tank=True)
            theta=np.linspace(0,2*math.pi,97)
            np.testing.assert_allclose(tank.offset(tank.px+2.55*np.cos(theta),
                                                   tank.py+2.55*np.sin(theta)),tank.deck)
            for u in (-.24,.24):
                self.assertAlmostEqual(tank.offset(tank.px+u,tank.py-3.12),tank.deck)
            np.testing.assert_allclose(tank.offset(x,34.83),base.offset(x,34.83))
            np.testing.assert_allclose(tank.offset(side*10.33,y),base.offset(side*10.33,y))
            self.assertEqual(tank.offset(2.3*side,26.55),0.)

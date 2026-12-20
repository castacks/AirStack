"""Checks for the shared pavement and doors of the urban kit."""
import unittest
from math import cos,sin

import terrain
import urban_grading
import world_plan,wind

try:
    import numpy as np
except ImportError:
    np=None


@unittest.skipIf(np is None,'Grid checks require NumPy')
class UrbanGrade(unittest.TestCase):
    def test_landings_and_floor_clearance(self):
        # Noninteger bounds put walls between terrain grid lines. The two
        # orientations also reverse the diagonals of the local pavement.
        for width,depth in ((160,160),(242.35,243.8)):
            d=world_plan.create('urban',width,depth,'earthquake',0,23,1,profile='hilly')
            s=terrain.Surface(d)
            self.assertTrue(s.service_steps)
            for b in d['buildings']:
                x,y,z=b['origin']
                c,t=cos(b['yaw']),sin(b['yaw'])
                def h(u,v):
                    return s.sample(x+c*u-t*v,y+t*u+c*v)-z
                a=b['width']/2
                U,V=np.linspace(-a,a,40),np.linspace(-7,17,40)
                for k in (h(U,-7),h(U,17),h(-a,V),h(a,V)):
                    self.assertLess(max(k),.002)
                u=np.linspace(-1.15,1.15,8)
                np.testing.assert_allclose(h(u,-7.28),0.,atol=.001)
                drop=s.service_steps.get(b['id'],0.)
                np.testing.assert_allclose(h(u,17.28),-drop,atol=.001)
                if drop:
                    n,run,rise=urban_grading.steps(drop)
                    self.assertAlmostEqual(n*rise,drop)
                    self.assertLess(run+2.24,a)
                    self.assertAlmostEqual(h(run+1.64,18.22),-drop,places=4)

    def test_rear_lane(self):
        d=world_plan.create('urban',160,160,'earthquake',0,23,1,profile='hilly')
        s=terrain.Surface(d)
        # The two street entrances differ by 2.68 m. The upper door's
        # service stair takes the excess beyond the lane's design grade.
        high,low='U0001-0000/1','U0001-0000/3'
        self.assertNotIn(low,s.service_steps)
        self.assertAlmostEqual(s(46,-25)-s(34,-25),1.04,places=4)
        self.assertAlmostEqual(s(70,-25)-s(46,-25),s.service_steps[high],places=4)
        ground=wind._support(d,s)
        n,run,rise=urban_grading.steps(s.service_steps[high])
        z=s(70,-25)
        self.assertAlmostEqual(ground(45,-25),z+.005,places=4)
        for i in range(n-1):
            y=-25+1.34+.284*(i+.5)
            self.assertAlmostEqual(ground(45,y),z+.008-(i+1)*rise,places=4)
        self.assertAlmostEqual(ground(45,-25+run+1.68),z+.005-n*rise,places=4)
        # The disaster and building order must not move the steps.
        other=world_plan.create('urban',160,160,'earthquake',3,23,1,profile='hilly')
        other['buildings'].reverse()
        other['terrain']['pads'].reverse()
        after=terrain.Surface(other)
        self.assertEqual(s.service_steps,after.service_steps)
        np.testing.assert_array_equal(s.h,after.h)

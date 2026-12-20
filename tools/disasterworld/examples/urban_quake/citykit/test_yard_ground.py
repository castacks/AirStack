"""Heights at the transition from private turf to common soil and roads."""
import unittest
from math import cos,sin
try:
    import numpy as np
except ImportError:
    np=None
from yard_ground import FlatGround


@unittest.skipIf(np is None,'Grid sampling needs NumPy')
class FlatSoil(unittest.TestCase):
    def test_road_and_cul_de_sac(self):
        # A diagonal street also exercises the fractional cell interpolation.
        p={'width':152.3, 'depth':100.5, 'buildings':[], 'roads':[
            {'pts':[(-60,-30),(40,20)],'width':8,'ends':[False,True]}]}
        s=FlatGround(p)
        u=np.linspace(-55.,13.,96)
        for y in (-3.98,0.,3.98):
            X=u-y/5**.5
            Y=u*.5+y*2/5**.5
            self.assertLess(s.sample(X,Y).max(),-.12)
            np.testing.assert_allclose(s.sample(X,Y), [s(x,y) for x,y in zip(X,Y)])
        for a in np.linspace(0,6.28,67):
            self.assertLess(s(40+14.63*cos(a),20+14.63*sin(a)),-.12)
        self.assertAlmostEqual(s(-25.,30.),.007)

    def test_between_houses(self):
        # House lawns end at +9 mm, while a commercial lawn is only +4 mm.
        p={'width':120,'depth':80,'roads':[],'buildings':[
           dict(origin=[-10,0,0],yaw=0,lot=dict(w=19,d=28,setback=6)),
           dict(origin=[10,0,0],yaw=0,lot=dict(w=19,d=28,setback=6)),
           dict(origin=[38,-15,0],yaw=.1,lot=dict(w=26,d=28,setback=0))]}
        s=FlatGround(p)
        self.assertTrue(0<.009-s(0,13)<.003)
        self.assertLess(s(38,-5),.004)

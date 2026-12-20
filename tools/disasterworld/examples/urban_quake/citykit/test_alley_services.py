"""Rear service cables depend on the actual buildings on both sides."""
from math import pi
import unittest

from alley_services import spans


class Services(unittest.TestCase):
    def setUp(self):
        self.block=dict(id='U0001-0000',design=4,x=40,y=-40,angle=pi/2)
        self.pair={1:dict(height=7.2,origin=(63,-25,3),asset_grade=2),
                   3:dict(height=14.4,origin=(17,-25,0),asset_grade=0)}

    def test_missing_anchors(self):
        for pair in ({1:self.pair[1]},
                     {**self.pair,1:dict(self.pair[1],collapse=True)},
                     {**self.pair,3:dict(self.pair[3],height=3.6)}):
            self.assertEqual(list(spans(self.block,pair,True,None)),[])

    def test_rotated_slope(self):
        def ground(x,y):
            self.assertTrue(-24<y<-22)
            return max(0.,(x-34)/6)
        before=list(spans(self.block,self.pair,False,ground))
        after=list(spans(self.block,self.pair,True,ground))
        self.assertEqual(after,list(spans(self.block,self.pair,True,ground)))
        (ends,cables),=after
        self.assertEqual(ends,before[0][0])
        self.assertEqual(len(cables),3)
        self.assertLess(cables[0][8][2],before[0][1][0][8][2])
        for (x,y,z),slot,sign in zip(ends,(1,3),(1,-1)):
            X,Y,Z=self.pair[slot]['origin']
            self.assertAlmostEqual((X-(40-y))*sign,17.1)
            self.assertLess(abs((-40+x)-Y-2),.17)
            self.assertAlmostEqual(z-Z,6.76)
        for cable in cables:
            for x,y,z in cable:
                self.assertGreaterEqual(z-ground(40-y,x-40),4.5)

    def test_no_clearance(self):
        self.assertFalse(list(spans(self.block,self.pair,True,lambda x,y:4.)))

    def test_rising_lane_limits_sag(self):
        def ground(x,y):
            return 3*(1-min(1,abs(x-40)/6))
        (ends,cables),=list(spans(self.block,self.pair,True,ground))
        self.assertAlmostEqual(cables[-1][8][2],ground(40,-23)+4.5)

if __name__=='__main__':unittest.main()

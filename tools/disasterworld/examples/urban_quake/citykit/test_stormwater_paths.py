"""Portable checks for drainage connections and the visible extent of flooding."""
import unittest

import stormwater
import world_plan


class StormwaterPaths(unittest.TestCase):
    def test_turnaround(self):
        road=dict(id=2,pts=[(-30.,0.),(0.,0.)],width=8.,ends=[False,True])
        plan=dict(roads=[road],width=90.,depth=45.)
        grid,margin=stormwater.street_grid(plan)
        # Only the true dead end gets a full 14.64 m pavement disc.
        self.assertGreater(margin[0,9],0)
        self.assertLess(margin[0,10],0)
        self.assertAlmostEqual(grid[0,9],-.115)
        self.assertNotIn((-20,9),grid)

    def test_water_below_the_curb(self):
        # An older fill crossed an elevated curb and put standing water at
        # the duplex door in this scene even with only 9 cm in the street.
        for locality in ('suburban','urban'):
            plan=world_plan.create(locality,200,200,'hurricane',1,23,1,profile='hilly')
            self.assertLessEqual(plan['stormwater']['max_depth_m'],.10)
            self.assertTrue(plan['stormwater']['surfaces'])
            self.assertTrue(all(b['hazard']['frontage_depth_m']==0 for b in plan['buildings']))
            self.assertFalse(plan['stormwater']['backwater_stages'])

    def test_water_cannot_pass_under_raised_floor(self):
        # Span the width of a narrow map with a foundation. The only
        # route from the west inlet to the east is across this floor.
        def flooded(floor):
            b=dict(origin=[0,0,floor],yaw=0,width=12.)
            t=dict(profile='rolling',terms=[],pads=[[0,5,1,0,6,12,floor]])
            plan=dict(locality='urban',level=3,width=60,depth=12,seed=8,terrain=t,buildings=[b])
            bodies=stormwater._overbank(plan,{(-12,0):-.15})
            return any(tile[0][0]<=15<=tile[2][0] and tile[0][1]<=0<=tile[2][1]
                       for tiles,_ in bodies.values() for tile in tiles)
        self.assertTrue(flooded(.2))
        self.assertFalse(flooded(3.))

    def test_clipped_shallows_keep_positive_area(self):
        # The shoreline passes within 0.05 mm of a vertex here. Rounding
        # used to leave coincident corners in the exported triangle fan.
        plan=world_plan.create('urban',210,210,'hurricane',1,3,1,profile='flat')
        sheets=plan['stormwater']['surfaces']
        self.assertTrue(sheets)
        for sheet in sheets:
            for poly in sheet['polygons']:
                self.assertGreaterEqual(len(poly),3)
                x,y=poly[0]
                for (a,b),(c,d) in zip(poly[1:],poly[2:]):
                    self.assertGreater((a-x)*(d-y)-(b-y)*(c-x),0.)

"""Regression checks for active fire, wind losses and dry refuges in direct placement."""
from random import Random
import unittest

from survivors import hazard_sites


def site(event, state, load, **building):
    entry = dict(disaster=event, state=state, load=load)
    entry['eligible_load'] = hazard_sites.destinations(building,entry)
    return entry


def locations(entry, debris=False):
    return {hazard_sites.location(entry,Random(i),debris) for i in range(100)}


class HazardSites(unittest.TestCase):
    def test_hurricane_refuge_has_to_be_dry(self):
        loss = site('hurricane','deep',[1,2,3],hazard={'floor_depth_m':4.})
        self.assertEqual(loss['eligible_load'],[0,0,3])
        self.assertEqual(loss['load'],[1,2,3])
        self.assertEqual(locations(loss), {('upper_refuge',3),('dry_exit',0)})
        low = site('hurricane','shallow',[1],hazard={'floor_depth_m':.15})
        self.assertEqual(locations(low),{('dry_exit',0)})

    def test_tornado_does_not_invent_debris_or_destroyed_interiors(self):
        swept = site('tornado','slab',[1,1])
        self.assertEqual(locations(swept),{None})
        self.assertEqual(locations(swept,True),{('debris_edge',0)})
        upper_lost = site('tornado','major',[1,1],wind_structure='wall failure')
        self.assertEqual(upper_lost['eligible_load'],[1,0])
        self.assertNotIn(('debris_edge',0),locations(upper_lost))
        self.assertNotIn(('room',2),locations(upper_lost,True))

    def test_fire_exits_and_occupied_floors(self):
        self.assertEqual(locations(site('fire','burnout',[3,2])),{('exit_apron',0)})
        office = locations(site('fire','affected',[0,8,0]))
        self.assertIn(('room',2),office)
        self.assertNotIn(('door',1),office)
        self.assertNotIn(('window',3),office)

    def test_fire_openings_and_field(self):
        hot = hazard_sites.heat_exclusion([(-.1,-.2,4.)],lambda x,y,z: (.4,'site',0.) if x>10 else None)
        self.assertTrue(hot((.5,0,4.)))
        self.assertFalse(hot((.5,0,7.)))
        self.assertTrue(hot((11.,22.,1.)))
        self.assertFalse(hot((1.,2.,1.)))

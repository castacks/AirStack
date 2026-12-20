"""Portable regressions for the seeded fire plan and sparse surface solver."""
from math import pi
import unittest

import fire_ground
import world_plan


def house(x,wind=0.,parent=None):
    return dict(id=str(x),origin=[x,0,0],width=10,yaw=0.,kind='cottage',
                fire_damage=dict(direction=wind,strength=.96,burnout=True,
                                 transfer='ember' if parent else 'origin',
                                 spread_from=parent))


def field(buildings,roads=(),seed=51,surface=None):
    front=fire_ground.prepare(dict(buildings=buildings,roads=roads,seed=seed),surface)
    front.ignite(front._planned())
    return front


class FirePaths(unittest.TestCase):
    def test_direction_grade_and_seed(self):
        def center(front):
            return sum(x for x,y in front.values)/len(front.values)
        east=field([house(0)])
        self.assertGreater(center(east),0)
        self.assertLess(center(field([house(0,pi)])),0)
        self.assertGreater(center(field([house(0)],surface=lambda x,y:.2*x)),center(east))
        self.assertLess(center(field([house(0)],surface=lambda x,y:-.2*x)),center(east))
        self.assertEqual(east.values,field([house(0)]).values)
        self.assertNotEqual(east.values,field([house(0)],seed=52).values)

    def test_paved_break_and_separate_ignition(self):
        road=dict(pts=[(0,-50),(0,50)],width=8.)
        a,b=house(-16),house(16,parent='-16')
        self.assertTrue(all(x<-4 for x,y in field([a],[road]).values))
        both=field([a,b],[road])
        self.assertEqual(both.values,field([b,a],[road]).values)
        self.assertFalse(any(abs(x)<=4 for x,y in both.values))
        self.assertIsNone(fire_ground.exposure(both,3.9,5,0))
        # The parent is outside this crop. The local incident is preserved.
        other={(x,y):v for (x,y),v in both.values.items() if x>4}
        self.assertTrue(other)
        self.assertEqual(other,field([b],[road]).values)

    def test_facing_wall_and_fence_fuel(self):
        site=house(0)
        site['fire_damage'].update(burnout=False,local_focus=[5,5],normal=[1,0])
        lone=field([site])
        self.assertTrue(lone.values)
        self.assertFalse(any(x<0 for x,y in lone.values))
        front=fire_ground.prepare(dict(buildings=[site],roads=[],seed=51))
        front.fuels.add(20,5,1,0,15,.62,1.36)
        front.ignite(front._planned())
        self.assertGreater(max(x for x,y in front.values if y==5),
                           max(x for x,y in lone.values if y==5))

    def test_transfer_provenance(self):
        previous={}
        for level in (1,2,3):
            plan=world_plan.create('suburban',1000,1000,'fire',level,23,1,profile='hilly')
            routes={b['id']:(f['spread_from'],f['transfer']) for b in plan['buildings']
                    if (f:=b.get('fire_damage'))}
            self.assertEqual(routes[plan['fire_spread']['ignition']],(None,'origin'))
            self.assertTrue(previous.items()<=routes.items())
            previous=routes
        self.assertEqual({k for _,k in routes.values()},{'origin','radiation','ember','surface'})
        self.assertEqual(routes['0.0/S01-0123'],('0.0/S01-0001','ember'))

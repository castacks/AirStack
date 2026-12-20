"""Building-scale fire growth, independent of the Blender installation."""
from collections import Counter
from math import hypot
import unittest

import fire_regions as fire


def site(seed=4,level=3,floors=9):
    return dict(width=27,height=floors*3.6,grade=1 if level==1 else 2,yaw=0,
                fire_damage=dict(level=level,strength=(0.,.54,.87,1.)[level],
                                 direction=.4,seed=f'fire/{seed}/A'))


start=(0.,-7.,1.7,0,-1)


def bays(floors):
    return [(float(x),-7.,k*3.6+1.7,0,-1) for x in range(-12,13,3) for k in range(floors)]


class FireRegions(unittest.TestCase):
    def test_stable_growth_and_real_parents(self):
        samples=bays(9)
        b=site()
        growth=fire.grow(b,start,samples)
        self.assertEqual(growth,fire.grow(b,start,samples[::-1]+samples))
        self.assertNotEqual(growth,fire.grow(site(6),start,samples))
        for i,(p,h,parent) in enumerate(growth):
            self.assertIn(p,samples)
            if i==0:
                self.assertEqual(parent,-1)
                continue
            self.assertTrue(0<=parent<i)
            q,prior,_=growth[parent]
            self.assertGreaterEqual(prior,.50)
            self.assertGreaterEqual(p[2],q[2])
            self.assertLessEqual(p[2]-q[2],4.85)
            self.assertLessEqual(hypot(p[0]-q[0],p[1]-q[1]),6.35)
            self.assertTrue(all(hypot(*(p[j]-a[j] for j in range(3)))>=2.78
                                for a,_,_ in growth[:i]))

    def test_severity_and_size_change_reachable_count(self):
        def sample(level,floors):
            points=bays(floors)
            return Counter(fire.grade(h) for seed in range(25)
                           for _,h,_ in fire.grow(site(seed,level,floors),start,points))
        a,b,c=[sample(level,9) for level in (1,2,3)]
        self.assertLess(sum(a.values()),sum(b.values()))
        self.assertLess(sum(b.values()),sum(c.values()))
        self.assertNotIn(3,a)
        self.assertSetEqual(set(c),{1,2,3})
        self.assertGreater(sum(c.values()),3*25)
        self.assertGreater(sum(c.values()),sum(sample(3,1).values()))

    def test_no_heat_jump_or_fake_vent(self):
        b=site()
        remote=[(0.,17.,1.7,0,1),(11.,-7.,1.7,0,-1),(0.,-7.,13.,0,-1)]
        self.assertEqual(fire.grow(b,start,remote),[(start,1.,-1)])
        self.assertFalse(fire.grow(dict(b,grade=0),start,bays(4)))
        b['fire_damage']['transfer']='surface'
        self.assertEqual(fire.ignition_height(b),1.7)
        regions=[(start,fire.parameters(b,start,.48))]
        self.assertIsNone(fire.pane_group(start,regions,'test'))
        regions.append((start,fire.parameters(b,start,.75)))
        self.assertEqual(fire.pane_group(start,regions,'test'),1)
        self.assertIsNone(fire.pane_group(remote[0],regions,'test'))

    def test_inconsistent_sources_rejected(self):
        p=dict(fire_region_grades=[2],fire_region_sources=[*start,.59,1.],
               fire_region_origins=start[:3],fire_region_parents=[-1])
        with self.assertRaises(ValueError):fire.metrics(p)
        p.update(fire_panes=1,fire_groups=[0],fire_pane_strengths=[.59],
                 fire_failed_glazing=[*start,1.,1.])
        self.assertEqual(fire.metrics(p)['fire_moderate_regions'],1)


if __name__=='__main__':
    unittest.main()

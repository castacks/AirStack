"""Deterministic catchment, spill, and high-water tests. No Blender required."""
import json
import unittest
from unittest.mock import patch
import stormwater as sw
import world_plan


class FloodRouting(unittest.TestCase):
    def test_contributing_area_with_no_leak_across_a_diagonal(self):
        cells={(0,0):1.,(1,0):.9,(2,0):0.,(3,1):-1.}
        area=sw.drainage(cells)
        self.assertEqual(area[2,0],3*sw.STEP**2)
        self.assertEqual(area[3,1],sw.STEP**2)
        flat={(i,0):.5 for i in range(5)}
        self.assertEqual(sw.drainage(flat)[0,0],5*sw.STEP**2)

    def test_spillway_preserves_upstream_pond(self):
        # Left outlet cannot reach over the 1.3 m divide. A higher basin
        # fills to the same divide, then spills into the lower reach.
        p=dict(terrain=dict(profile='rolling',terms=[]),buildings=[],
               locality='urban',level=3,seed=23,width=30,depth=2)
        street={(i,0):(-2. if i<0 else 1.3 if i==0 else .1) for i in range(-9,10)}
        levels={q:h for _,group in sw._overbank(p,street).values() for q,h in group.items()}
        self.assertLess(levels[-3,0],0.)
        self.assertAlmostEqual(levels[3,0],1.30)
        self.assertNotIn((0,0),levels)

    def test_finite_runoff_in_secondary_pool(self):
        # The left outfall and the right depression are in one district.
        # A high ridge isolates a one-cell pit that drains three cells.
        p=dict(terrain=dict(profile='rolling',terms=[]),buildings=[],
               locality='urban',level=2,seed=23,width=60,depth=2)
        street={(i,0):v for i,v in enumerate((-2.,4.,3.,.3,2.))}
        with patch.object(sw,'_excess',return_value=.04):
            levels={q:h for _,group in sw._overbank(p,street).values() for q,h in group.items()}
        self.assertAlmostEqual(levels[3,0],.42)

    def test_lookup_agrees_with_sloped_mesh_and_legacy_plans(self):
        tile=[[0,0],[5,0],[5,6],[0,6]]
        puddle=[[10,0],[12,0],[10,2]]
        w=dict(gradient=[.006,-.003],backwater_stages=[.2],
               surfaces=[dict(z=.2,polygons=[tile],overbank=True),
                         dict(z=.2,polygons=[puddle],overbank=False)])
        f=sw.stage_lookup(dict(stormwater=w))
        self.assertAlmostEqual(f(4,1),.221)
        self.assertAlmostEqual(f(11,.5),.2)
        self.assertIsNone(f(11.9,1.9))
        self.assertIsNone(sw.stage_lookup(dict(stormwater=w),True)(11,.5))
        w.pop('gradient')
        w['surfaces']=[dict(z=.2,polygons=[tile])]
        self.assertAlmostEqual(sw.stage_lookup(dict(stormwater=w))(4,1),.2)

    def test_flat_surge_has_a_landward_limit(self):
        p=dict(terrain=dict(profile='flat'),width=1000,depth=1000,
               level=3,seed=23,locality='urban')
        street={(i,0):-.15 for i in range(-300,301)}
        water=sw._overbank(p,street,(.004,0.))
        z,(_,cells)=next(iter(water.items()))
        self.assertNotIn((-250,0),cells)
        self.assertIn((300,0),cells)
        self.assertAlmostEqual(cells[300,0],z+.004*300*sw.STEP)

    def test_level_progression_and_seed_replay(self):
        def plan(level):
            return world_plan.create('suburban',330,330,'hurricane',level,23,1,profile='rolling')
        d=plan(3)
        m=plan(2)
        self.assertEqual(d['terrain'],m['terrain'])
        self.assertEqual(json.dumps(d['stormwater']),json.dumps(plan(3)['stormwater']))
        for a,b in zip(m['buildings'],d['buildings']):
            self.assertLessEqual(a['hazard']['floor_depth_m'],b['hazard']['floor_depth_m'])
        self.assertTrue(any(b['hazard']['floor_depth_m']>0 for b in d['buildings']))
        self.assertTrue(any(b['hazard']['frontage_depth_m']==0 for b in d['buildings']))
        self.assertGreater(d['stormwater']['runoff_m'],m['stormwater']['runoff_m'])

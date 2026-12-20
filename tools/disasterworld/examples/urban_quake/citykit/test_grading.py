"""Private lawns, shared banks and contacts, without Blender or asset packs."""
import unittest

try:
    import numpy as np
except ImportError:
    np=None

from terrain import Surface


def neighbors(rise=1.48):
    """Two 21 m lots on a sloping street, separated by 84 cm of grass."""
    sites=[]
    pads=[]
    for name,x,z in (('west',-10.92,-rise/2),('east',10.92,rise/2)):
        sites.append(dict(id=name,kind='colonial',origin=[x,-17.5,z],yaw=0.,
                          width=14.,depth=15.,lot=dict(w=21.,d=35.,setback=7.8,seed=1078)))
        pads.append([x,0.,1.,0.,10.5,17.5,z])
    return Surface(dict(width=78.,depth=78.,locality='suburban',buildings=sites,
                        terrain=dict(version=1,terms=[[.005,-.002,0,13.6]],pads=pads),
                        roads=[dict(width=9.,pts=[[-39.,-25.3],[39.,-25.3]])]))


@unittest.skipIf(np is None,'Grid sampling needs NumPy')
class YardGrading(unittest.TestCase):
    def test_shared_grade(self):
        s=neighbors()
        # Both lots contribute to the bank outside their rigid foundations.
        y=-7.5
        for side,g in ((1,s.fronts['west']),(-1,s.fronts['east'])):
            x=g.x+side*g.a
            self.assertGreater(side*(g.world(x,y)-g.z),.5)
            self.assertAlmostEqual(s.yard(x,y,g.z),g.world(x,y))
            self.assertLess(abs(g.world(x,y)+.009-s.ground(x,y)),.006)
            self.assertAlmostEqual(s.yard(x,14.5,g.z),g.world(x,14.5))
        strip=np.linspace(-.42,.42,31)
        grades=np.diff(s.ground.sample(strip,y))/(strip[1]-strip[0])
        self.assertTrue(np.all((grades>0)&(grades<.32)))

    def test_protected_surfaces(self):
        s=neighbors()
        for g in s.fronts.values():
            u,v=np.meshgrid(np.linspace(-7,7,15),np.linspace(7.8,22.8,16))
            np.testing.assert_array_equal(g.offset(u,v),0.)
            self.assertEqual(g.offset(2,26),0.)  # rear patio
            v=np.arange(7.)
            np.testing.assert_array_equal(g.offset(g.drive,v),g.approach(g.drive,v))
            u,v=np.meshgrid(np.linspace(-g.a,g.a,43),np.linspace(0,35,71))
            base=s.ground.sample(g.x+u,g.y+v)
            self.assertTrue(np.all(base<g.z+g.offset(u,v)+.009))
        x=np.linspace(-19,19,79)
        self.assertTrue(np.all(s.ground.sample(x,-25)<s.street.sample(x,-25)-.12))

    def test_steep_cut_keeps_a_retaining_face(self):
        s=neighbors(4.5)
        g=s.fronts['east']
        x,y=g.x-g.a,-7.5
        self.assertGreater(g.world(x,y)-s.ground(x,y),1.)
        self.assertLess(abs(g.world(x,y)-g.z),.32*(g.a-g.side))
        np.testing.assert_array_equal(s.ground.h,neighbors(4.5).ground.h)


@unittest.skipIf(np is None,'Grid sampling needs NumPy')
class StreetGrading(unittest.TestCase):
    def test_side_yard_and_adjacent_terrace(self):
        """Reproduce the hilly street used in the suburban review."""
        import json
        import world_plan
        from terrain import natural
        plan=world_plan.create('suburban',1000,1000,'earthquake',0,23,3,profile='hilly')
        s=Surface(json.loads(json.dumps(plan)))
        # The published house and adjacent cottage must both meet the soil.
        for site,side in (('0.0/S03-0084',1),('0.0/S03-0083',-1),('0.0/S03-0084',-1)):
            g=s.fronts[site]
            v=np.linspace(0,g.depth,151)
            x=g.x+g.c*side*g.a-g.s*v
            y=g.y+g.s*side*g.a+g.c*v
            self.assertLess(np.abs(g.world(x,y)-s.ground.sample(x,y)).max(),.05)
            self.assertLess(abs(g.world(x[0],y[0])-s.street(x[0],y[0])),.01)
        # A terrace uphill of a wide access lane used to leave a 3.22 m cut.
        g=s.fronts['0.0/S03-0081']
        v=np.linspace(0,g.depth,151)
        x,y=g.x+g.c*g.a-g.s*v,g.y+g.s*g.a+g.c*v
        self.assertLess((g.world(x,y)-s.ground.sample(x,y)).max(),1.5)
        self.assertGreater(np.ptp(s.street.h),48.)
        # Stormwater samples scalar XY. Mesh assembly uses broadcast arrays.
        xy=np.arange(-500,501,5)
        np.testing.assert_allclose(s.street.sample(xy,-xy),
            [natural(plan['terrain'],i,-i) for i in xy],atol=3e-6)

    def test_grade_is_independent_of_hazard_and_lot_order(self):
        from site_grading import grading
        from terrain import natural
        import world_plan
        def plan(event,level):
            return world_plan.create('suburban',200,200,event,level,5,1,profile='hilly')
        baseline=plan('earthquake',0)
        t=baseline['terrain']
        self.assertIn('grading',t)
        for event in ('hurricane','tornado','fire'):
            self.assertEqual(t,plan(event,3)['terrain'])
        self.assertEqual(t['grading'],grading({'terms':t['terms']},reversed(baseline['buildings']),natural))
        self.assertIsNone(grading({'terms':[]},baseline['buildings'],natural))

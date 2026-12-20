"""Wind fragment flight and support regressions without a Blender dependency."""
from math import cos, hypot, pi, sin
import unittest

import wind
import world_plan


class WindContacts(unittest.TestCase):
    def test_several_pieces_can_rest_on_one_car(self):
        # No damage tags are needed. A harmless roof shingle on a car must
        # still stop on its surface even if timber caused the actual damage.
        debris=[
            dict(key='timber',landing=[20.02,20.24,pi/2,3.,.26]),
            dict(key='shingle',landing=[19.95,20.38,.31,.6,.4]),
            dict(key='left',landing=[18.,20.24,pi/2,3.,.26]),
            dict(key='floating',landing=[20.,20.,0.,1.,.7],floating=True),
            dict(key='aloft')]
        cells=wind._landing_cells(debris)
        touching=list(wind._overlaps(cells,20.,20.,.52))
        self.assertCountEqual([p['key'] for p in touching],['timber','shingle'])
        self.assertFalse(list(wind._overlaps(cells,25.,25.,1.)))

    def test_rigid_piece_over_a_step_or_car(self):
        # A board partly on the high side of a pool rim can rest across
        # its top. It must not become a vertical sheet several times wider.
        z,dx,dy=wind._resting_plane([0,0,1,1],0.,2.,.1)
        self.assertLessEqual(abs(dy),.081)
        self.assertAlmostEqual(z+.5*dy,1.)
        # A vehicle lifting one long edge tips a roof panel sideways.
        z,dx,dy=wind._resting_plane([0]*4,0.,2.,2.,[(0,.5,.64)])
        self.assertAlmostEqual(z-.5*dy,0.)
        self.assertAlmostEqual(z+.5*dy,.64)
        self.assertAlmostEqual(dx,0.)

    def test_curving_flight_never_lands_through_neighbour(self):
        # The wind turns as the piece crosses the track. The eave of the
        # neighboring building can clear the first arc but intercept a later
        # leg. Use synthetic roof losses to isolate transport from mesh edits.
        plan=world_plan.create('urban',250,250,'tornado',3,5,1,profile='flat')
        boxes=[]
        for site in plan['buildings']:
            x,y,_=site['origin']
            c,t=cos(site['yaw']),sin(site['yaw'])
            bounds=wind.bounds(site)
            boxes.append((x,y,c,t,*bounds))
            if not site.get('wind_damage'):continue
            origin=[0.,5.,site['height']]
            plan['sources'].extend(wind.fragments(site,[],'shingles',origin,
                                                   heavy=True,measured={'cover_loss_m2':32.}))
        wind.transport(plan)
        blocked=0
        for s in plan['sources']:
            x,y,_,length,width=s['landing']
            radius=.5*hypot(length,width)
            blocked+=int('blocked_by' in s)
            for box in boxes:
                self.assertEqual(wind._clearance(box,x,y,0,0,1,radius),1,s['key'])
        self.assertGreater(blocked,0)

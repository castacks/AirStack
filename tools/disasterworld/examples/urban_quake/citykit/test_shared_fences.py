"""Side boundaries have one physical owner while both yards remain enclosed."""
from math import dist,cos,sin
from unittest import TestCase

import suburb_fences as fences
from suburb_plan import SIZES


def home(index,x,kind='cottage',turn=0.):
    w,d,setback=SIZES[kind]
    return dict(id=str(index),yaw=.6+turn,origin=(x*cos(.6),x*sin(.6),0),
                lot=dict(road=2,s=x,side=1,w=w,d=d,setback=setback,seed=index,kind=kind))


class SharedFences(TestCase):
    def test_three_yards_with_unequal_rear_corners(self):
        sites=[home(0,0),home(1,20.6,'colonial',.009),home(2,41.3)]
        runs=fences.shared_lines(sites,None)
        self.assertEqual(runs,fences.shared_lines(reversed(sites),None))
        self.assertEqual(set(runs['1']),{-1,1})
        owners={}
        for b in sites:
            lot=dict(b['lot'],_boundary=runs[b['id']])
            posts,gate,borrowed=fences._path(lot)
            self.assertAlmostEqual(dist(posts[gate],posts[gate+1]),1.19)
            self.assertEqual(fences.yard_route(lot),(posts,gate))
            self.assertEqual(len(posts),len(set(posts)))
            c,s=cos(b['yaw']),sin(b['yaw'])
            x,y,_=b['origin']
            world=[(round(x+c*u-s*v,6),round(y+s*u+c*v,6)) for u,v in posts]
            for i,(a,z) in enumerate(zip(world,world[1:])):
                self.assertLessEqual(dist(a,z),2.131)
                shared=any(j<=i<k for j,k in borrowed)
                if shared:self.assertNotEqual(i,gate)
                owners.setdefault(tuple(sorted((a,z))),[]).append(int(not shared))
        self.assertTrue(all(sum(sides)==1 for sides in owners.values()))
        self.assertGreater(sum(len(sides)==2 for sides in owners.values()),15)

    def test_respect_open_space_corners_and_grade_breaks(self):
        self.assertFalse(fences.shared_lines([home(0,0),home(1,26)],None))
        self.assertFalse(fences.shared_lines([home(0,0),home(1,19.4,turn=.18)],None))
        class Step:
            def world(self,x,y):return 1.4
            def sample(self,x,y):return x*0
        s=Step()
        s.fronts={'0':s,'1':s}
        s.ground=s
        self.assertFalse(fences.shared_lines([home(0,0),home(1,19.4)],s))

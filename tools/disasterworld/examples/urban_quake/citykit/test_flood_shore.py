"""The rendered waterline must not expose the solver's 1.5 m cells."""
from collections import Counter
from contextlib import nullcontext
from types import SimpleNamespace
from unittest import TestCase, mock

import numpy as np
import stormwater


def canal(city='urban'):
    y,x = np.mgrid[-40:41,-40:41]
    bed = .06*y-.064
    surface = SimpleNamespace(w=80,d=80,dx=1.,dy=1.,nx=80,ny=80,h=bed+.15,
                              ground=SimpleNamespace(h=bed))
    rect = [(-4.,-5.),(4.,-5.),(4.,.75),(-4.,.75)]
    water = dict(model=2,flat=False,step_m=1.5,gradient=(.002,0.),backwater_stages=[0.],
                 surfaces=[dict(z=0.,polygons=[rect],overbank=True)])
    return dict(locality=city,stormwater=water,seed=13),surface


class FloodShore(TestCase):
    def test_contour_beyond_old_cell_and_all_edges_buried(self):
        for city in ('urban','suburban'):
            plan,surface = canal(city)
            (verts,faces,mat), = stormwater.water_geometry(plan,surface)
            self.assertEqual(mat,'suspended silt')
            self.assertEqual([(verts,faces,mat)],list(stormwater.water_geometry(plan,surface)))
            self.assertIn((0.,1.,0.),verts)
            self.assertIn((2.,1.,.004),verts)
            pts = np.array(verts,dtype='f4').astype(float)
            edges = Counter()
            for i,j,k in faces:
                a,b,c = pts[[i,j,k]]
                self.assertGreater(np.cross(b-a,c-a)[2],0.)
                for u,v in ((i,j),(j,k),(k,i)):
                    edges[min(u,v),max(u,v)] += 1
            self.assertIn(1,edges.values())
            for (i,j),count in edges.items():
                self.assertIn(count,(1,2))
                if count==1:
                    for x,y,z in (pts[i],pts[j],(pts[i]+pts[j])/2):
                        self.assertLessEqual(z,.06*y-.064+1e-6)

    def test_uphill_lawn_never_lifts_water_above_its_plane(self):
        plan,surface = canal('suburban')
        # The first vertex outside the 3 m margin is on a steep lot.
        surface.ground.h[:,48:] = .30
        (verts,faces,_), = stormwater.water_geometry(plan,surface)
        self.assertTrue(any(6<x<8 for x,y,z in verts))
        for x,y,z in verts:
            self.assertLessEqual(z,.002*x+1e-9)

    def test_dry_ridge_stops_extension(self):
        plan,surface = canal('suburban')
        surface.ground.h[41] = .25
        surface.ground.h[42:] = -.15
        (verts,_,_), = stormwater.water_geometry(plan,surface)
        self.assertLessEqual(max(y for x,y,z in verts),1.)
        self.assertLess(max(y for x,y,z in verts if x==0),1.)

    def test_legacy_flags_and_local_puddles(self):
        plan,surface = canal()
        water = plan['stormwater']
        fitted = list(stormwater.water_geometry(plan,surface))
        del water['surfaces'][0]['overbank']
        self.assertEqual(fitted,list(stormwater.water_geometry(plan,surface)))
        water['surfaces'].append(dict(z=.1,polygons=[[(1.,1.),(2.,1.),(2.,2.)]]))
        deep,shallow = stormwater.water_geometry(plan,surface)
        self.assertEqual(deep,fitted[0])
        self.assertEqual(shallow,([(1.,1.,.1),(2.,1.,.1),(2.,2.,.1)],[(0,1,2)],'storm pool'))
        water['flat'] = True
        self.assertEqual(list(stormwater.water_geometry(plan,surface)),
                         list(stormwater.water_geometry(plan,None)))
        del water['model']
        del water['flat']
        self.assertEqual(len(list(stormwater.water_geometry(plan,surface))[0][0]),4)

    def test_floating_debris_uses_gradient_and_respects_crop(self):
        plan,surface = canal()
        plan['stormwater']['surfaces'][0]['wrack'] = [
            (-4.,-5.,2.,-2.,.3),(10.,15.,11.,16.,0.)]
        geo = SimpleNamespace(mats={'suspended silt':None},group=lambda name:nullcontext(),
                              poly=mock.Mock())
        with mock.patch.dict('sys.modules',geo=geo), mock.patch.object(stormwater,'_silt'), \
             mock.patch.object(stormwater,'_flood_shader'), mock.patch.object(stormwater,'_raft') as raft:
            stormwater.draw(plan,surface)
        raft.assert_called_once_with(2.,-2.,.004,.3,mock.ANY)

    def test_adjacent_stages_share_a_single_surface(self):
        plan,surface = canal('suburban')
        surface.ground.h[:] = 0.
        water = plan['stormwater']
        water.update(backwater_stages=[.5,.8],gradient=(0.,0.),surfaces=[
            dict(z=z,overbank=True,polygons=[[(l,-4.),(r,-4.),(r,4.),(l,4.)]])
            for l,r,z in [(-5.,.75,.5),(.75,5.,.8)]])
        projected = set()
        transition = False
        for verts,faces,_ in stormwater.water_geometry(plan,surface):
            for face in faces:
                tri = [verts[k] for k in face]
                key = tuple(sorted(p[:2] for p in tri))
                self.assertNotIn(key,projected)
                projected.add(key)
                if all(0<=x<=1 and -1<=y<=1 for x,y,z in tri):
                    self.assertEqual({z for x,y,z in tri},{.5,.8})
                    transition = True
        self.assertTrue(transition)

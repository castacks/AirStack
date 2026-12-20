"""Check physical locations and seeded membership without a Blender installation."""
from math import pi
import unittest

import wind
import wind_regions as damage


def block(level=3,heading=pi/2,seed=23):
    weather=dict(wind=.90,direction=heading)
    recipe=dict(level=level,event='hurricane',region_model=1,seed=f'hurricane/{seed}/a',
                strength=weather['wind'],direction=weather['direction'])
    return dict(id='a',asset_grade=0,grade=2,origin=[0.,0.,0.],height=54.,width=24.,depth=24.,
                hazard=weather,wind_damage=recipe,yaw=0.,rule={'levels':15})


def facade(storeys):
    return [(x,y,1.7+3.6*k,0,n) for y,n in ((-7.,-1),(17.,1))
            for x in range(-10,11,2) for k in range(storeys)]


class StormRegions(unittest.TestCase):
    def test_incident_face_yaw_and_order(self):
        b=block()
        panes=facade(15)
        def anchors(site,samples):
            return [(samples[i],g) for i,g in damage.windows(site,samples)[1]]
        front=anchors(b,panes)
        self.assertTrue(front)
        self.assertTrue(all(p[-1]==-1 for p,g in front))
        self.assertEqual(front,anchors(b,panes[::-1]))
        self.assertNotEqual(front,anchors(block(seed=12),panes))
        reversed_wind=anchors(block(heading=-pi/2),panes)
        self.assertTrue(all(p[-1]==1 for p,g in reversed_wind))
        b['yaw']=pi
        self.assertEqual(reversed_wind,anchors(b,panes))
        self.assertFalse(damage.windows(dict(b,grade=0),panes)[1])

    def test_weighted_extent_and_severity(self):
        totals=[]
        for level in range(1,4):
            groups=[]
            for seed in range(60):
                b=block(level=level,seed=seed)
                members,centres=damage.windows(b,facade(15))
                self.assertEqual(len({i for i,_,_ in members}),len(members))
                self.assertEqual({n for _,n,_ in members},set(range(len(centres))))
                self.assertTrue(all(g==centres[n][1] for _,n,g in members))
                groups.extend(g for i,g in centres)
            totals.append(len(groups))
            if level==1:self.assertNotIn(3,groups)
            if level==3:self.assertEqual(set(groups),{1,2,3})
        self.assertGreater(totals[2],totals[1])
        self.assertGreater(totals[1],totals[0])
        high=damage.windows(block(),facade(15))[1]
        low=damage.windows(dict(block(),height=3.6),facade(1))[1]
        self.assertGreater(len(high),3)
        self.assertGreater(len(high),len(low))

    def test_measured_pitch_controls_mass_and_material(self):
        part=dict(wind_roof_holes=[0.,.55,0.],wind_roof_areas=[1.,3.,2.])
        pts=[0.,0.,7.,1.,1.,7.,2.,2.,7.]
        sources=list(wind.fragments(block(),[],'shingles',None,pts,heavy=True,measured=part))
        self.assertEqual([s['material'] for s in sources],['shingle','timber','shingle'])
        self.assertEqual([s['cover_m2'] for s in sources],part['wind_roof_areas'])
        self.assertFalse(list(wind.fragments(block(),[],None,None)))

    def test_tornado_track_across_a_single_facade(self):
        panes=facade(15)
        totals=[]
        for level in (1,2,3):
            b=dict(block(level),kind='tower')
            plan=dict(disaster='tornado',level=level,seed=3,width=180,depth=180,
                      wind_heading_deg=90,buildings=[b])
            wind.prepare(plan)
            self.assertEqual(b['wind_damage']['region_model'],1)
            members,anchors=damage.windows(b,panes)
            self.assertEqual((members,anchors),damage.windows(b,panes))
            flow=[damage.field(b,*p[:2]) for p in panes]
            self.assertTrue(all(flow[i]['wind']>=.18 for i,_,_ in members))
            if level==1:
                self.assertLess(min(h['wind'] for h in flow),.18)
                self.assertEqual({g for _,g in anchors},{1})
            if level==3:
                self.assertEqual({g for _,g in anchors},{1,2,3})
                self.assertGreater(len(anchors),3)
                self.assertEqual({panes[i][4] for i,_ in anchors},{1,-1})
            totals.append(len(anchors))
        self.assertLess(totals[0],totals[1])
        self.assertLess(totals[1],totals[2])

    def test_tornado_debris_starts_in_local_flow(self):
        from math import cos
        b=dict(block(),kind='tower')
        wind.prepare(dict(disaster='tornado',level=3,seed=3,width=180,depth=180,
                          wind_heading_deg=90,buildings=[b]))
        pts=[-10.,5.,54.,10.,5.,54.]
        pieces=list(wind.fragments(b,[],'shingles',pts[:3],pts))
        self.assertEqual(len(pieces),2)
        for p in pieces:
            angle=damage.field(b,*p['launch'][:2])['direction']
            self.assertAlmostEqual(cos(p['angle']-angle),1.)
        self.assertLess(cos(pieces[0]['angle']-pieces[1]['angle']),.95)


if __name__=='__main__':
    unittest.main()

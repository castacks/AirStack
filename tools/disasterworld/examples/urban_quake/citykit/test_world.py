"""Portable regression checks. Run from citykit with python3 -m unittest test_world."""
from math import pi
import json
import unittest

import impact
import suburb_failure
import world_plan


class BuildingLibrary(unittest.TestCase):
    def test_designs(self):
        import parcel_catalog as c
        entries=[(k,r) for pack in c.packs().values() for k,r in pack]
        self.assertEqual(len(entries),900)
        self.assertEqual(len({c.code(k,r) for k,r in entries}),900)
        self.assertEqual(len({c.variant(k,r,g) for k,r in entries for g in range(3)}),2700)
        self.assertEqual(c.variant('ranch',18,0),'S04B Ranch house 0 Intact')
        self.assertEqual(c.filename('ranch',18),'suburban-assets.blend')
        for kind in c.COUNTS:
            pool=c.DesignPool(1,71)
            for _ in range(2):
                batch=[pool.take(kind) for _ in range(c.COUNTS[kind])]
                self.assertCountEqual(batch,c.seeds(kind))

    def test_plan_uses_packs(self):
        import parcel_catalog as c
        def inventory(seed,level):
            d=world_plan.create('suburban',480,400,'earthquake',level,seed,3)
            for b in d['buildings']:
                k=b['kind']
                s=b['lot']['seed']
                self.assertEqual(b['asset'],c.variant(k,s,b['asset_grade']))
                self.assertEqual(b['library'],'suburban/'+c.filename(k,s))
            return [b['design_id'] for b in d['buildings']]
        keys=inventory(17,0)
        self.assertGreater(len(keys),24)
        self.assertEqual(len(keys),len(set(keys)))
        self.assertEqual(keys,inventory(17,3))
        self.assertNotEqual(keys,inventory(18,0))


class Contacts(unittest.TestCase):
    def test_partial_and_rotated(self):
        s = impact.source('front',0,0,0,3,6,7,'brick')
        self.assertIsNone(impact.resolve([s],-3,0,0,4,2))
        self.assertIsNone(impact.resolve([s],3,4,0,4,2))
        hit = impact.resolve([s],7,0,0,4,2)
        self.assertEqual((hit['end'],hit['coverage']),(-1,.25))
        t = impact.transform(s,9,-4,pi/2)
        self.assertEqual(impact.resolve([t],9,3,pi/2,4,2)['end'],-1)
        self.assertEqual(impact.resolve([s],7,0,pi,4,2)['end'],1)

    def test_mass_grade_and_ties(self):
        s = impact.source('slab',0,0,0,5,6,8,'concrete')
        def contact(*sources):
            return impact.resolve(sources,2,0,0,4,2)
        self.assertIsNone(contact())
        self.assertIsNone(contact(dict(s,grade=0)))
        self.assertEqual(contact(dict(s,grade=1))['severity'],1)
        self.assertEqual(contact(dict(s,material='glass'))['severity'],1)
        self.assertEqual(contact(s)['severity'],2)
        other = dict(s,key='other')
        self.assertEqual(contact(s,other),contact(other,s))

    def test_school(self):
        seen=set()
        for seed in range(180):
            def plan(g):
                return suburb_failure.describe('school',seed,g,92,73,0)
            self.assertFalse(plan(0)['sources'])
            self.assertTrue(all(s['grade']==1 for s in plan(1)['sources']))
            p=plan(2)
            for row in p['loss']:
                self.assertEqual(row[p['focus']],2)
                indices=[i for i,v in enumerate(row) if v==2]
                self.assertEqual(indices,list(range(min(indices),max(indices)+1)))
            self.assertGreaterEqual(p['loss'][0].count(2),3)
            seen.add(str(p['loss']))
        self.assertGreater(len(seen),140)


class EarthquakePattern(unittest.TestCase):
    def test_replay_and_independent_terrain(self):
        for loc in ('urban', 'suburban'):
            def build(seed, terrain=11, rate=.17):
                return world_plan.create(loc, 320, 320, 'earthquake', 3, seed, 1,
                                         terrain_seed=terrain, collapse_rate=rate)
            def damage(plan):
                return [(b['id'], b['hazard'], b.get('collapse_seed'), b.get('wall_impacts'))
                        for b in plan['buildings']], plan['sources']
            plan = build(313)
            self.assertEqual(plan, build(313))
            self.assertEqual(damage(plan), damage(build(313, 12)))
            self.assertNotEqual(damage(plan), damage(build(314)))
            losses = [{b['id'] for b in build(313, rate=r)['buildings'] if b.get('collapse')}
                      for r in (0, .17, .55, 1)]
            self.assertTrue(losses[0] <= losses[1] <= losses[2] <= losses[3])
            self.assertTrue(losses[-1])

    def test_same_shaking_different_response(self):
        def sample(seed, site):
            return world_plan.hazards.sample('earthquake', 3, seed, 7, -4, 160, 160,
                                            kind='brick', site=site)
        a, b = sample(5, 'a'), sample(5, 'b')
        self.assertEqual(a['shaking'], b['shaking'])
        self.assertNotEqual(a['vulnerability'], b['vulnerability'])
        self.assertNotEqual(a['vulnerability'], sample(6, 'a')['vulnerability'])
        self.assertEqual(a, sample(5, 'a'))

    def test_spatial_clustering(self):
        from seismic import loss_threshold
        def draws(distance):
            return [loss_threshold(seed, 'a', -5, 12) for seed in range(600)] if not distance else [
                loss_threshold(seed, 'b', distance-5, 12) for seed in range(600)]
        a = draws(0)
        def difference(b):
            return sum(abs(i-j) for i, j in zip(a, b)) / len(a)
        self.assertLess(difference(draws(30)), .85 * difference(draws(320)))
        self.assertTrue(.12 < sum(x < .17 for x in a) / len(a) < .22)
        self.assertEqual(a, draws(0))

    def test_contacts_are_directional_and_repeatable(self):
        from seismic import side_contacts
        # Rotate both parcels by 90 degrees. The second parcel faces the
        # first across a 4 m gap. Only the bay at local y=3 is in the fan.
        a = dict(id='a', block='u', slot=0, width=26, origin=[0,0,0], yaw=pi/2, collapse=True)
        b = dict(id='b', block='u', slot=1, width=26, origin=[0,30,0], yaw=pi/2)
        fan = dict(impact.source('s', -3, 13, pi/2, 1, 6, 9, 'concrete'), building='a', face=1)
        p = dict(seed=41, sources=[fan], buildings=[a,b])
        side_contacts(p)
        hits = b['wall_impacts']
        self.assertEqual([(h['wall'], h['bay']) for h in hits], [(-1,2)])
        p['buildings'].reverse()
        side_contacts(p)
        self.assertEqual(hits, b['wall_impacts'])
        p['seed'] += 1
        side_contacts(p)
        self.assertNotEqual(hits[0]['seed'], b['wall_impacts'][0]['seed'])
        for src in [dict(fan, reach=3), dict(fan, angle=-pi/2), dict(fan, grade=1),
                    dict(fan, building='b'), dict(fan, face=0)]:
            p['sources'] = [src]
            side_contacts(p)
            self.assertNotIn('wall_impacts', b)
        b['collapse'] = True
        p['sources'] = [fan]
        side_contacts(p)
        self.assertNotIn('wall_impacts', b)


class Hurricane(unittest.TestCase):
    def test_storage(self):
        from stormwater import stages
        # Open low outlet, sill, two submerged cells, then rising land.
        z={(i,0):v for i,v in enumerate((0,.06,.02,.01,.11,.24))}
        h=stages(z,{k:.12 if k[0] else 0 for k in z})
        self.assertEqual([h[k] for k in z],[0,.06,.06,.06,.11,.24])
        self.assertEqual(stages(z,dict.fromkeys(z,0)),z)

    def test_sloping_streets(self):
        for locality in ('urban','suburban'):
            def plan(seed,level=3,profile='hilly'):
                return world_plan.create(locality,200,200,'hurricane',level,5,1,
                                         profile=profile,terrain_seed=seed)
            a,b=plan(5),plan(8)
            self.assertEqual(a,plan(5))
            self.assertNotIn('stormwater',plan(5,0))
            self.assertNotEqual(a['stormwater']['surfaces'],b['stormwater']['surfaces'])
            self.assertEqual([q.get('wind_damage') for q in a['buildings']],
                             [q.get('wind_damage') for q in b['buildings']])
            self.assertFalse(any(q['asset_grade'] for q in a['buildings']))
            self.assertFalse(a['sources'])
            self.assertTrue(0<a['stormwater']['max_depth_m']<2.5)
            self.assertLessEqual(plan(5,1)['stormwater']['max_depth_m'],.12)
            self.assertLessEqual(plan(5,1)['stormwater']['max_depth_m'],a['stormwater']['max_depth_m'])
            self.assertTrue(plan(5,3,'flat')['stormwater']['flat'])

    def test_backwater_and_site_depth_are_separate(self):
        for locality in ('urban','suburban'):
            scene=world_plan.create(locality,200,200,'hurricane',3,23,1,profile='hilly')
            water=scene['stormwater']
            self.assertTrue(water['backwater_stages'])
            self.assertGreater(water['max_depth_m'],1)
            self.assertTrue(set(water['backwater_stages']).issubset({p['z'] for p in water['surfaces']}))
            sites=[b['hazard'] for b in scene['buildings']]
            self.assertTrue(any(b['frontage_depth_m']>.1 for b in sites))
            self.assertTrue(any(b['frontage_depth_m']==0 for b in sites))
            self.assertTrue(any(b['street_depth_m']!=b['frontage_depth_m'] for b in sites))


    def test_high_frontage_above_flooded_street(self):
        # The same pad must stay dry on both the legacy hillside and
        # the cut-and-fill street. Preserve the deep flood regression on
        # the old profile. Seed 3 has deep street water on the new grade.
        from unittest.mock import patch
        def check(seed,depth):
            d=world_plan.create('suburban',200,200,'hurricane',3,seed,1,profile='hilly')
            diner=next(b['hazard'] for b in d['buildings'] if b['kind']=='diner')
            self.assertGreater(diner['street_depth_m'],depth)
            self.assertEqual(diner['frontage_depth_m'],0.)
        with patch('terrain.grading',return_value=None):
            check(5,.5)
        check(5,.1)
        check(3,.5)


class WindFlight(unittest.TestCase):
    def test_heading_moves_the_same_loss_downwind(self):
        import wind, hazards
        from math import cos
        def sample(event,angle,seed=23):
            d=world_plan.create('suburban',200,200,event,3,seed,1,
                                profile='flat',wind_heading=angle)
            b=next(b for b in d['buildings'] if b['kind']=='cottage')
            b.update(origin=[0.,-13.,0.],yaw=0.,grade=2)
            d.update(buildings=[b],roads=[],parks=[])
            d.pop('stormwater',None)
            b['hazard']=hazards.wind_at(d,0,0)
            b['wind_damage']=dict(event=event,level=3,strength=1.,
                                  direction=b['hazard']['direction'],seed=f'{event}/test/{seed}')
            if event=='tornado':
                part=dict(wind_loss_centres=[0.,12.,3.],wind_loss_areas=[135.],
                          wind_loss_floors=[2],wind_structure='slab')
            else:part=dict(cover_loss_m2=90.)
            d['sources']=list(wind.fragments(b,[],'shingles',[0.,14.,5.],heavy=True,measured=part))
            wind.transport(d)
            result=d['sources'][:]
            wind.transport(d)
            self.assertEqual(result,d['sources'])
            self.assertTrue(any(s['off_lot'] for s in result))
            self.assertEqual(len({s['key'] for s in result}),len(result))
            for s in result:
                self.assertGreater(cos(s['bearing']-b['wind_damage']['direction']),0.)
                self.assertLess(max(map(abs,s['landing'][:2])),100)
                self.assertTrue(s['travel_m']>0.)
            return result
        for event in ('hurricane','tornado'):
            a=sample(event,0)
            self.assertEqual(a,sample(event,360))
            self.assertNotEqual(a,sample(event,180))
            self.assertNotEqual(a,sample(event,0,24))
        with self.assertRaises(ValueError):
            world_plan.create('urban',160,160,'fire',2,23,1,wind_heading=30.)

    def test_separate_heading_and_terrain(self):
        for event in ('tornado','hurricane'):
            p,q=[world_plan.create('urban',160,160,event,3,5,1,wind_heading=a) for a in (90,270)]
            self.assertEqual(p['terrain'],q['terrain'])
            self.assertEqual([b['asset'] for b in p['buildings']],[b['asset'] for b in q['buildings']])
            self.assertNotEqual(p['buildings'][0]['hazard']['direction'],q['buildings'][0]['hazard']['direction'])

    def test_yard_enclosure(self):
        from math import dist
        import suburb_plan as sp, suburb_fences as fences
        for kind in sp.HOMES:
            w,d,setback=sp.SIZES[kind]
            for seed in range(80):
                posts,door=fences.route(kind,seed,w,d,setback)
                self.assertAlmostEqual(dist(posts[door],posts[door+1]),1.19)
                self.assertAlmostEqual(posts[0][1],posts[-1][1])
                self.assertAlmostEqual(posts[0][0],-posts[-1][0])
                self.assertEqual(len(posts),len(set(posts)))
                self.assertTrue(all(0<dist(p,q)<2.131 for p,q in zip(posts,posts[1:])))
                for sign in (-1,1):
                    self.assertTrue(any(abs(x-sign*(w/2-.17))<1.e-6 and abs(y-d+.17)<1.e-6 for x,y in posts))


class Tornado(unittest.TestCase):
    def test_corridor(self):
        import hazards
        from math import sin,cos
        # Probe directly across the track at one station.
        a,_,c,d,*_=hazards._pattern(31,'tornado')
        y=950*(.096*sin(c)+.017*sin(d))
        def point(t,level):
            return hazards.sample('tornado',level,31,-sin(a)*(y+t),cos(a)*(y+t),1000,1000)
        for level in (1,2,3):
            center=point(0,level)
            self.assertAlmostEqual(center['track_distance'],0)
            self.assertGreater(center['wind'],point(500,level)['wind'])
            for delta in (-25,25):
                side=point(delta,level)
                self.assertLess(delta*sin(side['direction']-side['track_heading']),0)
        self.assertEqual(point(20,1)['track_distance'],point(20,3)['track_distance'])
        winds=[point(0,i)['wind'] for i in (1,2,3)]
        self.assertLessEqual(winds[0],.52)
        self.assertLessEqual(winds[1],.81)
        self.assertGreater(winds[1]-winds[0],.22)
        self.assertGreater(winds[2]-winds[1],.15)

    def test_building_footprint(self):
        for locality in ('urban','suburban'):
            for level in (1,2,3):
                d=world_plan.create(locality,330,295,'tornado',level,5,1)
                self.assertFalse(d['sources'])
                self.assertNotIn('stormwater',d)
                for b in d['buildings']:
                    self.assertEqual(b['asset_grade'],0)
                    self.assertEqual('wind_damage' in b,bool(b['grade']))
                    h=b['hazard']
                    self.assertTrue(h['mean_wind']-1.e-9<=h['wind']<=h['peak_wind']+1.e-9)
                    self.assertEqual(b['grade'],h['grade'])

    def test_attached_fragments_only(self):
        import wind
        d=world_plan.create('urban',160,160,'tornado',3,5,1)
        b=next(b for b in d['buildings'] if b['grade']==2)
        self.assertFalse(list(wind.fragments(b,[],None,None)))
        out=list(wind.fragments(b,[0,-7,3.8,0,-7,7.4],None,None))
        self.assertEqual(len(out),1)
        self.assertEqual(out[0]['material'],'glass')
        self.assertEqual(out[0]['grade'],1)
        self.assertEqual(out[0]['building'],b['id'])
        sheet=dict(impact.source('edge',0,0,0,2,5,9,'metal',1),wind=True)
        self.assertIsNone(impact.resolve([sheet],2,0,0,.4,.4,'lamp'))
        self.assertIsNone(impact.resolve([dict(sheet,material='glass')],2,0,0,2,.5,'bike'))
        self.assertEqual(impact.resolve([sheet],2,0,0,4,2)['severity'],1)


class Fire(unittest.TestCase):
    def test_interparcel_heat_and_roads(self):
        import fire_ground
        def site(x,parent):
            return dict(id=str(x),origin=[x,0,0],width=10,yaw=0.,kind='school',
                        fire_damage=dict(direction=0.,strength=.97,spread_from=parent))
        d=dict(buildings=[site(-10,None),site(10,'-10')],roads=[],seed=51)
        index=fire_ground.prepare(d)
        heat=fire_ground.exposure(index,0,5,.5)
        self.assertGreater(heat[0],.5)
        self.assertIsNone(fire_ground.exposure(index,0,56,.5))
        self.assertEqual(heat,fire_ground.exposure(fire_ground.prepare(d),0,5,.5))
        d['roads']=[dict(pts=[[0,-30],[0,40]],width=8)]
        self.assertIsNone(fire_ground.exposure(fire_ground.prepare(d),0,5,.5))

    def test_heat_approaches_from_the_source_wall(self):
        from fire_spread import footprint
        from wind import bounds
        d=world_plan.create('urban',360,330,'fire',3,35,2)
        parcels={b['id']:b for b in d['buildings']}
        sides=set()
        for b in parcels.values():
            r=b.get('fire_damage')
            if not r or not r['spread_from']:continue
            x,y,axes,_=footprint(b)
            px,py=footprint(parcels[r['spread_from']])[:2]
            nx,ny=r['normal']
            sides.add((nx,ny))
            self.assertGreater(sum(k*((px-x)*u+(py-y)*v)
                                   for (u,v),k in zip(axes,(nx,ny))),0)
            a,c,f,t=bounds(b)
            fx,fy=r['local_focus']
            if nx:self.assertEqual(fx,a if nx<0 else c)
            if ny:self.assertEqual(fy,f if ny<0 else t)
        self.assertEqual(sides,{(1,0),(-1,0),(0,1),(0,-1)})

    def test_dwellings_burn_only_at_extreme_heat(self):
        from suburb_homes import ENVELOPE
        for level in (2,3):
            scene=world_plan.create('suburban',1000,1000,'fire',level,23,1)
            burned=[b for b in scene['buildings'] if b.get('fire_damage',{}).get('burnout')]
            self.assertEqual(bool(burned),level==3)
            for b in burned:
                self.assertIn(b['kind'],ENVELOPE)
                self.assertGreater(b['hazard']['heat'],.87)
                self.assertEqual(b['asset_grade'],0)
                self.assertFalse(b.get('collapse'))

    def test_spread_replay(self):
        for locality in ('urban','suburban'):
            def plan(level):
                return world_plan.create(locality,360,330,'fire',level,35,2)
            self.assertNotIn('fire_spread',plan(0))
            prev={}
            for level in range(1,4):
                p=plan(level)
                self.assertEqual(p,plan(level))
                sites={b['id']:b for b in p['buildings'] if b.get('fire_damage')}
                ignition=p['fire_spread']['ignition']
                self.assertIn(ignition,sites)
                self.assertLessEqual(prev.keys(),sites.keys())
                for uid,b in sites.items():
                    self.assertEqual(b['asset_grade'],0)
                    self.assertGreater(b['grade'],0)
                    parent=b['fire_damage']['spread_from']
                    if uid in prev:
                        self.assertEqual(parent,prev[uid]['fire_damage']['spread_from'])
                        self.assertEqual(b['fire_damage']['local_focus'],prev[uid]['fire_damage']['local_focus'])
                    if uid==ignition:
                        self.assertIsNone(parent)
                        self.assertEqual(b['hazard']['spread_cost_m'],0)
                    else:
                        self.assertIn(parent,sites)
                        self.assertLess(sites[parent]['hazard']['spread_cost_m'],b['hazard']['spread_cost_m'])
                self.assertFalse(p['sources'])
                prev=sites

    def test_firebreak(self):
        import fire_spread
        d=world_plan.create('urban',160,160,'fire',3,5,1)
        d['buildings']=[d['buildings'][0],d['buildings'][-1]]
        for b in d['buildings']:b.pop('fire_damage',None)
        b=d['buildings'][1]
        b['origin'][0]+=250
        fire_spread.prepare(d)
        self.assertEqual(sum(bool(b['grade']) for b in d['buildings']),1)


class Scenes(unittest.TestCase):
    def test_stable_layout_and_exposure(self):
        for locality in ('urban','suburban'):
            baseline=None
            for disaster in world_plan.hazards.DISASTERS:
                previous=[]
                for level in range(4):
                    d=world_plan.create(locality,252,214,disaster,level,17,3)
                    json.dumps(d,allow_nan=False)
                    poses=[(b['id'],b['kind'],b['origin'],b['yaw'],b['library']) for b in d['buildings']]
                    roads=[{k:v for k,v in road.items() if k not in ('uplift','rupture')} for road in d['roads']]
                    self.assertTrue(poses)
                    if baseline is None:baseline=(poses,roads)
                    self.assertEqual((poses,roads),baseline)
                    grades=[b['grade'] for b in d['buildings']]
                    self.assertTrue(all(a<=b for a,b in zip(previous,grades)))
                    previous=grades
                    if level==0:self.assertFalse(any(grades))
                    if level==0 or disaster=='fire':self.assertFalse(d['sources'])
                    keys=[s['key'] for s in d['sources']]
                    self.assertEqual(len(set(keys)),len(keys))

    def test_total_loss_replaces_partial_sources(self):
        for locality,seed,w,h in [('suburban',4,260,226),('urban',7,240,240)]:
            def build(rate,level=3,event='earthquake'):
                return world_plan.create(locality,w,h,event,level,seed,1,collapse_rate=rate)
            full=build(1)
            self.assertEqual(full,build(1))
            losses=[b for b in full['buildings'] if b.get('collapse')]
            self.assertTrue(losses)
            for b in losses:
                self.assertEqual(b['asset_grade'],2)
                self.assertTrue(b['variant_key'].startswith('collapse/'))
                debris=[s for s in full['sources'] if s['key'].startswith(b['id']+'/')]
                self.assertTrue(debris)
                self.assertTrue(all(s.get('building')==b['id'] for s in debris))
                import urban_collapse, residential_collapse
                rules=urban_collapse if locality=='urban' else residential_collapse
                self.assertEqual({s['key'] for s in debris},
                                 {b['id']+'/'+s['key'] for s in rules.sources(b)})
            for d in (build(0),build(1,2),build(1,3,'tornado')):
                self.assertFalse(any(b.get('collapse') for b in d['buildings']))
            for rate in (-.01,1.1,float('nan')):
                with self.assertRaises(ValueError):build(rate)

    def test_urban_ruptures_stay_put(self):
        prev={}
        for level in (0,1,2,3):
            p=world_plan.create('urban',320,320,'earthquake',level,66,1)
            active={r['rupture']['seed']:r['uplift'] for r in p['roads'] if r['uplift']}
            self.assertEqual(len(active),sum(bool(r['uplift']) for r in p['roads']))
            self.assertTrue(all(active.get(k,0)>=v for k,v in prev.items()))
            self.assertTrue(all(v<=level for v in active.values()))
            prev=active
        self.assertTrue(prev)

    def test_suburban_rupture(self):
        def plan(profile,level):
            return world_plan.create('suburban',207,199,'earthquake',level,23,1,profile=profile)
        def ruptures(d):
            return [r['rupture'] for r in d['roads'] if r.get('rupture')]
        a=ruptures(plan('hilly',3))
        self.assertTrue(a)
        self.assertEqual(a,ruptures(plan('flat',3)))
        self.assertFalse(ruptures(plan('hilly',0)))
        import groundquake
        for level in (1,2,3):
            for road in plan('hilly',level)['roads']:
                if not road.get('rupture'):continue
                for y,banks in groundquake.section(road,road['rupture']):
                    left,right=banks[-1][0],banks[1][0]
                    self.assertEqual(left[1],right[1])
                    self.assertGreaterEqual(right[0],left[0])
                    for side in (-1,1):
                        self.assertEqual(banks[side][-1][2],0)

    def test_extents(self):
        for locality in ('urban','suburban'):
            for width,depth in ((35,510),(252,214),(1200,380)):
                d=world_plan.create(locality,width,depth,'earthquake',3,13,1)
                points={tuple(b['origin']) for b in d['buildings']}
                self.assertEqual(len(points),len(d['buildings']))
                self.assertTrue(points)
            with self.assertRaises(ValueError):
                world_plan.create(locality,0,21,'earthquake',2,1,1)


class Terrain(unittest.TestCase):
    def test_seed_and_profile(self):
        for locality in ('urban','suburban'):
            def build(profile,seed):
                return world_plan.create(locality,252,214,'earthquake',3,17,3,
                                         profile=profile,terrain_seed=seed)
            a=build('rolling',17)
            b=build('rolling',3)
            flat=build('flat',17)
            self.assertEqual(a,build('rolling',17))
            self.assertNotEqual(a['terrain']['terms'],b['terrain']['terms'])
            self.assertEqual(a['roads'],b['roads'])
            self.assertEqual(a['sources'],b['sources'])
            def layout(d):
                return [(q['asset'],q['origin'][:2],q['yaw']) for q in d['buildings']]
            self.assertEqual(layout(a),layout(b))
            self.assertEqual(layout(a),layout(flat))
            self.assertTrue(all(q['origin'][2]==0 for q in flat['buildings']))
            self.assertGreater(len({q['origin'][2] for q in a['buildings']}),1)
            self.assertEqual(len(a['terrain']['pads']),len(a['buildings']))
            with self.assertRaises(ValueError):build('unknown',0)

    def test_replay_and_grade(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest('Grid sampling needs NumPy, available inside Blender')
        from terrain import Surface
        for locality in ('urban','suburban'):
            def plan(level):
                return world_plan.create(locality,321.5,282.25,'earthquake',level,17,3)
            d=plan(0)
            s=Surface(d)
            self.assertEqual(s.h.shape,(284,323))
            self.assertTrue(np.isfinite(s.h).all())
            self.assertGreater(np.ptp(s.h),.5)
            other=Surface(json.loads(json.dumps(plan(3))))
            np.testing.assert_array_equal(s.h,other.h)
            np.testing.assert_array_equal(s.street.h,other.street.h)
            x=np.linspace(-200,200,70)
            y=np.linspace(225,-225,70)
            np.testing.assert_allclose(s.sample(x,y),[s(i,j) for i,j in zip(x,y)])
            for cx,cy,u,v,w,h,z in d['terrain']['pads']:
                self.assertAlmostEqual(s(cx,cy),z,places=4)
                if locality=='suburban':
                    # Check the actual graded approach, including both corners.
                    for a in (-w,0,w):
                        for b in (-h,0,h):
                            X,Y=cx+u*a-v*b,cy+v*a+u*b
                            self.assertLess(s(X,Y),s.yard(X,Y,z)+.07)

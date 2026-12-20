"""Search a finished disaster scene. No alterations to the static world."""
from collections import Counter, defaultdict
from itertools import islice
from functools import partial
import bpy

import occupancy
from . import access, breach, flood_rescue, budget, collapse_search as pile, contact, exposure, hazard_sites, placement

REST = ('curled','prone','prone_reach','supine','supine_reach')


def dry(x,y):
    return None


class PlacementSearch:
    """Shared local geometry tests for benchmark surveys and one-off placement."""
    def __init__(self,d,actors,seed,population,*,surface=None,incident=None):
        scene = bpy.context.scene
        self.d,self.actors,self.seed = d,actors,seed
        self.library = defaultdict(list)
        for i,actor in actors.items():
            self.library[actor.label].append(i)
        self.fail = Counter()
        self.attempts = Counter()
        self.panels = defaultdict(list)
        for ob in scene.objects:
            if ob.get('rubble_site') and ob.get('rubble_id'):
                self.panels[ob['rubble_site']].append(ob)
        self.fans = defaultdict(list)
        for src in d['sources']:
            uid = src.get('building') or src.get('key','').rsplit('/',1)[0]
            if (uid and not src.get('off_lot') and not src.get('floating')
                    and all(k in src for k in ('x','y','reach','angle'))):
                self.fans[uid].append(src)
        self.exits = {}
        if d['disaster'] in ('hurricane','tornado'):
            from .vehicle_audit import vehicle_exits
            self.exits = vehicle_exits(scene,d['sources'])
        self.surface = surface
        if surface is None and d.get('terrain',{}).get('profile','flat')!='flat':
            from terrain import Surface
            self.surface=Surface(d)
        self.proposal_water = dry
        if d.get('stormwater'):
            from stormwater import stage_lookup
            self.proposal_water = stage_lookup(d)
        self.hot = None
        if incident is not None:
            vents = [tuple(o['fire_vent']) for o in scene.objects if 'fire_vent' in o]
            self.hot = hazard_sites.heat_exclusion(vents, incident)
        self.pop = population
        self.target = budget.targets(d,self.pop)
        blocks = {b['id']:b for b in d['buildings']}
        self.sites = {}
        for entry in self.pop['sites']:
            uid = entry['site']
            b = blocks[uid]
            self.sites[uid] = dict(occupants=entry['occupants'], state=entry['state'],
                mass=entry['search_weight'],load=entry['load'])
            if d['disaster']!='earthquake':
                site = self.sites[uid]
                site['disaster'] = d['disaster']
                site['residential'] = entry.get('residential',False)
                site['wind_structure'] = b.get('wind_structure','')
                site['severity'] = entry['severity']
                site['eligible_load'] = hazard_sites.destinations(b,site)
        print('INDEXING',len(blocks),'sites, workload',self.target,flush=True)
        self.world = contact.World(bpy.context.evaluated_depsgraph_get())
        # Test dry contacts and sightlines against the final shoreline mesh.
        self.water = partial(flood_rescue.water_level,self.world) if self.world.flood else dry
        self.right = {o['id']:(o.matrix_world.to_3x3() @ access.X).normalized()
                      for o in scene.objects if o.get('asset_key')}
        # Reuse the frozen actor trees across buildings in this run.
        for body in actors.values():
            body.reuse_tree = True

    def supported_route(self, row):
        if not row['approach']:
            return True
        def level(x,y):
            return flood_rescue.water_level(self.world,x,y)
        if access.supported_route(self.world,row['approach'],self.right[row['site']],level):
            return True
        self.fail['ground_recheck'] += 1
        return False

    def inside(self, p, radius):
        return abs(p[0])+radius<=self.d['width']/2 and abs(p[1])+radius<=self.d['depth']/2

    def actor(self,rng,poses):
        i = rng.choice(self.library[rng.choice(poses)])
        return i,self.actors[i]

    def certify(self,b,q,point,yaw,actor,body,panel=None):
        uid,zone,level = b['id'],q['zone'],q['floor']
        inside = level > 0
        embedded = zone=='rubble_embedded'
        self.attempts[zone]+=1
        if not self.inside(point,body.radius):
            self.fail['boundary']+=1
            return False
        if self.hot and self.hot((point[0],point[1],point[2]+.5)):
            self.fail['heat']+=1
            return False
        if not self.available(point,uid,body):
            self.fail['duplicate']+=1
            return False
        if zone in flood_rescue.ZONES:
            result,why = flood_rescue.fit(self.world,body,point,yaw,q)
        elif zone in pile.ZONES:
            result,why = pile.fit(self.world,body,point,yaw,zone,uid)
        else:
            result,why = contact.fit(self.world,body,point,yaw,inside,self.water,under_cover=panel is not None)
        if not result:
            self.fail[why]+=1
            return False
        matrix,support,spread=result
        if panel is not None and not placement._under_panel(body,matrix,panel,self.world):
            self.fail['uncovered']+=1
            return False
        context='inside' if inside else zone
        view=None
        prefer_partial = q.get('prefer_partial',False)
        if prefer_partial:
            view=access.certify_partial(self.world,body,matrix,b,context,self.water)
        if not view and panel is None and zone!='collapse_void':
            view=access.certify(self.world,body,matrix,b,context,self.water)
        if not view and not prefer_partial:
            view=access.certify_partial(self.world,body,matrix,b,context,self.water)
        if not view or not all(self.inside(p,.29) for p in [view['observation'],*view['approach']]):
            self.fail['no_view']+=1
            return False
        view.setdefault('visibility','direct')
        head,chest = matrix @ body.head,matrix @ body.chest
        if self.hot and any(self.hot(p) for p in (head,chest,view['observation'],*view['approach'])):
            self.fail['heat']+=1
            return False
        if zone=='breach':
            targets = view.get('visible_points') or [head,chest]
            bay = breach.crossing(self.world,b,level,view['observation'],targets)
            if view['visibility']=='through_glass' or bay is None:
                self.fail['wrong_opening']+=1
                return False
            if bay.opening is not None:
                view['seismic_opening'] = bay.opening
            if breach.near_rubble(self.world,matrix.translation,b,level,bay.opening):
                zone = 'breach_rubble'
        sphere = flood_rescue.sphere(matrix,body.bounds,q)
        row = dict(site=uid,actor=actor,building_kind=b['kind'],grade=b['grade'],
                   pose=body.label,pose_seed=body.seed,character=body.character,context=context,
                   zone=zone,floor=level,source_floor=level or None,embedded=embedded,
                   position=tuple(matrix.translation),support=support,support_samples=len(body.contact),
                   grade_residual_m=spread,yaw=yaw,rotation_wxyz=tuple(matrix.to_quaternion()),
                   radius=body.radius,head=tuple(head),chest=tuple(chest),
                   sphere=[tuple(sphere[0]),sphere[1]],companion=None,**view)
        if panel is not None:
            row.update(rubble_id=panel['rubble_id'],frontage=panel['frontage'])
        if zone in flood_rescue.ZONES:
            row.update({k:q[k] for k in ('water_surface_m','water_depth_m','float_size','minimum_depth_m') if k in q})
        if 'vehicle' in q:
            row['vehicle'] = q['vehicle']
        if 'source_key' in q:
            row['source_key'] = q['source_key']
        if '_unit' in b and zone not in ('debris_edge','vehicle_exit',*flood_rescue.ZONES):
            row['unit']=b['_unit']
        if not access.compatible(row,sphere,[]):
            self.fail['self_block']+=1
            return False
        measurement=exposure.measure(self.world,body.tree,matrix,body.bounds,row)
        if measurement is None or (embedded and measurement['visible_fraction']>.90):
            self.fail['mask']+=1
            return False
        row.update(measurement)
        if not hazard_sites.sheltered_surface(row):
            self.fail['open_slab']+=1
            return False
        return self.accept(row)


    def collapsed(self,site,goal,run):
        uid = site['id']
        rng = occupancy.stream(self.seed,uid,('piles',run))
        b = placement._site(site,{},self.seed)
        for panel in sorted(self.panels[uid] if run<2 else (),key=lambda o:o['rubble_id']):
            if self.full(goal):
                return
            for j in range(2):
                i,body = self.actor(rng,('supine_reach','prone_reach','curled','prone'))
                q = dict(site=uid,zone='rubble_void',floor=0,case=rng.randrange(2**31),pose_seed=body.seed)
                if any(self.certify(b,q,p,a,i,body,panel)
                       for p,a in islice(placement._void_points(panel,q,self.seed,body),12)):
                    break
        for point,angle,zone in pile.proposals(self.world,b,(self.seed,run)):
            if self.size()>=goal:
                return
            i,body = self.actor(rng,REST+('curled','prone','prone_reach'))
            q = dict(zone=zone,floor=0)
            self.certify(b,q,point,angle,i,body)

    def standing(self,b,goal,run,*,jitter=False):
        uid=b['id']
        start=self.size()
        rng=occupancy.stream(self.seed,uid,('floors',run))
        attached=b['kind'] in ('apartments','terrace')
        slots=[]
        for level,weight in enumerate(self.sites[uid]['load'],1):
            if weight<=0:
                continue
            if attached:
                units = [j+1 for j,loss in enumerate(b['rule']['loss']) if loss[level-1]>0]
            else:
                units = [None]
            for unit in units:
                q = dict(floor=level,case=rng.randrange(2**31))
                if unit:
                    q['unit']=unit
                site = placement._site(b,q,self.seed)
                slots.append((site,q,bool(breach.bays(site,level))))
        rng.shuffle(slots)
        openings = [s for s in slots if s[2]]
        has_fan=bool(self.fans[uid])
        if not slots and not has_fan:
            return
        limit = max(6, (goal-start)*3+2)
        first = rng.randrange(6) if jitter else 0
        for trial in range(first,first+limit):
            if self.size()>=goal:
                return
            if not slots or (has_fan and trial%6==(2 if openings else 1)):
                q=dict(zone='debris_edge',floor=0,case=rng.randrange(2**31))
                site=placement._site(b,q,self.seed)
                poses=REST+('seated',)
            else:
                sample = openings if openings and trial%4==0 else slots
                site,q,opened = sample[(trial//4 if sample is openings else trial)%len(sample)]
                zone = ('breach' if sample is openings else 'door' if q['floor']==1 and trial%5==3
                        else 'room' if trial%3==2 else 'window')
                q=dict(q,case=rng.randrange(2**31),zone=zone)
                poses=(('seated','guarded','guarded') if zone=='window' else
                       ('guarded','seated','seated')+REST)
            i,body=self.actor(rng,poses)
            if q['zone']=='breach':
                tests=breach.proposals(self.world,site,q,self.seed)
            else:
                tests=placement._proposals(site,q,self.seed,self.surface,self.fans[uid])
            for p,a in islice(tests,4 if q['zone']=='breach' else 2):
                if self.certify(site,q,p,a,i,body):
                    break

    def weather_or_fire(self,b,goal,run):
        """Sample only valid case types for wind, inundation and fire."""
        uid = b['id']
        site = self.sites[uid]
        rng = occupancy.stream(self.seed,uid,(self.d['disaster'],run))
        fans = self.fans[uid]
        for v in self.exits.get(uid,()) if run<2 else ():
            if self.size()>=goal:
                return
            q = dict(zone='vehicle_exit',floor=0,case=rng.randrange(2**31),
                     vehicle=v['center'],source_key=v['source'],prefer_partial=True)
            host = placement._site(b,q,self.seed)
            for point,angle in v['points']:
                i,body = self.actor(rng,REST+('seated',))
                if self.certify(host,q,point,angle,i,body):
                    break
        if not fans and site['state']=='slab':
            return
        for _ in range(max(8,(goal-self.size())*4+2)):
            if self.size()>=goal:
                break
            location = hazard_sites.location(site,rng,bool(fans))
            if not location:
                continue
            zone,level = location
            q = dict(zone=zone,floor=level,case=rng.randrange(2**31),
                     prefer_partial=rng.randrange(3)==0)
            selected = fans
            if zone=='debris_edge':
                selected = [rng.choice(fans)]
                q['source_key'] = selected[0]['key']
            if zone in ('exit_apron','dry_exit'):
                q['setback'] = (rng.uniform(3.5,8.) if site['state']=='burnout'
                                else rng.uniform(1.4,4.5))
            host = placement._site(b,q,self.seed)
            poses = (('guarded','seated','guarded') if zone in ('window','upper_refuge') else
                     ('guarded','seated','seated')+REST)
            i,body = self.actor(rng,poses)
            points = placement._proposals(host,q,self.seed,self.surface,selected)
            for point,angle in islice(points,3):
                if self.certify(host,q,point,angle,i,body):
                    break

    def flood(self,b,run,max_new=3):
        """Independent proposal stream so adding flood rescues does not move dry poses."""
        from .flood_spots import candidates
        uid = b['id']
        rng = occupancy.stream(self.seed,uid,('flood',run))
        start = self.size()
        for point,angle,depth in candidates(self.d,b,self.surface,rng,water=self.proposal_water):
            if self.size()-start>=max_new:
                break
            if depth >= .40 and (depth>.97 or rng.random()<.55):
                zone,poses = 'flood_float',('supine','supine_reach')
            elif depth >= .24 or (depth>.18 and rng.random()<.45):
                zone,poses = 'flood_standing',('guarded',)
            else:
                zone,poses = 'flood_seated',('seated',)
            i,body = self.actor(rng,poses)
            q = dict(zone=zone,floor=0,case=rng.randrange(2**31))
            if zone=='flood_float' and not self.inside(point,1.6):
                continue
            host = placement._site(b,q,self.seed)
            self.certify(host,q,point,angle,i,body)

"""Place injured survivors directly in the finished custom scene."""
from collections import Counter, defaultdict
import json
from math import dist, floor

import bpy
from mathutils import Quaternion, Vector

import occupancy
from . import access, custom, makehuman
from .search import PlacementSearch, REST


def measured(d, scene):
    # Measured wind losses can survive in the asset even when every
    # ejected fragment has left the map. Keep the source plan immutable.
    if d['disaster'] in ('tornado','hurricane'):
        losses = {ob['id']:ob['wind_structure'] for ob in scene.objects
                  if ob.get('asset_key') and ob.get('wind_structure')}
        d = dict(d,buildings=[dict(b,wind_structure=losses[b['id']]) if b['id'] in losses else b
                              for b in d['buildings']])
    elif d['disaster']=='fire':
        lost = {ob['id'] for ob in scene.objects if ob.get('asset_key') and ob.get('burnout')}
        d = dict(d,buildings=[dict(b,burnout=True) if b['id'] in lost else b for b in d['buildings']])
    return d


class Direct(PlacementSearch):
    """Keep only the accepted cast and its reserved space and sightlines."""
    def __init__(self, d, actors, settings, exposure, surface, incident):
        super().__init__(d, actors, settings['seed'], exposure, surface=surface, incident=incident)
        self.settings = settings
        self.hosts = {b['id']: b for b in self.d['buildings']}
        self.rows = []
        self.usage = Counter()
        self.reserved = defaultdict(list)
        self.appearances = defaultdict(list)

    def size(self):
        return len(self.rows)

    def full(self, goal):
        return self.size() >= goal

    def available(self, point, uid, body):
        return all(host != uid and dist(point, pos) >= 25.
                   for host, pos in self.appearances[body.character])

    def accept(self, row):
        if ((not self.settings['glass'] and row['visibility'] == 'through_glass')
                or (not self.settings['embedded'] and row['embedded'])):
            self.fail['filtered'] += 1
            return False
        if not self.supported_route(row):
            return False
        center, radius = row.pop('sphere')
        sphere = Vector(center), radius
        i, j = floor(center[0]/32), floor(center[1]/32)
        neighbors = (pair for x in range(i-1,i+2) for y in range(j-1,j+2)
                     for pair in self.reserved.get((x,y), ()))
        if not access.compatible(row, sphere, neighbors):
            self.fail['other_survivor'] += 1
            return False
        uid = row['site']
        row.update(id=f'S{len(self.rows)+1:04d}', case=self.usage[uid], alive=True, injured=True)
        self.appearances[row['character']].append((uid,row['position']))
        self.usage[uid] += 1
        self.reserved[i,j].append((row,sphere))
        self.rows.append(row)
        return True

    def attempt(self, uid, trial):
        goal = self.size()+1
        host = self.hosts[uid]
        if self.d['disaster']=='hurricane' and (trial or occupancy.stream(self.seed,uid,'wet').random()<.4):
            self.flood(host,trial,1)
            if self.full(goal):
                return True
        if self.d['disaster'] != 'earthquake':
            self.weather_or_fire(host,goal,trial)
        elif host.get('collapse'):
            self.collapsed(host,goal,trial)
        else:
            self.standing(host,goal,trial,jitter=True)
        return self.full(goal)


def populate(d, path, directory, surface, incident):
    scene = bpy.context.scene
    settings = d['population'].copy()
    # Wind and fire can remove whole floors at assembly time.
    observed = measured(d,scene)
    exposure = custom.exposure_for(observed,settings['period'],settings['scale'])
    settings.update(custom.workload(observed, exposure, settings['survivor_count']))
    wanted = settings['requested']
    rows, attempts, failures = [], {}, {}
    capacity = min(wanted,settings['affected_occupants'])
    if capacity:
        names = REST + ('guarded','seated')
        rng = occupancy.stream(settings['seed'],d['seed'],'custom-poses')
        requests = [(names[i%len(names)],rng.randrange(2**31),False)
                    for i in range(min(140,max(14,capacity*2)))]
        actors = dict(enumerate(makehuman.prepare(directory,requests)))
        search = Direct(observed,actors,settings,exposure,surface,incident)
        custom.select(search.sites, wanted, settings['seed'], search.attempt)
        rows, attempts, failures = search.rows, dict(search.attempts), dict(search.fail)
        del search
        collection = bpy.data.collections.new('Survivors')
        scene.collection.children.link(collection)
        for row in rows:
            xf = Quaternion(row['rotation_wxyz']).to_matrix().to_4x4()
            xf.translation = Vector(row['position'])
            actors[row.pop('actor')].place(collection,row,xf,earthquake=d['disaster']=='earthquake')
        for ob in collection.objects:
            if ob.get('survivor_id'):
                row = rows[int(ob['survivor_id'][1:])-1]
                for key in ('alive','exposure_class','embedded','visible_fraction'):
                    ob[key] = row[key]

    by_site = Counter(r['site'] for r in rows)
    sites = []
    for r in exposure['sites']:
        n = by_site[r['site']]
        sites.append(dict(site=r['site'], occupants=r['occupants'], state=r['state'],
                          search_weight=r['search_weight'], injured=n, excluded=0, capped=0, proposed=n))
    cases = [{k:r[k] for k in ('site','case','floor','unit','zone','pose','pose_seed','frontage')
              if k in r} for r in rows]
    totals = {k:sum(s[k] for s in sites) for k in ('occupants','injured','excluded','capped','proposed')}
    pop = dict(settings, count=len(rows), shortfall=wanted-len(rows), sites=sites, cases=cases,
               status='complete' if len(rows)==wanted else 'shortfall', totals=totals)
    # Preserve the original procedural inputs for replay, without transient Blender data.
    saved = json.loads(path.read_text())
    saved['population'] = pop
    path.write_text(json.dumps(saved,separators=(',',':'),allow_nan=False))
    output = path.with_suffix('.survivors.json')
    visibility = Counter(r['visibility'] for r in rows)
    rubble = sum(r['zone']=='rubble_void' for r in rows)
    manifest = dict(pop,schema='disasterworld.survivors/2',world=path.name,
        totals=dict(totals,geometry_rejected=0,placed=len(rows)),
        sites=[dict(x,placed=x['proposed'],geometry_rejected=0) for x in sites],
        survivors=rows, access_counts=dict(Counter(r['access'] for r in rows)),
        visibility_counts=dict(visibility), rubble_survivors=rubble, rejected_cases=[],
        attempts_by_zone=attempts, rejected_attempts=failures)
    output.write_text(json.dumps(manifest,separators=(',',':'),allow_nan=False))
    scene['survivor_count'] = scene['sampled_injured'] = len(rows)
    scene['estimated_present'] = totals['occupants']
    scene['survivor_seed'] = str(settings['seed'])
    scene['survivor_manifest'] = output.name
    scene['partial_survivors'] = visibility['partial']
    scene['window_survivors'] = visibility['through_glass']
    scene['rubble_survivors'] = rubble
    print('CUSTOM SURVIVORS',wanted,'requested,',len(rows),'placed,',pop['shortfall'],'shortfall',flush=True)

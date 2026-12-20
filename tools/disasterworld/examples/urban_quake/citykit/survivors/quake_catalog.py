"""Collect reusable placements on fixed benchmark scenes."""
import json
from collections import defaultdict
from math import ceil, floor
from time import monotonic
from mathutils import Vector

from . import access, bank, custom
from .search import PlacementSearch


def spheres(rows):
    """Build a sparse conflict graph. Preserve each other's approach and witness."""
    grid = defaultdict(list)
    for i,row in enumerate(rows):
        row.update(candidate=i,conflicts=[])
        center,r = row['sphere']
        sphere = Vector(center),r
        a,b = floor(center[0]/32),floor(center[1]/32)
        for x in range(a-1,a+2):
            for y in range(b-1,b+2):
                for other,volume in grid.get((x,y),()):
                    if not access.compatible(row,sphere,[(other,volume)]):
                        other['conflicts'].append(i)
                        row['conflicts'].append(other['candidate'])
        grid[a,b].append((row,sphere))


class Builder(PlacementSearch):
    """Collect reusable locations only for the benchmark bank workflow."""
    @classmethod
    def from_base(cls,d,path,actors,seed,period,scale):
        if d['disaster']=='earthquake':
            return cls(d,actors,seed,period,scale)
        import bpy
        import terrain
        from .custom_blender import measured
        scene = bpy.context.scene
        impacts = path.with_suffix('.impacts.json')
        report = json.loads(impacts.read_text())
        sources = report['sources']
        if scene['impact_manifest']!=impacts.name or len(sources)!=scene['debris_sources']:
            raise ValueError('Wrong impact records for frozen world')
        observed = measured(dict(d,sources=sources), scene)
        surface = terrain.Surface(observed)
        incident = None
        if d.get('fire_spread'):
            import fire_ground, fire_trees
            front = observed['_fire_ground'] = fire_ground.prepare(observed,surface)
            if 'fire_ground' in report:
                saved = report['fire_ground']
                front.values = {(i,j):v for i,j,*v in saved['values']}
                front.fuels.rects = {(i,j):boxes for i,j,boxes in saved['fuel']}
                front.ready = True
            cells = fire_trees._sources(observed)
            def incident(x,y,z):
                return fire_trees._incident(cells,x,y,z)
        return cls(observed,actors,seed,period,scale,surface=surface,incident=incident)

    def __init__(self,d,actors,seed,period,scale,**kwargs):
        exposure = custom.exposure_for(d,period,scale)
        super().__init__(d,actors,seed,exposure,**kwargs)
        self.locations=bank.Locations()

    def size(self):
        return len(self.locations.groups)

    def full(self,goal):
        # Preserve all feasible overhangs at a collapse in the benchmark.
        return False

    def available(self,point,uid,body):
        near = self.locations.find(point)
        if near is None:
            return True
        group=self.locations.groups[near]
        return (len(group)<2 and group[0]['site']==uid
                and not any(r['pose']==body.label for r in group))

    def accept(self,row):
        return self.locations.add(row)

    def generate(self,multiplier,minimum):
        start=monotonic()
        desired=max(minimum,self.target*multiplier) if self.target else 0
        active=[b for b in self.d['buildings'] if self.sites[b['id']]['mass']>0]
        total_mass=sum(self.sites[b['id']]['mass'] for b in active)
        quake = self.d['disaster']=='earthquake'
        active.sort(key=lambda b:(not b.get('collapse'),b['id']))
        if not quake:
            # Let compact fires aim for ten alternatives per active survivor.
            # Cover every affected property before ending the first pass.
            desired = max(self.target*multiplier,min(minimum,12*len(active)))
            print('ELIGIBLE',len(active),'buildings,',sum(map(len,self.exits.values())),
                  'vehicle exits,',desired,'desired locations',flush=True)
        for run in range(6):
            n=len(self.locations.groups)
            if n>=desired or not active:
                break
            missing=desired-n
            for j,b in enumerate(active,1):
                uid=b['id']
                relative=self.sites[uid]['mass']/total_mass
                quota=ceil(missing*(.48/len(active)+.52*relative))
                # Highly occupied hosts can saturate in a sparse map. Redistribute
                # extra proposals over distinct damaged hosts on later passes.
                if run:
                    quota=max(quota,ceil(1.4*missing/len(active)))
                goal=len(self.locations.groups)+min(60,quota)
                if not quake:
                    self.weather_or_fire(b,goal,run)
                elif b.get('collapse'):
                    if run<2:
                        self.collapsed(b,goal,run)
                else:
                    self.standing(b,goal,run)
                if j%25==0 or j==1 or j==len(active):
                    print(f'PASS {run+1} {j}/{len(active)}, {len(self.locations.groups)} locations, '
                          f'{sum(self.attempts.values())} checked, {monotonic()-start:.1f}s',
                          dict(self.fail),flush=True)
                if run and len(self.locations.groups)>=desired:
                    break
            if len(self.locations.groups)==n and run:
                break
        return self.finish(multiplier,minimum)

    def finish(self,multiplier,minimum):
        quake = self.d['disaster']=='earthquake'
        if self.d['disaster']=='hurricane':
            n=self.size()
            for b in sorted(self.d['buildings'],key=lambda host:host['id']):
                if self.sites[b['id']]['mass']>0:
                    self.flood(b,0)
            print('FLOOD',self.size()-n,'additional locations',dict(self.attempts),flush=True)
        # Recheck the exact stored witness height before normalizing weights.
        groups = [[r for r in g if self.supported_route(r)] for g in self.locations.groups]
        rows=bank.prepare([g for g in groups if g],self.sites)
        spheres(rows)
        return dict(schema=bank.SCHEMA if quake else bank.HAZARD_SCHEMA, seed=self.seed,period=self.pop['period'],scale=self.pop['scale'],
                    workload_model=self.pop['model'],target=self.target,multiplier=multiplier,minimum=minimum,sites=self.sites,rows=rows,
                    attempts=dict(self.attempts),failures=dict(self.fail))

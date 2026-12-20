"""Location-first selection from verified poses, independent of Blender."""
from collections import Counter, defaultdict
from hashlib import sha256
import json
import heapq
from math import dist, floor, log1p
from random import Random

from .hazard_sites import sheltered_surface

SCHEMA = 'disasterworld.quake-bank/1'
HAZARD_SCHEMA = 'disasterworld.hazard-bank/1'
EVENTS = ('hurricane', 'tornado', 'fire')
RADIUS = 1.65
LAYER = 1.9
# Approximate exterior-to-building odds in the New Zealand injury claims.
# Excludes unspecified, recreational and farm settings. An exposure prior only.
EDGE_ODDS = 1012 / (10076 + 2229 + 358 + 235 + 64)


def fingerprint(data):
    return sha256(json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


class Locations:
    """Merge neighbours in physical space irrespective of pose, unit, camera or zone."""
    def __init__(self):
        self.grid = defaultdict(list)
        self.groups = []

    def find(self, pos):
        x,y,z = pos
        a,b = floor(x/RADIUS),floor(y/RADIUS)
        for i in range(a-1,a+2):
            for j in range(b-1,b+2):
                for k in self.grid.get((i,j),()):
                    u,v,w = self.groups[k][0]['position']
                    if abs(w-z) < LAYER and (u-x)**2+(v-y)**2 < RADIUS**2:
                        return k

    def add(self,row):
        x,y,_ = row['position']
        k = self.find(row['position'])
        if k is None:
            k = len(self.groups)
            self.grid[floor(x/RADIUS),floor(y/RADIUS)].append(k)
            self.groups.append([])
        else:
            first = self.groups[k][0]
            if (len(self.groups[k]) >= 3 or first['site'] != row['site']
                    or first['floor'] != row['floor'] or first.get('unit') != row.get('unit')
                    or any(r['pose']==row['pose'] for r in self.groups[k])):
                return False
        row['location'] = f'L{k+1:06d}'
        self.groups[k].append(row)
        return True


def _weight(row):
    # Scenario preferences. Glazing describes a view and does not establish entrapment.
    priority = {'breach':3., 'breach_rubble':4., 'collapse_edge':.55, 'rubble_void':3.,
                'rubble_embedded':2., 'collapse_void':3., 'debris_edge':.65}.get(row['zone'],1.)
    return priority * {'through_glass':.45,'partial':1.4}.get(row['visibility'],1.)


def prepare(groups, sites):
    """Normalize alternatives per occupied floor and building before the seed draw."""
    floor_mass, counts = {}, Counter()
    for group in groups:
        row = group[0]
        site,level = row['site'],row['floor']
        info = sites[site]
        load = info['load']
        if info.get('disaster') in EVENTS:
            from .hazard_sites import floor_weight
            weight = floor_weight(info,level)
        else:
            weight = load[level-1] if level else sum(load)*(EDGE_ODDS if row['zone']=='debris_edge' else 1.)
        floor_mass[site,level] = weight
        counts[site,level] += max(map(_weight,group))
    total = Counter()
    for (site,level),weight in floor_mass.items():
        total[site] += weight
    for group in groups:
        row = group[0]
        site = row['site']
        key = site,row['floor']
        value = sites[site]['mass'] * floor_mass[key]/total[site] * max(map(_weight,group))/counts[key]
        if value <= 0:
            raise ValueError(f'Unoccupied or unaffected location {key}')
        for r in group:
            r['weight'] = value
    return [row for group in groups for row in group]


def draw(bank, seed, count=None, *, glass=True, embedded=True):
    """Weighted sampling without replacement, then enforce mutual exclusion."""
    if bank.get('schema') != SCHEMA and not (
            bank.get('schema') == HAZARD_SCHEMA and bank.get('disaster') in EVENTS):
        raise ValueError('Expected a benchmark survivor bank')
    limit = bank['target'] if count is None else count
    if type(limit)!=int or limit<0:
        raise ValueError('Expected a nonnegative survivor target')
    rng = Random(f"{bank.get('sampling_key',bank['world_key'])}/survivors/{seed}")
    groups = defaultdict(list)
    for row in bank['rows']:
        if ((glass or row['visibility']!='through_glass') and (embedded or not row['embedded'])):
            groups[row['location']].append(row)
    # One exponential key per location, in stable order. Variants add no tickets.
    def rate(g):
        # A floor with only glazed views should not cancel the optical penalty
        # when within-floor weights are normalized.
        pane_only = all(r['visibility']=='through_glass' for r in g)
        return g[0]['weight']*(.45 if pane_only else 1.)
    order = [(-log1p(-rng.random())/rate(g),k,0) for k,g in groups.items()]
    heapq.heapify(order)
    blocked, taken, chosen = set(), Counter(), []
    appearances=defaultdict(list)
    # Temper additional placements at the same property. Large schools
    # can otherwise dominate an entire lightly damaged residential map.
    while order and len(chosen)<limit:
        score,location,prior=heapq.heappop(order)
        host=groups[location][0]['site']
        n=taken[host]
        if n>=bank['sites'][host]['occupants']:
            continue
        if n!=prior:
            heapq.heappush(order,(score*(1+.45*n)/(1+.45*prior),location,n))
            continue
        options = [r for r in groups[location] if r['candidate'] not in blocked]
        if not options:
            continue
        r = rng.choices(options,weights=list(map(_weight,options)))[0]
        uid = r['site']
        if any(uid==host or dist(p,r['position']) < 25.
               for host,p in appearances[r.get('character')]):
            continue
        if r.get('character'):
            appearances[r['character']].append((uid,r['position']))
        taken[uid] += 1
        blocked.update(r['conflicts'])
        row = {k:v for k,v in r.items() if k not in ('weight','conflicts','sphere')}
        chosen.append(dict(row, id=f'S{len(chosen)+1:04d}', case=taken[uid]-1, injured=True, alive=True))
    return chosen


def audit(bank, runs=100):
    """Measure repeated locations between independent neighboring seeds."""
    n = bank['target']
    original = bank['rows']
    locs = len({r['location'] for r in original})
    visits, repetitions, counts, previous = Counter(), [], [], None
    for seed in range(runs):
        rows = draw(bank,seed)
        active = {r['location'] for r in rows}
        if len(active)!=len(rows):
            raise ValueError('Repeated location in sampled cast')
        ids = {r['candidate'] for r in rows}
        if any(ids.intersection(r['conflicts']) for r in original if r['candidate'] in ids):
            raise ValueError('Conflicting witnesses in sampled cast')
        if previous:
            repetitions.append(len(active & previous)/len(previous))
        previous = active
        visits.update(active)
        counts.append(len(active))
    return dict(target=n, locations=locs, variants=len(original),
                buildings=len({r['site'] for r in original}),
                building_floors=len({(r['site'], r['floor']) for r in original}),
                ratio=round(locs/n,3) if n else None, minimum_met=locs>=3*n,
                desired_met=locs>=bank['multiplier']*n, trials=runs, placed_min=min(counts),
                placed_max=max(counts), distinct_used=len(visits),
                mean_reuse=round(sum(repetitions)/len(repetitions),4) if repetitions else None,
                zones=dict(Counter(r['zone'] for r in original)),
                exposure=dict(Counter(r['exposure_class'] for r in original)),
                poses=dict(Counter(r['pose'] for r in original)))

"""Search effort calibrated to fixed earthquake workloads, independent of injury rates.

The population seed is the world seed. A different cast seed changes who
is selected, without changing the occupied properties or the event.
"""
from math import floor, fsum, isfinite

from flood_buildings import floor_depth
from occupancy import _occupancy, stream

MODEL = 'disasterworld.exposed-sites/1'
EVENTS = ('earthquake','hurricane','tornado','fire')
QUAKE_DENSITY = {'suburban':(50,100,200),'urban':(110,219,438)}
# Daytime sums of damage_weight * occupants**.25 in the corresponding fixed
# level-3 earthquake. Computed once so custom generation needs no saved bank.
REFERENCE = {'urban':(438,3325.238149088066), 'suburban':(200,934.8553284801209)}


def condition(b, event):
    grade = b.get('grade',b.get('hazard',{}).get('grade',0))
    if event == 'earthquake':
        if b.get('collapse'):
            return 'collapse',3.
        grade = b.get('asset_grade',grade)
        if grade or b.get('wall_impacts'):
            return ('extensive',3.) if grade>=2 else ('slight',1.)
        return 'intact',0.
    if event == 'fire':
        if b.get('burnout') or b.get('fire_damage',{}).get('burnout'):
            return 'burnout', 3.
        return ('affected', 3. if grade>=2 else 1.) if grade or b.get('fire_damage') else ('intact',0.)
    if event == 'tornado':
        if b.get('wind_structure')=='slab' or b.get('collapse'):
            return 'slab', 3.
        if grade>=2:
            return 'major',3.
        return ('local',1.) if grade or b.get('wind_damage') else ('intact',0.)
    if event != 'hurricane':
        raise ValueError('Unknown disaster')
    depth = floor_depth(b)
    # Ramp up priority over the first half metre of indoor water.
    # A wet frontage can contribute without treating the lobby as submerged.
    if depth > 0:
        return ('deep' if depth>=.5 else 'shallow'), (3. if grade>=2 else 1.+min(2.,4*depth))
    if grade or b.get('wind_damage') or b.get('hazard',{}).get('frontage_depth_m',0)>0:
        return 'dry_floor', 3. if grade>=2 else 1.
    return 'intact',0.


def exposure(d, period='day', scale=1.):
    if period not in ('day','night') or not isfinite(scale) or scale<0:
        raise ValueError('Expected day or night and a finite nonnegative search multiplier')
    event = d['disaster']
    if event not in EVENTS:
        raise ValueError('Unsupported disaster')
    rows = []
    seen = set()
    for b in sorted(d['buildings'],key=lambda b:b['id']):
        uid = b['id']
        if uid in seen:
            raise ValueError(f'Duplicate building {uid}')
        seen.add(uid)
        n,uses,load,_ = _occupancy(b,period,stream(d['seed'],uid,'occupancy'))
        state, severity = condition(b,event) if d['level'] else ('intact',0.)
        rows.append(dict(site=uid, occupants=n, state=state, load=load,
                         residential=uses[0]=='flat' or b.get('category')=='Housing',
                         severity=severity, search_weight=severity*n**.25 if scale else 0.))
    return dict(model=MODEL,sites=rows,period=period,scale=scale)


def target(d, pop):
    eligible = [r for r in pop['sites'] if r['search_weight']>0]
    if not eligible:
        return 0
    if d['disaster']=='earthquake':
        density = QUAKE_DENSITY[d['locality']][d['level']-1]
        area = d['width']*d['depth']/1_000_000
        return max(1, floor(area*density*pop['scale']+.5))
    count, reference = REFERENCE[d['locality']]
    total = fsum(r['search_weight'] for r in eligible)
    limit = sum(r['occupants'] for r in eligible)
    return min(limit,max(1,floor(min(limit,total*(count/reference)*pop['scale'])+.5)))

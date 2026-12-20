"""Eligible survivor locations in an already assembled scene.

Keep occupancy before the disaster for site weighting. A flooded or lost
floor can contribute to demand without being a destination for a survivor.
"""
from collections import defaultdict
from math import floor

from flood_buildings import floor_depth
from suburb_homes import ENVELOPE, FLOOR


def sheltered_surface(row):
    """An exposed flat deck alone is insufficient evidence for a rubble-top pose."""
    return row['zone'] != 'rubble_surface' or row['visible_fraction'] <= .8


def destinations(b, site):
    """Return per-floor eligible loads for this static snapshot."""
    loads = site['load']
    if site['disaster'] == 'hurricane':
        depth = floor_depth(b)
        pitch = (3.6 if 'lot' not in b else FLOOR if b['kind'] in ENVELOPE
                 else b['rule'].get('height',3.10))
        loads = [w if depth <= pitch*i else 0. for i,w in enumerate(loads)]
    if site['state'] in ('slab', 'burnout') or b.get('wind_structure') == 'slab':
        return [0.] * len(loads)
    if b.get('wind_structure') == 'wall failure':
        # wind_roofs._strike removes the top storey's walls in this mode.
        return loads[:-1] + [0.]
    return list(loads)


def _weights(site):
    """Relative preferences for surviving above-ground floors."""
    loads = site['eligible_load']
    event = site['disaster']
    if event=='fire':
        # Above-ground survivor subset in the first 2,000 Firefighter Rescue Surveys.
        floors = [619,390,114]+[34/max(1,len(loads)-3)]*max(0,len(loads)-3)
        return [floors[i] if load else 0. for i,load in enumerate(loads)]
    if event=='tornado' and site.get('residential') and loads[0]:
        # Give ground floors priority without forcing people into missing basements.
        return [loads[0]*4]+list(loads[1:])
    return loads


def floor_weight(site,level):
    """Normalize by available floors. Exterior odds are scenario choices."""
    if site['disaster']=='hurricane':
        outside = .4 if site['state'] in ('deep','shallow') else .2
    elif site['disaster']=='fire':
        outside = 64/1183
    else:
        outside = .2
    weights = _weights(site)
    if level:
        return weights[level-1]
    return sum(weights)*outside/(1-outside) if any(weights) else 1.


def location(site, rng, has_debris):
    """Draw a proposal only on a surviving floor or a hazard-specific exit."""
    event, state = site['disaster'], site['state']
    weights = _weights(site)
    if not any(weights):
        if event == 'fire':
            return 'exit_apron', 0
        if event == 'hurricane':
            return 'dry_exit', 0
        return ('debris_edge', 0) if has_debris else None
    level = rng.choices(range(1,len(weights)+1),weights)[0]
    if event=='fire':
        if rng.random() < 64/1183:
            return 'exit_apron', 0
        zone = rng.choices(('door','window','room'),(121,72,423))[0]
    elif event=='tornado':
        if has_debris and rng.random()<.2:
            return 'debris_edge',0
        zone = rng.choices(('door','window','room'), (2,2,6))[0]
    elif state in ('shallow','deep'):
        return ('upper_refuge',level) if rng.random()<.6 else ('dry_exit',0)
    elif rng.random()<.2:
        return 'dry_exit',0
    else:
        zone = rng.choices(('door','window','room'),(2,3,5))[0]
    if zone=='door':
        if weights[0]:
            return 'door',1
        zone = 'room'
    return zone,level


def heat_exclusion(vents, incident):
    """Match the exclusion around active openings and the static fire field."""
    cells = defaultdict(list)
    for x,y,z in vents:
        cells[floor(x/2), floor(y/2)].append((x,y,z))

    def hot(point):
        x,y,z = point
        i,j = floor(x/2), floor(y/2)
        for a in range(i-1,i+2):
            for b in range(j-1,j+2):
                if any((x-u)**2+(y-v)**2+(z-w)**2 < 2.25 for u,v,w in cells.get((a,b),())):
                    return True
        value = incident(x,y,z)
        return bool(value and value[0] > .24)

    return hot

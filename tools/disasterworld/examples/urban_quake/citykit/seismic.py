"""Seeded spatial variation and secondary earthquake damage, in plan coordinates."""
from collections import defaultdict
from functools import lru_cache
from math import cos, floor, pi, sin, sqrt
from random import Random
from statistics import NormalDist

import impact


@lru_cache(maxsize=4096)
def _node(seed, i, j):
    return Random(f'quake/patch/{seed}/{i}/{j}').gauss(0, 1)


def loss_threshold(seed, site, x, y):
    """Uniform marginal draw with correlated neighbours, independent of traversal.

    Interpolate a shared normal field across roughly one block. Normalize its
    variance so grid corners are no more likely to fail than cell centres.
    The independent term retains building-to-building differences. A single
    threshold per site keeps lower collapse rates a subset of higher ones.
    """
    x, y = x / 88, y / 88
    i, j = floor(x), floor(y)
    a, b = x - i, y - j
    shared = variance = 0.
    for u, wx in ((i, 1-a), (i+1, a)):
        for v, wy in ((j, 1-b), (j+1, b)):
            weight = wx * wy
            shared += weight * _node(seed, u, v)
            variance += weight ** 2
    independent = Random(f'quake/site/{seed}/{site}').gauss(0, 1)
    return NormalDist().cdf(.8 * shared / sqrt(variance) + .6 * independent)


def side_contacts(plan):
    """Intersect the actual fall corridors with individual urban window bays.

    In the 80 m plan only the other parcel in the same row can be reached.
    Opposite frontages are 20 m apart and the back alley is 12 m across.
    The runout fan points out of its source, never through the source building.
    A hit damages the facing wall only, without generating another collapse.
    """
    sources = defaultdict(list)
    for src in plan['sources']:
        if src['grade'] == 2 and src['face']:
            # Repeating the contact pass on a saved plan must still see the
            # impact at the wall before the rubble came to rest against it.
            if 'unblocked_reach' in src:
                src = dict(src, reach=src['unblocked_reach'])
            sources[src['building']].append(src)
    slots = {(b['block'], b['slot']): b for b in plan['buildings']}
    for target in plan['buildings']:
        target.pop('wall_impacts', None)
        other = slots.get((target['block'], target['slot'] ^ 1))
        if target.get('collapse') or not other:
            continue
        x, y = target['origin'][:2]
        a = target['yaw']
        c, s = cos(a), sin(a)
        dx, dy = other['origin'][0]-x, other['origin'][1]-y
        side = 1 if dx*c + dy*s > 0 else -1
        fans = [src for src in sources.get(other['id'], ())
                if side * cos(src['angle'] - a) < -.5]
        if not fans:
            continue
        # A thin strip just inside the wall at each 4 m bay in fronts.skin.
        tx = side * (target['width']/2 - .05)
        for bay in range(6):
            ty = -5 + 4*bay
            px, py = x+c*tx-s*ty, y+s*tx+c*ty
            hit = impact.resolve(fans, px, py, a+pi/2, 4., .10, 'wall')
            if not hit:
                continue
            hit.update(building=other['id'], wall=side, bay=bay,
                       seed=f"wall/{plan['seed']}/{target['id']}/{side}/{bay}/{hit['source']}")
            target.setdefault('wall_impacts', []).append(hit)


def confine_runout(plan):
    """Stop a side fall at the edge of the standing neighbour.

    Measure window contacts first using the unconstrained footprint. Only the
    toe of the debris pile and contact region are shortened. Opposing frontages
    and rear walls are beyond the longest run in these 80 m blocks.
    """
    slots = {(b['block'], b['slot']): b for b in plan['buildings']}
    limits = {}
    for (block, slot), b in slots.items():
        other = slots.get((block, slot ^ 1))
        if not other or other.get('collapse') or not b.get('asset_grade'):
            continue
        dx, dy = [q-p for p, q in zip(b['origin'][:2], other['origin'][:2])]
        span = dx*cos(b['yaw']) + dy*sin(b['yaw'])
        gap = abs(span) - .5*(b['width']+other['width'])
        if gap <= 0:
            continue
        stop = dict(face=1 if span > 0 else -1, gap=gap, building=other['id'])
        limits[b['id']] = b, stop
        # Shifted deck edges may also meet the adjacent wall on tight sites.
        if b.get('collapse') and gap < 6.:
            b['side_stop'] = stop
    for src in plan['sources']:
        if src['building'] not in limits:
            continue
        owner, stop = limits[src['building']]
        if src['face'] != stop['face']:
            continue
        if src['mesh_reach'] >= stop['gap'] - .1:
            owner['side_stop'] = stop
        limit_fan(src, stop)


def limit_fan(source, stop):
    if stop and source['face'] == stop['face'] and source['reach'] > stop['gap']:
        source['unblocked_reach'] = source['reach']
        source['blocked_by'] = stop['building']
        source['reach'] = stop['gap']
        source['mesh_reach'] = min(source['mesh_reach'], stop['gap'])

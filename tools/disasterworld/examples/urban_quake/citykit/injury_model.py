"""Seeded, building-resolved injured survivor candidates, independent of Blender.

A scenario sampler, not a casualty prediction. Source denominators differ:
earthquake, tornado and flood are per exposed person, fire per affected
building. Proposed locations are hypotheses. Geometry must still confirm
access, line of sight, support and clearance before a survivor is emitted.
"""
from math import isfinite

import flood_buildings
from occupancy import _occupancy, stream
from suburb_homes import ENVELOPE, FLOOR, plan as house_plan


MODEL = 'disasterworld.injured/2'
_FIELDS = ('occupants', 'injured', 'excluded', 'capped', 'proposed')


# NIBS, Natural Hazard Mitigation Saves, vol. II, Table E-1. Nonfatal
# indoor injuries of severities 1, 2, 3 only. Mapping visual grades to
# these damage states is approximate, not a structural fragility analysis.
_QUAKE = {
    'intact': (0., 0., 0.),
    'slight': (.0005, 0., 0.),
    'moderate': (.0025, .0003, 0.),
    'extensive': (.01, .001, .00001),
    'complete': (.05, .01, .0001),
    'collapse': (.40, .20, .05),
}


def _risk(b, event, residential, swept):
    """Return state, mean injury rate before scaling, and serious share if known."""
    h = b.get('hazard', {})
    grade = b.get('grade', h.get('grade', 0))
    if event == 'earthquake':
        grade = b.get('asset_grade', grade)
        state = b.get('damage_state', h.get('damage_state'))
        if b.get('collapse'):
            state = 'collapse'
        elif state is None:
            response = h.get('response', h.get('intensity', 0.))
            state = ('intact', 'moderate' if response >= .5 else 'slight', 'extensive')[grade]
            if not grade and b.get('wall_impacts'):
                state = 'slight'  # actual debris contact on an otherwise intact neighbour
        rates = _QUAKE[state]
        rate = sum(rates)
        return state, rate, sum(rates[1:]) / rate if rate else 0.
    if event == 'fire':
        # USFA 2017-19 nonconfined building fires, vol. 21 issues 2 & 9,
        # Table 2. Civilian injuries per reported fire, not per resident.
        if b.get('fire_damage', {}).get('burnout') or b.get('burnout'):
            state = 'burnout'
        elif grade or b.get('fire_damage'):
            state = 'affected'
        else:
            return 'intact', 0., None
        return state, .0455 if residential else .0169, None
    if event == 'tornado':
        # Fricker, Tables 2-3, 1995-2016. Estimated path population for
        # casualty-producing tornadoes only. Grade multipliers are assumptions.
        if swept or b.get('wind_structure') == 'slab' or b.get('collapse'):
            state, factor = 'slab', 1.7
        elif grade:
            state, factor = ('major', 1.22) if grade >= 2 else ('local', .65)
        elif b.get('wind_damage'):
            state, factor = 'incidental', .3
        else:
            return 'intact', 0., None
        return state, factor * 24229 / 1129460, None
    raise ValueError(f'Unsupported building hazard {event}')


def _hurricane(b, weights, acute, scale):
    """Return ground state, mean risk, scaled probability and dry floor loads.

    The CDC Sandy survey (Table 2) measured first-week household injuries.
    Here we approximate each occupant's exposure by their own floor's water
    depth. An inundated lobby has no assigned residents or office workers.
    """
    h = b.get('hazard', {})
    depth = flood_buildings.floor_depth(b) if h else 0.
    exposed = (depth > 0 or h.get('frontage_depth_m', 0.) > 0 or
               b.get('grade', h.get('grade', 0)) or b.get('wind_damage'))
    if not exposed:
        return 'intact', 0., 0., weights
    # Match the urban slab, dwelling, attached and commercial storeys used
    # by the placement pass. The depth already accounts for the raised sill.
    pitch = (3.6 if 'lot' not in b else FLOOR if b['kind'] in ENVELOPE
             else b['rule'].get('height', 3.10))
    depths = [round(max(0., depth - i * pitch), 5) for i in range(len(weights))]
    state = 'deep' if depths[0] >= .9144 else 'shallow' if depths[0] else 'dry_floor'
    rates = [acute * (24 / 95 if z >= .9144 else 28 / 243 if z else 23 / 771)
             for z in depths]
    # Marginalize the unknown source floor over the day/night occupancy.
    # Cap on each floor before averaging so scaling cannot shift risk from
    # a saturated wet floor onto occupants of a dry one.
    total = sum(weights) or 1.
    rate = sum(w * r for w, r in zip(weights, rates)) / total
    probability = sum(w * min(1., scale * r) for w, r in zip(weights, rates)) / total
    dry = [0. if z else w for w, z in zip(weights, depths)]
    return state, rate, probability, dry


def _draw(rng, n, event, rate):
    if not n or rate <= 0.:
        return 0
    if event == 'fire':
        # USFA vol. 21 issue 4, Table 1. Approximate 3+ as 4 and transfer
        # the residential multiplicity distribution to nonresidential fires.
        # Normalize *after* limiting group sizes to actual occupancy.
        sizes = (1, min(n, 2), min(n, 4))
        weights = (82, 12, 6)
        mean = sum(s * w for s, w in zip(sizes, weights)) / 100
        return rng.choices(sizes, weights)[0] if rng.random() < rate / mean else 0
    if rate >= 1.:
        return n
    return sum(rng.random() < rate for _ in range(n))


def _location(rng, event, state, weights):
    """Sample before filtering. Never relabel a lost interior as an exterior."""
    levels = len(weights)
    if event == 'fire':
        # Firefighter Rescue Survey, first 2,000 voluntary reports. Conditional
        # survivor counts in selected floor positions and above-grade stories.
        # The porch/deck share is a proxy for exterior exit candidates.
        if rng.random() < 64 / 1183:
            return 'exit_apron', 0
        zone = rng.choices(('door', 'window', 'room'), (121, 72, 423))[0]
        stories = [619, 390, 114][:levels]
        if levels > 3:
            stories.extend([34 / (levels - 3)] * (levels - 3))
        weights = [w if occupied else 0 for w, occupied in zip(stories, weights)]
    elif event == 'hurricane':
        if state in ('deep', 'shallow'):
            if rng.random() < .6:
                if not any(weights):
                    return None
                return 'upper_refuge', rng.choices(range(1, levels + 1), weights)[0]
            return 'dry_exit', 0
        zone = rng.choices(('room', 'door', 'dry_exit'), (4, 2, 4))[0]
    elif event == 'tornado':
        zone = rng.choices(('room', 'door', 'debris_edge'),
                           (7, 0, 3) if state == 'slab' else (6, 2, 2))[0]
    else:
        zone = rng.choices(('room', 'door', 'window', 'debris_edge'), (6, 2, 1, 1))[0]
    if zone in ('dry_exit', 'debris_edge'):
        return zone, 0
    if state in ('burnout', 'slab'):
        return None
    # A door candidate is at the exterior entrance, including lobby entrances.
    floor = 1 if zone == 'door' else rng.choices(range(1, levels + 1), weights)[0]
    return zone, floor


def _rubble_cases(b, seed, injured):
    """Sample existing nonfatal cases close to the front of a failed structure.

    A 1.8 m edge strip and one candidate per ~5 m bay are scene assumptions.
    No sightline, void or rescue outcome is asserted by this planning step.
    """
    if not injured:
        return []
    if b['kind'] in ENVELOPE and 'seed' in b.get('lot', {}):
        # Exclude the garage, driveway and yard, matching residential_collapse.
        width, depth = house_plan(b['kind'], b['lot']['seed'])[:2]
        slots = max(1, round(width / 5))
    else:
        width, depth = b.get('width'), b.get('depth')
        if not width or not depth or min(width, depth) <= 0:
            return []  # Legacy household record with no footprint.
        # Same fan centers as urban_collapse._free_sources.
        slots = max(3, round(width / 5))
    uid = b['id']
    chosen = {}
    for i in range(injured):
        rng = stream(seed, uid, ('rubble', i))
        if rng.random() * depth >= 1.8:
            continue
        slot = rng.randrange(slots)
        # Resolve shared openings independently of any global population cap.
        score = rng.random()
        if slot not in chosen or score < chosen[slot][0]:
            pose_seed = rng.randrange(2**31)
            pose = 'supine_reach' if rng.random() < .42 else 'supine'
            chosen[slot] = score, dict(site=uid, case=i, zone='rubble_void', floor=0,
                                       pose=pose, pose_seed=pose_seed,
                                       frontage=(slot + .5) / slots)
    return [case for _, case in chosen.values()]


def estimate(d, *, seed=None, period='day', scale=1., acute=.20, limit=None, exposure_only=False):
    """Return JSON-ready plan and audit totals without modifying the world.

    Scale affects injury rates, never occupancy. Limit is only a ceiling.
    exposure_only skips the individual medical draw for search workload sizing.
    Wind, seismic and flood location weights and all pose mixtures are
    scenario choices rather than measured rescue-location probabilities.
    """
    if period not in ('day', 'night'):
        raise ValueError('Expected day or night')
    if not isfinite(scale) or scale < 0 or not 0 <= acute <= 1:
        raise ValueError('Expected a nonnegative finite scale and acute fraction in [0,1]')
    if limit is not None and (type(limit) is not int or limit < 0):
        raise ValueError('Limit must be a nonnegative integer or None')
    event = d['disaster']
    if event not in ('fire', 'earthquake', 'hurricane', 'tornado'):
        raise ValueError('Unknown disaster')
    seed = d['seed'] if seed is None else seed
    # Structural wind losses are only known after the mesh pass. Honour
    # those immutable source records when replaying an assembled scene.
    swept = {s['building'] for s in d.get('sources', ()) if s.get('structure') == 'slab'}
    rows, proposals = {}, []
    for b in sorted(d['buildings'], key=lambda x: x['id']):
        uid = b['id']
        if uid in rows:
            raise ValueError(f'Duplicate building id {uid}')
        n, uses, weights, basis = _occupancy(b, period, stream(seed, uid, 'occupancy'))
        original_load = weights
        residential = uses[0] in ('flat', 'hotel') or b.get('category') == 'Housing'
        state, rate, scaled, serious = 'intact', 0., 0., None
        if d['level'] and event == 'hurricane':
            state, rate, scaled, weights = _hurricane(b, weights, acute, scale)
        elif d['level']:
            state, rate, serious = _risk(b, event, residential, uid in swept)
            scaled = rate * scale
        injured = 0 if exposure_only else _draw(stream(seed, uid, 'injury'), n, event, scaled)
        row = rows[uid] = dict(site=uid, kind=b['kind'], uses=uses, occupancy_basis=basis,
                               state=state, base_rate=rate,
                               denominator='building' if event == 'fire' else 'person',
                               occupants=n, injured=injured, excluded=0, capped=0, proposed=0)
        if exposure_only:
            row['load'] = original_load
            continue
        if state == 'collapse':
            nearby = _rubble_cases(b, seed, injured)
            row['excluded'] = injured - len(nearby)
            for case in nearby:
                priority = stream(seed, uid, ('rubble_priority', case['case'])).random()
                proposals.append((priority, case))
            continue
        for i in range(injured):
            rng = stream(seed, uid, ('case', i))
            location = _location(rng, event, state, weights)
            if location is None:
                row['excluded'] += 1
                continue
            zone, floor = location
            severe = serious is not None and rng.random() < serious
            pose = rng.choices(('guarded', 'seated', 'supine'),
                               (0, 1, 3) if severe else (3, 5, 2))[0]
            case = dict(site=uid, case=i, zone=zone, floor=floor, pose=pose,
                        pose_seed=rng.randrange(2**31))
            proposals.append((stream(seed, uid, ('priority', i)).random(), case))
    # Rank everyone together for a fair cap. Keep the original case sequence
    # ahead of new void candidates so an uncapped replay keeps its cast order.
    proposals.sort(key=lambda p: p[0])
    cases, voids = [], []
    for index, (_, case) in enumerate(proposals):
        row = rows[case['site']]
        if limit is not None and index >= limit:
            row['capped'] += 1
        else:
            row['proposed'] += 1
            if case['zone'] == 'rubble_void':
                voids.append(case)
            else:
                cases.append(case)
    cases.extend(voids)
    totals = {k: sum(row[k] for row in rows.values()) for k in _FIELDS}
    return dict(model=MODEL, seed=seed, period=period, scale=scale, acute=acute,
                limit=limit, count=len(cases), totals=totals, sites=list(rows.values()), cases=cases)

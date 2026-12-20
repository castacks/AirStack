"""Inspect placed vehicle templates, including copies inside parcel instances.

The visual contact grade is stored in the collection key used by streets.car.
Flood depth, wind exposure and fire damage can each set a high public_grade
on an upright car with an intact roof. Those grades do not certify a crush.
"""
from ast import literal_eval
import re


def _decode(name, ob):
    """Blender may append .001 or truncate the end of a long collection key."""
    try:
        key = literal_eval(name[7:name.rfind(')')+1])
        if isinstance(key, tuple) and len(key) >= 4:
            if key[0] == 'burned car':
                return key[2], False, key[3]
            if key[0] == 'car':
                return key[2], key[3], 0
    except (SyntaxError, ValueError):
        pass
    # Truncation normally affects the trailing material or side, preserving
    # both model and severity. Never infer a crush from regional exposure.
    prefix = re.match(r"^Shared \('[^']+', *'[^']+', *(\d+), *(.*)", name)
    model = int(prefix[1]) if prefix else ob.get('model')
    detail = prefix[2] if prefix else ''
    if name.startswith("Shared ('burned car',"):
        stage = int(detail[0]) if detail[:1].isdigit() else ob.get('fire_vehicle_stage', 0)
        return model, False, stage
    hit = re.match(r"\((\d+), *(-?\d+)", detail)
    grade = int(hit[1]) if hit else ob.get('impact_grade', 0)
    if not grade:
        return model, detail.startswith('True'), 0
    end = int(hit[2]) if hit else ob.get('impact_end')
    return model, (grade, end, ob.get('impact_material'), ob.get('impact_side')), 0


def vehicles(scene):
    """Yield one record per placed vehicle, in metres, with world-space axes."""
    from mathutils import Matrix

    # Collection instances may share an object but appear at different
    # transforms. A duplicate link at the same transform is one vehicle.
    seen = set()

    def visit(ob, parent, site):
        part = ob.instance_collection
        if not part or ob.instance_type != 'COLLECTION' or ob.hide_render:
            return
        transform = parent @ ob.matrix_world
        if part.instance_offset.length_squared:
            transform = transform @ Matrix.Translation(-part.instance_offset)
        if part.name.startswith(("Shared ('car',", "Shared ('burned car',")):
            placement = ob.as_pointer(), tuple(map(tuple, transform))
            if placement in seen:
                return
            seen.add(placement)
            model, hit, fire = _decode(part.name, ob)
            severe = bool(hit and (hit is True or hit[0] >= 2))
            # Local Z points through the roof. Even steep road grades are
            # well below the 60 degree lean used to flag possible rollovers.
            rollover = transform.col[2].xyz.normalized().z < .5
            yield dict(site=site, position=tuple(transform.translation), model=model,
                       forward=tuple(transform.col[0].xyz.normalized()),
                       left=tuple(transform.col[1].xyz.normalized()),
                       source=ob.get('impact_source'), hit=hit, crushed=severe,
                       overturned=rollover, burn_stage=fire,
                       water_depth_m=ob.get('public_water_depth_m', 0.),
                       flood_grade=ob.get('vehicle_flood_grade', 0))
            return
        for child in part.all_objects:
            if child.instance_collection:
                yield from visit(child, transform, ob.get('id', site))

    identity = Matrix.Identity(4)
    for ob in scene.objects:
        if ob.instance_collection:
            yield from visit(ob, identity, None)


def audit(scene):
    """Return overlapping damage counts. No state here implies a viable seat."""
    rows = list(vehicles(scene))
    return dict(total=len(rows),
                crushed=sum(v['crushed'] for v in rows),
                overturned=sum(v['overturned'] for v in rows),
                crushed_or_overturned=sum(v['crushed'] or v['overturned'] for v in rows),
                fire_damaged=sum(bool(v['burn_stage']) for v in rows),
                burned_out=sum(v['burn_stage'] == 2 for v in rows),
                flood_damaged=sum(bool(v['flood_grade']) for v in rows),
                wet=sum(v['water_depth_m'] > 0. for v in rows),
                damaged=sum(bool(v['crushed'] or v['overturned'] or v['hit'] or
                                 v['burn_stage'] or v['flood_grade']) for v in rows))


def _exit_points(car, spec, strike):
    """Seed positions beside real doors and bumpers. The caller fits each body."""
    from math import atan2, hypot, pi
    from random import Random

    x, y, z = car['position']
    f, l = car['forward'], car['left']
    norm = hypot(f[0], f[1])
    if norm < .5:  # No door-side estimate for a car balanced on its nose.
        return []
    u, v = f[0]/norm, f[1]/norm
    heading = atan2(v, u)
    half_length, half_width = spec.length/2, spec.width/2
    if car['overturned']:
        # Project the rolled body box instead of treating the tyres as its base.
        up = (f[1]*l[2]-f[2]*l[1], f[2]*l[0]-f[0]*l[2], f[0]*l[1]-f[1]*l[0])
        x += .5*spec.height*up[0]
        y += .5*spec.height*up[1]
        z += min(0.,spec.height*up[2])-half_width*abs(l[2])
        half_width = abs(u*l[1]-v*l[0])*half_width + abs(u*up[1]-v*up[0])*.5*spec.height
    rng = Random(str((strike['source'], round(x,3), round(y,3))))
    points = []

    def propose(along, across, angle):
        h = z if car['overturned'] else z + f[2]*along + l[2]*across
        point = (x + u*along - v*across, y + v*along + u*across, h)
        # Resting poses lie along their local Y axis.
        points.append((point, angle + rng.choice((-1,1))*pi/2 + rng.uniform(-.21,.21)))

    side = -strike['side']
    seats = [.34] if spec.kind == 'panel van' else [.34, -.62]
    if strike['end'] > 0:
        seats.reverse()
    for gap in (.54, .84):
        for seat in seats:
            propose(seat+rng.uniform(-.11,.11), side*(half_width+gap), heading)
    # Prefer the bumper farthest from the impact. A central hit allows both.
    for end in ((-strike['end'],) if strike['end'] else (-1,1)):
        for gap in (.54, .82):
            propose(end*(half_length+gap), side*rng.uniform(.12,.48), heading+pi/2)
    return points


def vehicle_exits(scene, sources):
    """Group possible ground placements by the building that struck each car.

    Never infer a source from the closest house or where the vehicle is parked.
    Public wind damage can lack an impact tag. In that case reproduce the
    actual vehicle-landing contact and match the exact visual damage variant.
    """
    from collections import defaultdict
    from math import atan2, floor

    import impact
    from vehicles import FLEET

    cars = [v for v in vehicles(scene) if (v['crushed'] or v['overturned'])
            and v['burn_stage'] < 2 and v['flood_grade'] < 2 and v['model'] is not None]
    if not cars:
        return {}
    buildings = {ob['id'] for ob in scene.objects if ob.get('asset_key') and 'id' in ob}
    by_key, nearby = {}, defaultdict(list)
    for src in sources:
        key = src.get('key')
        if not key or src.get('floating') or not src.get('grade'):
            continue
        uid = src.get('building') or key.rpartition('/')[0]
        if uid not in buildings or src.get('wind') and not src.get('landing'):
            continue
        by_key[key] = uid, src
        if 'landing' in src and src['grade'] >= 2:
            x, y = src['landing'][:2]
            nearby[floor(x/10), floor(y/10)].append(src)

    result = defaultdict(list)
    for car in cars:
        if not 0 <= car['model'] < len(FLEET):
            continue
        spec = FLEET[car['model']]
        x, y, _ = car['position']
        heading = atan2(car['forward'][1], car['forward'][0])
        if car['source']:
            entry = by_key.get(car['source'])
            if not entry:
                continue
            candidates = [entry[1]]
        else:
            i, j = floor(x/10), floor(y/10)
            candidates = [s for a in range(i-1,i+2) for b in range(j-1,j+2)
                          for s in nearby.get((a,b),())]
        strike = impact.resolve(candidates, x, y, heading, *spec.footprint)
        if not strike or car['crushed'] and strike['severity'] != 2:
            continue
        hit = car['hit']
        if isinstance(hit, tuple) and any(value is not None and value != actual
                                          for value,actual in zip(hit, impact.car_hit(strike))):
            continue
        uid, _ = by_key[strike['source']]
        points = _exit_points(car, spec, strike)
        if points:
            result[uid].append(dict(center=car['position'], source=strike['source'], points=points))
    return dict(result)

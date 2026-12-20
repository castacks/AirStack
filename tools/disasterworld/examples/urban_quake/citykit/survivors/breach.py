"""Find surviving floor beside an actual lost facade bay in a standing building.

The plan supplies candidate openings. Rays, nearby fragments and the ordinary
pose/contact and visibility checks decide whether each candidate is usable.
All public floor and attached-unit numbers are one-based.
"""
from functools import lru_cache
from math import atan2, cos, hypot, pi, sin
from typing import NamedTuple

from flood_buildings import floor_offset
from suburb_homes import ENVELOPE, FLOOR


class Bay(NamedTuple):
    x: float       # along-wall centre in the rotated local frame
    y: float       # position of the wall, +Y points indoors
    width: float
    z: float       # nominal finished floor elevation in world coordinates
    cut: float     # planned deck loss, actual support is always tested separately
    turn: float = 0.  # radians relative to the original street face
    opening: int | None = None  # one-based index in the site's seismic_openings


def _standing(site):
    return not site.get('collapse') and site.get('asset_grade', site.get('grade')) == 2


def units(site, floor):
    """Attached units whose front room actually lost its wall on this floor."""
    if floor < 1 or not _standing(site) or site['kind'] not in ('apartments', 'terrace'):
        return []
    return [j for j, row in enumerate(site['rule']['loss'], 1)
            if floor <= len(row) and row[floor-1] == 2]


@lru_cache(maxsize=1)
def _designs():
    import plan
    return {m.code: m for m in plan.designs()}


def _pitch(site):
    if 'lot' not in site:
        return 3.6
    return FLOOR if site['kind'] in ENVELOPE else site['rule'].get('height', 3.10)


def bays(site, floor):
    """Match lost facade modules, excluding cracked walls, windows and garages."""
    if not _standing(site) or not 1 <= floor <= site['rule']['levels']:
        return ()
    level = floor-1
    z = site['origin'][2]+floor_offset(site)+level*_pitch(site)
    # A lighter front variant has no traversable packed breach.
    # Rows use the recomputed loss map, which already has only real openings.
    moved = site.get('seismic_base_grade')==1 and not site.get('seismic_rows')
    main = () if moved else _primary(site, floor, z)
    added = []
    for index, wall in enumerate(site.get('seismic_openings', ()), 1):
        if wall['floor'] != floor or wall['width'] <= .32:
            continue
        if site['kind'] in ('apartments','terrace') and (
                not wall.get('unit') or wall['unit'] != site.get('_unit')):
            continue
        # Rotate the local coordinate system, not the parcel or its contents.
        nx,ny = wall['nx'],wall['ny']
        length = hypot(nx,ny)
        if length == 0:
            continue
        x,y = wall['x'],wall['y']
        added.append(Bay((nx*y-ny*x)/length, -(nx*x+ny*y)/length,
                         wall['width'],z,0.,atan2(nx,-ny),index))
    return main+tuple(added)


def _primary(site, floor, z):
    rule = site['rule']
    level = floor-1
    if 'lot' not in site:
        # Same stepped frontage, extra street-level bay and failed interval as
        # fronts.front and damage.Wing.lost. A major asset can have intact floors.
        from variation import spans
        m = _designs().get(site['asset'].split()[0])
        if not m or not m.hit(level):
            return ()
        n = m.bays + int(not level and m.bays % 2 == 0)
        width = m.span(level)
        pitch = width/n
        left, right = spans(m)[level]
        centres = ((j-(n-1)/2)*pitch for j in range(n))
        return tuple(Bay(x, -7., pitch, z, 0.) for x in centres
                     if left < width/2-m.hand*x < right)
    lot = site['lot']
    if site['kind'] in ENVELOPE:
        if level and not rule['upper']:
            return ()
        # The upper opening narrows randomly to between 72% and 100%.
        width = rule['span']*(.72 if level else 1.)
        return (Bay(rule['breach'], lot['setback'], width, z, 0.),)
    if site['kind'] in ('apartments', 'terrace'):
        from residential_failure import attached_layout
        layout, _ = attached_layout(site['kind'], lot['seed'], lot['w'], lot['d'])
        pitch = layout['pitch']
        # The breached room is in the right half of each staggered module.
        return tuple(Bay(layout['center']+pitch*(j-(layout['units']+1)/2+.25),
                         layout['setback']+layout['stagger']*((j-1) % 2), pitch/2, z, 0.)
                     for j in units(site, floor) if site.get('_unit', j) == j)
    from suburb_failure import FRONT
    row, span = rule['loss'][level], rule['span']
    return tuple(Bay(2+(j-len(row)//2)*span, FRONT, span, z,
                     rule['floor_cut'][j] if level else 0.)
                 for j, damage in enumerate(row) if damage == 2)


def _frame(site, bay):
    from mathutils import Vector
    angle = site['yaw']+bay.turn
    c, s = cos(angle), sin(angle)
    return Vector((*site['origin'][:2], 0.)), Vector((c, s, 0.)), Vector((-s, c, 0.))


def _drop(site, floor):
    # Only suburb_homes.draw bends a whole occupied deck down by up to 1.83 m.
    # Torn plates elsewhere lose area, but the surviving floor stays level.
    return 1.83 if floor == 2 and site['kind'] in ENVELOPE else .033


def _support(world, point, drop):
    from .contact import UP, eligible
    hit = world.cast(point+.18*UP, -(.19+drop)*UP)
    if eligible(hit, True) and -.033 <= point.z-hit[0].z <= drop:
        return hit[0]


def _aperture(world, frame, bay, x, drop):
    """Return the local sill height for a low, torso-wide gap through the wall."""
    from .contact import UP
    origin, right, back = frame
    wall = origin+x*right+bay.y*back+bay.z*UP
    if drop > .033:
        # A deformed upper deck moves the sill and header along with it. A
        # short probe inside avoids the trim and never reaches the floor below.
        for depth in (.32, .64, .92):
            floor = _support(world, wall+depth*back, drop)
            if floor is not None:
                wall.z = floor.z
                break
        else:
            return None
    start = wall-.32*back
    for shift in (0., -.16, .16):
        for height in (.42, 1.04, 1.53):
            if world.cast(start+shift*right+height*UP, .72*back):
                return None
    return wall.z


def crossing(world, site, floor, eye, targets):
    """Find the lost bay crossed by a clear sightline on this very floor."""
    from mathutils import Vector
    eye = Vector(eye)
    targets = tuple(map(Vector, targets))
    for bay in bays(site, floor):
        frame = _frame(site, bay)
        origin, right, back = frame
        ey = (eye-origin).dot(back)
        if ey >= bay.y:
            continue
        for target in targets:
            ty = (target-origin).dot(back)
            if ty <= bay.y:
                continue
            cross = eye.lerp(target, (bay.y-ey)/(ty-ey))
            x = (cross-origin).dot(right)
            if abs(x-bay.x) >= bay.width/2:
                continue
            z = _aperture(world, frame, bay, x, _drop(site, floor))
            if (z is not None and .02 < cross.z-z < _pitch(site)-.12
                    and not world.cast(eye, target-eye)):
                return bay
    return None


def visible(world, site, floor, eye, target):
    return crossing(world, site, floor, eye, (target,)) is not None


def proposals(world, site, q, seed):
    """Try several poses behind each verified opening, staying on the assigned floor."""
    import occupancy
    from .contact import UP
    rng = occupancy.stream(seed, site['id'], ('breach', q['case']))
    choices = list(bays(site, q['floor']))
    rng.shuffle(choices)
    drop = _drop(site, q['floor'])

    def behind(bay):
        frame = _frame(site, bay)
        origin, right, back = frame
        # Avoid rejecting a whole bay for one dangling stud across its centre.
        offset = rng.choice((-1, 1))*bay.width*.21
        x = next((u for u in (bay.x, bay.x+offset, bay.x-offset)
                  if _aperture(world, frame, bay, u, drop) is not None), None)
        if x is None:
            return
        # Keep the first trials just behind the scatter. Include deeper deck
        # positions for the torn urban corner slabs and upper commercial bays.
        reach = 2.02 if site['kind'] in ENVELOPE else 2.65 if '_unit' in site else 4.2
        depths = (.97, 1.49, 1.92)
        for trial in range(15):
            u = x+rng.uniform(-.23, .23)*bay.width
            depth = (bay.cut+depths[trial] if trial < len(depths) else
                     rng.uniform(bay.cut+.72, max(bay.cut+1.44, reach)))
            p = origin+u*right+(bay.y+depth)*back+bay.z*UP
            if bay.opening and '_bounds' in site:
                # A corner opening can otherwise sample the next lot or garage.
                a,b,c,d = site['_bounds']
                dx,dy = (p-origin).xy
                cs,sn = cos(site['yaw']),sin(site['yaw'])
                if not (a < cs*dx+sn*dy < b and c < cs*dy-sn*dx < d):
                    continue
            # Never snap down through an absent slab to a different storey.
            support = _support(world, p, drop)
            if support is None:
                continue
            yaw = site['yaw']+bay.turn+rng.choice((0., pi, pi/2, -pi/2))+rng.uniform(-.49, .49)
            yield tuple(support), yaw

    if not any(b.opening for b in choices):
        # Preserve the exact trial sequence of frozen plans.
        for bay in choices:
            yield from behind(bay)
        return
    # A placement attempt has a small budget. Probe distinct bays before
    # spending that budget on depth variations of the first one.
    trials = [behind(bay) for bay in choices]
    while trials:
        for stream in trials.copy():
            point = next(stream, None)
            if point is None:
                trials.remove(stream)
            else:
                yield point


def near_rubble(world, point, site=None, floor=None, opening=None):
    """Require real loose pieces near the fitted root on the same interior floor.

    The library batches contents into meshes. Inspect just the nearby faces of
    their evaluated instances. Furniture, the exterior apron and wall stubs
    must not qualify simply because a material happens to be concrete or wood.
    """
    from mathutils import Vector
    p = Vector(point)
    radius = 1.45
    drop = .033
    caps = (4, 7)
    if site is not None:
        if floor is None:
            floor = 1+round((p.z-site['origin'][2]-floor_offset(site))/_pitch(site))
        openings = [(b,*_frame(site,b)) for b in bays(site, floor) if b.opening == opening]
        if not openings:
            return False
        drop = _drop(site, floor)
        caps = (4,) if site['kind'] in ENVELOPE else (7,)
    min_height = -.16 if drop > .033 else .005
    pieces = 0
    for inst in world.nearby(p, radius):
        mesh = inst.mesh
        faces = world.tree(inst).find_nearest_range(inst.inverse @ p, inst.scale*radius)
        # An n-gon can produce several BVH triangles with the same polygon ID.
        seen = set()
        for _, _, i, _ in faces:
            if i in seen:
                continue
            seen.add(i)
            face = mesh.polygons[i]
            n = len(face.vertices)
            if n not in caps or face.normal.z < .88:
                continue
            q = inst.matrix @ face.center
            if not min_height < q.z-p.z < .18 or (q-p).length > radius:
                continue
            if site is not None:
                if not any(.06 < (q-origin).dot(back)-b.y < 4.75
                           and abs((q-origin).dot(right)-b.x) < b.width/2+.25
                           and -drop < q.z-b.z < .2
                           for b,origin,right,back in openings):
                    continue
            material = mesh.materials[face.material_index] if mesh.materials else None
            if not material or material.get('dw_furniture'):
                continue
            # quake.shard has a seven-sided tilted cap. Detached failures use
            # loose 1.49:1 boards with pitched tops instead (suburb_homes.failure).
            vs = [inst.matrix @ mesh.vertices[k].co for k in face.vertices]
            if n == 7:
                # The three scatter generators tilt their chips about 10–12°.
                # A horizontal end cap on a seven-sided post is not rubble.
                if not .965 < face.normal.z < .992 or not .013 < max((v-q).length for v in vs) < .30:
                    continue
            else:
                a, b = sorted(((vs[0]-vs[1]).length, (vs[2]-vs[1]).length))
                if not (.040 < a < .137 and 1.46 < b/a < 1.52 and face.normal.z < .999):
                    continue
            pieces += 1
            if pieces == 2:
                return True
    return False

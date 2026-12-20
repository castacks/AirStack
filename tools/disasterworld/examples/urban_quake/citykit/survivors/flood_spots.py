"""Seeded hurricane rescue proposals on the public frontage of a damaged site."""
from math import cos, pi, sin

from stormwater import stage_lookup
from wind import bounds
from .workload import condition


def _frontage(d, b, rng):
    """Probe the sidewalk and the near traffic lanes in the host's street frame."""
    left, right, front, _ = bounds(b)
    lot = b.get('lot')
    if lot:
        from suburb_plan import pose
        # The parcel origin is behind the walk. Its distance to the kerb
        # varies with the street curvature and the clearance of the lot.
        roads = d['roads']
        i = lot['road'] - 1
        road = (roads[i] if 0 <= i < len(roads) and roads[i]['id'] == lot['road']
                else next((r for r in roads if r['id'] == lot['road']), None))
        if road is None:
            return
        half = road['width']/2
        side = lot['side']
        bed = -.118 + .000026*(road['id'] % 59)
    else:
        # Urban facades face a 4 m walk and a 12 m carriageway.
        half = 6.
        bed = -.15
        angle = b['yaw']
        ox, oy, _ = b['origin']

    # Stratify across the frontage and from the walk to just past the
    # centreline. Jitter each sample independently, including on retries.
    for row in range(5):
        for col in range(7):
            u = left + (col+rng.random())*(right-left)/7
            if row:
                inset = .85 + (row-1+rng.random())*half/4
                offset = bed
            elif lot:
                inset, offset = rng.uniform(-2.40, -2.05), .013
            else:
                inset, offset = rng.uniform(-2.75, -1.10), 0.
            if lot:
                cx, cy, angle = pose(road, lot['s']+side*u)
                v = side*(half-inset)
                x, y = cx-v*sin(angle), cy+v*cos(angle)
            else:
                v = front-4.-inset
                x = ox+u*cos(angle)-v*sin(angle)
                y = oy+u*sin(angle)+v*cos(angle)
            yield x, y, angle, offset


def candidates(d, b, surface, rng, *, water=None):
    """Yield up to 15 (ground point, yaw, depth) hints in world metres.

    Pass a shared stormwater.stage_lookup(d) when surveying many properties.
    The placement search still checks the actual mesh, obstacles and witness.
    """
    if (d['disaster'] != 'hurricane' or not d.get('stormwater') or not d['level']
            or not condition(b, 'hurricane')[1]):
        return
    if water is None:
        water = stage_lookup(d)
    street = getattr(surface, 'street', surface)
    flat = d['stormwater'].get('flat', False)

    def depth_at(x, y, offset):
        if abs(x) > d['width']/2 or abs(y) > d['depth']/2:
            return None
        stage = water(x, y)
        if stage is None:
            return None
        z = offset if flat or street is None else street(x, y)+offset
        return z, stage-z

    def afloat(x, y, yaw, offset, stage):
        # Match the minimum draft clearance and waterline tolerance in
        # flood_rescue.clearance, pending the exact pose and mattress size.
        c, s = cos(yaw), sin(yaw)
        for u in (-.5, 0., .5):
            for v in (-1.05, 0., 1.05):
                if not u and not v:
                    continue
                hit = depth_at(x+c*u-s*v, y+s*u+c*v, offset)
                if hit is None or hit[1] < .25 or abs(sum(hit)-stage) > .025:
                    return False
        return True

    shallow, deep = [], []
    for x, y, angle, offset in _frontage(d, b, rng):
        hit = depth_at(x, y, offset)
        if hit is None or hit[1] < .075:
            continue
        z, depth = hit
        if depth >= .40:
            # Local Y is the long axis. Keep a 1 x 2.1 m float parallel
            # to the kerb, with each corner and edge midpoint in water.
            yaw = angle+rng.choice((-.5, .5))*pi+rng.uniform(-.15, .15)
            if afloat(x, y, yaw, offset, z+depth):
                deep.append(((x, y, z), yaw, depth))
                continue
        if depth <= .56:
            shallow.append(((x, y, z), rng.uniform(-pi, pi), depth))

    rng.shuffle(shallow)
    rng.shuffle(deep)
    for i in range(15):
        if not shallow and not deep:
            break
        options = deep if deep and (i % 2 or not shallow) else shallow
        yield options.pop()

"""Furnish only injured, supported and observable cases in the assembled scene."""
from math import atan2, cos, pi, sin

from mathutils import Vector

import occupancy
from flood_buildings import floor_offset
from suburb_homes import ENVELOPE, plan as house_plan
from wind import bounds
from . import contact


def _site(b, q, seed):
    # Exclude the garage wing when sampling rooms and floor heights.
    site = dict(b, _bounds=bounds(b))
    if b['kind'] in ENVELOPE:
        w,depth,_,_,axis,door,_,_ = house_plan(b['kind'],b['lot']['seed'])
        y = b['lot']['setback']
        site.update(_bounds=(axis-w/2,axis+w/2,y,y+depth), _door_x=door)
    elif b['kind'] in ('apartments','terrace'):
        # Follow suburb_multi.draw's individual modules and staggered stoops.
        from residential_failure import attached_layout
        lot = b['lot']
        layout,_ = attached_layout(b['kind'],lot['seed'],lot['w'],lot['d'])
        n,pitch = layout['units'],layout['pitch']
        rng = occupancy.stream(seed,b['id'],('unit',q['case']))
        j = q['unit']-1 if 'unit' in q else rng.randrange(n)
        if not 0 <= j < n:
            raise ValueError('Invalid attached dwelling number')
        x = layout['center']+pitch*(j-(n-1)/2)
        y = layout['setback']+layout['stagger']*(j%2)
        site.update(_bounds=(x-pitch/2,x+pitch/2,y,layout['back']),
                    _door_x=x-pitch/4,_unit=j+1)
    return site


def _proposals(b, q, seed, surface, sources):
    """Jitter one sampled location. Never move an unseen case to another zone."""
    rng = occupancy.stream(seed, b['id'], ('position',q['case']))
    x0,x1,y0,y1 = b['_bounds']
    door = b.get('_door_x',(x0+x1)/2)
    ox,oy,z = b['origin']
    c,s = cos(b['yaw']),sin(b['yaw'])
    zone, floor = q['zone'], q['floor']
    pitch = (3.6 if 'lot' not in b else 2.99 if b['kind'] in ENVELOPE
             else b['rule'].get('height',3.10))
    height = z+floor_offset(b)+(floor-1)*pitch
    a = rng.uniform(x0+.85,x1-.85)
    spread = 1.45
    if zone == 'room':
        v = rng.uniform(y0+.85,y1-.85)
    elif zone == 'door':
        a,v,spread = door,y0+1.22,.58
    elif zone in ('window','upper_refuge'):
        v,spread = rng.choice((y0+1.03,y1-1.03)),.55
    elif zone == 'exit_apron':
        a,v,spread = door,y0-q.get('setback',1.65),.9
    elif zone == 'dry_exit':
        offset = q.get('setback',2.8)
        a,v = door,rng.choice((y0-offset,y1+offset))
    elif zone == 'debris_edge':
        v = y0-rng.uniform(1.7,3.5)
        if sources:
            # Match a measured debris fan at this property, along its outward ray.
            src = rng.choice(sources)
            dist = src['reach']+.55
            dx = src['x']+dist*cos(src['angle'])-ox
            dy = src['y']+dist*sin(src['angle'])-oy
            a,v = c*dx+s*dy,c*dy-s*dx
            spread = .85
    else:
        raise ValueError(f'Unknown injured survivor zone {zone}')
    for attempt in range(9):
        u,w = a,v
        if attempt:
            u += rng.uniform(-spread,spread)
            w += rng.uniform(-spread,spread)
        if floor:
            u = max(x0+.54,min(x1-.54,u))
            w = max(y0+.54,min(y1-.54,w))
        elif x0-.4 < u < x1+.4 and y0-.4 < w < y1+.4:
            continue
        x,y = ox+c*u-s*w,oy+s*u+c*w
        h = height if floor else surface(x,y) if surface else z
        yield (x,y,h),b['yaw']+rng.uniform(-pi,pi)


def _under_panel(body,matrix,panel,world):
    """The same fallen section must be directly above a head or chest."""
    delta = contact.UP*1.65
    inv = panel.matrix_world.inverted()
    ray = inv.to_3x3() @ delta
    for mark in (body.head,body.chest):
        start = matrix @ mark
        hit = world.cast(start,delta)
        if not hit or not hit[2] or not hit[2].get('dw_rubble'):
            continue
        yes,p,_,_ = panel.ray_cast(inv @ start,ray.normalized(),distance=ray.length)
        if yes and (panel.matrix_world @ p-hit[0]).length < .001:
            return True
    return False


def _void_points(panel, q, seed, body):
    """Probe the torn edges in the frame of the actual posed body."""
    xf = panel.matrix_world
    yaw = atan2(xf[1][0],xf[0][0])
    edge = panel['span_m']*.5
    rng = occupancy.stream(seed,q['site'],('void',q['case']))
    side = rng.choice((-1,1))
    if body.label == 'prone_reach':
        wrist = max((body.landmarks[k][-1] for k in ('left_hand','right_hand')),
                    key=lambda p:p.y)
        for i in range(6):
            sign = side if i%2==0 else -side
            angle = -sign*pi*.5+rng.uniform(-.32,.32)
            x = sign*(edge+rng.uniform(.12,.37))-cos(angle)*wrist.x+sin(angle)*wrist.y
            yield tuple(xf @ Vector((x,rng.uniform(-.13,.24),0))),yaw+angle
    if body.label == 'supine_reach':
        # Place the outer wrist beyond the fractured side while the trunk
        # stays under the section. Test both directions along the incline.
        wrist = max((body.landmarks[k][-1] for k in ('left_hand','right_hand')),
                    key=lambda p:abs(p.x-body.chest.x))
        for i in range(6):
            sign = side if i%2==0 else -side
            angle = (pi if sign*wrist.x<0 else 0.)+rng.uniform(-.42,.42)
            x = sign*(edge+rng.uniform(.09,.31))-cos(angle)*wrist.x+sin(angle)*wrist.y
            y = rng.uniform(-.06,.22)
            yield tuple(xf @ Vector((x,y,0))),yaw+angle
    for i in range(12):
        sign = side if i%2==0 else -side
        # Supine feet point along local -Y. Test both sides of the broken edge.
        x = sign*(edge-rng.uniform(.18,.60))
        y = rng.uniform(-.08,.24)
        angle = yaw+sign*pi*.5+rng.uniform(-.33,.33)
        if (i+q['pose_seed'])%3 == 0:
            angle += pi
            x = sign*(edge-rng.uniform(.29,.62))
        yield tuple(xf @ Vector((x,y,0))),angle
    # The first poses cluster near the middle of the torn edge. If a row
    # of chips or a kerb blocks them, sample across the remaining span of
    # the same opening. Keep every support and collision test unchanged.
    for section in (-.24,.37,.07):
        for sign in (side,-side):
            for inward in (.34,.64,.48):
                for reverse in (False,True):
                    x = sign*(edge-inward+rng.uniform(-.08,.08))
                    y = section+rng.uniform(-.09,.09)
                    angle = yaw+sign*pi*.5+rng.uniform(-.59,.59)
                    yield tuple(xf @ Vector((x,y,0))),angle+(pi if reverse else 0.)

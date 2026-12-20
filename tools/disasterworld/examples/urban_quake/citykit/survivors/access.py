"""Certify one direct exterior view or a short traversable entrance per person.

All dimensions are metres. Glazing always blocks entry. Only a single
transmitting pane can qualify for a separate through-glass observation.
These are local geometric checks, not paths from a specific robot spawn.
"""
from math import ceil, cos, sin
from mathutils import Vector
from .contact import support_name

UP = Vector((0., 0., 1.))
X = Vector((1., 0., 0.))
Y = Vector((0., 1., 0.))
EYE = 1.48
HALF = .29
HEIGHT = 1.80
GROUND = {'turf', 'common grass', 'park paving', 'service', 'tarmac',
          'park gravel', 'bark mulch', 'concrete', 'ground', 'sidewalk'}
FLOORS = {'plank floor', 'stone floor', 'terrazzo', 'rubber mat', 'floor',
          'porch', 'deck', 'step', 'stairs'}


def _foot(world, p, water, outside=False):
    hit = world.cast(p+UP*.55, -UP*1.78)
    if not hit:
        return None
    q, normal, mat = hit
    if normal.z < .95 or mat is None or mat.get('dw_furniture'):
        return None
    name = support_name(mat)
    if not (mat.get('dw_ground') in ('asphalt','paving','lawn') or name in GROUND
            or (not outside and name in FLOORS)):
        return None
    level = water(q.x,q.y)
    if level is not None and level > q.z+.002:
        return None
    return q


def _shoulders(eye, head, chest):
    side = (head-chest).cross(chest-eye)
    if side.length_squared < 1.e-6:
        side = X
    side = side.normalized()*.078
    return chest+side, chest-side


def _sees(world, eye, head, chest):
    """Require four clear rays to the upper body to reject tiny cracks."""
    if not .85 < (eye-chest).length < 18.:
        return False
    if world.cast(eye,head-eye) or world.cast(eye,chest-eye):
        return False
    return not any(world.cast(eye,p-eye) for p in _shoulders(eye,head,chest))


def _clear_pane(mat):
    if not mat or not mat.get('glazed') or mat.name.split('.')[0]!='glass' or not mat.use_nodes:
        return False
    out = mat.node_tree.get_output_node('ALL')
    if not out or not out.inputs['Surface'].is_linked:
        return False
    shader = out.inputs['Surface'].links[0].from_node
    if shader.type == 'BSDF_TRANSPARENT':
        return True
    # finishes.glazing connects a clear BSDF to the transmitted side of
    # a Fresnel mix. An unused Transparent node in an opaque graph is unsafe.
    return (shader.type == 'MIX_SHADER' and shader.inputs[0].is_linked and
            shader.inputs[0].links[0].from_node.type == 'FRESNEL' and
            shader.inputs[1].is_linked and
            shader.inputs[1].links[0].from_node.type == 'BSDF_TRANSPARENT')


def through_glass(world, eye, head, chest):
    """Test one nearby, nearly face-on sheet of the kit's clear window shader.

    Frames, curtains, a second pane, coated/sooted variants and grazing views
    fail. Never pass this rule to path, collision or partial-patch tests.
    """
    if not .85 < (eye-chest).length < 8.:
        return False
    plane = None
    for target in (head,chest,*_shoulders(eye,head,chest)):
        ray = target-eye
        hit = world.cast(eye,ray)
        if not hit:
            return False
        point,n,mat = hit
        if not _clear_pane(mat):
            return False
        direction = ray.normalized()
        if abs(direction.dot(n)) < .75 or (point-target).length < .04:
            return False
        if plane and (abs(plane[1].dot(n)) < .999 or abs((point-plane[0]).dot(n)) > .004):
            return False
        plane = point,n
        start = point+.001*direction
        if world.cast(start,target-start):
            return False
    return True


def _open(world, eye, top):
    """Reject an observer boxed in, under cover, or in another room."""
    for axis in (X,Y,UP):
        if world.cast(eye-axis*.25,axis*.5):
            return False
    distance = max(12.,top-eye.z+1.5)
    for p in (eye,eye+X*.21,eye-X*.21,eye+Y*.21,eye-Y*.21):
        if world.cast(p-UP*.21, UP*(distance+.21)):
            return False
    return True


def _standing(world, base, side, water, first=False):
    """Sample dry support and headroom across a 58 cm standing corridor."""
    center = _foot(world,base,water,first)
    if center is None or abs(center.z-base.z) > (.95 if first else .17):
        return None
    lanes = [center]
    for offset in (-HALF,HALF):
        p = _foot(world,center+side*offset,water)
        if p is None or abs(p.z-center.z) > .085:
            return None
        lanes.append(p)
    for p in lanes:
        if world.cast(p+UP*.045,UP*(HEIGHT-.045)):
            return None
    for h in (.20,.86,1.65):
        if world.cast(lanes[1]+UP*h,lanes[2]-lanes[1]):
            return None
    return lanes


def _result(eye, method, route=()):
    return dict(observation=tuple(eye),access=method,sight_rays=4,
                approach=[tuple(p) for p in route])


def _through_door(world, boundary, out, side, top, head, chest, water):
    """Check a continuous straight approach through a ground floor opening."""
    start = boundary+out*2.55
    # Cheap gates before expensive lane sampling. Reject solid walls,
    # windows with sills and entrances without any potential sightline.
    if world.cast(start+UP*.96,-out*3.1) or world.cast(start+UP*.25,-out*3.1):
        return None
    if not any(_sees(world,boundary-out*d+UP*EYE,head,chest) for d in (1.,2.,3.)):
        return None
    previous = None
    route = []
    steps = ceil((2.55+3.)/.24)
    for i in range(steps+1):
        depth = i*(2.55+3.)/steps-2.55
        p = boundary-out*depth
        if previous:
            p.z = previous[0].z
        lanes = _standing(world,p,side,water,first=not i)
        if not lanes:
            return None
        if i==0 and not _open(world,lanes[0]+UP*EYE,top):
            return None
        if previous:
            for a,b in zip(previous,lanes):
                if abs(a.z-b.z) > .17 or any(world.cast(a+UP*h,b-a) for h in (.19,.82,1.67)):
                    return None
        lane = lanes[0]
        if (lane-chest).xy.length < .56:
            return None
        route.append(lane)
        previous = lanes
        if depth>.6:
            eye = lane+UP*EYE
            if _sees(world,eye,head,chest):
                return _result(eye,'open_entry',route)
    return None


def _frame(site, pivot):
    origin = Vector(site['origin'])
    rect = site.get('_bounds')
    if rect is None:
        from wind import bounds
        rect = bounds(site)
    x0,x1,y0,y1 = rect
    c,s = cos(site['yaw']),sin(site['yaw'])
    right,back = Vector((c,s,0)),Vector((-s,c,0))
    x,y = (pivot-origin).dot(right),(pivot-origin).dot(back)
    top = origin.z+site.get('height',3.6)
    return origin,top,right,back,x,y,rect


def certify(world, body, matrix, site, context, water):
    """Return an exterior observer or a verified entry route and observation.

    Use the candidate's final transform and site-local wall bounds from
    wind.bounds. Only the two street-facing/rear walls are probed for a
    walk-in route. An upper-storey interior requires actual exterior visibility.
    """
    pivot = matrix.translation
    head,chest = matrix @ body.head, matrix @ body.chest
    origin,top,right,back,x,y,(x0,x1,y0,y1) = _frame(site,pivot)
    inside = context=='inside'

    def views():
        if not inside:
            for dx,dy in ((0,-3.),(2.3,-2.),(-2.3,-2.),(3.,0),(-3.,0),
                          (0,3.),(2.6,2.),(-2.6,2.)):
                u,v = x+dx,y+dy
                if not (x0-.25<u<x1+.25 and y0-.25<v<y1+.25):
                    yield pivot+dx*right+dy*back
        else:
            walls = ((y-y0,-back,right,x,x0,x1), (y1-y,back,right,x,x0,x1),
                     (x-x0,-right,back,y,y0,y1), (x1-x,right,back,y,y0,y1))
            for d,out,side,a,lo,hi in sorted(walls,key=lambda v:v[0]):
                if not -.2<=d<=14.5:
                    continue
                for shift in (0.,-1.8,1.8,-3.6,3.6):
                    if lo-1.5<a+shift<hi+1.5:
                        yield pivot+(d+2.65)*out+shift*side

    def aerial(eye):
        level = water(eye.x,eye.y)
        return ((level is None or level<eye.z-.3) and
                _sees(world,eye,head,chest) and _open(world,eye,top))

    for q in views():
        if abs(q.z-origin.z)<1.3 or not inside:
            ground = _foot(world,q,water,True)
            if ground is not None:
                eye = ground+UP*EYE
                if (_sees(world,eye,head,chest) and _open(world,eye,top)
                        and _standing(world,ground,right,water,True)):
                    return _result(eye,'outside_ground',[ground])
        for rise in ((1.47,2.7) if inside else (3.2,)):
            eye = q+UP*rise
            if aerial(eye):
                return _result(eye,'outside_air')
    # A missing roof can expose a person even with all façades sealed.
    eye = pivot+right*.62-back*.79 if inside else pivot+UP*4.1+right*.6
    if inside:
        eye.z = max(top+1.4,pivot.z+3.6)
    if aerial(eye):
        return _result(eye,'outside_air')
    if not inside or abs(pivot.z-origin.z)>1.0:
        return None
    for v,out in ((y0,-back),(y1,back)):
        if abs(y-v)>15.:
            continue
        center = (x0+x1)*.5
        tested = set()
        starts = [site.get('_door_x',center),center,x]
        starts.extend(center+j*.36*k for j in range(1,14) for k in (-1,1))
        for u in starts:
            if not x0+.4<u<x1-.4 or round(u,2) in tested:
                continue
            tested.add(round(u,2))
            boundary = pivot+(u-x)*right+(v-y)*back
            answer = _through_door(world,boundary,out,right,top,head,chest,water)
            if answer:
                return answer
    return None


# Probe the clothed surface near a bone, never the empty space around it.
# The maximum anchor distances also reject hits on a different body segment
# lying in front of that bone (for instance a sleeve across the abdomen).
_REACH = dict(head=.18,torso=.26,arm=.125,leg=.16,hand=.096,foot=.125)
_LIMBS = ('left_arm','right_arm','left_leg','right_leg')
_TIPS = ('left_hand','right_hand','left_foot','right_foot')


def _blocked(world, eye, head, chest, rubble):
    """A clipped lateral chest ray alone is insufficient evidence of occlusion."""
    if not .85 < (eye-chest).length < 18.:
        return None
    h = world.cast(eye,head-eye)
    t = world.cast(eye,chest-eye)
    if rubble and not any(hit and hit[2] is not None and (
            hit[2].get('dw_rubble') or hit[2].name.lower().startswith(
                ('collapse /','collapse timber','collapse void'))) for hit in (h,t)):
        return None
    if h and t:
        return 'head_and_chest'
    return 'head' if h else 'chest' if t else None


def _patch(world, tree, matrix, eye, local_eye, part, anchor):
    """Five first hits in a projected cross of width >=5 cm and ~0.016 radians.

    The samples must lie on the same compact piece of the pose. A lone ray
    reaching a finger tip or a slit between fragments cannot qualify.
    """
    radius = _REACH[part.split('_')[-1]]
    ray = anchor-local_eye
    distance = ray.length
    reach = max(.025,.008*distance)
    if distance < .7 or reach >= radius:
        return None
    forward = ray.normalized()
    side = forward.cross(UP if abs(forward.z)<.9 else X).normalized()*reach
    vertical = forward.cross(side)
    points = []
    for direction in (ray,ray+side,ray-side,ray+vertical,ray-vertical):
        hit = tree.ray_cast(local_eye,direction.normalized(),distance+radius)[0]
        if hit is None or (hit-anchor).length > radius:
            return None
        p = matrix @ hit
        if points and (p-points[0]).length > reach*2.4:
            return None
        if world.cast(eye,p-eye):
            return None
        points.append(p)
    return points


def _exposed(world, body, matrix, inverse, eye, blocked, rubble):
    local_eye = inverse @ eye

    def shielded(anchor,part):
        ray = matrix @ anchor-eye
        # Stop just in front of the bone to account for skin and clothing.
        return world.cast(eye,ray.normalized()*max(0.,ray.length-_REACH[part.split('_')[-1]]))

    # Test each forearm and shin separately. A shoe can be hidden by
    # furniture even when the knee is clearly visible above it.
    narrow = not rubble and blocked=='head_and_chest'
    for limb,tip in (*zip(_LIMBS,_TIPS),('head',None),('torso',None)):
        for part in (limb,tip):
            group = body.landmarks.get(part)
            if not group or (narrow and part=='torso'):
                continue
            i = max(0,len(group)-2) if part in _LIMBS else len(group)//2
            if part in ('head','torso') and blocked=='head_and_chest':
                i = len(group)-1
            if shielded(group[i],part):
                continue
            for j in dict.fromkeys((i,i-1,i+1,0)):
                if not 0<=j<len(group):
                    continue
                points = _patch(world,body.tree,matrix,eye,local_eye,part,group[j])
                if points:
                    return dict(visibility='partial',visible_part=part,occluded_part=blocked,
                                visible_anchor=tuple(group[j]),sight_rays=len(points),
                                visible_points=[tuple(p) for p in points])
    return None


def verify_partial(world, tree, matrix, row):
    """Recast a saved patch against a fresh local-space BVH of the posed person."""
    part = row.get('visible_part')
    if (row.get('visibility')!='partial' or part not in (*_LIMBS,*_TIPS,'head','torso')
            or row.get('sight_rays')!=5 or len(row.get('visible_points',()))!=5
            or len(row.get('visible_anchor',()))!=3):
        return False
    eye = Vector(row['observation'])
    blocked = _blocked(world,eye,Vector(row['head']),Vector(row['chest']),
                       row.get('context')=='rubble_void')
    if not blocked or blocked != row.get('occluded_part'):
        return False
    points = _patch(world,tree,matrix,eye,matrix.inverted() @ eye,part,Vector(row['visible_anchor']))
    return points is not None and all((p-Vector(saved)).length<.002
                                      for p,saved in zip(points,row['visible_points']))


def certify_partial(world, body, matrix, site, context, water):
    """Find an outdoor observation with a real obstruction and visible body patch."""
    pivot = matrix.translation
    inverse = matrix.inverted()
    head,chest = matrix @ body.head, matrix @ body.chest
    origin,top,right,back,x,y,(x0,x1,y0,y1) = _frame(site,pivot)
    rubble = context=='rubble_void'

    def overhead():
        for u,v in ((.4,-.55),(-1.5,-.7),(1.5,-.7),(0.,1.8),(0.,-1.9)):
            yield pivot+u*right+v*back+3.85*UP,None

    def candidates():
        # Alternate which direction gets tested first. Otherwise a working
        # overhead view would always conceal potential street observations.
        street_first = rubble and getattr(body,'seed',0)%2
        if rubble and not street_first:
            yield from overhead()
        if context=='inside':
            walls = ((y-y0,-back,right),(y1-y,back,right),
                     (x-x0,-right,back),(x1-x,right,back))
            # Bound the cost of failed searches in sealed rooms.
            offsets = [(d+2.65)*out+shift*side
                       for d,out,side in sorted(walls,key=lambda w:w[0])[:2]
                       if -.2<=d<=13. for shift in (0.,-1.8,1.8)]
        else:
            offsets = [u*right+v*back for u,v in ((0.,-3.),(2.5,-2.),(-2.5,-2.),
                                                   (3.,0.),(-3.,0.),(0.,3.))
                       if not (x0-.25<x+u<x1+.25 and y0-.25<y+v<y1+.25)]
        for offset in offsets:
            q = pivot+offset
            foot = None
            if context!='inside' or abs(q.z-origin.z)<1.3:
                foot = _foot(world,q,water,True)
                if foot is not None:
                    yield foot+UP*EYE,foot
            if foot is None or abs(q.z-foot.z)>.35:
                yield q+1.47*UP,None
            yield q+2.7*UP,None
        if street_first:
            yield from overhead()
        if context=='inside':
            q = pivot+.6*right-.8*back
            q.z = max(top+1.4,pivot.z+3.6)
            yield q,None

    fallback = None
    for eye,foot in candidates():
        level = water(eye.x,eye.y)
        if level is not None and level>=eye.z-.3:
            continue
        blocked = _blocked(world,eye,head,chest,rubble)
        if not blocked or (fallback and blocked!='head_and_chest'):
            continue
        if context=='inside' and blocked=='head_and_chest' and through_glass(world,eye,head,chest):
            if not _open(world,eye,top) or (foot is not None and not _standing(world,foot,right,water,True)):
                continue
            view = (_result(eye,'outside_air') if foot is None
                    else _result(eye,'outside_ground',[foot]))
            return dict(view,visibility='through_glass')
        patch = _exposed(world,body,matrix,inverse,eye,blocked,rubble)
        if not patch or not _open(world,eye,top):
            continue
        if foot is not None and not _standing(world,foot,right,water,True):
            continue
        result = (_result(eye,'outside_air') if foot is None
                  else _result(eye,'outside_ground',[foot]))
        result.update(patch)
        if not rubble or (blocked=='head_and_chest' and patch['visible_part'] in (*_LIMBS,*_TIPS)):
            return result
        if fallback is None or blocked=='head_and_chest':
            fallback = result
    return fallback


def _distance(p,a,b):
    v = b-a
    t = min(1.,max(0.,(p-a).dot(v)/max(1.e-12,v.length_squared)))
    return (p-(a+t*v)).length


def _clear(row, sphere):
    """Keep both the observer and all approach and sight segments clear."""
    center,radius = sphere
    eye = Vector(row['observation'])
    if (eye-center).length < radius+.32:
        return False
    # Reserve the actual exposed limb rays for partial views. A full view's
    # two lateral chest segments lie inside the 8.5 cm chest ray margin.
    targets = row.get('visible_points') or (row['head'],row['chest'])
    for target in targets:
        if _distance(center,eye,Vector(target)) < radius+.085:
            return False
    for point in row['approach']:
        foot = Vector(point)
        if _distance(center,foot,foot+HEIGHT*UP) < radius+HALF+.05:
            return False
    return True


def compatible(row, sphere, reserved):
    """Mutually reserve witnesses and avoid intersections between posed people."""
    if row['approach']:
        pivot = Vector(row['position'])
        if any((Vector(p)-pivot).xy.length < row['radius']+HALF+.02 for p in row['approach']):
            return False
    for other,volume in reserved:
        gap = (sphere[0]-volume[0]).length
        if gap < volume[1]+sphere[1]+.04:
            return False
        # Every accepted observer is within 18 m of its target, and the
        # longest entrance approach is 5.55 m.
        if gap > 25.+sphere[1]+volume[1]:
            continue
        if not _clear(row,volume) or not _clear(other,sphere):
            return False
    return True


def supported_route(world, route, right, water):
    """Recheck every saved foot position after snapping to steps and kerbs.

    A first probe can land below a projecting step. A subsequent standing
    check can see the top from its higher origin and silently move the
    observer. A verified route must use the recorded ground height.
    """
    previous = None
    for xyz in route:
        p = Vector(xyz)
        lanes = _standing(world,p,right,water,first=previous is None)
        if not lanes or (lanes[0]-p).length >= .001:
            return False
        if previous:
            for a,b in zip(previous,lanes):
                if ((b-a).xy.length>.241 or abs(b.z-a.z)>.171
                        or any(world.cast(a+UP*h,b-a) for h in (.19,.82,1.67))):
                    return False
        previous=lanes
    return True

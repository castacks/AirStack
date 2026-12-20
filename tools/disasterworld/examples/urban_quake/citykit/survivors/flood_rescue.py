"""Static hurricane rescues measured against the final water and road triangles."""
from math import hypot
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
from . import contact

UP = contact.UP
ZONES = ('flood_seated','flood_standing','flood_float')
FREEBOARD = .115


class Solids(contact.World):
    """Share the original BVHs. Only support and collision tests omit the fluid."""
    def __init__(self, world):
        self.source = world
        self.tree = world.tree

    def nearby(self, *args, **kwargs):
        return (inst for inst in self.source.nearby(*args,**kwargs)
                if not inst.obj.get('static_flood_water') and not inst.obj.get('survivor_float'))


def water_level(world,x,y):
    """Highest actual static flood triangle at XY, excluding wrack and pools."""
    z = None
    for inst in world.flood:
        if not (inst.lo[0] <= x <= inst.hi[0] and inst.lo[1] <= y <= inst.hi[1]):
            continue
        origin = inst.inverse @ Vector((x,y,inst.hi[2]+.1))
        direction = inst.inverse.to_3x3() @ -UP
        hit = world.tree(inst).ray_cast(origin,direction.normalized())[0]
        if hit is not None:
            level = (inst.matrix @ hit).z
            z = level if z is None else max(z,level)
    return z


def mattress(body):
    if not hasattr(body,'float_size'):
        lo,hi = np.full(2,np.inf),np.full(2,-np.inf)
        for mesh in body.meshes:
            xyz = np.empty((len(mesh.vertices),3),np.float32)
            mesh.vertices.foreach_get('co',xyz.ravel())
            lo = np.minimum(lo,xyz[:,:2].min(0))
            hi = np.maximum(hi,xyz[:,:2].max(0))
        size = hi-lo+.17
        long = int(size[1]>size[0])
        size[long] = max(1.93,size[long])
        size[1-long] = max(.94,size[1-long])
        body.float_size = list(map(float,(*size,*((hi+lo)/2))))
    return body.float_size


def clearance(world,stage,matrix,size):
    """Verify continuous water under a clear deck, with room for its draft."""
    w,d,cx,cy = size
    solid = Solids(world)
    bed = []
    for a in (-.5,0.,.5):
        for b in (-.5,-.25,0.,.25,.5):
            p = matrix @ Vector((cx+a*w,cy+b*d,-FREEBOARD))
            z = water_level(world,p.x,p.y)
            if z is None or abs(stage-z)>.025:
                return None
            hit = solid.cast(p+.31*UP,-UP*12)
            if not contact.eligible(hit,False) or z-hit[0].z<.25:
                return None
            bed.append(z-hit[0].z)
    bounds = Vector((cx,cy,-.08)),hypot(w,d)/2+.12
    # Look for thin posts, parked vehicles and real storm litter between probes.
    # contact.obstacles discards polygons below the supplied local origin.
    box = matrix @ Matrix.Translation((cx,cy,-.19))
    corners = [(i*w*.5,j*d*.5,k) for i in (-1,1) for j in (-1,1) for k in (0.,.24)]
    shell = BVHTree.FromPolygons(corners,[(0,1,3,2),(4,6,7,5),(0,4,5,1),
                                          (2,3,7,6),(0,2,6,4),(1,5,7,3)])
    for other in solid.obstacles(box,(Vector((0.,0.,.12)),bounds[1])):
        if other.overlap(shell) or other.find_nearest(Vector((0.,0.,.12)),.12)[0] is not None:
            return None
    return min(bed)


def sphere(matrix, bounds, row):
    """Also reserve the space of the entire flotation device in a draw."""
    center, radius = bounds
    if row['zone']=='flood_float':
        w,d,x,y = row['float_size']
        radius = max(radius, (center-Vector((x,y,-.09))).length + hypot(w,d)/2+.03)
    return matrix @ center,radius


def fit(world, body, point, yaw, q):
    zone = q['zone']
    p = Vector(point)
    stage = water_level(world,p.x,p.y)
    if stage is None:
        return None,'no_water_mesh'
    solid = Solids(world)
    if zone=='flood_float':
        xf = Matrix.Rotation(yaw,4,'Z')
        xf.translation = (p.x,p.y,stage+FREEBOARD)
        size = mattress(body)
        minimum = clearance(world,stage,xf,size)
        if minimum is None:
            return None,'float_clearance'
        q.update(float_size=size, minimum_depth_m=minimum)
        hit = solid.cast(Vector((p.x,p.y,stage)),-UP*12)
        if not contact.eligible(hit,False) or stage-hit[0].z<.4:
            return None,'float_depth'
        depth = stage-hit[0].z
        if any(tree.overlap(body.tree) for tree in solid.obstacles(xf,body.bounds)):
            return None,'collision'
        result = xf,'air_mattress',0.
    else:
        result,reason = contact.fit(solid,body,p,yaw,False,lambda x,y:None)
        if not result:
            return None,reason
        xf = result[0]
        hit = solid.cast(xf.translation+.09*UP,-.19*UP)
        if not contact.eligible(hit,False):
            return None,'flood_floor'
        depth = stage-hit[0].z
        # A low seated pose can lose the chest sightline long before a standing one.
        if depth < .075 or (zone=='flood_standing' and depth < .18):
            return None,'too_shallow'
        for sample in body.contact:
            base = xf @ Vector((sample.x,sample.y,0))
            z = water_level(world,base.x,base.y)
            if z is None or z-base.z<.04 or abs(z-stage)>.025:
                return None,'disconnected_water'
    for part,gap in [(body.head,.14),(body.chest,.035)]:
        landmark = xf @ part
        z = water_level(world,landmark.x,landmark.y)
        if z is None or abs(z-stage)>.025 or landmark.z-z<gap:
            return None,'submerged_torso'
    q.update(water_surface_m=stage,water_depth_m=depth)
    return result,'ok'

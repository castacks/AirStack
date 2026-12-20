"""Pose-specific queries against the final Blender meshes, including nested instances."""
from collections import defaultdict, OrderedDict
from math import floor

from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

UP = Vector((0, 0, 1))
STEP = 6.


class Instance:
    __slots__ = ('obj', 'mesh', 'matrix', 'inverse', 'lo', 'hi', 'scale')

    def __init__(self, item):
        # The depsgraph iterator invalidates item after advancing. Retain data
        # and transforms only until the next scene update.
        self.obj = item.object.original
        self.mesh = item.object.data
        self.matrix = item.matrix_world.copy()
        self.inverse = self.matrix.inverted_safe()
        self.scale = max(row.xyz.length for row in self.inverse.row[:3])
        corners = [self.matrix @ Vector(p) for p in item.object.bound_box]
        self.lo = tuple(map(min, zip(*corners)))
        self.hi = tuple(map(max, zip(*corners)))

    def touches(self, p, r):
        lo,hi = self.lo,self.hi
        return (lo[0]-r<=p.x<=hi[0]+r and lo[1]-r<=p.y<=hi[1]+r and lo[2]-r<=p.z<=hi[2]+r)


class World:
    """Index just the instance boxes, building shared mesh trees on demand."""

    def __init__(self, graph):
        self.grid = defaultdict(list)
        self.large = []
        self.flood = []
        self.cache = OrderedDict()
        self.cached_faces = 0
        self.graph = graph
        for item in graph.object_instances:
            obj = item.object
            if (obj.type != 'MESH' or obj.hide_render or obj.get('volume_envelope')
                    or not obj.data.polygons):
                continue
            inst = Instance(item)
            if obj.get('static_flood_water'):
                self.flood.append(inst)
            xs,ys = (range(floor(a/STEP), floor(b/STEP)+1) for a,b in zip(inst.lo[:2],inst.hi[:2]))
            if len(xs)*len(ys)>400:
                self.large.append(inst)
                continue
            for i in xs:
                for j in ys:
                    self.grid[i,j].append(inst)

    def tree(self, inst):
        key = inst.mesh.as_pointer()
        if key in self.cache:
            self.cache.move_to_end(key)
        else:
            size = len(inst.mesh.polygons)
            while self.cache and (self.cached_faces + size > 3_000_000 or len(self.cache) >= 2048):
                _, (_, old) = self.cache.popitem(last=False)
                self.cached_faces -= old
            tree = BVHTree.FromObject(inst.obj, self.graph, deform=True)
            self.cache[key] = tree, size
            self.cached_faces += size
        return self.cache[key][0]

    def nearby(self, point, radius, segment=None):
        # A tall vertical ray visits a single XY grid column even on a tower.
        if segment is None:
            low = point.x-radius,point.y-radius
            high = point.x+radius,point.y+radius
        else:
            a,b = segment
            low = min(a.x,b.x)-.001,min(a.y,b.y)-.001
            high = max(a.x,b.x)+.001,max(a.y,b.y)+.001
        for obj in self.large:
            if obj.touches(point,radius):
                yield obj
        seen = set()
        for i in range(floor(low[0]/STEP),floor(high[0]/STEP)+1):
            for j in range(floor(low[1]/STEP),floor(high[1]/STEP)+1):
                for inst in self.grid[i,j]:
                    if inst not in seen and inst.touches(point,radius):
                        seen.add(inst)
                        yield inst

    def cast(self, start, delta, *, detail=False):
        """Nearest surface in world metres. Detail appends instance and face."""
        end = start+delta
        best = None
        for inst in self.nearby(start+.5*delta,delta.length*.5+.001,(start,end)):
            if any(max(a,b)<l-.001 or min(a,b)>h+.001
                   for a,b,l,h in zip(start,end,inst.lo,inst.hi)):
                continue
            origin = inst.inverse @ start
            ray = inst.inverse.to_3x3() @ delta
            p, n, face, _ = self.tree(inst).ray_cast(origin,ray.normalized(),ray.length)
            if p is None:
                continue
            p = inst.matrix @ p
            if best is not None and (start-p).length_squared >= (start-end).length_squared:
                continue
            end = p
            mesh = inst.mesh
            mat = mesh.materials[mesh.polygons[face].material_index] if mesh.materials else None
            best = p, (inst.inverse.to_3x3().transposed() @ n).normalized(), mat
            if detail:
                best += inst,face
        return best

    def obstacles(self, transform, bounds, *, ignore_face=None):
        """Bring nearby scene triangles into the pose frame. No whole-map copies."""
        local = transform.inverted()
        middle,radius = bounds
        center = transform @ middle
        for inst in self.nearby(center,radius):
            hits = self.tree(inst).find_nearest_range(inst.inverse @ center, inst.scale*radius)
            if not hits:
                continue
            data = inst.mesh
            m = local @ inst.matrix
            vertices, faces = [], []
            for _,_,i,_ in hits:
                if ignore_face and ignore_face(inst,i):
                    continue
                poly = [m @ data.vertices[k].co for k in data.polygons[i].vertices]
                if max(v.z for v in poly) < -.003:
                    continue
                faces.append(tuple(range(len(vertices),len(vertices)+len(poly))))
                vertices.extend(poly)
            if faces:
                yield BVHTree.FromPolygons(vertices,faces)


def support_name(mat):
    # Fire appearance variants keep the same underlying slab and topology.
    name = mat.name.split('.')[0].lower()
    return name.removeprefix('soot ').removeprefix('char ')


def eligible(hit, inside):
    if hit is None:
        return False
    p,normal,mat = hit[:3]
    if normal.z < .987 or not mat or mat.get('dw_furniture'):
        return False
    name = support_name(mat)
    if inside:
        return name in ('stone floor', 'plank floor')
    return mat.get('dw_ground') in ('asphalt','paving','lawn') or name in (
        'turf','common grass','park paving','service','tarmac','park gravel','bark mulch')


def fit(world, body, point, yaw, inside, water, *, under_cover=False, support_test=None):
    """Fit the whole footprint to the surface normal, then test every contact patch."""
    p = Vector(point)
    # A void has an overhead slab. Start the floor query just above the
    # measured floor instead of accidentally snapping to the roof of the void.
    hit = world.cast(p+UP*.105,-UP*.22) if under_cover else world.cast(p+UP*.69,-UP*1.67)
    valid = support_test or (lambda hit: eligible(hit,inside))
    if not valid(hit):
        return None,'surface'
    center,n,mat = hit
    if abs(p.z-center.z) > (.033 if inside else .86):
        return None,'floor'
    turn = UP.rotation_difference(n).to_matrix() @ Matrix.Rotation(yaw,3,'Z')
    # Keep the floor contact skin a few mm above co-planar triangles. Permit
    # small changes of grade but reject straddling steps, voids or kerbs.
    lifts = []
    for sample in body.contact:
        q = center+turn @ Vector((sample.x,sample.y,0))
        foot = world.cast(q+.085*UP,-.19*UP)
        if not valid(foot):
            return None,'support'
        ground = foot[0]
        level = water(q.x,q.y)
        if level is not None and level > ground.z+.002:
            return None,'water'
        lifts.append(ground.z-q.z)
    if not lifts or max(lifts)-min(lifts)>.022 or abs(max(lifts))>.027:
        return None,'grade'
    matrix = turn.to_4x4()
    matrix.translation = center+UP*(max(lifts)+.003)
    # Shorten wasted work in crowded rooms. Any solid crossing the main
    # torso is disallowed, even if it encloses the skin completely.
    chest = matrix @ body.chest
    if world.cast(chest, -UP*max(.01,chest.z-matrix.translation.z-.038)):
        return None,'obstruction'
    for tree in world.obstacles(matrix,body.bounds):
        if tree.overlap(body.tree):
            return None,'collision'
    return (matrix,mat.name.split('.')[0],max(lifts)-min(lifts)),'ok'

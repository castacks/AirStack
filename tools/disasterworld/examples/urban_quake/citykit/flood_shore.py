"""Fit overbank water to the same triangles as the finished terrain.

The drainage solver supplies the connected reaches and their water levels.
A hydrograph cell is not a visible boundary. Sample the water plane on the
ground lattice and intersect each bank triangle with the terrain underneath.
"""
from collections import defaultdict
from math import ceil, floor, sqrt


# terrain.Surface and terrain_blender.ground both triangulate SW to NE.
NEIGHBORS = ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,-1))
BURIAL = .003


def _owners(water, surface):
    """Nearest solved footprint within a narrow band, in world metres.

    Assign each vertex once, including where different basins approach.
    A nearby higher stage cannot overwrite another pool's solved nodes.
    """
    owners = {}
    step = water['step_m']
    margin = 2*step
    X,Y = surface.w/2, surface.d/2
    dx,dy = surface.dx, surface.dy
    stages = set(water.get('backwater_stages',()))
    for patch in water['surfaces']:
        if not patch.get('overbank',patch['z'] in stages):
            continue
        z = patch['z']
        for (x,y),_,(u,v),_ in patch['polygons']:
            west = max(0, ceil((X+x-margin)/dx))
            east = min(surface.nx, floor((X+u+margin)/dx))
            south = max(0, ceil((Y+y-margin)/dy))
            north = min(surface.ny, floor((Y+v+margin)/dy))
            for j in range(south,north+1):
                py = j*dy-Y
                b = max(0.,y-py,py-v)**2
                for i in range(west,east+1):
                    px = i*dx-X
                    dist2 = max(0.,x-px,px-u)**2+b
                    if dist2>margin**2:
                        continue
                    old = owners.get((i,j))
                    if old is None or (dist2,z)<old:
                        owners[i,j] = dist2,z
    return owners


def _surface(plan, terrain):
    """Use the buried soil under a suburban lot or the urban road bed."""
    if plan['locality']=='urban':
        return terrain.h, 0. if min(terrain.w,terrain.d)<80 else .15
    return terrain.ground.h, 0.


def sheets(plan, terrain):
    """Yield indexed, upward-facing triangle meshes. Flat plans use analytic tiles."""
    water = plan['stormwater']
    gx,gy = water.get('gradient',(0.,0.))
    dx,dy = terrain.dx,terrain.dy
    X,Y = terrain.w/2,terrain.d/2
    heights,offset = _surface(plan,terrain)
    owners = _owners(water,terrain)
    levels = defaultdict(list)
    for p,(dist2,z) in owners.items():
        if dist2==0:
            levels[z].append(p)
    step = water['step_m']
    def point(p, z=None):
        i,j = p
        x,y = i*dx-X,j*dy-Y
        bed = float(heights[j,i])-offset
        if z is None:
            # An unsolved neighbour may be well above the water plane. It
            # must never pull the last triangle uphill along a grass bank.
            # Share this sample between every incident triangle.
            stage = min(owners[i+a,j+b][1] for a,b in NEIGHBORS
                        if (i+a,j+b) in samples and samples[i+a,j+b][3]>0)
            height = stage+x*gx+y*gy
            if height>=bed-BURIAL:
                return x,y,bed-BURIAL,-BURIAL
            return x,y,height,height-bed
        stage = z+x*gx+y*gy
        distance = sqrt(owners[p][0])
        if distance>step and stage>bed:
            # At a blocked spillway the coarse solver can stop while the
            # underlay is still low (notably below walls and raised walks).
            # Taper only the outer, unsolved collar down into that bed.
            t = min(1.,(distance-step)/step)
            stage -= (stage-bed+2*BURIAL)*t*t*(3-2*t)
        return x,y,stage,stage-bed

    # Extend only along connected, wet terrain edges. Never seed a pool
    # on the far side of a dry ridge merely because it lies in the band.
    samples = {}
    reaches = defaultdict(set)
    for z,roots in levels.items():
        stack = roots.copy()
        while stack:
            p = stack.pop()
            if p in samples or p not in owners or owners[p][1]!=z:
                continue
            samples[p] = point(p,z)
            if samples[p][3]<=0:
                continue
            reaches[z].add(p)
            i,j = p
            for a,b in NEIGHBORS:
                q = i+a,j+b
                if 0<=q[0]<=terrain.nx and 0<=q[1]<=terrain.ny and q not in samples:
                    stack.append(q)

    # Two peak stages can meet along a spillway. Use both measured heights
    # and assign a mixed triangle to the lower stage exactly once.
    for z,active in sorted(reaches.items()):
        cells = {(i+a,j+b) for i,j in active for a,b in ((0,0),(-1,0),(-1,-1),(0,-1))
                 if 0<=i+a<terrain.nx and 0<=j+b<terrain.ny}
        vertices,faces,indices = [],[],{}
        def index(p,q=None):
            key = (p,p) if q is None else (min(p,q),max(p,q))
            if key not in indices:
                a = samples[p]
                if q is None:
                    xyz = a[:3]
                else:
                    b = samples[q]
                    # Stop 3 mm below the supporting triangle to hide roundoff.
                    t = (a[3]+BURIAL)/(a[3]-b[3])
                    xyz = tuple(a[k]+t*(b[k]-a[k]) for k in range(3))
                indices[key] = len(vertices)
                vertices.append(xyz)
            return indices[key]
        for i,j in sorted(cells):
            sw,se,ne,nw = (i,j),(i+1,j),(i+1,j+1),(i,j+1)
            for tri in ((sw,se,ne),(sw,ne,nw)):
                if not any(p in active for p in tri):
                    continue
                for p in tri:
                    if p not in samples:
                        samples[p] = point(p)
                if any(samples[p][3]>0 and owners[p][1]<z for p in tri):
                    continue
                face = []
                for p,q in zip(tri,tri[1:]+tri[:1]):
                    if samples[p][3]>=-BURIAL:
                        face.append(index(p))
                    if (samples[p][3]+BURIAL)*(samples[q][3]+BURIAL)<0:
                        face.append(index(p,q))
                for k in range(1,len(face)-1):
                    faces.append((face[0],face[k],face[k+1]))
        if faces:
            yield vertices,faces

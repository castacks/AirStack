"""Flood measurements relative to the main occupied floor, in metres.

The road, the parcel elevation, the garage and the first finished floor
can all have different heights. Keep this part importable without Blender.
"""
from suburb_homes import ENVELOPE, SILL


def floor_offset(b):
    """Local Z of the finished ground floor in the fixed building library."""
    if 'lot' not in b:
        return .003  # fronts.slab, top of a 260 mm plate at -127 mm
    if b['kind'] in ENVELOPE:
        return SILL  # the garage is lower than the occupied rooms
    if b['kind'] in ('terrace','apartments'):
        return .443  # suburb_multi.FLOOR plus the plank finish
    return .114  # suburb_commerce.PAVING


def floor_depth(b):
    """Support new plans and older ones that only recorded the pad depth."""
    h=b['hazard']
    if 'floor_depth_m' in h:
        return h['floor_depth_m']
    return round(max(0.,h.get('frontage_depth_m',0.)-floor_offset(b)),5)


def _walls(obj,transform,floor,ceiling,*,detailed=False):
    """Yield only vertical rectangular stock physically crossing the water.

    The packs batch unrelated faces together. Using the original boundaries
    avoids drawing sediment on empty doorways, missing walls or glazing.
    """
    import numpy as np
    if obj.type!='MESH' or obj.get('transparency'):return
    mesh=obj.data
    if not mesh.polygons:return
    matrix=np.asarray(transform)
    points=np.empty((len(mesh.vertices),3),np.float32)
    mesh.vertices.foreach_get('co',points.ravel())
    points=points@matrix[:3,:3].T+matrix[:3,3]
    if points[:,2].min()>ceiling or points[:,2].max()<floor:return
    starts=np.empty(len(mesh.polygons),np.int32)
    mesh.polygons.foreach_get('loop_start',starts)
    indices=np.empty(len(mesh.loops),np.int32)
    mesh.loops.foreach_get('vertex_index',indices)
    first=starts[np.diff(starts,append=len(indices))==4]
    q=points[indices[first[:,None]+np.arange(4)]]
    height=q[:,:,2]
    lo,hi=height.min(axis=1),height.max(axis=1)
    spans=np.ptp(q[:,:,:2],axis=1)
    live=(lo<=ceiling)&(hi>floor+.008)&(hi-lo>.16)&(spans.max(axis=1)>.29)
    if detailed:
        # Include the slightly sloped faces of the timber clapboards.
        ids=np.flatnonzero(np.diff(starts,append=len(indices))==4)[live]
        for corners,index in zip(q[live],ids):
            a,b,c,d=corners
            if abs(a[2]-b[2])>.0002:a,b,c,d=b,c,d,a
            if abs(a[2]-b[2])>.0002 or abs(c[2]-d[2])>.0002:continue
            if a[2]>d[2]:a,b,c,d=c,d,a,b
            dz=d[2]-a[2]
            dx,dy=d[0]-a[0],d[1]-a[1]
            if dz<=0 or max(abs(dx),abs(dy))>.02 or max(abs(c[0]-b[0]-dx),abs(c[1]-b[1]-dy))>.0002:continue
            m=mesh.materials[mesh.polygons[index].material_index] if mesh.materials else None
            name=m.name.lower() if m else ''
            if name.startswith(('glass','glazing','frosted','water','storm pool')):continue
            porous=.19 if name.startswith(('steel','panel','zinc','brass')) else 1.
            yield a,b,d[2],dx/dz,dy/dz,porous
        return
    for corners in q[live]:
        # Reject skewed or torn stock rather than spanning a missing panel.
        a,b,c,d=corners
        if abs(a[2]-b[2])>.0002:a,b,c,d=b,c,d,a
        if (abs(a[2]-b[2])>.0002 or abs(c[2]-d[2])>.0002 or
            max(abs(a[0]-d[0]),abs(a[1]-d[1]),abs(b[0]-c[0]),abs(b[1]-c[1]))>.0002):continue
        if a[2]>d[2]:a,b,c,d=c,d,a,b
        yield a,b,d[2]


def _marks(part,b,stage,seed):
    """Deposit short, irregular runs of sediment where the sheet meets walls.

    A millimetre offset avoids coincident faces. Both ends of each segment
    must touch this water body. Keep the wet edge within the supporting
    face, tapering the strand line at gaps in the deposited silt.
    """
    import bpy
    import geo
    from math import cos,sin,hypot,ceil
    from random import Random
    from wind import bounds
    x,y,z=b['origin']
    c,s=cos(b['yaw']),sin(b['yaw'])
    left,right,front,rear=bounds(b)
    floor=floor_offset(b)
    # Coarse mesh rejection only. The parcel's peak depth is never used
    # to draw a line across the entirety of the building.
    ceiling=b['hazard']['frontage_depth_m']+.25
    def water(px,py):
        h=stage(x+c*px-s*py,y+s*px+c*py)
        if h is not None and h-z>floor:return h-z
    rng=Random(f"sediment/{seed}/{b['id']}")
    verts,faces,slots=[],[],[]
    for owner in part.objects:
        if owner.instance_collection:
            # Building modules are one level deep. Avoid yard equipment,
            # trees and vehicles, which have separate responses.
            if 'lot' in b and not owner.name.startswith(("Shared ('_room',","Shared ('tenant',")):continue
            if owner.location.z>ceiling:continue
            meshes=((ob,owner.matrix_basis@ob.matrix_basis) for ob in owner.instance_collection.objects)
        else:meshes=((owner,owner.matrix_basis),)
        for ob,xf in meshes:
            for a,d,top in _walls(ob,xf,floor,ceiling):
                u,v=d[0]-a[0],d[1]-a[1]
                length=hypot(u,v)
                nx,ny=v/length,-u/length
                count=ceil(length/.24)
                last=None
                thickness=rng.uniform(.012,.036)
                colour=rng.randrange(3)
                for i in range(count+1):
                    px=a[0]+u*i/count+nx*.001
                    py=a[1]+v*i/count+ny*.001
                    if not (left-.18<=px<=right+.18 and front-.20<=py<=rear+.18):
                        last=None
                        continue
                    level=water(px,py)
                    if level is None or not a[2]<=level<top-.008:
                        last=None
                        continue
                    start=(px,py,max(a[2],level-.018))
                    # Thin out at breaks rather than ending every patch
                    # with a hard vertical edge above the water.
                    gap=last is None or i==count or rng.random()<.15
                    rise=.001 if gap else thickness*rng.uniform(.22,1.22)
                    end=(px,py,min(top,level+rise))
                    if last and (not gap or last[1][2]>last[2]+.001):
                        # Follow a gentle water slope, but never connect
                        # independent pools across a dry gap or vertical step.
                        previous,lip,h=last
                        mid=water((previous[0]+px)/2,(previous[1]+py)/2)
                        if mid is not None and abs(mid-(h+level)/2)<.003:
                            k=len(verts)
                            verts.extend((previous,start,end,lip))
                            faces.append((k,k+1,k+2,k+3))
                            slots.append(colour)
                    last=start,end,level
    if not faces:return 0
    mesh=bpy.data.meshes.new('Flood sediment')
    mesh.from_pydata(verts,[],faces)
    for i,tint in enumerate(('#594934','#716147','#3f3929')):
        mat=geo.material(f'Flood sediment {i}',tint,.66,noise=.84,scale=32)
        mesh.materials.append(geo.getmat(mat))
    mesh.polygons.foreach_set('material_index',slots)
    mesh.update()
    part.objects.link(bpy.data.objects.new(mesh.name,mesh))
    return len(faces)


class _Water:
    """Read the *drawn* overbank triangles, including fitted shoreline tapers."""
    def __init__(self,scene):
        import bpy
        import numpy as np
        self.meshes=[]
        self.peaks={}
        scene.view_layers[0].update()
        graph=bpy.context.evaluated_depsgraph_get()
        for obj in scene.objects:
            if not obj.get('static_flood_water') or obj.type!='MESH':continue
            water=obj.evaluated_get(graph)
            mesh=water.data
            wet={i for i,m in enumerate(mesh.materials)
                 if m and m.name.startswith('suspended silt')}
            if not wet or not mesh.polygons:continue
            # A loose spatial index conservatively rejects dry buildings.
            # Use face bounds, since a flat plan can contain long water tiles.
            xyz=np.empty((len(mesh.vertices),3),np.float32)
            mesh.vertices.foreach_get('co',xyz.ravel())
            xf=np.asarray(water.matrix_world)
            xyz=xyz@xf[:3,:3].T+xf[:3,3]
            materials=np.empty(len(mesh.polygons),np.int32)
            mesh.polygons.foreach_get('material_index',materials)
            mesh.calc_loop_triangles()
            tri=np.empty((len(mesh.loop_triangles),3),np.int32)
            parents=np.empty(len(tri),np.int32)
            mesh.loop_triangles.foreach_get('vertices',tri.ravel())
            mesh.loop_triangles.foreach_get('polygon_index',parents)
            tri=tri[np.isin(materials[parents],list(wet))]
            if not len(tri):continue
            # The static batch can contain shallow road puddles as well.
            # Use only the overbank faces for both rejection and ray casts.
            from mathutils.bvhtree import BVHTree
            self.meshes.append(BVHTree.FromPolygons(xyz.tolist(),tri.tolist(),all_triangles=True))
            # Bound temporary indexing memory at kilometre scale.
            for offset in range(0,len(tri),16384):
                vertices=xyz[tri[offset:offset+16384]]
                starts=np.floor(vertices[:,:,:2].min(axis=1)/8).astype(int)
                stops=np.floor(vertices[:,:,:2].max(axis=1)/8).astype(int)
                tops=vertices[:,:,2].max(axis=1)
                for (i,j),(a,b),h in zip(starts.tolist(),stops.tolist(),tops.tolist()):
                    for u in range(i,a+1):
                        for v in range(j,b+1):
                            self.peaks[u,v]=max(h,self.peaks.get((u,v),h))

    def __call__(self,x,y):
        from math import floor
        top=self.peaks.get((floor(x/8),floor(y/8)))
        if top is None:return
        return max((p.z for tree in self.meshes
                    if (p:=tree.ray_cast((x,y,top+1.),(0.,0.,-1.))[0]) is not None),
                   default=None)

    def ceiling(self,b):
        from math import hypot,floor
        from wind import bounds
        x,y,z=b['origin']
        a,c,d,e=bounds(b)
        r=hypot(max(abs(a),abs(c)),max(abs(d),abs(e)))+1.
        return max((self.peaks.get((i,j),z)-z
                    for i in range(floor((x-r)/8),floor((x+r)/8)+1)
                    for j in range(floor((y-r)/8),floor((y+r)/8)+1)),default=0.)


def _contact_marks(part,b,stage,seed):
    """Add a graded damp edge and silt line at actual wall contacts.

    Length measures the waterline on wetted faces, including opposing
    sides, interior partitions and fixtures. Count the two bands once.
    """
    from math import sin,cos,ceil,hypot,sqrt
    from random import Random
    import geo,bpy
    from wind import bounds
    from suburb_homes import plan as house
    x,y,z=b['origin']
    c,s=cos(b['yaw']),sin(b['yaw'])
    left,right,front,rear=bounds(b)
    ceiling=stage.ceiling(b)
    occupied=floor_offset(b)
    low=occupied
    garage=None
    if 'lot' in b and b['kind'] in ENVELOPE:
        _,_,_,wing,_,_,drive,_=house(b['kind'],b['lot']['seed'])
        if wing:
            garage=drive,wing*.5
            low=.107
    if ceiling<=low:return None
    verts,faces,slots=[],[],[]
    seen=set()
    length=deepest=0.
    def contact(u,v):
        if not (left-.18<=u<=right+.18 and front-.84<=v<=rear+.18):return
        h=stage(x+c*u-s*v,y+s*u+c*v)
        if h is None:return
        level=h-z
        support=low if garage and abs(u-garage[0])<=garage[1]+.04 and v<front+8.5 else occupied
        if level>support:return level,level-support
    for owner in part.objects:
        if owner.instance_collection:
            if 'lot' in b and not owner.name.startswith(("Shared ('_room',","Shared ('tenant',")):continue
            if owner.location.z>ceiling:continue
            meshes=((ob,owner.matrix_basis@ob.matrix_basis) for ob in owner.instance_collection.objects)
        else:meshes=((owner,owner.matrix_basis),)
        for ob,xf in meshes:
            for a,d,top,dx,dy,porous in _walls(ob,xf,low,ceiling,detailed=True):
                # Coincident stock in different modules should not create
                # overlapping deposits. Preserve opposite-facing surfaces.
                key=tuple(round(float(v),4) for v in (*a,*d[:2],top,dx,dy))
                if key in seen:continue
                seen.add(key)
                u,v=d[0]-a[0],d[1]-a[1]
                span=hypot(u,v)
                nx,ny=v/span,-u/span
                # Keep the pattern stable when a separate face changes.
                rng=Random(f"tide/{seed}/{b['id']}/{a[0]:.3f}/{a[1]:.3f}/{a[2]:.3f}/{u:.3f}/{v:.3f}")
                count=ceil(span/.21)
                prev=None
                damp=rng.uniform(.83,1.15)
                for i in range(count+1):
                    px=a[0]+u*i/count+nx*.0014
                    py=a[1]+v*i/count+ny*.0014
                    hit=contact(px,py)
                    if not hit or not a[2]<=hit[0]<top-.001:
                        prev=None
                        continue
                    level,depth=hit
                    # Sloping lap siding kicks out 16 mm. Follow its actual
                    # tilted face and recheck contact at the shifted point.
                    if dx or dy:
                        hit=contact(px+dx*(level-a[2]),py+dy*(level-a[2]))
                        if not hit or not a[2]<=hit[0]<top-.001:
                            prev=None
                            continue
                        level,depth=hit
                    demand=min(1.,sqrt(depth/1.6))
                    tide=(.004+.047*demand)*rng.uniform(.32,1.2)
                    wick=tide+damp*(.009+.13*demand)*porous*rng.uniform(.64,1.19)
                    def point(h):
                        return px+dx*(h-a[2]),py+dy*(h-a[2]),h
                    row=[point(max(a[2],level-.023)),point(min(top,level+tide)),
                         point(min(top,level+wick))]
                    if prev:
                        prior,h=prev
                        first,last=prior[0],row[0]
                        mid=contact((first[0]+last[0])*.5,(first[1]+last[1])*.5)
                        if mid and abs(mid[0]-(h+level)*.5)<.003:
                            length+=span/count
                            deepest=max(deepest,depth)
                            for band in (0,1):
                                if band and min(prior[2][2]-prior[1][2],row[2][2]-row[1][2])<.0002:continue
                                j=len(verts)
                                verts.extend((prior[band],row[band],row[band+1],prior[band+1]))
                                faces.append((j,j+1,j+2,j+3))
                                slots.append(2+int(demand>.64) if band else int(rng.random()<.29+.33*demand))
                    prev=row,level
    if not faces:return None
    mesh=bpy.data.meshes.new('Flood contact')
    mesh.from_pydata(verts,[],faces)
    for i,tint in enumerate(('#685644','#494238','#837c6e','#655d51')):
        mat=geo.material(f'Flood contact {i}',tint,.64 if i<2 else .39,noise=.72,scale=24)
        mesh.materials.append(geo.getmat(mat))
    mesh.polygons.foreach_set('material_index',slots)
    mesh.update()
    return bpy.data.objects.new(mesh.name,mesh),length,deepest


def _fitted(plan,scene):
    water=_Water(scene)
    sites={b['id']:b for b in plan['buildings']}
    n=0
    total=0.
    for owner in list(scene.objects):
        if not owner.get('asset_key') or owner.get('id') not in sites:continue
        b=sites[owner['id']]
        result=_contact_marks(owner.instance_collection,b,water,plan['seed'])
        if not result:continue
        obj,span,depth=result
        # An occupied floor may be dry while its lower garage is flooded.
        # Copy on write, even if the catalogue variant was originally shared.
        collection=owner.instance_collection
        if collection.users>1:
            collection=collection.copy()
            owner.instance_collection=collection
        collection.objects.link(obj)
        owner['flood_marks']=len(obj.data.polygons)
        owner['flood_wet_wall_m']=span
        owner['flood_contact_depth_m']=depth
        total+=span
        n+=1
    scene['flood_contact_sites']=n
    scene['flood_wet_wall_m']=total
    print(f'HURRICANE flood contact: {n} sites, {total:.1f} m of wetted faces',flush=True)


def apply(plan,scene):
    """Attach deposits after grading and wind damage have been applied."""
    if plan.get('wind_region_model')==1:
        return _fitted(plan,scene)
    from stormwater import stage_lookup
    stage=stage_lookup(plan,only_backwater=True)
    by_id={b['id']:b for b in plan['buildings']}
    for owner in scene.objects:
        if not owner.get('inundated'):continue
        b=by_id[owner['id']]
        # wind_assets.variant creates a private collection for each wet
        # site, including wind-sheltered ones. Never mutate library meshes.
        owner['flood_marks']=_marks(owner.instance_collection,b,stage,plan['seed'])

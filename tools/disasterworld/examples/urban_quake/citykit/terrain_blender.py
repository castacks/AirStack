"""Fit the generated public realm to the terrain without tilting buildings."""
from math import atan, cos, sin
import bpy
import numpy as np
from mathutils import Vector
import geo


def _retaining(x,y,top,bottom,block,cap):
    """Only retain the residual rise that cannot be graded into the bank."""
    from math import ceil,hypot
    length=hypot(x[-1]-x[0],y[-1]-y[0])
    nx,ny=(y[-1]-y[0])/length,(x[0]-x[-1])/length
    # Keep each run continuous through small changes in the soil height.
    cut=top-bottom
    hard=np.maximum.reduce([cut[1:],cut[:-1]])>.34
    for k,retain in enumerate(hard):
        # The core also closes narrow gaps between individual blocks.
        a,b=k,k+1
        if max(cut[a],cut[b])<.09:continue
        geo.poly([(x[i],y[i],z[i]) for i,z in
                  ((a,bottom),(b,bottom),(b,top),(a,top))],[(0,1,2,3)],
                 'park loam' if retain else 'common grass')
        if not retain:continue
        # A small overhanging coping gives a separate shadow line. Keep
        # it just outside the lawn and clear of fence posts and planting.
        def point(i,h,dist):
            return (x[i]+dist*nx,y[i]+dist*ny,h)
        # Step the coping down the grade in short level courses. Limit
        # visible risers where a steep bank joins the public walk.
        ledge=max(top[a],top[b])
        crown=[point(i,ledge-dz,dist) for i in (a,b) for dz,dist in
               ((.102,-.065),(.102,.045),(-.025,.045),(-.025,-.065))]
        geo.poly(crown,[(0,1,2,3),(4,7,6,5),(1,5,6,2),(2,6,7,3),(3,7,4,0),(0,4,5,1)],cap)
        # Face joints are actual gaps, visible also in static USD.
        courses=ceil((ledge-min(bottom[a],bottom[b]))/.21)
        for row in range(courses):
            z=ledge-.11-row*.21
            start=.008 if row%2==0 else -.492
            for lo in ((start,) if row%2==0 else (start,start+1)):
                face=[]
                for t,h in ((max(0,lo),.203),(min(1,lo+.984),.203),
                            (min(1,lo+.984),0),(max(0,lo),0)):
                    face.append((x[a]+(x[b]-x[a])*t+.02*nx,
                                 y[a]+(y[b]-y[a])*t+.02*ny,
                                 z-h))
                geo.poly(face,[(0,1,2,3)],block[(k*17+row*13+k*row)%len(block)])


def _open_yard(old,x,y):
    """Open both faces of the authored sod and loam, before adaptive draping."""
    import bmesh
    if old.type!='MESH':return None
    # These two thin slabs are batched alongside the house. Identify their
    # rectangular top/bottom faces geometrically, even in scorched variants.
    mesh=old.data
    if not any(m and m.name.split('.')[0] in ('turf','rye lawn','summer lawn')
               for m in mesh.materials):return None
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh)
        xf=old.matrix_basis
        inverse=xf.inverted()
        slabs=[]
        for face in bm.faces:
            if len(face.verts)!=4 or face.calc_area()<48:continue
            outer=list(face.verts)
            points=[xf@v.co for v in outer]
            if any(p.z<-.21 or p.z>.012 or abs(p.z-points[0].z)>.0001 for p in points):continue
            if any(abs(p.x-x)<3 or abs(p.y-y)<4 for p in points):continue
            sides=[(1 if p.x>x else -1,1 if p.y>y else -1) for p in points]
            if len(set(sides))==4:slabs.append((points[0].z,face,outer,sides))
        if not slabs:return None
        if len(slabs)!=4:raise ValueError('Incomplete soil or turf under pool in '+old.name)
        # Both deck edges overlap the lawn by 25 mm. Close the vertical
        # inside edges as well so the excavated soil is a solid section.
        for k,(z,face,outer,sides) in enumerate(sorted(slabs,key=lambda q:(q[1].material_index,q[0]))):
            slot=face.material_index
            inner={p:bm.verts.new(inverse@Vector((x+2.975*p[0],y+3.975*p[1],z))) for p in sides}
            for i,p in enumerate(sides):
                q=sides[i-1]
                ring=bm.faces.new((outer[i-1],outer[i],inner[p],inner[q]))
                ring.material_index=slot
                if k%2:
                    edge=bm.faces.new((inner[q],inner[p],lower[p],lower[q]))
                    edge.material_index=slot
            bm.faces.remove(face)
            lower=inner
        clone=old.copy()
        clone.data=mesh.copy()
        bm.to_mesh(clone.data)
        clone.data.update()
        return clone
    finally:
        bm.free()


def pool_recesses(scene,surface=None):
    """Cut each selected lot once, leaving all other instances untouched."""
    from yard_ground import PoolGrade
    holes=[]
    recesses=0
    replacements={}
    for owner in list(scene.objects):
        source=owner.instance_collection
        if not owner.get('asset_key') or not source:continue
        pool=next((a for a in source.objects if 'pool_recess' in a),None)
        if pool is None:continue
        x,y,z=pool.location
        g=surface.fronts[owner['id']] if surface else None
        X,Y,_=owner.matrix_basis@pool.location
        c,t=cos(owner.rotation_euler.z),sin(owner.rotation_euler.z)
        if not pool['pool_recess']:
            if g:
                surface.fronts[owner['id']]=replacements[g]=PoolGrade(g,x,y,tank=True)
                # Only clear the buried grid, leaving the lawn itself intact.
                holes.append((X,Y,c,t,4.23,4.23))
            continue
        recesses+=1
        lot=source.copy()
        for ob in source.objects:
            yard=_open_yard(ob,x,y)
            if yard:
                lot.objects.unlink(ob)
                lot.objects.link(yard)
                break
        else:raise ValueError('Missing pool yard for '+owner.name)
        owner.instance_collection=lot
        # The world ground is buried beneath these two slabs. Open it
        # slightly farther into the graded shoulders to prevent bleed.
        if g:
            grade=PoolGrade(g,x,y)
            surface.fronts[owner['id']]=replacements[g]=grade
            X,Y=X-t*(grade.apron-1.)*.5,Y+c*(grade.apron-1.)*.5
            holes.append((X,Y,c,t,4.,4.+(1.+grade.apron)*.5))
        else:holes.append((X,Y,c,t,2.975,3.975))
    if replacements:
        for group in surface._yards.values():
            group[:]=[replacements.get(g,g) for g in group]
    scene['pool_recesses']=recesses
    return holes


def ground(d,s,holes=()):
    """Triangulated base, sampled on the same diagonal as the placement queries."""
    urban=d['locality']=='urban'
    tiny=urban and min(s.w,s.d)<80
    mat='park paving' if tiny else 'tarmac' if urban else 'common grass'
    heights=s.h-(0. if tiny else .15) if urban else s.ground.h
    geo.start('Terrain')
    # Tile the mesh, retaining coincident boundary vertices for easy streaming.
    for j in range(0,s.ny,256):
        for i in range(0,s.nx,256):
            w,h=min(256,s.nx-i),min(256,s.ny-j)
            yy,xx=np.mgrid[j:j+h+1,i:i+w+1]
            xyz=np.stack((xx*s.dx-s.w/2,yy*s.dy-s.d/2,heights[yy,xx]),axis=2)
            a=np.arange((w+1)*(h+1)).reshape(h+1,w+1)[:-1,:-1].ravel()
            triangles=np.stack((a,a+1,a+w+2,a,a+w+2,a+w+1),axis=1).reshape(-1,3)
            me=bpy.data.meshes.new(f'Ground {i} {j}')
            from yard_ground import cut_ground
            write(me,*cut_ground(xyz.reshape(-1,3),triangles,holes))
            me.materials.append(geo.getmat(mat))
            geo.put(me.name,me)
    if not urban:
        # Close the exposed cut/fill edges of rigid lots, including raised parks.
        palette=('#897766','#796b58','#96846e','#817563','#706557')
        blocks=[geo.material('Split sandstone '+str(j),c,.94,noise=.72,scale=6)
                for j,c in enumerate(palette)]
        cap=geo.material('Sandstone coping','#968571',.92,noise=.62,scale=5)
        lookup={(round(g.x,4),round(g.y,4)):g for g in s.fronts.values()}
        parks={(round(x,4),round(y,4)) for x,y,*_ in d.get('parks',())}
        for x,y,u,v,a,b,level in d['terrain']['pads']:
            grade=lookup.get((round(x+v*b,4),round(y-u*b,4)))
            # A cropped view may retain the wider terrain recipe. Avoid
            # erecting walls for unloaded properties beyond its boundary.
            if grade is None and (round(x,4),round(y,4)) not in parks:continue
            rim=[(x+u*f-v*g,y+v*f+u*g) for f,g in ((-a,-b),(a,-b),(a,b),(-a,b))]
            # A graded frontage already has its own exact closure. The
            # other edges meet the surrounding soil except at tight cuts.
            for edge,(p,q) in enumerate(zip(rim,rim[1:]+rim[:1])):
                if grade and edge==0:continue
                n=max(1,round((abs(p[0]-q[0])+abs(p[1]-q[1]))*1.5))
                X,Y=np.linspace(p,q,n+1).T
                levels=grade.world(X,Y) if grade else np.full_like(X,level)
                soil=s.ground.sample(X,Y)
                _retaining(X,Y,levels-.012,soil-.07,blocks,cap)
        geo.flush()


def write(mesh,coords,faces,materials=None):
    mesh.vertices.add(len(coords))
    mesh.vertices.foreach_set('co',np.ascontiguousarray(coords,dtype=np.float32).ravel())
    mesh.loops.add(faces.size)
    mesh.loops.foreach_set('vertex_index',np.ascontiguousarray(faces,dtype=np.int32).ravel())
    mesh.polygons.add(len(faces))
    mesh.polygons.foreach_set('loop_start',np.arange(0,faces.size,3,dtype=np.int32))
    if materials is not None:
        mesh.polygons.foreach_set('material_index',np.ascontiguousarray(materials,dtype=np.int32))
    mesh.update(calc_edges=True)


def refine(mesh,xyz,limit):
    """Split long triangles before draping, e.g. crosswalks, base slabs and lane paint."""
    tris=mesh.loop_triangles
    faces=np.empty((len(tris),3),np.int32)
    tris.foreach_get('vertices',faces.ravel())
    ids=np.empty(len(tris),np.int32)
    tris.foreach_get('material_index',ids)
    done=[]
    while len(faces):
        p=xyz[faces,:2]
        delta=p-np.roll(p,-1,axis=1)
        lengths=np.sum(delta*delta,axis=2)
        mask=lengths.max(axis=1)>limit**2
        done.append((faces[~mask],ids[~mask]))
        if not np.any(mask):break
        start=lengths[mask].argmax(axis=1)
        a,b,c=np.take_along_axis(faces[mask],(start[:,None]+np.arange(3))%3,axis=1).T
        mid=np.arange(len(xyz),len(xyz)+len(a),dtype=np.int32)
        xyz=np.concatenate((xyz,(xyz[a]+xyz[b])*.5))
        faces=np.concatenate((np.stack((a,mid,c),axis=1),np.stack((mid,b,c),axis=1)))
        ids=np.tile(ids[mask],2)
    if len(done)>1:
        mesh.clear_geometry()
        write(mesh,xyz,np.concatenate([p[0] for p in done]),np.concatenate([p[1] for p in done]))
    return xyz


def drape(ob,s,matrix,offset=0.,limit=None,low_only=False):
    me=ob.data
    xyz=np.empty((len(me.vertices),3),dtype=np.float32)
    me.vertices.foreach_get('co',xyz.ravel())
    if limit:xyz=refine(me,xyz,limit)
    p=xyz@np.array(matrix)[:3,:3].T+np.array(matrix)[:3,3]
    dz=s.sample(p[:,0],p[:,1])-offset
    if low_only:dz*=np.clip(1-p[:,2]/1.8,0,1)
    xyz[:,2]+=dz
    me.vertices.foreach_set('co',xyz.ravel())
    me.update()


def lift(ob,s,x,y,angle=0,offset=0.):
    ob.location.z+=s(x,y)-offset
    if ob.get('curb_vehicle') or ob.get('target_kind')=='car':
        # Fit a rigid wheelbase to four samples. Keep the parked yaw.
        a=angle+ob.rotation_euler.z
        u,v=cos(a),sin(a)
        def h(f,l):return s(x+f*u-l*v,y+f*v+l*u)
        from vehicles import FLEET
        spec=FLEET[ob['model']]
        slope,bank,dz=spec.fit(h)
        ob.location.z+=dz-s(x,y)
        ob.rotation_euler.y=-atan(slope)
        ob.rotation_euler.x=atan(bank)


def conform_template(ob,s,street):
    # Collection instances normally reuse one horizontal template. Keep trees
    # and other nested models shared, and make only site-specific paving unique.
    old=ob.instance_collection
    new=bpy.data.collections.new('Graded '+old.name)
    ob.instance_collection=new
    m=ob.matrix_basis
    for part in old.objects:
        a=part.copy()
        new.objects.link(a)
        if a.type=='MESH':
            a.data=part.data.copy()
            # Resolve the one-metre grid under each doorway. Longer chords
            # can push the sub-base through the service lane at the landing.
            drape(a,s,m@a.matrix_basis,limit=1.15 if street else 1.95)
            if not street:
                from urban_grading import service_lane
                service_lane(a.data,s,m@a.matrix_basis)
        else:
            p=m@a.location
            lift(a,s,p.x,p.y,ob.rotation_euler.z)


def settle_debris(ob,s):
    # Preserve the authored fracture on the building. Only settle low external
    # fragments, in a private copy of the rubble, on the finished pavement.
    base=ob.instance_collection
    labels=('Debris','Spalling','Rear services') if ob.get('asset_grade')==2 else ('Debris','Spalling')
    parts=[a for a in base.objects if a.name.startswith(labels) and a.instance_collection]
    if not parts:return
    fresh=bpy.data.collections.new(base.name+' on grade')
    for child in base.objects:
        if child not in parts:
            fresh.objects.link(child)
            continue
        a=child.copy()
        fresh.objects.link(a)
        group=bpy.data.collections.new('Settled '+child.name)
        a.instance_collection=group
        for old in child.instance_collection.objects:
            rear=child.name.startswith('Rear services')
            if old.type!='MESH' or rear and 'Rear services' not in old.name:
                group.objects.link(old)
                continue
            obj=old.copy()
            group.objects.link(obj)
            obj.data=old.data.copy()
            if rear:
                from urban_grading import settle_service
                settle_service(obj.data,ob,s)
                continue
            matrix=ob.matrix_basis@a.matrix_basis@obj.matrix_basis
            matrix.translation.z-=ob.location.z
            drape(obj,s,matrix,ob.location.z,low_only=True)
    ob.instance_collection=fresh


def _approach_mesh(mesh,grade,xf):
    """Fit lawn, paving and underlying soil in one operation.

    An authored lawn can be one 50 m quad. Its overlapping slab, paving
    and paint must match within millimetres at arbitrary orientations. Split
    triangles only in curved areas, retaining original faces on the building.
    """
    xyz=np.empty((len(mesh.vertices),3),np.float32)
    mesh.vertices.foreach_get('co',xyz.ravel())
    matrix=np.array(xf)
    xy=xyz@matrix[:2,:3].T+matrix[:2,3]
    near=xy[:,1]<grade.run
    if grade.house:
        near|=grade.clearance(*xy.T)>0.
    if not near.any():return False
    local_up=np.linalg.solve(matrix[:3,:3],[0.,0.,1.])
    rises=grade.offset(*xy.T)
    if not np.any(np.abs(rises)>1.e-5):return False
    xyz+=rises[:,None]*local_up
    tris=mesh.loop_triangles
    fs=np.empty((len(tris),3),np.int32)
    tris.foreach_get('vertices',fs.ravel())
    mask=np.any(near[fs],axis=1)
    poly=np.empty(len(tris),np.int32)
    tris.foreach_get('polygon_index',poly)
    ids=poly[mask]
    mask=np.isin(poly,ids)
    faces,ids=fs[mask],poly[mask]
    # Fire and exposure fields on the parcel share vertices with the
    # lawn. A mesh rebuild must transport those fields across the split.
    fields={}
    for attr in mesh.attributes:
        if attr.domain!='POINT' or attr.data_type not in ('FLOAT_VECTOR','FLOAT'):continue
        if attr.name=='position' or attr.name.startswith('.'):continue
        vector=attr.data_type=='FLOAT_VECTOR'
        values=np.empty((len(xyz),3 if vector else 1),np.float32)
        attr.data.foreach_get('vector' if vector else 'value',values.ravel())
        fields[attr.name]=values
    pieces=[]
    # Midpoints alone miss a complete S bend. Also bound the vertical
    # run of each triangle inside the curved strip.
    for step in range(32):
        next_ids=np.roll(faces,-1,axis=1)
        mid=(xy[faces]+xy[next_ids])*.5
        dz=(rises[faces]+rises[next_ids])*.5
        exact=grade.offset(mid[:,:,0],mid[:,:,1])
        run=np.clip(xy[faces,1],0,grade.run)
        if grade.house:
            # Also resolve cross slopes and the curving transitions behind
            # the house. Use a tighter tolerance where paving sits on turf.
            span=np.linalg.norm(xy[faces]-xy[next_ids],axis=2)
            front=np.minimum(xy[faces,1],xy[next_ids,1])<grade.run+.4
            score=np.maximum(abs(exact-dz)/np.where(front,.002,.006),
                             np.where(front,span/1.35,span/2.8))
            if getattr(grade,'tank',False):
                radius=np.hypot(mid[:,:,0]-grade.px,mid[:,:,1]-grade.py)
                score=np.maximum(score,np.where((radius>2.1)&(radius<4.3),span/.29,0))
            score[span<.15]=0.
        else:
            score=np.maximum(abs(exact-dz)/.0019,abs(run-np.roll(run,-1,axis=1))/.91)
        split=score.max(axis=1)>1 if step<31 else np.zeros(len(score),bool)
        pieces.append((faces[~split],ids[~split]))
        if not np.any(split):break
        # Bisect the longest edge to avoid slivers at high curvature.
        delta=xy[faces[split]]-xy[next_ids[split]]
        start=(delta[:,:,0]**2*(1. if grade.house else .16)+delta[:,:,1]**2).argmax(axis=1)
        a,b,c=np.take_along_axis(faces[split],(start[:,None]+np.arange(3))%3,axis=1).T
        midpoint=np.arange(len(xyz),len(xyz)+len(a),dtype=np.int32)
        q=exact[split,start]
        for name,data in fields.items():
            fields[name]=np.concatenate((data,.5*(data[a]+data[b])))
        xyz=np.concatenate((xyz,(xyz[a]+xyz[b])*.5+(q-dz[split,start])[:,None]*local_up))
        xy=np.concatenate((xy,mid[split,start]))
        rises=np.concatenate((rises,q))
        faces=np.concatenate((np.stack((a,midpoint,c),axis=1),np.stack((midpoint,b,c),axis=1)))
        ids=np.tile(ids[split],2)
    if len(pieces)==1:
        mesh.vertices.foreach_set('co',xyz.ravel())
        mesh.update()
        return True
    # Reuse authored quads and n-gons outside the graded strip.
    keep=np.ones(len(mesh.polygons),bool)
    keep[poly[mask]]=False
    order=np.concatenate([np.flatnonzero(keep)]+[i for _,i in pieces])
    starts=np.empty(len(keep),np.int32)
    mesh.polygons.foreach_get('loop_start',starts)
    counts=np.diff(np.append(starts,len(mesh.loops)))
    loops=np.empty(len(mesh.loops),np.int32)
    mesh.loops.foreach_get('vertex_index',loops)
    indices=np.concatenate([loops[np.repeat(keep,counts)]]+[f.ravel() for f,_ in pieces])
    counts[~keep]=3
    slots=np.empty(len(keep),np.int32)
    mesh.polygons.foreach_get('material_index',slots)
    smooth=np.empty(len(keep),bool)
    mesh.polygons.foreach_get('use_smooth',smooth)
    mesh.clear_geometry()
    mesh.vertices.add(len(xyz))
    mesh.vertices.foreach_set('co',np.asarray(xyz,dtype=np.float32).ravel())
    mesh.loops.add(len(indices))
    mesh.loops.foreach_set('vertex_index',indices)
    mesh.polygons.add(len(order))
    mesh.polygons.foreach_set('loop_start',np.cumsum(counts[order],dtype=np.int32)-counts[order].astype(np.int32))
    mesh.polygons.foreach_set('material_index',slots[order])
    mesh.polygons.foreach_set('use_smooth',smooth[order])
    for name,data in fields.items():
        vector=data.shape[1]==3
        attr=mesh.attributes.get(name)
        if attr is None:attr=mesh.attributes.new(name,'FLOAT_VECTOR' if vector else 'FLOAT','POINT')
        attr.data.foreach_set('vector' if vector else 'value',data.ravel())
    mesh.update(calc_edges=True)
    return True


def _sod_edge(mesh,g,xf):
    """Feather the last few cm of turf over the subgrade clearance.

    Only the lawn skin moves. A cut needing a wall keeps its full height,
    and the house, path, fence footings and rear fixtures keep their datum.
    """
    if not g.house:return
    turf=[i for i,m in enumerate(mesh.materials) if m and
          m.name.split('.')[0] in ('summer lawn','turf','rye lawn')]
    if not turf:return
    slots=np.empty(len(mesh.polygons),'i')
    mesh.polygons.foreach_get('material_index',slots)
    starts=np.empty(len(slots),'i')
    mesh.polygons.foreach_get('loop_start',starts)
    ids=np.empty(len(mesh.loops),'i')
    mesh.loops.foreach_get('vertex_index',ids)
    grass=np.unique(ids[np.repeat(np.isin(slots,turf),np.diff(starts,append=len(ids)))])
    if not len(grass):return
    xyz=np.empty((len(mesh.vertices),3),'f')
    mesh.vertices.foreach_get('co',xyz.ravel())
    m=np.array(xf)
    u,v,z=(xyz[grass]@m[:3,:3].T+m[:3,3]).T
    edge=np.minimum(g.a-abs(u),g.depth-v)
    near=(edge<.34)&(v>.02)
    x,y=g.x+g.c*u[near]-g.s*v[near],g.y+g.s*u[near]+g.c*v[near]
    gap=z[near]+g.z-g.field.ground.sample(x,y)
    # Keep a 1 mm overlap allowance for rounding of meshes in large scenes.
    blend=np.clip(1.-edge[near]/.34,0,1)*np.clip((.060-gap)/.028,0,1)
    dz=blend*np.clip(gap-.001,0,.026)
    xyz[grass[near]]-=dz[:,None]*np.linalg.solve(m[:3,:3],[0.,0.,1.])
    mesh.vertices.foreach_set('co',xyz.ravel())
    mesh.update()


def _fence_fit(mesh,g,xf):
    """Rack pickets and rails together, keeping posts vertical on a bank."""
    xyz=np.empty((len(mesh.vertices),3),np.float32)
    mesh.vertices.foreach_get('co',xyz.ravel())
    m=np.array(xf)
    u,v=(xyz@m[:2,:3].T+m[:2,3]).T
    lift=g.offset(u,v)
    # A shared return can reach across the grass between two enclosures.
    outside=(abs(u)>g.a)|(v>g.depth)
    if outside.any():
        x,y=g.x+g.c*u-g.s*v,g.y+g.s*u+g.c*v
        lift[outside]=g.field.ground.sample(x[outside],y[outside])-g.z
    xyz+=lift[:,None]*np.linalg.solve(m[:3,:3],[0.,0.,1.])
    mesh.vertices.foreach_set('co',xyz.ravel())
    mesh.update()


def _footing(obj,g,lot):
    """Level a shed, condenser or above-ground pool on the measured ground."""
    # Scorch variants keep the original object's name, but can replace the
    # underlying collection. Their bases have the same dimensions.
    if 'pool_recess' in obj:
        obj.location.z+=g.deck-(.008 if g.tank else 0.)
        return True
    label=obj.name
    if "('_pool'," in label:
        t=np.arange(48)*(np.pi/24)
        u,v=2.55*np.cos(t),2.55*np.sin(t)
    else:
        if "('_garden_shed'," in label:a,b=1.76,1.44
        elif "('_condenser'," in label:a,b=.58,.58
        elif "('_kitchen_garden'," in label:a,b=1.45,1.59
        else:return False
        corners=np.array([[-a,-b],[a,-b],[a,b],[-a,b]])
        u,v=np.linspace(corners,np.roll(corners,-1,axis=0),8,endpoint=False).transpose(2,1,0).reshape(2,-1)
    x,y,z=obj.location
    u,v=x+u,y+v
    slope=g.offset(u,v)
    dz=float(max(slope.max(),g.offset(x,y)))
    obj.location.z+=dz
    if np.ptp(slope)<.015:return True
    # A short, inset stone plinth on the downhill face keeps the original
    # accessory rigid. Its base penetrates slightly into the grass.
    n=len(u)
    pts=[(a,b,z+h) for a,b,h in zip(u,v,slope-.05)]
    pts.extend((a,b,z+dz+.01) for a,b in zip(u,v))
    faces=[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    mesh=bpy.data.meshes.new('Accessory footing')
    mesh.from_pydata(pts,[],faces)
    mat=geo.material('Foundation stone','#6b6154',.93,noise=.59,scale=5)
    mesh.materials.append(geo.getmat('burned soil' if obj.get('fire_heat') else mat))
    lot.objects.link(bpy.data.objects.new(mesh.name,mesh))
    return True


def grade_frontage(ob,g):
    """Give placed lots their own approach without altering pack geometry."""
    from vehicles import FLEET
    from ast import literal_eval
    parent=ob.instance_collection
    private=parent.copy()
    ob.instance_collection=private
    for old in list(parent.objects):
        x,y,z=old.location
        if old.type=='MESH':
            mesh=old.data.copy()
            if not _approach_mesh(mesh,g,old.matrix_basis):
                bpy.data.meshes.remove(mesh)
                continue
            _sod_edge(mesh,g,old.matrix_basis)
            obj=old.copy()
            obj.data=mesh
        elif old.instance_collection and (old.get('yard_fence') or
                                          old.instance_collection.name.startswith("Shared ('_verge',")):
            # Grass blades along a driveway can span the entire sloped run.
            obj=old.copy()
            nested=old.instance_collection.copy()
            obj.instance_collection=nested
            for section in list(nested.objects):
                if section.type!='MESH':continue
                strip=section.copy()
                strip.data=section.data.copy()
                fit=_fence_fit if old.get('yard_fence') else _approach_mesh
                fit(strip.data,g,old.matrix_basis@section.matrix_basis)
                nested.objects.unlink(section)
                nested.objects.link(strip)
        elif old.instance_collection and (y<g.run or g.house):
            obj=old.copy()
            label=old.instance_collection.name
            if label.startswith(("Shared ('car',","Shared ('burned car',")):
                model=literal_eval(label[7:label.rfind(')')+1])[2]
                u,v=cos(old.rotation_euler.z),sin(old.rotation_euler.z)
                slope,bank,dz=FLEET[model].fit(lambda f,l:g.offset(x+f*u-l*v,y+f*v+l*u))
                obj.rotation_euler.y=-atan(slope)
                obj.rotation_euler.x=atan(bank)
                obj.location.z+=dz
            elif not (g.house and _footing(obj,g,private)):
                if "('cart'," in old.name and abs(old.rotation_euler.x)<.1:
                    # Keep both wheels seated across the cross-slope.
                    u,v=cos(old.rotation_euler.z),sin(old.rotation_euler.z)
                    a,b=g.offset(x+.27*u,y+.27*v),g.offset(x-.27*u,y-.27*v)
                    c,d=g.offset(x-.27*v,y+.27*u),g.offset(x+.27*v,y-.27*u)
                    obj.rotation_euler.y=-atan((a-b)/.54)
                    obj.rotation_euler.x=atan((c-d)/.54)
                obj.location.z+=float(g.offset(x,y))
        else:continue
        private.objects.unlink(old)
        private.objects.link(obj)


def fit(d,s,path):
    scene=bpy.context.scene
    holes=pool_recesses(scene,s) if d['locality']=='suburban' else ()
    for ob in list(scene.objects):
        if ob.get('asset_key'):
            if ob.get('id') in s.fronts:
                grade_frontage(ob,s.fronts[ob['id']])
            elif d['locality']=='urban' and ob.get('collapsed'):
                # Each full failure owns its collection. Let low debris follow
                # the sidewalk datum, while the upper plates stay rigid.
                for child in ob.instance_collection.objects:
                    if child.type=='MESH':
                        xf=ob.matrix_basis@child.matrix_basis
                        xf.translation.z-=ob.location.z
                        drape(child,s,xf,ob.location.z,low_only=True)
            elif d['locality']=='urban' and ob.get('asset_grade',ob['grade']):settle_debris(ob,s)
        elif ob.instance_collection:
            name=ob.instance_collection.name
            if name.startswith(("Shared ('street',","Shared ('block',")):
                conform_template(ob,s,name.startswith("Shared ('street',"))
            else:
                street=ob.users_collection[0].name.startswith('Road ')
                if not street and d['locality']=='suburban' and ob.users_collection[0].name.startswith('Ground and planting'):
                    lift(ob,s.ground,ob.location.x,ob.location.y,offset=-.144)
                else:lift(ob,s.street if street else s,ob.location.x,ob.location.y)
        elif ob.type=='MESH':
            # These batches already contain the exact street-surface heights.
            if any(label in ob.name for label in ('Suspended wires','Lot connections','Pavement rupture')):continue
            name=ob.users_collection[0].name
            size=1.45 if name.startswith(('Road ','Intersections')) else 2.25
            drape(ob,s.street if name.startswith(('Road ','Intersections')) else s,ob.matrix_basis,limit=size if name!='Secondary fragments' else None)
    if d['locality']=='urban':
        from urban_grading import foundations
        foundations(d,s)
    ground(d,s,holes)
    scene['terrain']=d['terrain']['profile']
    scene['terrain_seed']=str(d['terrain']['seed'])
    scene['elevation_min_m']=float(s.h.min())
    scene['elevation_max_m']=float(s.h.max())
    dest=path.with_suffix('.height.npy')
    np.save(dest,s.h)
    scene['heightfield']=dest.name
    print('TERRAIN',s.h.shape,round(float(s.h.min()),3),round(float(s.h.max()),3))

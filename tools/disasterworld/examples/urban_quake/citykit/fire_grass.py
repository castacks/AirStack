"""A continuous thermal footprint sampled on real lawns, verges and paving.

Keep each receiving surface exactly on grade. Vertex heat drives a feathered,
patchy shader in Cycles. Closely spaced swatches preserve the broad fade on
export through a constant USD Preview Surface.
"""
from math import floor, sin, cos
from random import Random

import bmesh
import bpy
import numpy as np
from mathutils import Vector

import geo

_FIELD='dw_ground_heat'
_DUST=('#8a8171','#665e54','#796e61','#564e45','#373534','#5e564d','#302c29','#4d4946')
_TINT=('#817747','#927142','#705133','#523924','#37291e','#28201a','#211e1c','#332f2a')


def _material(base,stage,cache,paved):
    key=base.name.split('.')[0],stage,paved
    if key in cache:return cache[key]
    m=cache[key]=base.copy()
    palette=_DUST if paved else _TINT
    m.name=('Ash deposits' if paved else 'Burned lawn')+f' {stage} {base.name}'
    nt=m.node_tree
    add,link=nt.nodes.new,nt.links.new
    bs=next(n for n in nt.nodes if n.type=='BSDF_PRINCIPLED')
    old=bs.inputs['Base Color']
    heat=add('ShaderNodeAttribute')
    heat.attribute_name=_FIELD
    signal=heat.outputs['Fac']
    pos=add('ShaderNodeNewGeometry').outputs['Position']
    # Disrupt the margin at two scales in world metres, continuous across
    # material and property boundaries. Bare ash remains mottled at the core.
    bands=((1.5,.96),(20.,.42)) if paved else ((1.5,.54),(20.,.33))
    for scale,amplitude in bands:
        noise=add('ShaderNodeTexNoise')
        noise.inputs['Scale'].default_value=scale
        noise.inputs['Detail'].default_value=5.5
        noise.inputs['Roughness'].default_value=.63
        link(pos,noise.inputs['Vector'])
        centered=add('ShaderNodeMath')
        centered.operation='SUBTRACT'
        centered.inputs[1].default_value=.5
        link(noise.outputs[0],centered.inputs[0])
        mod=add('ShaderNodeMath')
        mod.operation='MULTIPLY_ADD'
        mod.inputs[1].default_value=amplitude
        link(centered.outputs[0],mod.inputs[0])
        link(signal,mod.inputs[2])
        signal=mod.outputs[0]
    def fade(value,start,stop):
        node=add('ShaderNodeMapRange')
        node.interpolation_type='SMOOTHERSTEP'
        node.inputs['From Min'].default_value=start
        node.inputs['From Max'].default_value=stop
        link(value,node.inputs[0])
        return node.outputs[0]
    dry=add('ShaderNodeMath')
    dry.operation='MULTIPLY'
    if paved:
        # Retain concrete grains and joints through the deposit. Even fully
        # blackened turf only dusts its neighbouring masonry and asphalt.
        link(fade(signal,.16,.85),dry.inputs[0])
        coverage=fade(heat.outputs['Fac'],.08,.57)
        coverage.node.inputs['To Max'].default_value=.86
        link(coverage,dry.inputs[1])
    else:
        link(fade(signal,.13,.41),dry.inputs[0])
        link(fade(heat.outputs['Fac'],.08,.24),dry.inputs[1])
    ash=add('ShaderNodeValToRGB')
    colors=ash.color_ramp.elements
    colors[0].position=.12
    colors[0].color=(*geo.rgb('#aaa495' if paved else '#ad995d'),1.)
    colors[1].position=1.
    colors[1].color=(*geo.rgb('#8a827a' if paved else '#696058'),1.)
    for i,tint in enumerate(palette):
        colors.new(.22+i*.092).color=(*geo.rgb(tint),1.)
    link(signal,ash.inputs[0])
    mix=add('ShaderNodeMixRGB')
    link(dry.outputs[0],mix.inputs[0])
    if old.links:link(old.links[0].from_socket,mix.inputs[1])
    else:mix.inputs[1].default_value=old.default_value
    link(ash.outputs[0],mix.inputs[2])
    link(mix.outputs[0],old)
    if stage:
        f=(.085*stage if paved else 1.)
        swatch=geo.rgb(palette[stage-1])
        m.diffuse_color=(*(c*f+b*(1-f) for c,b in zip(swatch,base.diffuse_color)),1.)
        old.default_value=m.diffuse_color
    return m


def _bounds(points):
    x,y=points[:,:2].T
    return floor(x.min()/24),floor(x.max()/24),floor(y.min()/24),floor(y.max()/24)


def _near(points,active):
    x0,x1,y0,y1=_bounds(points)
    return any((i,j) in active for i in range(x0,x1+1) for j in range(y0,y1+1))


def _faces(mesh,grass,paving,private):
    ids=np.empty(len(mesh.polygons),'i')
    mesh.polygons.foreach_get('material_index',ids)
    # Include the vertical blades interleaved with the street's turf.
    use=np.isin(ids,grass)
    if paving:
        normals=np.empty((len(ids),3),'f')
        mesh.polygons.foreach_get('normal',normals.ravel())
        hard=np.isin(ids,paving) & (normals[:,2]>.55)
        if private:
            centers=np.empty_like(normals)
            mesh.polygons.foreach_get('center',centers.ravel())
            hard &= (centers[:,2]<.44)
        use |= hard
    return ids,use


def _subdivide(mesh,matrix,active,faces):
    """Subdivide only wide ground faces, including a flat map's single plane.

    Bisect the longest edge of the actual Blender triangles. Leave already
    graded terrain and all other materials untouched.
    """
    candidates=np.empty(len(mesh.loop_triangles),'i')
    mesh.loop_triangles.foreach_get('polygon_index',candidates)
    tri=np.empty((len(candidates),3),'i')
    mesh.loop_triangles.foreach_get('vertices',tri.ravel())
    verts=np.empty((len(mesh.vertices),3),'f')
    mesh.vertices.foreach_get('co',verts.ravel())
    selected=faces[candidates]
    corners=verts[tri[selected]]
    limit=2.19
    long=np.ptp(corners,axis=1).max(axis=1)>limit
    if not long.any():return
    work=set(candidates[selected][long])
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        bm.verts.ensure_lookup_table()
        # Unmodified cross-sections on box sides retain their boundary verts.
        stack=[]
        for i,f in zip(tri,candidates):
            if f in work:
                stack.append((tuple(bm.verts[int(v)] for v in i),bm.faces[int(f)].material_index))
        bmesh.ops.delete(bm,geom=[bm.faces[int(i)] for i in sorted(work)],context='FACES_ONLY')
        midpoint={}
        while stack:
            vs,slot=stack.pop()
            dist,k=max(((v.co-vs[i-1].co).length,i) for i,v in enumerate(vs))
            if dist>1.22 and (dist<8 or _near(np.array([matrix@v.co for v in vs]),active)):
                a,b,c=vs[k-1],vs[k],vs[(k+1)%3]
                if (a,b) not in midpoint:
                    mid=bm.verts.new((a.co+b.co)*.5)
                    # Preserve the road's directional wear field through cuts.
                    mid.copy_from_vert_interp((a,b),.5)
                    midpoint[a,b]=midpoint[b,a]=mid
                m=midpoint[a,b]
                stack.extend((((a,m,c),slot),((m,b,c),slot)))
            else:
                bm.faces.new(vs).material_index=slot
        # Remove the former long unsplit diagonals of a flat lawn.
        unused=[e for e in bm.edges if not e.link_faces]
        if unused:bmesh.ops.delete(bm,geom=unused,context='EDGES')
        bm.to_mesh(mesh)
        mesh.update()
    finally:
        bm.free()


def _tint(ob,matrix,cache,active,sample,private):
    mesh=ob.data
    grass=[i for i,m in enumerate(mesh.materials) if m and
           (m.get('dw_ground')=='lawn' or m.name.startswith('bark mulch'))]
    paving=[i for i,m in enumerate(mesh.materials) if m and
            (m.get('dw_ground') in ('asphalt','paving') or m.name.startswith('concrete'))]
    if not (grass or paving):return
    if not _near(np.array([matrix@Vector(p) for p in ob.bound_box]),active):return
    slots,faces=_faces(mesh,grass,paving,private)
    if not faces.any():return
    # A parcel, a park template or its mesh may be shared by cooler sites.
    dest=mesh.copy()
    _subdivide(dest,matrix,active,faces)
    slots,faces=_faces(dest,grass,paving,private)
    start=np.empty(len(dest.polygons),'i')
    dest.polygons.foreach_get('loop_start',start)
    corners=np.empty(len(dest.loops),'i')
    dest.loops.foreach_get('vertex_index',corners)
    pos=np.empty((len(dest.vertices),3),'f')
    dest.vertices.foreach_get('co',pos.ravel())
    values=np.zeros(len(pos),'f')
    lengths=np.diff(start,append=len(corners))
    verts=np.unique(corners[np.repeat(faces,lengths)])
    m=np.array(matrix)
    world=pos[verts]@m[:3,:3].T+m[:3,3]
    for v,(x,y,z) in zip(verts,world):
        if (floor(x/24),floor(y/24)) in active:values[v]=sample(float(x),float(y),float(z))
    if values.max(initial=0.)<.08:
        bpy.data.meshes.remove(dest)
        return
    hot=values[corners]
    faces &= np.maximum.reduceat(hot,start)>.08
    mean=np.add.reduceat(hot,start)/lengths
    stage=np.clip((mean-.08)/.092,0,len(_TINT)).astype('i')
    for i in grass+paving:
        affected=faces & (slots==i)
        for level in np.unique(stage[affected]):
            slots[affected & (stage==level)]=len(dest.materials)
            dest.materials.append(_material(dest.materials[i],int(level),cache,i in paving))
    dest.polygons.foreach_set('material_index',slots)
    attr=dest.attributes.new(_FIELD,'FLOAT','POINT')
    attr.data.foreach_set('value',values)
    dest.update()
    return dest


def apply(plan,cells,incident):
    scene=bpy.context.scene
    if 'fire_lawns' in scene:return
    bpy.context.view_layer.update()
    phase=Random(f"dry grass/{plan['seed']}").uniform(-3.14,3.14)
    active=set(cells['front'].active)
    active.update(k for k in cells if k!='front' and cells[k][0])
    def sample(x,y,z):
        exposure=incident(cells,x,y,z+.13,ground=True)
        if exposure is None:return 0.
        variation=.074*sin(.83*x+phase)*cos(1.13*y)+.04*sin(1.63*x+.79*y+phase)
        return min(1.,max(0.,exposure[0]+variation))
    cache={}
    count=0
    for owner in list(scene.objects):
        part=owner.instance_collection
        if part and not (owner.get('asset_key') or any(k in part.name for k in
                         ("('block',","('park',","('street',"))):continue
        group=None
        for ob in list(part.objects) if part else (owner,):
            if ob.type!='MESH':continue
            m=owner.matrix_basis@ob.matrix_basis if part else owner.matrix_basis
            # The city base is buried beneath the dressed street templates.
            if plan['locality']=='urban' and not part and ob.name.startswith(('Ground ','Pavement ·')):continue
            mesh=_tint(ob,m,cache,active,sample,owner.get('asset_key'))
            if mesh is None:continue
            if part:
                if group is None:
                    group=part.copy()
                    owner.instance_collection=group
                clone=ob.copy()
                group.objects.unlink(ob)
                group.objects.link(clone)
                ob=clone
            ob.data=mesh
            count+=1
    scene['fire_lawns']=count
    print('FIRE graded surfaces with ash or singed vegetation:',count,flush=True)

"""Local burn damage to existing library components in parcel coordinates.

Heat is evaluated behind the exposed wall or opening and in a narrower column
above it. Retain shared geometry outside those regions. Mesh attributes let
Cycles blend deposits continuously from one storey to the next.
"""
from collections import defaultdict
from math import cos, sin
from random import Random

import bpy
import bmesh
import numpy as np
from mathutils import Vector
import geo
from wind_assets import _shatter
from suburb_homes import ENVELOPE,FLOOR,SILL


def _soot(base, dark):
    """Retain brick courses, wood grain and normals under the deposit."""
    key = ('Char ' if dark else 'Soot ') + base.name
    if key in geo.mats:
        return geo.mats[key]
    m = base.copy()
    geo.mats[key] = m
    m.name = key
    m.use_nodes = True
    nt = m.node_tree
    add, link = nt.nodes.new, nt.links.new
    bs = next(n for n in nt.nodes if n.type=='BSDF_PRINCIPLED')
    bs.inputs['Emission Strength'].default_value = 0
    distances = add('ShaderNodeMath')
    distances.operation = 'MINIMUM'
    for j, field in enumerate(('Room heat','Rising soot')):
        att = add('ShaderNodeAttribute')
        att.attribute_name = field
        dist = add('ShaderNodeVectorMath')
        dist.operation = 'LENGTH'
        link(att.outputs['Vector'],dist.inputs[0])
        link(dist.outputs['Value'],distances.inputs[j])
    noise = add('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value = 2.1
    noise.inputs['Detail'].default_value = 6
    noise.inputs['Distortion'].default_value = .36
    streaks = add('ShaderNodeVectorMath')
    streaks.operation = 'MULTIPLY'
    streaks.inputs[1].default_value = (1.55,1.55,.38)
    link(add('ShaderNodeNewGeometry').outputs['Position'],streaks.inputs[0])
    link(streaks.outputs[0],noise.inputs['Vector'])
    weather = add('ShaderNodeMath')
    weather.operation = 'MULTIPLY_ADD'
    link(noise.outputs[0],weather.inputs[0])
    weather.inputs[1].default_value = .66
    link(distances.outputs[0],weather.inputs[2])
    fade = add('ShaderNodeMapRange')
    link(weather.outputs[0],fade.inputs[0])
    for key, value in zip(('From Min','From Max','To Min','To Max'),(1.04,1.46,.994,0)):
        fade.inputs[key].default_value = value
    mix = add('ShaderNodeMixRGB')
    link(fade.outputs[0],mix.inputs[0])
    color = bs.inputs['Base Color']
    if color.links:
        link(color.links[0].from_socket,mix.inputs[1])
    else:
        mix.inputs[1].default_value = color.default_value
    ash = add('ShaderNodeValToRGB')
    ash.color_ramp.elements[0].color = (.005,.004,.003,1)
    ash.color_ramp.elements[1].color = (.127,.108,.091,1)
    ash.color_ramp.elements[0].position = .382
    ash.color_ramp.elements[1].position = .77
    link(noise.outputs[0],ash.inputs[0])
    link(ash.outputs[0],mix.inputs[2])
    link(mix.outputs[0],color)
    # Constant swatches for USD preview. Large faces extending far outside
    # the fire room retain their unburned swatch.
    if dark:
        m.diffuse_color = (.018,.013,.009,1.)
        bs.inputs['Roughness'].default_value = .91
        bs.inputs['Metallic'].default_value = .02
    color.default_value = m.diffuse_color
    return m


def _parts(base,urban):
    for owner in base.objects:
        if owner.instance_collection and (urban or owner.instance_collection.name.startswith(
                ("Shared ('tenant',", "Shared ('_room',"))):
            for ob in owner.instance_collection.objects:
                yield owner,ob,owner.location+ob.location
        elif owner.type in ('LIGHT','MESH'):
            yield None,owner,owner.location


def _windows(parts,ceiling=float("inf")):
    panes = []
    for owner,ob,pos in parts:
        if not ob.get('transparency') or owner and not any(k in owner.name for k in ('facade','sides')):
            continue
        for f in ob.data.polygons:
            if max(abs(f.normal.x),abs(f.normal.y))>.99 and len(f.vertices)==4 and f.area>.15:
                if f.center.z+pos.z<ceiling:
                    panes.append((owner,ob,f.index,f.center+pos,abs(f.normal.x)>.99))
    return panes


def _wall_anchor(parts,x,y,normal):
    """Project an exposure onto actual solid wall stock, including recessed wings."""
    axis=int(bool(normal[1]))
    target=Vector((x,y,1.7))
    best=None
    cost=float('inf')
    for owner,ob,pos in parts:
        if ob.type!='MESH' or ob.get('transparency'):continue
        if owner and not any(k in owner.name for k in ('facade','sides')):continue
        for f in ob.data.polygons:
            if len(f.vertices)!=4 or abs(f.normal[axis])<.999 or f.area<.6:continue
            wall=f.center[axis]+pos[axis]
            if abs(wall-target[axis])>cost:continue
            corners=[ob.data.vertices[k].co+pos for k in f.vertices]
            # Ignore low retaining edges, fences, roof fascias and trim.
            if min(p.z for p in corners)>target.z or max(p.z for p in corners)<target.z:continue
            along=[p[1-axis] for p in corners]
            point=target.copy()
            point[axis]=wall
            point[1-axis]=min(max(along),max(min(along),target[1-axis]))
            distance=(point-target).length
            if distance<cost:
                best,cost=point,distance
    return best


def _break(ob, indices, seed):
    clone = ob.copy()
    mesh = clone.data = ob.data.copy()
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        edge = len(mesh.materials)
        mesh.materials.append(geo.getmat('#413d39'))
        mesh.materials.append(geo.getmat('#514b43'))
        for f in [bm.faces[i] for i in indices]:
            _shatter(bm,f,Random(f'{seed}/glass/{f.index}'),edge,edge+1)
        bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
        bm.normal_update()
        bm.to_mesh(mesh)
        mesh.update()
    finally:
        bm.free()
    return clone


def _fields(point,width,rise,draft,major,normal=(0,-1),strength=.5,level=1):
    """Affine fields stay continuous even on large, unsplit wall panels."""
    a,b,z = point.T
    nx,ny=normal
    x,y=nx*b-ny*a,-(nx*a+ny*b)
    depth=2.4+max(0.,strength-.45)*(14. if level==3 else 8.6)
    # A hot layer spreads under the ceiling, then climbs the next storeys.
    # Keep the floor under the first involved compartment relatively cool.
    up=.69*rise if major else 2.15
    room = np.column_stack((x/width,(y-depth*.50)/(.74*depth),
                            (z-(up-2.)*.5)/(.50*up+1.08)))
    # The hot column meets the projecting awning before rising past the
    # lintel. Keep it broad enough to leave a trace on the outer valance.
    smoke = np.column_stack(((x-draft*z)/(width*.94),(y+.41)/(2.24 if major else 1.57),
                             (z-.39*rise)/(.61*rise)))
    return room,smoke


def _burn(ob,offset,params,fields=None):
    """Use face extents so the ceiling and lintels are affected even when
    their original vertices are all outside the flame zone."""
    mesh = ob.data
    if not mesh.polygons:
        return None,0
    points = np.empty((len(mesh.vertices),3),dtype=np.float32)
    mesh.vertices.foreach_get('co',points.ravel())
    starts = np.empty(len(mesh.polygons),dtype=np.int32)
    mesh.polygons.foreach_get('loop_start',starts)
    corners = np.empty(len(mesh.loops),dtype=np.int32)
    mesh.loops.foreach_get('vertex_index',corners)

    def distance(field):
        p = field[corners]
        lo,hi = np.minimum.reduceat(p,starts,axis=0),np.maximum.reduceat(p,starts,axis=0)
        edge = np.maximum(np.maximum(lo,-hi),0.)
        return np.sum(edge*edge,axis=1), np.sum((lo+hi)**2,axis=1)*.25

    fields=fields or [(offset,params)]
    if len(fields)==1:
        room,smoke = _fields(points+offset,**params)
        near,a = distance(room)
        wall,b = distance(smoke)
        domain='POINT'
    else:
        # Choose the field on each polygon, including faces spanning the
        # plume whose vertices are all outside it. Mixing coordinates from
        # different origins at shared vertices creates false soot between
        # two distant fires. Keep each field affine over the entire face.
        domain='CORNER'
        sizes=np.diff(np.append(starts,len(corners)))
        room,smoke=[np.full((len(corners),3),4.,dtype='f') for _ in range(2)]
        near,a,wall,b=[np.full(len(starts),np.inf) for _ in range(4)]
        for delta,props in fields:
            r,s=_fields(points+delta,**props)
            for values,out,edge,centre in ((r,room,near,a),(s,smoke,wall,b)):
                dist,mid=distance(values)
                use=(dist<1.25)&((dist<edge)|((dist==edge)&(mid<centre)))
                if not use.any():continue
                mask=np.repeat(use,sizes)
                out[mask]=values[corners[mask]]
                edge[use],centre[use]=dist[use],mid[use]
    hit = np.minimum(near,wall)<1.25
    if not hit.any():
        return None,0
    dark = np.minimum(a,b)<.84
    slots = np.empty(len(mesh.polygons),dtype=np.int32)
    mesh.polygons.foreach_get('material_index',slots)
    clone = ob.copy()
    dest = clone.data = mesh.copy()
    old = slots.copy()
    for i in np.unique(old[hit]):
        mat = mesh.materials[i]
        # Scorch on plantable ground uses its own continuous world-space
        # field. Do not also bake a whole-rectangle soot swatch here.
        if mat and mat.name.split('.')[0] in ('turf','rye lawn','summer lawn','common grass','meadow','bark mulch'):continue
        if not mat or mat.use_nodes and not any(n.type=='BSDF_PRINCIPLED' for n in mat.node_tree.nodes):
            continue
        for strong in (False,True):
            chosen = hit & (old==i) & (dark==strong)
            if not chosen.any():
                continue
            slots[chosen] = len(dest.materials)
            dest.materials.append(_soot(mat,strong))
    dest.polygons.foreach_set('material_index',slots)
    for name,values in (('Room heat',room),('Rising soot',smoke)):
        attr = dest.attributes.new(name,'FLOAT_VECTOR',domain)
        attr.data.foreach_set('vector',values.astype(np.float32).ravel())
    dest.update()
    return clone,int((old!=slots).sum())


def _heat_distortion(mesh, pos, apertures, strength, seed, powers=None):
    """Consume fabric and warp the thin glazing bars at failed windows."""
    from wind_envelope import _boxes
    if not apertures:return 0
    boxes=list(_boxes(mesh))
    if not boxes:return 0
    pts=np.empty((len(mesh.vertices),3),dtype=np.float32)
    mesh.vertices.foreach_get('co',pts.ravel())
    indices=np.array([j for _,j in boxes])[:,None]+np.arange(8)
    blocks=pts[indices]
    size=np.ptp(blocks,axis=1)
    centers=blocks.mean(axis=1)+np.array(pos)
    # Check the authored stock dimensions, never the load-bearing jambs.
    bars=(((abs(size[:,0]-.052)<.001)&(abs(size[:,1]-.154)<.001)) |
          ((abs(size[:,2]-.047)<.001)&(abs(size[:,1]-.148)<.001)))
    blinds=(abs(size[:,1]-.020)<.001)&(size[:,2]<1.1)
    fabric=(centers[:,1]<-7.50)&(centers[:,2]>2.25)&(centers[:,2]<2.95)&(
            ((abs(size[:,1]-1.398)<.02)&(size[:,2]<.50)) |
            ((abs(size[:,1]-.118)<.015)&(size[:,2]<.24)))
    discard=[]
    changes=0
    for i in np.flatnonzero(bars|blinds|fabric):
        x,y,z=centers[i]
        local=max((powers[k] if powers else strength for k,p in enumerate(apertures)
                   if abs(y-p.y)<(1.94 if fabric[i] else .26) and
                   abs(z-p.z)<(2.97 if fabric[i] else 1.66) and
                   abs(x-p.x)<(2.15 if fabric[i] else 1.85)),default=0.)
        if not local or powers and local<.67:continue
        # Key the canopy and its hanging valance with the same stripe.
        rng=Random(f'{seed}/opening/{x:.2f}/'+('cloth' if fabric[i] else f'{z:.2f}'))
        u=rng.random()
        if u>local:continue
        changes+=1
        if blinds[i] or fabric[i] or u<local*.67:
            discard.extend(indices[i])
        else:
            axis=2 if size[i,2]>.14 else 0
            moving=indices[i][blocks[i,:,axis]<blocks[i,:,axis].mean()]
            pts[moving,1]-=rng.uniform(.12,.46)
            pts[moving,axis]+=rng.uniform(.07,.31)
    if changes:
        mesh.vertices.foreach_set('co',pts.ravel())
    if discard:
        bm=bmesh.new()
        try:
            bm.from_mesh(mesh)
            bm.verts.ensure_lookup_table()
            bmesh.ops.delete(bm,geom=[bm.verts[int(i)] for i in discard],context='VERTS')
            bm.to_mesh(mesh)
        finally:
            bm.free()
    if changes:mesh.update()
    return changes


def _opaque_bays(parts,bounds,ceiling):
    """Sample tall exterior wall stock in blank stretches between windows."""
    x0,x1,y0,y1=bounds
    for owner,ob,pos in parts:
        if ob.type!='MESH' or ob.get('transparency'):continue
        if owner and not any(k in owner.name for k in ('facade','sides')):continue
        for f in ob.data.polygons:
            if f.area<6 or len(f.vertices)!=4 or max(abs(f.normal.x),abs(f.normal.y))<.999:continue
            axis=int(abs(f.normal.y)>.99)
            p=f.center+pos
            lo,hi=(y0,y1) if axis else (x0,x1)
            if min(abs(p[axis]-lo),abs(p[axis]-hi))>1.1:continue
            corners=[ob.data.vertices[i].co+pos for i in f.vertices]
            low,high=min(q.z for q in corners),min(ceiling,max(q.z for q in corners))
            if low<-.4 or high-low<2.1:continue
            out=1 if p[axis]>(lo+hi)/2 else -1
            normal=(0,out) if axis else (out,0)
            a=min(q[1-axis] for q in corners)
            span=max(q[1-axis] for q in corners)-a
            # A solid rectangle can span several bays or several floors.
            m,n=max(1,round(span/4.1)),max(1,round((high-low)/3.5))
            for j in range(n):
                p.z=low+(j+.5)*(high-low)/n
                for i in range(m):
                    p[1-axis]=a+(i+.5)*span/m
                    yield (*p,*normal)


def _record_regions(result,growth,groups,powers,failures):
    import fire_regions
    sources=[]
    for n,(point,heat,parent) in enumerate(growth):
        # Only a window broken by this region can vent it. A scorched
        # solid wall remains an exterior heat source with no opening.
        indices=[i for i,g in enumerate(groups) if g==n]
        if indices:
            idx=min(indices,key=lambda i:sum((failures[7*i+j]-point[j])**2 for j in range(3)))
            sources.extend((*failures[7*idx:7*idx+5],heat,1.))
        else:
            sources.extend((*point,heat,0.))
    result['fire_region_sources']=[float(v) for v in sources]
    result['fire_region_origins']=[float(v) for p,_,_ in growth for v in p[:3]]
    result['fire_region_grades']=[fire_regions.grade(h) for _,h,_ in growth]
    result['fire_region_parents']=[parent for _,_,parent in growth]
    if groups:
        result['fire_groups']=groups
        result['fire_pane_strengths']=powers


def _nearby(ob,pos,regions):
    # Room modules on unaffected storeys should stay shared. Reject obvious
    # misses before decoding vertex arrays or creating material attributes.
    low=min(v[2] for v in ob.bound_box)+pos.z
    high=max(v[2] for v in ob.bound_box)+pos.z
    return [(np.asarray(pos-p,dtype='f'),params) for p,params in regions
            if high>=p.z-2.8 and low<=p.z+1.24*params['rise']]


def variant(base,b):
    if not b['grade']:
        return base
    import fire_regions
    info = b['fire_damage']
    adaptive=info.get('region_model')==1
    if info.get('burnout'):
        import fire_loss
        return fire_loss.variant(base,b)
    seed,strength = info['seed'],info['strength']
    level = info.get('level',b['grade'])
    rng = Random(seed+'/room')
    major = b['grade']==2
    parts = list(_parts(base,'lot' not in b))
    # Decorative dormers have a solid backing. Select occupied floors only.
    ceiling = float('inf')
    if b.get('kind') in ENVELOPE:
        ceiling = SILL+FLOOR*b['rule']['levels']
    panes = _windows(parts,ceiling)
    x,y = info['local_focus']
    nx,ny = info.get('normal',(0,-1))
    # A fire normally enters on a lower floor. Some origins are one or two
    # storeys higher, and the exact aperture follows the seeded arrival side.
    desired = rng.choices([1.7,4.9,8.4],[7,3,1])[0]
    if adaptive:desired=fire_regions.ignition_height(b)
    def cost(pane):
        *_,p,side=pane
        jitter=(Random(f'{seed}/entry/{tuple(p)}').uniform(0,2.2) if adaptive else rng.uniform(0,2.2))
        return (abs(p.x-x)+abs(p.y-y)+1.45*abs(p.z-desired)+4*(side!=bool(nx))+jitter)
    if 'kind' in b:
        from wind import bounds
        x0,x1,y0,y1=bounds(b)
    def pane_normal(p,side):
        if 'kind' not in b:return nx,ny
        if side:return (1 if 2*p.x>x0+x1 else -1),0
        return 0,(1 if 2*p.y>y0+y1 else -1)
    # Allow nearby glazing (within about one room) around a corner.
    # Never move a rear-wall fire to a storefront across the building.
    anchor=None
    possible=panes
    if adaptive:
        possible=[a for a in panes if (a[3].x-x)**2+(a[3].y-y)**2<=5.5**2
                  and sum(k*v for k,v in zip((nx,ny),pane_normal(*a[3:])))>=0]
    if possible:
        *_,p,side=min(possible,key=cost)
        normal=pane_normal(p,side)
        if nx*normal[0]+ny*normal[1]>=0 and (p.x-x)**2+(p.y-y)**2<=5.5**2:
            anchor=p
    if anchor is None:
        normal=nx,ny
        anchor=_wall_anchor(parts,x,y,normal)
        if anchor is None:return base
    nx,ny=normal
    regions=None
    if adaptive:
        exposed=[(*p,*pane_normal(p,side)) for *_,p,side in panes]
        stock=_opaque_bays(parts,(x0,x1,y0,y1),min(ceiling,b['height']+.1))
        # Avoid giving both sides of the same wall independent draws.
        cells={}
        for p in sorted(stock):
            key=(*p[3:],round((p[1] if p[3] else p[0])/2.6),round(p[2]/2.8))
            cells.setdefault(key,p)
        exposed.extend(cells.values())
        growth=fire_regions.grow(b,(*anchor,*normal),exposed)
        regions=[(Vector(point[:3]),fire_regions.parameters(b,point,h)) for point,h,_ in growth]
        if not regions:return base
        params=regions[0][1]
        groups,powers=[],[]
        major=any(props['major'] for _,props in regions)
    else:
        power=max(0.,(strength-.40)/.60)
        width = (2.25+power**1.55*(11.1 if level==3 else 6.1))*rng.uniform(.86,1.15)
        rise = (3.15+power**1.85*(13.8 if level==3 else 6.1))*rng.uniform(.90,1.14)
        if b.get('kind') in ENVELOPE:width*=.79
        angle=info['direction']-b['yaw']
        draft = .19*(nx*sin(angle)-ny*cos(angle))+rng.uniform(-.08,.08)
        params = dict(width=width,rise=rise,draft=draft,major=major,
                      strength=strength,normal=normal,level=level)
    breaks = defaultdict(list)
    apertures=[]
    failures=[]
    if strength>=.48:
        for owner,ob,i,p,side in panes:
            if adaptive:
                group=fire_regions.pane_group((*p,*pane_normal(p,side)),regions,seed)
                if group is None:continue
                groups.append(group)
                powers.append(regions[group][1]['strength'])
            else:
                dx,dy,dz = p-anchor
                lateral=nx*dy-ny*dx-draft*dz
                depth=-(nx*dx+ny*dy)
                limit=Random(f'{seed}/fracture/{tuple(p)}').uniform(.78,1.15)
                # Vertical break-out in contiguous bays, with less reach at
                # higher floors. Sparse thermal fractures on the perimeter.
                distance=((lateral/width)**2+(depth/(1.8+power*5))**2+
                          (max(0,dz)/(.75*rise))**2)
                if dz<=-1.49 or distance>=limit:continue
            breaks[owner,ob].append(i)
            apertures.append(p)
            # The fire can wrap a corner. Measure the actual panel here,
            # before _break replaces its polygon with retained jagged edges.
            face=ob.data.polygons[i]
            coords=[ob.data.vertices[k].co[int(side)] for k in face.vertices]
            failures.extend((*p,*pane_normal(p,side),max(coords)-min(coords),face.area))
    edits = defaultdict(dict)
    nfaces = nlights = nframe = 0
    for owner,ob,pos in parts:
        offset = np.array(pos-anchor,dtype=np.float32)
        if ob.type=='LIGHT':
            if adaptive:
                failed=any(props['strength']>=.50 and
                           np.linalg.norm(_fields(np.asarray(pos-p)[None,:],**props)[0])<1.26
                           for p,props in regions)
            else:
                room,_ = _fields(offset[None,:],**params)
                failed=np.linalg.norm(room)<1.26 or (strength>.90 and abs(offset[2])<rise*.73)
            if failed:
                edits[owner][ob] = None
                nlights += 1
        elif ob.type=='MESH':
            if (owner,ob) in breaks:
                edits[owner][ob] = _break(ob,breaks[owner,ob],seed)
            # A single mesh can span several floors with its origin at street
            # level. Use the face extents in _burn to test the actual storey.
            elif not ob.get('transparency'):
                fields=_nearby(ob,pos,regions) if adaptive else [(offset,params)]
                if not fields:continue
                clone,count = _burn(ob,*fields[0],fields)
                if clone:
                    if major and ((owner and 'facade' in owner.name) or
                                  (not owner and b.get('kind') in ('school','market','clinic','diner','workshop'))):
                        nframe+=_heat_distortion(clone.data,pos,apertures,strength,seed,powers if adaptive else None)
                    edits[owner][ob] = clone
                    nfaces += count

    result = bpy.data.collections.new('Fire '+b['id'])
    for key in base.keys():
        result[key] = base[key]
    result['fire_focus'] = list(anchor)
    result['fire_normal'] = normal
    if breaks:
        # Broad heat at a blank wall may still break glazing nearby. Smoke
        # and exterior radiation must originate at a real failed opening.
        nearest=min(range(len(apertures)),key=lambda i:(apertures[i]-anchor).length_squared)
        result['fire_focus']=result['fire_vent']=list(apertures[nearest])
        result['fire_normal']=failures[7*nearest+3:7*nearest+5]
        result['fire_openings'] = [v for p in apertures for v in p]
        result['fire_failed_glazing'] = failures
    if adaptive:_record_regions(result,growth,groups,powers,failures)
    result['fire_panes'] = sum(map(len,breaks.values()))
    result['fire_scorched'] = nfaces
    result['fire_lights_off'] = nlights
    result['fire_frame_changes'] = nframe
    direct = edits.get(None,{})
    for owner in base.objects:
        if owner in edits:
            obj = owner.copy()
            dest = obj.instance_collection = bpy.data.collections.new('Fire module '+b['id'])
            for k in owner.instance_collection.keys():dest[k]=owner.instance_collection[k]
            result.objects.link(obj)
            for child in owner.instance_collection.objects:
                target = edits[owner].get(child,child)
                if target is not None:
                    dest.objects.link(target)
            if (major or adaptive) and 'lot' in b:
                import fire_rooms
                n=fire_rooms.tenant(dest,owner,anchor,params,seed,regions=regions)
                result['fire_consumed_parts']=result.get('fire_consumed_parts',0)+n
        else:
            obj = direct.get(owner,owner)
            if obj is not None:
                result.objects.link(obj)
    if adaptive or (major and 'lot' not in b):
        import fire_rooms
        fire_rooms.apply(result,b,anchor,normal,params,regions=regions)
    if (adaptive or major) and b.get('kind') in ENVELOPE:
        import fire_roofs
        fire_roofs.apply(result,b,anchor,normal,params,regions=regions)
    return result

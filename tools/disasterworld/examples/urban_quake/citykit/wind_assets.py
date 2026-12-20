"""Local wind failure of existing components in the fixed Blender packs.

Panels are in parcel axes, with urban modules stacked by translation. Only
the selected mesh and its chain of instances are copied. The remaining floors,
furniture, parking and vegetation can still use the library geometry.
"""
from collections import defaultdict
from math import cos, sin
from random import Random

import bmesh
import bpy
from mathutils import Vector
import geo
from flood_buildings import floor_depth


def _face(bm, points, material):
    face = bm.faces.new([bm.verts.new(p) for p in points])
    face.material_index = material


def _shatter(bm, face, rng, edge, weathered=None, *, severity=0):
    """Keep jagged remnants attached along the glazing rebates."""
    points = [v.co.copy() for v in face.verts]
    mat = face.material_index
    normal = face.normal.copy()
    bm.faces.remove(face)
    # Follow opposite edges of the actual aperture, including narrow
    # transoms. Never add a shard beyond the original glass boundary.
    start = rng.randrange(2)
    for i in (start, start+2):
        a, b, c, d = points[i:]+points[:i]
        if rng.random() < (.09 if weathered is not None else .23):
            continue
        n = rng.randint(5, 11)
        bias = rng.random()
        for j in range(n+1):
            u = (j + (rng.uniform(-.34,.34) if 0 < j < n else 0))/n
            sill = a.lerp(b, u)
            v = rng.uniform(.018,.4) * (1-.83*abs(u-bias))
            if severity:
                # Light hits leave longer shards still caught in the rebates.
                v=min(.46,v*(0.,1.6,1.,.48)[severity])
            tip = sill.lerp(d.lerp(c,u), v)
            if j:
                # A few facets still caught against the frame catch the sky.
                # The torn edge and its fractures remain attached to the pane.
                frost=weathered is not None and rng.random()<.29
                _face(bm, [base,sill,tip,last], weathered if frost else mat)
                _face(bm, [last,tip,tip+normal*.009,last+normal*.009], edge)
                if weathered is not None and rng.random()<.51:
                    step=normal*.002
                    _face(bm,[last+step,sill+step,sill.lerp(base,.04)+step],edge)
            last, base = tip, sill


def _curl(bm, rng, p, q, left, right, normal, mat):
    """Small flexible remnants, nailed at the root with a ragged free lip."""
    start = rng.uniform(.01,.37)
    stop = rng.uniform(start+.24,.98)
    reach = rng.uniform(.10,.31)
    lift = rng.uniform(.13,.38)
    for i in range(5):
        t = start + (stop-start)*i/4
        root = left.lerp(right,t)
        across = p.lerp(q,t)-root
        length = min(reach,across.length*.85) * rng.uniform(.43,1.)
        if i in (0,4):
            length *= .46
        path = across.normalized()*length
        bend = root + path*.64 + normal*(length*.039)
        tip = root + path + normal*(length*lift)
        if i:
            _face(bm, [prev_bend,bend,root,prev_root], mat)
            _face(bm, [prev_tip,tip,bend,prev_bend], mat)
        prev_root,prev_bend,prev_tip = root,bend,tip


def _strip(bm, face, rng, edge, felt, strength, tornado, corner):
    """Peel irregular courses of a pitched shingle surface, exposing felt."""
    corners = [v.co.copy() for v in face.verts]
    a, b, c, d = corners[edge:]+corners[:edge]
    n = max(7, round((a-b).length / .52))
    normal = face.normal.copy()
    mat = face.material_index
    bm.faces.remove(face)
    center = rng.uniform(.18, .82)
    span = rng.uniform(.13,.27) * (.8+.6*strength)
    if tornado:
        # Shear drives the loss diagonally back from the exposed edge.
        span = rng.uniform(.28, .43) * (.76+.56*strength)
        skew = rng.uniform(-.36, .36)
        if corner is not None:
            center = rng.uniform(.13,.31) if (a-corner).length < (b-corner).length else rng.uniform(.69,.87)
    v = 0.
    for i in range(n):
        u, v = v, (i+1+rng.uniform(-.27,.27))/n if i+1<n else 1.
        p, q = a.lerp(b,u), a.lerp(b,v)
        r, s = d.lerp(c,v), d.lerp(c,u)
        distance = abs(.5*(u+v)-center)/span
        if distance > 1:
            _face(bm, [p,q,r,s], mat)
            continue
        loss = min(.78, (.19+.5*strength)*rng.uniform(.56,1.)*(1-.73*distance))
        if tornado:
            offset = (.5*(u+v)-center)/span
            loss = min(.96, (.28+.79*strength)*rng.uniform(.71,1.)*(1-.50*distance+skew*offset))
        left, right = p.lerp(s,loss), q.lerp(r,loss)
        _face(bm, [p,q,right,left], felt)
        _face(bm, [left,right,r,s], mat)
        if rng.random() < .47:
            _curl(bm,rng,p,q,left,right,normal,mat)
    return a.lerp(b,center)


def _fold(bm, face, rng, wind, strength, tornado, corner):
    """Bend a real thin parapet coping, preserving its thickness and fixed end."""
    vertices = set(face.verts)
    for e in face.edges:
        for f in e.link_faces:
            vertices.update(f.verts)
    vertices = sorted(vertices, key=lambda v: v.index)
    if len(vertices) != 8 or any(len(v.link_faces)!=3 for v in vertices):
        return None
    axis = max((e.calc_length(), e.index, e) for e in face.edges)[2]
    along = (axis.verts[1].co-axis.verts[0].co).normalized()
    center = sum((v.co for v in vertices), Vector()) / 8
    if along.dot(wind if corner is None else center-corner)>0:
        along.negate()
    length = axis.calc_length()
    end = center + along*(length/2)
    run = min(length*.48, rng.uniform(.86,1.94)*(.7+.55*strength))
    if tornado:
        run = min(length*.63, rng.uniform(1.4,2.9)*(.68+.58*strength))
    start = end-along*run
    # A short terminal piece tears off and can be deposited downwind.
    run -= min(run*.35, rng.uniform(.21,.69))
    angle = rng.uniform(.51,1.26) * (.48+.58*strength)
    if tornado:
        # A longer tongue loses its tip and rolls back at the second crease.
        run *= rng.uniform(.55,.86)
        angle = rng.uniform(.65,1.12)*(.68+.54*strength)
    # The two cross sections at each side of a bend meet. No detached
    # plank is added, and the cap cannot remain intact underneath it.
    fixed = [v for v in vertices if (v.co-center).dot(along)<0]
    side = Vector((-along.y,along.x,0))
    cross = [(side.dot(v.co-center), v.co.z-center.z) for v in fixed]
    cross.sort(key=lambda p: (p[1]>0, p[0] if p[1]<0 else -p[0]))
    def ring(point, theta):
        up = Vector((0,0,cos(theta))) - along*sin(theta)
        return [point+side*w+up*z for w,z in cross]
    mat = face.material_index
    bmesh.ops.delete(bm,geom=list(vertices),context='VERTS')
    first = ring(end-along*length, 0)
    _face(bm, reversed(first), mat)
    if tornado:
        bend = start+along*(.58*run*cos(angle))+Vector((0,0,.58*run*sin(angle)))
        tip = angle+rng.uniform(.58,1.25)
        end = bend+along*(.42*run*cos(tip))+Vector((0,0,.42*run*sin(tip)))
        sections = ((start,0), (bend,(angle+tip)*.5), (end,tip))
    else:
        sections = ((start,0), (start+along*run*cos(angle)+Vector((0,0,run*sin(angle))),angle))
    for pivot, tilt in sections:
        last = ring(pivot, tilt)
        for i in range(4):
            _face(bm, [first[i-1],first[i],last[i],last[i-1]],mat)
        first = last
    _face(bm, first, mat)
    return start


def _roof(ob, wind, urban, mid_y):
    """Return actual eligible pitched panels or thin top caps only."""
    mesh = ob.data
    shingle = {i for i,m in enumerate(mesh.materials) if 'shingles' in m.name.lower()}
    zinc = {i for i,m in enumerate(mesh.materials) if m.name.split('.')[0]=='zinc'}
    if not urban and not (shingle or zinc):
        return
    for f in mesh.polygons:
        mat = f.material_index
        if not urban and mat not in shingle and mat not in zinc:
            continue
        if len(f.vertices)!=4 or f.normal.z < .5:
            continue
        pts = [mesh.vertices[i].co for i in f.vertices]
        if mat in shingle and f.area > 9:
            for i, p in enumerate(pts):
                q = pts[(i+1)%4]
                out = (q-p).cross(f.normal).normalized()
                score = -wind.dot(out) + min(1., f.area/70)
                yield 'shingles', score, f.index, i
        elif f.normal.z>.999 and (.70<f.center.z<.76 if urban else f.center.z>3):
            short, long = sorted(((pts[0]-pts[1]).length,(pts[1]-pts[2]).length))
            if .24 < short < .39 and long>3:
                # All frontages face -Y. Side caps sit either side of x=0.
                x,y,_=f.center
                if abs(pts[0].x-pts[1].x)+abs(pts[1].x-pts[2].x)>3:
                    score = wind.y if y < mid_y else -wind.y
                else:
                    score = -wind.x if x>0 else wind.x
                yield 'flashing', score, f.index, None


def _focus(near, rng, track):
    """Keep a choice of floors and bays close to the track probe."""
    if track is not None:
        gaps = [(p[2].to_2d()-track).length for p in near]
        cutoff = min(gaps)+2.5
        near = [p for p,gap in zip(near,gaps) if gap<=cutoff]
    return rng.choice(near)


def _wrap(near, panes, rng, radius, track):
    """Follow a gust around one corner onto the adjoining elevation."""
    def normal(pane):
        key, index = pane[:2]
        return key[1].data.polygons[index].normal

    primary = _focus(near,rng,track)
    n = normal(primary)
    tangent = Vector((-n.y,n.x,0)) * rng.choice((-1,1))
    front = [p for p in near if normal(p).dot(n)>.8]
    if track is not None:
        span = [p[2].dot(tangent) for p in front]
        mid = (min(span)+max(span))*.5
        if track.dot(tangent.to_2d()) < mid+rng.uniform(-1.3,1.3):
            tangent.negate()
    side = [p for p in panes if normal(p).dot(tangent)>.8]
    if not side:
        return near, [primary[2]]
    first = primary[2]
    if track is None:
        outer = max(p[2].dot(tangent) for p in front)
        first = rng.choice([p for p in front if outer-p[2].dot(tangent)<radius*.4])[2]
    second = min(side, key=lambda p:(p[2]-first).length)[2]
    if (first-second).length>1.4*radius:
        return front, [first]
    return front+side, [first,second]


def _adjacent(roofs, primary, rng, track):
    """Locate a second real panel sharing a hip, ridge or parapet corner."""
    kind,_,key,idx,_ = primary
    mesh = key[1].data
    points = [mesh.vertices[i].co for i in mesh.polygons[idx].vertices]
    nearby = []
    for material,score,owner,j,edge in roofs:
        if material!=kind or owner!=key or j==idx:
            continue
        verts = mesh.polygons[j].vertices
        if edge is not None:
            verts = (verts[edge],verts[(edge+1)%4])
        for p in points:
            distance = min((mesh.vertices[i].co-p).length for i in verts)
            if distance<.6:
                bias = .075*(track-p.to_2d()).length if track is not None else 0
                nearby.append((score-distance-bias+rng.uniform(-.2,.2),j,edge,p.copy()))
    return max(nearby,key=lambda x:x[0]) if nearby else None


def _glazing(panes, damage, grade, track, urban):
    """Grow ragged groups of pane failures from persistent impact centres."""
    windward=[p for p in panes if p[-1]>.08]
    if not windward:return []
    rng=Random(damage['seed']+'/apertures')
    level=damage.get('level',grade)
    strength=damage['strength']
    tornado=damage['event']=='tornado'
    eligible=max(p[-1] for p in windward)*.78
    near=[p for p in windward if p[-1]>=eligible]
    anchor=_focus(near,rng,track)
    point=anchor[2]
    # Each additional cluster originates at another actual glazed opening.
    # Offset vertical reach from lateral reach to avoid perfect circles.
    expansion=(0,1.,1.95,3.05)[level]
    radius=(1.35+3.35*strength)*expansion*(1.18 if tornado else 1)
    radius*=rng.uniform(.88,1.13)*(1 if urban else .73)
    if grade==1:radius=min(radius,4.2+max(0.,strength-.44)*10.)
    foci=[(point,radius)]
    if grade==2:
        candidates=sorted(near,key=lambda p:-(p[2]-point).length)
        if candidates:
            other=rng.choice(candidates[:max(1,len(candidates)//3)])
            foci.append((other[2],radius*(.44 if level<3 else .76)))
        if level>=3:
            adjacent=[p for p in windward if p[-1]<eligible]
            if adjacent:
                second=min(adjacent,key=lambda p:(p[2]-point).length)
                foci.append((second[2],radius*.76))
    if tornado and grade==2:
        _,centres=_wrap(near,panes,Random(damage['seed']+'/corner'),radius,track)
        foci.extend((p,radius*.7) for p in centres)
    broken=[]
    for key,idx,p,incidence in panes:
        if incidence<=.08 and not (tornado and grade==2):continue
        dist=min(((p.x-q.x)**2+(p.y-q.y)**2+1.45*(p.z-q.z)**2)**.5/r for q,r in foci)
        if dist>1.22:continue
        r=Random(f"{damage['seed']}/pane/{p.x:.3f}/{p.y:.3f}/{p.z:.3f}")
        if dist<.12 or r.random()<.985-.72*dist**1.35:
            broken.append((key,idx,p))
    # Start provenance at the same focal aperture at every level.
    return sorted(broken,key=lambda q:(q[2]-point).length)


def _is_lit(m):
    if not m or not m.use_nodes:return False
    return any(n.type=='BSDF_PRINCIPLED' and n.inputs['Emission Strength'].default_value>0
               for n in m.node_tree.nodes)


def _blackout(result, b, broken):
    """Isolate circuits on breached floors, retaining fixtures and unhit rooms."""
    # The feed enters at grade. Flooding the switchgear interrupts the
    # whole structure even if this facade is sheltered from the wind.
    # Model a service interruption separately from first water ingress.
    # A raised terrace and a low shop can stand in the same amount of
    # water at the foundation with different depths over the occupied floor.
    flooded=floor_depth(b)>.10
    if flooded:result['flood_power_off']=True
    if not flooded and not broken:return
    from math import floor
    floors={floor((p.z+.02)/3.6) for p in broken}
    if not flooded and b['grade']==1 and len(broken)<2:return
    # Material overrides belong only to the local object instance. Heavy
    # furniture and structural geometry remain shared with the intact pack.
    off=geo.getmat('#78766c')
    disconnected=0
    for obj in list(result.objects):
        if obj.instance_collection:
            if not flooded and round(obj.location.z/3.6) not in floors:continue
            children=list(obj.instance_collection.objects)
        else:children=[obj]
        changes={}
        for child in children:
            if child.type=='LIGHT':
                changes[child]=None
                disconnected+=1
            elif child.type=='MESH':
                slots=[i for i,s in enumerate(child.material_slots) if _is_lit(s.material)]
                if not slots:continue
                replacement=child.copy()
                for i in slots:
                    slot=replacement.material_slots[i]
                    slot.link='OBJECT'
                    slot.material=off
                changes[child]=replacement
        if not changes:continue
        result.objects.unlink(obj)
        if obj.instance_collection:
            clone=obj.copy()
            dest=clone.instance_collection=bpy.data.collections.new('Unpowered '+b['id'])
            for key in obj.instance_collection.keys():dest[key]=obj.instance_collection[key]
            for child in children:
                target=changes.get(child,child)
                if target is not None:dest.objects.link(target)
            result.objects.link(clone)
        elif changes[obj] is not None:result.objects.link(changes[obj])
    result['wind_lights_off']=disconnected


def _inward_glass(result, b, broken):
    """Batch glass splinters just inside breached street windows on real slabs."""
    floors={}
    for o in result.objects:
        if o.instance_collection and o.name.startswith('L') and 'floor' in o.name:
            span=max((abs(c[0]) for child in o.instance_collection.objects
                      if child.type=='MESH' for c in child.bound_box),default=0)
            floors[round(o.location.z/3.6)]=(o.location.z,span)
    vertices,faces,slots=[],[],[]
    for p in broken:
        if abs(p.y+7)>1.1:continue
        z,half=floors.get(int(p.z/3.6),(0.,0.))
        if half<1:continue
        r=Random(f"{b['wind_damage']['seed']}/inward/{p.x:.3f}/{p.z:.3f}")
        for _ in range(r.randint(12,27)):
            d=.29+r.random()**1.55*(1.3+2.4*b['hazard']['wind'])
            x=p.x+r.gauss(0,.35+.19*d)
            if abs(x)>half-.24:continue
            a=r.uniform(0,6.283)
            size=.023+.143*r.random()**3
            u,v=size*cos(a),size*sin(a)
            i=len(vertices)
            for j,(dx,dy) in enumerate(((1,0),(-.56,.53),(-.29,-.37))):
                vertices.append((x+dx*u-dy*v,d-7+dx*v+dy*u,z+.007+(.06*size if j==1 else 0)))
            faces.append((i,i+1,i+2))
            slots.append(r.randrange(2))
    if not faces:return
    mesh=bpy.data.meshes.new('Inward glass')
    mesh.from_pydata(vertices,[],faces)
    for m in ('#b5cdd1','crazed safety glass'):mesh.materials.append(geo.getmat(m))
    mesh.polygons.foreach_set('material_index',slots)
    mesh.update()
    result.objects.link(bpy.data.objects.new(mesh.name,mesh))
    result['indoor_shards']=len(faces)


def variant(base, b):
    if not b['grade']:
        if floor_depth(b)>0.:
            isolated=base.copy()
            isolated.name='Flooded '+b['id']
            _blackout(isolated,b,[])
            return isolated
        return base
    damage = b['wind_damage']
    seed, strength = damage['seed'], damage['strength']
    adaptive = damage.get('region_model')==1
    tornado = damage.get('event')=='tornado'
    probe = b.get('hazard',{}).get('track_point_local')
    track = Vector(probe) if tornado and probe is not None else None
    wrap = tornado and b['grade']==2 and strength>=.55
    angle = damage['direction'] - b['yaw']
    wind = Vector((cos(angle),sin(angle),0))
    urban = 'lot' not in b
    # Suburban parcel origins are on the street. Urban origins lie seven
    # metres behind the front wall. Ground elevations have no bearing on yaw.
    mid_y = 5. if urban else sin(b['yaw'])*(b['origin'][0]-b['x']) + cos(b['yaw'])*(b['y']-b['origin'][1]) + b['depth']/2
    import wind_roofs
    pitched=wind_roofs.supports(b)
    panes, shells = [], []
    for owner in base.objects:
        if urban and not (owner.name.startswith('Roofline') or
                          owner.name.startswith('L') and ('sides' in owner.name or 'facade' in owner.name)):
            continue
        objects = owner.instance_collection.objects if urban and owner.instance_collection else [owner]
        for ob in objects:
            if ob.type!='MESH':
                continue
            key = (owner if urban else None, ob)
            if ob.get('transparency'):
                for f in ob.data.polygons:
                    incidence = -wind.dot(f.normal)
                    if (adaptive or wrap or incidence > .08) and abs(f.normal.z)<.05 and len(f.vertices)==4 and f.area>.16:
                        center = f.center + owner.location
                        if urban:center+=ob.location
                        panes.append((key, f.index, center, incidence))
            elif not urban or owner.name.startswith('Roofline'):
                shells.append(key)

    edits = defaultdict(list)
    broken = []
    severity = {}
    if adaptive:
        import wind_regions
        from wind import bounds
        x0,x1,y0,y1=bounds(b)
        samples=[]
        for key,idx,p,_ in panes:
            # Some panes in the single-sided asset packs use reversed winding.
            normal=key[1].data.polygons[idx].normal
            nx,ny=((1 if p.x>(x0+x1)/2 else -1,0) if abs(normal.x)>.7 else
                   (0,1 if p.y>(y0+y1)/2 else -1))
            samples.append((*p,nx,ny))
        members,anchors=wind_regions.windows(b,samples)
        for i,group,grade in members:
            key,idx,point,_=panes[i]
            edits[key].append((idx,'glass',None))
            severity[key,idx]=grade
            broken.append(point)
    else:
        for key,idx,point in _glazing(panes,damage,b['grade'],track,urban):
            edits[key].append((idx,'glass',None))
            broken.append(point)
    # A backing wind can hit a blank shop wall. Lift a small section of
    # exposed roof instead of punching through glass on the sheltered side.
    roofs = []
    uplift = adaptive and Random(seed+'/edge-lift').random()<max(0.,(strength-.26)*1.62)
    if not pitched and (b['grade']==2 or not broken or uplift):
        if b['grade']==1:
            strength *= .33
        for key in shells:
            for kind,score,idx,edge in _roof(key[1], wind, urban, mid_y):
                if track is not None and not adaptive:
                    mesh = key[1].data
                    panel = mesh.polygons[idx]
                    midpoint = panel.center
                    if edge is not None:
                        a,b_end = panel.vertices[edge],panel.vertices[(edge+1)%4]
                        midpoint = mesh.vertices[a].co.lerp(mesh.vertices[b_end].co,.5)
                    score -= .055*(midpoint.to_2d()-track).length
                roofs.append((kind, score, key, idx, edge))
    corner = track.to_3d() if track is not None else None
    if roofs and adaptive:
        for (kind,_,key,idx,edge),grade in wind_regions.roof_edges(b,roofs):
            edits[key].append((idx,kind,edge))
            severity[key,idx]=grade
    elif roofs:
        rng = Random(f'{seed}/roof')
        primary = max(roofs,key=lambda r:(r[0]=='shingles',r[1]+rng.uniform(-.26,.26)))
        kind,_,key,idx,edge = primary
        edits[key].append((idx,kind,edge))
        if wrap and strength>=.68:
            other = _adjacent(roofs,primary,rng,track)
            if other:
                _,idx,edge,corner = other
                edits[key].append((idx,kind,edge))

    result = bpy.data.collections.new('Wind ' + b['id'])
    for key in base.keys():
        result[key] = base[key]
    if adaptive and anchors:
        result['wind_region_origins']=[v for i,_ in anchors for v in samples[i][:3]]
        result['wind_region_grades']=[g for _,g in anchors]
        result['wind_groups']=[n for _,n,_ in members]
        result['wind_severities']=[g for _,_,g in members]
    result['wind_panes'] = len(broken)
    if broken:
        result['wind_points'] = [float(v) for point in broken for v in point]
    result['wind_roof'] = ''
    roof_points = []
    roof_grades = []
    parents = {owner for owner,_ in edits}
    for owner in base.objects:
        if urban and owner in parents:
            clone = owner.copy()
            clone.instance_collection = bpy.data.collections.new('Wind module ' + b['id'])
            result.objects.link(clone)
            dest = clone.instance_collection
            objects = owner.instance_collection.objects
        elif urban:
            result.objects.link(owner)
            continue
        else:
            dest, objects = result, [owner]
        for ob in objects:
            changes = edits.get((owner if urban else None, ob))
            if not changes:
                dest.objects.link(ob)
                continue
            edited = ob.copy()
            edited.data = mesh = ob.data.copy()
            dest.objects.link(edited)
            bm = bmesh.new()
            try:
                bm.from_mesh(mesh)
                bm.faces.ensure_lookup_table()
                faces = [(bm.faces[i],kind,edge,severity.get(((owner if urban else None,ob),i),0))
                         for i,kind,edge in changes]
                mat = len(mesh.materials)
                if ob.get('transparency'):
                    mesh.materials.append(geo.getmat('#b5cdd1'))
                    geo.material('crazed safety glass','#779499',.21,.36,noise=.34,scale=78)
                    mesh.materials.append(geo.getmat('crazed safety glass'))
                elif changes[0][1]=='shingles':
                    from finishes import courses
                    courses('roofing felt','#332f2d','#534d47',5.8,.94,.009,(1,1,1),.32,.91)
                    mesh.materials.append(geo.getmat('roofing felt'))
                for face,kind,edge,grade in faces:
                    power = strength if not grade else min(1.,strength*(0.,.42,.88,1.26)[grade])
                    rng = Random(f"{seed}/{kind}/{face.index}/{tuple(owner.location)}")
                    if kind=='glass':
                        _shatter(bm, face, rng, mat, mat+1, severity=grade)
                    elif kind=='shingles':
                        point = _strip(bm,face,rng,edge,mat,power,tornado,corner)
                    else:
                        point = _fold(bm,face,rng,wind,power,tornado,corner)
                    if kind!='glass' and point is not None:
                        result['wind_roof'] = kind
                        roof_points.extend(point+owner.location)
                        roof_grades.append(grade)
                bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
                bm.normal_update()
                bm.to_mesh(mesh)
                mesh.update()
            finally:
                bm.free()
    if roof_points:
        result['roof_origin'] = roof_points[:3]
        result['roof_points'] = roof_points
        if adaptive:result['wind_roof_severities']=roof_grades
    if pitched:
        wind_roofs.apply(result,b)
        if adaptive and tornado:
            points=result.get('wind_points',())
            broken=[Vector(points[i:i+3]) for i in range(0,len(points),3)]
    if urban:
        import wind_envelope
        wind_envelope.apply(result,b)
        if broken and adaptive:
            import wind_rooms
            wind_rooms.inward_glass(result,b)
        elif broken:_inward_glass(result,b,broken)
    _blackout(result,b,broken)
    if urban and broken:
        import wind_rooms
        wind_rooms.apply(result,b)
    return result

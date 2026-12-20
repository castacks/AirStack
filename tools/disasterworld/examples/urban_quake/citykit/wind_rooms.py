"""Move loose fittings from intact urban room packs at breached apertures.

The packs batch one mesh per room. The emitter in interiors.py and fitout.py
appends complete solids in order. Use their connected vertex runs to identify
sets of solids that must move together, without rebuilding the room.
"""
from collections import defaultdict
from math import atan2, cos, hypot, pi, sin
from random import Random

import bpy
import numpy as np
from mathutils import Euler


def _contents(mesh,xyz):
    # Each edge crosses the cuts between its endpoints. Only split at cuts
    # with zero crossings so a match can never tear a mesh in half.
    edges=np.empty((len(mesh.edges),2),dtype='i')
    mesh.edges.foreach_get('vertices',edges.ravel())
    edges.sort(axis=1)
    n=len(xyz)
    cuts=np.bincount(edges[:,0],minlength=n)-np.bincount(edges[:,1],minlength=n)
    starts=np.r_[0,np.flatnonzero(np.cumsum(cuts)==0)+1]
    sizes=np.diff(starts)
    def match(*parts):
        if len(sizes)<len(parts):return
        spans=np.lib.stride_tricks.sliding_window_view(sizes,len(parts))
        for i in np.flatnonzero(np.all(spans==parts,axis=1)):
            yield int(starts[i]),int(starts[i+len(parts)])
    # Indoor chairs have four tubular feet, two braces, a padded seat, a
    # curved backrest and two steel pins. Include every pin in the fall.
    for i,j in match(*([14,14,14,14,14,12]*2),60,36,12,12):
        yield 'chair',i,j
    for i,j in match(60):
        # Thick throw pillows, distinct from attached sofa seats and backs.
        q=xyz[i:j]
        width=np.linalg.norm(q[2]-q[3])/.93
        depth=np.linalg.norm(q[5]-q[6])/.93
        if any(abs(width-w)<.001 and abs(depth-d)<.001
               for w,d in ((.3376,.0476),(.953,.337),(.572,.135))):
            yield 'pillow',i,j
    for i,j in match(36,36,32,*([8,11]*16)):
        if xyz[i,2]<1.35:yield 'plant',i,j   # never drop hanging pots
    for i,j in match(20,20,*([10]*7)):
        if abs(xyz[i+10,2]-xyz[i,2]-.094)<.0001:yield 'cup',i,j
    for i,j in match(24,24,44):
        if abs(xyz[i+70,2]-.766)<.001:yield 'table',i,j
    for i,j in match(24,24,48):
        if abs(xyz[i+72,2]-.76)<.001:yield 'table',i,j
    for i,j in match(36,48):
        if abs(xyz[i+60,2]-.438)<.001:yield 'coffee',i,j

    # Original rectangular stock, equipment and school furniture. Dimensions
    # are measured on the source, preserving rotated shelves and screens.
    boxes=np.flatnonzero(sizes==8)
    ix=starts[boxes]
    def span(k):return np.linalg.norm(xyz[ix+k]-xyz[ix],axis=1)
    w,d,h=span(1),span(3),span(4)
    def find(a,b,c=None):
        hit=(abs(w-a)<.0001)&(abs(d-b)<.0001)
        if c is not None:hit &= abs(h-c)<.0001
        return boxes[hit]
    def solid(k,count):
        return k+count<=len(sizes) and starts[k+count]-starts[k]==8*count and np.all(sizes[k:k+count]==8)
    for k in find(.3,.17,.036):
        if solid(k,16) and k+16<len(sizes) and sizes[k+16]==26:
            yield 'monitor',starts[k],starts[k+10]
            yield 'keys',starts[k+10],starts[k+17]
    for k in find(1.409,.773,.07):
        if solid(k,9):yield 'desk',starts[k],starts[k+9]
    for k in find(.496,.489,.074):
        if solid(k,6):yield 'chair',starts[k],starts[k+6]
    for k in find(.62,.54):
        if solid(k,3) and .24<xyz[starts[k]+4,2]-xyz[starts[k],2]<.47:
            yield 'carton',starts[k],starts[k+3]
    # Keep paired library volumes together. Removing a lower book alone
    # would suspend the upper one above the desk.
    stack=set(find(.295,.216,.048))
    for k in sorted(stack):
        if k+1 in stack and xyz[starts[k+1],2]>xyz[starts[k],2]+.045:
            yield 'pair',starts[k],starts[k+2]
    for dims in ((.253,.26,.29),(.254,.329,.045),
                 (.23,.3,.034),(.34,.454,.025),(.211,.3,.016)):
        for k in find(*dims):
            yield 'carton' if dims[2]>.1 else 'book',starts[k],starts[k+1]
    # A brass spine label belongs to the same book, even after it falls.
    labels=set(boxes[(abs(d-.008)<.0001)&(abs(h-.017)<.0001)])
    for k in boxes[(w<.099)&(w>.031)&(abs(d-.208)<.0001)&(h>.17)&(h<.32)]:
        yield 'book',starts[k],starts[k+2 if k+1 in labels else k+1]


def _inlet(p):
    x,y,z=p
    if abs(y+7)<1.25:return 0.,1.
    if abs(y-17)<.55:return 0.,-1.
    return (-1.,0.) if x>0 else (1.,0.)


def _reach(x,y,p):
    # The front rooms, rear rooms and service annex are separated by walls.
    # Side breaches only reach the same bay. A central door can hit either.
    a,b,_=p
    u,v=_inlet(p)
    along=(x-a)*u+(y-b)*v
    across=abs((x-a)*v-(y-b)*u)
    if along<0 or a*x<0 and abs(a)>1.5:return 99.
    if ((y<.9)!=(b<.9) or (y<7)!=(b<7)):return 99.
    return hypot(along,across*1.43)


def _landing(q,kind,p,force,rng,bounds,blocked,bend=0.,plates=None):
    """Try downwind landings first, then deflections around fixed furniture."""
    low,high=q.min(axis=0),q.max(axis=0)
    centre=(low+high)*.5
    x,y=centre[:2]
    u,v=_inlet(p)
    heading=atan2(v,u)+bend
    # For a pedestal the base and the lip of the tabletop both touch down.
    tilt={'table':1.16,'coffee':.86,'desk':pi/2,'book':0 if high[2]-low[2]<.09 else pi/2,
          'keys':0,'pair':0}.get(kind,pi/2)
    points=q-centre
    # The classroom desk tips across its short side. Books lie on a cover.
    if kind=='desk':spin=pi/2
    elif kind=='chair' and len(q)==284:
        dx,dy=q[224:260,:2].mean(axis=0)-q[164:224,:2].mean(axis=0)
        spin=atan2(dy,dx)
    elif kind=='book' and tilt or kind in ('chair','monitor','carton'):
        spin=atan2(q[1,1]-q[0,1],q[1,0]-q[0,0])+(0 if kind=='book' else pi/2)
    else:spin=rng.uniform(-pi,pi)
    points=points@np.array(Euler((0,0,-spin)).to_matrix()).T
    points=points@np.array(Euler((0,tilt,0)).to_matrix()).T
    # Soft foliage bends against the slab. A pot never balances on a leaf.
    base=points[:104,2].min() if kind=='plant' else points[:,2].min()
    points[:,2]=np.maximum(0,points[:,2]-base)+.005
    # A dropped cover curls up from the floor where it struck the slab.
    if kind=='book' and not tilt:
        points[1:3,2]+=.019
        points[5:7,2]+=.019
    xmin,xmax,ymin,ymax=bounds
    reach=(.56+force*1.9)*(.65 if kind in ('desk','table') else 1)
    for trial in range(18):
        spread=1+trial*.22
        # When outflow meets a wall, try a shorter slide toward the opening
        # rather than letting a later draw reverse the transport direction.
        if plates is not None:spread=min(2.,spread)
        angle=heading+rng.uniform(-.55,.55)*spread
        distance=reach*rng.uniform(.31,1.19)
        if plates is not None and trial>=8:distance*=.4
        target=points@np.array(Euler((0,0,angle+rng.uniform(-.59,.59))).to_matrix()).T
        target[:,0]+=x+distance*cos(angle)
        target[:,1]+=y+distance*sin(angle)
        a,b=target[:,:2].min(axis=0)
        c,d=target[:,:2].max(axis=0)
        if a<xmin or c>xmax or b<ymin or d>ymax:continue
        if plates is not None and not any(x1<=a and c<=x2 and y1<=b and d<=y2
                                          for x1,x2,y1,y2,_ in plates):continue
        area=blocked[int((a+24)*9):int((c+24)*9)+1,int((b+9)*9):int((d+9)*9)+1]
        if area.any():continue
        area[:]=True
        return target


def _dampen(mesh,moved):
    """Darken just the wet contents, preserving shared original finishes."""
    import geo
    loops=np.empty(len(mesh.loops),'i')
    mesh.loops.foreach_get('vertex_index',loops)
    starts=np.empty(len(mesh.polygons),'i')
    mesh.polygons.foreach_get('loop_start',starts)
    slots=np.empty_like(starts)
    mesh.polygons.foreach_get('material_index',slots)
    wet=moved[loops[starts]]
    for i in np.unique(slots[wet]):
        mat=mesh.materials[int(i)]
        if mat is None:continue
        colour=mat.diffuse_color
        # Share wet finishes across repeated building packs. Do not modify
        # the original shader, which is also used by distant dry furniture.
        tint='#'+''.join('%02x'%round(255*min(1.,max(0.,v*.54))**(1/2.2)) for v in colour[:3])
        name='Wet contents '+tint
        geo.material(name,tint,.24,noise=.64,scale=18)
        slots[wet & (slots==i)]=len(mesh.materials)
        mesh.materials.append(geo.getmat(name))
    mesh.polygons.foreach_set('material_index',slots)


def _active(wind):
    return wind.get('region_model')==1 and wind.get('event') in ('hurricane','tornado')


def _entries(result,b):
    """Local inflow at each physically breached pane, grouped by actual level."""
    wind=b['wind_damage']
    flat=result.get('wind_points',())
    tiers=result.get('wind_severities',())
    if len(flat)!=3*len(tiers) or any(t not in (1,2,3) for t in tiers):
        raise ValueError(f"Missing damage tier for a broken window at {b['id']}")
    tornado=wind.get('event')=='tornado'
    if tornado:import wind_regions
    angle=wind['direction']-b['yaw']
    dx,dy=cos(angle),sin(angle)
    rain=b.get('hazard',{}).get('rainfall',0.)
    by_floor=defaultdict(dict)
    for i,tier in enumerate(tiers):
        p=tuple(flat[3*i:3*i+3])
        u,v=_inlet(p)
        if tornado:
            # The two ends of a frontage can lie on opposite sides of the
            # track. Resolve each local gust into wall-normal and shear.
            flow=wind_regions.field(b,p[0],p[1])
            angle=flow['direction']-b['yaw']
            dx,dy=cos(angle),sin(angle)
            normal=u*dx+v*dy
            bend=atan2(u*dy-v*dx,normal)
            strength=flow['wind']*(.71+.29*abs(normal))
            force=min(1.,strength*(0.,.48,1.,1.42)[tier])
            spray=0.
        else:
            normal=max(0.,u*dx+v*dy)
            # A tangential gust carries splinters along the wall. An opening
            # under suction admits much less rain than one facing the storm.
            side=u*dy-v*dx
            bend=atan2(.74*side,.65+normal)
            strength=wind['strength']*(.54+.46*normal)
            force=min(1.,strength*(0.,.44,.86,1.25)[tier])
            spray=rain*(.17+.83*normal)*(0.,.43,.81,1.12)[tier]
        floor=int(p[2]/3.6)
        by_floor[floor][p]=(force,bend,spray,tier)
    return by_floor


def _slabs(result):
    """Index horizontal plate tops, preserving gaps such as upper stairwells."""
    floors=defaultdict(list)
    for module in result.objects:
        if not module.instance_collection or not (module.name.startswith('L') and 'floor' in module.name):
            continue
        floor=round(module.location.z/3.6)
        for ob in module.instance_collection.objects:
            if ob.type!='MESH':continue
            base=module.location+ob.location
            for face in ob.data.polygons:
                if face.normal.z<.999 or len(face.vertices)!=4:continue
                pts=[ob.data.vertices[i].co+base for i in face.vertices]
                xs,ys,zs=zip(*pts)
                if max(zs)-min(zs)>.001 or abs(max(zs)-module.location.z)>.03:continue
                if abs((max(xs)-min(xs))*(max(ys)-min(ys))-face.area)>.002:continue
                floors[floor].append((min(xs),max(xs),min(ys),max(ys),max(zs)))
    return floors


def inward_glass(result,b):
    """Settle near-window glass on the real slab under the source, on any side."""
    import geo
    slabs=_slabs(result)
    tornado=b['wind_damage']['event']=='tornado'
    vertices,faces,slots=[],[],[]
    affected=set()
    for floor,openings in _entries(result,b).items():
        if floor not in slabs:continue
        for point,(force,bend,_,tier) in openings.items():
            x0,y0,z0=point
            u,v=_inlet(point)
            rng=Random(f"{b['wind_damage']['seed']}/glass/{x0:.3f}/{y0:.3f}/{z0:.3f}")
            # Suction carries most fragments outside. The few that drop
            # inside land close to the sill instead of flying upwind.
            fraction=.23+.77*max(0.,cos(bend)) if tornado else 1.
            reach=.46+2.9*force*fraction
            for _ in range(round((4+6*tier+7*force)*fraction*rng.uniform(.77,1.22))):
                d=.29+reach*rng.random()**1.72
                t=d*sin(bend)+rng.gauss(0,.28+.19*d)
                x,y=x0+u*d-v*t,y0+v*d+u*t
                if _reach(x,y,point)>=99:continue
                size=.016+(.074+.077*force)*rng.random()**3
                z=next((z for x1,x2,y1,y2,z in slabs[floor]
                        if x1+size<=x<=x2-size and y1+size<=y<=y2-size),None)
                if z is None:continue
                angle=rng.uniform(0,2*pi)
                a,c=size*cos(angle),size*sin(angle)
                i=len(vertices)
                for j,(dx,dy) in enumerate(((1,0),(-.56,.53),(-.29,-.37))):
                    vertices.append((x+dx*a-dy*c,y+dx*c+dy*a,z+.002+(.069*size if j==1 else 0)))
                faces.append((i,i+1,i+2))
                slots.append(rng.randrange(2))
                affected.add(floor)
    if not faces:return
    mesh=bpy.data.meshes.new('Wind glass on floor')
    mesh.from_pydata(vertices,[],faces)
    for name in ('#b5cdd1','crazed safety glass'):mesh.materials.append(geo.getmat(name))
    mesh.polygons.foreach_set('material_index',slots)
    mesh.update()
    result.objects.link(bpy.data.objects.new(mesh.name,mesh))
    result['indoor_shards']=len(faces)
    result['wind_shard_floors']=len(affected)


def _displace(ob,points,b,seed,force,pulses=None,plates=None):
    mesh=ob.data
    xyz=np.empty((len(mesh.vertices),3),'f')
    mesh.vertices.foreach_get('co',xyz.ravel())
    rng=Random(seed)
    candidates=[]
    wet=np.zeros(len(xyz),dtype=bool) if pulses else None
    wet_count=0
    for kind,i,j in _contents(mesh,xyz):
        q=xyz[i:j]
        x,y=(q[:,:2].max(axis=0)+q[:,:2].min(axis=0))*.5
        if pulses:
            # Overlapping plumes use the strongest remaining gust. A tiny
            # break right beside a chair need not mask a larger inlet nearby.
            gaps=[(_reach(x,y,p),p) for p in points]
            seen=[(gap,p) for gap,p in gaps if gap<99.]
            if not seen:continue
            force_here,gap,p=max(((pulses[p][0]-.114*gap,gap,p) for gap,p in seen))
            score=max(0.,min(.96,1.49*force_here-.14))
            if kind in ('chair','monitor','carton'):score=max(0.,score-.16)
            if kind in ('desk','table','coffee'):score=max(0.,score-.58)
            # Wind-driven rain can stain a fixed item even if the wind
            # couldn't lift it. Never wet other floors or a separate room.
            if any(d<.31+4.6*pulses[pt][2] and pulses[pt][2]>.03 for d,pt in seen):
                wet[i:j]=True
                wet_count+=1
            # Include all supported objects in a table transaction, even
            # if they did not move under their own wind pressure.
        else:
            p=min(points,key=lambda a:_reach(x,y,a))
            gap=_reach(x,y,p)
            if gap>4.1+5.1*force:continue
            score=min(.94,(1.16*force+.36)-gap*.142) if gap<=3.2+5.1*force else 0.
            if kind in ('desk','table','coffee'):score*=.68
        candidates.append((gap,kind,i,j,p,rng.random()<score))
    if not candidates:return None
    # Fixed counters and standing furniture block floor space. Use a local
    # occupancy grid of their low vertices, then reserve each new footprint.
    blocked=np.zeros((432,252),dtype=bool)
    fixed=(xyz[:,2]>.038)&(xyz[:,2]<.91)
    xy=((xyz[fixed,:2]+(24,9))*9).astype(int)
    xy=np.clip(xy,0,np.array(blocked.shape)-1)
    blocked[xy[:,0],xy[:,1]]=True
    moved=np.zeros(len(xyz),dtype=bool)
    count=0
    half=min(b['width']/2-.46,9.59)
    # Each table and everything it supports form a transaction. If a cup,
    # plant or notebook has no clear landing, leave the table standing.
    tables=('desk','table','coffee')
    for item in sorted(candidates,key=lambda a:(a[1] not in tables,a[0])):
        _,kind,i,j,p,selected=item
        if not selected or moved[i]:continue
        group=[item]
        if kind in tables:
            x,y=xyz[i:j,:2].mean(axis=0)
            for child in candidates:
                _,typ,k,l,_,_=child
                if typ not in ('plant','cup','book'):continue
                u,v=xyz[k:l,:2].mean(axis=0)
                if hypot(x-u,y-v)<.62:group.append(child)
        area=blocked.copy() if len(group)>1 else blocked
        landings=[]
        for _,typ,k,l,p,_ in group:
            q=xyz[k:l]
            x,y=(q[:,:2].max(axis=0)+q[:,:2].min(axis=0))*.5
            ys=(-6.47,.52) if y<.9 else (1.18,6.69) if y<7 else (9.78,16.47)
            xs=(-half,-1.64) if x<0 else (1.64,half)
            power,bend=pulses[p][:2] if pulses else (force,0.)
            target=_landing(q,typ,p,power,rng,(*xs,*ys),area,bend,plates)
            if target is None:break
            landings.append((k,l,target))
        else:
            blocked=area
            for k,l,target in landings:
                xyz[k:l]=target
                moved[k:l]=True
                count+=1
            if not pulses and count>=36:break
    if not count and not wet_count:return None
    replacement=ob.copy()
    replacement.data=mesh.copy()
    replacement.data.vertices.foreach_set('co',xyz.ravel())
    if pulses:
        if wet_count:_dampen(replacement.data,wet)
        replacement['wind_wet_contents']=wet_count
    elif b['wind_damage'].get('event')=='hurricane':_dampen(replacement.data,moved)
    replacement.data.update()
    replacement['wind_displaced']=count
    return replacement


def apply(result,b):
    wind=b.get('wind_damage')
    if not wind or 'lot' in b:return
    adaptive=_active(wind)
    if not adaptive and wind.get('level',2)<2:return
    flat=list(result.get('wind_points',()))
    if not flat or (not adaptive and b['grade']<2 and len(flat)<9):return
    entries=_entries(result,b) if adaptive else {}
    tornado=adaptive and wind['event']=='tornado'
    plates=_slabs(result) if tornado else {}
    force=min(1.,wind['strength']*(1.22 if wind.get('level',2)==3 else .87))
    by_floor=defaultdict(list)
    for p in zip(flat[::3],flat[1::3],flat[2::3]):
        floor=int(p[2]/3.6)
        if tornado and floor not in plates:continue
        by_floor[floor].append(p)
    groups=[]
    for module in result.objects:
        floor=round(module.location.z/3.6)
        c=module.instance_collection
        if floor not in by_floor or not c or not c.get('module','').startswith(("('rooms'","('core'")):continue
        for ob in c.objects:
            if ob.type!='MESH' or ob.get('transparency'):continue
            label=ob.name.split(' · ')[-1].split('.')[0]
            # Blender trims long names to fit the appended pack suffix.
            if label.startswith('Ceilings and part'):label='Ceilings and partitions'
            if label not in ('East','West','Rear rooms','Service 02','Ceilings and partitions'):continue
            if label=='Ceilings and partitions' and "'work'" not in c['module'] and "'stock'" not in c['module']:continue
            # Reject far rooms before reading their batched vertices.
            x,y={'East':(6,-3.6),'West':(-6,-3.6),'Rear rooms':(0,4),
                 'Service 02':(-5,14),'Ceilings and partitions':(0,-3.6)}[label]
            points=by_floor[floor]
            if not x and adaptive:
                gap=min(_reach(cx,y,p) for p in points for cx in (-6,6))
            else:
                if not x:x=6 if points[0][0]>0 else -6
                gap=min(_reach(x,y,p) for p in points)
            if gap>10:continue
            groups.append((gap-.32*min(len(points),9),floor,label,module,ob))
    count=0
    # Reuse untouched modules. The legacy budget applies only to plans
    # without per-pane measurements, never to adaptive damage.
    limit=3 if force>.79 else 2
    if wind['event']=='tornado' and force>.79:
        limit+=min(5,int(result.get('wind_open_bays',0))//3)
    edits=defaultdict(dict)
    wet_count=0
    for _,floor,label,module,ob in sorted(groups,key=lambda g:g[:3]):
        seed=f"{wind['seed']}/contents/{floor}/{label}"
        replacement=_displace(ob,by_floor[floor],b,seed,force,entries.get(floor),plates.get(floor))
        if not replacement:continue
        edits[module][ob]=replacement
        count+=replacement['wind_displaced']
        wet_count+=replacement.get('wind_wet_contents',0)
        if not adaptive and sum(map(len,edits.values()))>=limit:break
    for module,changes in edits.items():
        clone=module.copy()
        part=clone.instance_collection=bpy.data.collections.new('Wind contents '+b['id'])
        for key in module.instance_collection.keys():part[key]=module.instance_collection[key]
        for ob in module.instance_collection.objects:part.objects.link(changes.get(ob,ob))
        result.objects.unlink(module)
        result.objects.link(clone)
    if count:result['wind_displaced']=count
    if wet_count:result['wind_wet_contents']=wet_count

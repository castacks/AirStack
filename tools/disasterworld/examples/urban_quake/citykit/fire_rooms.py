"""Consumption and residual contents in urban and suburban fire compartments.

USFA TR-049, interior photographs on pp. 102-105, shows standing structure,
consumed contents and loose services above deep floor debris. Here a lamp
can fail only at an actual fitting and a frame can survive only where the
library room has one. All distances are local metres.
"""
from contextlib import contextmanager
from math import cos, sin, pi, hypot
from random import Random

import bmesh
import bpy
import numpy as np
from mathutils import Matrix

import geo

CHAR = 'Carbonized grain'
STEEL = 'Heat-scaled steel'
ASH = 'Mottled grey ash'
CINDER = 'Dark fire residue'
WIRE = 'Burnt conductor'
DUST = 'Varying ash depth'
PLASTER = 'Calcined plaster'


@contextmanager
def _batch(dest):
    """Use the existing primitive batcher without disturbing caller state."""
    previous = geo.parent, geo.cache, geo.M, geo.local_root, geo.warp
    geo.parent,geo.cache,geo.M,geo.local_root,geo.warp = dest,{},Matrix.Identity(4),Matrix.Identity(4),None
    try:
        with geo.group('Fire residue'):
            yield
        geo.flush()
    finally:
        geo.parent,geo.cache,geo.M,geo.local_root,geo.warp = previous


def _members(mesh):
    """Recover solids from the ordered, disconnected geo.poly batches.

    Split at a face boundary only if no vertex is referenced across it.
    A seat, its legs, and the objects on the seat can then be handled as a
    support group, even though an entire room has one combined mesh.
    """
    pos=np.empty((len(mesh.vertices),3),'f')
    idx=np.empty(len(mesh.loops),'i')
    first=np.empty(len(mesh.polygons),'i')
    mesh.vertices.foreach_get('co',pos.ravel())
    mesh.loops.foreach_get('vertex_index',idx)
    mesh.polygons.foreach_get('loop_start',first)
    upper=np.maximum.accumulate(np.maximum.reduceat(idx,first))
    lower=np.minimum.accumulate(np.minimum.reduceat(idx,first)[::-1])[::-1]
    faces=np.r_[0,np.flatnonzero(upper[:-1]<lower[1:])+1]
    start=lower[faces]
    lo,hi=np.minimum.reduceat(pos,start,axis=0),np.maximum.reduceat(pos,start,axis=0)
    ends=np.r_[start[1:],len(pos)]
    return pos,faces,start,ends,lo,hi


def _ash(x,y,w,d,h,r):
    # Rough, feathered heaps. Outer ring intersects the real .003 slab top.
    points=[(x,y,h)]
    count=13
    for scale in (.58,1):
        for j in range(count):
            a=(j+r.uniform(-.23,.23))*2*pi/count
            f=r.uniform(.79,1)*scale
            points.append((x+cos(a)*w*f,y+sin(a)*d*f,h*r.uniform(.28,.77) if scale<1 else .002))
    faces=[]
    for j in range(count):
        k,l=1+j,1+(j+1)%count
        faces.extend(((0,k,l),(k,k+count,l),(l,k+count,l+count)))
    geo.poly(points,faces,r.choice((CINDER,ASH,CINDER)))
    for _ in range(r.randint(7,16)):
        a=r.uniform(-pi,pi)
        dx,dy=w*cos(a)*r.uniform(.29,.97),d*sin(a)*r.uniform(.29,.97)
        length=r.uniform(.023,min(.38,w*.63))
        width=r.uniform(.02,.096)
        h1=r.uniform(.019,h)
        chips=[(i*length*r.uniform(.54,1),j*width*r.uniform(.51,1),
                .003+(h1*r.uniform(.32,1) if k>0 else 0)) for i,j,k in geo.cube]
        with geo.frame((x+dx,y+dy,0),(0,0,a+r.uniform(-1.47,1.47))):
            geo.poly(chips,geo.quads,r.choice((CHAR,CHAR,ASH,CINDER)))


def _flakes(x,y,r,n):
    """Small brittle plaster and cinder fragments on the receiving slab."""
    for _ in range(n):
        a=r.uniform(-pi,pi)
        u,v=x+r.uniform(-.29,.29),y+r.uniform(-.29,.29)
        w=.018+.256*r.random()**2.6
        d=w*r.uniform(.23,.83)
        h=r.uniform(.014,.058)
        pts=[]
        for i,j in ((-1,-1),(1,-1),(.63,1),(-.72,.46)):
            dx,dy=w*i*r.uniform(.65,1),d*j*r.uniform(.65,1)
            pts.append((u+dx*cos(a)-dy*sin(a),v+dx*sin(a)+dy*cos(a),.002))
        pts+=[(i,j,h*r.uniform(.54,1.23)) for i,j,_ in pts]
        geo.poly(pts,geo.quads,r.choice((PLASTER,PLASTER,ASH,CHAR,CINDER)))


def _zones(position,anchor,params,regions):
    """Local transforms and damage radii for flames, excluding smoke-only zones."""
    if regions is None:
        return [(np.asarray(position-anchor,dtype='f'),params,1.)] if params['major'] else []
    zones=[]
    for origin,p in regions:
        strength=p['strength']
        if strength<.50 and not p['major']:continue
        # Incipient burning only consumes the central part of the compartment.
        # Charring and smoke farther out are handled by the material pass.
        radius=min(1.,.52+1.39*(strength-.5))
        zones.append((np.asarray(position-origin,dtype='f'),p,radius))
    return zones


def _distance(points,zones):
    """The strongest local exposure wins. Overlap cannot re-burn a solid."""
    from fire_assets import _fields
    distance=np.full(len(points),np.inf,dtype='f')
    for offset,params,radius in zones:
        room,_=_fields(points+offset,**params)
        np.minimum(distance,np.linalg.norm(room,axis=1)/radius,out=distance)
    return distance


def _dust(bounds,zones,r,urban):
    """A continuous residue thins to broken patches outside the fire room."""
    x0,x1,y0,y1=bounds
    pitch=.41 if urban else .18
    nx=max(4,round((x1-x0)/pitch))
    ny=max(4,round((y1-y0)/pitch))
    flat=np.array([(x,y,1.46) for y in np.linspace(y0,y1,ny)
                            for x in np.linspace(x0,x1,nx)],dtype='f')
    dist=_distance(flat,zones)
    if dist.min()>1.03:return
    points=[]
    for (x,y,_),t in zip(flat,dist):
        border=(x<=x0+.01 or x>=x1-.01 or y<=y0+.01 or y>=y1-.01)
        if not border:
            x+=pitch*r.uniform(-.21,.21)
            y+=pitch*r.uniform(-.21,.21)
        density=max(0,min(1,(1.18-t)*3.1+r.uniform(-.53,.37)))
        if not urban:
            # A tenant instance is a furniture cluster, not a floor tile.
            # Break up its perimeter and scatter light flakes beyond it.
            u=(2*x-x1-x0)/(x1-x0)
            v=(2*y-y1-y0)/(y1-y0)
            edge=hypot(u,v)+.11*sin(5*u-4*v)+r.uniform(-.13,.13)
            density*=max(0,min(1,(1.03-edge)*3.1))**2
            if .72<edge<1.23 and t<1.18 and r.random()<.22:
                _flakes(x,y,r,r.randint(1,3))
        z=.001 if border else .001+density*(.004+.041*r.random()**2)
        points.append((float(x),float(y),float(z)))
    faces=[]
    for i,(x,y,z) in enumerate(points):
        if i%nx==nx-1 or i>=nx*(ny-1):continue
        if urban and 4.97<x<9.69 and 11.89<y<16.58:continue
        cell=(i,i+1,i+nx+1,i+nx)
        if max(points[k][2] for k in cell)<.004:continue
        if r.getrandbits(1):cell=cell[1:]+cell[:1]
        faces.extend((cell[:3],(cell[0],cell[2],cell[3])))
        if z>.006 and r.random()<(.39 if urban else .14):
            _flakes(x,y,r,r.randint(1,5))
    # Unused grid vertices would enlarge the local bounding box at export.
    if faces:
        ids={k:j for j,k in enumerate(sorted({v for f in faces for v in f}))}
        geo.poly([points[i] for i in ids],[tuple(ids[k] for k in f) for f in faces],DUST)


def _fixture(x,y,strip,r,socket=None,scale=1.):
    """The source mounting plate or canopy survives with the severed lead."""
    if strip:
        for sign in (-1,1):
            a=(x+sign*.82*scale,y,3.326 if socket is None else socket)
            length=r.uniform(.21,1.33)
            for j in range(1,10):
                t=j/9
                c=(x+sign*scale*(.82-.12*t)+.048*sin(5*t),y+.12*sin(4.1*t),a[2]-length/9)
                geo.rod(a,c,.011,WIRE,6)
                a=c
    else:
        # This drop is shorter than the original pendant stem.
        z=3.274 if socket is None else socket
        geo.rod((x,y,z),(x+.054,y+.071,z-r.uniform(.11,.48)),.012,WIRE,6)
    x+=r.uniform(-.74,.74)
    y+=r.uniform(-1.46,1.46)
    _flakes(x,y,r,r.randint(9,26))
    with geo.frame((x,y,.003),(0,0,r.uniform(-pi,pi))):
        if strip:
            # Fold the housing along a transverse crease, resting on both
            # ends. Retain the side channels and discard the diffuser.
            bend=r.uniform(.06,.41)
            rings=[]
            for u,z in ((-1.13,.0),(-.25,bend),(.11,bend*.79),(1.11,0.)):
                rings.extend([(u*scale,v/scale,z+h) for v,h in ((-.15,.08),(-.15,0),(.15,0),(.15,.08))])
            geo.poly(rings,[(i,j,j+4,i+4) for i in range(12) if i%4!=3 for j in (i+1,)],STEEL)
        else:
            # Flared housing crushed on one side, resting on its old rim.
            if r.random()<.34:return
            ax,ay=r.uniform(.12,.21),r.uniform(-.21,.23)
            height=r.uniform(.065,.227)
            ring=[(cos(i*pi/8),sin(i*pi/8)) for i in range(16)]
            body=[(u*.235,v*.216,.003+max(0,u)*height*.41) for u,v in ring]
            body.extend((ax+u*.068,ay+v*.048,height*(1+.31*u)) for u,v in ring)
            geo.poly(body,[(i,(i+1)%16,(i+1)%16+16,i+16) for i in range(16)],STEEL)


def _frame(pos,mesh,i,j,a,b,r):
    """Buckled leg, chair rail or appliance shell from the original mesh."""
    pts=pos[a:b].copy()
    h=pts[:,2]-pts[:,2].min()
    yaw=r.uniform(-pi,pi)
    scale=r.uniform(.11,.63) if max(h)>.29 else r.uniform(.3,.82)
    drift=np.minimum(h*(1-scale**2)**.5,.56)
    pts[:,0]+=cos(yaw)*drift
    pts[:,1]+=sin(yaw)*drift
    pts[:,2]=.003+h*scale
    geo.poly(pts,[tuple(v-a for v in f.vertices) for f in mesh.polygons[i:j]],STEEL)


def _desk(x,y,w,d,r):
    """Buckled trestles and a charred remnant of the original desk top."""
    # Dimensions of the steel feet in interiors.desk. The attached strip
    # spans both rear legs and fractures towards the front of the desk.
    rise=r.uniform(.24,.62)
    swing=r.choice((-1,1))*(.72**2-rise**2)**.5
    lean=r.uniform(-.13,.13)
    def pt(u,v,t):
        return (x+u+t*swing,y+v+lean*t,.003+t*rise)
    for sign in (-1,1):
        u=sign*(w/2-.12)
        geo.box((x+u,y,.047),(.063,d-.171,.088),STEEL)
        for v in (-d/2+.107,d/2-.107):
            geo.rod(pt(u,v,0),pt(u,v,1),.043,STEEL,4)
    edge=[]
    for j in range(11):
        u=w*(j/10-.5)
        reach=r.uniform(.22,.56)
        edge.extend([pt(u,d/2-d*reach,1),pt(u,d/2,1),pt(u,d/2,1.07),pt(u,d/2-d*reach,1.07)])
    faces=[(i+k,i+4+k,i+4+(k+1)%4,i+(k+1)%4) for i in range(0,40,4) for k in range(4)]
    geo.poly(edge,faces+[(0,1,2,3),(43,42,41,40)],CHAR)


def _lamps(lo,hi,style):
    """Recover shade, stem and lens together or a mounted strip and lens.

    These are the real dimensions in suburb_homes.room, suburb_multi._room
    and suburb_commerce._room. Require the neighbouring solids to match.
    """
    dims=hi-lo
    mid=(lo+hi)*.5
    if style=='house':
        profiles=[((.437,.437,.011),.199,False)]
    elif style=='tenant':
        # The 12-sided lens spans .502 m between opposite vertices, but its
        # axis-aligned extent in the packed asset is .502*cos(pi/12).
        profiles=[((.485,.485,.01),.190,False)]
    else:
        profiles=[((.444,.437,.02),.180,False),((1.184,.504,.02),.083,True)]
    for lens,height,strip in profiles:
        for i in np.flatnonzero((abs(dims-lens)<.003).all(axis=1)):
            start=i-(1 if strip else 2)
            if start<0 or abs(dims[i-1,2]-height)>.003:continue
            if (abs(mid[start:i,:2]-mid[i,:2])>.005).any():continue
            if not strip and max(dims[start,:2])>.04:continue
            socket=hi[start,2]+(.028 if strip else 0.)
            yield i,slice(start,i+1),strip,socket


def _consume(ob,burn,seed,kind,level,adaptive=False,floor=0.):
    """Return a solid mask and emit residual geometry for this room once."""
    mesh=ob.data
    if not mesh.polygons:return [],0,0
    pos,faces,first,end,lo,hi=_members(mesh)
    mid=(lo+hi)*.5
    w,d,h=(hi-lo).T
    x,y,z=mid.T
    heat=burn(mid)
    affected=heat<1.
    if not affected.any():return [],0,0
    consumed=np.zeros(len(first),dtype=bool)
    fittings=0
    ceiling=kind=='ceiling'
    if ceiling:
        # Light dimensions follow interiors.fixtures. The casing and lens
        # come off together, with the screws and ceiling mount left in situ.
        strip=(abs(w-2.264)<.004)&(abs(d-.264)<.004)&(z>3.1)
        pendant=(abs(w-.476)<.004)&(abs(d-.469)<.012)&(z>2.36)&(z<2.57)
        for i in np.flatnonzero(affected & (strip|pendant)):
            r=Random(f'{seed}/light/{i}')
            if r.random()<.12+.20*heat[i]**2:continue
            if strip[i]:cut=(abs(x-x[i])<.02)&(abs(y-y[i])<.02)&(z>3.1)&(z<3.259)
            else:cut=(abs(x-x[i])<.02)&(abs(y-y[i])<.02)&(z>2.36)&(z<3.24)
            consumed|=cut
            _fixture(float(x[i]),float(y[i]),strip[i],r)
            fittings+=1
        if not any(s in ob.name for s in ("'stock'","'work'")):
            return consumed,fittings,0

    # Full-height partitions, stair openings, door jambs and independent
    # wall services stay in place. Do not let a rug join two furniture sets.
    possible=(hi[:,2]<3.16)&(h<2.89)&(y<16.43)
    if kind=='tenant' and adaptive:
        for i,cut,strip,socket in _lamps(lo,hi,'tenant'):
            possible[cut]=False
            rng=Random(f'{seed}/light/{i}')
            if affected[i] and rng.random()>=.12+.20*heat[i]**2:
                consumed[cut]=True
                # Floor debris is batched at slab height. Keep the lead on
                # the measured attachment in the original furniture frame.
                _fixture(x[i],y[i],strip,rng,socket-floor)
                fittings+=1
    if kind=='service':
        possible &= (y>7.3)&(abs(y-9.47)>.16)&(abs(y-11)>.14)&(abs(x+1.41)>.15)&(abs(x-1.41)>.15)
        possible &= ~((x>5.3)&(x<9.67)&(y>12.25))
    if ceiling:possible &= y<.62
    school="'school'" in ob.name
    if school and kind=='tenant' and level==2 and not adaptive:
        # Commercial school templates contain two rows spaced 1.55 m apart.
        # At partial burnout the more exposed desk goes with its own chair.
        front=y<1.16
        if front.any() and (~front).any():
            possible &= front if heat[front].min()<heat[~front].min() else ~front
    lost=possible & affected
    if not lost.any():return consumed,fittings,0
    join=possible & ~((hi[:,2]<.055)&(w*d>1.2))
    # Flood touching pieces from the heat zone so books, monitors, handles
    # and feet cannot remain in mid-air when the supporting shelf is gone.
    while True:
        open_ids=np.flatnonzero(join & ~lost)
        hot=np.flatnonzero(join & lost)
        if not len(open_ids) or not len(hot):break
        touches=np.zeros(len(open_ids),dtype=bool)
        for batch in range(0,len(hot),64):
            selection=hot[batch:batch+64]
            overlap=(lo[open_ids,None,:]<=hi[selection]+.071)&(hi[open_ids,None,:]>=lo[selection]-.071)
            touches|=overlap.all(axis=2).any(axis=1)
        if not touches.any():break
        lost[open_ids[touches]]=True

    deposits=[]
    for i in np.flatnonzero(lost):
        rng=Random(f'{seed}/item/{i}')
        m=mesh.materials[mesh.polygons[faces[i]].material_index].name
        mat=m.removeprefix('Char ').removeprefix('Soot ').split('.')[0]
        if school and abs(h[i]-.07)<.002 and abs(z[i]-.732)<.003:
            _desk(x[i],y[i],w[i],d[i],rng)
        if school and mat=='#233139' and (abs(w[i]-.067)<.003 or abs(w[i]-.062)<.003):
            continue
        if mat in ('steel','#233139','#273239','brass') and max(w[i],d[i],h[i])>.24 and rng.random()<.68:
            j=faces[i+1] if i+1<len(faces) else len(mesh.polygons)
            _frame(pos,mesh,faces[i],j,first[i],end[i],rng)
        if max(w[i],d[i],h[i])<.39 or len(deposits)>=39:continue
        u,v=float(x[i]),float(y[i])
        if any(hypot(u-a,v-b)<.49 for a,b in deposits):continue
        deposits.append((u,v))
        radius=min(.86,.31+.33*float(w[i]))
        _ash(u,v,radius,min(.68,.29+.37*float(d[i])),rng.uniform(.049,.13 if school else .21),rng)
    consumed|=lost
    return consumed,fittings,int(lost.sum())


def _materials():
    from botany import weather
    geo.material(CHAR,'#251e1b',.9,0,.93,23)
    geo.material(STEEL,'#665e55',.65,.45,.84,16)
    geo.material(ASH,'#90877c',.95,0,.87,13)
    geo.material(CINDER,'#4d443c',.92,0,.92,15)
    geo.material(WIRE,'#2e2722',.8,.19,.64,13)
    weather(DUST,'#282520','#958e83',2.2,64,.019,.96)
    weather(PLASTER,'#62584d','#c5b8a5',5.4,46,.008,.91)


def _loss(ob,zones,seed,kind,adaptive,floor=0.):
    def burn(p):
        # The whole support group is involved when flame reaches its
        # working height. A layer of cool floor air cannot shield the feet.
        occupied=p.copy()
        occupied[:,2]=np.maximum(occupied[:,2],1.23)
        return _distance(occupied,zones)
    mask,lamps,pieces=_consume(ob,burn,seed,kind,zones[0][1].get('level',3),adaptive,floor)
    if not lamps and not pieces:return 0,0
    _,_,first,end,_,_=_members(ob.data)
    _remove(ob,mask,first,end)
    return lamps,pieces


def _remove(ob,mask,first,end):
    """Delete each original solid once, retaining all other material slots."""
    bm=bmesh.new()
    try:
        bm.from_mesh(ob.data)
        vertices=list(bm.verts)
        removed=[v for i in np.flatnonzero(mask) for v in vertices[first[i]:end[i]]]
        bmesh.ops.delete(bm,geom=removed,context='VERTS')
        bm.to_mesh(ob.data)
        ob.data.update()
    finally:bm.free()
    if not ob.data.vertices:
        mesh=ob.data
        bpy.data.objects.remove(ob,do_unlink=True)
        if not mesh.users:bpy.data.meshes.remove(mesh)


def tenant(group,owner,anchor,params,seed,*,regions=None):
    """Char a private suburban furniture module in its own local frame."""
    if not _zones(owner.location,anchor,params,regions):return 0
    _materials()
    used=0
    with _batch(group):
        for ob in list(group.objects):
            if ob.type!='MESH' or ob.get('transparency') or ob.users>1 or ob.data.users>1:continue
            if "'workshop'" in ob.name:continue  # supported vehicles stay on their lifts
            position=owner.location+ob.location
            zones=_zones(position,anchor,params,regions)
            # Use the module centre, independent of order or number of fires.
            key=f'{seed}/tenant/'+','.join(f'{v:.3f}' for v in (
                position if regions is not None else zones[0][0]))
            floor=-.015 if "'_room'" in ob.name else -.003
            bounds=(-1.35,1.65,.34,4.86) if "'_room'" in ob.name else (-1.39,1.39,-1.1,1.96)
            with geo.frame((ob.location.x,ob.location.y,ob.location.z+floor)):
                lamps,n=_loss(ob,zones,key,'tenant',regions is not None,floor)
                if lamps:group['fire_lost_fittings']=group.get('fire_lost_fittings',0)+lamps
                if n:_dust(bounds,zones,Random(key+'/dust'),False)
                used+=n
    return used


def _furniture(dims):
    """Identify intact runs from suburb_homes.room inside the parcel mesh.

    Verify both ends of each run. A wall touching a cabinet must never
    become part of a furniture assembly when we remove its supports.
    """
    for first,n,last in (
        ((3.14,2.49,.032),1,(3.14,2.49,.032)),          # rug
        ((2.41,.896,.29),7,(.163,.837,.474)),          # sofa and cushions
        ((1.169,.78,.07),9,(.062,.61,.065)),           # low table
        ((1.746,.069,.912),3,(1.621,.015,.492)),       # screen
        ((1.434,1.011,.07),9,(.062,.841,.065)),        # dining table
        ((.478,.467,.061),6,(.050,.048,.432)),         # turned chair
        ((.557,.688,.871),3,(.556,.36,.689)),          # kitchen unit
        ((1.82,2.163,.418),6,(1.866,.098,1.173)),      # bed and linen
    ):
        for i in np.flatnonzero((abs(dims-first)<.003).all(axis=1)):
            if i+n<=len(dims) and (abs(dims[i+n-1]-last)<.003).all():
                yield slice(i,i+n)


def _parcel(ob,kind,zones,seed):
    """Some suburban interiors share a single mesh with the entire shell."""
    from suburb_homes import ENVELOPE,FLOOR,SILL
    from suburb_failure import HEIGHT
    from suburb_commerce import PAVING
    house=kind in ENVELOPE
    if not (house or kind in HEIGHT) or not len(ob.data.polygons):return 0,0
    _,_,first,end,lo,hi=_members(ob.data)
    mid=(lo+hi)*.5
    lost=np.zeros(len(mid),dtype=bool)
    # The detached rooms in suburb_homes are at SILL + level*FLOOR.
    # Height adjustments to commercial parcels occur on single-storey lots.
    floor,pitch=(SILL,FLOOR) if house else (PAVING,HEIGHT[kind])
    floor-=ob.location.z
    if house or kind in ('school','clinic'):
        levels=floor+np.maximum(0,np.floor((mid[:,2]-floor)/pitch))*pitch
    else:levels=np.full(len(mid),floor)
    occupied=mid.copy()
    occupied[:,2]=np.maximum(occupied[:,2],levels+1.23)
    heat=_distance(occupied,zones)
    if house:
        for cut in _furniture(hi-lo):
            if heat[cut].min()>=1:continue
            i=cut.start
            lost[cut]=True
            rng=Random(f'{seed}/furniture/{i}')
            x,y=mid[i,:2]
            w,d=(hi[i]-lo[i])[:2]
            with geo.frame((0,0,levels[i])):
                _ash(x,y,min(.85,.36*w),min(.72,.17+.31*d),rng.uniform(.043,.14),rng)
                _flakes(x,y,rng,rng.randint(5,19))
    pieces=int(lost.sum())
    lamps=0
    for i,cut,strip,socket in _lamps(lo,hi,'house' if house else 'shop'):
        rng=Random(f'{seed}/light/{i}')
        if heat[i]>=1 or rng.random()<.12+.20*heat[i]**2:continue
        lost[cut]=True
        with geo.frame((0,0,levels[i])):
            _fixture(*mid[i,:2],strip,rng,socket-levels[i],1.27/2.35 if strip else 1.)
        lamps+=1
    if lost.any():_remove(ob,lost,first,end)
    return lamps,pieces


def apply(result,b,anchor,normal,params,*,regions=None):
    """Consume heat-exposed contents once, excluding unheated floors."""
    adaptive=regions is not None
    if not adaptive and ('lot' in b or not params.get('major')):return
    if adaptive and not _zones(anchor,anchor,params,regions):return
    _materials()
    seed=b['fire_damage']['seed']
    params=dict(params,normal=normal)
    fittings=contents=0
    if 'lot' in b:
        with _batch(result):
            for ob in list(result.objects):
                if ob.instance_collection:
                    fittings+=ob.instance_collection.get('fire_lost_fittings',0)
                if ob.type!='MESH' or ob.get('transparency') or ob.users!=1 or ob.data.users!=1:continue
                zones=_zones(ob.location,anchor,params,regions)
                with geo.frame(ob.location):
                    lamps,pieces=_parcel(ob,b['kind'],zones,seed)
                fittings+=lamps
                contents+=pieces
        result['fire_consumed_parts']=result.get('fire_consumed_parts',0)+contents
        result['fire_lost_fittings']=fittings
        return
    dusted=set()
    spans={round(o.location.z,2):round(max(abs(c[0]) for item in o.instance_collection.objects
           if item.type=='MESH' for c in item.bound_box)) for o in result.objects
           if o.instance_collection and o.name.startswith('L') and 'floor' in o.name}
    with _batch(result):
        for owner in list(result.objects):
            group=owner.instance_collection
            if not group or not group.name.startswith('Fire module '):continue
            key=group.get('module','')
            if not key.startswith(("('rooms'","('core'")):continue
            base=owner.location.z
            zones=[zone for zone in _zones(owner.location,anchor,params,regions)
                   if -3.4<zone[0][2]<=zone[1]['rise']*.69]
            if not zones:continue
            for ob in list(group.objects):
                if ob.type!='MESH' or ob.get('transparency'):continue
                name=ob.name
                if '· Ceilings' in name:kind='ceiling'
                elif '· Service' in name:kind='service'
                elif '· Shell' in name and key.startswith("('core'"):kind='room'
                elif any(k in name for k in ('· East','· West','· Rear rooms')):kind='room'
                else:continue
                # The variant builder copies every intersecting room mesh.
                # Never mutate the shared library if a branch was reused.
                if ob.users!=1 or ob.data.users!=1:continue
                with geo.frame(owner.location):
                    lamps,pieces=_loss(ob,zones,f'{seed}/{base:.1f}/{name.split("·")[-1].split(".")[0]}',kind,adaptive)
                    if (lamps or pieces) and base not in dusted:
                        half=spans.get(round(base,2),b['width']/2)-.25
                        _dust((-half,half,-6.73,16.76),zones,Random(f'{seed}/dust/{base}'),True)
                        dusted.add(base)
                fittings+=lamps
                contents+=pieces
    result['fire_consumed_parts']=contents
    result['fire_lost_fittings']=fittings

"""Local damage to the fixed urban facade and roof modules.

The field observations in NIST TN 1476, figs. 3-26/27 and 3-48/49,
motivate edge-initiated membrane peeling, torn sheet panels and exposed
backing. NIST NCSTAR 3, fig. 3-32 shows complete infill loss with the frame
standing. The distances below are visual parameters, not design wind loads.
"""
from math import ceil, cos, hypot, sin
from random import Random

import bmesh
import bpy
import numpy as np
from mathutils import Vector

import geo


def _finish(mesh, name, color, metal=0):
    geo.material(name, color, .59 if metal else .86, metal, .81, 13)
    mat = geo.getmat(name)
    if mat not in mesh.materials[:]:
        mesh.materials.append(mat)
    return mesh.materials[:].index(mat)


def _quad(bm, coords, mat):
    face = bm.faces.new([bm.verts.new(v) for v in coords])
    face.material_index = mat


def _boxes(mesh):
    """Find complete disconnected solids emitted by geo.box.

    A module contains boxes, tubes, plant foliage and other geometry in one
    mesh. Require the original six-face topology before editing a member.
    """
    idx = np.empty(len(mesh.loops), dtype='i')
    mesh.loops.foreach_get('vertex_index',idx)
    start = np.empty(len(mesh.polygons), dtype='i')
    mesh.polygons.foreach_get('loop_start',start)
    if len(start)<6:
        return
    starts = start[:-5]
    pick = np.flatnonzero((idx[starts]-idx[starts+1]==1) & (starts+24<=len(idx)))
    offsets = start[pick]
    base = idx[offsets]-3
    match = np.all(idx[offsets[:,None]+np.arange(24)]-base[:,None]==np.ravel(geo.quads), axis=1)
    for i,j in zip(pick[match],base[match]):
        yield int(i),int(j)


def _anchors(points, side, floor, half):
    """Opening centres projected onto the four wall planes in local axes."""
    anchors = []
    for x,y,z in points:
        if not -.01 < z-floor < 3.6:
            continue
        if side == 'front' and abs(y+7)<1.25:anchors.append(x)
        elif side == 'back' and abs(y-17)<.53:anchors.append(-x)
        elif side == 'east' and abs(x-half)<.53:anchors.append(y)
        elif side == 'west' and abs(x+half)<.53:anchors.append(-y)
    return anchors


def _legacy_core(b,points):
    """Centre deep tornado losses on the hit corner closest to the track.

    Choose among actual broken apertures. Grow through the same cluster as
    power rises, wrapping onto adjacent sides only where glazing also failed.
    """
    wind=b['wind_damage']
    if not points or wind.get('event')!='tornado' or b['grade']!=2:return []
    level=wind.get('level',2)
    strength=wind['strength']
    if level<2 or strength<.59:return []
    tx,ty=b.get('hazard',{}).get('track_point_local') or points[0][:2]
    def score(p):
        x,y,z=p
        gap=hypot(abs(x)-b['width']/2, min(abs(y+7),abs(y-17)))
        return gap+.43*hypot(x-tx,y-ty)+.28*abs(z-points[0][2])
    x,y,z=min(points,key=score)
    radius=(4.4 if level==2 else 6.4)+15*(strength-.59)
    breached=[]
    for u,v,w in points:
        r=Random(f"{wind['seed']}/infill/{u:.2f}/{v:.2f}/{w:.2f}")
        if hypot(u-x,v-y,(w-z)*1.12)<radius*r.uniform(.75,1.14):
            breached.append((u,v,w))
    return breached


class Wall:
    """u follows the wall, v points inside and z is relative to this floor."""
    def __init__(self, side, half, anchors, pitch, core):
        self.side = side
        self.x,self.y,self.offset = {'front':(0,1,-7),'back':(0,-1,-17),
                                    'east':(-1,0,-half),'west':(1,0,-half)}[side]
        self.anchors = anchors
        self.pitch = pitch
        self.core = core
        self.severities = {}
        self.loads = {}

    def power(self,anchor,power):
        # A light impact breaks glass only. A bent mullion with the
        # surrounding wall intact is common to the intermediate grade.
        severity=self.severities.get(anchor)
        power*=self.loads.get(anchor,1.)
        if severity==1:return 0.
        if severity==2:return min(.47,.21+.32*power)
        return power

    def opening(self,u):
        return next((a for a in self.core if abs(u-a)<self.pitch*.499),None)

    def xyz(self,u,v,z):
        return self.direction(u,v+self.offset,z)

    def direction(self,u,v,z):
        return Vector((self.y*u+self.x*v,-self.x*u+self.y*v,z))

    def uvz(self,p):
        return self.y*p.x-self.x*p.y,self.x*p.x+self.y*p.y-self.offset,p.z

    def box(self,bm,u,v,z,w,d,h,mat):
        verts=[bm.verts.new(self.xyz(u+.5*w*i,v+.5*d*j,z+.5*h*k)) for i,j,k in geo.cube]
        for face in geo.quads:
            bm.faces.new([verts[i] for i in face]).material_index=mat


def _local_load(b,x,y,nx,ny):
    """Local pressure on an inward normal and proximity to the turning flow."""
    import wind_regions
    info=b['wind_damage']
    flow=wind_regions.field(b,x,y)
    angle=flow.get('direction',info['direction'])-b['yaw']
    incidence=nx*cos(angle)+ny*sin(angle)
    speed=flow.get('wind',info['strength'])
    if info['event']=='tornado':
        proximity=max(0.,1.-abs(flow.get('track_distance',0.))/max(.01,flow.get('track_radius',1.)))
        # Near the track, suction can detach a reverse-facing panel. A
        # parallel wall remains less loaded than the face catching the gust.
        pressure=.69+.24*abs(incidence)+.07*incidence+.11*proximity
        return (.14*info['strength']+.86*speed)*pressure
    if incidence<-.08:return 0.
    return (.3*info['strength']+.7*speed)*(.73+.27*incidence)


def _storm_wall(b,side,half,pitch,base,points,severities,centres):
    """Project actual pane hits to the current floor, including setbacks."""
    from fronts import MODERN,ARCHED,SHOPS
    hits={}
    origins={}
    for point,severity,centre in zip(points,severities,centres):
        for anchor in _anchors((point,),side,base,half):
            if severity>hits.get(anchor,0):
                hits[anchor]=severity
                origins[anchor]=centre
    if not hits:return None
    wall=Wall(side,half,list(hits),pitch,[])
    wall.severities=hits
    info=b['wind_damage']
    tornado=info['event']=='tornado'
    style=b['rule']['style']
    for u,severity in hits.items():
        if severity==1:continue
        x,y,z=wall.xyz(u,0,base+1.72)
        demand=_local_load(b,x,y,wall.x,wall.y)
        if tornado:
            # The same group can run up a storey or along the return. Load
            # falls away from its actual impact, with correlated joint loss.
            a,c,h=origins[u]
            gap=hypot(a-x,c-y,h-z)
            key=f"{info['seed']}/joint/{a:.3f}/{c:.3f}/{h:.3f}"
            demand*=Random(key).uniform(.92,1.08)*max(.71,1.-.029*gap)
            wall.loads[u]=min(1.19,demand/max(.01,info['strength']))
        if severity<3 or b['grade']<2 or info['level']<2:continue
        # Keep arches, entry structures, shared awnings, stairs and rain
        # leaders. Their support extends beyond one replaceable panel.
        if side=='front' and (not base or style in ARCHED or style=='bay'):continue
        if side=='back' and (not tornado or abs(abs(u)-4)>.1):continue
        if side in ('east','west'):
            if abs(u)>9:continue
            if not base and style in SHOPS and u*(1 if side=='east' else -1)<1:continue
        rng=Random(f"{info['seed']}/panel/{base:.1f}/{side}/{u:.3f}")
        if not tornado:
            if style not in MODERN:continue
            limit=rng.uniform(.52,.99)
        elif style in MODERN:
            limit=rng.uniform(.42,.88)
        else:
            # Loss of non-structural masonry infill needs a stronger gust
            # than loss of sheet cladding. The framing stays in both cases.
            limit=rng.uniform(.60,.99) if style=='timber' else rng.uniform(.76,1.19)
        if demand>limit:wall.core.append(u)
    return wall


def _strip_skin(bm, mesh, wall, verts, faces, dims, rng, power, kind):
    """Strip only the outward part of the original veneer or spandrel.

    Retain the inner lining of the same solid, so daylight cannot pass through
    a wall with only finish damage. Fasteners meet the recessed substrate.
    """
    x,y,z,w,d,h = dims
    outer = y-d/2
    depth = min(.138,d*.67) if kind!='band' else d*.81
    plane = outer+depth
    original = faces[0].material_index
    support = _finish(mesh,'Exposed channels','#8a8984',.52)
    if kind=='timber':
        support = _finish(mesh,'Torn timber battens','#a0764e')
    backing = _finish(mesh,'Wet facade sheathing','#373735')
    insulation = _finish(mesh,'Fibrous insulation','#aa9878')
    for vert in verts:
        a,b,c = wall.uvz(vert.co)
        if b < y:
            vert.co = wall.xyz(a,plane,c)
    for f in faces:
        if f.normal.x*wall.x+f.normal.y*wall.y<.4:
            f.material_index=backing
    # Exposed subframing is confined to the volume vacated by this facing.
    count = max(1,ceil(w/.61))
    for j in range(count):
        u = x+w*((j+.5)/count-.5)
        if kind=='brick':
            for k in range(max(1,int(h/.5))):
                wall.box(bm,u,plane-.019,z-h/2+.075+k*.5,.047,.041,.023,support)
        else:
            wall.box(bm,u,plane-.034,z,min(w*.4,.048),.07,h,support)
            if w/count>.23 and rng.random()>.18+.52*power:
                length=h*rng.uniform(.2,.93)
                wall.box(bm,u+w/count*.25,plane-.017,z+(h-length)/2,
                         w/count*.38,.038,length,insulation)
    if kind=='brick':
        # Bond courses end in staggered steps where veneer has fallen.
        n=max(1,int(h/.085))
        sign=rng.choice((-1,1))
        reach=rng.uniform(.03,.29)
        for j in range(n):
            reach=min(.52,max(.026,reach+rng.uniform(-.11,.11)))
            length=w*reach
            wall.box(bm,x+sign*(w-length)/2,plane-depth/2,z-h/2+h*(j+.5)/n,
                     length,depth,h/n*.985,original)
    elif kind in ('metal','band') and rng.random()<.63:
        # A torn sheet stays on one row of fasteners. Continuously attached
        # strips with a shared crease avoid repeated independent triangles.
        sign=rng.choice((-1,1))
        vertical=h>w
        span,drop=(w,h) if vertical else (h,w)
        origin=(x,z+sign*drop/2) if vertical else (x+sign*drop/2,z)
        length=min(drop*.79,rng.uniform(.43,1.29))
        tip=rng.uniform(.38,1.12)*power
        for j in range(7):
            t=j/6
            trim=(t-.5)*span
            run=length*rng.uniform(.71,1.0)
            # Curl out of the envelope, with a kink at the cleat.
            def p(dist,out):
                u,v = (trim,-sign*dist) if vertical else (-sign*dist,trim)
                return wall.xyz(origin[0]+u,out,origin[1]+v)
            edge=[p(0,plane),p(0,outer-.018),p(run*.42,outer-.074),
                  p(run*(.42+.58*cos(tip)),outer-.074-.58*run*sin(tip)*(1-.24*t))]
            if j:
                for k in range(3):
                    _quad(bm,(last[k],last[k+1],edge[k+1],edge[k]),original)
            last=edge


def _buckled(verts,wall,dims,rng,power,inward=False):
    """A deglazed muntin may remain fixed at just one end."""
    x,y,z,w,d,h=dims
    vertical=h>w
    sign=rng.choice((-1,1))
    angle=rng.uniform(.37,1.13)*power
    tilt=rng.uniform(-.46,.46)*power
    length=h if vertical else w
    for v in verts:
        a,b,c=wall.uvz(v.co)
        run=sign*((c-z) if vertical else (a-x))+length/2
        drift=sign*run*(cos(angle)-1)
        if vertical:
            a+=tilt*run
            c+=drift
        else:
            a+=drift
            c-=abs(tilt)*run
        v.co=wall.xyz(a,b+run*sin(angle)*(1 if inward else -1),c)


def _drop_shards(bm,walls):
    """Remove all glazing remnants when their entire frame has departed."""
    lost=[]
    for f in bm.faces:
        mid=f.calc_center_median()
        for wall in walls:
            x,y,z=wall.uvz(mid)
            if abs(y-.114)<.02 and wall.opening(x) is not None:
                lost.append(f)
                break
    if lost:bmesh.ops.delete(bm,geom=lost,context='FACES')
    return len(lost)


def _hanging_stud(bm,wall,dims,rng,mat):
    """Leave a fractured section of a failed member bolted to the header."""
    x,y,z,w,d,h=dims
    top=z+h/2
    # Retain the fixing through the head panel which was just stripped.
    wall.box(bm,x,y,(top+3.36)/2,w,d,3.36-top,mat)
    bend,twist=rng.uniform(-.82,.82),rng.uniform(.21,1.14)
    length=h*rng.uniform(.28,.89)
    ring=[wall.xyz(x+i*w/2,y+j*d/2,top) for i,j,k in geo.cube[:4]]
    start=wall.xyz(x,y,top)
    for t,f in ((.47,.17),(.53,.72)):
        u,v=bend*f,twist*f
        start+=wall.direction(t*length*sin(u),-t*length*sin(v)*cos(u),-t*length*cos(v)*cos(u))
        segment=[start+wall.direction(i*w/2,j*d/2,0) for i,j,k in geo.cube[:4]]
        for j in range(4):
            _quad(bm,(ring[j-1],segment[j-1],segment[j],ring[j]),mat)
        ring=segment
    _quad(bm,ring[::-1],mat)


def _fallen(bm,wall,x,mat,rng,kind):
    """Broken lengths of jamb and head panel on the surviving floor edge."""
    # Keep clear of the stair cutout behind the rear and east walls.
    deep=wall.side in ('front','west') or wall.side=='east' and x<11
    reach=1.27 if deep else .43
    n=1 if kind=='frame' else rng.randint(5,14)
    for _ in range(n):
        a=rng.uniform(-.79,.79) if deep else rng.uniform(-.28,.28)
        u=x+rng.uniform(-.6,.6)
        if kind=='frame':
            w,d,h=rng.uniform(.19,.59),.056,.046
        elif kind=='panel':
            w,d,h=rng.uniform(.08,.25),rng.uniform(.041,.15),.023
        else:
            w=rng.uniform(.018,.124)
            d,h=w*rng.uniform(.34,.86),w*rng.uniform(.27,.88)
        margin=abs(w*sin(a))+abs(d*cos(a))
        v=rng.uniform(margin,reach-margin)
        centre=wall.opening(x)
        space=wall.pitch*.49-abs(w*cos(a))-abs(d*sin(a))
        u=centre+max(-space,min(space,u-centre))
        verts=[]
        for i,j,k in geo.cube:
            p=i*w*rng.uniform(.69,1)
            q=j*d*rng.uniform(.64,1)
            verts.append(bm.verts.new(wall.xyz(u+p*cos(a)-q*sin(a),v+p*sin(a)+q*cos(a),
                                                 .003+(h*rng.uniform(.37,1.2) if k>0 else 0))))
        for face in geo.quads:
            bm.faces.new([verts[i] for i in face]).material_index=mat


def _frontage(bm, mesh, walls, b, base, power, lost, *, seed=None):
    """Apply a correlated field centred on the actual breached windows."""
    vertices=list(bm.verts)
    polygons=list(bm.faces)
    if seed is None:seed=b['wind_damage']['seed']
    style=b['rule']['style']
    removed=set()
    changed=0
    for wall in walls:
        for a in wall.core:
            lost.append(tuple(wall.xyz(a,0,base+1.72)))
            # Rollers are tubes rather than boxes. Their owner and the
            # shade are removed with a failed opening. This narrow range
            # excludes columns, drain pipes and plantings.
            for v in vertices:
                u,d,z=wall.uvz(v.co)
                if .118<d<.214 and 2.36<z<3.21 and abs(u-a)<.49*wall.pitch:
                    if len(v.link_faces)==3 and len(v.link_edges)==3 and any(len(f.verts)==8 for f in v.link_faces):
                        removed.add(v)
    # Precompute topology first. The original vertex/face indices are stable
    # until the final deletion pass.
    for i,first in _boxes(mesh):
        verts=vertices[first:first+8]
        mid=(verts[0].co+verts[6].co)*.5
        wall=min(walls,key=lambda w:abs(w.uvz(mid)[1]))
        x,y,z=wall.uvz(mid)
        if not (-2.36<y<.17):continue
        anchor=min(wall.anchors,key=lambda p:abs(p-x))
        gap=abs(anchor-x)
        severity=wall.severities.get(anchor)
        local=wall.power(anchor,power)
        if severity and gap>=wall.pitch*.5:continue
        if gap>wall.pitch*(.53+local*.46):continue
        a,u,c=wall.uvz(verts[6].co-verts[0].co)
        w,d,h=abs(a),abs(u+wall.offset),abs(c)
        # Do not strip a continuous multi-bay beam for a single hit.
        if severity and w>wall.pitch+.2:continue
        dims=x,y,z,w,d,h
        faces=polygons[i:i+6]
        mat=mesh.materials[faces[0].material_index].name.split('.')[0]
        rng=Random(f'{seed}/skin/{base:.1f}/{wall.side}/{first}')
        stress=local*(1-.54*gap/wall.pitch)
        front=wall.side=='front'
        core=wall.opening(x)
        if core is not None and -.232<y<.17 and .01<z<3.335 and w<wall.pitch:
            # Preserve a narrow strip of the original pier through every
            # storey. Infill panels, glazing frames, sills and shades depart
            # together. Retain the upper header and independent balcony.
            if h>3.31 and y>.08 and mat.startswith(('panel','brick','cast')):
                side=1 if x>core else -1
                edge=x+side*w/2
                for v in verts:
                    u,t,r=wall.uvz(v.co)
                    v.co=wall.xyz(edge+side*max(-.148,side*(u-edge)),t,r)
                frame=_finish(mesh,'Exposed building frame','#736d63',.33)
                for face in faces:face.material_index=frame
            elif h<3.49:
                if abs(w-.052)<.003 and abs(d-.154)<.004 and h>1.1:
                    if rng.random()<.42:_hanging_stud(bm,wall,dims,rng,faces[0].material_index)
                    else:_fallen(bm,wall,x,faces[0].material_index,rng,'frame')
                elif w>1.3 and abs(z+h/2-3.34)<.004 and y>.09:
                    _fallen(bm,wall,x,faces[0].material_index,rng,'panel' if mat.startswith('panel') else 'block')
                removed.update(verts)
            else:continue
            changed+=1
            continue
        # Internal transoms and mullions only. Jambs continue to support
        # adjoining glass even when the next bay is open.
        frame=abs(y-.034)<.006 and ((abs(w-.052)<.003 and h>.8 and abs(d-.154)<.004)
                               or (w>1 and abs(h-.047)<.003 and abs(d-.148)<.004))
        if severity==1:
            # Brass pulls through a lost door pane cannot float in the gap.
            if not base and mat=='brass' and gap<.16 and abs(x)<.15 and -.10<y<-.02:
                removed.update(verts)
                changed+=1
            continue
        if severity==2 and frame and gap<wall.pitch*.41:
            _buckled(verts,wall,dims,rng,stress,inward=front and not base)
            changed+=1
            continue
        if severity==2 and not (mat.startswith('panel') or mat=='brass'):
            continue
        if frame and gap<wall.pitch*.41 and stress>.115+rng.random()*.28:
            if rng.random()<.69*stress:
                removed.update(verts)
            else:
                _buckled(verts,wall,dims,rng,stress,inward=front and not base)
        elif not base and mat=='brass' and gap<.16 and abs(x)<.15 and -.10<y<-.02:
            # Pulls fastened through a shattered glass door have no backing.
            removed.update(verts)
        elif front and -.58<y<-.31 and w>1.2 and .85<d<.99 and z>3:
            # Matched perimeter belts under the balcony or curtain wall.
            if stress<.19+rng.random()*.88:continue
            if h<.13:
                removed.update(verts)
            else:
                _strip_skin(bm,mesh,wall,verts,faces,dims,rng,local,'band')
        elif mat.startswith(('cast','brick','panel')) and -.08<y<.16 and .19<d<.27:
            kind=('metal' if mat.startswith('panel') else 'brick' if mat.startswith('brick')
                  else 'timber' if style=='timber' else 'cast')
            # Neighbouring bays have different fixing strengths. A stronger
            # run between weak seams survives even in a large glazing loss.
            bay=round(x/wall.pitch)
            resistance=Random(f'{seed}/joints/{base:.1f}/{wall.side}/{bay}').uniform(.64,1.31)
            threshold={'metal':.22,'brick':.52,'cast':.46,'timber':.31}[kind]
            if stress<resistance*(threshold+rng.random()*.68):continue
            _strip_skin(bm,mesh,wall,verts,faces,dims,rng,local,kind)
        elif front and mat=='#955b35' and h>3 and y<-.11 and stress>.26+rng.random()*.26:
            removed.update(verts)
        elif front and y<-.10 and abs((verts[1].co-verts[0].co).length-.069)<.003 and d>.35 and h>3 and stress>.31+rng.random()*.37:
            _buckled(verts,wall,dims,rng,stress*.64)
        else:
            continue
        changed+=1
        if severity and mat=='brass':
            continue
        if verts[0] in removed or mat.startswith('panel') or y<-.31 and .85<d<.99:
            lost.append((x if front else mid.x,mid.y,base+z))
    if removed:
        bmesh.ops.delete(bm,geom=list(removed),context='VERTS')
    return changed


def _projections(bm, mesh, wall, b, base, power):
    """Twist rail assemblies or the canvas shade around surviving fixings."""
    if power<.29:return 0
    rail=base>0 and b['rule']['style'] in ('loggia','tower','garden','hotel','resort','inn')
    shade=not base and b['rule']['style'] in ('cafe','arcade','bakery','corner','book')
    if not rail and not shade:return 0
    changed=0
    xyz=np.empty((len(mesh.vertices),3),'f')
    mesh.vertices.foreach_get('co',xyz.ravel())
    x,y,z=xyz.T
    bm.verts.ensure_lookup_table()
    if rail:
        # Keep the solid return panels (ending at y=-8.176) intact. The
        # front rail pivots about its fasteners just inside the slab edge.
        candidate=(y<-8.15)&(z>.037)&(z<1.6)
        if b['rule']['style'] in ('garden','resort'):
            candidate|=(y<-7.95)&(z>.68)&(z<1.85)
        candidate&=abs(y+8.176)>.001
    else:
        # Test in the sloping canopy's frame. Avoid moving nearby jamb
        # trim, sconces and masonry when the trailing edge drops.
        along=(y+7.08)*cos(.29)+(z-2.91)*sin(.29)
        depth=(z-2.91)*cos(.29)-(y+7.08)*sin(.29)
        candidate=((abs(depth)<.034)&(along<.011)&(along>-1.451) |
                   (abs(along+1.412)<.031)&(abs(depth+.107)<.109) |
                   (abs(along+1.36)<.03)&(abs(depth+.035)<.03))
    for focus in wall.anchors:
        idx=np.flatnonzero(candidate & (abs(x-focus)<wall.pitch*.49))
        if len(idx)<8:continue
        rng=Random(f"{b['wind_damage']['seed']}/projection/{base:.2f}/{focus:.2f}")
        local=wall.power(focus,power)
        if local<rng.uniform(.24,1.66 if rail else 1.31):continue
        angle=rng.uniform(.59,1.49)*min(local,1)
        side=rng.choice((-1,1))
        for i in idx:
            # The lower rail or the top fabric seam stays at its anchor.
            amount=.69+side*(x[i]-focus)*.58/wall.pitch
            turn=angle*amount
            py,pz=(-8.196,.167) if rail else (-7.08,2.91)
            y0,z0=y[i]-py,z[i]-pz
            v=bm.verts[int(i)]
            v.co.y=py+cos(turn)*y0-sin(turn)*z0
            v.co.z=pz+sin(turn)*y0+cos(turn)*z0
        changed+=1
    return changed


def _edge_position(point,a,q):
    axis=q-a
    x=max(0.,min(1.,(point-a).dot(axis)/axis.length_squared))
    return (point-a-x*axis).to_2d().length,x


def _storm_tears(b,corners,area,power,n,roof_hits,pitched):
    """Select disjoint runs of seams on a real sloping or flat roof face."""
    import wind_regions
    a,q,c,d=corners
    span=(q-a).length
    info=b['wind_damage']
    tornado=info['event']=='tornado'
    key=info['seed']+'/seams'
    if tornado:key+=f'/{a.x:.3f}/{a.y:.3f}/{q.x:.3f}/{q.y:.3f}'
    rng=Random(key)
    # Under changing wind a second edge can peel back on another run of
    # seams. Do not treat a pitched ridge as a second eave.
    edges=[(a,q)]
    if tornado and not pitched:edges.append((d,c))
    inward=Vector((a.y-q.y,q.x-a.x)).normalized()
    load=min(1.,.6*info['strength']+.4*power)

    def pressure(x,k):
        if not tornado:return load
        p=edges[k][0].lerp(edges[k][1],x)
        v=inward if k==0 else -inward
        return _local_load(b,p.x,p.y,v.x,v.y)

    # A measured coping failure precedes independent attachment failures.
    candidates=[]
    for point,severity in roof_hits:
        gap,x,k=min((*_edge_position(point,*edge),k) for k,edge in enumerate(edges))
        if gap<4.:candidates.append((x,severity,k))
    trials=wind_regions.count(area,n,info['level'],load,key,roof=True)
    for i in range(len(candidates),trials):
        if rng.random()>power*.9:continue
        x=rng.triangular(0.,1.,rng.choice((0.,1.)))
        k=max(range(len(edges)),key=lambda j:pressure(x,j)*rng.uniform(.68,1.24)) if tornado else 0
        local=pressure(x,k)
        if tornado and local<rng.uniform(.23,.61):continue
        grade=wind_regions.severity(b,local*rng.uniform(.77,1.08),f'{key}/{i}')
        candidates.append((x,grade,k))

    tears=[]
    for x,severity,k in candidates:
        x=(min(n-1,int(x*n))+.5)/n
        width=(0.,1.13,2.52,4.47)[severity]*rng.uniform(.78,1.25)
        extent=max(.66/n,width/span)
        if any(abs(x-t[0]) < extent+t[1]+1/n for t in tears):continue
        depth=(0.,.065,.26,.69)[severity]*power*rng.uniform(.68,1.14)
        if tornado:depth*=min(1.29,pressure(x,k)/max(.01,info['strength']))
        tears.append((x,extent,depth,severity,k))
    return tears


def _cover(bm,mesh,b,origin,power,pitched,*,roof_hits=None):
    """Replace the top finish at the windward edge, preserving the deck.

    A membrane recedes along torn seams. Pitched courses peel from the eaves,
    leaving a darker weather barrier and exposed wood battens under the tiles.
    """
    damage=b['wind_damage']
    tornado=roof_hits is not None and damage['event']=='tornado'
    angle=damage['direction']-b['yaw']
    wind=Vector((cos(angle),sin(angle),0))
    candidates=[]
    for f in bm.faces:
        if f.normal.z<.16 or len(f.verts)!=4 or f.calc_area()<24:continue
        if pitched and f.normal.z>.99:continue
        if not pitched and f.calc_area()<170:continue
        p=[v.co.copy() for v in f.verts]
        for j,a in enumerate(p):
            q=p[(j+1)%4]
            if abs(a.z-q.z)>.02 or (q-a).length<6:continue
            if pitched and a.z>min(v.z for v in p)+.02:continue
            out=(q-a).cross(f.normal).normalized()
            midpoint=(a+q)/2
            if tornado:
                inward=(-out).to_2d().normalized()
                score=_local_load(b,midpoint.x,midpoint.y,inward.x,inward.y)
                score+=max((.086*g for pt,g in roof_hits if _edge_position(pt,a,q)[0]<4.),default=0.)
            else:
                distance=(midpoint-origin).to_2d().length if origin else 0
                score=-out.dot(wind)-.1*distance
            candidates.append((score,f,p[j:]+p[:j]))
    if not candidates:return
    if not tornado:
        _,f,corners=max(candidates,key=lambda v:v[0])
        return _cover_face(bm,mesh,b,origin,power,pitched,roof_hits,f,corners)
    # Several roof slopes can be hit, each along its own eave. Pick a
    # single strip axis per polygon before changing any of the geometry.
    faces={}
    for score,f,p in sorted(candidates,key=lambda v:-v[0]):
        faces.setdefault(f,p)
    attached={f:[] for f in faces}
    for point,degree in roof_hits:
        nearest=min(faces,key=lambda f:_edge_position(point,*faces[f][:2])[0])
        attached[nearest].append((point,degree))
    patches=[]
    for f,p in faces.items():
        patches.extend(_cover_face(bm,mesh,b,origin,power,pitched,attached[f],f,p))
    return patches


def _cover_face(bm,mesh,b,origin,power,pitched,roof_hits,f,corners):
    a,b1,c,d=corners
    key=b['wind_damage']['seed']+'/cover'
    if roof_hits is not None and b['wind_damage']['event']=='tornado':
        key+=f'/{a.x:.3f}/{a.y:.3f}/{b1.x:.3f}/{b1.y:.3f}'
    rng=Random(key)
    material=f.material_index
    normal=f.normal.copy()
    span=(b1-a).length
    n=max(9,round(span/(.91 if pitched else 1.21)))
    if roof_hits is not None:
        tears=_storm_tears(b,corners,f.calc_area(),power,n,roof_hits,pitched)
        if not tears:return []
        areas=[0.]*len(tears)
    # The slab's original top face is the roof covering. Remove that face
    # before the exposed insulation and surviving membrane are laid out.
    bm.faces.remove(f)
    if pitched:
        backing=_finish(mesh,'Pitched deck felt','#433934')
    else:
        from finishes import courses
        courses('Exposed roof board','#87795f','#c0af8d',2.44,1.22,.011,(1,1,1),.5,.89)
        backing=_finish(mesh,'Exposed roof board','#a59876')
    strip=_finish(mesh,'Damp roof battens','#917454') if pitched else _finish(mesh,'Torn bitumen','#383734')
    if roof_hits is None:
        start=max(.096,min(.904,(origin-a).dot((b1-a).normalized())/span)) if origin else rng.choice((.19,.81))
        extent=rng.uniform(.39,.69)*power
        depth=rng.uniform(.38,.84)*power
    run=0
    for j in range(n):
        prev,run=run,(j+1)/n
        p,q=a.lerp(b1,prev),a.lerp(b1,run)
        s,r=d.lerp(c,prev),d.lerp(c,run)
        if roof_hits is not None:
            gap,index=min((abs((prev+run)*.5-x)/size,i)
                          for i,(x,size,_,_,_) in enumerate(tears))
            depth=tears[index][2]
            if tears[index][4]:p,q,r,s=r,s,p,q
        else:
            gap=abs((prev+run)*.5-start)/extent
        if gap>=1:
            _quad(bm,(p,q,r,s),material)
            continue
        loss=min(.91,depth*(1-.71*gap)*rng.uniform(.69,1.16))
        # Follow an installation seam, with a frayed lip at the free end.
        l,h=p.lerp(s,loss),q.lerp(r,loss)
        if roof_hits is not None:
            areas[index]+=.5*((q-p).cross(h-p).length+(h-p).cross(l-p).length)
        _quad(bm,(p,q,h,l),backing)
        _quad(bm,(l,h,r,s),material)
        if pitched:
            runlen=(l-p).length
            for k in range(int(runlen/.42)):
                u=(k+.45)*.42/runlen
                t=min(1,u+.047/runlen)
                _quad(bm,[v+normal*.013 for v in (p.lerp(l,u),q.lerp(h,u),q.lerp(h,t),p.lerp(l,t))],strip)
        else:
            # A creased strip remains attached at the transition to the intact
            # cover. Its projection cannot extend beyond the actual torn area.
            length=min(.94,(l-p).length*.55)
            for k in range(5):
                u=k/4
                root=l.lerp(h,u)
                axis=(p.lerp(q,u)-root).normalized()
                lift=normal*length*rng.uniform(.22,.49)
                lip=[root,root+axis*length*.33+lift*.28,root+axis*length*.42+lift,
                     root-axis*length*rng.uniform(.04,.32)+lift*.89]
                if k:
                    for m in range(3):
                        _quad(bm,(prior[m],lip[m],lip[m+1],prior[m+1]),strip)
                prior=lip
    if roof_hits is not None:
        return [(d.lerp(c,x) if far else a.lerp(b1,x),severity,m2)
                for (x,_,_,severity,far),m2 in zip(tears,areas) if m2>0.]
    return a.lerp(b1,start)


def _replace(result, module, edits):
    """Copy only changed branches and retain all previously broken glass."""
    # A broken pane has already caused the variant builder to clone this
    # branch. Reuse its private collection instead of leaking an orphan
    # instance and mesh for every damaged floor of a large scene.
    previous=module.instance_collection
    if module.users==1 and previous.users==1 and previous.name.startswith('Wind module '):
        for ob,mesh in edits.items():
            clone=ob.copy()
            clone.data=mesh
            previous.objects.unlink(ob)
            previous.objects.link(clone)
            if ob.users==0:
                old=ob.data
                bpy.data.objects.remove(ob)
                if old.users==0:bpy.data.meshes.remove(old)
        return
    target=bpy.data.collections.new('Exposed envelope')
    for ob in module.instance_collection.objects:
        if ob in edits:
            clone=ob.copy()
            clone.data=edits[ob]
            target.objects.link(clone)
        else:target.objects.link(ob)
    copy=module.copy()
    copy.instance_collection=target
    result.objects.unlink(module)
    result.objects.link(copy)


def apply(result,b):
    if 'lot' in b or not b['grade']:return
    damage=b['wind_damage']
    level=damage.get('level',1 if b['grade']==1 else 3)
    power=min(1.18,damage['strength']*(0,.49,.84,1.19)[level])
    if b['grade']==1:power*=.72
    if damage.get('event')=='tornado':power*=1.12
    flat=list(result.get('wind_points',()))
    points=list(zip(flat[::3],flat[1::3],flat[2::3]))
    adaptive=damage.get('region_model')==1 and damage['event'] in ('hurricane','tornado')
    severities=result.get('wind_severities',())
    if adaptive and (len(flat)!=3*len(severities) or any(g not in (1,2,3) for g in severities)):
        raise ValueError(f"{b['id']} missing wind severity for a failed pane")
    core=[] if adaptive else _legacy_core(b,points)
    centres=points
    if adaptive and damage['event']=='tornado' and points:
        origins=list(result.get('wind_region_origins',()))
        groups=list(result.get('wind_groups',()))
        if len(groups)!=len(points) or len(origins)%3 or any(not 0<=k<len(origins)//3 for k in groups):
            raise ValueError(f"{b['id']} missing tornado region for a failed pane")
        centres=[origins[k*3:k*3+3] for k in groups]
    if adaptive:
        roof_points=list(result.get('roof_points',()))
        roof_severities=list(result.get('wind_roof_severities',()))
        measured=len(roof_severities)
        if len(roof_points)!=3*len(roof_severities) or any(g not in (1,2,3) for g in roof_severities):
            raise ValueError(f"{b['id']} missing wind severity for a failed roof section")
        cover_areas=[]
    opened=0
    pitched=b['rule']['roof'] in ('hip','gable','mansard','saw')
    roof_name='Roofline' if pitched else 'Roof slab'
    losses=[]
    count=0
    for module in list(result.objects):
        if not module.instance_collection:continue
        base=module.location.z
        roof=module.name.startswith(roof_name) and b['rule']['roof']!='glass'
        front='facade' in module.name
        walls=[]
        if roof:
            if power<.41:continue
        elif module.name.startswith('L') and (front or 'sides' in module.name):
            # Set-back towers narrow in whole metre steps per side. Round
            # out projecting trim and drain pipes before locating the wall.
            solid=next((o for o in module.instance_collection.objects
                        if o.type=='MESH' and not o.get('transparency')),None)
            if not solid:continue
            half=round(max(abs(c[0]) for c in solid.bound_box))
            if half<5:half=b['width']/2
            n=b['rule']['bays']
            if not base and not n%2:n+=1
            for side in (('front',) if front else ('east','west','back')):
                if adaptive:
                    wall=_storm_wall(b,side,half,2*half/n if front else 4,base,points,severities,centres)
                    if wall:
                        opened+=len(wall.core)
                        walls.append(wall)
                    continue
                anchors=_anchors(points,side,base,half)
                if not anchors:continue
                full=_anchors(core,side,base,half)
                if not base and side in ('front','back'):
                    full=[u for u in full if abs(u)>.5]  # retain entry canopies
                if front:
                    style=b['rule']['style']
                    # Arches, projecting bays and striped awnings have
                    # independent framing spanning more than one opening.
                    if style in ('bay','grand','stone','inn','hall','library','book','arcade') or (
                            not base and style in ('corner','cafe','bakery','depot','workshop','garage')):
                        full=[]
                opened+=len(full)
                walls.append(Wall(side,half,anchors,2*half/n if front else 4,full))
            if not walls:continue
        else:continue
        edits={}
        for ob in module.instance_collection.objects:
            if ob.type!='MESH':continue
            glass=ob.get('transparency')
            if glass and not any(w.core for w in walls):continue
            mesh=ob.data.copy()
            bm=bmesh.new()
            try:
                bm.from_mesh(mesh)
                if glass:
                    changed=bool(_drop_shards(bm,walls))
                elif roof:
                    origin=Vector(result['roof_origin']) if result.get('roof_origin') else None
                    if adaptive:
                        hits=[(Vector(roof_points[i*3:i*3+3])-module.location,s)
                              for i,s in enumerate(roof_severities[:measured])]
                        patches=_cover(bm,mesh,b,hits[0][0] if hits else None,power,pitched,
                                       roof_hits=hits) or []
                        for point,severity,area in patches:
                            roof_points.extend(point+module.location)
                            roof_severities.append(severity)
                            cover_areas.append(area)
                        changed=bool(patches)
                    else:
                        source=_cover(bm,mesh,b,origin,power,pitched)
                        changed=source is not None
                        if changed:
                            xyz=list(source+module.location)
                            result['roof_points']=list(result.get('roof_points',()))+xyz
                            if not origin:result['roof_origin']=xyz
                    if changed:
                        result['wind_roof']='flashing'
                        result['wind_cover_loss']=True
                else:
                    changed=_projections(bm,mesh,walls[0],b,base,power) if front else 0
                    changed+=_frontage(bm,mesh,walls,b,base,power,losses)
                if changed:
                    bm.normal_update()
                    bm.to_mesh(mesh)
                    mesh.update()
                    edits[ob]=mesh
                    count+=changed
                else:bpy.data.meshes.remove(mesh)
            finally:bm.free()
        if edits:_replace(result,module,edits)
    if adaptive and cover_areas:
        result['roof_origin']=roof_points[:3]
        result['roof_points']=roof_points
        result['wind_roof_severities']=roof_severities
        result['wind_cover_areas']=cover_areas
        result['wind_cover_regions']=len(cover_areas)
    # Avoid duplicate fragment showers when several members of one bay fail.
    unique={}
    for x,y,z in losses:
        key=(round(x/2),round(y/2))
        if adaptive:key+=(int(z/3.6),)
        unique.setdefault(key,(x,y,z))
    result['wind_envelope_changes']=count
    if opened:result['wind_open_bays']=opened
    if unique:
        launches=unique.values() if adaptive else list(unique.values())[:16]
        result['envelope_points']=[v for p in launches for v in p]

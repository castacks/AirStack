"""Extreme timber dwelling fire losses. Geometry stays in local parcel metres.

NIST TN 2128 (Camp Fire) shows ash and tangled dark remnants concentrated
at foundations, with occasional vertical masonry and surviving nearby yards.
The plan selects these sites. No flame or window vent survives this stage.
"""
from ast import literal_eval
from math import cos, exp, floor, hypot, pi, sin, tau
from random import Random

import bmesh
import bpy
from mathutils import Vector
import botany
import geo
import landscape as land
import suburb_homes as homes
import streets
from quake import shard
from residential_collapse import _plank
from residential_failure import detached_failure


def _materials():
    botany.weather('burned soil','#191714','#645748',2.8,48,.024)
    botany.weather('mineral ash','#242120','#bbb5a9',.74,31,.053)
    botany.weather('ash fringe','#1e1917','#999380',1.38,43,.038)
    botany.weather('coal bed','#181616','#817971',2.4,38,.041)
    botany.weather('blackened stud','#100f10','#42342a',3,25,.016,stretch=(1,1,.29))
    botany.weather('oxidised wire','#312922','#928878',4.3,47,.006,.57,metal=.56)
    # Keep the mortar dark. A normal facade's bright mortar grid makes a
    # scorched chimney read as an untouched building, especially in sunlight.
    botany.weather('burned brick','#211f1d','#654337',3.6,38,.013,stretch=(1,1,.44))
    botany.weather('smoke stained brick','#100f10','#3b322f',3.1,41,.012,stretch=(1,1,.37))
    botany.weather('powdered masonry','#504b45','#aca69b',3.2,38,.016)
    botany.weather('scorched joint','#24201f','#554b44',3.,43,.009)


def _masonry(x,y,base,w,d,h,rng,broken=True):
    """Staggered courses around a soot-dark core, with localized spalling.

    A cooler side can retain red clay. The exposed top catches pale ash.
    Use real material changes so the pattern survives simplified USD shading.
    """
    count=max(1,round(h/.092))
    rise=h/count
    angle=rng.uniform(-pi,pi)
    geo.box((x,y,base+.5*(h-.016)),(w-.045,d-.045,h-.016),'scorched joint')
    for i in range(count):
        z=base+(i+.5)*rise
        for j in range(4):
            a=j*pi*.5
            long,short=(w,d) if j%2==0 else (d,w)
            # Stop short of the corner on alternate faces.
            length=long-(.052 if (i+j)%2 else 0)
            n=max(1,round(length/.236))
            left=-.5*length
            cuts=[left]+[left+length*(k+.5*(i%2))/n for k in range(1-i%2,n)]+[-left]
            for l,r in zip(cuts,cuts[1:]):
                f=(l+r)*.5
                side=short*.5-.014
                heat=.59+.24*cos(a-angle)+.15*sin(z*3+f*4+a)+rng.uniform(-.18,.18)
                mat='smoke stained brick' if heat>.46 else 'burned brick'
                if (broken and i==count-1 and rng.random()<.36) or rng.random()<.021:continue
                if z-base<.32 and rng.random()<.35:mat='powdered masonry'
                px=x+cos(a)*f-sin(a)*side
                py=y+sin(a)*f+cos(a)*side
                geo.box((px,py,z),(r-l-.007,.031,rise-.008),mat,(0,0,a))
    if broken:
        for i in range(max(1,int(w*d*40))):
            px=x+rng.uniform(-.41,.41)*w
            py=y+rng.uniform(-.4,.4)*d
            shard(px,py,base+h-.01,min(.21,w*.36),min(.16,d*.33),rng.uniform(.017,.056),
                  rng.choice(('powdered masonry','coal bed','burned brick')),rng,(0,0,rng.uniform(-pi,pi)))


def _site(base,cx,front,w,d,drive,wing,flue):
    """Keep the source yard and actual concrete footings, porch and steps.

    suburb_scene.parcel batches the yard before suburb_homes.draw starts
    with the foundation. Locate that boundary by geometry, not a fixed index.
    Read the actual garage slab and chimney cap from this specific asset.
    """
    garage = cap = porch = None
    for ob in base.objects:
        if ob.type!='MESH' or ob.get('transparency'):
            continue
        mesh=ob.data
        keep=[]
        yard=True
        for face in mesh.polygons:
            x,y,z=face.center
            concrete=mesh.materials[face.material_index].name.startswith('concrete')
            if concrete and face.normal.z>.99:
                if abs(z-.294)<.001 and abs(x-cx)<.001 and abs(y-front-d/2)<.001 and abs(face.area-w*d)<.01:
                    yard=False
                elif abs(z-.298)<.001 and abs(y-front+.75)<.001:
                    porch=face.area/1.47
                elif wing and abs(x-drive)<.001 and abs(z-.107)<.001 and face.area>wing*7:
                    garage=face.area/wing
                elif z>3 and abs(x-flue[0])<.001 and abs(y-flue[1])<.001 and abs(face.area-.973*.711)<.001:
                    cap=z-.0605
            if yard or (concrete and z<=.30):
                keep.append(face)
        if yard:
            continue
        vertices={}
        faces=[tuple(vertices.setdefault(i,len(vertices)) for i in f.vertices) for f in keep]
        dest=bpy.data.meshes.new('Surviving yard and foundations')
        dest.from_pydata([mesh.vertices[i].co for i in vertices],[],faces)
        for mat in mesh.materials:
            dest.materials.append(mat)
        dest.polygons.foreach_set('material_index',[f.material_index for f in keep])
        dest.update()
        clone=ob.copy()
        clone.data=dest
        return clone,garage,cap,porch,len(mesh.polygons)-len(keep)
    raise ValueError(f"No intact dwelling foundation in {base.name}")


def _apron(cx,y,w,d,z,lot,rng,door=None,porch=None):
    """Ash spills from individual floor bays onto the surrounding turf."""
    u=rng.uniform
    for x0,y0,dx,dy,length in ((cx-w/2,y,1,0,w),(cx+w/2,y,0,1,d),
                               (cx+w/2,y+d,-1,0,w),(cx-w/2,y+d,0,-1,d)):
        n=int(length/.135)
        vs=[]
        fs=[[],[],[]]
        a,b,c=u(0,tau),u(0,tau),u(0,tau)
        for i in range(n+1):
            t=i*length/n
            x,y1=x0+dx*t,y0+dy*t
            reach=1.44+.55*sin(t*1.21+a)+.34*sin(t*3.27+b)+u(-.097,.097)
            spill=max(0,.34+.39*sin(t*1.62+c)+.16*sin(t*4.36+b))
            # Some of the debris spills onto the porch instead of the ground.
            on_steps=porch and dx==1 and abs(x-door)<porch/2
            level=.30 if on_steps else .03
            lip=z+.01+u(.03,.25)*spill
            rings=((-0.12,lip),(.46*spill,level+(lip-level)*.57),
                   (.92*spill+.025,level+.011),(.62*reach+.66*spill,.029),
                   (reach+.44*spill,.004))
            for r,h in rings:
                ox=max(-lot/2+.02,min(lot/2-.02,x+dy*r))
                vs.append((ox,y1-dx*r,h+u(-.012,.013)))
            if i:
                for m in range(4):
                    j=i*5+m
                    fs[min(2,m)].extend(((j-5,j-4,j+1),(j-5,j+1,j)))
            if i and rng.random()<.63:
                r=u(.86,1.03)*spill
                X=x+dy*r
                if abs(X)<lot/2-.18:
                    size=u(.071,.24)
                    shard(X,y1-dx*r,level+.018,size*1.92,size,size*.57,
                          rng.choice(('coal bed','mineral ash','blackened stud')),rng,
                          (u(-.45,.45),u(-.32,.32),u(-pi,pi)))
        geo.surface_mesh(vs,zip(fs,('mineral ash','ash fringe','burned soil')))


def _deposit(cx,y,w,d,z,levels,rng):
    """Low uneven piles over the slab. Sample the same triangles for remnants."""
    u=rng.uniform
    nx,ny=int(w/.23),int(d/.23)
    dx,dy=w/nx,d/ny
    x0=cx-w/2
    lumps=[(u(0,w),u(0,d),u(.13,.26)*levels,u(.34,1.85)) for _ in range(int(w*d*.11))]
    verts=[]
    faces=[]
    for j in range(ny+1):
        for i in range(nx+1):
            x,t=dx*i,dy*j
            edge=min(x,w-x,t,d-t)
            h=sum(a*exp(-((x-X)**2+(t-Y)**2)/r) for X,Y,a,r in lumps)
            top=z+min(1,edge*1.87)*(.103+min(.79,h)+u(-.09,.105))+u(-.019,.044)
            k=len(verts)
            verts.append((x0+x,y+t,top))
            if i and j:
                faces.extend(((k-nx-2,k-nx-1,k),(k-nx-2,k,k-1)))
    geo.poly(verts,faces,'mineral ash')
    def height(x,t):
        p=max(0,min(nx,(x-x0)/dx))
        q=max(0,min(ny,(t-y)/dy))
        i,j=min(nx-1,floor(p)),min(ny-1,floor(q))
        p,q=p-i,q-j
        k=i+j*(nx+1)
        h0,h1,h2,h3=(verts[a][2] for a in (k,k+1,k+nx+1,k+nx+2))
        return max(z,h0*(1-max(p,q))+h3*min(p,q)+h1*max(0,p-q)+h2*max(0,q-p))
    return height


def _wreckage(cx,y,w,d,z,levels,rng):
    u=rng.uniform
    height=_deposit(cx,y,w,d,z,levels,rng)
    left=cx-w/2
    for j in range(int(w*d*5.1)):
        x,t=left+u(0,w),y+u(0,d)
        a=.057+.285*rng.random()**2
        mat=rng.choice(('coal bed','coal bed','blackened stud','mineral ash','mineral ash','oxidised wire'))
        shard(x,t,height(x,t),a*1.43,a*u(.31,.97),a*u(.16,.55),mat,rng,
              (u(-.66,.66),u(-.58,.58),u(0,pi)))
    # Clusters of charred floor joists and roof members folded into the ash.
    for _ in range(int(w*d*.12)):
        x,t=left+u(.12,.88)*w,y+u(.12,.88)*d
        angle=rng.choice((0,pi/2))+u(-.68,.68)
        for j in range(rng.randrange(2,7)):
            a=angle+u(-.28,.28)
            half=u(.38,1.84)
            ends=[]
            for s in (-1,1):
                X=max(left,min(left+w,x+cos(a)*half*s-sin(a)*j*.21))
                Y=max(y,min(y+d,t+sin(a)*half*s+cos(a)*j*.21))
                ends.append((X,Y,height(X,Y)+.014))
            if abs(ends[0][0]-ends[1][0])+abs(ends[0][1]-ends[1][1])>.38:
                _plank(*ends,u(.052,.148),u(.048,.135),'blackened stud',rng)
    # Bent straps and cable loops arch out of the debris and back into it.
    for _ in range(int(w*d*.16)):
        x,t=left+u(.18,.82)*w,y+u(.18,.82)*d
        a=u(0,tau)
        span,rise=u(.28,1.18),u(.18,.61)
        for strand in range(rng.randint(1,3)):
            r=u(.009,.024)
            last=None
            for j in range(9):
                angle=pi*j/8
                f=cos(angle)*span+u(-.082,.082)
                g=.093*strand+u(-.054,.054)
                X=x+f*cos(a)-g*sin(a)
                Y=t+f*sin(a)+g*cos(a)
                pt=(X,Y,height(X,Y)+rise*sin(angle)-.047)
                if last:
                    geo.rod(last,pt,r,'oxidised wire',5)
                last=pt


def _draw(lot,garage,cap,porch,flue,seed):
    _materials()
    rng=Random(seed+'/burnout')
    u=rng.uniform
    kind=lot['kind']
    w,d,levels,wing,cx,door,drive,side=homes.plan(kind,lot['seed'])
    front=lot['setback']
    design=detached_failure(kind,lot['seed'],0,front)
    with geo.group('Settled ash and burned framing'):
        _apron(cx,front,w,d,.294,lot['w'],rng,door,porch)
        _wreckage(cx,front,w,d,.294,levels,rng)
        if garage:
            _apron(drive,front-.6,wing,garage,.107,lot['w'],rng)
            _wreckage(drive,front-.6,wing,garage,.107,1+int(design['loft']),rng)
    with geo.group('Standing remnants'):
        # Porch pier locations follow suburb_homes.draw.
        for s in ((-1,1) if porch else ()):
            x=door+s*(porch/2-.165)
            _masonry(x,front-1.271,.298,.278,.278,.542,Random(f'{seed}/pier/{s}'))
            if rng.random()<.55:
                _plank((x,front-1.271,.82),(x+u(-.12,.12),front-1.27,u(1.14,2.15)),
                       .129,.121,'blackened stud',rng)
        for j in range(rng.randint(3,8)):
            x=cx+rng.choice((-1,1))*(w/2-.09)
            y=front+u(.28,d-.28)
            _plank((x,y,.29),(x+u(-.22,.22),y+u(-.25,.25),u(.69,2.33)),
                   .09,.13,'blackened stud',rng)
        if design['material']=='brick':
            # A stepped course of veneer at the surviving outer corner.
            x=cx-side*(w/2-.09)
            for i in range(rng.randint(6,14)):
                h=.1*max(1,round(17-1.9*i+u(-2,2)))
                geo.box((x,front+.125+.25*i,.294+h/2),(.18,.25,h),'burned brick')
        if cap:
            x,t=flue
            intact=rng.random()<.46
            h=cap if intact else u(.96,cap*.69)
            chips=Random(seed+'/flue')
            _masonry(x,t,.29,.863,.594,h-.29,chips,not intact)
            if intact:
                geo.box((x,t,h-.15),(.947,.675,.13),'burned brick')
                geo.box((x,t,h),(.973,.711,.121),'coal bed')
                for s in (-1,1):
                    geo.rod((x+s*.218,t,h),(x+s*.218,t,h+.221),.119,'burned brick',9)
            else:
                for i in range(3):
                    if chips.random()<.28:continue
                    geo.box((x+.26*(i-1),t,h+.05),(.257,.56,.10),'smoke stained brick',(0,0,u(-.07,.07)))
                    shard(x+.26*(i-1),t,h+.103,.238,.52,.021,'powdered masonry',chips)


def _body(coat,model,stage,end):
    """Use the current vehicle recipe. Only the burned instance loses parts."""
    botany.weather('heat scaled metal','#272320','#a38a70',2.7,43,.006,.65,metal=.39)
    streets.car(coat,model,False)
    for obj in geo.parent.objects:
        if obj.type!='MESH':continue
        mesh=obj.data
        slots=[m.name for m in mesh.materials]
        metal=len(slots)
        for name in ('heat scaled metal','coal bed','oxidised wire'):
            mesh.materials.append(geo.getmat(name))
        bm=bmesh.new()
        try:
            bm.from_mesh(mesh)
            lost=[]
            for f in bm.faces:
                name=slots[f.material_index]
                if stage==1:
                    x,y,z=f.calc_center_median()
                    if end*x<-.09+.24*sin(6*y+3*z):continue
                if name.startswith(('Vehicle window','Vehicle seat fabric')) or (
                        stage==2 and name.startswith('Vehicle sidewall')):
                    lost.append(f)
                elif name.startswith('Vehicle paint'):
                    f.material_index=metal
                elif name.startswith('Vehicle wheel'):
                    f.material_index=metal+2
                else:
                    f.material_index=metal+1
            bmesh.ops.delete(bm,geom=lost,context='FACES')
            if stage==2:
                # A consumed tyre leaves the rim resting on the driveway.
                dz=min(v.co.z for v in bm.verts)
                for v in bm.verts:v.co.z-=dz
            bm.to_mesh(mesh)
        finally:
            bm.free()
        mesh.update()
        obj['fire_vehicle_stage']=stage


def _parking(item,footprints,info):
    """Measure from the actual near bumper corners to the burned slabs."""
    source=item.instance_collection
    if not source or not source.name.startswith("Shared ('car',"):
        return item
    _,coat,model,_=literal_eval(source.name[7:source.name.rfind(')')+1])
    length,width=streets.FLEET[model].footprint
    def gap(end,side):
        x,y,_=item.matrix_basis@Vector((end*length/2,side*width/2,0))
        return min(hypot(max(0,abs(x-X)-w/2),max(0,abs(y-Y)-d/2))
                   for X,Y,w,d in footprints)
    distance,end=min((gap(end,side),end) for end in (-1,1) for side in (-1,1))
    if distance>2.65:return item
    rng=Random(f"{info['seed']}/driveway/{item.location.x:.3f}")
    stage=2 if distance<rng.uniform(1.28,1.86) else 1
    if stage==2:end=0
    clone=item.copy()
    key=('burned car',coat,model,stage,end)
    clone.instance_collection=land.template(key,_body,coat,model,stage,end)
    clone['fire_vehicle_stage']=stage
    clone['fire_gap_m']=distance
    return clone


def variant(base,b):
    """Replace consumed structure alone. Keep all actual lot instances."""
    lot=b['lot']
    info=b['fire_damage']
    key=('burnout',info['seed'],b['kind'],lot['seed'])
    if key in land.templates:
        return land.templates[key]
    w,d,_,wing,cx,_,drive,side=homes.plan(b['kind'],lot['seed'])
    front=lot['setback']
    flue=cx-side*w*.328,front+d*.626
    yard,garage,cap,porch,count=_site(base,cx,front,w,d,drive,wing,flue)
    result=land.template(key,_draw,lot,garage,cap,porch,flue,info['seed'])
    result.objects.link(yard)
    footprints=[(cx,front+d/2,w,d)]
    if garage:footprints.append((drive,front-.6+garage/2,wing,garage))
    for item in base.objects:
        if item.type=='EMPTY':
            result.objects.link(_parking(item,footprints,info))
    for key in base.keys():
        result[key]=base[key]
    result['fire_focus']=[*info['local_focus'],.81]
    result['fire_normal']=info['normal']
    result['fire_scorched']=count
    result['fire_lights_off']=sum(ob.type=='LIGHT' for ob in base.objects)
    result['fire_panes']=0
    result['fire_burnout']=True
    return result

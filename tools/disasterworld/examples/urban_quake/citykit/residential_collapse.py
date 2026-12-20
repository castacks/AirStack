"""Pancaked light-frame dwellings. The built footprint is local to the original lot.

An intact or partially damaged house remains a library instance. A full failure
keeps its own foundation, driveway, cars and yard, then builds the settled
floor/roof sections against a shared irregular rubble surface. No bpy imports
are required to evaluate the source envelopes.
"""
from math import atan2, ceil, cos, floor, hypot, pi, sin
from random import Random

import impact
import suburb_homes as homes
import residential_failure

KINDS = tuple(homes.DRIVES)


def _key(b):
    lot = b['lot']
    return f"{b['kind']}/{lot['seed']}/{b.get('collapse_seed',b.get('id',0))}"


def sources(b):
    """Outward failure fans in lot coordinates, usable by either scene backend."""
    p = b['lot']
    kind, seed = b['kind'], p['seed']
    w, d, levels, wing, cx, walk, drive, side = homes.plan(kind,seed)
    y = p['setback']
    state = residential_failure.detached_failure(kind,seed,2,y)
    m = state['material']
    rng = Random(_key(b)+'/throw')
    h = levels*homes.FLOOR+1.52
    # The floor edge, the sloping roof and the garage header separate. The
    # heaviest front fragments stop short of the lighter timber battens.
    result = [impact.source('front-wall',cx,y,-pi/2,w,rng.uniform(.64,.86)*h,h,m),
              impact.source('eaves',cx+side*w*.13,y-.48,-pi/2,w*.78,
                            min(y+2.4,rng.uniform(.91,1.31)*h),h+.73,'timber')]
    if wing:
        z = 6.86 if state['loft'] else 4.07
        result.append(impact.source('garage-header',drive,y-.64,-pi/2,wing-.12,
                                    min(y+.4,z*rng.uniform(.98,1.27)),z,m))
    # One gable rolls out sideways. Keep the source and the geometry inside
    # the lot, clear of the rear fences and the neighbours' foundation.
    x = cx-side*w*.5
    result.append(impact.source('gable',x,y+d*.36,pi if side==1 else 0,d*.54,
                                min(p['w']/2-abs(x)-.42,rng.uniform(1.73,3.26)),h,m))
    return result


def _yard(b, fans):
    """Reuse the baseline site's seeded yard, replacing only struck instances."""
    import geo
    import landscape as land
    import streets
    import suburb_yards as yards
    from mathutils import Matrix
    p=b['lot']
    start=len(geo.parent.objects)
    # The same design seed restores even the small backyard objects.
    geo.box((0,p['d']/2,-.102),(p['w']-.006,p['d']-.006,.20),'park loam')
    yards.draw(b['kind'],p['seed'],0,p['w'],p['d'],p['setback'])
    inv=(geo.local_root@geo.M).inverted()
    cars=[]
    descriptors={v:k for k,v in land.templates.items()}
    for ob in list(geo.parent.objects)[start:]:
        spec=descriptors.get(ob.instance_collection)
        if not spec or spec[0] not in ('car','letter box','path light','cart','tree',
                                       'bush','flowers','_condenser'):continue
        category=spec[0]
        pose=inv@ob.matrix_basis
        x,y,z=pose.translation
        yaw=atan2(pose[1][0],pose[0][0])
        car=category=='car'
        if car:cars.append((x,y))
        length,width=streets.FLEET[spec[2]].footprint if car else (.63,.63)
        contact=impact.resolve(fans,x,y,yaw,length,width,category)
        impact.tag(ob,contact)
        if not contact:continue
        if car:
            coat,model=spec[1:3]
            hit=impact.car_hit(contact)
            new=land.template(('car',coat,model,hit),streets.car,coat,model,hit)
            ob.instance_collection=new
            if contact['severity']==2:
                src=next(f for f in fans if f['key']==contact['source'])
                if src['angle']==-pi/2:yards._lodged(new,src,x,y,yaw)
        elif category in ('bush','flowers'):
            ob.scale*=.19
        elif category=='_condenser':
            ob.matrix_basis=ob.matrix_basis@Matrix.Rotation(.27,4,'Y')
            ob.location.z+=.093
        elif category=='tree':
            ob.matrix_basis=ob.matrix_basis@Matrix.Rotation(.17*contact['severity'],4,'X')
        else:
            tip=1.45 if category!='letter box' else .73
            ob.matrix_basis=ob.matrix_basis@Matrix.Rotation(tip,4,'X')
            ob.location.z+=.35 if category=='cart' else .064
    return cars


class _Mound:
    """Randomized triangle mesh with exact support heights for fallen members."""
    def __init__(self, x,y,w,d,peak,rng):
        from geo import surface_mesh
        self.x=x
        self.y=y
        self.w=w
        self.d=d
        self.peak=peak
        self.a=x-w/2-1.4
        self.b=y-1.66
        self.n=ceil((w+2.8)/.57)
        self.m=ceil((d+3.32)/.57)
        self.dx=(w+2.8)/self.n
        self.dy=(d+3.32)/self.m
        raw=[]
        piles=[(rng.uniform(-.42,.42),rng.uniform(.1,.96),rng.uniform(.31,.66)) for i in range(5)]
        axis=rng.choice((-1,1))
        for j in range(self.m+1):
            for i in range(self.n+1):
                X,Y=self.a+i*self.dx,self.b+j*self.dy
                u,v=(X-x)/w,(Y-y)/d
                edge=min(.5-abs(u),v,1-v)
                rim=min(1,max(0,(edge+.113+rng.uniform(-.029,.029))*5.2))
                if i in (0,self.n) or j in (0,self.m):rim=0
                height=.39+.19*axis*u+.09*sin(v*13)+rng.uniform(-.124,.118)
                height+=max(0,max(z*(1-3.6*hypot(u-a,v-b)) for a,b,z in piles))
                raw.append((X,Y,.022+rim*(peak*height+.139)))
        self.raw=raw
        faces=[[] for i in range(4)]
        for j in range(self.m):
            for i in range(self.n):
                k=j*(self.n+1)+i
                l=k+self.n+1
                if max(raw[n][2] for n in (k,k+1,l,l+1))<.045:continue
                faces[rng.choice((0,0,0,1,2,3))].extend([(k,k+1,l+1),(k,l+1,l)])
        surface_mesh(raw,list(zip(faces,('collapse fill','collapse grit','old plaster','dust'))))

    def h(self,x,y):
        a,b=(x-self.a)/self.dx,(y-self.b)/self.dy
        i,j=floor(a),floor(b)
        if not (0<=i<self.n and 0<=j<self.m):return .024
        u,v=a-i,b-j
        k=j*(self.n+1)+i
        l=k+self.n+1
        z,t,c,d=[self.raw[n][2] for n in (k,k+1,l,l+1)]
        return (1-max(u,v))*z+min(u,v)*d+max(u-v,0)*t+max(v-u,0)*c


def _plank(p,q,w,t,m,rng):
    """Split end grain, leaving a few long fibres attached."""
    from geo import frame,poly
    x,y,z=p
    a,b,c=q
    L=hypot(hypot(a-x,b-y),c-z)
    with frame(p,(0,atan2(z-c,hypot(a-x,b-y)),atan2(b-y,a-x))):
        vertices=[]
        for sign in (-1,1):
            vertices.append((0,-w/2,sign*t/2))
            for i in range(6):
                tip=rng.uniform(-.14,.091) if 0<i<5 else -.057
                vertices.append((L+tip,w*(i*.2-.5),sign*t/2))
            vertices.append((0,w/2,sign*t/2))
        faces=[(i,(i+1)%8,(i+1)%8+8,i+8) for i in range(8)]
        faces.extend((tuple(reversed(range(8))),tuple(range(8,16))))
        poly(vertices,faces,m)


def _wreckage(mound,rng,brick,trim,paint):
    """House contents, torn siding and plaster shards over a dense core."""
    from geo import box,frame,rod
    from quake import shard
    u=rng.uniform
    cx,y0,w,d=mound.x,mound.y,mound.w,mound.d
    for j in range(int(w*d*4.5)):
        x=cx+u(-.56,.56)*w
        y=y0+u(-.064,1.05)*d
        z=mound.h(x,y)
        if z<=.031:continue
        a=u(.067,.341)
        yaw=u(-pi,pi)
        if j%6==0:
            mat=rng.choice(('old plaster','old plaster','concrete','oak',paint))
            shard(x,y,z+.039,2.91*a,1.63*a,.27*a,mat,rng,(u(-.64,.64),u(-.45,.45),yaw))
        else:
            mat=rng.choice((brick,brick,'cedar','plaster','collapse grit','old plaster',
                            'mortar chips','oak',trim,'#5d655e'))
            box((x,y,z+.018),(a*1.18,a*.61,.084),mat,(u(-.52,.53),u(-.64,.52),yaw))
    for j in range(int(w*d*.78)):
        x=cx+u(-.43,.43)*w
        y=y0+u(-.014,.99)*d
        length=u(.55,3.51)
        a=u(-pi,pi)
        dx,dy=.5*length*cos(a),.5*length*sin(a)
        h=mound.h
        p=(x-dx,y-dy,h(x-dx,y-dy)+.051)
        q=(x+dx,y+dy,h(x+dx,y+dy)+.041)
        _plank(p,q,u(.072,.217),u(.042,.111),
               rng.choice(('cedar','splintered pine','splintered pine','oak','walnut',paint,trim)),rng)
    # Occasionally part of a kitchen cabinet survives with open drawers.
    x=cx+rng.choice((-1,1))*.31*w
    y=y0+.42
    with frame((x,y,mound.h(x,y)+.163),(u(-1.4,-.42),u(-.32,.3),u(-.32,.32))):
        box((0,.29,.41),(.86,.57,.82),'walnut')
        for j in range(3):
            dy=u(-.24,.07)
            with frame((0,dy,.143+j*.27),(0,u(-.14,.14),0)):
                box((0,0,0),(.812,.069,.245),'oak')
                rod((-.08,-.061,.02),(.08,-.061,.02),.014,'steel',6)


def _roof_leaf(origin,run,length,rotation,cover,trim,rng,whole_end=False):
    """A fallen piece of roof. Layers stay together in this section's frame."""
    from geo import frame,box,poly,rod
    u=rng.uniform
    with frame(origin,rotation):
        n=max(4,round(length/.427))
        step=length/n
        if whole_end:
            box((run/2,.06,-.13),(run,.122,.234),trim)
        for i in range(n):
            y=step*(i+.5)
            tail=u(.1,.71)
            stop=run-u(.04,.57)
            # Regular rafters project past the torn plywood.
            _plank((.021,y,-.161),(stop+tail,y,-.175),.055,.194,'splintered pine',rng)
            if i%4==0:
                box((run*.33,y,-.048),(run*.66,.025,.037),'zinc')
            for j in (0,1):
                pos=y+step*(j-.5)*.5
                edge=stop-u(.02,.22)
                box((edge/2,pos,-.035),(edge,step*.5-.007,.077),'cedar')
            if rng.random()<.11:
                continue
            # The ridge end is irregular along every run of shingle courses.
            v=[(0,y-step/2,.011),(stop-.16,y-step/2,.011),
               (stop-u(.13,.32),y+.039,.011),(stop-.09,y+step/2,.011),(0,y+step/2,.011)]
            poly(v,[(0,1,2,3,4)],cover)
            for dx in range(1,int(stop/.321)):
                box((.321*dx,y,.013),(.012,step-.006,.009),'shingle joint')
        box((.046,length/2,-.125),(.115,length,.248),trim)
        # An aluminium K gutter holds on by a strap, then kinks down.
        a=length*rng.uniform(.48,.83)
        rod((-.066,0,-.119),(-.066,a,-.119),.069,'zinc',7)
        rod((-.066,a,-.119),(-.17,length,-.437),.065,'zinc',7)
        for j in range(4):
            box((-.077,j*a/4,-.118),(.149,.047,.146),trim)


def _roof(mound,rng,cover,trim):
    """The ridge has torn through. Two differently pitched leaves remain."""
    from geo import box,frame,rod
    u=rng.uniform
    cx,y0,w,d=mound.x,mound.y,mound.w,mound.d
    # Pitch is per section, never a stretch of the entire building.
    for side in (-1,1):
        run=w*u(.34,.50)
        length=d*u(.53,.78)
        y=y0+u(.06,.21)*d
        x=cx+side*(w*.48+u(-.31,.38))
        sign=-side
        z=mound.h(x,y+d*.26)+u(.02,.27)
        pitch=atan2(max(.44,mound.peak*u(.93,1.39)-z),run)
        pitch=max(pitch,u(.14,.38))
        yaw=(0 if side<0 else pi)+u(-.22,.22)
        rot=(u(-.11,.096),-pitch,yaw)
        _roof_leaf((x,y+(length if side>0 else 0),z),run,length,rot,cover,trim,rng,True)
    # Broken light trusses stand above the crushed ceiling, exposed at the front.
    for j in range(rng.choice((1,2,3,4))):
        x=cx+u(-.58,.47)
        y=y0+.19+j*.55
        z=mound.h(x,y)
        a=w*.41
        peak=z+u(.88,1.88)
        apex=(x,y+.19,peak)
        for side in (-1,1):
            k=x+side*a
            h=mound.h(k,y)+.02
            end=(k,y,h)
            if j==1 and side==1:
                end=(x+side*a*.46,y-.16,peak-.58)
            _plank(apex,end,.108,.16,'splintered pine',rng)
            if j!=2:
                _plank(((x+end[0])/2,y+.095,(end[2]+peak)/2),(x,y-.16,z),.084,.101,'cedar',rng)
            if j==0 and side==-1:
                # Courses still nailed across the leaning gable end.
                for i in range(1,int((peak-h)/.158)):
                    t=i*.158/(peak-h)
                    if t>.69 or rng.random()<.13:continue
                    L=x+(end[0]-x)*(1-t)
                    R=min(x,L+u(.71,2.21))
                    box(((L+R)/2,y+.19*t-.087,h+.158*i),
                        (R-L+.21,.038,.157),trim,(-.11,.019,0))
        if j!=1:
            _plank((x-a,y,z-.15),(x+a,y+.08,z+.14),.098,.147,'oak',rng)


def _wall(mound,rng,paint,trim,accent):
    """Racked window, ragged cladding and broken sill still connected to studs."""
    from geo import frame,box,rod
    u=rng.uniform
    w=min(4.96,mound.w*.54)
    x=mound.x+rng.choice((-1,1))*mound.w*.177
    outward=rng.random()<.42
    y=mound.y-(.68 if outward else 1.42)
    z=mound.h(x,y)
    tilt=u(.68,1.25) if outward else -u(.56,1.14)
    with frame((x,y,max(.21,z-.12)),(tilt,u(-.25,.25),u(-.24,.24))):
        box((0,.054,.056),(w,.168,.11),'oak')
        for k in (-1,1):
            box((k*.923,.062,1.24),(.093,.17,2.47),'splintered pine')
            box((k*1.47,.062,1.03),(.081,.17,2.07),'splintered pine')
            _plank((k*1.91,.04,.1),(k*1.71,.041,u(1.22,2.65)),.106,.103,'cedar',rng)
        box((0,.07,.533),(2.33,.18,.109),'splintered pine')
        box((0,.07,2.113),(2.31,.18,.134),'oak')
        homes.window(1.731,.571,1.46,trim,accent,rng,True,False)
        for j in range(14):
            z=.053+j*.152
            for side in (-1,1):
                a=.016 if j<3 or j>13 else .978
                b=w*.5-u(.02,.43)-.18*(j%3==0)
                if j>10 and rng.random()<.39:continue
                box((side*(a+b)/2,-.056,z),(b-a,.027,.167),paint,
                    (-.089,u(-.12,.12) if j%4==0 else .0,.02))
        for j in range(3):
            t=.55+j*.61
            rod((-.862,.063,t),(u(-.73,-.19),-.11,t-.26),.017,trim,5)
        # electrical cable looping off the jagged wall edge
        last=(w*.38,.0,1.86)
        for j in range(1,14):
            t=j/13
            p=(w*.38-.62*t,-.18*sin(t*pi),1.86-.88*t-.79*sin(t*pi))
            rod(last,p,.013,'black',5)
            last=p


def _masonry(mound,side,brick,rng):
    """Remnant of the chimney, with a toppled bonded section and mortar joints."""
    from geo import frame,box,rod
    x=mound.x-side*.33*mound.w
    y=mound.y+mound.d*.63
    h=mound.h(x,y)
    count=max(7,round((h+rng.uniform(.67,1.17))/.105))
    for j in range(count):
        box((x,y,(j+.5)*.105),(.808,.592,.104),brick)
        if j>count-5:
            for i in range(3):
                if rng.random()<.42:continue
                box((x+(i-1)*.273,y-.41,(j+.5)*.105),(.265,.184,.098),'chimney brick')
    with frame((x+side*.51,y-.09,h+.41),(1.39,.14,.36*side)):
        for j in range(13):
            for k in range(4):
                if j==12 and k%2:continue
                box((-.341+k*.229,.02,(j+.5)*.105),(.219,.182,.097),'chimney brick')
        box((0,0,1.37),(.982,.38,.155),'concrete')
        for i in (-1,1):
            rod((i*.21,0,1.44),(i*.21,0,1.64),.109,'#864734',9)


def _garage(mound,cover,trim,rng):
    from geo import box,frame
    half=mound.w/2
    x,y=mound.x,mound.y
    # Crush the segmented overhead door inwards, retaining its rails.
    with frame((x,y-.29,.23),(rng.uniform(.39,1.04),rng.uniform(-.31,.31),.09)):
        for i in range(4):
            z=.21+.417*i
            with frame((0,.153*(i%2),z),(.88 if i%2 else -.24,0,.0)):
                box((0,0,0),(mound.w-.37,.07,.421),trim)
                for j in range(5):
                    xj=(j-2)*(mound.w-.47)/5
                    box((xj,-.057,.016),((mound.w-.74)/5,.031,.29),trim if i<3 else '#344149')
        for s in (-1,1):
            _plank((s*(half-.08),0,0),(s*(half-.34),.086,2.11),.081,.089,'zinc',rng)
    run=mound.w*.84
    _roof_leaf((x-half+.15,y+1.12,mound.peak*.58),run,mound.d*.68,
               (.053,-.184,.092),cover,trim,rng)


def _scatter(fans,mounds,cars,limit,brick,paint,trim,rng):
    from geo import box
    from quake import shard
    u=rng.uniform
    for f in fans:
        dx,dy=cos(f['angle']),sin(f['angle'])
        material=f['material']
        for j in range(int(f['width']*f['reach']*4.5)):
            r=f['reach']*rng.random()**1.58
            s=u(-1,1)*(f['width']/2+.15*r)
            x=f['x']+dx*r-dy*s
            y=f['y']+dy*r+dx*s
            if abs(x)>limit-.21:continue
            if any(abs(x-a)<.87 and abs(y-b)<1.95 for a,b in cars):continue
            z=max(m.h(x,y) for m in mounds)
            a=u(.052,.39)*(1-.7*r/f['reach'])
            yaw=u(-pi,pi)
            if j%8==0:
                mat=rng.choice((paint,trim,'splintered pine','oak','cedar'))
                length=u(.37,2.78)*(1-.54*r/f['reach'])
                X,Y=x+length*cos(yaw),y+length*sin(yaw)
                if abs(X)>limit-.09 or Y<min(y,-.12):continue
                Z=max(m.h(X,Y) for m in mounds)
                _plank((x,y,z+.054),(X,Y,Z+.031),u(.059,.176),u(.032,.079),mat,rng)
            elif j%5==0:
                shard(x,y,z+.022,a*1.64,a,.23*a,rng.choice(('old plaster',paint,'concrete','cedar')),
                      rng,(u(-.38,.38),u(-.34,.34),yaw))
            else:
                mat=rng.choice(('old plaster','mortar chips',paint,'dust','cedar',
                                'splintered pine' if material=='timber' else brick))
                box((x,y,z+.083*a),(a,.57*a,.29*a),mat,(u(-.37,.41),u(-.39,.35),yaw))


def draw(b):
    """Append the fully collapsed dwelling to the current Blender lot frame."""
    from botany import weather
    from geo import box
    weather('collapse fill','#5c5044','#a5937f',2.3,48,.049)
    weather('collapse grit','#665d57','#aa9c91',2.2,39,.035)
    weather('old plaster','#958d7d','#ddd1bd',4,28,.013)
    weather('splintered pine','#835836','#c4a079',2,32,.009)
    weather('shingle joint','#171718','#42423d',10,55,.006)
    weather('chimney brick','#6b382a','#ad7052',2.4,56,.023)
    p=b['lot']
    kind,seed,y=b['kind'],p['seed'],p['setback']
    w,d,levels,wing,cx,walk,drive,side=homes.plan(kind,seed)
    fans=sources(b)
    cars=_yard(b,fans)
    design=Random(f'{kind}/{seed}/house')
    paint,trim,accent,cover=homes.palette(design)
    brick='brick'+str(design.choice((0,1,2,3,5)))
    rng=Random(_key(b)+'/geometry')
    box((cx,y+d/2,.131),(w,d,.262),'concrete')
    m=_Mound(cx,y,w,d,(1.63 if levels==1 else 2.38)*rng.uniform(.87,1.21),rng)
    mounds=[m]
    _wreckage(m,rng,brick,trim,paint)
    _roof(m,rng,cover,trim)
    _wall(m,rng,paint,trim,accent)
    _masonry(m,side,brick,rng)
    if fans[0]['material']=='brick':
        # Veneer panels shear along bed joints and fold off the timber core.
        from geo import frame
        for s in (-1,1):
            x=cx+s*.316*w
            a=y-rng.uniform(.94,1.48)
            with frame((x,a,m.h(x,a)+.095),(-rng.uniform(.51,1.37),s*.24,s*.23)):
                widths=[rng.randint(4,11) for i in range(9)]
                for row in range(max(widths)):
                    for j,top in enumerate(widths):
                        if row>=top:continue
                        box(((j-4+.49*(row%2))*.232,0,.047+row*.094),
                            (.225,.113,.087),brick if j%3 else 'chimney brick')
    if wing:
        box((drive,y+3.36,.052),(wing,8,.104),'concrete')
        loft=residential_failure.detached_failure(kind,seed,2,y)['loft']
        g=_Mound(drive,y-.64,wing,8,rng.uniform(1.43,1.95) if loft else rng.uniform(.79,1.02),rng)
        mounds.append(g)
        _wreckage(g,rng,brick,trim,paint)
        _garage(g,cover,trim,rng)
    _scatter(fans,mounds,cars,p['w']/2,brick,paint,trim,rng)

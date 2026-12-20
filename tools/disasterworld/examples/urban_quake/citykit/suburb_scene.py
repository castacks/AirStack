"""Assemble a paired Blender district from a saved suburban parcel plan."""
from pathlib import Path
from collections import defaultdict
from random import Random
from math import sin,cos,atan2,hypot,ceil,pi
import json,os,sys
root=Path(__file__).resolve().parent
sys.path[:0]=[str(root),str(root.parent)]
import impact, residential_failure, suburb_failure, groundquake
import bpy, build, geo, fronts, finishes, streets, botany, landscape as land
import street_props as props
import suburb_plan as plan, suburb_homes as homes, suburb_multi as multi
import suburb_commerce as commerce, suburb_yards as yards
from geo import frame, box, rod, poly, group
from mathutils import Vector

ROAD=-.118


def paths(p):
    kind,seed,w=p['kind'],p['seed'],p['w']
    if kind in plan.HOMES:
        walk,drive=homes.frontage(kind,seed)
        return [(drive,homes.DRIVES[kind])],walk
    if kind in plan.BUSINESS:
        return [(commerce.access_x(kind,w),6.2)],2
    return [(x,4.3 if kind=='terrace' else 6.) for x in multi.drives(kind,seed,w)],None


def edge(r,s,lateral,z):
    x,y,a=plan.pose(r,s)
    return x-sin(a)*lateral,y+cos(a)*lateral,z


def surface(a,b,c,d,m):
    poly([a,b,c,d],[(0,1,2),(0,2,3)],m)


def frontage(p,r,openings,surface_height=None):
    """Connect each private approach to its own dropped curb on a curving street."""
    half=r['width']/2
    # Bridge the sliver between a straight lot frontage and the curved walk.
    # The apron is built above this verge in the same tangent frame.
    cars,walk=paths(p)
    grade=getattr(surface_height,'fronts',{}).get(p['id'])
    def pad(x):
        return p['pad_z']+(float(grade.offset(x,0)) if grade else 0)
    n=ceil(p['w']/(.86 if grade else 1.6))
    gaps=cars+[(walk if walk is not None else 0,1.65)]
    for j in range(n+1):
        f=p['w']*(j/n-.5)
        # Tuck the verge into the actual lawn by 2 cm. The pack stops
        # several millimetres short of its nominal boundary on all sides.
        sod=.009 if p['kind'] in plan.HOMES else .004 if p['kind'] in plan.BUSINESS else .018
        x,y=p['x']+cos(p['angle'])*f,p['y']+sin(p['angle'])*f
        back=(x-.02*sin(p['angle']),y+.02*cos(p['angle']),sod-.001)
        front=edge(r,p['s']+p['side']*f,p['side']*(half+3.035),.006)
        if surface_height:
            # Both ends follow the same public walk. The lawn takes up
            # most of the rise behind it. Only close the residual difference.
            front=(*front[:2],front[2]+surface_height(*front[:2]))
            back=(*back[:2],back[2]+surface_height(*back[:2]))
            z=pad(f)
            if j:
                last=prev[1]
                if max(abs(last_z-last[2]),abs(z-back[2]))>.021:
                    surface(last,back,(*back[:2],z-.012),(*last[:2],last_z-.012),'concrete')
                mid=f-.5*p['w']/n
                if abs(z-back[2])>.62 and all(abs(mid-c)>w/2+.62 for c,w in gaps):
                    a=(*last[:2],max(last_z,last[2])+.02)
                    b=(*back[:2],max(z,back[2])+.02)
                    for q in (a,b):rod(q,(*q[:2],q[2]+1.04),.033,streets.IRON,7)
                    for h in (.35,.67,1.04):
                        rod((*a[:2],a[2]+h),(*b[:2],b[2]+h),.024,streets.IRON,7)
        if surface_height:last_z=z
        if j:surface(prev[0],front,back,prev[1],'turf')
        prev=(front,back)
    def connect(x,w,drive):
        side=p['side']
        arc=p['s']+side*x
        u,v=cos(p['angle']),sin(p['angle'])
        # Reproject the frontage onto the actual lane tangent at this door.
        X,Y=p['x']+x*u,p['y']+x*v
        for _ in range(2):
            a,b,t=plan.pose(r,arc)
            arc+=(X-a)*cos(t)+(Y-b)*sin(t)
        if drive:openings[side].append((arc,w/2+.31))
        left,right=[(X+f*u,Y+f*v,.019) for f in (-w/2,w/2)]
        ends=[edge(r,arc+side*f,side*(half+2.84),.019) for f in (-w/2,w/2)]
        if surface_height:
            z=pad(x)+.021
            ends=[(*q[:2],q[2]+surface_height(*q[:2])) for q in ends]
            # Carry the approach over the verge. Add risers on steep footpaths.
            left,right=(*left[:2],pad(x-w/2)+.021),(*right[:2],pad(x+w/2)+.021)
            rise=z-(ends[0][2]+ends[1][2])*.5
            if not drive and abs(rise)>.18:
                # Turn a long flight parallel to the wall to keep it out of
                # the road. The landing occupies the upper side of the grade.
                tangent=1 if x<=0 else -1
                tread=.28
                nstep=ceil(abs(rise)/.17)
                turn=nstep*tread>min(hypot(a-X,b-Y) for a,b,_ in ends)+1.1
                direction=-1 if rise>0 else 1
                run,across=(tangent,0) if turn else (0,direction)
                sx,sy=(0,direction*.59) if turn else (0,0)
                width=1.16 if turn else w
                if turn:
                    # Re-evaluate the road level at the foot of the flight.
                    for _ in range(3):
                        dx=tangent*(.6+tread*nstep)
                        q=surface_height(X+dx*u-sy*v,Y+dx*v+sy*u)+.02
                        lo=min(q,z)
                        hi=max(q,z)
                        nstep=max(1,ceil((hi-lo)/.174))
                else:
                    hi,lo=max(z,z-rise),min(z,z-rise)
                with frame((X,Y,0),(0,0,p['angle'])):
                    if turn:
                        box((sx,sy,(hi+lo)/2-.05),(1.21,1.19,hi-lo+.1),'concrete')
                        sx+=tangent*.6
                    def step(t,h,side=0):
                        return sx+run*t-across*side,sy+across*t+run*side,h
                    for j in range(nstep):
                        h=hi-(hi-lo)*j/nstep
                        dim=(tread+.002,width) if turn else (width,tread+.002)
                        box(step(tread*(j+.5),(lo+h)/2-.09),(*dim,h-lo+.18),'concrete')
                    for side in (-width*.46,width*.46):
                        for j in range(0,nstep,3):
                            h=hi-(hi-lo)*j/nstep
                            rod(step(j*tread,h,side),step(j*tread,h+.88,side),.026,streets.IRON,7)
                        rod(step(0,hi+.88,side),step(tread*nstep,lo+.88,side),.028,streets.IRON,7)
                return
        surface(ends[0],ends[1],right,left,'park paving')
    for x,w in cars:connect(x,w,True)
    if walk is not None:connect(walk,1.3,False)
    else:connect(0,1.6,False)


def power_pole(transformer):
    rod((0,0,0),(0,0,10.3),.166,'treated timber',10,.1)
    box((0,0,9.61),( .143,2.79,.142),'treated timber')
    for j in (-1,1):
        rod((0,0,8.66),(0,j*.85,9.64),.026,'steel',6)
    for y in (-1.22,.36,1.22):
        rod((0,y,9.61),(0,y,10.01),.048,'steel')
        for i in range(3):
            z=9.78+.069*i
            rod((0,y,z),(0,y,z+.043),.088,'#829084',7)
    if transformer:
        rod((0,-.39,7.54),(0,-.39,8.48),.255,'#8f9996',14)
        for z in (7.58,7.73,8.35,8.48):
            rod((0,-.39,z),(0,-.39,z+.04),.273,'steel',14)
        rod((0,-.46,8.48),(0,-.46,8.71),.044,'black')
        rod((0,-.46,8.71),(0,.36,10.01),.013,'black',5)


def junctions(roads,width=1000,depth=1000):
    # There is exactly one pavement disc per node, regardless of arm count.
    nodes=defaultdict(list)
    for r in roads:
        for endpoint in (0,1):
            t=r['length']*endpoint
            x,y,a=plan.pose(r,t)
            if abs(x)>width/2-2 or abs(y)>depth/2-2 or r['ends'][endpoint]:continue
            nodes[round(x,3),round(y,3)].append(((a+endpoint*pi)%(2*pi),r['width']/2))
    for (x,y),arms in nodes.items():
        radius=max(h for _,h in arms)
        ring=[(x+radius*cos(i*pi/16),y+radius*sin(i*pi/16),ROAD+.0025) for i in range(32)]
        poly(ring,[tuple(range(32))],'tarmac')
        # A paved corner joins consecutive approaches, including the far side of T junctions.
        arms.sort()
        for j,(a,h) in enumerate(arms):
            c,w=arms[(j+1)%len(arms)]
            turn=(c-a)%(2*pi)
            if turn<1.07 or turn>3.67:continue
            def corner(theta,forward,left):
                return x+forward*cos(theta)-left*sin(theta),y+forward*sin(theta)+left*cos(theta)
            def mix(p,q,t):
                return tuple(p[k]*(1-t)+q[k]*t for k in (0,1))
            mid=a+turn/2
            last=None
            for i in range(13):
                t=i/12
                section=[]
                for v in (1.42,3.05):
                    p=corner(a,10.31,h+v)
                    q=corner(c,10.31,-w-v)
                    center=corner(mid,(max(h,w)+v)/max(.4,sin(turn/2)),0)
                    section.append((*mix(mix(p,center,t),mix(center,q,t),t),.012))
                if last:surface(last[0],last[1],section[1],section[0],'park paving')
                last=section


def _verge_grass(a,b,rng):
    # Sparse blades break the silhouette of the cut edge. Use the exact
    # segment chord so the roots drape with the same surface on curved roads.
    x,y,z=a
    u,v=b[0]-x,b[1]-y
    length=hypot(u,v)
    if length<.18:return
    verts=[]
    faces=[]
    for _ in range(int(length*rng.uniform(1.5,5.5))):
        t=rng.uniform(.042/length,1-.042/length)
        h=rng.uniform(.028,.069)
        for j in range(rng.randint(4,7)):
            angle=rng.uniform(-pi,pi)
            i=len(verts)
            X=x+t*u+rng.uniform(-.019,.019)
            Y=y+t*v+rng.uniform(-.019,.019)
            dx,dy=.004*cos(angle),.004*sin(angle)
            verts.extend(((X-dx,Y-dy,z-.004),(X+dx,Y+dy,z-.004),
                          (X-5*dy,Y+5*dx,z+h*rng.uniform(.5,1.1))))
            faces.append((i,i+1,i+2))
    if faces:poly(verts,faces,'turf')


def roadwork(r,parcels,level,sources=(),surface_height=None):
    half,n=r['width']/2,r['length']
    collector=r['kind']=='collector'
    rr=Random(909+r['id'])
    grass=Random(f"verge/{bpy.context.scene.get('seed',0)}/{r['id']}")
    rr.random()  # Maintain the paired baseline's original planting stream.
    fault=r.get('rupture') if level else None
    if level and 'rupture' not in r:
        # Replaying a plan produced before road recipes existed. Only this
        # fallback uses the earlier per-segment selection probability.
        if Random(909+r['id']).random()<(0,.05,.19,.39)[level]:
            site=groundquake._site(r,23,float('inf'),float('inf'))
            if site:fault=groundquake._failure(site,level)
    openings={1:[],-1:[]}
    with group('Lot connections' if surface_height else geo.tag):
        for p in parcels:frontage(p,r,openings,surface_height)
    # A small relative offset prevents coplanar faces where road ends meet.
    z=ROAD+.000026*(r['id']%59)
    def pt(s,y,h=z):return edge(r,s,y,h)
    def strip(a,b,y1,y2,h1,h2,m):
        surface(pt(a,y1,h1),pt(b,y1,h1),pt(b,y2,h2),pt(a,y2,h2),m)
    count=max(1,ceil(n/2.1))
    start,end=[14.5 if bulb else 10.3 for bulb in r['ends']]
    for j in range(count):
        a,b=n*j/count,n*(j+1)/count
        if fault and fault['start_s']<(a+b)*.5<fault['end_s']:continue
        strip(a,b,-half,half,z,z,'tarmac')
        if collector and a>8 and b<n-8:
            for t in (-.108,.108):
                strip(a,b,t-.052,t+.052,z+.004,z+.004,streets.YELLOW)
    if fault:
        with group('Pavement rupture'):
            groundquake.draw(r,fault,z,surface_height)
        geo.parent['fracture_grade']=fault['grade']
        geo.parent['fracture_station']=fault['center_s']
        geo.parent['heave_m']=fault['heave_m']
    for t,tip in zip((0,n),r['ends']):
        x,y,a=plan.pose(r,t)
        if tip:
            rod((x,y,-.173),(x,y,ROAD+.003),14.64,'tarmac',48)
            for j in range(48):
                if abs(j-24*(t==n))<3 or (t==0 and j>45):continue
                def arc(k,R,h):
                    b=a+2*pi*k/48
                    return (x+R*cos(b),y+R*sin(b),h)
                surface(arc(j,14.62,z),arc(j+1,14.62,z),arc(j+1,14.62,.01),arc(j,14.62,.01),'gutter')
                surface(arc(j,14.62,.01),arc(j,14.86,.01),arc(j+1,14.86,.01),arc(j+1,14.62,.01),'concrete')
        elif (abs(x)<bpy.context.scene.get('width',1000)*.5-2 and
              abs(y)<bpy.context.scene.get('depth',1000)*.5-2):

            if n<28:continue
            s=10.9 if t==0 else n-10.9
            x,y,a=plan.pose(r,s)
            with frame((x,y,z),(0,0,a+(pi if t==0 else 0))):
                if collector:
                    for j in range(-5,6):
                        box((1.45,j*.91,.007),(2.64,.4,.006),streets.PAINT)
                else:
                    box((-.54,-half/2,.007),(.36,half-.63,.006),streets.PAINT)
                    props.place('stop',-.8,-half-.71,.129,-pi/2,0,False)
    if n<start+end:return
    poles=[]
    for side in (-1,1):
        slots=openings[side]
        cuts={start,n-end}
        for j in range(1,ceil((n-end-start)/1.95)):
            cuts.add(start+1.95*j)
        for center,w in slots:
            for f in (-w,w):
                if start<center+f<n-end:cuts.add(center+f)
        cuts=sorted(cuts)
        for a,b in zip(cuts,cuts[1:]):
            if b-a<.001:continue
            drive=any(abs((a+b)/2-c)<w for c,w in slots)
            def verge(d,e,u,v,m):
                if side==1:strip(a,b,half+d,half+e,u,v,m)
                else:strip(a,b,-half-e,-half-d,v,u,m)
            verge(-.35,0,z+.003,z+.003,'gutter')
            verge(0,0,z,.014 if not drive else z+.008,'gutter')
            if drive:
                verge(0,1.42,z+.008,.013,'concrete')
                if surface_height:
                    for t in (a,b):
                        if any(abs(abs(t-c)-w)<.001 for c,w in slots):
                            # Close the triangular return of each dropped curb.
                            surface(pt(t,side*half,z+.008),pt(t,side*half,.014),
                                    pt(t,side*(half+.21),.014),pt(t,side*(half+1.42),.013),'concrete')
            else:
                verge(0,.21,.014,.014,'concrete')
                verge(.21,1.42,.004,.004,'turf')
                margin=side*(half+grass.choice((.254,1.376,1.376)))
                _verge_grass(pt(a,margin,.004),pt(b,margin,.004),grass)
            verge(1.42,3.05,.013,.013,'park paving')
            verge(3.05,3.05,.013,-.152,'park loam')
            if b-a>.18:
                strip(a,a+.013,side*(half+1.42),side*(half+3.05),.014,.014,'gutter')
        # Keep the walking path clear. Public fittings occupy the planting strip.
        business=any(p['kind'] in plan.BUSINESS and p['side']==side for p in parcels)
        space=10 if business else 21
        options=['rack','recycle','mailbox','bench','sign','cabinet','lamp'] if business else ['hydrant','lamp','tree','tree','tree']
        if collector and side==1:options=['pole','tree','pole','lamp']
        for j,s in enumerate(range(17,int(n-end-3),space)):
            free=next((q for q in (s,s+2,s-2,s+4) if q<n-end-1 and
                       all(abs(q-c)>w+1.55 for c,w in slots)),None)
            if free is None:continue
            a=plan.pose(r,free)[2]+(pi if side<0 else 0)
            x,y,_=pt(free,(half+.78)*side)
            kind=options[(r['id']+j)%len(options)]
            if kind=='pole':
                poles.append((x,y,a))
                land.fixture(power_pole,x,y,a,.004,j%3==0)
            elif kind=='tree':land.tree(x,y,rr.randrange(1000),rr.uniform(.49,.74),.004)
            elif kind=='lamp':land.fixture(streets.lamp,x,y,a,.004,False)
            elif kind=='hydrant':land.fixture(streets.hydrant,x,y,a,.004)
            else:
                from urban_impacts import FOOTPRINTS
                family='bike' if kind=='rack' and j%3!=2 else kind
                contact=impact.resolve(sources,x,y,a,*FOOTPRINTS[family],family)
                impact.tag(props.place(kind,x,y,.004,a,j,bool(contact)),contact)
        if n>44:
            x,y,_=pt(n*.46,side*(half-.31))
            props.place('drain',x,y,z+.005,plan.pose(r,n*.46)[2])
        # Park on one curb only on wide local streets. Leave turning space,
        # driveway aprons, sightlines and the ends of the block unoccupied.
        if r['kind']=='local' and side==(-1 if r['id']%2 else 1) and n>62:
            parking=Random(f"curb/{r['id']}")
            for m in range(23,int(n-19),12):
                at=m+parking.uniform(-2,2)
                if parking.random()>.23 or any(abs(at-c)<w+4.8 for c,w in slots):continue
                if abs(at-n*.46)<4 or abs(at-n*.55)<5:continue
                x,y,_=pt(at,(half-1.36)*side)
                a=plan.pose(r,at)[2]+(pi if side==1 else 0)
                tint=parking.choice(streets.AUTO)
                vehicle=parking.choice((0,1,1,3))
                angle=a+parking.uniform(-.023,.023)
                contact=impact.resolve(sources,x,y,angle,*streets.FLEET[vehicle].footprint)
                broken=impact.car_hit(contact)
                car=land.template(('car',tint,vehicle,broken),streets.car,tint,vehicle,broken)
                ob=impact.tag(land.place(car,x,y,z+.004,angle),contact)
                ob['curb_vehicle']=True
                ob['model']=vehicle
    for (x,y,a),(X,Y,A) in zip(poles,poles[1:]):
        if hypot(X-x,Y-y)>67:continue
        for h in (-1.22,.36,1.22):
            p=x-sin(a)*h,y+cos(a)*h
            q=X-sin(A)*h,Y+cos(A)*h
            for j in range(11):
                t=j/10
                v=(p[0]*(1-t)+q[0]*t,p[1]*(1-t)+q[1]*t,10.014-3.55*t*(1-t))
                if surface_height:
                    z0=surface_height(x,y)
                    z1=surface_height(X,Y)
                    v=(*v[:2],v[2]+z0*(1-t)+z1*t)
                if j:
                    with group('Suspended wires' if surface_height else geo.tag):rod(prev,v,.014,'black',5)
                prev=v
    if n>48 and not (fault and fault['start_s']-1.8 < n*.55 < fault['end_s']+1.8):
        x,y,a=plan.pose(r,n*.55)
        with frame((x,y,z),(0,0,a)):
            box((0,2.69,.004),(3.14,1.61,.006),'patch')
    if fault and fault['grade']>1 and r['kind']=='collector':
        # Traffic control rests on undisturbed asphalt beyond each uplift.
        for j,station in enumerate((fault['start_s']-.5,fault['end_s']+.5)):
            x,y,a=plan.pose(r,station)
            with frame((x,y,z),(0,0,a)):
                props.place('cone',0,(-1)**j*1.25,.002,0,j,False)


def parcel(kind,seed,grade,w,d,setback,row_damage=None,home_bays=(),front_grade=None):
    # The lawn sits on a shallow soil bed, so open edges have a visible foundation.
    box((0,d/2,-.102),(w-.006,d-.006,.20),'park loam')
    if kind in plan.HOMES:
        yards.draw(kind,seed,grade,w,d,setback,front_grade=front_grade)
        with frame((0,setback,0)):
            homes.draw(kind,seed,grade,home_bays,front_grade=front_grade)
    elif kind in plan.BUSINESS:commerce.draw(kind,seed,grade,w,d,plan=row_damage)
    else:multi.draw(kind,seed,grade,w,d,state=row_damage)


def views(data):
    build.cameras=bpy.data.collections.new('Views')
    scene=bpy.context.scene
    scene.collection.children.link(build.cameras)
    x,y=data['hubs'][0]
    def add(label,cam,at,lens):
        ob=build.camera(label,cam,at,lens)
        ob.data.clip_end=2400
        return ob
    scene.camera=add('District',(32,-684,1040),(0,0,0),30)
    add('Main street',(x-116,y-105,116),(x,y,0),32)
    for kind in plan.SIZES:
        candidates=[p for p in data['lots'] if p['kind']==kind]
        focus=min(candidates,key=lambda p:abs(p['x'])+abs(p['y'])-p['grade']*160)
        a=focus['angle']
        def local(i,j,h):
            return (focus['x']+i*cos(a)-j*sin(a),focus['y']+i*sin(a)+j*cos(a),h)
        if kind in plan.HOMES:
            add(kind,local(-6,-9,2.1),local(1,focus['setback']+3,2.65),26)
        elif kind in plan.BUSINESS:
            add(kind,local(-13,3,4.6),local(1,22,2.89),25)
        else:
            add(kind,local(-9,-8,3.8),local(1,10,3.52),24)
    p=next(p for p in data['lots'] if p['kind']=='estate')
    add('Woodland edge',(p['x']-88,p['y']-89,89),(p['x'],p['y'],0),33)


def fall_sources(p):
    args=(p['kind'],p['seed'],p['grade'],p['w'],p['d'])
    rule=(suburb_failure.describe(*args) if p['kind'] in plan.BUSINESS else
          residential_failure.describe(*args,p['setback']))
    return [impact.transform(src,p['x'],p['y'],p['angle'],p['id']+'/') for src in rule['sources']]


def export_contacts(path,scene,sources):
    """Expand parcel-local hit identifiers for instanced copies of the same design."""
    keys={s['key'] for s in sources}
    contacts=[]
    def record(ob,prefix,matrix):
        if not ob.get('impact_grade'):return
        key=ob['impact_source'] if ob.get('wind_contact') or ob.get('world_contact') else prefix+ob['impact_source']
        assert key in keys,(key,ob.name)
        result={k[7:]:ob[k] for k in ob.keys() if k.startswith('impact_')}
        result['source']=key
        x,y,z=matrix.translation
        contacts.append(dict(id=prefix+ob.name,x=x,y=y,z=z,result=result))
    for ob in scene.objects:
        if ob.get('id') and ob.instance_collection:
            for child in ob.instance_collection.objects:
                record(child,ob['id']+'/',ob.matrix_basis@child.matrix_basis)
        else:record(ob,'',ob.matrix_basis)
    report=path.with_suffix('.impacts.json')
    report.write_text(json.dumps(dict(sources=sources,targets=contacts),separators=(',',':')))
    scene['impact_manifest']=report.name
    scene['impact_count']=len(contacts)
    scene['debris_sources']=len(sources)
    print('CONTACTS',len(contacts),'FROM',len(sources),flush=True)


def assemble(data,damaged,path):
    build.setup()
    land.init()
    fronts.init()
    finishes.building()
    scene=bpy.context.scene
    level=data['level'] if damaged else 0
    scene['district']=data['name']
    scene['scenario']=level
    scene['condition']=('intact','light','moderate','major')[level]
    scene['layout_seed']=data['seed']
    scene['footprint_m']=1000
    scene['source']='Procedural suburban street graph and parcel assets'
    geo.start('Woodlands and open space')
    botany.weather('common grass','#354625','#91a254',.136,47,.031)
    box((0,0,-.236),(1000,1000,.184),'common grass')
    for x,y,s,j in data['grove']:
        land.tree(x,y,j,s,-.144,level==3 and j%32==1)
        if j%4==0:
            part=land.template(('understory',j%3),botany.bush,j%3)
            land.place(part,x+1.18*s,y-.64*s,-.144,j*.713,s*.79)
    if data['park']:
        x,y,w,d,k=data['park']
        land.place(land.template(('park',k),land.park,k,w,d,3,level==3),x,y)
    geo.flush()
    mapping=defaultdict(list)
    for p in data['lots']:mapping[p['road']].append(p)
    geo.start('Intersections')
    junctions(data['roads'])
    geo.flush()
    print('WOODLAND',flush=True)
    sources=[]
    for p in data['lots']:
        if level and p['grade']:
            sources.extend(fall_sources(p))
    groundquake.prepare(dict(locality='suburban',disaster='earthquake',roads=data['roads'],
                             width=1000,depth=1000,seed=data['seed'],level=level))
    for r in data['roads']:
        geo.start('Street %03d'%r['id'])
        roadwork(r,mapping[r['id']],level,sources)
        geo.flush()
    print('STREETS',len(data['roads']),flush=True)
    for kind in plan.SIZES:
        geo.start(kind.title())
        for p in data['lots']:
            if p['kind']!=kind:continue
            grade=p['grade'] if level else 0
            args=(kind,p['seed'],grade,p['w'],p['d'],p['setback'])
            part=land.template(('lot',kind,p['seed'],grade),parcel,*args)
            ob=land.place(part,p['x'],p['y'],0,p['angle'])
            ob.name=p['id']+' '+kind
            for key in ('id','kind','seed','road','side','w','d'):ob[key]=p[key]
            ob['grade']=grade
        geo.flush()
        print('PLACED',kind,len(bpy.data.meshes),flush=True)
    views(data)
    export_contacts(path,scene,sources)
    for area in bpy.context.screen.areas if bpy.context.screen else ():
        if area.type=='VIEW_3D':
            v=area.spaces.active
            v.shading.color_type='MATERIAL'
            v.overlay.show_overlays=False
            v.region_3d.view_distance=1010
            v.region_3d.view_rotation=Vector((-.25,1,-1.42)).to_track_quat('-Z','Y')
    import surface_finish
    surface_finish.apply()
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)


def validate(data,damaged,path):
    bpy.ops.wm.open_mainfile(filepath=str(path))
    scene=bpy.context.scene
    assert not bpy.data.libraries
    assert not any(ob.type=='FONT' or ob.is_missing for ob in bpy.data.objects)
    assert not any(image.source=='FILE' and image.filepath for image in bpy.data.images)
    lots={p['id']:p for p in data['lots']}
    for ob in scene.objects:
        if not ob.get('id'):continue
        p=lots.pop(ob['id'])
        assert ob.instance_collection and ob.instance_collection.objects
        assert ob['grade']==(p['grade'] if damaged else 0)
        assert hypot(ob.location.x-p['x'],ob.location.y-p['y'])<.001
        assert cos(ob.rotation_euler.z-p['angle'])>.99999
    assert not lots
    assert scene.camera and scene['layout_seed']==data['seed']
    for m in bpy.data.meshes:assert not m.validate(clean_customdata=False),m.name
    parked=sum(1 for o in scene.objects if o.get('curb_vehicle'))
    assert parked>0 and any(o.get('fixture')=='stop' for o in scene.objects)
    print('VERIFIED',path.name,len(data['lots']),'parcels',len(bpy.data.meshes),'meshes',parked,'curb vehicles')


if __name__=='__main__':
    src,action,condition=sys.argv[sys.argv.index('--')+1:]
    data=json.loads(Path(src).read_text())
    plan.verify(data)
    requested=int(os.getenv('LEVEL',data.get('level',data['index']+1)))
    plan.set_level(data,requested)
    damaged=condition=='quake' and requested>0
    name=data['name']+'-'+(('light','moderate','major')[requested-1] if damaged else 'intact')
    path=Path(src).parent/(name+'.blend')
    if action=='build':assemble(data,damaged,path)
    validate(data,damaged,path)

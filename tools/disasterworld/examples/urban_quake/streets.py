"""Street kit. Right-hand traffic. Metres, road at -0.15 and footways at 0."""
from math import sin, cos, pi, tau, sqrt
from contextlib import nullcontext
from vehicles import FLEET, draw as _vehicle
from roadquake import Pavement, chip
from random import Random
from geo import box, rod, ball, poly, frame, group, material

ROAD = -.15
IRON = '#344242'
PARK = '#20433F'
PAINT = '#EDE9DA'
YELLOW = '#F4BD45'
PAVERS = ('#B6B3A9','#BEBAAE','#B9B6AE','#BBB8AF','#B1B2AC')
AUTO = ('#1F4A6C','#B5C6CF','#862D29','#E8E3DA','#406459','#232935','#D2A13B','#94AAA4')
VERGE = (
    ('#243C1B','#415D20','#647D2C','#899D36','#AEBF52'),
    ('#183728','#284E32','#3E692F','#668437','#8FA74D'),
    ('#343E16','#636D16','#88912D','#A29E29','#D0B53C'),
)


def post(x,y,z,h,r,m=IRON,n=10,r2=None):
    rod((x,y,z),(x,y,z+h),r,m,n=n,r2=r2)


def hoop(x,y,z,r,section,mat,N=14):
    for k in range(N):
        a,b=k*tau/N,(k+1)*tau/N
        rod((x+r*cos(a),y,z+r*sin(a)),(x+r*cos(b),y,z+r*sin(b)),section,mat,n=5)


def ironwork(x,y,r=.41):
    for z,f,m in [(.002,1.06,'black'),(.004,1,'steel'),(.006,.91,IRON)]:
        post(x,y,ROAD,.001+z,f*r,m,22)
    for i in range(-4,5):
        box((x+i*.15*r,y,ROAD+.009),(.046*r,r*(1.55-.035*i*i),.004),'black')


def fissure(rng,x,y,d,length,z):
    # Irregular branching tarmac fissure with crumbled shoulders
    def path(x,y,d,L,w,branch):
        start=(x,y,z)
        u=v=start
        while L>0:
            seg=rng.uniform(.21,.68)
            a=d+rng.uniform(-.68,.68)
            x+=cos(a)*seg
            y+=sin(a)*seg
            width=w*rng.uniform(.28,1.25)*min(L,1)
            p=(x-sin(a)*width,y+cos(a)*width,z)
            q=(x+sin(a)*width,y-cos(a)*width,z)
            if u==v:poly([v,q,p],[(0,1,2)],'black')
            else:poly([v,q,p,u],[(0,1,2,3)],'black')
            if branch and rng.random()<.18:
                path(x,y,a+rng.choice([-1,1])*.86,rng.uniform(1,3),w*.3,False)
            if branch and rng.random()<.67:
                rad=rng.uniform(.035,.16)
                box((x+rng.uniform(-.22,.22),y,z+.15*rad),(rad*1.4,rad,rad*.38),
                    rng.choice([IRON,'tarmac','#757575']),rot=(.12,-.19,a))
            u,v=p,q
            L-=seg
    path(x,y,d,length,.091,True)


def avenue(half,road=None):
    # A street segment along X, between two intersections
    def stripe(x,y,w,d,m=PAINT):
        if road:
            road.mark([(x-w/2,y-d/2),(x+w/2,y-d/2),(x+w/2,y+d/2),(x-w/2,y+d/2)],m)
        else:
            box((x,y,ROAD+.003),(w,d,.005),m)
    for side in (-1,1):
        with frame((0,0,0),rot=(0,0,pi if side<0 else 0)):
            stripe(0,.105,2*half-8,.105,YELLOW)
            for j in range(-half+6,half-4,3):
                if abs(j)<6:continue
                stripe(j,3.32,1.18,.094)
            for j in range(-half+5,half-4,6):
                if abs(j)<6:continue
                stripe(j,3.61,.09,.65)
                stripe(j,5.64,.09,.44)
            for ix in range(12):
                stripe(half-1.83,-5.27+ix*.956,2.6,.57)
            stripe(half-3.84,-1.85,.36,3.34)
            # approach arrow
            x=half-7.2
            stripe(x,-1.7,1.66,.15)
            arrow=[(x+.81,-2.13),(x+1.9,-1.7),(x+.81,-1.27)]
            if road:road.mark(arrow,PAINT)
            else:poly([(a,b,ROAD+.004) for a,b in arrow],[(0,1,2)],PAINT)
            for xx in (-half+2.1,half-2.1):
                box((xx,5.66,ROAD+.008),(.97,.49,.016),IRON)
                for k in range(12):
                    box((xx-.42+.076*k,5.66,ROAD+.018),(.043,.39,.014),'black')
    for x,y,r in [(-1.3,1.35,.41),(half-3,-4.1,.24)]:
        with frame((x,y,0)):
            dz=road.hardware() if road else 0
            with frame((0,0,dz)):ironwork(0,0,r)


def ramp(x,width,m):
    # In the local frame, Y points toward the road; join a 2 m run to its crown.
    a,b=x-.5*width,x+.5*width
    section=[(32,0),(33.994,-.146),(33.994,-.158),(32,-.158)]
    v=[(u,y,z) for u in (a,b) for y,z in section]
    poly(v,[(0,1,2,3),(4,7,6,5),(0,4,5,1),(1,5,6,2),(2,6,7,3),(3,7,4,0)],m)


def paving(damaged,seed,road=None):
    debris=Random(900+seed)
    if road:
        box((0,0,-1.934),(68,68,3.56),'buried fill')
    r=Random(seed)
    box((0,0,-.095),(63.995,63.995,.12),'#787771')
    # The 60 m square parcels have a continuous 4 m sidewalk apron.
    for j in range(-17,17):
        for k in range(-17,17):
            x,y=k*2+1,j*2+1
            color=r.choice(PAVERS)
            chance=r.random()
            outerx=abs(x)==33
            outery=abs(y)==33
            if abs(y)<6:
                if not outerx:box((x,y,-.021),(1.995,1.997,.042),'service')
                continue
            if (outerx and abs(y)==31) or (outery and abs(x)==31):continue
            width=1.762 if outerx else 1.988
            depth=1.762 if outery else 1.988
            shift=.112
            intensity=road.local(x,y) if road and (outerx or outery) else 0
            move=chance<.83*intensity
            if move:
                # Pull the failing footway toward the carriageway.
                a,b=(x/33 if outerx else 0),(y/33 if outery else 0)
                shift-=intensity*debris.uniform(.01,.32)
                for _ in range(int(27*intensity)):
                    chip((x+a*debris.uniform(.8,1.66)+b*debris.uniform(-.94,.94),
                          y+b*debris.uniform(.8,1.66)+a*debris.uniform(-.94,.94),ROAD+.018),
                         debris,debris.uniform(.018,.195),debris.choice(['base rock','concrete','silt']))
            thick=.155 if outerx or outery else .048
            box((x-(1 if x>0 else -1)*shift*outerx,y-(1 if y>0 else -1)*shift*outery,
                (.152*intensity if move else 0)-thick*.5),(width,depth,thick),color,
                rot=(debris.uniform(-.27,.27)*intensity,debris.uniform(-.27,.27)*intensity,
                     debris.uniform(-.21,.21)*intensity) if move else (0,0,0))
    for flip in (0,pi):
        with frame((0,0,0),rot=(0,0,flip)):
            for a in (0,-pi/2):
                with frame((0,0,0),rot=(0,0,a)):
                    for j in range(-34,34):
                        if (a and -6<=j<6) or 30<abs(j+.5)<32:continue
                        m=YELLOW if abs(j+.5)>29 else 'concrete'
                        e=road.local(j+.5,33.88) if road else 0
                        if e>.09 and debris.random()<.44+e*.52:
                            lift=e*debris.uniform(.12,.61)
                            box((j+.5,33.88+e*debris.uniform(-.03,1.01),-.068+.32*lift),
                                (.962,.232,.19),m,rot=(e*debris.uniform(-1.46,1.46),
                                lift*debris.choice([-1,1]),e*debris.uniform(-.42,.42)))
                            chip((j+.5,34.12,ROAD+.036),debris,.22*e,'concrete')
                        else:box((j+.5,33.88,-.067),(.987,.238,.17),m)
                    for side in (-1,1):
                        x=side*31
                        ramp(x,1.987,'concrete')
                        with frame((x,33.53,-.107),rot=(-.073,0,0)):
                            box((0,0,0),(1.41,.41,.009),'#C5914F')
                            for q in range(16):
                                for t in range(3):
                                    post(-.635+q*.085,-.122+.122*t,.004,.007,.017,YELLOW,5)
                    if a:
                        for k in range(-3,3):ramp(k*2+1,1.994,'service')
            box((31.5,-.01,.008),(.115,8.2,.013),YELLOW)
    for x in (-24.3,-4.3,5.7,24.3):
        box((x,.06,.01),(.6,.52,.02),IRON)
        for k in range(9):
            box((x-.24+k*.06,.06,.024),(.022,.41,.009),'black')
    if damaged>=2:
        fissure(Random(seed+703),-4.1,1.98,-.24,9,.012)


def shade_tree(seed,size):
    r=Random(seed)
    palette=VERGE[seed%3]
    bark='#564232'
    box((0,0,.009),(1.42,1.42,.016),'#392F27')
    for d in range(4):
        with frame((0,0,0),rot=(0,0,d*pi/2)):
            box((0,-.72,.04),(1.48,.05,.09),IRON)
            for t in range(15):
                x=.09*(t-7)
                box((x,-.53,.035),(.047,.35,.025),IRON)
    # A woody skeleton, secondary twigs and two-sided kite leaves of varying aspect.
    post(0,0,0,2.13,.173*size,bark,10,.106)
    rod((0,0,2.13),(.14,-.06,4.44*size),.106,bark,n=9,r2=.041)
    sets=[([],[]) for _ in palette]
    def tuft(c):
        rx=r.uniform(.55,.92)*size
        ry=r.uniform(.53,.94)*size
        rz=r.uniform(.57,.88)*size
        for _ in range(102):
            a=r.random()*tau
            h=r.uniform(-1,1)
            rho=sqrt(1-h*h)
            dist=r.random()**.33
            x=c[0]+rx*dist*rho*cos(a)
            y=c[1]+ry*dist*rho*sin(a)
            z=c[2]+rz*dist*h
            col=max(0,min(4,round(r.gauss(1.75+h+.52*(z-4.15),.82))))
            v,f=sets[col]
            i=len(v)
            theta=a+r.uniform(-1,1)
            dx,dy=cos(theta),sin(theta)
            l=r.uniform(.135,.265)*size
            w=l*r.uniform(.36,.71)
            dz=r.uniform(-.88,.80)*l
            v.extend([(x-l*dx,y-l*dy,z-dz),(x+w*dy,y-w*dx,z+.036),
                      (x+l*dx,y+l*dy,z+dz),(x-w*dy,y+w*dx,z-.015)])
            f.append((i,i+1,i+2,i+3))
    for b in range(11):
        a=b*2.4
        h=2.14+.19*b*size
        base=(.013*b,-.006*b,h)
        end=(size*(1.14-.054*b)*cos(a),size*(1.14-.054*b)*sin(a),h+.85*size)
        rod(base,end,.069,bark,n=7,r2=.032)
        for j in (-1,0,1):
            t=a+.87*j
            l=r.uniform(.35,.84)*size
            tip=(end[0]+l*cos(t),end[1]+l*sin(t),end[2]+r.uniform(.37,1.05)*size)
            rod(end,tip,.028,bark,n=6,r2=.009)
            tuft(tip)
    for color,(v,f) in zip(palette,sets):
        if f:poly(v,f,color)


def lamp(fallen):
    post(0,0,0,.15,.22,IRON)
    post(0,0,.15,.55,.145,IRON,10,.094)
    with frame((0,0,.65),rot=(0,1.675 if fallen else 0,0)):
        post(0,0,0,5.11,.094,IRON,12,.055)
        for z in (.31,2.71,4.83,5.02):
            post(0,0,z,.064,.098,'steel')
        rod((0,0,4.6),(0,-1.05,5.39),.037,IRON)
        rod((0,0,5.11),(0,-1.05,5.39),.058,IRON)
        rod((0,-1.05,5.39),(0,-1.91,5.39),.058,IRON)
        ball((0,-2,5.38),(.24,.51,.127),IRON)
        box((0,-2,5.298),(.31,.66,.062),'#D5D5C9')
        box((0,-2,5.26),(.2,.49,.021),'#FCF1DD')


def signal(green,tilt):
    # Strong local movement kills power and pulls wiring out of the base.
    severity=.65 if tilt is True else float(tilt)
    failed=severity>.57
    bend=max(0,severity-.24)
    if failed:
        for j in range(3):
            last=(.04*j,.03,.48)
            for k in range(1,10):
                t=k/9
                pt=(.04*j-.28*t,-(.22+.06*j)*sin(t*pi)-.14*t,.48+.67*t-.31*sin(t*pi))
                rod(last,pt,.016,'black',6)
                last=pt
        box((.16,-.22,.31),(.191,.05,.351),IRON,rot=(-.73,.31,-.33))
    post(0,0,0,.22,.248,IRON)
    post(0,0,.18,.57,.17,IRON,12,.126)
    with frame((0,0,.66),rot=(bend*(.63 if green else .28),-bend*(.41 if green else .55),.36*bend)):
        post(0,0,0,5.16,.121,IRON,12,.078)
        ball((0,0,5.19),(.12,.12,.12),IRON)
        for face in range(2):
            with frame((0,0,2.55+.33*face),rot=(0,0,face*pi/2)):
                box((0,0,0),(1.78,.095,.32),PAINT)
                for s in (-1,1):
                    with frame((0,0,0),rot=(0,0,pi if s==1 else 0)):
                        box((0,-.053,0),(1.73,.013,.272),'#255648')
        # Local +X and +Y both point away from intersection. Facing -Y.
        rod((0,0,4.85),(-5.48,0,4.85),.089,IRON,10,.056)
        rod((0,0,3.94),(-2.15,0,4.85),.057,IRON)
        for x in (-.41,-5.13):
            box((x,0,4.15),(.46,.29,1.22),YELLOW)
            box((x,-.16,4.15),(.411,.075,1.16),'black')
            for k,mat in enumerate(('go' if green else '#163D30','#593D17','#57191B' if green else 'stop')):
                if failed:mat=('#183129','#3a301f','#381e22')[k]
                z=3.78+.371*k
                rod((x,-.165,z),(x,-.219,z),.142,mat,14)
                # Rolled signal visor with open bottom.
                vs=[(x+.157*cos(t*pi/10),y,z+.157*sin(t*pi/10)) for t in range(11) for y in (-.195,-.428)]
                poly(vs,[(j,j+1,j+3,j+2) for j in range(0,20,2)],IRON)
        # Pedestrian crossing on pole
        box((0,-.182,1.58),(.49,.24,.5),YELLOW)
        box((0,-.315,1.58),(.448,.052,.445),'black')
        if failed:pass
        elif green:
            ball((0,-.349,1.723),(.045,.021,.045),'cool')
            for a,b in [((0,.095),(0,-.047)),((-.095,.009),(0,.063)),((.085,.006),(0,.063)),
                        ((-.085,-.165),(0,-.047)),((.094,-.16),(0,-.047))]:
                rod((a[0],-.346,1.58+a[1]),(b[0],-.346,1.58+b[1]),.021,'cool',6)
        else:
            box((0,-.348,1.519),(.16,.026,.163),'stop')
            for k in range(4):
                box((-.066+.044*k,-.349,1.656),(.031,.027,.132),'stop')
        box((0,-.118,.456),(.15,.117,.214),YELLOW)
        rod((0,-.17,.453),(0,-.202,.453),.054,'steel')


def hydrant():
    red='#B42F21'
    post(0,0,0,.76,.122,red,12)
    for h in (.05,.61,.73):post(0,0,h,.039,.162,red,14)
    ball((0,0,.758),(.14,.14,.09),red)
    post(0,0,.82,.077,.057,'steel',6)
    for sign in (-1,1):
        rod((0,0,.467),(.204*sign,0,.467),.081,red)
        rod((.193*sign,0,.467),(.225*sign,0,.467),.094,'steel')
        rod((.225*sign,0,.467),(.255*sign,0,.467),.05,IRON,6)
    for s in (-1,1):
        last=(.221*s,-.015,.393)
        for k in range(1,11):
            t=k/10
            p=((.221-.16*t)*s,-.13*t,.393-.206*sin(pi*t))
            rod(last,p,.007,'steel',5)
            last=p
    for k in range(6):
        post(.137*cos(k*pi/3),.137*sin(k*pi/3),.764,.025,.012,'steel',6)


def bench():
    for x in (-.76,.76):
        for y in (-.19,.19):
            post(x,y,0,.45,.036,IRON)
        rod((x,-.24,.406),(x,.26,.406),.046,IRON)
        rod((x,.18,.36),(x,.325,.915),.041,IRON)
        rod((x,-.18,.46),(x,-.18,.667),.026,IRON)
        rod((x,-.18,.667),(x,.233,.667),.026,IRON)
        for j in range(5):post(x,-.192+j*.094,.484,.005,.01,'steel',6)
        for j in range(3):
            y=.191+j*.032
            z=.602+j*.113
            rod((x,y-.03,z),(x,y,z),.01,'steel',6)
    for k in range(5):
        box((0,-.192+k*.094,.462),(1.91,.082,.048),'oak')
    for k in range(3):
        box((0,.192+.032*k,.602+k*.113),(1.91,.05,.088),'oak',rot=(-.25,0,0))


def litter():
    post(0,0,.022,.84,.275,PARK,14)
    for k in range(20):
        post(.278*cos(k*pi/10),.278*sin(k*pi/10),.06,.76,.016,IRON,5)
    post(0,0,.826,.095,.306,IRON,18)
    post(0,0,.921,.004,.21,'black',18)
    for x in (-.25,.25):post(x,0,.92,.174,.022,IRON,6)
    ball((0,0,1.099),(.317,.317,.048),PARK,14)


def bike():
    """700c commuter with a double triangle frame, rack and a swept handlebar."""
    import geo
    geo.parent['vehicle_revision']=VEHICLE_REVISION
    enamel=material('Vehicle bicycle enamel','#355969',.29,.37)
    black=material('Vehicle bike rubber','#1c1c1b',.74)
    for x in (-.531,.531):
        hoop(x,0,.344,.323,.021,black,36)
        hoop(x,0,.344,.301,.009,'steel',36)
        rod((x,-.069,.344),(x,.069,.344),.022,'steel',10)
        for i in range(28):
            a=i*tau/28
            k=1 if i%2 else -1
            rod((x+.02*cos(a+k),.043*k,.344+.02*sin(a+k)),
                (x+.302*cos(a),0,.344+.302*sin(a)),.0017,'steel',4)
        for i in range(18):
            a,b=(pi*j/18 for j in (i,i+1))
            poly([(x+.361*cos(t),y,.344+.361*sin(t)) for t,y in
                  [(a,-.027),(b,-.027),(b,.027),(a,.027)]],[(0,1,2,3)],'black')
    seat=(-.202,0,.789)
    crank=(-.079,0,.289)
    head=(.306,0,.851)
    base=(.368,0,.724)
    for p,q,r in [(seat,crank,.018),(seat,head,.017),(head,base,.022),(base,crank,.022)]:
        rod(p,q,r,enamel,9)
    rod(seat,(-.239,0,.925),.014,'steel')
    ball((-.242,0,.941),(.113,.082,.034),black,14,6)
    ball((-.147,0,.939),(.074,.04,.028),black)
    rod(head,(.278,0,.953),.014,'steel')
    rod((.278,0,.953),(.359,0,.972),.015,'steel')
    for s in (-1,1):
        hub=(-.531,s*.065,.344)
        rod(hub,crank,.012,enamel,7)
        rod(hub,seat,.011,enamel,7)
        rod((.531,s*.052,.344),(.404,s*.044,.672),.014,enamel,8)
        rod((.404,s*.044,.672),base,.015,enamel,8)
        rod((.359,0,.972),(.35,s*.106,1.008),.012,'steel')
        rod((.35,s*.106,1.008),(.274,s*.264,1.015),.015,black)
        rod((.354,s*.121,1.008),(.343,s*.229,.987),.007,IRON)
        rod((-.079,.077*s,.289),(-.079+s*.141,.077*s,.289+.072*s),.012,'steel')
        box((-.079+s*.141,.118*s,.289+.072*s),(.083,.095,.023),black)
        rod(hub,(-.668,.066*s,.74),.006,IRON)
        rod(hub,(-.394,.066*s,.74),.006,IRON)
        rod((-.707,.066*s,.74),(-.223,.039*s,.74),.007,IRON)
    for i in range(5):
        rod((-.683+.076*i,-.066,.74),(-.683+.076*i,.066,.74),.006,IRON)
    for x,z,r in ((-.079,.289,.091),(-.531,.344,.048)):
        hoop(x,-.073,z,r,.007,IRON,24)
        for i in range(5):
            a=tau*i/5
            rod((x,-.073,z),(x+r*cos(a),-.073,z+r*sin(a)),.008,IRON)
    for s in (-1,1):
        rod((-.531,-.073,.344+.048*s),(-.079,-.073,.289+.091*s),.005,black,5)
    box((-.702,0,.738),(.021,.063,.041),'#ad2b1d')
    for x in (-.29,.29):post(x,.125,0,.736,.022,'steel')
    rod((-.29,.125,.736),(.29,.125,.736),.022,'steel')


VEHICLE_REVISION=4


def car(coat,variant=0,hit=False):
    """Vehicle facing +X. An impact is (severity, end, material[, side]).

    End is -1 at the tail, 0 at the cabin and +1 at the hood. Side is the
    local Y sign of the source. The caller owns the actual rubble footprint.
    """
    import geo
    # Isolate paint and glazing so smoothing cannot soften nearby architecture.
    old_cache,matrix=geo.cache,geo.M
    geo.cache={}

    try:
        with group('Vehicle'):_draw_car(coat,variant,hit)
        for (name,_),(vs,fs,ids,slots) in geo.cache.items():
            # Share panel vertices along curved sections, retaining hard folds.
            coords={}
            index=[coords.setdefault(tuple(v),len(coords)) for v in vs]
            import bpy
            mesh=bpy.data.meshes.new(name)
            # Floating point endpoints that meet exactly after conversion to
            # Blender coordinates are one vertex (e.g. the hood tangents).
            faces=[]
            slots_used=[]
            for face,slot in zip(fs,ids):
                polygon=tuple(dict.fromkeys(index[i] for i in face))
                if len(polygon)>=3:
                    faces.append(polygon)
                    slots_used.append(slot)
            mesh.from_pydata(list(coords),[],faces)
            for m in slots:mesh.materials.append(geo.getmat(m))
            mesh.polygons.foreach_set('material_index',slots_used)
            mesh.update()
            mesh.shade_smooth()
            mesh.set_sharp_from_angle(angle=.71)
            ob=geo.put(name,mesh)
            ob['vehicle_type']=FLEET[variant].kind
        geo.parent['vehicle_revision']=VEHICLE_REVISION
    finally:
        geo.cache,geo.M=old_cache,matrix


def _draw_car(coat,variant,hit):
    if not hit:
        return _vehicle(coat,variant)
    import geo
    from mathutils import Vector
    impact=hit if isinstance(hit,tuple) else (2,0,'unknown')
    grade,end,source=impact[:3]
    if not grade:
        return _vehicle(coat,variant)
    side=impact[3] if len(impact)>3 else 0
    rng=Random(f'crumple/{coat}/{variant}/{impact}')
    # Lightweight glazing and timber do not crush the passenger cell as
    # deeply as masonry. These are relative visual weights, not loads.
    family=str(source).lower()
    weight={'glass':.14,'timber':.55,'wood':.55,'metal':.68,'steel':.87,'plaster':.37,'masonry':.91,
            'brick':.93,'stone':1.0,'concrete':1.0}.get(family,.87)
    strength=(.69 if grade>=2 else .16)*weight*rng.uniform(.9,1.08)
    cx=(1.31 if variant==3 and end<0 else 1.06)*end+rng.uniform(-.12,.12)
    cy=side*.57+rng.uniform(-.19,.19)
    skew=rng.uniform(-.33,.33)
    # Apply the same displacement to sheet metal, glazing, trim and seats.
    # Leave the wheel contact patches and chassis at the road height.
    old=geo.warp
    matrix=geo.M.copy()
    inv=matrix.inverted()
    def crush(p):
        q=inv@p
        x,y,z=q
        if z>.625:
            dx=x-cx+skew*(y-cy)
            dy=y-cy
            t=max(0,1-(dx/1.65)**2-(dy/1.84)**2)
            if t:
                pressure=t*t*(3-2*t)*strength
                bend=pressure*(z-.625)
                crease=sin(12*dx+4*dy)*.042+sin(24*z+dy)*.061
                q.z-=bend*(.94+crease)
                q.x+=bend*(-.073*dx+skew*.37+crease)
                q.y+=bend*(-.03*dy-.086*side+crease)
                p=matrix@q
        return old(p) if old else p
    geo.warp=crush
    try:
        _vehicle(coat,variant,(strength,end,side,rng))
    finally:
        geo.warp=old

    # A small scatter of broken safety glass and chips at the contact side.
    # Heavy slabs belong to the failed building, never to a vehicle asset.
    chips={'brick':('#924e37','#b67759','#844331'),
           'concrete':('#9e9686','#7d7b76'),'stone':('#9f978e','#a99e84'),
           'timber':('#b68d5c','#795e3c'),'wood':('#b68d5c','#795e3c'),
           'metal':('steel','#606465')}
    chips.update(steel=chips['metal'],masonry=chips['brick'])
    colours=chips.get(family,())+('#74979b','#a4b4b4')
    for i in range(14 if grade==1 else 33):
        x=cx+rng.uniform(-.74,.74)
        y=(side or rng.choice((-1,1)))*rng.uniform(.86,1.31)
        r=rng.uniform(.009,.049)
        poly([(x,y,.006),(x+r,y,.009),(x-.009,y+r,.013)],[(0,1,2)],rng.choice(colours))


def dumpster(lid):
    green='#3F675A'
    for x in (-.81,.81):
        for y in (-.46,.46):
            rod((x,y-.041,.102),(x,y+.041,.102),.094,'black',n=9)
    box((0,0,.219),(1.99,1.13,.102),green)
    for s in (-1,1):
        box((s*.983,0,.717),(.071,1.154,1.01),green)
        box((0,s*.538,.717),(1.937,.064,1.009),green)
        box((s*1.054,0,.769),(.103,1.111,.181),IRON)
        for x in (-.81,-.54,.54,.81):
            box((x,s*.572,.736),(.058,.042,.959),green)
    for y in (-.58,.58):
        box((0,y,1.205),(2.112,.075,.086),green)
        for x in (-.83,.83):
            box((x,y,.249),(.263,.045,.067),IRON)
            for h in (.293,.946,1.155):
                rod((x,y*.97,h),(x,y*1.064,h),.017,'steel',6)
    for sign in (-1,1):
        for y in (-.366,.366):
            box((1.064*sign,y,.771),(.15,.203,.141),'black')
            box((1.064*sign,y,.838),(.166,.228,.038),green)
    for x in (-.677,.677):box((x,-.6,1.07),(.231,.022,.071),YELLOW)
    for sign in (-1,1):
        with frame((.521*sign,.587,1.256),rot=(-.636 if lid and sign<0 else 0,0,0)):
            box((0,-.583,0),(1.029,1.21,.085),'black')
            rod((-.486,0,0),(.486,0,0),.041,'steel',8)
            rod((-.113,-1.214,.073),(.113,-1.214,.073),.019,IRON,7)
            for s in (-1,1):rod((s*.107,-1.214,.073),(s*.107,-1.14,.017),.018,IRON,6)
            for k in range(5):
                box((-.39+.19*k,-.58,.061),(.096,1.16,.054),IRON)
    if lid:
        for x,y,z in [(-.726,.144,.836),(-.199,-.082,1.133),(-.692,-.176,1.199)]:
            ball((x,y,z),(.331,.287,.302),'tyre',7)


def carton(r):
    box((0,0,0),(.521,.751,.419),r.choice(['#B48D60','#B0936F','#A98056']))
    box((0,0,.211),(.057,.749,.007),'#CDA97D')
    box((0,-.38,.024),(.064,.008,.373),'#CDA97D')
    box((.126,-.381,.064),(.172,.008,.11),PAINT)


def boxes(seed,damaged=False):
    r=Random(seed)
    for x in (-.456,.456):box((x,0,.092),(.079,.864,.142),'oak')
    for k in range(6):
        box((0,-.369+.148*k,.184),(1.205,.123,.043),'oak')
    for j in range(1 if damaged else 3):
        for k in range(2 if j<2 else 1):
            z=.418+j*.423
            with frame((-.273+.547*k,0,z),rot=(0,0,r.uniform(-.082,.082))):
                carton(r)


def refuse(x,y,z,r):
    rng=Random(f'{x}/{y}/{r}')
    pts=[]
    for j,(height,radius) in enumerate(((0,.54),(.19,.88),(.77,1),(1.46,.87),(1.89,.17))):
        for k in range(13):
            a=tau*k/13
            d=r*radius*rng.uniform(.84,1.16)
            pts.append((x+cos(a)*d+.05*j*r,y+sin(a)*d*.89,z+r*height))
    poly(pts,[(13*j+k,13*j+(k+1)%13,13*j+13+(k+1)%13,13*j+13+k) for k in range(13) for j in range(4)],'tyre')
    post(x,y,z+1.71*r,.38*r,r*.47,'tyre',7,.037)
    post(x,y,z+2.06*r,.034,.046,'#aa7557')
    post(x,y,z+2.09*r,.1,.031,'tyre',6,.094)


def alley(seed,damaged,fixture=None):
    """Shared lane furniture. The scene adds cables once it knows the rear walls."""
    rng=Random(781+seed)
    for i in (0,1):
        with frame((0,0,0),rot=(0,0,i*pi)):
            # Paired drains with recessed grilles and perimeter frames.
            for dx in (-9.1,11.5):
                box((dx,1.15,.006),(.9,.53,.015),IRON)
                for k in range(16):
                    box((dx-.416+k*.055,1.15,.016),(.022,.466,.018),'steel')
            shift=rng.uniform(.65,1.25) if damaged else 0
            lid=bool((seed+i)%2 or damaged)
            if fixture:
                fixture(dumpster,-7-.43*shift,3.451-shift,.39*shift,0,lid)
                fixture(boxes,-5.105,3.436,.123,0,seed+i,damaged)
            else:
                with frame((-7-.43*shift,3.451-shift,0),rot=(0,0,.39*shift)):
                    dumpster(lid)
                with frame((-5.105,3.436,0),rot=(0,0,.123)):boxes(seed+i,damaged)
            for k in range(3):
                refuse(-8.67-.52*k,3.69-.27*(k%2),0,.26+.03*k)
                refuse(21.28+.52*k,3.66,0,.26)
            for x in (-30.706,30.706):
                post(x,3.952,0,.796,.092,YELLOW)
                post(x,3.952,.65,.081,.095,'black')
                ball((x,3.952,.797),(.092,.092,.045),YELLOW)
            if damaged:
                refuse(-6.38,1.28,0,.242)
                for x,y,ang in ((-5.6,1.75,.67),(-4.38,2.24,-.41),(-5.04,.91,1.29)):
                    with frame((x,y,.263),rot=(0,pi/2,ang)):
                        carton(rng)
                for _ in range(33):
                    x,y=rng.uniform(-8.31,-3.65),rng.uniform(-.38,1.48)
                    if rng.random()<.35:
                        rod((x,y,.042),(x+.151,y+.071,.042),.041,rng.choice((PARK,'steel',PAINT)),8)
                    else:
                        box((x,y,.019),(.108,.179,.012),rng.choice((PAINT,'#c3986c','#887255')),rot=(.08,.044,rng.random()*pi))


def block(seed,damaged,road=None):
    def tilt(x,y):
        return road.local(x,y) if road else 0
    def fixture(x,y,angle=0):
        e=tilt(x,y)
        return frame((x+.16*e,y-.24*e,.043*e),rot=(.38*e,-.21*e,angle+.35*e))
    with group('Sidewalks and curb cuts'):paving(damaged,seed,road)
    with group('Service alley'):alley(seed,damaged>=2)
    for half in (0,1):
        with frame((0,0,0),rot=(0,0,half*pi)):
            with group('Canopies and tree grates'):
                for dx,dy,k in [(-10.43,-32.544,0),(21.64,-32.571,1),(32.622,-21.835,2),(32.622,11.885,3)]:
                    t=8*seed+4*half+k
                    with frame((dx,dy,0)):shade_tree(t,1.07+.081*(t%4))
            with group('Signals and street lighting'):
                with frame((-33.11,-33.093,0)):
                    signal(True,tilt(0,0))
                with frame((33.11,-33.093,0),rot=(0,0,pi/2)):
                    signal(False,tilt(0,0))
                with frame((32.93,-8.28,0),rot=(0,0,pi/2)):
                    lamp(tilt(0,0)>.71)
                with frame((32.93,24.51,0),rot=(0,0,pi/2)):lamp(tilt(0,0)>.65)
            with group('Street furniture'):
                with fixture(-28.13,-33.22,0):hydrant()
                with fixture(18.503,-33.18,pi):bench()
                with fixture(20.016,-33.075,0):litter()
                with fixture(24.264,-33.046,.047):bike()
                with fixture(32.874,16.26,-pi/2):bench()
                with fixture(32.92,-18.47,0):litter()
                if half and seed%2:
                    with fixture(32.922,-15.394,pi/2):bike()
                with frame((-6.31,-33.05,0)):lamp(tilt(0,0)>.64)
                with frame((25.81,-33.05,0)):lamp(tilt(0,0)>.57)
                with fixture(-7.827,-33.015,pi):bench()
            with group('Parked vehicles'):
                rng=Random(241+seed*2+half)
                for dx in (-9.42,-3.38,19.09,25.21):
                    if rng.random()<.29:continue
                    with frame((dx,-35.374,ROAD),rot=(0,0,pi+.019)):
                        coat,model=rng.choice(AUTO),rng.randrange(2)
                        with road.vehicle(model) if road else nullcontext():
                            car(coat,model)
                for i,dy in enumerate((-24.47,-18.87,-12.24,9.51,15.27,21.71)):
                    if rng.random()<.3:continue
                    yaw=rng.uniform(-.042,.042)
                    with frame((35.41,dy,ROAD),rot=(0,0,-pi/2+yaw)):
                        coat,model=rng.choice(AUTO),(i+seed+half)%3
                        with road.vehicle(model) if road else nullcontext():
                            car(coat,model)


def streets(severity):
    # Preserve old boolean calls. Numeric grades 1, 2, 3 are distinct.
    damaged=3 if severity is True else int(severity)
    if damaged not in (0,1,2,3):raise ValueError("severity must be a grade from 0 to 3")
    material('tarmac','#484B4F',rough=.87,noise=.91,scale=14)
    material('service','#807F78',rough=.83,noise=.79,scale=7)
    material('tyre','#1C1D21',rough=.81,noise=.44,scale=21)
    material('go','#47F88D',emit=3.6)
    material('stop','#FF3220',emit=3.9)
    for c in AUTO:material(c,c,rough=.21,metal=.38)
    for c in PAVERS:material(c,c,rough=.86,noise=.47,scale=9)
    with group('Roads and markings'):
        road=Pavement(damaged) if damaged else None
        if not road:box((0,0,ROAD-.12),(172,172,.24),'tarmac')
        for y in (-80,0,80):
            for x in (-40,40):
                with frame((x,y,0)):avenue(34,road)
        for x in (-80,0,80):
            for y in (-40,40):
                with frame((x,y,0),rot=(0,0,pi/2)):avenue(34,road)
    for a,x in enumerate((-40,40)):
        for b,y in enumerate((-40,40)):
            with frame((x,y,0)):
                block(a+2*b,damaged,road)

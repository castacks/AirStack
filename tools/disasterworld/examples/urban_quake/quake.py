"""Site-specific earthquake damage. Grade is local, 0 through 4."""
from math import pi,sin,cos,tau,atan2,hypot
from district import damage_rng
import deck
from mathutils import Vector
from geo import box,rod,poly,frame,ball,group

def field(s,g):
    # Displacement accumulates at particular failed stories. Upper levels
    # travel together. The slope reverses between Harbor and Alder.
    profiles={
      0:[(7.2,3.6,-.19,-.12,.23,-1)],
      1:[(14.4,3.6,.11,-.035,.08,1)],
      3:[(3.6,3.6,1.35,-.96,2.68,1)],
      5:[(0,3.6,-.63,-.51,.52,-1)],
      6:[(0,3.6,-1.12,-.74,2.84,-1),(3.6,3.6,-1.19,-.22,2.60,-1),(7.2,3.6,-.61,-.48,1.8,-1)],
      11:[(0,3.6,.77,-.92,1.76,-1)],
      13:[(3.6,3.6,.19,.12,.32,1)]}
    rows=profiles.get(s.index,[]) if g>=2 else []
    if s.index==6 and g==3:rows=rows[:1]
    factor=.27 if g==2 and s.index!=1 else 1
    def apply(p):
        x,y,z=p
        u,v,t=x,y,z
        for base,h,dx,dy,dz,sgn in rows:
            a=min(1.,max(0.,(z-base)/h))*factor
            u+=dx*a;v+=dy*a
            t-=a*dz*(.62+.32*sgn*x/(s.width/2)-.012*(y+7))
        return Vector((u,v,t))
    return apply

def affected(s,l,g):
    if g<=1:return False
    # Keep both inspected floors and the floors at structural failures.
    if g>=3:
        if s.index in (2,10):return True
        from interiors import views
        if l in (v[0] for v in views(s.i)):return True
        if any(failure(s,l,j,0,g) for j in range(5)):return True
    floors={0:(3,2,1),1:(4,5),3:(1,2),4:(2,),5:(0,1,3),
            6:(0,1,2,3),11:(0,1),13:(2,1)}
    return l in floors.get(s.index,())[:(1 if g==2 else 2 if g==3 and s.index==6 else 6)]

def failure(s,l,j,side,g):
    """Map front and side runs independently. Side 1 is traversed rear to front."""
    if g<2:return False
    k=s.index
    if side==2:return k==6 and g==4 and (l==0 or (l==1 and j>2))
    if side==1:
        if g>=3 and k in (2,4,7,10) and l>=1 and j==5:return True
        if k==0:return (g==3 and j>=7-l and l>=2)
        if k==6:return j>=max(0,2*l+3-g) and l<g-1
        if k==11:return g==3 and j>=4 and l==0
        if k==5:return g==3 and j>=4 and l==0
        return False
    if side==3:
        if g>=3 and j==0 and ((k==12 and l>=3) or (k==14 and l==0) or (k==8 and l>=2)):return True
        if k in (13,15):return g==3 and l==s.levels-1 and j==0
        if k==3:return g==3 and l==1 and j<3
        return k==6 and g==4 and l==0 and j<3
    runs={
        0:({3:[0]} if g==2 else {1:[0],2:[0,1],3:[0,1,2]}),
        1:{4:[3],5:[3,4],8:[2,3],9:[1,2,3],10:[1,2],11:[1]},
        2:{1:[0],2:[0,1]},
        7:{1:[0],2:[0,1]},
        9:{3:[1,2],4:[1,2,3],5:[2,3],6:[3]},
        10:{1:[0],2:[0,1],3:[0,1,2]},
        12:{2:[3],3:[3,4],4:[4]},
        14:{0:[3,4],1:[3]},
        3:({1:[4]} if g==2 else {1:[1,2,3,4],2:[4]}),
        5:({0:[0]} if g==2 else {0:[0,1,2],1:[1],3:[4]}),
        6:({0:[0,1,2,3],1:[0]} if g==3 else {0:[0,1,2,3,4],1:[0,1,2,3],2:[0,1],3:[0]}),
        11:{0:[0,1,2],1:[0]}}
    return j in runs.get(k,{}).get(l,())

def cracks(s,l,j,side,g):
    if not g:return False
    # Keep a stable center of damage as the district severity increases.
    focus={0:(0,3),1:(3,4),3:(4,1),4:(1,2),5:(0,0),6:(0,0),8:(4,2),
           10:(2,1),11:(0,0),12:(3,3),13:(4,2),15:(4,2)}.get(s.index,(1,1))
    d=abs(j-focus[0])+abs(l-focus[1])+(0 if side==0 else 2)
    return d<g or (d<=g+1 and damage_rng(101*s.index+8*l+7*j+150*side).random()<.19*g)

def fissure(x,z,span,slope,rng,y=-.012):
    # Branching diagonal crack following mortar joints with local spalling.
    u,v=x,z
    runs=max(4,int(span/.09))
    for j in range(runs):
        next_x=u+span/runs*slope*rng.uniform(-.25,2.45)
        next_z=v+span/runs
        r=.021*(1-.72*j/runs)
        rod((u,y,v),(next_x,y,v+.014),r,'#352922',5)
        rod((next_x,y,v+.014),(next_x,y,next_z),r,'#352922',5)
        if j==1:
            rod((u,y,v),(u-.24*slope,y,v+.18),.013,'#332c24',5,.002)
        u,v=next_x,next_z

def glazing(left,right,bottom,top,rng):
    """Retained glass tapers away from one jamb. Some panes fall out fully."""
    if rng.random()<.26:return
    width=right-left
    for sign,z in ((1,bottom),(-1,top)):
        if rng.random()<.22:continue
        reverse=rng.random()<.5
        extent=width*rng.uniform(.28,1)
        height=(top-bottom)*rng.uniform(.055,.46)
        count=rng.randint(4,10)
        prev=None
        for k in range(count+1):
            t=(k+(rng.uniform(-.39,.39) if 0<k<count else 0))/count
            x=right-extent*t if reverse else left+extent*t
            tip=z+sign*max(.002,height*(1-t)**1.2*rng.uniform(.28,1.22))
            edge=((x,.108,z),(x,rng.uniform(.062,.118),tip))
            if prev:
                poly([*prev,edge[1],edge[0]],[(0,1,2),(0,2,3)],
                     rng.choice(['#88a3a5','#789595','#a5bcbd']))
                if k%3==0:rod(prev[1],edge[1],.007,'#cfdddd',4)
            prev=edge


def breach(w,s,l,j,side,g,m,trim,rng):
    """A continuous lost run has *one* torn boundary at each surviving pier.
    No centered stamps, repeated rings or hourglass-shaped holes."""
    count=6 if side%2 else 5
    if s.index in (1,5,9):
        # Curtain-wall failure leaves aluminum hangers and rails rather than bricks.
        with frame((-w*.4,.09,3.34),(.21,rng.uniform(-.5,.15),0)):
            box((0,0,-1.59),(.078,.12,3.19),trim)
            box((w*.3,0,-.77),(w*.6,.07,.054),trim)
        if (l+j)%2:
            box((w*.29,.1,1.68),(.09,.13,3.36),trim)
        # Remnants stay in the bottom channel. A partially detached
        # transom hangs from the ceiling bracket on a subset of panels.
        box((0,.096,.045),(w,.12,.09),trim)
        glazing(-w/2,-w*.16,.064,1.06,rng)
        if (l+side+j)%3==0:
            with frame((w*.31,.06,3.34),(.52,-.36,.11)):
                box((0,0,-1.13),(.093,.11,2.26),trim)
                box((-.54,0,-2.21),(1.14,.13,.1),trim)
                glazing(-1.08,0,-2.19,-.74,rng)
        box((0,.08,3.45),(w,.31,.21),'steel')
        return
    for sign in (-1,1):
        neighbor=j+sign
        if not 0<=neighbor<count or failure(s,l,neighbor,side,g):continue
        # Masonry tears diagonally out of a single surviving edge.
        ascending=(s.index+l+side)%2==0
        tail=rng.uniform(.15,.52)*w
        for t in range(20):
            z=(t+.5)*3.34/20
            k=(t if ascending else 19-t)/19
            a=max(.03,tail*k**1.3+rng.uniform(-.17,.17)+.06)
            box((sign*(w-a)*.5,.12,z),(a,.24,.167),m)
            if t%3==0:
                box((sign*(w*.5-a),.09,z),(.15,.27,.13),'dust',(.1,.24,.035))
    # The replacement deck generates its own anchored edge details.
    # Suppress the old straight strips on both faces of a broken corner.
    def meets_tear(level):
        t=deck.scar(s,level,g)
        if not t:return False
        if side==0:
            x=(j-2)*w
            return t.limit(x-w/2,x+w/2)>-7
        return (side,j)==((1,5) if t.side<0 else (3,0))
    upper=meets_tear(l+1)
    # Some torn deck edges carry a length of suspended conduit.
    if l and not upper and rng.random()<.59:
        pt=(-w*.42,.13,3.31);sag=rng.uniform(.35,2.1)
        for t in range(1,14):
            q=(-w*.42+t*w*.84/13,.1-.44*sin(t*pi/13),3.31-sag*sin(t*pi/13))
            rod(pt,q,.017,'black',5);pt=q
    for k in range(0 if upper else rng.randint(3,9)):
        x=rng.uniform(-w/2,w/2)
        h=rng.uniform(.04,.41)
        ball((x,.08,3.34-h*.15),(.29,.21,h*.71),'concrete',5,3)
        tip=(x+.12,rng.uniform(-.57,.21),3.34-h*1.6)
        rod((x,.11,3.43),tip,.022,'#5a4030',5)
        rod(tip,(x+rng.uniform(-.35,.32),-.24,tip[2]-.17),.017,'#5a4030',5)
    if l and not meets_tear(l):
        for k in range(13):
            x=-w*.49+(k+.5)*w*.98/13
            length=rng.uniform(.14,.87)
            box((x,.16-length*.5,-.111),(w/13,length,rng.uniform(.125,.297)),
                rng.choice(['dust','concrete']),(rng.uniform(-.4,.2),.04,0))

def fallout(s,g,m,trim):
    """Use separate fall lines for upper corner losses and lower frame failures."""
    if g==0:return
    cx={0:-7,1:3,2:-8,3:7,4:-6,5:-5,6:-6,7:-7,8:8,9:1,10:-8,11:-8,12:6,13:9.8,14:7,15:9}.get(s.index,-3)
    rng=damage_rng(s.index+63)
    with group('Impact · fragments'):
        n={1:22,2:150,3:365,4:560}[g]
        for j in range(n):
            x=cx+rng.gauss(0,1+g*.62)
            y=-7.22-rng.random()**1.6*(1.2+g*1.35)
            if abs(x)>s.width/2+.9:continue
            r=rng.uniform(.035,.106)*g
            z=-.15 if y< -11 else 0
            if s.index in (1,4,5,9):
                poly([(x,y,z+.012),(x+.7*r,y+r,z+.014),(x-r*1.62,y+r,z+.059)],[(0,1,2)],'#86a7a8')
            else:
                box((x,y,z+.18*r),(r*1.8,r,.65*r),rng.choice([m,m,'dust','concrete']),(.19,.26,rng.random()*pi))
        if g>=2 and s.index in (1,5,4):
            for j in range(2*g):
                x,y=cx+rng.uniform(-3,3),-7.77-rng.random()*2.61
                with frame((x,y,.09+j*.027),(.08,.033,rng.uniform(-.41,.48))):
                    box((0,0,0),(rng.uniform(1,4),.081,.105),trim)
                    if j%2:box((.52,.49,0),(.067,1.05,.11),trim)
    if g>=2 and s.index not in (1,4,5,9):
        rubble(s,m,trim,cx,g)
        if g>=3 and s.index in (0,6,11):spill(s,m,trim)
        if g==4:rubble(s,m,trim,4.5,3)

def shard_shape(dx,dy,h,rng):
    """Fractured, finite section of a wall or concrete deck."""
    ring=[(-.5,-.35),(-.39,-.5),(.27,-.5),(.5,-.29),(.48,.27),(.14,.49),(-.45,.46)]
    edge=[(dx*(u+rng.uniform(-.07,.07)),dy*(v+rng.uniform(-.08,.08))) for u,v in ring]
    verts=[(u,v,-h*.51) for u,v in edge]+[(u*.95,v*.99,h*.49) for u,v in edge]
    faces=[tuple(reversed(range(7))),tuple(range(7,14))]+[(j,(j+1)%7,7+(j+1)%7,j+7) for j in range(7)]
    return verts,faces

def shard(x,y,z,dx,dy,h,mat,rng,rotation=(0,0,0)):
    verts,faces=shard_shape(dx,dy,h,rng)
    with frame((x,y,z),rotation):
        poly(verts,faces,mat)

def rubble(s,m,trim,cx,g,*,apron=None,brick_color=None):
    """A linear masonry apron sheds bricks, lintels and timber out onto the road.
    Concrete frames produce a longer ridge with overlapping pieces of floor deck.
    Build the support terrain first, sample its triangle heights for the fragments.
    """
    brick=brick_color is not None or s.index in (0,8,13,15)
    rng=damage_rng(7653+s.index)
    if apron is not None:
        left,right,reach,height=apron
    elif s.index==6 and g==4:
        left,right,reach,height=(-14.5,10.6,7.3,3.27) if cx<0 else (9.7,13.8,3.2,.84)
    elif g==2:
        left,right,reach,height=cx-2.43,cx+1.86,2.92,.61
    else:
        left,right,reach,height={
          0:(-12,1,5.8,1.61),6:(-14,5,5.6,1.94),3:(-2.8,13.5,5.06,1.36),
          11:(-12.4,2.72,4.99,1.6),13:(5.5,13.6,4.73,1.07),15:(6.42,12.3,3.16,.78)
        }.get(s.index,(cx-3,cx+3,3.4,.92))
    left=max(-14.7,left);right=min(14.7,right)
    length=right-left
    count=int(6*length);rows=12
    ridges=[(rng.uniform(.04,.99),rng.uniform(.12,.36),rng.uniform(.49,1.2)) for j in range(5)]
    def point(j,k):
        a=j/count;b=k/rows
        x=left+a*length
        bank=max(amp*max(0,1-abs(a-center)/spread) for center,spread,amp in ridges)
        bank=max(.09,bank)*min(1,7*a,7*(1-a))
        d=b*reach
        z=(.21+.83*bank)*height*max(0,1-abs(b-.14)/(.49+.45*bank))**1.18
        z*=min(1,k*.87,rows-k,j*.5,(count-j)*.5)
        z*=rng.uniform(.83,1.16)
        return (x,-7-d,z-(.15 if d>4 else 0)-.022)
    vs=[point(j,k) for j in range(count+1) for k in range(rows+1)]
    tris=[]
    for j in range(count):
        for k in range(rows):
            a=j*(rows+1)+k;b=a+rows+1
            tris.extend(((a,a+1,b),(a+1,b+1,b)))
    with group('Impact · wall fall' if brick else 'Impact · slab stack'):
        poly(vs,tris,'dust')
        def pick():
            ids=rng.choice(tris)
            u,v=rng.random(),rng.random()
            if u+v>1:u,v=1-u,1-v
            return tuple(a*u+b*v+c*(1-u-v) for a,b,c in zip(*(vs[i] for i in ids)))
        for j in range(int(length*reach*(30 if brick else 13))):
            x,y,z=pick()
            if z<.01 and rng.random()>.29:continue
            if brick and j%3:
                col=rng.choice(['#924b3a','#bc7758','#824638','#a46446','#b08163','#884533','#d1b8a2'])
                if brick_color and rng.random()<.72:col=brick_color
                box((x,y,z+.042),(.233,.112,.085),col,(rng.uniform(-.6,.6),rng.uniform(-.63,.52),rng.uniform(0,pi)))
            else:
                a=rng.uniform(.06,.24 if brick else .54)
                shard(x,y,z+a*.16,1.45*a,a,.53*a,rng.choice([m,'dust','concrete','#726a60','#c5bfb6']),rng,(.24,rng.uniform(-.65,.65),rng.uniform(-pi,pi)))
        # Rest larger coherent wall leaves and floor plates along the
        # actual apron slope, with both ends sampled on its triangulation.
        def sample(a,b):
            u,v=a*count,b*rows
            j,k=int(u),int(v)
            i=j*(rows+1)+k
            u-=j
            v-=k
            if u+v>1:
                i+=rows+2
                u,v=1-u,1-v
                step=-1
            else:step=1
            return Vector(vs[i])*(1-u-v)+Vector(vs[i+step*(rows+1)])*u+Vector(vs[i+step])*v

        if g>=3:
            panels=damage_rng(197+s.index)
            n=max(1,int(length/(4.6 if brick else 5.2)))
            for k in range(n):
                a=(k+.5)/n
                if brick_color:
                    if panels.random()<.39:continue
                    a=max(.16,min(.84,a+panels.uniform(-.21,.21)/n))
                p=sample(a,panels.uniform(.12,.26))
                q=sample(a+panels.uniform(-.41,.41)/length,panels.uniform(.54,.81))
                v=p-q
                slope=atan2(v.z,hypot(v.x,v.y))
                with frame((p+q)*.5+Vector((0,0,.085)),(slope,0,atan2(-v.x,v.y))):
                    if brick_color and panels.random()<.45:
                        shard(0,0,.04,panels.uniform(.72,2.37),v.length,.23,'concrete',panels)
                        for h in range(panels.randint(2,5)):
                            x=panels.uniform(-.35,.35)
                            rod((x,0,0),(x+.13,-v.length*.6,.03),.016,'#694c3b',6)
                    elif brick:
                        # Patches of running bond stay together around a lintel.
                        rows_left=int(v.length/.102)
                        for t in range(rows_left):
                            half=min(5,2+min(t,rows_left-t))+panels.choice([-1,0,0])
                            for col in range(-half,half):
                                x=(col+.5*(t%2))*.241
                                y=(t-(rows_left-1)*.5)*.102
                                box((x,y,0),(.235,.097,.129),brick_color if brick_color and panels.random()<.81 else panels.choice(
                                    ['#9e543f','#8b4935','#b3684e','#a6573e','#ba7856']))
                        box((0,v.length*.31,.121),(2.62,.232,.171),'concrete')
                        box((.22,v.length*.31,.22),(2.21,.166,.061),trim)
                    else:
                        width=panels.uniform(2.24,3.89)
                        shard(0,0,0,width,v.length,.33,'concrete',panels)
                        for h in range(6):
                            x=width*(h/7-.39)
                            y=-v.length*.43
                            end=(x+.09,y-panels.uniform(.2,.62),panels.uniform(-.11,.32))
                            rod((x,y+.42,0),end,.024,'#694c3b',6)
                            rod(end,(x+.24,end[1]-.12,end[2]-.17),.021,'#694c3b',6)
                        if k%2==0:
                            box((.27,0,.19),(width*.69,.36,.24),m,(.12,.06,.24))
        # Long members remain recognisable amongst crushed fines.
        for j in range(max(2,int(length*.95))):
            x,y,z=pick()
            if z<0:continue
            with frame((x,y,z+.06),(.21,rng.uniform(-.36,.36),rng.uniform(-1.14,1.09))):
                if brick:
                    if j%3==1:
                        for a in range(4):
                            for b in range(rng.randint(4,8)):
                                box(((b-3)*.247+a%2*.121,a*.106,.03),(.24,.1,.133),brick_color or '#9e5b43')
                    else:
                        box((0,0,0),(rng.uniform(1.24,3.71),.166,.152),'walnut')
                        box((.5,.12,.115),(1.78,.081,.082),trim,(0,.11,.23))
                else:
                    length2=rng.uniform(1.8,4.4)
                    shard(0,0,0,length2,rng.uniform(.92,2.02),.247,'concrete',rng)
                    for k in range(4):
                        u=length2*.5
                        rod((u*.48,.28*k-.46,0),(u+rng.uniform(.3,.96),.28*k-.42,.19),.022,'#583826',6)

def crushed_supports(s):
    """Exposed column cages on the failed storey. Short sections buckle independently."""
    rng=damage_rng(980+s.index)
    with group('Frame · broken bearings'):
        for j in range(4 if s.index!=11 else 3):
            x=(-.5+j*.2)*s.width+.23
            if s.index==3:x=-x
            with frame((x,-6.71,3.6 if s.index==3 else 0)):
                z=rng.uniform(.82,2.51)
                a=(rng.uniform(-.66,.65),-.42,z)
                for k in (-1,1):
                    end=0 if k<0 else 3.34
                    boundary=z+.56*k
                    box((0,.025,(boundary+end)/2),(.43,.43,abs(boundary-end)),'concrete')
                    for m in range(7):
                        shard(rng.uniform(-.13,.13),rng.uniform(-.093,.093),boundary,.19,.22,.39,'dust',rng)
                    for jx in (-.146,.146):
                        for jy in (-.153,.153):
                            rod((jx,jy,boundary+.17*k),(a[0]+jx,a[1]+jy,a[2]),.026,'#614638',7)
                for h in (-.17,.17):
                    for sg in (-1,1):
                        rod((a[0]-.17,a[1]+sg*.17,z+h),(a[0]+.17,a[1]+sg*.17,z+h),.014,'#674032',6)
                        rod((a[0]+sg*.17,a[1]-.17,z+h),(a[0]+sg*.17,a[1]+.17,z+h),.014,'#674032',6)

def spill(s,m,trim):
    # Return around the failed corner and carry through the back only on Alder.
    rng=damage_rng(s.index*17+87)
    with group('Impact · flanking debris'):
        for k in range(330):
            x=-s.width/2-rng.random()**2*min(14.79-s.width/2,2.91)
            y=-7.79+rng.random()*9.5
            if s.index==6 and k%3==0:x,y=rng.uniform(-10,9),17+.18+rng.random()**2*2.63
            a=rng.uniform(.04,.31)
            shard(x,y,a*.07,a*1.73,a,a*.47,rng.choice([m,'dust','concrete']),rng,(.11,.05,rng.uniform(-pi,pi)))

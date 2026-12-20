"""Original parametric FF&E in floor-local metres. All finishes and art are geometry."""
from math import pi, sin, cos
from random import Random
from contextlib import nullcontext
from district import damage_rng
from geo import box, rod, ball, poly, light, frame, group

ink = '#233139'
ivory = '#f4ecda'
terracotta = '#bb6946'
paper = '#fffbee'
colors = ('#205751','#215c75','#954834','#193d51','#465936','#98472f','#39706f','#a74332')
accents = ('#d6904c','#dc7348','#ce9742','#ce9250','#d78258','#356164','#c39760','#295958')
bindings = (ink, ivory, terracotta, '#c9974c', '#40676d', '#675461', '#87a099', '#cfbaa6')

def views(i):
    """Camera suggestions (storey, origin, target, horizontal lens in mm)."""
    return [
        [(0,(-.78,-5.84,1.59),(-5.38,-.6,1.35),23),(1,(1.65,-5.7,1.51),(5.95,-1.15,1.1),22)],
        [(0,(.7,-5.85,1.64),(-4.8,-.8,1.28),21),(2,(1.35,-5.93,1.53),(5.7,-1.54,1.16),22)],
        [(0,(1.36,-5.75,1.63),(5.7,-1.75,1.24),21),(1,(-1.38,-5.8,1.5),(-5.5,-1.98,1.31),21)],
        [(0,(-.38,-6.09,1.58),(-5.5,-.72,1.27),22),(1,(-1.78,-5.93,1.43),(-5.47,-1,1.07),23)],
        [(0,(1.42,-5.68,1.58),(5.66,-2.01,1.3),21),(2,(-1.66,-5.8,1.49),(-5.35,-1.32,1.15),22)],
        [(0,(1.41,-5.85,1.49),(5.47,-1.74,1.1),21),(1,(-1.5,-5.7,1.67),(-5.5,-1.3,1.32),22)],
        [(0,(-.3,-5.92,1.58),(-5.05,-.88,1.37),22),(1,(1.68,-5.93,1.62),(5.58,-1.39,1.21),22)],
        [(0,(-.61,-5.69,1.51),(-5.6,-.67,1.18),24),(1,(-8.85,-5.87,1.44),(-5.55,-1.1,1.16),22)]
    ][i]

def cube(x,y,z,w,d,h,m,az=0):
    box((x,y,z),(w,d,h),m,rot=(0,0,az))

def cyl(x,y,z,r,h,m,n=12,r2=None):
    rod((x,y,z),(x,y,z+h),r,m,n=n,r2=r2)

def foliage(x,y,z,s=1,fallen=False):
    with frame((x,y,z)):
        pot=R.choice((ivory,terracotta,'concrete'))
        cyl(0,0,0,.154*s,.348*s,pot,18,.222*s)
        cyl(0,0,.31*s,.237*s,.052*s,pot,18)
        cyl(0,0,.362*s,.213*s,.004*s,'#503a28',16)
        for j in range(16):
            a=j*2.399
            h=.5+.046*j+R.uniform(-.06,.06)
            l=.46-.014*j
            m=R.choice(('#336349','#6b843d','#284d34','#85954d'))
            def leaf(t,side=0):
                w=.061*side*(sin(pi*t)**.64)
                r=l*(.18+.82*t)
                height=.366+(h-.366)*(.39+.61*t)+.14*sin(pi*t)-.025*abs(side)
                transverse=r*sin(a)+w*cos(a)
                # With the pot on its side, local Y is the floor normal.
                # Broad leaves bend against the ground at the pot rim.
                if fallen:transverse=max(transverse,-.237*cos(pi/36))
                return ((r*cos(a)-w*sin(a))*s,transverse*s,height*s)
            rod((0,0,.357*s),leaf(0),.006*s,m,4)
            v=[leaf(0)]+[leaf(t,side) for t in (.22,.49,.79) for side in (-1,0,1)]+[leaf(1)]
            poly(v,[(0,1,2),(0,2,3),(7,10,8),(8,10,9)]+
                 [(k,k+3,k+4,k+1) for k in (1,2,4,5)],m)

def art(x,y,z,w,h):
    with frame((x,y,z), rot=(0,Q.uniform(-.29,.24) if D and (x<0 or Q.random()<.77) else 0,0)):
        cube(0,0,0,w,.055,h,'walnut')
        cube(0,-.031,0,w-.07,.012,h-.07,ivory)
        cube(0,-.039,0,.82*w,.012,.81*h,'#e7d7bb')
        rod((w*.09,-.047,h*.114),(w*.09,-.058,h*.114),.245*min(w,h),A,28)
        for j in range(3):
            yy=-.062-j*.004
            poly([(-.41*w,yy,-.405*h),(.41*w,yy,-.405*h),
                  (.41*w,yy,h*(.1-.17*j)),(w*(.18-.19*j),yy,h*(.07-.1*j)),
                  (-.41*w,yy,-h*(.13+.04*j))],[(0,1,2,3,4)],(T,'#998566',ink)[j])

def rug(x,y,w,d,m):
    for k,c in enumerate((m,ivory,m)):
        cube(x,y,.011+k*.002,w-k*.135,d-k*.135,.012,c)
    for k in range(6):
        cube(x,y+(-.5*d+.23+k*.052),.023,w-.38,.022,.005,ivory)

def cup(x,y,z):
    cyl(x,y,z,.038,.094,paper,10,.049)
    cyl(x,y,z+.094,.043,.003,'#502f22',10)
    for k in range(7):
        def point(t):return (x+.038+.033*sin(t*pi/7),y,z+.049+.029*cos(t*pi/7))
        rod(point(k),point(k+1),.006,ivory,5)

def books(x,y,z,w):
    R=Random(4127+int(x*100+y*46+z*94)+I*136+L)
    q=-w/2
    while q<w/2-.09:
        t=R.uniform(.035,.098)
        h=R.uniform(.18,.315)
        cube(x+q+t/2,y,z+h/2,t-.003,.208,h,R.choice(bindings))
        if R.random()<.41:
            cube(x+q+t/2,y-.106,z+.048,t-.006,.008,.017,'brass')
        q+=t

def spill_books(x,y,w,fallen,freestanding,open_back):
    """Fan loose volumes into the aisle. Stacks rest on the floor or exposed back."""
    rng=damage_rng(f'books/{alternate}/{L}/{x}/{y}')
    def volume(u,v,z,angle,opened):
        h=rng.uniform(.029,.059)
        length=rng.uniform(.214,.312)
        cover=rng.choice(bindings)
        with frame((u,v,z),rot=(0,0,angle)):
            for side in ((-1,1) if opened else (1,)):
                offset=side*.095 if opened else 0
                cube(offset,0,.004,.196,length,.008,cover)
                cube(offset,0,h/2,.18,length-.016,h-.009,'#efe2c3')
            if not opened:
                cube(0,0,h-.004,.196,length,.008,cover)
                cube(-.094,0,h/2,.011,length,h,cover)
        return h
    with group(f'L{L+1:02} · Spilled books'):
        for j in range(5 if open_back else 6 if fallen else 4):
            for k in range(6):
                if rng.random()<.21:continue
                u=x+(k-2.5)*(w-.21)/6+rng.uniform(-.068,.068)
                v=y-.49-j*.355+rng.uniform(-.06,.06)
                if open_back:
                    v=y-.19-(.313+.426*j)
                z=.382 if fallen and not open_back else .004
                for n in range(rng.choice((1,1,2,2,3))):
                    z+=volume(u,v,z,rng.uniform(-pi,pi),False)
        if freestanding:
            for k in range(26):
                volume(x+rng.uniform(-w*.66,w*.91),y-rng.uniform(2.72,3.92),
                       .006,rng.uniform(-pi,pi),k%7==0)


def shelving(x,y,w=1.8,stock='books'):
    library_stack=D and stock=='books'
    island=y<0
    # Front feet form the hinge. Keep a few wall cases bolted to their anchors.
    fallen=library_stack and (island or (x>0 and x<7.2) or
                              (x<0 and -6.7<x<-5.1) or (alternate and x<-7))
    # The thin hardboard backing tears free on impact on some cases, exposing the tiers.
    open_back=fallen and ((island and x>-7) or (x>0 and x<5))
    if library_stack:spill_books(x,y,w,fallen,island,open_back)
    with frame((x,y-.19,0),rot=(pi/2 if fallen else 0,0,0)),frame((0,.19,0)):
        with group(f'L{L+1:02} · Fallen stacks') if fallen else nullcontext():
            if open_back:
                for side in (-1,1):
                    cube(side*(w/2-.067),.169,1.14,.134,.045,2.28,'walnut')
                box((-.12,.231,.42),(w*.83,.036,.184),'walnut',rot=(.07,.17,.09))
            else:cube(0,.169,1.14,w,.045,2.28,'walnut')
            for a in (-1,1):
                cube(a*(w/2-.025),0,1.14,.05,.38,2.28,'oak')
            for j in range(6):
                z=.1+j*.426
                cube(0,0,z,w,.38,.055,'oak')
                if fallen or j==5 or (D and (x<0 or x>5) and j in (1,3)): continue
                if stock=='books':
                    books(0,-.03,z+.03,(w-.13)*(.53 if D else 1))
                elif stock=='pots':
                    for k in range(4): foliage((k-1.5)*w/4,0,z+.028,.32)
                else:
                    for k in range(4):
                        cube((k-1.5)*w/4,0,z+.166,.227,.29,.27,ivory if k%2 else T)
                        cube((k-1.5)*w/4,-.15,z+.18,.1,.01,.047,'#b1bcb5')


def padded(p,d,m,rot=(0,0,0),radius=.06):
    """Rolled upholstery corners with gently crowned top and underside."""
    x,y,z=[v/2 for v in d]
    r=min(radius,x*.72,y*.72)
    v,f=[],[]
    with frame(p,rot):
        for layer,(scale,h) in enumerate(((.93,-1),(1,-.61),(1,.55),(.94,.93),(.69,1.01))):
            for k,(sx,sy) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
                for j in range(3):
                    a=k*pi/2+j*pi/4
                    v.append((scale*((x-r)*sx+r*cos(a)),scale*((y-r)*sy+r*sin(a)),z*h))
            if layer:
                for k in range(12):
                    i=12*layer+k
                    j=12*layer+(k+1)%12
                    f.append((i-12,j-12,j,i))
        f.extend((tuple(reversed(range(12))),tuple(range(48,60))))
        poly(v,f,m)


def sofa(x,y,az=0,w=2.65,col=None):
    m=col or T
    with frame((x,y,0),rot=(0,0,az)):
        for s in (-1,1):
            for t in (-1,1):cyl(s*(w/2-.13),t*.336,0,.043,.155,'walnut',7,.033)
        cube(0,0,.157,w-.12,.762,.121,'walnut')
        padded((0,0,.276),(w,.88,.19),m)
        for a in (-1,1):
            padded((a*(w/2-.093),0,.457),(.185,.89,.49),m)
            if w>1.2:
                padded((a*(w/2-.49),.06,.696),(.46,.17,.44),ivory if a<0 else A,(-.25,.13*a,.23*a),.085)
        n=max(2,round((w-.37)/.96))
        pitch=(w-.37)/n
        for i in range(n):
            u=(i-(n-1)/2)*pitch
            padded((u,-.078,.429),(pitch-.014,.7,.17),m)
            padded((u,.312,.65),(pitch-.016,.23,.68),m,(-.15,0,0))


def chair(x,y,ang=0,fallen=False):
    with frame((x,y,.258 if fallen else 0),rot=(-pi/2 if fallen else 0,0,ang)):
        for a in (-1,1):
            for b in (-1,1):
                rod((a*.21,b*.21,0),(a*.157,b*.157,.447),.019,ink,n=7)
                cyl(a*.21,b*.21,0,.022,.029,'black',7)
            rod((a*.18,.18,.43),(a*.18,.222,.84),.017,ink,n=7)
            rod((a*.19,-.19,.193),(a*.19,.19,.193),.012,ink,6)
        padded((0,0,.458),(.477,.461,.053),'oak',radius=.049)
        # Curved plywood back follows the seat.
        v=[]
        for i in range(9):
            u=i/4-1
            for h,t in ((.657,0),(.884,0),(.884,.029),(.657,.029)):
                v.append((.244*u,.19+.103*(h-.657)-.048*u*u+t,h-.023*u*u))
        poly(v,[(i+j,i+4+j,i+4+(j+1)%4,i+(j+1)%4) for i in range(0,32,4)
                for j in range(4)]+[(0,1,2,3),(35,34,33,32)],T)
        for s in (-1,1):
            rod((.177*s,.155,.777),(.177*s,.227,.777),.009,'steel',6)


def desk(x,y,w,d,h=.767,m='oak'):
    cube(x,y,h-.035,w,d,.07,m)
    cube(x,y,h-.083,w-.053,d-.061,.026,'walnut')
    cube(x,y+d*.34,h-.167,w-.206,.033,.213,m)
    for a in (-1,1):
        xx=x+a*(w/2-.12)
        for b in (-1,1): cube(xx,y+b*(d/2-.107),h*.47,.067,.066,h*.94,ink)
        cube(xx,y,.059,.062,d-.17,.065,ink)

def screen(x,y,z,az=0,fallen=False):
    with frame((x,y,z),rot=(0,0,az)):
        cube(0,0,.018,.3,.17,.036,'steel')
        if not fallen: cube(0,0,.163,.058,.062,.292,'steel')
        with frame((0,.111 if fallen else 0,.029 if fallen else .35),rot=(-pi/2 if fallen else 0,0,0)):
            cube(0,0,0,.613,.057,.377,ink)
            cube(0,-.031,0,.58,.012,.337,'#162a3b')
            cube(-.135,-.039,0,.235,.007,.249,'#5c9297')
            for j in range(5):
                cube(.117,-.039,.096-.042*j,.209-.016*j,.006,.01,'#b7cfd0')
        cube(0,-.3,.014,.41,.151,.028,ink)
        for j in range(5):
            cube(0,-.352+.026*j,.031,.364 if j else .23,.019,.008,'#566167')
        ball((.284,-.292,.024),(.036,.056,.023),ink,8,4)

def coffee(x,y,fallen=False):
    if fallen:
        with frame((x,y,.601),rot=(pi/2,0,.49)):
            cyl(0,0,0,.214,.373,'walnut',18)
            cyl(0,0,.373,.585,.065,'oak',24)
        cube(x-.439,y+.235,.042,.23,.3,.034,A,.78)
        with frame((x+.41,y+.34,.061),rot=(pi/2,0,1.22)):cup(0,0,0)
        return
    cyl(x,y,0,.214,.373,'walnut',18)
    cyl(x,y,.373,.585,.065,'oak',24)
    cube(x-.139,y,.455,.23,.3,.034,A,.28)
    cup(x+.187,y,.438)

def fracture(x,y,z,span):
    for k in range(16):
        dx=Q.uniform(-.19,.17)+.052
        h=span/16
        rod((x,y,z),(x+dx,y,z+h),.021 if k<9 else .012,'#383633',n=4)
        if k in (3,6,11):
            rod((x,y,z),(x+dx-.262,y,z+.26),.012,'#463f36',n=4)
        x+=dx
        z+=h

def divider(x,y,w,door,m):
    # Clear opening 1.24 m, cased jambs, full height walls.
    for a,b in [(x-w/2,door-.62),(door+.62,x+w/2)]:
        cube((a+b)/2,y,1.67,b-a,.148,3.34,m)
        cube((a+b)/2,y,.075,b-a,.173,.15,'walnut')
        cube((a+b)/2,y,.156,b-a,.181,.014,'oak')
        if b-a>1.24:
            for dx,h in ((.29,1.19),(.86,.312)):
                xx=b-dx if b<door else a+dx
                cube(xx,y-.085,h,.083,.025,.134,'white')
                for q in (-1,1):cube(xx,y-.1,h+q*.026,.028,.011,.025,'steel')
    cube(door,y,2.864,1.24,.148,.952,m)
    cube(door,y,2.386,1.367,.19,.085,'walnut')
    for a in (-1,1): cube(door+.62*a,y,1.18,.07,.19,2.36,'walnut')
    if D and x<0: fracture(x-1,y-.083,.11,2.93)

def strip_light(x, y, ceiling, length, width, depth, lamp, tilt=0):
    """Surface light hinged below its fixed mounting rail, in room coordinates."""
    # In both states the rail backs onto the underside of the same slab.
    # The lens, bezel and housing rotate as one part. Only a shallow socket
    # is exposed on failure, as a surface fitting does not cut the structure.
    with frame((x,y,ceiling)):
        cube(0,0,-.012,length*.97,width*.86,.026,'steel')
        cube(0,0,-.027,length*.86,width*.59,.008,ink)
        a=length*.5
        for sign in (-1,1):
            cyl(sign*.72*a,0,-.043,.035,.016,ink)
            for side in (-1,1):
                cyl(sign*.92*a,side*width*.33,-.033,.012,.01,'steel',8)
        with frame((-a,0,-.045),rot=(0,tilt,0)):
            cube(a,0,-depth/2,length,width,depth,ink if tilt else 'steel')
            cube(a,0,-depth-.008,length-.086,width-.066,.02,lamp)
        if tilt:
            # The suspension cable ends on the rotated top face, never in air.
            for side in (-1,1):
                u=.86*length
                rod((u-a,side*width*.26,-.027),
                    (u*cos(tilt)-a,side*width*.26,-.045-u*sin(tilt)),.008,'steel',6)
            rod((-.72*a,0,-.039),(.28*a*cos(tilt)-a,0,-.045-.28*a*sin(tilt)),.014,ink,7)


def pendant(x, y, ceiling, base, material, lamp, tilt=0, small=False):
    """One canopy and one shade, swinging about the original junction box."""
    cyl(x,y,ceiling-.075,.095,.076,ink)
    cyl(x,y,ceiling-.088,.051,.016,'steel')
    with frame((x,y,ceiling-.086),rot=(0,tilt,0)):
        z=base-ceiling+.086
        h=.18 if small else .246
        cyl(0,0,z+h-.02,.014,-z-h+.029,ink,6)
        cyl(0,0,z,.236 if small else .253,h,material,18,.068)
        cyl(0,0,z-.012,.222 if small else .238,.02,lamp,18)


def fixtures(shock=None):
    warm=I in (0,3,4,7)
    for j,x in enumerate((-6.43,-.45,5.42)):
        for k,y in enumerate((-3.56,3.48)):
            # Rear left fitting and front west fitting fail first.
            fault=D and (j==0 or (j==1 and k==0 and L==0))
            if shock:fault=shock.random()<(.67 if not k else .31)
            m=ivory if fault else ('warm' if warm else 'cool')
            partial=fault and warm and not k and not L and I in (0,3,7) and j==0
            if warm and not k:
                for a in (-1,0,1):
                    xx=x+a*1.69
                    z=2.413+.113*(a!=0)
                    tilt=0.
                    if fault:
                        tilt=shock.uniform(-.58,.58) if shock else .33*(a or 1)
                    pendant(xx,y,3.343,z,'brass' if I==3 else ink,
                            'warm' if partial and a==-1 else m,tilt)
                bottom=2.389
            else:
                bottom=3.13
                tilt=(shock.uniform(.14,.54) if shock else .427) if fault else 0.
                strip_light(x,y,3.343,2.35,.33,.137,m,tilt)
            if partial:
                # A single pendant remains on above the aisle.
                light((x-1.69,y,2.42),83,1.03,(1,.772,.56))
            if not fault:
                light((x,y,bottom-.044),310 if not k else 233,2.95 if not k else 1.64,
                      (1,.736,.477) if warm else (1,.921,.817))
    for x in (-3.6,3.6):
        cube(x,-1.23,3.309,.733,.494,.05,'steel')
        for j in range(7): cube(x,-1.046-j*.058,3.277,.614,.029,.014,ink)

def washroom():
    # Separate service core, accessed from corridor. Fixtures face the aisle.
    divider(2.584,3.734,2.644,2.584,ivory)
    for x in (1.334,3.832):
        cube(x,5.198,1.67,.14,2.911,3.34,ivory)
    cube(2.58,6.611,1.67,2.54,.14,3.34,ivory)
    cube(2.59,3.734,1.175,1.163,.076,2.35,'oak')
    cube(2.59,3.663,1.582,.65,.084,.516,T)
    for yy in (3.66,3.81): cube(2.99,yy,1.054,.13,.085,.04,'brass')
    cube(3.587,5.94,.532,.233,.616,.975,ivory)
    ball((3.209,5.94,.283),(.447,.287,.252),paper,n=10,rings=5)
    ball((3.179,5.94,.469),(.375,.24,.066),paper,n=10,rings=4)
    cube(1.696,4.875,.438,.513,.977,.876,T)
    cube(1.696,4.875,.897,.555,1.03,.062,paper)
    ball((1.72,4.875,.933),(.201,.326,.083),ivory,n=10,rings=4)
    cyl(1.503,4.875,.929,.019,.209,'steel',6)
    rod((1.503,4.875,1.138),(1.715,4.875,1.138),.021,'steel',n=6)
    cube(1.422,4.875,1.667,.044,.922,.967,'steel')
    cube(2.59,5.2,3.296,.44,.44,.06,'cool')
    # Corridor-side room identifier and light.
    cube(1.24,5.64,1.66,.075,.602,.406,T)

def millwork(x,y,w,zoff=0):
    count=round(w/.644)
    cube(x,y,.442+zoff,w,.62,.839,'walnut')
    cube(x,y,.908+zoff,w+.06,.661,.09,'concrete')
    for j in range(count):
        xx=x-w/2+(j+.5)*w/count
        cube(xx,y-.324,.485+zoff,w/count-.014,.03,.784,'oak')
        cube(xx,y-.356,.773+zoff,.188,.03,.024,ink)

def kitchen():
    millwork(-6.044,6.239,5.57)
    for j in range(7):
        xx=-8.45+j*.809
        cube(xx,6.365,2.289,.799,.435,1.159,ivory)
        cube(xx,6.133,1.891,.209,.043,.029,ink)
    cube(-6.033,6.375,1.687,5.595,.367,.03,'warm')
    cube(-4.36,6.225,.958,.951,.461,.041,'steel')
    cube(-4.36,6.225,.981,.81,.349,.014,ink)
    cyl(-4.36,6.496,.975,.023,.387,'steel')
    rod((-4.36,6.496,1.362),(-4.36,6.231,1.362),.023,'steel')
    cube(-7.14,6.215,.973,1.038,.528,.05,ink)
    for j in (-1,1):
        for k in (-1,1): cyl(-7.14+j*.238,6.215+k*.127,.998,.102,.011,'steel')
    for j in range(4):
        cyl(-5.92+.162*j,6.166,.954,.062,.175+.035*j,T if j%2 else terracotta,8)
    desk(-5.839,3.339,2.639,1.165)
    for a in (-1,1):
        for b in (-1,1): chair(-5.839+.719*a,3.339+b*.842,pi if b<0 else 0,D and a==b==-1)
    foliage(-5.86,3.35,.768,.485)

def rear():
    if I in (0,4,7) or (I==3 and L>0):
        kitchen()
    elif I==2:
        for x in (-8.187,-5.943,-3.7):
            shelving(x,6.32,2.139)
        desk(-5.7,3.349,4.15,1.24)
        for a in (-1,1):
            for j in (-1,0,1):
                if D and a>0:
                    chair(-5.7+j*1.49,1.986,pi+.5*j,True)
                else:chair(-5.7+j*1.401,3.349+.924*a,pi if a<0 else 0)
    else:
        desk(-5.74,3.835,4.475,1.376,m='walnut')
        for a in (-1,1):
            for j in (-1,0,1):
                chair(-5.74+j*1.391,3.835+1.024*a,pi if a<0 else 0,D and j==a==-1)
                if (j+a)%2: cube(-5.74+j*1.391,3.835+.41*a,.778,.211,.3,.016,paper,.12*a)
        shelving(-8.084,6.292,2.225,'boxes')
        millwork(-4.635,6.22,4.137)
        foliage(-4.29,6.13,.954,.664)

def backwall():
    # Back bar with slatted timber returns.
    cube(-5.96,.699,1.67,4.679,.106,3.34,'walnut' if I==3 else T)
    for a in (-1,1):
        for j in range(7):
            cube(-5.96+a*(2.406+j*.149),.652,1.67,.087,.093,3.34,'oak')
    if I==6:
        for w,h in ((.486,.144),(.143,.49)):
            cube(-5.96,.61,2.646,w,.085,h,ivory)
    else:
        rod((-5.96,.615,2.634),(-5.96,.573,2.634),.227,'brass',32)
        rod((-5.96,.568,2.681),(-5.96,.551,2.681),.158,T,32)
    if D:
        fracture(-7.883,.563,.25,2.719)
        fracture(-4.747,.562,1.095,2.012)
    for a in (-1,1):
        x=-5.96+a*2.639
        cyl(x,.406,1.804,.061,.782,'warm')
        for h in (1.748,2.585):
            cyl(x,.406,h,.084,.072,'brass')
            rod((x,.406,h+.034),(x,.67,h+.034),.036,'brass',n=8)

def patisserie():
    # Glass display shown as brass edging around actual transparent panes.
    x,y=-6.761,-1.51
    for k in (-1,1):
        for a in (-1,1): cyl(x+k*1.505,y+a*.349,1.111,.024,.696,'brass',8)
        cube(x,y+k*.349,1.455,3.014,.011,.681,'glass')
        cube(x+k*1.505,y,1.455,.011,.703,.681,'glass')
        cube(x,y+k*.349,1.826,3.045,.051,.052,'brass')
    cube(x,y,1.806,3.014,.689,.013,'glass')
    for j in range(2):
        z=1.121+.326*j
        cube(x,y,z,3.044,.697,.041,'walnut')
        for k in range(4):
            xx=x+(k-1.5)*.742
            cube(xx,y,z+.032,.68,.585,.023,ivory)
            for a in (-1,1):
                ball((xx,y+.13*a,z+.135),(.276,.117,.097),'#ba6229' if j else '#d69145',n=10,rings=4)
                for q in (-1,0,1):
                    cube(xx+.11*q,y+.13*a,z+.228,.026,.1,.015,'#f1c589',-.463)
            cube(xx,y-.377,z+.044,.241,.02,.111,paper)

def espresso(shock=None):
    x,y=-7.56,-1.501
    cube(x,y,1.354,1.387,.652,.488,'steel')
    cube(x,y-.35,1.378,1.237,.065,.289,ink)
    for k in (-1,0,1):
        cyl(x+.354*k,y-.398,1.337,.047,.097,'brass')
        if not shock or shock.random()<.43:cup(x+k*.294,y,1.601)
    for j in range(3):
        cyl(-6.619+j*.22,-1.51,1.111,.085,.243,'walnut',10)
        cyl(-6.619+j*.22,-1.51,1.354,.092,.037,'brass',10)
    for j in range(6):
        if shock and shock.random()<.8:
            with frame((shock.uniform(-7.9,-4.6),shock.uniform(-3.21,-2.39),.054),
                       (pi/2,0,shock.uniform(-pi,pi))):cup(0,0,0)
        else:cup(-5.92+.136*j,-1.516,1.111)
    # Small bistro tables in foreground
    for xx in (-8.269,-4.879):
        yy=-4.492
        if shock:
            toppled_table(xx,yy,shock,.73)
            continue
        cyl(xx,yy,0,.254,.065,ink)
        cyl(xx,yy,.061,.052,.635,ink)
        cyl(xx,yy,.692,.552,.068,'oak',24)
        cup(xx-.176,yy,.763)
        cup(xx+.176,yy-.135,.763)
        chair(xx-.697,yy,pi/2,D)
        chair(xx+.697,yy,-pi/2)

def reception(shock=None):
    backwall()
    x,y=-5.976,-1.53
    cube(x,y,.473,5.636,.731,.946,'walnut')
    cube(x,y-.388,.55,5.592,.097,.908,'oak' if I in (0,3,5,7) else T)
    start=33 if I==6 else 5+(I*11+alternate*19)%32
    if shock:start=shock.randint(2,35)
    for j in range(53):
        if D and start<=j<start+15:continue
        cube(x-2.706+j*.104,y-.447,.552,.041,.038,.897,'oak' if I in (0,3,5,7) else T)
    cube(x,y-.45,.122,5.616,.045,.057,'brass')
    cube(x,y,1.044,5.861,.952,.133,'concrete' if I!=7 else 'walnut')
    screen(-4.171,-1.476,1.111,pi+.19,D)
    if I==0:
        espresso(shock)
    elif I==7:
        patisserie()
    else:
        screen(-7.184,-1.532,1.111,pi-.144,D)
        for j in range(3): cube(-5.86,-1.582,1.128+j*.037,.413,.311,.034,(ivory,A,ink)[j],j*.133)
        foliage(-8.424,-1.548,1.111,.623)
        chair(-7.27,-.514,0,D)
        chair(-4.36,-.514)
        if I==4:
            foliage(-7.926,-3.662,0,1.621)
            foliage(-7.155,-3.5,0,1.012)
        elif I==3:
            rug(-6.046,-4.483,6.182,3.284,T)
            for a in (-1,1):
                sofa(-6.046+2.262*a,-4.483,-a*pi/2,1.846,'#b77649')
                coffee(-6.046+1.041*a,-4.483,D and a==1)
        elif I==6:
            for j in range(4):
                chair(-8.53+j*.769,-4.448,pi,D and j==0)
    if D and (I in (0,6,7) or I==1 and alternate):
        yaw=-.48 if I==6 else Q.uniform(-.65,1.07)
        with frame((-2.46,-2.44,.003+.237*1.491*cos(pi/36)),rot=(pi/2,0,yaw)):
            foliage(0,0,0,1.491,fallen=True)
        for k in range(36):
            r=Q.uniform(.028,.095)
            ball((-2.39+Q.uniform(-.61,.62),-2.98+Q.uniform(-.8,.4),r*.36),
                 (r,r*.81,r*.46),'#503123',6,3)
    else:foliage(-2.259,-1.693,0,1.491)
    if D:
        # Torn timber counter facing and bent rails land against the front.
        with frame((x-2.706+.104*start,-2.033,.84),rot=(-.86,0,.04)):
            for j in range(15):cube(j*.104,0,-.476,.051,.052,.94,'oak')
            for z in (-.87,-.094):cube(.727,0,z,1.61,.079,.051,'walnut')

def bed(tear=None):
    x=-5.94
    if not tear or tear.side>0:rug(x,-2.574,5.232,4.384,'#a66f4a' if I==3 else T)
    cube(x,.655,1.67,5.492,.191,3.34,T)
    for j in range(2):
        if D and j==0:
            with frame((x-1.14,-3.98 if not tear else -2.84,.124),(-1.49,0,.33)):
                art(0,0,0,1.254,1.309)
        else:
            art(x-.781+1.563*j,.52,2.218,1.254,1.309)
    cube(x,.354,.684,3.186,.31,1.368,'walnut')
    for j in range(13): cube(x-1.43+j*.237,.186,.819,.222,.108,.911,'oak')
    cube(x,-1.071,.199,2.742,2.472,.398,'walnut')
    padded((x,-1.109,.493),(2.646,2.427,.268),ivory)
    padded((x,-1.387,.657),(2.692,1.947,.174),paper)
    cube(x,-1.906,.763,2.752,.652,.054,A)
    for j in range(3): cube(x,-2.146+.058*j,.791,2.752,.019,.005,ivory)
    for a in (-1,1):
        padded((x+.62*a,-.183,.848),(1.073,.457,.288),ivory,rot=(.289,.01,-.057*a))
        padded((x+.524*a,-.537,.947),(.692,.255,.424),A if a>0 else T,rot=(-.253,.07,.136*a))
        xx=x+a*2.027
        cube(xx,-.112,.348,.814,.713,.689,'oak')
        for z in (.263,.529):
            cube(xx,-.476,z,.749,.024,.239,'walnut')
            cube(xx,-.5,z,.204,.037,.037,'brass')
        if D and a==1:
            with frame((xx,-1.226,.248),rot=(pi/2,0,.47)):
                cyl(0,0,0,.169,.047,'brass')
                cyl(0,0,.047,.026,.464,'brass')
                cyl(0,0,.388,.245,.365,ivory,18,.177)
            continue
        with frame((xx,-.122,.694)):
            cyl(0,0,0,.169,.047,'brass')
            cyl(0,0,.047,.026,.464,'brass')
            cyl(0,0,.388,.245,.365,'warm' if not D else ivory,18,.177)
    if not tear or tear.side>0:sofa(-8.78,-3.53,pi/2,1.646,'#c59663')
    foliage(-8.65,-1.53,0,1.435)
    cube(x,-2.926,.222,2.341,.58,.391,'walnut')
    cube(x,-2.926,.464,2.38,.616,.155,T)
    if D:
        fracture(-7.798,.542,.412,2.645)
        with frame((x+.67,-1.89,.843),rot=(.029,.068,-.39)):
            for j in range(5):cube(.19*j,0,0,.12,1.87,.089,'oak')
            for y in (-.73,.73):cube(.38,y,.068,1.17,.062,.057,'steel')

def lounge(tear=None):
    exposed=tear and tear.side>0
    if not exposed:rug(5.773,-2.901,6.375,5.709,'#ae835b' if I!=3 else T)
    cube(6.559,.701,1.67,5.935,.123,3.34,'#e4d3b9')
    for j in range(3):
        art(5.604+(j-1)*1.347,.555,2.041,1.162,1.514)
    sofa(5.63,-.228,0,3.737,T if I!=3 else '#cf9658')
    if not exposed:sofa(8.204,-2.919,-pi/2,2.547,'#bc764e' if I!=3 else '#cf9658')
    for j in range(0 if exposed else 2):
        sofa(4.247+1.816*j,-4.662,pi+(j-.5)*.392,1.274,'#dec9a5')
    coffee(5.751,-2.431,D)
    coffee(7.053,-2.77)
    foliage(8.607,-.542,0,1.643)
    foliage(3.017,-.602,0,1.233)
    if I in (0,4,7):
        if not exposed:
            with frame((9.257,-5.493,0),rot=(0,0,-pi/2)): shelving(0,0,1.57,'boxes')
        with frame((2.967,-2.49,0),rot=(0,0,pi/2)):
            millwork(0,.014,2.067)
            cube(0,.028,1.002,.768,.344,.098,'steel')
            cube(0,.028,1.614,2.061,.115,1.14,ink)
            cube(0,-.035,1.614,1.99,.02,1.064,'#18212c')

def toppled_table(x,y,rng,chance):
    """Round pedestal table with cups and seats displaced independently."""
    fallen=rng.random()<chance
    # Contact on both the base and the rim when the pedestal tips.
    with frame((x+rng.uniform(-.13,.13),y,.254 if fallen else 0),
               (1.16 if fallen else 0,0,rng.uniform(-pi,pi))):
        cyl(0,0,0,.273,.063,ink)
        cyl(0,0,.063,.043,.634,'brass')
        cyl(0,0,.695,.576,.071,'oak',22)
    for side in (-1,1):
        if not fallen and rng.random()<.32:
            cup(side*.21+x,y,.767)
        else:
            with frame((x+rng.uniform(-.55,.55),y+rng.uniform(-.74,.74),.051),
                       (pi/2,0,rng.random()*pi)):cup(0,0,0)
        if rng.random()<.82:
            chair(x+side*.74,y+rng.uniform(-.27,.29),-side*pi/2+rng.uniform(-.72,.72),
                  rng.random()<chance+.12)

def bistro(shock=None):
    cube(6.565,.688,.679,5.915,.076,1.355,T)
    for j in range(3):
        art(4.708+j*1.741,.574,2.187,1.233,1.439)
    sofa(6.546,.055,0,5.788)
    for k in range(3):
        x=4.62+1.882*k
        for j,y in enumerate((-1.259,-4.323)):
            if shock:
                toppled_table(x,y,shock,.67 if j else .26)
                continue
            cyl(x,y,0,.273,.063,ink)
            cyl(x,y,.063,.043,.634,'brass')
            cyl(x,y,.695,.576,.071,'oak',22)
            cup(x-.236,y,.767)
            cup(x+.223,y-.218,.767)
            foliage(x+.078,y+.152,.769,.287)
            chair(x,y-.742,pi+R.uniform(-.137,.137),D and k==1)
            if j: chair(x,y+.742,R.uniform(-.137,.137))
    foliage(2.471,-1.059,0,1.501)

def nursery():
    shelving(4.727,.389,2.092,'pots')
    shelving(6.911,.389,2.092,'pots')
    for j in range(3):
        xx=4.5+1.88*j
        h=.49+.223*j
        if D and j==0:
            with frame((xx,-2.75,.588),rot=(pi/2,0,.29)):
                desk(0,0,1.767,1.156,h)
            for k in range(6):
                with frame((xx-.667+.32*k,-3.57-.37*(k%2),.128),rot=(pi/2,0,.65*k)):
                    foliage(0,0,0,.52)
            continue
        desk(xx,-2.295,1.767,1.156,h)
        for a in range(3):
            foliage(xx+(a-1)*.579,-2.055,h,.688+.2*(a%2))
            foliage(xx+(a-1)*.579,-2.571,h,.483)
        foliage(xx,-4.448,0,1.193)
        foliage(xx+.551,-4.744,0,.743)
    foliage(8.963,-.661,0,1.864)
    for xx in (3.796,5.219,6.847,8.533):
        z=1.863 if xx<4 else 2.057
        for a in (-1,1):
            rod((xx,-1.161,3.34),(xx+.123*a,-1.161,z+.083),.009,'#9b7856',n=5)
        foliage(xx,-1.161,z,.659)

def library():
    for j in range(3): shelving(4.631+1.948*j,.41,1.892)
    desk(5.97,-2.987,5.319,1.296,m='walnut')
    for j in range(3):
        xx=4.247+j*1.742
        for a in (-1,1):
            if D and a>0 and j<2:
                chair(2.7+j*1.72,-4.64+.22*j,1.07+j,True)
            else:chair(xx,-2.987+a*.864,pi if a<0 else 0,D and a==-1 and j==1)
            for k in range(2):
                cube(xx-.346,-2.987+a*.356,.793+k*.049,.295,.216,.048,R.choice(bindings),k*.168)
        if D and j==0:
            with frame((xx,-3.31,.91),rot=(0,pi/2,.47)):
                cyl(0,0,0,.146,.042,'brass')
                cyl(0,0,.042,.017,.333,'brass')
                rod((-.197,0,.4),(.197,0,.4),.112,'#205548',n=12)
            continue
        cyl(xx,-2.987,.767,.146,.042,'brass')
        cyl(xx,-2.987,.809,.017,.333,'brass')
        rod((xx-.197,-2.987,1.167),(xx+.197,-2.987,1.167),.112,'#205548',n=12)
        cube(xx,-2.987,1.074,.359,.156,.04,'warm')
    foliage(8.901,-5.039,0,1.149)

def studio():
    cube(6.422,.652,1.67,5.699,.147,3.34,T)
    for j in range(3):
        x=4.828+1.552*j
        if D and j==0:
            with frame((x,-.159,.702),rot=(-.67,.13,-.12)):
                cube(0,0,0,1.296,.045,1.696,paper)
                for b in (-1,1):cube(.38*b,-.031,0,.113,.022,.854,T)
            fracture(4.517,.535,.23,2.853)
            continue
        cube(x,.542,1.992,1.296,.045,1.696,paper)
        for k in range(5):
            for b in (-1,1):
                xx=x-.44+.216*k
                cube(xx,.51,1.846+.13*b,.022,.022,.875,ink)
                if k<4: cube(xx+.105,.501,1.843+b*.431,.21,.03,.013,ink)
            cube(x-.44+.216*k,.511,2.612,.171,.026,.093,A if k%2 else T)
    desk(5.951,-2.638,5.616,2.55,m='walnut')
    cube(5.951,-2.638,.809,4.723,2.139,.073,'#d7d1b9')
    # Original miniature block study with street and cut-through.
    for j in range(8):
        xx=4.03+j*.535
        for k in range(2):
            yy=-3.174+k*1.094
            h=.319+R.random()*.713
            if D and (k==0 and j in (0,1,3,5,6) or k==1 and j==2):
                # Dislodged models fall across the plinth and over its edge.
                drop=k==0 and j in (0,1,5)
                with frame((xx,-4.41-.51*(j%2) if drop else yy,.219 if drop else 1.062),
                           rot=(0,pi/2,Q.uniform(-.83,.34))):
                    cube(0,0,0,.397,.698,h,ivory if (k+j)%3 else terracotta)
                    for q in range(1,int(h/.14)):cube(0,0,q*.14-h/2,.421,.719,.019,'oak')
                continue
            cube(xx,yy,.851+h/2,.397,.698,h,ivory if (k+j)%3 else terracotta)
            for q in range(1,int(h/.14)):
                cube(xx,yy,.847+q*.14,.421,.719,.019,'oak')
            cube(xx+.09,yy-.118,.897+h,.167,.277,.106,ivory)
            cyl(xx,-2.649,.848,.009,.108,ink,5)
            ball((xx,-2.649,.993),(.056,.056,.109),'#64834a',n=6,rings=3)
    for j in range(5):
        rod((4.49,-4.172+j*.093,.056),(5.365,-4.172+j*.093,.056),.051,paper,n=10)
    foliage(8.901,-.621,0,1.397)

def office(x,back=False):
    if back:
        cube(x,.606,1.79,4.49,.087,1.979,'steel')
        cube(x,.552,1.79,4.401,.033,1.883,paper)
        for j in range(6):
            cube(x-1.715+j*.681,.524,2.472,.506,.023,.059,T)
            for q in range(R.randint(3,6)):
                cube(x-1.715+j*.681,.527,2.243-.153*q,.361,.017,.103,A if (q+j)%3 else '#a0b8b5')
        if D and x<0: fracture(x-1.623,.499,.969,1.625)
    else:
        cube(x,.642,1.67,4.626,.136,3.34,T)
        art(x,.511,1.997,2.862,1.499)
        millwork(x,.152,4.828)
    for row,y in enumerate((-1.878,-4.447)):
        desk(x,y,5.281,1.231,m=ivory if I==1 else 'oak')
        for j in range(3):
            xx=x+(j-1)*1.716
            screen(xx,y+.252,.767,(j-1)*-.128,D and ((x<0 and j!=1) or (x>0 and j==1 and row==0)))
            chair(xx,y-.884,pi+R.uniform(-.236,.236),D and ((x<0 and (j==0 or row==1 and j==2)) or (x>0 and j==1 and row==0)))
            if j==1: foliage(xx+.571,y+.195,.769,.316)
            else: cup(xx-.526,y-.16,.77)
            if j:
                cube(xx-.859,y+.195,1.011,.032,.754,.491,T)
    foliage(x-3.047,-.803,0,1.192)
    foliage(x+3.013,-.719,0,1.369)

def clinic(x):
    millwork(x,.23,4.759)
    for j in range(6):
        xx=x-1.961+j*.783
        if D and j in (0,1):
            with frame((xx,-1.08-j*.92,.232),rot=(pi/2,0,.31-.47*j)):
                cube(0,0,0,.777,.417,.952,ivory)
                cube(0,.216,.24,.169,.043,.026,'steel')
            continue
        cube(xx,.383,2.389,.777,.417,.952,ivory)
        cube(xx,.161,2.085,.169,.043,.026,'steel')
        cyl(xx,.133,.96,.069,.201,T if j%2 else paper)
    cube(x,.617,1.428,4.867,.056,.732,T)
    cube(x,-2.806,.368,.79,1.326,.729,'steel')
    cube(x,-2.948,.782,.964,1.91,.177,'#75a4a5')
    box((x,-1.631,1.061),(.963,1.006,.171),'#75a4a5',rot=(.468,0,0))
    box((x,-1.402,1.259),(.715,.362,.117),ivory,rot=(.468,0,0))
    cube(x,-3.086,.886,.802,1.252,.055,paper)
    desk(x+1.828,-1.914,1.283,.817)
    screen(x+1.828,-1.899,.767,0,D)
    chair(x+1.828,-2.664,pi,D)
    cyl(x-1.203,-1.911,0,.201,.093,'steel')
    cyl(x-1.203,-1.911,.093,.021,2.053,'steel')
    rod((x-1.203,-1.911,2.146),(x-.249,-1.911,2.19),.034,'steel')
    cyl(x-.249,-1.911,2.115,.256,.099,ivory,16,.207)
    cyl(x-.249,-1.911,2.096,.209,.019,'cool',16)
    sofa(x-2.482,-3.427,pi/2,1.412)

def earthquake(tear=None):
    # Loose debris stays within the remaining floor. Only fixtures()
    # moves mounted components, using the original fitting positions.
    offset=0 if I in (2,5,6) and not alternate else ((I+2*L+alternate)%4)*.931
    for _ in range(31):
        xx=Q.uniform(3.111,6.889)+.69*offset
        yy=Q.uniform(-5.155,-1.173)
        r=Q.uniform(.047,.238)
        if tear and yy-r<tear.limit(xx-r,xx+r):continue
        cube(xx,yy,.036,r*1.7,r,.046,Q.choice((ivory,'#a49d92','steel',ivory)),Q.random()*pi)
    if I==2 and (not L or not alternate):
        for j in range(19):
            cube(Q.uniform(3.14,7.86),Q.uniform(-5.89,-4.21),.032,.202,.26,.055,Q.choice(bindings),Q.random()*pi)
    if I==5 and L%2==0:
        fracture(4.01,.573,.21,2.951)
    # Chips and loose contents.
    for _ in range(92):
        x=R.uniform(-8.96,-1.366)
        y=R.uniform(-6.429,-2.199)
        r=R.uniform(.021,.147)*((abs(x*y)/48)**.55)
        if tear and y-r<tear.limit(x-r,x+r):continue
        ball((x,y,r*.26),(r,r*.653,r*.37),R.choice(('concrete',ivory,'#997f6c',ink)),
             n=5,rings=3,rot=(0,.136,R.random()*pi))
    for _ in range(16):
        x=R.uniform(-8.272,-2.716)
        y=R.uniform(-6.074,-2.936)
        if tear and y-.18<tear.limit(x-.18,x+.18):continue
        cube(x,y,.038,.293,.19,.052,R.choice(bindings),R.random()*pi)
    for _ in range(7):
        x=R.uniform(-8.517,-3.89)
        y=R.uniform(-5.896,-3.213)
        if tear and y-.83<tear.limit(x-.83,x+.83):continue
        box((x,y,.116),(R.uniform(.719,1.622),.142,.081),R.choice(('oak','concrete','steel')),
            rot=(.21,.083,R.random()*pi))

def east_room():
    # Furnish the original stair bay for the deep-plan configuration.
    if I in (0,4,7) and L>0:
        with frame((9.084,3.889,0),rot=(0,0,-pi/2)):
            for a in (-1,1):
                cube(a*.439,.142,.498,.852,.776,.996,ivory)
                rod((a*.439,-.256,.447),(a*.439,-.324,.447),.31,ink,n=14)
                rod((a*.439,-.328,.447),(a*.439,-.352,.447),.229,'steel',n=14)
                cube(a*.439-.221,-.262,.863,.26,.053,.077,ink)
            cube(0,.134,1.058,1.841,.805,.124,'oak')
            for a in range(4):
                cyl(-.576+a*.194,.215,1.12,.075,.202,ivory if a%2 else A)
        desk(6.754,4.049,1.382,.844)
        chair(6.749,3.249,pi)
        screen(6.754,4.154,.767)
        foliage(8.87,5.913,0,1.221)
    elif I in (1,5,6) or alternate:
        with frame((9.109,3.877,0),rot=(0,0,-pi/2)):
            millwork(0,.071,4.787)
            for j in range(4):
                cube(-1.536+j*1.026,.14,2.085,.998,.446,.788,T)
                cube(-1.536+j*1.026,-.105,1.823,.218,.042,.022,'brass')
            cube(-1.53,.06,1.206,.664,.524,.49,'steel')
            cube(-1.53,-.216,1.206,.524,.049,.393,ink)
            for j in range(5): cup(.427+j*.233,.033,.954)
        desk(6.835,3.837,1.352,2.561)
        for a in (-1,1): chair(6.836,3.837+a*1.534,pi if a<0 else 0)
        foliage(6.856,3.864,.767,.655)
    else:
        with frame((9.124,3.835,0),rot=(0,0,-pi/2)):
            sofa(0,0,0,3.444)
        rug(7.735,3.852,3.175,4.622,'#ad7656')
        coffee(7.402,3.843)
        for a in (-1,1): sofa(6.666,3.843+a*1.458,pi if a<0 else 0,1.071,'#dec699')
        foliage(9.037,5.996,0,1.062)

def side_bays(halfwidth,tear=None):
    """Furnish remaining frontage without scaling furniture on wider lots."""
    gap=halfwidth-10
    if gap<.01: return
    for sign in (-1,1):
        x=sign*(9.7145+gap*.5)
        cube(x,.899,1.67,gap,.148,3.34,ivory)
        cube(x,.899,.075,gap,.173,.15,'walnut')
        if tear and tear.side==sign:continue
        with frame((sign*(halfwidth-.371),-3.042,0),rot=(0,0,-pi/2*sign)):
            # Long windowsill interrupted by low radiators.
            cube(0,0,.718,6.526,.231,.083,'oak')
            for side in (-1,1):
                if gap<1.9:
                    xx=side*1.934
                    cube(xx,.018,.359,1.554,.14,.486,'steel')
                    for j in range(11):
                        cube(xx-.653+j*.129,-.069,.361,.079,.095,.521,ivory)
                    foliage(xx,-.046,.761,.501)
            if gap<1.9: continue
            if I in (0,1,2,5,7) and (L==0 or I in (1,2,5)):
                desk(0,-.443,4.496,.651,.769,'walnut')
                for j in (-1,0,1):
                    xx=1.45*j
                    chair(xx,-1.298,pi,D and j==-1 and sign<0)
                    if I in (1,5):
                        screen(xx,-.247,.769,0,D and j==1 and sign<0)
                    elif I==2:
                        cube(xx,-.423,.795,.262,.347,.047,T,.169*j)
                    else: cup(xx,-.423,.769)
            else:
                sofa(0,-.756,0,3.476,'#ae744e' if sign<0 else T)
                if gap>=3: coffee(0,-2.049)
            for a in (-1,1): foliage(2.879*a,-.573,0,1.056)
        with frame((sign*(halfwidth-.575),3.865,0),rot=(0,0,-pi/2*sign)):
            if gap>=2:
                millwork(0,0,3.318)
                foliage(-1.036,0,.958,.667)
                for j in range(3):
                    cube(.629,.029,.998+.082*j,.268,.328,.081,bindings[2+j],j*.137)
            else:
                cube(0,0,.311,3.489,.537,.618,'oak')
                for j in (-1,0,1):
                    cube(j*1.117,-.281,.321,1.095,.025,.574,T)
                    cube(j*1.117,-.299,.455,.206,.055,.029,'brass')

def interior(i,level,damaged,label=None,halfwidth=10,tear=None):
    global I,L,D,T,A,R,Q,alternate
    I,L,D=i,level,damaged
    T,A=colors[I],accents[I]
    alternate=bool(label)
    if alternate:
        T=('#743929','#40405f','#2b4e46','#64464c','#285356','#303e57','#305278','#3c5651')[I]
        A=('#499484','#c2a04e','#b65837','#be8656','#ce8f4f','#c6763d','#b58234','#c6954f')[I]
    R=Random(89429+I*164+L+alternate*795)
    Q=Random(221+I*174+L+alternate*21)
    label='L%02d '%(L+1)
    with group(label+'Partitions and services'):
        divider(-5.488,.899,8.453,-2.244,ivory)
        divider(5.488,.899,8.453,2.244,ivory)
        cube(-1.343,3.798,1.67,.154,5.845,3.34,ivory)
        cube(-1.343,3.798,.069,.199,5.845,.138,'walnut')
        washroom()
        fixtures()
    with group(label+'Rear room'):
        rear()
        east_room()
    with group(label+'West room'):
        if L==0: reception()
        elif I in (0,3,4,7): bed()
        elif I in (1,5): office(-5.92,True)
        elif I==2:
            for j in range(3): shelving(-8.051+j*1.98,.404,1.927)
            for j in range(2): shelving(-7.979+j*1.98,-2.427,1.927)
            sofa(-3.536,-1.65,-pi/2,2.334)
            coffee(-4.778,-1.745)
        elif I==6: clinic(-5.879)
    with group(label+'East room'):
        if alternate and (I in (0,7,4) and L==0):
            if I==4: nursery()
            else: lounge()
        elif alternate and I in (1,5) and L%2==1: studio()
        elif alternate and I==3 and L==0: bistro()
        elif alternate and I==2 and L>0: lounge()
        elif alternate and I in (0,4,7) and L==2: office(5.989,True)
        elif I in (0,7) and L==0: bistro()
        elif I==4 and L==0: nursery()
        elif I==5 and L%2==0: studio()
        elif I in (1,5) and L: office(6.059)
        elif I==2: library()
        elif I==6 and L: clinic(6.059)
        else: lounge()
    if halfwidth>10:
        with group(label+'Side bays'):
            side_bays(halfwidth,tear)
    if D:
        with group(label+'Displaced contents'):
            earthquake(tear)

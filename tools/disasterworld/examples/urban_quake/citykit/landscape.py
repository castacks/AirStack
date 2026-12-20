"""Public landscapes. Paths, planting and fixtures in metres. All signs are unbranded."""
from math import cos,sin,asin,pi,tau,hypot,atan2,sqrt
import bpy,geo,streets,public_realm
from botany import finishes,vegetation,clump
from mathutils import Matrix
from geo import box as b, group,frame,rod,ball,poly,material

STONE='#c7beaa'
PALE='#e8dcca'
GRAVEL='#d4bd96'
LIME='#d8d6c6'
RUST='#b57245'
WOOD='#986336'
IRON='#2f4546'
WHITE='#f4f3df'
templates={}

def init():
    finishes()
    public_realm.init()
    material('tyre','#1C1D21',.81,noise=.46,scale=21)
    material('go','#47F88D',emit=3.6)
    material('stop','#FF3220',emit=3.9)
    for c in [GRAVEL,PALE,STONE,LIME,RUST,WOOD]:material(c,c,.77,noise=.53,scale=7)
    material('jet','#b2e0df',.16,.22,.74,9)
    material('wet stone','#4a5652',.36,noise=.71,scale=12)

def template(key,draw,*args):
    """Cache street trees and furniture independently of the containing park."""
    if key not in templates:
        old=geo.parent,geo.cache,geo.M,geo.local_root
        part=bpy.data.collections.new('Shared '+str(key))
        geo.parent,geo.cache,geo.M,geo.local_root=part,{},Matrix.Identity(4),Matrix.Identity(4)
        with group('Detail'):draw(*args)
        geo.flush()
        geo.parent,geo.cache,geo.M,geo.local_root=old
        templates[key]=part
    return templates[key]

def place(part,x,y,z=0,angle=0,scale=1):
    ob=geo.put(part.name,None,geo.M@geo.transform((x,y,z),(0,0,angle))@Matrix.Scale(scale,4))
    ob.instance_type='COLLECTION'
    ob.instance_collection=part
    ob.empty_display_size=.08
    return ob

def fixture(func,x,y,angle=0,z=.057,*args):
    place(template((func.__name__,args),func,*args),x,y,z,angle)

def tree(x,y,j,scale=1,z=.048,down=False,wall=None):
    part=template(('tree',j%10),vegetation,j%10)
    angle=(j*.941)%tau
    if wall is not None:
        # Project the rotated crown toward the wall. Preserve the tree grate,
        # species and proportions, including on versions of the block with damage.
        import numpy as np
        dx,dy=wall
        distance=hypot(dx,dy)
        a=atan2(dy,dx)-angle
        for child in part.objects:
            if child.type!='MESH' or not child.data.vertices:continue
            points=np.empty((len(child.data.vertices),3),dtype=np.float32)
            child.data.vertices.foreach_get('co',points.ravel())
            reach=float(np.max(points[:,0]*cos(a)+points[:,1]*sin(a)))
            if reach>0:scale=min(scale,(distance-.18)/reach)
    o=place(part,x,y,z,angle,scale)
    if down:o.matrix_world=o.matrix_world@Matrix.Rotation(1.237,4,'X')

def bed(x,y,w,d,index=1,z=.067):
    b((x,y,z+.114),(w,d,.228),'bark mulch')
    for s in (-1,1):
        b((x,y+s*d/2,z+.147),(w+.184,.177,.298),STONE)
        b((x+s*w/2,y,z+.147),(.175,d,.298),STONE)
    n,m=max(1,int(w/1.32)),max(1,int(d/1.33))
    for i in range(n):
        for j in range(m):
            place(template(('flowers',index%5),clump,index%5),x-w/2+(i+.5)*w/n,
                  y-d/2+(j+.5)*d/m,z+.215,angle=i*.74+j*1.28,scale=min(1,w*.582,d*.633))

def ribbon(points,width,color,z=.064,closed=False):
    verts=[]
    n=len(points)
    for i,(x,y) in enumerate(points):
        a=points[(i-1)%n] if closed or i else points[i]
        c=points[(i+1)%n] if closed or i<n-1 else points[i]
        dx,dy=c[0]-a[0],c[1]-a[1]
        k=.5*width/max(.001,hypot(dx,dy))
        verts.extend([(x-dy*k,y+dx*k,z),(x+dy*k,y-dx*k,z)])
    poly(verts,[(2*j,2*j+1,(2*j+3)%(2*n),(2*j+2)%(2*n)) for j in range(n if closed else n-1)],color)

def walk(points,width=2.65,closed=False,z=.061):
    ribbon(points,width+.407,STONE,z,closed)
    ribbon(points,width,GRAVEL,z+.006,closed)

def ellipse(x,y,a,d,n=72,wobble=0):
    return [(x+a*cos(t)*(1+wobble*sin(4*t)),y+d*sin(t)*(1+.82*wobble*cos(3*t))) for t in [tau*j/n for j in range(n)]]

def fountain(x,y,r,damaged):
    with frame((x,y,.064)):
        for radius,z,h,m in [(r,0,.292,STONE),(r-.31,.29,.057,'water'),(.864,.342,1.262,'wet stone'),(1.35,1.596,.17,STONE)]:
            rod((0,0,z),(0,0,z+h),radius,m,48)
        if not damaged:
            for i in range(15):
                a=tau*i/15
                last=None
                for j in range(13):
                    t=j/12
                    u=1.109+t*(r-2.031)
                    p=(u*cos(a),u*sin(a),1.752+2.661*t-4.103*t*t)
                    if last:rod(last,p,.04,'jet',5)
                    last=p
            rod((0,0,1.721),(0,0,2.782),.21,'jet',9,.056)
        else:
            for j in range(9):b((r*.54*cos(j),r*.553*sin(j),.416),(.624,.398,.223),STONE,(.117,.2,.79*j))

def pavilion(w,d,damage=False):
    # Intermediate bearings keep clear spans under five metres.
    left=-w/2+.41
    for s in (-1,1):
        y=s*(d/2-.41)
        for j in range(4):
            x=left*(1-2*j/3)
            b((x,y,1.56),(.202,.202,3.12),'cedar')
            b((x,y,.165),(.229,.229,.33),IRON)
            b((x,y,.021),(.39,.39,.042),IRON)
            for t in (-1,1):
                for u in (-1,1):
                    rod((x+.147*t,y+.146*u,.04),(x+.147*t,y+.146*u,.067),.019,'steel',6)
                for z in (.23,2.38,3.14):
                    rod((x,y+.094*t,z),(x,y+.146*t,z),.024,'steel',8)
                if 0<=j+t<=3:
                    b((x+.41*t,y,2.702),(.155,.153,1.192),'cedar',(0,t*.78,0))
            b((x,y-.43*s,2.721),(.154,.156,1.23),'cedar',(s*.78,0,0))
            if s==1:b((x,0,3.16),(.181,d,.256),'deck')
        b((0,y,3.144),(w+.12,.243,.294),'slats')
    for j in range(int(w/.335)):
        x=-w/2+.118+j*.335
        if damage and j in (1,2,6,8):
            if j==6:
                # One rafter has slipped inside its bearing and is resting on the slab.
                length=d+.702
                tilt=asin(3.10/length)
                b((x,-d*.5+.39+.5*length*cos(tilt),1.643),(.132,length,.186),'deck',(-tilt,0,0))
            elif j==2:
                b((x-1.08,.1,.093),(.132,d+.702,.186),'deck',(0,0,.088))
            continue
        b((x,.026,3.38),(.132,d+.702,.186),'deck')
        for s in (-1,1):
            b((x,s*(d/2-.41),3.296),(.151,.126,.114),IRON)

def table(x,y,shade=False):
    with frame((x,y,.066)):
        rod((0,0,0),(0,0,.74),.057,IRON,12)
        rod((0,0,0),(0,0,.064),.296,IRON,16,.211)
        for t in (-1,1):b((.24*t,0,.723),(.043,.944,.06),IRON)
        for j in range(-6,7):
            b((0,.092*j,.769),(2*sqrt(.624**2-(j*.092)**2),.086,.042),'slats')
        for s in (-1,1):
            with frame((0,s*.938,0),(0,0,.082*sin(x+y+s))):
                for j in range(-2,3):
                    b((0,.083*j,.461),(.506,.075,.028),'slats')
                for j in range(3):
                    b((0,s*(.223+j*.022),.642+.087*j),(.51,.029,.073),'slats',(-s*.23,0,0))
                for dx in (-.193,.193):
                    rod((dx,-.196,.428),(dx,.196,.428),.018,IRON,8)
                    for t in (-1,1):rod((dx*1.16,t*.218,0),(dx,t*.165,.431),.019,IRON,8)
                    rod((dx,s*.165,.43),(dx,s*.288,.844),.016,IRON,8)
        if shade:
            rod((0,0,0),(0,0,2.858),.034,IRON,9)
            rod((0,0,2.246),(0,0,2.818),1.747,'#a5906d',12,.041)
            for j in range(12):
                rod((0,0,2.775),(1.736*cos(tau*j/12),1.736*sin(tau*j/12),2.218),.014,IRON,6)

def pocket(w,d,seed,damaged):
    # Stepped waterfall, grove and cafe seating in a lot-scale retreat.
    h=d/2
    b((0,0,.033),(w,d,.066),STONE)
    for j in range(-int(w/3),int(w/3)+1):
        b((1.49*j,0,.068),(.022,d,.006),'wet stone')
    for j in range(-int(d/3),int(d/3)+1):
        b((0,1.49*j,.068),(w,.022,.006),'wet stone')
    b((0,h-1.1,2.25),(w-.8,1.273,4.5),'wet stone')
    b((0,h-3.02,.171),(w-2.729,3.128,.273),IRON)
    b((0,h-3.031,.324),(w-3.288,2.756,.06),'water')
    for j in range(46):
        x=(j-22.5)*(w-4.73)/46
        if not damaged or j<14:
            b((x,h-1.928,2.291),((w-4.73)/46,.123,4.169),'jet' if j%3 else '#91babb',(.069,0,0))
            ball((x,h-2.101,.382),(.337,.32,.157),'#c8dedd',6,3)
    for s in (-1,1):
        bed(s*(w/2-1.38),-.39,1.836,d-2.727,seed+s)
        bed(s*(w/2-4.11),-h+1.233,4.834,1.866,seed)
        for j in range(3):
            tree(s*(w/2-1.45),-h+3.77+(d-7.51)*j/2,seed+j,.89,.249)
            fixture(streets.bench,s*(w/2-2.97),-h+3.554+j*3.471,-s*pi/2,.078)
        for j in range(2):
            table(s*2.66,-h+4.315+j*4.277,j==0 and seed%2)
        fixture(streets.litter,s*3.574,-h+1.037)
    fixture(streets.lamp,-3.867,h-5.17,0,.071,damaged)

def fence(a,d):
    # Clip both families of diagonal wires to each run, leaving two open gates.
    def run(length):
        n=int(length/2.85)+1
        for j in range(n+1):
            x=j*length/n
            rod((x,0,.057),(x,0,2.87),.038,IRON,9)
            rod((x,0,2.87),(x,0,2.91),.044,'steel',9,.029)
        for z in (.119,2.814):rod((0,0,z),(length,0,z),.031,IRON,8)
        for j in range(-25,int(length/.107)+1):
            a=max(0,j*.107)
            b=min(length,j*.107+2.695)
            if b-a<.005:continue
            for sign in (-1,1):
                def wire(x):return (x,.004*sign,1.4665+sign*(x-j*.107-1.3475))
                rod(wire(a),wire(b),.0036,IRON,4)
    for sign in (-1,1):
        with frame((-a,sign*d,0)):run(2*a)
        for start in (-d,1.33):
            with frame((sign*a,start,0),(0,0,pi/2)):run(d-1.33)

def court(tennis,damaged):
    a,d=(18,8.8) if tennis else (16.5,9.3)
    b((0,0,.059),(2*a,2*d,.055),'tennis apron' if tennis else 'court apron')
    x,y=(11.886,5.485) if tennis else (14,7.5)
    b((0,0,.089),(2*x,2*y,.011),'court')
    def stripe(p,q):ribbon([p,q],.089,WHITE,.102)
    for s in (-1,1):
        stripe((-x,s*y),(x,s*y))
        stripe((s*x,-y),(s*x,y))
        if tennis:
            stripe((-x,s*4.114),(x,s*4.114))
            stripe((6.4*s,-4.114),(6.4*s,4.114))
        else:
            b((s*11.1,0,.097),(5.8,4.87,.006),'court key')
            for t in (-1,1):stripe((s*8.2,t*2.44),(s*14,t*2.44))
            stripe((s*8.2,-2.44),(s*8.2,2.44))
            ribbon(ellipse(s*8.2,0,1.8,1.8),.081,WHITE,.104,True)
            ribbon([(s*(12.42-6.75*cos(pi*j/64)),6.75*sin(pi*j/64)) for j in range(-32,33)],.082,WHITE,.105)
            with frame((s*14.979,0,.094),(0,.513 if s<0 and damaged else 0,0)):
                rod((0,0,0),(0,0,3.364),.118,IRON,8)
                rod((0,0,3.29),(-1.961*s,0,3.29),.105,IRON,7)
                b((-1.997*s,0,3.433),(.106,1.847,1.152),WHITE)
                b((-2.06*s,0,3.421),(.025,.725,.58),IRON)
                b((-2.085*s,0,3.42),(.032,.611,.465),WHITE)
                for t in (-1,1):
                    rod((0,0,2.34),(-1.945*s,t*.61,3.49),.046,IRON,8)
                    rod((0,0,3.27),(-1.945*s,t*.69,3.82),.037,IRON,8)
                b((-2.135*s,0,3.046),(.134,.17,.081),'#ad462b')
                for j in range(14):
                    u,v=tau*j/14,tau*(j+1)/14
                    def pos(t):return (-2.34*s+.243*cos(t),.243*sin(t),3.05)
                    rod(pos(u),pos(v),.024,'#d14a25',6)
                    def knot(a,k):
                        r=.243-.106*sin(k*pi/10)
                        return (-2.34*s+r*cos(a),r*sin(a),3.05-.081*k)
                    for k in range(5):
                        start=u+(k%2)*pi/14
                        for t in (-1,1):rod(knot(start,k),knot(start+t*pi/14,k+1),.004,WHITE,4)
    if tennis:
        stripe((-6.4,0),(6.4,0))
        for y0 in (-6.42,6.42):rod((0,y0,0),(0,y0,1.19),.059,IRON,8)
        for j in range(12):rod((0,-6.42,.149+.083*j),(0,6.42,.149+.083*j),.024 if j==11 else .011,WHITE if j==11 else IRON,5)
        for j in range(104):rod((0,-6.4+.123*j,.15),(0,-6.4+.123*j,1.074),.009,IRON,4)
    else:
        stripe((0,-y),(0,y))
        ribbon(ellipse(0,0,1.8,1.8),.088,WHITE,.107,True)
    fence(a,d)

def swing_chain(x,bottom,top):
    # Oval links with alternating axes under a clevis at the header.
    count=max(1,round((top-bottom)/.045))
    pitch=(top-bottom)/count
    verts,faces=[],[]
    for j in range(count):
        z=bottom+(j+.5)*pitch
        for i in range(12):
            a=tau*i/12
            for k in range(5):
                t=tau*k/5
                p,q=(.013+.004*cos(t))*cos(a),.004*sin(t)
                if j%2:p,q=q,-p
                verts.append((x+p,q,z+(.5*pitch+.005+.004*cos(t))*sin(a)))
                m=j*60+i*5
                n=j*60+(i+1)%12*5
                faces.append((m+k,m+(k+1)%5,n+(k+1)%5,n+k))
    poly(verts,faces,'steel')


def swings(damaged):
    for x in (-8.472,-3.381):
        for t in (-1,1):
            y=1.195*t
            rod((x,y,.07),(x,0,2.816),.063,IRON,14)
            rod((x,y,.07),(x,y,.105),.143,'black',14)
            rod((x,y,.105),(x,y*.96,.22),.085,'black',12)
            rod((x,.14*t,2.49),(x,0,2.816),.083,'black',12)
        rod((x,-.36,1.97),(x,.36,1.97),.027,IRON,9)
        rod((x-.13,0,2.816),(x+.13,0,2.816),.103,'black',12)
    rod((-8.64,0,2.816),(-3.21,0,2.816),.074,IRON,14)
    for x in (-7.1,-4.77):
        snapped=damaged and x<-6
        for t in (-1,1):
            u=x+.326*t
            rod((u-.043,0,2.816),(u+.043,0,2.816),.088,'steel',14)
            b((u,0,2.704),(.042,.062,.119),'black')
            swing_chain(u,2.28 if snapped and t>0 else .796,2.66)
        # Dropped end stays attached to the surviving chain at its actual pivot.
        with frame((x-.326,0,.798),(0,1.42 if snapped else 0,0)):
            vs=[]
            for i in range(19):
                t=i/18
                h=-.114-.144*(1-(2*t-1)**2)
                for dz,y in ((0,-.126),(0,.126),(-.027,.126),(-.027,-.126)):
                    vs.append((.652*t,y,h+dz))
            poly(vs,[(j+k,j+(k+1)%4,j+4+(k+1)%4,j+4+k)
                     for j in range(0,72,4) for k in range(4)],'belt rubber')
            for u in (0,.652):
                for y in (-.108,.108):
                    rod((u,y,-.125),(u,0,0),.009,'steel',7)
                rod((u,-.125,-.124),(u,.125,-.124),.021,'black',8)


def play(damaged):
    b((0,0,.052),(21,15,.048),'safety rubber')
    for s in (-1,1):
        b((0,7.5*s,.038),(21.18,.11,.078),STONE)
        b((10.5*s,0,.038),(.11,15,.078),STONE)
    for j in range(-6,7):b((1.5*j,0,.0765),(.006,15,.001),'#624e41')
    for j in range(-4,5):b((0,1.5*j,.077),(21,.006,.001),'#624e41')
    swings(damaged)
    # Sawed timber deck, flush bolts, pipe balusters and a standing seam canopy.
    for s in (-1,1):
        for t in (-1,1):
            b((3+s,t,1.789),(.164,.164,3.48),'cedar')
            b((3+s,t,.194),(.186,.186,.239),IRON)
            for h in (.224,1.391,1.479,2.475,3.247):
                rod((3+s,t*1.076,h),(3+s,t*1.112,h),.022,'steel',8)
        for j in range(14):
            x=2.15+.13*j
            rod((x,s,1.59),(x,s,2.49),.016,IRON,8)
        for h in (1.61,2.48,3.27):b((3,s,h),(2.14,.105,.102),'slats')
        b((3,s*.87,1.411),(2.23,.115,.196),'slats')
        for x in (2,4):
            rod((x,s*.51,1.512),(x,s*.51,2.46),.028,IRON,9)
            for h in (1.62,1.86,2.1,2.45):
                rod((x,s*.51,h),(x,s,h),.02,IRON,8)
        with frame((3,s*.659,3.674),(-s*.406,0,0)):
            b((0,0,0),(2.598,1.455,.065),'#445952')
            for j in range(-6,7):b((j*.204,0,.048),(.022,1.458,.04),IRON)
            for t in (-1,1):b((1.268*t,0,-.058),(.063,1.469,.145),'cedar')
        rod((4,s*.404,1.56),(4.52,s*.404,.068),.032,IRON,10)
        rod((4,s*.404,1.56),(4,s*.404,2.19),.032,IRON,10)
        rod((4,s*.404,2.19),(4,s*.51,2.19),.032,IRON,10)
    rod((1.68,0,3.977),(4.32,0,3.977),.06,IRON,10)
    for j in range(16):b((3,-.99+.132*j,1.53),(2.145,.124,.066),'slats')
    for j in range(6):
        x=4.44-.084*j
        rod((x,-.404,.294+j*.24),(x,.404,.294+j*.24),.025,'steel',9)
    # Rolled edges and a smooth run-out at the bottom of the chute.
    verts,faces=[],[]
    section=[(-.492,.2),(-.447,.224),(-.414,.208),(-.379,.046),(-.319,0),
             (.319,0),(.379,.046),(.414,.208),(.447,.224),(.492,.2),
             (.43,-.046),(-.43,-.046)]
    n=len(section)
    for j in range(33):
        t=j/32
        x=2.048-3.93*t
        z=1.568-1.205*(3*t*t-2*t**3)
        for i,(y,h) in enumerate(section):
            verts.append((x,y,z+h))
            if j:
                m=j*n+i
                k=j*n+(i+1)%n
                faces.append((m-n,m,k,k-n))
        if j in (18,30):
            for y in (-.29,.29):rod((x,y,.076),(x,y,z),.039,IRON,8)
    faces.extend([tuple(range(n)),tuple(reversed(range(32*n,33*n)))])
    poly(verts,faces,'steel')
    for j in range(9):
        x,y=j*.81-1,4+.34*sin(1.24*j)
        h=.31+.229*sin(.42*j)
        rod((x,y,.066),(x,y,h),.289,'cedar',15)
        rod((x,y,h),(x,y,h+.025),.285,'slats',15)

def park(kind,w,d,seed,damaged):
    """Distinct programs for pocket, square, two-block and district scales."""
    if kind not in ('terrace','pocket'):
        from park_design import design
        return design(kind,w,d,seed,damaged)
    if kind=='pocket':return pocket(w,d,seed,damaged)
    b((0,0,.018),(w,d,.036),'turf')
    if kind=='terrace':
        walk([(-w/2,0),(w/2,0)],3.78)
        walk([(0,-d/2),(0,d/2)],3.17,z=.075)
        for s in (-1,1):
            for t in (-1,1):
                bed(s*w/4,t*7.382,w/2-6,2.194,seed+t)
                for j in range(3):tree(s*(4+j*7),7.35*t,j+seed,.896,.313)
            for j in range(4):fixture(streets.bench,s*(5.83+4.195*j),-3.071,pi)
            with frame((s*w/4,3.825,.071)):pavilion(w/2-6,3.627,damaged)
            for j in range(4):table(s*(6.398+j*4.236),3.832)
        return

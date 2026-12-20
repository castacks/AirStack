"""Three public street elevations and their roof silhouettes, in building-local metres."""
from math import pi, tau, sin, cos, hypot, atan2
from random import Random
import quake
from district import damage_rng
from geo import box, rod, poly, frame, group, light, material, ball

STONE = 'atlasAshlar'
CUT = 'atlasCut'
SHADOW = '#93816c'
BRICK = 'millBrick'
IRON = '#263036'
COPPER = 'atlasCopper'
MOSS = 'winterIron'
PEARL = '#e2e4cd'

def finishes():
    material(STONE,'#dcc9a6',rough=.81,noise=.62,scale=9,brick=2)
    material(CUT,'#ebdec6',rough=.71,noise=.59,scale=11)
    material(COPPER,'#46746a',rough=.49,metal=.41,noise=.8,scale=3)
    material(BRICK,'#9b4930',rough=.78,noise=.95,scale=7,brick=1)
    material(MOSS,'#215244',rough=.41,metal=.42)
    material(IRON,IRON,rough=.42,metal=.39)

def plate(points,y0,y1,mat):
    """Extrude a counterclockwise x-z outline."""
    n=len(points)
    faces=[tuple(range(n)),tuple(reversed(range(n,2*n)))]
    faces.extend((i,n+i,n+(i+1)%n,(i+1)%n) for i in range(n))
    poly([(x,y,z) for y in (y0,y1) for x,z in points],faces,mat)

def pane(points,mat='glass'):
    poly(points,[tuple(range(len(points)))],mat)

def slope(a,b,y,depth,thickness,mat):
    dx=b[0]-a[0]
    dz=b[1]-a[1]
    box(((b[0]+a[0])*.5,y,(b[1]+a[1])*.5),(hypot(dx,dz),depth,thickness),mat,
        rot=(0,-atan2(dz,dx),0))

def split(x,y,z,length,dx,seed):
    rng=Random(seed)
    p=(x,y,z)
    for k in range(12):
        t=(k+1)/12
        q=(x+t*dx+rng.uniform(-.057,.057),y,z+length*t)
        rod(p,q,.022*(1-.78*t),'#403630',5)
        if k in (3,8):
            rod(q,(q[0]-.17,y,q[2]+length*.14),.011,'#46352b',5,.001)
        p=q

def doors(w,h,metal):
    for j in (-1,1):
        for x in (.028,w/2):
            box((j*x,.04,h/2),(.062,.123,h),metal)
        pane([(0,.096,0),(j*w/2,.096,0),(j*w/2,.096,h),(0,.096,h)])
        rod((j*.18,-.063,.81),(j*.18,-.063,1.48),.024,'brass')
        for z in (.84,1.444):
            rod((j*.18,-.063,z),(j*.18,.107,z),.019,'brass')
    for z in (.08,h):
        box((0,.043,z),(w,.14,.135),metal)

# Civic reading room. Arched heads are openings, with individual tapered voussoirs.
def arch(door):
    low,h,r=.54,2.015,1.12
    mat='#4e4b39'
    for side in (-1,1):
        box((side*(1.85+r)*.5,.12,1.67),(1.85-r,.24,3.34),STONE)
        box((side*(r+.077),-.049,h/2),(.153,.112,h),CUT)
        box((side*(r+.11),-.079,h),(.396,.175,.111),CUT)
    if door:
        doors(2*r,h,mat)
    else:
        box((0,.12,low/2),(2*r,.24,low),STONE)
        box((0,-.091,low),(2*r+.49,.27,.119),CUT)
        pane([(-r,.081,low),(r,.081,low),(r,.081,h),(-r,.081,h)])
        for j in range(-2,3):
            box((j*r/2,.061,(h+low)/2),(.052,.073,h-low),mat)
        box((0,.041,1.46),(r*2,.09,.043),mat)
    box((0,.035,h),(2*r,.118,.072),mat)
    def at(i,R):
        t=i*pi/15
        return R*cos(t),h+R*sin(t)
    for k in range(15):
        a,b=at(k,r),at(k+1,r)
        plate([a,(a[0],3.34),(b[0],3.34),b],0,.24,STONE)
        pane([(0,.08,h),(a[0],.08,a[1]),(b[0],.08,b[1])])
        outer=r+(.273 if k==7 else .171)
        plate([at(k+.031,r),at(k+.031,outer),at(k+.97,outer),at(k+.97,r)],
              -.177 if k==7 else -.115,.004,CUT)
        if k%2:
            rod((0,.039,h),(a[0],.039,a[1]),.023,mat,6)

def shaft(x,broken=False):
    with frame((x,-1.025,0)):
        box((0,0,.183),(1.51,1.51,.366),STONE)
        box((0,0,.452),(1.392,1.392,.172),CUT)
        for z,r,h in [(.54,.695,.172),(.712,.615,.109),(.821,.664,.079),
                      (9.26,.535,.087),(9.352,.576,.06),(9.613,.682,.097)]:
            rod((0,0,z),(0,0,z+h),r,CUT,32)
        # Flute recesses swept up a slightly tapered shaft.
        ring=[]
        for j in range(20):
            for off,r in ((0,1),(.12,1),(.35,.956),(.56,.948),(.797,.965)):
                a=(j+off)*tau/20
                ring.append((cos(a)*r,sin(a)*r))
        if broken:
            # Sheared lower drum and two fluted sections lying across the portico.
            def drum(h,r):
                n=len(ring)
                verts=[(u*r,v*r,z+.063*sin(j*.47) if z else 0)
                       for z in (0,h) for j,(u,v) in enumerate(ring)]
                poly(verts,[(j,(j+1)%n,(j+1)%n+n,j+n) for j in range(n)]
                     +[tuple(reversed(range(n))),tuple(range(n,2*n))],CUT)
            with frame((0,0,.9)):drum(1.24,.58)
            with frame((-.24,-1.55,.56),(pi/2,0,.99)):drum(3.47,.56)
            with frame((4.03,-2.32,.51),(pi/2,0,1.8)):drum(3.65,.51)
            box((0,0,9.79),(1.446,1.446,.164),CUT)
            box((0,0,9.939),(1.574,1.574,.132),STONE)
            rod((0,0,9.41),(0,0,9.616),.533,CUT,32,.682)
            return
        v=[(x*r,y*r,z) for z,r in ((.9,.58),(9.26,.48)) for x,y in ring]
        n=len(ring)
        poly(v,[(j,(j+1)%n,(j+1)%n+n,j+n) for j in range(n)],CUT)
        rod((0,0,9.41),(0,0,9.616),.533,CUT,32,.682)
        box((0,0,9.791),(1.446,1.446,.164),CUT)
        box((0,0,9.939),(1.574,1.574,.132),STONE)

def library(s,l,grade):
    for j in range(-3,4):
        with frame((3.7*j,0,0)):
            if quake.failure(s,l,j+3,0,grade):
                quake.breach(3.7,s,l,j+3,0,grade,STONE,CUT,damage_rng(7163+7*l+j))
                continue
            arch(l==0 and j==0)
            if grade and (l,j) in ((0,2),(1,-3),(0,-2)):
                split(1.358,-.012,.22,1.46,.315,l+j)
    for side in (-1,1):
        box((side*12.973,.12,1.67),(.054,.24,3.34),STONE)
        box((side*12.652,-.227,1.8),(.681,.48,3.6),CUT)
    box((0,-.049,3.47),(26,.137,.26),STONE)
    box((0,-.116,3.38),(26,.24,.091),CUT)
    if not l:
        for j in range(-3,3):
            shaft(3.7*(j+.5),grade>=3 and j==-3)
        for side in (-1,1):
            x=side*1.56
            box((x,-.183,1.658),(.31,.389,.86),'black')
            box((x,-.4,1.69),(.214,.081,.57),'warm')
            for dx in (-.064,.064):
                box((x+dx,-.453,1.69),(.018,.022,.58),'black')
        light((0,-.75,3.156),63,1.68)
    if l==s.levels-1:
        box((0,-.99,2.918),(20.72,2.05,.235),CUT)
        box((0,-.986,3.486),(20.41,2.01,.902),STONE)
        for j in range(-31,32):
            box((.327*j,-1.991,4.002),(.2,.243,.166),CUT)
        box((0,-.924,4.237),(21.34,2.51,.32),CUT)

def library_roof():
    plate([(-10.43,.779),(10.43,.779),(0,3.82)],-8.966,-6.517,STONE)
    plate([(-8.894,.961),(8.894,.961),(0,3.513)],-8.997,-8.962,CUT)
    for sg in (-1,1):
        slope((0,3.81),(10.63*sg,.733),-7.978,2.639,.202,CUT)
        slope((0,3.982),(10.77*sg,.87),-7.973,2.748,.097,COPPER)
    rod((0,-9.012,2.337),(0,-9.15,2.337),.629,COPPER,28)
    # Copper lantern on a drum above the central reading room.
    with frame((0,.169,0)):
        for z0,z1,r,m in ((0,.33,4.312,CUT),(.33,1.19,4.078,STONE),(1.19,1.37,4.29,CUT)):
            rod((0,0,z0),(0,0,z1),r,m,32)
        for j in range(24):
            with frame((0,0,0),rot=(0,0,j*tau/24)):
                box((0,-4.057,.784),(.665,.072,.524),COPPER)
                for i in range(5):
                    box((0,-4.101,.598+i*.09),(.687,.065,.034),'#639383')
        for j in range(8):
            p=j*pi/16
            q=(j+1)*pi/16
            z0,z1=1.37+2.771*sin(p),1.37+2.771*sin(q)
            a,b=4.117*cos(p),4.117*cos(q)
            rod((0,0,z0),(0,0,z1),a,COPPER,48,max(.05,b))
            for k in range(12):
                c,t=cos(k*pi/6),sin(k*pi/6)
                rod((a*c,a*t,z0),(b*c,b*t,z1),.046,'#8da695',6)
        rod((0,0,4.043),(0,0,4.247),.828,COPPER,16)
        for k in range(8):
            x,y=.58*cos(k*pi/4),.58*sin(k*pi/4)
            rod((x,y,4.24),(x,y,5.02),.06,CUT,8)
        rod((0,0,5.02),(0,0,5.644),.843,COPPER,8,.041)
        ball((0,0,5.71),(.127,.127,.17),'brass')

# A converted brick mill retains its iron muntins and north-light roof.
def broken_opening(x,z,w,h,rng):
    edge=rng.choice((1,-1))
    for j in range(3):
        a=x-w/2+j*w/3
        b=z+edge*h/2
        pane([(a,.096,b),(a+w/3,.096,b),(a+.119,.096,b-edge*rng.uniform(.064,.262))],
             '#a4b9b8')
    if rng.random()>.57:
        rod((x-w/2,.034,z+h/2),(x-w*.31,-.076,z-.27*h),.014,'steel',5)

def mill(s,l,grade):
    pitch=s.width/7
    rng=Random(568+l)
    for j in range(-3,4):
        with frame((pitch*j,0,0)):
            door=j==0 and l==0
            if grade>=3 and l==s.levels-1 and j>=2:
                # Staggered bed-joint failure opening up to the skyline.
                for k in range(17):
                    retained=max(0,pitch*(1.82-j*.53)-k*.163+rng.uniform(-.074,.078))
                    if retained>.05:
                        box(((retained-pitch)*.5,.107,.1+k*.2),(retained,.276,.201),BRICK)
                        box((retained-pitch/2,-.014,.1+k*.2),(.163,.095,.144),'#8a422b')
                if j==2:
                    box((-pitch*.5+.123,-.093,1.49),(.303,.263,3.03),BRICK)
                    with frame((-.85,.018,.39),rot=(.128,.375,-.129)):
                        for k in range(3):
                            box((k*.562,0,.53),(.057,.107,1.088),IRON)
                        for h in (0,.54,1.08):
                            box((.562,0,h),(1.193,.097,.06),IRON)
                for k in range(4):
                    x=rng.uniform(-1.32,1.32)
                    rod((x,0,3.393),(x+.346,-.27,rng.uniform(2.391,3.136)),.018,IRON,5)
                continue
            for sg in (-1,1):
                box((sg*(pitch/2-.203),.121,1.67),(.406,.242,3.34),BRICK)
                box((sg*(pitch/2-.117),-.098,1.8),(.234,.216,3.6),BRICK)
                box((sg*(pitch/2-.117),-.128,.219),(.234,.28,.438),'concrete')
            for z,d,h,mat in ((3.265,.244,.67,BRICK),(2.93,.373,.18,'#713224')):
                box((0,-.018,z),(pitch-.444,d,h),mat)
            if door:
                doors(2.9,2.81,IRON)
                for sg in (-1,1):
                    box((sg*1.581,-.282,1.374),(.145,.163,2.748),'#c59835')
                    rod((sg*1.19,-.093,3.619),(sg*1.19,-1.561,2.848),.025,IRON)
                box((0,-.844,2.825),(3.36,1.831,.131),IRON)
                light((0,-1.016,2.684),55,1.32)
                continue
            box((0,.12,.248),(2.91,.24,.496),BRICK)
            box((0,-.021,.481),(3.103,.318,.119),'concrete')
            for k in range(6):
                x=(k-2.5)*.58
                box((x,.05,1.683),(.053 if k in (0,5) else .032,.122,2.338),IRON)
            for k in range(5):
                box((0,.036,.516+k*.577),(2.93,.127,.045),IRON)
            for ix in range(5):
                for iz in range(4):
                    x,z=(ix-2)*.58,.804+iz*.577
                    if (grade>=1 and (l,j,ix,iz)==(0,3,1,2)) or (
                            grade>=2 and j>=2 and l==1 and ix+iz+rng.random()*4>6):
                        broken_opening(x,z,.58,.577,rng)
                    else:
                        pane([(x+u,.097,z+v) for u,v in ((-.29,-.289),(.29,-.289),(.29,.289),(-.29,.289))])
            if grade and j==3 and l==1:
                split(1.595,-.221,.248,2.488,.172,31)
            if grade>=2 and j==2 and l==1:
                box((.713,-.249,2.18),(1.726,.064,.081),IRON,rot=(.1,.639,.161))
    if l==1:
        # Broad cream lettering on a painted masonry sign band.
        with frame((-3.649,0,0)):
            box((0,-.239,3.426),(10.841,.124,.914),'#3b4141')
            for z in (3.043,3.809):box((0,-.31,z),(10.729,.027,.042),'#d7ba93')
            for x in (-4.461,-1.487,1.487,4.461):
                rod((x,-.274,4.042),(x,-.981,4.171),.037,IRON)
                rod((x,-.981,4.171),(x,-.981,4.006),.051,IRON)
                rod((x,-.981,4.038),(x,-.981,3.927),.061,IRON,12,.204)
                rod((x,-.981,3.927),(x,-.981,3.906),.182,'warm',12)

def mill_roof(grade):
    for j in range(5):
        x0=-12.66+j*5.064
        with frame((x0,0,0)):
            if j==4 and grade>=3:
                with frame((0,-2.812,.413),rot=(.052,.046,.236)):
                    box((2.294,0,.41),(4.442,6.176,.09),'#6b6f6d',rot=(0,.189,0))
                    for k in range(4):
                        rod((0,k-.99,.693),(3.99,k-.41,.14),.048,IRON)
                continue
            for y in (-6.599,6.84):
                plate([(0,.051),(5.064,.051),(4.648,2.928)],y-.061,y+.061,BRICK)
                for p in range(4):
                    box((3.31,y-.076,1.18+.148*p),(1.109,.074,.073),IRON)
            slope((0,.204),(4.658,3.016),.13,13.658,.113,'#59676a')
            for k in range(23):
                slope((0,.234),(4.658,3.069),-6.53+k*.604,.037,.046,'steel')
            box((4.691,.137,3.022),(.191,13.766,.162),IRON)
            for k in range(13):
                y=-6.572+k*1.114
                rod((4.663,y,3.014),(5.067,y,.097),.059,IRON,6)
                if k<12:pane([(4.663,y,3),(5.063,y,.133),(5.063,y+1.114,.133),(4.663,y+1.114,3)])
    with frame((-10.779,4.283,0)):
        box((0,0,1.418),(2.143,2.143,2.836),BRICK)
        rod((0,0,2.799),(0,0,8.571),.976,BRICK,28,.688)
        for k in range(7):
            z=3.182+k*.799
            rod((0,0,z),(0,0,z+.078),1.002-k*.039,IRON,28)
        for z,h,r,m in ((8.315,.151,.801,'#693221'),(8.466,.243,.879,BRICK),
                        (8.709,.104,.933,'concrete'),(8.813,.012,.733,IRON)):
            rod((0,0,z),(0,0,z+h),r,m,28)
        for k in range(18):
            z=2.92+k*.307
            r=1.165-k*.015
            rod((-r,-.192,z),(-r,.192,z),.023,'steel',6)
        for y in (-.192,.192):
            rod((-1.165,y,2.821),(-.91,y,8.615),.024,IRON,8)

# Winter garden. A gabled nave separates two barrel-vaulted side houses.
def winter_garden(s,l,grade):
    rng=Random(977+l)
    for i in range(-4,5):
        with frame((i*2.218,0,0)):
            if grade>=3 and (i==-4 and l>0 or i==-3 and l==2):
                rod((-1.05,.05,0),(-.75,-.44,.87),.07,MOSS,7)
                with frame((1.03,.06,3.42),rot=(.46,-.22,-.1)):
                    box((-.8,0,-.03),(1.68,.15,.17),MOSS)
                    box((-1.53,0,-1.24),(.064,.13,2.48),MOSS)
                continue
            damaged=grade>=2 and i in (-4,-3) and l==1
            for sg in (-1,1):
                box((sg*1.074,.062,1.81),(.069,.16,3.58),MOSS)
            box((0,-.036,3.464),(2.219,.186,.272),MOSS)
            box((0,-.133,3.503),(2.219,.06,.061),PEARL)
            if not l and i==0:
                doors(2.108,2.78,MOSS)
                box((0,-.156,3.117),(4.776,.322,.696),MOSS)
                light((0,-.67,2.69),85,1.2)
                continue
            box((0,.117,.181),(2.148,.212,.362),MOSS)
            box((0,-.042,.373),(2.178,.229,.079),PEARL)
            for k in range(3):
                x=(k-1)*.701
                if damaged and (i==-4 or k<2):
                    broken_opening(x,1.817,.701,2.827,rng)
                elif grade and (i,k,l)==(-2,2,0):
                    broken_opening(x,1.817,.701,2.827,rng)
                else:
                    pane([(x+u,.11,z) for u,z in ((-.35,.395),(.35,.395),(.35,3.33),(-.35,3.33))])
                if k<2:
                    if damaged and k==1:
                        rod((x+.351,.033,3.296),(x-.617,-.574,1.143),.034,MOSS,7)
                    else:
                        box((x+.351,.054,1.87),(.041,.086,2.932),MOSS)
            if not damaged:
                for z in (1.039,2.68):
                    box((0,.031,z),(2.112,.101,.054),MOSS)
                for k in range(3):
                    x=(k-1)*.701
                    for sg in (-1,1):rod((x,-.017,3.321),(x+sg*.351,-.017,2.68),.021,PEARL,6)
            if l and abs(i)>=2 and not damaged:
                box((0,-.292,.158),(1.936,.464,.308),MOSS)
                for k in range(14):
                    x=rng.uniform(-.918,.918)
                    y=rng.uniform(-.439,-.216)
                    h=rng.uniform(.407,.76)
                    plant=rng.choice(['#6b8a3c','#59754a','#375629'])
                    rod((x,y,.307),(x,y,h),.012,plant,5)
                    for sg in (-1,1):
                        ball((x+sg*.053,y,h),(.059,.071,.169),plant,5,3,(.23,sg*.56,.2))
                    if k%3==0:ball((x,y,h+.137),(.075,.062,.053),'#cf6b58',5,3)
    for x in (-9.87,-3.329,3.329,9.87):
        box((x,-.197,1.8),(.237,.461,3.6),MOSS)
        box((x,-.446,1.8),(.084,.047,3.6),PEARL)
        for z in (.236,3.291):
            box((x,-.229,z),(.378,.577,.172),MOSS)
            box((x,-.23,z+.078),(.388,.592,.047),'brass')
    if l==0:
        for k in range(7):
            y=-.188-.296*k
            for sg in (-1,1):
                rod((sg*2.694,y,2.501),(0,y,3.338),.041,MOSS,8)
                if k<6:pane([(sg*2.694,y,2.501),(0,y,3.338),(0,y-.296,3.338),(sg*2.694,y-.296,2.501)])
        for sg in (-1,1):
            rod((sg*2.694,-1.96,.015),(sg*2.694,-1.96,2.535),.061,MOSS,8)
            rod((sg*2.694,-1.96,2.512),(sg*2.694,0,2.512),.067,MOSS,8)

def vault(outline,grade):
    # The end glazing spans the raised curb, and each longitudinal purlin
    # follows the shared profile used by the front and rear arches.
    for j,((x,z),(u,h)) in enumerate(zip(outline,outline[1:])):
        for y in (-6.939,6.787):
            slope((x,z),(u,h),y,.174,.155,MOSS)
            if x!=u:
                pane([(x,y,.331),(u,y,.331),(u,y,h),(x,y,z)])
                box((x,y,(z+.304)*.5),(.063,.089,z-.304),MOSS)
        for k in range(11):
            y=-6.876+k*1.359
            broken=grade>=2 and -10<x<(-4.7 if grade>=3 else -6.8) and k in (0,1,2)
            if k<10 and not broken:
                pane([(x,y,z),(u,y,h),(u,y+1.359,h),(x,y+1.359,z)])
            if not broken or k==0:
                slope((x,z),(u,h),y,.087,.084,PEARL)
            elif k==1:
                rod((x,y,z),(u,y+.287,h-.794),.043,MOSS,7)
        box((x,.005,z),(.062,13.878,.063),MOSS)
    for k in range(11):
        y=-6.896+k*1.36
        for x,z in (outline[0],outline[-1]):
            box((x,y,z/2),(.094,.092,z),MOSS)

def garden_roof(grade):
    for x in (-6.606,6.606):
        archline=[(x-3.214*cos(k*pi/16),.767+2.464*sin(k*pi/16)) for k in range(17)]
        vault(archline,grade)
        for k in range(7):
            y=-6.808+k*2.24
            box((x,y,.767),(6.462,.096,.119),MOSS)
            for sg in (-1,1):
                rod((x,y,.772),(x+sg*2.27,y,2.514),.047,MOSS,6)
        for t in range(21):
            a=t*tau/21
            dx=x+1.465*cos(a)
            dy=3.642*sin(a)+.176
            rod((dx,dy,.01),(dx,dy,.296),.264,'#a35d40',8,.341)
            for j in range(5):
                b=j*tau/5
                ball((dx+.166*cos(b),dy+.166*sin(b),.65+.107*(t%4)),
                     (.141,.15,.618),'#497347' if (t+j)%2 else '#719044',5,3,(0,.54,b))
    outline=[(-3.316+6.632*k/12,5.12-abs(k-6)*.328) for k in range(13)]
    vault(outline,0)
    for sg in (-1,1):
        x=sg*3.316
        for k in range(10):
            y=-6.883+k*1.36
            pane([(x,y,.428),(x,y+1.36,.428),(x,y+1.36,3.16),(x,y,3.16)])
        box((x,-.07,3.15),(.14,13.898,.17),MOSS)
        rod((x,-7.18,.046),(x,-7.18,3.611),.092,MOSS,8)
        ball((x,-7.18,3.724),(.139,.139,.184),'brass')
    for j in range(6):
        y=-6.88+j*2.72
        box((0,y,3.15),(6.651,.102,.14),MOSS)
        for sign in (-1,1):
            rod((0,y,5.092),(sign*1.762,y,3.151),.041,MOSS,6)
    box((0,-.059,5.151),(.24,13.856,.196),MOSS)
    for k in range(21):
        rod((0,-6.841+k*.68,5.24),(0,-6.841+k*.68,5.577),.071,MOSS,6,.011)
    rod((0,-7.111,3.351),(0,-7.271,3.351),.608,MOSS,24)

def front(s,l,grade):
    finishes()
    with frame((0,-7,0)),group(f'L{l+1:02} · Landmark frontage'):
        {2:library,4:winter_garden,13:mill}[s.index](s,l,grade)

def roof(s,grade):
    finishes()
    with group('Landmark roof'):
        if s.index==2:library_roof()
        elif s.index==4:garden_roof(grade)
        elif s.index==13:mill_roof(grade)

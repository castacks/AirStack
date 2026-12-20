"""Road surfaces, curb details and service spaces for the 1 km districts."""
from math import cos,sin,pi,tau,sqrt
from random import Random
import geo, streets
from geo import box,rod,poly,frame
from roadquake import Pavement,chip
from botany import weather
from finishes import glazing,patina

Z=streets.ROAD


def init():
    glazing()
    weather('tarmac','#232629','#636361',.69,71,.013,.84)
    weather('service','#494744','#928c7f',.93,49,.017,.91)
    weather('tar seam','#1c1c1a','#393634',3,35,.007,.57)
    weather('patch','#303236','#525659',2.4,42,.012,.87)
    weather('gutter','#423f37','#77736b',1.7,53,.011)
    weather('base rock','#574f42','#948676',2.4,43,.023)
    weather('cut asphalt','#222222','#474745',2.7,45,.019)
    weather('sand','#645844','#aea087',3,28,.016)
    weather('wet asphalt','#282928','#52504a',.6,7,.002,.24,metal=.23)
    weather('steel cover','#313337','#655f52',2,33,.006,.53,metal=.56)
    weather('soil','#32271e','#68553d',5,39,.016)
    weather('quay','#575851','#9f998b',1.1,24,.021,.89)
    weather('treated timber','#4e4231','#937154',1.74,28,.01,.75,(1,.071,1))
    for color,low in [(streets.PAINT,'#615f57'),(streets.YELLOW,'#8c612b'),('#C5914F','#725435')]:
        weather(color,low,color,3,86,.005,.84)
    for c in streets.PAVERS:
        weather(c,'#88857c',c,1.6,57,.009)
        patina(c,.17)
    for c in (streets.IRON,streets.PARK,'#3F675A','#B42F21'):
        geo.material(c,c,.49,.31,.32,24)
        patina(c,.5)
    # A little more contrast in the broad patches where rain leaves a residue.
    patina('service',.18)
    for c in streets.AUTO:
        geo.material(c,c,.275,.32)
        paint=geo.mats[c].node_tree.nodes['Principled BSDF']
        paint.inputs['Coat Weight'].default_value=.57
        paint.inputs['Coat Roughness'].default_value=.145
        patina(c,.22)


class Heave(Pavement):
    """Short compression ridge tapering to zero before the parking lanes.

    Triangles are indexed in template space, so paint and repairs follow the
    uplift. The intact street datum remains below the opening.
    """
    def __init__(self,seed,grade):
        self.cells={}
        self.grade=grade
        rng=Random(3041+seed)
        u=rng.uniform
        x=u(-17,17)
        angle=u(-1.2,1.2)
        side=rng.choice((-1,1))
        high=(0,.046,.176,.395)[grade]*u(.74,1.22)
        line=[]
        for i in range(28):
            y=-6+i*12/27
            e=max(0,1-(y/3.46)**2)**1.23
            cx=x+angle*y+u(-.353,.353)
            split=(.034+high*.44)*e*u(.56,1.67)
            line.append((cx,y,e,split))
        for sign in (-1,1):
            last=None
            for cx,y,e,split in line:
                h=high*e*u(.51,1.31)*(1 if sign==side else .26)
                row=[(cx+sign*split,y,Z+.001+h),
                     (cx+sign*(split+u(.43,.94)),y,Z+.001+h*u(.42,.91)),
                     (cx+sign*u(2.1,3.51),y,Z+.001), (sign*34,y,Z+.001)]
                if last:
                    for a,b,c,d in zip(last,last[1:],row,row[1:]):
                        for tri in ((a,b,c),(b,d,c)):
                            if sign<0:tri=tri[::-1]
                            self.register(tri)
                            poly(tri,[(0,1,2)],'tarmac')
                    p,q=last[0],row[0]
                    if p[2]>Z+.003 or q[2]>Z+.003:
                        poly([p,q,(*q[:2],Z),(*p[:2],Z)],[(0,1,2,3)],'cut asphalt')
                        for _ in range(rng.randint(1,grade*4)):
                            xx,yy=p[0]+u(-.72,.72),p[1]+u(-.19,.19)
                            # Scatter only over the indexed bank, away from seams.
                            if sign*(xx-cx)<.46:continue
                            chip((xx,yy,self.ground(xx,yy)),rng,u(.012,.047+high*.19),
                                 rng.choice(('base rock','cut asphalt','tarmac')))
                last=row
        for p,q in zip(line,line[1:]):
            if p[2]+q[2]:
                poly([(t[0]+s*t[3],t[1],Z+.0006) for t,s in ((p,-1),(p,1),(q,1),(q,-1))],
                     [(0,1,2),(0,2,3)],'tar seam')


def strip(index,grade,fault_seed=None):
    """Shared 68 m strip between two crossings. Repairs predate the quake."""
    rng=Random(18797+index)
    u=rng.uniform
    road=Heave(index if fault_seed is None else fault_seed,grade) if grade else None
    def mark(points,m,h):
        if road:road.mark(points,m,h)
        else:poly([(*p,Z+h) for p in points],[tuple(range(len(points)))],m)
    def trail(a,b,wa,wb,m,h):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=max(.0001,sqrt(dx*dx+dy*dy))
        nx,ny=-dy/length,dx/length
        mark([(p[0]+nx*w,p[1]+ny*w) for p,w in ((a,-wa),(b,-wb),(b,wb),(a,wa))],m,h)
    for s in (-1,1):
        for j in range(-17,17):
            box((2*j+1,5.835*s,Z+.0015),(1.987,.31,.004),'gutter')
        for _ in range(rng.randrange(1,4)):
            x,y=u(-28,21),s*u(.72,4.2)
            a,b=u(1.05,5.6),u(.39,1.37)
            points=[(x,y),(x+a,y+.067),(x+a-.01,y+b),(x-.025,y+b)]
            mark(points,'patch',.0021)
            for j in range(4):trail(points[j-1],points[j],.013,.022,'tar seam',.0026)
        for _ in range(rng.randint(1,4)):
            x,y=u(-28,21),u(-3.9,3.9)
            for j in range(13):
                q=(x+u(.12,.58),y+u(-.31,.31))
                trail((x,y),q,.018,.011,'tar seam',.0031)
                if abs(q[1])>4.68:break
                x,y=q
        for j in range(5):
            x,y=u(-30,30),s*u(5.53,5.91)
            grit(x,y,Z+.005,rng,21,.43,.059)
    streets.avenue(34,road)


def grit(x,y,z,rng,n,sx,sy):
    for j in range(n):
        a,b=x+rng.gauss(0,sx),y+rng.gauss(0,sy)
        r=rng.uniform(.008,.041)
        if j%5:
            chip((a,b,z),rng,r,rng.choice(('sand','base rock','cut asphalt')))
        else:
            with frame((a,b,z+.002),(0,0,rng.random()*pi)):
                poly([(-.058,0,0),(0,-.022,.006),(.044,0,.001),(0,.021,.005),(0,0,.012)],
                     [(0,1,4),(1,2,4),(2,3,4),(3,0,4)],rng.choice(('#907041','#79603a','#9a8451')))


def splash(x,y,z,a,b,seed):
    # Thin patches of standing water around low points in the service lane.
    rng=Random(seed)
    ring=[]
    for j in range(26):
        t=tau*j/26
        r=.84+.096*cos(3*t)+.08*sin(5*t)+rng.uniform(-.11,.09)
        ring.append((x+a*r*cos(t),y+b*r*sin(t),z))
    poly([(x,y,z)]+ring,[(0,i+1,(i+1)%26+1) for i in range(26)],'wet asphalt')


def alley_cart(colour):
    box((0,0,.604),(.62,.708,1.011),colour)
    for x in (-.302,.302):
        rod((x-.057,.28,.121),(x+.057,.28,.121),.121,'tyre',12)
        rod((x-.068,.28,.121),(x+.068,.28,.121),.047,'steel',9)
        rod((x,.341,.85),(x,.414,1.091),.025,colour,7)
    rod((-.345,.41,1.087),(.345,.41,1.087),.024,'black',8)
    rod((-.29,-.376,.53),(.29,-.376,.53),.016,'steel',7)
    box((0,0,1.131),(.693,.762,.068),colour)
    for j in range(4):box((j*.155-.232,0,1.172),(.072,.59,.023),colour)


def alley_detail(seed,hit):
    from landscape import fixture
    rng=Random(4058+seed)
    for s in (-1,1):
        with frame((0,0,0),(0,0,pi if s<0 else 0)):
            for x in (-24.3,-4.3,5.7,24.3):
                if rng.random()<.42:splash(x+.33,.43,.002,rng.uniform(.55,1.76),.326,seed+int(x))
            for j in range(10):
                x=rng.uniform(-28,28)
                grit(x,4.82,.008,rng,18,.72,.366)
            for j in range(18):
                x=rng.uniform(-26,26)
                a=rng.uniform(1.8,5)
                y=4.1+.5*sin(x)
                for t in range(7):
                    r=rng.uniform(.02,.1)
                    dx,dy=cos(a+t)*r,sin(a+t)*r
                    poly([(x+.011,y,0),(x-.011,y,0),(x+dx,y+dy,r*1.94)],[(0,1,2)],
                         rng.choice(('#63682f','#475733','#948457')))
            # Spare boards at the loading area.
            for i in range(3 if hit else 2):
                x=19.35+i*.217
                box((x,3.21,.037+i*.072),(2.04,.145,.07),'oak',(0,0,rng.uniform(-.24,.24)))
            if seed%3!=1:
                # A lidded rolling recycling cart, axle, lifting bar and lid hinge.
                colour='#284e67' if s==1 else '#37463e'
                fixture(alley_cart,18.12,4.12,rng.uniform(-.45,.45),0,colour)


def tree_grate():
    # Four perforated castings around a soil opening. No surface over the trunk.
    for j in range(4):
        with frame((0,0,.006),(0,0,j*pi/2)):
            box((0,.677,.006),(1.384,.037,.012),'steel cover')
            box((0,.399,.004),(.836,.044,.012),'steel cover')
            for i in range(-13,14):
                x=i*.049
                y=max(.407,abs(x)+.019)
                box((x,(.664+y)*.5,.004),(.024,.664-y,.012),'steel cover')
            for s in (-1,1):rod((s*.61,.67,.011),(s*.61,.67,.02),.012,'steel',6)
    rod((0,0,-.016),(0,0,.005),.553,'soil',16)


def shelter_details():
    # Transit map behind glass, printed route lines and stops without branding.
    for s in (-1,1):
        x=2.429*s
        box((x-.055*s,.529,1.391),(.018,.703,1.342),'#e0ded0')
        for j in range(4):
            c=('#32666c','#89533e','#557140','#406891')[j]
            h=.961+j*.261
            for k in range(3):
                a=(x-.071*s,.234+k*.184,h+.069*sin(k))
                b=(a[0],a[1]+.184,h+.069*sin(k+1))
                rod(a,b,.009,c,6)
                rod(a,(a[0]-.018*s,a[1],a[2]),.018,c,8)
        for y in (-.963,.964):
            box((x,y,.049),(.214,.224,.089),streets.IRON)
            for dx in (-.069,.069):
                rod((x+dx,y,.091),(x+dx,y,.112),.014,'steel',6)
    for x in (-1.74,0,1.74):
        box((x,0,2.541),(.041,2.204,.092),streets.IRON)
        box((x,.985,1.37),(.041,.077,2.331),streets.IRON)
    for x in (-1.1,1.1):box((x,-.18,2.529),(1.311,.168,.044),'#d5d9d8')
    for j in range(31):
        box((.153*(j-15),.951,1.36),(.082,.009,.051),'#b6b9a7')

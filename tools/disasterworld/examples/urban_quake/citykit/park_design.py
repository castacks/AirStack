"""Pedestrian routes, water edges and planting plans for urban park parcels (metres)."""
from math import sin,cos,pi,hypot,atan2,sqrt,tau
from random import Random
from geo import frame,group,rod,box as box,ball,poly,material
import geo
import landscape as land
import streets
from botany import bush,rushes,grasses,shore_rock,mown_grass
from landscape import (tree,place,fixture,template,ribbon,STONE,WOOD,IRON,
                       PALE,pavilion)

def table(x,y,shade=False):
    # Keep individual picnic sets addressable under a shared park instance.
    fixture(land.table,x,y,0,0,0,0,shade)

def curve(points,n=9):
    """Centrally differenced cubic arcs through the actual access points."""
    out=[]
    padded=[points[0],*points,points[-1]]
    for a,b,c,d in zip(padded,padded[1:],padded[2:],padded[3:]):
        for j in range(n):
            t=j/n
            out.append(tuple(bi+(ci-bi)*t*t*(3-2*t)+.5*t*(1-t)*((ci-ai)*(1-t)-(di-bi)*t)
                             for ai,bi,ci,di in zip(a,b,c,d)))
    return out+[points[-1]]

def lamp():
    for z,h,r,q,mat in [(0,.24,.21,.19,IRON),(.24,.5,.142,.091,IRON),(.74,2.98,.083,.059,IRON),
                          (3.72,.19,.092,.24,IRON),(3.91,.53,.21,.266,'#eee5c9'),
                          (4.44,.08,.32,.32,IRON),(4.52,.22,.32,.032,IRON)]:
        rod((0,0,z),(0,0,z+h),r,mat,8,q)
    for a in range(4):
        u,v=cos(a*pi/2),sin(a*pi/2)
        rod((.205*u,.205*v,3.9),(.272*u,.272*v,4.46),.019,IRON,5)

def arch_bridge(x,y,span,width=4.6):
    # Deck and rails track the same shallow profile. Ends meet the shore paths.
    n=round(span/.22)
    def height(u):return .084+.69*cos(u*pi/span)
    with frame((x,y,0)):
        for side in (-1,1):box((side*span/2,0,.043),(1.5,width,.074),STONE)
        for j in range(n):
            u=span*((j+.5)/n-.5)
            slope=.69*pi/span*sin(u*pi/span)
            box((u,0,height(u)-.066),(span/n-.007,width,.134),
                'deck',(0,slope,0))
            for v in (-width/2+.34,width/2-.34):
                for dx in (-.055,.055):
                    z=height(u+dx)+.001
                    rod((u+dx,v,z),(u+dx,v,z+.004),.011,'#524a40',7)
        for s in (-1,1):
            v=s*(width/2-.13)
            for j in range(n+1):
                u=(j/n-.5)*span
                h=height(u)
                rod((u,v,h),(u,v,h+1.11),.062 if j%7==0 else .022,IRON,6)
                if j==n:continue
                t=u+span/n
                for z,r,m in [(-.23,.165,'#40544c'),(.18,.036,IRON),(1.1,.066,WOOD)]:
                    rod((u,v,h+z),(t,v,height(t)+z),r,m,8)
            for u in (-span*.5,span*.5):
                box((u,v,.691),(.58,.58,1.28),STONE)
                box((u,v,1.344),(.72,.72,.118),PALE)

def cafe(x,y,damaged):
    # Low park concession with a shaded counter, awnings and a standing-seam roof.
    with frame((x,y,.076)):
        box((0,.7,1.54),(8.8,4.4,3.06),'#857462')
        for a in (-1,1):
            box((a*2,-1.52,1.79),(3.33,.12,1.49),'#213936')
            box((a*2,-1.87,1.06),(3.52,.86,.126),STONE)
            for b in (-1,1):
                box((4.55*a,3.08*b,1.65),(.213,.217,3.3),IRON)
        box((0,0,3.294),(10.38,7.97,.294),IRON)
        for s in (-1,1):
            with frame((0,s*1.919,4.06),(-s*.317,0,0)):
                box((0,0,0),(10.66,4.16,.125),'#40615a')
                for k in range(-10,11):
                    box((k*.517,0,.068),(.037,4.14,.054),IRON)
        if damaged:
            box((2,-2.38,1.39),(3.6,.079,1.51),WOOD,(.72,.18,0))
        for a in (-1,1):
            table(3.65*a,-6.63,True)
            table(7.91*a,-6.63,True)
            table(7.91*a,-1.58)

class Site:
    def __init__(self,w,d,seed,damaged):
        self.w,self.d=w,d
        self.seed=seed
        self.rng=Random(seed*731+139)
        self.damaged=damaged
        self.routes=[]
        self.clear=[]
        self.trunks=[]
        self.shore=[]
        self.furniture=[]
        box((0,0,.018),(w,d,.036),'turf')

    def route(self,points,width=3.1,main=False,straight=False,lights=False):
        pts=points if straight else curve(points)
        # A distinct level per ribbon avoids coplanar faces at intersections.
        z=.047+.0018*len(self.routes)
        color='park paving' if main else 'park gravel'
        ribbon(pts,width+.32,'park granite',z)
        ribbon(pts,width,color,z+.0009)
        self.routes.append((pts,width*.5))
        if lights:
            remain=8
            for (x,y),(u,v) in zip(pts,pts[1:]):
                length=hypot(u-x,v-y)
                while length>=remain:
                    t=remain/length
                    gap=width/2+.65
                    px=x+(u-x)*t-(v-y)*gap/length
                    py=y+(v-y)*t+(u-x)*gap/length
                    self.furniture.append((px,py,True))
                    remain+=21
                remain-=length

    def avoid(self,x,y,w,d):
        self.clear.append((x-w/2,y-d/2,x+w/2,y+d/2))

    def square(self,x,y,w,d,m='park paving',seams=True):
        self.avoid(x,y,w,d)
        box((x,y,.055),(w,d,.062),m)
        if seams:
            for j in range(1,int(w/2)):
                box((x-w/2+j*w/int(w/2),y,.087),(.022,d,.002),'park granite')
            for j in range(1,int(d/2)):
                box((x,y-d/2+j*d/int(d/2),.089),(w,.024,.002),'park granite')

    def bench(self,x,y,angle=0,bin=False):
        fixture(streets.bench,x,y,angle,.087)
        self.avoid(x,y,1+2*abs(cos(angle)),1+2*abs(sin(angle)))
        if bin:fixture(streets.litter,x+1.62*cos(angle),y+1.62*sin(angle),0,.079)

    def lagoon(self,sections,bridge_y,bridge_x,span):
        """Sweep a waterline between irregular west and east banks, preserving the neck."""
        rows=curve(sections,10)
        self.shore=rows
        verts=[(x,y,.047) for y,a,b in rows for x in (a,b)]
        poly(verts,[(j,j+1,j+3,j+2) for j in range(0,len(verts)-2,2)],'water')
        rim=[(b,y) for y,a,b in rows]+[(a,y) for y,a,b in rows[::-1]]
        ribbon(rim,.84,'wet stone',.051,True)
        rng=self.rng
        for j,(x,y) in enumerate(rim):
            r=rng.uniform(.22,.82)
            stone=rng.choice(('#868072','#a09b8b','#64695b'))
            # Leave both crossings and the two projecting lookout decks unobstructed.
            landing=(span and abs(y-bridge_y)<3.35) or (self.d==140 and not span and
                     (abs(y+5.5)<4.5 or (x<0 and abs(y+26)<3.2) or (x>0 and abs(y-27)<3.2)))
            if not landing:shore_rock(x,y,r,j,stone)
            if (not span or abs(y-bridge_y)>3) and sin(.27*j)+.4*cos(j*.09)>.015:
                scale=rng.uniform(.88,1.65)
                if not landing:place(template('rush'+str(j%4),rushes,j%4),x,y,.071,angle=j*.106,scale=scale)
        if span:
            arch_bridge(bridge_x,bridge_y,span)
            self.avoid(bridge_x,bridge_y,span,5)

    def room(self,x,y,pad):
        if abs(x)+pad>=self.w/2 or abs(y)+pad>=self.d/2:return False
        if any(a-pad<x<b+pad and c-pad<y<d+pad for a,c,b,d in self.clear):return False
        if any(abs(h-y)<pad+1 and a-pad<x<b+pad for h,a,b in self.shore):return False
        for route,r in self.routes:
            clearance=r+pad+.23
            for (a,c),(b,d) in zip(route,route[1:]):
                if not (min(a,b)-clearance<x<max(a,b)+clearance and min(c,d)-clearance<y<max(c,d)+clearance):continue
                u,v=b-a,d-c
                t=min(1,max(0,((x-a)*u+(y-c)*v)/max(.00001,u*u+v*v)))
                if (x-a-t*u)**2+(y-c-t*v)**2<clearance**2:return False
        return True

    def plant(self,x,y,size,species,understory=False):
        if not self.room(x,y,1.33):return False
        if any(hypot(x-u,y-v)<(size+s)*2.28 for u,v,s in self.trunks):return False
        self.trunks.append((x,y,size))
        rng=self.rng
        tree(x,y,species+rng.randrange(17)*10,size,.036)
        r=min(1.36,.68*size)
        rod((x,y,.036),(x,y,.044),r,'park loam',18)
        place(template(('grass',species%4),grasses,species%4,'grass'),x,y,.036,species*2.4,min(1.24,size))
        if understory:
            for j in range(rng.randint(3,7)):
                a=rng.random()*tau
                t=rng.uniform(1,3.1)
                u,v=x+t*cos(a),y+t*sin(a)
                scale=rng.uniform(.62,1.36)
                if self.room(u,v,scale):
                    index=rng.randrange(3)
                    place(template(('bush',index),bush,index),u,v,.046,a,scale)
        return True

    def lawn(self,xmin,xmax,ymin,ymax):
        # Reserve the lawn for games after planting it. The tile diagonal plus
        # blade reach bounds all four rotations against the hardscape mask.
        rng=Random(self.seed+412)
        for x in range(xmin+1,xmax,2):
            for y in range(ymin+1,ymax,2):
                if not self.room(x,y,1.49):continue
                i=rng.randrange(4)
                place(template(('lawn',i),mown_grass,i),x,y,.036,rng.randrange(4)*pi/2)

    def grove(self,x,y,rx,ry,count,lo=1.02,hi=1.81):
        rng=self.rng
        for j in range(10*count):
            a,k=rng.random()*tau,sqrt(rng.random())
            u,v=x+rx*k*cos(a),y+ry*k*sin(a)
            if self.plant(u,v,rng.uniform(lo,hi),rng.choice([0,1,2,3,4,5,7,8,9]),True):
                count-=1
                if not count:break

    def finish(self):
        for x,y,_ in self.furniture:
            if self.room(x,y,.28) and all(hypot(x-u,y-v)>1.15 for u,v,_ in self.trunks):
                fixture(lamp,x,y,0,.044)
                self.avoid(x,y,.8,.8)
        # Split the planting along the perimeter into irregular groups.
        rng=self.rng
        for s in (-1,1):
            for i in range(int(self.w/5)):
                self.plant(-self.w/2+3.4+5*i,s*(self.d/2-rng.uniform(2.8,6.6)),
                           rng.uniform(1.12,1.75),rng.choice([0,1,4,5,9]),True)
            for i in range(int(self.d/5)):
                self.plant(s*(self.w/2-rng.uniform(2.8,6.8)),-self.d/2+3.4+5*i,
                           rng.uniform(1.09,1.69),rng.choice([1,2,4,7,9]),True)
        if self.damaged and self.trunks:
            # A snapped limb and a piece of crown at the base of a mature tree.
            for x,y,s in self.trunks[::32]:
                rod((x,y,.29),(x+1.62,y-1.84,.23),.16,'#665039',8,.081)
                rod((x+1.21,y-1.37,.24),(x+2.3,y-1.17,.42),.093,'#57412b',8,.031)
                for i in range(9):
                    box((x+rng.uniform(-.7,1.6),y-rng.uniform(.36,2.76),.08),(.42,.072,.058),'#897051',(.12,.16,i))

def metropolitan(p):
    # A long, clear common in the middle. An active west edge and a quiet east bank.
    p.lagoon([(-47,28,31),(-45,21,39),(-39,17,47),(-30,19,49),(-20,28,44),
              (-12,29,41),(-6,26,46),(3,18,52),(14,14,51),(25,17,45),
              (34,26,39),(37,32,34)],-12,35,22)
    p.route([(-70,-5),(-51,-9),(-34,-20),(-10,-23),(8,-20),(20,-13),(24,-12)],4.36,True,lights=True)
    p.route([(46,-12),(54,-10),(63,-3),(70,0)],4.36,True,lights=True)
    p.route([(-66,-70),(-57,-54),(-42,-37),(-29,-19),(-33,2),(-29,24),
             (-15,37),(4,39),(14,48),(28,53),(52,54),(70,65)],4.48,True,lights=True)
    p.route([(-70,64),(-53,53),(-39,43),(-29,24)],3.69,True,lights=True)
    p.route([(1,70),(2,55),(4,39),(8,26),(6,9),(10,-4),(20,-13),
             (19,-19),(11,-32),(14,-45),(28,-54),(49,-55),(64,-70)],3.23,lights=True)
    p.route([(54,-10),(58,6),(55,24),(43,39),(28,44),(14,48)],2.82,lights=True)
    p.route([(54,-10),(57,-28),(56,-41),(49,-55)],2.89)
    p.route([(-57,-54),(-33,-53),(-13,-46),(4,-42),(14,-45)],3.32)
    p.route([(-3,-70),(-7,-54),(-13,-46),(-10,-23)],3.25,True)
    p.route([(-51,-9),(-54,8),(-49,25),(-39,43)],2.91,lights=True)
    p.route([(-70,-63),(-57,-54)],4.5,True)
    p.route([(64,70),(52,54)],3.7,True)
    p.route([(-63,70),(-53,53)],3.7,True)
    p.route([(70,-64),(49,-55)],3.4,True)
    p.square(-52,-51,22,18)
    land.fountain(-54,-51,3.41,p.damaged)
    for x in (-60,-55,-50):p.bench(x,-58,pi,x==-50)
    p.bench(-43,-53,-pi/2,True)
    p.square(-17,50,25,22)
    cafe(-17,54.6,p.damaged)
    p.route([(-39,43),(-29,46)],3.9)
    p.route([(-6,45),(4,39)],3.88)
    p.square(-48,30,25,19,'park gravel',False)
    with frame((-48,30,.037)):land.play(p.damaged)
    p.route([(-49,20),(-49,14)],2.3)
    for x in (-57,-51,-45):p.bench(x,38.4,0,x==-57)
    for x,y,a in [(-26,24,2.9),(-22,31,2.42),(-29,1,-pi/2),(-31,-9,-pi/2),
                  (-16,-26,pi),(-5,-26,pi),(12,19,-pi/2),(10,10,-pi/2),
                  (53,19,pi/2),(54,6,pi/2),(35,-51,pi),(42,-52,pi),(-22,-45,.35)]:
        p.bench(x,y,a)
    # Uninterrupted turf for sitting and informal games. Paths stay on its perimeter.
    p.lawn(-26,4,-18,26)
    p.avoid(-11,6,29,40)
    p.avoid(-9,-9,27,18)
    for x,y,rx,ry,n in [(-49,57,18,9,13),(-44,8,17,14,12),(-51,-25,15,15,11),
                         (-23,-33,12,6,6),(-27,-59,15,8,8),(5,-53,9,12,5),
                         (42,-60,20,5,6),(61,27,8,21,8),(47,44,13,9,5),
                         (17,58,13,9,7),(4,29,12,8,4),(-24,22,8,12,4)]:
        p.grove(x,y,rx,ry,n,1.18,1.95)
    for x,y in [(-24,12),(-19,26),(-18,-15),(0,20),(2,-7),(2,-16),(2,33),(-27,-9)]:
        p.plant(x,y,1.61,9)
    for x,y in [(-33,15),(-21,-17),(9,-12),(-17,30),(27,40),(22,-49),(51,1),(22,33)]:
        p.plant(x,y,1.76,4,True)

def promenade(p):
    # Broad gathering spaces bookend a lawn with two parallel canopy walks.
    p.square(0,-52,39,25,'park paving')
    p.square(0,51,38,24,'park paving')
    p.square(0,0,32,8,'park paving',False)
    p.route([(-30,-1),(30,-1)],4.43,True,True)
    for s in (-1,1):
        p.route([(s*15,-58),(s*15,58)],4.84,True,True,True)
        for t in (-1,1):
            p.route([(s*28,t*70),(s*15,t*58)],4.45,True,True)
            p.route([(s*30,t*64),(s*15,t*56)],3,True,True)
        for j in range(-5,6):
            if j==0:continue
            y=7.36*j
            p.plant(s*19.75,y,1.62+.12*sin(j),4)
            p.plant(s*10.56,y,1.32+.13*cos(j),9)
            p.bench(s*11.63,y+2.41,s*pi/2,j in (-4,2))
            if abs(j) in (2,4):
                land.bed(s*19.9,y+3.5,2.74,4.35,j)
            if abs(j) in (1,3,5):
                table(s*24.31,y,j==3)
        p.route([(s*23,-41),(s*23,41)],2.73,False,True)
        p.route([(s*23,41),(s*15,46)],2.7,False,True)
        p.route([(s*23,-41),(s*15,-46)],2.7,False,True)
        for q in (-1,1):
            p.route([(s*16,35*q),(s*23,35*q)],2.25,False,True)
    # An aligned paved crosswalk on the old street and hard edges to the two lawns.
    for s in (-1,1):
        for y in (-38,3.6):box((s*8.66,y+17.24,.057),(.21,34.54,.042),STONE)
        for j in range(5):
            x=-7.5+3.75*j
            box((x,39*s,.062),(3.72,.21,.048),STONE)
    cafe(0,54,p.damaged)
    land.fountain(0,-52,4.56,p.damaged)
    for x in (-8,8):
        for y in (-48,-54):p.bench(x,y,pi/2 if x<0 else -pi/2,True)
    for s in (-1,1):
        for t in (-1,1):
            p.grove(s*23,48*t,4,11,4)
    p.lawn(-8,8,-38,38)
    p.avoid(0,0,16,76)

def lake(p):
    p.lagoon([(-54,-3,1),(-52,-10,9),(-44,-16,12),(-34,-14,17),(-23,-5,16),
              (-12,-3,7),(-5,-4,3),(4,-12,0),(14,-17,4),(22,-13,13),
              (31,-3,16),(39,3,12),(45,5,9),(48,6,7)],-6,0,0)
    boardwalk([(-10.5,-6),(-5,-7),(.2,-4),(5,-4),(10.5,-6)])
    p.avoid(0,-6,23,9)
    for j in range(45):
        a=j*2.4
        r=sqrt(j/45)
        place(template(('wetland',j%3),rushes,j%3),7+4.5*r*cos(a),11+6*r*sin(a),.041,a,1.8)
    p.avoid(7,11,10,14)
    p.route([(-30,-1),(-20,-2),(-14,-5),(-10.5,-6)],3.26,True)
    p.route([(10.5,-6),(17,-5),(23,-1),(30,1)],3.26,True)
    p.route([(-26,-70),(-20,-56),(-22,-41),(-17,-24),(-14,-5),(-23,12),
             (-22,31),(-15,47),(-8,55),(8,58),(27,70)],3.12,True,lights=True)
    p.route([(-20,-56),(-3,-61),(14,-57),(21,-47),(23,-28),(17,-5),(19,12),
             (22,24),(19,41),(8,58)],2.83,lights=True)
    p.route([(-26,70),(-8,55)],3.52)
    p.route([(28,-70),(14,-57)],3.52)
    # Angled plank overlooks lead out from both banks.
    for x,y,s in [(-17,-26,1),(22,27,-1)]:
        for j in range(44):
            box((x+s*j*.232,y,.119),(.222,4.74,.116),WOOD if j%3 else '#8a6140')
        for u in (0,1):
            for v in (-1,1):
                rod((x+s*(6+u*3.9),y+2.22*v,0),(x+s*(6+u*3.9),y+2.22*v,.66),.144,IRON)
        p.avoid(x+s*5,y,10.5,5)
    for x,y,ang in [(-20,13,-pi/2),(-18,31,-pi/2),(19,-39,pi/2),(-11,-15,-pi/2),
                    (-7,-58,pi),(0,55,0),(15,42,pi/2),(16,13,pi/2)]:
        p.bench(x,y,ang,True)
    for s in (-1,1):
        for j in (-2,-1,1,2):p.grove(s*21,25*j,6,13,6)
    p.grove(-1,62,16,5,5)

def courts(p):
    # A fenced, playable surface with both gates connected to the path network.
    p.avoid(0,2,36,18)
    with frame((0,2,0)):land.court(True,p.damaged)
    for s in (-1,1):
        p.route([(27*s,-30),(23*s,-16),(21*s,2),(23*s,19),(28*s,30)],3.3,True,lights=True)
        p.route([(18*s,2),(21*s,2),(30*s,4)],2.5)
        p.route([(23*s,19),(0,16)],2.86,True,True)
        p.route([(23*s,-16),(0,-13)],2.86,True,True)
    for j in (-2,-1,0,1,2):p.bench(j*5,12.45,0,j==-2)
    p.square(0,-19,15,8)
    with frame((0,-19,.087)):pavilion(13,5.9,p.damaged)
    for x in (-4,0,4):table(x,-19)
    p.route([(0,-13),(0,-15.6)],2.9,True)
    for s in (-1,1):
        for j in (-1,1):p.grove(s*12,j*22,9,5,4)

def recreation(p):
    # Dedicated courts sit behind a busy street edge. The opposite bank is for spectators.
    p.route([(-70,0),(-56,0),(-49,10),(-27,13),(0,12),(24,14),(50,12),(62,2),(70,0)],4,True,lights=True)
    p.route([(-68,-30),(-53,-17),(-20,-13),(1,-12),(23,-14),(54,-15),(67,-30)],3.4,lights=True)
    p.route([(1,-30),(1,-12),(-2,0),(0,12),(-1,30)],4.2,True,lights=True)
    p.square(0,17,14,13)
    for s in (-1,1):
        tennis=s==1
        u=29*s
        p.avoid(u,0,36 if tennis else 33,18 if tennis else 19)
        with frame((u,0,0)):land.court(tennis,p.damaged)
        edge=18 if tennis else 16.5
        p.route([(u-edge*s,0),(-2,0)],2.83,True,True)
        p.route([(u+edge*s,0),(54*s,0),(54*s,-15)],2.77)
        p.route([(54*s,0),(55*s,8)],2.72)
        p.route([(68*s,30),(59*s,17),(54*s,9)],3.5,True)
        for j in (-2,-1,0,1,2):
            p.bench(u+4.4*j,10.37,0,j==2)
        p.square(u,20,21,9)
        with frame((u,20,.085)):pavilion(15.75,6.25,p.damaged and s==-1)
        for j in (-1,0,1):table(u+5*j,20)
        p.route([(u,12),(u,16)],2.45)
        p.grove(61*s,-13,6,10,4)
        p.grove(44*s,19,8,6,4)
        for j in range(6):
            p.plant(s*(8+j*7.2),-18.7,1.24,4)
        for j in range(5):
            fixture(streets.bike,s*4,13.1+j*1.44,pi/2,.088)

def playground(p):
    p.square(1,5,26,21,'park gravel',False)
    with frame((1,5,.037)):land.play(p.damaged)
    for s in (-1,1):
        p.bench(12*s+1,5,s*pi/2,True)
        p.route([(27*s,-30),(20*s,-15),(18*s,4),(20*s,18),(28*s,30)],3.29,True,lights=True)
        p.route([(18*s,4),(12*s,4)],2.52,False,True)
        p.route([(20*s,18),(0,19)],2.72,False,True)
    p.route([(-30,-11),(-19,-12),(-4,-8),(12,-12),(20,-15),(30,-16)],3.54,True)
    p.route([(-4,-8),(-3,-4)],2.7)
    p.route([(0,19),(0,15)],2.46)
    for x in (-8,-1,6):p.bench(x,14.14,0)
    p.square(-2,-18,15,8)
    with frame((-2,-18,.088)):pavilion(13,5.41,p.damaged)
    for x in (-6,-2,2):table(x,-18)
    p.route([(-4,-8),(-2,-15)],2.83)
    for x in (-10,-3,4,11):p.plant(x,17.11,1.11,9)
    for s in (-1,1):
        p.grove(22*s,2,4,14,4)
        p.grove(14*s,-21,9,5,4)

def garden(p):
    # A contemplative, densely planted garden. The west walk crosses a small plaza.
    p.lagoon([(-12,4,7),(-9,0,12),(-5,-2,14),(1,-7,12),(6,-5,9),(11,2,7),(12,4,5)],0,0,0)
    p.route([(-27,-30),(-16,-16),(-12,0),(-15,15),(-24,30)],3.44,True,lights=True)
    p.route([(-16,-16),(-6,-18),(9,-17),(18,-8),(17,6),(7,16),(-4,18),(-15,15)],2.53)
    p.route([(28,30),(18,18),(12,13)],3.1,True)
    p.route([(30,-24),(20,-20),(13,-15)],3.1,True)
    p.square(-16,4,11,12)
    for j in (-1,1):p.bench(-19,4+j*3,pi/2)
    p.bench(5,19,0)
    p.bench(1,-20,pi)
    for j in range(3):
        x=-21+j*4.4
        land.bed(x,-4,2.91,2.53,j)
        p.avoid(x,-4,3.3,3)
    for x,y in [(-22,-10),(-9,22),(19,11),(14,-22),(22,-5)]:
        p.grove(x,y,6,6,4)

def orchard(p):
    p.route([(-30,-27),(-18,-18),(-7,-11),(7,-8),(18,-1),(30,12)],3.77,True,lights=True)
    p.route([(-25,30),(-16,18),(-15,2),(-18,-18)],3.16,True)
    p.route([(-16,18),(-4,18),(11,18),(23,20),(30,27)],3.38,True)
    p.route([(27,-30),(20,-17),(18,-1),(20,10),(23,20)],2.96)
    p.square(-3,-13,20,15)
    land.fountain(-3,-14,2.97,p.damaged)
    p.route([(-3,-6),(-3,19)],3,False,True)
    for i in range(5):
        for j in range(3):
            x=-10.7+5.4*i
            y=-1.6+j*6.8
            p.plant(x,y,.873+.11*sin(i+j),[2,4,9][(i+j)%3])
    for x in (-10,4):
        for y in (-17,-12):table(x,y,y==-17)
    for x in (-11,-5,6,12):p.bench(x,20)
    for x,y in [(10,-18),(-22,7),(24,5),(-17,-22)]:
        p.grove(x,y,5,7,4)


def boardwalk(points,w=3.3):
    """Mitred planks follow tangent-normal sections so bends stay closed."""
    pts=curve(points,8)
    def sections(i):
        x,y=pts[i]
        a,b=pts[max(0,i-1)]
        c,d=pts[min(len(pts)-1,i+1)]
        k=.5*w/hypot(c-a,d-b)
        return [(x-s*(d-b)*k,y+s*(c-a)*k) for s in (-1,1)]
    def mix(a,b,t):
        return tuple(u+(v-u)*t for u,v in zip(a,b))
    for j,((x,y),(u,v)) in enumerate(zip(pts,pts[1:])):
        dist=hypot(u-x,v-y)
        n=max(1,round(dist/.234))
        left,right=sections(j)
        left2,right2=sections(j+1)
        for i in range(n):
            a,b=i/n,(i+1)/n
            edges=[mix(left,left2,a),mix(left,left2,b),mix(right,right2,b),mix(right,right2,a)]
            poly([(px,py,z) for z in (.059,.193) for px,py in edges],geo.quads,
                 'deck')
            for t in (.07,.93):
                nail=mix(mix(edges[0],edges[1],.5),mix(edges[3],edges[2],.5),t)
                rod((*nail,.193),(*nail,.197),.012,'#524a40',7)
            rod((*edges[0],.193),(*edges[3],.193),.004,'#4d3829',5)
        for p,q in ((left,left2),(right,right2)):
            a=mix(p,(x,y),.061)
            b=mix(q,(u,v),.061)
            rod((*a,.11),(*a,1.26),.054,IRON,7)
            for z in (.246,.5,.83,1.23):
                rod((*a,z),(*b,z),.091 if z<.3 else .053 if z>1 else .018,WOOD if z>1 else IRON,7)
            if j==len(pts)-2:rod((*b,.11),(*b,1.26),.054,IRON,7)
    for x,y in (points[0],points[-1]):
        box((x,y,.072),(.92,w+.14,.133),STONE)

def greenway(p):
    # A quieter counterpart to the formal Commons promenade.
    p.route([(-27,-70),(-16,-52),(3,-35),(10,-19),(-4,-3),(-9,11),
             (-4,28),(12,41),(13,57),(26,70)],4.6,True,lights=True)
    p.route([(-30,0),(-15,3),(-4,-3),(16,-2),(30,2)],3.7,True,lights=True)
    p.route([(28,-70),(16,-53),(17,-32),(10,-19)],2.86)
    p.route([(-16,-52),(-21,-35),(-16,-15),(-15,3)],2.64)
    p.route([(-27,70),(-14,57),(-16,36),(-4,28)],3.16)
    p.route([(-14,57),(-1,50),(12,41),(20,21),(16,-2)],2.78)
    p.square(-4,2,19,13)
    land.fountain(-1,4,3.08,p.damaged)
    p.square(1,-55,17,12)
    p.route([(-16,-52),(-7,-53)],2.62)
    p.route([(9,-54),(16,-53)],2.5)
    with frame((1,-55,.086)):pavilion(14.4,8.04,p.damaged)
    for x in (-4,1,6):table(x,-55)
    for x,y in [(-10,7),(3,10),(0,-43),(15,-17),(-10,28),(-7,52),(7,58)]:p.bench(x,y)
    for x,y in [(12,12),(-19,21),(-1,39),(14,-40),(-6,-29),(0,58)]:
        p.grove(x,y,8,9,5)

def sidewalk(w,d):
    """Segmented perimeter paving, dropped corners and mid-block crossing ramps."""
    material('curb','#a9a79c',.85,noise=.4,scale=9)
    material('paving joint','#78796e',.94)
    box((0,0,-.118),(w,d,.236),land.LIME)
    for i in range(4):
        length,depth=(w,d) if i%2==0 else (d,w)
        a=length/2
        with frame((0,0,0),(0,0,i*pi/2)),frame((0,depth/2,0)):
            # End ramps run to the crosswalks nearest the corners.
            for j in range(int(length/2)):
                x=-a+2*j+1
                down=length>60 and 6<abs(x)<10
                box((x,1,-.114),(1.984,1.99,.228),land.LIME)
                if down:
                    poly([(x+dx,y,z) for dx in (-1,1) for y,z in ((2,0),(4,-.146),(4,-.205),(2,-.205))],
                         [(0,1,2,3),(4,7,6,5),(0,4,5,1),(1,5,6,2),(2,6,7,3)],land.LIME)
                    box((x,3.56,-.11),(1.935,.638,.021),'#cfa456',(-.073,0,0))
                else:
                    box((x,2.9,-.114),(1.984,1.79,.228),land.LIME)
                    box((x,3.9,-.098),(1.982,.192,.206),'curb')
                box((x,1,-.037),(2,2,.037),'paving joint')
                if not down:box((x,3,-.039),(2,2,.039),'paving joint')
            # Fold down the outside quadrant at each corner to join both streets.
            with frame((a,0,0)):
                poly([(0,0,0),(4,0,-.146),(4,4,-.146),(0,4,-.146),
                      (0,0,-.2),(4,0,-.2),(4,4,-.2),(0,4,-.2)],
                     [(0,1,2),(0,2,3),(0,4,5,1),(0,3,7,4)],land.LIME)
                for j in range(2):
                    box((3.53,1.2+1.36*j,-.117),(.71,1.31,.019),'#d3aa57',(0,.036,0))
                    box((1.2+1.36*j,3.53,-.117),(1.31,.71,.019),'#d3aa57',(-.036,0,0))


def design(kind,w,d,seed,damaged):
    with group(kind.title()+' grounds'):
        site=Site(w,d,seed,damaged)
        plans={'metropolitan':metropolitan,'promenade':promenade,'lake':lake,
               'garden':garden,'court':courts,'sports':recreation,'play':playground,'orchard':orchard,'greenway':greenway}
        plans[kind](site)
        site.finish()
        assert all(site.room(x,y,.42) for x,y,_ in site.trunks),kind
        assert all(a<b for y,a,b in site.shore),kind

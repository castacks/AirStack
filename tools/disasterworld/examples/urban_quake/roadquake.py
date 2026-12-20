"""Deformed carriageways, with paint cut by the same breaks as the asphalt.

Each strip has its own longitudinal coordinate u. At each station the cross
section consists of two banks of pavement, their torn edges and exposed
subgrade. Separate asphalt plates can tip away from the bank. This is a
geometric damage model, not a geotechnical solve.
"""
from math import sin,cos,pi,sqrt,floor,atan
from random import Random
from district import damage_rng
import geo
from geo import box,poly,rod,material,group

Z=-.15
# x,y, distance along street affected either side, relative displacement
EAST_WEST={
    0: ((0,31,1.),(-51,18,.58),(62,21,.77),(-80,10,.76)),
    80: ((3,26,.92),(-72,17,.46),(67,18,.32)),
    -80: ((-41,24,.83),(36,15,.4),(76,16,.85))}
NORTH_SOUTH={
    0: ((-32,24,.96),(18,19,.77),(60,18,.55)),
    80: ((-42,27,.87),(47,18,.35)),
    -80: ((31,29,.8),(-24,21,.42))}

def strength(u,peaks,grade):
    # Relatively short patches in minor mode, linked zones in major mode.
    if not grade:return 0.
    reach=(0,.58,.84,1)[grade]
    amp=(0,.16,.54,1)[grade]
    return max(weight*max(0,1-((u-center)/(radius*reach))**2)**2
               for center,radius,weight in peaks)*amp


def intersection(verts,edge):
    x,y=edge[0][:2]
    dx,dy=edge[1][0]-x,edge[1][1]-y
    result=[]
    a,b=verts[-1]
    prev=dx*(b-y)-dy*(a-x)
    for c,d in verts:
        here=dx*(d-y)-dy*(c-x)
        if (prev>0)!=(here>0):
            t=prev/(prev-here)
            result.append((a+t*(c-a),b+t*(d-b)))
        if here>0:result.append((c,d))
        a,b,prev=c,d,here
    return result


def cross(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def height(p,t):
    a,b,c=t
    return (a[2]*cross(b,c,p)+b[2]*cross(c,a,p)+c[2]*cross(a,b,p))/cross(a,b,c)


def chip(p,r,s,m):
    """Irregular asphalt fragment resting on a point sampled on the pavement."""
    x,y,z=p
    theta=r.random()*6.28
    verts=[]
    for j in range(5):
        t=theta+j*1.256
        k=r.uniform(.59,1.16)*s
        verts.append((x+cos(t)*k,y+sin(t)*k,z-r.uniform(.12,.36)*s))
    verts.extend((x+(u-x)*.87,y+(v-y)*.87,z+r.uniform(.09,.57)*s) for u,v,w in verts[:])
    poly(verts,[(4,3,2,1,0),(5,6,7,8,9)]+[(i,(i+1)%5,(i+1)%5+5,i+5) for i in range(5)],m)


class Pavement:
    def __init__(self,grade):
        self.grade=grade
        self.cells={}
        self.gravel=damage_rng(713388)
        self.scree=damage_rng(746112)
        self.soil=damage_rng(2711)
        self.bank={}
        material('base rock','#928470',rough=.95,noise=.88,scale=17)
        material('cut asphalt','#363532',rough=.91,noise=.95,scale=29)
        material('silt','#98724F',rough=.96,noise=.96,scale=4)
        material('buried fill','#64513E',rough=.97,noise=.94,scale=9)
        material('water main','#408C91',rough=.62,metal=.37,noise=.61,scale=11)
        with group('Faulted carriageways'):
            # A deep datum that cannot cover even the most depressed roadway.
            box((0,0,-3.88),(172,172,.34),'buried fill')
            for y,peaks in EAST_WEST.items():
                self.strip(False,y,-86,86,peaks)
            for x,peaks in NORTH_SOUTH.items():
                for lo,hi in ((-74,-6),(6,74)):
                    self.strip(True,x,lo,hi,peaks)
            # Trace secondary failures after the entire road surface is indexed.
            self.splays()
        if grade>=2:
            with group('Exposed utilities'):
                self.mains(0,0,False)
                self.mains(-32,0,True)
                if grade>2:
                    self.mains(3,80,False)
                    self.mains(-42,80,True)

    def mains(self,u,offset,vertical):
        # Cross the opening transversely with the ends embedded in the banks.
        d=(.0,.0,.48,.71)[self.grade]
        def p(x,y,z):
            return (offset-y,u+x,z) if vertical else (u+x,offset+y,z)
        def pipe(x,y0,y1,h,k,r,m):
            rod(p(x,y0,-d+h),p(x,y1,-d+k),r,m,n=14)
        pipe(.32,-5,5,.02,-.14,.204,'water main')
        for y in (-1.16,.01,1.16):
            pipe(.32,y-.07,y+.07,-.06-y*.016,-.06-y*.016,.238,'steel')
        pipe(-.51,-5,-.23,.11,.29,.107,'#985633')
        pipe(-.51,.23,5,.103,-.16,.107,'#985633')
        pipe(-.51,-.24,-.215,.29,.293,.079,'black')
        pipe(-.51,.216,.24,.103,.103,.079,'black')
        for i in range(4):
            a=p(-.98+i*.036,-3.4,-d+.17)
            for j in range(1,13):
                q=p(-.98+i*.036+j*.014,-3.4+j*.57,-d+.17-(.19+.102*i)*sin(j*pi/12))
                rod(a,q,.024,'black',n=6)
                a=q

    @staticmethod
    def keys(points):
        xs,ys=zip(*(p[:2] for p in points))
        return [(i,j) for i in range(floor(min(xs)/3),floor(max(xs)/3)+1)
                for j in range(floor(min(ys)/3),floor(max(ys)/3)+1)]

    def register(self,triangle):
        for key in self.keys(triangle):
            self.cells.setdefault(key,[]).append(triangle)

    def ground(self,x,y):
        for tri in self.cells.get((floor(x/3),floor(y/3)),()):
            if all(cross(tri[i-1],tri[i],(x,y))>=-.0001 for i in range(3)):
                return height((x,y),tri)
        # Points near narrow seams rest on their nearest edge, never on
        # the undeformed road datum suspended above a sunken shoulder.
        candidates=[q for tri in self.cells.get((floor(x/3),floor(y/3)),()) for q in tri]
        return min(candidates,key=lambda p:(x-p[0])**2+(y-p[1])**2)[2] if candidates else Z

    def mark(self,outline,m,lift=.007):
        # Clip markings in district coordinates, then lift to each actual plate.
        coords=[tuple(geo.point((x,y,0)))[:2] for x,y in outline]
        # Draw in world space after transforming out of the avenue's local frame.
        inv=geo.M.inverted()
        from mathutils import Vector
        for t in set(tri for k in self.keys(coords) for tri in self.cells.get(k,())):
            clipped=coords
            for i in range(3):
                clipped=intersection(clipped,(t[i-1],t[i]))
                if len(clipped)<3:break
            for j in range(2,len(clipped)):
                v=[clipped[0],clipped[j-1],clipped[j]]
                if abs(cross(*v))<.000001:continue
                poly([inv@Vector((x,y,height((x,y),t)+lift)) for x,y in v],[(0,1,2)],m)

    def splays(self):
        """Tapered branch cracks and lobes of ejected sediment on the actual plates."""
        material('fissure','#171513',rough=1)
        material('ejecta','#b29874',rough=.98,noise=.89,scale=26)
        for vertical,streets in enumerate((EAST_WEST,NORTH_SOUTH)):
            for offset,peaks in streets.items():
                for center,radius,weight in peaks:
                    def xy(u,v):
                        return (offset-v,u) if vertical else (u,offset+v)
                    for j in range(6):
                        r=damage_rng(70261+center*203+offset*31+vertical*71+j)
                        side=(-1,1)[j%2]
                        u=center+radius*(j-2.5)*.19
                        e=strength(u,peaks,self.grade)
                        if e<.035:continue
                        v=1.73*sin((u+offset*.027)*.178)+.53*sin((u+offset*.027)*.42)
                        heading=r.choice([-1,1])
                        # The trace starts at the rupture, then runs obliquely
                        # out into one lane, branching again near its tip.
                        n=r.randint(12,24)
                        for k in range(n):
                            a=k/n
                            du=heading*r.uniform(.07,.51)
                            dv=side*(r.uniform(.05,.4) if a<.56 else r.uniform(-.19,.21))
                            if abs(v+dv)>5.21 or abs(u+du)>85:break
                            width=(.012+.059*e)*(1-a)**.63
                            def ribbon(w0,w1,m,lift):
                                scale=1/sqrt(du*du+dv*dv)
                                nx,ny=-dv*scale,du*scale
                                self.mark([xy(u-nx*w0,v-ny*w0),xy(u+du-nx*w1,v+dv-ny*w1),
                                           xy(u+du+nx*w1,v+dv+ny*w1),xy(u+nx*w0,v+ny*w0)],m,lift)
                            if j%3!=1 and k<n*.8:
                                w=(.05+.46*e)*(1-a)
                                ribbon(w*r.uniform(.53,1.8),w*r.uniform(.46,1.4),'ejecta',.012)
                            ribbon(width*1.28,width*r.uniform(.57,1.13),'fissure',.016)
                            if k%5==2:
                                self.mark([xy(u,v),xy(u+.023,v-.018*side),
                                           xy(u+du*2.4,v-.31*side)],'fissure',.015)
                            u+=du
                            v+=dv

    def strip(self,vertical,offset,lo,hi,peaks):
        r=Random(317+5*offset+lo)
        debris=self.gravel
        tilt=damage_rng(211+offset*39+lo)
        def point(u,v,h):
            return (offset-v,u,Z+h) if vertical else (u,offset+v,Z+h)
        u=lo
        previous=None
        while True:
            e=strength(u,peaks,self.grade)*min(1,(u-lo)*.28,(hi-u)*.28)
            if e<.005:e=0
            # Fault drifts across the lane line. The opening tapers at both ends.
            t=u+offset*.027
            axis=1.73*sin(t*.178)+.53*sin(t*.42)+r.uniform(-.39,.39)
            if abs(offset)<1 and not vertical and abs(u)<3:axis*=.33
            if vertical and offset==0 and abs(u+32)<3:axis*=.3
            axis=max(-2.33,min(2.33,axis))
            tear=e*(.19+1.64*e)*r.uniform(.66,1.21)
            if abs(offset)<1 and e>.92:tear=max(tear,1.59)
            low=-.34-2.27*e+r.uniform(-.16,.16)*e
            column={}
            for side in (-1,1):
                edge=side*min(4.82,side*axis+tear*r.uniform(.79,1.12))
                heave=.89*side*sin(.31*t+.97)+.29*sin(.51*t-.23)+r.uniform(-.28,.28)
                lip=e*(heave-.36)*min(1,2.35*e+.12)
                if e>.7 and side==1:lip=max(lip,e*.48)
                if e>.8 and side==-1:lip=min(lip,-e*.48)
                mid=edge+(side*5.5-edge)*r.uniform(.34,.68)
                verts=[point(u,side*6,0),point(u,side*5.27,e*.068*sin(t)),
                       point(u+r.uniform(-.32,.32),mid,e*(heave*.31-.11)),point(u,edge,lip)]
                column[side]=verts
                column[side*2]=point(u,edge,low+.59*e)
            column[0]=point(u,axis,low)
            if previous:
                old,prior=previous
                intensity=(e+prior)/2
                for side in (-1,1):
                    for j in range(3):
                        a,b=old[side][j:j+2]
                        d,c=column[side][j:j+2]
                        quad=[a,d,c,b] if side==-1 else [b,c,d,a]
                        # Split along an oblique diagonal instead of tiling both banks
                        # with identical rectangular panels. Avoid folded shoulders.
                        if cross(quad[0],quad[1],quad[2])<=0 or cross(quad[0],quad[2],quad[3])<=0:
                            quad=quad[1:]+quad[:1]
                        self.plate(quad,intensity,j,tilt)
                    if intensity:
                        # Revealed soil behind the torn asphalt lip.
                        a,b=old[side][-1],column[side][-1]
                        # Recess the soil face below the asphalt so the cut edges
                        # remain visible, including a chipped granular course.
                        a,b=[(x,y,z-.36) for x,y,z in (a,b)]
                        c,d=old[side*2],column[side*2]
                        poly([a,b,d,c],[(0,1,2,3)],'buried fill')
                        if prior and e:
                            poly([c,d,column[0],old[0]],[(0,1,2),(0,2,3)],'silt')
                        elif prior:poly([c,d,old[0]],[(0,1,2)],'silt')
                        else:poly([c,d,column[0]],[(0,1,2)],'silt')
                        if min(prior,e)>.24:
                            self.slump(a,b,c,d,old[0],column[0],intensity)
                        if e>.06:
                            for k in range(int(14*e)+1):
                                f=debris.random()
                                chip(tuple(v*f+w*(1-f) for v,w in zip(d,column[0])),
                                     debris,debris.uniform(.07,.35)*sqrt(e),debris.choice(['base rock','tarmac','silt']))
            previous=(column,e)
            if u==hi:break
            step=r.uniform(.71,1.83) if strength(u,peaks,3)>.001 else 3.1
            u=min(hi,u+step)
            if hi-u<.28:u=hi

    def slump(self,a,b,c,d,axis0,axis1,e):
        """Scalloped soil banks with large, detached pieces of the wearing course."""
        r=self.soil
        # Travel from the road lip to the centre of the depression. The blocks
        # that fell farthest are low and partly buried by the next failure.
        def mix(p,q,t):
            return tuple(x+(y-x)*t for x,y in zip(p,q))
        def shelf(top,foot,mid):
            k=r.uniform(.37,1.03)
            x,y,z=mix(foot,mid,k)
            return (x,y,max(z,top[2]-r.uniform(.29,1.36)*e))
        # Each station gets one shared profile on either side.
        def section(top,foot,mid):
            if top not in self.bank:self.bank[top]=shelf(top,foot,mid)
            return self.bank[top]
        h=section(a,c,axis0)
        j=section(b,d,axis1)
        poly([a,b,j,h,axis0,axis1],[(0,1,2),(2,3,0),(3,2,4),(4,2,5)],'silt')
        for _ in range(int(37*e)):
            u=r.random()
            p=mix(mix(a,b,u),mix(h,j,u),r.random())
            chip(p,r,r.uniform(.048,.38)*e,r.choice(['base rock','silt','silt','buried fill','cut asphalt']))
        if r.random()>.82*e:return
        # Broken asphalt rafts lean into the hole at different angles.
        pts=[]
        for u,t in ((.03,.04),(.89,.03),(.98,.66),(.58,1.04),(.11,.91)):
            x,y,z=mix(mix(a,b,u),mix(h,j,u),t*r.uniform(.69,1.31))
            pts.append((x,y,z+.27+r.uniform(-.12,.15)))
        for drop,m in ((.16,'tarmac'),(.24,'base rock')):
            below=[(x,y,z-drop) for x,y,z in pts]
            poly(pts+below,[(0,1,2),(0,2,3),(0,3,4)]+[(i,i+5,(i+1)%5+5,(i+1)%5) for i in range(5)],m)
            pts=below

    def plate(self,q,intensity,row,tilt):
        # Draw from a fixed stream per potential plate, including intact
        # stations, so changing severity never relocates the failure.
        r=Random(tilt.getrandbits(32))
        f=max(0,(intensity-r.uniform(.12,.47)))*(0,.47,1.34)[row]
        if f and r.random()<.68:
            if r.random()<.5 and all(cross(q[k-1],q[k],q[(k+1)%4])>0 for k in range(4)):
                q=q[1:]+q[:1]
            for i in (1,2):
                self.fragment([q[0],q[i],q[i+1]],f,r)
        else:
            self.fragment(q,f,r)

    def fragment(self,q,f,r):
        n=len(q)
        faces=[(0,i-1,i) for i in range(2,n)]
        assert all(cross(q[i],q[j],q[k])>0 for i,j,k in faces),q
        if f:
            # A connected shoulder, torn middle strip, individually rotated lip plates.
            cx,cy=(sum(p[i] for p in q)/n for i in range(2))
            gap=r.uniform(.023,.162)*f
            pitch=r.uniform(-.42,.42)*f
            bank=r.uniform(-.42,.42)*f
            dz=r.uniform(-.27,.23)*f
            # Cohesive underlayer visible in seams between tilted panels.
            poly([(x,y,z-.46-1.37*f) for x,y,z in q],faces,'buried fill')
            q=[(x+(cx-x)*gap,y+(cy-y)*gap,z+dz+pitch*(cx-x)+bank*(cy-y)) for x,y,z in q]
        poly(q,faces,'tarmac')
        for idx in faces:
            tri=tuple(q[j] for j in idx)
            self.register(tri)
            # Intermittent silt wash over failed edges and portions of the
            # lane markings. Use a separate seed to leave panel layout stable.
            if f>.25 and self.scree.random()<f*.49:
                x0,y0,z0=tri[0]
                wash=[(x0,y0,z0+.024)]
                for k in range(9):
                    a=k/8
                    depth=self.scree.uniform(.31,.95)
                    wash.append(tuple((1-depth)*v+depth*(a*w+(1-a)*u)
                                      for v,w,u in zip(tri[0],tri[2],tri[1])))
                wash=[(x,y,z+self.scree.uniform(.011,.032)) for x,y,z in wash]
                poly(wash,[(0,k,k+1) for k in range(1,9)],'silt')
            if f>.05:
                for _ in range(int(r.random()*f*13)):
                    a,b=r.random(),r.random()
                    if a+b>1:a,b=1-a,1-b
                    p=tuple(a*x+b*y+(1-a-b)*z for x,y,z in zip(*tri))
                    chip(p,r,r.uniform(.035,.218)*sqrt(f),r.choice(['tarmac','base rock','cut asphalt','silt']))
        # Asphalt, aggregate course and retaining fill. Vertical sides are visible
        # in the gaps, so the plates read as thick sections from ground level.
        for drop,m in ((.152,'cut asphalt'),(.249,'base rock'),(3.48,'buried fill')):
            base=[(x,y,z-drop) for x,y,z in q]
            poly(q+base,[(i,i+n,(i+1)%n+n,(i+1)%n) for i in range(n)],m)
            q=base

    def influence(self,x,y):
        """Localized strength at a world XY position on either sidewalk."""
        ax=min(NORTH_SOUTH,key=lambda key:abs(key-x))
        ay=min(EAST_WEST,key=lambda key:abs(key-y))
        return max(max(0,min(1,(10-abs(ax-x))/2))*strength(y,NORTH_SOUTH[ax],self.grade),
                   max(0,min(1,(10-abs(ay-y))/2))*strength(x,EAST_WEST[ay],self.grade))

    def local(self,x,y):
        p=geo.point((x,y,0))
        return self.influence(p.x,p.y)

    def vehicle(self,model=0):
        from vehicles import FLEET
        def ground(x,y):
            p=geo.point((x,y,0))
            return self.ground(p.x,p.y)-Z
        slope,bank,dz=FLEET[model].fit(ground)
        return geo.frame((0,0,dz),rot=(atan(bank),-atan(slope),0))

    def hardware(self):
        """Snap an iron cover to its section of pavement."""
        p=geo.point((0,0,0))
        return self.ground(p.x,p.y)-Z

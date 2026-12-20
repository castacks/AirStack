"""Sparse, wind- and grade-biased surface fire for a static aftermath.

Flame fronts grow from failed openings and the edges of consumed houses. They
do not trace links between buildings. Airborne ignitions may start a separate
patch beyond a firebreak. A one-metre lattice is allocated only where reached.
All scores are visual controls, not temperatures, spread rates or times.
"""
from heapq import heappush, heappop
from math import atan2, ceil, cos, floor, hypot, sin
from random import Random

from fire_fuels import Fuels
from fire_spread import footprint


def prepare(plan,surface=None):
    if '_fire_ground' in plan:return plan['_fire_ground']
    return Front(plan,surface)


_STEPS=[(i,j,hypot(i,j)) for i in (-1,0,1) for j in (-1,0,1) if i or j]


class Front:
    def __init__(self,plan,surface):
        self.sites={b['id']:b for b in plan['buildings']}
        self.regional={k for k,b in self.sites.items()
                       if (b.get('fire_damage') or {}).get('region_model')==1
                       and not b['fire_damage'].get('burnout')}
        self.boxes={k:footprint(b) for k,b in self.sites.items()}
        self.fuels=Fuels(plan,self.boxes)
        self.seed=plan['seed']
        if surface is None and plan.get('terrain',{}).get('terms'):
            from terrain import natural
            surface=lambda x,y:natural(plan['terrain'],x,y)
        self.surface=surface
        self.values={}
        self.active=set()
        self.ready=False

    def _planned(self):
        """Standalone sampler or old plan without measured apertures."""
        for uid,b in sorted(self.sites.items()):
            fire=b.get('fire_damage')
            if not fire:continue
            x,y,((u,v),_),(w,d)=self.boxes[uid]
            X,Y,z=b['origin']
            if not fire.get('burnout') and 'local_focus' in fire:
                px,py=fire['local_focus']
                x,y=X+u*px-v*py,Y+v*px+u*py
                nx,ny=fire.get('normal',(0,-1))
                u,v=u*nx-v*ny,v*nx+u*ny
                w,d=0.,1.4
            angle=fire['direction']
            yield x,y,z+1.8,u,v,w,d,fire['strength'],cos(angle),sin(angle),uid

    def ignite(self,sources):
        """Maximum remaining spread budget wins. Ties use the source id."""
        if self.ready:return
        queue=[]
        budget={}
        wind={}
        samples={}
        def sample(x,y):
            key=x,y
            if key not in samples:
                fuel=self.fuels.sample(x,y)
                z=self.surface(x,y) if self.surface and fuel else 0.
                samples[key]=fuel,z
            return samples[key]
        def offer(x,y,power,uid,angle):
            if power<.025:return
            key=x,y
            if key in budget and (-power,uid)>=budget[key][:2]:return
            budget[key]=-power,uid,angle
            heappush(queue,(-power,uid,x,y))
        def priority(source):
            X,Y,Z,c,s,w,d,power,u,v,uid=source
            height=Z-self.sites[uid]['origin'][2]
            return uid,-power/max(1.,height*.38),Z,X,Y,c,s
        spotted=set()
        for X,Y,Z,c,s,w,d,power,u,v,uid in sorted(sources,key=priority):
            fire=self.sites[uid]['fire_damage']
            wind[uid]=u,v
            # Even if a parent falls outside a cropped scene, the recipient
            # retains its own ignition type, source geometry and local seed.
            if power<.46:continue
            pad=self.sites[uid]['origin'][2]
            regional=uid in self.regional
            def scale(z):
                if w:return 1.
                ground=z if regional and self.surface else pad
                return .76/max(1.,(Z-ground)*.38)
            if fire.get('transfer')=='ember' and uid not in spotted:
                # The airborne transfer is already recorded at its receiving
                # structure. Give the whole building one set of probes from
                # the strongest vent, regardless of how many bays failed.
                spotted.add(uid)
                rng=Random(f'spot/{self.seed}/{uid}')
                for _ in range(5):
                    a,b=rng.uniform(-5.,9.),rng.uniform(-7.,7.)
                    x,y=round(X+u*a-v*b),round(Y+v*a+u*b)
                    fuel,z=sample(x,y)
                    if fuel>.52:
                        strength=power*scale(z)/.76 if regional else power
                        offer(x,y,.39*strength,uid,atan2(-v,-u))
            # A facade emits outwards from its measured vent span. A consumed
            # house can start flames anywhere along its original perimeter.
            sides=[(c,s,w,d)]
            if w:sides.extend(((-c,-s,w,d),(-s,c,d,w),(s,-c,d,w)))
            for nx,ny,offset,half in sides:
                n=ceil(2*half)
                for j in range(n+1):
                    side=half*(2*j/max(1,n)-1)
                    x=round(X+nx*(offset+1.)-ny*side)
                    y=round(Y+ny*(offset+1.)+nx*side)
                    fuel,z=sample(x,y)
                    factor=scale(z)
                    if fuel*power*factor<.195:continue
                    offer(x,y,factor*power*(.78+.22*min(1.,fuel)),uid,atan2(-ny,-nx))

        while queue:
            cost,uid,x,y=heappop(queue)
            if budget[x,y][:2]!=(cost,uid):continue
            _,z=sample(x,y)
            u,v=wind[uid]
            for dx,dy,distance in _STEPS:
                X,Y=x+dx,y+dy
                fuel,h=sample(X,Y)
                if fuel<.21:continue
                # Never take a diagonal shortcut through a sealed corner.
                if dx and dy and (not sample(X,y)[0] or not sample(x,Y)[0]):continue
                along=(u*dx+v*dy)/distance
                grade=max(-.35,min(.35,(h-z)/distance))
                effort=distance*(1.-.45*along)*(1.-.83*grade)
                loss=effort/(21.*fuel**1.24)
                offer(X,Y,-cost-loss,uid,atan2(-dy,-dx))
        for (x,y),(cost,uid,angle) in budget.items():
            fuel,z=sample(x,y)
            # Dry pockets sustain strong consumption behind the advancing edge.
            # Moist patches and the last metres of travel stay partially green.
            score=min(1.,(-cost)**.53*(.67+.44*min(1.25,fuel)))
            self.values[x,y]=score,uid,angle,z
            self.active.add((floor(x/24),floor(y/24)))
        self.ready=True


def exposure(index,x,y,h):
    """Bilinear heat for lawns, fences and crowns. Keep dominant provenance."""
    if not index.ready:index.ignite(index._planned())
    i,j=floor(x),floor(y)
    u,v=x-i,y-j
    best=None
    total=0.
    for key,weight in (((i,j),(1-u)*(1-v)),((i+1,j),u*(1-v)),
                       ((i,j+1),(1-u)*v),((i+1,j+1),u*v)):
        hit=index.values.get(key)
        if hit is None or not weight:continue
        heat,uid,angle,z=hit
        value=weight*heat/(1+.14*max(0.,h-z-1.25))
        total+=value
        if not best or value>best[0]:best=value,uid,angle
    if total>.045 and index.fuels.sample(x,y):
        return total,best[1],best[2]

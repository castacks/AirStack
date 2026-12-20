"""Shared plan and ground-fire fuel samples, in world metres.

Dryness is a seeded proxy for moisture, not a measured fuel map. The rectangular
masks use the dimensions of the library's drives, forecourts and service lanes.
Blender augments them with the actual fence runs, pools and plant locations.
"""
from collections import defaultdict
from math import cos, sin, floor, hypot, pi
from random import Random

from suburb_homes import DRIVES, frontage
from suburb_failure import FRONT


# These broad moisture bands also drive the undamaged turf shader.
DRYNESS_OFFSET = .67
DRYNESS_WAVES = ((.20,.153,-.081,1.),(.18,.098,.24,-2.))


def dryness_phase(seed):
    return Random(f"fire/fuel/{seed}").uniform(-pi,pi)


class Fuels:
    def __init__(self,plan,boxes):
        self.urban=plan.get('locality')=='urban'
        self.rects=defaultdict(list)
        self.phase=dryness_phase(plan['seed'])
        self.half_w=plan.get('width',float('inf'))*.5
        self.half_d=plan.get('depth',float('inf'))*.5
        for uid,(x,y,((c,s),_),(w,d)) in boxes.items():
            self.add(x,y,c,s,w,d,0.)
        for road in plan.get('roads',()):
            if 'pts' in road:
                pts=road['pts']
                # The road and its paved walk interrupt fine fuels.
                reach=road['width']*.5+(3. if 'id' in road else 0.)
            else:
                u,v=40*cos(road['angle']),40*sin(road['angle'])
                pts=[(road['x']-u,road['y']-v),(road['x']+u,road['y']+v)]
                reach=10.
            for (x,y),(X,Y) in zip(pts,pts[1:]):
                dx,dy=X-x,Y-y
                length=hypot(dx,dy)
                if length:self.add((x+X)*.5,(y+Y)*.5,dx/length,dy/length,
                                   .5*length+.25,reach,0.)
        if self.urban:
            # Downtown blocks are sealed except for known vegetated areas.
            for block in plan.get('blocks',()):
                if block['park']:self.add(block['x'],block['y'],1.,0.,27.,27.,.94)
        for b in plan['buildings']:
            if b.get('lot'):self._lot(b)

    def add(self,x,y,c,s,w,d,fuel):
        rx,ry=abs(c)*w+abs(s)*d,abs(s)*w+abs(c)*d
        mask=x,y,c,s,w,d,fuel
        for i in range(floor((x-rx)/16),floor((x+rx)/16)+1):
            for j in range(floor((y-ry)/16),floor((y+ry)/16)+1):
                self.rects[i,j].append(mask)

    def _lot(self,b):
        lot=b['lot']
        seed,w,d=lot['seed'],lot['w'],lot['d']
        kind=b['kind']
        X,Y,_=b['origin']
        c,s=cos(b['yaw']),sin(b['yaw'])
        def hard(x,y,width,depth):
            self.add(X+c*x-s*y,Y+s*x+c*y,c,s,.5*width,.5*depth,0.)
        if kind in DRIVES:
            walk,drive=frontage(kind,seed)
            h=lot['setback']
            hard(drive,h*.5,DRIVES[kind],h)
            hard(walk,(h-1.36)*.5,1.21,h-1.36)
        elif kind in ('terrace','apartments'):
            side=Random(f"access/{seed}").choice((-1,1))
            access=4.3 if kind=='terrace' else 6.
            hard(side*(w*.5-access*.5-.6),(d-7)*.5,access,d-7.)
            hard(0,d-6.83,w-1.14,11.32)
        else:
            hard(-w*.5+5.5,(d-1)*.5,6.2,d-1.)
            hard(3.1,(FRONT+1.9)*.5,w-11,FRONT-1.9)
            if kind=='school':hard(3.3,d-10.96,33.,18.6)

    def sample(self,x,y):
        """Zero on barriers. Values above one are woody or dense linear fuels."""
        if abs(x)>self.half_w or abs(y)>self.half_d:return 0.
        bed=0. if self.urban else .94
        for X,Y,c,s,w,d,fuel in self.rects.get((floor(x/16),floor(y/16)),()):
            a,b=x-X,y-Y
            if abs(c*a+s*b)>w or abs(c*b-s*a)>d:continue
            if fuel==0:return 0.
            bed=max(bed,fuel)
        if not bed:return 0.
        p=self.phase
        # Broad irrigated / dry patches and finer variation within a patch.
        dry=DRYNESS_OFFSET
        for amplitude,k,l,factor in DRYNESS_WAVES:
            dry+=amplitude*sin(x*k+y*l+factor*p)
        dry+=.11*sin(.47*y+.51*x+p)*cos(.29*x-.63*y)
        if bed>1.:return bed*(.87+.26*dry)
        return min(1.,max(.07,bed*dry))

"""Parcel planning on the project's curving suburban street graph. Units are metres."""
from collections import defaultdict, Counter
from math import hypot, atan2, cos, sin, floor, ceil, pi
from random import Random
import json
from pathlib import Path
import suburb_net as sn
from parcel_catalog import DesignPool

NAMES = ('suburban-01','suburban-02','suburban-03')
SEEDS = (137, 58, 321)
PARKS = ('metropolitan',None,'sports')
# Width, depth, setback. A lot includes its own landscaped margins.
SIZES = {
    'cottage': (18.2,31,6.2), 'colonial': (21,35,7.8), 'duplex': (22,34,6.8),
    'ranch': (24,35,8), 'estate': (33,45,11), 'terrace': (32,33,0),
    'apartments': (49,46,0), 'market': (65,55,0), 'clinic': (46,46,0),
    'diner': (38,39,0), 'school': (92,73,0), 'workshop': (47,46,0)}
HOMES = tuple(SIZES)[:5]
BUSINESS = tuple(SIZES)[7:]


def network(i):
    cfg=dict(collectors=(3,4,3)[i],collector_wander=(.21,.165,.25)[i],
             park_enable=bool(PARKS[i]),park_size_m=(140,140 if i==0 else 60),
             park_pad_m=14.,park_ring_offset_m=11.,park_margin_m=78.,
             min_gap_m=(95,88,104)[i],dead_end_target=(.16,.095,.21)[i],
             undeveloped_share=0, block_area_target_m2=(32000,26000,38500)[i],
             loop_attempts=125,lollipop_attempts=350)
    net,_,info=sn.generate(1000,1000,Random(SEEDS[i]),cfg)
    roads=[]
    for e in net.edges.values():
        if e.road_class=='boundary':continue
        tips=[net.nodes[j].road_degree(net)==1 and max(map(abs,net.nodes[j].p))<499 for j in (e.a,e.b)]
        roads.append(dict(id=e.id,pts=e.pts,kind=e.road_class,width=e.width_m,
                          ends=tips,length=e.length,street=e.street_id))
    reserve=info['park']
    park=[*reserve['center'],*reserve['size'],PARKS[i]] if reserve else []
    return dict(index=i,name=NAMES[i],seed=SEEDS[i],roads=roads,park=park)

def rect(x,y,a,w,d):
    u,v=cos(a),sin(a)
    return (x,y,u,v,w/2,d/2)

def corners(r):
    x,y,u,v,w,d=r
    return [(x+u*s*w-v*t*d,y+v*s*w+u*t*d) for s,t in ((-1,-1),(1,-1),(1,1),(-1,1))]

def intersects(a,b):
    x,y,u,v,w,d=a
    X,Y,U,V,W,D=b
    dx,dy=X-x,Y-y
    c,s=abs(u*U+v*V),abs(u*V-v*U)
    return (abs(dx*u+dy*v)<w+W*c+D*s and abs(dy*u-dx*v)<d+W*s+D*c
            and abs(dx*U+dy*V)<W+w*c+d*s and abs(dy*U-dx*V)<D+w*s+d*c)


class Space:
    def __init__(self):
        self.cells=defaultdict(list)

    def nearby(self,r):
        x,y,u,v,w,d=r
        a,b=abs(u)*w+abs(v)*d,abs(v)*w+abs(u)*d
        for i in range(floor((x-a)/40),floor((x+a)/40)+1):
            for j in range(floor((y-b)/40),floor((y+b)/40)+1):
                yield self.cells[i,j]

    def add(self,r):
        for cell in self.nearby(r):cell.append(r)

    def free(self,r):
        return not any(intersects(r,q) for cell in self.nearby(r) for q in cell)


def exclusion(plan):
    space=Space()
    if plan['park']:
        x,y,w,d,_=plan['park']
        space.add(rect(x,y,0,w+12,d+12))
    for road in plan['roads']:
        pts=road['pts']
        for (x,y),(X,Y) in zip(pts,pts[1:]):
            space.add(rect((x+X)/2,(y+Y)/2,atan2(Y-y,X-x),
                           hypot(Y-y,X-x)+.04,road['width']+6.05))
        for tip,p in zip(road['ends'],(pts[0],pts[-1])):
            if tip:space.add(rect(*p,0,33,33))
    return space


def pose(road,s):
    pts=road['pts']
    x,y=sn.point_at(pts,s)
    a,b=sn.point_at(pts,s-3)
    c,d=sn.point_at(pts,s+3)
    return x,y,atan2(d-b,c-a)


def lot_rect(p):
    x,y,a,d=p['x'],p['y'],p['angle'],p['d']
    return rect(x-sin(a)*d/2,y+cos(a)*d/2,a,p['w'],d)


def populate(plan,level=None):
    i,roads=plan['index'],plan['roads']
    space=exclusion(plan)
    lots=[]
    rng=Random(plan['seed']*11)
    designs=DesignPool(i+1,plan['seed'])
    # Locate a pair of activity centres on different sections of the collector system.
    hubs=[]
    for tx,ty in [((118,70),(-96,-86),(45,112))[i],((-245,250),(282,172),(294,-247))[i]]:
        candidates=[pose(r,r['length']/2)[:2] for r in roads if r['kind']=='collector' and r['length']>70]
        hubs.append(min(candidates,key=lambda p:hypot(tx-p[0],ty-p[1])))
    plan['hubs']=hubs
    def radius(x,y):
        return min(hypot(x-X,y-Y)*(1+j*.59) for j,(X,Y) in enumerate(hubs))
    def attempt(road,s,side,kind):
        x,y,a=pose(road,s)
        w,d,setback=SIZES[kind]
        if side<0:a+=pi
        # Move the whole frontage outwards where the street bows into the parcel.
        N=(-sin(a),cos(a))
        verge=road['width']/2+3.14
        bend=max((sn.point_at(road['pts'],s+w*t)[0]-x)*N[0]+
                 (sn.point_at(road['pts'],s+w*t)[1]-y)*N[1] for t in (-.53,-.26,0,.26,.53))
        if bend>3.5:return False
        for clearance in (.12,1.45,3.1):
            gap=verge+bend+clearance
            p=dict(kind=kind,x=x+gap*N[0],y=y+gap*N[1],angle=a,w=w,d=d,
                   setback=setback,s=s,side=side,road=road['id'])
            r=lot_rect(p)
            if max(abs(t) for v in corners(r) for t in v)>499.8:return False
            if space.free(r):break
        else:return False
        idx=len(lots)
        # Independent streams keep lots, furnishing and shaking reproducible in a paired scene.
        p['seed']=designs.take(kind)
        p['id']=f'S{i+1:02}-{idx+1:04d}'
        lots.append(p)
        space.add(r)
        return True

    def score(road):
        p=pose(road,road['length']/2)
        return radius(*p[:2])*.67+min(radius(*q) for q in road['pts'])*.33
    ordered=sorted(roads,key=score)
    # Large uses claim frontage first. The school sits just off the busiest strip.
    for r in sorted(ordered,key=lambda r:abs(score(r)-224)+(r['kind']!='local')*70):
        if r['length']>=120 and any(attempt(r,r['length']*t,k,'school')
                                 for t in (.5,.42,.58) for k in (1,-1)):break
    mix=['market','clinic','diner','market','diner','clinic','workshop','diner','market','clinic','workshop','diner','clinic','market','workshop','diner','clinic','diner']
    target=(12,18,10)[i]
    filled=0
    for r in sorted(ordered,key=lambda r:score(r)+108*(r['kind']!='collector')):
        if r['kind']=='cul_de_sac':continue
        for side in rng.sample([-1,1],2):
            s=13
            while s<r['length']-30 and filled<target:
                k=mix[filled]
                w=SIZES[k][0]
                if s+w>r['length']-12:break
                if attempt(r,s+w/2,side,k):
                    filled+=1
                    s+=w+2
                else:s+=6
    for r in ordered:
        for side in (1,-1):
            s=18 if r['ends'][0] else 11
            end=r['length']-(18 if r['ends'][1] else 11)
            style=rng.random()
            while s+18<end:
                x,y,_=pose(r,s+13)
                t=radius(x,y)+rng.uniform(-38,42)
                if t<(226,292,175)[i]:
                    choices=['apartments','terrace','duplex','cottage']
                    if rng.random()>.42:choices.pop(0)
                    if rng.random()<.28:choices.remove('terrace')
                elif t<(390,425,324)[i]:
                    choices=['colonial','ranch','cottage'] if style<.65 else ['duplex','cottage']
                    if rng.random()<.33:choices.reverse()
                else:
                    choices=['estate','ranch','colonial'] if style<.65 else ['ranch','colonial']
                    if rng.random()<.38:choices.append('cottage')
                for kind in choices:
                    w=SIZES[kind][0]
                    if s+w<=end and attempt(r,s+w/2,side,kind):
                        s+=w+rng.uniform(.7,2.2 if t<360 else 6.8)
                        break
                else:s+=4
    plan['lots']=lots
    # Residual land becomes irregular stands of trees, preserving clearings and views.
    grove=[]
    for _ in range(775):
        x,y=rng.uniform(-497,497),rng.uniform(-497,497)
        for _ in range(rng.randrange(4,25)):
            a,b=rng.gauss(x,14),rng.gauss(y,14)
            scale=rng.uniform(.65,1.47)
            r=rect(a,b,0,5.2*scale,5.2*scale)
            if max(abs(a),abs(b))<497 and space.free(r):
                grove.append((a,b,scale,rng.randrange(20000)))
                space.add(r)
    plan['grove']=grove
    return set_level(plan,i+1 if level is None else level)


def set_level(data,level):
    if level not in range(4):raise ValueError(level)
    data['level']=level
    for idx,p in enumerate(data['lots']):
        rr=Random(data['seed']*12041+idx)
        # Preserve the damage stream of previously saved reference layouts.
        rr.randrange(24 if p['kind'] in HOMES else 10)
        x,y,road=pose(next(r for r in data['roads'] if r['id']==p['road']),p['s'])
        u=rr.random()-.12*sin(.018*x+.015*y)-.09*cos(.025*y-.01*x)
        p['grade']=0 if not level else 2 if u<(.012,.165,.57)[level-1] else int(u<(.205,.535,.92)[level-1])
    return data


def verify(plan):
    space=exclusion(plan)
    counts=Counter()
    for p in plan['lots']:
        r=lot_rect(p)
        assert space.free(r),p
        assert all(abs(v)<=500 for q in corners(r) for v in q)
        space.add(r)
        counts[p['kind']]+=1
    assert set(counts)==set(SIZES),counts
    print(plan['name'],len(plan['lots']),counts,len(plan['grove']),'trees outside lots')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('index',type=int,choices=range(3))
    parser.add_argument('output',type=Path)
    parser.add_argument('--roads',type=Path)
    args=parser.parse_args()
    plan=populate(json.loads(args.roads.read_text()) if args.roads else network(args.index))
    verify(plan)
    args.output.parent.mkdir(exist_ok=True,parents=True)
    args.output.write_text(json.dumps(plan,separators=(',',':')))

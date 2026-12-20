"""Static, seeded fire spread across the actual building inventory.

The cost of crossing a gap is expressed in equivalent metres of travel. It is
a visual design control, not a predicted time, temperature or rate of spread.
"""
from collections import defaultdict
from heapq import heappush, heappop
from math import ceil, cos, exp, floor, hypot, sin
from random import Random
import hazards
from fire_fuels import Fuels
from wind import bounds
from suburb_homes import ENVELOPE


def footprint(b):
    x0,x1,y0,y1=bounds(b)
    c,s=cos(b['yaw']),sin(b['yaw'])
    x,y=b['origin'][:2]
    return (x+c*(x0+x1)/2-s*(y0+y1)/2,y+s*(x0+x1)/2+c*(y0+y1)/2,
            ((c,s),(-s,c)),((x1-x0)/2,(y1-y0)/2))


def gap(a,b):
    """Separation of the two oriented envelopes on their wall normals."""
    dx,dy=a[0]-b[0],a[1]-b[1]
    def radius(box,u,v):
        return sum(w*abs(u*i+v*j) for (i,j),w in zip(box[2],box[3]))
    return max(0.,max(abs(dx*u+dy*v)-radius(a,u,v)-radius(b,u,v)
                      for u,v in a[2]+b[2]))


def _transfer(fuels,a,b,dx,dy,distance,along,space,rise):
    """Choose a plausible transmission path without assuming a burned strip.

    Short radiant transfer can cross non-fuels. Spotting is biased downwind.
    Only possible continuous fine fuel incurs a grade- and moisture-dependent
    travel cost. This coarse probe informs building arrivals. It never paints
    terrain, which is resolved from actual apertures during scene assembly.
    """
    candidates=[]
    down=max(0.,along)
    if space<11.+4.*down:
        candidates.append((.86+space*.018,'radiation'))
    if along>-.36 or space<19.:
        candidates.append((1.39-.41*down+.003*space,'ember'))
    if not fuels.urban and 0.<space<21.+11.*down:
        c,s=dx/distance,dy/distance
        def radius(box):
            return min(w/max(1.e-8,abs(c*u+s*v)) for (u,v),w in zip(box[2],box[3]))
        start=radius(a)
        length=distance-start-radius(b)
        n=max(1,ceil(length))
        amount=0.
        for i in range(n):
            d=start+length*(i+.5)/n
            fuel=fuels.sample(a[0]+c*d,a[1]+s*d)
            if fuel<.21:break
            amount+=fuel
        else:
            slope=max(-.3,min(.3,rise/max(3.,length)))
            candidates.append(((1.28-.61*amount/n)*(1.-.73*slope),'surface'))
    return min(candidates) if candidates else None


def prepare(d):
    sites={b['id']:b for b in d['buildings']}
    if not sites:return
    seed,level=d['seed'],d['level']
    span=min(900,d['width'],d['depth'])
    boxes={i:footprint(b) for i,b in sites.items()}
    fuels=Fuels(d,boxes)
    # Locate the primary ignition on a real structure, including small crops
    # where the mathematical centre might lie on a park or intersection.
    theta,_,phi,*_=hazards._pattern(seed,'fire')
    u,v=-.087*min(720,span),.056*min(720,span)*sin(phi)
    x,y=u*cos(theta)-v*sin(theta),u*sin(theta)+v*cos(theta)
    start=min(boxes,key=lambda i:(hypot(x-boxes[i][0],y-boxes[i][1]),i))
    budget=(0.,.044,.147,.312)[level]*max(180.,span)+(0.,8.,24.,39.)[level]
    budget*=.76 if d['locality']=='urban' else 1.12
    d["fire_region_model"]=1
    d['fire_spread']=dict(ignition=start,budget_m=budget,model=4)
    grid=defaultdict(list)
    fuel={}
    for i,box in boxes.items():
        grid[floor(box[0]/96),floor(box[1]/96)].append(i)
        b=sites[i]
        kind=b['kind']+' '+str(b['rule'].get('style',''))
        fuel[i]=hazards._exposure(kind,'fire')*Random(f'fuel/{seed}/{i}').uniform(.91,1.09)
    # One fixed graph across levels. The stronger events reach further along
    # exactly the same routes. Sorted tie breaks make parcel order irrelevant.
    arrivals={start:(0.,'')}
    transfer={start:'origin'}
    queue=[(0.,start)]
    while queue:
        cost,i=heappop(queue)
        if cost!=arrivals[i][0]:continue
        a=boxes[i]
        bearing=sites[i]['hazard']['direction']
        gx,gy=floor(a[0]/96),floor(a[1]/96)
        for k in range(gx-1,gx+2):
            for l in range(gy-1,gy+2):
                for j in grid.get((k,l),()):
                    if j==i:continue
                    other=boxes[j]
                    dx,dy=other[0]-a[0],other[1]-a[1]
                    distance=hypot(dx,dy)
                    if distance>96 or not distance:continue
                    along=(cos(bearing)*dx+sin(bearing)*dy)/distance
                    space=gap(a,other)
                    if space>26+19*max(0,along):continue
                    # Open ground and crosswind travel slow the advance.
                    run=(.46*distance+space*(.86+space*.017))*(1.12-.56*along)/fuel[j]
                    mode=_transfer(fuels,a,other,dx,dy,distance,along,space,
                                   sites[j]['origin'][2]-sites[i]['origin'][2])
                    if mode is None:continue
                    next_cost=cost+run*mode[0]
                    if next_cost>budget*1.6:continue
                    if (next_cost,i)<arrivals.get(j,(float('inf'),'')):
                        arrivals[j]=(next_cost,i)
                        transfer[j]=mode[1]
                        heappush(queue,(next_cost,j))
    for i,b in sites.items():
        h=b['hazard']
        b.pop('fire_damage',None)
        h.setdefault('potential',h['heat'])
        cost,parent=arrivals.get(i,(None,None))
        heat=0 if cost is None else min(1.,(.0,.54,.87,1.19)[level]*exp(-cost/budget))
        grade=hazards.damage_grade(heat)
        h.update(grade=grade,heat=heat,intensity=heat,spread_cost_m=cost)
        b['grade']=grade
        if not grade:continue
        x0,x1,y0,y1=bounds(b)
        rng=Random(f'fire-focus/{seed}/{i}')
        fx=rng.uniform(x0*.7+x1*.3,x0*.3+x1*.7)
        fy=y0
        side=(0,-1)
        if not parent:
            # Sample an interior origin across the building's perimeter.
            # Blender snaps it to a real aperture and a seeded storey.
            side=rng.choices([(0,-1),(0,1),(-1,0),(1,0)],
                             weights=[x1-x0,x1-x0,y1-y0,y1-y0])[0]
            if side[0]:
                fx=x0 if side[0]<0 else x1
                fy=y0+(y1-y0)*rng.uniform(.12,.88)
            elif side[1]>0:fy=y1
        else:
            px,py=boxes[parent][:2]
            x,y,axes,_=boxes[i]
            # Trace the incoming exposure back to the parent structure.
            # The first wall it meets may face an alley or rear garden.
            dx,dy=((px-x)*u+(py-y)*v for u,v in axes)
            sx,sy=(x1-x0)*.5,(y1-y0)*.5
            if abs(dx)*sy > abs(dy)*sx:
                side=(1 if dx>0 else -1,0)
                fx=x1 if dx>0 else x0
                fy=(y1+y0)*.5+.78*sx*dy/abs(dx)+rng.uniform(-.18,.18)*sy
            else:
                side=(0,1 if dy>0 else -1)
                fy=y1 if dy>0 else y0
                fx=.23*fx+.77*((x1+x0)*.5+sy*dx/max(abs(dy),.001))
        burnout=(level==3 and b['kind'] in ENVELOPE and
                 heat>Random(f'combustion/{seed}/{i}').uniform(.87,.96))
        b['fire_damage']=dict(seed=f'fire/{seed}/{i}',strength=heat,direction=h['direction'],
                              local_focus=[fx,fy],normal=list(side),level=level,
                              burnout=burnout,spread_from=parent or None,transfer=transfer[i],
                              region_model=1,fuel=fuel[i])

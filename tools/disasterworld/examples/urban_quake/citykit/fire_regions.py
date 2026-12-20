"""Seeded spread from the incident compartment to reachable facade bays.

All lengths are in parcel metres. The strength scores are visual controls.
No Blender dependency, so the same growth can be tested with synthetic bays.
"""
from math import cos, hypot, sin
from random import Random

import wind


def _key(sample):
    return '/'.join(f'{x:.3f}' for x in sample)


def ignition_height(site):
    """Embers can enter high openings. A surface approach starts at grade."""
    info=site['fire_damage']
    transfer=info.get('transfer','origin')
    rng=Random(info['seed']+'/entry')
    if transfer=='surface':return 1.7
    if transfer=='ember' and rng.random()<.57:
        return max(1.7,site['height']-rng.uniform(1.4,4.2))
    return rng.choices([1.7,4.9,8.4],[8,3,1] if transfer=='radiation' else [6,3,1])[0]


def _capacity(site,start,capacity):
    x,X,y,Y=wind.bounds(site)
    info=site['fire_damage']
    heat=info['strength']
    level=info['level']
    # Estimate potential rooms on the exposed side, including the floors
    # above the entry. The spatial test can reduce this to a single room.
    width=Y-y if start[3] else X-x
    floors=1+max(0.,site['height']-start[2]-1.5)/3.4
    size=(max(1.,width/4.1)*floors)**.65
    high=min(capacity,1+int(size*(0.,.19,.58,1.24)[level]*heat))
    low=min(high,1+int(size*(0.,0.,.13,.38)[level]*heat**2))
    rng=Random(info['seed']+'/compartments')
    return low+sum(rng.random()<heat*.78 for _ in range(high-low))


def grow(site,start,samples):
    """Return (point + normal, local strength, parent index) in spread order.

    Each additional centre must be reachable from a burning bay. Window
    centres are preferable to arbitrary points in empty space. The strength
    and random resistance of each candidate are fixed before growth.
    """
    info=site['fire_damage']
    level,heat,seed=info['level'],info['strength'],info['seed']
    if not site['grade'] or not level or heat<.332:return []
    angle=info['direction']-site['yaw']
    u,v=cos(angle),sin(angle)
    candidates=sorted(set(tuple(p) for p in samples))
    limit=_capacity(site,start,len(candidates)+1)
    regions=[(tuple(start),heat,-1)]
    if limit==1 or heat<.50:return regions
    resistance={}
    for p in candidates:
        rng=Random(seed+'/bay/'+_key(p))
        # Some bays have little fuel or resist entry. A developing fire
        # can scorch such a bay without turning it into a new flame front.
        resistance[p]=(rng.uniform(.74,1.30),rng.triangular(-.55,.17,-.08))
    # More susceptible construction and higher levels allow an extended
    # route. Heat has to reach each subsequent bay before it can ignite.
    fuel=min(1.22,max(.80,info.get('fuel',1.)))
    budget=(0.,4.,10.,23.)[level]*heat*fuel
    routes=[0.]
    frontier={}
    for parent in range(limit-1):
        p,source,_=regions[parent]
        for q,(joint,local) in resistance.items():
            dx,dy,dz=(q[i]-p[i] for i in range(3))
            horizontal=hypot(dx,dy)
            if hypot(horizontal,dz)<2.78:
                frontier.pop(q,None)
                continue
            if source<.50 or dz<-.94 or dz>4.85 or horizontal>6.35:continue
            turn=q[3]*p[3]+q[4]*p[4]
            if turn<0 or (turn==0 and horizontal>4.8):continue
            if turn==1 and abs(dx*p[3]+dy*p[4])>2.3:continue
            # Buoyancy favours the next storey. Travelling around a
            # return or against the wind costs additional heat.
            along=(dx*u+dy*v)/max(1.,horizontal)
            step=hypot(horizontal,.68*dz)*joint*(1.27-.27*turn)*(1.-.24*along)
            distance=routes[parent]+step
            if distance>budget:continue
            if any(hypot(*(q[i]-a[i] for i in range(3)))<2.78 for a,_,_ in regions):continue
            power=min(heat,.55*heat+.45*source+local-.27*distance/budget)
            if power<.332:continue
            trial=(distance,parent,power)
            if q not in frontier or trial<frontier[q]:frontier[q]=trial
        if not frontier:break
        q=min(frontier,key=lambda q:(frontier[q][0],q))
        distance,prev,power=frontier.pop(q)
        routes.append(distance)
        regions.append((q,power,prev))
    return regions


def grade(heat):
    return 3 if heat>=.67 else 2 if heat>=.50 else 1


def parameters(site,point,heat):
    """Local field dimensions, independent of the number of other regions."""
    info=site['fire_damage']
    rng=Random(info['seed']+'/column/'+_key(point))
    level=info['level']
    nx,ny=point[3:]
    angle=info['direction']-site['yaw']
    draft=.19*(nx*sin(angle)-ny*cos(angle))+rng.uniform(-.08,.08)
    width=(1.52+2.86*heat**2)*rng.uniform(.82,1.22)
    rise=(2.27+(0.,1.88,4.51,7.53)[level]*heat**2)*rng.uniform(.85,1.17)
    return dict(width=width,rise=rise,draft=draft,major=grade(heat)==3,
                strength=heat,normal=(nx,ny),level=level)


def pane_group(point,regions,seed):
    """Assign each failed pane once, even where two plumes meet."""
    threshold=Random(seed+'/fracture/'+_key(point)).uniform(.79,1.16)
    options=[]
    for n,(p,params) in enumerate(regions):
        heat=params['strength']
        if heat<.50:continue
        nx,ny=params['normal']
        if nx*point[3]+ny*point[4]<0:continue
        dx,dy,dz=(point[i]-p[i] for i in range(3))
        if dz<=-1.49:continue
        along=nx*dy-ny*dx-params['draft']*dz
        depth=nx*dx+ny*dy
        distance=((along/params['width'])**2+(depth/(1.4+2.5*heat**2))**2+
                  (abs(dz)/(.70*params['rise']))**2)
        if distance<threshold:options.append((distance/heat,n))
    return min(options)[1] if options else None


REGION_FIELDS=('fire_minor_regions','fire_moderate_regions','fire_major_regions')


def metrics(part):
    grades=list(part.get('fire_region_grades',()))
    sources=part.get('fire_region_sources',())
    parents=part.get('fire_region_parents',())
    groups=list(part.get('fire_groups',()))
    strengths=part.get('fire_pane_strengths',())
    n=len(grades)
    if (len(sources)!=7*n or len(parents)!=n or len(part.get('fire_region_origins',()))!=3*n
            or len(groups)!=part.get('fire_panes',0) or len(groups)!=len(strengths)
            or len(part.get('fire_failed_glazing',()))!=7*len(groups)
            or any(i<0 or i>=n for i in groups)):
        raise ValueError('Incomplete fire region metadata')
    for i,g in enumerate(grades):
        if (g not in (1,2,3) or bool(sources[7*i+6])!=(i in groups)
                or not ((i==0 and parents[i]==-1) or (0<=parents[i]<i))):
            raise ValueError('Unlinked fire source')
    return dict(zip(REGION_FIELDS,[grades.count(g) for g in (1,2,3)]))

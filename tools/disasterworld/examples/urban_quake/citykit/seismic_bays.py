"""Additional separated infill failures on standing urban buildings.

A building can retain a packed break or take its largest loss elsewhere.
Different areas can crack, shed glazing or lose entire panels. All
selections are made in asset coordinates before placing debris and people.
These probabilities are visual controls, not calibrated fragility curves.
"""
from collections import defaultdict
from math import atan2, cos, degrees, hypot, sin
from random import Random

import impact
import seismic_regions
from urban_source import BRICK, GLASS, urban_source


# Simple flush openings only. The street walls of the other designs have
# arches, braces, projecting rooms, balconies or independent canopy supports.
_FLUSH = {'school','brick','mill','factory','clinic','ribbon','cafe','corner',
          'bakery','workshop','garage','depot'}
_SHOP = {'corner','cafe','bakery','book','arcade','greenhouse'}


def _bays(m):
    """Match fronts.front / fronts.skin. Floor numbers in the plan start at 1."""
    for l in range(m.levels):
        # Avoid dropping through the setback terrace onto the sidewalk.
        if m.span(l)!=m.width:
            continue
        floor = l+1
        # The rear service elevation carries anchored stairs and equipment.
        # Keep the downpipes, stair slot and the first surviving pier at
        # the primary break. Do not open two walls through a single corner.
        for side in (-1,1):
            for j in range(4):
                if j<2 and (side==m.hand or (not l and m.style in _SHOP)):
                    continue
                if j==0 and m.failure=='infill':
                    continue
                yield dict(x=side*m.width/2,y=-5.+4*j,nx=side,ny=0,
                           floor=floor,width=4.,bay=j)
        # Ground-floor entrances and canopies stay supported. Leave a
        # standing bay between a new street failure and the original loss.
        if not l or m.style not in _FLUSH or m.failure=='infill':
            continue
        pitch = m.width/m.bays
        for j in range(m.bays):
            x = (j-(m.bays-1)/2)*pitch
            if m.hand*x > -pitch or j in (0,m.bays-1):
                continue
            yield dict(x=x,y=-7.,nx=0,ny=-1,floor=floor,width=pitch,bay=j)


def wall_area(m):
    """Wall area in m². Count set-back floors at their own perimeter."""
    return sum(2*(m.span(l)+24.)*3.6 for l in range(m.levels))


def separated(a,b):
    """Leave an intact bay or floor between independent damage regions."""
    pitch = .5*(a['width']+b['width'])
    return hypot((a['x']-b['x'])/pitch,(a['y']-b['y'])/pitch,a['floor']-b['floor'])>=1.99


def select(b,m,seed,level):
    """Choose distinct centres in 3D before growing the individual breaks."""
    if not level or b.get('collapse') or not b['asset_grade']:
        return []
    candidates = list(_bays(m))
    severities = seismic_regions.draw(b,seed,level,wall_area(m),len(candidates))
    if not severities:
        return []
    h = b['hazard']
    power = seismic_regions.response(site=b)
    key = f"quake/infill/{seed}/{b['id']}/{m.code}"
    rng = Random(key+'/anchors')
    theta = h['direction']-b['yaw']
    # Shaking reverses. Opposed faces can both rack. A per-site phase
    # and a stressed storey tie separated failures to the same event.
    axis,other = cos(theta),sin(theta)
    weak = rng.choice((1,1,m.first+1,rng.randint(1,m.levels)))
    phase = rng.uniform(-.28,.28)
    def weight(p):
        u,v = p['nx'],p['ny']
        direction = .59+.73*abs(u*other-v*axis)+phase*(axis*u+other*v)
        return direction*(1.+1.45/(1+abs(p['floor']-weak)))
    anchors = []
    for p in sorted(candidates,key=lambda p:rng.expovariate(weight(p))):
        if all(separated(p,q) for q in anchors):
            anchors.append(p)
            if len(anchors)==len(severities):
                break
    # Reserve all anchors first. A long strip may not swallow another
    # region or remove the last intact panel in the gap between them.
    panels = []
    lookup = {(p['nx'],p['floor'],p['bay']):p for p in candidates}
    for index,(anchor,severity) in enumerate(zip(anchors,severities)):
        r = Random(f'{key}/run/{index}')
        run = [anchor]
        demand = power*(.55+.15*level)
        span = 1
        if severity=='major':
            span += int(r.random()<.41+.49*demand)+int(r.random()<.65*demand)
            span += int(r.random()<.48*demand**2)
        elif severity=='moderate':
            span += int(r.random()<.32*demand)
        vertical = r.random()<.46
        while len(run)<span:
            options = {}
            for q in run:
                for dz,dj in ((0,-1),(0,1),(-1,0),(1,0)):
                    loc = q['nx'],q['floor']+dz,q['bay']+dj
                    p = lookup.get(loc)
                    if (p is None or p in run or loc in options or
                        not all(separated(p,t) for t in panels) or
                        not all(separated(p,t) for t in anchors[index+1:])):
                        continue
                    options[loc] = weight(p)*(3 if bool(dz)==vertical else 1)
            if not options:
                break
            run.append(lookup[r.choices(list(options),weights=options.values())[0]])
        panels.extend(dict(p,group=index+1,severity=severity) for p in run)
    return panels


def _local_front(b,m,index):
    """Replace the packed front failure and its exact debris sources together."""
    b['seismic_base_asset'] = f'{m.code} {m.use} local'
    b['seismic_base_grade'] = 1
    b['rule']['failure'] = 'distributed'
    b['rule']['first'] = min(p['floor'] for p in b['seismic_openings'])-1
    row = dict(code=m.code,style=m.style,damage='local',first=m.first,
               x=b['origin'][0],y=b['origin'][1],yaw=degrees(b['yaw']))
    for band in index[m.code+'/local']:
        src = urban_source(row,band)
        src.update(key=b['id']+'/'+src['key'],building=b['id'])
        yield src


def prepare(d,designs,index=None):
    """Use only actual wall losses as breaches. Glass fallout has a lighter fan."""
    if d['disaster']!='earthquake' or d['locality']!='urban' or not d['level']:
        return
    d['seismic_bay_model']=1
    by_code = {m.code:m for m in designs}
    replaced = set()
    sources = []
    for b in d['buildings']:
        if b.get('seismic_regions') or b.get('seismic_openings'):
            continue
        m = by_code[b['asset'].split()[0]]
        panels = select(b,m,d['seed'],d['level'])
        if not panels:
            continue
        regions = {}
        columns = defaultdict(list)
        for p in panels:
            severity = p['severity']
            region = regions.setdefault(p['group'],dict(group=p['group'],severity=severity,
                floor=p['floor'],x=p['x'],y=p['y'],bays=0))
            region['bays'] += 1
            b.setdefault('seismic_openings' if severity=='major' else 'seismic_scars',[]).append(p)
            if severity!='minor':
                columns[p['nx'],p['bay'],severity].append(p)
        b['seismic_regions'] = list(regions.values())
        if index is not None and seismic_regions.local_base(b,d['seed']):
            replaced.add(b['id'])
            sources.extend(_local_front(b,m,index))
        material = 'brick' if m.style in BRICK else 'glass' if m.style in GLASS else 'concrete'
        for (side,j,severity),column in sorted(columns.items()):
            p = column[0]
            floors = sorted(q['floor'] for q in column)
            height = floors[-1]*3.6
            major = severity=='major'
            name = 'infill' if major else 'glazing'
            key = f"{b['id']}/{name}/{side}/{j}"
            rng = Random(f"quake/fall/{d['seed']}/{key}")
            if major:
                reach = min(4.65,(1.43+.4*height**.5+.22*(len(floors)-1))*rng.uniform(.82,1.2))
            else:
                reach = min(2.15,(.68+.19*height**.5)*rng.uniform(.8,1.12))
            fan = impact.source(key,p['x'],p['y'],atan2(p['ny'],side),
                                p['width']*(.85 if major else .55),reach,height,
                                material if major else 'glass',grade=2 if major else 1)
            fan.update(building=b['id'],face=side,mesh_reach=reach,secondary_bay=True,
                       severity=severity,floors=floors,band=j)
            sources.append(impact.transform(fan,*b['origin'][:2],b['yaw']))
    if replaced:
        d['sources'] = [s for s in d['sources'] if s.get('building') not in replaced]
    d['sources'].extend(sources)

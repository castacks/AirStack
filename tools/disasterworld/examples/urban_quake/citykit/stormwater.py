"""Rain retention on the connected street network, in world metres.

Street ponding and backwater are separate static visual approximations.
A minimax search finds the lowest escape path to an outlet. The finite rain
budget at each sample also limits how high a connected basin can fill.
"""
from collections import defaultdict
from heapq import heapify, heappop, heappush
from math import atan2, ceil, cos, floor, sin, hypot
from random import Random

import terrain

STEP = 1.5
NEIGHBORS = tuple((i,j) for i in (-1,0,1) for j in (-1,0,1) if i or j)


def stages(ground, limits):
    """Lowest spill stage at each node. A zero-depth limit is an open drain."""
    height = {p: z + limits[p] for p,z in ground.items()}
    queue = [(z,p) for p,z in height.items()]
    heapify(queue)
    while queue:
        level, p = heappop(queue)
        if height[p] != level:
            continue
        for dx,dy in NEIGHBORS:
            q = p[0]+dx, p[1]+dy
            if q in ground and height[q] > max(level,ground[q]):
                height[q] = max(level,ground[q])
                heappush(queue,(height[q],q))
    return height


def street_grid(plan,kerbs=None):
    """Rasterise the road footprint and optionally return nearby kerb points."""
    W,D = plan['width']/2, plan['depth']/2
    grid, margin = {}, {}
    for r in plan['roads']:
        if 'pts' in r:
            pts = r['pts']
            half = r['width']/2
            base = -.118 + .000026*(r['id']%59)
        else:
            u,v = 40*cos(r['angle']),40*sin(r['angle'])
            pts = [(r['x']-u,r['y']-v),(r['x']+u,r['y']+v)]
            half,base = 6.,-.15
        runs=[(p,q,half,base) for p,q in zip(pts,pts[1:])]
        # A suburban turnaround is a 14.64 m paved disc with a raised
        # curb at 14.62 m. Using only the road half-width loses its gutters.
        for tip,p in zip(r.get('ends',()),(pts[0],pts[-1])):
            if tip:runs.append((p,p,14.62,-.115))
        for (x,y),(a,b),half,base in runs:
            u,v = a-x,b-y
            pad = half+STEP*1.42
            norm = max(u*u+v*v,1e-9)
            for i in range(ceil(max(-W,min(x,a)-pad)/STEP),floor(min(W,max(x,a)+pad)/STEP)+1):
                for j in range(ceil(max(-D,min(y,b)-pad)/STEP),floor(min(D,max(y,b)+pad)/STEP)+1):
                    X,Y = i*STEP-x,j*STEP-y
                    t = max(0,min(1,(X*u+Y*v)/norm))
                    radius=hypot(X-u*t,Y-v*t)
                    gap = half - .025 - radius
                    if gap < -STEP*1.42:continue
                    if gap>margin.get((i,j),-1e3):
                        margin[i,j] = gap
                        grid[i,j] = base
                        if kerbs is not None and 0<=gap<STEP*1.42 and radius>0:
                            kerbs[i,j]=(i*STEP+(X-u*t)*gap/radius,j*STEP+(Y-v*t)*gap/radius)
    return grid, margin


def clip(poly):
    """Clip against the last coordinate, interpolating the remaining fields."""
    out=[]
    for p,q in zip(poly,poly[1:]+poly[:1]):
        if p[-1]>0:out.append(p[:-1])
        if (p[-1]>0)!=(q[-1]>0):
            t=p[-1]/(p[-1]-q[-1])
            out.append([u+t*(v-u) for u,v in zip(p[:-1],q[:-1])])
    return out


def drainage(street,areas=None):
    """Accumulate contributing pavement area along the steepest descent.
    Flat ties use a stable grid ordering, so there is no cyclic flow."""
    inflow=dict.fromkeys(street,STEP*STEP) if areas is None else dict(areas)
    for p in sorted(street,key=lambda p:(street[p],p),reverse=True):
        x,y=p
        sink=None
        best=0.
        for dx,dy in NEIGHBORS:
            q=x+dx,y+dy
            if q not in street:continue
            if dx and dy and (x,q[1]) not in street and (q[0],y) not in street:continue
            slope=(street[p]-street[q])*(.70710678 if dx and dy else 1.)
            if slope>best or (slope==0 and not best and q<p and (sink is None or q<sink)):
                sink,best=q,slope
        if sink is not None:inflow[sink]+=inflow[p]
    return inflow


def _backwater_grade(plan,street):
    """Estimate the large-scale gradient of a backed-up drainage reach.

    Fit against the low road in each 120 m district. Never follow individual
    driveways, local dips, or street cambers. The limit is a visual parameter,
    not a prediction of flow velocity. Short reaches use a level waterline.
    """
    if plan['terrain']['profile']=='flat':
        # With no topography, even a millimetre of uniform surge floods
        # every parcel. Model a finite incoming flood wave from a map edge.
        rng=Random(f"surge-edge/{plan['seed']}")
        axis=rng.choice((0,1))
        slope=rng.choice((-1,1))*rng.uniform(.003,.006)
        return (slope,0.) if not axis else (0.,slope)
    if min(plan['width'],plan['depth'])<300:return 0.,0.
    minima={}
    for (i,j),z in street.items():
        k=i//80,j//80
        if k not in minima or z<minima[k][2]:minima[k]=i*STEP,j*STEP,z
    if len(minima)<6:return 0.,0.
    pts=list(minima.values())
    X,Y,Z=[sum(row)/len(pts) for row in zip(*pts)]
    xx=xy=yy=xz=yz=0.
    for x,y,z in pts:
        x,y,z=x-X,y-Y,z-Z
        xx+=x*x; xy+=x*y; yy+=y*y; xz+=x*z; yz+=y*z
    det=xx*yy-xy*xy
    if det<.01*max(1,xx*yy):return 0.,0.
    u,v=(yy*xz-xy*yz)/det,(xx*yz-xy*xz)/det
    factor=min(.55,.018/max(.001,hypot(u,v)))
    return round(u*factor,8),round(v*factor,8)


def _runs(plan,wet):
    """Pack actual connected cells as disjoint rectangles for Blender and lookup."""
    W,D=plan['width']/2,plan['depth']/2
    rows=defaultdict(list)
    for i,j in wet:rows[j].append(i)
    tiles=[]
    for j in sorted(rows):
        row=sorted(rows[j])
        a,b=max(-D,(j-.5)*STEP),min(D,(j+.5)*STEP)
        start=last=row[0]
        for i in row[1:]+[row[-1]+2]:
            if i>last+1 or i-start>=14:
                x,X=max(-W,(start-.5)*STEP),min(W,(last+.5)*STEP)
                if x<X and a<b:tiles.append([[x,a],[X,a],[X,b],[x,b]])
                start=i
            last=i
    return tiles


def _excess(plan):
    """Effective runoff depth after infiltration and sewer losses, in m."""
    if plan['level']<2 or plan['terrain']['profile']=='flat':return 0.
    return round((.115 if plan['level']==2 else .32)*
                 Random(f"rainfall/{plan['seed']}").uniform(.75,1.25),5)


def _overbank(plan,street,grade=(0.,0.)):
    """Flood connected reaches to a local spill elevation or peak stage.

    Subtract the regional hydraulic gradient before comparing elevations.
    A pool can fill as far as the lowest pass to an already drained reach.
    A lower street beyond that pass must not delete the entire upstream pool.
    """
    if not street or not plan['level']:return {}
    level,recipe=plan['level'],plan['terrain']
    W,D=plan['width']/2,plan['depth']/2
    gx,gy=grade
    def trend(i,j):return STEP*(gx*i+gy*j)
    if recipe['profile']=='flat':
        if level<3:return {}
        peak=Random(f"backwater/{plan['seed']}").uniform(.54,.83)
        z=round(peak-abs(gx)*W-abs(gy)*D,6)
        tiles=[]
        # A nearly flat front reaches the low carriageway before the walk.
        x0,x1,y0,y1=-W,W,-D,D
        low=min(street.values())
        if gx>0:x0=max(x0,(low-z)/gx)
        if gx<0:x1=min(x1,(low-z)/gx)
        if gy>0:y0=max(y0,(low-z)/gy)
        if gy<0:y1=min(y1,(low-z)/gy)
        for i in range(ceil((x1-x0)/18)):
            for j in range(ceil((y1-y0)/18)):
                x,y=x0+18*i,y0+18*j
                a,b=min(x1,x+18),min(y1,y+18)
                if x<a and y<b:tiles.append([[x,y],[a,y],[a,b],[x,b]])
        wet={p:z+trend(*p) for p,h in street.items() if z+trend(*p)>h}
        return {z:(tiles,wet)}

    # Barriers include the actual first-floor sill, not the mean height
    # of the land beneath the building. A raised foundation can divert flow
    # to an adjacent yard, even where the pre-development land was lower.
    from wind import bounds
    from flood_buildings import floor_offset
    pads=defaultdict(list)
    for b in plan.get('buildings',()):
        x,y,z=b['origin']
        c,s=cos(b['yaw']),sin(b['yaw'])
        left,right,front,rear=bounds(b)
        lot=b.get('lot')
        if lot:
            a,d=lot['w']/2,lot['d']
            run=(max(1.,lot['setback']-1.65) if lot['setback'] else
                 max(1.,front-2.1) if b['kind'] in ('terrace','apartments') else 18.)
        else:a,d,run=max(-left,right),rear,0.
        r=hypot(a,max(d,abs(front)))
        record=(x,y,c,s,left,right,front,rear,z,z+floor_offset(b),a,d,run)
        for i in range(floor((x-r)/32),floor((x+r)/32)+1):
            for j in range(floor((y-r)/32),floor((y+r)/32)+1):
                pads[i,j].append(record)
    elevations={p:h-trend(*p) for p,h in street.items()}
    def ground(q):
        if q in elevations:return elevations[q]
        x,y=q[0]*STEP,q[1]*STEP
        z=terrain.natural(recipe,x,y)
        for X,Y,c,s,left,right,front,rear,h,sill,a,d,run in pads.get((floor(x/32),floor(y/32)),()):
            u,v=(x-X)*c+(y-Y)*s,(y-Y)*c-(x-X)*s
            if left<=u<=right and front<=v<=rear:
                z=sill
                break
            if run and -a<=u<=a and 0<=v<=d:
                # Approximate the shared yard grade without a NumPy mesh.
                # The forecourt rises smoothly from the street, then levels.
                t=min(1.,v/run)
                edge=hypot(max(0.,left-u,u-right),max(0.,v-rear))
                fit=h+(z-h)*(1-t)**2*(1+2*t)
                z=max(fit-.315*edge,min(fit+.315*edge,z))
                break
        elevations[q]=z-trend(*q)
        return elevations[q]
    nx,ny=floor(W/STEP),floor(D/STEP)
    lip=.15 if plan['locality']=='urban' else .12
    # Retain distinct local lows even when two depressions fall in one
    # district. Collapse flat plateaus by using a stable coordinate tie break.
    area=drainage(street) if level>1 else {}
    minima={}
    for p in street:
        i,j=p
        base=elevations[p]
        key=i//80,j//80
        if key not in minima or (base,p)<minima[key]:minima[key]=base,p
        if any((elevations[q],q)<(base,p) for dx,dy in NEIGHBORS
               if (q:=(i+dx,j+dy)) in street):continue
        key=i,j,'local'
        if key not in minima or (base,p)<minima[key]:minima[key]=base,p
    # A coarser network estimates how much upstream land drains toward
    # the receiving channel. Weight incomplete boundary districts by area.
    # Treat the first three districts as the base outfall catchment.
    lows={k:z for k,(z,p) in minima.items() if len(k)==2}
    def span(i,r):return max(0.,min((i+1)*120.,r)-max(i*120.,-r))
    catchments=drainage(lows,{(i,j):span(i,W)*span(j,D) for i,j in lows})
    outlets={minima[k][1]:max(0.,a-3*120**2) for k,a in catchments.items()}
    occupied=set()
    def fill(start,peak,base,volume):
        # At a lower outlet the queue head gives the exact spill elevation.
        # Pixels reached only at that crest have zero retained depth.
        queue=[(base,start)]
        seen={start:base}
        wet=set()
        bottom=0.
        while queue:
            cost,p=heappop(queue)
            if cost!=seen[p]:continue
            if wet and volume is not None:
                # V = cell area * sum(stage - ground) over the wet cells.
                # Do not release water over a sill without first filling
                # the upstream depression to the elevation of that sill.
                capacity=(volume/(STEP*STEP)+bottom)/len(wet)
                if capacity<=cost:
                    peak=min(peak,capacity)
                    break
            if cost>=peak:break
            if p in occupied or (p in street and elevations[p]<base-.02):
                peak=cost
                break
            wet.add(p)
            bottom+=elevations[p]
            i,j=p
            for q in ((i-1,j),(i+1,j),(i,j-1),(i,j+1)):
                if abs(q[0])>nx or abs(q[1])>ny or q in wet:continue
                h=max(cost,ground(q))
                if (p in street)!=(q in street):
                    h=max(h,elevations[p if p in street else q]+lip)
                if h<peak and h<seen.get(q,peak):
                    seen[q]=h
                    heappush(queue,(h,q))
        if wet and volume is not None:
            peak=min(peak,(volume/(STEP*STEP)+bottom)/len(wet))
        if peak<=base+.004:return 0.,set()
        return peak,{q for q in wet if seen[q]<peak}
    # Bake the high-water envelope of the rising event. An upstream pool
    # that spilled during the moderate phase leaves a mark even if it
    # subsequently merged with a much larger, slightly lower reach.
    high={}
    for phase in ((2,3) if level==3 else (level,)):
        occupied.clear()
        excess=_excess(dict(plan,level=phase))
        for base,start in sorted(set(minima.values())):
            if start in occupied:continue
            rng=Random(f"backwater/{plan['seed']}/{start}")
            peak=rng.uniform(1.38,1.96)
            if phase==1:peak=rng.uniform(.069,.093)
            elif phase==2:peak=rng.uniform(.60,.88)
            volume=None
            if phase>1:
                # Effective rain after losses on the contributing pavement.
                # Backed-up outfalls can import water from outside the map.
                # Secondary pockets receive only the upstream runoff budget.
                runoff=area[start]*excess
                if start in outlets:
                    # Synthetic outfall rating curve. As the upstream load
                    # grows the additional head saturates, in metres.
                    upstream=outlets[start]*excess
                    peak+=(.34 if phase==2 else 1.30)*upstream/(upstream+7000.)
                else:volume=runoff
            z,wet=fill(start,base+peak,base,volume)
            if not wet:continue
            occupied.update(wet)
            z=round(z,6)
            for p in wet:
                if p not in high or high[p]<z:high[p]=z
    groups=defaultdict(set)
    for p,z in high.items():groups[z].add(p)
    bodies={}
    for z,wet in sorted(groups.items()):
        levels={p:z+trend(*p) for p in wet if p in street}
        tiles=_runs(plan,wet) if level>1 and len(levels)<len(wet) else []
        bodies[z]=(tiles,levels)
    return bodies


def _deposits(plan,z,tiles,levels,ground,margin):
    """Drift piles favour shallow water and the edges of the carriageway."""
    import hazards
    lookup=defaultdict(list)
    for tile in tiles:
        x,y=tile[0]
        a,b=tile[2]
        for j in range(ceil(y/STEP),floor(b/STEP)+1):
            lookup[j].append((x,y,a,b))
    rng=Random(f"strand/{plan['seed']}/{z}")
    # On a submerged plain the whole road network is available for drift,
    # with fewer banks where leaves and branches accumulate.
    concentration=.32 if plan['terrain']['profile']=='flat' else 1.
    result=[]
    for (i,j),stage in sorted(levels.items()):
        depth=stage-ground[i,j]
        if depth<.055 or margin[i,j]<.36:continue
        x,y=i*STEP,j*STEP
        if abs(x)>plan['width']/2-1.65 or abs(y)>plan['depth']/2-1.65:continue
        prob=.24 if .38<margin[i,j]<1.9 or depth<.22 else .027
        if rng.random()>prob*concentration:continue
        # Drift in open water follows the gust field. Stranded branches
        # along a sloping bank settle closer to its elevation contour.
        h=ground[i,j]
        dx=ground.get((i+1,j),h)-ground.get((i-1,j),h)
        dy=ground.get((i,j+1),h)-ground.get((i,j-1),h)
        gust=hazards.wind_at(plan,x,y)['direction']
        delta=atan2(dx,-dy)-gust
        strand=max(0.,1-depth/.38) if abs(dx)+abs(dy)>.001 else 0.
        angle=gust+.5*strand*atan2(sin(2*delta),cos(2*delta))+rng.uniform(-.47,.47)
        for u,v,a,b in lookup[j]:
            if u<=x<=a:
                X=rng.uniform(max(u,x-.26),min(a,x+.26))
                Y=rng.uniform(max(v,y-.26),min(b,y+.26))
                result.append([u,v,X,Y,angle])
                break
    return result


def prepare(plan):
    kerbs={}
    grid, margin = street_grid(plan,kerbs)
    t = plan['terrain']
    W,D = plan['width']/2, plan['depth']/2
    level = plan['level']
    rng = Random(f"drainage/{plan['seed']}")
    a,b,c = [rng.uniform(-3.14,3.14) for _ in range(3)]
    ground, limits, mask, bed = {}, {}, {}, {}
    flat = t['profile']=='flat'
    for p,base in sorted(grid.items()):
        x,y = p[0]*STEP,p[1]*STEP
        z = base if flat else base+terrain.natural(t,x,y)
        ground[p] = z
        rain = .52+.22*sin(.054*x+a)*cos(.081*y+b)+.19*cos(.099*x+.069*y+c)
        if flat:
            # With no gradient, depict shallow residual patches at partially
            # blocked inlets. Keep one level and vary the shoreline only.
            mask[p] = rain+.13*sin(.31*x+.29*y+a)-(.86-.1*level)
            continue
        if margin[p]<0:continue
        # A diagonal gutter can drain between adjacent grid points. Include
        # its actual edge elevation in the spill solve so the raster steps
        # don't become artificial dams. Clip each sheet against the original
        # surface, so this sub-cell outlet never changes the road grade.
        bed[p]=z
        if margin[p]<STEP*1.42 and p in kerbs:
            bed[p]=min(z,base+terrain.natural(t,*kerbs[p]))
        edge = abs(x)>W-STEP or abs(y)>D-STEP
        capacity = (0,.031,.066,.109)[level]*(.63+.43*rain)
        limits[p] = 0 if edge or rng.random()<.0034 else capacity
    if flat:
        datum = (-.15 if plan['locality']=='urban' else -.118)+(0,.022,.091,.109)[level]
        water = {p:datum for p in grid if margin[p]>=0}
    else:
        water = stages(bed,limits)
        mask = {p:water[p]-bed[p]-.004 for p in water}

    street={p:ground[p] for p in water}
    gx,gy=_backwater_grade(plan,street) if level>=2 else (0.,0.)
    bodies=_overbank(plan,street,(gx,gy))
    # Ponds that never left the road are clipped to the actual kerb.
    # When an ordinary rain pool and a receiving stage happen to share
    # a rounded Z value, they still need different gradients and materials.
    for z,(tiles,levels) in list(bodies.items()):
        if tiles:continue
        for p,h in levels.items():
            water[p]=max(water[p],h)
            mask[p]=water[p]-bed[p]-.004
        del bodies[z]
    flood={}
    for _,levels in bodies.values():flood.update(levels)
    # Street pools stay level. The receiving reach has a single continuous
    # hydraulic gradient. A bank never inherits the local pavement tilt.
    pools = defaultdict(list)
    shallows = defaultdict(list)
    wet = defaultdict(list)
    for z,(tiles,levels) in bodies.items():
        pools[z].extend(tiles)
        for (i,j),stage in sorted(levels.items()):
            x,y=i*STEP,j*STEP
            wet[floor(x/16),floor(y/16)].append((x,y,stage-ground[i,j]))
    for i,j in sorted(grid):
        if (i,j) not in flood and (i,j) in water and mask[i,j]>0 and water[i,j]>ground[i,j]+.004:
            wet[floor(i*STEP/16),floor(j*STEP/16)].append((i*STEP,j*STEP,water[i,j]-ground[i,j]))
        sw,se,nw,ne = (i,j),(i+1,j),(i,j+1),(i+1,j+1)
        for tri in ((sw,se,ne),(sw,ne,nw)):
            if not all(p in grid for p in tri) or any(p in flood for p in tri):continue
            live = [p for p in tri if p in water and mask[p]>0]
            if not live:continue
            z = min(water[p] for p in live)
            # Interpolate signed distance to the curb even on curved roads.
            # Only the interior nodes participate in the drainage solve.
            points = [[p[0]*STEP,p[1]*STEP,margin[p],
                       mask[p] if flat else z-ground[p]-.004] for p in tri]
            # Quantising a tiny sliver can merge two corners. Preserve
            # winding and remove collapsed fans before lookup or USD export.
            outline = [list(p) for p in dict.fromkeys(
                (round(x,4),round(y,4)) for x,y in clip(clip(points)))]
            if len(outline)<3:continue
            x,y=outline[0]
            if all((a-x)*(d-y)-(b-y)*(c-x)>1.e-8
                   for (a,b),(c,d) in zip(outline[1:],outline[2:])):
                shallows[round(z,6)].append(outline)
    plan['stormwater'] = dict(step_m=STEP,flat=flat,
        backwater_stages=sorted(bodies),gradient=[gx,gy],model=2,
        runoff_m=_excess(plan),
        max_depth_m=round(max((depth for nodes in wet.values() for _,_,depth in nodes),default=0.),5),
        surfaces=[dict(z=z,polygons=polys,overbank=True) for z,polys in sorted(pools.items())]+
                 [dict(z=z,polygons=polys,overbank=False) for z,polys in sorted(shallows.items())])
    # Only connected overbank water can reach a building. Street puddles
    # still count for local depth and buoyant fragments over the road.
    from flood_buildings import floor_offset
    from wind import bounds
    frontage=stage_lookup(plan,only_backwater=True)
    for site in plan['buildings']:
        x,y = site['origin'][:2] if 'lot' in site else (site['x'],site['y'])
        i,j = floor(x/16),floor(y/16)
        depth = max((v for I in range(i-1,i+2) for J in range(j-1,j+2)
                     for X,Y,v in wet[I,J] if (X-x)**2+(Y-y)**2<=14**2),default=0.)
        site['hazard']['street_depth_m'] = round(depth,5)
        # Test the exposed front, rear and both side walls. A driveway
        # or nearby flooded road alone cannot submerge a raised interior.
        x,y,z=site['origin']
        u,v=cos(site['yaw']),sin(site['yaw'])
        left,right,front,rear=bounds(site)
        corners=((left,front),(right,front),(right,rear),(left,rear))
        peak=z
        if bodies:
            for (a,b),(c,e) in zip(corners,corners[1:]+corners[:1]):
                count=ceil(hypot(c-a,e-b)/STEP)
                for index in range(count):
                    m,n=a+(c-a)*index/count,b+(e-b)*index/count
                    h=frontage(x+m*u-n*v,y+m*v+n*u)
                    if h is not None:peak=max(peak,h)
        site['hazard']['frontage_depth_m']=round(peak-z,5)
        site['hazard']['floor_depth_m']=round(max(0.,peak-z-floor_offset(site)),5)
    for s in plan['stormwater']['surfaces']:
        if s['overbank']:
            s['wrack']=_deposits(plan,s['z'],*bodies[s['z']],ground,margin)


def stage_lookup(plan,only_backwater=False):
    """Index the actual clipped sheets for buildings and buoyant wind debris.

    Return the highest water elevation in world metres, or None if dry.
    Backwater tiles are axis-aligned. Treat the small clipped street pools
    as convex polygons, including the portion cut off by a sloped kerb.
    """
    cells=defaultdict(list)
    water=plan.get('stormwater',{})
    stages=set(water.get('backwater_stages',()))
    gx,gy=water.get('gradient',(0.,0.))
    for surface in water.get('surfaces',()):
        z=surface['z']
        overbank=surface.get('overbank',z in stages)
        if only_backwater and not overbank:continue
        for poly in surface['polygons']:
            xs,ys=zip(*poly)
            x,y,X,Y=min(xs),min(ys),max(xs),max(ys)
            if x>=X or y>=Y:continue
            # clip() preserves the counter-clockwise street triangles.
            edges=() if overbank else tuple((a,b,c-a,d-b)
                         for (a,b),(c,d) in zip(poly,poly[1:]+poly[:1]))
            item=(x,y,X,Y,z,edges)
            for i in range(floor(x/8),floor(X/8)+1):
                for j in range(floor(y/8),floor(Y/8)+1):
                    cells[i,j].append(item)
    def stage(x,y):
        top=None
        for u,v,a,b,z,edges in cells.get((floor(x/8),floor(y/8)),()):
            if not edges:z+=gx*x+gy*y
            if u<=x<=a and v<=y<=b and (top is None or z>top):
                if not edges or all(dx*(y-Y)>=dy*(x-X)-1.e-9 for X,Y,dx,dy in edges):
                    top=z
        return top
    return stage


def _flood_shader(mat,plan,deep):
    """A horizontal flood stage with metre-scale normals and turbid shoals.

    Keep the Preview Surface defaults usable independently of Cycles. Only
    the normals carry short waves. Moving vertices would detach the wrack
    and open cracks between independently clipped water polygons.
    """
    import geo,hazards
    nt=mat.node_tree
    bs=nt.nodes.get('Principled BSDF')
    for n in list(nt.nodes):
        if n.type not in ('BSDF_PRINCIPLED','OUTPUT_MATERIAL'):nt.nodes.remove(n)
    def node(t,x,y):
        n=nt.nodes.new('ShaderNode'+t)
        n.location=x,y
        return n
    link=nt.links.new
    wind=hazards.wind_at(plan,0.,0.)
    mat['wind_direction_rad']=wind['direction']
    # Keep reflected windows and sky visible across the wider pool. Silt
    # changes the diffuse component slowly across metres, never per ripple.
    color='#584f3f' if deep else '#353638'
    mat.diffuse_color=(*geo.rgb(color),1.)
    bs.inputs['Base Color'].default_value=mat.diffuse_color
    bs.inputs['IOR'].default_value=1.333
    bs.inputs['Metallic'].default_value=0.
    bs.inputs['Coat Weight'].default_value=0.
    bs.inputs['Roughness'].default_value=.083
    bs.inputs['Transmission Weight'].default_value=0.
    pos=node('NewGeometry',-1770,200).outputs['Position']
    axis=node('VectorRotate',-1530,100)
    axis.rotation_type='Z_AXIS'
    axis.inputs['Angle'].default_value=-wind['direction']
    link(pos,axis.inputs['Vector'])
    def band(u,v,y,detail=1.):
        scale=node('VectorMath',-1290,y)
        scale.operation='MULTIPLY'
        scale.inputs[1].default_value=(u,v,1.)
        link(axis.outputs[0],scale.inputs[0])
        n=node('TexNoise',-1070,y)
        n.inputs['Scale'].default_value=1.
        n.inputs['Detail'].default_value=detail
        n.inputs['Roughness'].default_value=.44
        link(scale.outputs[0],n.inputs['Vector'])
        return n.outputs['Fac']
    def mix(a,b,amount,x,y):
        m=node('MixRGB',x,y)
        m.inputs[0].default_value=amount
        link(a,m.inputs[1])
        link(b,m.inputs[2])
        return m.outputs[0]
    # Crests run across the wind. Overlapping bands break up the direction
    # of reflected lines without turning large flooded areas into a tiling.
    swell=band(.94,.28,30,.35)
    chop=band(3.7,.84,-340,.63)
    ripple=band(11.,3.8,-720,.4)
    wave=mix(mix(swell,chop,.31,-795,-180),ripple,.083,-549,-270)
    bump=node('Bump',-268,-245)
    bump.inputs['Distance'].default_value=(.078 if deep else .021)*(.46+.54*wind['wind'])
    link(wave,bump.inputs['Height'])
    link(bump.outputs[0],bs.inputs['Normal'])
    patch=band(.095,.17,430,2.)
    mixcolor=node('MixRGB',-654,435)
    for i,tint in enumerate(('#514630','#615947') if deep else ('#242625','#373935'),1):
        mixcolor.inputs[i].default_value=(*geo.rgb(tint),1.)
    link(patch,mixcolor.inputs[0])
    link(mixcolor.outputs[0],bs.inputs['Base Color'])
    rough=node('MapRange',-400,210)
    rough.inputs['To Min'].default_value=.027
    rough.inputs['To Max'].default_value=.103
    link(patch,rough.inputs[0])
    wet_roughness=rough.outputs[0]
    if deep:
        # Probe the submerged side of the sheet. Kerbs, pavement, steps
        # and tyres show through the shallows, then vanish in deeper silt.
        shoal=node('AmbientOcclusion',-661,-640)
        shoal.inside=True
        shoal.samples=4
        shoal.inputs['Distance'].default_value=.10
        attenuation=node('MapRange',-402,-635)
        attenuation.inputs['To Min'].default_value=.70
        attenuation.inputs['To Max'].default_value=.0
        link(shoal.outputs['AO'],attenuation.inputs[0])
        link(attenuation.outputs[0],bs.inputs['Transmission Weight'])

        # Ripples lose amplitude in a thin film, and the rough surface of
        # a flooded kerb becomes visible in the reflection at the margin.
        calm=node('Math',-193,-687)
        calm.operation='SUBTRACT'
        calm.inputs[0].default_value=1.
        link(attenuation.outputs[0],calm.inputs[1])
        link(calm.outputs[0],bump.inputs['Strength'])
        film=node('MixRGB',-140,177)
        film.inputs[2].default_value=(.205,.205,.205,1.)
        link(attenuation.outputs[0],film.inputs[0])
        link(wet_roughness,film.inputs[1])
        wet_roughness=film.outputs[0]
    link(wet_roughness,bs.inputs['Roughness'])

    if not deep:
        # A millimetre-scale sheet transmits the pavement colour directly.
        # Mixing in reflections at grazing angles avoids opaque black strips
        # from a dark refractive slab without a bottom interface.
        trans=node('BsdfTransparent',-40,-585)
        trans.inputs['Color'].default_value=(.98,.975,.968,1.)
        fresnel=node('Fresnel',-520,-590)
        fresnel.inputs['IOR'].default_value=1.333
        link(bump.outputs[0],fresnel.inputs['Normal'])
        factor=node('MapRange',-324,-604)
        factor.inputs['To Min'].default_value=.062
        link(fresnel.outputs[0],factor.inputs[0])
        blend=node('MixShader',228,-340)
        link(factor.outputs[0],blend.inputs[0])
        link(trans.outputs[0],blend.inputs[1])
        link(bs.outputs[0],blend.inputs[2])
        link(blend.outputs[0],nt.nodes.get('Material Output').inputs['Surface'])


def _silt():
    from botany import weather
    import geo
    geo.material('suspended silt','#584f3f',.083)
    weather('waterlogged wood','#3b2d23','#846b50',3,16,.003,.62)
    for col in ('#5f552e','#42422e','#998353','#52381e','#675137'):
        geo.getmat(col)


def _raft(x,y,z,angle,rng):
    """Tangled floating twigs and leaf litter, partly submerged."""
    import geo
    leaf=('#5f552e','#42422e','#998353','#52381e','#675137')
    big=rng.random()<.42
    r=rng.uniform(.58,1.32) if big else rng.uniform(.18,.50)
    with geo.frame((x,y,z),(0,0,angle)):
        if big:
            p=(-r*.83,-.04,.013)
            for i in range(3):
                q=(r*(i*.52-.31),rng.uniform(-.07,.08),rng.uniform(.001,.022))
                geo.rod(p,q,rng.uniform(.025,.07),'waterlogged wood',6)
                branch=(q[0]+.19,q[1]+rng.choice((-1,1))*rng.uniform(.15,.45),.014)
                geo.rod(q,branch,.018,'waterlogged wood',5,.007)
                p=q
        for j in range(rng.randint(12,25)):
            a,b=max(-r,min(r,rng.gauss(0,r*.47))),rng.gauss(0,r*.15)
            length=rng.uniform(.049,.157)
            width=length*rng.uniform(.12,.48)
            with geo.frame((a,b,rng.uniform(.003,.016)),(0,0,rng.uniform(-2.2,2.2))):
                geo.poly([(-length,0,-.002),(-.02,-width,.007),(.019,0,.009),
                          (length,0,.001),(0,width,.004)],
                         [(0,1,2),(1,3,2),(2,3,4),(2,4,0)],rng.choice(leaf))


def water_geometry(plan,terrain_surface):
    """The same static geometry for new worlds and refreshed frozen scenes."""
    water=plan['stormwater']
    stages=set(water.get('backwater_stages',()))
    gx,gy=water.get('gradient',(0.,0.))
    fitted=bool(stages and terrain_surface is not None and water.get('model')==2
                and not water['flat'])
    if fitted:
        from flood_shore import sheets
        for vertices,faces in sheets(plan,terrain_surface):
            yield vertices,faces,'suspended silt'
    for surface in water['surfaces']:
        z=surface['z']
        deep=surface.get('overbank',z in stages)
        if deep and fitted:
            continue
        material='suspended silt' if deep else 'storm pool'
        dx,dy=(gx,gy) if deep else (0.,0.)
        for polygon in surface['polygons']:
            yield ([(x,y,z+dx*x+dy*y) for x,y in polygon],
                   [(0,i,i+1) for i in range(1,len(polygon)-1)],material)


def draw(plan,terrain_surface=None):
    import geo
    water=plan['stormwater']
    stages=set(water.get('backwater_stages',()))
    if stages:
        _silt()
        _flood_shader(geo.mats['suspended silt'],plan,True)
    if any(not s.get('overbank',s['z'] in stages) for s in water['surfaces']):
        geo.material('storm pool','#353638',.083)
        _flood_shader(geo.mats['storm pool'],plan,False)
    with geo.group('Ponded water'):
        for vertices,faces,material in water_geometry(plan,terrain_surface):
            geo.poly(vertices,faces,material)
        for surface in water['surfaces']:
            if surface.get('wrack') and surface['polygons']:
                # Keep wrack aligned with retained tiles in a cropped view.
                gx,gy=water.get('gradient',(0.,0.))
                corners={tuple(p[0]) for p in surface['polygons']}
                with geo.group('Storm wrack'):
                    for u,v,x,y,a in surface['wrack']:
                        if (u,v) in corners:
                            z=surface['z']+gx*x+gy*y
                            _raft(x,y,z,a,Random(f"wrack/{plan['seed']}/{x}/{y}"))


def wet_pavement():
    """Keep aggregate texture underneath a lower-roughness rain film."""
    import bpy
    for mat in bpy.data.materials:
        if mat.library or not mat.use_nodes or mat.get('dw_rain'):continue
        name=mat.name.lower()
        if mat.get('dw_ground') not in ('asphalt','paving') and not name.startswith((
                'tarmac','asphalt','gutter','patch','service','park paving',
                'concrete walk','driveway')):continue
        nt=mat.node_tree
        bs=next((n for n in nt.nodes if n.type=='BSDF_PRINCIPLED'),None)
        if not bs:continue
        mat['dw_rain']=True
        for key,factor in [('Roughness',.48),('Base Color',.69)]:
            socket=bs.inputs[key]
            if socket.links:
                if key=='Roughness':
                    node=nt.nodes.new('ShaderNodeMath')
                    node.operation='MULTIPLY'
                    node.inputs[1].default_value=factor
                else:
                    node=nt.nodes.new('ShaderNodeVectorMath')
                    node.operation='SCALE'
                    node.inputs['Scale'].default_value=factor
                nt.links.new(socket.links[0].from_socket,node.inputs[0])
                nt.links.new(node.outputs[0],socket)
            if key=='Roughness':socket.default_value*=factor
            else:
                for k in range(3):socket.default_value[k]*=factor
    for lamp in bpy.data.lights:
        if lamp.type=='SUN':
            lamp.energy*=.68
            lamp.angle=max(lamp.angle,.35)

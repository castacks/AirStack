"""Suburban pavement failure in road coordinates.

The recipe and cross sections are pure Python so another backend can read
the same boundary, offsets and drop. The renderer uses the actual two sides
of the rupture as road faces. It does not layer another road on top. These
are static illustrative failures, not a calibrated ground motion model.
"""
from math import atan2,ceil,cos,sin
from random import Random

import hazards
from suburb_plan import pose


def _site(road, seed, width, depth):
    length=road['length']
    # Do not lift crossing paint, mouths of junctions or turning bulbs.
    # Round limits out to the same road stations as the undisturbed strip.
    step=length/max(1,ceil(length/2.1))
    lo,hi=[ceil((15.4 if t else 13.4)/step) for t in road['ends']]
    left=lo*step+5.35
    right=length-hi*step-5.35
    if left>right:return None
    x,y,_=pose(road,length*.5)
    rng=Random(f'road-fault/{seed}/{x:.3f}/{y:.3f}/{length:.2f}')
    # Fixed susceptibility and location across levels. More exposed pavement
    # is more likely to fail, including on the same coherent field as parcels.
    sites=[]
    for _ in range(4):
        center=rng.uniform(left,right)
        x,y,heading=pose(road,center)
        if abs(x)>width/2-7 or abs(y)>depth/2-7:continue
        exposure=hazards.sample('earthquake',3,seed,x,y,width,depth,'road')
        score=exposure['shaking']+rng.uniform(-.13,.13)
        sites.append((score,center,x,y,heading,exposure['direction']))
    if not sites:return None
    unused,center,x,y,heading,axis=max(sites)
    shear=.37*sin(heading-axis)+rng.uniform(-.28,.28)
    return dict(center_s=center,x=x,y=y,heading=heading,
                angle=heading+atan2(1.,shear),skew=shear,
                start_s=int((center-5.25)/step)*step,
                end_s=ceil((center+5.25)/step)*step,
                seed=rng.randrange(2**31),susceptibility=rng.random())


def _failure(site,grade):
    rng=Random(site['seed'])
    return dict(site,grade=grade,bank=rng.choice((-1,1)),
                heave_m=rng.uniform(.78,1.18)*(0,.056,.232,.54)[grade],
                opening_m=rng.uniform(.68,1.27)*(0,.032,.134,.317)[grade],
                slip_m=rng.choice((-1,1))*rng.uniform(.65,1.21)*(0,.025,.119,.29)[grade])


def prepare(plan):
    """Write a self-contained rupture recipe, or None, on every suburban road."""
    if plan.get('locality')!='suburban':return
    seed=plan['seed']
    level=plan['level'] if plan['disaster']=='earthquake' else 0
    width,depth=plan['width'],plan['depth']
    best=None
    for road in plan['roads']:
        road['rupture']=None
        if not level:continue
        site=_site(road,seed,width,depth)
        if not site:continue
        h=hazards.sample('earthquake',level,seed,site['x'],site['y'],width,depth,'road')
        chance=site['susceptibility']
        # The highest exposure candidate on the main corridor is retained
        # on small maps as well, so a paired review can show all three grades.
        rank=.31*(road['kind']=='collector')+.55*hazards.sample(
            'earthquake',3,seed,site['x'],site['y'],width,depth,'road')['intensity']-.45*chance
        if best is None or rank>best[0]:best=rank,road,site
        if chance<(.0,.017,.069,.14)[level]+.52*h['intensity']:
            grade=1+int(h['intensity']>.41)+int(h['intensity']>.69)
            road['rupture']=_failure(site,min(grade,level))
    if best:
        _,road,site=best
        road['rupture']=_failure(site,level)


def section(road,fault):
    """Return rows of (station, lateral, heave) pairs from the gap outwards.

    The seam follows irregular cross-street stations. Its banks return to the
    unaffected profile before reaching parked wheels or the gutter. At a
    painted line both material boundaries share vertices with the asphalt.
    """
    rng=Random(fault['seed']+2)
    half=road['width']*.5
    parking_side=(-1 if road['id']%2 else 1) if road['kind']=='local' else 0
    collectors=road['kind']=='collector'
    across=[-half+i*half/16 for i in range(33)]
    # Sample one continuous pavement profile. Extra paint boundaries must
    # not introduce height spikes or independent offsets in the pavement.
    samples=[(rng.uniform(.52,1.44),rng.uniform(.81,1.11),rng.uniform(.81,1.11))
             for _ in across]
    if collectors:
        across=sorted([v for v in across if abs(v)>.23]+[-.16,-.056,0,.056,.16])
    broken=[]
    def line(y):
        phase=fault['seed']
        return (fault['center_s']+fault['skew']*y+.155*sin(y*2.88+phase)
                +.061*sin(6.89*y+phase)+.04*sin(11.23*y+phase))
    for y in across:
        # Constrain the parking shoulder by the whole vehicle width, not
        # merely the wheel centres. Lane paint is sheared with its own slab.
        extent=half-(2.87 if y*parking_side>0 else .62)
        weight=max(0.,1-(y/extent)**2)**1.37
        k=16*(y/half+1)
        i=min(31,int(k))
        opening_factor,low,high=[a+(k-i)*(b-a) for a,b in zip(samples[i],samples[i+1])]
        opening=weight*fault['opening_m']*opening_factor
        lips={}
        for sign in (-1,1):
            edge=fault['end_s'] if sign>0 else fault['start_s']
            slip=.5*sign*fault['slip_m']*weight
            lip=line(y+slip)+.5*opening*sign
            peak=1 if sign==fault['bank'] else .16
            height=fault['heave_m']*weight*peak*(low if sign<0 else high)
            # Platy, lifted edge followed by a buckled strip, then the
            # undisturbed pavement. Hold row topology across all three grades.
            row=[]
            for t,profile in ((0,1),(.047,.95),(.115,.66),(.23,.32),(.39,.15),
                              (.57,.026),(.78,0),(1.,0)):
                row.append((lip+(edge-lip)*t,y+slip*profile,height*profile))
            lips[sign]=row
        broken.append((y,lips))
    # Zip the two displaced banks at common lateral coordinates. Independently
    # tessellating each jagged lip can invert narrow sections of the opening.
    # Keep both sets of lane-marking boundaries and interpolate the intermediate
    # pavement rows back to their original station at the ends of the strip.
    from bisect import bisect_right
    ys={s:[row[s][0][1] for _,row in broken] for s in (-1,1)}
    aligned=[]
    for y in sorted(set(ys[-1]+ys[1])):
        lips={}
        for s in (-1,1):
            i=min(len(broken)-2,max(0,bisect_right(ys[s],y)-1))
            t=(y-ys[s][i])/(ys[s][i+1]-ys[s][i])
            lo,hi=broken[i][1][s],broken[i+1][1][s]
            row=[tuple(a+t*(b-a) for a,b in zip(p,q)) for p,q in zip(lo,hi)]
            width0=lo[0][0]-line(ys[s][i])
            width1=hi[0][0]-line(ys[s][i+1])
            row[0]=(line(y)+width0+t*(width1-width0),y,row[0][2])
            lips[s]=row
        aligned.append((y,lips))
    return aligned


def draw(road,fault,z,surface_height):
    """Emit a replacement strip. All surfaces have their terrain height baked."""
    import geo
    from roadquake import chip
    import streets
    rng=Random(fault['seed']+11)
    collector=road['kind']=='collector'
    grade=fault['grade']
    # Hold geometry at true grade, without a second terrain warp. All loose
    # fragments are sampled on the exact triangle supporting them.
    def world(p):
        s,y,dz=p
        x0,y0,heading=pose(road,s)
        x,y=x0-y*sin(heading),y0+y*cos(heading)
        return (x,y,z+dz+(surface_height(x,y) if surface_height else 0.))
    def lower(p,depth):
        return (*p[:2],p[2]-depth)
    def triangle(a,b,c,mat,reverse=False):
        geo.poly([a,b,c],[(2,1,0) if reverse else (0,1,2)],mat)
    def mix(a,b,t):
        return tuple(u+(v-u)*t for u,v in zip(a,b))
    def scar(a,b,w1,w2):
        u,v=a[1]-b[1],b[0]-a[0]
        def edge(p,w):
            k=w/max(.001,(u*u+v*v)**.5)
            return p[0]+u*k,p[1]+v*k,p[2]+.003
        geo.poly([edge(a,w1),edge(a,-w1),edge(b,-w2),edge(b,w2)],[(0,1,2,3)],'tar seam')
    rows=section(road,fault)
    mesh=[{s:[world(p) for p in local[s]] for s in (-1,1)} for _,local in rows]
    def splay(i,sign):
        # Walk along the triangulation from the lip. Crossing a lateral
        # edge lets a crack change direction while staying on its slab.
        steps=rng.randint(2,5)
        direction=rng.choice((-1,1))
        def cut(a,b):return mix(a,b,rng.uniform(.12,.88))
        def width(t):return .008*grade*(1-.95*t/steps)
        point=cut(mesh[i][sign][0],mesh[i+1][sign][0])
        for j in range(steps):
            a,b=mesh[i][sign][j:j+2]
            c,d=mesh[i+1][sign][j:j+2]
            shift=direction if rng.random()<.73 else 0
            if not 0<=i+shift<len(mesh)-1:break
            i+=shift
            if shift>0:
                # Cross two diagonals in order without doubling back.
                path=[mix(c,b,rng.uniform(.08,.31)),mix(c,d,rng.uniform(.34,.66)),
                      mix(d,mesh[i+1][sign][j],rng.uniform(.08,.31))]
            else:path=[cut(a,b)] if shift<0 else [cut(b,c)]
            path.append(cut(mesh[i][sign][j+1],mesh[i+1][sign][j+1]))
            for k,target in enumerate(path):
                scar(point,target,width(j+k/len(path)),width(j+(k+1)/len(path)))
                point=target
    before=None
    for index,((y,local),row) in enumerate(zip(rows,mesh)):
        if before is not None:
            for sign in (-1,1):
                stripe=collector and .056<=abs((local[sign][-1][1]+previous_local[sign][-1][1])/2)<=.16
                last,current=before[sign],row[sign]
                lifted=max(local[sign][0][2],previous_local[sign][0][2])
                # Scale by strip width so extra paint edges don't collect debris.
                spacing=y-rows[index-1][0]
                if lifted>.004 and rng.random()<spacing*.88:splay(index-1,sign)
                for j in range(len(current)-1):
                    a,b,c,d=last[j],last[j+1],current[j],current[j+1]
                    mat=streets.YELLOW if stripe else 'tarmac'
                    if lifted>.01 and j==0 and rng.random()<.076:mat='cut asphalt'
                    triangle(a,b,c,mat,sign<0)
                    triangle(c,b,d,mat,sign<0)
                    if lifted>.005 and j<=3:
                        if rng.random()<spacing*(0,.69,1.44,2.24)[grade]*.74**j:
                            p=mix(mix(a,b,rng.random()),c,rng.uniform(.13,.76))
                            chip(p,rng,rng.uniform(.018,.045+.026*grade),
                                 rng.choice(('base rock','cut asphalt','tarmac')))
                if lifted>1e-6:
                    a,c=last[0],current[0]
                    # The exposed cut terminates in the trench rather than
                    # continuing upward and sealing the split across its width.
                    b=lower(a,previous_local[sign][0][2]+.012)
                    d=lower(c,local[sign][0][2]+.012)
                    p=mix(a,b,min(.97,.078/(a[2]-b[2])))
                    q=mix(c,d,min(.97,.078/(c[2]-d[2])))
                    triangle(a,c,p,'cut asphalt',sign<0)
                    triangle(c,q,p,'cut asphalt',sign<0)
                    triangle(p,q,b,'base rock',sign<0)
                    triangle(q,d,b,'base rock',sign<0)
            if max(local[1][0][2],previous_local[1][0][2])>1e-6:
                # A thin sealed dark sub-base lies above the global terrain.
                lb,rb=[lower(before[s][0],previous_local[s][0][2]+.012) for s in (-1,1)]
                lt,rt=[lower(row[s][0],local[s][0][2]+.012) for s in (-1,1)]
                if previous_local[1][0][2]>0:triangle(lb,rb,lt,'tar seam')
                if local[1][0][2]>0:triangle(lt,rb,rt,'tar seam')
        previous_local,before=local,row

"""Metre-scale debris envelopes and oriented target contacts. No rendering dependencies."""
from math import sin, cos, hypot, isfinite, pi, tau

_RIM=tuple((cos(tau*i/48),sin(tau*i/48)) for i in range(48))

WEIGHT={'timber':.68,'wood':.65,'glass':.26,'brick':1.,'stone':1.2,'concrete':1.31,
        'metal':.77,'steel':1.12,'plaster':.36,'masonry':1.08}


def source(key,x,y,angle,width,reach,height,material,grade=2):
    """A front or edge emitting debris along angle in radians, rotated from +X."""
    if not all(map(isfinite,(x,y,angle,width,reach,height))) or min(width,reach,height)<=0:
        raise ValueError('Invalid source dimensions or pose')
    return dict(key=str(key),x=x,y=y,angle=angle,width=width,reach=reach,
                height=height,material=material,grade=grade)


def transform(s,x,y,yaw,prefix=''):
    c,d=cos(yaw),sin(yaw)
    return dict(s,key=prefix+s['key'],x=x+c*s['x']-d*s['y'],y=y+d*s['x']+c*s['y'],angle=s['angle']+yaw)


def _clip(points,a,b,c):
    """Retain ax+by <= c, including targets straddling the edge of a fan."""
    out=[]
    if not points:return out
    u,v=points[-1]
    prior=a*u+b*v-c
    for x,y in points:
        gap=a*x+b*y-c
        if (gap>0)!=(prior>0):
            t=prior/(prior-gap)
            out.append((u+t*(x-u),v+t*(y-v)))
        if gap<=0:out.append((x,y))
        u,v,prior=x,y,gap
    return out


def resolve(sources,x,y,angle,length,width,kind='car'):
    """Clip the entire oriented footprint against each outward fall corridor.

    The strongest overlapping source controls the state, with a stable tie-break.
    Local shedding can break glazing but never caves in a vehicle roof.
    """
    best=None
    for s in sources:
        if not s['grade']:continue
        # A shower of window chips or individual shingles cannot topple a
        # fixture. Roof framing has a heavier footprint than thin cladding.
        if s.get('wind') and (s['material'] not in ('metal','timber') or
                              kind not in ('car','bike','recycle','sign','prop','round')):continue
        if 'landing' in s:
            # A transported sheet has a fixed footprint, unlike a widening
            # fall fan. Work from the measured centre and full dimensions.
            cx,cy,yaw,span,reach=s['landing']
            dx,dy=x-cx,y-cy
            turn,r,flare=yaw+pi/2,span/2,0.
        else:
            dx,dy=x-s['x'],y-s['y']
            turn,reach,r,flare=s['angle'],s['reach'],s['width']/2,.15
        if abs(dx)>reach+r+length+width or abs(dy)>reach+r+length+width:continue
        u,v=cos(turn),sin(turn)
        f,l=dx*u+dy*v,dy*u-dx*v
        if 'landing' in s:f+=reach/2
        a,b=cos(angle-turn),sin(angle-turn)
        if kind=='round':
            # The corners of a tank's bounding square are empty lawn.
            poly=[(f+i*length/2,l+j*width/2) for i,j in _RIM]
        else:
            poly=[(f+a*i-b*j,l+b*i+a*j) for i,j in ((-length/2,-width/2),(length/2,-width/2),
                                                       (length/2,width/2),(-length/2,width/2))]
        for plane in ((-1,0,0),(1,0,reach),(-flare,1,r),(-flare,-1,r)):
            poly=_clip(poly,*plane)
        if len(poly)<3:continue
        area=.5*abs(sum(i*q-j*p for (i,j),(p,q) in zip(poly,poly[1:]+poly[:1])))
        if area<.002:continue
        d=min(p[0] for p in poly)
        coverage=min(1.,area/(length*width*(pi/4 if kind=='round' else 1.)))
        mass=WEIGHT.get(s['material'].lower(),.85)
        score=mass*(1-.67*d/reach)*(.16+.84*coverage**.5)*min(1.35,(s['height']/3)**.5)
        if s['grade']==1:score*=.42
        if score<(.085 if kind=='car' else .023):continue
        local=sum(a*(i-f)+b*(j-l) for i,j in poly)/len(poly)
        end=1 if local>.16*length else -1 if local<-.16*length else 0
        severity=2 if s['grade']>=2 and score>=(.49 if kind=='car' else .21) else 1
        ranking=score,s['key']
        if best is None or ranking>best[0]:
            best=ranking,dict(source=s['key'],severity=severity,end=end,material=s['material'],
                              distance=round(max(0,d),5),side=1 if (b*f-a*l)>0 else -1,coverage=round(coverage,5),score=round(score,5))
    return best[1] if best else None


def car_hit(result):
    return (result['severity'],result['end'],result['material'],result.get('side',1)) if result else False


def tag(ob,result):
    if ob is not None:
        ob['impact_grade']=result['severity'] if result else 0
        if result:
            for name,value in result.items():ob['impact_'+name]=value
    return ob

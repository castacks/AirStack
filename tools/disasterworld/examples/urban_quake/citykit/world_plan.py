"""Engine-independent scene plans, in metres, right handed Z-up and yaw in radians."""
import json
import terrain
import seismic
from math import sin,cos,pi,ceil,hypot,atan2,isfinite
from pathlib import Path
from random import Random
import hazards,impact,parcel_catalog,suburb_plan as sub,plan,suburb_failure,residential_failure
from urban_source import urban_source

STATES=('intact','local','major')
ROOT=Path(__file__).resolve().parent
DEFAULT=ROOT/'results' if (ROOT/'results/city').exists() else ROOT.parent.parent


def urban(d,root):
    W,D=d['width'],d['depth']
    cache=root/'city'/'urban-sources.json'
    index=json.loads(cache.read_text()) if cache.exists() else None
    if index is None:raise FileNotFoundError(f'Urban debris index required: {cache}')
    models=plan.designs()
    rng=Random(f"urban/{d['layout']}/{d['seed']}")
    nx,ny=max(1,int(W//80)),max(1,int(D//80))
    if min(W,D)<80:nx=ny=1
    # A grid of metered blocks, with connected streets across the whole extent.
    used=set()
    d['blocks']=[]
    for j in range(ny):
        for i in range(nx):
            x,y=(i-(nx-1)*.5)*80,(j-(ny-1)*.5)*80
            key=f'U{i:04}-{j:04}'
            rotation=(pi/2 if (i%3==1,j%3==1,(j>=ny/2)^(i%3==1))[d['layout']-1] else 0)
            park=(nx*ny>6 and i+j!=0 and rng.random()<(.08,.025,.05)[d['layout']-1])
            d['blocks'].append(dict(id=key,x=x,y=y,angle=rotation,design=rng.randrange(13),
                                    park=rng.choice(['orchard','garden','court','play']) if park else None))
            if park:continue
            for k in range(4):
                # Choose by use within a district and break up identical facades.
                if len(used)==len(models):used.clear()
                radius=hypot(x/W,y/D)
                desired=rng.choice(('Retail','Offices','Hotels','Civic') if radius<.29 else
                                   ('Housing','Housing','Housing','Industry','Retail','Civic'))
                candidates=[m for m in models if m.category==desired and m.code not in used]
                m=rng.choice(candidates or [m for m in models if m.code not in used])
                used.add(m.code)
                dx,dy=15 if k%2 else -15,23 if k>=2 else -23
                a=rotation+pi*(k>=2)
                ox=x+dx*cos(rotation)-dy*sin(rotation)
                oy=y+dx*sin(rotation)+dy*cos(rotation)
                if W<80 or D<80:
                    if k or W<20 or D<24:continue
                    if m.width>W:
                        fitting=[q for q in models if q.width<=W]
                        m=rng.choice([q for q in fitting if q.category==desired] or fitting)
                    ox,oy=0.,-5.
                    a=0.
                x0,y0=ox+7*sin(a),oy-7*cos(a)
                uid=key+f'/{k}'
                h=exposure(d,ox,oy,m.style,uid)
                grade=geometry_grade(d,h)
                state=STATES[grade]
                asset=m.code+' '+m.use+' '+state
                r=dict(code=m.code,damage=state,x=ox,y=oy,yaw=a*180/pi,first=m.first,style=m.style)
                if d['disaster']=='earthquake':r['debris_seed']=f"quake/{d['seed']}/{uid}/"
                rule=dict(style=m.style,finish=m.finish,levels=m.levels,bays=m.bays,roof=m.roof,
                          failure=m.failure if grade else None,first=m.first if grade else None)
                b=dict(id=uid,block=key,category=m.category,slot=k,kind=m.use,x=x0,y=y0,
                       width=m.width,depth=24,height=m.levels*3.6,yaw=a,origin=[ox,oy,0],
                       library='city/pack%02d.blend'%((int(m.code[1:])-1)//100),asset=asset,
                       asset_grade=grade,grade=h['grade'],hazard=h,rule=rule)
                d['buildings'].append(b)
                if grade:
                    for band in index[m.code+'/'+state]:
                        src=urban_source(r,band)
                        src['key']=uid+'/'+src['key']
                        src['building']=uid
                        d['sources'].append(src)
    if min(W,D)>=80:
        for j in range(ny+1):
            for i in range(nx):
                d['roads'].append(dict(x=80*(i-(nx-1)/2),y=80*(j-ny/2),angle=0))
        for j in range(ny):
            for i in range(nx+1):
                d['roads'].append(dict(x=80*(i-nx/2),y=80*(j-(ny-1)/2),angle=pi/2))
        for r in d['roads']:
            r['variant']=rng.randrange(16)
            h=exposure(d,r['x'],r['y'],'road')
            r['uplift']=0
            if d['disaster']=='earthquake' and d['level']:
                # Draw once per physical road. Unrelated streets crossing a
                # grade threshold must never shift this road's random stream.
                rng_fault=Random(f"heave/{d['seed']}/{r['x']:.3f}/{r['y']:.3f}/{r['angle']:.3f}")
                fragility=rng_fault.uniform(.18,1.35)
                shaking=h['shaking']
                if shaking>fragility:
                    grade=1+int(shaking-fragility>.12)+int(shaking-fragility>.34)
                    r['uplift']=min(grade,d['level'])
                    r['rupture']=dict(seed=rng_fault.randrange(2**31))
    return models,index


def exposure(d,x,y,kind,site=None):
    if d['disaster'] in ('hurricane','tornado'):return hazards.wind_at(d,x,y,kind)
    return hazards.sample(d['disaster'],d['level'],d['seed'],x,y,d['width'],d['depth'],kind=kind,site=site)


def geometry_grade(d,h):
    return h['grade'] if d['disaster']=='earthquake' else 0


def clipped(pts,W,D):
    """Clip polylines and preserve arclength, including both pieces of a re-entry."""
    start=0
    chain=[]
    for p,q in zip(pts,pts[1:]):
        x,y=p
        u,v=q[0]-x,q[1]-y
        a,b=0.,1.
        length=hypot(u,v)
        for offset,delta,L in ((x,u,W/2),(y,v,D/2)):
            if abs(delta)<1e-9:
                if abs(offset)>L:b=-1
            else:
                s,t=sorted(((-L-offset)/delta,(L-offset)/delta))
                a,b=max(a,s),min(b,t)
        if b-a>1e-7:
            if not chain:
                first=start+a*length
                chain.append((x+u*a,y+v*a))
            chain.append((x+u*b,y+v*b))
        if chain and b<1-1e-7:
            yield first,chain
            chain=[]
        start+=length
    if chain:yield first,chain


def suburban(d,root):
    """Reflect adjoining road graphs at their crop lines to join through streets."""
    W,D=d['width'],d['depth']
    src=json.loads((root/'suburban'/f"p{d['layout']-1}.json").read_text())
    designs=parcel_catalog.DesignPool(d['layout'],d['seed'])
    # Centre small scene windows on a mixed-use corridor.
    cx,cy=src['hubs'][0]
    cx=max(-max(0,500-W/2),min(cx,max(0,500-W/2)))
    cy=max(-max(0,500-D/2),min(cy,max(0,500-D/2)))
    def inside(x,y,w=0,h=0):return abs(x)+w<=W/2 and abs(y)+h<=D/2
    d.update(parks=[],trees=[])
    for i in range(-ceil(W/2000),ceil(W/2000)+1):
        for j in range(-ceil(D/2000),ceil(D/2000)+1):
            if abs(i*1000-cx)>=500+W/2 or abs(j*1000-cy)>=500+D/2:continue
            sx,sy=(-1)**i,(-1)**j
            def point(x,y):return x*sx+1000*i-cx,y*sy+1000*j-cy
            if src['park']:
                x,y,w,h,name=src['park']
                X,Y=point(x,y)
                if inside(X,Y,w/2,h/2):d['parks'].append((X,Y,w,h,name))
            for x,y,s,k in src['grove']:
                X,Y=point(x,y)
                if inside(X,Y,2,2):d['trees'].append((X,Y,s,k))
            segments={}
            for r in src['roads']:
                pts=[point(*p) for p in r['pts']]
                for first,chain in clipped(pts,W,D):
                    length=sub.sn.polyline_length(chain)
                    if length<.1:continue
                    ends=[r['ends'][0] and first<.01,r['ends'][1] and first+length>r['length']-.01]
                    number=len(d['roads'])+1
                    new=dict(r,pts=chain,id=number,ends=ends,length=length)
                    d['roads'].append(new)
                    segments.setdefault(r['id'],[]).append((first,new))
            for original in src['lots']:
                p=original.copy()
                p['x'],p['y']=point(p['x'],p['y'])
                a=original['angle']
                p['angle']=atan2(sx*sin(a),sy*cos(a))
                p['side']*=sx*sy
                if not all(inside(x,y) for x,y in sub.corners(sub.lot_rect(p))):continue
                for first,r in segments.get(p['road'],[]):
                    if p['w']/2<=p['s']-first<=r['length']-p['w']/2:break
                else:continue
                p.update(road=r['id'],s=p['s']-first,id=f"{i}.{j}/"+p['id'])
                p['seed']=designs.take(p['kind'])
                parcel(d,p)
    if not d['buildings']:
        # A small crop can miss every complete parcel. Centre a single fitting lot.
        options=[k for k,(w,h,_) in sub.SIZES.items() if w<=W and h<=D]
        if options:
            k=min(options,key=lambda k:abs(sub.SIZES[k][0]-W*.6))
            w,h,setback=sub.SIZES[k]
            d.update(roads=[],trees=[],parks=[])
            parcel(d,dict(kind=k,seed=designs.take(k),x=0,y=-h/2,angle=0,
                          w=w,d=h,setback=setback,id='S-1',road=-1))


def parcel(d,p):
    k=p['kind']
    yaw=p['angle']
    X,Y=p['x'],p['y']
    h=exposure(d,X-sin(yaw)*p['d']/2,Y+cos(yaw)*p['d']/2,k,p['id'])
    p['grade']=g=geometry_grade(d,h)
    args=k,p['seed'],g,p['w'],p['d']
    if k in sub.BUSINESS:
        rule=suburb_failure.describe(*args,damage_seed=0)
        a,b,w,t,height=2,suburb_failure.FRONT,rule['width'],rule['depth'],rule['height']*rule['levels']
    else:
        rule=residential_failure.describe(*args,p['setback'])
        if k in sub.HOMES:
            w,t,_=residential_failure.homes.ENVELOPE[k]
            a,b=0,p['setback']
        else:
            spec,_=residential_failure.attached_layout(k,p['seed'],p['w'],p['d'])
            a,b,w,t=spec['center'],spec['setback'],spec['span'],spec['back']-spec['setback']
        height=3.1*rule['levels']
    for src in rule.pop('sources'):
        d['sources'].append(impact.transform(src,X,Y,yaw,p['id']+'/'))
    d['buildings'].append(dict(id=p['id'],kind=k,origin=[X,Y,0],yaw=yaw,width=w,depth=t,height=height,
        x=X+a*cos(yaw)-b*sin(yaw),y=Y+a*sin(yaw)+b*cos(yaw),lot=p,
        asset=parcel_catalog.variant(k,p['seed'],g),design_id=parcel_catalog.code(k,p['seed']),
        library='suburban/'+parcel_catalog.filename(k,p['seed']),
        asset_grade=g,grade=h['grade'],hazard=h,rule=rule))


def total_losses(d,rate):
    """Select from exposed major sites, then replace their old debris sources."""
    if not isfinite(rate) or not 0<=rate<=1:raise ValueError('Collapse rate must be between 0 and 1')
    d['collapse_rate']=rate
    if not rate or d['disaster']!='earthquake' or d['level']!=3:return
    urban=d['locality']=='urban'
    if urban:import urban_collapse as model
    else:import residential_collapse as model
    replaced=set()
    sources=[]
    for b in d['buildings']:
        if b['asset_grade']!=2:continue
        if not (model.supports(b) if urban else b['kind'] in model.KINDS):continue
        site=b['id']
        if rate < 1 and seismic.loss_threshold(d['seed'],site,*b['origin'][:2])>=rate:continue
        b['collapse']=True
        b['collapse_seed']=f"{d['seed']}/{site}"
        b['variant_key']='collapse/'+b['asset']+'/'+b['collapse_seed']
        replaced.add(site)
        for local in model.sources(b):
            src=impact.transform(local,*b['origin'][:2],b['yaw'],site+'/')
            src['building']=site
            sources.append(src)
    if replaced:
        def owner(s):
            return s['building'] if urban else s['key'].rsplit('/',1)[0]
        d['sources']=[s for s in d['sources'] if owner(s) not in replaced]+sources


def create(locality,width,depth,disaster,level,seed,layout,root=DEFAULT,profile='rolling',terrain_seed=None,collapse_rate=.17,wind_heading=None):
    if not all(isfinite(t) and t>0 for t in (width,depth)):raise ValueError('Positive finite dimensions required')
    if locality not in ('urban','suburban') or disaster not in hazards.DISASTERS:raise ValueError('Unknown scenario')
    if layout not in (1,2,3) or level not in range(4):raise ValueError('Invalid layout or level')
    d=dict(schema='disasterworld.scene/1',units='m',up='Z',yaw_unit='radians',locality=locality,
           width=width,depth=depth,seed=seed,level=level,layout=layout,disaster=disaster,
           buildings=[],roads=[],sources=[])
    if wind_heading is not None:
        if disaster not in ('hurricane','tornado') or not isfinite(wind_heading):
            raise ValueError('A finite wind heading requires a hurricane or tornado')
        d['wind_heading_deg']=float(wind_heading)%360.
        d['wind_heading_override']=True
    if locality=='urban':
        models,index=urban(d,Path(root))
    else:
        suburban(d,Path(root))
    import groundquake
    groundquake.prepare(d)
    total_losses(d,collapse_rate)
    if disaster=='earthquake' and level:
        # Legacy plans and their survivor banks retain the original glazing.
        d['seismic_glazing_model']=1
        d['seismic_region_model']=1
        if locality=='urban':
            import seismic_bays
            seismic_bays.prepare(d,models,index)
            seismic.side_contacts(d)
            seismic.confine_runout(d)
        else:
            import seismic_homes,seismic_rows
            seismic_homes.prepare(d)
            seismic_rows.prepare(d)
    terrain.prepare(d,profile,terrain_seed)
    if disaster=='fire' and level:
        import fire_spread
        fire_spread.prepare(d)
    if disaster=='hurricane' and level:
        import stormwater
        stormwater.prepare(d)
    if disaster in ('hurricane','tornado') and level:
        import wind
        wind.prepare(d)
    return d

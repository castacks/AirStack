"""Wind recipes and fall corridors shared by the planner and Blender."""
from math import atan2, ceil, cos, hypot, sin, pi
from random import Random
import impact, hazards
from suburb_homes import ENVELOPE, plan as house_plan


def bounds(site):
    """Main envelope in the local coordinates of the actual library asset."""
    lot = site.get('lot')
    if not lot:
        return -site['width']/2,site['width']/2,-7.,17.
    if site['kind'] in ENVELOPE:
        w,d,_,wing,c,_,drive,_ = house_plan(site['kind'],lot['seed'])
        if not wing:return c-w/2,c+w/2,lot['setback'],lot['setback']+d
        return min(c-w/2,drive-wing/2),max(c+w/2,drive+wing/2),lot['setback'],lot['setback']+d
    x,y = site['origin'][:2]
    u,v = cos(site['yaw']),sin(site['yaw'])
    a = (site['x']-x)*u+(site['y']-y)*v
    t = (site['y']-y)*u-(site['x']-x)*v
    return a-site['width']/2,a+site['width']/2,t,t+site['depth']


def tornado_exposure(plan, b):
    """Integrate the narrow track over the rotated building, excluding yards."""
    x0,x1,y0,y1=bounds(b)
    x,y=b['origin'][:2]
    u,v=cos(b['yaw']),sin(b['yaw'])
    def probes(a,c):
        n=max(2,ceil((c-a)/8))
        return [a+(c-a)*(.06+.88*i/n) for i in range(n+1)]
    samples=[]
    for i in probes(x0,x1):
        for j in probes(y0,y1):
            h=hazards.wind_at(plan,x+u*i-v*j,y+v*i+u*j)
            h['track_point_local']=[i,j]
            samples.append(h)
    # Use the same near-track reference at every level so transport does
    # not flip when the corridor grows to cover the opposite wing.
    result=min(samples,key=lambda h:abs(h['track_distance'])).copy()
    peak=max(h['wind'] for h in samples)
    mean=sum(h['wind'] for h in samples)/len(samples)
    strength=.61*peak+.39*mean
    style=b['rule'].get('style',b['kind'])
    response=strength*hazards._exposure(style,'tornado')
    result.update(peak_wind=peak,mean_wind=mean,wind=strength,intensity=strength,
                  grade=hazards.damage_grade(response))
    return result


def prepare(plan):
    plan['wind_model']=3
    plan['wind_region_model']=1
    plan.setdefault('wind_heading_deg',hazards._pattern(plan['seed'],plan['disaster'])[0]*180/pi%360.)
    for b in plan['buildings']:
        if plan['disaster']=='tornado':
            b['hazard']=tornado_exposure(plan,b)
            b['grade']=b['hazard']['grade']
        if not b['grade']:continue
        b['wind_damage'] = dict(event=plan['disaster'],disaster=plan['disaster'],
            level=plan['level'],strength=b['hazard']['wind'],
            direction=b['hazard']['direction'],seed=f"{plan['disaster']}/{plan['seed']}/{b['id']}")

        b['wind_damage'].update(region_model=1,field={k:plan[k] for k in
            ('seed','disaster','level','width','depth','wind_heading_deg')})


def fragments(b, points, roof, origin, roof_points=(), envelope_points=(), heavy=False,
              measured=None):
    """Use only real mesh failures. Local glass fall cannot crush a car."""
    info=b['wind_damage']
    def local_angle(x,y):
        if info.get('region_model'):
            from wind_regions import field
            return field(b,x,y)['direction']-b['yaw']
        return info['direction']-b['yaw']
    x0,x1,y0,y1=bounds(b)
    # Keep glass and minor shedding local. Measured severe roof and
    # cladding failures get a separate, obstruction-aware flight pass.
    fly=info['event'] in ('tornado','hurricane')
    lot=b.get('lot')
    box=(-lot['w']/2+.22,lot['w']/2-.22,.2,lot['d']-.2) if lot else (-15,15,-22.9,22.75)
    def limited(x,y,a,d):
        for low,high,p,u in ((box[0],box[1],x,cos(a)),(box[2],box[3],y,sin(a))):
            if not low<=p<=high:return 0
            if abs(u)>1e-6:d=min(d,((high if u>0 else low)-p)/u)
        return d
    emitted=set()
    for k in range(0,len(points),3):
        x,y,z=points[k:k+3]
        gap,a=min(((abs(x-x0),pi),(abs(x-x1),0),(abs(y-y0),-pi/2),(abs(y-y1),pi/2)))
        if gap>1.5:continue
        key=(a,round((y if a in (0,pi) else x)/2))
        if key in emitted:continue
        emitted.add(key)
        # Project the broken opening onto its exterior. Wind blowing into
        # a broken window can carry most of the glass inside.
        if a==pi:x=x0
        elif a==0:x=x1
        elif a<0:y=y0
        else:y=y1
        angle=local_angle(x,y)
        bearing=a+.51*sin(angle-a)
        reach=min(3.25,.86+.086*max(0,z))*(1+.29*cos(angle-a))
        reach=limited(x,y,bearing,reach)
        if reach>.35:yield _source(b,k,x,y,z,bearing,reach,'glass')
    for k in range(0,len(envelope_points),3):
        x,y,z=envelope_points[k:k+3]
        _,a=min(((abs(x-x0),pi),(abs(x-x1),0),(abs(y-y0),-pi/2),(abs(y-y1),pi/2)))
        angle=local_angle(x,y)
        bearing=a+.94*sin(angle-a)
        reach=limited(x,y,bearing,(3.2+min(6.,z*.25))*info['strength'])
        if fly or reach>.35:
            yield _source(b,f'panel{k//3}',x,y,z,bearing,reach,'metal')
    # A complete roof, storey or swept dwelling can release more than
    # one strip per eave. Use the measured aggregate once per failed wing.
    part=measured if measured is not None else {}
    centres=part.get('wind_loss_centres',())
    if centres:
        for k,(area,floors) in enumerate(zip(part['wind_loss_areas'],part['wind_loss_floors'])):
            x,y,z=centres[3*k:3*k+3]
            src=_source(b,f'structure{k}',x,y,z,local_angle(x,y),1.,'timber')
            src.update(lost_m2=float(area),lost_floors=int(floors),structure=part['wind_structure'])
            yield src
        return
    breaks=roof_points or origin or ()
    for i in range(0,len(breaks),3):
        if not roof:continue
        # Transport torn cladding across the roof to the downwind eave.
        x,y,z=breaks[i:i+3]
        angle=local_angle(x,y)
        x=max(x0,min(x1,x));y=max(y0,min(y1,y))
        u,v=cos(angle),sin(angle)
        t=min(((x1 if u>0 else x0)-x)/u if abs(u)>1e-6 else 1e6,
              ((y1 if v>0 else y0)-y)/v if abs(v)>1e-6 else 1e6)
        reach=(3.5+min(z,30)*.18)*info['strength']
        if info['event']=='tornado':reach*=1.62
        launch=[b['origin'][0]+x*cos(b['yaw'])-y*sin(b['yaw']),
                b['origin'][1]+x*sin(b['yaw'])+y*cos(b['yaw']),b['origin'][2]+z]
        x,y=x+t*u,y+t*v
        reach=limited(x,y,angle,reach)
        if fly or reach>.35:
            mat='metal' if roof=='flashing' else 'shingle'
            holes=part.get('wind_roof_holes',())
            n_cover=part.get('wind_cover_regions',0)
            cover_index=i//3-(len(breaks)//3-n_cover)
            if holes:
                if holes[i//3]>0:mat='timber'
            elif n_cover and cover_index>=0:
                mat='shingle'
            elif heavy and i%6==0 and not info.get('region_model'):mat='timber'
            src=_source(b,f'edge{i//3}',x,y,z,angle,reach,mat)
            src['launch']=launch
            if 'wind_roof_areas' in part:
                src['cover_m2']=float(part['wind_roof_areas'][i//3])
            elif n_cover and cover_index>=0:
                src['cover_m2']=float(part['wind_cover_areas'][cover_index])
            elif 'cover_loss_m2' in part:
                src['cover_m2']=float(part['cover_loss_m2'])*3/len(breaks)
            yield src


def _source(b,k,x,y,z,a,reach,mat):
    major=mat=='timber'
    src=impact.source(f"wind-{k}",x,y,a,2.2 if major else 1.1,max(.35,reach),max(.25,z),mat,2 if major else 1)
    src=impact.transform(src,*b['origin'][:2],b['yaw'],b['id']+'/')
    src.update(building=b['id'],wind=True,mesh_reach=src['reach'],face=0,
               scatter_seed=b['wind_damage']['seed']+'/'+str(k))
    return src


def _clearance(box,x,y,u,v,reach,radius):
    """Clip a swept disk against a rotated building envelope."""
    ox,oy,c,t,left,right,front,rear=box
    near,far=0.,reach
    for p,d,a,b in ((c*(x-ox)+t*(y-oy),c*u+t*v,left,right),
                    (c*(y-oy)-t*(x-ox),c*v-t*u,front,rear)):
        if abs(d)<1.e-9:
            if p<a-radius or p>b+radius:return reach
            continue
        lo,hi=(a-radius-p)/d,(b+radius-p)/d
        near,far=max(near,min(lo,hi)),min(far,max(lo,hi))
        if near>far:return reach
    return near


def _cells(x0,y0,x1,y1):
    for i in range(int(x0//20),int(x1//20)+1):
        for j in range(int(y0//20),int(y1//20)+1):
            yield i,j


def _support(plan,surface):
    """Index rigid lots, block walks and the independently graded roads."""
    pads,roads={},{}
    urban=plan['locality']=='urban'
    if urban:from urban_grading import support
    def pad(x,y,c,t,a,b,z):
        for cell in _cells(x-a-b,y-a-b,x+a+b,y+a+b):
            pads.setdefault(cell,[]).append((x,y,c,t,a,b,z))
    if urban:
        for block in plan.get('blocks',()):
            pad(block['x'],block['y'],1,0,34,34,None)
    else:
        for site in plan['buildings']:
            x,y,z=site['origin']
            c,t=cos(site['yaw']),sin(site['yaw'])
            lot=site['lot']
            d=lot['d']/2
            pad(x-t*d,y+c*d,c,t,lot['w']/2,d,z)
        for x,y,w,d,_ in plan.get('parks',()):
            pad(x,y,1,0,w/2,d/2,surface(x,y) if surface else 0)
        for road in plan.get('roads',()):
            half=road['width']/2
            margin=half+3.05
            for (x,y),(X,Y) in zip(road['pts'],road['pts'][1:]):
                u,v=X-x,Y-y
                for cell in _cells(min(x,X)-margin,min(y,Y)-margin,max(x,X)+margin,max(y,Y)+margin):
                    roads.setdefault(cell,[]).append((x,y,u,v,1/max(.001,u*u+v*v),half))
            for tip,(x,y) in zip(road['ends'],(road['pts'][0],road['pts'][-1])):
                if tip:
                    for cell in _cells(x-14.65,y-14.65,x+14.65,y+14.65):
                        roads.setdefault(cell,[]).append((x,y,0,0,0,14.65))
    def ground(x,y):
        cell=int(x//20),int(y//20)
        h=surface(x,y) if surface else 0.
        if urban and surface:h=support(surface,x,y,h)
        for X,Y,c,t,a,b,z in pads.get(cell,()):
            if abs((x-X)*c+(y-Y)*t)<a and abs((y-Y)*c-(x-X)*t)<b:
                return h+.005 if urban else (surface.yard(x,y,z) if surface else z)+.011
        if urban:return h+(.005 if min(plan['width'],plan['depth'])<80 else -.145)
        edge=4.
        for X,Y,u,v,inv,half in roads.get(cell,()):
            f=max(0,min(1,((x-X)*u+(y-Y)*v)*inv))
            gap=((x-X-u*f)**2+(y-Y-v*f)**2)**.5-half
            if inv or gap<0:edge=min(edge,gap)
        if edge<3.05:
            return (surface.street(x,y) if surface else 0.)+(-.112 if edge<0 else .008 if edge<1.42 else .017)
        # Match the terrain actually drawn between the private lawns.
        if surface:return surface.ground(x,y)+.004
        if '_flat_ground' in plan:return plan['_flat_ground'](x,y)+.004
        return .002
    return ground


def _payload(s,b):
    """Budget fragments by measured area. Represent bundles as one torn panel."""
    rng=Random(s['scatter_seed']+'/breakup')
    area=s.get('lost_m2',0.)
    cover=s.get('cover_m2',0.)
    if area:
        count=round(area*(1.63 if s['lost_floors'] else 1.06))
    elif cover:
        count=ceil(cover*(2.5 if s.get('fixture')=='shed' else 1.02 if s['material']=='timber' else 1.46))
    else:
        count=rng.randint(3,6) if b['grade']>1 else rng.randint(1,3)
    for i in range(max(1,count)):
        kind=s['material']
        if area:
            kind=rng.choices(('frame','timber','deck','siding','shingle'),
                (7,39,17,16,21) if s['lost_floors'] else (5,30,26,0,39))[0]
        elif cover and kind=='timber' and i:kind=rng.choice(('timber','deck','shingle'))
        if kind=='frame':length,width=rng.uniform(2.1,4.6),rng.uniform(.82,1.85)
        elif kind=='deck':length,width=rng.uniform(1.,2.55),rng.uniform(.46,1.23)
        elif kind=='siding':length,width=rng.uniform(.7,3.1),rng.uniform(.105,.32)
        elif kind=='timber':length,width=rng.uniform(.65,3.65),rng.uniform(.075,.21)
        elif kind=='metal':
            length=rng.uniform(.53,1.94)
            width=length*rng.uniform(.18,.61)
        else:length,width=rng.uniform(.24,.93),rng.uniform(.13,.4)
        yield i,kind,length,width


def _off_lot(b,x,y):
    c,t=cos(b['yaw']),sin(b['yaw'])
    dx,dy=x-b['origin'][0],y-b['origin'][1]
    u,v=c*dx+t*dy,c*dy-t*dx
    if 'lot' in b:
        return abs(u)>b['lot']['w']/2 or not 0<=v<=b['lot']['d']
    return abs(u)>15 or not -7<=v<=23


def _flight(plan,blocks,own,b,s,kind,radius,rng):
    """Follow the local flow along a broken line, checking each leg.

    Large pieces leave different points on the failed wing. Low, upwind
    facade sheets are sheltered by their own wall. Lofted pieces can clear
    low obstacles on the rising part of the arc but must land outside walls.
    """
    ox,oy,c,t,left,right,front,rear=own
    wx,wy=s['x'],s['y']
    up=s['height']
    if 'lost_m2' in s:
        footprint=s['lost_m2']/max(1,s['lost_floors'])
        r=.42*footprint**.5
        i=max(left,min(right,c*(wx-ox)+t*(wy-oy)+rng.uniform(-r,r)))
        j=max(front,min(rear,c*(wy-oy)-t*(wx-ox)+rng.uniform(-r,r)))
        wx,wy=ox+c*i-t*j,oy+t*i+c*j
        if s['lost_floors']:up*=rng.uniform(.72,1.48)
    launch=s.get('launch',[wx,wy,b['origin'][2]+up])
    flow=hazards.wind_at(plan,wx,wy)
    angle=flow['direction']
    strength=flow['wind'] if s.get('fixture') else .62*b['wind_damage']['strength']+.38*flow['wind']
    tornado=plan['disaster']=='tornado'
    # Tornado surveys show convergence across a translating track. Use a
    # wider fan for light airborne pieces, with correlated motion per wing.
    envelope='/wind-panel' in s['key']
    pressure=cos(s['angle']-angle) if envelope else 1.
    if envelope:
        angle=s['angle']+.35*sin(angle-s['angle'])
    spread=.48 if tornado else .285
    drift=rng.triangular(-spread,spread,0.)
    if tornado and kind in ('shingle','siding'):drift*=1.35
    angle+=drift
    factor={'frame':.58,'deck':.88,'timber':.71,'siding':1.04,'metal':.92,'shingle':1.15}[kind]
    reach=(4.+(86. if tornado else 47.)*strength**2+.51*min(up,30))*factor
    reach*=.57+.43*pressure
    distance=reach*(.09+.91*rng.random()**1.43)
    if distance<radius+.2:return
    lift=distance*rng.uniform(.13,.34) if tornado else distance*rng.uniform(.055,.16)
    x,y=wx,wy
    remaining=distance
    travelled=0.
    struck=None
    last_clear=None
    while remaining>1.e-5:
        if travelled:
            flow=hazards.wind_at(plan,x,y)
            angle+=.64*sin(flow['direction']+drift*.65-angle)
        u,v=cos(angle),sin(angle)
        step=min(remaining,8.)
        free=step
        first=step
        nearby={}
        for cell in _cells(min(x,x+u*step)-radius,min(y,y+v*step)-radius,
                           max(x,x+u*step)+radius,max(y,y+v*step)+radius):
            nearby.update(blocks.get(cell,{}))
        for uid,(box,top) in nearby.items():
            if uid==b['id'] and not s.get('fixture'):continue
            f=_clearance(box,x,y,u,v,step,radius)
            first=min(first,f)
            if f>=free:continue
            # Require the entire piece to clear the building before descent.
            back=_clearance(box,x+u*remaining,y+v*remaining,-u,-v,remaining,radius)
            enter=(travelled+f)/distance
            leave=1-back/distance
            def altitude(k):
                return launch[2]-b['origin'][2]+4*lift*k
            if back and all(b['origin'][2]+(1-k)*altitude(k)>top+radius for k in (enter,leave)):
                continue
            struck=uid
            free=f
        # A lofted piece may turn over a low roof, then lose clearance
        # while still above that building. Keep its last possible ground
        # position before entry, including the full radius of the fragment.
        if first>.08:
            d=first-.08
            last_clear=(x+d*u,y+d*v,angle,travelled+d)
        if struck:
            free=max(0.,free-rng.uniform(.08,.88))
        travelled+=free
        x,y=x+free*u,y+free*v
        if struck:break
        remaining-=step
    # Clearance along an earlier tangent is insufficient on a curved
    # path. Never lower a fragment through a nearby building to the lawn.
    if any(_clearance(box,x,y,0,0,1,radius)<1 for box,_ in nearby.values()):
        if last_clear is None:return
        x,y,angle,travelled=last_clear
    if travelled<radius+.12:return
    if abs(x)+radius>plan['width']/2 or abs(y)+radius>plan['depth']/2:return
    if _clearance(own,x,y,0,0,1,radius)<1:return
    # Distinguish the direction of travel from the final rotation on impact.
    return launch,x,y,atan2(y-launch[1],x-launch[0]),angle,struck


def transport(plan,surface=None):
    """Resolve wind-borne fragments against terrain, flood stages and structures."""
    if plan['disaster'] not in ('tornado','hurricane') or not plan['level']:return
    if not any(s.get('wind') and s['material']!='glass' and 'landing' not in s
               for s in plan['sources']):return
    buildings={b['id']:b for b in plan['buildings']}
    ground=_support(plan,surface)
    flood=None
    if 'stormwater' in plan:
        import stormwater
        flood=stormwater.stage_lookup(plan)
    blocks={}
    slabs={s['building'] for s in plan['sources'] if s.get('structure')=='slab'}
    for bid,b in buildings.items():
        x,y,z=b['origin']
        c,t=cos(b['yaw']),sin(b['yaw'])
        a,h,f,r=bounds(b)
        extent=max(abs(a),abs(h))+max(abs(f),abs(r))
        for cell in _cells(x-extent,y-extent,x+extent,y+extent):
            blocks.setdefault(cell,{})[bid]=((x,y,c,t,a,h,f,r),z+(1.1 if bid in slabs else b['height']))
    out=[]
    for s in plan['sources']:
        if not s.get('wind') or 'landing' in s or s['material']=='glass':
            out.append(s)
            continue
        b=buildings[s['building']]
        own=blocks[int(b['origin'][0]//20),int(b['origin'][1]//20)][b['id']][0]
        for i,kind,length,width in _payload(s,b):
            rng=Random(s['scatter_seed']+f'/flight/{i}')
            radius=.5*hypot(length,width)+.052
            result=_flight(plan,blocks,own,b,s,kind,radius,rng)
            if not result:continue
            launch,X,Y,bearing,angle,struck=result
            yaw=angle+rng.triangular(-1.5,1.5,0.)
            c,t=cos(yaw)*length/2,sin(yaw)*length/2
            f,g=-sin(yaw)*width/2,cos(yaw)*width/2
            support=[ground(X+i*c+j*f,Y+i*t+j*g) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
            z=ground(X,Y)
            stage=flood(X,Y) if flood and kind in ('frame','deck','timber','siding') else None
            floating=stage is not None and stage>max(support+[z])+.045
            if floating:
                z=stage-.012
                support=[z]*4
            if max(support+[z])-min(support+[z])>.18+.18*length:continue
            material={'frame':'timber','deck':'timber','siding':'shingle'}.get(kind,kind)
            # The footprint for contact is the landed object, never its path.
            rec=dict(s,z=z,support=support,key=s['key']+f'.{i}',launch=launch,bearing=bearing,
                     landing=[X,Y,yaw,length,width],component=kind,material=material,
                     grade=0 if floating else 2 if kind in ('timber','frame') else 1,
                     travel_m=hypot(X-launch[0],Y-launch[1]),off_lot=_off_lot(b,X,Y),
                     x=X+sin(yaw)*width/2,y=Y-cos(yaw)*width/2,
                     angle=yaw+pi/2,width=length-.3*width,
                     reach=width,mesh_reach=width,
                     scatter_seed=s['scatter_seed']+f'.{i}')
            if floating:rec['floating']=True
            if struck:rec['blocked_by']=struck
            out.append(rec)
    plan['sources'][:]=out



def private_yards(plan,scene):
    """Resolve driveway vehicles in world space and overturn exposed carts."""
    from ast import literal_eval
    from mathutils import Matrix
    import landscape as land,streets
    sites={b['id']:b for b in plan['buildings']}
    cells={}
    for s in plan['sources']:
        if 'landing' in s and s['material'] in ('timber','metal'):
            cells.setdefault((int(s['x']//20),int(s['y']//20)),[]).append(s)
    n=0
    for owner in list(scene.objects):
        if not owner.get('asset_key'):continue
        b=sites[owner['id']]
        box=bounds(b)
        lot=b['lot']
        base=owner.instance_collection
        fresh=None
        for child in list(base.objects):
            src=child.instance_collection
            if not src:continue
            cart=src.name.startswith("Shared ('cart',")
            if not cart and not src.name.startswith("Shared ('car',"):continue
            pose=owner.matrix_basis@child.matrix_basis
            x,y,z=pose.translation
            if cart:
                field=hazards.wind_at(plan,x,y)
                rng=Random(f"{plan['disaster']}/bin/{plan['seed']}/{b['id']}/{child.location.x:.3f}/{child.location.y:.3f}")
                if field['wind']<rng.uniform(.48,.84):continue
                angle=field['direction']-b['yaw']+rng.uniform(-.32,.32)
                a,d,_=child.location
                # A wall checks a bin that would otherwise blow into it.
                for change in (0,.9,-.9,1.48,-1.48):
                    theta=angle+change
                    X,Y=a+.61*cos(theta),d+.61*sin(theta)
                    if abs(X)>lot['w']/2-.51 or Y<.51:continue
                    if not (box[0]-.59<X<box[1]+.59 and box[2]-.6<Y<box[3]+.6):break
                else:continue
                clone=child.copy()
                clone.matrix_basis=(Matrix.Translation((X,Y,.343))@Matrix.Rotation(theta,4,'Z')
                                    @Matrix.Translation((-.55,0,0))@Matrix.Rotation(pi/2,4,'Y'))
                clone['wind_tipped']=True
                n+=1
            else:
                _,coat,model,_=literal_eval(src.name[7:src.name.rfind(')')+1])
                near=[s for cell in _cells(x-6,y-6,x+6,y+6) for s in cells.get(cell,())]
                result=impact.resolve(near,x,y,pose.to_euler().z,*streets.FLEET[model].footprint)
                if not result:continue
                clone=child.copy()
                hit=impact.car_hit(result)
                clone.instance_collection=land.template(('car',coat,model,hit),streets.car,coat,model,hit)
                impact.tag(clone,result)
                clone['wind_contact']=True
            if fresh is None:
                fresh=owner.instance_collection=base.copy()
            fresh.objects.unlink(child)
            fresh.objects.link(clone)
    scene['wind_tipped_bins']=n


def _landing_cells(sources):
    """Broad phase for resting fragments, independent of impact severity."""
    cells={}
    for s in sources:
        if 'landing' not in s or s.get('floating'):continue
        x,y,_,length,width=s['landing']
        radius=.5*hypot(length,width)
        for cell in _cells(x-radius,y-radius,x+radius,y+radius):
            cells.setdefault(cell,[]).append(s)
    return cells


def _overlaps(cells,x,y,radius):
    """All pieces touching a conservative object footprint, once per key."""
    seen=set()
    for cell in _cells(x-radius,y-radius,x+radius,y+radius):
        for src in cells.get(cell,()):
            if src['key'] in seen:continue
            seen.add(src['key'])
            a,b,yaw,length,width=src['landing']
            c,t=cos(yaw),sin(yaw)
            u=abs((x-a)*c+(y-b)*t)-length*.5
            v=abs((y-b)*c-(x-a)*t)-width*.5
            if hypot(max(0.,u),max(0.,v))<=radius:yield src


def _fixture_support(sources):
    """Seat all arriving pieces, including light sheets and second impacts.

    Damage records keep the strongest hit per prop. A second piece still
    needs to land on that car, shed or table. Build one mesh tree at a time
    only for nearby props, with their final damage, transforms and grade.
    """
    import bpy
    from mathutils.bvhtree import BVHTree
    cells=_landing_cells(sources)
    samples={}
    if not cells:return samples
    def register(ob,parent=None):
        part=ob.instance_collection
        if not part:return
        kind=ob.get('fixture_kind') or ob.get('public_kind') or ob.get('target_kind')
        if kind=='car' or ob.get('curb_vehicle') or part.name.startswith("Shared ('car',"):
            radius=3.2
        elif kind in ('shed','table','condenser','dumpster','bench','boxes') or part.name.startswith((
                "Shared ('_garden_shed',","Shared ('table',","Shared ('_condenser',",
                "Shared ('dumpster',","Shared ('yard dumpster',","Shared ('bench',","Shared ('boxes',")):
            radius=2.8
        else:return
        pose=parent.matrix_basis@ob.matrix_basis if parent else ob.matrix_basis
        nearby=list(_overlaps(cells,*pose.translation.xy,radius))
        if not nearby:return
        for child in part.objects:
            if child.type!='MESH' or not child.data.polygons:continue
            matrix=pose@child.matrix_basis
            tree=BVHTree.FromPolygons([matrix@v.co for v in child.data.vertices],
                                      [p.vertices[:] for p in child.data.polygons])
            for s in nearby:
                x,y,yaw,length,width=s['landing']
                c,t=cos(yaw),sin(yaw)
                n,m=max(2,ceil(length/.21)),max(2,ceil(width/.21))
                for i in range(n+1):
                    f=i/n-.5
                    for j in range(m+1):
                        g=j/m-.5
                        pt=(x+c*f*length-t*g*width,y+t*f*length+c*g*width,s['z']+5)
                        hit=tree.ray_cast(pt,(0,0,-1),6)[0]
                        if hit:samples.setdefault(s['key'],[]).append((f,g,hit.z+.005))
    for ob in bpy.context.scene.objects:
        part=ob.instance_collection
        if not part:continue
        if ob.get('asset_key') or part.name.startswith(("Shared ('block',","Shared ('park',")):
            for child in part.objects:register(child,ob)
        else:register(ob)
    return samples


def _resting_plane(heights,center,length,width,contacts=(),pool=()):
    """Fit a rigid underside in both axes, including deck and rim contacts."""
    samples=[(-.5,-.5,heights[0]),(.5,-.5,heights[1]),
             (.5,.5,heights[2]),(-.5,.5,heights[3]),(0.,0.,center)]
    if contacts:samples.extend(contacts)
    samples.extend(pool)
    def height(a,b):return max(h-a*i-b*j for i,j,h in samples)
    # A step under a narrow strip must not stretch its width up a kerb or
    # a pool wall. Keep the high edge supported and limit each rise/run.
    dx=max(-.8*length,min(.8*length,(heights[1]+heights[2]-heights[0]-heights[3])*.5))
    dy=max(-.8*width,min(.8*width,(heights[2]+heights[3]-heights[0]-heights[1])*.5))
    if contacts or pool:
        # Minimise elevation of the centre. A panel touching just one side
        # of a vehicle may need to tip across its width as well as its span.
        dx=min([dx]+[m*length*.16 for m in range(-5,6)],key=lambda a:height(a,dy))
        dy=min([dy]+[m*width*.16 for m in range(-5,6)],key=lambda b:height(dx,b))
    return height(dx,dy),dx,dy


def _landed(s,mat,contacts):
    import geo
    x,y,yaw,length,width=s['landing']
    c,t=cos(yaw),sin(yaw)
    def point(i,j,z):
        return x+c*i*length-t*j*width,y+t*i*length+c*j*width,z
    z,dx,dy=_resting_plane(s['support'],s['z'],length,width,contacts,s.get('pool_support',()))
    rng=Random(s['scatter_seed'])
    def beam(a,b,f,g,h,thick,finish):
        verts=[]
        for i,j,k in geo.cube:
            p,q=a if i<0 else b,f if j<0 else g
            verts.append(point(p,q,z+dx*p+dy*q+h+.5*(k+1)*thick))
        geo.poly(verts,geo.quads,finish)
    kind=s.get('component')
    if kind in ('frame','deck'):
        # Broken roof sheathing. Leave the battens attached to larger panels.
        ends=[(.48,-.45),(rng.uniform(.16,.39),rng.uniform(-.04,.2)),(.49,.32),(.38,.49)]
        outline=[(-.5,-.49),(.38,-.49),*ends,(rng.uniform(-.44,-.18),.48),(-.49,rng.uniform(.22,.47))]
        verts=[point(i,j,z+dx*i+dy*j+h) for h in (0,.022) for i,j in outline]
        faces=[tuple(reversed(range(8))),tuple(range(8,16))]
        faces.extend((i,(i+1)%8,8+(i+1)%8,8+i) for i in range(8))
        geo.poly(verts,faces,rng.choice(('sheathing underside','old plywood','old plywood')))
        if kind=='frame':
            for v in (-.39,.0,.39):
                beam(-.49,rng.uniform(.27,.49),v-.027,v+.027,.022,.098,'fractured pine')
            beam(-.47,-.43,-.45,.45,.12,.048,'old plywood')
            finish=rng.choice(('wind siding','wet shingle','old plywood'))
            for j in range(rng.randrange(1,6)):
                beam(-.41,rng.uniform(-.22,.36),-.41+.16*j,-.27+.16*j,.12,.016,finish)
    elif mat=='oak':
        thick=rng.uniform(.036,.082)
        beam(-.5,.44,-.5,.5,0.,thick,rng.choice(('fractured pine','oak','old plywood')))
        beam(.44,.5,-.38,rng.uniform(-.16,.36),0.,thick*.76,'fractured pine')
    else:
        # Rip one lip upward instead of stamping pristine rectangles.
        if kind=='siding':mat='wind siding'
        lift=width*rng.uniform(.045,.23) if kind in ('shingle','siding') else width*rng.uniform(.12,.54)
        lip=rng.uniform(.14,.39)
        verts=[point(i,j,z+dx*i+dy*j+(.008 if j<.5 else lift*(1+i)))
               for j in (-.5,lip,.5) for i in (-.5,.5)]
        geo.poly(verts,[(0,1,3,2),(2,3,5),(2,5,4)],mat)


def draw(plan,surface):
    import geo
    from urban_grading import support
    from botany import weather
    from suburb_plan import BUSINESS
    weather('sheathing underside','#483e35','#8e7964',3.1,38,.008)
    weather('old plywood','#6c4d39','#bd9162',4.,43,.01)
    weather('fractured pine','#886344','#d5b589',4.,40,.009)
    weather('wind siding','#786f65','#cecbc2',3.,41,.006)
    geo.material('fracture glints','#739597',.13,.56)
    buildings={b['id']:b for b in plan['buildings']}
    hits=_fixture_support(plan['sources'])
    with geo.group('Wind fragments'):
        for s in plan['sources']:
            if not s.get('wind'):continue
            mat={'glass':'glass','metal':'oxidized sheet','shingle':'wet shingle','timber':'oak'}[s['material']]
            if 'landing' in s:
                _landed(s,mat,hits.get(s['key']))
                continue
            b=buildings[s['building']]
            rng=Random(s['scatter_seed'])
            u,v=cos(s['angle']),sin(s['angle'])
            lot=b.get('lot')
            ox,oy,oz=b['origin']
            c,t=cos(b['yaw']),sin(b['yaw'])
            for j in range(rng.randint(6,14)):
                d=rng.uniform(.16,s['reach'])
                offset=rng.uniform(-.47,.47)*(1+.12*d)
                x=s['x']+u*d-v*offset
                y=s['y']+v*d+u*offset
                if abs(x)>plan['width']/2 or abs(y)>plan['depth']/2:continue
                if lot:
                    X,Y=c*(x-ox)+t*(y-oy),c*(y-oy)-t*(x-ox)
                    if not (abs(X)<lot['w']/2-.22 and .2<Y<lot['d']-.2):continue
                    z=(surface.yard(x,y,oz) if surface else oz)+.014
                    if b['kind'] in BUSINESS and 19.4<Y<22.8 and abs(X-3.1)<(lot['w']-11)/2:
                        z=oz+.118
                else:
                    # Urban pads meet 4 m walks. Avoid unsupported fragments
                    # on the opposite plot or the far side of an alley.
                    X,Y=c*(x-ox)+t*(y-oy),c*(y-oy)-t*(x-ox)
                    if abs(X)>15.9 or Y>22.75:continue
                    h=support(surface,x,y,surface(x,y)) if surface else 0.
                    z=h+(-.143 if Y<-11 else .008)
                if mat=='oak' and j<4:
                    # Keep the long axis aligned with transport. Both ends
                    # must land outside the source wall and within the fall.
                    length=min(2*min(d,s['reach']-d),rng.uniform(.67,2.8))
                    if length>.28:
                        geo.box((x,y,z+.042),(length,rng.uniform(.085,.23),.071),
                                'oak',(0,0,s['angle']+rng.uniform(-.16,.16)))
                    continue
                size=rng.uniform(.025,.104) if mat=='glass' else rng.uniform(.09,.34)
                if j<2 and mat=='oxidized sheet' and 'panel' in s['key']:
                    size=min(d*.76,rng.uniform(.48,1.04))
                with geo.frame((x,y,z),(0,0,s['angle']+rng.uniform(-.87,.87))):
                    geo.poly([(-size,0,0),(size*.55,-.58*size,.002),(size,.32*size,.19*size),
                              (-.7*size,.38*size,.004)],[(0,1,2),(0,2,3)],'fracture glints' if mat=='glass' else mat)


def inspection_view(plan,placed):
    """Find a damaged street-facing window, falling back to roof failures."""
    views=[]
    for b in plan['buildings']:
        if 'wind_damage' not in b:continue
        col=placed[b['id']].instance_collection
        x0,x1,y0,y1=bounds(b)
        points=list(col.get('wind_points',()))
        front=[(x,y,z) for x,y,z in zip(points[::3],points[1::3],points[2::3])
               if abs(y-y0)<1.2]
        if front:
            xyz=min(front,key=lambda p:sum((p[0]-x)**2+(p[2]-z)**2 for x,_,z in front))
            x,y,z=xyz
            eye=x*.7-4,y-14,z+3
        elif col.get('wind_roof'):
            x,y,z=col['roof_origin']
            eye=x*.7-5,y-14,max(z+9,b['height']+8)
        else:continue
        X,Y,Z=b['origin']
        u,v=cos(b['yaw']),sin(b['yaw'])
        def world(a,b,h):
            return X+u*a-v*b,Y+v*a+u*b,Z+h
        views.append(((b['grade'],len(front),b['hazard']['wind']),world(*eye),world(x,y,z)))
    return max(views)[1:] if views else None


def debris_view(plan):
    """Frame a damaged property and its downwind neighbourhood, left to right."""
    from collections import defaultdict
    flights=defaultdict(list)
    for s in plan['sources']:
        if s.get('landing'):flights[s['building']].append(s)
    if not flights:return
    def priority(key):
        records=flights[key]
        return sum(s['off_lot'] for s in records),len(records),key
    key=max(flights,key=priority)
    b=next(b for b in plan['buildings'] if b['id']==key)
    angle=b.get('wind_damage',b['hazard'])['direction']
    c,t=cos(angle),sin(angle)
    a,h,f,r=bounds(b)
    u,v=cos(b['yaw']),sin(b['yaw'])
    x,y,z=b['origin']
    x+=u*(a+h)/2-v*(f+r)/2
    y+=v*(a+h)/2+u*(f+r)/2
    span=sorted(s['travel_m'] for s in flights[key])
    width=max(34.,1.23*span[int(.94*len(span))]+max(h-a,r-f))
    x+=.26*width*c
    y+=.26*width*t
    return key,(x+.42*width*t,y-.42*width*c,z+width*.86+b['height']*.5),(x,y,z+1.)

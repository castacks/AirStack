"""Additional earthquake failures on standing detached and two-family houses.

Choose exposed side or rear window bays from the same layout used to draw
the house. The front breach and its settlement gradient remain in place.
"""
from math import atan2, cos, floor, hypot, sin
from random import Random

import impact
import suburb_homes as homes
import seismic_regions


def _candidates(site):
    from suburb_fences import _front
    lot=site['lot']
    w,d,levels,wing,c,_,_,side=homes.plan(site['kind'],lot['seed'])
    primary=site['rule']['breach']
    for level in range(levels):
        for wall,u,v,angle,span,windows in homes.returns(w,d,level,wing,side):
            nx,ny=wall,int(wall==0)
            for index,(t,width,_) in enumerate(windows):
                x,y=c+u+cos(angle)*t,v+sin(angle)*t
                # Keep corner posts, adjacent windows and meter risers.
                half=span/2-abs(t)-.39
                for q,other,_ in windows:
                    if q!=t:half=min(half,abs(q-t)-other/2-.46)
                if wall:
                    if wing and wall==side:half=min(half,y-8.55)
                    if wall==-side:half=min(half,abs(y-d*.369)-.24)
                    if not level:half=min(half,abs(y-_front(d,0.))-.20)
                    half=min(half,abs(y-4.73)-.12)
                elif not level and x>c:
                    # Wall-hung cupboards in the kitchen still need support.
                    continue
                clearance=lot['w']/2-abs(x) if wall else lot['d']-lot['setback']-y
                if clearance<1. or half<width/2+.33 or hypot(x-primary,y)<5.25:continue
                yield dict(wall=wall,index=index,floor=level+1,nx=nx,ny=ny,
                           x=x,y=y+lot['setback'],limit=2*half,window=width)


def _choose(site,seed,level):
    """Rank real windows across the footprint before assigning severity."""
    if level<=0 or site['asset_grade'] not in (1,2) or site.get('collapse'):
        return []
    candidates=list(_candidates(site))
    if not candidates:return []
    lot=site['lot']
    w,d,levels,wing,*_=homes.plan(site['kind'],lot['seed'])
    # The garage extends the exposed perimeter on the ground floor.
    # Only a wing with a room above it adds a second full elevation.
    area=2*homes.FLOOR*((w+d)*levels+wing*(1+int(site['rule']['loft'])))
    masonry=site['rule']['material']=='brick'
    draws=seismic_regions.draw(site,seed,level,area,len(candidates),bias=1.07 if masonry else 1.)
    if not draws:return []
    hazard=site['hazard']
    angle=hazard['direction']-site['yaw']
    key=f"house/racking/{seed}/{site['id']}/{lot['seed']}"
    def priority(bay):
        alignment=abs(bay['ny']*cos(angle)-bay['nx']*sin(angle))
        strength=.43+.57*alignment
        if bay['floor']==1:strength*=1.22 if masonry else 1.08
        bay['seed']=f"{key}/{bay['wall']}/{bay['floor']}/{bay['index']}"
        return Random(bay['seed']+'/rank').expovariate(strength)
    result=[]
    for bay in sorted(candidates,key=priority):
        severity=draws[len(result)]
        r=Random(bay['seed'])
        limit,window=bay.pop('limit'),bay.pop('window')
        if severity=='major':
            width=min(limit,r.uniform(2.42,3.40))
        elif severity=='moderate':
            width=min(limit,window+r.uniform(.34,.72))
        else:
            width=window
        # Keep a sound pier between losses on one long wall and avoid
        # double counting vertically stacked sashes as separate failures.
        if any(hypot(q['x']-bay['x'],q['y']-bay['y'])<
               (q['width']+width)/2+(.84 if q['wall']==bay['wall'] else 1.45)
               for q in result):continue
        bay.update(width=width,severity=severity,group=len(result)+1)
        material=site['rule']['material'] if bay['floor']==1 else 'timber'
        bay['material']='glass' if severity=='minor' else material
        # Bound the glass shower, sill spall or full spill by the real lot.
        clearance=lot['w']/2-abs(bay['x']) if bay['nx'] else lot['d']-bay['y']
        scale={'minor':.44,'moderate':.68,'major':1.}[severity]
        bay['reach']=min(clearance-.35,scale*(r.uniform(1.4,2.2)+.7*(bay['floor']-1)))
        result.append(bay)
        if len(result)==len(draws):break
    return result


def prepare(plan):
    if plan['locality']!='suburban' or plan['disaster']!='earthquake' or not plan['level']:
        return
    plan['seismic_homes_model']=1
    retired=set()
    fronts=[]
    for site in plan['buildings']:
        if site['kind'] not in homes.ENVELOPE or site.get('seismic_bays'):continue
        bays=_choose(site,plan['seed'],plan['level'])
        if not bays:continue
        site['seismic_bays']=bays
        site['seismic_regions']=[]
        for i,bay in enumerate(bays):
            structural=bay['severity']=='major'
            entry={k:bay[k] for k in ('x','y','nx','ny','width','floor','group','severity')}
            site['seismic_regions'].append(dict(entry,bays=1))
            if structural:
                site.setdefault('seismic_openings',[]).append(entry)
            # A few sash chips are rendered but do not create impact or
            # survivor proposals. Larger sill failures have limited reach.
            if bay['severity']=='minor':continue
            height=homes.SILL+bay['floor']*homes.FLOOR
            if not structural:height-=homes.FLOOR-2.25
            src=impact.source(f"return-{i}",bay['x'],bay['y'],atan2(bay['ny'],bay['nx']),
                              bay['width'],bay['reach'],height,bay['material'],2 if structural else 1)
            plan['sources'].append(impact.transform(src,*site['origin'][:2],site['yaw'],site['id']+'/'))
        if seismic_regions.local_base(site,plan['seed']):
            # Move the dominant failure away from the street. Use the same
            # lighter front recipe for the house, garage and parked-car hits.
            from residential_failure import detached_failure
            lot=site['lot']
            site['seismic_base_grade']=1
            site['rule']=detached_failure(site['kind'],lot['seed'],1,lot['setback'])
            prefix=site['id']+'/'
            retired.update(prefix+k for k in ('wall','porch','garage'))
            for src in site['rule'].pop('sources'):
                fronts.append(impact.transform(src,*site['origin'][:2],site['yaw'],prefix))
    if retired:
        plan['sources']=[src for src in plan['sources'] if src['key'] not in retired]+fronts


def variant(base,site):
    """Regenerate the same parcel recipe with the selected wall openings."""
    if not site.get('seismic_bays'):return base
    import landscape
    import suburb_scene
    lot=site['lot']
    bays=site['seismic_bays']
    front_grade=site.get('seismic_base_grade',site['asset_grade'])
    key=('house racking',site['id'],lot['w'],lot['d'],lot['setback'],front_grade,
         tuple((b['seed'],b['width'],b['reach'],b.get('severity','major')) for b in bays))
    part=landscape.template(key,suburb_scene.parcel,site['kind'],lot['seed'],site['asset_grade'],
                            lot['w'],lot['d'],lot['setback'],None,bays,front_grade)
    for k in base.keys():part[k]=base[k]
    part['quake_home_bays']=[a for b in bays for a in
        (b['x'],b['y'],homes.SILL+(b['floor']-.5)*homes.FLOOR,b['nx'],b['ny'],b['width'],b['reach'])]
    return part


def scatter(plan):
    """Project facade fragments onto actual graded yards and surviving objects."""
    import bpy
    import geo
    from mathutils import Vector
    from fire_debris import _Support, _piece
    sites={b['id']:b for b in plan['buildings'] if b.get('seismic_bays')}
    if not sites:return
    placed=[ob for ob in bpy.context.scene.objects if ob.get('asset_key') and ob.get('id') in sites]
    support=_Support(placed,'quake_home_bays',cache_limit=256)
    geo.start('Earthquake wall fragments')
    geo.material('House window chips','#a3b0ab',.13,.41)
    for ob in placed:
        count=0
        for b in sites[ob['id']]['seismic_bays']:
            r=Random(b['seed']+'/exterior')
            p=ob.matrix_basis@Vector((b['x'],b['y'],homes.SILL+(b['floor']-.5)*homes.FLOOR))
            u,v,_=ob.matrix_basis.to_3x3()@Vector((b['nx'],b['ny'],0))
            severity=b.get('severity','major')
            rate={'minor':9,'moderate':19,'major':37}[severity]
            timber=b['material']=='timber'
            with geo.group(f"Wall {floor(p.x/80)} {floor(p.y/80)}"):
                for _ in range(round(b['width']*rate)):
                    run=.23+(b['reach']-.23)*r.random()**1.6
                    side=r.uniform(-1,1)*(.5*b['width']+.15*run)
                    x,y=p.x+u*run-v*side,p.y+v*run+u*side
                    hit=support.below(x,y,p.z,b['floor']*homes.FLOOR+1.)
                    if not hit:continue
                    glass=severity=='minor' or r.random()<(.46 if severity=='moderate' else .22)
                    material=('House window chips' if glass else
                              r.choice(('oak','cedar','plaster') if timber else ('brick2','brick1','concrete')))
                    length=r.uniform(.037,.15) if glass else r.uniform(.087,.36 if timber else .25)
                    if severity=='moderate' and not glass:length*=.61
                    _piece(x,y,hit,length,material,r,glass)
                    count+=1
        ob['quake_home_fragments']=count
    geo.flush()

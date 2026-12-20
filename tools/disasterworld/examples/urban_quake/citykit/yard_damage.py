"""Placed yard fixtures, in the same asset pipeline as the houses.

Keep the original inventory and transforms. Select the pool before the lawn
is cut. Final exposure uses the fitted object elevation and world rotation.
"""
from ast import literal_eval
from math import cos, sin, pi
from random import Random

import geo
import landscape as land
import prop_exposure
from suburb_homes import ENVELOPE


# Half extents and height in the authored frame.
_TYPES={'_garden_shed':('shed',1.78,1.46,3.02),
        '_condenser':('condenser',.59,.59,.98),
        '_kitchen_garden':('garden',1.5,1.62,.55),
        'cart':('cart',.33,.37,1.10),
        'letter box':('mailbox',.13,.32,1.38),
        'path light':('light',.095,.095,.41),
        'table':('table',.65,1.25,1.)}


def _yards(plan,scene):
    sites={b['id']:b for b in plan['buildings'] if b['kind'] in ENVELOPE}
    for parent in list(scene.objects):
        site=sites.get(parent.get('id'))
        if site and parent.instance_collection:yield parent,site


def prepare(plan,scene,surface):
    """Mark real pool instances before grading, fence heating and fire spread."""
    count=buried=0
    for parent,site in _yards(plan,scene):
        base=parent.instance_collection
        for old in base.objects:
            if not old.instance_collection or not old.instance_collection.name.startswith("Shared ('_pool',"):continue
            g=surface.fronts.get(site['id']) if surface else None
            style=prop_exposure.pool_style(plan['seed'],site,*old.location.xy,g)
            item=old.copy()
            item['pool_style']=style
            item['pool_recess']=style!='round'
            part=parent.instance_collection=base.copy()
            part.objects.unlink(old)
            part.objects.link(item)
            parent['pool_style']=style
            count+=1
            buried+=int(style!='round')
            break
    scene['yard_pools']=count
    scene['yard_pools_recessed']=buried


def shed_sources(plan,scene,surface):
    """Light roofing leaves the shed even when its house is outside the track."""
    import impact
    # Evaluate wind alone before launching debris. Stormwater is measured
    # later on the fitted site, never at this provisional slab elevation.
    wind_plan=dict(plan,sources=[])
    wind_plan.pop('stormwater',None)
    wind=prop_exposure.Exposure(wind_plan)
    for parent,site in _yards(plan,scene):
        for item in parent.instance_collection.objects:
            if not item.instance_collection or not item.instance_collection.name.startswith("Shared ('_garden_shed',"):continue
            pose=parent.matrix_basis@item.matrix_basis
            result=wind('shed',pose,1.78,1.46,3.02)
            grade=result['grade']
            if not grade:continue
            x,y,z=pose.translation
            if surface:z=surface.yard(x,y,site['origin'][2])+.01
            uid=site['id']
            bearing=site['yaw']+result['angle']
            src=impact.source(uid+'/wind-shed',x,y,bearing,2.8,3.,2.75,
                              'timber' if grade>1 else 'shingle',min(2,grade))
            src.update(building=uid,wind=True,fixture='shed',mesh_reach=3.,face=0,
                       launch=[x,y,z+2.75],cover_m2=(0,1.6,5.8,10.7)[grade],
                       scatter_seed=f"{plan['disaster']}/{plan['seed']}/{uid}/shed")
            plan['sources'].append(src)


def _lamp(event,grade,angle):
    from geo import rod
    color='#48433d' if event=='fire' else 'black'
    tilt=(.3,.86,1.44)[grade-1]
    end=(.35*sin(tilt)*cos(angle),.35*sin(tilt)*sin(angle),.35*cos(tilt))
    rod((0,0,0),end,.019,color,8)
    if grade==1:
        rod(end,(end[0],end[1],end[2]+.05),.056,'#988f79',8)
    else:
        rod((end[0],end[1],0),(end[0],end[1],.027),.079,color,10)


def _identify(item):
    if 'pool_style' in item:
        return (('recess',3.,4.,.05) if item['pool_recess'] else ('round',2.56,2.56,1.2)),None
    name=item.instance_collection.name
    if not name.startswith("Shared ('"):return None,None
    tag=name.split("'",2)[1]
    if tag not in _TYPES:return None,None
    spec=literal_eval(name[7:name.rfind(')')+1])
    arg=spec[1] if len(spec)>1 else None
    if tag=='_garden_shed':arg=arg[0]
    if tag=='table':
        arg=bool(arg[-1])
        if arg:return ('table',1.74,1.74,2.86),arg
    return _TYPES[tag],arg


def _local_depth(water,matrix):
    """Evaluate a sloping flood sheet in the fixture's level local frame."""
    a,b,c=matrix[:3]
    def depth(x,y):
        z=water(a[0]*x+a[1]*y+a[3],b[0]*x+b[1]*y+b[3])
        return max(0.,z-c[3]) if z is not None else 0.
    return depth


def apply(plan,scene,assess):
    import yard_pools, yard_fixtures
    event=plan['disaster']
    measured=damaged=0
    for parent,site in _yards(plan,scene):
        base=parent.instance_collection
        private=None
        affected=0
        for old in list(base.objects):
            if not old.instance_collection:continue
            spec,colour=_identify(old)
            if not spec:continue
            measured+=1
            if old.get('impact_grade') or old.get('wind_tipped'):
                affected+=1
                continue
            kind,w,d,h=spec
            matrix=parent.matrix_basis@old.matrix_basis
            state=assess(kind,matrix,w,d,h)
            # The existing wind pass checks bin clearance against the
            # house. Do not retry a rejected fall with unchecked geometry.
            if kind=='cart' and state['source']=='wind' and 'contact' not in state:continue
            motion=prop_exposure.structural_grade(state)
            failure='flood' if not motion and state['source']=='water' else event
            stage=motion or state['grade']
            water=_local_depth(assess.water,matrix) if failure=='flood' else None
            pool='pool_style' in old
            if not stage and not pool:continue
            clone=old.copy()
            seed=Random(f"fitting/{plan['seed']}/{site['id']}/{kind}/{old.location.x:.2f}/{old.location.y:.2f}").randrange(2**31)
            angle=state['angle']
            if pool:
                style=old['pool_style']
                source='ash' if state.get('ash_only') else failure if stage else 'none'
                args=(style,source,stage,seed,angle)
                if source=='ash':clone['ash_only']=True
                depth=state.get('water_depth_m',0.)
                clone.instance_collection=land.template(('basin',*args,depth),yard_pools.draw,*args,depth,water)
                parent['pool_grade']=state['grade']
                if plan.get('wind_model'):
                    _water_level(assess,matrix,args,yard_pools.support)
            elif kind=='light':
                # Water reaching a path light can disable it without
                # bending the stake. Preserve the intact post in this case.
                if motion:
                    args=(event,motion,angle)
                    clone.instance_collection=land.template(('path lamp',*args),_lamp,*args)
            else:
                if kind=='table':clone.location.z+=.051
                args=kind,failure,stage,seed,angle,colour,state.get('water_depth_m',0.)
                clone.instance_collection=land.template(('fixture',kind,seed,stage),yard_fixtures.draw,*args,water)
                if kind=='shed':parent['shed_grade']=state['grade']
            affected+=int(stage>0)
            for key in ('grade','source','hazard','exposure','angle','water_depth_m','wind_grade','flood_grade'):
                if key in state:clone['fixture_'+key]=state[key]
            clone['fixture_kind']=kind
            if event=='fire' and stage:clone['fire_heat']=state['exposure']
            if 'contact' in state:
                import impact
                impact.tag(clone,state['contact'])
                clone['world_contact']=True
            if private is None:
                private=parent.instance_collection=base.copy()
            private.objects.unlink(old)
            private.objects.link(clone)
        parent['yard_props_damaged']=affected
        damaged+=affected
    scene['yard_props_assessed']=measured
    scene['yard_props_damaged']=damaged


def _water_level(assess,matrix,args,support):
    """Move the actual transported fragments with the pool water or deck."""
    ox,oy,oz=matrix.translation
    a=matrix.to_euler().z
    c,t=cos(a),sin(a)
    def z(x,y,default):
        h=support(*args,c*(x-ox)+t*(y-oy),c*(y-oy)-t*(x-ox))
        return default if h is None else oz+h+.003
    nearby={s['key']:s for key in prop_exposure._cells(ox,oy,5.) for s in assess.near.get(key,())}
    for s in nearby.values():
        if 'landing' not in s or s.get('floating'):continue
        x,y,yaw,length,width=s['landing']
        if abs(x-ox)+abs(y-oy)>8.+length+width:continue
        # A long board straddling a rim can have all four corners on
        # grass or water. Retain intermediate contacts for the rigid fit.
        s['z']=z(x,y,s['z'])
        u,v=cos(yaw),sin(yaw)
        contacts=[]
        for i in range(-8,9):
            f=i/16
            for g in (-.5,0.,.5):
                h=z(x+u*f*length-v*g*width,y+v*f*length+u*g*width,None)
                if h is not None:contacts.append([f,g,h])
        if contacts:s['pool_support']=contacts
        for k,(i,j,_) in enumerate(geo.cube[:4]):
            s['support'][k]=z(x+.5*(u*i*length-v*j*width),y+.5*(v*i*length+u*j*width),s['support'][k])

"""Respond to local conditions at a street, park, alley or parking-space fixture.

Work after grade fitting. A parking lot, street and back yard may share a
single model, but each placement sees its own incident heat, wind or shaking.
Keep measured debris contacts and the wind pass's bent sign transforms.
"""
from ast import literal_eval
from collections import Counter
from math import cos, sin, tau, pi
from random import Random

import bmesh
import bpy
from mathutils import Matrix
import geo
import impact
import prop_exposure
import landscape as land
import streets
import street_props

# Vulnerability family, half extents along local X and Y, height in metres.
# A bicycle at an occupied rack is much less stable than the bare rack.
_SPECS = {
    'bike': ('bike', .89,.27,1.03), 'rack': ('metal', .42,.13,.92),
    'bench': ('bench', .96,.32,.92), 'litter': ('bin', .31,.31,1.15),
    'recycle': ('bin', .62,.32,1.), 'alley_cart': ('bin', .36,.42,1.19),
    '_cart': ('bin', .28,.54,1.04), 'dumpster': ('dumpster', 1.14,.64,1.32),
    'boxes': ('wood', .61,.45,1.48), 'table': ('table', .65,1.23,.94),
    'lamp': ('lamp', .22,.22,6.05), 'park_lamp': ('lamp', .32,.32,4.75),
    'stop': ('sign', .43,.09,2.90), 'sign': ('sign', .43,.09,2.90),
    'meter': ('metal', .21,.18,1.8), 'charger': ('metal', .37,.22,1.8),
    'cabinet': ('metal', .55,.36,1.53), 'parcel': ('metal', 1.3,.41,1.94),
    '_mailbank': ('metal', .78,.25,1.48), 'mailbox': ('metal', .36,.33,1.29),
    'fountain': ('metal', .45,.22,1.12), 'bollard': ('metal', .13,.13,.94),
    'hydrant': ('metal', .25,.17,.90), 'power_pole': ('wood', .2,.2,10.1),
}
_NAMES = set(_SPECS) | {'front prop','yard dumpster','curb','car','burned car'}


def _identify(ob, parcel):
    """Accept imported template keys with Blender's numeric suffixes."""
    part = ob.instance_collection
    if not part or not part.name.startswith("Shared ('"):return
    prefix = part.name.split("'",2)[1]
    if prefix not in _NAMES or parcel and prefix=='table':return
    try:
        key = literal_eval(part.name[7:part.name.rfind(')')+1])
    except (SyntaxError,ValueError):
        return  # Truncated names on older packs.
    if prefix in ('car','burned car'):
        model = streets.FLEET[key[2]]
        return 'car',key,('car',model.length/2,model.width/2,model.height)
    name = key[1] if prefix in ('curb','front prop') else prefix
    if name=='yard dumpster':name='dumpster'
    if name=='rack' and key[2]!=2:name='bike'
    if name=='lamp' and not key[1]:name='park_lamp'
    if name=='table' and key[1][-1]:return name,key,('table',1.74,1.74,2.9)
    if name in _SPECS:return name,key,_SPECS[name]


def _char(part,name,stage,angle):
    """Paint fails first. A scorched bench can retain only its metal frame."""
    dst = part.copy()
    dst.name = 'Fire exposed '+name
    u,v = -cos(angle),-sin(angle)
    for old in list(part.objects):
        if old.type!='MESH':continue
        obj = old.copy()
        dst.objects.unlink(old)
        dst.objects.link(obj)
        mesh = obj.data = old.data.copy()
        slots = [m.name.split('.')[0] for m in mesh.materials]
        for mat in ('oxidised wire','coal bed','blackened stud','mineral ash'):
            mesh.materials.append(geo.getmat(mat))
        bm = bmesh.new()
        try:
            bm.from_mesh(mesh)
            gone=[]
            for face in bm.faces:
                m = slots[face.material_index]
                x,y,z = face.calc_center_median()
                if stage==1 and x*u+y*v+.06*sin(7*z+3*y)<-.015:continue
                if name=='bench' and stage==3 and (m=='oak' or m=='steel' and z>.48):
                    gone.append(face)
                elif m.startswith('Vehicle bike rubber') and stage==3:
                    gone.append(face)
                elif m in ('oak','deck','slats') or name=='power_pole' and m not in ('steel','black'):
                    face.material_index=len(slots)+2
                elif m in ('black','tyre') or name=='alley_cart' and m!='steel':
                    face.material_index=len(slots)+1
                elif m=='concrete':face.material_index=len(slots)+3
                elif name=='boxes':face.material_index=len(slots)+1
                else:face.material_index=len(slots)
            if gone:bmesh.ops.delete(bm,geom=gone,context='FACES')
            # The polymer bin folds around its axle. Steel baskets stay rigid.
            if name=='alley_cart' and stage>=2:
                for vertex in bm.verts:
                    p=vertex.co
                    dz=max(0.,p.z-.13)
                    p.x+=.16*dz*u
                    p.y+=.16*dz*v
                    p.z-=dz*((.47 if stage==2 else .84)+.05*sin(p.x*8+p.y*4))
            bm.to_mesh(mesh)
        finally:
            bm.free()
        mesh.update()
    return dst


def _pallet(stage,sector,fire):
    """Retain the pallet footprint as cartons collapse or break loose."""
    a=sector*tau/8
    rng=Random(f"loading/{sector}")
    if not fire:
        streets.boxes(sector,True)
        for j in range(2 if stage==2 else 3):
            # Folded cardboard within the alley instead of a second stack.
            x,y=rng.uniform(-.34,.34),-.61-j*.24
            with geo.frame((x,y,.025+j*.013),(.021,-.014,a+rng.uniform(-.54,.54))):
                geo.box((0,0,0),(.69,.44,.021),'#A98056')
                geo.box((0,-.32,.042),(.34,.24,.015),'#B0936F',(-.39,0,0))
        return
    for x in (-.456,.456):
        geo.box((x,0,.071),(.079,.864,.115),'blackened stud')
    for j in range(6):
        if stage==3 and rng.random()<.4:continue
        geo.box((0,-.369+.148*j,.149),(1.205,.123,.043),'blackened stud')
    for j in range(31):
        x,y=rng.uniform(-.53,.53),rng.uniform(-.37,.37)
        mat=rng.choice(('coal bed','mineral ash','blackened stud'))
        size=rng.uniform(.09,.23)
        h=rng.uniform(.05,.12)
        geo.ball((x,y,h), (size,.11,h),mat,7,4,rot=(0,0,rng.uniform(-pi,pi)))
        if h>.084:
            geo.box((x,y,2*h),(.34,.067,.021),mat,
                    (rng.uniform(-.23,.23),rng.uniform(-.1,.1),a+rng.uniform(-1.2,1.2)))
    if stage==2:
        # The leeward carton partially survives.
        with geo.frame((.27*cos(a),.11*sin(a),.29),(0,0,.06)):
            geo.box((0,0,0),(.51,.62,.17),'coal bed')
            geo.box((0,0,.085),(.51,.62,.009),'#795342',(.04,0,0))


def _fall(obj,angle,tilt,loose=False):
    """Hinge posts at the footing. Loose objects rest on their actual shell."""
    rotation=Matrix.Rotation(tilt,4,(-sin(angle),cos(angle),0))
    if loose:
        low=0.
        for piece in obj.instance_collection.objects:
            if piece.type!='MESH':continue
            row=(rotation@piece.matrix_basis)[2]
            low=min(low,min((row.xyz.dot(v.co)+row.w for v in piece.data.vertices),default=0.))
        rotation.translation.z=-low
    obj.matrix_basis=obj.matrix_basis@rotation


def _vehicle(obj,key,state,rng):
    _,coat,model,_=key
    hazard,stage,a=state['hazard'],state['grade'],state['angle']
    if 'contact' in state:
        args=(coat,model,impact.car_hit(state['contact']))
        obj.instance_collection=land.template(('car',)+args,streets.car,*args)
        return True
    if hazard=='fire':
        import fire_loss
        # Partial burns face the heat source. Avoid turning a dusty bumper
        # on the cool fringe into an entirely gutted vehicle.
        if stage<2 and state['exposure']<.45:return False
        severity=2 if stage==3 else 1
        end=0 if severity==2 else (-1 if cos(a)>0 else 1)
        args=(coat,model,severity,end)
        obj.instance_collection=land.template(('burned car',)+args,fire_loss._body,*args)
        obj['fire_vehicle_stage']=severity
        return True
    # A crushed roof requires actual heavy material and is handled upstream.
    # In the core of the wind field, windblown grit can break glazing even
    # when no large board has landed on the vehicle.
    if hazard not in ('tornado','hurricane'):return False
    stage=prop_exposure.structural_grade(state)
    if not stage or rng.random()>(.09,.49,.79)[stage-1]:return False
    end=0 if abs(cos(a))<.62 else (-1 if cos(a)>0 else 1)
    args=(coat,model,(1,end,'glass',-1 if sin(a)>0 else 1))
    obj.instance_collection=land.template(('car',)+args,streets.car,*args)
    return True


def _change(obj,key,name,state,rng,cache):
    hazard,stage,a=state['hazard'],state['grade'],state['angle']
    if name=='car':return _vehicle(obj,key,state,rng)
    if state['source']=='water':
        motion=prop_exposure.structural_grade(state)
        if motion:stage=motion
        elif name not in ('alley_cart','boxes','bike','litter','table'):return False
    wind=hazard in ('tornado','hurricane')
    sector=round(a*8/tau)%8
    if name=='table':
        import yard_fixtures
        shade=bool(key[1][-1])
        args=('table',hazard,stage,rng.randrange(4),sector*tau/8,shade)
        obj.instance_collection=land.template(('park set',)+args[1:],yard_fixtures.draw,*args)
        obj.location.z+=.066
        return True
    if name=='boxes' and stage>=2:
        if key[1][1] and hazard!='fire':return False
        args=stage,sector,hazard=='fire'
        obj.instance_collection=land.template(('pallet',)+args,_pallet,*args)
        return True
    if hazard=='fire':
        part=obj.instance_collection
        if name=='bike' and stage==3:
            part=land.template(('bike',()),streets.bike)
        variant=(part,stage,sector if stage==1 or name=='alley_cart' else 0)
        if variant not in cache:
            cache[variant]=_char(part,name,stage,sector*tau/8)
        obj.instance_collection=cache[variant]
        if name=='bike' and stage==3:
            _fall(obj,pi/2 if sin(a)>0 else -pi/2,rng.uniform(1.41,1.49),True)
        return True
    if name=='bike':
        # Drop to the side of the wheel plane. Keep the same bicycle.
        side=pi/2 if sin(a)>0 else -pi/2
        if key[0]=='curb':obj.instance_collection=land.template(('bike',()),streets.bike)
        _fall(obj,side,rng.uniform(1.41,1.49),True)
    elif name in ('litter','alley_cart','_cart'):
        if name=='_cart':
            # Shopping carts are nested in a steel corral.
            if stage<2:return False
            _fall(obj,pi/2 if sin(a)>0 else -pi/2,rng.uniform(.16,.43))
        elif stage>=2 or name=='alley_cart':
            _fall(obj,a,rng.uniform(1.48,1.63),True)
        else:return False
    elif name=='dumpster':
        if stage<2:return False
        obj.instance_collection=land.template(('dumpster',(True,)),streets.dumpster,True)
        obj.rotation_euler.z+=rng.choice((-1,1))*rng.uniform(.065,.17)
    elif name=='bench':
        if stage<2:return False
        _fall(obj,pi/2 if sin(a)>0 else -pi/2,rng.uniform(1.29,1.53),True)
    elif name in ('lamp','park_lamp','stop','sign'):
        if stage<2 and name in ('lamp','park_lamp'):return False
        tilt=(.09,.21,.39)[stage-1]*rng.uniform(.64,1.13)
        if name in ('stop','sign'):tilt*=1.75
        _fall(obj,a,tilt)
    elif name in ('power_pole','hydrant','bollard'):
        # Do not displace wired poles independently of their conductors,
        # or shift cast-iron hydrants in response to gusts.
        if wind or stage<3 or name=='power_pole':return False
        _fall(obj,a,.12)
    elif key[0]=='curb' and stage>=2:
        args=(key[1],key[2],True)
        obj.instance_collection=land.template(('curb',)+args,street_props.draw,*args)
    else:return False
    return True


def _silt(obj,pose,stages,water,marks):
    """Section the final vehicle panels at the actual world-space waterline.

    Keep the original vehicle instanced. A shallow tide mark is an additional
    mesh only on exposed surfaces intersecting the connected sheet. A fully
    submerged roof, a dry end or a missing pane cannot carry this line.
    """
    import numpy as np
    from stormwater import clip
    for part in obj.instance_collection.objects:
        if part.type!='MESH' or not part.data.polygons:continue
        mesh=part.data
        slots=np.array([bool(m and m.name.startswith(('Vehicle paint ','Vehicle window')))
                        for m in mesh.materials])
        if not np.any(slots):continue
        mat=np.asarray(pose@part.matrix_basis)
        xyz=np.empty((len(mesh.vertices),3),dtype=np.float32)
        mesh.vertices.foreach_get('co',xyz.ravel())
        xyz=xyz@mat[:3,:3].T+mat[:3,3]
        if xyz[:,2].max()<min(stages)-.12:continue
        triangles=mesh.loop_triangles
        ids=np.empty(len(triangles),dtype=np.int32)
        triangles.foreach_get('material_index',ids)
        faces=np.empty((len(ids),3),dtype=np.int32)
        triangles.foreach_get('vertices',faces.ravel())
        faces=faces[slots[ids]]
        lo,hi=xyz[faces,2].min(axis=1),xyz[faces,2].max(axis=1)
        # Allow 12 cm for the water gradient across the longest truck.
        # Query the actual sheet at each candidate vertex only once. Dry
        # panels and triangles spanning different flood basins are excluded.
        faces=faces[(hi>min(stages)-.12)&(lo<max(stages)+.16)]
        if not len(faces):continue
        points=np.unique(faces)
        line=np.empty(len(xyz))
        line[points]=[water(x,y) for x,y in xyz[points,:2].tolist()]
        level=line[faces]
        tri=xyz[faces]
        delta=tri[:,:,2]-level
        span=np.linalg.norm(np.ptp(tri[:,:,:2],axis=1),axis=1)
        keep=((delta.max(axis=1)>.001)&(delta.min(axis=1)<.038)&
              (np.ptp(level,axis=1)<=.02*span+.001))
        tri,level=tri[keep],level[keep]
        n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
        length=np.linalg.norm(n,axis=1)
        keep=(length>1e-8)&(abs(n[:,2])<.88*length)
        tri,n,level=tri[keep],n[keep],level[keep]
        n*=.0015/length[keep,None]
        n[(n[:,:2]*(tri[:,0,:2]-mat[:2,3])).sum(axis=1)<0]*=-1
        # Offset by 1.5 mm to avoid coplanar geometry. Interpolate water
        # elevation along the cut edges for both flat and sloping sheets.
        for poly,heights in zip((tri+n[:,None,:]).tolist(),level.tolist()):
            poly=clip([[x,y,h,z,h-z+.003] for (x,y,h),z in zip(poly,heights)])
            poly=clip([[x,y,h,z+.028+.009*sin(18*x+13*y)-h] for x,y,h,z in poly])
            if len(poly)>=3:marks.append(poly)


def apply(d,scene,assess):
    """Assess only placed models; never edit a library asset or another lot."""
    if not d['level'] or 'public_props_assessed' in scene:return
    if d['disaster']=='fire':
        import fire_loss
        fire_loss._materials()
    cache={}
    marks=[]
    counts=Counter()
    for owner in list(scene.objects):
        part=owner.instance_collection
        if not part:continue
        parcel=bool(owner.get('asset_key'))
        nested=parcel or "('block'," in part.name or "('park'," in part.name
        fresh=None
        for child in list(part.objects) if nested else [owner]:
            identity=_identify(child,parcel)
            if not identity:continue
            name,key,spec=identity
            matrix=owner.matrix_basis@child.matrix_basis if nested else child.matrix_basis
            state=assess(spec[0],matrix,*spec[1:])
            counts['assessed']+=1
            # A source-specific contact or failure takes precedence over a
            # regional field. Keep the original collection, transform and tags.
            existing=child.get('impact_grade') or child.get('fire_vehicle_stage')
            if child.get('wind_deflection_rad'):existing=1
            wet='water_depth_m' in state
            if not existing and not state['grade'] and not wet:continue
            obj=child.copy() if nested else child
            changed=bool(existing)
            if not existing and state['grade']:
                x,y,z=matrix.translation
                rng=Random(f"public/{d['seed']}/{d['disaster']}/{name}/{x:.3f}/{y:.3f}")
                changed=_change(obj,key,name,state,rng,cache)
                if not changed and not wet:
                    if nested:bpy.data.objects.remove(obj,do_unlink=False)
                    continue
                if changed and 'contact' in state and d['locality']=='suburban':
                    impact.tag(obj,state['contact'])
                    obj['world_contact']=True
                    if name=='car' and d.get('wind_model'):obj['wind_contact']=True
            if nested:
                if fresh is None:
                    fresh=part.copy()
                    owner.instance_collection=fresh
                fresh.objects.unlink(child)
                fresh.objects.link(obj)
            if wet:
                # Immersion is recorded even for an intact, anchored object.
                # Tire-deep water alone does not count as body damage.
                counts['wet']+=1
                obj['public_water_depth_m']=state['water_depth_m']
                if name=='car':
                    counts['wet_cars']+=1
                    if state['water_depth_m']>streets.FLEET[key[2]].sill:
                        _silt(obj,matrix,state['water_stages'],assess.water,marks)
                    if state['flood_grade']:
                        obj['vehicle_flood_grade']=state['flood_grade']
                        if not changed:state.update(grade=state['flood_grade'],source='water')
                        changed=True
            obj['public_kind']=name
            obj['public_grade']=int(existing or state['grade']) if changed else 0
            obj['public_hazard']=d['disaster']
            obj['public_exposure']=float(state['exposure'])
            obj['public_source']=(child.get('impact_source') or state['source']) if changed else 'water'
            if changed:
                counts['damaged']+=1
                if name=='car':counts['cars']+=1
    if marks:
        geo.start('Flood deposits')
        mat=geo.material('Vehicle waterline','#745f48',.66,noise=.86,scale=18)
        with geo.group('Sediment on vehicles'):
            for poly in marks:geo.poly(poly,[tuple(range(len(poly)))],mat)
        geo.flush()
    if d['disaster']=='hurricane':
        scene['public_props_wet']=counts['wet']
        scene['public_cars_wet']=counts['wet_cars']
    scene['public_props_assessed']=counts['assessed']
    scene['public_props_damaged']=counts['damaged']
    scene['public_cars_damaged']=counts['cars']

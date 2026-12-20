"""Secondary earthquake damage on existing openings, after parcel grading.

Debris sources locate the affected storeys and bays. Additional racking of
nearby panes follows the same shaking field as the wall failures.
"""
from collections import defaultdict
from math import cos, sin, sqrt, tau, floor
from random import Random


def _origins(site, sources):
    """Convert this building's measured structural sources to parcel axes."""
    c,s=cos(site['yaw']),sin(site['yaw'])
    x,y,_=site['origin']
    storey=site['rule'].get('origin_floor')
    for src in sources:
        dx,dy=src['x']-x,src['y']-y
        # Sources record height above the building pad, even on a hillside.
        z=max(1.5,src['height']-1.55) if storey is None else 1.95+3.1*storey
        yield c*dx+s*dy,c*dy-s*dx,z


def select(panes,site,sources,seed,level,*,adaptive=True):
    """Return actual panes (x,y,z,nx,ny,width,area) in repeatable groups."""
    grade=site['asset_grade']
    if not level or not grade or site.get('collapse') or not panes or not sources:
        return []
    origins=list(_origins(site,sources))
    field=site['hazard']
    shaking=field['shaking']
    # Response already includes construction, use type and site vulnerability.
    load=.68*field['response']+.22*shaking+.10*level/3
    power=max(0.,min(1.,(load-.28)/.72))
    rng=Random(f"racking/{seed}/{site['id']}")
    phase=cos(rng.uniform(0,tau))
    if grade==1 and rng.random()>.28+1.1*power:
        return []
    angle=field['direction']-site['yaw']
    u,v=cos(angle),sin(angle)
    groups=defaultdict(list)
    for pane in sorted(panes):
        x,y,z,nx,ny,_,_=pane
        # Both opposing elevations rack in a cycle. The local phase
        # biases which corner lets go first, without a windward-only rule.
        alignment=.53+.47*abs(nx*v-ny*u)+.10*phase*(nx*u+ny*v)
        gap=sqrt(min((x-a)**2+(y-b)**2+1.4*(z-h)**2 for a,b,h in origins))
        cost=(gap+rng.uniform(0,4.7))/alignment
        groups[nx,ny].append((cost,gap,pane,alignment))
    primary=min(min(group) for group in groups.values())
    # Don't move a local break across a windowless building to a distant face.
    if primary[1]>6.+15.*power:return []
    selected=[]
    for group in groups.values():
        focus=min(group)
        _,gap,anchor,alignment=focus
        chance=rng.random()
        radius=(1.1+6.4*power)*rng.uniform(.76,1.19)
        if 'lot' in site and 'breach' in site['rule']:radius*=.63
        secondary=focus!=primary
        radius*=.72 if secondary else 1.
        active=not secondary or (gap<7.+27.*power and chance<alignment*(.035+power**1.45))
        for _,_,pane,_ in group:
            x,y,z=pane[:3]
            a,b,h=anchor[:3]
            distance=sqrt((x-a)**2+(y-b)**2+1.65*(z-h)**2)
            # Consume the same per-opening draws even when a side is spared.
            score=distance*rng.uniform(.78,1.44)/radius
            if active and score<=1:
                selected.append((score,secondary,pane))
    # A curtain wall exposes more panes than a bungalow. Keep the glazing
    # clusters local, with a budget proportional to the linear scale of
    # the remaining glazing. Frozen plans predate this size-dependent pass.
    budget = max(1,round(sqrt(len(panes))*(.18+.21*level+.70*power))) if adaptive else 14
    return [pane for _,_,pane in sorted(selected)[:budget]]


def _openings(base,site):
    from fire_assets import _parts, _windows
    from suburb_homes import ENVELOPE, FLOOR, SILL
    from wind import bounds
    from window_glass import is_pane
    urban='lot' not in site
    x0,x1,y0,y1=bounds(site)
    ceiling=SILL+FLOOR*site['rule']['levels'] if site['kind'] in ENVELOPE else float('inf')
    for owner,ob,index,p,side in _windows(_parts(base,urban),ceiling):
        # A neighbour impact has already replaced this entire clear layer.
        if owner and site.get('wall_impacts') and owner.name.startswith('L01 sides'):continue
        mesh=ob.data
        face=mesh.polygons[index]
        if not mesh.materials or not is_pane(mesh.materials[face.material_index]):continue
        # Ignore retained shards, edge strips and angled fanlights. Allow
        # slight shear on an already settled timber frame.
        pts=[mesh.vertices[i].co for i in face.vertices]
        edges=[b-a for a,b in zip(pts,pts[1:]+pts[:1])]
        if any(e.length<.16 or .23*e.length<abs(e.z)<.96*e.length for e in edges):continue
        if sum(abs(e.z)>.96*e.length for e in edges)!=2:continue
        span=[q[int(side)] for q in pts]
        nx,ny=((1 if 2*p.x>x0+x1 else -1),0) if side else (0,(1 if 2*p.y>y0+y1 else -1))
        yield (*p,nx,ny,max(span)-min(span),face.area),(owner,ob,index)


def _fracture(ob,failures,seed):
    import bmesh,geo
    from wind_assets import _shatter
    clone=ob.copy()
    mesh=clone.data=ob.data.copy()
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        edge=len(mesh.materials)
        mesh.materials.append(geo.getmat('Glazing flake'))
        mesh.materials.append(geo.getmat('Frosted flake'))
        faces=[(bm.faces[i],p) for i,p in failures]
        for face,p in faces:
            _shatter(bm,face,Random(f'{seed}/edge/{p[:3]}'),edge,edge+1)
        bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
        bm.normal_update()
        bm.to_mesh(mesh)
        mesh.update()
    finally:
        bm.free()
    return clone


def variant(base,site,sources,seed,level,*,adaptive=True):
    """Copy only selected glass batches and their chains of instances."""
    if not site['asset_grade'] or site.get('collapse') or not sources:return base
    openings=dict(_openings(base,site))
    # Preserve the glass at a minor urban crack. Moderate panels already
    # removed the pane and scattered their fragments in the envelope pass.
    if site.get('seismic_scars'):
        for pane in list(openings):
            x,y,z,nx,ny=pane[:5]
            if any(p['nx']==nx and p['ny']==ny and p['floor']==1+floor(z/3.6)
                   and abs(x-p['x'])<p['width']*.5 and abs(y-p['y'])<p['width']*.5
                   for p in site['seismic_scars']):
                del openings[pane]
    panes=select(openings,site,sources,seed,level,adaptive=adaptive)
    if not panes:return base
    groups=defaultdict(lambda:defaultdict(list))
    for pane in panes:
        owner,ob,index=openings[pane]
        groups[owner][ob].append((index,pane))
    result=base.copy()
    for owner,objects in groups.items():
        target=result
        if owner:
            instance=owner.copy()
            target=instance.instance_collection=owner.instance_collection.copy()
            result.objects.unlink(owner)
            result.objects.link(instance)
        for ob,failures in objects.items():
            clone=_fracture(ob,failures,f"{seed}/{site['id']}")
            target.objects.unlink(ob)
            target.objects.link(clone)
    result['quake_failed_glazing']=[x for pane in panes for x in pane]
    result['quake_panes']=len(panes)
    result['quake_sides']=len({p[3:5] for p in panes})
    return result


def _scatter(active,seed):
    """Settle small fragments on the actual nearest floor, awning or grade."""
    import geo
    from fire_debris import _Support, _piece
    from mathutils import Vector
    support=_Support(active,'quake_failed_glazing',cache_limit=256)
    geo.start('Earthquake glazing')
    for ob in active:
        panes=ob.instance_collection['quake_failed_glazing']
        counts=[0,0]
        for k in range(0,len(panes),7):
            x,y,z,nx,ny,width,area=panes[k:k+7]
            p=ob.matrix_basis@Vector((x,y,z))
            u,v,_=ob.matrix_basis.to_3x3()@Vector((nx,ny,0))
            with geo.group(f'Glass {floor(p.x/80)} {floor(p.y/80)}'):
                for sign in (-1,1):
                    outside=sign==1
                    r=Random(f"{seed}/{ob['id']}/spill/{x:.3f}/{y:.3f}/{z:.3f}/{sign}")
                    reach=min(2.9,.95+.11*z) if outside else 1.08
                    pieces=round((3+2.5*sqrt(area))*r.uniform(.68,1.24))
                    for _ in range(min(9,pieces)):
                        d=.27+reach*r.random()**1.65
                        t=r.uniform(-.4,.4)*width+d*r.gauss(0,.16)
                        X,Y=p.x+sign*u*d-v*t,p.y+sign*v*d+u*t
                        hit=support.below(X,Y,p.z,z+4 if outside else 3.45)
                        if hit is None:continue
                        length=min(.26,width*.46)*(.15+.8*r.random()**2.6)
                        _piece(X,Y,hit,length,r.choice(('Glazing flake','Frosted flake')),r,True)
                        counts[int(outside)]+=1
        ob['quake_inside_glass'],ob['quake_outside_glass']=counts
    geo.flush()


def apply(plan):
    import bpy,geo
    scene=bpy.context.scene
    sources=defaultdict(list)
    for src in plan['sources']:
        key=src.get('building') or src['key'].rsplit('/',1)[0]
        sources[key].append(src)
    placed={o['id']:o for o in scene.objects if o.get('asset_key')}
    geo.material('Glazing flake','#8faeb1',.088,.52)
    geo.material('Frosted flake','#ccd7d1',.18,.32)
    active=[]
    for b in plan['buildings']:
        ob=placed[b['id']]
        part=variant(ob.instance_collection,b,sources[b['id']],plan['seed'],plan['level'],
                     adaptive=bool(plan.get('seismic_region_model')))
        if part==ob.instance_collection:continue
        ob.instance_collection=part
        ob['quake_panes']=part['quake_panes']
        ob['quake_sides']=part['quake_sides']
        active.append(ob)
    if active:_scatter(active,plan['seed'])
    scene['seismic_glazing_model']=plan['seismic_glazing_model']
    for field in ('quake_panes','quake_inside_glass','quake_outside_glass'):
        scene[field]=sum(ob[field] for ob in active)
    print('EARTHQUAKE secondary glazing:',scene['quake_panes'],'panes at',len(active),'sites',flush=True)

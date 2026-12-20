"""Backyard boundary layout and replacement of old two-sided parcel screens."""
from math import atan2, ceil, cos, hypot, sin, pi
from random import Random
import suburb_homes as homes


def route(kind,seed,w,d,setback):
    """Standalone enclosure, from one wall return to the other."""
    return _layout(kind,seed,w,d,setback,{})[:2]


def yard_route(lot):
    """Include any spans already provided by a neighbouring enclosure."""
    return _path(lot)[:2]


def _path(lot):
    return _layout(*(lot[k] for k in ('kind','seed','w','d','setback')),
                   lot.get('_boundary',{}))


def _front(depth,setback):
    # Keep the first side window and bins in front of the gate, AC behind.
    return setback+max(3.31,min(4.34,depth*.298))


def _layout(kind,seed,w,d,setback,boundary):
    """Clockwise post centres. Each shared bay is drawn by one owner only."""
    width,depth,_,wing,_,_,_,drive=homes.plan(kind,seed)
    wall=(width+wing)/2+.077
    front=_front(depth,setback)
    edge,rear=w/2-.17,d-.17
    gate=1.19
    posts=[(-wall,front)]
    borrowed=[]
    def span(x,y):
        u,v=posts[-1]
        n=ceil(hypot(x-u,y-v)/2.13)
        posts.extend((u+(x-u)*i/n,v+(y-v)*i/n) for i in range(1,n))
        posts.append((x,y))

    if drive>0:
        door=0
        posts.append((-wall-gate,front))
    for sign in (-1,1):
        ends=((sign*edge,front),(sign*edge,rear))
        corners,other=boundary.get(sign,(ends,None))
        for point in corners if sign<0 else reversed(corners):
            a=len(posts)-1
            span(*point)
            if sign<0 and other and point==other[1]:
                borrowed.append((a,len(posts)-1))
    if drive<0:
        span(wall+gate,front)
        door=len(posts)-1
        posts.append((wall,front))
    else:
        span(wall,front)
    return posts,door,tuple(borrowed)


def _joint(left,right,surface):
    """Replace opposing runs with one line on the intervening ground.

    The two yards need not be the same depth. Only the common part is
    shared. Short returns at either end follow the actual rear corners.
    """
    a,b=left['lot'],right['lot']
    c,s=cos(left['yaw']),sin(left['yaw'])
    u,v=cos(right['yaw']),sin(right['yaw'])
    if c*u+s*v<.9986:return  # corners and pronounced bends keep individual yards
    X,Y=left['origin'][:2]
    U,V=right['origin'][:2]
    x,y=c*(U-X)+s*(V-Y),c*(V-Y)-s*(U-X)
    if abs(x-.5*(a['w']+b['w']))>4 or abs(y)>3:return
    # In the left home's frame the two lines are x=e and x=f(t).
    dot,cross=u*c+v*s,v*c-u*s
    e=a['w']*.5-.17
    f=-b['w']*.5+.17
    def ends(lot,side):
        depth=homes.plan(lot['kind'],lot['seed'])[1]
        return (side,_front(depth,lot['setback'])),(side,lot['d']-.17)
    A,B=ends(a,e),ends(b,f)
    def other(t):return x+(f-cross*(t-y))/dot
    front=max(A[0][1],y+cross*f+dot*B[0][1])
    rear=min(A[1][1],y+cross*f+dot*B[1][1])
    # Only narrow unused slivers. Leave all substantial garden space clear.
    if rear-front<10 or any(not .44<other(t)-e<2.6 for t in (front,rear)):return
    def mid(t):return (e+other(t))*.5,t
    P,Q=mid(front),mid(rear)
    def local(p):
        dx,dy=p[0]-x,p[1]-y
        return dot*dx+cross*dy,dot*dy-cross*dx
    if surface:
        # The two lawns can be on opposite sides of a retaining face.
        # Reject any shared run that crosses an abrupt step or steep bank.
        import numpy as np
        ga,gb=surface.fronts[left['id']],surface.fronts[right['id']]
        t=np.linspace(front,rear,ceil(rear-front)+1)
        l,m,r=e,mid(t)[0],other(t)
        za=ga.world(X+c*l-s*t,Y+s*l+c*t)
        zb=gb.world(X+c*r-s*t,Y+s*r+c*t)
        zm=surface.ground.sample(X+c*m-s*t,Y+s*m+c*t)
        if np.any(np.maximum(abs(za-zm),abs(zb-zm))>.1+.19*(r-l)):return
    def endpoints(ends,p,q):
        points=[p,q]
        if p[1]-ends[0][1]>.38:points.insert(0,ends[0])
        if ends[1][1]-q[1]>.38:points.append(ends[1])
        return tuple(points)
    p,q=local(P),local(Q)
    return (endpoints(A,P,Q),(P,Q)),(endpoints(B,p,q),(p,q))


def shared_lines(sites,surface):
    """Pair immediate fenced neighbours in frontage order across a road."""
    from collections import defaultdict
    rows=defaultdict(list)
    for b in sites:
        lot=b['lot']
        if 's' in lot:rows[lot['road'],lot['side']].append(b)
    runs=defaultdict(dict)
    for row in rows.values():
        row.sort(key=lambda b:(b['lot']['side']*b['lot']['s'],b['id']))
        for left,right in zip(row,row[1:]):
            pair=_joint(left,right,surface)
            if pair:
                runs[left['id']][1],runs[right['id']][-1]=pair
    return runs


def share_boundaries(plan,scene,surface):
    """Fit only actual enclosures, after importing and upgrading asset packs."""
    sites={b['id']:b for b in plan['buildings'] if b['kind'] in homes.ENVELOPE}
    fences={}
    for ob in scene.objects:
        uid=ob.get('id')
        if uid not in sites or not ob.instance_collection:continue
        old=next((o for o in ob.instance_collection.objects if o.get('yard_fence')),None)
        if old:fences[uid]=(ob,old)
    runs=shared_lines((sites[k] for k in fences),surface)
    # Keep the sampled plan reusable, including when the caller crops it.
    plan['buildings']=[dict(b,lot=dict(b['lot'],_boundary=runs[b['id']]))
                       if b['id'] in runs else b for b in plan['buildings']]
    for site in plan['buildings']:
        if site['id'] not in runs:continue
        ob,old=fences[site['id']]
        lot=site['lot']
        style=old.instance_collection['fence_style']
        wind,flow=_wind(site,plan)
        part=enclosure(lot,style,wind,flow=flow)
        ob.instance_collection=_replace(ob.instance_collection,{old},part)
    scene['shared_fence_runs']=sum(map(len,runs.values()))//2


def _loads(posts,lot,wind,flow=None):
    """Pressure normal to the span. Adjacent bays share a gust."""
    loads=[0.]*(len(posts)-1)
    if wind:
        phase=Random(wind['seed']+'/fence').uniform(0,2*pi)
        tornado=wind['event']=='tornado'
        for i,((x,y),(u,v)) in enumerate(zip(posts,posts[1:])):
            if flow:
                angle,speed=flow((x+u)*.5,(y+v)*.5)
            else:
                angle,speed=wind['direction']-lot['angle'],wind['strength']
            # Local -Y faces the interior of this clockwise boundary.
            inward=((v-y)*cos(angle)-(u-x)*sin(angle))/hypot(v-y,u-x)
            gust=.98+.21*sin(.68*i+phase)+.09*cos(i*1.87+phase)
            incidence=(.37+.63*abs(inward)) if tornado else (.13+.87*abs(inward))
            load=speed*incidence*gust
            loads[i]=load*(1 if inward>0 else -.86)
    elif lot.get('grade')==2:
        rear=[i for i,((x,y),(u,v)) in enumerate(zip(posts,posts[1:]))
              if min(y,v)>lot['d']-1]
        loads[Random(f"fence/{lot['seed']}").choice(rear)]=.64
    return loads


def _paint(base,heat):
    import geo
    if heat<.235:return base
    if heat<.415:tone,colour='toasted','#79563a'
    elif heat<.615:tone,colour='scorched','#493328'
    else:tone,colour='charred','#262321'
    return geo.material('cedar '+tone,colour,.92,noise=.83,scale=5)


def _boards(style):
    """Vertical fibres and slight variations between adjacent boards."""
    from botany import weather
    shades=(
        (('#64442a','#a67850'),('#754b31','#b68158'),('#795838','#ac8059')),
        (('#afada2','#d9d5c5'),('#a6a79e','#d5d2c4'),('#abaea6','#d5d6cc')),
        (('#685448','#967c65'),('#635040','#89725b'),('#765d48','#a38a74')),
    )[style]
    names=[f"cedar fence {style} {i}" for i in range(len(shades))]
    for name,(dark,light) in zip(names,shades):
        weather(name,dark,light,7,49,.002,.74,(1,1,.063))
    return names


def _panel(span,h,base,gate,load,temperatures,rng,clear,swatches,paint_rng):
    from geo import box,frame
    # Fit an integer number of actual pickets between the posts. A small
    # reveal distinguishes the gate from the fixed panels either side.
    usable=span-(.154 if gate else .12)
    count=max(2,round(usable/.144))
    pitch=usable/count
    gap=.025 if base=='#c3bfae' else .006
    a,heat,b=temperatures or (0.,0.,0.)
    boards=[(paint_rng.choice(swatches),paint_rng.uniform(-.008,.008)) for _ in range(count)]
    pressure=abs(load)
    # Near walls and side-yard utilities there is room only to lean. Boards
    # torn off outward remain at the foot of the post on the lot side.
    lean=0.
    if pressure>.53 and load>0:
        lean=min(1.51 if clear else .042,(pressure-.53)*3.8)
    if load<-.53:lean=-min(.048,(pressure-.53)*.3)
    # A burned-through bay may leave a cluster of boards at a surviving
    # post or only short fragments beside a fallen section of rail.
    if max(a,b,heat)>=.81:
        loss=max(0.,min(1.,((a+b+heat)/3.-.72)*3.6))
        run=.96 if clear else .36
        focus=rng.uniform(.16,.84)*span
        heading=rng.uniform(-.72,.72)
        timber=_paint(base,.86)
        if rng.random()>.35+.43*loss:
            length=usable*rng.uniform(.34,.86)
            box((span*.5,-.18,.038),(length,.087,.058),timber,
                (0,0,rng.uniform(-.10,.10)))
        for j in range(count):
            x=span/2+pitch*(j+.5-count/2)
            if rng.random()<.18+.47*loss+.52*abs(x-focus)/span:continue
            length=rng.uniform(.12,run)*(1.-.33*loss)
            yaw=heading+rng.uniform(-.64,.64)
            width=(pitch-gap)*rng.uniform(.34,.95)
            room=.5*(abs(sin(yaw))*length+abs(cos(yaw))*width)
            # Debris stays in the bay and clear of utilities at the gate.
            if room>=span/2:continue
            x=min(span-room,max(room,x+.25*length*sin(yaw)))
            y=-(length*abs(cos(yaw))*.5+rng.uniform(.06,.26)*run)
            box((x,y,.018+.005*(j%3)),(width,length,.027),timber,(0,0,yaw))
        return
    fallen=[]
    with frame((0,0,.047),(lean,0,0)):
        for j,z in enumerate((h*.21,h*.81)):
            if heat>.81-.09*j or pressure>1.02-.14*j:continue
            box((span/2,0,z),(usable+.012,.063,.101),_paint(base,heat))
            if gate:
                box((.164,.069,z),(.22,.022,.045),'black')
        if gate and pressure<.88 and heat<.72:
            box((span/2,-.018,.51*h),(hypot(usable-.07,.60*h),.037,.08),
                _paint(base,heat),(0,-atan2(.60*h,usable-.07),0))
            box((span-.115,.073,.62*h),(.17,.021,.065),'black')
        for i in range(count):
            x=span/2+pitch*(i+.5-count/2)
            tone,offset=boards[i]
            edge=a if x<span/2 else b
            char=(heat+(edge-heat)*abs(1-2*x/span))*rng.uniform(.91,1.09)
            if char>.82:continue
            if pressure>.53 and (pressure>1.02 or rng.random()<min(.72,(pressure-.52)*1.38)):
                fallen.append((x,tone))
                continue
            length=h*.973+offset
            if char>.54:length*=1-rng.uniform(.24,1.)*(char-.54)*2.85
            box((x,.049,length/2),(pitch-gap,.035,length),_paint(tone,char))
    for j,(x,tone) in enumerate(fallen):
        length=h*.973 if clear else rng.uniform(.25,.41)
        box((x,-length*.58,.026+.002*(j%4)),(pitch-gap,length,.032),tone,
            (0,0,rng.uniform(-.052,.052)))


def _draw(posts,door,style,loads,seed,heat,setback,borrowed,joints):
    from geo import box,frame
    h=(1.72,1.28,1.46)[style]
    base=('cedar','#c3bfae','deck')[style]
    rng=Random(seed)
    paint_rng=Random(f"pickets/{posts[0]}/{style}")
    swatches=_boards(style)
    for i,(x,y) in enumerate(posts):
        if any(a<=i<b for a,b in borrowed):continue
        damage=heat[2*i] if heat else 0.
        # Even a low yard screen must support its taller neighbour's rail.
        height=(max(h*1.04,1.49) if (x,y) in joints else h*1.04)
        if damage>=.81:height=rng.uniform(.19,.55)
        paint=_paint(base,damage)
        if not any(i==b for a,b in borrowed):
            box((x,y,.5*height),(.112,.112,height),paint)
            if damage<.73:box((x,y,height),(.14,.14,.047),paint)
        if i==len(loads):break
        u,v=posts[i+1]
        with frame((x,y,0),(0,0,atan2(v-y,u-x))):
            _panel(hypot(u-x,v-y),h,base,i==door,loads[i],
                   heat[2*i:2*i+3],rng,min(y,v)>setback+6.5,
                   swatches,paint_rng)


def enclosure(lot,style,wind=None,heat=(),flow=None):
    import landscape as land
    args=tuple(lot[k] for k in ('kind','seed','w','d','setback'))
    posts,door,borrowed=_path(lot)
    loads=_loads(posts,lot,wind,flow)
    seed=wind['seed'] if wind else f"{lot['kind']}/{lot['seed']}/fence"
    joints=lot.get('_boundary',{}).get(1,((),()))[1]
    key=('yard fence',args,style,seed,tuple(loads),heat,tuple(posts),borrowed,joints)
    part=land.template(key,_draw,posts,door,style,loads,seed,heat,lot['setback'],borrowed,joints)
    part['fence_style']=style
    bays=set(range(len(loads)))
    for a,b in borrowed:bays.difference_update(range(a,b))
    part['fence_bays']=len(bays)
    part['wind_bays']=sum(abs(loads[i])>.53 for i in bays)
    part['burned_bays']=sum(heat[2*i+1]>.235 for i in bays) if heat else 0
    return part


def _replace(base,old,new,shell=None):
    """Only this site sees the replacement. Keep all other instances shared."""
    import bpy
    result=bpy.data.collections.new(base.name+' yard')
    for key in base.keys():result[key]=base[key]
    for ob in base.objects:
        if ob not in old:result.objects.link(ob)
    if shell:result.objects.link(shell)
    ob=bpy.data.objects.new('Backyard fence',None)
    ob.instance_type='COLLECTION'
    ob.instance_collection=new
    ob.empty_display_size=.08
    ob['yard_fence']=True
    result.objects.link(ob)
    return result


def _remove_posts(base,lot):
    """The old packs batch their two end posts into the opaque house mesh.

    Match all eight corners per box, including both vertical levels. Never
    delete or remesh nearby house, planting or service equipment.
    """
    import bmesh
    import numpy as np
    w,d,y=lot['w'],lot['d'],lot['setback']
    ends=((-w/2+.19+2*int((w-.38)/2),d-.18),
          (w/2-.19,d-.32-2*int((d-y-3)/2)))
    for ob in base.objects:
        if ob.type!='MESH' or ob.get('transparency'):continue
        xyz=np.empty((len(ob.data.vertices),3),np.float32)
        ob.data.vertices.foreach_get('co',xyz.ravel())
        gone=[]
        for end in ends:
            indices=np.flatnonzero((abs(abs(xyz[:,:2]-end)-.056)<.0001).all(axis=1))
            if len(indices)!=8 or sum(abs(xyz[indices,2]-.008)<.0001)!=4:break
            gone.extend(indices)
        if len(gone)!=16:continue
        copy=ob.copy()
        copy.data=ob.data.copy()
        mesh=bmesh.new()
        try:
            mesh.from_mesh(copy.data)
            mesh.verts.ensure_lookup_table()
            bmesh.ops.delete(mesh,geom=[mesh.verts[i] for i in gone],context='VERTS')
            mesh.to_mesh(copy.data)
            copy.data.update()
        finally:
            mesh.free()
        return ob,copy
    raise ValueError(f'Cannot locate old terminal posts on {base.name}')


def _wind(b,plan):
    wind,flow=b.get('wind_damage'),None
    if plan and plan.get('wind_model') and plan['level']:
        # A narrow track may graze a rear fence and miss the house.
        from hazards import wind_at
        X,Y,_=b['origin']
        u,v=cos(b['yaw']),sin(b['yaw'])
        wind=dict(event=plan['disaster'],seed=f"{plan['disaster']}/{plan['seed']}/{b['id']}")
        def flow(x,y):
            gust=wind_at(plan,X+u*x-v*y,Y+v*x+u*y)
            return gust['direction']-b['yaw'],gust['wind']
    return wind,flow


def fit_fence(base,b,plan=None):
    """Upgrade imported parcels on assembly. Newly built assets use enclosure directly."""
    if b['kind'] not in homes.ENVELOPE:return base
    lot=b['lot']
    wind,flow=_wind(b,plan)
    prefix="Shared ('_screen', ("
    old={ob for ob in base.objects if ob.instance_collection and ob.instance_collection.name.startswith(prefix)}
    replacement=None
    if old:
        style=int(next(iter(old)).instance_collection.name[len(prefix)])
        shell,replacement=_remove_posts(base,lot)
        old.add(shell)
    else:
        current=next((ob for ob in base.objects if ob.get('yard_fence')),None)
        if current:
            if not wind:return base
            style=current.instance_collection['fence_style']
            old.add(current)
        elif any(ob.instance_collection and ob.instance_collection.name.startswith("Shared ('_pool',")
                 for ob in base.objects):
            style=Random(f"pool/{lot['seed']}").randrange(3)
        else:return base
    return _replace(base,old,enclosure(lot,style,wind,flow=flow),replacement)


def burn_fence(base,b,heat,surface=None):
    """Use the shared world-space heat field on both sides of property lines."""
    if b['kind'] not in homes.ENVELOPE:return base
    old=next((ob for ob in base.objects if ob.get('yard_fence')),None)
    if not old:return base
    lot=b['lot']
    style=old.instance_collection['fence_style']
    posts,_=yard_route(lot)
    u,v=cos(b['yaw']),sin(b['yaw'])
    X,Y,Z=b['origin']
    grade=surface.fronts.get(b['id']) if surface else None
    def sample(x,y):
        a,c=X+u*x-v*y,Y+v*x+u*y
        z=Z
        if grade:
            z=(grade.world(a,c) if abs(x)<=grade.a and y<=grade.depth else surface.ground(a,c))
        return heat(a,c,float(z)+.68)
    loads=[sample(*posts[0])]
    for (x,y),(a,c) in zip(posts,posts[1:]):
        loads.extend((sample(.5*(x+a),.5*(y+c)),sample(a,c)))
    if max(loads)<.235:return base
    return _replace(base,{old},enclosure(lot,style,heat=tuple(loads)))

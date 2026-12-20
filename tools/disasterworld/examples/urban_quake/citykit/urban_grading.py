"""Fit the grade between the independent level floors of an urban block.

The urban kit has front doors at the centre of a 20–28 m facade and a second
threshold 24 m behind it on a 12 m service lane. A building should have level
floors, but a whole city block cannot have four different level sidewalks.
All coordinates below are in metres. These are visual grading targets.
"""
from math import ceil, cos, sin


def rear_drop(z, opposite):
    """Keep the low door at grade and take the steep part at the high door.

    Allow about one metre of grade across the service lane. A steeper
    difference can use a single flight against the upper building. Leave
    smaller steps to the alley grade rather than creating a tiny riser.
    """
    if opposite is None:return 0.
    drop=min(3.40,z-opposite-1.04)
    return drop if drop>=.14 else 0.


def steps(drop):
    n=max(1,ceil(drop/.173))
    return n,(n-1)*.284,drop/n


def grade(surface,plan,x,y,raw):
    """Solve for one common pavement constrained by doors and building edges.

    Preserve the seeded street profile at each curb. Within each block,
    lower the ground on downhill sides and allow the building's foundation
    to show above it. Limit the uphill grade at walls so block paving cannot
    intersect the rooms. The block grid supplies all of the opposite pads,
    even if a preview omits the neighbouring building instances.
    """
    import numpy as np
    pads=plan['terrain']['pads']
    centers={(round(X,4),round(Y,4)):z for X,Y,_,_,a,b,z in pads if b==12}
    sites={}
    for site in plan.get('buildings',()):
        X,Y,_=site['origin']
        sites[round(X-5*sin(site['yaw']),4),round(Y+5*cos(site['yaw']),4)]=site
    surface.service_steps={}
    surface.service_areas={}
    zmax=np.full_like(raw,np.inf)
    prescribed=np.full_like(raw,np.nan)
    for X,Y,c,s,a,b,z in pads:
        # The urban grid has orthogonal streets. Rotating the coordinates
        # also handles the two rows of buildings that face away from the lane.
        R=max(a,b)+17
        i,j=np.searchsorted(x[0],[X-R,X+R])
        k,l=np.searchsorted(y[:,0],[Y-R,Y+R])
        rx,ry=x[:,i:j]-X,y[k:l,:]-Y
        u,v=rx*c+ry*s,ry*c-rx*s
        patch=prescribed[k:l,i:j]
        if b!=12:
            # The centre of a park remains usable for the rigid equipment.
            # Share the slope with planted edges before reaching the walk.
            patch[(abs(u)<=a*.52)&(abs(v)<=b*.52)]=z
            continue
        site=sites.get((round(X,4),round(Y,4)))
        opposite=centers.get((round(X-36*s,4),round(Y+36*c,4)))
        drop=rear_drop(z,opposite)
        if site and drop:
            surface.service_steps[site['id']]=drop
            if not site.get('collapse'):
                # Index only the cells intersecting the steps, for wind and
                # earthquake debris. x0,y0 is the centre of the service door.
                x0,y0=X-s*b,Y+c*b
                for ix in range(int((x0-8)//16),int((x0+8)//16)+1):
                    for iy in range(int((y0-8)//16),int((y0+8)//16)+1):
                        surface.service_areas.setdefault((ix,iy),[]).append((x0,y0,c,s,z,*steps(drop)))
        # The public entrance and its metal sill remain exactly level.
        # A hotel has a covered entrance whose two piers also need a seat.
        # Secondary loading bays can use the exposed base as a loading dock.
        hotel=site and site['category']=='Hotels'
        apron=5.6 if hotel else 2.
        reach=3.4 if hotel else .55
        # Cover every 1 m grid cell intersected by a structural constraint,
        # including previews with a fractional origin.
        front=(abs(u)<apron+1.-1.e-6)&(abs(v+b)<reach+1.-1.e-6)
        core=(abs(u)<1.01)&(abs(v)<1.01)
        patch[core|front]=z
        # A flight runs parallel to the building, extending towards local
        # +X to stay clear of the existing fire escape and the alley lane.
        end=steps(drop)[1]+2.24 if drop else 1.25
        back=(u>-2.45)&(u<end+1.)&(v>b-1.01)&(v<b+(2.36 if drop else 1.42))
        patch[back]=z-drop
        # The ceiling on the upper bank continues gently beyond the wall,
        # so a second doorway cannot force paving through the ground floor.
        du=np.maximum(abs(u)-a-.99,0.)
        dv=np.maximum(abs(v)-b-.99,0.)
        dist=np.hypot(du,dv)
        cap=z+(.11+.012*dist)*dist
        dst=zmax[k:l,i:j]
        np.minimum(dst,cap,out=dst)

    # Hold road grades and smooth only the available paving. Blender and the
    # transport / debris sampler use precisely the same triangulated field.
    if min(surface.w,surface.d)>=80:
        for road in plan['roads']:
            X,Y=road['x'],road['y']
            a,b=(40.,6.05) if not road['angle'] else (6.05,40.)
            i,j=np.searchsorted(x[0],[X-a,X+a+1.e-7])
            k,l=np.searchsorted(y[:,0],[Y-b,Y+b+1.e-7])
            prescribed[k:l,i:j]=raw[k:l,i:j]
    locked=np.isfinite(prescribed)
    h=np.minimum(raw,zmax)
    for _ in range(18):
        h[locked]=prescribed[locked]
        p=np.pad(h,1,mode='edge')
        h=(2*h+p[2:,1:-1]+p[:-2,1:-1]+p[1:-1,2:]+p[1:-1,:-2])/6
        np.minimum(h,zmax,out=h)
    h[locked]=prescribed[locked]
    surface.h=h.astype('<f4')
    surface.street.h=surface.h


def support(surface,x,y,h):
    """Height of the exposed landing or tread above the lane at one point."""
    for X,Y,c,s,z,n,run,rise in getattr(surface,'service_areas',{}).get((int(x//16),int(y//16)),()):
        u=(x-X)*c+(y-Y)*s
        v=(y-Y)*c-(x-X)*s
        if abs(u)<=1.3625 and 0<=v<=1.371:return max(h,z)
        if 1.3575<=u<=1.3575+run and .4635<=v<=1.3585:
            tread=min(n-1,1+int((u-1.3575)/.284))
            return max(h,z+.003-tread*rise)
    return h


def _stair(drop,material):
    """Build the landing, treads and guard between the two exact datums."""
    from geo import box,rod
    n,run,rise=steps(drop)
    edge=1.34
    end=edge+run
    # The sill itself reaches 285 mm into the alley. Keep the flight away
    # from gas meters and the panel, which project 430 mm from the wall.
    landing=-.002
    box((0,17.675,landing-.5*drop-.026),(2*edge,1.35,drop+.052),material)
    box((0,17.68,landing-.035),(2*edge+.045,1.382,.074),'concrete')
    for i in range(n-1):
        x=edge+.284*(i+.5)
        high=landing-rise*(i+1)
        low=-drop-.049
        box((x,17.911,(high+low)*.5),(.284,.873,high-low),material)
        box((x+.005,17.911,high-.021),(.309,.895,.052),'concrete')
    if n<3:return
    steel='#373936'
    def rail(p,q):
        rod(p,q,.025,steel,8)
        intervals=max(1,ceil(abs(q[0]-p[0])/.99))
        for i in range(intervals+1):
            x,y,h=(a+(b-a)*(i/intervals) for a,b in zip(p,q))
            rod((x,y,h-.97),(x,y,h),.021,steel,8)
        rod((*p[:2],p[2]-.42),(*q[:2],q[2]-.42),.016,steel,7)
    rail((-1.295,17.05,.963),(-1.295,18.30,.963))
    rail((-1.295,18.30,.963),(edge-.044,18.30,.963))
    for y in (17.51,18.30):
        rail((edge-.044,y,.963),(end-.043,y,.963-drop+rise))


def _street_base(b,material,below):
    """Support projecting columns and secondary industrial loading doors."""
    from geo import box
    w=b['width']
    style=b['rule']['style']
    n=b['rule']['bays']|1
    bay=w/n
    def pier(u,v,width,depth):
        low=max(below(u+i*width*.5,v+j*depth*.5) for i in (-1,1) for j in (-1,1))
        if low>.012:
            box((u,v,-.5*(low+.11)),(width,depth,low+.11),material)
    if style in ('hall','library'):
        for j in range(1,n):
            pier(-w/2+j*bay,-7.51,.68,.67)
    elif style=='brace':
        for u in (-w/2,w/6):
            pier(u,-7.63,.49,.48)
    elif style in ('garage','depot','workshop'):
        # Downhill loading doors open onto a raised dock. The dedicated
        # central pedestrian door and uphill bays remain at street level.
        for j in range(0,n,2):
            if j==n//2:continue
            u=(j-n//2)*bay
            if below(u,-7)>.16:
                span=bay-.4
                pier(u,-7.326,span,.664)
                box((u,-7.33,-.037),(span+.048,.694,.092),'concrete')
                for side in (-1,1):
                    a=u+side*(span*.5-.17)
                    if below(a,-7.65)>.22:
                        box((a,-7.72,-.131),(.216,.138,.253),'black')


def foundations(plan,surface):
    """Finish exposed floor edges after fitting the pavement, before fallout."""
    import geo
    import numpy as np
    geo.start('Hillside foundations')
    palette=[geo.material('Foundation / '+name,col,.88,noise=.46,scale=6,brick=2)
             for name,col in [('limestone','#968c7e'),('granite','#807c72'),
                              ('sandstone','#a4947e'),('slate','#686963')]]
    for b in plan['buildings']:
        if b.get('collapse'):continue
        x,y,z=b['origin']
        c,s=cos(b['yaw']),sin(b['yaw'])
        # Sample the actual footprint edge, including fractional grid cells.
        w=b['width']
        u=np.linspace(-w/2,w/2,round(w*2)+1)
        v=np.linspace(-7,17,49)
        U=np.concatenate((u,u,np.full_like(v,-w/2),np.full_like(v,w/2)))
        V=np.concatenate((np.full_like(u,-7),np.full_like(u,17),v,v))
        delta=z-surface.sample(x+c*U-s*V,y+s*U+c*V)
        drop=surface.service_steps.get(b['id'],0.)
        if delta.max()<.028 and not drop:continue
        material=palette[b['rule']['finish']%len(palette)]
        with geo.frame((x,y,z),(0.,0.,b['yaw'])):
            # The original slab occupies the first 257 mm below floor
            # level. Cover its edge and continue the same course below it.
            with geo.group('Exposed cellar masonry'):
                depth=float(delta.max())+.24
                geo.box((0,5,-.5*depth-.022),(w+.022,24.022,depth),material)
                geo.box((0,5,-.101),(w+.064,24.064,.155),'concrete')
                _street_base(b,material,lambda u,v:z-surface(x+c*u-s*v,y+s*u+c*v))
            with geo.group('Basement service lines'):
                # The pack's pipe stubs originally reached only the level
                # floor. Give them elbows into the exposed basement wall.
                for u,v,r in ((-2.54,.166,.039),(-2.12,.166,.039),(-1.70,.166,.039),
                              (1.70,.175,.044),(1.96,.175,.044),(2.20,.175,.044),
                              (5.48,.072,.031),(5.57,.072,.031)):
                    h=z-surface(x+c*u-s*17,y+s*u+c*17)
                    if h>.027:
                        toe=-min(.41,h*.5)
                        geo.rod((u,17+v,.021),(u,17+v,toe),r,'steel',8)
                        geo.rod((u,17+v,toe),(u,17,toe),r,'steel',8)
                for u in (-9.53,9.53):
                    h=z-surface(x+c*u-s*17.41,y+s*u+c*17.41)
                    if h>.14:
                        geo.rod((u,17.41,.155),(u,17.41,-h+.105),.088,'zinc',10)
                        geo.rod((u,17.41,-h+.105),(u,17.65,-h+.063),.088,'zinc',10)
                        for t in np.arange(.25,h-.05,1.15):
                            geo.rod((u,17.41,-t),(u,17,-t),.032,'steel',7)
                            geo.rod((u,17.41,-t-.03),(u,17.41,-t+.03),.107,'steel',10)
            if drop:
                with geo.group('Service door steps'):_stair(drop,material)
    geo.flush()


def service_lane(mesh,surface,matrix):
    """Replace the block's individual asphalt tiles with a continuous lane.

    A tilted collection of the original 2 m tiles produces a checkerboard at
    grazing angles. Share surface normals and the terrain's SW–NE diagonal,
    including on rotated blocks. Leave the two curb ramps in place.
    """
    import bmesh
    import numpy as np
    index=mesh.materials.find('service')
    if index<0:return
    bm=bmesh.new()
    bm.from_mesh(mesh)
    inside={v for f in bm.faces if f.material_index==index and abs(f.calc_center_median().x)<32
            for v in f.verts}
    if not inside:
        bm.free()
        return
    bmesh.ops.delete(bm,geom=list(inside),context='VERTS')
    # The library uses an orthogonal grid. Work in world coordinates so
    # the edges of a non-integer crop can pass between terrain samples.
    rot=np.rint(np.asarray(matrix)[:2,:2])
    center=np.asarray(matrix)[:2,3]
    hx,hy=abs(rot)@np.array([32.,6.])
    def knots(start,length,half,n):
        a=np.linspace(-length/2,length/2,n+1)
        return np.r_[start-half,a[abs(a-start)<half-1.e-5],start+half]
    X,Y=np.meshgrid(knots(center[0],surface.w,hx,surface.nx),
                    knots(center[1],surface.d,hy,surface.ny))
    H=surface.sample(X,Y)
    P=(np.stack([X,Y],axis=2)-center)@rot
    prev=None
    for row,h in zip(P,H):
        now=[bm.verts.new((u,v,z)) for (u,v),z in zip(row,h)]
        if prev:
            for i in range(1,len(now)):
                a,b,c,d=prev[i-1],prev[i],now[i],now[i-1]
                for tri in ((a,b,c),(a,c,d)):
                    f=bm.faces.new(tri)
                    f.material_index=index
                    f.smooth=True
        prev=now
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()


def settle_service(mesh,building,surface):
    """Seat loose chips from a failed meter box on the lane or the stairs.

    The rear services mesh also contains intact pipes, ladders and wiring.
    Move only small detached components whose entire extent lies near the
    original floor. Leave the rest of the authored geometry rigid.
    """
    import bmesh
    bm=bmesh.new()
    bm.from_mesh(mesh)
    origin=building.matrix_basis
    for vert in bm.verts:
        if vert.tag or vert.co.z>.24 or vert.co.y<17.2:continue
        part=[vert]
        vert.tag=True
        for v in part:
            for edge in v.link_edges:
                q=edge.other_vert(v)
                if q.tag:continue
                part.append(q)
                q.tag=True
        if len(part)!=8 or any(v.co.z>.24 or v.co.y<17.14 for v in part):continue
        # Sampling each corner also accounts for a chip straddling a riser.
        supports=[]
        for v in part:
            X,Y,_=origin@v.co
            z=support(surface,X,Y,surface(X,Y))-building.location.z
            supports.append(z-v.co.z)
        for v in part:v.co.z+=max(supports)-.001
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

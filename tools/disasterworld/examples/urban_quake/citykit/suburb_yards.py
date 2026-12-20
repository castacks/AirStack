"""Residential parcels in metres. The sidewalk meets the near edge at y=0."""
from math import cos, pi, sin, tau
from random import Random

import botany
import impact
import residential_failure
import landscape as land
import streets
import suburb_homes
from suburb_fences import enclosure, fit_fence, burn_fence
from geo import box, frame, poly, rod


def _mailbox(colour, lean):
    # The upper shell rolls over the curved end of a rural letter box.
    with frame((0, 0, 0), (0, lean, 0)):
        box((0, .19, .56), (.103, .103, 1.13), 'cedar')
        box((0, 0, 1.04), (.105, .65, .089), 'deck')
        rod((0, .177, .69), (0, -.151, 1.017), .043, 'cedar', 4)
        cross = [(-.124, 1.08), (.124, 1.08)]
        for j in range(13):
            t = j*pi/12
            cross.append((.124*cos(t), 1.242+.124*sin(t)))
        n = len(cross)
        vertices = [(x, y, z) for y in (-.254, .254) for x,z in cross]
        faces = [(i, i+n, (i+1)%n+n, (i+1)%n) for i in range(n)]
        poly(vertices, faces+[tuple(range(n)), tuple(reversed(range(n,n*2)))], colour)
        for j, (x,z) in enumerate(cross):
            a,b = cross[j-1]
            rod((a, -.254, b), (x, -.254, z), .007, 'steel', 5)
        box((0, -.277, 1.34), (.072,.051,.012), colour)
        box((.132, .07, 1.284), (.012,.024,.213), '#a83624')
        box((.132, .037, 1.37), (.012,.084,.064), '#a83624')
        rod((.123, .069, 1.185), (.151, .069, 1.185), .019, 'steel', 8)


def _cart(colour):
    # Tapered residential carts with a wheeled axle and molded lid.
    vertices = [(i*w, j*d, z) for w,d,z in ((.24,.28,.096),(.31,.345,1.04))
                for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
    faces = [(i,(i+1)%4,4+(i+1)%4,4+i) for i in range(4)]
    poly(vertices, faces+[(3,2,1,0)], colour)
    for z in (.94,1.01):
        box((0,0,z),(.646,.72,.034),colour)
    box((0,0,1.061),(.66,.74,.065),colour)
    for j in range(4):
        box((j*.153-.23,0,1.097),(.065,.58,.016),colour)
    for s in (-1,1):
        rod((.228*s,.27,.126),(.328*s,.27,.126),.126,'tyre',14)
        rod((.329*s,.27,.126),(.333*s,.27,.126),.046,'steel',9)
        rod((.259*s,.29,.827),(.259*s,.42,1.04),.021,colour,7)
    rod((-.29,.42,1.04),(.29,.42,1.04),.02,'black',9)
    rod((-.225,-.341,.57),(.225,-.341,.57),.018,'steel',7)


def _condenser():
    box((0,0,.057),(1.19,1.18,.114),'concrete')
    box((0,0,.514),(.848,.848,.793),'#343638')
    casing = '#aaa99d'
    for z in (.161,.883):
        box((0,0,z),(.915,.915,.112),casing)
    for i in (-1,1):
        for j in (-1,1):
            box((.413*i,.413*j,.511),(.086,.086,.618),casing)
        for k in range(15):
            box((.436*i,0,.239+.041*k),(.02,.791,.015),'#706e63')
            box((0,.436*i,.239+.041*k),(.791,.02,.015),'#706e63')
    rod((0,0,.938),(0,0,.945),.373,'black',28)
    for j in range(1,8):
        r = j*.05
        for i in range(20):
            a,b = i*tau/20,(i+1)*tau/20
            rod((r*cos(a),r*sin(a),.957),(r*cos(b),r*sin(b),.957),.006,'steel',4)
    for a in (0,pi/3,2*pi/3):
        box((0,0,.961),(.758,.016,.013),'steel',(0,0,a))
    rod((0,0,.948),(0,0,.972),.093,casing,16)


def _garden_shed(colour):
    box((0,0,.05),(3.55,2.91,.1),'concrete')
    box((0,0,1.228),(3.26,2.64,2.268),colour)
    trim = '#d9d3bc'
    for s in (-1,1):
        for j in range(16):
            z = .171+j*.14
            box((0,s*1.321,z),(3.26,.019,.026),colour)
            box((s*1.63,0,z),(.019,2.64,.026),colour)
        poly([(-1.63,s*1.32,2.36),(1.63,s*1.32,2.36),(0,s*1.32,3.027)],
             [(0,1,2) if s<0 else (2,1,0)],colour)
        box((s*.894,0,2.674),(1.94,2.96,.084),'roof membrane',(0,s*.39,0))
        box((s*.416,-1.36,1.12),(.817,.042,2.04),colour)
        for t in (-1,1):
            box((1.617*s,1.32*t,1.22),(.092,.083,2.26),trim)
            box((.416*s,-1.401,1.12+t*.973),(.83,.049,.09),trim)
        box((s*.81,-1.404,1.12),(.081,.05,2.03),trim)
        box((s*.417,-1.4,1.12),(.082,.049,2.091),trim,(0,-s*.371,0))
        box((s*.053,-1.444,1.126),(.031,.042,.184),'black')
    box((0,-1.395,1.12),(.08,.047,2.057),trim)


def _kitchen_garden():
    for i in (-1,1):
        x = i*.872
        box((x,0,.147),(1.19,3.16,.277),'soil')
        for s in (-1,1):
            box((x+.6*s,0,.18),(.059,3.25,.353),'deck')
            box((x,1.593*s,.18),(1.2,.046,.353),'slats')
        for j in range(4):
            land.place(land.template(('flowers',j),botany.clump,j),
                       x,j*.77-1.14,.27,angle=j*pi,scale=.71)


def _pool():
    # Above-ground pool with sheet metal wall, rim, uprights and tubular ladder.
    rod((0,0,0),(0,0,1.14),2.56,'#91998f',48)
    rod((0,0,1.141),(0,0,1.154),2.51,'water',48)
    for i in range(32):
        a,b = tau*i/32,tau*(i+1)/32
        rod((2.56*cos(a),2.56*sin(a),1.199),(2.56*cos(b),2.56*sin(b),1.199),
            .077,'white',6)
        if i%2==0:
            box((2.56*cos(a),2.56*sin(a),.579),(.102,.145,1.159),'white',(0,0,a))
    for x in (-.241,.241):
        rod((x,-3.154,0),(x,-2.62,1.68),.035,'steel')
        rod((x,-2.62,1.68),(x,-2.39,1.68),.035,'steel')
        rod((x,-2.39,1.68),(x,-2.14,1.12),.035,'steel')
    for j in range(1,5):
        box((0,-3.154+.095*j,.292*j),(.496,.18,.055),'white')


def _tree(x,y,rng,scale):
    r = min(.976,scale)
    rod((x,y,0),(x,y,.023),r,'bark mulch',18)
    land.tree(x,y,rng.randrange(180),scale,.012)
    for j in range(3):
        t = j*tau/3+rng.uniform(-.31,.31)
        land.place(land.template(('grass edging',j),botany.grasses,j,'grass'),
                   x,y,.022,t,r)


def _border(x,y,length,rng,sources):
    # Scalloped foundation bed. The rear edge stays clear of the siding.
    n = max(4,int(length/.38))
    points = [(x-length/2+i*length/n, y-1.19-.156*sin(i*.75)-rng.uniform(0,.082)) for i in range(n+1)]
    edge = points+[(x+length/2,y),(x-length/2,y)]
    poly([(x,y,.028)]+[(a,b,.028) for a,b in edge],
         [(0,1+j,1+(j+1)%len(edge)) for j in range(len(edge))],'bark mulch')
    land.ribbon(points,.048,'cedar',z=.041)
    count = max(1,int(length/1.16))
    for j in range(count):
        u = x+length*((j+.5)/count-.5)
        if rng.random()<.53:
            k = rng.randrange(3)
            plant = land.template(('bush',k),botany.bush,k)
            scale = rng.uniform(.42,.61)
        else:
            k = rng.randrange(5)
            plant = land.template(('flowers',k),botany.clump,k)
            scale = rng.uniform(.66,.91)
        contact=impact.resolve(sources,u,y-.61,0,.78,.72,'plant')
        pressed=scale*(.22 if contact and contact['severity']==2 else .58 if contact else 1)
        ob=land.place(plant,u,y-.61,.029,angle=rng.uniform(-.34,.34),scale=pressed)
        impact.tag(ob,contact)


def _verge(length):
    """Small whorls where the mower misses a hard edge, densest at the seam."""
    rng = Random(f'edge/{length}')
    tones = ('#577235','#92974e','#707f3f','#445733','#a2a057')
    verts = []
    faces = [[] for _ in tones]
    for _ in range(round(length*109)):
        x = .006+rng.random()**2*.38
        y = rng.uniform(.012,length-.012)
        angle = rng.uniform(0,tau)
        h = rng.uniform(.021,.076)
        for j in range(4):
            a = angle+j*2.4
            dx,dy = .0042*cos(a),.0042*sin(a)
            first = len(verts)
            verts.extend(((x-dx,y-dy,-.003),(x+dx,y+dy,-.003),
                          (x-dy*6,y+dx*6,h*rng.uniform(.59,1.09))))
            faces[rng.randrange(5)].append((first,first+1,first+2))
    import geo
    geo.surface_mesh(verts,zip(faces,tones))


def _lantern():
    rod((0,0,0),(0,0,.353),.019,'black',8)
    rod((0,0,.321),(0,0,.394),.042,'#dfddc6',8,.057)
    rod((0,0,.389),(0,0,.414),.094,'black',12,.062)


def _entry(walk,drive,dw,setback,rng,damage,grade,sources):
    # Broom-finished driveway or an older asphalt pad. Expansion joints subdivide slabs.
    asphalt = rng.random() < .37
    finish = rng.choice(streets.PAVERS)
    box((drive,setback/2,.005),(dw,setback,.03),'tarmac' if asphalt else 'gutter')
    if not asphalt:
        cols = 2 if dw>4 else 1
        rows = max(2,round(setback/2.58))
        for i in range(cols):
            for j in range(rows):
                x = drive+dw*((i+.5)/cols-.5)
                y = setback*(j+.5)/rows
                box((x,y,.02),(dw/cols-.013,setback/rows-.014,.008),finish)
    if grade and damage.random() < (.0,.35,.84)[grade]:
        # Crack running across a drive, with a tapered branching end.
        y = damage.uniform(1.24,setback-1.87)
        path = [(drive+dw*(j/10-.5),y+.087*j+damage.uniform(-.146,.146)) for j in range(11)]
        land.ribbon(path,.017*grade,'tar seam',.026)
        land.ribbon([path[4],(drive-.37,y+.04),(drive-.348,y-.32),(drive-.59,y-.61)],
                    .013,'tar seam',.026)
    # A jointed pedestrian walk meanders from sidewalk to porch steps.
    length = setback-1.36
    bow = rng.choice((0,0,.34,.75,1.05))*(-1 if walk < drive else 1)
    rows = max(4,round(length/1.12))
    def center(t):
        return walk+bow*sin(pi*t)**2
    for j in range(rows):
        a,b = j/rows,(j+1)/rows
        x1,x2 = center(a),center(b)
        y1,y2 = a*length,b*length-.014
        vertices = [(x+s*.608,y,z) for z in (0,.032) for x,y,s in
                    ((x1,y1,-1),(x1,y1,1),(x2,y2,1),(x2,y2,-1))]
        poly(vertices, [(4,5,6,7)]+[(k,(k+1)%4,(k+1)%4+4,k+4) for k in range(4)],finish)
    for side in (-1,1):
        # Quantized length bounds the template count for custom setbacks.
        run = max(1,int(setback)-1)
        land.fixture(_verge,drive+side*dw/2,0 if side>0 else run,
                     0 if side>0 else pi,.009,run)
    if length>5 and abs(bow)<.8 and rng.random()<.54:
        for t in (.13,.39,.65):
            x = center(t)+(.879 if walk<drive else -.879)
            contact=impact.resolve(sources,x,t*length,0,.17,.17,'light')
            part=land.template(('path light',),_lantern)
            with frame((x,t*length,.009+(.095 if contact else 0)),(1.54 if contact else 0,0,0)):
                impact.tag(land.place(part,0,0),contact)
    # The garage apron remains navigable even when the letter box has been struck.
    sign = 1 if drive>walk else -1
    x = drive+sign*(dw/2+.56)
    contact=impact.resolve(sources,x,.632,0,.38,.56,'mailbox')
    lean=.46*sign if contact else 0
    colour=rng.choice(('black','#eeeeea','#46594b','#564e44'))
    part=land.template(('letter box',colour,lean),_mailbox,colour,lean)
    impact.tag(land.place(part,x,.632,.009),contact)


def _lodged(part,source,x,y,angle):
    """Rest fragments on the actual post-impact hood, glass and roof profile."""
    from mathutils.bvhtree import BVHTree
    from quake import shard
    trees=[]
    for ob in part.objects:
        if ob.type!='MESH':continue
        mesh=ob.data
        trees.append(BVHTree.FromPolygons([ob.matrix_world@v.co for v in mesh.vertices],
                                          [p.vertices[:] for p in mesh.polygons]))
    # Sample the falling material in the lot frame; test only where it meets
    # the body. Vertical rays skip open windows and holes.
    rng=Random(f"lodged/{x}/{y}")
    count=0
    for _ in range(52):
        i,j=rng.uniform(-1.59,1.59),rng.uniform(-.71,.71)
        u=x+i*cos(angle)-j*sin(angle)
        v=y+j*cos(angle)+i*sin(angle)
        dist=source['y']-v
        if not 0<dist<source['reach']:continue
        if abs(u-source['x'])>source['width']/2+.15*dist:continue
        height=0
        for tree in trees:
            pos,normal,face,depth=tree.ray_cast((i,j,2.7),(0,0,-1),2.1)
            if pos is not None and abs(normal.z)>.75:
                height=max(height,pos.z)
        if height<.79:continue
        size=rng.uniform(.037,.123)
        timber=source['material']=='timber'
        length=size*(3.46 if timber else 1.61)
        h=size*(.31 if timber else .61)
        mat=rng.choice(('oak','cedar','plaster') if timber else ('brick2','brick1','mortar chips'))
        shard(u,v,.024+height+h*.33,length,size,h,mat,rng,(.041,.084,rng.random()*pi))
        count+=1
        if count>=12:break


def _parking(kind,drive,dw,setback,rng,sources):
    spaces = (drive-1.31,drive+1.31) if dw>=5.1 else (drive,)
    for x in spaces:
        if rng.random()<.44 or setback<5.94:
            continue
        angle = rng.choice((-pi/2,pi/2))+rng.uniform(-.026,.026)
        # Allow 2.45 m either side of the vehicle center and the garage
        # projection, leaving a walking gap in front of the closed door.
        stop = setback-(3.07 if kind=='cottage' else 4.05)
        y = rng.uniform(2.49,max(2.49,stop))
        style = rng.choice((0,0,1,1,1,2))
        colour = rng.choice(streets.AUTO)
        contact=impact.resolve(sources,x,y,angle,*streets.FLEET[style].footprint)
        hit=impact.car_hit(contact)
        part=land.template(('car',colour,style,hit),streets.car,colour,style,hit)
        impact.tag(land.place(part,x,y,.024,angle),contact)
        if contact and contact['severity']==2:
            source=next(s for s in sources if s['key']==contact['source'])
            _lodged(part,source,x,y,angle)


def _fallout(source,seed):
    """Material and running distance follow the component that actually let go."""
    from quake import shard
    rng=Random(f"fallout/{source['key']}/{seed}")
    reach=source['reach']
    half=source['width']/2
    major=source['grade']==2
    timber=source['material']=='timber'
    # A folded lintel and broken frame leave long lengths, brick veneer leaves
    # short heavy chunks, and local glazing damage only scatters small shards.
    for i in range(int(50*half+35) if major else 24):
        f=rng.random()**1.44
        side=rng.uniform(-1,1)
        offset=side*(half+.15*f*reach)
        x=source['x']+offset
        y=source['y']-f*reach
        size=rng.uniform(.041,.149)*(1.24-.56*f) if major else rng.uniform(.019,.057)
        if timber:
            a,b,h=size*rng.uniform(1.7,4.07),.84*size,.37*size
            mat=rng.choice(('cedar','oak','pulled canvas','plaster'))
        elif major:
            a,b,h=size*1.78,size,.68*size
            mat=rng.choice(('brick2','brick1','mortar chips','concrete','dust'))
        else:
            a,b,h=size,size*.86,.012
            mat=rng.choice(('glass','steel','#919da2'))
        z=.032
        if major and f<.44:
            rise=.48*(1-f/.44)**1.72*(1-.82*abs(side))
            if rise>.043:
                shard(x,y,z+rise*.5,.31,.37,rise,'dust',rng,(.011,.052,rng.random()*pi))
                z+=rise
        shard(x,y,z+h*.41,a,b,h,mat,rng,(rng.uniform(-.14,.14),.031,rng.random()*pi))
    if source['key']=='garage':
        for j in range(4):
            x=source['x']+rng.uniform(-half*.57,half*.57)
            y=source['y']-.54-.18*j
            box((x,y,.236-.034*j),(half*.92,.164,.094),rng.choice(('oak','zinc')),
                (.12,.094,rng.uniform(-.5,.5)))


def _front_garden(kind,seed,grade,w,setback,rng,front_grade):
    walk,drive = suburb_homes.frontage(kind,seed)
    dw = suburb_homes.DRIVES[kind]
    side = 1 if drive>walk else -1
    damage = Random(f'yard/{kind}/{seed}/damage')
    # A side-wall failure does not drop the garage onto a parked car.
    # Ground cracking and fence damage still use the overall parcel grade.
    sources=residential_failure.detached_failure(kind,seed,front_grade,setback)['sources']
    _entry(walk,drive,dw,setback,rng,damage,grade,sources)
    _parking(kind,drive,dw,setback,rng,sources)
    for source in sources:
        _fallout(source,seed)
    # Plant a low bed on the side away from the garage.
    edge = -side*(suburb_homes.ENVELOPE[kind][0]/2-.35)
    end = walk-side*2.19
    span = abs(edge-end)
    if span>1.04:
        _border((edge+end)/2,setback-.37,span,rng,sources)
    # Mature specimens set back from sidewalks and clear of the stoop.
    if rng.random()<(.61 if kind=='duplex' else .86):
        x = -side*(w/2-rng.uniform(2.49,3.54))
        y = rng.uniform(2.4,setback-3.12)
        scale = min(rng.uniform(.83,1.37), (setback-y)/3.75,abs(x-walk)/3.57)
        _tree(x,y,rng,scale)
    if kind=='estate':
        _tree(side*(w/2-2.77),rng.uniform(3.15,5.47),rng,.93)
    # Carts are normally stowed by the side wall but some have been put out.
    curb = rng.random()<.29
    x = side*(suburb_homes.ENVELOPE[kind][0]/2+1.01)
    if curb:
        x = side*(w/2-1.02)
    for i,c in enumerate(('#27405b','#36483b')):
        y = .718 if curb else setback+1.34+i*.967
        px = x-side*i*.82 if curb else x
        # If a garage extends close to the property line, put carts on the opposite side.
        if curb and abs(px-drive)<dw/2+1.42:
            px = -side*(w/2-.98-i*.82)
        contact=impact.resolve(sources,px,y,0,.66,.74,'cart')
        tipped=bool(contact)
        with frame((px,y,.009),(0,0,rng.uniform(-.154,.154))):
            with frame((0,0,.426 if tipped else 0),(-pi/2 if tipped else 0,0,0)):
                impact.tag(land.place(land.template(('cart',c),_cart,c),0,0),contact)


def _back_garden(kind,seed,grade,w,d,setback,rng):
    side = rng.choice((-1,1))
    land.fixture(_condenser,side*(suburb_homes.ENVELOPE[kind][0]/2+1.13),setback+5.04,0,.01)
    depth = d-setback-suburb_homes.ENVELOPE[kind][1]
    # Reserve the full building envelope, even for short garage wings.
    if depth>4.9 and rng.random()<.76:
        y = d-depth+2.14
        box((0,y,.029),(4.6,4.06,.044),'park paving')
        land.fixture(land.table,0,y,0,0,0,0,rng.random()<.47)
    pool=False
    if depth>7.9:
        s = rng.choice((-1,1))
        _tree(s*(w/2-3.14),d-3.31,rng,rng.uniform(.95,1.52))
        if w>22:
            _tree(s*(w/2-6.38),d-2.68,rng,rng.uniform(.81,1.11))
        if depth>10.6 and w>=21 and rng.random()<.156:
            pool=True
            land.fixture(_pool,-s*(w/2-4.63),d-4.84,0,.009)
        elif rng.random()<.56:
            colour = rng.choice(('#606d62','#737b85','#765547','#867f6b'))
            land.fixture(_garden_shed,-s*(w/2-3.12),d-3.71,0,.01,colour)
        else:
            land.fixture(_kitchen_garden,-s*(w/2-3.72),d-4.038,0,.009)
    fenced=rng.random()<.64
    if fenced or pool:
        style=rng.randrange(3) if fenced else Random(f"pool/{seed}").randrange(3)
        lot=dict(kind=kind,seed=seed,grade=grade,w=w,d=d,setback=setback)
        fence=land.place(enclosure(lot,style),0,0)
        fence['yard_fence']=True


def draw(kind,seed,grade,w,d,setback,*,front_grade=None):
    """Draw a yard around a separately instanced house with matching kind and seed."""
    botany.weather('rye lawn','#304324','#828f47',.382,62,.024)
    botany.weather('summer lawn','#48532b','#a9a662',.432,51,.031)
    rng = Random(f'{kind}/{seed}/landscaping')
    lawn = rng.choice(('turf','turf','rye lawn','summer lawn'))
    box((0,d/2,-.016),(w-.011,d-.011,.05),lawn)
    _front_garden(kind,seed,grade,w,setback,rng,grade if front_grade is None else front_grade)
    _back_garden(kind,seed,grade,w,d,setback,rng)

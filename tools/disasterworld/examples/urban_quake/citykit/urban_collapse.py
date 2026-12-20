"""Total structural loss for the urban masonry and framed construction sets.

Coordinates match the pack datum: street wall at -7, service wall at +17.
These are seeded resting poses, not a dynamic engineering simulation. The
offline contact fans also drive the apron mesh and chunk distribution.
"""
from random import Random
from math import pi, sin, cos, exp, ceil, atan
import impact


def supports(b):
    return (b['rule']['levels'] >= 2 and
            b['rule']['style'] not in {'timber','greenhouse','depot','garage','workshop'})


def _stream(b, part):
    return Random(f"pancake/{b.get('collapse_seed',b['id'])}/{b['asset']}/{part}")


def sources(b):
    from seismic import limit_fan
    fans = _free_sources(b)
    for src in fans:
        limit_fan(src, b.get('side_stop'))
    return fans


def _free_sources(b):
    """Split the frontage at structural bays so the fall can miss a parked car."""
    r = _stream(b,'fan')
    w, h = b['width'], b['height']
    count = max(3,round(w/5))
    lead = r.randrange(count)
    out = []
    def add(key,x,y,angle,width,reach,face):
        src = impact.source(key,x,y,angle,width,reach,h,'concrete')
        src.update(face=face,mesh_reach=reach)
        out.append(src)
    for i in range(count):
        reach = min(10.6,5.7+.18*h)*r.uniform(.87,1.08)
        if i!=lead:
            reach *= r.uniform(.31,.91) if abs(i-lead)<2 else r.uniform(.24,.75)
        add('front-'+str(i),w*((i+.5)/count-.5),-7,-pi/2,w/count,reach,0)
    for face in (-1,1):
        for j in range(4):
            reach = min(7.4,2.8+h*.09)*r.uniform(.47,1.13)
            add(f'edge{face}/{j}',face*w/2,-4+6*j,pi if face<0 else 0,6.,reach,face)
    return out


def draw(b):
    import geo, fronts
    from geo import frame,box,rod,poly,group
    r = _stream(b,'structure')
    U = r.uniform
    w, n, style = b['width'], b['rule']['levels'], b['rule']['style']
    half = w/2
    brick = style in fronts.OLD
    modern = style in fronts.MODERN
    skin = ('brick' if brick else 'panel' if modern else 'cast') + str(b['rule']['finish'])
    trim = fronts.TRIMS[b['rule']['finish']]
    rust = geo.material('Collapse / oxidation','#614436',.7,.39,.8,11)
    shades = [geo.material('Collapse / %s'%c,c,.89,0,1,6)
              for c in ('#91897e','#c6baab','#aaa295','#706964','#dad2c4','#827c71',
                        '#9c5c49','#b77551','#855041','#b7a38d','#716253')]
    mass = shades[:6] + (shades[6:9]*2 if brick else shades[9:])
    aggregate = shades[0]
    lintel = shades[2]
    steel = '#3d4141'
    paint = r.choice(('#b2c7bd','#9cabb7','#b1978c','#baab8b'))
    details = _stream(b,'roof and exposed rails')
    glazing = ('#557077','#66858c','#40525a')
    # Skew a chipped prism instead of stamping axis-aligned bricks.
    def shard(x,y,z,size,mat=None,slab=False,flat=False):
        d = size*U(.3,.89)
        h = min(.16,size*.18) if slab else size*U(.14,.57)
        a = U(-pi,pi)
        u,v = cos(a),sin(a)
        sx,sy = (0,0) if flat else (U(-.54,.54),U(-.41,.41))
        pts = []
        sides = r.randrange(4,7)
        for j in range(sides):
            t = 2*pi*(j+U(-.25,.25))/sides
            dx,dy = size*cos(t)*U(.71,1.15),d*sin(t)*U(.75,1.12)
            pts.append((dx*u-dy*v,dy*u+dx*v,sx*dx+sy*dy))
        verts = [(x+p*U(.8,1.06),y+q*U(.81,1.11),z+t+h*sg*U(.59,1.26))
                 for sg in (-1,1) for p,q,t in pts]
        faces = [tuple(reversed(range(sides))),tuple(range(sides,2*sides))]+list(geo.strip(sides))
        chosen = mat or r.choice(mass)
        if size>.48 and chosen in shades[6:9]:
            chosen = skin if details.random()<.52 else aggregate
        poly(verts,faces,chosen)

    def bent(p,dx,dy,dz):
        x,y,z=p
        q=(x+dx*.59+U(-.08,.08),y+dy*.59,z+dz*.72+U(-.06,.14))
        end=(x+dx,y+dy,z+dz-.17)
        rod(p,q,.013,rust,5)
        rod(q,end,.013,rust,5)

    def sash(x,y,z,width):
        """A twisted aluminium casement with a few retained shards."""
        with frame((x,y,z),(U(.7,1.76),U(-.49,.51),U(-1.16,1.16))):
            metal = r.choice((trim,'zinc',steel))
            for k in (-1,1):
                box((0,0,.68*k),(width,.084,.065),metal)
                box((k*width*.5,0,0),(.056,.085,1.4),metal)
            box((0,0,0),(.046,.062,1.38),metal,(0,U(-.17,.17),0))
            for k in (-1,1):
                poly([(0,0,-.68),(k*width*.49,0,-.68),(k*width*.49,0,U(-.55,.58)),
                      (k*width*.25,0,U(-.62,-.37))],[(0,1,2,3)],r.choice(glazing))

    # Each bay settles onto the same crushed column grid. Differential
    # settlement is cumulative; neighboring plates share a hinge profile.
    # Confinement is applied to the assembled mesh in contact_variant, so
    # changes to the neighbour do not reroll the intact side of this pile.
    fans = _free_sources(b)
    lead = max((s for s in fans if s['face']==0),key=lambda s:s['reach'])['x']
    hand = 1 if lead>=0 else -1
    pitch = U(.62,.86)
    sag = U(.28,.51)
    ridge = U(-half*.54,half*.54)
    def height(x,y):
        wedge = .24*(y+7)/24 - .14*x*hand/half
        return pitch+min(1,10/n)*(wedge+sag*min(1,abs(x-ridge)*.16)-.19*exp(-((y-7)/6)**2))
    # Conserved central pile and gaps at exposed plate edges.
    with group('Crushed core'):
        box((0,5,-.041),(w,24,.13),aggregate)
        for x in range(-int(half)+2,int(half),4):
            for y in range(-5,17,4):
                h = n*height(x,y)*.84
                box((x,y,h/2),(3.56,3.65,h),r.choice(shades[:4]),(0,0,U(-.07,.07)))
    cols = max(3,round(w/6))
    rows = 4
    for level in range(1,n+1):
        t = level/n
        slide = U(-.49,.49)+hand*.64*t
        fall = U(-.39,.33)-1.76*t
        twist = U(-.041,.041)+hand*t*.033
        def point(x,y,noise=0.):
            return (x+slide-(y-5)*twist,y+fall+x*twist,level*height(x,y)+noise+.18)
        grid = [[point((i/cols-.5)*w+U(-.33,.33),-7+24*j/rows+U(-.42,.42),U(-.22,.23))
                 for i in range(cols+1)] for j in range(rows+1)]
        with group('Fractured decks'):
            for i in range(cols):
                for j in range(rows):
                    ends = [grid[j][i],grid[j][i+1],grid[j+1][i+1],grid[j+1][i]]
                    cx,cy,cz = [sum(t)/4 for t in zip(*ends)]
                    # Split along independent diagonal tears near column heads.
                    ring = []
                    for k,p in enumerate(ends):
                        q = ends[(k+1)%4]
                        for a in (0,.08,.19,.42,.61,.82,.91):
                            v = [s+(e-s)*a for s,e in zip(p,q)]
                            chip = U(.01,.11) if a else .05
                            if not j and not k and r.random()<.31:chip += U(.1,.49)
                            ring.append((v[0]+(cx-v[0])*chip,v[1]+(cy-v[1])*chip,v[2]+U(-.055,.055)))
                    size = len(ring)
                    verts = [(x,y,z-U(.21,.32)) for x,y,z in ring]+ring+[(cx,cy,cz-.26),(cx,cy,cz)]
                    top = [(size+a,size+(a+1)%size,2*size+1) for a in range(size)]
                    bottom = [((a+1)%size,a,2*size) for a in range(size)]
                    geo.surface_mesh(verts,[(top,'asphalt roof' if level==n else shades[1]),
                                            (bottom,shades[3]),(geo.strip(size),lintel)])
                    if level==n:
                        def plane(dx,dy):
                            return cz+(ends[1][2]-ends[0][2])*dx*cols/w+(ends[3][2]-ends[0][2])*dy/6
                        alpha=atan((ends[3][2]-ends[0][2])/6)
                        beta=-atan((ends[1][2]-ends[0][2])*cols/w)
                        # Short coping runs retain the outline of the old roof.
                        if j in (0,rows-1) and details.random()<.65:
                            dy=(1 if j else -1)*2.67
                            with frame((cx,cy+dy,plane(0,dy)),(alpha+details.uniform(-.68,.69),beta,twist)):
                                length=details.uniform(2.3,4.85)
                                box((0,0,.25),(length,.29,.59),skin)
                                box((0,0,.56),(length,.32,.085),trim)
                        if i in (1,cols-2) and j==2:
                            with frame((cx,cy,cz-.07),(alpha+.15,beta-.26,twist-.1)):
                                box((0,0,.69),(2.6,1.54,1.38),'zinc')
                                box((0,0,1.41),(2.68,1.62,.08),trim)
                                box((-.4,-.78,.7),(1.45,.05,.87),steel)
                                for k in range(11):
                                    box((-.4,-.834,.34+k*.073),(1.45,.069,.023),'steel')
                                for k in (-.62,.62):
                                    rod((k,0,1.43),(k,0,1.55),.46,steel,12)
                                    rod((k,0,1.55),(k,0,1.56),.16,'zinc',9)
                                box((1.83,0,.39),(1.12,.75,.79),'steel',(0,-.19,.17))
                        for _ in range(11):
                            x,y = U(-1.76,1.76),U(-1.86,1.86)
                            z = plane(x,y)
                            shard(cx+x,cy+y,z,U(.18,.92))
                    if j and j!=rows-1 and i not in (0,cols-1):continue
                    for k in range(7):
                        x,y,z = r.choice(ring)
                        shard(x,y,z-.44,U(.4,1.25))
                    x,y,z = ends[0]
                    for k in range(4):
                        bent((x+.1*k,y,z-.08),U(-.5,.47),U(-.49,.21),U(.3,1.36))
        with group('Facade remnants'):
            for face in (0,1,-1,2):
                count = b['rule']['bays'] if face in (0,2) else 6
                span = (w if face in (0,2) else 24)/count
                for j in range(count):
                    d = span*(j+.5-count/2)
                    x,y = ((d,-7) if not face else (d,17) if face==2 else (face*half,5+d))
                    X,Y,Z = point(x,y)
                    with frame((X,Y,Z),(0,0,(pi if face==2 else face*pi/2)+twist)):
                        a = U(-.45,.45)
                        # Buckled columns, concrete edge beams and peeling finish.
                        if r.random()<.83:
                            box((-.19,.05,-.4),(span*U(.43,.97),.43,.42),r.choice((skin,lintel,aggregate)),
                                (U(-.6,.57),a*.55,U(-.14,.13)))
                        if r.random()<.55:
                            box((span*.38,.1,-.24),(.39,.44,U(1.4,2.95)),r.choice((skin,aggregate)),
                                (U(-.88,.88),U(-1.33,1.33),a))
                        if r.random()<.35:
                            with frame((0,-.18,-.27),(U(-1.2,1.24),a,U(-.39,.39))):
                                L=span*U(.36,.95)
                                box((0,0,0),(L,.257,U(.45,1.16)),skin)
                                box((0,-.03,.36),(L,.32,.077),trim)
                        if r.random()<.33:sash(.2,-.23,-.4,U(1.08,2.28))
                        if face==0 and style in fronts.BALCONY and r.random()<.58:
                            with frame((0,-.61,-.35),(U(-.46,1.12),a,U(-.26,.26))):
                                box((0,0,0),(span*.87,1.29,.2),lintel)
                                with frame((0,-.59,0),(details.uniform(-1.3,.76),0,0)):
                                    weight=details.uniform(-.38,.15)
                                    def rail(k):
                                        return ((k/14-.5)*span*.83,0,.96+weight*sin(k*pi/14))
                                    for k in range(15):
                                        pt=rail(k)
                                        if k:rod(rail(k-1),pt,.033,steel,5)
                                        if details.random()<.86:
                                            rod((pt[0],0,0),pt,.019,steel,5)
                        for k in range(r.randrange(2,6)):
                            bent((U(-1,1),0,-.2),U(-.61,.52),U(-1.47,-.43),U(-.59,.53))
    # Coherent debris aprons slope from the broken stack down onto the street.
    with group('Collapse runout'):
        for src in fans:
            reach = src['reach']
            width = src['width']
            road = 4 if not src['face'] else 19-half
            rise = min(reach*.49,n*U(.39,.81),4.9)
            with frame((src['x'],src['y'],0),(0,0,src['angle']+pi/2)):
                def surface(x,d):
                    grade = -.15 if d>road else 0
                    edge = min(1,max(0,1.54-abs(x)*2.2/width))
                    return grade+rise*edge*max(0,1-d/(reach*.9))**1.67
                nx,ny=10,12
                pts,fs=[],[]
                for j in range(ny+1):
                    d = reach*(1-j/ny)-.5*j/ny
                    for i in range(nx+1):
                        x = (i/nx-.5)*width*1.44
                        z = surface(x,d)-U(.01,.23)
                        pts.append((x,-d,z))
                        a = len(pts)-1
                        if i and j:fs.extend([(a-nx-2,a-nx-1,a),(a-nx-2,a,a-1)])
                poly(pts,fs,aggregate)
                for k in range(round(width*reach*10)):
                    d = reach if k==0 else reach*r.random()**1.19
                    x = U(-1,1)*(width*.5+.15*d)
                    z = surface(x,d)
                    size = (.1 if not k else U(.035,.21)+r.random()**5*.95)*(1-.63*d/reach)
                    shard(x,-d,z+.13*size,size,flat=z<=0)
                # Fine scree is concentrated at the low edge, where the toe fans out.
                for k in range(round(width*reach*7)):
                    d=details.uniform(.32,1)*reach
                    x=details.uniform(-1,1)*(width*.5+.15*d)
                    z=surface(x,d)
                    a=details.uniform(.012,.087)
                    box((x,-d,z+.27*a),(a*1.84,a,.79*a),details.choice(mass),
                        (details.uniform(-.4,.65),details.uniform(-.44,.78),details.uniform(-pi,pi)))
                for k in range(ceil(reach*.8)):
                    d=U(.3,.68)*reach
                    x=U(-width*.43,width*.43)
                    z=surface(x,d)
                    size=U(.49,1.94)
                    shard(x,-d,z+.04,size,r.choice((skin,shades[1],lintel,paint)),slab=True)
                    if r.random()<.52:sash(x,-d,z+.15,size*1.14)
                    else:
                        for j in range(4):
                            bent((x+.12*j,-d,z),U(-.45,.63),U(-.74,.71),U(.46,1.14))

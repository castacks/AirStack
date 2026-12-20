"""Original rooftop and alley equipment. All dimensions in metres."""
from math import pi, tau, sin, cos
from random import Random
from geo import box, rod, frame, group, material

IRON = 'Roof • blackened steel'
ZINC = 'Roof • galvanized sheet'
COIL = '#293238'
CLAY = '#9e5c44'
SAFETY = '#e59830'
LIME = '#beb5a4'
METAL = 'Roof • satin lead'
WALL = ('#974f3c', '#626f77', '#c1b5a0', '#a57a5a', '#c1b9a2', '#67594c', '#a2b3ba', '#a4503c')
SEVERE = (0, 3, 6)


def finishes():
    material(IRON,'#30383a',rough=.52,metal=.41,noise=.38,scale=5)
    material(ZINC,'#96a2a3',rough=.44,metal=.57,noise=.43,scale=8)
    material(METAL,'#596366',rough=.51,metal=.32,noise=.49,scale=5)


def line(points, radius, finish=IRON, sides=7):
    for a,b in zip(points,points[1:]):
        rod(a,b,radius,finish,n=sides)


def vent_panel(at, width, height, count=8):
    """Louvered face, normal points toward -Y."""
    with frame(at):
        box((0,0,0),(width,.04,height),COIL)
        for k in range(count):
            box((0,-.024,height*((k+.5)/count-.5)),(width-.06,.042,.025),ZINC,rot=(.25,0,0))


def parapet(i, damaged, rng, halfwidth, mode, parcel):
    height = (.73,.45,.95,.82,.55,.62,.48,.7)[i]
    # Out-of-plane corner losses and stepped end breaks. Keep caps on sound wall.
    w = halfwidth - .135
    edges = ((0,-6.865,2*halfwidth),(w,5,23.46),(0,16.865,2*halfwidth),(-w,5,23.46))
    for side,(x,y,length) in enumerate(edges):
        n = round(length)
        pitch = length/n
        if damaged and mode:
            # Recess starts at the shared failure corner. Distinguish infill
            # loss near grade from entire upper gable and cornice failures.
            losses = {'spall':(1,0), 'rack':(2,0), 'strip':(3,1),
                      'drift':(5,2), 'shear':(6,4), 'peel':(8,6), 'gable':(9,5)}
            front,left = losses.get(mode,(2,1))
            loss = (front,0,0,left)[side]
        elif damaged and i in SEVERE:
            loss = (8,0,0,6)[side]
        elif damaged:
            loss = (2+i%4,0,0,1+i%3)[side]
        else:
            loss = 0
        with frame((x,y,0),rot=(0,0,side*pi/2)):
            for k in range(n):
                idx = n-1-k if side==3 else k
                if parcel==10 and damaged:
                    loss=(10,0,0,3)[side]
                if parcel in (3,8,12,13,15) and damaged:
                    if side==0 and k>=n-5:continue
                    if side==1 and k<3:continue
                    loss=0
                xx = (k-(n-1)/2)*pitch
                width = pitch
                if idx < loss:
                    continue
                if loss and idx==loss:
                    sign = -1 if side==3 else 1
                    for a in range(4):
                        h = height*(a+1)/5
                        box((xx+sign*(a-1.5)*pitch/4,0,h/2),(pitch/4,.26,h),WALL[i])
                    for a in range(15):
                        box((xx+sign*rng.uniform(-1.45,.6),rng.uniform(.2,1.18),.056),
                            (rng.uniform(.07,.26),.11,.106),rng.choice((WALL[i],LIME,METAL)),rot=(0,.07,rng.random()*pi))
                    box((xx-.34*sign,.63,.049),(.78,.31,.09),LIME,rot=(.02,0,sign*.37))
                    continue
                box((xx,0,height/2),(width,.26,height),WALL[i])
                box((xx,0,height+.045),(width-.006,.335,.09),LIME if i in (0,2,3,4,7) else ZINC)
                box((xx,.134,.094),(width,.026,.188),METAL)
                if i in (2,3):
                    box((xx,-.16,.1),(width,.13,.15),LIME)


def stair_house(i):
    # Slab opening below this enclosure is supplied by building generator.
    h = 2.85 if i in (1,3,6) else 2.6
    with frame((7.5,3.7,0)):
        skin = WALL[i]
        for s in (-1,1):
            box((1.8*s,0,h*.5),(.20,5.4,h),skin)
            box((1.175*s,-2.6,h*.5),(1.05,.2,h),skin)
            box((.635*s,-2.716,1.12),(.06,.065,2.24),IRON)
        box((0,2.6,h*.5),(3.4,.20,h),skin)
        box((0,-2.6,h/2+1.12),(1.3,.20,h-2.24),skin)
        box((0,-2.716,2.24),(1.33,.065,.07),IRON)
        box((0,0,h+.08),(4.02,5.62,.16),ZINC)
        box((0,0,h+.18),(3.9,5.5,.055),METAL)
        with frame((-.61,-2.72,0),rot=(0,0,-1.66)):
            box((.61,0,1.11),(1.22,.065,2.21),METAL)
            box((1.085,-.08,1),(.18,.095,.045),'steel')
            box((.61,.066,1.06),(.99,.08,.09),'steel')
            vent_panel((.61,-.035,.4),.82,.43,5)
        box((0,-2.8,h-.17),(.39,.23,.16),IRON)
        box((0,-2.89,h-.19),(.31,.11,.095),'warm')
        with frame((-1.91,1.5,1.89),rot=(0,0,-pi/2)):
            vent_panel((0,0,0),1.36,.7)
        if i in (1,5,6):
            for k in range(11):
                box((-1.92,-2.48+k*.495,h/2),(.06,.085,h),ZINC)
        if i in (0,3,7):
            # Clay flues and flashing
            for k in range(2):
                x,y = .86,k*.65+1.15
                box((x,y,h+.30),(.62,.62,.2),IRON)
                box((x,y,h+.88),(.53,.53,.99),CLAY)
                box((x,y,h+1.39),(.67,.67,.12),LIME)
                rod((x,y,h+1.4),(x,y,h+1.69),.199,CLAY,12)
                rod((x,y,h+1.69),(x,y,h+1.704),.154,COIL,12)


def timber_tank(scale, damaged):
    """Stave tank, steel hoops, conical roof, braced trestle and service ladder."""
    s = scale
    with frame((0,0,0),rot=(0,0,.17)):
        for k in range(4):
            with frame((0,0,0),rot=(0,0,k*pi/2)):
                x,y = -1.1*s,-1.1*s
                box((x,y,.14),(.65,.65,.28),'concrete')
                box((x,y,1.18),(.18,.18,1.86),IRON)
                box((0,y,2.11),(2.2*s+.2,.23,.23),IRON)
                for sign in (-1,1):
                    rod((x*sign,y,.31),(-x*sign,y,2),.046,METAL,n=6)
        rod((0,0,2.13),(0,0,2.26),1.84*s,IRON,n=32)
        start = 2.26
        top = start+3.63*s
        staves = ('#995f3b','#ab7750','#bd8a5e','#83553a','#b07c57')
        rod((0,0,start),(0,0,top),1.61*s,'walnut',n=36)
        for k in range(36):
            with frame((0,0,0),rot=(0,0,k*tau/36)):
                box((0,-1.64*s,(start+top)/2),(.285*s,.106*s,top-start),staves[(k*k+3*k+(k//3))%5])
        for f in (.045,.133,.24,.4,.62,.81,.964):
            z = start+f*(top-start)
            rod((0,0,z),(0,0,z+.057),1.711*s,IRON,n=36)
        rod((0,0,top),(0,0,top+.09),1.935*s,METAL,n=32)
        rod((0,0,top+.09),(0,0,top+1.06*s),1.922*s,ZINC,n=32,r2=.12)
        for k in range(12):
            a = k*tau/12
            rod((cos(a)*1.925*s,sin(a)*1.925*s,top+.09),(0,0,top+1.13*s),.015,METAL,n=5)
        rod((0,0,top+.98*s),(0,0,top+1.28*s),.14,IRON)
        rod((0,0,top+1.28*s),(0,0,top+1.33*s),.22,ZINC)
        for x in (-.245,.245):
            box((x,-1.99*s,(top+.52)/2),(.043,.045,top+.52),IRON)
            for z in (2.17,top-.17):
                box((x,-1.795*s,z),(.044,.41*s,.045),IRON)
        for k in range(1,int(top/.286)+1):
            rod((-.245,-1.99*s,k*.286),(.245,-1.99*s,k*.286),.02,METAL,n=6)
        rod((0,0,.05),(0,0,2.17),.152,IRON)
        rod((0,0,0),(0,0,.19),.24,ZINC)
        if damaged:
            line([(1.631*s,0,top-.23),(1.889*s,0,top-.23),(2.34*s,-.24,1.24)],.083,IRON)
            line([(2.38*s,-.6,0),(2.33*s,-.1,.89)],.083,IRON)
        else:
            line([(1.631*s,0,top-.23),(1.889*s,0,top-.23),(1.889*s,0,.12)],.083,IRON)


def fan(radius):
    """Visible fan behind a radial protective grille. Local normal +Z."""
    r=radius
    rod((0,0,0),(0,0,.043),r,ZINC,n=20)
    rod((0,0,.043),(0,0,.048),r*.93,COIL,n=20)
    for j in range(6):
        with frame((0,0,.05),rot=(0,0,j*tau/6)):
            box((.49*r,.06*r,.007),(.75*r,.245*r,.014),METAL,rot=(0,0,.21))
            box((.51*r,0,.036),(.94*r,.012,.012),IRON)
    rod((0,0,.05),(0,0,.092),.16*r,ZINC,n=10)
    for j in range(7):
        t = (j-3)*.239
        box((0,t*r,.08),(1.82*r*(1-t*t)**.5,.011,.014),IRON)


def rooftop_unit(x,y,angle,damaged=False,finish='#babbb2'):
    """Twin fan package above fixed curb. Slide or rotate off isolators."""
    with frame((x,y,0),rot=(0,0,angle)):
        box((0,0,.099),(3.05,1.49,.198),METAL)
        for k in (-1,1):
            box((k*1.28,0,.242),(.15,1.77,.089),IRON)
        with frame((.52 if damaged else 0,-.45 if damaged else 0,.28),rot=(0,0,.31 if damaged else 0)):
            box((0,0,.65),(3.19,1.61,1.3),finish)
            box((0,0,1.34),(3.28,1.7,.08),ZINC)
            for sign in (-1,1):
                with frame((.762*sign,0,1.38)):
                    fan(.635)
                with frame((0,.815*sign,.65),rot=(0,0,pi if sign==1 else 0)):
                    vent_panel((-.29,0,0),2.31,1.01,11)
                    box((1.204,-.015,0),(.55,.037,1.06),ZINC)
                    box((1.21,-.044,.26),(.24,.04,.14),SAFETY)
                    box((1.39,-.048,-.1),(.043,.057,.19),IRON)
            with frame((-1.596,0,.65),rot=(0,0,-pi/2)):
                vent_panel((0,0,0),1.27,1.01,9)
        box((2.11,0,.12),(1.2,.96,.24),METAL)
        box((2.25,0,.57),(.73,.78,.9),ZINC)
        box((2.01,0,1.03),(.72 if damaged else 1.21,.82,.49),ZINC)
        for z in (.36,.63):
            box((2.25,0,z),(.763,.812,.04),METAL)


def solar(rows, cols):
    for j in range(rows):
        for k in range(cols):
            x,y = k*1.19,j*2.37
            for side in (-1,1):
                h = .48+.276*side
                box((x,y+side*.72,h/2),(.118,.11,h),ZINC)
            with frame((x,y,.516),rot=(.36,0,0)):
                box((0,0,0),(1.15,1.974,.08),ZINC)
                box((0,0,.045),(1.097,1.915,.019),'#1e3549')
                for u in (-.272,0,.272):
                    box((u,0,.056),(.009,1.90,.004),ZINC)
                for v in range(-3,4):
                    box((0,v*.237,.056),(1.084,.008,.004),ZINC)


def mast(length, damaged):
    box((0,0,.14),(.76,.76,.28),METAL)
    with frame((0,0,.27),rot=(0,.73 if damaged else 0,0)):
        rod((0,0,0),(0,0,length),.064,ZINC,r2=.033)
        for sign in (-1,1):
            a = length*.79
            box((sign*.23,0,a),(.5,.036,.042),IRON)
            box((sign*.44,0,a),(.143,.106,1.14),'white')
        rod((0,0,length),(0,0,length+.165),.055,'#ce3d27')
    if not damaged:
        for k in range(3):
            a=k*tau/3
            x,y=1.28*cos(a),1.28*sin(a)
            box((x,y,.065),(.21,.21,.13),METAL)
            rod((x,y,.11),(0,0,length*.57),.011,IRON,5)


def exhaust(x,y,size,damaged):
    s=size
    box((x,y,.19),(s,s,.38),METAL)
    with frame((x,y,.33),rot=(0,-.92 if damaged else 0,0)):
        rod((0,0,0),(0,0,.53*s),.34*s,ZINC,16)
        rod((0,0,.46*s),(0,0,.71*s),.38*s,IRON,16)
        rod((0,0,.67*s),(0,0,.80*s),.61*s,ZINC,16)
        rod((0,0,.80*s),(0,0,1.13*s),.61*s,ZINC,16,r2=.31*s)
        rod((0,0,1.13*s),(0,0,1.24*s),.32*s,METAL,16)


def garden(damaged, rng):
    # Nursery propagation terrace. Raised beds and an open slatted pergola.
    for j in range(30):
        box((-4.8,-1.1+j*.23,.078),(7.44,.222,.156),'walnut')
    for x in (-8,-1.6):
        for y in (-.9,5.1):
            box((x,y,1.55),(.176,.176,2.79),'oak')
            box((x,y,.285),(.204,.204,.25),IRON)
        box((x,2.1,2.96),(.17,6.57,.24),'oak')
    for j in range(14):
        if damaged and j<4:
            box((-4.81,-1.3-j*.27,.26),(7.14,.182,.18),'oak',rot=(0,.014,-.22))
        else:
            box((-4.84,-1.1+j*.5,3.17),(7.14,.137,.18),'oak')
    for x in (-7.28,-4.8,-2.32):
        box((x,2.1,.5),(1.11,4.82,.69),'#82503c')
        box((x,2.1,.851),(.98,4.69,.048),'#49382c')
        for sign in (-1,1):
            for z in (.26,.54,.84):
                box((x+sign*.546,2.1,z),(.087,4.94,.083),'oak')
        for k in range(10):
            y = .03+k*.46
            h = rng.uniform(.27,.85)
            rod((x,y,.86),(x,y,.86+h),.015,'#596442',5)
            for a in range(8):
                r = a*2.4
                z = .9+h*(.24+.095*a)
                rod((x,y,z),(x+.22*cos(r),y+.22*sin(r),z+.15),
                    rng.uniform(.093,.184),rng.choice(('#617e4c','#5b6935','#455a3b')),5,r2=.021)


def roof(i, levels, damaged, halfwidth=10, mode=None, parcel=None, tear=None):
    finishes()
    rng=Random(2184+i)
    with group('Parapets and roof access'):
        parapet(i,damaged,rng,halfwidth,mode,parcel)
        with frame((0,10,0)):
            stair_house(i)
        for x in (5.79,6.72,7.65):
            box((x,12.47,.544),(.05,.05,1.088),IRON)
        for z in (.11,.52,1.06):
            box((6.72,12.47,z),(1.94,.06,.06),IRON)
        # Single-ply membrane laps, drain baskets and a service path.
        seam = '#6b7272'
        for k in range(1,round(2*halfwidth)):
            x=k-halfwidth
            end=10.96 if 5.6<x<9.4 else 16.74
            start=max(-6.74,tear.front(x)+.08) if tear else -6.74
            box((x,(end+start)/2,.003),(.019,end-start,.006),seam)
        for x in (-9.48,9.48):
            rod((x,16.45,0),(x,16.45,.15),.154,IRON,n=12,r2=.112)
            for j in range(3):
                rod((x,16.45,.046*j),(x,16.45,.046*j+.014),.159-.014*j,ZINC,n=12)
        for j in range(4):
            box((7.5,10.56-.804*j,.018),(.88,.78,.036),METAL)
        for j in range(1,20):
            box((7.5-.804*j,8.148,.018),(.78,.88,.036),METAL)
        if halfwidth>10.5:
            for x in (-9.48,9.48):
                box((x,16.53,.015),(.37,.4,.03),IRON)
        with group('Utility racks and air intake'):
            rear_plant(i,halfwidth,damaged)
    if parcel in (2,4,7,8,13,15):return
    with group('Rooftop mechanical'):
        if i in (0,3,7):
            x,y,s={0:(-5.9,2.85,1),3:(3.24,-3.74,1.13),7:(-6.91,3.11,.82)}[i]
            with frame((x,y,0)):
                timber_tank(s,damaged)
        if i in (1,5,6):
            with frame((-7.4,4.34,0)):
                mast({1:5.3,5:3.5,6:4.4}[i],damaged)
        if i in (1,2,5):
            with frame((-halfwidth+1.53,-4.78,0)):
                solar(2,{1:11,2:7,5:6}[i]+round(halfwidth-10))
        if i==4:
            garden(damaged,rng)
        # Distinct riser patterns and plant footprints by use.
        units = (
            [(2.53,2.83,1)],
            [(-3.5,2.58,1),(-.1,2.58,1),(3.42,2.58,1)],
            [(3.05,-3.36,1),(-1.13,3.61,0)],
            [(-6.73,3.69,0),(-.48,3.69,0)],
            [(3.17,-3.4,1)],
            [(1.21,3.38,2),(4.22,-3.03,1)],
            [(-4.9,1.92,0),(-4.9,4.67,0),(2.38,-3.03,1),(5.2,-3.03,1)],
            [(-1.41,3.71,0)],
        )[i]
        for k,(x,y,a) in enumerate(units):
            rooftop_unit(x,y,a*pi/2,damaged and k==0,'#d1cbb8' if i%2 else '#a7adb1')
        if i in (0,1,3,4,5,6,7):
            for k in range(3 if i in (0,7) else 2):
                exhaust(8.1,-2.44-k*1.56,1.07-.16*k,damaged and k==0)
        if i in (2,7):
            # A row of broad, raised ventilation housings.
            for j in range(2):
                x,y = ((-7.35+j*2.16,2.5) if i==2 else (-4.81+j*2.16,-2.6))
                box((x,y,.63),(1.5,4.3,1.25),WALL[i])
                box((x,y,1.3),(1.67,4.47,.115),LIME)
                vent_panel((x,y-2.15,.74),1.24,.72)
                for s in (-1,1):
                    with frame((x+s*.75,y,.74),rot=(0,0,s*pi/2)):
                        vent_panel((0,0,0),3.95,.72)
        if i in (3,4,6,7):
            for y in (4.21,4.75,5.29):
                rod((3.78,y,0),(3.78,y,1.12),.114,ZINC)
                rod((3.78,y,1.12),(3.78,y,1.26),.175,IRON)
                rod((3.78,y,1.26),(3.78,y,1.41),.21,ZINC,r2=.045)


def split_ac(x,z,broken):
    """Outdoor compressor suspended on two triangular brackets."""
    with frame((x,7,z)):
        for sign in (-1,1):
            p=sign*.371
            box((p,.241,.036),(.062,.52,.065),IRON)
            line([(p,.046,.13),(p,.046,-.41),(p,.452,.024)],.03,IRON)
        with frame((0,.27,.068),rot=(-.93 if broken else 0,.31 if broken else 0,0)):
            box((0,0,.347),(1.092,.39,.694),'#d0cdc1')
            with frame((-.144,.195,.347),rot=(-pi/2,0,0)):
                fan(.302)
            box((.345,.203,.347),(.32,.019,.62),ZINC)
            for k in range(6):
                box((.345,.223,.125+.042*k),(.245,.025,.021),IRON)
            box((.345,.223,.548),(.212,.025,.063),'#4c6b7f')
        for k in range(2):
            dz=.1+k*.133
            line([(.492,.23,dz),(.686,.23,dz),(.77+k*.07,.077,dz),(.77+k*.07,.077,-.37)],.022,'brass')
            rod((.77+k*.07,.077,-.37),(.77+k*.07,-.01,-.37),.023,IRON)


def escape(levels,damaged):
    """Steel fire escape. Continuous inner gallery, stairs in outer bay."""
    with frame((-6.0,7,0)):
        for level in range(1,levels):
            z=level*3.6
            # A pulled anchor rotates the landing away from both stair runs.
            failed = damaged and level==1
            with frame((0,0,z),rot=(-.405 if failed else 0,.055 if failed else 0,0)):
                for x in (-2.82,0,2.82):
                    box((x,.874,-.125),(.09,1.79,.156),IRON)
                    box((x,.054,-.519),(.118,.114,1.04),IRON)
                    rod((x,.05,-.99),(x,1.65,-.149),.053,IRON,6)
                for y in (.1,.86,1.735):
                    box((0,y,-.086),(5.92,.083,.14),IRON)
                for j in range(42):
                    x = -2.87+j*.14
                    deep = abs(x)>1.78 or level==1
                    box((x,.911 if deep else .486,-.024),(.083,1.68 if deep else .84,.046),METAL)
                    box((x,1.735,.549),(.028,.028,1.135),IRON)
                for h in (.18,1.096):
                    box((0,1.735,h),(5.92,.058,.06),IRON)
                for s in (-1,1):
                    for k in range(13):
                        box((s*2.928,.06+k*.139,.544),(.03,.03,1.124),IRON)
                    box((s*2.928,.895,1.096),(.052,1.74,.06),IRON)
            if level<levels-1:
                with frame((0,0,z)):
                    for y in (.916,1.63):
                        for h in (-.087,.91):
                            rod((-1.8,y,h),(1.8,y,3.6+h),.045,IRON,6)
                        for k in range(6):
                            u=k*.72
                            rod((-1.8+u,y,u-.087),(-1.8+u,y,u+.91),.024,IRON,6)
                    for k in range(18):
                        box((-1.7+k*.2,1.275,.1+k*.2),(.24,.747,.05),METAL)
        # Counterweighted extension and roof ladder.
        for x,y,a,b in ((2.996,1.08,1.47,4.58),(-2.996,1.08,(levels-1)*3.6,levels*3.6+1.45)):
            for side in (-1,1):
                box((x,y+side*.278,(a+b)/2),(.069,.052,b-a),IRON)
            for j in range(1,int((b-a)/.3)+1):
                box((x,y,a+.296*j),(.042,.554,.036),METAL)
            if x<0:
                line([(x,y,b-.2),(x,.16,b-.2),(x,.16,b-1.09)],.037,IRON)
            for s in (-1,1):
                z_anchor = a+.31 if x<0 else b-.13
                rod((x,y+s*.278,z_anchor),(x*.96,y+s*.278,z_anchor),.042,IRON)
            if x>0 and damaged:
                rod((x,y,3.52),(2.925,1.52,2.87),.047,IRON,6)


def rear(i,levels,damaged):
    finishes()
    h = 3.6*levels
    with group('Rear services'):
        for side in (-1,1):
            x=side*9.53
            rod((x,7.136,.26),(x,7.136,h-.08),.087,METAL)
            line([(x,6.9,h-.064),(x,7.136,h-.064),(x,7.136,h-.35)],.107,ZINC)
            line([(x,7.136,.39),(x,7.136,.264),(x,7.41,.151)],.09,METAL)
            for k in range(levels):
                z=.59+3.6*k
                box((x,7.055,z),(.294,.11,.06),IRON)
                rod((x,7.136,z-.059),(x,7.136,z+.059),.1,ZINC)
        for x in (5.48,5.57):
            rod((x,7.072,.05),(x,7.072,h-.095),.031,'steel',7)
            for k in range(levels):
                box((x,7.067,3.6*k+.4),(.108,.134,.061),METAL)
        for k in range(1,levels):
            if i in (0,3,4,7) or k%2:
                split_ac(6.10,k*3.6+1.15,damaged and k==1)
            if i in (0,7) and k%2==0:
                split_ac(2,k*3.6+1.41,False)
        # Distribution panel, meter bank and utility stubs.
        box((1.933,7.159,1.26),(.776,.322,1.144),METAL)
        pulled=damaged and i in (0,3,7)
        if pulled:
            box((1.933,7.327,1.26),(.674,.029,1.02),IRON)
            for j in range(5):
                box((1.89,7.356,1.57-j*.112),(.373,.042,.079),ZINC)
            for j in range(3):
                x=1.74+.11*j
                line([(x,7.351,1.034),(x+.18,7.83,.44+j*.102),(x+.32,7.53,.3+.08*j)],
                     .016,(IRON,'#aa5933',METAL)[j])
            rng=Random(982+i)
            for j in range(46):
                width=rng.uniform(.045,.239)
                box((rng.uniform(-3.42,2.58),rng.uniform(7.35,9.19),width*.24),
                    (width,.71*width,.43*width),rng.choice((WALL[i],LIME,'concrete')),
                    rot=(.13,.11,rng.random()*pi))
            for x in (-2.12,-1.7):
                line([(x,7.426,1.24),(x-.07,7.666,.72),(x+.103,7.751,.45)],.023,IRON)
        if not pulled:
            box((1.933,7.334,1.26),(.709,.04,1.057),ZINC)
            box((1.93,7.359,1.58),(.275,.017,.124),SAFETY)
            box((2.2,7.371,1.205),(.044,.051,.195),IRON)
        else:
            with frame((1.58,7.334,1.26),rot=(0,.24,1.29)):
                box((.353,0,0),(.709,.04,1.057),ZINC)
                box((.35,.025,.32),(.275,.017,.124),SAFETY)
                box((.62,.037,-.055),(.044,.051,.195),IRON)
        for x in (1.7,1.96,2.2):
            rod((x,7.175,0),(x,7.175,.709),.044,IRON)
        line([(2.16,7.122,1.8),(2.16,7.122,3.117),(5.56,7.122,3.117)],.038,IRON)
        for k in range(3):
            x = -2.54+k*.42
            line([(x,7.166,0),(x,7.166,1.811),(x,6.92,1.811)],.039,ZINC)
            box((x,7.15,1.24),(.32,.316,.387),METAL)
            rod((x,7.31,1.24),(x,7.403,1.24),.136,IRON,n=16)
            rod((x,7.402,1.24),(x,7.426,1.24),.105,'white',n=16)
            box((x,7.431,1.27),(.111,.02,.043),COIL)
        box((0,7.159,2.91),(.67,.318,.166),IRON)
        box((0,7.269,2.875),(.557,.197,.1),'warm')
    if i in (0,3,4,5,7):
        with group('Fire escape'):
            escape(levels,damaged and i in (0,3,7))


def rear_plant(i,halfwidth,damaged):
    """Flexible utility racks, kitchen extraction and screened chiller yards."""
    x0 = -halfwidth+2.23
    # Keep the ladder head clear at the parapet.
    for j in range(6):
        y=9.75+j*1.17
        box((3.95,y,.135),(1.22,.17,.27),'concrete')
        box((3.95,y,.282),(1.23,.213,.048),IRON)
    for j in range(3):
        x = 3.59+j*.36
        z = .426-.017*j
        r = .129-.016*j
        line([(x,9.63,.006),(x,9.63,z),(x,15.91,z),(x,15.91,.006)],r,ZINC if j<2 else METAL,10)
        for y in (10.29,13.52,15.51):
            rod((x,y,z),(x,y+.068,z),r+.014,IRON,10)
    if i in (1,3,6):
        # Screened mechanical yard with one hinged louver pulled from its post.
        for j in range(3):
            x=x0+j*3.14
            rooftop_unit(x,11.93,pi/2, damaged and j==1, '#98a7a6')
        for j in range(5):
            x=x0-1.481+j*2.32
            box((x,15.5,1.11),(.119,.119,2.22),IRON)
            if j<4:
                with frame((x,15.5,.135),rot=(-.52 if j==2 and damaged else 0,0,0)):
                    for k in range(12):
                        box((1.16,0,.14+k*.158),(2.32,.09,.145),METAL,rot=(.44,0,0))
    elif i in (0,7):
        for j in range(2 if i==0 else 3):
            x=x0+j*2.38
            box((x,12.1,.14),(1.45,4.89,.28),METAL)
            box((x,12.1,.579),(1.247,4.65,.604),ZINC)
            for k in range(5):
                box((x,10.2+k*.97,.579),(1.31,.06,.67),METAL)
            box((x,13.98,1.623),(.872,.872,1.689),WALL[i])
            box((x,13.98,2.493),(1.02,1.02,.145),LIME)
            with frame((x,13.98,2.55),rot=(.77 if damaged and j==1 else 0,0,0)):
                rod((0,0,0),(0,0,1.03),.321,CLAY,12)
                rod((0,0,1.03),(0,0,1.13),.371,IRON,12)
                rod((0,0,1.131),(0,0,1.24),.401,ZINC,12,r2=.153)
            with frame((x,10.33,.881)):
                exhaust(0,0,1.09,damaged and j==0)
    elif i==4:
        with frame((x0,10.38,0)):
            solar(3,6)
    else:
        with frame((x0+1.6,12.63,0)):
            mast(3.82,damaged and i==2)
        rooftop_unit(.22,12.61,pi/2,damaged)
    if halfwidth>=12:
        for j in range(3+(i%2)):
            exhaust(halfwidth-1.5,1.02+j*1.75,.98,damaged and j==0)

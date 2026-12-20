"""Detached and two-family dwellings. Dimensions in metres, street faces -Y.

The parcel planner can import frontage and DRIVES without loading Blender.
draw() builds one local template after build.setup(), landscape.init(),
fronts.init() and finishes.building(). Ground plane is z=0.
"""
from math import atan, hypot, pi
from random import Random

DRIVES = dict(cottage=3.1, ranch=4.7, colonial=3.2, estate=5.4, duplex=5.4)
# maximum width, depth, number of floors
ENVELOPE = dict(cottage=(11,13,1), ranch=(16,14,1), colonial=(14,15,2),
                estate=(19,17,2), duplex=(17,14,2))
FLOOR = 2.99
SILL = .33


def plan(kind, seed):
    width, depth, levels = ENVELOPE[kind]
    rng = Random(f'{kind}/{seed}/footprint')
    side = rng.choice([-1, 1])
    wing = DRIVES[kind]+.64 if kind != 'cottage' else 0
    w = width-1.02-wing-rng.uniform(.0, .46)
    d = depth-rng.uniform(.7, 2.45)
    if seed>=1000:
        # Broader and narrower wings, with clearance for the rear stair.
        w-=rng.uniform(0,min(1.55,w-8.45))
        d=max(10.36,d-rng.uniform(0,1.2))
    center = -side*wing/2
    parking = center+side*(w+wing)/2 if wing else side*(w/2+.89)
    door = center+side*w*rng.choice((-.065,.03,.13))
    if seed>=1000:door=center+w*rng.choice((-.12,-.06,0,.06,.12))
    return w,d,levels,wing,center,door,parking,side


def frontage(kind, seed):
    return plan(kind, seed)[5:7]

# Paint, sash and storm door. Chosen as a set to keep the finish coherent.
PAINT = [('#bac2b9','#faf3e6','#315340'),('#63747c','#ebe7db','#762f2c'),
         ('#bba68c','#efe3c9','#3c4653'),('#e9e4d8','#fcf5ed','#27342f'),
         ('#938f7d','#e3d7bb','#6c3129'),('#b4c2ca','#f4edde','#263944'),
         ('#544b47','#dccfb6','#212727'),('#cebb98','#f8f1e0','#823c30')]
SHINGLE = [('#434344','#65646a'),('#62564c','#887267'),('#33414b','#5a666c'),
           ('#393332','#595352'),('#64635b','#838178')]


def palette(rng):
    import geo, finishes
    paint, trim, door = rng.choice(PAINT)
    lap = 'Lap boards '+paint
    geo.material(lap,paint,.66,noise=.31,scale=3)
    roof_index = rng.randrange(len(SHINGLE))
    roof = 'Composition shingles '+str(roof_index)
    finishes.courses(roof,*SHINGLE[roof_index],.37,.164,.0035,(1,1,1),.5,.91)
    return lap,trim,door,roof


def strip(left,right,base,top,wall):
    """Clapboard reveal with inside plaster and a structural core."""
    from geo import box,poly
    w,h = right-left,top-base
    if w < .001 or h < .001:
        return
    x,z = (left+right)/2,(base+top)/2
    box((x,.092,z),(w,.184,h),wall)
    poly([(u,.185,t) for u,t in ((right,base),(left,base),(left,top),(right,top))],
         [(0,1,2,3)],'plaster')
    if not wall.startswith('Lap'):
        return
    # Each board kicks out 16 mm at its drip edge.
    step=FLOOR/17
    for i in range(17):
        a,b=max(base,i*step),min(top,(i+1)*step)
        if b-a<.002:continue
        poly([(u,v,t) for u in (left,right) for v,t in
              ((0,a),(-.017,a),(-.001,b))],[(0,3,4,1),(1,4,5,2)],wall)


def _shards(rng):
    """One split sash, including the chance that the pane stays in place."""
    if rng.random()<.79:
        return rng.uniform(.047,.47),rng.uniform(.047,.47)


def window(width,z,h,trim,accent,rng,broken=False,shutters=False,*,fractures=None):
    from geo import box,poly
    def bar(x,y,t,w,d,a,m=trim):
        box((x,y,t),(w,d,a),m)
    count = max(1,round(width/1.05))
    pitch = width/count
    for i in range(count+1):
        bar(-width/2+i*pitch,.025,z+h/2,.072,.16,h+.12)
    for t in (z,z+h*.49,z+h):
        bar(0,.018,t,width+.055,.124,.058)
    if fractures is None:
        bar(0,-.027,z-.051,width+.228,.23,.074)
    else:
        # Split the sill at an off-centre fixing. Only the loose end
        # rotates, with the other end still anchored at its original jamb.
        from geo import frame
        loose=rng.choice((-1,1))
        split=rng.uniform(-.24,.24)*width
        for sign in (-1,1):
            end=sign*(width+.228)/2
            length=abs(end-split)-.009
            tilt=-sign*rng.uniform(.12,.31) if sign==loose else 0.
            with frame((end,-.027,z-.051),(0,tilt,0)):
                bar(-sign*length/2,0,0,length,.23,.074)
                if tilt:
                    bar(-sign*length,0,0,.012,.209,.056,'oak')
    bar(0,-.033,z+h+.057,width+.197,.148,.101)
    for i in range(count):
        x=(i-(count-1)/2)*pitch
        for j in range(2):
            t=z+h*j/2
            a,b=x-pitch/2,x+pitch/2
            shards=(fractures[2*i+j] if fractures is not None else
                    _shards(rng) if broken else None)
            if shards:
                for s,drop in zip((-1,1),shards):
                    corner=a if s>0 else b
                    poly([(corner,.045,t),(corner+.21*s,.045,t),
                          (corner+s*.053,.045,t+drop)],[(0,1,2)],'glass')
                    if fractures is not None:
                        # The freshly cut inner edge catches the light even
                        # when both sides of the pane are dark.
                        from geo import rod
                        rod((corner+s*.053,.045,t+drop),(corner+.21*s,.045,t),
                            .006,'#b0c6c9',4,.003)
                continue
            poly([(a,.045,t),(b,.045,t),(b,.045,t+h/2),(a,.045,t+h/2)],[(0,1,2,3)],'glass')
            if j:
                bar(x,.021,t+h*.25,.021,.032,h*.5)
                bar(x,.019,t+h*.25,pitch,.033,.021)
    if shutters:
        for s in (-1,1):
            x=s*(width/2+.26)
            bar(x,-.053,z+h/2,.345,.068,h,accent)
            for t in (.16,.57,.88):
                bar(x,-.1,z+h*t,.339,.03,.056,accent)
            for j in range(12):
                bar(x,-.093,z+(j+.5)*h/12,.278,.023,.041,accent)
    if not broken:
        drop=rng.choice((.08,.17,.32,.58,.9))*h
        bar(0,.206,z+h-drop/2,width,.027,drop,'pulled canvas')
        bar(0,.205,z+h-drop,width,.041,.025,'#978978')


def entry(trim,accent):
    from geo import box,rod
    box((0,.072,1.095),(1.032,.086,2.19),accent)
    for s in (-1,1):
        for t,h in ((.413,.56),(1.07,.53)):
            box((s*.218,.017,t),(.347,.056,h),accent)
        box((s*.565,.027,1.119),(.106,.221,2.24),trim)
    box((0,.029,2.234),(1.341,.204,.137),trim)
    box((0,.016,1.771),(.805,.03,.56),'#435259')
    for x in (-.401,-.135,.135,.401):
        box((x,-.01,1.771),(.025,.033,.57),trim)
    for z in (1.491,1.772,2.051):
        box((0,-.012,z),(.81,.036,.024),trim)
    rod((.36,-.052,1),(.36,-.097,1),.046,'brass')
    box((.3,-.105,1),(.161,.018,.027),'brass')
    box((0,-.342,.012),(.881,.56,.024),'rubber mat')
    # Lantern on a wall plate.
    box((-.757,-.072,1.831),(.121,.15,.23),'black')
    rod((-.757,-.17,1.63),(-.757,-.17,1.89),.079,'warm',6)
    rod((-.757,-.17,1.89),(-.757,-.17,1.997),.13,'black',6,.022)


def roof(w,d,rise,cover,trim,wall,hip=False,eave=.383):
    """Local ridge along Y. Shortened end ridges create hip roofs."""
    from geo import box,poly,rod
    a,b=w/2+eave,d/2+eave
    edge=min(a*.79,b*.73) if hip else 0
    for s in (-1,1):
        # fascia, folded aluminum eavestrough, downspout
        box((s*a,0,-.065),(.103,2*b,.172),trim)
        box((s*(a+.041),0,-.069),(.102,2*b,.071),'zinc')
        if w>5:
            x=s*(w/2+.092)
            y=b-eave-.26
            rod((x,y,-.219),(x,y,-3.03),.046,trim,7)
            rod((x,y,-.219),(s*a,y,-.05),.046,trim,7)
        vertices=[(s*a,-b,0),(s*a,b,0),(0,b-edge,rise),(0,-b+edge,rise)]
        poly(vertices,[(0,1,2,3) if s>0 else (3,2,1,0)],cover)
        if hip:
            poly([(-a,s*b,0),(a,s*b,0),(0,s*(b-edge),rise)],
                 [(0,1,2) if s<0 else (2,1,0)],cover)
            box((0,s*b,-.059),(2*a,.086,.17),trim)
        else:
            # gable ends, overhang and louvered attic vent
            poly([(-a,s*d/2,0),(a,s*d/2,0),(0,s*d/2,rise)],
                 [(0,1,2) if s<0 else (2,1,0)],wall)
            if rise>1.15:
                box((0,s*(d/2+.035),.48*rise),(.692,.105,.679),trim)
                for j in range(7):
                    box((0,s*(d/2+.094),.48*rise+.078*(j-3)),(.548,.039,.045),'#544e47')
        for t in (-1,1):
            if hip:
                rod((t*a,s*b,0),(0,s*(b-edge),rise),.057,'asphalt roof',6)
            else:
                box((t*a/2,s*b,rise/2-.047),(hypot(a,rise),.122,.144),trim,(0,t*atan(rise/a),0))
    box((0,0,-.077),(2*a,2*b,.12),trim)
    box((0,0,rise),(.146,2*(b-edge),.073),'asphalt roof')


def porch(trim, accent, roof_mat, width, rng, damage, style):
    from geo import box,rod,frame
    ramp=width/2-.165
    box((0,-.75,.147),(width,1.47,.302),'concrete')
    box((0,-.75,.299),(width+.059,1.504,.062),trim)
    box((0,-1.728,.079),(1.62,.474,.166),'concrete')
    for s in (-1,1):
        x=s*ramp
        box((x,-1.271,.576),(.278,.278,.52),'brick2')
        box((x,-1.271,.868),(.308,.309,.084),trim)
        shift=rng.uniform(-.68,-.42) if damage and s<0 else 0
        with frame((x+shift,-1.271,1.8),(0,shift,0)):
            if style==1:
                rod((0,0,-.961),(0,0,.961),.129,trim,12,.103)
                rod((0,0,.822),(0,0,.921),.119,trim,12,.174)
            else:
                box((0,0,0),(.155,.155,1.918),trim)
            if style==2:
                rod((0,0,.357),(-s*.491,0,.876),.054,trim,4)
            for t in (-.82,.817):box((0,0,t),(.198,.198,.112),trim)
        for t in (.53,1.18):
            box((x,-.679,t),(.071,1.203,.072),trim)
        for i in range(7):
            box((x,-.143-.143*i,.837),(.037,.04,.614),trim)
    pitch=rng.uniform(.19,.47) if damage else 0
    with frame((0,-.818,2.889-pitch*.93),(pitch,-pitch*.42,0)):
        box((0,-.493,-.091),(width,.212,.23),trim)
        if style==0:
            roof(width,1.48,.63,roof_mat,trim,accent,eave=.19)
        elif style==1:
            box((0,0,-.025),(width+.21,1.815,.312),trim)
            box((0,0,.142),(width+.32,1.9,.097),'zinc')
            for j in range(11):
                box(((j-5)*width/11,-.914,-.118),(.109,.092,.104),trim)
        else:
            box((0,0,.077),(width+.26,1.935,.119),roof_mat,(.256,0,0))
            box((0,-.894,-.138),(width+.27,.132,.156),trim)
            for j in range(8):
                box(((j-3.5)*width/8,0,.12),(.034,1.917,.066),'zinc',(.256,0,0))


def failure(w, wall, rng, *, secondary=False):
    """Exposed studs and broken lap boards between two load-bearing piers."""
    from geo import box,rod
    crack=w/2
    courses=34 if secondary and wall.startswith('brick') else 17
    for sign in (-1,1):
        if secondary:
            # An eccentric tear narrows towards the surviving header and
            # sill. Leave different lengths of brick or siding on each pier.
            tip=rng.uniform(.28,.69)
            lower,upper=rng.uniform(.15,.78),rng.uniform(.12,.85)
        for j in range(courses):
            h=FLOOR/courses
            z=(j+.5)*h
            if secondary:
                t=z/FLOOR
                taper=(lower*(1-t/tip) if t<tip else upper*(t-tip)/(1-tip))
                length=min(.85*crack,rng.uniform(.045,.285)+crack*taper**1.55)
                if courses==34:
                    length=max(.097,round(length/.112)*.112)
                # Lap into the pier, so even a tilted end stays attached.
                x=sign*(crack-(length-.026)/2)
                box((x,.077,z),(length+.026,.165,h-.007),wall,
                    (0,rng.uniform(-.072,.072) if courses==17 else 0,0))
            else:
                length=rng.uniform(.05,.33)
                if j<2 or j>14:
                    length+=rng.uniform(.11,.29)
                x=sign*(crack-length/2)
                box((x,.071,z),(length,.157,h-.009),wall,(0,rng.uniform(-.13,.13),0))
        x=sign*(crack-.172)
        rod((x,.08,0. if secondary else .13),
            (x+rng.uniform(-.36,.26),.15,FLOOR if secondary else 2.92),.06,'oak',4)
    for j in range(rng.randint(3,7)):
        x=rng.uniform(-crack*.86,crack*.86)
        drop=rng.uniform(.17,1.39)
        rod((x,.081,FLOOR),(x+rng.uniform(-.29,.45),.01,FLOOR-drop),.044,'oak',4)
    # Interior fragments stop at the wall plane. The full ground-level debris
    # apron outside is emitted by the parcel in the same frame as parked cars.
    for _ in range(26):
        size=rng.uniform(.041,.136)
        box((rng.uniform(-crack,crack),rng.uniform(.13,1.14),size*.44),
            (size*1.49,size,size*.85),rng.choice((wall,'plaster','oak')),
            (rng.uniform(-.14,.24),.07,rng.random()*pi))


def _sash_damage(width,window_span,wall,trim,accent,fractures,bay):
    """A broken pane or a lost sash and spalled sill, with the sill still standing."""
    from geo import box,rod
    r=Random(bay['seed'])
    if bay['severity']=='minor':
        # Keep ordinary cracks, then break one more sash on this window.
        k=r.choice([i for i,f in enumerate(fractures) if f is None] or [0])
        fractures[k]=(r.uniform(.07,.39),r.uniform(.08,.43))
        strip(-width/2,width/2,0,.883,wall)
        strip(-width/2,width/2,2.25,FLOOR,wall)
        window(width,.883,2.25-.883,trim,accent,r,broken=True,fractures=fractures)
        count=r.randint(4,8)
    else:
        # Retain the lintel and a ragged, waist-high return. The lost
        # frame cannot create a floor-level entry for a survivor.
        strip(-width/2,width/2,2.25,FLOOR,wall)
        edge=window_span/2
        box((0,-.033,2.307),(window_span+.197,.148,.101),trim)
        brick=wall.startswith('brick')
        rows=10 if brick else 5
        base=r.randint(4,7) if brick else r.randint(2,3)
        course=.883/rows
        strip(-width/2,width/2,0,base*course,wall)
        pier=width/2-edge
        for sign in (-1,1):
            # Successive courses taper to the jamb, with no detached
            # bricks or unsupported strips left above the opening.
            remnant=edge*r.uniform(.63,.92)
            for j in range(base,rows):
                remnant*=r.uniform(.45,.88)
                span=pier+remnant
                box((sign*(width-span)/2,.09,(j+.5)*course),(span,.18,course),wall)
                # Exposed aggregate or split timber on the broken edge.
                raw='#9c7966' if brick else 'oak'
                box((sign*(width/2-span),.088,(j+.5)*course),(.021,.179,course*.92),raw,
                    (0,r.uniform(-.15,.15),0))
            x=sign*(edge+pier/2)
            strip(x-pier/2,x+pier/2,.883,2.25,wall)
            drop=r.uniform(.42,1.12)
            rod((sign*edge,.03,2.27),(sign*(edge-r.uniform(.04,.22)),.08,2.27-drop),
                .047,trim,4)
        # One splintered jamb remains attached to the lintel.
        sign=r.choice((-1,1))
        rod((sign*edge,.1,2.28),(sign*edge*.47,.12,r.uniform(.86,1.52)),.042,'oak',4,.016)
        count=r.randint(12,18)
    for i in range(count):
        glass=bay['severity']=='minor' or r.random()<.48
        size=r.uniform(.027,.101) if glass else r.uniform(.057,.119)
        thickness=.005 if glass else .38*size
        box((r.uniform(-width*.47,width*.47),r.uniform(.21,.86),.002+thickness/2),
            (size*r.uniform(.53,1.62),size*.63,thickness),
            '#9eafb6' if glass else r.choice((wall,trim,'oak')),(0,0,r.random()*pi))


def facade(w, windows, wall, trim, accent, rng, damage, grade, shutters=False, failures=None):
    from geo import frame,box
    cursor=-w/2
    for i,(x,width,event) in enumerate(sorted(windows)):
        bay=failures.get(i) if failures else None
        if bay:
            # Consume the original blind and damage stream for this opening
            # so that changing the sash never moves unrelated props.
            rng.randrange(5)
            broken=damage.random()<(.125 if grade==1 else .36)
            fractures=[_shards(damage) if broken else None
                       for _ in range(2*max(1,round(width/1.05)))]
            window_span,width=width,bay['width']
        lo,hi=x-width/2,x+width/2
        strip(cursor,lo,0,FLOOR,wall)
        with frame((x,0,0)):
            if bay:
                if bay.get('severity','major')=='major':
                    failure(width,wall,Random(bay['seed']),secondary=True)
                else:
                    _sash_damage(width,window_span,wall,trim,accent,fractures,bay)
            elif event=='door':
                strip(-width/2,width/2,2.19,FLOOR,wall)
                entry(trim,accent)
            elif event=='breach':
                rng.randrange(5)  # preserve the intact blind choice in the design stream
                failure(width,wall,damage)
            else:
                z=.747 if width>1.83 else .883
                strip(-width/2,width/2,0,z,wall)
                strip(-width/2,width/2,2.25,FLOOR,wall)
                broken = bool(grade and (event=='broken' or damage.random()<(.125 if grade==1 else .36)))
                if broken:rng.randrange(5)
                window(width,z,2.25-z,trim,accent,damage if broken else rng,broken,shutters)
        cursor=hi
    strip(cursor,w/2,0,FLOOR,wall)
    for sign in (-1,1):
        box((sign*(w/2-.059),-.018,FLOOR/2),(.123,.068,FLOOR),trim)
    box((0,-.013,.046),(w,.075,.093),trim)


def garage(wing,depth,paint,trim,cover,rng,damage,loft,shock):
    from geo import box,frame,rod
    d=depth+.6
    width=wing-.67
    box((0,d/2,.051),(wing,d,.112),'concrete')
    for s in (-1,1):
        box((s*(wing/2-.103),d/2,1.55),(.202,d,3.1),paint)
        box((s*(width/2+.169),.117,1.508),(.338,.23,3.01),paint)
        box((s*(width/2+.039),-.034,1.21),(.112,.107,2.39),trim)
        box((s*(width/2+.177),-.059,2.211),(.11,.135,.262),'black')
        box((s*(width/2+.177),-.117,2.211),(.09,.046,.171),'warm')
    box((0,d-.083,1.55),(wing,.166,3.1),paint)
    if damage:
        # The header splits and rotates down about the surviving jamb.
        from math import sin,cos
        for side in (-1,1):
            theta=shock.uniform(.23,.48)
            run=wing/2
            x=side*run*(1-.5*cos(theta))
            with frame((x,.075,2.74-.5*run*sin(theta)),(0,-side*theta,0)):
                box((0,0,0),(run,.242,.697),paint)
                box((0,-.15,-.318),(run,.106,.112),trim)
                # The broken end is the only place the header exposes
                # timber. Keep splinters recessed behind the street face.
                for z in (-.17,.04,.21):
                    inset=shock.uniform(.04,.11)
                    length=shock.uniform(.12,.27)
                    tip=-side*(run/2+length)
                    rod((-side*(run/2-inset),.045,z),
                        (tip,shock.uniform(.01,.08),z+shock.uniform(-.065,.035)),
                        .032,'oak',4,.009)
        # A continuous soffit behind the eave. No projecting rafters
        # unless the roof itself is removed by a total collapse.
        if not loft:
            box((0,.21,3.046),(wing-.34,.42,.086),paint)
    else:
        box((0,.12,2.74),(wing,.24,.729),paint)
        box((0,-.033,2.431),(width+.24,.11,.12),trim)
    n=6 if width>4 else 4
    for i in range(5):
        # A buckled door folds inwards onto the garage floor.
        if damage:
            angle=(1.18,-1.22,1.27,-1.15,.29)[i]
            y=(.372,.356,.39,.31,.11)[i]
            z=(.201,.373,.523,.695,.963)[i]
        else:
            angle,y,z=0,.083,.312+.456*i
        with frame((0,y,z),(angle,0,0)):
            box((0,.015,0),(width,.064,.45),trim)
            for j in range(n):
                x=((j+.5)/n-.5)*width
                box((x,-.027,0),(width/n-.082,.045,.327),trim)
                box((x,-.049,0),(width/n-.151,.024,.265),'#343f46' if i==4 else trim)
                if i==4:
                    box((x,-.067,0),(.029,.029,.276),trim)
    if loft:
        with frame((0,0,3.107)):
            box((0,d/2,.071),(wing,d,.146),'plank floor')
            for sign in (-1,1):
                box((sign*(wing/2-.086),d/2,1.484),(.171,d,2.965),paint)
            box((0,d-.088,1.48),(wing,.176,2.961),paint)
            facade(wing,[(-wing*.218,1.23,'breach' if damage else 'window'),(wing*.218,1.23,'window')],
                   paint,trim,'#414544',rng,shock,2 if damage else 0)
            box((0,.019,.071),(wing,.128,.152),trim)
    with frame((0,d/2,3.112+(FLOOR if loft else 0))):
        roof(wing,d,rng.uniform(.84,1.49),cover,trim,paint,eave=.296)


def _sofa(x,cloth):
    import interiors as fit
    from geo import box
    box((x,3.36,.174),(2.41,.896,.29),'walnut')
    for s in (-1,1):
        fit.padded((x+s*.562,3.26,.357),(1.088,.783,.217),cloth)
        fit.padded((x+s*.562,3.708,.659),(1.113,.217,.662),cloth,(-.154,0,0))
        fit.padded((x+s*1.154,3.391,.424),(.163,.837,.472),cloth)


def _seat(x,s,grade):
    from geo import box,frame
    with frame((x,2.368+s*.813,.424 if grade==2 and s<0 else 0),
               (1.46 if grade==2 and s<0 else 0,0,.09*s)):
        box((0,0,.431),(.441,.429,.061),'oak')
        box((0,s*.182,.679),(.4,.073,.507),'oak')
        for ax in (-1,1):
            for ay in (-1,1):box((ax*.178,ay*.179,.216),(.046,.044,.432),'walnut')


def room(w,d,level,side,grade,rng):
    import interiors as fit
    from geo import box,frame,rod
    # Cross wall and cased passage. Stair opening at the rear of the hall.
    for s in (-1,1):
        box((s*(w/4+.34),4.73,1.39),(w/2-.68,.128,2.78),'plaster')
    box((0,4.73,2.55),(1.36,.127,.468),'plaster')
    for y0,y1 in ((4.79,5.17),(6.39,d-.19)):
        box((.88,(y0+y1)/2,1.394),(.12,y1-y0,2.79),'plaster')
    if level==0:
        x=-side*w*.248
        cloth=rng.choice(('#a69c86','#627677','#5c524d','#814f3e'))
        box((x,2.55,.017),(3.14,2.49,.032),'#896958')
        _sofa(x,cloth)
        with frame((x,2.013,.458 if grade==2 else .019),(1.55 if grade==2 else 0,0,.37 if grade==2 else 0)):
            fit.desk(0,0,1.169,.78,.411,'oak')
        box((x,4.612,1.641),(1.746,.069,.912),'walnut')
        box((x,4.576,1.641),(1.621,.014,.816),'#b0bbab')
        box((x,4.564,1.512),(1.621,.015,.492),'#385351')
        x=side*w*.241
        fit.desk(x,2.368,1.434,1.011)
        for s in (-1,1):
            _seat(x,s,grade)
        rod((x,2.368,2.824),(x,2.368,1.889),.015,'black',6)
        rod((x,2.368,1.69),(x,2.368,1.889),.243,'black',14,.067)
        rod((x,2.368,1.679),(x,2.368,1.69),.22,'warm',14)
        for i in range(5):
            x=1.389+i*.561
            box((x,d-.58,.449),(.557,.688,.871),'oak')
            box((x,d-.58,.906),(.561,.739,.06),'terrazzo')
            box((x,d-.401,1.981),(.556,.36,.689),'white')
    if level or d>8:
        # Main bedroom on the first floor for ranches, smaller bedroom at the back.
        x=-w*.264
        y=3.19 if level else d-1.852
        if level:
            for a,b in ((.19,2.93),(4.16,4.7)):
                box((0,(a+b)/2,1.391),(.138,b-a,2.788),'plaster')
        box((x,y,.303),(1.82,2.163,.418),'walnut')
        fit.padded((x,y,.54),(1.849,2.204,.286),'white')
        fit.padded((x,y-.272,.683),(1.924,1.647,.102),'pulled canvas')
        for s in (-1,1):
            fit.padded((x+s*.443,y+.716,.727),(.762,.44,.164),'white')
        box((x,y+1.11,.613),(1.866,.098,1.173),'walnut')


def returns(w,d,level,wing,side):
    """Side and rear walls and their actual window pitches, in house axes."""
    for s in (-1,1):
        openings=[(s*(q-.5)*d,1.28,'window') for q in (.214,.51,.826)
                  if level or not wing or s!=side or q*d>9.77]
        yield s,s*w/2,d/2,s*pi/2,d-.37,sorted(openings)
    yield 0,0,d,pi,w,[(-w*.277,1.66,'window'),(w*.277,1.55,'window')]


def draw(kind, seed, grade, home_bays=(), *, front_grade=None):
    """Draw one parcel building. Damage never changes the underlying floor plan."""
    import geo
    from geo import frame,box,rod
    w,d,levels,wing,c,walk,drive,side=plan(kind,seed)
    # The whole parcel still experienced the same shaking. Keep its
    # displaced contents even if a different elevation took the major loss.
    room_grade=grade
    if front_grade is not None:grade=front_grade
    failures={}
    for bay in home_bays:
        failures.setdefault((bay['wall'],bay['floor']-1),{})[bay['index']]=bay
    rng=Random(f'{kind}/{seed}/house')
    shock=Random(f'{kind}/{seed}/fracture')
    lap,trim,accent,cover=palette(rng)
    brick='brick'+str(rng.choice((0,1,2,3,5)))
    masonry=rng.random()<(.79 if kind in ('estate','colonial') else .28)
    base=brick if masonry else lap
    width=rng.uniform(2.44,3.39)
    options=Random(f'{kind}/{seed}/finish')
    style=options.choice({'estate':[1,1,0],'duplex':[2,1],'cottage':[2,0],
                          'colonial':[0,1],'ranch':[0,2,2]}[kind])
    loft = kind=='duplex' or (kind=='estate' and options.random()<.62)
    gable=kind in ('duplex','cottage') or (kind=='colonial' and rng.random()<.45)
    hip=kind in ('estate','ranch') and rng.random()<.65
    rise=rng.uniform(1.38,2.21) if kind=='ranch' else rng.uniform(2.32,3.28)
    if seed>=1000:
        form=Random(f'roofline/{kind}/{seed}')
        gable=form.random()<(.34 if kind=='ranch' else .56)
        hip=form.random()<(.38 if kind in ('estate','ranch') else .18)
        rise*=form.uniform(.85,1.09)
        shutters=form.random()<.46
        style=form.randrange(3)
    door=walk-c
    from residential_failure import detached_failure
    failure_state=detached_failure(kind,seed,grade,12)
    loss=failure_state['side']
    severity=shock.uniform(.69,1.33) if failure_state['garage'] else shock.uniform(.68,1.83)
    shutters=kind=='colonial' or rng.random()<.39
    old=geo.warp
    # A differential settlement gradient around a missing facade bay moves
    # the framing, roof, contents and glazing together. Keep foundations level.
    if grade==2:
        inv=geo.M.inverted()
        mat=geo.M.copy()
        def settle(p):
            q=inv@p
            # The slope is affine across each elevation. Straight eaves
            # therefore stay in contact with subdivided walls and sashes.
            u=max(0,min(1.,.5+loss*(q.x-c)/w))
            v=max(0,1-q.y/d)
            sag=severity*u*v*min(1,max(0,(q.z-.39)/3))
            q.x+=loss*sag*.017
            q.z-=sag
            result=mat@q
            return old(result) if old else result
        geo.warp=settle
    try:
        with frame((c,0,0)):
            box((0,d/2,.147),(w,d,.294),'concrete')
            box((0,d/2,.302),(w,d,.056),'plank floor')
            for level in range(levels):
                with frame((0,0,SILL+level*FLOOR)):
                    wall=base if not level else lap
                    if level:
                        for sign in (-1,1):
                            box((0,d/2+sign*d/2,-.047),(w+.065,.105,.193),trim)
                            box((sign*w/2,d/2,-.047),(.105,d+.033,.193),trim)
                    windows=[]
                    for s in (-1,1):
                        x=(door+s*(w/2+.33))/2
                        span=min((s*(s*w/2-door)-1.36), rng.uniform(1.43,2.24))
                        event='window'
                        if s==loss and grade:
                            event='broken' if grade==1 or (level and not failure_state['upper']) else 'breach'
                            if event=='breach':
                                span=failure_state['span']*(shock.uniform(.72,1) if level else 1)
                        windows.append((x,span,event))
                    windows.append((door,1.034,'door' if level==0 else 'window'))
                    facade(w,windows,wall,trim,accent,rng,shock,grade,shutters)
                    # Side walls start just behind the front and end before the rear.
                    for s,x,y,angle,span,openings in returns(w,d,level,wing,side):
                        with frame((x,y,0),(0,0,angle)):
                            facade(span,openings,wall,trim,accent,rng,shock,grade,
                                   failures=failures.get((s,level)))
                    room(w,d,level,side,room_grade,rng)
                    if kind=='duplex' and level==0:
                        # Separate units share a sheltered vestibule.
                        for offset in (1.056,1.279):
                            box((door+.723,-.067,offset),(.312,.105,.163),'black')
                            box((door+.723,-.134,offset+.063),(.342,.12,.026),'zinc')
                    if level+1<levels:
                        # opening starts behind the cross wall, aligned to the passage
                        for x0,x1,y0,y1 in ((-w/2,w/2,0,5.06),(-w/2,-.645,5.06,9.33),
                                             (.645,w/2,5.06,9.33),(-w/2,w/2,9.33,d)):
                            box(((x0+x1)/2,(y0+y1)/2,FLOOR-.101),(x1-x0-.004,y1-y0-.004,.202),'plank floor')
                        for j in range(17):
                            box((0,5.19+j*.251,FLOOR*(j+.5)/17),(1.258,.253,FLOOR/17),'oak')
                        for s in (-1,1):
                            rod((s*.568,5.08,.983),(s*.568,9.19,FLOOR+.88),.039,'walnut',8)
                            for j in range(0,17,2):
                                box((s*.568,5.19+j*.251,FLOOR*(j+1)/17+.442),(.048,.053,.888),'white')
                    else:
                        box((0,d/2,FLOOR-.096),(w-.006,d-.006,.188),'plaster')
            # Tall masonry flue, corbelled cap and paired ceramic pots.
            high=SILL+levels*FLOOR
            x=-side*w*.328
            y=d*.626
            h=high+rise+(.19 if gable else .36)
            if grade:
                h-=shock.uniform(.48,1.27)
            box((x,y,(h+high)/2-.66),(.863,.594,h-high+1.32),brick)
            if not grade:
                box((x,y,h-.15),(.947,.675,.13),brick)
                box((x,y,h),(.973,.711,.121),'concrete')
                for s in (-1,1):
                    rod((x+s*.218,y,h),(x+s*.218,y,h+.221),.119,'#8f5038',9)
                    rod((x+s*.218,y,h+.183),(x+s*.218,y,h+.224),.148,'#8f5038',9)
            with frame((0,d/2,high),(0,0,0 if gable else pi/2)):
                roof(w if gable else d,d if gable else w,rise,cover,trim,lap,hip)
            # A narrow gutter return, service meter and conduit at the dry side.
            with frame((-side*w/2,d*.369,0),(0,0,-side*pi/2)):
                box((0,-.087,1.385),(.329,.17,.538),'zinc')
                rod((0,-.074,.07),(0,-.074,2.344),.031,'steel',7)
                rod((0,-.175,1.467),(0,-.264,1.467),.115,'steel',12)
                rod((0,-.264,1.467),(0,-.266,1.467),.091,'#e7e3d7',12)
            if not gable and not hip and kind!='ranch':
                # Paired pitched dormers. Their backs disappear below the roof.
                for sign in (-1,1):
                    with frame((sign*w*.231,.646,high+.208)):
                        z=1.31
                        box((0,.086,z/2),(1.631,.175,z),lap)
                        for t in (-1,1):
                            box((t*.742,1.536,z/2),(.147,3.072,z),lap)
                        with frame((0,0,.122)):window(.94,.027,.919,trim,accent,options)
                        box((0,.006,.609),(.921,.014,.909),'#39424a')
                        with frame((0,1.624,z)):
                            roof(1.634,3.25,.519,cover,trim,lap,eave=.142)
            with frame((door,0,0)):
                porch(trim,accent,cover,width,shock,failure_state["porch"],style)
            if grade:
                # Stair-step masonry cracking radiates into a remaining pier.
                x=loss*(w/2-.825)
                z=.37
                for j in range(14):
                    dx=shock.uniform(-.12,.068)*side
                    y=-.025 if not masonry else -.005
                    rod((x,y,z),(x+dx,y,z+.129),.013,'#3d3731',4)
                    x+=dx
                    z+=.129
        if wing:
            with frame((drive,-.6,0)):
                garage(wing,rng.uniform(6.91,8.46),base,trim,cover,rng,failure_state['garage'],loft,shock)
    finally:
        geo.warp=old

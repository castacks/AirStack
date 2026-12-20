"""Unbadged street vehicles. Metres, +X forward. Shared by the city and street kits."""
from math import sin, cos, pi, tau, sqrt, exp
from typing import NamedTuple

class Platform(NamedTuple):
    kind: str
    length: float
    width: float
    height: float
    wheelbase: float
    track: float
    radius: float
    section: float
    front_overhang: float
    sill: float
    belt: float

    @property
    def axles(self):
        front=self.length*.5-self.front_overhang
        return front-self.wheelbase,front

    def fit(self,ground):
        """Fit the plane at the body origin, accounting for unequal overhangs."""
        rear,front=self.axles
        l=self.track/2
        a,b,c,d=(ground(x,y) for x in (rear,front) for y in (-l,l))
        slope=(c+d-a-b)/(2*self.wheelbase)
        bank=(b+d-a-c)/(2*self.track)
        return slope,bank,(a+b)/2-rear*slope

    @property
    def footprint(self):
        return self.length,self.width

# Dimensions rounded from production segments. The surfacing and trim are original.
FLEET=(
    Platform('sedan',4.63,1.78,1.435,2.70,1.53,.316,.205,.94,.174,.949),
    Platform('five-door',4.46,1.775,1.475,2.67,1.54,.316,.205,.956,.175,.954),
    Platform('panel van',4.425,1.835,1.83,2.662,1.57,.322,.215,.90,.195,1.025),
    Platform('crew pickup',5.072,1.845,1.745,3.076,1.61,.36,.225,.902,.237,1.128),
)

def lerp(a,b,t):
    return a+(b-a)*t

def point(a,b,t):
    return tuple(lerp(x,y,t) for x,y in zip(a,b))

def steps(n):
    return [i/n for i in range(n+1)]

def pairs(a):
    return zip(a,a[1:])

def smooth(t):
    t=max(0,min(1,t))
    return t*t*(3-2*t)


def curve(nodes,n=4):
    """Local cubic interpolation. Preserve all panel break points and tags."""
    for i,(p,q) in enumerate(pairs(nodes)):
        before=nodes[max(0,i-1)]
        after=nodes[min(len(nodes)-1,i+2)]
        for step in range(n):
            t=step/n
            def axis(j):
                # Limit centered tangents on non-uniformly spaced sections.
                delta=q[j]-p[j]
                def slope(a,b):
                    return 0 if a*b<=0 else 2*a*b/(a+b)
                left=slope(p[j]-before[j],delta) if i else delta
                right=slope(after[j]-q[j],delta) if i+2<len(nodes) else delta
                return p[j]+smooth(t)*delta+t*(1-t)*((1-t)*left-t*right)
            yield (axis(0),axis(1),axis(2),p[3])
    yield nodes[-1]


def draw(coat,v,impact=None):
    import geo
    from geo import ball, box, rod, frame, material, poly
    spec=FLEET[v]
    van,pickup=v==2,v==3
    work=van or pickup
    L,W,H=spec.length/2,spec.width/2,spec.height
    R,B,S=spec.radius,spec.belt,spec.sill
    axles=spec.axles
    power,end_hit,side_hit,rng=impact or (0,0,0,None)
    def mat(k,c,r=.34,m=0):
        return material('Vehicle '+k,c,r,m)
    # The fixed palette indices are also used in old, serialized recipes.
    color={'#1F4A6C':'#30495A','#B5C6CF':'#A6ABAD','#862D29':'#813836',
           '#E8E3DA':'#CECFCA','#406459':'#495851','#232935':'#34383D',
           '#D2A13B':'#A19888','#94AAA4':'#767F86'}.get(coat,coat)
    if van and color not in ('#34383D','#30495A','#A6ABAD'):color='#C8CBCB'
    paint=mat('paint '+color,color,.235,.46 if color not in ('#C8CBCB','#CECFCA') else .12)
    enamel=geo.mats[paint].node_tree.nodes.get('Principled BSDF')
    enamel.inputs['Coat Weight'].default_value=.77
    enamel.inputs['Coat Roughness'].default_value=.135
    trim=mat('injection moulding','#252729',.53)
    seam=mat('panel gap','#0b0c0e',.55,.7)
    rubber=mat('sidewall','#1C1D1F',.74)
    alloy=mat('wheel finish','#858889',.294,.72)
    steel=mat('wheel steel','#53575b',.36,.71)
    lens=mat('headlight reflector','#c0c7c8',.14,.69)
    stop=mat('stop light','#9C1013',.175,.36)
    red=mat('tail reflector','#db2620',.2,.32)
    amber=mat('turn indicator','#db8126',.21,.35)
    cloth=mat('seat fabric','#434345',.88)
    glas=mat('window','#1C252A',.083,.34)
    gl=geo.mats[glas]
    if not gl.get('laminated'):
        nt=gl.node_tree
        bs=nt.nodes.get('Principled BSDF')
        clear=nt.nodes.new('ShaderNodeBsdfTransparent')
        clear.inputs[0].default_value=(.74,.81,.8,1)
        mix=nt.nodes.new('ShaderNodeMixShader')
        mix.inputs[0].default_value=.46
        nt.links.new(clear.outputs[0],mix.inputs[1])
        nt.links.new(bs.outputs[0],mix.inputs[2])
        nt.links.new(mix.outputs[0],nt.nodes['Material Output'].inputs[0])
        gl['laminated']=True

    def quad(a,b,c,d,m,sign=1):
        poly([a,b,c,d],[(0,1,2,3) if sign>0 else (3,2,1,0)],m)
    def strip(a,b,m,sign=1):
        for i in range(1,len(a)):
            quad(a[i-1],b[i-1],b[i],a[i],m,sign)
    def join(a,b,m,sign=1):
        # A painted ribbon on curved sheet metal.
        for i in range(len(a)-1):quad(a[i],a[i+1],b[i+1],b[i],m,sign)
    def line(path,r=.004,m=seam):
        # Sweep one unbroken tube. Individually capped rods leave double faces
        # at straight joints and hard lighting steps around curved window seals.
        from mathutils import Vector
        pts=[]
        for p in path:
            q=Vector(p)
            if not pts or (q-pts[-1]).length>1e-5:pts.append(q)
        if len(pts)<2:return
        direction=(pts[1]-pts[0]).normalized()
        axis=direction.orthogonal().normalized()
        verts=[]
        faces=[]
        for j,q in enumerate(pts):
            tangent=(pts[min(j+1,len(pts)-1)]-pts[max(0,j-1)]).normalized()
            if tangent.length<.5:tangent=direction
            normal=tangent.cross(axis)
            if normal.length<.001:normal=tangent.orthogonal()
            normal.normalize()
            axis=normal.cross(tangent)
            offset=len(verts)
            verts.extend(q+r*(axis*a+normal*b) for a,b in geo.ring(5))
            if j:
                faces.extend((offset-5+i,offset-5+(i+1)%5,offset+(i+1)%5,offset+i) for i in range(5))
        poly(verts,faces,m)
    def tube(a,b,r,m=trim,n=8):
        rod(a,b,r,m,n)
    def wheel(x,s):
        # A 16 or 17 inch wheel with a rounded shoulder, rim flange and recessed hub.
        tilt=power>.58 and side_hit==s and x*end_hit>0
        depth=spec.section/2
        rim=.216 if pickup else .203
        with frame((x,s*spec.track/2,R),(.12*s if tilt else 0,0,.1 if tilt else 0)):
            def ring(y,r,n=36):
                return [(r*cos(i*tau/n),y*s,r*sin(i*tau/n)) for i in range(n+1)]
            def turn(rows,m):
                circles=[ring(y,r) for y,r in rows]
                for a,b in pairs(circles):strip(a,b,m,s)
            def disk(y,z,r,m,n=24):tube((0,s*y,0),(0,s*z,0),r,m,n)
            tread=[(-depth,rim),(-depth,R-.052),(-depth+.01,R-.022),(-depth+.026,R-.004),
                   (-depth+.04,R),(depth-.04,R),(depth-.026,R-.004),(depth-.01,R-.022),
                   (depth,R-.052),(depth+.001,rim+.033),(depth-.007,rim)]
            turn(tread,rubber)
            turn([(depth-.001,rim+.025),(depth+.002,rim+.022),(depth,rim+.019)],rubber)
            turn([(depth-.009,rim),(depth-.003,rim+.007),(depth+.002,rim+.004),
                  (depth+.002,rim-.008),(depth-.021,rim-.021),(0,rim-.021)],alloy)
            disk(-depth,.023,rim-.015,seam)
            disk(.024,.035,rim*.73,steel)
            if work:
                # Stamped work wheels with ventilation openings.
                turn([(.057,rim-.013),(.077,rim-.045),(.095,.103),(.091,.051)],alloy)
                for j in range(12):
                    t=tau*j/12
                    tube((.139*cos(t),s*.067,.139*sin(t)),(.139*cos(t),s*.091,.139*sin(t)),.021,seam,9)
            else:
                for j in range(8 if v==0 else 10):
                    a=j*tau/(8 if v==0 else 10)
                    def p(r,w,d):
                        return (r*cos(a)-w*sin(a),s*d,r*sin(a)+w*cos(a))
                    rows=[(r,w,y) for r,w,y in ((.047,.017,.096),(.094,.019,.102),(.171,.027,.092),(.194,.034,.086))]
                    for (r,w,d),(t,h,f) in pairs(rows):
                        quad(p(r,-w,d),p(t,-h,f),p(t,h,f),p(r,w,d),alloy,-s)
                        for k in (-1,1):
                            quad(p(r,k*w,d),p(t,k*h,f),p(t,k*h,f-.018),p(r,k*w,d-.018),steel,k*s)
            disk(.03,.101,.065,alloy)
            disk(.102,.105,.033,steel if work else alloy)
            for j in range(5):
                t=tau*j/5
                tube((.048*cos(t),s*.099,.048*sin(t)),(.048*cos(t),s*.108,.048*sin(t)),.01,steel,6)

    # Side panels terminate at the tangents of two independently shaped bumpers.
    # Long profiles are sampled at the arch and hood stations as well as at doors.
    rear=-L+(.395,.312,.15,.337)[v]
    front=L-(.519,.508,.449,.431)[v]
    cowl=(1.211,1.208,1.435,1.213)[v]
    back=(-1.753,-1.916,-2.039,-1.035)[v]
    def belt(x):
        # A rising waist, a low point alongside the front seat and a gentle
        # crown over the arch. The hood falls away before the bumper tangent.
        frontfall=max(0,(x-.96)/(front-.96))
        kick=smooth((-x-.56)/.99)
        rearfall=smooth((rear+.49-x)/.55)
        return (B-(.05,.041,.025,.041)[v]-.016*x
                +(.071,.078,.041,.047)[v]*kick
                +(.032 if not work else .024)*exp(-((x-1.31)/.38)**2)
                -(.103,.107,.113,.058)[v]*frontfall**2
                -(.075,.041,.012,.033)[v]*rearfall)
    def width(x,z):
        t=max(0,min(1,(z-S)/(belt(x)-S)))
        # Two wheel shoulders, a scallop above the rocker, and a rolled
        # shoulder at the base of the glazing. Body width excludes mirrors.
        fender=exp(-(min(abs(x-a) for a in axles)/.51)**4)
        roll=.054 if not work else .043
        return (W-.031+.031*fender-.092*(1-t)**5-roll*t**12
                -.015*exp(-((t-.284)/.19)**2)
                +.007*exp(-((t-.766)/.071)**2)
                -.007*exp(-((t-.664)/.083)**2)
                -.027*max(0,(abs(x)-1.53)/.48)**2)
    def door(x,z,s,offset=0):
        return x,s*(width(x,z)+offset),z
    us=[-1,-.989,-.968,-.924,-.861,-.806,-.733,-.624,-.44,-.24,0,
        .24,.44,.624,.733,.806,.861,.924,.968,.989,1]
    def deck(x,u):
        h=belt(x)
        a=abs(u)
        # A rolled shoulder and a pressed bonnet with two subtle ridges.
        crown=.047*(1-a*a)+.033*(1-a**10)
        hood=smooth((x-cowl+.06)/.22)
        trunk=smooth((back-x+.06)/.23)
        ridge=.014*exp(-((a-.733)/.104)**2)-.009*exp(-((a-.585)/.132)**2)
        return x,u*width(x,h),h+crown+hood*ridge+.009*trunk*(1-a*a)
    aR=R+(.075 if pickup else .044)
    xbase=[lerp(rear,front,t) for t in steps(37)]+[back,cowl]
    for x in axles:
        xbase=[t for t in xbase if abs(t-x)>aR+.012]
        xbase.extend(x-aR*cos(pi*i/22) for i in range(23))
    xs=sorted(set(xbase))
    def sill(x):
        d=min(abs(x-a) for a in axles)
        return R+.008+sqrt(max(0,aR*aR-d*d)) if d<=aR+.0001 else S
    for s in [-1,1]:
        for x in axles:
            wheel(x,s)
            tube((x,.54*s,R),(x,.663*s,R),R+.03,seam,28)
            arch=[(x-aR*cos(t*pi),R+.008+aR*sin(t*pi)) for t in steps(22)]
            a=[door(p,z,s,.003) for p,z in arch]
            b=[(p,s*.595,z) for p,z in arch]
            join(a,b,trim,s)
            # Shallow return on the painted wheel opening.
            outside=[door(x+(p-x)*1.074,z+.074*(z-R),s,.008) for p,z in arch]
            join(a,outside,trim if work else paint,-s)
            rolled=[door(x+(p-x)*1.107,z+.107*(z-R),s,.001) for p,z in arch]
            join(outside,rolled,paint,-s)
            for k in (-1,1):
                q=x+k*aR
                join([door(q,z,s) for z in (S,R+.008)],[(q,.59*s,z) for z in (S,R+.008)],trim,k)
        def panel(x):
            lo=S
            hi=belt(x)
            return [door(x,max(lo,lerp(S,hi,t)),s) for t in (0,.044,.091,.176,.277,.415,.549,.628,.683,.736,.779,.812,.869,.93,.973,1)]
        for x,y in pairs(xs):
            # Clipping horizontal courses at the wheel arc avoids triangular
            # stretches in the highlights on the fenders.
            a,b=panel(x),panel(y)
            if min(sill(x),sill(y))>S:
                a=[door(x,max(sill(x),p[2]),s) for p in a]
                b=[door(y,max(sill(y),p[2]),s) for p in b]
            for i in range(1,len(a)):
                pts=list(dict.fromkeys([a[i-1],b[i-1],b[i],a[i]]))
                if len(pts)>2:poly(pts,[tuple(range(len(pts)))[::-s]],trim if i==1 and work else paint)
            if min(sill(x),sill(y))==S:
                p,q=door(x,S,s),door(y,S,s)
                quad(p,q,(y,s*.55,S),(x,s*.55,S),trim,s)
        # Lower rocker seam and the upper crease continue onto the wheel arch.
        line([door(x,S+.064,s,.002) for x in (axles[0]+aR+.022,-.35,.35,axles[1]-aR-.022)],.006,trim)
    box((0,0,S+.026),(2*L-.74,1.189,.057),trim)

    # Hood, trunk, and the painted land around the glass.
    for x,y in pairs(sorted(set(xs+[back,cowl]))):
        if pickup and y<=back:continue
        if back<=x and y<=cowl:
            # The dash sits below the window sill. Follow the ground plane of
            # the cabin at its ends so the dark interior cannot cut the hood.
            def interior(t,u):
                a,b,z=deck(t,u)
                return a,b,z-.16*smooth(min(t-back,cowl-t)/.12)
            strip([interior(x,u) for u in us],[interior(y,u) for u in us],trim)
        else:
            strip([deck(x,u) for u in us],[deck(y,u) for u in us],paint)
    if pickup:
        for s in (-1,1):
            xx=[lerp(rear,back,t) for t in steps(8)]
            a=[deck(x,s) for x in xx]
            b=[deck(x,s*.9) for x in xx]
            join(a,b,trim,-s)
            join(b,[(x,s*.765,.687) for x in xx],paint,-s)
            box((-1.59,.744*s,.786),(.806,.208,.241),trim)
        box(((rear+back)*.5,0,.702),(back-rear,1.55,.06),trim)
        for i in range(-6,7):box(((rear+back)*.5,i*.106,.739),(back-rear,.042,.018),rubber)
        for x in (rear,back):
            join([deck(x,u) for u in us],[(x,u*.777,.69) for u in us],paint,1 if x==back else -1)
    # Continuous bumper skins. The lamp housings, grille and plate recess
    # follow their curvature, including the corners around the fenders.
    for end,anchor in ((1,front),(-1,rear)):
        nose=end==1
        depth=L-abs(anchor)
        inset=(.213,.204,.167,.136)[v] if nose else (.11,.117,.067,.084)[v]
        # The headlamps and grille are evaluated on the very same convex
        # surface as the bumper, including around the corners.
        def fascia(y,t,d=0):
            a=abs(y)
            run=sqrt(max(0,1-a**(2.43 if nose and not pickup else 2.96)))
            lower=.137*max(0,1-t/.381)**2
            upper=inset*max(0,(t-.401)/.599)**1.66
            joint=.008*exp(-((t-.43)/.022)**2)
            z=lerp(S,belt(anchor),t)
            drop=(.066 if nose else .047 if not van else .017)*t**3
            z+=run*(.036*t*(1-a*a)-drop+.052*(1-t)**5)
            w=width(anchor,lerp(S,belt(anchor),t))
            return (anchor+end*((depth-lower-upper-joint+d)*run),
                    y*(w+d-.018*run*t**3),z)
        uu=sorted(set(us+[-.998,-.982,-.947,-.774,-.533,-.34,-.133,.133,.34,.533,.774,.947,.982,.998]))
        ts=[0,.034,.076,.121,.168,.231,.309,.377,.407,.43,.449,.51,.592,.673,.74,.82,.9,.954,1]
        for t,u in pairs(ts):
            m=trim if u<=(.407 if work else .076) else paint
            strip([fascia(y,t) for y in uu],[fascia(y,u) for y in uu],m,-end)
        # Hermite bridge between the deck and the leading edge. Matching
        # sample positions along the join avoids the old faceted cap.
        def turn(y,t):
            a=deck(anchor,y)
            b=fascia(y,1)
            drop=a[2]-b[2]
            slope=(.41 if nose else .20)
            return (lerp(a[0],b[0],t),
                    lerp(a[1],b[1],t)+.014*y*(1-y*y)*sin(pi*t),
                    a[2]-drop*t*(slope+(1-slope)*t))
        for t,u in pairs([0,.18,.36,.56,.74,.89,1]):
            for i,j in pairs(uu):
                pts=list(dict.fromkeys([turn(i,t),turn(i,u),turn(j,u),turn(j,t)]))
                if len(pts)>2:poly(pts,[tuple(range(len(pts)))[::end]],paint)
        def badge_free_plate(y,t):
            # Blank North American plate, no lettering or registration.
            x,_,z=fascia(y,t,.006)
            h=.152
            box((x,0,z),(.017,.322,h+.014),trim)
            box((x+end*.011,0,z),(.012,.303,h),mat('blank plate','#BDBEB8',.39,.23))
            for s in [-1,1]:tube((x,s*.086,z+.056),(x+end*.019,s*.086,z+.056),.005,steel)
        def patch(section,m,d=.008):
            # Parametric stripe with optional taper.
            a=[fascia(y,t,d) for y,t,u in section]
            b=[fascia(y,u,d) for y,t,u in section]
            join(a,b,m,end*(1 if section[-1][0]>section[0][0] else -1))
        def mask(bottom,top,w0,w1):
            def grille(f,u,d):
                w=lerp(w0,w1,f)-.044*(2*f-1)**6
                rolled=(.009 if work else .018)*u*u
                return fascia(w*u,lerp(bottom,top,f)+rolled,d)
            for a,b in pairs([0,.069,.163,.32,.5,.68,.837,.931,1]):
                strip([grille(a,u,.009) for u in us],[grille(b,u,.009) for u in us],seam,-end)
            for j in (-1,1):
                line([grille(t,j,.012) for t in steps(12)],.006,trim)
            n=max(2,int((top-bottom)*16))
            for j in range(1,n):
                line([grille(j/n,u,.014) for u in us],.006,trim if j%2 else steel)
        if nose:
            mask(.106,.397,(.66,.583,.49,.51)[v],(.506,.493,.571,.492)[v])
            mask(*[(.67,.793,.36,.434),(.589,.821,.328,.473),
                   (.467,.796,.397,.526),(.536,.883,.594,.594)][v])
            line([fascia(u*(.396,.432,.482,.557)[v],(.793,.821,.796,.883)[v]+.016*u*u,.019) for u in us],.008,alloy if not work else trim)
            if van:badge_free_plate(0,.435)
        else:
            badge_free_plate(0,.65 if not van else .291)
            line([fascia(y,.404,.006) for y in us],.005,trim)
            if pickup or van:
                box((fascia(0,.846)[0]-.009,0,lerp(S,belt(rear),.846)),(.023,.237,.066),trim)
            if van:line([fascia(0,t,.005) for t in ts[9:]])
        for s in (-1,1):
            if nose:
                path=(
                  [(.394,.689,.78),(.501,.604,.809),(.659,.599,.846),(.761,.657,.883),(.89,.796,.931),(.965,.903,.974),(.995,.961,.983)],
                  [(.427,.641,.799),(.555,.592,.828),(.732,.606,.884),(.876,.738,.947),(.954,.844,.965),(.992,.967,.988)],
                  [(.491,.698,.786),(.631,.549,.799),(.837,.608,.864),(.946,.73,.928),(.995,.893,.943)],
                  [(.594,.553,.882),(.746,.542,.89),(.902,.555,.883),(.974,.619,.884),(.996,.691,.863)]
                )[v]
            elif van:
                # Single tall, narrow rear pillar lamp on a cargo body.
                line([fascia(.868*s,t,.005) for t in (.43,.61,.84,1)],.007,trim)
                continue
            elif work:
                path=[(.766,.506,.921),(.826,.478,.943),(.941,.502,.951),(.995,.567,.936)]
            else:
                path=[(.382,.694,.762),(.532,.634,.803),(.799,.619,.855),(.934,.669,.904),(.995,.76,.869)]
            def optics(t0,t1,m,d,first=0,last=None):
                patch([(s*y,lerp(a,b,t0),lerp(a,b,t1)) for y,a,b in path[first:last]],m,d)
            optics(0,1,seam,.009)
            optics(.07,.93,steel if nose else stop,.014)
            optics(.66,.85,lens if nose else red,.019)
            optics(.12,.595,steel if nose else stop,.018,1,4)
            optics(.14,.58,amber if nose else lens,.022,-3 if nose else 0,-1 if nose else 2)
            if nose:
                # Unequal swept reflector bowls under a common clear strip.
                # Follow the wrap so each facet has a different reflection.
                for y0,y1 in ([(.615,.75),(.761,.928)] if pickup else [(.555,.731),(.744,.869)]):
                    def optical(y,t,d):
                        for (u,h,k),(f,j,l) in pairs(path):
                            if u<=y<=f:
                                lo,hi=lerp(h,j,(y-u)/(f-u)),lerp(k,l,(y-u)/(f-u))
                                return fascia(s*y,lerp(lo,hi,t),d)
                    for t0,t1,h0,h1,m in ((.121,.189,.022,.026,trim),(.189,.345,.026,.037,lens),
                                        (.345,.521,.037,.029,alloy),(.521,.607,.029,.026,steel)):
                        for j,k in pairs(steps(5)):
                            a,b=lerp(y0,y1,j),lerp(y0,y1,k)
                            quad(optical(a,t0,h0),optical(b,t0,h0),optical(b,t1,h1),optical(a,t1,h1),m,s)
                    for f in (.16,.84):
                        y=lerp(y0,y1,f)
                        line([optical(y,.22,.031),optical(y,.37,.039),optical(y,.55,.033)],.002,lens)
                path2=[(.658,.171,.204),(.697,.129,.267),(.777,.135,.325),(.854,.189,.372),(.881,.256,.389),(.899,.33,.395)]
                patch([(s*y,a,b) for y,a,b in path2],trim,.012)
                if not work:line([fascia(y*s,.236,.019) for y in (.736,.784,.814,.859)],.009,lens)
            else:
                patch([(s*y,a,b) for y,a,b in [(.684,.237,.278),(.849,.239,.289),(.914,.257,.28)]],stop,.009)
                line([fascia(s*lerp(.62,.76,t),.447+.537*t,.007) for t in steps(8)])
    for s in (-1,1):
        line([deck(lerp(cowl,front,t),s*lerp(.879,.774,t)) for t in steps(12)],.003,trim)

    # Longitudinal roof stations: x, height of rain rail, half-width at
    # the rail, surface class of the band that follows the station.
    # 0 is paint, 1 rear light, 2 screen. One shell joins glass to the roof.
    controls=[
      [(-1.612,1.065,.739,1),(-1.338,1.157,.665,1),(-1.093,1.249,.626,1),
       (-.85,1.311,.608,0),(-.549,1.346,.595,0),(-.294,1.354,.594,0),
       (-.068,1.345,.606,0),(.136,1.313,.62,2),(.373,1.246,.644,2),
       (.726,1.103,.692,2),(1.117,.916,.769,0)],
      [(-1.889,1.078,.751,1),(-1.789,1.254,.684,1),(-1.646,1.328,.634,0),
       (-1.454,1.358,.616,0),(-1.022,1.382,.609,0),(-.561,1.394,.607,0),
       (-.187,1.378,.613,0),(.093,1.339,.629,2),(.375,1.242,.662,2),
       (.835,1.036,.724,2),(1.092,.913,.778,0)],
      [(-2.028,1.181,.808,0),(-1.996,1.541,.754,0),(-1.955,1.685,.717,0),
       (-1.88,1.724,.705,0),(-1.598,1.742,.699,0),(-.712,1.749,.69,0),
       (-.063,1.714,.695,0),(.202,1.661,.7,0),(.36,1.577,.705,2),
       (.66,1.385,.726,2),(1.05,1.153,.753,2),(1.332,1.009,.792,0)],
      [(-1.022,1.223,.797,1),(-.968,1.514,.733,1),(-.918,1.607,.694,0),
       (-.849,1.639,.677,0),(-.625,1.66,.66,0),(-.267,1.664,.659,0),
       (.144,1.646,.666,0),(.346,1.61,.679,0),(.469,1.551,.688,2),
       (.691,1.401,.722,2),(.933,1.219,.754,2),(1.127,1.097,.81,0)]
    ][v]
    def endrail(x):return x,belt(x),width(x,belt(x)),0
    controls=[endrail(back)]+controls+[endrail(cowl)]
    rails=list(curve(controls,3))
    def roof(p,u):
        x,z,w,k=p
        if x==cowl or x==back:return deck(x,u)
        extra=smooth((z-belt(x))/.184)
        # A large continuous radius turns the roof down into the glass.
        # Increase the bow in the middle of the front and rear screens.
        shift=(.129 if x>0 else -.077 if not work else -.024)*min(1,abs(x))*extra*(1-u*u)
        z+=.043*(1-u*u)+.038*(1-abs(u)**14)
        return (x+shift,u*w,z)
    for a,b in pairs(rails):
        code=a[3]
        for i,j in pairs(us):
            mat_id=paint if not code or abs(i+j)>1.887 else (trim if abs(i+j)>1.728 else glas)
            quad(roof(a,i),roof(b,i),roof(b,j),roof(a,j),mat_id)
        if code==2 and b[3]==0:
            for sign in [-1,1]:
                line([roof(a,sign*t) for t in (.034,.245,.46,.69,.851)],.009,trim)
        if code and impact and (end_hit==(1 if code==2 else -1) or not end_hit and code==2) and b[3]==0:
            a=controls[-3] if code==2 else controls[1]
            center=(side_hit*.455 if side_hit else rng.uniform(-.31,.31))
            def fracture(t,u):
                x,y,z=point(roof(a,u),roof(b,u),t)
                return x+(.005 if code==2 else -.005),y,z+.007
            for j in range(10):
                k=tau*j/10
                ps=[fracture(.36,center)]
                for i in range(1,6):
                    t=.36+.125*i*cos(k)+rng.uniform(-.042,.042)
                    u=center+.064*i*sin(k)+rng.uniform(-.022,.022)
                    if not(0<t<1 and abs(u)<.91):break
                    ps.append(fracture(t,u))
                line(ps,.003,alloy)

    # A curved reveal runs around the whole daylight opening. Both corners
    # of each window rise into the header, leaving solid A, B and C pillars.
    post=(-.263,-.28,.02,-.107)[v]
    tail=(-1.41,-1.59,-.021,-.851)[v]
    tip=(1.038,1.025,1.244,1.057)[v]
    from bisect import bisect_right
    railx=[p[0] for p in rails]
    def height_at(x):
        i=min(len(rails)-2,max(0,bisect_right(railx,x)-1))
        a,b=rails[i:i+2]
        t=(x-a[0])/(b[0]-a[0])
        return lerp(a[1],b[1],t),lerp(a[2],b[2],t)
    for s in (-1,1):
        def side(x,t,offset=0):
            h,w=height_at(x)
            z=belt(x)
            r=width(x,z)
            # Round both ends of the A-pillar section, with a narrow rubber lip.
            radius=min(.074,(h-z)*.187)
            y=lerp(r,w,t)+radius*(.216*sin(pi*t)+.74*t*(1-t**9))
            return (x,s*(y+offset),lerp(z,h,t))
        # Stations are driven by the roof curve plus additional samples around
        # corners of the seals. The edges of each pane share the same vertices.
        corners=[tail,tip]
        if not van:corners+=[post-.055,post+.055]
        if v==1:corners+=[-1.251,-1.211]
        samples=set(railx)
        for x in corners:
            for delta in (0,.012,.029,.062,.114,.176):
                for sign in (-1,1):
                    if back<x+sign*delta<cowl:samples.add(x+sign*delta)
        def support(x):
            t=max(0,min(1,(x-tail)/(tip-tail)))
            if x<=tail or x>=tip:return .48,.48
            # The rear corner sweeps upward, the front tapers into the mirror.
            rear_span=(.476,.314,.083,.151)[v]
            lead=(x-tail)/rear_span
            front=(tip-x)/(.187 if work else .224)
            kick=1-min(lead,1)
            curved=1-sqrt(max(0,1-kick*kick))
            lo=.066+.032*t+.39*curved+(.16*kick if not work else 0)
            hi=.914-.071*curved-.184*(1-min(front,1))**2
            corner=sqrt(max(0,1-(1-min(1,lead*2,front))**2))
            return lerp(.48,lo,corner),lerp(.48,hi,corner)
        def glass(x):
            if not tail<x<tip:return False
            if not van and abs(x-post)<.055:return False
            return v!=1 or not -1.251<x<-1.211
        def band(x):
            lo,hi=support(x)
            h=height_at(x)[0]-belt(x)
            seal=min((hi-lo)*.21,.018/max(.08,h))
            return [side(x,q) for q in (0,lo*.44,lo,lo+seal,(hi+lo)*.5,
                                         hi-seal,hi,hi+.51*(1-hi),hi+.852*(1-hi),1)]
        rows=sorted(samples)
        bands=[band(x) for x in rows]
        for j,(x,y) in enumerate(pairs(rows)):
            mid=(x+y)*.5
            for i,(a,b) in enumerate(pairs(bands[j])):
                finish=paint
                if tail<mid<tip and 2<=i<=5:
                    finish=seam
                    if glass(mid) and 3<=i<=4:
                        if power>.41 and side_hit in (0,s) and (not end_hit or end_hit*(mid-post)>0):continue
                        finish=glas
                pts=list(dict.fromkeys([a,bands[j+1][i],bands[j+1][i+1],b]))
                if len(pts)>2:poly(pts,[tuple(range(len(pts)))[::-s]],finish)
        for k in (2,6):
            line([row[k] for x,row in zip(rows,bands) if tail<=x<=tip],.006,trim)
        def shut(x,lo,hi,lean):
            line([door(x+lean*(1-t),lerp(lo,hi,t),s,.003) for t in steps(10)],.004)
        shut(post,S+.073,belt(post),.012)
        jamb=axles[1]-aR-.067
        line([door(lerp(jamb,tip-.047,smooth((t-.34)/.66)),lerp(S+.068,belt(tip),t),s,.004)
              for t in steps(14)],.0037)
        if not van:
            xx=(-1.34,-1.287,0,-.959)[v]
            if pickup:shut(xx,S+.08,belt(xx),.014)
            else:
                q=axles[0]+aR+.061
                line([door(lerp(q,xx,t**2.55),lerp(S+.075,belt(xx),t),s,.003) for t in steps(12)])
        if van:
            for x in (-1.764,-.151):
                line([side(x,t,.003) for t in (.018,.35,.62,.873)],.004,trim)
            for t in (.085,.873):
                line([side(lerp(-1.764,-.151,i),t,.003) for i in steps(16)],.004,trim)
            shut(-.151,S+.081,belt(-.151),.006)
            line([door(x,.775,s,.008) for x in (-1.895,-1.58,-1.195,-.938,-.804)],.014,trim)
        if work:
            for z in (S+.153,):
                line([door(lerp(axles[0]+aR+.01,axles[1]-aR-.01,t),z,s,.006) for t in steps(9)],.026,trim)
        for x in ([post+.157,-.302] if van else [post+.166,(-1.076,-1.026,0,-.783)[v]]):
            z=belt(x)-.139
            w=width(x,z)
            ball((x,s*w,z),(.101,.008,.031),trim,12,5)
            ball((x,s*(w+.018),z+.01),(.087,.018,.016),trim if work else paint,12,5)
        # Quarter panel corner trim ends at the sill, clear of the tyre.
        if work:
            for x,x2 in ((rear,axles[0]-aR),(axles[1]+aR,front)):
                base=[lerp(x,x2,t) for t in steps(5)]
                join([door(q,S+.008,s,.003) for q in base],
                     [door(q,S+.119,s,.005) for q in base],trim,-s)
        # Ordinary door mirrors mounted at the front quarter.
        x=cowl-(.365 if not pickup else .274)
        z=belt(x)+.09
        tube((x+.052,s*(W-.118),z-.038),(x,s*(W+.064),z),.026)
        # Flattened mirror housing with a rounded outboard corner and a
        # recessed reflective face, shared across the work and passenger trims.
        def mirror(q,t):
            k=cos(q)
            h=sin(q)
            return (x-.097+.142*t+.025*k, s*(W+.064+.117*k*(1-.62*t**2)),
                    z+.029+(.083 if work else .060)*h*(1-.64*t**2))
        for i,j in pairs(steps(16)):
            a,b=i*tau,j*tau
            for lo,hi in pairs([0,.13,.5,.815,1]):
                quad(mirror(a,lo),mirror(b,lo),mirror(b,hi),mirror(a,hi),
                     trim if work or lo==0 or sin((a+b)*.5)<-.22 else paint,s)
        for t,m in [(0,lens),(1,trim)]:
            poly([mirror(tau*j/16,t) for j in range(16)],[tuple(range(16))[::s*(1 if t else -1)]],m)
    if van:
        line([roof(a,0) for a in rails[:13]],.006)
        for s in (-1,1):
            # The vertical lamp follows the tilt of the rear pillar.
            def rear_light(u,t,d):
                return (-2.052+.044*t+.081*u*u-d,
                        s*(.69-.045*t+.136*u+d*u),
                        1.131+.464*t+.014*u)
            for i,j,m in [(0,.035,trim),(.035,.241,stop),(.241,.36,lens),
                          (.36,.61,red),(.61,.97,stop),(.97,1,trim)]:
                for a,b in pairs(steps(7)):
                    quad(rear_light(a,i,.007),rear_light(b,i,.007),
                         rear_light(b,j,.007),rear_light(a,j,.007),m,-s)
            for z in (1.19,1.49):
                box((-1.949,.807*s,z),(.041,.037,.062),trim)
    if v==1:
        line([roof(rails[j],0) for j in (3,4)],.011,trim)
        line([roof(rails[3],u) for u in (0,.23,.48,.68)],.012,trim)
        for a,b in pairs(us[1:-1]):
            def lip(u,t):
                x,y,z=roof(controls[3],u)
                return x-.108*t,y,z+.012*t
            quad(lip(a,1),lip(a,0),lip(b,0),lip(b,1),paint)
            line([lip(a,1),lip(b,1)],.012,stop if abs(a+b)<.74 else paint)
    if pickup:
        for s in (-1,1):
            line([deck(x,.936*s) for x in (rear,back)],.028,trim)
            line([door(back-.045,z,s,.002) for z in (S+.078,.64,.922,belt(back))],.005,seam)
        box((-1.011,0,1.641),(.026,.301,.044),stop)
    if not work:
        # Fuel filler door, rear defogger and a small roof aerial.
        line([door(-1.686+.078*cos(t*tau),.859+.078*sin(t*tau),-1,.003) for t in steps(16)],.003,trim)
        x=-.672 if v==0 else -1.197
        ball((x,0,height_at(x)[0]+.086),(.082,.034,.036),paint,12,5)
        for a,b in pairs(controls):
            if a[3]==1:
                for t in (.23,.51,.79):
                    line([point(roof(a,u),roof(b,u),t) for u in us[2:-2]],.0012,trim)
    # Front and rear seat backs, head restraints, dash and steering wheel.
    for row in ([.085] if van else [.117,-.721 if pickup else -.842]):
        for s in (-1,1):
            z=B+.011
            box((row,s*.411,z-.155),(.154,.463,.592),cloth,(0,-.163,0))
            ball((row-.064,s*.411,z+.182),(.087,.153,.109),cloth,10,6)
    box((cowl-.235,0,belt(cowl)-.031),(.43,1.46,.157),trim)
    for i in range(18):
        def rim_pt(j):
            a=tau*j/18
            return (cowl-.497-.074*sin(a),.405+.169*cos(a),B+.016+.146*sin(a))
        tube(rim_pt(i),rim_pt(i+1),.017,trim,5)

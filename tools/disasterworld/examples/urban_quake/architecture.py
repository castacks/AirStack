from math import pi,cos,sin
from random import Random
from district import damage_rng
import geo,quake,roofs,interiors,deck
from geo import ball,group,material,box,rod,frame,poly,light

# Exterior finish, metalwork, accent stripe. Paired programs have independent finishes.
colors=[
 ('#9f5038','#203a35','#f1d9a1'),('#31616a','#162f39','#a5c5c5'),
 ('#ddd0b8','#434337','#79512a'),('#b78a66','#2f3941','#dca958'),
 ('#c0aa80','#385746','#fff5db'),('#715246','#302e2e','#cc6d41'),
 ('#e5e1d9','#25565d','#59b8b6'),('#8b4132','#86392c','#ffdea5'),
 ('#713b30','#573229','#e2c09a'),('#435065','#262a3b','#c39759'),
 ('#bbad90','#284b41','#e9d9b0'),('#874e46','#533440','#dcb574'),
 ('#b6bdb2','#285356','#dfac59'),('#994934','#475853','#ffc676'),
 ('#9eb5ba','#344660','#dbc28f'),('#bc784e','#244338','#e8dbc7')]
stone='#e4dbca'

def finishes():
    material('dust','#998c7a',noise=.95,scale=14)
    material('terrazzo','#dbd6ca',rough=.42,noise=.64,scale=68)
    for j,(wall,metal,_) in enumerate(colors):
        i=j%8
        material('cladding'+str(j),wall,.33 if i==1 else .73,.42 if i==1 else 0,
                 .76,6,brick=1 if i in (0,4,7) or j in (11,13) else 2 if i in (2,3,6) else 0)
        material(metal,metal,.37,.35)
    for c in ('#bc926a','#b38a65','#d3ab7d','#cda478'):
        material(c,c,.47,0,.55,9)

def floors(s,l,tear=None):
    w=s.width/2
    with group(f'L{l+1:02} · Slab and finishes'):
        # split at stair void. Ground floor is inset in the street slab.
        spans=[(-w,w,-7,12.5),(-w,5.6,12.5,16.4),(9.4,w,12.5,16.4),(-w,w,16.4,17)] if l else [(-w,w,-7,17)]
        for x0,x1,y0,y1 in spans:
            if tear and y0==-7:
                tear.slab(x0,x1,y1,'terrazzo' if l<s.levels else '#717672')
                continue
            x,y=(x0+x1)/2,(y0+y1)/2
            box((x,y,-.131),(x1-x0,y1-y0,.25),'concrete')
            if l:box((x,y,-.255),(x1-x0-.015,y1-y0-.015,.01),'white')
            box((x,y,-.001),(x1-x0,y1-y0,.010),'terrazzo' if l<s.levels else '#717672')
        if l==s.levels:return
        if s.i in (0,2,3,4,7):
            rng=Random(l+s.index*77)
            for j in range(55):
                x=-w+.19
                while x<w-.20:
                    d=min(w-.19-x,rng.uniform(1.4,4.1))
                    if d>.01:
                        m=rng.choice(['#bc926a','#b38a65','#d3ab7d','#cda478'])
                        y=-6.66+j*.246
                        if not tear or y-.122>=tear.limit(x,x+d):
                            box((x+d/2,y,.006),(d-.003,.243,.004),m)
                    x+=d
        else:
            for j in range(-int(w)+1,int(w)):
                start=max(-6.805,tear.front(j)) if tear else -6.805
                box((j,(start+6.845)/2,.0045),(.006,6.845-start,.001),'#aaa69a')
            for j in range(-6,7):
                if tear and j<tear.limit(-w,w):continue
                box((0,j,.0045),(2*w-.43,.006,.001),'#aaa69a')

def balcony(w,metal,broken):
    with frame((0,0,0),(.18 if broken else 0,0,0)):
        box((0,-.62,-.06),(w,1.28,.18),'concrete')
        box((0,-1.23,.99),(w,.07,.068),metal)
        box((0,-1.23,.15),(w,.052,.044),metal)
        for j in range(19):
            x=(w-.07)*(j/18-.5)
            box((x,-1.23,.57),(.035,.048,.86),metal)
        for sg in (-1,1):
            box((sg*(w-.07)/2,-.62,.99),(.055,1.23,.063),metal)
            for j in range(6):
                box((sg*(w-.07)/2,-.195*j,.52),(.038,.04,.96),metal)

def opening(a,b,z0,z1,metal,door,curtain,damaged,rng):
    h=z1-z0;z=(z0+z1)/2;x=(a+b)/2
    for k in (a,b):box((k,.085,z),(.084,.156,h),metal)
    for t in (z0,z1):box((x,.085,t),(b-a,.154,.081),metal)
    cuts=2 if door or b-a<3 else 3
    for k in range(cuts):
        left=a+(b-a)*k/cuts
        right=a+(b-a)*(k+1)/cuts
        if not damaged or rng.random()<.18:
            # Single, un-tinted clear sheet behind the exterior stop.
            poly([(left,.11,z0),(right,.11,z0),(right,.11,z1),(left,.11,z1)],[(0,1,2,3)],'glass')
        else:
            quake.glazing(left,right,z0,z1,rng)
        if k:box((left,.059,z),(.059,.11,h),metal)
    if door:
        for sign in (-1,1):
            rod((sign*.124,-.047,.84),(sign*.124,-.047,1.47),.025,'brass')
            for t in (.87,1.44):rod((sign*.124,-.05,t),(sign*.124,.11,t),.021,'brass')
        box((0,.064,.117),(b-a,.095,.22),metal)
    else:
        box((x,.055,z1-(.53 if curtain else .66)),(b-a,.09,.045),metal)
        if not curtain:box((x,-.063,z0-.042),(b-a+.26,.26,.092),stone)

def elevation(s,l,side,g):
    damaged=g>=2
    i=s.i;W=s.width/2
    m='cladding'+str(s.index)
    _,metal,accent=colors[s.index]
    if s.index==13:m='millBrick'
    front=side==0;rear=side==2
    curtain=s.index in (1,5,9) and not rear
    width=s.width if side%2==0 else 23.52
    n=5 if side%2==0 else 6
    pitch=width/n
    rng=(damage_rng if g else Random)(1581*s.index+41*l+side)
    for j in range(n):
        x=(j-(n-1)*.5)*pitch
        if rear:x=4*(j-2)
        w=pitch if not rear else 4
        with frame((x,0,0)):
            lost=quake.failure(s,l,j,side,g)
            cracks=quake.cracks(s,l,j,side,g)
            if lost:
                quake.breach(w,s,l,j,side,g,m,metal,rng)
                continue
            door=l==0 and j==2 and (front or rear)
            shop=front and l==0 and not door
            terrace=front and s.index in (0,3,7,12) and l>0 and j in ((1,3) if s.index<8 else (0,2,4))
            glassw=1.93 if door else w-.32 if shop or curtain else 2.2 if rear else min(w-.75,2.54 if i in (3,5,6) else 2.04)
            sill=0 if door else .095 if terrace else .22 if shop or curtain else .81
            top=2.54 if door else 2.76 if rear else 2.68 if shop else 3.19 if curtain else 2.78
            pier=(w-glassw)/2
            for sg in (-1,1):
                box((sg*(w-pier)/2,.12,1.67),(pier,.24,3.34),m)
            if sill:box((0,.12,sill/2),(glassw,.24,sill),m)
            box((0,.12,(3.34+top)/2),(glassw,.24,3.34-top),m)
            box((0,-.025,3.468),(w,.06,.26),m)
            opening(-glassw/2,glassw/2,sill,top,metal,door,curtain,cracks and not door and g>=2,rng)
            if not rear:
                if curtain:
                    for sg in (-1,1):box((sg*(w*.5-.04),-.136,1.8),(.085,.33,3.6),metal)
                    box((0,-.095,3.39),(w,.2,.28),metal)
                    if s.index==5:
                        for t in range(4):
                            box((-glassw*.47+t*.21,-.17,1.77),(.064,.34,3.27),accent,(0,0,.32))
                elif i==2 or (i==6 and l==0):
                    for sg in (-1,1):
                        xx=sg*(w/2-.23)
                        box((xx,-.166,1.68),(.412,.38,3.36),stone)
                        box((xx,-.22,.19),(.46,.43,.38),'concrete')
                        box((xx,-.22,3.21),(.46,.47,.24),stone)
                        for dx in (-.115,0,.115):box((xx+dx,-.361,1.75),(.027,.025,2.7),'#ada18c')
                elif l:
                    box((0,-.056,top+.12),(glassw+.33,.21,.16),stone if i!=7 else '#693f32')
                    if i in (0,7):
                        for k in range(13):
                            box(((k-6)*.17,-.06,top+.115),(.153,.16,.213),'#ad6a4c' if k!=6 else stone,(0,(k-6)*.025,0))
                if terrace:balcony(min(3.1,w-.45),metal,cracks and g>=2)
                if i in (3,6) or l==0 or l==s.levels-1:
                    box((0,-.114,3.47),(w,.252,.144),stone if not curtain else metal)
                if l==s.levels-1 and not curtain:
                    box((0,-.18,3.57),(w,.38,.125),metal if i in (0,7) else stone)
                    if i in (0,2,7):
                        for k in range(10):box(((k-4.5)*w/10,-.156,3.31),(.16,.27,.21),stone)
            if cracks:
                for sg in (-1,1):
                    quake.fissure(sg*(glassw*.5+.04),top,.55,sg*.67,rng)
                    if sill>.45:quake.fissure(sg*(w/2-.16),.02,sill-.02,-sg*.5,rng)
            if shop and i in (0,4,7):
                with frame((0,-.05,2.89),(.31,.28 if cracks and g>=2 else 0,0)):
                    for k in range(11):
                        col=metal if k%2==0 or i==0 else stone
                        xx=(k-5)*(w-.24)/11
                        box((xx,-.64,0),((w-.24)/11,1.31,.058),col)
                        box((xx,-1.27,-.109),((w-.24)/11,.042,.18),col)
            if door and front:
                box((0,-.24,3.071),(w+.18,.53,.711),metal)
                if i not in (0,4,7):
                    box((0,-1.027,2.645),(w+.12,2.1,.102),metal)
                    for sg in (-1,1):
                        rod((sg*w*.385,-.1,3.57),(sg*w*.385,-1.95,2.67),.024,'steel')
                        box((sg*.76,-1.54,2.58),(.47,.06,.028),'warm')
                for sg in (-1,1):
                    box((sg*1.33,-.118,1.91),(.155,.227,.61),metal)
                    box((sg*1.33,-.236,1.91),(.117,.031,.47),'warm')
                light((0,-.66,2.51),58,1.3)
    if rear and W>10:
        for sg in (-1,1):
            box((sg*(W+10)/2,.12,1.8),(W-10,.24,3.6),m)
def detail(s,l,g):
    """Secondary typologies. Work relative to the primary front edge."""
    w=s.width/2
    with group('Street elevation · '+s.name):
        if s.index==9:
            # White precast wrapping ribbons with rounded outer corners.
            for level,thick,col,d in [(3.18,.42,'#e3e5da',1.07),(3.48,.13,'#c8d2ce',1.14),
                                      (3.0,.06,'#25353c',1.12)]:
                if g>=3 and 3<=l<=6:
                    lo,hi={3:(-7.2,2.4),4:(-7.2,7.2),5:(-2.4,7.2),6:(2.4,7.2)}[l]
                    for a,b in ((-w,lo),(hi,w)):
                        box(((a+b)/2,-7-d*.47,level),(b-a,d,thick),col)
                    with frame((lo,-7-d*.47,3.18),rot=(0,.39+.11*(l%3),-.21)):
                        box((1.84,0,level-3.18),(3.68,d,thick),col)
                else:box((0,-7-d*.47,level),(2*w,d,thick),col)
                for sign in (-1,1):
                    x=sign*w
                    rod((x,-7,level-thick/2),(x,-7,level+thick/2),d,col,24)
                    box((x+sign*d*.45,4.73,level),(d,23.49,thick),col)
            for k in range(29):
                if quake.failure(s,l,int(((k-14)*.84+w)*5/s.width),0,g):continue
                box(((k-14)*.84,-7.19,1.55),(.045,.33,2.89),'#35535a')
        elif s.index==5:
            # Braced steel frame outside the glazing, interrupted at failed points.
            for j in range(3):
                a=-w+j*2*w/3
                b=a+2*w/3
                if (l+j)%2:a,b=b,a
                if g>=3 and l==0 and j==0:
                    rod((a,-7.49,0),((a+b)*.5,-8.82,.52),.164,'#9d552e',8)
                    rod((b,-7.49,3.6),((a+b)*.5,-8.82,.52),.164,'#9d552e',8)
                elif l or j!=1:
                    rod((a,-7.49,0),(b,-7.49,3.6),.17,'#aa542f',8)
                    for x,z in ((a,0),(b,3.6)):
                        box((x,-7.51,z),(.48,.48,.57),'black')
            box((0,-7.41,3.51),(2*w,.62,.22),'#2b2e2d')
        elif s.index==12 and l:
            for j in range(5):
                x=(j-2)*s.width/5
                if quake.failure(s,l,j,0,g):continue
                box((x,-7.57,.24),(3.64,1.02,.41),'#c99870')
                for k in range(10):
                    ball((x-1.54+k*.347,-7.61,.54),(.27,.34,.26+.18*sin(k*3+l)),['#477648','#788938','#496333'][k%3],7,4)
        elif s.index==14 and not l:
            with frame((-7,-8.4,2.88),rot=(.047 if g>=3 else 0,.154 if g>=3 else 0,0)):
                box((7,0,0),(w+5,3.19,.27),'#268c8a')
            rod((-7,-9.59,0),(-7,-9.59,2.79),.125,'white')
            if g>=3:
                rod((7,-9.59,0),(5.98,-10.18,.44),.125,'white')
                rod((5.98,-10.18,.44),(6.81,-9.59,.59),.125,'white')
            else:rod((7,-9.59,0),(7,-9.59,2.79),.125,'white')
            for a,b in ((1.5,.46),(.46,1.5)):box((0,-7.27,5.1),(a,.44,b),'#36ad83')
            box((0,-7.136,5.1),(2.8,.2,2.8),'white')
        elif s.index==3 and l and (g<3 or l!=1):
            for sign in (-1,1):
                box((sign*(w+.35),1.6,-.09),(.96,17.24,.27),stone)
                for t in range(15):box((sign*(w+.78),-6.88+t*1.21,.47),(.048,.06,1),'black')
                box((sign*(w+.78),1.6,1),(.065,17.13,.09),'black')

def roofline(s,g):
    if s.index not in (7,8,15):return
    with group('Street roofs'):
        if s.index==7:
            for sign in (-1,1):
                box((0,-1.34+sign*5.78/2,2.27),(20.16,6.36,.24),'#46595c',(-sign*.407,0,0))
                for k in range(27):
                    box((-9.75+.75*k,-1.34+sign*2.89,2.39),(.053,6.36,.074),'#79908b',(-sign*.407,0,0))
                poly([(sign*9.95,-7.1,.19),(sign*9.95,4.49,.19),(sign*9.95,4.49,1.1),
                    (sign*9.95,-1.34,3.53),(sign*9.95,-7.1,1.1)],[(0,1,2,3,4)],'cladding7')
            for y in (-6.94,4.36):box((0,y,.58),(19.91,.22,1.16),'cladding7')
            for x in (-7.22,7.22):
                if g>=3 and x<0:
                    box((x,-1.44,1.92),(1.22,.91,3.84),'cladding7')
                    with frame((x,-3.18,3.25),rot=(1.17,0,.32)):
                        box((0,0,0),(1.22,.91,.8),'cladding7')
                        box((0,0,.45),(1.39,1.08,.18),stone)
                    continue
                box((x,-1.44,2.32),(1.22,.91,4.64),'cladding7')
                box((x,-1.44,4.67),(1.39,1.08,.18),stone)
        else:
            for j in range(3):
                x=(j-1)*s.width/3
                box((x+1.86,-1,1.06),(1.03,.89,2.12),'cladding0')
                box((x+1.86,-1,2.13),(1.22,1.02,.17),stone)
                for k in (-1,1):rod((x+1.86+k*.26,-1,2.21),(x+1.86+k*.26,-1,2.68),.18,'#944a33',10)

def building(s,g):
    import annex,towers,landmarks,brownstone
    from dataclasses import replace
    geo.start(s.block+' · '+s.name,s.origin,s.angle,quake.field(s,g) if g>=2 else None)
    row=s.index in (8,15)
    for l in range(s.levels):
        w,y=towers.plan(s,l)
        story=replace(s,width=2*w)
        hit=quake.affected(s,l,g)
        with frame((0,0,l*3.6)):
            tear=deck.scar(story,l,g)
            floors(story,l,tear)
            if row:brownstone.floor(s,l,g)
            with group(f'L{l+1:02} · Envelope'):
                for side,(x,y) in enumerate([(0,-7),(-w,5),(0,17),(w,5)]):
                    if not side:
                        if row:continue
                        if s.index in (2,4,13):
                            landmarks.front(s,l,g)
                            continue
                    with frame((x,y,0),(0,0,-side*pi/2)):elevation(story,l,side,g)
            detail(story,l,g)
            towers.layer(s,l,g)
            if not row:
                interiors.interior(s.i,l,hit,s.name if s.index>=8 else None,halfwidth=w,tear=tear)
                annex.annex(s.i,l,hit and g>=3,w)
        geo.flush()
    with frame((0,0,s.levels*3.6)):
        tear=deck.scar(story,s.levels,g)
        floors(story,s.levels,tear)
        roofs.roof(s.i,s.levels,g>=3 and s.index not in (5,11),halfwidth=w,mode=s.mode,parcel=s.index,tear=tear)
        towers.crown(s,g)
        if s.index in (2,4,13):landmarks.roof(s,g)
        roofline(s,g)
    with frame((0,10,0)):roofs.rear(s.i,s.levels,g>=3)
    if g:
        if g>=3 and s.index in (3,6,11):quake.crushed_supports(s)
        geo.warp=None
        quake.fallout(s,g,'millBrick' if s.index==13 else 'cladding'+str(s.index),colors[s.index][1])
    geo.flush()

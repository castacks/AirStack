"""Suburban services. The lot starts at the back of the public sidewalk.

Local +Y leads to the service yard. Vehicle access is a continuous side lane.
All lengths in metres. The lot seed fixes the tenant, colors and vehicles,
while the earthquake seed independently selects the point of failure.
"""
from math import pi, sin, cos
from random import Random
import fronts, roofs, streets, quake, interiors
import landscape as land
import street_props as props
from geo import box as b, frame, rod, poly
from district import damage_rng
from suburb_failure import describe, FRONT
import impact
from parcel_catalog import service

KINDS = ('market','clinic','diner','school','workshop')
INK = '#273239'
CREAM = '#e5d4b2'
PAINT = streets.PAINT
YELLOW = streets.YELLOW
PAVING = .114


def access_x(kind,w):
    return -w/2 + 5.5


def _car(x,y,z,a,color,model,collision=None):
    hit=impact.car_hit(collision)
    key=('car',color,model,hit)
    ob=land.place(land.template(key,streets.car,color,model,hit),x,y,z,a)
    impact.tag(ob,collision)


def _fitting(plan,kind,x,y,length,width,v=0):
    contact=impact.resolve(plan['sources'],x,y,0,length,width,
                           'bike' if kind=='rack' else kind)
    ob=props.place(kind,x,y,PAVING,variant=v,damaged=bool(contact))
    impact.tag(ob,contact)
    return contact


def _fallen_chair(x,y,angle,z=0):
    with frame((x,y,z+.253),(-pi/2,0,angle)):
        for s in (-1,1):
            for t in (-1,1):
                rod((s*.209,t*.204,0),(s*.17,t*.166,.444),.018,INK,6)
            rod((s*.16,.17,.428),(s*.16,.214,.887),.016,INK,6)
        b((0,0,.449),(.483,.464,.056),'oak')
        b((0,.201,.762),(.438,.053,.237),'oak',(-.064,0,0))


def _cart():
    # Four caster wheels and a tapered basket nest behind the leading cart.
    for sign in (-1,1):
        x=sign*.263
        for y in (-.362,.362):
            rod((x-.024,y,.076),(x+.024,y,.076),.076,'black',9)
            rod((x,y,.082),(x,y,.232),.013,'steel',5)
        rod((x,-.39,.23),(x,.39,.23),.02,'steel',6)
        rod((x,-.405,.21),(x,-.51,1.01),.02,'steel',6)
        for i in range(4):
            z=.468+i*.144
            rod((x,-.42,z),(x,.423+.032*i,z),.012,'steel',5)
        for i in range(7):
            y=-.414+i*.142
            rod((x,y,.47),(x,y+.062,.911),.009,'steel',5)
    for y,z in ((-.51,1.01),(-.42,.47),(.43,.47),(.522,.91)):
        rod((-.278,y,z),(.278,y,z),.026 if z>1 else .018,
            '#85392a' if z>1 else 'steel',7)


def _cart_return(x,y):
    for s in (-1,1):
        a=x+.918*s
        for v in (-1.93,1.93):
            rod((a,y+v,.01),(a,y+v,1.12),.052,YELLOW,9)
        for z in (.34,.83):
            rod((a,y-1.93,z),(a,y+1.93,z),.046,'steel',8)
    for j in range(5):land.fixture(_cart,x,y-.68+j*.356,0,.016)


def _parking(kind,seed,grade,w,d,plan):
    rng = Random(f'parking/{kind}/{seed}')
    damage = damage_rng(f'parking/{seed}')
    # Continuous turf margins, a cross aisle between the two parking rows
    # and a parallel lane for bin collection that stays clear of parked cars.
    left=access_x(kind,w)
    b((0,d/2,.002),(w-.02,d-.02,.004),'turf')
    b((left,(d-1)/2,.005),(6.2,d-1,.009),'service')
    b((3.1,(FRONT+1.9)/2,.006),(w-11,FRONT-1.9,.01),'tarmac')
    b((3.1,(FRONT+19.4)/2,.057),(w-11,FRONT-19.4,.114),'park paving')
    for j in range(1,int((w-11)/2.3)):
        b((left+3.1+2.3*j,FRONT-1.7,.115),(.016,3.4,.002),'#77746c')
    b((2,9.7,.011),(2.26,19.4,.006),'park paving')
    for y in (8.1+j*.61 for j in range(11)):
        b((2,y,.017),(2.23,.29,.004),PAINT)
    with frame((2,19.4,.013)):
        b((0,.59,.047),(2.3,1.22,.025),'concrete',(.085,0,0))
        b((0,1.23,.103),(2.14,.32,.019),'#c58138')
    for x in (.69,3.31):
        _fitting(plan,'bollard',x,19.94,.29,.29)
    if kind=='school':
        for x in (-10.8,13.9):
            b((x,19.404,.083),(19,.077,.094),YELLOW)
        for j in range(10):
            b((5.6+j*.82,16.4,.015),(.38,4.5,.006),PAINT,(0,0,-.26))
    if kind=='workshop':
        for s in (-1,1):
            # Flush apron connecting service bays with the circulation aisle.
            lane=(w-14.4)/2-2.54
            x=2+s*(2.54+lane/2)
            b((x,18.78,.054),(lane,1.26,.023),'concrete',(.084,0,0))
            for j in range(3):
                b((2+s*(2.54+lane*j/2),16.21,.015),(.093,3.87,.004),YELLOW)
    # 2.8 m stalls. A van access aisle alongside the pedestrian route is hatched.
    for sign,start,end in [(-1,.86,left+3.1),(1,3.14,w/2-2.4)]:
        n=int(abs(end-start)/2.8)
        for row,y in enumerate((5.25,16.8)):
            if row and kind in ('school','workshop'):continue
            for j in range(n+1):
                x=start+sign*j*2.8
                b((x,y,.015),(.08,5.1,.005),PAINT)
                if j==n:break
                x+=sign*1.4
                if kind=='market' and not row and sign==-1 and j==3:
                    _cart_return(x,y)
                    continue
                if row and sign==1 and not j:
                    for i in range(8):
                        b((x,y-1.8+i*.5,.016),(2.83,.108,.006),PAINT,(0,0,.31))
                    continue
                if row and sign==1 and j==1:
                    b((x,y,.014),(2.66,5,.004),'#3b637b')
                curb=y+(1 if row else -1)*2.14
                b((x,curb,.082),(1.81,.18,.14),'concrete')
                for t in (-.6,.6):b((x+t,curb,.155),(.29,.18,.008),YELLOW)
                if rng.random()<(.37 if kind=='workshop' else .63):
                    angle=rng.choice((-1,1))*pi/2+rng.uniform(-.047,.047)
                    cx=x+rng.uniform(-.07,.07)
                    cy=y+(.103 if not row else -.103)
                    finish,model=rng.choice(streets.AUTO),rng.choice((0,1,1,2))
                    collision=impact.resolve(plan['sources'],cx,cy,angle,*streets.FLEET[model].footprint,'car')
                    _car(cx,cy,.015,angle,finish,model,collision)
    for x in (left-1.87,w/2-1.28):
        land.fixture(streets.lamp,x,10.6,pi/2 if x<0 else -pi/2,.01,False)
    # Shade trees and perennial strips leave a view triangle at the driveway.
    for j in range(2,int((w-7)/10)+1):
        x=-w/2+j*10
        if abs(x-2)<2.6:continue
        land.bed(x,1.21,3.8,1.41,j,.005)
        land.tree(x,1.2,rng.randrange(10),rng.uniform(.47,.63),.23)
    for x in (-w/2+1.22,w/2-1.18):
        for y in range(6,int(d)-3,12):
            land.tree(x,y,rng.randrange(10),rng.uniform(.48,.68),.005)
    if grade:
        streets.fissure(damage,left-.9,9.9,damage.uniform(-.54,.57),2.7*grade,.025)
    if kind in ('market','clinic'):
        _fitting(plan,'charger',8.9,19.85,.62,.43,1)
    if kind=='workshop':
        _fitting(plan,'recycle',.17,21.28,1.2,.54)
        for j in range(3):
            for h in range(2+j):
                rod((w/2-3.69,20.1+.83*j,.114+h*.24),
                    (w/2-3.69,20.1+.83*j,.349+h*.24),.327,'tyre',16)
    else:
        _fitting(plan,'rack',-5.3,20.34,1.88,.66)
        _fitting(plan,'recycle',-1.31,21.28,1.2,.54)
    if kind=='diner':
        for x in (7.3,10.8):
            collision=impact.resolve(plan['sources'],x,21,0,1.5,2.33,'table')
            if collision:
                # The table top and chairs separate from a bent standard.
                with frame((x,20.8,.46),(1.12,-.19,.22)):
                    rod((0,0,0),(0,0,.75),.064,INK)
                    rod((0,0,.75),(0,0,.85),.59,'slats',18)
                _fallen_chair(x-.7,21.4,.6,PAVING)
            else:
                with frame((x,21,.048)):land.table(0,0,x>10)
    elif kind!='workshop':
        collision=impact.resolve(plan['sources'],6.75,21.77,0,1.92,.62,'bench')
        ob=land.place(land.template(('bench',()),streets.bench),6.75,21.77,.114)
        if collision:
            ob.rotation_euler.x=1.32
            ob.rotation_euler.z=-.37
            ob.location.z=.428
        impact.tag(ob,collision)
    # Open-front three-sided trash enclosure along the side lane.
    y=FRONT+4
    b((left-2.06,y,.022),(2.03,4.96,.037),'concrete')
    for s in (-1,1):
        b((left-2.06,y+s*2.42,.86),(2,.15,1.65),'cast2')
        land.fixture(streets.dumpster,left-2.01,y+s*1.16,pi/2,.041,s==1)
    b((left-3.03,y,.86),(.16,4.85,1.65),'cast2')


def _fixtures(kind,variant,fallen):
    """A compact furniture cluster. Share repeats across floors and tenants."""
    accent=fronts.ACCENTS[variant]
    r=Random(129+variant)
    if kind=='diner':
        for sign in (-1,1):
            with frame((sign*.88,0,0),(0,0,-sign*pi/2)):
                b((0,0,.198),(1.73,.59,.38),'walnut')
                interiors.padded((0,0,.451),(1.79,.627,.159),accent)
                interiors.padded((0,.261,.82),(1.79,.181,.93),accent,(-.08,0,0))
                b((0,.14,.926),(1.78,.084,.05),CREAM)
        rod((0,0,0),(0,0,.751),.077,'steel')
        b((0,0,.76),(.91,1.49,.067),'oak')
        for y in (-.49,.49):
            rod((0,y,.797),(0,y,.821),.13,'white',12)
        for s in (-1,1):rod((.31*s,.56,.796),(.31*s,.56,.952),.044,'steel',8)
    elif kind=='market':
        with frame((0,-.34 if fallen else 0,0),(1.542 if fallen else 0,0,0)):
            with frame((0,.35 if fallen else 0,0)):
                for x in (-1.48,0,1.48):
                    b((x,0,.97),(.057,.61,1.94),INK)
                b((0,.24,.95),(2.98,.085,1.9),'#7d8083')
                for j in range(5):
                    z=.13+j*.395
                    b((0,0,z),(3.03,.63,.041),'steel')
                    b((0,-.32,z+.012),(3.06,.04,.053),CREAM)
                    for k in range(12):
                        if k in (0,5,9) and fallen:continue
                        h=r.uniform(.194,.342)
                        b(((k-5.5)*.235,-.091,z+h/2+.025),(.213,.271,h),
                          r.choice(interiors.bindings))
        if fallen:
            for j in range(12):
                b((r.uniform(-1.7,1.7),r.uniform(-3.3,-2.44),.118),
                  (.217,.272,.219),r.choice(interiors.bindings),(0,.08,j))
    elif kind=='workshop':
        for sign in (-1,1):
            b((1.53*sign,0,1.62),(.31,.42,3.24),accent)
            b((1.53*sign,0,.073),(.57,.73,.146),'steel')
            for s in (-1,1):
                rod((sign*1.52,0,.48),(sign*.783,s*1.08,.48),.091,YELLOW,6)
        _car(0,0,.704,pi/2,streets.AUTO[variant],0)
    else:
        school=kind=='school'
        for j in range(2 if school else 1):
            y=1.55*j
            with frame((0,y,0)):
                interiors.desk(0,0,1.58,.721)
                if not school:interiors.screen(0,-.06,.77,pi,fallen)
                with frame((.31 if fallen else 0,.73,.287 if fallen else 0),
                           (-pi/2 if fallen else 0,0,.13 if fallen else -.067)):
                    for s in (-1,1):
                        for t in (-1,1):
                            rod((s*.209,t*.204,0),(s*.17,t*.166,.438),.018,INK,6)
                    interiors.padded((0,0,.439),(.473,.503,.05),accent)
                    b((0,.211,.652),(.461,.062,.408),accent,(-.144,0,0))


def _room(kind,variant,hit,span,level,depth,cut,ceiling,above,seed):
    part=land.template(('tenant',kind,variant,hit),_fixtures,kind,variant,hit)
    y={'market':4.36,'workshop':4.31,'clinic':2.7,'diner':1.59,'school':1.65}[kind]
    if not cut:land.place(part,0,y)
    if kind in ('clinic','school','market') and depth>10:
        land.place(land.template(('tenant',kind,variant,False),_fixtures,kind,variant,False),0,y+4.1)
    if kind=='school':
        b((0,7.93,1.68),(span-.63,.067,1.23),'#244638')
        b((0,7.877,1.07),(span-.62,.12,.052),'steel')
    if kind in ('clinic','school'):
        b((0,8.061,1.78),(span,.161,3.56),'plaster')
    # The supporting deck can differ from the floor under the furniture.
    # Omit fittings whose anchors can fall inside its jagged missing edge.
    lighting=damage_rng(seed)
    if kind=='diner' and 1.58-.11>above*1.19:
        tilt=lighting.choice((-1,1))*lighting.uniform(.2,.53) if hit else 0
        interiors.pendant(0,1.58,ceiling,2.18,fronts.ACCENTS[variant],
                          'white' if hit else 'warm',tilt,True)
    if kind!='workshop' and 4.3-.29>above*1.19:
        tilt=lighting.uniform(.19,.62) if hit else 0
        interiors.strip_light(0,4.3,ceiling,1.27,.57,.083,
                              'white' if hit else 'cool',tilt)


def _breach(span,height,mat,r,left=True,right=True,cut=0):
    """Torn edge piers give way to a shared opening, with no floating lintel."""
    for sign,edge in ((-1,left),(1,right)):
        x=span*.5*sign
        h=0
        stop=height if edge else r.uniform(.12,1.28)
        lean=r.uniform(-.22,.31)
        while h<stop-.04:
            w=r.uniform(.112,.35)+.48*(1-h/height)**1.7
            dz=min(stop-h,r.uniform(.107,.301))
            b((x-sign*w*.5+.1*lean*h,.12,h+.5*dz),(w,.243,dz),mat,(.031,.013,.014))
            if r.random()<.31:
                rod((x,.141,h),(x-sign*r.uniform(.37,.88),.113,h-.17),.018,'steel',5)
            h+=dz
        if not edge:
            for i in range(3):
                u=x-sign*(.143+i*.071)
                rod((u,.17,h-.186),(u+lean*i,.05,h+r.uniform(.18,.87)),.015,'steel',6)
        else:
            # A sliver of twisted aluminium frame still attached to a pier.
            base=r.uniform(.37,1.23)
            rod((x,.07,base),(x-sign*.72,-.57,base+.73),.037,INK,5)
    if not cut:
        for j in range(r.randint(3,6)):
            x=r.uniform(-span*.445,span*.445)
            rod((x,.11,height-.18),(x+r.uniform(-.19,.21),r.uniform(-.37,.22),
                height-r.uniform(.26,.93)),r.uniform(.011,.031),'steel',6)


def _rubble(fan,span,mat,r):
    """A broad support pile and sparse fragment trail along the same impact fan."""
    reach=fan['reach']
    radius=fan['width']/2
    severe=fan['grade']==2
    brick=fan['mass']=='brick'
    metal=fan['mass']=='metal'
    glass=fan['mass']=='glass'
    masonry=('#854a37','#93573a','#69372e','#bd7252','#8e5344')
    if brick:palette=masonry+('dust','concrete','mortar chips')
    elif metal:palette=(mat,'zinc','steel','mortar chips')
    elif glass:palette=('#829292','#6a807c','#a7b8b3')
    else:palette=('concrete','mortar chips','cast0','dust','#766f64')
    peak=r.uniform(.87,1.43) if severe else (.025 if glass else .16)
    if metal:peak*=.59
    drift=fan['drift']
    def point(x,t):
        return x*cos(drift)+t*sin(drift),x*sin(drift)-t*cos(drift)
    def base(y):
        # The public apron is 104 mm higher than the parking lot.
        return -.104 if y<19.4-FRONT else 0.
    # Samples share the same irregular height field as the underlying mound.
    cap=min(reach*.79,4.33)
    def ground(x,t):
        side=(x+.21*sin(t*2.14))/radius
        ridge=max(0,1-(side*.94)**2-((t-.78)/(cap-.42))**2)
        return peak*ridge**1.77*(.88+.16*cos(2*x+1.13*t)+.117*sin(6.84*t-1.4*x))
    if severe:
        rows=17
        cols=18
        vs=[]
        faces=[]
        for i in range(rows):
            t=-1.35+(cap+2.2)*i/(rows-1)
            for j in range(cols):
                x=1.19*radius*(2*j/(cols-1)-1)
                a,bp=point(x,t)
                h=ground(x,t)
                if i in (0,rows-1) or j in (0,cols-1):h=0
                vs.append((a,bp,base(bp)+h-.032))
                if i and j:
                    m=i*cols+j
                    faces.extend([(m-cols-1,m-1,m),(m-cols-1,m,m-cols)])
        poly(vs,faces,'mortar chips')
    for j in range((225 if brick else 151) if severe else 31):
        t=r.triangular(-.65,reach*.83,.48) if j%4 else r.uniform(.22,reach)
        x=r.uniform(-1,1)*(.96*radius+.14*t)
        a,y=point(x,t)
        h=ground(x,t)
        rad=r.uniform(.062,.33)*(1-.62*max(0,t/reach))*(1 if severe else .61)
        rot=(r.uniform(-.49,.49),r.uniform(-.44,.44),r.random()*pi)
        m=r.choice(palette)
        z=base(y)+h
        if brick and j%3:
            b((a,y,z+.041),(.221,.104,.084),m,rot)
        else:
            height=rad*(.061 if glass else .53)
            quake.shard(a,y,z+.36*height,rad*1.73,rad,height,m,r,rot)
    if not severe:return
    # Broken spandrels rest at the toe, with steel rods still bundled in them.
    for j in range(4):
        x=r.uniform(-.68,.68)*radius
        t=r.uniform(1.27,cap)
        u,v=point(x,t)
        with frame((u,v,base(v)+ground(x,t)+.068),
                   (r.uniform(-.19,.25),r.uniform(-.38,.35),r.uniform(-1.5,1.5))):
            a=r.uniform(.893,2.21)
            if metal:
                for i in range(5):
                    b((0,(i-2)*.145,.01), (a,.15,.038),mat,(.1,i*.025,.02))
            else:
                quake.shard(0,0,0,a,r.uniform(.39,1.02),.231,mat if j%2 else 'concrete',r)
                for i in range(3):
                    rod((-.18,.092*i,.012),(a*.68,.078*i,.057),.019,'steel',6)


def _deck(span,cut,m,r):
    """The floor or roof ends at an irregular shear fracture with exposed mesh."""
    if not cut:
        b((0,2.32,-.11),(span,4.64,.22),m)
        return
    # Short, independent runs of spalling avoid a rectangular cut edge.
    peaks=[max(.15,min(4.55,cut*r.uniform(.65,1.19))) for _ in range(13)]
    for j,(a,c) in enumerate(zip(peaks,peaks[1:])):
        x=span*(j/12-.5)
        y=x+span/12
        ring=[(x,a),(y,c),(y,4.64),(x,4.64)]
        poly([(u,v,z) for z in (-.22,0) for u,v in ring],
             [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(3,0,4,7)],m)
        if j%3:
            elbow=(x+r.uniform(-.14,.14),a-.364,-.249)
            rod((x,a+.072,-.131),elbow,.015,'steel',6)
            rod(elbow,(x-.058,a-.719,-r.uniform(.46,1.04)),.015,'steel',6)
        b((x,a,-.174),(.149,.117,.109),'concrete',(.14,.09,1.1*j))
    if cut>2.1:
        # The back end bears on the remaining deck. The failed edge drops.
        with frame((0,max(peaks)+.085,-.13),(r.uniform(.72,1.22),.042,r.uniform(-.12,.14))):
            run=min(2.67,cut*.89)
            quake.shard(0,-run*.5,0,span*.83,run,.209,'concrete',r)
            for x in (-.74,.63):
                rod((x,.18,.011),(x,-run-.21,-.26),.019,'steel',6)
            for j in range(4):
                b(((.21*j-.303)*span,-run*.924,.013),(.181,.32,.136),'mortar chips',(.16,.15,.36*j))
            for j in (-1,1):
                rod((.27*j*span,-run*.68,.119),(.33*j*span,-run*1.21,.029),.017,'steel',5)


def _service_door(span,height,j,focus,accent,r,dent=None):
    width=min(4.36,span-.68)
    open_height=3.59 if j==1 else (.74 if focus else 0)
    for sign in (-1,1):
        x=sign*(width+span)/4
        b((x,.14,height/2),((span-width)*.5,.28,height),'cast1')
        b((sign*width*.5,-.054,2.21),(.104,.14,4.42),INK)
        rod((x,-.43,.002),(x,-.43,1.027),.076,YELLOW,8)
    b((0,.14,(height+4.42)/2),(width,.28,height-4.42),'panel4')
    b((0,-.085,4.42),(width+.42,.34,.24),accent)
    for i in range(12):
        z=4.198-i*.363
        if z<open_height:continue
        if i==6:
            with frame((0,0,z-.16)):
                fronts.opening(width,.002,.319,INK,5,1,broken=r if focus else None)
        else:
            b((0,.064,z),(width,.086,.352),'panel2')
            for s in (-1,1):
                b((0,.013,z+s*.073),(width,.019,.027),'steel')
    # Vertical seams in ribbed upper siding.
    for j in range(1,15):
        x=(j/15-.5)*span
        if dent and abs(j-dent)<=1:
            # One impact buckles neighboring ribs, with both ends attached.
            z=(height+4.49)/2
            out=-.27+.11*abs(j-dent)
            for top in (4.49,height):
                rod((x,-.021,top),(x,out,z),.027,'zinc',5)
        else:
            b((x,-.021,(height+4.49)/2),(.038,.047,height-4.49),'zinc')


def _bay(kind,j,level,span,h,mat,accent,door,damage,r,shade,hairline=None):
    """One façade module. The unbroken historic finish stays beneath the trim."""
    if kind=='workshop' and not door:
        _service_door(span,h,j,damage,accent,r,hairline.randint(3,12) if hairline else None)
        return
    low,high={
        'market':(.26,3.14),'school':(.906,2.98),'clinic':(.714,3.12),
        'diner':(.563,2.71),'workshop':(.88,2.94)
    }[kind]
    width=span-({'market':.45,'diner':.217,'clinic':.685,'school':.89,
                 'workshop':.867}[kind])
    if door:low=0
    frame_mat='steel' if kind=='diner' else INK
    band='cast1' if kind=='clinic' else mat
    b((0,.125,(h+high)/2),(span,.25,h-high),band)
    if low:
        b((0,.125,low/2),(width,.25,low),mat)
        b((0,-.022,low-.043),(width+.143,.348,.083),'zinc')
    for s in (-1,1):
        b((s*(width+span)*.25,.134,high/2),((span-width)*.5,.276,high),mat)
    if door:
        clear=1.97
        fronts.opening(clear,0,high,frame_mat,2,2,True,r if damage else None)
        for s in (-1,1):
            with frame((s*(width+clear)/4,0,0)):
                fronts.opening((width-clear)/2,.03,high,frame_mat,1,2)
        if kind!='market':
            for s in (-1,1):
                b((s*(span/2-.11),-.131,1.65),(.148,.237,.42),INK)
                b((s*(span/2-.11),-.253,1.65),(.102,.023,.33),'warm')
    else:
        fronts.opening(width,low,high,frame_mat,max(2,round(width/1.28)),2,
                       broken=r if damage else None,shade=shade)
    if kind=='market':
        with frame((0,0,.432)):fronts.awning(span-.09,accent,j%4==1,r if damage else None)
        b((0,-.11,4.14),(span,.256,.132),CREAM)
        b((0,-.13,3.72),(span,.311,.076),INK)
    elif kind=='diner':
        with frame((0,-.01,2.96),(.49 if damage else -.075,0,0)):
            b((0,-.72,0),(span,1.69,.313),accent)
            for t in (-1,1):b((0,-1.591,t*.13),(span,.077,.054),'steel')
        if not door:
            for i in range(6):b((0,-.04,.073+i*.075),(width,.049,.057),'steel')
    elif kind=='clinic':
        for i in range(3):
            b((-span*.5-.016+i*.159,-.185,1.92),(.076,.461,3.84),accent,(0,0,.157))
        b((0,-.195,3.18),(span,.51,.10),'panel5')
    elif kind=='school':
        b((-span*.5+.17,-.112,1.874),(.32,.27,3.748),mat)
        b((0,-.088,3.26),(span,.21,.132),CREAM)
    if hairline:
        side=hairline.choice((-1,1))
        # Follow the lintel above the retained glazing and projecting trim.
        z={'clinic':3.28,'school':3.37,'market':3.79,'diner':3.18}[kind]
        quake.fissure(-side*span*.17,z,min(.43,h-z-.04,.25 if kind=='market' else .43),
                      side*1.23,hairline)
        if low>.66:
            quake.fissure(side*width*.34,.08,low-.23,-side*.85,hairline)
    if damage:
        quake.fissure(-.65,high+.047,min(.88,h-high-.08),.53,r)
        if low>.21:
            quake.fissure(-.5*width+.18,.044,low-.08,1.43,r)
        if kind in ('school','clinic'):
            for z in (high+.15,high+.48):
                b((r.uniform(-span*.45,span*.45),-.019,z),(.192,.065,.096),'dust',(.11,.43,.32))


def _porch(kind,span,h,accent,loss,side,r):
    if loss==2:
        # The portal fails with its bearing piers. The unsupported end
        # of the canopy and its soffit come down onto the same debris fan.
        half=span*.707
        if kind in ('school','clinic'):
            low=r.uniform(.52,1.08)
            high=r.uniform(2.14,2.91)
            with frame((0,-1.58,(high+low)/2),(.137,side*(high-low)/(2*half+.73),side*.07)):
                pitch=(2*half+.84)/14
                for j in range(14):
                    x=(j-6.5)*pitch
                    buckle=r.uniform(-.031,.033)
                    length=3.18-(r.uniform(.02,.66) if j in (4,5,11) else 0)
                    with frame((x,(3.18-length)/2,buckle),(buckle,0,0)):
                        b((0,0,0),(pitch-.013,length,.268),accent)
                        b((pitch/2,0,.104),(.031,length,.098),'zinc')
                        b((0,0,-.15),(pitch-.014,length,.047),'slats')
                    for _ in range(r.randrange(4)):
                        a=x+r.uniform(-.15,.15)
                        y=r.uniform(-1.,1.)
                        q=r.uniform(.057,.22)
                        quake.shard(a,y,.19+buckle,q*1.74,q,.109,r.choice(('dust','brick2','concrete')),r)
                for i in range(5):
                    b(((i-2)*half*.45,-1.57,-.18),(.081,.273,.207),'steel')
                rod((0,-1.57,-.21),(half*.91,-2.04,-.54),.043,'steel',7)
            for s,z in ((side,low),(-side,high)):
                x=s*half
                rod((x,-2.61,0),(x,-2.61,.55),.19,'concrete',10)
                rod((x,-2.61,.55),(x+s*.27,-3.21,z-.11),.11,INK,9)
        elif kind=='market':
            with frame((0,-1.91,.721),(-1.16,.24,side*.27)):
                b((0,0,0),(span,1.013,1.66),'cast0')
                b((0,-.17,.855),(span+.69,1.427,.138),'zinc')
        return
    if kind in ('school','clinic'):
        half=span*.707
        b((0,-1.43,3.374),(2*half+.84,3.243,.29),accent,(loss*.022,loss*.022*side,0))
        b((0,-1.43,3.214),(2*half+.71,3.102,.047),'slats')
        for s in (-1,1):
            rod((s*half,-2.6,0),(s*half,-2.6,3.214),.122,INK,10)
            rod((s*half,-2.6,0),(s*half,-2.6,.68),.19,'concrete',10)
            rod((s*half,-2.6,2.46),(s*half,-1.33,3.26),.067,INK,8)
            b((s*1.16,-1.44,3.179),(.82,.268,.066),'warm')
            b((s*(span*.5+.384),-.35,h*.5),(.843,.866,h+.42),
              'brick1' if kind=='school' else 'cast1')
        for j in range(6):
            b((0,-.124,h-.95+j*.17),(span,.33,.055),accent)
    if kind=='market':
        # Stepped signless entry tower and masonry piers.
        for s in (-1,1):
            b((s*span*.53,-.43,3),(.56,1.07,6.0),'brick5')
            b((s*span*.53,-.46,.543),(.74,1.14,1.089),'cast1')
            b((s*span*.53,-.43,6.017),(.69,1.167,.101),'zinc')
        b((0,-.387,4.897),(span,1.013,1.66),'cast0')
        b((0,-.489,5.752),(span+.69,1.427,.138),accent)
        for j in range(8):
            b((0,-.934,4.71+j*.071),(span*.606,.117,.039),'zinc')


def _roof(kind,width,depth,h,span,plan,mat,accent,r):
    back=depth-4.64
    b((0,4.64+back/2,-.11),(width,back,.22),'roof membrane')
    n=round(width/span)
    for j in range(n):
        x=(j-(n-1)/2)*span
        with frame((x,0,0)):
            _deck(span,plan['roof_cut'][j],'roof membrane',r)
        state=plan['parapet'][j]
        if state==2:continue
        if state:
            stop=r.uniform(.13,.71)
            for i in range(9):
                z=max(.055,.56-abs(i-2)*stop*r.uniform(.09,.68))
                b((x+span*(i-4)/9,.117,z/2), (span/9,.22,z),mat)
            b((x-.13*span,.094,.536-stop*.12),(span*.66,.317,.061),'zinc',(.024,stop*.27,-.161))
        else:
            b((x,.116,.281),(span,.219,.562),mat)
            b((x,.103,.566),(span,.341,.056),'zinc')
        if kind=='diner':b((x,-.121,.112),(span,.531,.214),accent)
    for side in (-1,1):
        b((side*(width/2-.116),depth/2,.281),(.226,depth,.562),mat)
        b((side*(width/2-.116),depth/2,.579),(.334,depth,.053),'zinc')
    b((0,depth-.109,.28),(width,.219,.561),mat)
    b((0,depth-.112,.579),(width,.342,.054),'zinc')
    damaged=plan.get('failed_roof_bays',[plan['focus']] if plan['grade']==2 else [])
    for j in range(max(1,int(width/13))):
        x=-width/2+(j+.5)*width/max(1,int(width/13))
        hit=any(abs(x-(bay-n//2)*span)<span*1.4 for bay in damaged)
        land.fixture(roofs.rooftop_unit,x,depth*.61,0,.001,0,0,0,hit)
        rod((x,depth*.61,.104),(x,depth-.22,.104),.045,'zinc',6)
        rod((x,depth-.22,.104),(x,depth-.22,.603),.045,'zinc',6)
    if kind in ('clinic','school'):
        with frame((-width/2+1.63,depth*.763,0)):
            roofs.solar(1,int((width-4)/1.19))


def _back(kind,width,depth,h,levels,mat,r):
    for sign in (-1,1):
        x=sign*(width/2-.115)
        bays=max(2,int(depth/4.15))
        spacing=depth/bays
        for i in range(bays):
            y=(i+.5)*spacing
            for level in range(levels):
                with frame((x+sign*.115,y,level*h),(0,0,sign*pi/2)):
                    if kind in ('workshop','market') or i>=bays-1:
                        b((0,.117,h/2),(spacing,.231,h),mat)
                        if kind=='workshop':
                            for j in range(11):
                                b(((j/11-.5)*spacing,-.047,h/2),(.057,.103,h),'zinc')
                        b((-.5*spacing+.106,-.092,h/2),(.215,.202,h),mat)
                    else:
                        win=spacing-.94
                        b((0,.117,.492),(spacing,.231,.984),mat)
                        b((0,.117,(h+2.74)/2),(spacing,.231,h-2.74),mat)
                        for side in (-1,1):
                            b((side*(win/2+.235),.117,1.862),(.47,.231,1.756),mat)
                        fronts.opening(win,.984,2.74,INK,3,2,shade=r.uniform(.041,.563))
            if i%3==0:
                rod((x+sign*.214,y-.5*spacing+.46,.24),
                    (x+sign*.214,y-.5*spacing+.46,h*levels+.259),.072,'zinc',8)
    for level in range(levels):
        with frame((0,depth,h*level),(0,0,pi)):
            for sign in (-1,1):
                b((sign*(width+1.73)/4,.125,h/2),((width-1.73)/2,.24,h),mat)
            b((0,.125,(h+2.27)/2),(1.73,.24,h-2.27),mat)
            for s in (-1,1):
                b((s*.434,.081,1.13),(.86,.107,2.26),'panel4')
                b((s*.434,.021,1.595),(.34,.046,.581),INK)
                rod((s*.118,-.037,.79),(s*.118,-.037,1.347),.024,'steel',8)
            for j in range(1,5):
                roofs.vent_panel(((j-.5)*width*.21-width*.42,-.063,h-.778),1.49,.62)


    if levels==2:
        # Rear landing, clear of the exit below. Rails follow the stringers.
        with frame((0,depth,0)):
            b((0,.94,h-.071),(2.66,1.88,.142),'zinc')
            for x in (-1.26,1.26):
                rod((x,1.79,-PAVING),(x,1.79,h+1.06),.061,INK,8)
            for z in (.47,1.06):
                rod((-1.26,1.79,h+z),(1.26,1.79,h+z),.029,INK,8)
                rod((-1.26,.09,h+z),(-1.26,1.79,h+z),.029,INK,8)
            for i in range(22):
                x,z=1.33+.28*i,h-i*(h+PAVING)/22
                b((x+.14,.94,z-.043),(.288,1.69,.086),'zinc')
                if i%3==0:
                    for y in (.13,1.74):
                        rod((x,y,z-.15),(x,y,z+1.071),.028,INK,7)
            for y in (.13,1.74):
                for z in (-.055,.49,1.06):
                    rod((1.33,y,h+z),(7.49,y,z-PAVING),.074 if z<0 else .028,INK,7)


def _campus(seed,w,d,grade,plan):
    # Adjacent play court shared between school variants.
    y=d-10.96
    land.place(land.template(('school court',grade==2),land.court,False,grade==2),
               3.3,y)
    b((2,d-22.19,.037),(2.24,3.91,.073),'park paving')
    for s in (-1,1):
        for j in range(3):
            x=3.3+s*21
            land.tree(x,y-6+j*5.91,j+int(s),.831,.013)
            land.fixture(streets.bench,3.3+s*18.4,y-6+j*5.91,-s*pi/2,.009)
    # A covered bank of cycle stands near the street.
    cx=-w/2+15.2
    for i in range(3):_fitting(plan,'rack',cx+2.46*i,20.875,1.88,.66,i)
    hit=impact.resolve(plan['sources'],cx+2.46,20.78,0,8.014,2.265,'canopy')
    lean=.223 if hit else 0.
    b((cx+2.46,20.78,2.559-3.62*lean),(8.014,2.265,.145),'panel1',(-.071,lean,0))
    for x in (cx-1.17,cx+6.09):
        rod((x,21.38,.114),(x,21.38,2.485-lean*(x-cx+1.17)),.081,'zinc',8)


def draw(kind,seed,grade,w,d,*,plan=None):
    """Draw a compound in its local street frame, including parking and services."""
    rng=Random(f'tenant/{kind}/{seed}')
    hit=damage_rng(f'breach/{kind}/{seed}')
    if plan is None:
        plan=describe(kind,seed,grade,w,d)
    _parking(kind,seed,grade,w,d,plan)
    if kind=='school':_campus(seed,w,d,grade,plan)
    width,depth,h,levels=plan['width'],plan['depth'],plan['height'],plan['levels']
    mat,variant,side=plan['finish'],plan['variant'],plan['side']
    accent=fronts.ACCENTS[variant]
    span=plan['span']
    n=len(plan['loss'][0])
    cracks=set(map(tuple,plan.get('surface_cracks',())))
    for fan in plan['fans']:
        with frame((fan['x'],FRONT,PAVING)):
            _rubble(fan,span,mat,damage_rng(f"apron/{fan['source']}"))
    with frame((2,FRONT,PAVING)):
        b((0,depth/2,-.063),(width,depth,.126),'stone floor')
        for level in range(levels):
            with frame((0,0,h*level)):
                if level:
                    b((0,(depth+4.64)*.5,-.11),(width,depth-4.64,.22),'stone floor')
                for j in range(n):
                    x=(j-n//2)*span
                    entry=j==n//2
                    door=not level and (entry or (kind=='market' and (j-n//2)%3==0))
                    row=plan['loss'][level]
                    loss=row[j]
                    cut=plan['floor_cut'][j] if level else 0.
                    above=plan['floor_cut'][j] if level+1<levels else plan['roof_cut'][j]
                    color=fronts.ACCENTS[(variant+(j+1)//3)%6] if kind=='market' else accent
                    with frame((x,0,0)):
                        if level:_deck(span,cut,'stone floor',hit)
                        shade=rng.uniform(.067,.946) if kind in ('clinic','school') else 0
                        # A service shop reserves one wing for a glazed reception
                        # area. Its outer bays have counters instead of vehicle lifts.
                        customer=service(kind,seed) and j>n//2
                        use='market' if customer else kind
                        if loss==2:
                            _breach(span,h,mat,hit,j==0 or row[j-1]!=2,
                                    j+1==n or row[j+1]!=2,above)
                            # Concrete spalls inside the room, not only on the walk.
                            for i in range(47):
                                y=hit.uniform(max(.23,cut*1.21),4.62)
                                u=hit.uniform(-span*.48,span*.48)
                                size=hit.uniform(.034,.28)
                                quake.shard(u,y,.16*size,1.24*size,size,.44*size,
                                            hit.choice((mat,'dust','mortar chips')),hit,(.12,.18,u*6))
                            if kind=='school' and not level:
                                with frame((hit.uniform(-.79,.79),.69,.512),(1.2,.17,hit.uniform(-.96,.96))):
                                    interiors.desk(0,0,1.41,.664)
                                _fallen_chair(-1.07,1.28,-.81)
                        else:
                            hairline=(Random(f'lintel/{kind}/{seed}/{j}/{level}')
                                      if (j,level) in cracks else None)
                            _bay(use,j,level,span,h,mat,color,door,loss,hit,shade,hairline)
                            # The second original market has deep end piers and
                            # a stepped skyline. Omit details on failed bays.
                            if kind=='market' and seed==7 and j in (0,n-1):
                                b((0,.19,h+.56),(span,.43,1.12),mat)
                                b((0,.16,h+1.12),(span+.22,.62,.13),'zinc')
                                for sign in (-1,1):
                                    b((sign*(span/2-.16),-.23,h*.5),(.32,.66,h),mat)
                            if kind=='workshop' and seed==0 and not entry:
                                with frame((0,0,4.69),(.19*loss,0,0)):
                                    b((0,-1.07,0),(span-.02,2.18,.15),'zinc')
                                    b((0,-2.14,0),(span,.13,.25),accent)
                                    for sign in (-1,1):
                                        x=sign*(span/2-.32)
                                        rod((x,0,.74),(x,-1.98,.07),.031,'steel',8)
                        if not entry:
                            if customer:
                                b((0,3.1,.49),(span*.73,.81,.98),'walnut')
                                b((0,3.1,1.01),(span*.75,.86,.06),'terrazzo')
                                interiors.screen(0,3.1,1.04,0,bool(loss))
                                if j==n//2+1:
                                    b((-span/2,depth*.5,h*.46),(.17,depth,h*.92),'plaster')
                            else:_room(kind,variant,bool(loss),span,level,depth,cut,h-.22,above,
                                       f'lighting/{kind}/{seed}/{level}/{j}')
                        elif not level:
                            _porch(kind,span,levels*h,accent,plan['canopy'],side,hit)
                        if kind in ('clinic','school') and (j-n//2)%2==0 and j:
                            start=max(cut,plan['floor_cut'][j-1] if level else 0)*1.2
                            if row[j]==2 or row[j-1]==2:start=max(3.24,start)
                            b((-span*.5,(start+6.39)/2,h*.46),(.151,6.39-start,h*.92),'plaster')
                if kind in ('clinic','school'):
                    # Corridor behind front rooms with a gap at the entrance axis.
                    for s in (-1,1):
                        b((s*(width+span)/4,11.69,h*.46),
                          ((width-span)/2,.17,h*.92),'plaster')
                if kind in ('market','diner'):
                    z=1.038
                    for s in (-1,1):
                        x=s*width*.221
                        y=depth-4.43
                        b((x,y,z/2),(width*.348,.91,z),'walnut')
                        b((x,y,z),(width*.352,1.039,.083),'terrazzo')
                        interiors.screen(x,y,z+.042,0,grade==2 and s==side)
                if kind=='workshop':
                    for j in range(2):
                        with frame(((j-.5)*6,depth-2.38,0)):
                            streets.boxes(j,grade==2)
        _back(kind,width,depth,h,levels,mat,rng)
        with frame((0,0,h*levels)):_roof(kind,width,depth,h,span,plan,mat,accent,hit)

"""Street elevations with real openings. Local street edge y=-7, service edge y=17."""
from math import pi,cos,sin
from random import Random
from variation import stream
from types import SimpleNamespace
import geo, quake, brownstone, roofs, deck
from geo import box as b, rod, frame, poly

BRICK=['#9d533e','#723b32','#7e4b37','#bf7955','#b99671','#5a4840']
CAST=['#c2ad8c','#d4cfc0','#998570','#c7b8ab','#ebe3ce','#958c7d']
PANEL=['#395161','#547071','#adb4b6','#54616e','#747579','#e1dcd0']
ACCENTS=['#245247','#203549','#803632','#87602c','#363538','#36617a','#795342','#42635a']
TRIMS=['#e5d4b2','#ded9c8','#baa786','#d1bfaa','#f3edde','#b6af9e']
LIGHT='#eee9df'
DARK='#273239'
STEEL='#526167'
TILE='#9e5a41'
SLATE='#445360'
BRASS='#b5894a'
MODERN={'tower','glass','hotel','ribbon','fins','gallery','clinic','greenhouse','brace'}
OLD={'brick','bay','factory','mill','school','bakery','inn','book','cafe','corner','workshop'}
ARCHED={'grand','stone','inn','arcade','hall','library','book'}
LOFT={'mill','workshop','factory','depot','garage'}
SHOPS={'corner','cafe','bakery','book','arcade','greenhouse'}
BALCONY={'garden','loggia','tower','resort','hotel','inn'}
def init():
    for i in range(6):
        geo.material('brick%d'%i,BRICK[i],noise=.65,scale=7,brick=1)
        geo.material('cast%d'%i,CAST[i],noise=.48,scale=8,brick=2)
        geo.material('panel%d'%i,PANEL[i],.46,.22,.24,4)
    for c in ACCENTS+[SLATE,STEEL,DARK,BRASS]:
        geo.material(c,c,.4,.38,.15,8)
    geo.material('zinc','#686e70',.52,.29,.63,15)
    geo.material('plaster','#ded4bf',.73,0,.53,5)
    geo.material('asphalt roof','#645f59',.88,0,.71,26)
    roofs.finishes()

def palette(m):
    kind='brick' if m.style in OLD else 'panel' if m.style in MODERN else 'cast'
    return kind+str(m.finish),TRIMS[m.finish],ACCENTS[m.accent]

def pane(w,h,z,y=.114):
    poly([(-w/2,y,z),(w/2,y,z),(w/2,y,z+h),(-w/2,y,z+h)],[(0,1,2,3)],'glass')

def opening(w,lo,hi,metal,cols,rows,door=False,broken=None,shade=0):
    h=hi-lo
    if broken:quake.glazing(-w/2,w/2,lo,hi,broken)
    else:pane(w,h,lo)
    for i in range(cols+1):
        stud=.092 if i in (0,cols) else .052
        b(((i/cols-.5)*w,.034,(lo+hi)/2),(stud,.154,h),metal)
    for i in range(rows+1):
        z=lo+h*i/rows
        if door and i==1:z=2.24
        b((0,.034,z),(w,.148,.072 if i in (0,rows) else .047),metal)
    if door:
        b((0,-.133,.014),(w+.045,.305,.027),'steel')
        b((0,.779,.014),(w-.11,1.169,.018),'rubber mat')
        for j in range(13):b((0,.239+j*.087,.025),(w-.167,.018,.005),'black')
        for s in (-1,1):
            for h in (.26,1.02,1.98):
                rod((s*(w/2-.043),-.05,h),(s*(w/2-.043),-.05,h+.104),.013,'steel',7)
            b((s*w*.36,.14,2.147),(.279,.061,.092),'steel')
            b((s*.136,-.084,1.13),(.035,.066,.612),'brass')
            for z in (.84,1.41):b((s*.136,-.038,z),(.04,.117,.04),'brass')
        b((0,.048,.094),(w,.112,.158),metal)
    elif shade and not broken:
        b((0,.162,hi-shade/2),(w-.08,.02,shade),'pulled canvas')
        rod((-w*.48,.166,hi-.03),(w*.48,.166,hi-.03),.045,'steel',8)
        b((0,.159,hi-shade),(w-.072,.029,.035),metal)

def awning(w,col,stripes,broken):
    roll=broken.uniform(.48,1.48) if broken else .29
    tilt=broken.uniform(-.36,.36) if broken else 0
    with frame((0,-.08,2.91),(roll,tilt,0)):
        n=11 if stripes else 1
        gap=broken.randrange(1,n-1) if broken and stripes and broken.random()<.65 else -1
        for j in range(n):
            if j==gap:continue
            x=((j+.5)/n-.5)*w
            c=col if j%2==0 else '#f5e4c5'
            b((x,-.71,0),(w/n,1.44,.065),c)
            b((x,-1.412,-.107),(w/n,.059,.216),c)
        for sign in (-1,1):
            x=sign*w*.453
            rod((x,0,-.603),(x,-1.36,-.035),.026,STEEL,6)

def planter(x,y,z,size,key):
    """Low perennial sprays for elevated planters, including roof gardens."""
    rng=Random(key+541)
    for j in range(23):
        a=j*2.399
        r=size*rng.uniform(.41,1.14)
        h=size*rng.uniform(.38,1.47)
        def point(t,s):
            w=s*size*.165
            return (x+r*t*cos(a)-w*sin(a),y+r*t*sin(a)+w*cos(a),z+h*t+size*.31*sin(t*pi)-.14*abs(w))
        poly([point(0,0),point(.43,-1),point(.66,0),point(.43,1),point(1,0)],
             [(0,1,2),(0,2,3),(1,4,2),(2,4,3)],rng.choice(('#455c32','#587142','#748349','#344e32')))


def balcony(w,color,plants,broken):
    with frame((0,0,.017),(.48 if broken else 0,.085 if broken else 0,0)):
        b((0,-.61,-.119),(w,1.263,.225),'concrete')
        for s in (-1,1):
            b((s*(w/2-.044),-.606,.546),(.064,1.14,1.089),color)
        for z in (.157,1.07):b((0,-1.196,z),(w,.062,.074),color)
        for j in range(15):
            b(((j-7)*(w-.134)/14,-1.195,.552),(.036,.046,1.01),color)
        if plants:
            b((0,-1.308,.864),(w*.87,.367,.346),'#a36342')
            b((0,-1.308,1.038),(w*.84,.31,.014),'soil')
            for j in range(9):
                planter((j-4)*w*.095,-1.31,1.04,.22+.052*cos(j),j+int(w*100))

def curtain_failure(w,rng,metal):
    # Some transoms drop away completely. Others pivot on a single fixing.
    side=rng.choice((-1,1))
    if rng.random()<.73:
        with frame((side*w*.43,0,3.31),(rng.uniform(-.64,.19),rng.uniform(-.47,.49),0)):
            h=rng.uniform(.91,2.93)
            b((0,0,-h/2),(.093,.11,h),metal)
            if rng.random()<.64:
                span=w*rng.uniform(.21,.68)
                b((-side*span/2,0,-h),(span,.08,.095),metal)
    if rng.random()<.66:quake.glazing(-w/2,w/2,.069,rng.uniform(.43,1.78),rng)


def front(m,l,width,damaged,wing=None):
    style=m.style
    wall,trim,color=palette(m)
    n=m.bays if l or m.bays%2 else m.bays+1
    p=width/n
    rng=Random(791*int(m.code[1:])+l)
    modern=style in MODERN
    factory=style in LOFT
    metal=DARK if modern or factory else color
    if not l and style in ('stone','grand','deco','library','hall'):wall='cast1'
    if wing:
        wing.edge(l)
        if style=='cafe' and not l:
            # One end of a striped canopy can remain bolted to the last jamb.
            rng=stream(m,'canopy')
            a,c=wing.runs[l]
            if rng.random()<.47:
                length=min(p,c-a)*.88
                with frame((m.hand*(width/2-c),-7.12,2.89),
                           (rng.uniform(.25,.64),m.hand*rng.uniform(.45,1.02),rng.uniform(-.23,.18))):
                    for k in range(11):
                        x=m.hand*(k+.5)*length/11
                        d=rng.uniform(.46,1.42) if rng.random()<.4 else 1.4
                        b((x,-d/2,0),(length/11,d,.061),color if k%2==0 else '#f5e4c5')
                    rod((0,0,0),(m.hand*length,0,0),.05,STEEL,6)
                    rod((0,0,0),(0,-1.42,0),.046,STEEL,6)
    for j in range(n):
        x=(j-(n-1)/2)*p
        if wing:rng=stream(m,'window',l,j)
        with frame((x,-7,0)):
            if wing and wing.lost(l,x):
                if modern:curtain_failure(p,rng,metal)
                continue
            door=l==0 and j==n//2
            shop=l==0 and (style in SHOPS or m.category in ('Offices','Hotels'))
            near=wing and wing.distance(l,x)<p
            broken=bool(wing and not door and rng.random()<(.86 if near else .24))
            arch=style in ARCHED and (not l or l==m.levels-1 and style in ('library','grand','hall'))
            bal=style in BALCONY and l>0 and (j+m.rhythm)%3!=1
            if style in ('garage','depot','workshop') and not l and j%2==0 and not door:
                span=p-.43
                for sign in (-1,1):b((sign*(p/2-.1075),.12,1.68),(.215,.24,3.36),wall)
                for k in range(11):
                    if broken and k<5:continue
                    b((0,.079,.138+k*.266),(span,.078,.256),STEEL if k!=7 else DARK)
                b((0,.086,3.234),(p,.274,.612),wall)
                reach=1.52 if m.roof=='saw' else 1.172 if style=='garage' else .69
                b((0,-reach/2,2.989),(p,reach,.102),color)
                for s in (-1,1):
                    x=s*(p*.5-.21)
                    rod((x,-.086,3.342),(x,-reach+.064,3.027),.031,STEEL,6)
                for s in (-1,1):b((s*(p/2-.12),-.21,.553),(.111,.107,1.106),'#e4b438')
                continue
            lo=0 if door else .068 if bal else .19 if shop or modern else .746+.068*m.window
            hi=2.45 if arch else 3.159 if modern or factory else 2.795+.095*m.rhythm
            if door:w=min(p-.49,2.06+.112*m.window)
            elif modern or factory or shop:w=p-(.18+.066*m.window if modern else .41+.049*m.window)
            else:w=min(p-.43,p*(.51+.08*m.window)+(.18 if j%3==m.rhythm else 0))
            for s in (-1,1):
                b((s*(p+w)/4,.12,1.674),((p-w)/2,.24,3.348),wall)
            if lo:b((0,.12,lo/2),(w,.24,lo),wall)
            if arch:brownstone.arch(0,hi,w/2,wall,trim,door,.598)
            else:b((0,.12,(hi+3.34)/2),(w,.24,3.34-hi),wall)
            b((0,.009,3.47),(p,.206,.26),metal if modern else wall)
            cols=2 if door else 4 if factory else 3 if w>2.77 else 2
            shade=rng.uniform(.192,1.023) if l and rng.random()<.35 and not bal else 0
            if style=='bay' and l and j%2==m.rhythm%2 and not broken:
                for z in (lo,hi):b((0,-.319,z),(w+.18,.866,.16),trim)
                with frame((0,-.68,0)):opening(w,lo,hi,metal,3,2)
                for sign in (-1,1):
                    with frame((sign*w*.5,-.338,0),(0,0,sign*pi/2)):opening(.672,lo,hi,metal,1,2)
                b((0,-.33,lo/2),(w,.68,lo),color)
            else:
                opening(w,lo,hi,metal,cols,3 if factory else 2 if door or not modern else 1,
                        door,rng if broken else None,shade)
            if not door and not broken and style!='bay':
                b((0,-.052,hi-.025),(w+.077,.056,.039),'zinc')
                if lo>.3:
                    b((0,-.094,lo-.073),(w+.115,.218,.033),'zinc')
            if style in ('glass','fins','deco','grand','hotel','tower'):
                d=.26+.078*m.rhythm
                b((-p/2+.074,-d/2,1.8),(.147,d,3.6),trim if style!='glass' else color)
                if style in ('grand','deco'):
                    b((-p/2+.089,-d-.041,1.8),(.05,.086,3.6),BRASS)
                if style in ('fins','glass'):
                    for sign in (-1,1):
                        b((sign*w/6,-.192,1.794),(.069,.452,3.29),STEEL if style=='glass' else color,(0,0,.29*m.hand))
            if not modern and not shop and not door:
                b((0,-.078,lo-.016),(w+.222,.289,.102),trim)
                if not arch:b((0,-.068,hi+.114),(w+.247,.214,.173),trim)
            if style in ('timber','resort','school') and not door:
                for k in range(5):
                    b((-p/2+.089*k+.06,-.195,1.736),(.061,.218,3.401),'#955b35')
            if bal:balcony(min(p-.119,3.86),color,style in ('garden','resort'),broken)
            if style in ('ribbon','clinic','loggia','tower','resort','gallery'):
                b((0,-.352,3.294),(p,.878,.426 if style!='gallery' else .778),trim if style!='tower' else color)
                b((0,-.427,3.536),(p,.945,.08),metal)
            if style in ('brick','bay','inn','stone','book','deco','mill','bakery') and l==m.levels-1:
                for z,d,h in ((3.123,.305,.115),(3.533,.461,.156),(3.669,.55,.125)):
                    b((0,-d*.44,z),(p,d,h),trim)
                for k in range(7):b(((k-3)*p/7,-.136,3.334),(.146,.272,.212),trim)
            if not l and style in SHOPS and style!='greenhouse':
                shade_rng=stream(m,'awning',l,j) if wing else None
                collapse=shade_rng and shade_rng.random()<(.91 if near else .18)
                awning(p-.077,color,style in ('cafe','bakery','arcade') or m.rhythm==2,
                       shade_rng if collapse else None)
            if door:
                for s in (-1,1):
                    b((s*(w+.215)/2,-.143,1.765),(.126,.181,.522),metal)
                    b((s*(w+.215)/2,-.242,1.765),(.097,.029,.387),'warm')
                if style not in SHOPS:
                    hotel=m.category=='Hotels'
                    size=min(10.45,3*p-.1) if hotel else w+1.41
                    depth=3.31 if hotel else 1.67
                    with frame((0,0,2.973),(.134 if damaged and m.failure=='lower' else 0,0,0)):
                        b((0,-depth/2,0),(size,depth,.251),color)
                        b((0,-depth/2,.144),(size+.1,depth+.078,.071),BRASS if hotel else trim)
                        for k in range(9 if hotel else 3):
                            x=((k+.5)/(9 if hotel else 3)-.5)*size
                            b((x,-depth*.79,-.138),(.211,.213,.039),'warm')
                    for s in (-1,1):
                        x=s*(size/2-.33)
                        if hotel:
                            rod((x,-depth+.29,0),(x,-depth+.29,2.883),.138,color,12)
                            b((x,-depth+.29,.32),(.471,.47,.64),trim)
                        else:rod((x,-1.52,3.045),(x,-.033,3.611),.026,STEEL)
            if style in ('library','hall') and not l and j!=0:
                rod((-p/2,-.51,.152),(-p/2,-.51,3.28),.251,trim,12,.211)
                for z in (.182,3.259):b((-p/2,-.51,z),(.639,.651,.35),trim)
            if broken:quake.fissure(w/2+.07,.149,1.602,.23,rng,-.075)
    # Projecting belt over the base, with recessed joints aligned to the upper grid.
    # End pilasters and paired courses change the depth and rhythm of shopfronts.
    if l==0:
        depth=.228+.114*m.rhythm
        for j in range(m.bays):
            dx=width/m.bays
            x=(j-(m.bays-1)/2)*dx
            if wing:
                if any(wing.lost(0,x+d*dx) for d in (-.49,.49)):continue
            b((x,-7-depth/2,3.492),(dx-.028,depth,.113+.024*m.window),trim if not modern else color)
            if m.variant%3==0:
                b((x,-7.144,3.29),(dx-.045,.32,.071),metal)
        for s in (-1,1):
            if damaged and m.hit(0) and s==m.hand:continue
            with frame((s*(width/2-.122),-7.146,0)):
                b((0,0,1.664),(.248,.309,3.328),trim if not modern else metal)
                for k in range(2+m.variant%5):
                    b((0,-.084,.212+.31*k),(.385,.326,.237),wall)
    if style=='brace':
        for k in range(3):
            if damaged and m.hit(l) and k==(0 if m.hand<0 else 2):continue
            a=-width/2+k*width/3
            c=a+width/3
            if (l+k)%2:a,c=c,a
            if not l and k==1:continue
            rod((a,-7.63,.03),(c,-7.63,3.561),.164,'#9f5237',8)
            b((a,-7.63,.05),(.433,.422,.338),DARK)

def skin(width,wall,style,base,side_break,wing=None,l=0):
    """Shared side and rear modules. The rear stair always occupies the same slot."""
    glass=style=='glass'
    for side in (-1,1):
        for j in range(6):
            with frame((side*width/2,-5+j*4,0),(0,0,side*pi/2)):
                if j==4:
                    # Vertical rainwater leaders align through the stacked side modules.
                    rod((-1.825,-.125,0),(-1.825,-.125,3.6),.057,'zinc',10)
                    for z in (.27,2.87):
                        rod((-1.825,-.125,z),(-1.825,-.125,z+.061),.072,DARK,9)
                        b((-1.825,-.056,z+.03),(.113,.136,.042),STEEL)
                if side==side_break and not j:
                    if glass:curtain_failure(4,stream(wing.m,'side frame',l),STEEL)
                    else:wing.edge(l,side=True)
                    continue
                corner=base and j<2 and style=='shop'
                w=3.71 if glass else 3.42 if corner else 2.26
                sill=.243 if glass or corner else .856
                h=3.106 if glass else 2.783
                for s in (-1,1):
                    b((s*(4+w)/4,.112,1.67),((4-w)/2,.224,3.34),wall)
                b((0,.113,sill/2),(w,.226,sill),wall)
                b((0,.113,(h+3.34)/2),(w,.226,3.34-h),wall)
                b((0,.029,3.47),(4,.218,.26),wall if not glass else STEEL)
                fracture=None
                if wing and side==side_break:
                    rng=stream(wing.m,'side window',l,j)
                    if rng.random()<(.87 if j==1 else .16):fracture=rng
                opening(w,sill,h,DARK,3 if glass else 2,1 if glass else 2,broken=fracture)
                if corner:awning(3.905,DARK,False,fracture)
    with frame((0,17,0),(0,0,pi)):
        for j in range(-2,3):
            with frame((j*4,0,0)):
                door=base and not j
                z=0 if door else .819
                for s in (-1,1):b((s*1.551,.112,1.671),(.898,.224,3.342),wall)
                if z:b((0,.112,z/2),(2.204,.224,z),wall)
                b((0,.112,3.052),(2.204,.224,.58),wall)
                opening(2.204,z,2.763,DARK,2,2,door)
        b((0,.081,3.47),(width,.244,.26),wall)
        if width>20:
            for s in (-1,1):b((s*(width+20)/4,.115,1.67),((width-20)/2,.23,3.34),wall)

def slab(m,l,width,broken,plate=None):
    w=width/2
    top=l==m.levels
    surface='roof membrane' if top else 'plank floor' if m.category in ('Housing','Hotels') else 'stone floor'
    tear=broken and m.failure=='corner' and top and m.roof in ('flat','terrace','penthouse','mast')
    if plate:
        plate.slab(-w,w,12.5,surface)
    elif tear:
        site=SimpleNamespace(width=width,levels=l,index=1000+int(m.code[1:]))
        shape=deck.Tear(site,l,(m.hand,width*.272,1.46))
        shape.timber=m.style in OLD
        shape.slab(-w,w,12.5,surface)
    else:
        b((0,2.75,-.127),(width,19.5,.26),surface)
    if l:
        for a,c,y,d in [(-w,5.6,14.45,3.9),(9.4,w,14.45,3.9),(-w,w,16.7,.6)]:
            b(((a+c)/2,y,-.127),(c-a,d,.26),surface)
    else:b((0,14.75,-.127),(width,4.5,.26),surface)

def torn_hip(m,vertices,plate,material,metal):
    """Clip the two affected roof planes and their ribs to the same bearing."""
    def distance(p):
        return (m.width/2-m.hand*p[0])/plate.length+(p[1]+7)/plate.depth-1
    def crossing(a,c):
        t=distance(a)/(distance(a)-distance(c))
        return tuple(u+t*(v-u) for u,v in zip(a,c))
    for face in ((0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7),(4,5,6,7)):
        points=[]
        for first,last in zip(face,face[1:]+face[:1]):
            a,c=vertices[first],vertices[last]
            if distance(a)>=0:points.append(a)
            if (distance(a)<0)!=(distance(c)<0):points.append(crossing(a,c))
        if len(points)>2:poly(points,[tuple(range(len(points)))],material)
    rng=stream(m,'rafters')
    def rib(a,c,r):
        if distance(c)<0:a,c=c,a
        if distance(c)<0:return
        if distance(a)<0:
            a=crossing(a,c)
            if r<.09:
                tip=(a[0]+rng.uniform(-.29,.24),a[1]-rng.uniform(.31,1.32),a[2]-rng.uniform(.29,1.42))
                rod(a,tip,.082,'walnut',4)
                rod(a,(tip[0]+.053,tip[1]-.17,tip[2]-.07),.028,'oak',4)
        rod(a,c,r,metal,6)
    for j in range(4):
        rib(vertices[j],vertices[j+4],.097)
        rib(vertices[j],vertices[(j+1)%4],.112)
    for i,j in ((0,1),(3,2)):
        for k in range(1,28):
            t=k/28
            a,c=[tuple(u+t*(v-u) for u,v in zip(vertices[i+h],vertices[j+h])) for h in (0,4)]
            rib(a,c,.035)


def crown(m,width,damaged,plate=None):
    w=width/2
    wall,trim,metal=palette(m)
    material=TILE if m.finish%3==0 else SLATE if m.finish%3==1 else '#435d56'
    h=2.54+.52*m.rhythm
    cut=damaged and m.failure=='corner'
    for s in (-1,1):
        shortened=cut and s==m.hand
        gap=(4 if plate else 2) if shortened else 0
        b((s*(w-.12),5+gap/2,.32),(.238,24-gap,.64),wall)
        b((s*(w-.12),5+gap/2,.674),(.305,24-gap,.068),'zinc')
    b((0,16.87,.32),(width,.244,.64),wall)
    span=width-plate.length-.14 if plate else width*(.701 if cut else 1)
    x=-m.hand*(width-span)/2
    b((x,-6.88,.346),(span,.24,.694),wall)
    b((x,-6.899,.711),(span,.374,.086),trim)
    if m.roof in ('hip','mansard','gable','glass'):
        # A section of hipped or steep-sided roof over the occupied front wing.
        inset={'hip':5.9,'mansard':1.54,'gable':0,'glass':0}[m.roof]
        y=1.15
        t=5.98 if m.roof=='mansard' else .05
        if m.roof=='mansard':h+=.72
        vertices=[(s*a,y+r*d,z) for a,d,z in ((w+.18,8.38,.57),(w-inset,t,h+.57))
                  for s,r in ((-1,-1),(1,-1),(1,1),(-1,1))]
        if plate and m.roof=='hip':
            torn_hip(m,vertices,plate,material,metal)
        else:
            poly(vertices,[(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7),(4,5,6,7)],
                 'glass' if m.roof=='glass' else material)
            for j in range(4):
                rod(vertices[j],vertices[j+4],.097,metal,6)
                rod(vertices[j],vertices[(j+1)%4],.112,metal,6)
            for s in (-1,1):
                for j in range(-14,15):
                    u=j/14
                    rod((u*(w+.18),y+s*8.38,.577),(u*(w-inset),y+s*t,h+.58),.035,metal,5)
        if m.roof=='mansard':
            for j in range(m.bays):
                x=(j-(m.bays-1)/2)*(width-2.18)/m.bays
                with frame((x,-6.92,.749),rot=(0,.31 if cut and j==0 else 0,0)):
                    b((0,.67,.863),(1.44,1.42,1.74),trim)
                    b((0,-.048,.822),(1.157,.08,1.399),DARK)
                    b((0,-.093,.821),(.061,.073,1.4),trim)
                    b((0,-.091,.821),(1.16,.073,.062),trim)
                    b((0,.612,1.817),(1.698,1.76,.157),metal)
        if m.roof!='glass':
            for side in (-1,1):
                x=side*(w-3.27)
                b((x,.7,(h+1.46)/2),(1.194,1.035,h+1.46),wall)
                b((x,.7,h+1.51),(1.362,1.17,.174),trim)
    elif m.roof=='saw':
        count=3+m.rhythm
        for j in range(count):
            d=16/count
            y=-6.86+d*j
            rise=1.78+.29*m.window
            poly([(x,y+dy,z) for x in (-w,w) for dy,z in ((0,.61),(d-.08,rise),(d-.08,.61))],
                 [(0,3,4,1),(0,1,2),(3,5,4)],'zinc')
            poly([(x,y+d-.08,z) for x,z in [(-w,.61),(w,.61),(w,rise),(-w,rise)]],[(0,1,2,3)],'glass')
            for x in range(-int(w),int(w)+1,2):
                rod((x,y+d-.08,.62),(x,y+d-.08,rise),.046,metal,6)
    elif m.roof=='pediment':
        brownstone.extrusion([(-w,.65),(w,.65),(0,h+.932)],-7.001,-5.81,wall)
        for side in (-1,1):rod((side*w,-7.11,.76),(0,-7.11,h+1.08),.187,trim,8)
        b((0,-7.061,.661),(width+.183,.628,.258),trim)
        for k in range(4):b((0,-7.081,1.26+k*.204),(3.01-k*.271,.133,.109),metal)
    elif m.roof=='spire':
        for j in range(3):
            x=(w-4)*m.hand
            size=6.3-j*1.289
            b((x,-2.32,1.29+j*2.49),(size,size,2.58),wall)
            b((x,-2.32,2.541+j*2.49),(size+.306,size+.306,.222),BRASS)
            for k in range(-2,3):
                b((x+k*.566,-2.36-size/2,1.23+j*2.49),(.233,.111,1.916),metal)
        rod((x,-2.32,7.47),(x,-2.32,11.721),2.66,metal,4,.201)
        rod((x,-2.32,11.59),(x,-2.32,15.47),.091,BRASS,8)
    elif m.roof=='penthouse':
        b((0,1.781,1.628),(width-5.21,10.36,3.256),wall)
        b((0,1.73,3.31),(width-4.542,11.013,.267),metal)
        for k in range(m.bays):
            dx=(width-6)/m.bays
            b(((k-(m.bays-1)/2)*dx,-3.429,1.69),(dx-.219,.144,2.38),DARK)
    elif m.roof=='terrace':
        for side in (-1,1):
            b((side*(w-1.173),-.019,.339),(1.286,10.441,.671),'#8f5644')
            for k in range(10):
                for i in range(3):
                    planter(side*(w-1.173)+.24*(i-1),-4.67+k*1.043+.18*sin(i+k),.67,.54,i+7*k+side)
        for k in range(4):
            b(((-1 if k%2 else 1)*4,-3.97+7*(k//2),1.485),(.172,.172,2.97),metal)
        for j in range(16):b((-4.36+.582*j,-.472,3.025),(.223,8.211,.143),'oak')
    else:
        with frame((-5,1,0)):
            if m.roof=='mast':roofs.mast(6.75,damaged)
            else:roofs.solar(2,6)

def debris(m,wing):
    wall,trim,col=palette(m)
    rng=stream(m,'rubble')
    chips=stream(m,'aggregate')
    left=min(a for a,b in wing.runs.values())
    right=max(b for a,b in wing.runs.values())
    x0=m.hand*(m.width-left-right)*.5
    spread=max(1.18,(right-left)*.34)
    glass=m.style in MODERN
    for j in range(rng.randint(78,151) if glass else rng.randint(138,246)):
        x=x0+rng.gauss(0,spread)
        if abs(x)>m.width*.5:continue
        y=-7.31-rng.random()**1.6*3.193
        d=rng.uniform(.081,.569)*(1-.12*abs(y+7))
        if glass:
            poly([(x,y,.014),(x+d,y+d,.021),(x-.3*d,y+d,.047)],[(0,1,2)],'#93b7b9')
        else:
            material=rng.choice([wall,wall,'dust',trim])
            rotation=(chips.uniform(-.31,.27),chips.uniform(-.22,.26),rng.random()*pi)
            quake.shard(x,y,.214*d,d*chips.uniform(.84,1.61),.732*d,.446*d,material,chips,rotation)
            for i in range(chips.randrange(4)):
                r=chips.uniform(.017,.092)
                quake.shard(x+chips.gauss(0,.36),y+chips.gauss(0,.49),r*.2,r,r*.74,r*.42,
                            'mortar chips',chips,(.14,.06,chips.random()*pi))
    for k in range(rng.randint(4,13)):
        x=x0+rng.uniform(-spread,spread)
        y=-8.561+rng.uniform(-.79,.79)
        with frame((x,y,.108+.062*k),(.141,.143,rng.uniform(-.86,.86))):
            b((0,0,0),(rng.uniform(1.126,3.89),.085 if glass else .389,.126 if glass else .238),
              col if glass else 'concrete')
            if k%2: b((.5,.423,.021),(.076,.91,.081),STEEL)

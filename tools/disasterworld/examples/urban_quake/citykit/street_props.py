"""Street furniture shared by sidewalk, commercial and residential scenes.

Feet sit at z=0, service faces look toward -Y. Dimensions in metres. The
urban layout reserves the curbside strip for fixtures and leaves curb ramps
and alley mouths clear. See Portland Pedestrian Design Guide (2022), Fig B-5.
"""
from math import pi, tau, cos, sin
from random import Random

from geo import frame, box as b, rod, poly, ball, material
import landscape as land
import streets

IRON = streets.IRON
BLUE = '#234c67'
ORANGE = '#d96128'
SILVER = '#9a9e95'
PAPER = '#ece8d5'
YELLOW = '#deaf38'


def place(kind, x, y, z=0, angle=0, variant=0, damaged=False):
    """Place a shared collection instance in the current geo frame."""
    key = ('curb', kind, int(variant)%3, bool(damaged))
    ob = land.place(land.template(key, draw, *key[1:]), x, y, z, angle)
    ob['fixture'] = kind
    ob['fixture_variant'] = key[2]
    return ob


def post(x, y, z, top, r, mat='steel', r2=None, n=12):
    rod((x,y,z),(x,y,top),r,mat,n,r2)


def tube(path,r,m):
    for a,c in zip(path,path[1:]):
        rod(a,c,r,m,8)


def base(w,d,m='black',h=.046):
    b((0,0,h/2),(w,d,h),m)
    for x in (-.42*w,.42*w):
        for y in (-.4*d,.4*d):
            post(x,y,h,h+.013,.013,'steel',n=6)


def bezel(x,y,z,w,d,h,m):
    """Bent metal surround with rounded shoulders, extruded along Y."""
    r=min(.055,w*.19,h*.19)
    ring=[(x+u*(w/2-r)+r*cos((i+j/4)*pi/2),z+v*(h/2-r)+r*sin((i+j/4)*pi/2))
          for i,(u,v) in enumerate([(1,1),(-1,1),(-1,-1),(1,-1)]) for j in range(5)]
    n=len(ring)
    faces=[tuple(range(n)),tuple(reversed(range(n,2*n)))]
    faces.extend((i,i+n,(i+1)%n+n,(i+1)%n) for i in range(n))
    poly([(a,t,c) for t in (y-d/2,y+d/2) for a,c in ring],faces,m)


def mailbox(v,hit):
    paint=[BLUE,'#23455d','#2e5654'][v]
    for x in (-.218,.218):
        for y in (-.205,.205):
            b((x,y,.158),(.059,.068,.316),paint)
            b((x,y,.014),(.105,.108,.028),'black')
    b((0,0,.648),(.51,.502,.776),paint)
    # The semicircular lid extends to both sheet-metal ends.
    rod((-.255,0,1.035),(.255,0,1.035),.251,paint,32)
    for x in (-.247,.247):
        tube([(x,-.254*cos(j*pi/20),1.035+.254*sin(j*pi/20)) for j in range(21)],.009,paint)
    b((0,-.252,.907),(.427,.041,.167),'black')
    with frame((0,-.279,.833),(-.74 if hit else -.055,0,0)):
        b((0,0,.074),(.405,.028,.148),paint)
        rod((-.135,-.045,.106),(.135,-.045,.106),.012,'steel')
        for x in (-.128,.128):
            rod((x,0,.106),(x,-.045,.106),.013,paint)
    b((0,-.278,1.003),(.474,.106,.026),paint,(-.13,0,0))
    bezel(0,-.258,.63,.288,.014,.165,'steel')
    b((0,-.266,.63),(.248,.005,.128),PAPER)
    b((0,-.27,.67),(.247,.004,.034),BLUE)
    b((0,.258,.578),(.457,.017,.55),'black')
    b((0,.27,.578),(.447,.02,.539),paint)
    rod((.17,.28,.606),(.17,.303,.606),.024,'steel')


def cabinet(v,hit):
    m=[SILVER,'#838882','#48605b'][v]
    w=[.836,.976,.721][v]
    base(w+.153,.712,'concrete',.116)
    b((0,0,.802),(w,.581,1.383),m)
    b((0,0,1.507),(w+.069,.654,.048),m,(-.051,0,0))
    b((0,-.298,.802),(w-.069,.018,1.306),'black')
    with frame((.5*w-.043,-.316,.802),(0,0,.628 if hit else 0)):
        u=w-.094
        b((-u*.5,0,0),(u,.042,1.282),m)
        for j in range(8):
            b((-u*.5,-.034,-.525+.038*j),(u*.773,.036,.022),m,(-.497,0,0))
        for h in (-.486,.01,.491):
            post(0,0,h-.058,h+.058,.016)
        b((-u+.069,-.041,.057),(.039,.054,.164),IRON)
        b((-u*.68,-.022,.462),(.21,.006,.079),PAPER)
        b((-u*.77,-.027,.462),(.06,.006,.078),YELLOW)
    if hit:
        for j in range(5):
            tube([(-.19+j*.067,-.323,1.16),(-.23+j*.067,-.373,.857),
                  (-.23+j*.071,-.451,.649),(-.19+j*.067,-.324,.513)],.011,[ORANGE,'black',BLUE][j%3])


def meter(v,hit,ev=False):
    m=[BLUE,IRON,'#234839'][v] if not ev else ['#436866',SILVER,BLUE][v]
    base(.414,.358)
    with frame((0,0,.046),(0,.19 if hit else 0,0)):
        bezel(0,0,.452,.267,.242,.905,m)
        bezel(0,0,1.247,.354,.304,.93,m)
        bezel(0,-.163,1.291,.312,.031,.733,'black')
        bezel(0,-.182,1.428,.234,.011,.187,'#314750' if not hit else '#121719')
        if not hit:
            for j in range(3):
                b((-.017*j,-.19,1.472-.041*j),(.159-.034*j,.003,.009),'#91ada0')
        b((0,-.199,1.584),(.344,.113,.021),m,(.18,0,0))
        if ev:
            for s in (-1,1):
                x=s*.212
                path=[(s*.16,0,1.572),(x*1.34,0,1.5),(x*1.66,-.04,1.295),
                      (x*1.8,-.05,.78),(x*1.66,-.06,.445),(x*1.54,-.076,.359),
                      (x*1.27,-.086,.347),(x*1.07,-.123,.43),(x,-.15,1.13)]
                tube(path,.017,'black')
                rod((x,-.161,1.101),(s*.163,-.033,1.226),.042,'black')
                rod((x,-.161,1.101),(x,-.183,1.029),.031,'#5E7F6E')
        else:
            for i in range(3):
                for j in range(4):
                    b((-.09+i*.032,-.185,1.224-.032*j),(.023,.014,.02),SILVER)
            bezel(.066,-.191,1.181,.09,.047,.096,IRON)
            b((.066,-.217,1.181),(.079,.012,.015),'black')
            b((0,-.184,1.008),(.189,.054,.037),'steel')
            b((0,-.214,1.006),(.159,.013,.013),'black')
            b((0,.015,1.735),(.41,.394,.036),'steel',(.119,0,0))
            for j in range(4):
                b((-.138+.092*j,.015,1.754),(.088,.35,.011),'#26384b',(.119,0,0))


def post_sign(v,hit,stop=False):
    base(.176,.176,'steel',.028)
    with frame((0,0,.027),(.064 if hit else 0,.452 if hit else 0,0)):
        b((0,0,1.411),(.054,.058,2.822),'steel')
        for j in range(15):
            b((0,-.031,.29+.096*j),(.012,.003,.012),'black')
        n=8 if stop else 4
        for y,r,col in [(-.046,.429,'steel'),(-.066,.416,PAPER if stop else 'black'),
                        (-.073,.395,'#a32820' if stop else YELLOW)]:
            a=pi/8 if stop else 0
            ring=[(r*cos(a+tau*j/n),2.473+r*sin(a+tau*j/n)) for j in range(n)]
            poly([(x,t,z) for t in (y-.003,y+.003) for x,z in ring],
                 [tuple(range(n)),tuple(reversed(range(n,2*n)))]+
                 [(j,j+n,(j+1)%n+n,(j+1)%n) for j in range(n)],col)
        if stop:
            # Painted STOP strokes only on roadway signs, no font dependency.
            lines=[[(.084,.091),(0,.091),(0,.003),(.084,.003),(.084,-.091),(0,-.091)],
                   [(0,.091),(.094,.091)],[(.047,.091),(.047,-.091)],
                   [(0,.091),(.083,.091),(.083,-.091),(0,-.091),(0,.091)],
                   [(0,-.091),(0,.091),(.084,.091),(.084,.005),(0,.005)]]
            for pts,dx in zip(lines,[-.253,-.118,-.118,.032,.167]):
                tube([(x+dx,-.078,2.473+z) for x,z in pts],.016,PAPER)
        else:
            ball((.039,-.081,2.635),(.045,.012,.045),'black')
            for pts in [[(-.116,-.185),(.039,-.02),(-.009,.095),(.069,.056),(.145,-.023)],
                        [(.026,.104),(-.076,.031),(-.142,.028)],
                        [(.007,-.025),(.084,-.084),(.113,-.202)]]:
                tube([(x,-.082,2.473+z) for x,z in pts],.026,'black')
        for z in (2.17,2.777):
            rod((0,-.094,z),(0,.027,z),.012,'steel',6)


def parcel(v,hit):
    m=[BLUE,'#464946','#676651'][v]
    base(2.567,.769,'concrete',.088)
    b((0,0,.981),(2.491,.64,1.79),'black')
    b((0,-.032,1.899),(2.58,.817,.066),m,(-.049,0,0))
    for i in range(7):
        x=(i-3)*.351
        if i==3:
            b((x,-.333,.98),(.343,.06,1.749),m)
            bezel(x,-.367,1.284,.263,.021,.34,'black')
            b((x,-.38,1.315),(.215,.012,.214),'#435759')
            b((x,-.378,.932),(.137,.043,.043),'steel')
            continue
        n=3+(i+v)%4
        d=1.746/n
        for j in range(n):
            z=.109+(j+.5)*d
            with frame((x-.171,-.333,z),(0,0,-1.13 if hit and i==1 and j==2 else 0)):
                b((.171,0,0),(.341,.034,d-.011),m if j!=n-1 else SILVER)
                b((.291,-.019,0),(.046,.009,.082),'black')
                b((.061,-.019,.5*d-.049),(.072,.006,.034),PAPER)


def drink(v,hit):
    if hit:
        with frame((0,0,.158),(-.565,0,.055)):
            drink(v,False)
        return
    m=[IRON,BLUE,'#48573b'][v]
    base(.431,.362)
    post(0,0,.042,.94,.119,m)
    for s in (-1,1):
        x=s*.263
        z=.787+.102*s
        rod((0,0,z-.093),(x,0,z-.093),.078,m)
        post(x,0,z-.156,z-.011,.077,'steel',.19,20)
        post(x,0,z-.012,z+.007,.193,'steel',n=20)
        post(x,0,z+.007,z+.009,.031,'black')
        tube([(x,.134,z),(x,.134,z+.08),(x,.082,z+.105)],.019,'steel')
        rod((x,-.162,z-.046),(x,-.18,z-.049),.037,m)
    post(0,0,.92,1.066,.143,'steel')
    ball((0,0,1.065),(.142,.142,.046),m,16)


def waste(v,hit):
    for i,x in enumerate((-.319,.319)):
        m=[IRON,BLUE][i]
        with frame((x,0,0)):
            base(.553,.506)
            bezel(0,0,.47,.527,.46,.88,m)
            bezel(0,0,.924,.555,.499,.105,IRON)
            b((0,-.247,.461),(.441,.038,.795),'black')
            with frame((-.218,-.262,.461),(0,0,-.736 if hit and i==1 else 0)):
                bezel(.216,0,0,.426,.028,.781,m)
                bezel(.216,-.017,.253,.336,.014,.163,'black')
                b((.216,-.042,.356),(.378,.091,.031),m,(.238,0,0))
                for j in range(7):
                    b((.081+.045*j,-.018,-.105),(.011,.011,.361),'black')
            if i:
                for j in range(3):
                    with frame((0,-.296,.548),(0,tau*j/3,0)):
                        rod((-.036,0,.056),(.041,0,.056),.009,PAPER,6)
                        rod((.019,0,.077),(.041,0,.056),.009,PAPER,6)


def bollard(v,hit):
    m=[IRON,IRON,YELLOW][v]
    post(0,0,0,.047,.136,'steel')
    with frame((0,0,.044),(0,.45 if hit else 0,0)):
        post(0,0,0,.879,.093,m,.082)
        for z in (.083,.735,.832):
            post(0,0,z,z+.037,.096,PAPER if z==.735 else m)
        ball((0,0,.875),(.087,.087,.048),m,12)


def cone(v,hit):
    with frame((0,0,.212 if hit else 0),(0,pi/2 if hit else 0,.072*v)):
        base(.421,.421,h=.052)
        for z,h,m in [(.051,.314,ORANGE),(.314,.406,PAPER),(.406,.464,ORANGE),
                      (.464,.555,PAPER),(.555,.689,ORANGE)]:
            post(0,0,z,h,.166-.18*z,m,.166-.18*h,16)
        post(0,0,.689,.69,.031,'black')


def barricade(v,hit):
    for x in (-.676,.676):
        for s in (-1,1):
            rod((x,s*.265,0),(x,0,.909),.037,'steel',6)
            b((x,s*.235,.047),(.24,.162,.086),'black')
        post(x,0,.868,1.001,.048,IRON)
        if x>0 or not hit:
            rod((x,-.048,1.054),(x,.048,1.054),.089,ORANGE,16)
    for z in (.401,.753):
        with frame((0,0,z),(0,.3 if hit and z<.5 else 0,0)):
            b((0,0,0),(1.72,.114,.197),PAPER)
            for i in range(7):
                x=-.734+.226*i
                for s in (-1,1):
                    poly([(x+dx,s*.058,h) for dx,h in
                          ((0,-.098),(.105,-.098),(.218,.098),(.113,.098))],[(0,1,2,3)],ORANGE)


def drain(v,hit):
    b((0,0,.006),(.902,.523,.012),'steel cover')
    b((0,0,.014),(.826,.435,.009),'black')
    with frame((.092 if hit else 0,0,.021),(0,.039 if hit else 0,.124 if hit else 0)):
        for i in range(13):
            b(((i-6)*.063,0,0),(.033,.432,.016),'steel cover')
        b((0,0,.006),(.816,.029,.016),'steel cover')
        for x in (-.416,.416):
            for y in (-.217,.217):
                post(x,y,-.011,.004,.014,'black',n=6)


def rack(v,hit):
    if hit and v==2:
        # A bare inverted-U stand folds down, but a bike cannot appear.
        with frame((0,0,.057),(-1.27,0,.12)):
            rack(2,False)
    elif hit:
        # Prefer the clear pavement side over the parking lane.
        with frame((0,0,.208),(-1.464,0,.095)):
            streets.bike()
    elif v==2:
        for x in (-.377,.377):
            post(x,0,0,.723,.031)
            post(x,0,0,.031,.078)
        tube([(.377*cos(j*pi/12),0,.723+.193*sin(j*pi/12)) for j in range(13)],.031,'steel')
    else:
        streets.bike()
        for x in (-.29,.29):
            post(x,.125,0,.031,.078)
        tube([(-.255,.143,.541),(-.419,.04,.44),(-.399,-.077,.467),(-.182,-.074,.533),
              (-.232,.087,.573),(-.255,.143,.541)],.012,IRON)
        for x,side in [(-.531,-1),(.531,1)]:
            b((x+.26*side,0,.366),(.031,.069,.053),ORANGE if side<0 else PAPER)


KINDS = {'mailbox':mailbox,'cabinet':cabinet,'meter':meter,'rack':rack,
         'bollard':bollard,'cone':cone,'barricade':barricade,'parcel':parcel,
         'fountain':drink,'sign':post_sign,'recycle':waste,'drain':drain,
         'charger':lambda v,h:meter(v,h,True),'bench':lambda v,h:bench(v,h),
         'stop':lambda v,h:post_sign(v,h,True)}


def bench(v,hit):
    if hit:
        with frame((0,0,.371),(-1.34,0,-.107)):
            streets.bench()
    else:
        streets.bench()


def draw(kind, variant, damaged):
    for color in (BLUE,ORANGE,SILVER,PAPER,YELLOW):
        material(color,color,.456,.28,.21,28)
    KINDS[kind](variant,damaged)


def frontage(address, rows, hit):
    """Dress two façades and an alley mouth in the local block frame.

    Fixed clearances correspond to standard_block. The north frontage is
    rotated 180 degrees, so its left and right lot order is reversed.
    """
    for half, pair in enumerate(((0,1),(3,2))):
        rng=Random(f'{address}/{half}/curb')
        risk=Random(f'{address}/{half}/movement')
        left,right=[rows.get(slot, {}) for slot in pair]
        a,c=left.get('category','Park'),right.get('category','Park')
        def add(kind,x,y=-33.013,angle=pi,v=None):
            if v is None:
                v=rng.randrange(3)
            return place(kind,x,y,0,angle,v)

        with frame((0,0,0),(0,0,pi*half)):
            # Keep [-12,-9], [20.5,22.8] free for tree pits. The shelter,
            # when present, uses [5.36,11.58]. Corner ramps occupy [30,32].
            if a in ('Retail','Offices','Hotels'):
                add('meter',-12.87)
                add('rack',-16.37,v=rng.randrange(2))
            elif a=='Housing':
                if rng.random()<.44:
                    add('mailbox',-16.09)
                else:
                    add('rack',-15.31)
            elif a=='Industry':
                for p in (-17.8,-16.147,-14.51):
                    add('bollard',p,v=2)
            else:
                add('bench',-16.84)
                add('fountain',-14.93)

            # Preserve the baseline fittings even when a work zone is
            # added. Only deploy barriers in gaps without fixed furniture.
            if a in ('Housing','Civic','Retail') and rng.random()<.36:
                add('parcel',-22.38)
            elif rng.random()<.49:
                add('recycle',-23.08)
            elif hit and risk.random()<.63:
                place('barricade',-22.68,-33.159,0,.043)
                for idx,x in enumerate((-24.44,-23.72,-21.11)):
                    place('cone',x,-32.98,0,.151*idx,idx,idx==0 and risk.random()<.3)

            if c in ('Civic','Park','Hotels','Retail'):
                add('bench',18.51)
                add('recycle',15.88)
            elif c=='Offices':
                add('rack',15.08,v=1)
                add('rack',17.16,v=2)
                add('rack',19.18,v=0)
            elif c=='Housing':
                add('mailbox' if rng.random()<.28 else 'bench',17.58)
            elif c=='Industry':
                add('cabinet',16.31)
            if c in ('Retail','Hotels','Offices'):
                add('charger' if rng.random()<.27 else 'meter',23.81)
            elif c in ('Park','Civic'):
                add('rack',24.11)
            if rng.random()<.33:
                add('sign',28.67,angle=pi/2)
            if not half:
                add('cabinet',-29.237)

            # The access lane crosses local y=[-6,6]. Paired short posts
            # delimit each apron, leaving the full width open for traffic.
            with frame((0,0,0),(0,0,pi/2)):
                if c=='Industry' or rng.random()<.5:
                    for s in (-1,1):
                        add('bollard',6.58*s,v=2 if c=='Industry' else 0)
                if rng.random()<.41:
                    add('recycle',-11.34)
                if c in ('Offices','Hotels','Retail'):
                    add('meter',-16.21)
                if rng.random()<.25:
                    add('charger',17.284)
                elif rng.random()<.25:
                    add('rack',17.96)

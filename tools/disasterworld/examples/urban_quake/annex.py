"""Service rooms and continuous stairs in the rear 10 m of the building.

All coordinates are in the same floor-local frame as interiors.py. The slot in
the *next* slab is x=[5.6,9.4], y=[12.5,16.4]. The upper landing is part of
that slab, not part of the stair mesh.
"""
from math import pi
from random import Random
from geo import box, rod, poly, light, frame, group

PAINT = '#eeeae1'
TRIM = '#384345'
FABRIC = '#637880'
STRIPE = '#e9ba51'
ACCENT = ('#295549', '#245775', '#954834', '#254560', '#485c34', '#8f4631', '#3d766e', '#ab5138')


def wall(a, b, y, mat=PAINT):
    mid = (a+b)/2
    box((mid,y,1.67),(b-a,.14,3.34),mat)
    box((mid,y,.07),(b-a,.165,.14),TRIM)


def passage(a,b,y,x,width,mat):
    left,right = x-width/2, x+width/2
    wall(a,left-.045,y)
    wall(right+.045,b,y)
    box((x,y,2.895),(width+.09,.14,.89),PAINT)
    box((x,y,2.41),(width+.09,.18,.08),mat)
    for xx in (left-.0225,right+.0225):
        box((xx,y,1.185),(.045,.18,2.37),mat)


def fitting(x,y,z,power):
    box((x,y,z-.043),(1.49,.25,.086),TRIM)
    box((x,y,z-.095),(1.43,.219,.018),'cool' if power else '#dedbd5')
    if power:
        light((x,y,z-.13),power,1.15,(1,.921,.823))


def stair(level,accent):
    # Clear well width 3.8 m. Each flight has ten 180 mm rises and nine
    # 280 mm goings. The 1.38 m intermediate landing supplies the tenth rise.
    for x in (5.52,9.48):
        box((x,13.87,1.67),(.16,5.62,3.34),PAINT)
        box((x,13.87,1.79),(.178,5.62,.19),accent)
    passage(5.44,9.56,11,7.5,1.65,accent)
    box((7.5,10.911,2.86),(1.55,.05,.42),accent)
    box((7.5,15.71,1.705),(3.8,1.38,.19),'concrete')
    box((6.52,15.059,1.803),(1.81,.045,.006),STRIPE)
    # Structural waist with vertical cuts where it meets the landings.
    faces=[(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
    for x,y,z,az in ((6.52,12.5,0,0),(8.48,15.02,1.8,pi)):
        with frame((x,y,z),rot=(0,0,az)):
            verts=[(dx,dy,dz) for dy,dz in ((0,-.19),(2.52,1.43),(2.52,1.62),(0,0))
                   for dx in (-.92,.92)]
            verts=[verts[j] for j in (0,1,3,2,6,7,5,4)]
            poly(verts,faces,'concrete')
            for j in range(9):
                y0,h=.28*j,.18*j
                box((0,y0+.14,h+.082),(1.84,.28,.196),'concrete')
                box((0,y0+.14,h+.182),(1.84,.28,.018),TRIM)
                box((0,y0+.029,h+.193),(1.78,.038,.005),STRIPE)
            for side in (-1,1):
                xx=side*.839
                for j in (0,3,6,8):
                    h=.18*j+.18
                    box((xx,.28*j+.036,h+.45),(.042,.042,.9),TRIM)
                for h in (.56,1.08):
                    rod((xx,0,h),(xx,2.52,h+1.62),.026,'steel',n=8)
                if side==1:
                    # Infill on the open inner stringer.
                    for j in range(9):
                        for d in (.13,.22):
                            rise=.18*j+.18
                            height=.377+d*.18/.28
                            box((xx,.28*j+d,rise+height/2),(.023,.023,height),TRIM)
                else:
                    rod((xx,2.52,1.8),(xx,2.52,2.70),.024,TRIM,n=6)
    for xx in (5.71,6.61,7.5,8.39,9.29):
        box((xx,16.31,2.34),(.05,.05,1.08),TRIM)
    for h in (2.11,2.48,2.88):
        rod((5.71,16.31,h),(9.29,16.31,h),.029,'steel',n=8)
    # Wall-mounted light over the intermediate landing. A ceiling fixture here
    # would be floating in the stair opening.
    box((7.5,11.10,2.73),(1.39,.066,.29),TRIM)
    box((7.5,11.144,2.73),(1.29,.026,.222),'cool')
    with frame((7.5,11.21,2.74),rot=(1.13,0,0)):
        light((0,0,0),128,1.04,(1,.939,.837))


def shelf(x,y,rng,damaged):
    """Two bays of labelled stock, with dropped cartons below a failed shelf."""
    with frame((x,y,0)):
        for dx in (-1.48,0,1.48):
            for dy in (-.352,.352):
                box((dx,dy,1.19),(.054,.054,2.38),TRIM)
        for j in range(5):
            z=.115+.54*j
            box((0,0,z),(3.02,.69,.056),'steel')
            if j==4:
                break
            for k in range(4):
                xx=(k-1.5)*.72
                h=rng.uniform(.245,.46)
                angle=rng.uniform(-.06,.06)
                col=rng.choice(('#bb905f','#cfad84','#b59d82','#d2bc9d'))
                p=(xx,.015,z+.029)
                if damaged and (j+k)%3==0:
                    p=(xx+.22,-.96-.59*(j//3),0)
                    angle+=.38
                with frame(p,rot=(0,0,angle)):
                    box((0,0,h/2),(.62,.54,h),col)
                    box((0,0,h+.002),(.069,.54,.004),'#98734e')
                    box((.144,-.272,.55*h),(.184,.006,.107),'white')


def lounge(x,y,accent,damaged):
    with frame((x,y,0)):
        box((0,0,.755),(2.85,1.13,.069),'oak')
        for side in (-1,1):
            box((1.08*side,0,.362),(.103,.91,.724),TRIM)
            for j in (-1,0,1):
                fall=damaged and j==-1 and side<0
                with frame((.879*j,side*(1.62 if fall else .895),.26 if fall else 0),
                           rot=(-pi/2 if fall else 0,0,pi if side<0 else 0)):
                    box((0,0,.468),(.496,.489,.074),FABRIC)
                    box((0,.217,.705),(.496,.064,.424),accent)
                    for dx in (-.21,.21):
                        for dy in (-.197,.197):
                            box((dx,dy,.216),(.038,.038,.432),TRIM)
            box((side*.785,.127,.803),(.34,.454,.025),accent,rot=(0,0,side*.19))
            rod((side*1.04,-.332,.79),(side*1.04,-.332,.916),.054,PAINT,n=8)
            rod((side*1.04,-.332,.916),(side*1.04,-.332,.918),.044,'walnut',n=8)


def utility(x,y,laundry,accent):
    with frame((x,y,0)):
        box((0,0,.453),(3.61,.718,.906),TRIM)
        box((0,0,.951),(3.68,.774,.09),'concrete')
        for j in range(5):
            dx=(j-2)*.72
            wash=laundry and j<2
            box((dx,-.377,.482),(.698,.045,.837),'white' if wash else accent)
            box((dx,-.416,.788),(.286,.05,.043),'steel')
            if wash:
                for depth,r,m in ((.412,.248,'steel'),(.43,.205,'black')):
                    rod((dx,-depth,.441),(dx,-depth-.022,.441),r,m,n=14)
            else:
                box((dx,.111,1.956),(.711,.462,.933),'oak')
                box((dx,-.136,1.624),(.252,.049,.031),TRIM)
        box((1.035,0,1.004),(.939,.53,.02),'steel')
        box((1.035,0,1.018),(.861,.458,.01),TRIM)
        rod((1.035,.291,.993),(1.035,.291,1.32),.024,'steel',n=6)
        rod((1.035,.291,1.32),(1.035,.008,1.32),.02,'steel',n=6)


def annex(i,level,damaged,halfwidth):
    edge=halfwidth-.24
    rng=Random(2417+101*i+level+int(halfwidth)*31)
    accent=ACCENT[i]
    laundry=level>0 and i in (0,3,4,7)
    with group('Stairs %02d' % (level+1)):
        stair(level,accent)
    with group('Service %02d' % (level+1)):
        # Hall links the stair and service rooms to both entrances.
        passage(-edge,edge,7,0,2.4,TRIM)
        # Continue the west return from the front rooms up to the casing.
        box((-1.343,6.825,1.67),(.154,.21,3.34),PAINT)
        passage(-edge,-1.34,9.47,-3.11,1.48,TRIM)
        box((-1.41,13.14,1.67),(.14,7.2,3.34),PAINT)
        box((-1.325,13.14,.079),(.03,7.2,.158),TRIM)
        box((-3.11,9.382,2.852),(1.684,.05,.388),accent)
        # Partial utility wall with passage off the rear hall.
        passage(1.34,5.44,11,2.39,1.22,TRIM)
        box((1.41,13.905,1.67),(.14,5.67,3.34),PAINT)
        utility(3.46,16.24,laundry,accent)
        for j in range(5):
            y=11.77+.459*j
            box((5.099,y,1.007),(.63,.444,2.014),accent)
            box((4.773,y,1.009),(.032,.415,1.91),'steel')
            box((4.744,y-.119,.975),(.032,.039,.143),TRIM)
            for h in (1.73,1.79,1.85):
                box((4.753,y,h),(.013,.266,.021),TRIM)
        # Set stock against the solid partition. The lounge faces the rear windows.
        with frame((-edge+2.32,9.99,0),rot=(0,0,pi)):
            shelf(0,0,rng,damaged)
        lounge(-5.52,13.82,accent,damaged)
        if edge>11.7:
            with frame((-edge+.677,13.91,0),rot=(0,0,pi/2)):
                shelf(0,0,rng,False)
        if edge>11.1:
            with frame((10.066,14.06,0),rot=(0,0,pi/2)):
                shelf(0,0,rng,damaged and level==0)
        # Service corridor bench and memo board.
        x=-edge+2.75
        box((x,8.999,.445),(3.3,.518,.081),'oak')
        for off in (-1.32,1.32):
            box((x+off,8.999,.202),(.107,.424,.404),TRIM)
        box((x,9.349,1.754),(3.12,.093,1.318),TRIM)
        box((x,9.297,1.754),(3.024,.016,1.216),'#b0906b')
        for j in range(7):
            box((x-1.226+.395*j,9.279,1.72+rng.uniform(-.24,.24)),(.297,.01,.42),
                rng.choice((PAINT,'white','#e3d189')),rot=(0,rng.uniform(-.14,.14),0))
        fitting(-5.41,8.19,3.34,0 if damaged else 150)
        fitting(4.05,8.87,3.34,207)
        fitting(-5.68,13.76,3.34,269)
        fitting(3.42,13.7,3.34,117)

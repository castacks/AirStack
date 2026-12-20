"""Residential pools. Coordinates are metres relative to the local level pad.

The buried shells need a terrain opening under the deck. The thin steel tank
sits on top of the lawn. Exposure is evaluated by the caller at each fixture.
"""
from functools import lru_cache
from math import atan2, cos, sin, pi, tau, hypot
from random import Random

import geo
from geo import box, rod, poly, frame


_AXES = {'rect':(1.96,3.04), 'oval':(2.06,3.16)}


def _buried_level(hazard,grade):
    return -.082 - ((0,.03,.14,.39)[grade] if hazard=="earthquake" else 0)


def support(style,hazard,grade,seed,angle,x,y):
    """Local surface for incoming debris. Coordinates include the deck."""
    if style == 'round':
        r = hypot(x,y)
        if r>2.62:
            return None
        _,_,rim,_,sides,z = _profile(hazard,grade,seed,angle)
        p = (atan2(y,x)%tau)*96/tau
        i = int(p)
        t = p-i
        radius = (1-t)*hypot(*sides[i%96])+t*hypot(*sides[(i+1)%96])
        if r < radius-.024:
            return z
        return (1-t)*rim[i%96][2]+t*rim[(i+1)%96][2]
    if abs(x)>3 or abs(y)>4:
        return None
    a,b = _AXES[style]
    def inside(inset):
        if style == 'oval':
            return (x/(a+inset))**2 + (y/(b+inset))**2 <= 1.
        return hypot(max(0,abs(x)-a+.31),max(0,abs(y)-b+.31)) < .31+inset
    if inside(0.):
        return _buried_level(hazard,grade)
    return .065 if inside(.225) else .045


def _rim(style, a, b, r):
    """Counterclockwise, with exact corners on the outer rectangular apron."""
    if style == "oval":
        return [(a*cos(i*tau/64), b*sin(i*tau/64)) for i in range(64)]
    # A rounded vinyl shell inside a rectangular deck. Use matching indices
    # for the coping joints, deck borders and faces of the lining.
    corner = [(a, (b-r)*i/6) for i in range(6)]
    corner += [(a-r+r*cos(pi*i/8), b-r+r*sin(pi*i/8)) for i in range(5)]
    corner += [((a-r)*i/6, b) for i in range(5, 0, -1)]
    half = corner + [(0,b)] + [(-x,y) for x,y in corner[:0:-1]]
    return half + [(-x,-y) for x,y in half]


def _ring(path, z):
    return [(x,y,z) for x,y in path]


def _band(outer, inner, mat):
    poly(outer + inner, geo.strip(len(outer)), mat)


def _water(outline, z, hazard, grade, tint):
    # Keep a representative colour for the constant USD preview. A little
    # light passes through the water to reveal the steps at the shallow end.
    clean = ('#397a84','#347881','#387a78')[tint]
    if grade == 0:
        colour = clean
    elif hazard == "fire":
        colour = ('#496e6e','#445751','#343e39')[grade-1]
    elif hazard in ("hurricane","flood"):
        colour = ('#486c63','#595e4e','#574f41')[grade-1]
    else:
        colour = (clean,'#426c6a','#405856')[grade-1]
    name = f"water basin {colour} {grade}"
    if name not in geo.mats:
        geo.material(name, colour, .086 + .025*grade, noise=.45, scale=3.7)
        nodes = geo.mats[name].node_tree.nodes
        bs = nodes.get('Principled BSDF')
        bs.inputs["IOR"].default_value = 1.333
        bs.inputs["Transmission Weight"].default_value = max(.04,.42-.13*grade)
        bs.inputs["Alpha"].default_value = .83+.05*grade
        nodes.get('Bump').inputs['Distance'].default_value = .025
    poly(_ring(outline,z), [tuple(range(len(outline)))], name)


def _ladder(y, bend):
    # Pair of continuous stainless return rails with anchored sockets.
    for x in (-.244,.244):
        rod((x,y+.34,.045),(x,y+.34,.076),.066,'steel',16)
        pts = [(x,y+.34,.076)]
        for i in range(13):
            a = pi*i/12
            z = .52+.3*sin(a)
            pts.append((x+bend*(z-.1), y+.04+.3*cos(a), z))
        pts.append((x,y-.26,-.95))
        for p,q in zip(pts,pts[1:]):
            rod(p,q,.023,'steel')
    for j in range(4):
        z = -.083-.247*j
        box((bend*.52*(z+.95)/1.47,y-.26,z),(.49,.106,.038),'#b9c3c6')


def _crack(p, q, rng):
    x,y = p
    dx,dy = q[0]-x, q[1]-y
    pts = [(x,y,.047)]
    for j in range(1,9):
        r = rng.uniform(-.088,.088) if j<8 else 0
        pts.append((x+j*dx/8-r*dy, y+j*dy/8+r*dx, .047))
    for p,q in zip(pts,pts[1:]):
        rod(p,q, rng.uniform(.006,.017), '#423b30', 5)


def _buried(style, hazard, grade, direction, tint, rng):
    oval = style == "oval"
    a,b = _AXES[style]
    path = _rim(style,a,b,.31)
    lip = _rim(style,a+.225,b+.225,.535)
    deck = [(3*i/8,4.) for i in range(8,-9,-1)]
    deck = [(3.,i/2) for i in range(8)] + deck + [(-3.,i/2) for i in range(7,0,-1)]
    deck += [(-x,-y) for x,y in deck]
    ash = grade if hazard == 'fire' else 0
    dusty = ('#baafa0','#ada395','#92897e','#756c60')[ash]
    slab = geo.material('cast pool terrace '+str(ash),dusty,.81,noise=.42+.25*ash,scale=6/(1+ash))
    if ash>1:
        edge = geo.material('cast pool coping smoke','#9a9083',.79,noise=.97,scale=2)
    else:
        edge = geo.material('cast pool coping '+str(tint),
                        ('#d7cbb3','#bbbdb5','#cec7bd')[tint],.79,noise=.21,scale=18)
    tile = ('#356077','#286875','#3e6260')[tint]
    # Floor slopes from the entrance to the deep end.
    floor = [(x,y,-1.36-.119*y) for x,y in path]
    poly(floor,[tuple(range(64))],'#98b7ba')
    _band(_ring(path,-.18),floor,'#a3c4c8')
    _band(_ring(path,.007),_ring(path,-.18),tile)
    _band(_ring(deck,-.145),_ring(deck,.045),slab)
    _band(_ring(deck,.045),_ring(lip,.045),slab)
    _band(_ring(lip,.045),_ring(lip,.065),edge)
    _band(_ring(lip,.065),_ring(path,.065),edge)
    _band(_ring(path,.065),_ring(path,.007),edge)
    # Movement joints in the apron and mortar between coping blocks.
    for i,(p,q) in enumerate(zip(path,lip)):
        if i%8 == 0:
            rod((deck[i][0]*.998,deck[i][1]*.998,.045),(*q,.045),.005,'#7a736a',5)
        if i%2 == 0:
            rod((*p,.065),(*q,.065),.003,'#80796c',5)
    rod((a+.45,.96,.045),(a+.45,.96,.053),.119,'#999c94',24)
    rod((a+.45,.96,.053),(a+.45,.96,.056),.107,'#d7d5c8',24)
    if not oval:
        for i in range(4):
            y,z = -b+.16+.32*i,-.255-.236*i
            box((0,y,z-.156),(2*a-.019,.323,.312),'#c3d9d8')
            box((0,y+.132,z+.001),(2*a-.022,.027,.007),tile)
    bend = 0
    if grade >= 2 and hazard in ("tornado","hurricane"):
        bend = (.25 if grade==2 else .81)*cos(direction)
    _ladder(b,bend)
    if grade and hazard == "earthquake":
        for j in range(grade):
            i = rng.randrange(64)
            _crack(lip[i],(deck[i][0]*.993,deck[i][1]*.993),rng)
    # Roof fragments and ash contaminate standing water. Avoid emptying
    # an intact buried pool simply because the house lost its roof.
    level = _buried_level(hazard,grade)
    _water(path,level,hazard,grade,tint)
    if grade:
        _deck_debris(deck,lip,hazard,grade,direction,rng)
    return a,b,level


@lru_cache(maxsize=128)
def _profile(hazard, grade, seed, direction):
    # A light steel shell can buckle on the impacted side. The liner and
    # water follow its *actual* deformed outline at the remaining waterline.
    hot = hazard == 'fire'
    bend = 0. if hazard in ("ash","flood") else (0,.036,.28,.9)[grade]
    if hot:
        bend *= .58
    phase = Random(f"pool/{seed}/{hazard}/buckling").random()*tau
    bottom, shoulder, rim, sides, scores = [],[],[],[],[]
    for i in range(96):
        t = i*tau/96
        # Incoming debris strikes the side facing the source.
        f = max(0,min(1,(.18-cos(t-direction))*.93+.17*sin(5*t+phase)))
        crush = f*bend*(.91+.09*sin(9*t+phase))
        def point(r,z):
            return (r*cos(t),r*sin(t),z)
        bottom.append(point(2.55,.012))
        shoulder.append(point(2.55-.32*crush,.6-.48*crush))
        rim.append(point(2.55-.64*crush,1.19-1.05*crush))
        scores.append(f*grade)
    lost = (0,.01,.11,.51)[grade] if hot else 0
    level = min(1.1-lost,min(v[2] for v in rim)-.06)
    for i in range(96):
        p,q = bottom[i],shoulder[i]
        if level > q[2]:
            p,q = q,rim[i]
        h = (level-p[2])/(q[2]-p[2])
        sides.append((p[0]+h*(q[0]-p[0]),p[1]+h*(q[1]-p[1])))
    return bottom,shoulder,rim,scores,sides,level


def _tank(hazard, grade, seed, direction, tint):
    bottom,shoulder,rim,scores,sides,level = _profile(hazard,grade,seed,direction)
    hot = hazard == 'fire'
    paint = geo.material('steel pool wall '+str(tint),
                         ('#999e98','#b1afa3','#82939c')[tint],.46,.24,.23,6)
    liner = '#436e87'
    scorched = geo.material('steel pool smoke','#544b3e',.76,.15,1.45,2.2)
    discoloured = geo.material('steel pool stain','#7e7263',.68,.14,.96,3.8)
    for i in range(96):
        j=(i+1)%96
        dark = hot and scores[i]>1.23
        finish = scorched if dark else discoloured if hot and scores[i]>.69 else paint
        rail = '#514842' if dark else '#e0dfd6'
        for lo,hi in ((bottom,shoulder),(shoulder,rim)):
            face = [lo[i],lo[j],hi[j],hi[i]]
            poly(face,[(0,1,2),(0,2,3)],finish)
            poly([(x*.996,y*.996,z) for x,y,z in face],
                 [(2,1,0),(3,2,0)],'#38332f' if dark else liner)
        if i%6 == 0:
            for lo,hi in ((bottom,shoulder),(shoulder,rim)):
                rod(lo[i],hi[i],.061,rail,6)
        if scores[i] < 2.58 or hot or hazard=='flood':
            rod(rim[i],rim[j],.063,rail,7)
    poly(bottom,[tuple(range(96))],liner)
    _water(sides,level,hazard,grade,tint)
    # Move the ladder with its supporting rim where the wall folds.
    _,y,z = rim[72]
    rail = '#66594d' if hot and scores[72] > 1.2 else 'steel'
    for x in (-.24,.24):
        rod((x,-3.12,.005),(x,y-.086,z+.407),.028,rail)
        rod((x,y-.086,z+.407),(x,y+.18,z+.407),.028,rail)
        rod((x,y+.18,z+.407),(x,y+.39,.142),.028,rail)
    for i in range(1,5):
        k=i/5
        box((0,-3.12+k*(y+3.034),k*(z+.407)),(.49,.148,.045),rail)
        box((0,y+.39-.21*k,.142+k*(z+.265)),(.49,.148,.045),rail)
    reach = min(hypot(x,y) for x,y in sides)
    return reach,reach,level


def _deck_debris(deck, lip, hazard, grade, angle, rng):
    """Heavier fragments stop on the apron. Ash collects around burned wood."""
    fire = hazard == 'fire'
    if hazard in ('earthquake','ash','flood'):
        return
    if fire:
        soot = geo.material('pool ash spatter','#36332e',.97,noise=1.3,scale=12)
        bs = geo.mats[soot].node_tree.nodes.get('Principled BSDF')
        bs.inputs['Alpha'].default_value = .61
    for j in range((0,1,4,8)[grade]):
        # Select an upwind edge, aligned with the corresponding coping sample.
        t = angle+pi+rng.gauss(0,.96)
        i = round(64*t/tau)%64
        x,y = deck[i]
        u,v = lip[i]
        f = rng.uniform(.36,.64)
        px,py = x+f*(u-x),y+f*(v-y)
        # Keep stock within the deck, even for the tight rectangular corners.
        yaw = angle + rng.uniform(-1.33,1.33)
        length = min((3-abs(px)-.11)/max(.01,abs(cos(yaw))),
                     (4-abs(py)-.11)/max(.01,abs(sin(yaw))),
                     rng.uniform(.23,1.47))
        with frame((px,py,.045), (0,0,yaw)):
            if fire:
                for k in range(5):
                    center = rng.uniform(-.25,.25)*length
                    width = rng.uniform(.043,.097)
                    path = [(center+length*.25*cos(i*tau/17),
                             width*sin(i*tau/17)*rng.uniform(.43,1.12),
                             .0007+.00019*k+.00008*j) for i in range(17)]
                    poly(path,[tuple(range(17))],soot)
            wood = rng.choice(('#383026','#211f1a','#49413a') if fire else
                              ('#99774f','#ab946e','#775a41','#655b50'))
            for k in range(rng.randint(1,3)):
                box((rng.uniform(-.06,.06)*length,.04*(k-1),.024+.00051*j),
                    (length*rng.uniform(.52,1.),.04,.046),wood)


def _scatter(style, hazard, grade, a, b, z, angle, rng):
    """Windborne rafters, vegetation, ash and spalled coping in local metres."""
    fire = hazard in ('fire','ash')
    quake = hazard == 'earthquake'
    if fire:
        colours = ('#312a24','#221f1b','#736d63','#9a9489')
    elif quake:
        colours = ('#998c7a','#ab9e8c','#c1b5a4')
    else:
        colours = ('#685139','#8a775c','#5d6038','#504932')
    # Fine wrack and ash sort against the downwind waterline. Keep every
    # sample inside the shell; don't scatter across the entire lawn.
    for i in range((0,26,96,215)[grade]):
        t = rng.gauss(angle,.86) if rng.random()<.73 else rng.random()*tau
        r = .95-rng.random()**2*.83
        x,y = a*r*cos(t),b*r*sin(t)
        height = z
        if style != 'round' and i%3 == 0:
            x,y = rng.uniform(-2.83,2.83),rng.uniform(-3.83,3.83)
            if max(abs(x)-a,abs(y)-b) < .3:
                continue
            height = .045
        s = rng.uniform(.018,.106) * (1.6 if quake else 1.)
        if quake and height != .045:
            # Masonry fragments sink. Confine them to the cracked deck.
            continue
        v = angle + rng.uniform(-1.5,1.5)
        with frame((x,y,height+.002+rng.random()*.004),(0,0,v)):
            if quake:
                box((0,0,s*.14),(s,.72*s,.28*s),rng.choice(colours))
            else:
                poly([(-s,0,0),(-.31*s,-.38*s,0),(.9*s,-.1*s,0),
                      (.3*s,.28*s,.11*s),(0,0,.15*s)],
                     [(j,(j+1)%4,4) for j in range(4)],rng.choice(colours))
    if quake or hazard in ('ash','flood'):
        return
    for i in range((0,1,5,10)[grade]):
        t = angle + rng.uniform(-1.4,1.4)
        radius = rng.uniform(.09,.76)
        x,y = a*radius*cos(t), b*radius*sin(t)
        v = angle+rng.gauss(0,.66)
        length = min((1-radius)*min(a,b)*1.66,
                     rng.uniform(.42,1.89)*(.54 if fire else 1.))
        with frame((x,y,z+.009+.001*i),(0,rng.uniform(-.032,.032),v)):
            if i%3 == 0:
                bark = '#302821' if fire else '#5d4a36'
                rod((-length/2,0,0),(length/2,0,.01),.032,bark,7,.011)
                rod((-.13*length,0,.004),(.32*length,.23*length,.03),.018,bark,6,.005)
            else:
                # Staggered lengths leave splintered ends on broken boards.
                wood = rng.choice(('#332a24','#28231f') if fire else
                                  ('#8d704b','#ac8955','#776047','#b2a48e'))
                width = rng.uniform(.071,.175)
                for j in range(3):
                    box((rng.uniform(-.03,.03),(j-1)*width/3,0),
                        (length*rng.uniform(.85,1.),width/3,.036),wood)


def draw(style, hazard, grade, seed, angle, depth=0., water=None):
    """Build a seeded pool with local exposure 0–3 and drift angle in radians."""
    if style not in ('rect','oval','round'):
        raise ValueError(f'Unknown pool type {style!r}')
    tint = Random(f'pool/{seed}/finish').randrange(3)
    rng = Random(f'pool/{seed}/{hazard}/damage')
    if not grade:
        hazard,angle = 'none',0
    if style == 'round':
        # Shallow water around a steel tank neither peels the rim nor
        # dumps roof boards into the basin. Leave mud on the outer wall.
        if hazard=='flood' and depth<1.19:
            _tank('none',0,seed,0.,tint)
            mud=geo.material('Pool sediment','#716049',.82,noise=.84,scale=9)
            edge=[(2.554*cos(tau*i/96),2.554*sin(tau*i/96)) for i in range(96)]
            h=[water(x,y) if water else depth for x,y in edge]
            lower=[(x,y,max(.01,z-.018)) for (x,y),z in zip(edge,h)]
            upper=[(x,y,min(1.19,z+.042)) for (x,y),z in zip(edge,h)]
            faces=[f for i,f in enumerate(geo.strip(96))
                   if min(h[i],h[(i+1)%96])>.03 and abs(h[i]-h[(i+1)%96])<.02]
            if faces:poly(lower+upper,faces,mud)
            return
        a,b,z = _tank(hazard,grade,seed,angle,tint)
    else:
        a,b,z = _buried(style,hazard,grade,angle,tint,rng)
    if grade:
        _scatter(style,hazard,grade,a,b,z,angle,rng)

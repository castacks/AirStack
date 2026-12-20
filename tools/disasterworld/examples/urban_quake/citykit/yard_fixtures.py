"""Local damage variants for the yard fixtures in suburb_yards and landscape.

The placement pass supplies the incoming hazard's direction of travel in the
fixture frame and a *local* grade. The same seed keeps weak corners, door
hinges and the preferred fall direction stable as exposure increases.
"""
from math import cos, sin, pi, tau, sqrt
from random import Random

import geo
from geo import box, frame, poly, rod
from landscape import IRON


CHAR = 'Carbonized stud'
SOOT = 'Shed soot'
ASH = 'Fallen ash'
WOOD = 'Splintered stud'
TRIM = '#d9d3bc'
ROOF = 'roof membrane'


def _stain(rng, x, y, z, rx, ry, mat):
    p = [(x, y, z + .009)]
    for i in range(10):
        t = i*tau/10
        d = rng.uniform(.64, 1.12)
        p.append((x + rx*d*cos(t), y + ry*d*sin(t), z))
    poly(p, [(0, i+1, (i+1)%10+1) for i in range(10)], mat)


def _door(s, paint, trim):
    box((s*.416, 0, 1.02), (.817, .045, 2.04), paint)
    for t in (-1, 1):
        box((s*.416, -.04, 1.02+t*.973), (.83, .049, .09), trim)
        box((s*(.416+t*.368), -.04, 1.02), (.081, .05, 2.03), trim)
    box((s*.417, -.042, 1.02), (.082, .049, 2.091), trim, (0, -s*.371, 0))
    box((s*.766, -.084, 1.026), (.031, .042, .184), 'black')


def _scorch(start, end, slope, run, level, score):
    """Trace an irregular burn front over the roofing in the shed frame.

    Interpolate the boundary within triangles so the mask survives a USD
    preview without depending on the Blender material nodes.
    """
    n, m = 13, 5
    pts = []
    for j in range(m+1):
        for i in range(n+1):
            x = run*slope*i/n
            y = start + (end-start)*j/m
            value = score(x,y) + .033*sin(23*x+17*y) + .02*sin(9*x-15*y)
            pts.append((x,y,value+.34*level))
    for h, cut, mat in ((.044,.91,SOOT),(.045,1.06,CHAR)):
        for j in range(m):
            for i in range(n):
                k = i + j*(n+1)
                for ids in ((k,k+1,k+n+2),(k,k+n+2,k+n+1)):
                    p = pts[ids[-1]]
                    outline = []
                    for idx in ids:
                        q = pts[idx]
                        if (p[2]>cut) != (q[2]>cut):
                            t = (cut-p[2])/(q[2]-p[2])
                            outline.append((p[0]+t*(q[0]-p[0]),p[1]+t*(q[1]-p[1])))
                        if q[2] > cut:
                            outline.append(q[:2])
                        p = q
                    if outline:
                        verts = [(x,y,2.982-.41*abs(x)+h) for x,y in outline[::slope]]
                        poly(verts,[tuple(range(len(verts)))],mat)


def _shed(rng, fire, quake, level, angle, paint):
    # The slab, lap spacing, eaves and doors match _garden_shed. Replace
    # the solid core with timber framing before opening the shell.
    box((0, 0, .05), (3.55, 2.91, .10), SOOT if fire and level == 3 else 'concrete')
    a = angle + rng.uniform(-.24, .24)
    u, v = cos(a), sin(a)
    span = 1.62*abs(u) + 1.32*abs(v)
    phase = rng.random()*tau

    def exposure(x, y):
        # Highest on the incident face, with some shelter at the rear.
        return .5 - .5*(u*x + v*y)/span + .085*sin(3.6*x + 2.5*y + phase)

    def finish(e, default):
        if fire:
            if e > 1.06 - .34*level:
                return CHAR
            if e > .86 - .34*level:
                return SOOT
        return default

    def height(e):
        if level == 3:
            return max(.04, (.68 if fire else 1.54) - 1.54*e)
        if level == 2:
            return max(.29, 2.96 - (2.48 if fire else 1.34)*e)
        return 3.2

    # Rack the structure about its sill. Keep support heights and adjoining
    # wall seams coherent by applying the same shear to all attached parts.
    with frame((0, 0, .10)):
        shear = (0 if fire else .026 if quake else .009)*level**2
        geo.M = geo.M @ geo.Matrix.Shear('XY', 4, (shear*u, shear*v))
        walls = ((0, -1.32, 0, 1.63), (0, 1.32, pi, 1.63),
                 (1.63, 0, pi/2, 1.32), (-1.63, 0, -pi/2, 1.32))
        supported = {1:set(), -1:set()}
        for face, (x, y, t, w) in enumerate(walls):
            with frame((x, y, 0), (0, 0, t)):
                # Stud bays either side of the double doors.
                n = 8 if face < 2 else 6
                def score(j):
                    return exposure(x+j*cos(t), y+j*sin(t))
                cols = [w*(2*i/n - 1) for i in range(n+1)]
                tops = []
                for i, j in enumerate(cols):
                    e = score(j)
                    peak = 2.26 + ((w-abs(j))*.41 if face < 2 else 0)
                    h = min(peak, height(e)*rng.uniform(.92, 1.09))
                    if face == 0 and abs(j) < .8:
                        h = 0 if h < 2.24 or min(height(score(-.815)),height(score(.815))) < 2.45 else h
                        base = 2.04
                    else:
                        base = 0.
                    if face > 1 and h >= 2.224:
                        supported[1 if x > 0 else -1].add(i if x > 0 else n-i)
                    tops.append(h)
                    if h <= base:
                        continue
                    box((j, .052, (h+base)/2), (.051, .092, h-base), finish(e, WOOD))
                    if i in (0, n):
                        l = min(h, 2.26)
                        box((j, 0, l*.5), (.081, .083, l), finish(e, TRIM))

                for i, (lo, hi) in enumerate(zip(cols, cols[1:])):
                    c = (lo+hi)*.5
                    e = score(c)
                    base = 2.04 if face == 0 and abs(c) < .81 else 0
                    top = min(tops[i:i+2])
                    if top <= base:
                        continue
                    box((c, .057, base+.023), (hi-lo, .089, .046), finish(e, WOOD))
                    if top >= 2.24:
                        box((c, .057, 2.23), (hi-lo, .089, .054), finish(e, WOOD))
                    loss = max(0, e + .43*level - 1.24) if level > 1 else 0
                    cap = top - loss*rng.uniform(.29, .78)
                    for k in range(16):
                        z = .071+k*.14
                        if z < base or z > cap:
                            continue
                        length = hi-lo-.001
                        if z > cap-.25 and cap < 2.18:
                            length *= rng.uniform(.32, .95)
                        b = lo + length/2 if score(lo) < score(hi) else hi - length/2
                        # Trace scorch across bays. Adjacent boards share
                        # most of the contour but retain individual streaks.
                        left = start = b-length/2
                        jitter = rng.uniform(-.026,.026)
                        step = length/(8 if fire else 1)
                        for m in range(8 if fire else 1):
                            q = left + (m+.5)*step
                            value = score(q) + .052*sin(3.4*z+q*2.7) + .04*sin(9*q-z) + jitter
                            tone = finish(value, paint)
                            if m and previous != tone:
                                end = left+m*step
                                box(((start+end)/2,0,z),(end-start,.023,.139),previous,(-.061,0,0))
                                start = end
                            previous = tone
                        end = b+length/2
                        box(((start+end)/2,0,z),(end-start,.023,.139),tone,(-.061,0,0))
                    if face < 2 and top > 2.24 and cap > 2.21:
                        # Clip the gable to the surviving posts.
                        poly([(lo, 0, 2.239), (hi, 0, 2.239), (hi, 0, tops[i+1]),
                              (lo, 0, tops[i])], [(0,1,2,3)], finish(e, paint))
                if face == 0:
                    for s in (-1,1):
                        e = score(s*.81)
                        if tops[4+2*s] < 2.035:
                            continue
                        opened = rng.uniform(.21, .63)*level if not fire and s*u > 0 else 0
                        with frame((s*.815, -.04, 0), (0, 0, s*opened)):
                            _door(-s, finish(e, paint), finish(e, TRIM))

        if level < 3:
            # Roof panels lift from the exposed edge first. Removing an
            # entire slope leaves ties and rafters visible across the void.
            for j in range(7):
                y = (j-3)*.44
                e = exposure(0, y)
                if j not in supported[-1] and j not in supported[1]:
                    continue
                if j in supported[-1] and j in supported[1]:
                    box((0, y, 2.248), (3.22, .047, .098), finish(e, WOOD))
                else:
                    # Broken ties hang from their surviving attachment. A
                    # roof cannot keep full spans over a missing wall.
                    side = 1 if j in supported[1] else -1
                    length = rng.uniform(.48,1.87)
                    # Once most of the opposite plate has burned through,
                    # even the surviving half folds into the shed.
                    failure = 1-len(supported[-side])/7
                    sag = .36 + .68*failure + .14*cos(phase+.61*j)
                    drop = sag + rng.uniform(.03,.21)
                    if j == 0 and sag > .45:
                        # The failed gable fell away with the end panel.
                        continue
                    with frame((side*1.58,y,2.248),(0,-side*drop,0)):
                        box((-side*length/2,0,0),(length,.047,.098),finish(e,WOOD))
                for s in (-1, 1):
                    e = exposure(1.41*s, y)
                    if j not in supported[s]:
                        continue
                    # The free ridge settles toward the missing wall.
                    # Pivot the deck and its rafter together at the eave.
                    if j in supported[-s]:
                        sag = 0
                    with frame((1.6*s,0,2.29),(0,-s*sag,0)):
                        with frame((-1.6*s,0,-2.29)):
                            box((.858*s, y, 2.566), (1.87, .057, .083), finish(e, WOOD), (0, s*.39, 0))
                            strip = .44 if j not in (0, 6) else .60
                            c = y if strip == .44 else y + (-.08 if j == 0 else .08)
                            damage = e + rng.uniform(-.09, .09)
                            limit = (.74 if level == 1 else .36) + (.12 if fire or quake else 0)
                            retained = 1.94
                            if damage > limit and not (fire and level == 1):
                                retained = max(0., 1.84 - 5.8*(damage-limit))
                            if sag > .58 and (j == 6 or cos(phase+1.21*j) > .72):
                                retained = 0
                            if retained:
                                x = retained*.5*cos(.39)
                                fascia = finish(damage-.16,ROOF) if fire else ROOF
                                box((x*s, c, 2.982-.41*x), (retained, strip-.001, .078), fascia, (0, s*.39, 0))
                                if fire:
                                    _scorch(c-strip*.5, c+strip*.5, s, 2*x, level, exposure)

    # Material that stays on the pad. Fire consumes most of the cladding;
    # wind leaves recognisable sheets, snapped studs and door hardware.
    u01 = rng.uniform
    if fire:
        for _ in range(30*level):
            x, y = u01(-1.42, 1.42), u01(-1.14, 1.14)
            if exposure(x,y) < .91-.33*level:
                continue
            _stain(rng,x,y,.1003,u01(.09,.4),u01(.05,.31),rng.choice((SOOT, CHAR, ASH)))
    if level == 3:
        # A charred or broken wall can drop as one unit. Keep part of the
        # framing together under the smaller fragments.
        for s in (-1,1):
            with frame((-.48*s*v,.48*s*u,.151),(0,-.08,a+s*u01(.17,.49))):
                for k in (-1,0,1):
                    box((0,k*.37,.016),(u01(1.43,2.02),.075,.094),CHAR if fire else WOOD)
                for k in range(6):
                    if rng.random() < .17:
                        continue
                    box((.167*k-.53,0,.082),(.143,u01(.71,1.1),.041),SOOT if fire else paint)
        if quake:
            # Gravity keeps larger sections of deck over the collapsed
            # walls than in the severe wind variant.
            for side in (-1,1):
                box((.61*side,.03,.29),(1.4,2.37,.083),ROOF,
                    (u01(-.09,.09),side*.18,u01(-.14,.14)))
        for j in range(5):
            x, y = u01(-.64,.64), u01(-.61,.61)
            with frame((x, y, .14+.028*j), (u01(-.09,.09), u01(-.11,.11), a+u01(-.94,.94))):
                box((0,0,0), (u01(.82,1.67),.72,.048), rng.choice((CHAR,SOOT)) if fire else ROOF)
                if not fire:
                    for i in (-1,1):
                        box((.35*i,0,.055), (.06,.72,.088), WOOD)
    for j in range((3, 23, 73)[level-1]):
        x, y = u01(-1.32,1.32),u01(-1.08,1.08)
        length = min(.17+u01(.05,.48)*level, 3.4-2*abs(x), 2.77-2*abs(y))
        material = rng.choice((CHAR, CHAR, SOOT, ASH)) if fire else rng.choice((WOOD, paint, TRIM, ROOF))
        if level == 3:
            slope = u01(.09, .48)
            z = .127+.5*length*sin(slope)
        else:
            slope, z = 0, .118
        box((x,y,z), (length,u01(.034,.132),u01(.028,.065)), material,
            (u01(-.21,.21), slope, a+u01(-1.53,1.53)))


def _table(rng, fire, quake, level, angle, shade):
    # Metal pedestal, seats and umbrella ribs tend to outlast the slats.
    iron = SOOT if fire else IRON
    wood = CHAR if fire else 'slats'
    fallen = not fire and level == 3
    with frame((0, 0, .625 if fallen else 0), (0, pi/2 if fallen else 0, angle if fallen else 0)):
        rod((0,0,0), (0,0,.74), .057, iron, 12)
        rod((0,0,0), (0,0,.064), .296, iron, 16, .211)
        for t in (-1,1):
            box((.24*t,0,.723),(.043,.944,.06),iron)
        for j in range(-6,7):
            if level > 1 and (fire or j != 0) and rng.random() < (.7 if fire else .26)*(level-1):
                continue
            mat = 'slats' if fire and level == 1 and j*sin(angle) > 0 else wood
            box((0,.092*j,.769),(2*sqrt(.624**2-(j*.092)**2),.086,.042),mat)
    for s in (-1,1):
        tip = (not fire and (level >= 2 or s == (1 if sin(angle) > 0 else -1))) or (fire and level == 3)
        if tip:
            pos = (s*.34,s*1.018,.302)
            rot = (-s*pi/2,0,rng.uniform(-.53,.53))
        else:
            pos = (0,s*.938,0)
            rot = (0,0,.082*sin(s))
        with frame(pos,rot):
            for x in (-.193,.193):
                rod((x,-.196,.428),(x,.196,.428),.018,iron,8)
                for t in (-1,1):
                    rod((x*1.16,t*.218,0),(x,t*.165,.431),.019,iron,8)
                rod((x,s*.165,.43),(x,s*.288,.844),.016,iron,8)
            if fire and level == 3:
                continue
            for j in range(-2,3):
                if level == 1 or rng.random() > .32:
                    box((0,.083*j,.461),(.506,.075,.028),wood)
            for j in range(3):
                if level == 1 or rng.random() > .48:
                    box((0,s*(.223+j*.022),.642+.087*j),(.51,.029,.073),wood,(-s*.23,0,0))
    if shade and not fallen:
        rod((0,0,0),(0,0,.83),.034,iron,9)
        if level < 3:
            kink = .09 if fire else .175+.15*(level-1)
            with frame((0,0,.83),(0,kink,angle)):
                rod((0,0,0),(0,0,1.98),.034,iron,9)
                rim = []
                for j in range(12):
                    a = tau*j/12
                    d = rng.uniform(1.48,1.73)
                    p = (d*cos(a), d*sin(a), rng.uniform(.93,1.51))
                    rim.append(p)
                    rod((0,0,1.95),p,.014,iron,6)
                for j,p in enumerate(rim):
                    if level == 1 and rng.random() > (.52 if fire else .29):
                        poly([(0,0,1.95),p,rim[(j+1)%12]],[(0,1,2)],SOOT if fire else '#a5906d')
    if fire:
        for j in range(9*level):
            _stain(rng,rng.uniform(-.71,.71),rng.uniform(-1.07,1.07),.001,
                   rng.uniform(.07,.23),rng.uniform(.04,.14),rng.choice((SOOT,ASH,CHAR)))


def _condenser(rng, fire, quake, level, angle, _):
    box((0,0,.057),(1.19,1.18,.114),SOOT if fire and level > 1 else 'concrete')
    casing = SOOT if fire else '#aaa99d'
    coil = CHAR if fire else '#343638'
    # Slide/roll the cabinet without moving its concrete pad.
    roll = not fire and level == 3
    slide = 0 if fire else .054*level
    with frame((slide*cos(angle),slide*sin(angle),.573 if roll else .114),
               (0,pi/2 if roll else 0,angle if roll else rng.uniform(-.12,.12))):
        with frame((0,0,-.41 if roll else 0)):
            box((0,0,.4),(.84,.84,.79),coil)
            box((0,0,.05),(.915,.915,.112),casing)
            for j in range(4):
                a = j*pi/2
                with frame((0,0,0),(0,0,a)):
                    box((.413,.413,.407),(.086,.086,.618),casing)
                    for k in range(15):
                        gap = cos(a-angle) < -.67 and abs(k-8) < 2*level
                        if gap and level > 1:
                            continue
                        tilt = rng.uniform(-.1,.1) if gap else 0
                        box((.436,0,.135+.041*k),(.02,.791,.015),coil if fire else '#706e63',(tilt,0,0))
            with frame((0,0,.77),(0,.063 if level < 3 else 0,0)):
                box((0,0,0),(.915,.915,.112),casing)
                rod((0,0,.052),(0,0,.067),.373,'black',28)
                for t in range(3):
                    box((0,0,.081),(.758,.016,.021),casing,(0,0,t*pi/3))
                for j in range(1,8):
                    r = j*.05
                    for i in range(16):
                        a,b = tau*i/16,tau*(i+1)/16
                        if level > 1 and cos(a-angle) < -.75 and j > 3:
                            continue
                        rod((r*cos(a),r*sin(a),.078),(r*cos(b),r*sin(b),.078),.006,
                            SOOT if fire else 'steel',4)
                rod((0,0,.063),(0,0,.097),.093,casing,16)


def _cart(rng, fire, quake, level, angle, colour):
    # A tilted bin keeps its original wheel axle. A heated bin buckles down
    # into a low warped rim around the axle and collapsed polymer.
    from suburb_yards import _cart as intact
    if not fire:
        with frame((0,0,.332),(0,pi/2,angle)):
            with frame((0,0,-.45)):
                intact(colour)
        return
    shade = SOOT if level > 1 else colour
    rim = [(.24,.28,.038),(.28,.31,.16),(.31,.345, (1.,.64,.28)[level-1])]
    pts = []
    for w,d,z in rim:
        for i,j in ((-1,-1),(1,-1),(1,1),(-1,1)):
            d0 = i*cos(angle)+j*sin(angle)
            pts.append((i*w+rng.uniform(-.042,.042), j*d, z*(1+.21*d0) if z > .17 else z))
    poly(pts,geo.strip(4)+geo.strip(4,1)+[(3,2,1,0)],shade)
    for j,p in enumerate(pts[-4:]):
        rod(p,pts[-4+(j+1)%4],.028,CHAR,6)
    for s in (-1,1):
        rod((.228*s,.27,.126),(.328*s,.27,.126),.126,'tyre',14)
        rod((.329*s,.27,.126),(.333*s,.27,.126),.046,'steel',9)
    _stain(rng,0,0,.001,.47,.47,CHAR)


def _mailbox(rng, fire, quake, level, angle, colour):
    from suburb_yards import _mailbox as intact
    if not fire:
        tilt = (0,.25,.86,pi/2)[level]
        # Pivot through the post, keeping the down-facing mailbox edge
        # on the ground after a full fall.
        base = .19
        c,s = abs(cos(angle)),abs(sin(angle))
        h = max(.125*c+.261*s,.053*c+.325*s) if level == 3 else 0
        with frame((0,base if level < 3 else 0,h),(0,tilt,angle)):
            with frame((0,0,-.52 if level == 3 else 0),(0,0,-angle)):
                with frame((0,-base if level < 3 else 0,0)):
                    intact(colour,0)
        return
    h = (0,1.124,.64,.24)[level]
    box((0,.19,h/2),(.103,.103,h),CHAR)
    if level == 1:
        box((0,0,1.04),(.105,.65,.089),SOOT)
    with frame((0,0,1.08 if level == 1 else 0),(0,0,0 if level == 1 else angle)):
        box((0,0,.075),(.248,.508,.15),SOOT)
        rod((0,-.254,.15),(0,.254,.15),.124,SOOT,16)
        box((0,-.259,.092),(.22,.016,.18),CHAR)


def _garden(rng, fire, quake, level, angle, _):
    from botany import clump
    from landscape import place, template
    for s in (-1,1):
        x = s*.872
        box((x,0,.147),(1.19,3.16,.277),SOOT if fire and level >= 2 else 'soil')
        for t in (-1,1):
            if fire or level < 3 or t*cos(angle) < 0:
                box((x+.6*t,0,.18),(.059,3.25,.353),CHAR if fire else 'deck')
            if level < 2 or t*sin(angle) < 0:
                box((x,1.593*t,.18),(1.2,.046,.353),CHAR if fire else 'slats')
        for j in range(4):
            y = j*.77-1.14
            if fire and (level > 1 or x*cos(angle)+y*sin(angle) < 0):
                for _ in range(5):
                    _stain(rng,x+rng.uniform(-.25,.25),y+rng.uniform(-.22,.22),.286,
                           rng.uniform(.1,.31),rng.uniform(.05,.21),rng.choice((ASH,SOOT,CHAR,CHAR)))
                for k in range(11):
                    p,q = x+rng.uniform(-.26,.26),y+rng.uniform(-.27,.27)
                    rod((p,q,.285),(p+.09*cos(angle),q+.09*sin(angle),.29+rng.uniform(.1,.45)/level),
                        .01,CHAR,5,.003)
            elif level < 3 or rng.random() < .46:
                plant = template(('flowers',j),clump,j)
                with frame((x,y,.285),(0,0,angle)):
                    with frame((0,0,0),(0,.24*level,0)):
                        place(plant,0,0,angle=j*pi-angle,scale=.71-.14*(level-1))


def _flood(kind, rng, level, angle, colour, depth, water):
    """Debris at the high-water line without inferring roof failure from inundation."""
    from suburb_yards import _garden_shed, _condenser as cabinet, _mailbox as post
    mud = geo.material('Wet silt line', '#534737', .69, noise=.93, scale=15)
    reed = geo.material('Stranded thatch', '#877250', .79, noise=.85, scale=24)
    z = depth if depth > 0 else (.16, .44, .81)[level-1]
    if water is None:
        water=lambda x,y:z

    def trace(a,b,top):
        # Follow the local stage along each face. A wet corner cannot
        # leave a full-length silt line around the dry side of a structure.
        dx,dy=b[0]-a[0],b[1]-a[1]
        count=max(1,round((abs(dx)+abs(dy))/.22))
        prev=None
        for i in range(count+1):
            x,y=a[0]+dx*i/count,a[1]+dy*i/count
            h=water(x,y)
            cur=[(x,y,h-.014),(x,y,h+.042)] if .03<h<top else None
            if prev and cur and abs(cur[0][2]-prev[0][2])<.02:
                poly(prev+cur,[(0,2,3,1)],mud)
            prev=cur

    if kind == 'shed':
        _garden_shed(colour)
        for s in (-1,1):
            trace((1.63*s,s*1.332),(-1.63*s,s*1.332),2.32)
            trace((1.641*s,-s*1.32),(1.641*s,s*1.32),2.32)
        trace((-.83,-1.384),(.83,-1.384),2.09)
        x,y = 1.69,1.41
    elif kind == 'condenser':
        cabinet()
        for s in (-1,1):
            trace((s*.449,s*.45),(-s*.449,s*.45),.91)
            trace((s*.45,-s*.449),(s*.45,s*.449),.91)
        x,y = .48,.48
    elif kind == 'mailbox':
        post(colour,0)
        h=water(0,.19)
        if .03<h<=1.04:
            box((0,.19,h+.016),(.109,.109,.05),mud)
        return
    else:
        # Loose furniture and bins can overturn, saturated plants flatten.
        _draws[kind](rng,False,False,level,angle,colour)
        if kind != 'garden':
            return
        x,y = 1.494,1.61
    # Catch leaf litter and small twigs against the upstream edge, at the
    # actual flood stage. Leave open water above fully submerged fixtures.
    top={'shed':2.36,'condenser':.99,'garden':.38}[kind]
    u,v = cos(angle),sin(angle)
    for i in range(round(19*(x+y))):
        if abs(u)*y > rng.random()*(abs(u)*y+abs(v)*x):
            px,py = -x if u > 0 else x,rng.uniform(-y,y)
        else:
            px,py = rng.uniform(-x,x),-y if v > 0 else y
        inset = rng.uniform(.013,.114)
        px,py=px-u*inset,py-v*inset
        h=water(px,py)
        if not .03<h<top:continue
        box((px,py,h+.012),(rng.uniform(.047,.29),.029,.018),
            rng.choice((mud,reed,WOOD)),(0,rng.uniform(-.08,.08),angle+rng.uniform(-1.5,1.5)))


def draw(kind, hazard, grade, seed, angle, colour=None, depth=0., water=None):
    """Draw one locally damaged variant. Grades run from 1 to 3.

    Angle is in radians, depth is in metres above the fixture origin,
    and for a table the original colour argument carries its shade flag.
    """
    geo.material(CHAR, '#1e1c1b', .96, noise=.99, scale=27)
    geo.material(SOOT, '#443931', .95, noise=.94, scale=12)
    geo.material(ASH, '#898073', .99, noise=.92, scale=46)
    geo.material(WOOD, '#b58960', .79, noise=.72, scale=9)
    rng = Random(f'yard fixture/{kind}/{seed}')
    if colour is None:
        colour = {'cart':'#36483b','shed':'#737b85','mailbox':'#333838'}.get(kind)
    if hazard == 'flood':
        return _flood(kind,rng,grade,angle,colour,depth,water)
    _draws[kind](rng, hazard == 'fire', hazard == 'earthquake', grade, angle, colour)


_draws = {'shed': _shed, 'table': _table, 'condenser': _condenser,
          'cart': _cart, 'mailbox': _mailbox, 'garden': _garden}

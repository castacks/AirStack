"""Fractured floor and roof sections in the local frame of a collapse apron.

X runs across the broken section, +Y toward its parent building. Heights
during construction are offsets above the bearing plane. Shear every layer
together at the end, so even the exposed reinforcement follows the slope.
"""
from math import cos, pi, sin

import bpy


class _Section:
    def __init__(self):
        self.points = []
        self.faces = []
        self.shaders = []

    def point(self, x, y, z):
        self.points.append((x, y, z))
        return len(self.points) - 1

    def face(self, key, *corners):
        self.faces.append(corners)
        self.shaders.append(key)

    def plank(self, stations, bottom, top, skin, end):
        """Successive X sections with individually torn front and rear ends."""
        prev = None
        for x, a, b in stations:
            p = [self.point(x, y, z) for z in (bottom, top) for y in (a, b)]
            if prev is None:
                self.face(skin, p[0], p[2], p[3], p[1])
            else:
                self.face(skin, prev[0], prev[1], p[1], p[0])
                self.face(skin, prev[2], p[2], p[3], prev[3])
                self.face(end, prev[0], p[0], p[2], prev[2])
                self.face(end, prev[1], prev[3], p[3], p[1])
            prev = p
        self.face(skin, p[0], p[1], p[3], p[2])

    def bar(self, path, sign, radius):
        """Thin bent reinforcing bar emerging from an X-facing fracture."""
        prev = None
        for x, y, z in path:
            ring = [self.point(x, y + sign*radius*cos(j*pi*.4), z + radius*sin(j*pi*.4))
                    for j in range(5)]
            if prev is None:
                self.face('metal', *reversed(ring))
            else:
                for j in range(5):
                    self.face('metal', prev[j-1], prev[j], ring[j], ring[j-1])
            prev = ring
        self.face('metal', *ring)


def _concrete(part, rng, a, b):
    """A chipped plate with a fractured aggregate band between two skins."""
    u = rng.uniform
    thick = u(.115, .223)
    sign = rng.choice((-1, 1))
    bite = u(-.45, .53)
    # Traverse counterclockwise. Opposite corners lose different amounts
    # of material. The two front bearing points stay on the original edge.
    ring = []
    for edge in range(4):
        n = rng.randint(6, 9)
        left, right = u(.05, .39), u(.05, .37)
        if edge == rng.randrange(4):
            left += u(.10, .29)
        for j in range(n):
            t = (j + (u(-.30, .30) if 0 < j < n-1 else 0)) / (n-1)
            v = left - 1 + t*(2-left-right)
            x, y = ((v, -1), (1, v), (-v, 1), (-1, -v))[edge]
            foot = edge == 0 and j in (1, n-2)
            scale = 1 if foot else u(.89, 1.)
            if sign*x == 1:
                scale -= max(0., 1-abs(y-bite)/.34)*u(.13, .29)
            ring.append((x*a*scale, y*b*scale, foot))

    # Radial stations retain sharp facets at the broken edges without
    # spanning a concave break with a single triangulation-dependent ngon.
    lower = part.point(0, 0, 0)
    upper = part.point(0, 0, thick)
    rim = []
    for x, y, foot in ring:
        bevel = u(.905, .992)
        outward = u(.965, 1.025)
        heel = 1 if foot else u(.936, .997)
        rim.append((part.point(x*heel, y*heel, 0),
                    part.point(x*outward, y*outward, thick*u(.21, .80)),
                    part.point(x*bevel, y*bevel, thick)))
    for i, (base, core, top) in enumerate(rim):
        p, q, r = rim[i-1]
        part.face('break', lower, base, p)
        part.face('face', upper, r, top)
        part.face('break', p, base, q)
        part.face(rng.choice(('break','break','dust')), q, base, core)
        part.face('break', q, core, top)
        part.face(rng.choice(('break','dust','face')), q, top, r)

    # A torn mat has parallel dowels with uneven hooks. Each starts well
    # inside the slab, before the eroded part of the fracture.
    count = rng.randint(2, 5)
    spacing = u(.135, .22)
    for j in range(count):
        y = b*bite + (j-(count-1)*.5)*spacing
        z = thick*u(.34, .61)
        x = sign*(a+u(.02, .087))
        part.bar([(sign*a*.41, y, z), (sign*a*.80, y, z),
                  (sign*a*.94, y+u(-.036,.036), z+u(.01,.106)),
                  (x, y+u(-.11,.11), z+u(.04,.295))], sign, u(.007,.012))

    # Either a remnant of a masonry facing in staggered courses, or a
    # narrow branching crack in the exposed slab. Both begin on the skin.
    if rng.random() < .34:
        side = rng.choice((-1, 1))
        for row in range(rng.randint(2, 4)):
            y = b*u(.14, .17) + .102*row
            for j in range(rng.randint(1, 3)):
                x = side*(.201*j - .13 - .10*(row%2))
                part.plank([(x-.096, y, y+.093), (x+u(.045,.095), y, y+u(.058,.094))],
                           thick-.003, thick+u(.028,.069), rng.choice(('break','dust')), 'break')
    else:
        x, y = sign*a*.51, b*bite
        fissure = [(x,y-.006,y+.006)]
        for j in range(1, 7):
            x -= sign*a*u(.095,.164)
            y += u(-.093,.093)
            width = (7-j)*.00086
            fissure.append((x,y-width,y+width))
        part.plank(sorted(fissure), thick-.002, thick+.001, 'metal', 'metal')
        x, y, _ = fissure[3]
        spur = [(x,y,y+.009), (x-sign*.084,y+.19,y+.192)]
        part.plank(sorted(spur), thick-.002, thick+.0008, 'metal', 'metal')


def _roof(part, rng, a, b):
    """Rafters, shredded sheathing and the surviving courses of a torn roof."""
    u = rng.uniform
    n = max(3, round(2*a/u(.41,.56))+1)
    joist = u(.10,.16)
    deck = joist+u(.022,.042)
    step = (2*a-.18)/(n-1)
    for j in range(n):
        x = -a+.09+j*step
        w = u(.047,.086)
        # Two separate rafters bear on the ground at the eave. Only their
        # far ends splinter, while the other rafters break at both ends.
        toe = j in (0,n-1)
        back = b-u(.03,.23)
        front = -b+u(.081,.24)
        stations = [(x+w*(i/4-.5), -b if toe else front+u(-.08,.15),
                     back+u(-.14,.115)) for i in range(5)]
        part.plank(stations, 0, joist, 'timber', 'break')

    sign = rng.choice((-1,1))
    cut = u(.18,.33)
    skin = []
    for i in range(15):
        t = 2*i/14-1
        x = (a-.022)*t
        loss = cut*max(0., t*sign)**2
        skin.append((x, -b+u(.075,.27)+loss, b-u(.16,.37)-1.44*loss))
    part.plank(skin, joist, deck, 'timber', 'break')

    # Staggered slate courses. Keep holes at torn edges and occasional
    # missing tabs in the field, revealing the underlying roof deck.
    height = u(.253,.327)
    width = u(.397,.521)
    for j in range(int((2*b-.33)/height)):
        y = -b+.16+j*height
        x = -a-.5*width*(j%2)+u(-.045,.045)
        while x < a:
            x0, x1 = max(x,-a+.036), min(x+width-.007,a-.036)
            x += width
            if x1-x0 < .085 or rng.random() < .104:
                continue
            lo = int(7*(1+x0/(a-.022)))
            hi = int(7*(1+x1/(a-.022)))+1
            edges = skin[lo:hi+1]
            start = max(y, max(a0 for _,a0,_ in edges))
            stop = min(y+height, min(a1 for _,_,a1 in edges))
            if stop-start < .115:
                continue
            if rng.random() < .215:
                x1 -= (x1-x0)*u(.19,.50)
            # A triangular section gives each course a thin shadow line.
            near, far = [], []
            for px, end in ((x0,near), (x1,far)):
                py = start+u(.002,.042)
                end.extend((part.point(px,py,deck-.001), part.point(px,stop,deck-.001),
                            part.point(px,py,deck+u(.013,.024))))
            l, m, n0 = near
            p, q, r = far
            part.face('break', l,n0,m)
            part.face('break', p,q,r)
            part.face('face' if rng.random()<.86 else 'dust', n0,r,q,m)
            part.face('break', l,p,r,n0)
            part.face('face', l,m,q,p)


def make(rng, timber, length, width, low, high, palette):
    """Return one unlinked Blender mesh, without modifying the supplied materials."""
    section = _Section()
    (_roof if timber else _concrete)(section, rng, width*.5, length*.5)
    slope = (high-low)/length
    mesh = bpy.data.meshes.new('Broken roof' if timber else 'Spalled slab')
    mesh.from_pydata([(x,y,low+(y+length*.5)*slope+z) for x,y,z in section.points],
                     [], section.faces)
    slots = {}
    for key in section.shaders:
        if key not in slots:
            slots[key] = len(slots)
            mesh.materials.append(palette[key])
    mesh.polygons.foreach_set('material_index', [slots[k] for k in section.shaders])
    mesh.update()
    return mesh

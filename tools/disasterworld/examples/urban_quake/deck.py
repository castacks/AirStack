"""Broken slab edges shared by the floor, finishes, roofing and exposed structure."""
from bisect import bisect_right
from math import ceil, sin, pi
from district import damage_rng

from geo import box, poly, rod, group, frame

# (site, slab above storey) -> corner sign, length along frontage, depth of loss.
# End each tear before the next sound pier. Limit depth below surviving rooms.
SCARS = {
    (0, 2): (-1, 2.7, .55),
    (0, 3): (-1, 6.6, 1.49),
    (0, 4): (-1, 7.65, 3.18),
    (6, 1): (-1, 13.8, 1.53),
    (6, 2): (-1, 9.4, 1.38),
    (6, 3): (-1, 3.9, .81),
    (3, 2): (1, 4.29, 1.19),
    (8, 4): (1, 4.31, 1.88),
    (10, 3): (-1, 4.9, 1.23),
    (10, 4): (-1, 9.56, 2.74),
    (12, 4): (1, 3.54, 1.49),
    (13, 3): (1, 4.42, 2.52),
    (15, 3): (1, 4.84, 2.57),
}


def scar(site, level, grade):
    spec = SCARS.get((site.index, level))
    if not spec or grade < 3:
        return None
    if site.index == 6 and grade == 3:
        if level != 1:
            return None
        spec = (-1, 4.48, .85)
    return Tear(site, level, spec)


class Tear:
    def __init__(self, site, level, spec):
        sign, length, depth = spec
        self.side = sign
        self.timber = site.index in (0, 15)
        self.roof = level == site.levels
        self.seed = 4401 + site.index * 71 + level
        rng = damage_rng(self.seed)
        # Coarse steps with smaller split edges. Both lengths are in metres.
        corner = sign * site.width / 2
        points = []
        n = ceil(length / .21)
        step = 1.
        for i in range(n + 1):
            t = (i + (rng.uniform(-.32, .32) if 0 < i < n else 0)) / n
            if i % 5 == 0:
                step = rng.uniform(.75, 1.09)
            retreat = depth * (1-t)**.65 * step * rng.uniform(.83, 1.15)
            points.append((corner - sign * length * t, -7 + retreat))
        self.edge = sorted(points)
        self.xs = [x for x, y in self.edge]

    def front(self, x):
        if x < self.xs[0] or x > self.xs[-1]:
            return -7.
        j = min(len(self.edge)-1, bisect_right(self.xs, x))
        a, b = self.edge[j-1:j+1]
        return a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])

    def limit(self, x0, x1):
        return max([self.front(x0), self.front(x1)] +
                   [y for x,y in self.edge if x0 < x < x1])

    def slab(self, x0, x1, back, finish):
        """Create a closed solid with a continuous top and underside."""
        edge = self.edge.copy()
        if edge[0][0] > x0:
            edge.insert(0, (x0, -7))
        if edge[-1][0] < x1:
            edge.append((x1, -7))
        verts, top, bottom, cut = [], [], [], []
        for i, (x, y) in enumerate(edge):
            verts.extend([(x, y, .004), (x, back, .004),
                          (x, y, -.26), (x, back, -.26)])
            if not i:
                continue
            a = 4*(i-1)
            top.append((a, a+4, a+5, a+1))
            bottom.append((a+2, a+3, a+7, a+6))
            cut.extend([(a, a+2, a+6, a+4), (a+1, a+5, a+7, a+3)])
        b = len(verts)-4
        cut.extend([(0, 1, 3, 2), (b, b+2, b+3, b+1)])
        # Share the perimeter across the three materials.
        import geo
        geo.surface_mesh(verts, [(top, finish), (bottom, 'white'),
                                (cut, 'walnut' if self.timber else 'concrete')])
        self.exposed()

    def exposed(self):
        rng = damage_rng(self.seed+37)
        with group('Fracture · joists' if self.timber else 'Fracture · reinforcement'):
            for i, (x, y) in enumerate(self.edge):
                if y < -6.88:
                    continue
                length = min(y+7.38, rng.uniform(.37, 1.65))
                if self.timber:
                    if i % 2:
                        continue
                    # Each member extends back into the sound roof/floor.
                    slope = rng.uniform(.01, .51)
                    with frame((x,y+.071,-.123), (slope,0,rng.uniform(-.13,.13))):
                        box((0,-length/2,0),(.109,length,.191),'walnut')
                        for j in range(3):
                            splinter = rng.uniform(.06,.4)
                            box((.032*(j-1),-length-splinter/2+.025,.041*(j-1)),
                                (.029,splinter,.047),'oak',(.07*j,0,.046*j))
                        if rng.random() < .38:
                            box((0,-length*.81,.112),(.84,.15,.041),'oak',(.12,.24,.11))
                else:
                    mid = (x+.04,y-length*.53,-rng.uniform(.12,.38))
                    tip = (x+rng.uniform(-.22,.22),y-length,-rng.uniform(.33,.95))
                    rod((x,y+.24,-.091),mid,.021,'#624230',6)
                    rod(mid,tip,.021,'#624230',6)
                    box((x,y,-.15),(.18,.24,.19),'dust',(.22,.18,.29))
                if rng.random()<.52:
                    box((x,y+.27,.041),(.2,.17,.116),rng.choice(['dust','concrete','walnut']),
                        (.11,.19,rng.random()*pi))
            # A torn membrane or a suspended conduit sags between two anchors.
            start, end = self.xs[2], self.xs[-3]
            last = None
            for k in range(19):
                t = k/18
                x = start+(end-start)*t
                y = (1-t)*self.front(start)+t*self.front(end)
                p = (x, y+.07-.63*sin(pi*t), -.13-1.39*sin(pi*t))
                if last:
                    rod(last,p,.027,'black',6)
                last = p

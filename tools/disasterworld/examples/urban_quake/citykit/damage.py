"""Linked facade and floor damage. The two elevations, floor plates and contents use
one failure per building. Distances along a wall start at the failed corner.
"""
from math import pi, sin, cos
from random import Random
import deck, quake
from variation import spans, stream
from geo import box, frame, group, rod, surface_mesh


class Wing:
    def __init__(self, m, wall, brick, glazed):
        self.wall, self.brick = wall, brick
        self.glazed = glazed
        self.m = m
        self.seed = stream(m, 'wing').getrandbits(48)
        self.index = self.seed
        self.runs = spans(m)
        self.plates = {}
        # Deep breaks require the matching room clearance rules. Keep
        # the bearing under stepped towers and pitched roofs.
        self.deep = m.style in {'school','cafe','corner','bakery','book','inn','brick','bay'}
        if self.deep and m.failure == 'corner':
            last = m.levels if m.roof in ('flat','hip') else m.levels-1
            mode = stream(m,'mode').choice(('shallow','pullout','fold'))
            hinge = stream(m, 'hinge').randint(m.first+1,max(m.first+1,last))
            for l in range(m.first+1, last+1):
                reach = min(self.runs[l-1][1], self.runs.get(l, (0, m.width))[1])
                rng = stream(m, 'plate', l)
                if mode=='shallow':
                    depth = rng.uniform(.55,1.39)
                elif l==hinge or mode=='pullout':
                    depth = rng.uniform(1.91,2.94)
                else:
                    depth = rng.uniform(.73,2.26)
                self.plates[l] = Plate(self, l, reach-rng.uniform(.72, 1.24), depth,
                                       mode=='fold' and l==hinge)

    def lost(self, l, x):
        a,b = self.runs[l]
        return a < self.m.span(l)/2-self.m.hand*x < b

    def distance(self, l, x):
        a,b = self.runs[l]
        d = self.m.span(l)/2-self.m.hand*x
        return max(a-d, d-b, 0)

    def edge(self, l, side=False):
        """Generate only the boundaries next to surviving masonry. No free piers."""
        m = self.m
        a,b = (0,4) if side else self.runs[l]
        if self.glazed:
            return
        for offset, sign in ((b,-1),(a,1)):
            if not offset:
                continue
            rng = stream(m, 'end' if side else 'jamb', l, sign)
            # In wall-local space the +X direction on the return wall is hand.
            direction = (m.hand if side else -m.hand)
            base = direction*(offset-(2 if side else m.span(l)/2))
            step = sign*direction
            with frame((base,0 if side else -7,0)):
                foot = rng.uniform(.42,2.2)
                head = rng.uniform(.14,1.01)
                waist = rng.uniform(.28,.78)
                setback = 0
                courses = 36 if self.brick else 15
                height = 3.6/courses
                for j in range(courses):
                    t = (j+.5)/courses
                    span = foot*max(0,1-t/waist)**1.4 + head*max(0,(t-waist)/(1-waist))
                    if j == 0 or rng.random() < .32:
                        setback = rng.uniform(-.19,.21)
                    length = max(.016,span+setback+rng.uniform(-.12,.12))
                    # Stay inside the bearing at the adjoining plate.
                    limits = []
                    for h in (l,l+1):
                        if h in self.plates:
                            slab = self.plates[h]
                            limits.append(offset-(slab.depth if side else slab.length))
                    # A low broken sill and the ragged upper courses can
                    # extend different distances into the gap.
                    if l in self.plates and t<.34:
                        length=min(length,limits[0]-.035)
                    if l+1 in self.plates and t>.66:
                        length=min(length,limits[-1]-.035)
                    z = (j+.5)*height
                    box((step*length/2,.113,z),(length,.226,height),self.wall)
                    if length>.16 and rng.random()<.53:
                        box((step*(length-.045),.094,z),(.137,.225,.094),
                            rng.choice((self.wall,'dust','#735044')),
                            (rng.uniform(-.25,.25),.12*step,rng.uniform(-.15,.15)))
                quake.fissure(-step*.06,.11,rng.uniform(1.15,2.75),-step*.31,rng)
                if not side and l in self.plates and rng.random()<.63:
                    # A piece of the window frame is caught on the jamb.
                    with frame((0,-.14,2.85),(.34,step*.74,.21)):
                        box((step*.85,0,0),(1.71,.097,.091),'#393431')
                        box((step*1.64,0,-.71),(.082,.095,1.48),'#393431')
                        box((step*.82,0,-.61),(.046,.054,1.24),'#393431')
                        box((step*.98,0,-1.21),(1.33,.09,.052),'#393431')
                if rng.random() < .68:
                    # Twisted window jamb attached to the surviving reveal.
                    start = (0,.061,2.94)
                    kink = (step*.46,-.116,2.39)
                    tip = (step*rng.uniform(.81,1.59),-.454,.91)
                    rod(start,kink,.053,'#383633',4)
                    rod(kink,tip,.048,'#383633',4)
                    rod(kink,(kink[0]+step*.93,-.21,2.73),.033,'steel',4)

    def debris(self, wall, trim):
        m = self.m
        a = min(r[0] for r in self.runs.values())
        b = max(r[1] for r in self.runs.values())
        left,right = sorted(m.hand*(m.width/2-x) for x in (a-.76,b+.54))
        rng = stream(m, 'fall')
        height = rng.uniform(.55,.94)+rng.uniform(.19,.37)*len(self.runs)
        quake.rubble(self,wall,trim,0,3,apron=(left,right,rng.uniform(2.92,4.12),height),brick_color=self.brick)
        if 0 in self.runs:
            # Masonry that fell into the room beneath the broken slab.
            a0,b0=self.runs[0]
            center=m.hand*(m.width-a0-b0)/2
            half=(b0-a0)*.5
            with frame((center,-14,0),(0,0,pi)):
                quake.rubble(self,wall,trim,0,2,apron=(-half,half,2.62,height*.59),
                             brick_color=self.brick)
        if not a:
            # Continue the fall around the return into the side passage.
            with frame((m.hand*(m.width/2-7),-5,0),(0,0,m.hand*pi/2)):
                quake.rubble(self,wall,trim,0,3,apron=(-2.24,2.24,1.78,height*.53),
                             brick_color=self.brick)


class Plate(deck.Tear):
    """Concrete fracture with a partly attached section below the first failed bay."""
    def __init__(self, wing, level, length, depth, fold):
        self.length = length
        self.depth = depth
        self.fold = fold
        self.roof = level == wing.m.levels
        self.brick = wing.brick
        self.seed = wing.seed + level*67
        rng = Random(self.seed)
        self.edge = []
        self.sink = rng.uniform(.12,.43) if self.fold else rng.uniform(.45,1.57)
        if depth<1.4:self.sink*=.34
        self.break_at = rng.uniform(.28,.8)
        self.corner = wing.m.width/2
        self.side = wing.m.hand
        n = max(8,round(length/.18))
        for j in range(n+1):
            t = (j+(rng.uniform(-.32,.32) if 0<j<n else 0))/n
            x = wing.m.hand*(wing.m.width/2-t*length)
            if j%4 == 0:
                step = rng.uniform(-.14,.17)
            retreat = depth*(1-t)**.79
            if 0<j<n:
                retreat = min(depth,max(.041,retreat+step+rng.uniform(-.14,.14)))
            self.edge.append((x,-7+retreat))
        self.edge.sort()
        self.xs = [x for x,y in self.edge]

    def limit(self, x0, x1):
        # Loose room contents can rest on the sound floor only.
        if x0 < self.xs[-1] and x1 > self.xs[0]:return -3.86
        return -7.

    def drop(self, x, y):
        # A crushed bearing leaves a sloping lip that dies out before
        # the surviving side pier and the classroom lighting grid.
        t = (self.corner-self.side*x)/self.length
        if not 0<=t<1:return 0
        # Rotate a rigid patch about an oblique hinge line. An abrupt
        # shear step breaks up the front edge without bowing the concrete.
        arm = min(1-t, max(0,(-3.86-y)/3.14))
        step = .43 if t>self.break_at else 1.
        return self.sink*min(1,arm*1.6)*step

    def slab(self,x0,x1,back,finish):
        # Split at the fold. A single quad from the rear to the fracture
        # would bend the entire classroom and cut through its fixtures.
        rng = Random(self.seed+25)
        front = self.edge.copy()
        if front[0][0]>x0:front.insert(0,(x0,-7))
        if front[-1][0]<x1:front.append((x1,-7))
        verts,top,bottom,cut = [],[],[],[]
        rows = 6
        for i,(x,y) in enumerate(front):
            for j in range(rows):
                v = y+(-3.86-y)*j/(rows-2) if j<rows-1 else back
                d = self.drop(x,v)
                z = .004-d
                chip = rng.uniform(-.11,.072) if not j and y>-7 else 0
                k = len(verts)
                verts.extend([(x,v,z+chip),(x,v,-.26-d-chip*.57)])
                a = k-2*rows
                if i and j:
                    top.extend(((a-2,k-2,k),(a-2,k,a)))
                    bottom.extend(((a-1,a+1,k+1),(a-1,k+1,k-1)))
                if i and j==0:cut.append((a,a+1,k+1,k))
                if i and j==rows-1:cut.append((a,k,k+1,a+1))
                if j and i==0:cut.append((k-2,k,k+1,k-1))
                if j and i==len(front)-1:cut.append((k-2,k-1,k+1,k))
        surface_mesh(verts,[(top,finish),(bottom,'white'),(cut,'concrete')])
        self.exposed()
        # Diagonal splitting at the back of the rotating lip.
        for i in range(2):
            y0=-3.97-.4*i
            for j in range(26):
                u=j/25
                x=self.side*(self.corner-self.length*u*.88)
                y=max(self.front(x)+.19,y0-.68*u+rng.uniform(-.085,.085))
                pt=(x,y,.021-self.drop(x,y))
                if j:rod(last,pt,.022*(1-u*.7),'#534b43',5)
                last=pt

    def exposed(self):
        rng = Random(self.seed+88)
        with group('Broken aggregate and steel'):
            for i,(x,y) in enumerate(self.edge):
                if y < -6.94:
                    continue
                z = -self.drop(x,y)
                if rng.random()<.5:
                    r = rng.uniform(.095,.24)
                    quake.shard(x,y,z-.143,r,r*1.3,rng.uniform(.13,.29),
                                rng.choice(('dust','concrete','#787167')),rng,(.17,.13,rng.random()))
                if i%2 and rng.random() < .81:
                    length = rng.uniform(.29,1.18)
                    bend = (x+.03,y-length*.42,z-rng.uniform(.11,.22))
                    tip = (x+rng.uniform(-.19,.19),y-length,z-rng.uniform(.34,1.24))
                    rod((x,y+.046,z-.14),bend,.016,'#644537',6)
                    rod(bend,tip,.016,'#644537',6)
                for _ in range(rng.randint(1,4)):
                    r = rng.uniform(.048,.239)
                    xp = min(self.xs[-1],max(self.xs[0],x+rng.uniform(-.18,.18)))
                    yp = self.front(xp)+rng.uniform(.08,.71)
                    quake.shard(xp,yp,r*.24-self.drop(xp,yp),r*1.53,r,r*.55,rng.choice(('dust','concrete')),
                                rng,(.15,rng.uniform(-.38,.23),rng.random()*pi))
            # Loose bricks collect on the remaining floor beside the break.
            # Split lines follow the transition from sound slab to fallen deck.
            for _ in range(round(20*self.length)):
                x = rng.uniform(self.xs[0],self.xs[-1])
                y = self.front(x)+rng.uniform(.14,1.84)
                z = -self.drop(x,y)
                if z < -.47:continue
                r = rng.uniform(.05,.29)
                mat = rng.choice((self.brick,self.brick,'concrete','dust','#a58b75'))
                quake.shard(x,y,z+.18*r,1.4*r,r,.58*r,mat,rng,
                            (rng.uniform(-.21,.29),rng.uniform(-.29,.31),rng.uniform(0,pi)))
            if self.fold:
                self.hinged_panel(rng)
                # A fallen lintel lies diagonally among the broken brick.
                x = self.side*(self.corner-self.length*.52)
                y = self.front(x)+.97
                with frame((x,y,.132-self.drop(x,y)),(.052,.098,self.side*.46)):
                    quake.shard(0,0,0,self.length*.87,.41,.25,'concrete',rng)
                    box((0,.14,.16),(self.length*.69,.123,.086),'#54463f')
            elif self.roof:
                # A slack conduit still attached at two exposed points.
                x0,y0 = self.edge[2]
                x1,y1 = self.edge[-3]
                for i in range(17):
                    t=i/16
                    x=x0+(x1-x0)*t
                    y=y0+(y1-y0)*t-.75*sin(pi*t)
                    z=-.12-(1-t)*self.drop(x0,y0)-t*self.drop(x1,y1)-1.53*sin(pi*t)
                    if i:rod(last,(x,y,z),.022,'black',6)
                    last=x,y,z

    def hinged_panel(self, rng):
        # Corresponding points on the surviving edge and the free edge.
        # Keep an irregular strip of concrete hinged on the rear reinforcement.
        verts,faces,cut = [],[],[]
        run = self.edge if self.side < 0 else self.edge[::-1]
        count = max(3,int(len(run)*rng.uniform(.38,.78)))
        angle = rng.uniform(.54,1.21)
        reach = rng.uniform(1.56,2.43)
        for j,(x,y) in enumerate(run[:count]):
            u = j/(count-1)
            span = (reach-.91*u)*rng.uniform(.86,1.1)
            drop = sin(angle)*span
            v = y-cos(angle)*span
            z = -self.drop(x,y)
            verts.extend([(x,y+.08,z-.052),(x,v,z-drop),
                          (x,y+.15,z-.25),(x,v+.22,z-drop-.12)])
            if j:
                k = 4*(j-1)
                faces.extend([(k,k+1,k+5,k+4),(k+2,k+6,k+7,k+3)])
                cut.extend([(k+1,k+3,k+7,k+5),(k,k+4,k+6,k+2)])
            if j%3==0:
                rod((x,v+.16,z-drop+.04),(x+.13,v-.06,z-drop-rng.uniform(.12,.71)),
                    .017,'#644537',5)
        k = 4*(count-1)
        cut.extend([(0,2,3,1),(k,k+1,k+3,k+2)])
        if self.side > 0:
            faces = [f[::-1] for f in faces]
            cut = [f[::-1] for f in cut]
        surface_mesh(verts,[(faces,'concrete'),(cut,'dust')])

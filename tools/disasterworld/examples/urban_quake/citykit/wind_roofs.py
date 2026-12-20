"""Seeded wind damage to the pitched roof geometry in residential packs.

The failure sequence follows the covering, deck and gable examples in FEMA
P-2077, chapter 4. Loss fractions are art controls, not engineering fragilities.
Coordinates are measured on each real slope in the parcel's local axes.
"""
from math import ceil, cos, sin
from random import Random

import bmesh
import numpy as np
from mathutils import Vector

import botany
import geo
from suburb_homes import ENVELOPE

UP = Vector((0, 0, 1))


def supports(b):
    """Flat apartment and terrace roofs use the low-slope wind model."""
    if 'lot' not in b:
        return False
    if b['kind'] in ENVELOPE:
        return True
    if b['kind'] not in ('apartments', 'terrace'):
        return False
    import residential_failure
    lot = b['lot']
    layout, _ = residential_failure.attached_layout(b['kind'], lot['seed'], lot['w'], lot['d'])
    return not layout['flat']


def _finishes(mesh):
    # Material indices 1–3 in the damage field are felt and two plywood tones.
    weather = botany.weather
    weather('Exposed felt', '#18191b', '#423e3b', 2.1, 48, .008)
    weather('Sheathing A', '#714629', '#cca475', 4, 41, .006, .86, (.34, 2.1, 1))
    weather('Sheathing B', '#735337', '#ae855c', 3, 45, .005, .88, (1.8, .38, 1))
    weather('Sawn framing', '#734129', '#ddb482', 3, 36, .006, .83, (1, 1, .29))
    weather('Attic backing', '#30271e', '#766050', 3, 65, .013)
    weather('Torn edges', '#231b18', '#513522', 2, 43, .008)
    indices = [None]
    for name in ('Exposed felt', 'Sheathing A', 'Sheathing B', 'Sawn framing',
                 'Attic backing', 'Torn edges'):
        indices.append(len(mesh.materials))
        mesh.materials.append(geo.getmat(name))
    return indices


def _face(bm, points, mat):
    # Triangle hips taper to a single point on the ridge.
    pts = [p for i,p in enumerate(points) if (p-points[i-1]).length > .0001]
    if len(pts) >= 3:
        bm.faces.new([bm.verts.new(p) for p in pts]).material_index = mat


def _beam(bm, p, q, side, w, h, mat):
    d = (q-p).normalized()
    if d.length == 0:
        return
    v = d.cross(side).normalized()*(h*.5)
    u = v.cross(d).normalized()*(w*.5)
    verts = [bm.verts.new(a+b) for a in (p,q) for b in (-u-v,u-v,u+v,-u+v)]
    for indices in geo.quads:
        bm.faces.new([verts[i] for i in indices]).material_index = mat


class Slope:
    """Parametrise an original hip, trapezoid or rectangular roof face."""
    def __init__(self, face, seed, wind, track, adaptive=False, vortex=None):
        self.face = face
        self.mat = face.material_index
        self.n = face.normal.copy()
        pts = [v.co.copy() for v in face.verts]
        j = min(range(len(pts)), key=lambda i: pts[i].z+pts[(i+1)%len(pts)].z)
        corners = pts[j:]+pts[:j]
        self.a, self.b = corners[:2]
        self.c, self.d = corners[2], corners[-1]
        self.u = (self.b-self.a).normalized()
        self.v = self.n.cross(self.u)
        self.w = (self.b-self.a).length
        self.h = (self.d-self.a).dot(self.v)
        self.top = (self.c-self.d).length
        self.hip = self.top < self.w-.1
        self.rng = Random(f'{seed}/roof/{tuple(round(v,3) for v in face.calc_center_median())}')
        # An asphalt course is much shallower than one sheathing panel.
        self.nx = max(4, round(self.w/.61))
        self.ny = max(4, round(self.h/.18))
        self._pressure(wind,track,adaptive,vortex)

    def pt(self, i, j):
        return self.a.lerp(self.b, i/self.nx).lerp(self.d.lerp(self.c, i/self.nx),j/self.ny)

    def _flow(self, b, s, t):
        """Sample the curved track over the real face, including tapered hips.

        Interpolate vector components, so a heading crossing ±pi doesn't
        reverse mid-panel. Samples are closer than the narrowest track radius.
        """
        import wind_regions
        nx = max(2,ceil(self.w/2.5))
        ny = max(2,ceil(max((self.d-self.a).length,(self.c-self.b).length)/2.5))
        grid = np.empty((ny+1,nx+1,3))
        for j in range(ny+1):
            for i in range(nx+1):
                p = self.pt(i*self.nx/nx,j*self.ny/ny)
                local = wind_regions.field(b,p.x,p.y)
                angle = local['direction']-b['yaw']
                grid[j,i] = cos(angle),sin(angle),local['wind']
        i,j = (s*nx).astype(int),(t*ny).astype(int)
        x,y = (s*nx-i)[...,None],(t*ny-j)[...,None]
        value = ((1-y)*((1-x)*grid[j,i]+x*grid[j,i+1])
                 +y*((1-x)*grid[j+1,i]+x*grid[j+1,i+1]))
        return np.moveaxis(value,-1,0)

    def _pressure(self, wind, track, adaptive, vortex):
        """Windward corner suction, ridge loss and correlated interior patches."""
        rng = self.rng
        j, i = np.indices((self.ny,self.nx))
        s,t = (i+.5)/self.nx,(j+.5)/self.ny
        r = np.random.default_rng(rng.getrandbits(64))
        span = self.w+(self.top-self.w)*t
        self.area = span*self.h/(self.ny*self.nx)
        # A wind parallel to the ridge peels courses back from a rake edge.
        normal = self.n.to_2d().normalized()
        if vortex is not None:
            u,v,speed = self._flow(vortex,s,t)
            across = self.u.x*u+self.u.y*v
            incidence = -(normal.x*u+normal.y*v)
            self.gust = speed-vortex['wind_damage']['strength']
            # Only count susceptible material inside the swath. A track that
            # clips one corner shouldn't activate the entire far wing.
            self.exposure = np.clip((speed-.09)/.26,0.,1.)
        else:
            across = self.u.dot(wind)
            incidence = -normal.dot(wind.to_2d())
        along = np.where(across>0,s,1-s)
        pressure = (.36*incidence + .64*abs(across)*(1-2*along)
                    + .27*np.exp(-5*t) + .25*np.exp(-7*(1-t))
                    + .32*np.exp(-.86*span*np.minimum(s,1-s)))
        if vortex is not None:
            pressure += 1.22*self.gust
        elif track is not None:
            x,y = self.a.xy
            run = self.u.dot(self.d-self.a)*t+span*s
            distance = np.hypot(x+self.u.x*run+self.v.x*t*self.h-track[0],
                                y+self.u.y*run+self.v.y*t*self.h-track[1])
            pressure -= .075*distance
        pressure += rng.uniform(-.14,.14)
        if adaptive:
            # Real lengths along and up the slope. At hips the width of each
            # course shrinks, so equal grid indices are not equal distances.
            self.x = self.u.dot(self.d-self.a)*t + span*s
            self.y = t*self.h
            self.pressure = pressure
            self.cover = .046*r.standard_normal(s.shape) + .037*r.standard_normal((self.ny,1))
            self.deck = .042*r.standard_normal((ceil(self.ny/6),ceil(self.nx/2)))
            self.ply = 2+r.integers(0,2,(ceil(self.ny/6),ceil(self.nx/4)))[j//6,i//4]
            self.priority = r.exponential(size=s.shape)*np.exp(-1.9*pressure)/self.area
            if vortex is not None:
                self.priority /= np.maximum(.01,self.exposure)**2
                self.priority[self.exposure<=0.] = np.inf
            self.best = np.zeros_like(s)
            self.owner = np.full_like(i,-1)
            return
        # The same broad and local weak areas are retained across levels.
        for k in range(rng.randint(4,8)):
            x,y = rng.random(),rng.random()
            dx = (s-x)*self.w + (t-y)*rng.uniform(-2.8,2.8)
            dy = (t-y)*self.h
            pressure += rng.uniform(.36,.95)*np.exp(-(dx/rng.uniform(.9,3.5))**2
                                                    -(dy/rng.uniform(.54,2.3))**2)
        self.deck = pressure[(j//6*6+2).clip(max=self.ny-1), (i//2*2)]
        self.deck += .07*r.standard_normal((ceil(self.ny/6),ceil(self.nx/2)))[j//6,i//2]
        self.cover = pressure + .115*r.standard_normal(s.shape) + .07*r.standard_normal((self.ny,1))
        self.ply = 2+r.integers(0,2,(ceil(self.ny/6),ceil(self.nx/4)))[j//6,i//4]

    def classify(self, cover, ply, hole):
        self.state = np.where(self.cover>cover,1,0)
        self.state[self.cover>ply] = self.ply[self.cover>ply]
        self.state[self.deck>hole] = 4
        return bool(self.state.any())

    def expose(self,bm,materials,attached):
        """Remove the actual skin. Leave shingles, exposed felt, plywood or air."""
        mats = [self.mat,*materials[1:]]
        if attached:
            # The townhouse packs use a thin solid panel. Its bottom face
            # cannot remain across a hole cut through the roof sheathing.
            for v in self.face.verts:
                underside = next((other for e in v.link_edges for other in e.other_vert(v).link_faces
                                  if other.normal.dot(self.n)<-.99),None)
                if underside is not None:
                    bm.faces.remove(underside)
                    break
        bm.faces.remove(self.face)
        for j,row in enumerate(self.state):
            start = 0
            for stop in [*list(np.flatnonzero(np.diff(row))+1),self.nx]:
                state = row[start]
                if state!=4:
                    _face(bm,[self.pt(start,j),self.pt(stop,j),self.pt(stop,j+1),
                              self.pt(start,j+1)],mats[state])
                start = stop
        # Trim exposed layer edges and lift only strips still fixed to a neighbour.
        for axis in (0,1):
            for j,i in zip(*np.nonzero(np.diff(self.state,axis=axis))):
                left,right = self.state[j,i],self.state[j+1-axis,i+axis]
                if left in (2,3) and right in (2,3):
                    continue
                index = min(left,right)
                p,q = self.pt(i+axis,j+1-axis),self.pt(i+1,j+1)
                if max(left,right)==4:
                    _face(bm,[p,q,q-self.n*.045,p-self.n*.045],mats[6])
                if index>1 or self.rng.random()>.23:
                    continue
                # A torn tab has a continuous nailed root and an uneven free lip.
                e = self.u if axis else self.v
                reach = self.rng.uniform(.075,.26)*(1 if right>left else -1)
                tip = self.n*self.rng.uniform(.035,.17)+e*reach
                f = self.rng.uniform(.12,.48)
                r = p.lerp(q,f)
                bend = tip*.53 + e*reach*.34
                _face(bm,[p,r,r+bend,p+bend],mats[index])
                _face(bm,[r,q,q+bend*.76,r+bend],mats[index])
                _face(bm,[p+bend,r+bend,r+tip,p+tip*.82],mats[6])
                _face(bm,[r+bend,q+bend*.76,q+tip*.51,r+tip],mats[6])
        if (self.state==4).any():
            self.frame(bm,mats,attached)
        if hasattr(self,'owner'):
            return
        j,i = np.unravel_index(np.argmax(self.cover),self.state.shape)
        if (self.state==4).any():
            j,i = np.unravel_index(np.argmax(self.deck),self.state.shape)
        return self.pt(i+.5,j+.5)

    def eaves(self,bm,materials,triangles,gutters):
        """A breached rake can tear out siding and peel the gutter away."""
        if not self.hip:
            for i,corner,ridge in ((0,self.a,self.d),(-1,self.b,self.c)):
                if np.mean(self.state[:,i]==4)<.32:
                    continue
                # Only match the actual wall behind this side of the breach.
                for f in triangles:
                    if not f.is_valid:
                        continue
                    points = sorted((v.co.copy() for v in f.verts),key=lambda p:p.z)
                    low,other = sorted(points[:2],key=lambda p:(p-corner).length)
                    top = points[2]
                    if (low-corner).length>.425 or (top-ridge).length>.425:
                        continue
                    _gable(bm,f,low,other,top,materials[4],self.rng)
                    break
        if not (self.state[:4]==4).any():
            return
        outward = self.u.cross(UP)
        center = self.a.lerp(self.b,.5)+outward*.041-UP*.069
        for f in gutters:
            if not f.is_valid or (f.calc_center_median()-center).length>.082:
                continue
            # Retain one original end, with two shorter lengths still attached.
            mat = f.material_index
            verts = {v for e in f.edges for side in e.link_faces for v in side.verts}
            if len(verts)!=8:
                continue
            bmesh.ops.delete(bm,geom=list(verts),context='VERTS')
            sign = 1 if np.argmax(self.deck[0])>=self.nx/2 else -1
            along = self.u*sign
            start = center-along*self.w*.5
            knee = center+along*self.w*self.rng.uniform(.04,.27)
            bend = knee+along*.71+outward*.23-UP*.25
            end = bend+along*.66+outward*.27-UP*self.rng.uniform(.6,1.7)
            for a,b in ((start,knee),(knee,bend),(bend,end)):
                _beam(bm,a,b,outward,.102,.071,mat)
            break

    def frame(self,bm,mats,attached):
        """Rafters bear on the wall plate and terminate on the ridge or hip."""
        base = self.a.z + (-.092 if attached else .009)
        a,b,c,d = self.a,self.b,self.c,self.d
        # The roof underside in these assets is a continuous ceiling slab.
        # Leave that ceiling in place and expose the dark top of its insulation.
        offset = 0 if self.hip else .385
        edge = (a+self.u*offset,b-self.u*offset,c-self.u*offset,d+self.u*offset)
        _face(bm,[Vector((p.x,p.y,base)) for p in edge],mats[5])
        x0,x1 = (d-a).dot(self.u),(c-a).dot(self.u)
        dz = Vector((0,0,.089))
        for i in range(self.nx):
            # Bearings sit inside the gable. A bargeboard alone projects
            # across the rake overhang outside the wall.
            t = .46/self.w+(i+.5)/self.nx*(1-.92/self.w)
            x = t*self.w
            start = a.lerp(b,t)
            if x<x0:
                end = a.lerp(d,x/x0)
            elif x>x1:
                end = b.lerp(c,(self.w-x)/(self.w-x1))
            else:
                end = d.lerp(c,(x-x0)/max(.0001,x1-x0))
            if end.z-start.z<.13:
                continue
            _beam(bm,start-dz,end-dz,self.u,.057,.142,mats[4])
            # Ceiling ties and diagonal truss webs sit above the plaster.
            # Inset the tie by the bearing run. At the very edge it would
            # pierce the roof on shallow pitches and form a sawtooth eave.
            bearing = start.lerp(end, min(.95,(base+.168-start.z)/(end.z-start.z)))
            tie = Vector((bearing.x,bearing.y,base+.069))
            foot = Vector((end.x,end.y,base+.069))
            if end.z>base+.45:
                _beam(bm,tie,foot,self.u,.054,.125,mats[4])
                knee = tie.lerp(foot,.58)
                _beam(bm,knee,start.lerp(end,.43)-dz,self.u,.05,.093,mats[4])
                _beam(bm,knee,end-dz,self.u,.05,.093,mats[4])
        if self.hip:
            for p,q in ((a,d),(b,c)):
                _beam(bm,p-dz,q-dz,UP,.099,.15,mats[4])
        if self.top>.1:
            _beam(bm,c-dz-self.u*offset,d-dz+self.u*offset,UP,.075,.16,mats[4])


def _gable(bm,face,low,other,peak,wood,rng):
    """Rebuild remaining lap courses around a sheared corner of the gable."""
    wall = face.material_index
    n = face.normal.copy()
    bm.faces.remove(face)
    foot = low.lerp(other,.5)
    rise = peak.z-foot.z
    count = max(5,round(rise/.159))
    extent = min(.83,1-.50/(foot-low).length)
    frontier = rng.uniform(.69,.94)*extent
    # Preserve the centre panel and its original vent.
    for j in range(count):
        t,t1 = j/count,(j+1)/count
        cut = min(extent,frontier+rng.uniform(-.2,.11))
        x0,x1 = max(cut,t),max(cut,t1)
        a = low.lerp(foot,x0)+UP*rise*t
        b = low.lerp(foot,x1)+UP*rise*t1
        pts = [a,other.lerp(peak,t),other.lerp(peak,t1),b]
        if (pts[1]-a).cross(b-a).dot(n)<0:
            pts.reverse()
        _face(bm,pts,wall)
        if cut>t1 and rng.random()<.42:
            _beam(bm,a,a+(low-foot).normalized()*rng.uniform(.16,.67)+n*.16-UP*.06,
                  n,.032,rise/count*.90,wall)
    posts = max(3,round((foot-low).length/.44))
    for j in range(1,posts):
        base = low.lerp(foot,j/posts)-n*.057
        _beam(bm,base,base+UP*(rise*j/posts-.061),n,.105,.052,wood)
    _beam(bm,low-n*.057,peak-n*.057-UP*.053,n,.105,.107,wood)


def _threshold(panels, field, fraction):
    if fraction<=0:return float('inf')
    values = np.concatenate([getattr(p,field).ravel() for p in panels])
    areas = np.concatenate([p.area.ravel() for p in panels])
    order = values.argsort()
    target = areas.sum()*(1-fraction)
    return values[order[np.searchsorted(areas[order].cumsum(),target).clip(max=len(values)-1)]]


def _uplift(slopes,info,grade,q):
    """Sample weak fasteners across the entire roof and grow real losses.

    Suction favours incident edges and ridge ends. A large roof offers more
    candidate patches. The wind level controls activation and peel length,
    while strength and local resistance decide which layers separate. A
    covered area belongs to one patch even when two peel fronts meet.
    """
    tornado = info.get('event')=='tornado'
    area = sum((p.area*p.exposure if tornado else p.area).sum() for p in slopes)
    rng = Random(info['seed']+'/roof-sites')
    # Approximately one independent starting opportunity per 17 m². Use a
    # nested sequence so a stronger event can extend the same weak patches.
    count = 1+sum(rng.random()<.045+.87*q for _ in range(int(area/17.)))
    for k in range(count):
        p = min(slopes,key=lambda s:s.priority.min())
        j,i = np.unravel_index(p.priority.argmin(),p.priority.shape)
        if not np.isfinite(p.priority[j,i]):
            break
        r = Random(f"{info['seed']}/peel/{k}")
        dx,dy = p.x-p.x[j,i],p.y-p.y[j,i]
        p.priority[dx*dx+dy*dy<2.75**2] = np.inf
        # Pressure along the eave competes with locally variable attachment.
        load = min(1.,max(.05,q+.88*p.gust[j,i])) if tornado else q
        peak = max(.18,load+.17*p.pressure[j,i]+r.uniform(-.49,.29))
        # Coverage follows courses, with ragged edges and a skewed peel front.
        x = (dx+dy*r.uniform(-.62,.62))/(r.uniform(.96,2.33)*(.68+.68*load))
        y = dy/(r.uniform(.61,1.68)*(.64+.71*load))
        score = peak-.36*(x*x+y*y)+p.cover
        if tornado:
            score += .68*(p.gust-p.gust[j,i])
            score[p.exposure<=0.] = 0.
        better = score>p.best
        p.best[better] = score[better]
        p.owner[better] = k

    regions = []
    for p in slopes:
        p.state = np.where(p.best>0.,1,0)
        bare = p.best>.43
        p.state[bare] = p.ply[bare]
        if grade==2 and info['level']>=2:
            # Decking releases by fastener line, in approximately 1.2 m
            # sections. The strongest failed course owns the resulting hole.
            resistance = (.69 if tornado else .81) + (.045 if p.hip else 0.) + p.deck
            strongest = np.maximum.reduceat(p.best,np.arange(0,p.ny,6),axis=0)
            strongest = np.maximum.reduceat(strongest,np.arange(0,p.nx,2),axis=1)
            for y,x in zip(*np.nonzero(strongest>resistance)):
                box = np.s_[y*6:y*6+6,x*2:x*2+2]
                p.owner[box] = p.owner[box].ravel()[p.best[box].argmax()]
                p.state[box] = 4
        # The gutter follows the failed eave, rather than the sampled
        # resistance array which is measured on much coarser panels.
        p.deck = np.where(p.state==4,p.best,-1.)
        for k in np.unique(p.owner[p.owner>=0]):
            cells = p.owner==k
            torn = cells & (p.state==4)
            exposed = cells & (p.state>1)
            severity = 3 if torn.any() else 2 if exposed.any() else 1
            # Always emit at a measured loss, preferring the deepest layer.
            mask = torn if severity==3 else exposed if severity==2 else cells
            j,i = np.unravel_index(np.where(mask,p.best,-1.).argmax(),p.state.shape)
            regions.append((p.pt(i+.5,j+.5),float(p.area[cells].sum()),
                            float(p.area[torn].sum()),severity))
    return regions


def _damage(mesh,b):
    info = b['wind_damage']
    seed = info['seed']
    angle = info['direction']-b['yaw']
    wind = Vector((cos(angle),sin(angle),0))
    tornado = info.get('event')=='tornado'
    adaptive = info.get('region_model')==1
    track = b.get('hazard',{}).get('track_point_local') if tornado else None
    mats = {i for i,m in enumerate(mesh.materials) if 'shingles' in m.name.lower()}
    if not mats:
        return
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.normal_update()
        vortex = b if adaptive and tornado else None
        slopes = [Slope(f,seed,wind,track,adaptive,vortex) for f in bm.faces
                  if f.material_index in mats and len(f.verts) in (3,4) and .5<f.normal.z<.9999
                  and f.calc_area()>7.]
        if not slopes:
            return
        rng = Random(seed+'/uplift')
        level = info.get('level', 2 if b['grade']==1 else 3)
        strength = info['strength']
        q = min(1.,max(.06,(strength-.28)*1.04)+(.0,.018,.102,.268)[level])
        regions = None
        if adaptive:
            regions = _uplift(slopes,info,b['grade'],q)
            if not regions:
                return
            openings = any(r[2]>0. for r in regions)
        else:
            # A weak connection increases the footprint of the breach. Hip roofs
            # retain the same course losses but usually lose less of the deck.
            loss = min(.976,(.015+.82*q**1.8)*rng.uniform(.89,1.13))
            failure = rng.uniform(.645,.875)+(.045 if any(p.hip for p in slopes) else 0)
            if tornado:
                failure -= .14
                loss = min(.99,loss*1.18)
            openings = min(.76,1.38*max(0,q-failure))
            cover = _threshold(slopes,'cover',loss)
            ply = _threshold(slopes,'cover',loss*(.31+.46*q))
            hole = _threshold(slopes,'deck',openings)
        materials = _finishes(mesh)
        attached = b['kind'] not in ENVELOPE
        if openings and attached:
            # The pack's vent pipes start at the roof plane. Continue them to
            # the service wall below the attic where decking may be gone.
            base = min(p.a.z for p in slopes)-.12
            for f in bm.faces:
                if (len(f.verts)==8 and f.normal.z<-.99 and .015<f.calc_area()<.016
                    and f.calc_center_median().z>base and
                    'zinc' in mesh.materials[f.material_index].name.lower()):
                    for v in f.verts:
                        v.co.z = base
        if openings and not attached:
            triangles = [f for f in bm.faces if len(f.verts)==3 and abs(f.normal.z)<.001
                         and f.calc_area()>1.]
            zinc = {i for i,m in enumerate(mesh.materials) if 'zinc' in m.name.lower()}
            gutters = [f for f in bm.faces if f.material_index in zinc and f.calc_area()>.3]
        origins = [v for row in regions or () for v in row[0]]
        lost = open_area = 0.
        for p in slopes:
            active = p.state.any() if adaptive else p.classify(cover,ply,hole)
            if not active:
                continue
            if openings and not attached:
                p.eaves(bm,materials,triangles,gutters)
            lost += p.area[p.state>0].sum()
            open_area += p.area[p.state==4].sum()
            origin = p.expose(bm,materials,attached)
            if not adaptive:
                origins.extend(origin)
        bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
        bm.normal_update()
        bm.to_mesh(mesh)
        mesh.update()
        return origins,float(lost),float(open_area),regions
    finally:
        bm.free()


def _torn(bm, p, q, width, h, mat, rng):
    """Broken sheet with an irregular edge, or a split timber end."""
    axis = (q-p).normalized()
    side = UP.cross(axis).normalized()
    up = axis.cross(side)
    vertices = []
    for i in range(5):
        fringe = side*width*(i/4-.5)
        offset = axis*rng.uniform(-.25,.045)*(q-p).length
        a = p+fringe
        b = q+fringe+offset
        vertices.append([bm.verts.new(v) for v in (a,b,b+up*h,a+up*h)])
    for j in range(4):
        near,far = vertices[j:j+2]
        for k in range(4):
            bm.faces.new((near[k-1],far[k-1],far[k],near[k])).material_index = mat
    bm.faces.new(vertices[0]).material_index = mat
    bm.faces.new(vertices[-1][::-1]).material_index = mat


def _debris(bm, origin, w, d, mats, wind, rng, swept, furnished=False):
    """Local residue only. The large assemblies leave via wind.transport."""
    u = rng.uniform
    # The top floor can still have a stair opening, intact partitions and
    # beds. Check their actual geometry before dropping anything in a room.
    from mathutils.bvhtree import BVHTree
    support = BVHTree.FromBMesh(bm)

    def clear(p,q,side):
        for pt in (p+side,p-side,q+side,q-side):
            if not (.04<pt.x-origin.x<w-.04 and .04<pt.y-origin.y<d-.04):
                return False
        n = ceil((q-p).length/.17)
        for j in range(n+1):
            at = p.lerp(q,j/n)
            for offset in (-side,side):
                hit = support.ray_cast(at+offset+UP*2.65,-UP,2.75)[0]
                if hit is None or abs(hit.z-origin.z)>.062:
                    return False
        return True

    # Bias accumulations toward the downwind sill, leaving broad areas
    # of exposed concrete on swept slabs. Avoid clamping to ruler-straight
    # property edges. The adjacent yard receives the flight pass instead.
    middle = origin+Vector((w*.5,d*.5,0))
    clusters = max(3,round(w*d*(.054 if swept else .125)))
    for _ in range(clusters):
        candidates = [origin+Vector((w*u(.09,.91),d*u(.09,.91),0))
                      for j in range(6 if swept else 2)]
        centre = max(candidates,key=lambda p:wind.dot(p-middle))
        for j in range(44):
            p = centre+Vector((rng.gauss(0,1.18),rng.gauss(0,1.18),0))
            a = rng.gauss(0,.45 if j<19 else 1.37)
            run = wind*cos(a)+wind.cross(UP)*sin(a)
            across = UP.cross(run)
            # Scattered plaster, torn shingles, timber and siding strips.
            length = u(.69,2.98) if j<15 else u(.09,.74)
            width = u(.32,.94) if j<5 else min(length*.65,u(.068,.187))
            q = p+run*length
            if not clear(p,q,across*(width*.5)):
                continue
            if j<5:
                _torn(bm,p,q+UP*u(.04,.31),width,.023,rng.choice(mats[3:]),rng)
            elif j<15:
                _torn(bm,p,q+UP*u(.025,.46),width,u(.041,.083),rng.choice(mats[:3]),rng)
            else:
                h = u(.014,.066)
                _beam(bm,p+UP*.5*h,q+UP*u(.034,.11),across,width,h,rng.choice(mats))
        if furnished:
            continue
        # A broken but still connected wall panel lies on its studs.
        # The individual courses end at different points of the tear.
        a = rng.gauss(0,.43)
        run = wind*cos(a)+wind.cross(UP)*sin(a)
        across = UP.cross(run)
        length = u(1.28,2.64)
        p,q = centre-run*(length*.5),centre+run*(length*.5)
        if not clear(p,q,across*.63):
            continue
        for t in (-.42,0,.42):
            start = p+across*t
            _torn(bm,start,start.lerp(q+across*t,u(.78,1.)),.058,.108,mats[0],rng)
        for i in range(int(length*.72/.17)):
            row = p+run*(.09+.17*i)+UP*.12
            _beam(bm,row-across*u(.44,.6),row+across*u(.45,.61),run,.166,.027,mats[2])


def _scars(bm, origin, w, d, mats, rng):
    """Torn sill gaskets and flooring at actual wall lines, including the hall."""
    corners = [origin+Vector((x,y,0)) for x,y in ((0,0),(w,0),(w,d),(0,d),(0,0))]
    for a,b in zip(corners,corners[1:]):
        inward = UP.cross((b-a).normalized())
        n = max(1,round((b-a).length/1.5))
        for j in range(n):
            if rng.random()<.32:
                continue
            start = a.lerp(b,(j+rng.uniform(.0,.24))/n)+inward*.096
            end = a.lerp(b,(j+rng.uniform(.65,1.))/n)+inward*.096
            _torn(bm,start,end,rng.uniform(.065,.137),.006,rng.choice(mats[5:]),rng)
    for a,b in ((.17,w/2-.68),(w/2+.68,w-.17)):
        p = origin+Vector((a,4.73,0))
        q = origin+Vector((b,4.73,0))
        _torn(bm,p,q,.105,.012,mats[5],rng)
        # A few strips of substrate split off along the fasteners.
        start = rng.uniform(.13,.68)
        for j in range(rng.randrange(2,7)):
            v = p.lerp(q,start+j*.05)
            end = v+Vector((0,rng.uniform(.13,1.03),rng.uniform(.0,.053)))
            _torn(bm,v,end,.133,.024,rng.choice(mats[2:5]),rng)


def _chimney(bm, origin, w, d, side, wind, rng, brick):
    """Masonry from the missing flue stays close to its old bearing."""
    point = origin+Vector((w*(.5-side*.328),d*.626,0))
    for _ in range(rng.randrange(63,115)):
        p = point+wind*rng.uniform(0,2.9)+Vector((rng.gauss(0,.67),rng.gauss(0,.68),0))
        if not (.28<p.x-origin.x<w-.28 and .28<p.y-origin.y<d-.28):
            continue
        if origin.z>3 and abs(p.x-origin.x-w/2)<.94 and 4.78<p.y-origin.y<9.63:
            continue
        a = rng.uniform(-3.14,3.14)
        run = Vector((cos(a),sin(a),0))
        q = p+run*rng.uniform(.089,.24)
        _beam(bm,p+UP*.042,q+UP*rng.uniform(.044,.169),UP.cross(run),.111,.089,brick)


def _garage_door(x,y,width,wind,rng):
    """Fold surviving sections of the actual overhead door through its hinges."""
    rows = rng.randint(2,5) if wind.y>rng.uniform(-.54,.12) else 0
    # Hinges fold in pairs. The low joints come to rest on the slab.
    tilt = rng.uniform(.24,.86)
    yaw = -.25*wind.x
    along = Vector((-sin(yaw),cos(yaw),0))
    cross = Vector((cos(yaw),sin(yaw),0))
    foot = Vector((x,y+.1+abs(sin(yaw))*width*.5,.154))
    def fold(p,piece):
        if not (abs(p.x-x)<width*.5 and y-.01<p.y<y+.136):
            return False
        row = round((p.z-.312)/.456)
        if not 0<=row<rows or abs(p.z-.312-.456*row)>.01:
            return False
        angle = -tilt if row%2 else tilt
        base = foot+along*(.456*row*cos(tilt))+UP*(.456*(row%2)*sin(tilt))
        for v in piece:
            delta = v.co.y-y-.083
            z = v.co.z-.087-.456*row
            v.co = (base+cross*(v.co.x-x)+along*(z*cos(tilt)+delta*sin(angle))
                    +UP*(z*sin(angle)-delta*cos(tilt)))
        return True
    return fold


def _remnants(bm, origin, w, d, wood, paint, wind, rng, retain, garage=False):
    """Sill plates and partly standing panels along the real foundation."""
    corners = [origin+Vector((x,y,0)) for x,y in ((0,0),(w,0),(w,d),(0,d),(0,0))]
    u = rng.uniform
    for i,(a,b) in enumerate(zip(corners,corners[1:])):
        if garage and i==0:
            # There was a wide overhead door here, not a wall.
            continue
        along = (b-a).normalized()
        outside = along.cross(UP)
        a,b = a-outside*.086,b-outside*.086
        if retain<.4:
            # A swept slab loses most of the sills and anchored studs too.
            if rng.random()>.49+.32*outside.dot(wind):
                continue
            t = u(.0,.7)
            a,b = a.lerp(b,t),a.lerp(b,min(1,t+u(.18,.48)))
        n = round((b-a).length/.42)
        _beam(bm,a+UP*.05,b+UP*.05,outside,.16,.106,wood)
        # Shared weak bays produce a continuous break, with a few torn studs
        # reaching the old top plate and a partially peeled cladding skin.
        left,right = u(-.31,.82),u(.18,1.29)
        left,right = min(left,right),max(left,right)
        peak = min(2.65,retain*u(.67,3.08)*(1+.28*outside.dot(wind)))
        if retain<.4:
            peak = min(.38,peak)
        rake = u(-.31,.31)
        lean = (wind+outside*u(-1,.55))*u(.02,.26)
        heights = []
        for j in range(n+1):
            t = j/n
            support = min(1,max(0,6*min(t-left,right-t)))
            h = max(.06,min(2.68,peak*support*(1+t*rake)+u(-.24,.22)))
            heights.append(h)
            if h<.33 and rng.random()<.57:
                continue
            base = a.lerp(b,t)
            tip = base+(UP+lean)*(h+u(.05,.38))
            _beam(bm,base,tip,outside,.113,.052,wood)
            if h>1 and rng.random()<.16:
                _beam(bm,tip,base-outside*u(.76,1.64)+UP*.05,along,.069,.12,wood)
        # Courses span neighbouring studs, ending at a different split each row.
        for k in range(int(max(heights)/.17)):
            z = (k+.56)*.17
            standing = [j for j,h in enumerate(heights) if h>z+.04]
            if len(standing)<2:
                continue
            start = a.lerp(b,standing[0]/n)+(UP+lean)*z+outside*.069
            end = a.lerp(b,standing[-1]/n)+(UP+lean)*z+outside*.069
            if rng.random()<.26:
                start -= along*u(.07,.37)
            _beam(bm,start,end+along*u(.04,.26),outside,.034,.173,paint)


def _strip_contents(bm, remove, salvage=None):
    """Cut complete original solids, including trim and shattered glass."""
    seen = set()
    gone = []
    for start in bm.verts:
        if start in seen:
            continue
        seen.add(start)
        piece = [start]
        for v in piece:
            for e in v.link_edges:
                q = e.other_vert(v)
                if q not in seen:
                    piece.append(q)
                    seen.add(q)
        centre = sum((v.co for v in piece),Vector())/len(piece)
        if remove(centre) and not (salvage and salvage(centre,piece)):
            gone.extend(piece)
    bmesh.ops.delete(bm,geom=gone,context='VERTS')


def _truss_tails(bm,rafter,wood,wind,rng):
    """Fractures follow the original orientation, even on hipped houses."""
    a,b,c,d = rafter
    u = (b-a).normalized()
    w = (b-a).length
    start = a+u*.37+UP.cross(u)*.47
    stop = b-u*.37+UP.cross(u)*.47
    _beam(bm,start,stop,UP,.103,.139,wood)
    edge = rng.uniform(.15,.51)
    for j in range(round((w-.86)/.61)):
        t = (j+.5)*.61/(w-.86)
        p = start.lerp(stop,t)
        if rng.random()<.14 or (t if wind.dot(u)<0 else 1-t)>edge:
            continue
        q = p.lerp(d.lerp(c,t),rng.uniform(.22,.72))
        q += wind*rng.uniform(.03,.32)-UP*rng.uniform(.06,.41)
        _beam(bm,p,q,u,.064,.157,wood)
        if rng.random()<.42:
            _beam(bm,q,p.lerp(q,.61)-UP*(q.z-p.z)*.58,u,.063,.107,wood)


def _retained_glazing(result,remove):
    """Drop discarded window sources and promote a real surviving group member."""
    points = list(result.get('wind_points',()))
    if not points:
        return
    indices,origins,grades = {},[],[]
    kept,groups,severities = [],[],[]
    for i,(group,grade) in enumerate(zip(result['wind_groups'],result['wind_severities'])):
        p = points[3*i:3*i+3]
        if remove(Vector(p)):
            continue
        if group not in indices:
            # The original order is centre first, then by distance to centre.
            indices[group] = len(grades)
            origins.extend(p)
            grades.append(grade)
        groups.append(indices[group])
        severities.append(grade)
        kept.extend(p)
    result['wind_panes'] = len(groups)
    for name,values in (('points',kept),('groups',groups),('severities',severities),
                        ('region_origins',origins),('region_grades',grades)):
        if values:
            result['wind_'+name] = values
        else:
            del result['wind_'+name]


def _roof_metrics(result,regions):
    result['wind_roof_areas'] = [row[1] for row in regions]
    result['wind_roof_holes'] = [row[2] for row in regions]
    result['wind_roof_severities'] = [row[3] for row in regions]
    for tier,label in enumerate(('minor','moderate','major'),1):
        result['wind_roof_'+label] = sum(row[3]==tier for row in regions)


def _strike(result,b):
    """Deep tornado core. Roof removal precedes lateral wall failure.

    University of Oklahoma Moore tornado report, chapter 5, figures 5.10–14.
    Each remaining floor, stair opening, foundation and yard is the original.
    Detached building details and all glazing are cut in the same local frame.
    """
    from suburb_homes import SILL, FLOOR, plan
    info = b['wind_damage']
    if info.get('event')!='tornado' or b['kind'] not in ENVELOPE:
        return False
    rng = Random(info['seed']+'/connections')
    strength = info['strength']
    level = info.get('level',2)
    adaptive = info.get('region_model')==1
    threshold = rng.uniform(.73,.91)
    if level<2 or strength<threshold:
        return False
    lot = b['lot']
    w,d,levels,wing,c,door,drive,side = plan(b['kind'],lot['seed'])
    top = SILL+levels*FLOOR
    y = lot['setback']
    if adaptive:
        # The whole frame releasing needs sustained load on multiple bearing
        # lines. A peak confined to the near eave still uses local peeling.
        import wind_regions
        probes = [wind_regions.field(b,x,z)['wind']
                  for x in (c-w/2,c,c+w/2)
                  for z in (y,y+d/2,y+d)]
        if wing:
            probes.extend(wind_regions.field(b,drive,z)['wind'] for z in (y,y+3.5,y+7.))
        strength = .5*strength+.5*sum(probes)/len(probes)
        if strength<threshold:
            return False
    angle = info['direction']-b['yaw']
    wind = Vector((cos(angle),sin(angle),0))
    # Some buildings retain their walls in close proximity to swept slabs.
    walls = level==3 and strength>rng.uniform(.839,1.04)
    swept = walls and strength>rng.uniform(.913,1.115)
    floor = SILL if swept else SILL+(levels-1)*FLOOR
    cut = floor+.008 if walls else top-.209
    # On a swept slab the finish flooring comes off the concrete as well.
    origin = Vector((c-w/2,y,.294 if swept else floor))
    ob = next((o for o in result.objects if o.type=='MESH' and any(
        'shingles' in m.name.lower() for m in o.data.materials)),None)
    if ob is None:
        return False
    clone = ob.copy()
    clone.data = mesh = ob.data.copy()
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.normal_update()
        shingle = {i for i,m in enumerate(mesh.materials) if 'shingles' in m.name.lower()}
        panels = [f for f in bm.faces if f.material_index in shingle and f.normal.z>.5
                  and f.calc_area()>7.]
        if not panels:
            return False
        points = [v for f in panels for v in f.calc_center_median()]
        area = sum(f.calc_area() for f in panels)
        garage = [f for f in panels if wing and abs(f.calc_center_median().x-drive)<wing*.43]
        depth = max((v.co.y-y+.6-.296 for f in garage for v in f.verts),default=0.)
        profile = []
        for f in panels:
            if f in garage or f.calc_area()<12:
                continue
            v = [v.co.copy() for v in f.verts]
            j = min(range(len(v)),key=lambda i:v[i].z+v[(i+1)%len(v)].z)
            v = v[j:]+v[:j]
            profile.append((v[0],v[1],v[2],v[-1]))
        garage_z = min((v.co.z for f in garage for v in f.verts),default=0.)
        # Projected floor area sets the relative amount of material available
        # for transport. A roof without wall loss contributes its footprint
        # once, but no wall material. A garage may have a full loft above.
        floors = levels if swept else int(walls)
        roof_z = sum(f.calc_area()*f.calc_center_median().z for f in panels if f not in garage)
        roof_z /= sum(f.calc_area() for f in panels if f not in garage)
        centres = [c,y+d*.5,(top+floor)*.5 if walls else roof_z]
        areas = [w*d*max(1,floors)]
        losses = [floors]
        if wing and depth:
            centres.extend((drive,y-.6+depth*.5,(garage_z+.107)*.5))
            losses.append(2 if garage_z>5 else 1)
            areas.append(wing*depth*losses[-1])
        # Strip entire connected fittings when their support goes. The pendant
        # hangs lower than the ceiling, so its shade and cord need the same cut.
        def remove(p):
            if wing and y-1.2<p.y<y+depth+.41:
                if p.z>.108 and w/2<(p.x-c)*side<w/2+wing+.45:
                    return True
                # The inner garage eave projects through the party wall.
                if abs(p.x-drive)<wing/2+.4 and abs(p.z-garage_z)<.16:
                    return True
            if p.z<=.333:
                return swept and abs(p.z-.302)<.001 and abs(p.x-c)<.01 and abs(p.y-y-d*.5)<.01
            if not (abs(p.x-c)<w/2+1 and y-2.2<p.y<y+d+.87):
                return False
            if walls and floor==SILL:
                # Door hardware, shutters and trim sit just in front of
                # the old facade. None can survive aloft on an empty slab.
                return True
            if floor==SILL and abs(p.x-(c+side*w*.241))<.28 and abs(p.y-y-2.368)<.28 and p.z>1.87:
                return True
            # Remove the rear triangle of the porch roof too. It stands
            # only 78 mm clear of the front wall. Preserve the brick plinths.
            if abs(p.x-door)<2.13 and p.y<y-.05 and p.z>1.06:
                return p.z>2.66 or p.y<y-.42
            return p.z>cut
        if adaptive:
            # A continuous frame failure is one loss per wing, not a new
            # failure for each adjacent hip, dormer or porch. Include small
            # slopes actually removed by this same cut in the area budget.
            main,annex = [],[]
            for f in bm.faces:
                if f.material_index not in shingle or f.normal.z<=.5:
                    continue
                p = f.calc_center_median()
                if remove(p):
                    (annex if f in garage else main).append((p,f.calc_area()))
            regions = []
            for wing_faces in (main,annex):
                if wing_faces:
                    anchor = max(wing_faces,key=lambda pair:pair[1])[0]
                    size = sum(a for _,a in wing_faces)
                    regions.append((anchor,size,size,3))
            points = [v for row in regions for v in row[0]]
            area = sum(r[1] for r in regions)
        door_fold = _garage_door(drive,y-.6,wing-.67,wind,Random(info['seed']+'/garage')) if wing else None
        # Even a swept slab can retain part of a heavy cabinet bank. Match
        # the existing kitchen rows in suburb_homes.room, including the top.
        kitchen = Random(info['seed']+'/kitchen')
        first = kitchen.randrange(4)
        retained = 2 if swept and kitchen.random()<.47 else 0
        keep_top = kitchen.random()<.78
        def salvage(p,piece):
            if door_fold and door_fold(p,piece):
                return True
            if not retained or abs(p.y-(y+d-.58))>.001:
                return False
            row = (p.x-c-1.389)/.561
            if not first<=round(row)<first+retained or abs(row-round(row))>.001:
                return False
            if abs(p.z-SILL-.449)>.001 and not (keep_top and abs(p.z-SILL-.906)<.001):
                return False
            for v in piece:
                v.co.z -= SILL-.294
            return True
        _strip_contents(bm,remove,salvage)
        mats = _finishes(mesh)
        wood = mats[4]
        paint = next((i for i,m in enumerate(mesh.materials) if 'Lap boards' in m.name),mats[2])
        plaster = next((i for i,m in enumerate(mesh.materials) if 'plaster' in m.name),mats[3])
        fill = (wood,wood,paint,mats[2],mats[3],plaster,plaster,mats[1],min(shingle))
        if walls:
            if swept:
                _scars(bm,origin,w,d,mats,Random(info['seed']+'/sill'))
            _remnants(bm,origin,w,d,wood,paint,wind,rng,.26 if swept else 1.)
            if not swept:
                # The hall passage and rear partition follow suburb_homes.room.
                p = origin+Vector((w*.5+.88,6.42,0))
                q = p+Vector((0,d-6.62,0))
                _beam(bm,p+UP*.053,q+UP*.053,UP,.103,.156,wood)
                for j in range(1,int((q-p).length/.46)):
                    v = p+Vector((0,j*.46,0))
                    tip = v+(UP+wind*.24)*rng.uniform(.45,1.91)
                    _beam(bm,v,tip,wind,.053,.113,wood)
                    if j%2:
                        _beam(bm,tip,v+wind*1.18+UP*.039,wind,.093,.052,wood)
        else:
            # Part of a broken truss assembly stays with the wall plates.
            for rafter in profile:
                _truss_tails(bm,rafter,wood,wind,rng)
        _debris(bm,origin,w,d,fill,wind,Random(info['seed']+'/residue'),swept,not walls)
        if walls:
            brick = next((i for i,m in enumerate(mesh.materials) if m.name.startswith('brick')),None)
            if brick is not None:
                _chimney(bm,origin,w,d,side,wind,Random(info['seed']+'/flue'),brick)
        if wing and depth:
            garage_floor = Vector((drive-wing/2,y-.6,.107))
            _remnants(bm,garage_floor,wing,depth,wood,paint,wind,rng,.16 if swept else .75,True)
            _debris(bm,garage_floor,wing,depth,fill,wind,Random(info['seed']+'/garage-residue'),swept)
        bm.normal_update()
        bm.to_mesh(mesh)
        mesh.update()
    finally:
        bm.free()
    result.objects.unlink(ob)
    result.objects.link(clone)
    for glass in list(result.objects):
        if glass.type!='MESH' or not glass.get('transparency'):
            continue
        if walls and floor==SILL:
            result.objects.unlink(glass)
            continue
        damaged = glass.copy()
        damaged.data = glass.data.copy()
        bm = bmesh.new()
        try:
            bm.from_mesh(damaged.data)
            _strip_contents(bm,remove)
            bm.to_mesh(damaged.data)
            damaged.data.update()
        finally:
            bm.free()
        result.objects.unlink(glass)
        result.objects.link(damaged)
    if adaptive:
        _retained_glazing(result,(lambda p:True) if walls and floor==SILL else remove)
        _roof_metrics(result,regions)
    result['wind_roof'] = 'shingles'
    result['roof_origin'] = points[:3]
    result['roof_points'] = points
    result['wind_heavy'] = True
    result['cover_loss_m2'] = result['deck_loss_m2'] = area
    # Keep the original patio instance. The yard pass needs its shape,
    # shade and position to assess exposure at the table itself.
    result['wind_structure'] = 'slab' if swept else 'wall failure' if walls else 'roof removed'
    result['wind_loss_centres'] = centres
    result['wind_loss_areas'] = areas
    result['wind_loss_floors'] = losses
    result['wind_lost_area'] = sum(areas)
    return True


def apply(result,b):
    """Replace only this occurrence of the parcel. Keep intact assets shared."""
    if not supports(b) or not b['grade']:
        return
    if _strike(result,b):
        return
    for ob in list(result.objects):
        if ob.type!='MESH' or not any('shingles' in m.name.lower() for m in ob.data.materials):
            continue
        mesh = ob.data.copy()
        damaged = _damage(mesh,b)
        if damaged is None:
            import bpy
            bpy.data.meshes.remove(mesh)
            continue
        clone = ob.copy()
        clone.data = mesh
        result.objects.unlink(ob)
        result.objects.link(clone)
        origins,lost,opening,regions = damaged
        if regions:
            _roof_metrics(result,regions)
        result['wind_roof'] = 'shingles'
        result['roof_origin'] = origins[:3]
        result['roof_points'] = origins
        result['wind_heavy'] = opening>1.
        result['cover_loss_m2'] = lost
        result['deck_loss_m2'] = opening
        return

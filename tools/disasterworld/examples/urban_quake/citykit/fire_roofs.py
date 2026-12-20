"""Partial attic fires driven by the same openings as the interior fires.

NIOSH F2014-15 photo 4 shows burn-through to daylight between blackened
rafters. This is a visual approximation in the local frame of the intact lot.
"""
from random import Random

import bmesh
import numpy as np
from mathutils import Vector

import botany
import geo
from suburb_homes import ENVELOPE
from wind_roofs import Slope, _face


def _materials(mesh):
    ids = []
    for name, dark, light, size, grain in (
            ('Scorched shingles', '#191614', '#614736', 3.7, 64),
            ('Burned decking', '#080808', '#322d29', 4.7, 38),
            ('Ash crust', '#1d1c1b', '#958c82', 6.4, 78),
            ('Charred joists', '#050506', '#40352e', 2.7, 84),
            ('Blackened attic', '#0d0a09', '#38332f', 2.4, 34)):
        botany.weather(name,dark,light,size,grain,.014,.96)
        ids.append(len(mesh.materials))
        mesh.materials.append(geo.getmat(name))
    return ids


class Plume:
    def __init__(self,anchor,normal,params,seed,*,local=False):
        rng = Random(seed+'/attic')
        n = Vector(normal).to_2d().normalized()
        self.x,self.y,self.z = anchor
        self.nx,self.ny = n
        self.draft = params['draft']
        self.rise = params['rise']
        self.local = local
        self.major = params['major']
        power = min(1,max(0,(params['strength']-.62)/.32))
        self.width = max(1.32,params['width']*(.28+.41*power))*rng.uniform(.94,1.12)
        self.depth = (1.3+3.3*power)*rng.uniform(.86,1.07)
        if local:
            # Local width, height and draft already reflect the severity of
            # the room fire. A limited fire can mark the eave without cutting
            # through the attic of a neighbouring wing.
            self.width = min(self.width,params['width'])
            self.depth *= (.0,.65,.85,1.)[params['level']] if self.major else .56
        self.a,self.b,self.c = [rng.uniform(-3,3) for _ in range(3)]

    def distance(self,x,y,z,rough=False):
        """Signed metres from an upward plume curling into the attic."""
        dx,dy,dz = x-self.x,y-self.y,z-self.z
        cross = -self.ny*dx+self.nx*dy-self.draft*dz
        depth = -self.nx*dx-self.ny*dy
        core = np.hypot(cross/self.width, (depth-.34*self.depth)/self.depth)
        # Accumulate thermal exposure under the roof, with a height penalty
        # for a lower-storey fire that has yet to reach the top floor.
        head = np.maximum(0,dz-self.rise*.82)
        d = (core-1)*self.width + .32*head
        if rough:
            d += .24*np.sin(cross*2.5+depth*1.3+self.a)*np.sin(depth*3.1+self.b)
            d += .17*np.sin(cross*6.2-depth*2.1+self.c)*np.cos(depth*4.3-self.b)
            d += .103*np.sin(cross*19.6+depth*15.4+self.b)+.12*np.cos(cross*13.1+self.a)
        if self.local:
            # Even a very wide fire cannot jump up several storeys or burn
            # downwards onto a lower garage. Fade to clean covering (.63)
            # at the limits of the actual rising column.
            d = np.maximum(d,.63+1.36*np.maximum(-dz,dz-self.rise))
            if not self.major:
                d = np.maximum(.34,d)
        return d


class Plumes:
    """Union on the original skin before any clipping or truss deformation."""
    def __init__(self,regions,seed):
        self.sources = []
        for anchor,params in regions:
            if (params['strength']<.50 or params['level']<=0 or
                    params['rise']<=0 or params['width']<=0):
                continue
            normal = params['normal']
            key = '/'.join(f'{v:.4f}' for v in (*anchor,*normal))
            self.sources.append(Plume(anchor,normal,params,seed+'/vent/'+key,local=True))

    def distance(self,x,y,z,rough=False):
        closest = np.inf
        for source in self.sources:
            closest = np.minimum(closest,source.distance(x,y,z,rough))
        return closest


def _split(polygon,threshold):
    """Cut by the heat contour and keep exact edge intersections."""
    inside,outside,crossings = [],[],[]
    for i,(p,d) in enumerate(polygon):
        q,r = polygon[i-1]
        if (d<threshold)!=(r<threshold):
            hit = (p.lerp(q,(d-threshold)/(d-r)),threshold)
            inside.append(hit)
            outside.append(hit)
            crossings.append(hit[0])
        (inside if d<threshold else outside).append((p,d))
    return inside,outside,crossings


class ScorchedSlope(Slope):
    def _pressure(self,plume,track,adaptive,vortex):
        # The fire front cuts across asphalt courses and sheathing joints.
        self.nx,self.ny = max(5,round(self.w/.184)),max(5,round(self.h/.17))
        j,i = np.indices((self.ny+1,self.nx+1))
        t,s = j/self.ny,i/self.nx
        xyz = [((1-s)*a+s*b)*(1-t)+((1-s)*d+s*c)*t
               for a,b,c,d in zip(self.a,self.b,self.c,self.d)]
        self.field = plume.distance(*xyz,rough=True)
        self.plume = plume
        self.active = self.field.min() < (.63 if isinstance(plume,Plumes) else 0.)
        self.scorched = 0.

    def patch(self,bm,coords,mat):
        pts = [p for i,p in enumerate(coords) if (p-coords[i-1]).length>.0002]
        if len(pts)<3:
            return
        fragment = bm.faces.new([bm.verts.new(p) for p in pts])
        if mat==self.mat:
            # The single-source shader stores soot coordinates on vertices.
            # Multi-room fires use face corners. Losing either custom-data
            # layer would render untouched roof strips completely black.
            fragment.copy_from_face_interp(self.face)
        fragment.material_index = mat

    def triangle(self,bm,values,mats):
        scorch,char,ash = mats[:3]
        inner,outer,edge = _split(values,0.)
        # The clipped polygon measures the actual opening even on a
        # tapering hip or a partially burned cell at two meeting fronts.
        def area(poly):
            return sum((p-poly[0][0]).cross(q-poly[0][0]).length*.5
                       for (p,_),(q,_) in zip(poly[1:],poly[2:]))
        loss = area(inner)
        if len(edge)==2:
            p,q = edge
            tip = self.n*self.rng.uniform(.056,.129)
            _face(bm,[p,q,q-tip,p-tip],ash if self.rng.random()<.28 else char)
        for bound,material in ((.33,char),(.63,scorch)):
            inner,outer,_ = _split(outer,bound)
            self.scorched += area(inner)
            self.patch(bm,[p for p,d in inner],material)
        self.patch(bm,[p for p,d in outer],self.mat)
        return loss

    def burn(self,bm,mats):
        if not self.active:
            return 0.
        # Emit broad strips for untouched roof, and only triangulate the
        # transition between intact shingles, charred deck and the hole.
        loss = 0.
        for j in range(self.ny):
            row = self.field[j:j+2]
            start = 0
            for i in range(self.nx):
                cell = row[:,i:i+2]
                if cell.min()>.63:
                    continue
                if i>start:
                    self.patch(bm,[self.pt(start,j),self.pt(i,j),self.pt(i,j+1),
                                   self.pt(start,j+1)],self.mat)
                start = i+1
                span = self.w+(self.top-self.w)*(j+.5)/self.ny
                if cell.max()<0:
                    loss += span*self.h/(self.ny*self.nx)
                    continue
                corners = [(self.pt(x,y),self.field[y,x]) for x,y in
                           ((i,j),(i+1,j),(i+1,j+1),(i,j+1))]
                loss += self.triangle(bm,corners[:3],mats)
                loss += self.triangle(bm,corners[2:]+corners[:1],mats)
            if start<self.nx:
                self.patch(bm,[self.pt(start,j),self.pt(self.nx,j),
                               self.pt(self.nx,j+1),self.pt(start,j+1)],self.mat)
        bm.faces.remove(self.face)
        if not loss:
            return 0.
        self.nx = max(4,round(self.w/.61))
        # Reuse the original wall-bearing geometry and sag only the heated
        # part of the truss, keeping its ends and bottom chords in contact.
        before = len(bm.verts)
        self.frame(bm,[None,*mats],False)
        bm.verts.ensure_lookup_table()
        for i in range(before,len(bm.verts)):
            p = bm.verts[i].co
            if p.z>self.a.z+.24:
                heat = -self.plume.distance(*p)
                if heat>0:
                    free = min(p.z-self.a.z-.24,self.c.z-p.z-.17)
                    p.z -= min(.39,.24*heat)*max(0,free)
        return loss


def apply(result,b,anchor,normal,params,*,regions=None):
    if b['kind'] not in ENVELOPE or b['fire_damage'].get('burnout'):
        return
    seed = b['fire_damage']['seed']
    if regions is None:
        if not params['major'] or params['strength']<.67:
            return
        plume = Plume(anchor,normal,params,seed)
    else:
        plume = Plumes(regions,seed)
        if not plume.sources:
            return
    total = scorched = 0.
    for ob in list(result.objects):
        if ob.type!='MESH':
            continue
        ids = {i for i,m in enumerate(ob.data.materials) if 'shingles' in m.name.lower()}
        if not ids:
            continue
        bm = bmesh.new()
        try:
            bm.from_mesh(ob.data)
            bm.normal_update()
            slopes = [ScorchedSlope(f,seed,plume,None) for f in bm.faces
                      if f.material_index in ids and len(f.verts) in (3,4)
                      and .5<f.normal.z<.9999 and f.calc_area()>7.]
            if not any(p.active for p in slopes):
                continue
            clone = ob.copy()
            mesh = clone.data = ob.data.copy()
            mats = _materials(mesh)
            loss = sum(p.burn(bm,mats) for p in slopes)
            bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
            bm.normal_update()
            bm.to_mesh(mesh)
            mesh.update()
        finally:
            bm.free()
        result.objects.unlink(ob)
        result.objects.link(clone)
        total += loss
        scorched += sum(p.scorched for p in slopes)
        result['fire_roof_loss_m2'] = float(total)
        result['fire_roof_scorched_m2'] = float(scorched)

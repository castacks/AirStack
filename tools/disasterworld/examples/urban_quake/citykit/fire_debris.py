"""Settle heat-fractured glazing and residue on finished world geometry.

Each source is an actual removed pane, including its measured size and side.
A downward support query catches balconies, surviving canopies, room floors,
furniture, cars, sidewalks and the sloping verge. No dynamic bodies are used.
"""
from collections import defaultdict, OrderedDict
from math import cos, sin, tau, floor, sqrt, isfinite
from random import Random

import bpy
import numpy as np
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree

import geo


class _Support:
    """Index nearby receiving meshes, sharing each local BVH across instances."""
    def __init__(self,placed,key='fire_failed_glazing',cache_limit=None,*,points=()):
        self.grid=defaultdict(list)
        self.trees=OrderedDict()
        self.cache_limit=cache_limit
        # Structural falls already have world-space sources in the plan.
        # Fire and broken glass derive theirs from the affected panes.
        cells={(floor(x/8),floor(y/8)) for x,y in points}
        for ob in placed:
            panes=ob.instance_collection.get(key,())
            for k in range(0,len(panes),7):
                p=ob.matrix_basis@Vector(panes[k:k+3])
                cells.add((floor(p.x/8),floor(p.y/8)))
        self.active={(i+a,j+b) for i,j in cells for a in (-1,0,1) for b in (-1,0,1)}
        if not self.active:return
        bpy.context.view_layer.update()
        for ob in bpy.context.scene.objects:
            # A receiving balcony or carport may belong to an intact
            # neighbour. Parcel origins are often far from the actual wall,
            # so use the transformed mesh bounds in _add for all parcels.
            if ob.instance_collection and not ob.get('asset_key'):
                # Only long street and block templates reach beyond this halo.
                if not any(token in ob.instance_collection.name for token in
                           ("('block',","('street',","('park',")):
                    i,j=floor(ob.location.x/8),floor(ob.location.y/8)
                    if (i,j) not in self.active:continue
            self._add(ob,Matrix.Identity(4))

    def _add(self,ob,parent):
        if ob.type=='MESH' and not ob.get('transparency') and len(ob.data.polygons):
            m=parent@ob.matrix_basis
            vertices=[m@Vector(p) for p in ob.bound_box]
            x,y,z=zip(*vertices)
            inv=m.inverted_safe()
            item=min(x),max(x),min(y),max(y),min(z),max(z),ob.data,m,inv
            for i in range(floor(min(x)/8),floor(max(x)/8)+1):
                for j in range(floor(min(y)/8),floor(max(y)/8)+1):
                    if (i,j) in self.active:self.grid[i,j].append(item)
        elif ob.instance_collection:
            col=ob.instance_collection
            if col.name.startswith(("Shared ('tree'", "Shared ('grass", "Shared ('bush'",
                                    "Shared ('flowers'", "Shared ('understory'",
                                    "Shared ('shrub'",'Singed crown','Burned planting')):return
            m=parent@ob.matrix_basis
            for child in col.objects:self._add(child,m)

    def _tree(self,mesh):
        if mesh not in self.trees:
            # Earthquake fallout can span a whole city. Bound the number of
            # resident BVHs while retaining frequently hit terrain and streets.
            if self.cache_limit and len(self.trees)>=self.cache_limit:
                self.trees.popitem(last=False)
            # Use the same triangles as Cycles, including triangulated grades.
            points=np.empty((len(mesh.vertices),3),'f')
            triangles=np.empty((len(mesh.loop_triangles),3),'i')
            mesh.vertices.foreach_get('co',points.ravel())
            mesh.loop_triangles.foreach_get('vertices',triangles.ravel())
            self.trees[mesh]=BVHTree.FromPolygons(points.tolist(),triangles.tolist(),all_triangles=True)
        elif self.cache_limit:
            self.trees.move_to_end(mesh)
        return self.trees[mesh]

    def below(self,x,y,z,drop):
        start=Vector((x,y,z))
        top=z-drop
        normal=None
        for a,b,c,d,lo,hi,mesh,m,inv in self.grid.get((floor(x/8),floor(y/8)),()):
            if not (a<=x<=b and c<=y<=d and lo<z and hi>top):continue
            down=inv.to_3x3()@Vector((0,0,-1))
            hit,n,_,_=self._tree(mesh).ray_cast(inv@start,down,(z-top)*down.length)
            if hit is not None:
                h=(m@hit).z
                if h>top:
                    top=h
                    normal=(inv.to_3x3().transposed()@n).normalized()
        if normal is None or abs(normal.z)<.82 or z-top<.056:return
        # Gradient of the triangle where the fragment rests.
        return top,-normal.x/normal.z,-normal.y/normal.z


def _piece(x,y,support,length,material,r,glass):
    """Angular fragments with chipped, thin glass edges and porous cinders."""
    z,u,v=support
    a=r.uniform(0,tau)
    c,s=cos(a),sin(a)
    width=length*r.uniform(.21,.84)
    thickness=r.uniform(.003,.007) if glass else length*r.uniform(.11,.37)
    verts=[]
    for dx,dy in ((-.54,-.37),(.46,-.29),(.31,.54),(-.49,.24)):
        p=length*dx*r.uniform(.71,1.24)
        q=width*dy*r.uniform(.55,1.35)
        X,Y=p*c-q*s,p*s+q*c
        verts.append((x+X,y+Y,z+u*X+v*Y+.0008))
    if glass and r.random()<.57:verts.pop()
    n=len(verts)
    tip=r.uniform(0,.054)*length
    verts.extend((X,Y,Z+thickness+(tip if i==1 else 0)) for i,(X,Y,Z) in enumerate(verts[:]))
    faces=[tuple(range(n,2*n)),tuple(reversed(range(n)))]
    faces.extend(geo.strip(n))
    geo.poly(verts,faces,material)


def _dust(x,y,support,r):
    """Small irregular accumulations of ash around the heavier cinders."""
    z,u,v=support
    w,d=r.uniform(.08,.29),r.uniform(.07,.19)
    h=r.uniform(.007,.028)
    verts=[(x,y,z+h)]
    n=10
    for i in range(n):
        a=(i+r.uniform(-.24,.24))*tau/n
        px,py=cos(a)*w*r.uniform(.54,1.),sin(a)*d*r.uniform(.55,1.)
        verts.append((x+px,y+py,z+px*u+py*v-.0006))
    geo.poly(verts,[(0,i+1,1+(i+1)%n) for i in range(n)],
             r.choice(('Loose ash','Char flakes','Loose cinders')))


def _panes(ob):
    """Check the one-to-one link between a removed pane and its local heat."""
    part=ob.instance_collection
    panes=part.get('fire_failed_glazing',())
    strengths=part.get('fire_pane_strengths')
    if (len(panes)%7 or len(panes)!=7*ob.get('fire_panes',len(panes)//7)
        or (panes and 'fire_region_sources' in part and strengths is None)
        or (strengths is not None and (len(strengths)!=len(panes)//7
                                      or any(not 0.<=s<=1. for s in strengths)))):
        raise ValueError(f"{ob.name}: inconsistent fire pane records")
    return panes,strengths


def _vents(site,ob):
    """Severe, measured openings in world coordinates. Soot alone cannot vent."""
    import fire_regions
    sources=ob.instance_collection.get('fire_region_sources')
    if sources is None:
        if 'fire_vent' not in ob or site['grade']!=2:return
        if site['fire_damage'].get('region_model')==1:
            raise ValueError(f"{ob.name}: vent without a fire region")
        if 'fire_failed_glazing' in ob.instance_collection:
            panes,_=_panes(ob)
            point=Vector(ob['fire_vent'])
            if not any((ob.matrix_basis@Vector(panes[j:j+3])-point).length<.001
                       for j in range(0,len(panes),7)):
                raise ValueError(f"{ob.name}: legacy vent without a failed pane")
        yield 1.,tuple(ob['fire_vent']),tuple(ob['fire_normal']),''
        return
    panes,_=_panes(ob)
    groups=ob.instance_collection.get('fire_groups')
    if len(sources)%7 or (groups is not None and len(groups)!=len(panes)//7):
        raise ValueError(f"{ob.name}: incomplete fire source")
    for k in range(0,len(sources),7):
        record=sources[k:k+7]
        x,y,z,nx,ny,strength,vent=record
        if (not all(map(isfinite,record)) or vent not in (0,1) or not 0<=strength<=1):
            raise ValueError(f"{ob.name}: invalid fire source")
        if not vent:continue
        # Require centre and outward normal to match an actual fracture.
        # A wall or a nearby intact floor must never stand in for the vent.
        if not any(all(abs(panes[j+i]-record[i])<.001 for i in range(5))
                   for j in range(0,len(panes),7) if groups is None or groups[j//7]==k//7):
            raise ValueError(f"{ob.name}: vent without a failed pane")
        if fire_regions.grade(strength)<3:continue
        at=ob.matrix_basis@Vector((x,y,z))
        n=ob.matrix_basis.to_3x3()@Vector((nx,ny,0))
        if n.length<.001:raise ValueError(f"{ob.name}: fire vent has no normal")
        n.normalize()
        yield strength,tuple(at),(n.x,n.y),f'/vent/{x:.3f}/{y:.3f}/{z:.3f}'


def smoke_sources(sites,placed):
    """Share the scene's 12-volume-column budget across fires and openings."""
    candidates=[]
    for site in sites:
        uid=site['id']
        vents=sorted(_vents(site,placed[uid]),key=lambda v:(-v[0],v[3]))
        for rank,(_,point,normal,suffix) in enumerate(vents):
            # Let the first vent on a nearby building compete before adding
            # another column to the same building. Preserve legacy ordering.
            cost=site['hazard']['spread_cost_m']+rank*32.
            candidates.append((cost,uid,rank,site,point,normal,suffix))
    selected=[]
    for _,uid,_,site,point,normal,suffix in sorted(candidates,key=lambda c:c[:3]):
        x,y,z=point
        for other,(a,b,c),_,_ in selected:
            d2=(x-a)**2+(y-b)**2
            # A rendered column reaches about 14 m high and 6 m across.
            # Allow visible vents across the street and on distant floors.
            if suffix:
                spacing=9. if uid==other['id'] else 14.
                if d2+(.6*(z-c))**2<spacing**2:break
            elif d2<32.**2:break
        else:
            selected.append((site,point,normal,suffix))
            if len(selected)==12:break
    return selected


def scatter(sites,placed):
    """Use independent per-pane streams, preserving earlier failures at L2/L3."""
    active=[placed[b['id']] for b in sites
            if placed[b['id']].instance_collection.get('fire_failed_glazing')]
    if not active:return
    support=_Support(active,cache_limit=256)
    glass=('Glazing flake','Frosted flake','Smoked flake')
    for name,tint,rough,metal in zip(glass,('#8faeb1','#ccd7d1','#4e6465'),(.088,.18,.19),(.52,.32,.59)):
        geo.material(name,tint,rough,metal)
    geo.material('Char flakes','#292321',.94,noise=.78,scale=39)
    geo.material('Loose ash','#999180',.96,noise=.88,scale=47)
    geo.material('Loose cinders','#65584e',.98,noise=.98,scale=27)
    total=[0,0,0]
    for b in sites:
        ob=placed[b['id']]
        panes,strengths=_panes(ob)
        if not panes:continue
        info=b['fire_damage']
        theta=info['direction']
        count=[0,0,0]
        for k in range(0,len(panes),7):
            x,y,z,nx,ny,width,area=panes[k:k+7]
            # The pane area sets the quantity of glass. Its own heat sets
            # residue, independent of hot rooms elsewhere on the parcel.
            heat=strengths[k//7] if strengths is not None else info['strength']
            p=ob.matrix_basis@Vector((x,y,z))
            u,v,_=ob.matrix_basis.to_3x3()@Vector((nx,ny,0))
            outward=u*cos(theta)+v*sin(theta)
            cross=u*sin(theta)-v*cos(theta)
            for side in (-1,1):
                r=Random(f"{info['seed']}/spill/{x:.3f}/{y:.3f}/{z:.3f}/{side}")
                exterior=side==1
                # Higher panes cast a wider fan outside. Light flakes drift
                # more than glass. A frame lip leaves a gap at the wall.
                reach=min(4.9,1.35+.19*z) if exterior else 1.58
                amount=.52+side*.17*outward
                n=round((16+30*sqrt(area))*amount)
                dust=round(n*max(0.,heat-.43)*(1.77 if exterior else 1.1))
                with geo.group('Fire fallout outside' if exterior else 'Fire fallout inside'):
                    for j in range(n+dust):
                        shard=j<n
                        d=.29+reach*r.random()**1.66
                        drift=(.23 if shard else .52)*cross if exterior else .06*cross
                        t=r.uniform(-.4,.4)*width+d*(drift+r.gauss(0,.26))
                        X=p.x+u*d*side-v*t
                        Y=p.y+v*d*side+u*t
                        hit=support.below(X,Y,p.z,z+4 if exterior else 3.39)
                        if not hit:continue
                        if shard:
                            length=min(.41,width*.64)*(.084+.84*r.random()**2.8)
                            if strengths is None:mat=r.choice(glass)
                            else:
                                shade=r.random()
                                mat=glass[2] if shade<.56*heat**2 else glass[int(shade>.68)]
                        else:
                            length=.026+.196*r.random()**2.6
                            mat='Char flakes' if r.random()<.74 else 'Loose ash'
                            if exterior and r.random()<.24:
                                _dust(X,Y,hit,r)
                        _piece(X,Y,hit,length,mat,r,shard)
                        count[int(exterior) if shard else 2]+=1
        for k,name in enumerate(('fire_inside_glass','fire_outside_glass','fire_loose_ash')):
            ob[name]=count[k]
            total[k]+=count[k]
            bpy.context.scene[name]=total[k]
    print('FIRE FALLOUT inside, outside, residue:',*total,flush=True)

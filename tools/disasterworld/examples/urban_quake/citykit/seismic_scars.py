"""Recessed racking damage on infill panels still present in the urban frame."""
from random import Random

import bmesh

from wind_assets import _shatter
from wind_envelope import _finish, _buckled


def _groove(bm,mesh,wall,face,sign,corner,moderate,rng):
    """Replace the outside skin of one box. Keep all four edges and the back.

    A diagonal groove opens up across the panel, widening locally where
    the facing has chipped away. Metal sheets kink instead of shedding brick.
    """
    a,b,d,c=sorted(face.verts,key=lambda v:(v.co.z,wall.uvz(v.co)[0]))
    x0,y,z0=wall.uvz(a.co)
    x1,_,z1=wall.uvz(c.co)
    width,height=x1-x0,z1-z0
    skin=face.material_index
    kind=mesh.materials[skin].name
    metal=kind.startswith('panel')
    if metal:
        core=_finish(mesh,'Kinked sheet','#686e72',.55)
    elif kind.startswith('brick'):
        core=_finish(mesh,'Spalled brick','#895742')
    else:
        core=_finish(mesh,'Exposed aggregate','#8b877f')
    shadow=_finish(mesh,'Racking fissure','#393331')
    bm.faces.remove(face)
    # Rise out of the window corner along the pier and propagate the other
    # way down the sill. Both start at the actual corner of the opening.
    pier=height>3.
    low=corner+.008 if pier else .03
    high=min(height-.02,low+rng.uniform(.82,1.93 if moderate else 1.37)) if pier else height-.008
    extent=width*rng.uniform(.66,.91) if pier else width*rng.uniform(.28,.49)
    n=rng.randint(8,13)
    spread=rng.uniform(.15,.44)
    focal=rng.uniform(.26,.76)
    fork=rng.randint(n//3,n*2//3)
    branch=not metal and width>.35
    prior=None
    for i in range(n+1):
        t=i/n
        z=z0+low+(high-low)*t
        travel=t if pier else 1-t
        jitter=rng.uniform(-.088,.088)*min(1.,travel*6)
        u=min(width*.91,.012+max(.012,travel+jitter)*extent) if travel else .009
        x=x0+u if (sign<0)==pier else x1-u
        peak=max(0.,1.-abs(t-focal)/spread)
        half=rng.uniform(.004,.014)
        if moderate or metal:
            half+=peak*rng.uniform(.044,.18)
        half=min(half,.72*min(x-x0,x1-x))
        depth=(.025+.08*peak if moderate else .018)*rng.uniform(.65,1.1)
        exposed=core if metal or half>.025 else shadow
        strip=[(x0+.001,0),(x-half,0),(x,depth if 0<i<n else 0),(x+half,0),(x1-.001,0)]
        mats=[skin,exposed,core if metal else shadow,skin]
        if branch:
            # A thin fork diverges from one lip partway along the crack.
            # Keep its vertices in the flat skin up to the junction.
            k=3 if sign>0 else 0
            start,end=strip[k][0],strip[k+1][0]
            span=end-start
            distance=.003 if i<=fork else span*(i-fork)/(n-fork)*rng.uniform(.38,.83)
            distance=min(span*.85,distance)
            split=start+distance if sign>0 else end-distance
            edge=min(.31*min(distance,span-distance),rng.uniform(.002,.009))
            hollow=rng.uniform(.009,.023) if fork<i<n else 0
            strip[k+1:k+1]=[(split-edge,0),(split,hollow),(split+edge,0)]
            mat=shadow if i>fork else skin
            mats[k:k+1]=[skin,mat,mat,skin]
        row=[bm.verts.new(wall.xyz(xp,y+offset,z)) for xp,offset in strip]
        if prior is None:
            bm.faces.new([a,b,*reversed(row)]).material_index=skin
        else:
            # Stitch the surface to the original perimeter without cutting
            # the backing. Even the deepest spall leaves the infill solid.
            bm.faces.new((a,prior[0],row[0])).material_index=skin
            bm.faces.new((b,row[-1],prior[-1])).material_index=skin
            for j,mat in enumerate(mats):
                bm.faces.new((prior[j],prior[j+1],row[j+1],row[j])).material_index=mat
        prior=row
    for patch in ((a,row[0],d),(b,c,row[-1]),(*row,c,d)):
        bm.faces.new(patch).material_index=skin


def _splinters(bm,mesh,wall,centre,rng):
    """Loose chips on the retained slab immediately behind this window."""
    glass=_finish(mesh,'Glazing flake','#8faeb1',.52)
    for _ in range(rng.randint(7,16)):
        u=centre+rng.uniform(-.35,.35)*wall.pitch
        v=rng.triangular(.33,1.39,.47)
        w=rng.uniform(.015,.092)
        points=[wall.xyz(u+w*dx,v+w*dy,z)
                for dx,dy,z in [(-1,-.52,.003),(1,-.22,.003),(rng.uniform(-.91,.71),.55,rng.uniform(.004,.012))]]
        bm.faces.new([bm.verts.new(p) for p in points]).material_index=glass


def scar(bm,mesh,wall,seed,moderate,glazing):
    """Operate on real exterior wall panels and muntins of one eligible bay."""
    centre=wall.core[0]
    rng=Random(f'{seed}/{wall.side}/{centre:.3f}')
    piers=[]
    sill=None
    frames=[]
    for face in bm.faces:
        if len(face.verts)!=4:continue
        x,y,z=wall.uvz(face.calc_center_median())
        if abs(x-centre)>=.5*wall.pitch:continue
        if glazing:
            # The pack already contains broken windows. Preserve the original
            # remnants when the clear pane at this location is already gone.
            if moderate and abs(y-.114)<.003 and abs(x-centre)<.01 and face.calc_area()>1.:
                edge=_finish(mesh,'Glazing flake','#8faeb1',.52)
                frost=_finish(mesh,'Frosted flake','#ccd7d1',.18)
                _shatter(bm,face,rng,edge,frost)
                bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
                return 1
            continue
        if abs(y)>.001 and abs(y+.043)>.001:continue
        us,vs,zs=zip(*(wall.uvz(v.co) for v in face.verts))
        if max(vs)-min(vs)>.001:continue
        w,h=max(us)-min(us),max(zs)-min(zs)
        if abs(y+.043)<.001 and abs(w-.052)<.002 and h>1.:
            frames.append((face,x,z,w,h))
        elif (abs(y)<.001 and mesh.materials[face.material_index].name.startswith(('brick','cast','panel'))
              and min(zs)<.01):
            if h>3.3:piers.append((face,x))
            elif w>1 and h>.15:sill=face
    if not piers and not sill:return 0
    corner=max(v.co.z for v in sill.verts) if sill else .19
    sign=1
    if piers:
        face,x=rng.choice(piers)
        sign=1 if x<centre else -1
        _groove(bm,mesh,wall,face,sign,corner,moderate,rng)
    if sill and (moderate or not piers or rng.random()<.52):
        _groove(bm,mesh,wall,sill,sign,corner,moderate,rng)
    if moderate:
        if frames:
            face,x,z,w,h=rng.choice(frames)
            verts={e.other_vert(v) for v in face.verts for e in v.link_edges}
            _buckled(verts,wall,(x,.034,z,w,.154,h),rng,rng.uniform(.16,.37))
        _splinters(bm,mesh,wall,centre,rng)
    return 1

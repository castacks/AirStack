"""Static exterior fallout from the infill bays removed during assembly."""
from math import cos, sin, pi, floor, sqrt
from random import Random


def _pieces(src, seed):
    """Sample within the same clipped fan used for vehicle and prop impacts.

    Distances here are local to the wall. Reserve room for the full oriented
    fragment, including at the standing neighbour across a narrow gap.
    """
    r = Random(f"quake/fallout/{seed}/{src['key']}")
    width = src['width']
    reach = min(src['reach'], src['mesh_reach'])
    chips = src.get('severity') == 'moderate'
    glass = src['material'] == 'glass'
    brick = src['material'] == 'brick'
    count = width * sqrt(len(src['floors'])) * r.uniform(.85, 1.15)
    cores = [r.uniform(-.68, .68) for _ in range(r.randint(1, 3))]
    rubble = ('Clay spall', 'Clay spall', 'Fired chip', 'Mortar chunk') if brick else (
        'Cement spall', 'Cement spall', 'Mortar chunk', 'Aggregate chip')
    c, s = cos(src['angle']), sin(src['angle'])
    # Several lifts build a dense toe. Fine fragments travel further. Curtain
    # walls shed glazing, gaskets and framing rather than heavy masonry.
    for layer, kind, rate in ((0,'block',0 if glass else 8),
                              (1,'block',0 if glass else 5),
                              (1,'frame',0 if chips else 3 if glass else 1.4),
                              (2,'brick',7 if brick else 0),
                              (2,'chip',0 if glass else 11 if brick else 16),
                              (2,'pane',6 if chips else 22 if glass else 6)):
        for i in range(round(count*rate)):
            t = r.random()**(2.35 if kind=='block' else 1.55)
            if kind=='pane' and i==0:
                t = .99
            if kind=='frame':
                length, breadth, height = r.uniform(.29,1.33), r.uniform(.04,.08), r.uniform(.03,.065)
                mat = r.choice(('Steel sash','Alloy sash'))
            elif kind=='brick':
                length = r.uniform(.15,.264)
                breadth, height = r.choice(((.115,.091),(.091,.115)))
                mat = r.choice(('Clay spall','Fired chip'))
            elif kind=='pane':
                length = r.uniform(.056,.52 if glass and not chips else .24)*(1-.4*t)
                breadth, height = length*r.uniform(.21,.84), r.uniform(.005,.011)
                mat = r.choice(('Glazing flake','Frosted flake'))
            else:
                length = (r.uniform(.28,.74) if kind=='block' else r.uniform(.06,.31))*(1-.54*t)
                breadth, height = length*r.uniform(.36,.8), length*r.uniform(.22,.52)
                mat = r.choice(rubble)
            a = r.uniform(-pi,pi)
            df = .5*(abs(length*cos(a))+abs(breadth*sin(a)))
            dl = .5*(abs(length*sin(a))+abs(breadth*cos(a)))
            start, end = .14+df, reach-df-.025
            f = start+(end-start)*t
            limit = .5*width+.15*(f-df)-dl-.01
            if start>end or limit<=0:
                continue
            core = r.choice(cores)
            lateral = limit*(r.uniform(-1,1) if r.random()<.33 else r.triangular(-1,1,core))
            x = src['x']+c*f-s*lateral
            y = src['y']+s*f+c*lateral
            # Each storey has its own release height. Lower failures cannot
            # put fragments on intact balconies above them.
            release = src['height']-3.6*(max(src['floors'])-r.choice(src['floors']))-.55
            yield layer, x, y, release, mat, _shape(r,kind,length,breadth,height,a+src['angle'])


def _shape(r, kind, length, breadth, h, angle):
    """Two rings of a fractured prism or an extruded section of sash."""
    a, b = length/2, breadth/2
    if kind=='frame':
        profile = [(-b,0),(b,0),(b,.21*h),(-.63*b,.21*h),(-.63*b,h),(-b,h)]
        verts = [(x,y,z) for x in (-a,a) for y,z in profile]
    else:
        if kind=='pane':
            ring = [(-a,-b),(a,r.uniform(-.99,-.16)*b),(a*r.uniform(-.23,.9),b)]
            if r.random()<.48:
                ring.append((-a,r.uniform(.15,.96)*b))
            taper = 1.
        elif kind=='brick':
            ring = [(-a,-b),(a*r.uniform(.42,.94),-b),(a,b*r.random()),(a,b),(-a,b)]
            taper = .98
        else:
            ring = [(-a,-b*r.random()),(-a*r.random(),-b),(a,-b*r.random()),
                    (a,b*r.random()),(a*r.random(),b),(-a,b*r.random())]
            taper = r.uniform(.61,.97)
        verts = [(x,y,0) for x,y in ring]
        verts += [(x*taper,y*taper,h if kind in ('pane','brick') else h*r.uniform(.5,1.1)) for x,y in ring]
    c, s = cos(angle), sin(angle)
    return [(c*x-s*y,s*x+c*y,z) for x,y,z in verts]


def _settle(src, seed, base, support, colors):
    """Catch on the first actual receiver, including earlier lifts of rubble."""
    from mathutils.bvhtree import BVHTree
    import geo
    verts, batches = [], []
    pile = previous = None
    for layer,x,y,release,mat,offsets in _pieces(src,seed):
        if layer!=previous and batches:
            pile = BVHTree.FromPolygons(verts,[face for faces,_ in batches for face in faces])
        previous = layer
        start = base+release
        hit = support.below(x,y,start,release+8.)
        if hit is None:
            continue
        z, u, v = hit
        if pile:
            point, normal, _, _ = pile.ray_cast((x,y,start),(0,0,-1),start-z)
            if point is not None:
                if normal.z<.72:
                    continue
                # A long frame balanced on one chip cannot tilt through
                # the pavement beneath it. Lower its end to grade at most.
                du, dv = -normal.x/normal.z-u, -normal.y/normal.z-v
                fall = max(-dx*du-dy*dv-dz for dx,dy,dz in offsets)
                lean = min(1.,(point.z-z)/max(1e-6,fall))
                z, u, v = point.z, u+lean*du, v+lean*dv
        off = len(verts)
        n = len(offsets)//2
        verts.extend((x+dx,y+dy,z+dz+u*dx+v*dy) for dx,dy,dz in offsets)
        faces = [tuple(reversed(range(n))), tuple(range(n,2*n)), *geo.strip(n)]
        batches.append(([tuple(off+j for j in face) for face in faces],colors.get(mat,mat)))
    if batches:
        geo.surface_mesh(verts,batches)
    return len(batches)


def _colors(finish):
    """Match the installed finish without projecting intact courses onto chips."""
    import geo
    from fronts import BRICK, CAST
    clay = BRICK[finish]
    fired = '#'+''.join(f'{round(.81*int(clay[i:i+2],16)):02x}' for i in (1,3,5))
    return {name:geo.material(f'{name} {finish}',color,.91,noise=.74,scale=29)
            for name,color in (('Clay spall',clay),('Fired chip',fired),('Cement spall',CAST[finish]))}


def scatter(d, surface):
    """Draw only the additional bay losses. Legacy scenes retain their piles."""
    sources = [s for s in d['sources'] if s.get('secondary_bay')]
    if not sources:
        return 0
    import bpy, geo
    from fire_debris import _Support
    support = _Support([],cache_limit=256,points=((s['x'],s['y']) for s in sources))
    finishes = {b['id']:b['rule']['finish'] for b in d.get('buildings',())}
    palettes = {f:_colors(f) for f in sorted(set(finishes.values())|{0})}
    for name, color in (('Mortar chunk','#b3a391'),('Aggregate chip','#66615b')):
        geo.material(name,color,.91,noise=.74,scale=29)
    geo.material('Steel sash','#444745',.39,.65)
    geo.material('Alloy sash','#898e8d',.35,.62)
    geo.material('Glazing flake','#8faeb1',.088,.52)
    geo.material('Frosted flake','#ccd7d1',.18,.32)
    geo.start('Earthquake wall fallout')
    pieces = 0
    for i,src in enumerate(sorted(sources,key=lambda s:s['key'])):
        x, y = src['x'], src['y']
        z = src['z'] if 'z' in src else surface(x,y) if surface else 0.
        with geo.group(f'Rubble {floor(x/32)} {floor(y/32)}'):
            colors = palettes[finishes.get(src.get('building'),0)]
            pieces += _settle(src,d['seed'],z,support,colors)
        if i%64==63:
            geo.flush()
    geo.flush()
    bpy.context.scene['quake_fallout_pieces'] = pieces
    return pieces

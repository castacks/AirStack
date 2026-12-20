"""Settled fragments at collapse fronts. Geometry depends only on the disaster.

An inclined broken plate can leave a small space above the pavement. Its
outer lip rests on a measured surface and its rear rests on the debris pile.
Build these fragments even when the scene contains no people.
"""
from collections import defaultdict
from math import cos, sin, pi, hypot
import bpy
import bmesh
from mathutils import Matrix, Vector

from occupancy import stream
from suburb_homes import plan as house_plan
from survivors import contact, fragments

UP = contact.UP


def _palette(timber):
    # Preserve the generated material networks, including their weathering.
    sources = (('slate shingles','shingle joint','collapse grit') if timber else
               ('Collapse / #aaa295','concrete','cast1'))
    def finish(base, names, color):
        label = 'Collapse timber ' if timber else 'Collapse void '
        mat = bpy.data.materials.get(label+base)
        if mat is not None:
            return mat
        source = next((bpy.data.materials.get(n) for n in names if n in bpy.data.materials),None)
        if source:
            mat = source.copy()
        else:
            mat = bpy.data.materials.new(label+base)
            mat.diffuse_color = (*color,1.)
            mat.roughness = .87
        mat.name = label+base
        mat['dw_rubble'] = True
        return mat
    return {'face':finish('face',sources,(.28,.26,.235)),
            'break':finish('edge',('old plaster','Collapse / #c6baab','cast2'),(.4,.36,.31)),
            'metal':finish('bar',('Collapse / oxidation','zinc'),(.14,.088,.05)),
            'timber':finish('wood',('splintered pine','cedar','oak'),(.26,.145,.067)),
            'dust':finish('grit',('collapse grit','Collapse / #706964','mortar chips'),(.21,.19,.17))}


def _buttress(mesh, rng, length, width, high, palette, timber, scree):
    """Tapered heap of fractured pieces under the inner edge of a leaning panel."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    try:
        for mat in palette.values():
            if not any(m == mat for m in mesh.materials):
                mesh.materials.append(mat)
        def chunk(x,y,z,sx,sy,sz,mat):
            angle = rng.uniform(-.6,.6)
            c,s = cos(angle),sin(angle)
            n = rng.randrange(5,9)
            bands = []
            for layer in range(3):
                ring = []
                for i in range(n):
                    a = 2*pi*(i+rng.uniform(-.17,.17))/n
                    fac = rng.uniform(.85,1.14)*(.61 if layer == 2 else 1.)
                    u,v = sx*fac*cos(a),sy*fac*sin(a)
                    h = z + sz*((-.93, .18, .94)[layer]+rng.uniform(-.12,.12))
                    ring.append(bm.verts.new((x+c*u-s*v,y+c*v+s*u,h)))
                bands.append(ring)
            slot = mesh.materials.find(mat.name)
            for lower,upper in zip(bands,bands[1:]):
                for i in range(n):
                    bm.faces.new((lower[i-1],lower[i],upper[i],upper[i-1])).material_index=slot
            bm.faces.new(bands[0][::-1]).material_index=slot
            bm.faces.new(bands[-1]).material_index=slot
        u = rng.uniform
        bulk = palette['timber'] if timber else palette['dust']
        # Bearing fragments extend below the contact plane and interlock
        # with the rear third of the damaged roof/floor, leaving the toe open.
        for j in (-1,1):
            chunk(j*width*u(.11,.23),length*.49,.42*high,
                  width*u(.21,.35),length*u(.155,.209),.63*high,bulk)
        for i in range(rng.randint(14,29)):
            size = u(.065,.35)
            x = u(-.57,.57)*width
            y = u(.34,.69)*length
            z = high*max(0.,1.-abs(x)/(.53*width)-abs(y/length-.48)*4.)
            chunk(x,y,z*.82+size*.19,size,size*u(.52,1.24),size*u(.4,.85),
                  rng.choice([bulk,palette['dust'],palette['break'],palette['face']]))
        for x,y,z,size in scree:
            chunk(x,y,z+size*.09,size,size*u(.38,1.12),size*u(.25,.65),
                  rng.choice([bulk,palette['dust'],palette['break'],palette['face']]))
        bm.normal_update()
        bm.to_mesh(mesh)
    finally:
        bm.free()
    mesh.update()


def _scree(world, xf, length, width, rng):
    """Loose fragments from the torn edges, grounded on the local grade."""
    inv = xf.inverted()
    u = rng.uniform
    chips = []
    for side in (-1,1):
        for _ in range(rng.randint(2,5)):
            cx = side*(width*.46+u(.01,.50))
            cy = length*u(-.53,.37)
            for _ in range(rng.randint(4,10)):
                x,y = rng.gauss(cx,.22),rng.gauss(cy,.18)
                size = .022+.15*rng.random()**2
                p = xf @ Vector((x,y,0.))
                hit = world.cast(p+.27*UP,-.55*UP)
                if contact.eligible(hit,False):
                    chips.append((x,y,(inv @ hit[0]).z,size))
    return chips


def _grade(world, anchor, heading, length, width, high):
    """Reject kerbs, cars, walls and unstable bearings across the street edge."""
    center = world.cast(anchor+UP*.84,-UP*1.95)
    if not contact.eligible(center,False):
        return
    base, normal, _ = center
    tangent = UP.rotation_difference(normal).to_matrix() @ Matrix.Rotation(heading,3,'Z')
    transform = tangent.to_4x4()
    transform.translation = base
    # Angle the underside along the actual road normal. Its outer edge must
    # contact dry, continuous terrain and its span must clear existing props.
    for a,b in ((-.39,-.5),(0.,-.5),(.39,-.5),(-.36,0.),(.36,0.),(0.,-.21)):
        p = transform @ Vector((width*a,length*b,0))
        foot = world.cast(p+.18*UP,-.33*UP)
        if not contact.eligible(foot,False) or abs(foot[0].z-p.z) > .027:
            return
    # The rear supports can bear on a prior debris pile, but cannot bridge
    # a drop in the ground or bury a standing prop at the rear of the span.
    for a in (-.18,.18):
        p = transform @ Vector((width*a,length*.49,0))
        foot = world.cast(p+UP*(high+.32),-UP*(high+.41))
        if not foot or foot[0].z > p.z+high*.65:
            return
        mat = foot[2]
        if not contact.eligible(foot,False) and not (mat and (
                mat.get('dw_rubble') or mat.name.lower().startswith('collapse '))):
            return
    for a in (-.49,-.24,0.,.24,.49):
        start = transform @ Vector((a*width,-length*.5,.12))
        if world.cast(start,tangent @ Vector((0.,length*.95,(high+.034)*.95))):
            return
        if world.cast(start+UP*.56,tangent @ Vector((0.,length*.86,0.))):
            return
    return transform


def _slots(b,sources):
    urban = 'lot' not in b
    if urban:
        c,s = cos(b['yaw']),sin(b['yaw'])
        fans = sorted((s for s in sources if s.get('face')==0),
                      key=lambda fan:c*fan['x']+s*fan['y'])
        for i,s in enumerate(fans):
            yield (i+.5)/len(fans),s,0.,s['width']
    else:
        lot = b['lot']
        width = house_plan(b['kind'],lot['seed'])[0]
        n = max(1,round(width/5))
        fan = next((s for s in sources if s['key'].endswith('/front-wall')),None)
        if fan:
            for i in range(n):
                fraction=(i+.5)/n
                yield fraction,fan,(fraction-.5)*width,width/n


def apply(d, surface):
    scene = bpy.context.scene
    if d['disaster']!='earthquake' or not any(b.get('collapse') for b in d['buildings']):
        return
    if 'collapse_fragments' in scene:
        return
    by_site = defaultdict(list)
    for s in d['sources']:
        if s.get('building'):
            by_site[s['building']].append(s)
    world = contact.World(bpy.context.evaluated_depsgraph_get())
    specs = []
    for b in sorted(d['buildings'],key=lambda b:b['id']):
        if not b.get('collapse'):
            continue
        uid = b['id']
        for fraction,src,offset,span in _slots(b,by_site[uid]):
            rng = stream(d['seed'],uid,('apron plate',fraction,b.get('collapse_seed')))
            # Some bays disintegrate into smaller fragments instead.
            if rng.random() < .34:
                continue
            timber = 'lot' in b
            u = rng.uniform
            width = min(.68*span,u(1.35,2.65))
            length = u(2.38,3.67)
            yaw = src['angle']+pi/2
            ox,oy = src['x'],src['y']
            high = u(.97,1.54)
            for i in range(5):
                side = offset+u(-.24,.24)*span
                reach = src['reach']+u(.35,1.13)
                x = ox+cos(yaw)*side+sin(yaw)*reach
                y = oy+sin(yaw)*side-cos(yaw)*reach
                if abs(x)+2.6>d['width']/2 or abs(y)+2.6>d['depth']/2:
                    continue
                if any(hypot(x-m.translation.x,y-m.translation.y)<.5*(w+width)+.83
                       for _,_,_,m,_,w,_,_,_ in specs):
                    continue
                z = surface(x,y) if surface else b['origin'][2]
                xf = _grade(world,Vector((x,y,z)),yaw+u(-.56,.56),length,width,high)
                if xf is not None:
                    chips = _scree(world,xf,length,width,stream(d['seed'],uid,('scree',fraction)))
                    specs.append((uid,fraction,timber,xf,length,width,high,rng,chips))
                    break
    del world
    if specs:
        group = bpy.data.collections.new('Fractured floor and roof sections')
        scene.collection.children.link(group)
        palette = _palette('lot' in next(b for b in d['buildings'] if b.get('collapse')))
        for uid,fraction,timber,xf,length,width,high,rng,chips in specs:
            mesh = fragments.make(rng,timber,length,width,-.034,high,palette)
            _buttress(mesh,rng,length,width,high,palette,timber,chips)
            ob = bpy.data.objects.new('Detached roof' if timber else 'Detached floor',mesh)
            ob.matrix_world = xf
            ob['rubble_site'] = uid
            ob['rubble_id'] = f'{uid}/apron/{fraction:.6f}'
            ob['frontage'] = fraction
            ob['span_m'] = width
            group.objects.link(ob)
        bpy.context.view_layer.update()
    scene['collapse_fragments'] = len(specs)
    print('COLLAPSE',len(specs),'inclined fragments at measured runout edges',flush=True)

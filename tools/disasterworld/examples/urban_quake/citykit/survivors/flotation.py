"""Static, partially submerged single air beds for observed flood survivors."""
from math import cos, isfinite, pi, sin, tau
from random import Random

import bpy


# Linear RGB. The flocked deck is lighter and rougher than the vinyl casing.
_PALETTE = ((.044,.100,.167), (.056,.125,.149), (.093,.122,.065),
            (.061,.082,.125), (.118,.133,.108))
DECK, WATER, BOTTOM = -.003, -.115, -.175


def _finish(index, label, tone, roughness, flock=False):
    name = f'Air bed {index} {label}'
    mat = bpy.data.materials.get(name)
    if mat is not None:
        return mat
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*[v*tone for v in _PALETTE[index]], 1.)
    mat.roughness = roughness
    mat.use_nodes = True
    tree = mat.node_tree
    shader = tree.nodes.get('Principled BSDF')
    shader.inputs['Base Color'].default_value = mat.diffuse_color
    shader.inputs['Roughness'].default_value = roughness
    if flock:
        shader.inputs['Sheen Weight'].default_value = .19
        # UV.x runs from weld to weld in radians. Keep the pressure ridges
        # in shading so every support point stays on the certified plane.
        coord = tree.nodes.new('ShaderNodeTexCoord')
        axes = tree.nodes.new('ShaderNodeSeparateXYZ')
        tree.links.new(coord.outputs['UV'], axes.inputs[0])
        wave = tree.nodes.new('ShaderNodeMath')
        wave.operation = 'COSINE'
        tree.links.new(axes.outputs['X'], wave.inputs[0])
        pressure = tree.nodes.new('ShaderNodeBump')
        pressure.inputs['Distance'].default_value = .0038
        pressure.invert = True
        tree.links.new(wave.outputs[0], pressure.inputs['Height'])
        fibre = tree.nodes.new('ShaderNodeTexNoise')
        fibre.inputs['Scale'].default_value = 470.
        fibre.inputs['Detail'].default_value = 2.
        tree.links.new(coord.outputs['Object'], fibre.inputs['Vector'])
        nap = tree.nodes.new('ShaderNodeBump')
        nap.inputs['Distance'].default_value = .00019
        tree.links.new(pressure.outputs['Normal'], nap.inputs['Normal'])
        tree.links.new(fibre.outputs['Fac'], nap.inputs['Height'])
        tree.links.new(nap.outputs['Normal'], shader.inputs['Normal'])
    return mat


def place(collection, row, matrix):
    """Use the pose's rigid frame. The supplied size encloses the entire mesh."""
    if row['zone'] != 'flood_float':
        return None
    width, depth, cx, cy = row['float_size']
    if min(width, depth) < .35 or not all(map(isfinite, row['float_size'])):
        raise ValueError('Invalid air bed dimensions')
    wide = width > depth
    w, h = sorted((width*.5, depth*.5))
    rng = Random(f"air bed/{row['pose_seed']}/{row['id']}")
    shade = rng.randrange(len(_PALETTE))
    # Constant centres for the corner arcs across all rings. Local u runs
    # across the short direction, v along the mattress.
    a, b = w-.09, h-.09
    lanes = max(4, round(2*a/rng.uniform(.125,.150)))
    pitch = 2*a/lanes
    weld = min(.006, pitch*.10)
    xs = [-a]
    for i in range(1,lanes):
        edge = -a+i*pitch
        xs.extend((edge-weld, edge, edge+weld))
    xs.append(a)
    # Each entry holds the tangent centre and direction of a rounded corner.
    arc = [(cos(k*pi/16),sin(k*pi/16)) for k in range(1,9)]
    edges = [(u,-b,0.,-1.) for u in xs]
    edges.extend((a,-b,s,-c) for c,s in arc)
    edges.extend(((a,-b+.035,1.,0.), (a,0.,1.,0.), (a,b-.035,1.,0.)))
    half = edges+[(a,b,1.,0.)]+[(a,b,c,s) for c,s in arc[:-1]]
    perimeter = half+[(-u,-v,-x,-y) for u,v,x,y in half]
    vertices, faces, slots, uv = [], [], [], []

    def vertex(u,v,z):
        x,y = (v,-u) if wide else (u,v)
        vertices.append((cx+x,cy+y,z))
        uv.append((tau*(u+a)/pitch, v))
        return len(vertices)-1

    def face(corners, slot):
        faces.append(corners)
        slots.append(slot)

    # A doubled heat-sealed lip, inflated shoulders and a wet lower band.
    # Each tuple is the radius, local height and finish of the incoming strip.
    profile = [(.058,DECK,0),(.067,-.005,0),(.075,-.010,2),(.076,-.014,1),
               (.070,-.017,2),(.081,-.026,2),(.088,-.045,2),(.090,-.071,2),
               (.088,-.091,2),(.085,-.104,2),(.085,WATER,3),(.084,-.136,4),
               (.077,-.154,4),(.064,-.168,4),(.041,BOTTOM,4)]
    rings = []
    for radius,z,slot in profile:
        ring = [vertex(u+radius*x,v+radius*y,z) for u,v,x,y in perimeter]
        if rings:
            last = rings[-1]
            for i in range(len(ring)):
                face((last[i-1],ring[i-1],ring[i],last[i]),slot)
        rings.append(ring)

    # Fill the planar deck with longitudinal welds, stopping at rounded ends.
    top = rings[0]
    n, m = len(xs), len(half)
    front = top[:n]
    back = top[m:m+n][::-1]
    bands = [front, [vertex(u,-b,DECK) for u in xs], [vertex(u,b,DECK) for u in xs], back]
    for j,(lower,upper) in enumerate(zip(bands,bands[1:])):
        for i in range(n-1):
            seam = j == 1 and i%3 in (1,2)
            face((lower[i],lower[i+1],upper[i+1],upper[i]),int(seam))
    for start,lo,hi in ((0,bands[1][-1],bands[2][-1]), (m,bands[2][0],bands[1][0])):
        side = (top+top)[start+n-1:start+m+1]
        middle = len(side)//2
        for i,(p,q) in enumerate(zip(side,side[1:])):
            face((lo if i<middle else hi,p,q),0)
        face((lo,side[middle],hi),0)
    base = vertex(0.,0.,BOTTOM)
    for i,q in enumerate(rings[-1]):
        face((base,q,rings[-1][i-1]),4)

    mesh = bpy.data.meshes.new('Flocked air bed')
    mesh.from_pydata(vertices, [], faces)
    for finish in (('flock',1.,.78,True),('weld',.62,.48),('vinyl',.66,.41),
                   ('wet edge',.46,.27),('submerged',.52,.33)):
        mesh.materials.append(_finish(shade,*finish))
    mesh.polygons.foreach_set('material_index',slots)
    mesh.shade_smooth()
    mesh.update()
    layer = mesh.uv_layers.new(name='Ribs')
    layer.data.foreach_set('uv', [v for loop in mesh.loops for v in uv[loop.vertex_index]])
    ob = bpy.data.objects.new(row['id']+' Air bed', mesh)
    ob['survivor_float'] = row['id']
    collection.objects.link(ob)
    ob.matrix_world = matrix
    return ob

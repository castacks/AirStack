"""Seeded concrete dust and ground dirt on frozen MakeHuman earthquake poses.

Coordinates are shared by all pieces of the body, in metres above the pose's
support plane. Only material slots on placed objects change. The frozen meshes,
their UVs, silhouette and original material assignments remain reusable.
"""
from hashlib import sha256
from random import Random


LOAD = {
    'rubble_surface': 1., 'rubble_void': .96, 'rubble_embedded': 1.,
    'collapse_void': .94, 'collapse_edge': .83, 'breach_rubble': .73,
    'debris_edge': .58, 'breach': .45,
}
GROUP = 'DW Quake | Settled dust 1'
NODE = 'DW Quake dust'
# Scene-linear dry mineral and darker soil reflectance.
POWDER = (.355, .306, .249, 1.)
SOIL = (.115, .082, .057, 1.)


def _field():
    """One node group for the whole cast. Granularity stays fixed in metres."""
    import bpy
    if GROUP in bpy.data.node_groups:
        return bpy.data.node_groups[GROUP]
    tree = bpy.data.node_groups.new(GROUP, 'ShaderNodeTree')
    for name, kind in [('Albedo', 'Color'), ('Shift', 'Vector'), ('Load', 'Float')]:
        tree.interface.new_socket(name=name, in_out='INPUT', socket_type='NodeSocket'+kind)
    tree.interface.new_socket(name='Color', in_out='OUTPUT', socket_type='NodeSocketColor')

    def node(kind, x, y):
        n = tree.nodes.new(kind)
        n.location = x, y
        return n

    def plug(value, dest):
        if hasattr(value, 'is_output'):
            tree.links.new(value, dest)
        else:
            dest.default_value = value

    def calc(op, a, b, x, y):
        n = node('ShaderNodeMath', x, y)
        n.operation = op
        plug(a, n.inputs[0])
        plug(b, n.inputs[1])
        return n.outputs[0]

    def remap(signal, low, high, left, right, x, y):
        n = node('ShaderNodeMapRange', x, y)
        n.clamp = True
        n.interpolation_type = 'SMOOTHSTEP'
        for socket, v in zip(n.inputs, (signal, low, high, left, right)):
            plug(v, socket)
        return n.outputs[0]

    def mix(f, a, b, x, y):
        n = node('ShaderNodeMixRGB', x, y)
        for socket, v in zip(n.inputs, (f, a, b)):
            plug(v, socket)
        return n.outputs[0]

    args = node('NodeGroupInput', -1600, 850).outputs
    coords = node('ShaderNodeTexCoord', -1600, 500).outputs['Object']
    offset = node('ShaderNodeVectorMath', -1390, 600)
    offset.operation = 'ADD'
    plug(coords, offset.inputs[0])
    plug(args['Shift'], offset.inputs[1])

    def grain(scale, detail, y):
        n = node('ShaderNodeTexNoise', -1170, y)
        plug(offset.outputs[0], n.inputs['Vector'])
        n.inputs['Scale'].default_value = scale
        n.inputs['Detail'].default_value = detail
        n.inputs['Roughness'].default_value = .66
        return n.outputs['Fac']

    # Patchy hand-width smears, broken edges and fine aggregates.
    patches = remap(grain(6., 5., 820), .40, .62, .05, .95, -940, 820)
    flecks = remap(grain(105., 2., 450), .49, .69, .0, .44, -940, 450)
    deposited = calc('ADD', patches, flecks, -710, 670)
    normal = node('ShaderNodeNewGeometry', -1600, -150)
    z = node('ShaderNodeSeparateXYZ', -1370, -150)
    plug(normal.outputs['Normal'], z.inputs[0])
    upward = remap(z.outputs['Z'], -.1, .95, .35, .84, -930, -110)
    height = node('ShaderNodeSeparateXYZ', -1370, 90)
    plug(coords, height.inputs[0])
    contact = remap(height.outputs['Z'], .015, .14, 1., 0., -930, 130)
    smear = calc('MULTIPLY', contact, .52, -690, 120)
    amount = calc('ADD', upward, smear, -490, 10)
    amount = calc('MULTIPLY', deposited, amount, -300, 530)
    amount = calc('MULTIPLY', amount, args['Load'], -110, 530)
    amount = calc('MINIMUM', amount, .79, 85, 530)
    dirt = calc('ADD', smear, flecks, -240, 150)
    residue = mix(dirt, POWDER, SOIL, 35, 170)
    out = node('NodeGroupOutput', 550, 550)
    plug(mix(amount, args['Albedo'], residue, 320, 550), out.inputs['Color'])
    return tree


def _retention(name):
    part = name.lower()
    if any(tag in part for tag in ('eyebrow', 'eyelash', 'high-poly', 'teeth')):
        return 0.
    if '.body' in part:
        return .41
    if 'shoes' in part:
        return 1.14
    if 'suit' in part or 'plain' in part:
        return 1.
    return .62  # Hair


def apply(objects, row):
    """Assign per-instance dust to the mesh children of a placed bank survivor."""
    load = LOAD.get(row['zone'], 0.)
    if not load:
        return 0
    key = (row['site'], row.get('location', row['position']), row['pose_seed'], row['character'])
    rng = Random(sha256(repr(key).encode()).digest())
    shift = tuple(rng.uniform(-23., 23.) for _ in range(3))
    load *= rng.uniform(.82, 1.08)
    count = 0
    for ob in objects:
        if ob.type != 'MESH':
            continue
        for slot in ob.material_slots:
            src = slot.material
            if not src or not src.use_nodes or 'dw_dust' in src:
                continue
            strength = load * _retention(src.name)
            shader = next((n for n in src.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'), None)
            if not strength or shader is None:
                continue
            mat = src.copy()
            mat['dw_dust'] = strength
            tree = mat.node_tree
            bs = tree.nodes[shader.name]
            color = bs.inputs['Base Color']
            layer = tree.nodes.new('ShaderNodeGroup')
            layer.node_tree = _field()
            layer.name = NODE
            layer.location = bs.location.x - 220, bs.location.y + 210
            layer.inputs['Load'].default_value = strength
            layer.inputs['Shift'].default_value = shift
            if color.links:
                tree.links.new(color.links[0].from_socket, layer.inputs['Albedo'])
            else:
                layer.inputs['Albedo'].default_value = color.default_value
            tree.links.new(layer.outputs[0], color)
            rough = bs.inputs['Roughness']
            rough.default_value += (.93 - rough.default_value) * min(.86, strength * .73)
            slot.link = 'OBJECT'
            slot.material = mat
            count += 1
    return count


def preview_links(material):
    """Reduce Cycles dust to a mean albedo offset plus original UV detail for USD."""
    from .export_pose import preview_links as original
    if not material.get('dw_dust'):
        return original(material)
    tree = material.node_tree
    layer = tree.nodes.get(NODE)
    if layer is None:
        return
    bs = next(n for n in tree.nodes if n.type == 'BSDF_PRINCIPLED')
    base = bs.inputs['Base Color']
    source = layer.inputs['Albedo']
    if source.links:
        tree.links.new(source.links[0].from_socket, base)
    else:
        base.default_value = source.default_value
    tree.nodes.remove(layer)
    original(material)
    factor = min(.46, .32 * material['dw_dust'])
    bias = [factor*(a*.68 + b*.32) for a, b in zip(POWDER[:3], SOIL[:3])]
    if base.links:
        material['dw_tint'] = [v*(1.-factor) for v in material.get('dw_tint', (1., 1., 1.))]
        material['dw_dust_bias'] = bias
    else:
        base.default_value = (*[v*(1.-factor)+b for v,b in zip(base.default_value, bias)], 1.)

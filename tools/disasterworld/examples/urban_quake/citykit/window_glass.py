"""Clear architectural glazing shared by kit generation and static USD export."""
import re


def is_pane(mat):
    # Appending several building packs produces glass.001, glass.002, etc.
    # Keep sooted replacements, vehicle lenses and fractured glass separate.
    return bool(mat and mat.get('glazed') and re.fullmatch(r'glass(?:\.\d{3,})*', mat.name))


def clear(mat):
    """Transmit the incident light unchanged while keeping the physical pane."""
    tree = mat.node_tree
    output = tree.get_output_node('ALL')
    if not output:
        output = tree.nodes.new('ShaderNodeOutputMaterial')
    pane = next((n for n in tree.nodes if n.type == 'BSDF_TRANSPARENT'), None)
    if not pane:
        pane = tree.nodes.new('ShaderNodeBsdfTransparent')
    pane.inputs['Color'].default_value = (1., 1., 1., 1.)
    surface = output.inputs['Surface']
    if not surface.is_linked or surface.links[0].from_node != pane:
        tree.links.new(pane.outputs[0], surface)
    mat.diffuse_color = (1., 1., 1., 0.)


def separate_shards():
    """Keep broken corners visible in both new and previously built packs."""
    import bpy
    shard = bpy.data.materials.get('Retained window shard')
    for mesh in bpy.data.meshes:
        if mesh.library or not mesh.users:
            continue
        slots = {i for i, m in enumerate(mesh.materials) if is_pane(m)}
        if not slots:
            continue
        for face in mesh.polygons:
            if face.material_index not in slots or face.loop_total != 3:
                continue
            # suburb_homes.window batches the surviving corner triangles
            # with the glass quads. Match their 21 cm base and offset tip
            # so triangular fanlights stay clear.
            a,b,c = (mesh.vertices[i].co for i in face.vertices)
            edge = b-a
            if abs(edge.z) > .001 or abs(edge.length-.21) > .001:
                continue
            if abs((c-a).dot(edge.normalized())-.053) > .001:
                continue
            if shard is None:
                shard = bpy.data.materials.new('Retained window shard')
                shard.use_nodes = True
                shader = shard.node_tree.nodes.get('Principled BSDF')
                shard.diffuse_color = (.72, .78, .79, .28)
                shader.inputs['Base Color'].default_value = shard.diffuse_color
                shader.inputs['Roughness'].default_value = .16
                shader.inputs['Alpha'].default_value = .28
            if mesh.materials.find(shard.name) < 0:
                mesh.materials.append(shard)
            face.material_index = mesh.materials.find(shard.name)

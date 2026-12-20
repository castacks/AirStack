"""Freeze one or all characters in the supplied .blend as static USDZ, without the studio."""
import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import bpy
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdUtils


def preview_links(material):
    """Expose the CC0 characters' albedo maps directly to Blender's USD exporter."""
    if not material.use_nodes:
        return
    nt = material.node_tree
    bs = next((n for n in nt.nodes if n.type=='BSDF_PRINCIPLED'),None)
    if not bs:
        return
    socket = bs.inputs['Base Color']
    if not socket.links:
        return
    src = socket.links[0].from_node
    if src.type=='VALTORGB':
        # The plain outfits store an approximate preview swatch on this socket.
        nt.links.remove(socket.links[0])
        return
    if src.type!='MIX_RGB':
        return
    if src.blend_type=='MULTIPLY' and not src.inputs[2].links:
        amount = src.inputs[0].default_value
        material['dw_tint'] = [1.+(v-1.)*amount for v in src.inputs[2].default_value[:3]]
    maps = [n for n in nt.nodes if n.type=='TEX_IMAGE' and n.image
            and n.image.colorspace_settings.name=='sRGB']
    if len(maps)>1:
        maps = [n for n in maps if n.name == 'diffuseTexture' or 'diff' in n.image.name.lower()]
    if len(maps)!=1:
        raise ValueError('Ambiguous base color in '+material.name)
    nt.links.new(maps[0].outputs['Color'],socket)


def snapshot(path, rigs):
    bpy.ops.object.select_all(action='DESELECT')
    deps = bpy.context.evaluated_depsgraph_get()
    copies = []
    for rig in rigs:
        for child in rig.children_recursive:
            if child.type!='MESH' or child.hide_render:
                continue
            evaluated = child.evaluated_get(deps)
            mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=deps)
            obj = bpy.data.objects.new(rig.name+' '+child.name, mesh)
            obj.matrix_world = evaluated.matrix_world.copy()
            obj['source_rig'] = rig.name
            obj['static_survivor'] = True
            copies.append(obj)
    if not copies:
        raise ValueError('No clothed human mesh found')
    for obj in copies:
        bpy.context.scene.collection.objects.link(obj)
        obj.select_set(True)
    for m in {m for ob in copies for m in ob.data.materials if m}:
        preview_links(m)
    bpy.context.view_layer.update()
    status = bpy.ops.wm.usd_export(filepath=str(path),selected_objects_only=True,
        root_prim_path='/Survivors',export_armatures=False,export_animation=False,
        export_materials=True,generate_preview_surface=True,export_textures=True,
        export_custom_properties=True,relative_paths=True,convert_world_material=False,
        convert_scene_units='METERS',convert_orientation=False)
    if 'FINISHED' not in status:
        raise RuntimeError('Static export failed')
    stage = Usd.Stage.Open(str(path))
    for p in stage.Traverse():
        if not p.IsA(UsdShade.Material):
            continue
        tint = p.GetAttribute('userProperties:dw_tint').Get()
        if tint is None:
            continue
        surface = UsdShade.Material(p).ComputeSurfaceSource()[0]
        tex = surface.GetInput('diffuseColor').GetConnectedSource()
        if not tex:
            raise ValueError('Missing color texture on '+str(p.GetPath()))
        tex[0].CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*tint,1.))
    stage.GetRootLayer().Save()
    return len(copies)


def verify(path, count):
    stage = Usd.Stage.Open(str(path))
    if (not stage or stage.GetCompositionErrors() or stage.GetRootLayer().ListAllTimeSamples()
            or UsdGeom.GetStageUpAxis(stage)!='Z' or UsdGeom.GetStageMetersPerUnit(stage)!=1):
        raise ValueError('Expected a static Z-up stage in metres')
    meshes = 0
    textures = set()
    for p in stage.Traverse():
        if p.IsA(UsdGeom.Mesh):
            meshes += 1
        if p.GetTypeName() in {'Skeleton','SkelAnimation','SkelRoot','DomeLight','Camera'}:
            raise ValueError('Unexpected content on '+str(p.GetPath()))
        if p.IsA(UsdShade.Shader) and UsdShade.Shader(p).GetIdAttr().Get()=='UsdUVTexture':
            file = p.GetAttribute('inputs:file').Get()
            if not file or not file.resolvedPath or '.usdz[' not in file.resolvedPath:
                raise ValueError('Missing local texture '+str(file))
            textures.add(file.resolvedPath)
    if meshes!=count:
        raise ValueError('Mismatched number of posed meshes')
    print(f'Checked {meshes} static meshes and {len(textures)} packed textures')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--collection',help='One exact character collection name. Defaults to all armatures.')
    args = parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    out = args.out.resolve()
    if out.exists() or out.suffix!='.usdz':
        parser.error('Choose a new .usdz path')
    out.parent.mkdir(parents=True,exist_ok=True)
    group = bpy.data.collections[args.collection].all_objects if args.collection else bpy.context.scene.objects
    rigs = [o for o in group if o.type=='ARMATURE']
    if not rigs:
        parser.error('No armatures in that collection')
    with TemporaryDirectory(dir=out.parent) as d:
        stage = Path(d)/'survivors.usdc'
        archive = Path(d)/out.name
        count = snapshot(stage,rigs)
        if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(stage)),str(archive)):
            raise ValueError('Unable to make USDZ')
        verify(archive,count)
        archive.replace(out)


if __name__=='__main__':
    main()

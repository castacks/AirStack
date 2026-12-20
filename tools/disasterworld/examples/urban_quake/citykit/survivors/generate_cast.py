"""Build independent batches of clothed, rigged adults with MPFB in Blender 4.5.

blender -b --factory-startup --python-exit-code 1 -P survivors/generate_cast.py -- \
  --out results/people/cast --seed 23 --count 128 --batch 32

Use a fresh directory and a background process. See README.md for source requirements.
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import addon_utils
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cast_spec import recipe, PLAIN, SCHEMA


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def finish(mat, rough, tint=None):
    tree = mat.node_tree
    shader = next(n for n in tree.nodes if n.type == 'BSDF_PRINCIPLED')
    shader.inputs['Roughness'].default_value = rough
    shader.inputs['Specular IOR Level'].default_value = .28
    color = shader.inputs['Base Color']
    if tint and color.links:
        before = color.links[0].from_socket
        mix = tree.nodes.new("ShaderNodeMixRGB")
        mix.blend_type = 'MULTIPLY'
        mix.inputs[0].default_value = 1.
        mix.inputs[2].default_value = (*tint,1.)
        tree.links.new(before, mix.inputs[1])
        tree.links.new(mix.outputs[0], color)


def shirt(obj, outfit, dye):
    """Assign all shirt faces an opaque fabric, preserving the original denim."""
    mesh = obj.data
    rgb = [((int(dye[i:i+2],16) / 255 + .055) / 1.055) ** 2.4 for i in (0,2,4)]
    mat = bpy.data.materials.new(obj.name+'.plain')
    mat.use_nodes = True
    tree = mat.node_tree
    p = tree.nodes.get('Principled BSDF')
    mat.diffuse_color = (*rgb,1.)
    p.inputs['Base Color'].default_value = mat.diffuse_color
    p.inputs['Roughness'].default_value = .76
    p.inputs['Sheen Weight'].default_value = .11
    noise = tree.nodes.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value = 370
    noise.inputs['Detail'].default_value = 2
    bump = tree.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = .15
    bump.inputs['Distance'].default_value = .00055
    tree.links.new(noise.outputs['Fac'], bump.inputs['Height'])
    tree.links.new(bump.outputs[0], p.inputs['Normal'])
    mesh.materials.append(mat)
    indices = PLAIN[outfit]
    for face in mesh.polygons:
        selection = {i in indices for i in face.vertices}
        if len(selection) != 1:
            raise ValueError(f"Unexpected {outfit} shirt topology")
        face.material_index = int(selection.pop())
    if sum(p.material_index == 0 for p in mesh.polygons) != 856:
        raise ValueError(f"Unexpected {outfit} jeans topology")


def coordinates(obj, graph):
    mesh = obj.evaluated_get(graph).data
    array = np.empty((len(mesh.vertices),3), dtype='<f4')
    mesh.vertices.foreach_get('co', array.ravel())
    if not len(array) or not np.isfinite(array).all():
        raise ValueError(f"Invalid mesh on {obj.name}")
    return array


def fingerprint(mesh):
    """Hash the fitted control cage, avoiding subdivision's threaded vertex ordering."""
    points = np.empty((len(mesh.vertices),3), dtype='<f4')
    mesh.vertices.foreach_get('co', points.ravel())
    return hashlib.sha256(points).hexdigest()


def actor(spec, data, index):
    from bl_ext.user_default.mpfb.services import HumanService, TargetService, ModifierService

    tag = spec['name']
    macro = TargetService.get_default_macro_info_dict()
    macro.update(spec['macro'])
    body = HumanService.create_human(scale=.1, macro_detail_dict=macro)
    body.name = tag
    for target,value in spec['face'].items():
        path = TargetService.target_full_path(target)
        if not path or Path(path).name != target+'.target.gz':
            raise ValueError('Missing face target '+target)
        TargetService.load_target(body,path,weight=value)
    # Keep the fitted body coordinates and skeleton. Rebuild from the stored
    # recipe to edit macro sliders instead of carrying dozens of keys per adult.
    TargetService.bake_targets(body)
    ModifierService.create_subsurf_modifier(body,"Subdivision",levels=0,render_levels=1)
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = body
    body.select_set(True)
    rig = HumanService.add_builtin_rig(body,"game_engine",import_weights=True)
    rig.name = tag+' rig'
    rig.data.display_type = 'STICK'
    skin = spec['skin']
    HumanService.set_character_skin(str(data/'skins'/skin/(skin+'.mhmat')),body,
                                    skin_type='MAKESKIN',material_instances=False)
    for section, name in components(spec):
        source = data/section/name/(name+'.mhclo')
        HumanService.add_mhclo_asset(str(source),body,asset_type=section,
                                     subdiv_levels=1, material_type='MAKESKIN')
    if len(rig.data.bones) != 53 or len(rig.children) != 7:
        raise ValueError('Missing body parts on '+tag)
    group = bpy.data.collections.new(tag)
    bpy.context.scene.collection.children.link(group)
    tints = {'body':spec['complexion'],spec['hair']:spec['hair_tint'],
             spec['outfit']:spec['fabric_tint'],spec['shoes']:spec['shoe_tint']}
    parts = {}
    for obj in [rig, *list(rig.children)]:
        for old in list(obj.users_collection):
            old.objects.unlink(obj)
        group.objects.link(obj)
        if obj == rig:
            continue
        for mod in obj.modifiers:
            if mod.type=='ARMATURE':
                mod.use_deform_preserve_volume = True
            if mod.type=='SUBSURF':
                mod.levels = 1
        kind = obj.get('MPFB_GEN_asset_source','body').split('/')[0]
        parts[kind] = obj
        if kind != 'body':
            obj.name = tag+'.'+kind
        for material in obj.data.materials:
            material.name = tag+'.'+kind
            finish(material, .64 if kind=='body' else .27 if kind=='high-poly' else .72,
                   tints.get(kind))
        if kind == spec['outfit'] and spec['shirt']:
            shirt(obj,kind,spec['shirt'])
    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    xyz = coordinates(body,graph)
    suit = coordinates(parts[spec['outfit']],graph)
    soles = coordinates(parts[spec['shoes']],graph)
    floor = min(float(soles[:,2].min()),float(xyz[:,2].min()))
    height = float(xyz[:,2].max()) - floor
    if not 1.35 < height < 2.25 or np.ptp(suit[:,2]) < height*.55:
        raise ValueError(f"Check stature and outfit on {tag} ({height:.3f} m)")
    spec.update(height_m=round(height,4), body_sha256=fingerprint(body.data),
                outfit_sha256=fingerprint(parts[spec['outfit']].data))
    rig.location = (1.85 * (index % 8), 1.8 * (index // 8), -floor)
    group.instance_offset = rig.location
    # Only the current body needs to be evaluated while the following rig is built.
    group.hide_viewport = True
    print(f"Built {tag}, {height:.2f} m, {spec['outfit']}", flush=True)


def components(spec):
    return [('eyes','high-poly'),('eyelashes','eyelashes01'),('eyebrows',spec['eyebrows']),
            ('hair',spec['hair']),('clothes',spec['outfit']),('clothes',spec['shoes'])]


def share_textures():
    """Deduplicate only identical source paths with matching interpretation."""
    by_source = {}
    for image in list(bpy.data.images):
        if image.source != 'FILE' or not image.users:
            continue
        key = (Path(bpy.path.abspath(image.filepath)).resolve(),
               image.colorspace_settings.name, image.alpha_mode)
        if key in by_source:
            image.user_remap(by_source[key])
            bpy.data.images.remove(image)
        else:
            by_source[key] = image
    return len(by_source)


def write(path, value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def batch(args, number):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if not addon_utils.check("bl_ext.user_default.mpfb")[1]:
        addon_utils.enable("bl_ext.user_default.mpfb",default_set=True,persistent=False)
    from bl_ext.user_default.mpfb.services import LocationService
    data = Path(LocationService.get_user_data())
    registry = json.loads((data/'packs'/'makehuman_system_assets.json').read_text())
    target = args.out/f"cast_{number:04d}.blend"
    if target.exists():
        raise FileExistsError(target)
    first = args.batch*number
    names = {'brown'}
    people = []
    for i in range(first, min(args.count,first+args.batch)):
        spec = recipe(args.seed, i+1)
        names.update(n for _,n in components(spec))
        names.add(spec['skin'])
        if any(registry[n]['license'] != 'CC0' for n in names):
            raise ValueError('Use the CC0 system pack')
        spec['library'] = target.name
        actor(spec, data, i-first)
        people.append(spec)
        share_textures()
    for collection in bpy.data.collections:
        collection.hide_viewport = False
    count = share_textures()
    bpy.ops.file.pack_all()
    if any(im.source=='FILE' and im.users and not im.packed_file for im in bpy.data.images):
        raise ValueError("Incomplete packed images")
    bpy.ops.wm.save_as_mainfile(filepath=str(target), compress=True)
    write(target.with_suffix('.json'), dict(seed=args.seed, people=people,
          packed_images=count, library_sha256=digest(target),
          assets={n:registry[n] for n in sorted(names)}))


def publish(args):
    index = dict(schema=SCHEMA, seed=args.seed, people=[], libraries={})
    assets = {}
    for number in range((args.count+args.batch-1)//args.batch):
        path = args.out/f"cast_{number:04d}.blend"
        values = json.loads(path.with_suffix('.json').read_text())
        if values['seed'] != args.seed or values['library_sha256'] != digest(path):
            raise ValueError("Inconsistent batch "+path.name)
        for person in values['people']:
            reference = recipe(args.seed, len(index['people'])+1)
            if person['library']!=path.name or any(person[k]!=v for k,v in reference.items()):
                raise ValueError('Recipe mismatch in '+path.name)
            index['people'].append(person)
        assets.update(values['assets'])
        index['libraries'][path.name] = dict(sha256=values['library_sha256'],
            packed_images=values['packed_images'], count=len(values['people']))
    for key in ('name','body_sha256','outfit_sha256'):
        if len({p[key] for p in index['people']}) != args.count:
            raise ValueError('Duplicate or missing '+key)
    write(args.out/'sources.json',assets)
    write(args.out/'index.json',index)
    print(f"Indexed {args.count} distinct bodies and fitted garments", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--count',type=int,default=128)
    parser.add_argument('--seed',type=int,default=23)
    parser.add_argument('--batch',type=int,default=32)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--only-batch',type=int,help="Build one zero-based batch")
    mode.add_argument('--collect',action='store_true',help="Validate and index existing batches")
    args = parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    if not bpy.app.background or args.count <= 0 or args.batch <= 0:
        parser.error('Use background Blender with a positive count and batch size')
    args.out = args.out.resolve()
    args.out.mkdir(parents=True,exist_ok=True)
    numbers = range((args.count + args.batch - 1)//args.batch)
    if args.only_batch is not None:
        if args.only_batch not in numbers:
            parser.error('Requested batch outside population')
        batch(args,args.only_batch)
        return
    if not args.collect:
        for n in numbers:
            batch(args,n)
    publish(args)


if __name__ == '__main__':
    main()

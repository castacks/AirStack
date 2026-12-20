"""Blend local NVIDIA textures into assembled DisasterWorld scenes in Blender 4.5.

blender -b scene.blend -P appearance/nvidia_trial.py -- --materials /path/to/Materials --out trial.blend
Texture maps remain external. No NVIDIA geometry is loaded. See README.md for usage and limitations.
"""
import argparse
import hashlib
import json
import re
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent

# Nominal tile widths in metres. Brick images show about 14 courses per tile.
TILES = {
    'Brick_Wall_Brown':1.04, 'bricks_grey':1.24,
    'Concrete_Block':1.20, 'Concrete_Formed':2.4, 'Stucco':1.8,
    'Aluminum_Anodized':1.1, 'Steel_Stainless':.91, 'Brass':.89,
    'Concrete_Smooth':2.3, 'spongy_concrete_weathered':2.7, 'Terrazzo':1.9, 'Plaster':1.8,
    'Grass_Cut':1.65, 'Asphalt':1.55, 'Shingles_01':1.39, 'Mulch_Brown':1.45,
    'Ash':1.28, 'Oak':1.44, 'Oak_Planks':2.21, 'Cherry':1.4, 'tweed':.35, 'Stone_Wall':2.25,
}
# The original surface remains visible through paint, traffic wear and planting variations.
OVERLAY = {'siding':.30, 'lawn':.57, 'asphalt':.58, 'paving':.62, 'fabric':.42}


def select(mat):
    """Conservative whitelist. Excludes lights, glass, fire residues, debris and vehicle paints."""
    if mat.library or not mat.use_nodes or mat.get('trial_tile') or not mat.users:
        return None
    name = re.sub(r'(?:\.\d{3,})+$','',mat.name.lower())
    ground = mat.get('dw_ground')
    kind = mat.get('dw_finish')
    # Soot, char, burned turf and road deposits are copies of the affected
    # finish. Their inherited tags must not wash out the thermal footprint.
    if (mat.get('dw_furniture') or mat.get('trial_furniture') or mat.get('dw_human') or mat.get('dw_survivor')
            or name.startswith(('soot ', 'char ', 'burned ', 'ash deposits ', 'fire exposed '))
            or kind in ('optical','vehicle','rubble','water','emissive')
            or not any(n.type=='BSDF_PRINCIPLED' for n in mat.node_tree.nodes)
            or any(n.type=='TEX_IMAGE' for n in mat.node_tree.nodes)):
        return None
    if ground in ('asphalt','lawn','paving'):
        return {'asphalt':'Asphalt','lawn':'Grass_Cut','paving':'spongy_concrete_weathered'}[ground]
    if re.fullmatch('brick[0-5]',name):
        # fronts.BRICK[0:4] is the original red through terracotta range.
        # These keep the kit's courses, mortar, variation and weathering.
        return {'brick4':'bricks_grey','brick5':'Brick_Wall_Brown'}.get(name)
    if re.fullmatch('panel[0-5]',name):
        return 'Aluminum_Anodized'
    if name.startswith(('composition shingle','warm shingles','slate shingles')):
        return 'Shingles_01'
    if name.startswith('cedar fence') or name in ('treated timber','slats','cedar'):
        return 'Ash'
    if kind == 'siding' and name.startswith(('lap boards ', 'porch siding ')):
        return 'Ash'
    if kind == 'fabric' and (name.startswith('#') or name == 'upholstery'):
        return 'tweed'
    if re.fullmatch('cast[0-5]',name):
        return ('spongy_concrete_weathered','Stucco','Concrete_Block',
                'Concrete_Formed','Stucco','spongy_concrete_weathered')[int(name[-1])]
    # #a65b44 also labels fallen masonry in urban_impacts.
    if kind == 'timber' and name.startswith('#') and name != '#a65b44':
        return 'Oak'
    return {'steel':'Steel_Stainless', 'brass':'Brass', 'stucco':'Stucco',
            'roof • galvanized sheet':'Steel_Stainless', 'zinc':'Steel_Stainless',
            'concrete':'Concrete_Smooth','foundation stone':'Stone_Wall','bark mulch':'Mulch_Brown',
            'oak':'Oak','walnut':'Cherry','plank floor':'Oak_Planks','deck':'Oak_Planks',
            'terrazzo':'Terrazzo','stone floor':'Terrazzo','white':'Plaster','plaster':'Plaster'}.get(name)


def resolve(folder, keys, *, optional=False):
    """Use the official unpacked paths, or the older layout, only with the same file hashes."""
    catalog = json.loads((HERE/'maps.json').read_text())['surfaces']
    def locate(entry):
        for name in entry['paths']:
            p = folder / name
            if not p.is_file():
                continue
            with p.open('rb') as f:
                if hashlib.file_digest(f,'sha256').hexdigest() == entry['sha256']:
                    return p
        raise FileNotFoundError('Missing or different texture in pack: '+entry['paths'][0])
    paths = {}
    for key in sorted(keys):
        try:
            paths[key] = {role:locate(entry) for role,entry in catalog[key].items()}
        except OSError:
            if not optional:
                raise
            # Never use an incomplete PBR set or a mismatched file.
    return paths


def map_mesh(mesh, selected, ceiling):
    """Project shared mesh corners in local metres. Preserve horizontal brick courses on walls."""
    import numpy as np
    sizes = np.array([TILES.get(selected.get(m),0.) for m in mesh.materials],np.float32)
    if not sizes.any() or not mesh.polygons:
        return False
    if mesh.uv_layers.get('st'):
        raise ValueError('Existing st coordinates on '+mesh.name+' would be overwritten')
    def read(seq, field, dims=1, dtype=np.float32):
        data = np.empty((len(seq),dims),dtype=dtype)
        seq.foreach_get(field,data.ravel())
        return data if dims>1 else data[:,0]
    faces = mesh.polygons
    slots = read(faces,'material_index',1,np.int32)
    used = sizes[slots]>0
    if not used.any():
        return False
    # Choose a horizontal tangent on each wall. Roof courses follow the eave.
    n = read(faces,'normal',3)
    # The underside of a floor slab doubles as the ceiling below in this kit.
    # Do not put the polished floor's reflectance on a downward-facing ceiling.
    floor_slots = np.array([selected.get(m) in ('Oak_Planks','Terrazzo') for m in mesh.materials])
    below = floor_slots[slots] & (n[:,2] < -.98)
    if below.any():
        mesh.materials.append(ceiling)
        slots[below] = len(mesh.materials)-1
        mesh.polygons.foreach_set('material_index',slots)
        sizes = np.append(sizes,np.float32(TILES['Plaster']))
    horiz = np.hypot(n[:,0],n[:,1])
    axis = np.zeros_like(n)
    axis[:,0],axis[:,1] = -n[:,1], n[:,0]
    axis /= np.maximum(horiz[:,None],1.e-8)
    axis[horiz<.18] = (1,0,0)
    up = np.cross(n,axis)
    up[horiz<.18] = (0,1,0)
    # Low gradients must not rotate pavement UVs from triangle to triangle.
    scale = np.maximum(sizes[slots],.01)
    corners = np.repeat(np.arange(len(n)),read(faces,'loop_total',1,np.int32))
    co = read(mesh.vertices,'co',3)[read(mesh.loops,'vertex_index',1,np.int32)]
    uv = np.empty((len(co),2),np.float32)
    for k,basis in enumerate((axis,up)):
        uv[:,k] = np.einsum('ij,ij->i',co,(basis/scale[:,None])[corners])
    uv[~used[corners]] = 0
    if not np.isfinite(uv).all():
        raise ValueError('Invalid UVs on '+mesh.name)
    layer = mesh.uv_layers.new(name='st',do_init=False)
    layer.data.foreach_set('uv',uv.ravel())
    layer.active_render = True
    mesh.update()
    return True


def connect(mat, tile, paths):
    import bpy
    tree = mat.node_tree
    link = tree.links.new
    bs = next(n for n in tree.nodes if n.type=='BSDF_PRINCIPLED')
    kind = mat.get('dw_ground') or mat.get('dw_finish')
    mix = OVERLAY.get(kind,1.)
    # Preserve painted boards, dyed textiles and individual facade colours
    # when unrelated buildings use the same underlying grain or metal.
    tint = (kind in ('siding','fabric') or mat.name.lower().startswith('cedar fence')
            or tile in ('Aluminum_Anodized', 'Steel_Stainless', 'Stucco'))
    if tint:
        mix = .62
    elif tile == 'Shingles_01':
        mix = .78
    def node(name,x,y):
        n = tree.nodes.new('ShaderNode'+name)
        n.location = bs.location.x+x,bs.location.y+y
        n.label = 'NVIDIA / '+tile
        return n
    texcoord = node('UVMap',-1450,-1400)
    texcoord.uv_map = 'st'
    def sampler(role, y):
        n = node('TexImage',-1200,y)
        n['dw_role'] = role
        im = bpy.data.images.load(str(paths[role]),check_existing=True)
        im.colorspace_settings.name = 'sRGB' if role=='color' else 'Non-Color'
        n.image = im
        n.extension = 'REPEAT'
        link(texcoord.outputs[0], n.inputs['Vector'])
        return n.outputs[0]
    color = sampler('color',-1110)
    base = bs.inputs['Base Color']
    wet = mat.get('dw_rain')
    gain = {'Asphalt':.64,'Grass_Cut':1.1,'spongy_concrete_weathered':.73,
            'Concrete_Block':1.23,'Concrete_Formed':1.46,
            'Plaster':1.18,'Ash':1.36}.get(tile,1.)
    if tint:
        gain = {'tweed':1.55,'Aluminum_Anodized':1.04,'Steel_Stainless':3.3,
                'Stucco':1.33}.get(tile,2.)
    elif wet:
        gain *= .69
    if gain!=1.:
        factor = node('VectorMath',-850,-1110)
        factor.operation = 'SCALE'
        factor.inputs['Scale'].default_value = gain
        link(color,factor.inputs[0])
        color = factor.outputs[0]
    if kind=='lawn':
        # A single Grass_Cut swatch repeats densely. Use larger patches of varied
        # vigour that remain continuous between the sod and surrounding terrain.
        pos = node('NewGeometry',-1570,-2320)
        noise = node('TexNoise',-1330,-2320)
        noise.inputs['Scale'].default_value = .79
        noise.inputs['Detail'].default_value = 4.5
        link(pos.outputs['Position'],noise.inputs['Vector'])
        patch = node('ValToRGB',-1040,-2320)
        lo,hi = patch.color_ramp.elements
        lo.position,hi.position = .31,.69
        lo.color = (.62,.72,.65,1)
        hi.color = (1.87,1.36,1.,1)
        link(noise.outputs['Fac'],patch.inputs['Fac'])
        vigor = node('VectorMath',-565,-1230)
        vigor.operation = 'MULTIPLY'
        link(color,vigor.inputs[0])
        link(patch.outputs[0],vigor.inputs[1])
        color = vigor.outputs[0]
    if mix<1.:
        blend = node('MixRGB',-390,-1050)
        blend.blend_type = 'MULTIPLY' if tint else 'MIX'
        blend.inputs[0].default_value = mix
        if base.links:
            link(base.links[0].from_socket,blend.inputs[1])
        else:
            blend.inputs[1].default_value = base.default_value
        link(color,blend.inputs[2])
        color = blend.outputs[0]
    link(color,base)
    bump = node('NormalMap',-710,-1480)
    bump.uv_map = 'st'
    strength = .32 if tint else .66
    bump.inputs['Strength'].default_value = strength
    link(sampler('normal',-1480),bump.inputs['Color'])
    if kind in ('paving','siding','asphalt','lawn','metal'):
        # Keep the existing slab joints, clapboard edges and worn tyre tracks.
        end = bs.inputs['Normal']
        while end.links and end.links[0].from_node.type in ('BEVEL','BUMP'):
            end = end.links[0].from_node.inputs['Normal']
        link(bump.outputs[0],end)
    else:
        link(bump.outputs[0],bs.inputs['Normal'])
    if 'orm' in paths or 'multi' in paths:
        packed = 'orm' if 'orm' in paths else 'multi'
        split = node('SeparateColor',-840,-1850)
        link(sampler(packed,-1850),split.inputs[0])
        rough = split.outputs['Green' if packed=='orm' else 'Red']
        if wet or kind=='asphalt':
            # Dry asphalt in this pack is glossy. Retain part of the original dry-road roughness.
            calc = node('Math',-530,-1850)
            calc.operation = 'MULTIPLY_ADD'
            scale = .48 if wet else 1.
            calc.inputs[1].default_value = scale*(.5 if kind=='asphalt' else 1.)
            calc.inputs[2].default_value = scale*(.40 if kind=='asphalt' else 0.)
            link(rough,calc.inputs[0])
            rough = calc.outputs[0]
        link(rough,bs.inputs['Roughness'])
    mat['trial_tile'] = tile
    mat['trial_scale_m'] = TILES[tile]
    mat['trial_gain'] = gain
    mat['trial_tint'] = tint
    mat['trial_strength'] = strength


def apply(folder):
    """Assign complete verified texture sets. Missing maps keep kit finishes."""
    import bpy
    scene = bpy.context.scene
    if not folder or not Path(folder).is_dir():
        return {}
    if scene.get('nvidia_trial'):
        raise ValueError('Start with the original scene to compare finishes')
    # Skip imported characters and furniture. Exclude their shared materials
    # too, so a shader cannot silently change on an unprojected instance.
    meshes, eligible, protected = [], set(), set()
    for mesh in bpy.data.meshes:
        if not mesh.users or not mesh.polygons:
            continue
        if mesh.library or mesh.uv_layers or mesh.get('dw_furniture') or mesh.get('dw_human') or mesh.get('dw_survivor'):
            protected.update(mesh.materials)
            continue
        meshes.append(mesh)
        eligible.update(mesh.materials)
    selected = {m:t for m in bpy.data.materials
                if m in eligible and m not in protected and (t:=select(m))}
    wanted = set(selected.values())
    floors = {'Oak_Planks','Terrazzo'}
    if wanted & floors:
        wanted.add('Plaster')
    paths = resolve(Path(folder).resolve(),wanted,optional=True)
    missing = wanted - paths.keys()
    if missing:
        print('Retaining original finishes for incomplete or different NVIDIA maps:',
              ', '.join(sorted(missing)),flush=True)
    selected = {m:t for m,t in selected.items() if t in paths}
    if not selected:
        return {}
    ceiling = None
    if floors.intersection(selected.values()):
        if 'Plaster' in paths:
            ceiling = bpy.data.materials.new("Interior ceiling")
            ceiling.use_nodes = True
            ceiling['dw_finish'] = 'render'
            selected[ceiling] = 'Plaster'
        else:
            # A partial cache may contain flooring without any ceiling map.
            # Reuse the floor's original downward-facing shader in this case.
            ceiling = next(m.copy() for m,t in selected.items() if t in floors)
            ceiling.name = 'Original ceiling'
    count = sum(map_mesh(mesh,selected,ceiling) for mesh in meshes)
    if ceiling and not ceiling.users:
        selected.pop(ceiling,None)
        bpy.data.materials.remove(ceiling)
    for mat,tile in selected.items():
        connect(mat,tile,paths[tile])
    scene['nvidia_trial'] = 1
    print('NVIDIA maps applied to',count,'meshes and',len(selected),'materials',dict(Counter(selected.values())),flush=True)
    return {key:paths[key] for key in sorted(set(selected.values()))}


if __name__=='__main__':
    import bpy
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--materials',required=True,type=Path)
    cli.add_argument('--out',required=True,type=Path)
    args = cli.parse_args(sys.argv[sys.argv.index('--')+1:])
    out = args.out.resolve()
    if out == Path(bpy.data.filepath).resolve() or out.exists() or out.suffix!='.blend':
        cli.error('Provide a new .blend path to preserve the baseline')
    paths = apply(args.materials)
    if not paths:
        cli.error('No eligible materials with complete verified maps')
    out.parent.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(out),compress=True)

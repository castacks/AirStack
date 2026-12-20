"""Export a generated CityKit Blender scene as a static USD stage.

    python3 usd_export.py scene.blend --out scene.usdc --blender blender

Run separately from generation. Requires Blender 4.5 LTS with built-in OpenUSD.
Exports native instances, cameras, lights and USD Preview Surface materials.
Keep survivor_textures/ beside the stage when moving it. Optional NVIDIA
textures are referenced in their original external pack directories.
Procedural relief, scatter, weathering, smoke and sky are approximations. This
does not cook physics, collision meshes or simulation-specific robot sensors.
"""
import argparse
import filecmp
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from contextlib import contextmanager


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path, help="An assembled .blend scene")
    parser.add_argument("--out", type=Path, required=True, help="Binary .usdc destination")
    parser.add_argument("--blender", default=os.environ.get("BLENDER", "blender"))
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()
    export_scene(args.scene, args.out, args.blender, args.threads)


def export_scene(scene, out, blender, threads):
    """Run the separate Blender export process and publish only a verified stage."""
    if scene.suffix.lower() != ".blend" or not scene.is_file():
        raise ValueError("Provide an existing .blend scene")
    if out.suffix.lower() != ".usdc" or threads < 1:
        raise ValueError("Expected .usdc output and a positive thread count")
    out.parent.mkdir(parents=True, exist_ok=True)
    threads = str(threads)
    # Commit only a stage that reopened successfully. Blender never saves the input.
    with tempfile.TemporaryDirectory(dir=out.parent) as scratch:
        path = Path(scratch).resolve() / out.name
        subprocess.run([blender, "-b", "--factory-startup", "--disable-autoexec",
                        "-t", threads, str(scene.absolute()), "--python-exit-code", "1",
                        "-P", str(Path(__file__).resolve()), "--", str(path)],
                       env=dict(os.environ, PXR_WORK_THREAD_LIMIT=threads), check=True)
        publish(path, out)
    print(f"{out} ({out.stat().st_size / 2**20:.1f} MiB)")


def publish(path, out):
    """Publish the verified stage and its local images on the same filesystem."""
    # Repeated exports can reuse these without changing any previous USD.
    folder = path.parent / "survivor_textures"
    if folder.is_dir():
        dest = out.parent / folder.name
        dest.mkdir(exist_ok=True)
        for image in folder.iterdir():
            target = dest / image.name
            try:
                os.link(image, target)
            except FileExistsError:
                if not filecmp.cmp(image, target, shallow=False):
                    raise ValueError(f"Unexpected existing texture at {target}")
    path.replace(out)


def preview_material(mat):
    """Bypass Cycles-only links in memory, retaining the authored PBR defaults."""
    import window_glass
    if not mat.use_nodes:
        mat.use_nodes = True
    tree = mat.node_tree
    output = tree.get_output_node("ALL")
    if not output:
        output = tree.nodes.new("ShaderNodeOutputMaterial")
    shader = next((n for n in tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if shader is None:
        shader = tree.nodes.new("ShaderNodeBsdfPrincipled")
        inputs = shader.inputs
        inputs["Base Color"].default_value = mat.diffuse_color
        inputs["Roughness"].default_value = mat.roughness
        inputs["Metallic"].default_value = mat.metallic
        if output.inputs["Volume"].is_linked:
            # A volume boundary must not turn into a solid black building.
            inputs["Alpha"].default_value = .055
        elif any(n.type == "BSDF_TRANSPARENT" for n in tree.nodes):
            inputs["Base Color"].default_value = (.73, .84, .91, 1)
            inputs["Roughness"].default_value = .067
            inputs["IOR"].default_value = 1.63
            inputs["Alpha"].default_value = .025
    elif mat.name.split(".")[0] == "soot deposit":
        shader.inputs["Alpha"].default_value = .6
    elif mat.name.split(".")[0] == "storm pool":
        # Match the static occluder used by flood-rescue visibility tests.
        # A constant translucent sheet revealed limbs even in deep pools.
        shader.inputs["Alpha"].default_value = 1.
        shader.inputs["Roughness"].default_value = .14
        shader.inputs["Base Color"].default_value = (.067,.077,.078,1.)
    if window_glass.is_pane(mat):
        # Keep collision/occlusion geometry in the stage. Preview Surface
        # opacity zero also avoids a blue overlay on dark rooms in USD.
        shader.inputs["Base Color"].default_value = (1., 1., 1., 1.)
        shader.inputs["Alpha"].default_value = 0.
    color = shader.inputs["Base Color"]
    if color.links and color.links[0].from_node.type == "VALTORGB":
        # Old packs use the bright end of weathering ramps as their swatch.
        ramp = color.links[0].from_node.color_ramp
        if tuple(color.default_value) == tuple(ramp.elements[-1].color):
            color.default_value = ramp.evaluate(.5)
    for socket in (*shader.inputs, *output.inputs):
        for link in list(socket.links):
            tree.links.remove(link)
    tree.links.new(shader.outputs[0], output.inputs["Surface"])


def finish_maps(mat, catalog):
    """Read the actual linked files from the saved world, including older trials."""
    import bpy
    tile = mat["trial_tile"]
    channels = catalog[tile]
    files = {}
    for node in mat.node_tree.nodes:
        if node.type != "TEX_IMAGE" or not node.image:
            continue
        path = Path(bpy.path.abspath(node.image.filepath, library=node.image.library)).resolve()
        role = node.get("dw_role")
        if not role:
            role = next((key for key, item in channels.items() if
                         any(Path(name).name == path.name for name in item["paths"])), None)
        if role and role in channels:
            if not path.is_file():
                raise FileNotFoundError(f"Missing NVIDIA {tile} {role} map at {path}")
            files[role] = path
    if files.keys() != channels.keys():
        raise ValueError(f"Incomplete maps for {tile} on {mat.name}")
    return files


def prepare_materials(mapped_images):
    import bpy
    import window_glass
    window_glass.separate_shards()
    images = dict(mapped_images or {})
    catalog = None
    people = set()
    for mat in bpy.data.materials:
        if mat.get("dw_human"):
            from survivors.quake_dust import preview_links
            preview_links(mat)
            people.update(n.image for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and n.image)
            # A greyscale height map is not a tangent-space normal texture.
            bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
            mat["dw_diffuse_map"] = bsdf.inputs["Base Color"].is_linked
            normal = bsdf.inputs["Normal"]
            if normal.links and normal.links[0].from_node.type == "BUMP":
                source = normal.links[0].from_node.inputs["Normal"]
                mat.node_tree.links.remove(normal.links[0])
                if source.links:
                    mat.node_tree.links.new(source.links[0].from_socket, normal)
            continue
        if mat.get("dw_furniture"):
            # The imported chair and table shaders have direct image or ORM links.
            continue
        tile = mat.get("trial_tile")
        if tile and tile not in images:
            if catalog is None:
                path = Path(__file__).resolve().parent / "appearance/maps.json"
                catalog = json.loads(path.read_text())["surfaces"]
            images[tile] = finish_maps(mat, catalog)
        preview_material(mat)
    packed = {}
    for image in people:
        if not image.packed_file:
            raise ValueError(f"Pack MakeHuman image {image.name} before exporting")
        digest = hashlib.sha256(image.packed_file.data).hexdigest()
        name = digest + Path(image.filepath).suffix
        # KEEP mode uses only the basename for packed images. Give each a
        # stable unique name before exporting to avoid same-name collisions.
        image.filepath_raw = "//textures/" + name
        packed[name] = image.packed_file
    return images, packed


def finish_materials(stage, path, images, packed):
    """Retain vendor paths and make packed human images portable with the stage."""
    from pxr import Gf, Sdf, UsdShade
    if images:
        from appearance.trial_usd import paint
    folder = Path(path).resolve().parent
    mapped = 0
    for prim in stage.Traverse():
        if not prim.IsA(UsdShade.Material):
            continue
        mat = UsdShade.Material(prim)
        if images and prim.HasAttribute("userProperties:trial_tile"):
            mapped += paint(mat, images)
        if not prim.GetAttribute("userProperties:dw_human").Get():
            continue
        tint = prim.GetAttribute("userProperties:dw_tint").Get()
        bsdf = mat.ComputeSurfaceSource()[0]
        source = bsdf.GetInput("diffuseColor").GetConnectedSource()
        if not source and prim.GetAttribute("userProperties:dw_diffuse_map").Get():
            raise ValueError(f"Missing survivor albedo on {prim.GetPath()}")
        if source and tint is not None:
            source[0].CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*tint, 1.))
        bias = prim.GetAttribute("userProperties:dw_dust_bias").Get()
        if source and bias is not None:
            source[0].CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*bias, 0.))
        for node in prim.GetChildren():
            if node.GetAttribute("info:id").Get() != "UsdUVTexture":
                continue
            # KEEP mode leaves vendor paths absolute and creates no copies.
            # Extract only packed character maps used by a Preview Surface.
            attr = node.GetAttribute("inputs:file")
            name = Path(attr.Get().path).name
            dest = folder / "survivor_textures" / name
            if name not in packed:
                raise ValueError(f"Missing packed MakeHuman image for {node.GetPath()}")
            if not dest.exists():
                dest.parent.mkdir(exist_ok=True)
                dest.write_bytes(packed[name].data)
            attr.Set(Sdf.AssetPath("./" + dest.relative_to(folder).as_posix()))
    return mapped


def smooth_meshes():
    """Export normals on smooth geometry without repeating them on hard edges.

    USD draws unsubdivided meshes flat by default. Avoid writing four identical
    corner normals per quad across every wall and prop. Fall back to Blender for
    split normals, linked name collisions or evaluated geometry.
    """
    import bpy
    meshes = bpy.data.meshes
    if (any(m.has_custom_normals or m.normals_domain == "CORNER" for m in meshes)
            or any(o.modifiers for o in bpy.data.objects)
            or len({m.name for m in meshes}) != len(meshes)):
        return None
    return {m.name: m for m in meshes if m.normals_domain == "POINT"}


def write_normals(stage, smooth):
    import numpy as np
    from pxr import UsdGeom, Vt
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        data = smooth.get(prim.GetAttribute("userProperties:blender:data_name").Get())
        if data is None:
            continue
        normals = np.empty((len(data.vertices), 3), dtype=np.float32)
        data.vertices.foreach_get("normal", normals.ravel())
        mesh = UsdGeom.Mesh(prim)
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)


WIND_COUNTS = ('wind_region_model','wind_structure_sites','flood_contact_sites','flood_wet_wall_m',
               'wind_facade_minor','wind_facade_moderate',
               'wind_facade_major','wind_roof_minor','wind_roof_moderate','wind_roof_major')
QUAKE_COUNTS = ('quake_region_sites', 'quake_minor_regions', 'quake_moderate_regions', 'quake_major_regions')
FIRE_COUNTS = ('fire_region_model','fire_minor_regions','fire_moderate_regions','fire_major_regions')


def _fire_candidates(scene):
    """Compact geometry-only input to Isaac. No solver prims in the asset."""
    if not scene.get('fire_region_model'):return None
    candidates=[]
    vehicles=set()
    def vehicle(ob,matrix):
        if ob.get('fire_vehicle_stage')!=2 or not ob.instance_collection:return
        xyz=tuple(round(v,4) for v in matrix.translation)
        if xyz in vehicles:return
        vehicles.add(xyz)
        candidates.append(dict(kind='vehicle',site='car/'+'/'.join(map(str,xyz)),xyz=xyz))
    for ob in scene.objects:
        part=ob.instance_collection
        if not part:continue
        vehicle(ob,ob.matrix_world)
        for child in part.objects:
            if child.get('fire_vehicle_stage')==2:
                vehicle(child,ob.matrix_world@child.matrix_local)
        sources=ob.get('fire_region_sources',())
        if not sources or ob.get('burnout'):continue
        panes=part.get('fire_failed_glazing',())
        groups=part.get('fire_groups',())
        # Preserve the measured opening width and height so the runtime
        # can aim jets at the head of this pane, even on a sloping street.
        for i in range(0,len(sources),7):
            x,y,z,nx,ny,h,vent=sources[i:i+7]
            if not vent or h<.50:continue
            local=part['fire_region_sources'][i:i+5]
            j=next(j for j,g in enumerate(groups) if g==i//7 and
                   all(abs(panes[7*j+k]-local[k])<.001 for k in range(5)))
            width,area=panes[7*j+5:7*j+7]
            candidates.append(dict(kind='opening',site=ob['id'],region=i//7,
                                   xyz=[x,y,z],normal=[nx,ny],heat=h,
                                   width=width,height=area/width))
    candidates.sort(key=lambda c:(c['site'],c.get('region',0)))
    return json.dumps(dict(version=1,seed=scene['seed'],sites=candidates),
                      separators=(',',':'),allow_nan=False)


def _damage_arrays(scene):
    """World-space anchors and their aligned labels, keyed by parcel ID."""
    from mathutils import Vector
    arrays={}
    if not (scene.get('wind_region_model') or scene.get('fire_region_model')):
        return arrays
    for ob in scene.objects:
        if not ob.get('asset_key') or not ob.instance_collection:continue
        part=ob.instance_collection
        data={}
        for key in ('fire_region_sources','fire_plume_sources','fire_region_parents','fire_region_grades'):
            if key in ob:data[key]=list(ob[key])
        for key in ('wind_region_grades','wind_roof_severities'):
            if key in part:data[key]=list(part[key])
        for key in ('wind_region_origins','roof_points','fire_region_origins'):
            if key not in part:continue
            points=part[key]
            data['wind_roof_origins' if key=='roof_points' else key]=[
                v for i in range(0,len(points),3)
                for v in ob.matrix_world@Vector(points[i:i+3])]
        if data:arrays[ob['id']]=data
    return arrays


@contextmanager
def _defer_arrays(scene):
    """Blender only handles short vectors. Write these arrays in USD instead."""
    saved=[]
    try:
        for ob in scene.objects:
            if not ob.get('asset_key'):continue
            for key in ('fire_region_sources','fire_plume_sources','fire_region_parents','fire_region_grades'):
                if key in ob:
                    saved.append((ob,key,list(ob[key])))
                    del ob[key]
        yield
    finally:
        for ob,key,values in saved:ob[key]=values


def _write_damage_arrays(stage,scene):
    from pxr import Sdf
    records=_damage_arrays(scene)
    if not records:return
    for prim in stage.Traverse():
        if not prim.HasAttribute('userProperties:asset_key'):continue
        uid=prim.GetAttribute('userProperties:id').Get()
        for key,values in records.get(uid,{}).items():
            ints=key.endswith(('_parents','_grades','_severities'))
            kind=Sdf.ValueTypeNames.IntArray if ints else Sdf.ValueTypeNames.DoubleArray
            prim.CreateAttribute('userProperties:'+key,kind).Set(values)


def finish_stage(path, scene, smooth, images, packed):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux
    stage = Usd.Stage.Open(path)
    if smooth:
        write_normals(stage, smooth)
    root = stage.GetDefaultPrim()
    _write_damage_arrays(stage,scene)
    fire=_fire_candidates(scene)
    if fire is not None:
        root.CreateAttribute('userProperties:dw_fire',Sdf.ValueTypeNames.String).Set(fire)
    # Retain generated world metadata independently of the saved recipe.
    for key in ("nvidia_trial", "furniture_objects", "furniture_replacements", "furniture_buildings",
                "survivor_count", "partial_survivors", "window_survivors", "rubble_survivors", "collapse_fragments",
                "survivor_seed", "estimated_present", "sampled_injured", "nvidia_finishes",
                "schema", "locality", "layout", "disaster", "level", "seed", "width",
                "depth", "terrain", "terrain_seed", "elevation_min_m", "elevation_max_m",
                "debris_sources", "impact_count", "total_losses", "wall_contacts", "collapse_rate", "max_street_water_m",
                "max_floor_water_m", "flood_model", "static_water_meshes", "public_props_wet", "public_cars_wet",
                "water_surfaces", "wind_trees", "wind_signs", "wind_panes", "wind_roofs", "wind_heading_deg", "wind_landings", "wind_off_lot", "wind_tipped_bins", "fire_lawns",
                "wind_snapped_trees", "wind_down_trees", "wind_branches", "flooded_sites", "fire_burnouts",
                "yard_pools", "yard_pools_recessed", "yard_props_assessed", "yard_props_damaged",
                "public_props_assessed", "public_props_damaged", "public_cars_damaged",
                "fire_charred_trees", "fire_plantings", "fire_spread_model", "shared_fence_runs",
                "fire_ignition", "fire_sites", "fire_vents", "fire_plumes", "fire_trees", "earthquake_trees",
                "quake_secondary_sites", "quake_secondary_bays", "quake_fallout_pieces", "quake_panes",
                *QUAKE_COUNTS,*WIND_COUNTS,*FIRE_COUNTS):
        value = scene.get(key)
        if value is None:
            continue
        kind = {int: Sdf.ValueTypeNames.Int64, float: Sdf.ValueTypeNames.Double,
                str: Sdf.ValueTypeNames.String}[type(value)]
        root.CreateAttribute("userProperties:" + key, kind).Set(value)
    # Blender 4.5 writes the survey transform but skips orthographic camera data.
    cameras = {o.name: o.data for o in scene.objects if o.type == "CAMERA" and o.data.type == "ORTHO"}
    render = scene.render
    aspect = (render.resolution_x * render.pixel_aspect_x) / (render.resolution_y * render.pixel_aspect_y)
    for prim in root.GetChildren():
        source = cameras.get(prim.GetAttribute("userProperties:blender:object_name").Get())
        if not source or any(p.IsA(UsdGeom.Camera) for p in prim.GetChildren()):
            continue
        camera = UsdGeom.Camera.Define(stage, prim.GetPath().AppendChild("Camera"))
        camera.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
        # USD aperture is in tenths of a stage unit.
        span = 10 * source.ortho_scale
        camera.CreateHorizontalApertureAttr(span * min(1., aspect))
        camera.CreateVerticalApertureAttr(span / max(1., aspect))
        camera.CreateClippingRangeAttr(Gf.Vec2f(source.clip_start, source.clip_end))
    if scene.world and scene.world.use_nodes:
        bg = scene.world.node_tree.nodes.get("Background")
        if bg:
            sky = UsdLux.DomeLight.Define(stage, "/World/Daylight")
            sky.CreateColorAttr(Gf.Vec3f(*bg.inputs["Color"].default_value[:3]))
            sky.CreateIntensityAttr(bg.inputs["Strength"].default_value)
    mapped = finish_materials(stage, path, images, packed) if images or packed else 0
    stage.GetRootLayer().Save()
    if mapped:
        from appearance import trial_usd
        trial_usd.verify(str(path), mapped)


def verify(path, expected_ids, scene):
    from pxr import Usd, UsdGeom, UsdShade
    stage = Usd.Stage.Open(path)
    if (stage.GetDefaultPrim().GetPath() != "/World" or UsdGeom.GetStageMetersPerUnit(stage) != 1
            or UsdGeom.GetStageUpAxis(stage) != "Z" or stage.GetCompositionErrors() or stage.GetRootLayer().ListAllTimeSamples()):
        raise ValueError("Invalid static USD stage composition, root, units or time samples")
    if stage.GetDefaultPrim().GetAttribute('userProperties:dw_fire').Get()!=_fire_candidates(scene):
        raise ValueError("Lost dynamic fire candidates in USD")
    for key in ('nvidia_trial', 'furniture_objects', 'furniture_replacements', 'furniture_buildings',
                'survivor_count', 'partial_survivors', 'window_survivors', 'rubble_survivors', 'collapse_fragments',
                'survivor_seed', 'estimated_present', 'sampled_injured', 'nvidia_finishes',
                'seed', 'terrain_seed', 'level', 'total_losses', 'wall_contacts',
                'max_street_water_m', 'max_floor_water_m', 'flood_model', 'static_water_meshes', 'public_props_wet', 'public_cars_wet',
                'water_surfaces', 'wind_trees', 'wind_signs', 'wind_panes', 'wind_roofs', 'wind_heading_deg', 'wind_landings', 'wind_off_lot', 'wind_tipped_bins', 'fire_lawns',
                'wind_snapped_trees', 'wind_down_trees', 'wind_branches', 'flooded_sites', 'fire_burnouts',
                'yard_pools', 'yard_pools_recessed', 'yard_props_assessed', 'yard_props_damaged',
                'public_props_assessed', 'public_props_damaged', 'public_cars_damaged',
                'fire_charred_trees', 'fire_plantings', 'fire_spread_model', 'shared_fence_runs',
                'fire_ignition', 'fire_sites', 'fire_vents', 'fire_plumes', 'fire_trees', 'earthquake_trees',
                'quake_secondary_sites', 'quake_secondary_bays', 'quake_fallout_pieces', 'quake_panes',
                *QUAKE_COUNTS,*WIND_COUNTS,*FIRE_COUNTS):
        if key in scene and stage.GetDefaultPrim().GetAttribute("userProperties:" + key).Get() != scene[key]:
            raise ValueError(f"Lost scene setting {key}")
    meshes = instances = materials = water = 0
    ids = set()
    survivors = set()
    textures = set()
    texture_cache = Path(path).resolve().parent / "textures"
    expected = {o["survivor_id"]:o for o in scene.objects if "survivor_id" in o}
    floating = {sid for sid, obj in expected.items() if obj.get("zone") == "flood_float"}
    beds = set()
    panels = {o["rubble_id"]:o["rubble_site"] for o in scene.objects if o.get("rubble_site")}
    saved_panels = {}
    records = _damage_arrays(scene)
    # Blender writes the first occurrence as real geometry. Subsequent copies
    # point to it. Do not expand the instance proxies for a city-sized scene.
    for prim in stage.Traverse():
        rider = prim.GetAttribute("userProperties:survivor_float").Get()
        if rider is not None:
            if rider not in floating or rider in beds:
                raise ValueError(f"Unexpected flotation aid for {rider}")
            if not any(p.IsA(UsdGeom.Mesh) and UsdGeom.Mesh(p).GetPointsAttr().Get()
                       and UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get()
                       for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies())):
                raise ValueError(f"Empty flotation aid for {rider}")
            beds.add(rider)
        sid = prim.GetAttribute("userProperties:survivor_id").Get()
        if sid is not None:
            if sid not in expected:
                raise ValueError(f"Unexpected survivor {sid}")
            for key in ("visibility", "visible_part", "occluded_part", "rubble_id", "zone", "seismic_opening"):
                if prim.GetAttribute("userProperties:" + key).Get() != expected[sid].get(key):
                    raise ValueError(f"Lost {key} for survivor {sid}")
            for key in ("water_depth_m", "water_surface_m"):
                if key in expected[sid]:
                    value = prim.GetAttribute("userProperties:" + key).Get()
                    if value is None or not abs(value - expected[sid][key]) < .001:
                        raise ValueError(f"Lost {key} for survivor {sid}")
            body = [p for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Mesh)]
            if sid in survivors or not body or not all(UsdGeom.Mesh(p).GetPointsAttr().Get() for p in body):
                raise ValueError(f"Duplicate or empty survivor {sid}")
            if not all(p.HasAttribute("primvars:st") for p in body):
                raise ValueError(f"Missing UVs on survivor {sid}")
            survivors.add(sid)
        site = prim.GetAttribute("userProperties:rubble_site").Get()
        if site:
            label = prim.GetAttribute("userProperties:rubble_id").Get()
            if label in saved_panels or not any(
                    p.IsA(UsdGeom.Mesh) and UsdGeom.Mesh(p).GetPointsAttr().Get()
                    and UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get() for p in Usd.PrimRange(prim)):
                raise ValueError(f"Duplicate or empty collapse fragment {label}")
            saved_panels[label] = site
        if prim.IsA(UsdShade.Shader) and prim.GetAttribute("info:id").Get() == "UsdUVTexture":
            texture = prim.GetAttribute("inputs:file").Get()
            if not texture or not texture.resolvedPath:
                raise ValueError(f"Missing texture on {prim.GetPath()}")
            target = Path(texture.path)
            if (target.parent == texture_cache
                    or not target.is_absolute() and target.parent != Path("survivor_textures")):
                raise ValueError(f"Unexpected temporary texture path {target}")
            textures.add(texture.resolvedPath)
        if prim.GetAttribute('userProperties:static_flood_water').Get():
            surface_meshes=[p for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Mesh)]
            if not surface_meshes:
                raise ValueError('Baked water is missing its mesh')
            for mesh in surface_meshes:
                points=UsdGeom.Mesh(mesh).GetPointsAttr()
                if points.GetNumTimeSamples() or not len(points.Get()):
                    raise ValueError('Water must be a non-empty static mesh')
            water+=1
        if prim.IsInstance():
            instances += 1
        if prim.IsA(UsdGeom.Mesh):
            meshes += 1
        elif prim.IsA(UsdShade.Material):
            shader = UsdShade.Material(prim).ComputeSurfaceSource()[0]
            if not shader or shader.GetIdAttr().Get() != "UsdPreviewSurface":
                raise ValueError(f"Missing preview shader on {prim.GetPath()}")
            materials += 1
        elif prim.HasAttribute("userProperties:asset_key"):
            uid=prim.GetAttribute("userProperties:id").Get()
            ids.add(uid)
            for key,values in records.get(uid,{}).items():
                stored=prim.GetAttribute('userProperties:'+key).Get()
                if stored is None or list(stored)!=values:
                    raise ValueError(f'Lost damage metadata {key} at {uid}')
    if (len(expected) != scene.get("survivor_count", 0) or len(expected) != len(survivors)
            or set(expected) != survivors):
        raise ValueError(f"Lost survivors in USD ({len(survivors)} of {len(expected)})")
    if beds != floating:
        raise ValueError(f"Missing flotation aids for {sorted(floating - beds)}")
    if saved_panels != panels or len(panels) != scene.get("collapse_fragments", 0):
        raise ValueError("Lost collapse fragments or site assignments in USD")
    if water!=scene.get('static_water_meshes',0):
        raise ValueError(f'Lost baked water in USD ({water} groups)')
    if not meshes or not expected_ids.issubset(ids):
        raise ValueError(f"Missing geometry or {len(expected_ids - ids)} parcel IDs")
    print(f"Reopened /World, Z up, metres, {meshes} source meshes, {instances} instances, "
          f"{materials} preview materials, {len(ids)} parcels, "
          f"{len(survivors)} survivors, {len(textures)} textures", flush=True)


def export(path, *, mapped_images=None):
    import bpy
    scene = bpy.context.scene
    if any(x.is_missing for store in (bpy.data.libraries, bpy.data.collections, bpy.data.objects)
           for x in store):
        raise ValueError("Missing linked assets. Keep Blender packs beside their scene.")
    # These meshes only bound a Cycles density field. Keep the emitter
    # position and direction on the parcel, never export solid smoke hulls.
    for ob in list(scene.objects):
        if ob.get('volume_envelope'):
            bpy.data.objects.remove(ob,do_unlink=True)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    images, packed = prepare_materials(mapped_images)
    ids = {ob["id"] for ob in scene.objects if "asset_key" in ob and "id" in ob}
    smooth = smooth_meshes()
    with _defer_arrays(scene):
        status = bpy.ops.wm.usd_export(
            filepath=path, check_existing=False, root_prim_path="/World", use_instancing=True,
            export_custom_properties=True, author_blender_name=True, convert_scene_units="METERS",
            convert_orientation=False, convert_world_material=False, export_animation=False,
            export_materials=True, generate_preview_surface=True, export_textures_mode="KEEP", relative_paths=False,
            export_normals=smooth is None, export_cameras=True, export_lights=True, xform_op_mode="MAT")
    if "FINISHED" not in status:
        raise RuntimeError("USD export failed")
    finish_stage(path, scene, smooth, images, packed)
    verify(path, ids, scene)


if __name__ == "__main__":
    if "bpy" in sys.modules and "--" in sys.argv:
        export(sys.argv[sys.argv.index("--") + 1])
    else:
        main()

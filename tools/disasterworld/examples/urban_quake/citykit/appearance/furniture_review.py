"""Render a matched B0001 apartment pair in Blender 4.5.

blender -b --factory-startup --python-exit-code 1 -P furniture_review.py -- \
    --kit /path/to/scene-generator --residential /path/to/Residential --out /tmp/review

--kit accepts either the extracted full generator root or the source checkout's
citykit directory with built results. Extract the Residential pack from NVIDIA's
https://docs.omniverse.nvidia.com/usd/latest/usd_content_samples/downloadable_packs.html
and point --residential to the directory containing Furniture and Lighting.
Tested on Residential_NVD@10012. Requires the chair, table and lamp directories
listed in main(), including their texture subdirectories. No NV buildings or
samples of cities are used. This writes two JPEGs and never updates the library.
"""
import argparse
import math
import os
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector
from pxr import Usd, UsdShade


def prepare(kit, samples, pct):
    """Build B0001 and three ordinary street neighbors in a fresh scene."""
    citykit = kit if (kit / "library.py").is_file() else kit / "source/citykit"
    assets = kit if kit != citykit else kit / "results"
    pack = assets / "city/pack00.blend"
    if not pack.is_file():
        raise FileNotFoundError(f"{pack} is required. Use the full scene-generator kit.")
    sys.path[:0] = [str(citykit), str(citykit.parent)]
    os.environ.update(CITY_DIR=str(assets), PHASE="intact", BATCH="0",
                      LAYOUT="0", CONDITION="intact", LEVEL="0")
    os.environ.pop("SAMPLE", None)
    import library as lib
    import interiors as room
    import district_scene as ds
    import surface_finish
    from library import geo, build

    lib.setup()
    scene = bpy.context.scene
    build.cameras = scene.collection
    ds.land.init()
    original = room.sofa

    # Separate the two compact lounge seats before Citykit batches their faces
    # with the other furniture. Keep all authored geometry for the first image.
    def tag_seats(x, y, az=0, w=2.65, col=None):
        if math.isclose(y, -4.662) and math.isclose(w, 1.274):
            with geo.group("Review seats"):
                original(x, y, az, w, col)
        else:
            original(x, y, az, w, col)

    try:
        room.sofa = tag_seats
        building = lib.make(lib.models[0], "intact")
    finally:
        room.sofa = original
    rooms = next(ob.instance_collection for ob in building.objects
                 if ob.name.startswith("L01 flat"))
    seats = [ob for ob in rooms.objects if "Review seats" in ob.name]
    if len(seats) != 1:
        raise RuntimeError("B0001 seat geometry no longer matches this review.")
    geo.start("Review")
    ds.place(building, 0, 0, 0, 0)
    geo.box((0, 0, -.273), (600, 600, .246), "tarmac")
    with geo.frame((15, 23, 0)):
        ds.standard_block(5, False)
    with geo.frame((15, -57, 0)):
        ds.standard_block(8, False)
    ds.avenue(15, -17, 0)
    geo.flush()
    for index, x in [(35, 0), (24, 30), (82, -30)]:
        model = lib.models[index-1]
        key = model.code + " " + model.use + " intact"
        with bpy.data.libraries.load(str(pack), link=False) as (_, dst):
            dst.collections = [key]
        ds.place(dst.collections[0], x, -34, 0, math.pi)
    surface_finish.apply()

    # The two renders share the same camera, light rig and exposure.
    scene.render.resolution_x, scene.render.resolution_y = 1200, 850
    scene.render.resolution_percentage = pct
    scene.render.image_settings.quality = 96
    scene.cycles.samples = samples
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 4
    scene.cycles.glossy_bounces = 2
    scene.view_settings.exposure = -.05
    for light in bpy.data.lights:
        if light.name.startswith("Area"):
            light.energy *= .44
            light.specular_factor = .08
            light.color = (1, .84, .68)

    def area(name, p, target, energy, size, color):
        data = bpy.data.lights.new(name, "AREA")
        data.color, data.energy, data.size = color, energy, size
        ob = bpy.data.objects.new(name, data)
        scene.collection.objects.link(ob)
        ob.location = p
        ob.rotation_euler = (Vector(target) - Vector(p)).to_track_quat("-Z", "Y").to_euler()
        ob.visible_glossy = False

    area("Window bounce", (5.41, -6.63, 2.1), (5, -2, .78), 45, 3.4, (.84, .906, 1))
    area("Fill", (4.69, -1.67, 3.24), (5, -4, 0), 82, 2.4, (1, .865, .673))
    pos = (7.13, -1.14, 1.32)
    scene.camera = build.camera("Lounge", pos, (5.05, -4.45, .86), 32)
    dof = scene.camera.data.dof
    dof.use_dof = True
    dof.focus_distance = (Vector((5.155, -4.55, .74)) - Vector(pos)).length
    dof.aperture_fstop = 3.5
    return scene, seats[0]


def material(path, fields, label):
    """Map this pack's specific OmniPBR inputs to a Cycles approximation."""
    mat = bpy.data.materials.new(label)
    mat.use_nodes = True
    mat["dw_furniture"] = mat["trial_furniture"] = True
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    surf = nodes.get("Principled BSDF")

    def texture(name):
        node = nodes.new("ShaderNodeTexImage")
        fp = (path.parent / fields[name].path).resolve()
        if not fp.is_file():
            raise FileNotFoundError(fp)
        # PNG also works with USD viewers that do not read TGA. Keep the
        # downloaded originals untouched, including on read-only mounts.
        cache = fp.with_suffix(".dw.png")
        if fp.suffix.lower() == ".tga" and cache.is_file() and cache.stat().st_mtime >= fp.stat().st_mtime:
            fp = cache
        node.image = bpy.data.images.load(str(fp), check_existing=True)
        if name != "diffuse_texture":
            node.image.colorspace_settings.name = "Non-Color"
        if fp.suffix.lower() == ".tga":
            import tempfile
            try:
                with tempfile.TemporaryDirectory(dir=fp.parent) as tmp:
                    temp = Path(tmp)/cache.name
                    node.image.file_format = "PNG"
                    node.image.save(filepath=str(temp), save_copy=True)
                    temp.replace(cache)
                    node.image = bpy.data.images.load(str(cache), check_existing=True)
                    if name != "diffuse_texture":
                        node.image.colorspace_settings.name = "Non-Color"
            except (OSError, RuntimeError) as exc:
                print(f"Using original TGA for {fp.name} ({exc})")
        return node.outputs[0]

    for field, slot in [("diffuse_texture", "Base Color"),
                        ("reflectionroughness_texture", "Roughness"),
                        ("metallic_texture", "Metallic")]:
        if field in fields and fields[field].path:
            links.new(texture(field), surf.inputs[slot])
    if "diffuse_color_constant" in fields:
        surf.inputs[0].default_value = tuple(fields["diffuse_color_constant"]) + (1.,)
    for field, slot in [("reflection_roughness_constant", "Roughness"), ("metallic_constant", "Metallic")]:
        if field in fields:
            surf.inputs[slot].default_value = fields[field]
    if fields.get("enable_ORM_texture") and fields.get("ORM_texture") and fields["ORM_texture"].path:
        split = nodes.new("ShaderNodeSeparateColor")
        split.mode = "RGB"
        links.new(texture("ORM_texture"), split.inputs[0])
        links.new(split.outputs[1], surf.inputs["Roughness"])
        links.new(split.outputs[2], surf.inputs["Metallic"])
    if "normalmap_texture" in fields and fields["normalmap_texture"].path:
        nm = nodes.new("ShaderNodeNormalMap")
        nm.inputs["Strength"].default_value = fields.get("bump_factor", 1.)
        links.new(texture("normalmap_texture"), nm.inputs["Color"])
        links.new(nm.outputs[0], surf.inputs["Normal"])
    return mat


def place(path, locations):
    stage = Usd.Stage.Open(str(path))
    mats = {}
    for prim in stage.Traverse():
        if prim.IsA(UsdShade.Shader):
            fields = {i.GetBaseName(): i.Get() for i in UsdShade.Shader(prim).GetInputs()}
            key = prim.GetParent().GetName()
            mats[key] = material(path, fields, path.stem + " " + key)
    before = set(bpy.data.objects)
    bpy.ops.wm.usd_import(filepath=str(path))
    bpy.context.view_layer.update()
    imported = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in imported if o.type == "MESH"]
    if not meshes:
        raise RuntimeError(f"No meshes imported from {path}")
    for ob in meshes:
        ob["dw_furniture"] = ob.data["dw_furniture"] = True
        # The Blender USD importer already applies the centimetre-to-metre scale.
        for slot in ob.material_slots:
            key = slot.name.split(".")[0]
            slot.material = mats[key]
        xf = ob.matrix_world.copy()
        ob.parent = None
        for idx, (pos, yaw) in enumerate(locations):
            item = ob
            if idx:
                item = ob.copy()
                bpy.context.scene.collection.objects.link(item)
            item.matrix_world = Matrix.Translation(pos) @ Matrix.Rotation(yaw, 4, "Z") @ xf
    for ob in imported:
        if ob.type == "EMPTY":
            bpy.data.objects.remove(ob, do_unlink=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kit", type=Path, required=True)
    parser.add_argument("--residential", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=22)
    parser.add_argument("--percent", type=int, default=100, help="Output scale, 1 to 100")
    args = parser.parse_args(sys.argv[sys.argv.index("--")+1:] if "--" in sys.argv else [])
    root = args.residential.expanduser().resolve()
    if (root / "Assets/ArchVis/Residential").is_dir():
        root /= "Assets/ArchVis/Residential"
    sets = root / "Furniture/FurnitureSets"
    chair = sets / "Maplewood/Maplewood_Chair.usd"
    end = sets / "Appleseed/Appleseed_EndTable.usd"
    lamp = root / "Lighting/Table Lamps/BlackTableLamp.usd"
    for file in (chair, end, lamp):
        if not file.is_file():
            raise FileNotFoundError(file)
    dst = args.out.expanduser().resolve()
    dst.mkdir(parents=True, exist_ok=True)
    scene, seats = prepare(args.kit.expanduser().resolve(), args.samples, args.percent)

    def render(tag):
        scene.render.filepath = str(dst / f"furniture-{tag}.jpg")
        bpy.ops.render.render(write_still=True)

    render("before")
    bpy.data.objects.remove(seats, do_unlink=True)
    # The rug surface is at 0.021 m. The table top is a further 0.635 m up.
    place(chair, [((4.247, -4.662, .021), math.pi-.196),
                  ((6.063, -4.662, .021), math.pi+.196)])
    place(end, [((5.155, -4.67, .021), math.pi)])
    place(lamp, [((5.169, -4.765, .6563), -.79)])
    render("after")


if __name__ == "__main__":
    main()

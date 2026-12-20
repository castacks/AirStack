"""Run in a fresh background Blender process. See README.md for the command."""

import argparse
import sys
from pathlib import Path

import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from survivors import create_survivor, freeze

LAYOUT = (
    # pose, body variant, seed, horizontal coordinates, yaw
    ("signal", 0, 13, -1.47, 0.18, 0.28),
    ("sit", 1, 16, -0.54, 0.05, -0.31),
    ("kneel", 2, 19, 0.34, 0.14, 0.46),
    ("walk", 3, 22, 1.40, 0.13, -0.55),
)


def build():
    rigs = []
    for preset, variant, seed, x, y, yaw in LAYOUT:
        collection = bpy.data.collections.new(f"Survivor {variant + 1} | {preset}")
        bpy.context.scene.collection.children.link(collection)
        collection.instance_offset = (x, y, 0)
        rig = create_survivor(seed, preset, (x, y, 0), yaw, variant, collection)
        rigs.append(rig)
    return rigs


def studio(scene):
    scene.unit_settings.system = "METRIC"
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 12
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 4
    scene.cycles.diffuse_bounces = 2
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1152
    scene.render.resolution_percentage = 100
    scene.world = bpy.data.worlds.new("Sky")
    scene.world.use_nodes = True
    sky = scene.world.node_tree.nodes["Background"]
    sky.inputs["Color"].default_value = (0.46, 0.55, 0.62, 1)
    sky.inputs["Strength"].default_value = 0.30
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    collection = bpy.data.collections.new("Studio")
    scene.collection.children.link(collection)

    def aim(data, loc, tgt):
        obj = bpy.data.objects.new(data.name, data)
        collection.objects.link(obj)
        obj.location = loc
        obj.rotation_euler = (Vector(tgt) - obj.location).to_track_quat("-Z", "Y").to_euler()
        return obj

    def area(name, loc, power, size, col):
        light = bpy.data.lights.new(name, "AREA")
        light.energy = power
        light.shape = "DISK"
        light.size = size
        light.color = col
        aim(light, loc, (0, 0, 0.86))

    area("Key", (-3.2, -3.4, 4.4), 420, 2.9, (1, 0.90, 0.79))
    area("Fill", (3.5, -2, 3.4), 170, 3.5, (0.75, 0.85, 1))
    area("Rim", (-0.5, 3.7, 4.6), 540, 2.6, (0.88, 0.95, 1))
    camera = bpy.data.cameras.new("Review camera")
    camera.type = "ORTHO"
    camera.ortho_scale = 4.17
    scene.camera = aim(camera, (0, -7, 2.60), (0, 0, 1.05))
    mesh = bpy.data.meshes.new("Stage")
    mesh.from_pydata([(-60, -60, 0), (60, -60, 0), (60, 60, 0), (-60, 60, 0)], [], [(0, 1, 2, 3)])
    floor = bpy.data.objects.new("Studio floor", mesh)
    floor.location.z = -0.0002
    collection.objects.link(floor)
    material = bpy.data.materials.new("Review surface")
    material.use_nodes = True
    bsdf = material.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (0.30, 0.338, 0.354, 1)
    mesh.materials.append(material)


def export_static(rigs, path):
    from pxr import Usd, UsdGeom, UsdUtils

    bpy.ops.object.select_all(action="DESELECT")
    snapshots = [freeze(r) for r in rigs]
    for obj in snapshots:
        obj.select_set(True)
    bpy.context.view_layer.update()
    try:
        bpy.ops.wm.usd_export(
            filepath=str(path),
            selected_objects_only=True,
            export_animation=False,
            export_lights=False,
            convert_world_material=False,
            export_armatures=False,
            export_materials=True,
            generate_preview_surface=True,
            export_textures=False,
            export_custom_properties=True,
            root_prim_path="/Survivors",
        )
    finally:
        for obj in snapshots:
            mesh = obj.data
            bpy.data.objects.remove(obj, do_unlink=True)
            bpy.data.meshes.remove(mesh)
    stage = Usd.Stage.Open(str(path))
    prims = list(stage.Traverse())
    layers, assets, missing = UsdUtils.ComputeAllDependencies(str(path))
    if (
        stage.GetRootLayer().ListAllTimeSamples()
        or len(layers) != 1
        or assets
        or missing
        or any(p.GetTypeName().endswith("Light") for p in prims)
        or any(p.GetTypeName() in ("Skeleton", "SkelAnimation", "SkelRoot") for p in prims)
        or sum(p.IsA(UsdGeom.Mesh) for p in prims) != len(rigs)
    ):
        raise RuntimeError("The snapshot must contain only static survivor meshes and materials")
    print("Checked static USD", path, len(rigs), "meshes")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    studio(scene)
    rigs = build()
    scene.render.filepath = "//Survivors.png"
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.overlay.show_overlays = False
            space.shading.color_type = "MATERIAL"
            space.region_3d.view_perspective = "CAMERA"
    bpy.ops.wm.save_as_mainfile(filepath=str(out / "Survivors.blend"), compress=True)
    export_static(rigs, out / "Survivors.usdc")
    if args.render:
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()

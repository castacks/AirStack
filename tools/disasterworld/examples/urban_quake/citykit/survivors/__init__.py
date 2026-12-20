"""Create optional, seeded, rigged DisasterWorld survivors. Import inside Blender."""

from math import pi
from random import Random

try:
    import bpy
except ModuleNotFoundError:
    bpy = None
else:
    from .body import add_body
    from .geometry import Geometry
    from .head import add_head
    from .rig import POSES, armature
    from .rig import pose as set_pose


def create_survivor(
    seed=0, pose="signal", location=(0.0, 0.0, 0.0), yaw=0.0, variant=None, collection=None, height=None
):
    """Build one editable rig. Ground location is in metres and yaw in radians."""
    rng = Random(seed)
    if variant is None:
        variant = rng.randrange(4)
    if variant not in range(4) or pose not in POSES:
        raise ValueError(f"Expected a variant from 0 to 3 and one of {POSES}")
    if height is None:
        height = (1.805, 1.665, 1.762, 1.711)[variant] + rng.uniform(-0.045, 0.045)
    if height <= 0:
        raise ValueError("Height must be positive")
    if collection is None:
        collection = bpy.context.collection
    previous = bpy.context.view_layer.objects.active
    selected = bpy.context.selected_objects[:]
    g = Geometry(f"Survivor_{seed}_{variant}")
    add_body(g, variant, rng.random() * 2 * pi)
    add_head(g, variant)
    try:
        for o in selected:
            o.select_set(False)
        rig = armature(g.prefix, collection)
        rig["survivor_variant"] = variant
        rig["survivor_seed"] = seed
        rig["nominal_height_m"] = height
        rig.scale = (height / 1.75,) * 3
        g.build(rig)
        set_pose(rig, pose, location, yaw)
        rig.select_set(False)
    finally:
        bpy.context.view_layer.objects.active = previous
        for o in selected:
            o.select_set(True)
    return rig


def freeze(armature, collection=None):
    """Copy the current pose as a static mesh. The editable original stays in place."""
    source = armature.children[0]
    deps = bpy.context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(source.evaluated_get(deps))
    obj = bpy.data.objects.new(armature.name + "_static", mesh)
    (collection or armature.users_collection[0]).objects.link(obj)
    obj.matrix_world = source.matrix_world
    for key, value in armature.items():
        obj[key] = value
    obj["static_survivor"] = True
    return obj

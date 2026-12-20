"""Armature and named, editable pose presets. World Z is up. The face points along -Y."""

from math import radians

import bpy
from mathutils import Matrix, Quaternion, Vector

SIDES = ((1, ".L"), (-1, ".R"))
DIGITS = ("index", "middle", "ring", "little")
POSES = ("neutral", "signal", "sit", "kneel", "rest", "walk")


def joints(s):
    return (
        Vector((0.178 * s, 0, 1.389)),
        Vector((0.315 * s, 0.009, 1.117)),
        Vector((0.415 * s, -0.032, 0.868)),
        Vector((0.444 * s, -0.049, 0.772)),
    )


def finger(s, j):
    palm = joints(s)[3]
    knuckle = palm + Vector((0.0, (j - 1.5) * 0.0205, (0.005, 0.0, 0.006, 0.016)[j]))
    length = (0.075, 0.081, 0.076, 0.062)[j]
    mid = knuckle + Vector((0.005 * s, (j - 1.5) * 0.003, -0.53 * length))
    tip = mid + Vector((-0.009 * s, (j - 1.5) * 0.005, -0.47 * length))
    return knuckle, mid, tip


def armature(name, collection):
    data = bpy.data.armatures.new(name)
    obj = bpy.data.objects.new(name, data)
    collection.objects.link(obj)
    data.display_type = "OCTAHEDRAL"
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode="EDIT")

    def bone(label, a, b, parent=None):
        eb = data.edit_bones.new(label)
        eb.head, eb.tail = a, b
        if parent:
            eb.parent = data.edit_bones[parent]
        return eb.tail.copy()

    pelvis = bone("pelvis", (0, 0, 0.926), (0, 0, 1.043))
    spine = bone("spine", pelvis, (0, 0.008, 1.235), "pelvis")
    chest = bone("chest", spine, (0, 0.005, 1.447), "spine")
    neck = bone("neck", chest, (0, 0.005, 1.569), "chest")
    bone("head", neck, (0, 0, 1.749), "neck")
    for s, side in SIDES:
        a, b, c, d = joints(s)
        bone("clavicle" + side, (0, 0, 1.402), a, "chest")
        bone("upper_arm" + side, a, b, "clavicle" + side)
        bone("forearm" + side, b, c, "upper_arm" + side)
        bone("hand" + side, c, d, "forearm" + side)
        for j, digit in enumerate(DIGITS):
            k, m, t = finger(s, j)
            bone(digit + side, k, m, "hand" + side)
            bone(digit + "_tip" + side, m, t, digit + side)
        bone(
            "thumb" + side,
            c + Vector((0, -0.025, -0.024)),
            d + Vector((-0.023 * s, -0.073, 0.022)),
            "hand" + side,
        )
        knee = bone("thigh" + side, (0.092 * s, 0, 0.926), (0.113 * s, -0.008, 0.501), "pelvis")
        ankle = bone("shin" + side, knee, (0.13 * s, 0, 0.084), "thigh" + side)
        toe = bone("foot" + side, ankle, (0.13 * s, -0.136, 0.039), "shin" + side)
        bone("toe" + side, toe, (0.13 * s, -0.197, 0.038), "foot" + side)
    bpy.ops.object.mode_set(mode="OBJECT")
    return obj


# Absolute rotations in degrees, XYZ. Arm targets are directions in rig space
# followed by a roll about the resulting long axis.
def euler(x=0, y=0, z=0):
    return (
        Quaternion((0, 0, 1), radians(z))
        @ Quaternion((0, 1, 0), radians(y))
        @ Quaternion((1, 0, 0), radians(x))
    )


def pose(rig, preset="neutral", location=None, yaw=None):
    """Change pose and ground it. Location is the projected pelvis in metres."""
    if preset not in POSES:
        raise ValueError(f"Choose a pose from {POSES}")
    if location is None:
        location = tuple(rig.get("ground_origin", (0.0, 0.0, 0.0)))
    if yaw is None:
        yaw = rig.get("facing", 0.0)
    rig["survivor_pose"] = preset
    rig["ground_origin"] = list(location)
    rig["facing"] = yaw
    rig.location = location
    rig.rotation_mode = "QUATERNION"
    base = euler(-90) if preset == "rest" else Quaternion()
    rig.rotation_quaternion = Quaternion((0, 0, 1), yaw) @ base
    rig.location -= rig.rotation_quaternion @ Vector((0.0, 0.0, 0.926 * rig.scale.z))
    rotations = {}

    def torso(spine, chest, neck, head):
        for key, angles in zip(("spine", "chest", "neck", "head"), (spine, chest, neck, head)):
            rotations[key] = euler(*angles)

    def leg(side, thigh, shin, foot):
        for key, angles in zip(("thigh", "shin", "foot"), (thigh, shin, foot)):
            rotations[key + side] = euler(*angles)

    def arm(side, upper, lower, hand=None, grip=0):
        s = 1 if side == ".L" else -1
        for label, target in zip(("upper_arm", "forearm", "hand"), (upper, lower, hand)):
            if target is None:
                continue
            b = rig.data.bones[label + side]
            aim = Vector(target[:3]).normalized()
            q = (b.tail_local - b.head_local).normalized().rotation_difference(aim)
            rotations[label + side] = Quaternion(aim, radians(target[3])) @ q
        q = rotations.get("hand" + side, rotations["forearm" + side])
        for digit in DIGITS:
            rotations[digit + side] = q @ euler(0, s * grip)
            rotations[digit + "_tip" + side] = q @ euler(0, s * grip * 1.6)

    if preset == "signal":
        torso((-2, -2, 1), (-5, -3, 3), (-9, -3, 7), (-14, 1, 12))
        leg(".R", (-4, 4, 2), (4, 3, 3), (0, 0, -5))
        leg(".L", (3, -2, 4), (0, -1, 2), (0, 0, 10))
        arm(".R", (-0.45, -0.13, 0.94, 8), (0.025, -0.12, 1, 3), (-0.14, -0.13, 1, 5))
        arm(".L", (0.32, 0.09, -1, 2), (-0.05, -0.34, -1, 7), (-0.08, -0.22, -1, 2), 10)
    elif preset == "sit":
        torso((-16, 2, 0), (-6, 1, 5), (12, -4, 6), (20, -7, 11))
        leg(".R", (-97, 4, -14), (-77.71, 0, -12), (-67, 12, -20))
        leg(".L", (-132, 0, 12), (-38.14, 0, 10), (0, 0, 18))
        arm(".R", (-0.30, 0.32, -1, -12), (-0.05, 0.33, -1, -32), (-0.73, -0.60, -0.072, -32), 0)
        arm(".L", (0.37, -0.64, -1, 20), (-0.50, -1, 0.86, 39), (-0.23, -1, -0.10, 78), 7)
    elif preset == "kneel":
        torso((13, 1, 0), (20, 0, 0), (21, 0, -2), (6, 3, -14))
        leg(".R", (4, 2, -3), (87.1, 0, -6), (165, 0, -6))
        leg(".L", (-89.16, 0, 7), (1, 0, 7), (0, 0, 10))
        arm(".L", (0.28, -0.21, -1, 3), (-0.28, -1, -0.292, 33), (-0.20, -1, -0.20, 78), 11)
        arm(".R", (-0.26, -0.41, -1, -10), (0.16, -0.48, -1, -13), (0.07, -0.38, -1, -8), 17)
    elif preset == "rest":
        # Open the neck enough to lie on the ground. Hoods and buns take
        # up different amounts of space between the skull and floor.
        v = rig["survivor_variant"]
        bend = (21, 10, 20, 10)[v]
        torso((7, 0, 0), (3, 3, 0), (-bend, 3, 8), (-bend, 4, 27))
        leg(".R", (0, 5, -13), (9.4, 4, -15), (-23, 6, -31))
        leg(".L", (-31, -12, 24), (33.5, -12, 21), (-4, -6, 32))
        arm(".R", (-0.60, 0.37, -1, 2), (-0.76, 0.18, -1, 17), (-0.75, 0.085, -1, 40), 9)
        arm(".L", (0.34, 0.12, -1, 15), (-0.95, -1.45, -0.53, -22), (-1, 0.17, -0.23, 93), 4)
    elif preset == "walk":
        torso((6, 1, 2), (9, 2, 6), (7, 1, 8), (3, 0, 16))
        leg(".R", (-18, 1, -4), (-9, 2, -3), (0, 0, -5))
        leg(".L", (12, 0, 3), (31, -1, 3), (16.3, 0, 3))
        arm(".L", (0.22, -0.4, -1, 0), (-0.13, -0.97, -1, 0), (-0.14, -0.87, -1, 12), 22)
        arm(".R", (-0.29, 0.46, -1, 0), (0.05, 0.15, -1, 3), (0.04, 0.18, -1, 5), 12)

    # Convert absolute orientations into Blender local pose quaternions.
    # Child bones that have no override inherit their nearest parent.
    for pb in rig.pose.bones:
        pb.matrix_basis = Matrix.Identity(4)
        if pb.name not in rotations:
            continue
        parent = pb.parent
        while parent and parent.name not in rotations:
            parent = parent.parent
        qparent = rotations[parent.name] if parent else Quaternion()
        qrest = pb.bone.matrix_local.to_quaternion()
        pb.rotation_mode = "QUATERNION"
        pb.rotation_quaternion = qrest.inverted() @ qparent.inverted() @ rotations[pb.name] @ qrest
    bpy.context.view_layer.update()
    deps = bpy.context.evaluated_depsgraph_get()
    skin = rig.children[0].evaluated_get(deps)
    matrix = skin.matrix_world.copy()
    ground = min((matrix @ v.co).z for v in skin.data.vertices)
    rig.location.z += location[2] - ground
    bpy.context.view_layer.update()
    return rig

"""Seeded, editable poses for the MakeHuman game_engine rig (Z up, facing -Y).

The root bone and armature transforms remain in place. Ground the evaluated
character as a whole after posing, especially for seated and lying postures.
"""

from math import cos, radians, sin, sqrt
from random import Random

from mathutils import Matrix, Quaternion, Vector


CIVILIAN_POSES = ("standing", "walking", "looking", "shading")
INJURY_REST_POSES = ("curled", "prone", "prone_reach")
POSES = ("signal", "guarded", "seated", "supine", "supine_reach", "kneeling") + CIVILIAN_POSES + INJURY_REST_POSES


def _side(s):
    return "_l" if s > 0 else "_r"


class _Pose:
    """Solve rotations in armature space without updating the scene per joint."""

    def __init__(self, rig, seed):
        self.bones = rig.pose.bones
        self.random = Random(seed)
        self.active = self.random.choice((-1, 1))
        self.transforms = {}
        for bone in self.bones:
            bone.matrix_basis = Matrix.Identity(4)

    def rest(self, key):
        return self.bones[key].bone.matrix_local

    def length(self, key):
        return self.bones[key].bone.length

    def frame(self, key):
        bone = self.bones[key]
        if not bone.parent:
            return self.rest(key)
        parent = bone.parent.name
        return self.posed(parent) @ self.rest(parent).inverted() @ self.rest(key)

    def posed(self, key):
        if key not in self.transforms:
            self.transforms[key] = self.frame(key)
        return self.transforms[key]

    def head(self, key):
        return self.posed(key).translation

    def rotate(self, key, turn):
        frame = self.frame(key)
        base = frame.to_quaternion()
        q = base.inverted() @ turn @ base
        self.bones[key].rotation_mode = 'QUATERNION'
        self.bones[key].rotation_quaternion = q
        self.transforms[key] = frame @ q.to_matrix().to_4x4()

    def turn(self, key, x=0, y=0, z=0):
        self.rotate(key, Quaternion((0, 0, 1), radians(z))
                    @ Quaternion((0, 1, 0), radians(y))
                    @ Quaternion((1, 0, 0), radians(x)))

    def aim(self, key, direction, roll=0):
        axis = self.frame(key).to_3x3().col[1]
        direction = Vector(direction).normalized()
        self.rotate(key, Quaternion(direction, radians(roll)) @ axis.rotation_difference(direction))

    def arm(self, side, upper, lower, hand, twist=(0, 0, 0)):
        for key, direction, roll in zip(("upperarm", "lowerarm", "hand"), (upper, lower, hand), twist):
            self.aim(key + _side(side), direction, side * roll)

    def standing(self, signal):
        s = self.active
        jitter = self.random.uniform
        width = jitter(.055, .14)
        step = jitter(.08, .18)
        for i in (-1, 1):
            suffix = _side(i)
            self.aim("thigh" + suffix, (i * width, -.07 + i * s * step, -1))
            self.aim("calf" + suffix, (i * width, .07 + i * s * step, -1))
            foot = "foot" + suffix
            # Keep both soles level even as the stride varies.
            yaw = Quaternion((0, 0, 1), radians(i * jitter(4, 16)))
            self.set_rotation(foot, yaw @ self.rest(foot).to_quaternion())
        if signal:
            self.turn("spine_03", y=s * jitter(1, 6))
            self.turn("neck_01", x=jitter(3, 13))
            self.turn("head", z=jitter(-21, 21))
            self.aim("clavicle" + _side(s), (s * .89, -.03, .36))
            self.arm(s, (s * jitter(.39, .75), -.19, .87), (-s * jitter(.0, .27), -.13, 1),
                     (-s * jitter(.03, .34), -.14, 1), (-18, -57, -5))
            self.arm(-s, (-s * .18, .12, -1), (-s * .02, jitter(-.5, -.24), -1), (s * .03, -.26, -1))
        else:
            self.turn("spine_02", y=s * jitter(3, 8))
            self.turn("spine_03", x=jitter(4, 9))
            self.turn("neck_01", x=jitter(-8, 4))
            self.turn("head", z=jitter(-26, 26))
            self.arm(s, (s * .18, -.45, -1), (-s, -.43, .47), (-s, .22, .25))
            self.arm(-s, (s * .09, -.24, -1), (s, -.77, -.22), (s, .23, .17))

    def shade(self, side):
        """Reach the brow with a two-segment arm, elbow out from the face."""
        suffix = _side(side)
        shoulder = self.head("upperarm" + suffix)
        target = self.head("head") + Vector((side * .84, -.98, .54)) * self.length("head")
        reach = target - shoulder
        axis = reach.normalized()
        upper = self.length("upperarm" + suffix)
        lower = self.length("lowerarm" + suffix)
        distance = min(upper + lower, max(abs(upper - lower), reach.length))
        along = (upper * upper - lower * lower + distance * distance) / (2 * distance)
        hint = Vector((side * .86, -.83, -.39))
        out = (hint - axis * hint.dot(axis)).normalized()
        elbow = shoulder + axis * along + out * sqrt(max(0, upper * upper - along * along))
        self.arm(side, elbow - shoulder, target - elbow, (-side, -.05, .14), (0, -45, -15))

    def civilian(self, name):
        s = self.active
        jitter = self.random.uniform
        walking = name == "walking"
        looking = name == "looking"
        width = jitter(.039, .115)
        stride = jitter(.34, .50)
        yaw = -s * jitter(10, 18) if looking else s * jitter(4, 9) if walking else jitter(-4, 4)
        lean = jitter(-3, 3)
        self.turn("spine_02", x=jitter(1, 5) if walking else 0, y=lean, z=yaw)
        self.turn("spine_03", z=yaw * .25)
        self.turn("neck_01", x=jitter(-5, 5), y=-lean * .63, z=-s * jitter(9, 17) if looking else 0)
        if name == "shading":
            self.turn("head", x=jitter(2, 6), z=jitter(-3, 3))
        else:
            self.turn("head", x=jitter(-8, 2), z=-s * jitter(15, 27) if looking else jitter(-16, 16))
        for i in (-1, 1):
            suffix = _side(i)
            pitch = 0
            if walking:
                front = i == s
                # Single support. One shoe is flat and the trailing leg
                # flexes at the knee, lifting the heel before swing.
                thigh = (i * .022, -stride if front else stride * .36, -1)
                shin = (i * .014, -stride * .34 if front else stride * 2.22, -1)
                pitch = 0 if front else 22 * stride + 83 * stride * stride
                upper = (i * .22, stride * (1.05 if front else -.50), -1)
                lower = (i * .055, stride * (.23 if front else -1.68), -1)
                hand = (-i * .08, lower[1] + .04, -1)
            else:
                thigh = (i * width, -.065 + i * s * .082, -1)
                shin = (i * width, .065 + i * s * .082, -1)
                upper = (i * jitter(.22, .31), jitter(.04, .15), -1)
                lower = (i * jitter(.0, .075), jitter(-.41, -.17), -1)
                hand = (-i * .12, lower[1] + .03, -1)
            self.aim("thigh" + suffix, thigh)
            self.aim("calf" + suffix, shin)
            foot = "foot" + suffix
            toe_out = jitter(1, 6) if walking else jitter(3, 14)
            self.set_rotation(foot, Quaternion((0, 0, 1), radians(i * toe_out))
                              @ Quaternion((1, 0, 0), radians(pitch))
                              @ self.rest(foot).to_quaternion())
            if name == "shading" and i == s:
                self.shade(i)
            else:
                self.arm(i, upper, lower, hand, (0, jitter(-10, 8), 0))

    def seated(self):
        s = self.active
        jitter = self.random.uniform
        self.turn("pelvis", x=-22)
        self.turn("spine_01", x=11)
        self.turn("spine_02", x=10)
        self.turn("spine_03", x=10, y=s * 4)
        self.turn("neck_01", x=jitter(-6, 6))
        self.turn("head", z=jitter(-19, 21))
        for i in (s, -s):
            suffix = _side(i)
            angle = radians(jitter(42, 49) if i == s else jitter(6, 13))
            hip = self.head("thigh" + suffix)
            self.aim("thigh" + suffix, (i * .14, -cos(angle), sin(angle)))
            knee = self.head("calf" + suffix)
            z = (hip.z - knee.z - (.050 if i == s else .057)) / self.length("calf" + suffix)
            z = max(-.99, z)
            self.aim("calf" + suffix, (i * .02, -sqrt(1 - z*z), z))
            self.aim("foot" + suffix, (i * .10, -1, -.35 if i == s else .99))
        # Rest the elbow over the raised leg rather than driving a fixed
        # angle through the knee of a shorter-torso character.
        self.arm(s, (s * .36, -1, -.31), (-s * .50, -1, -.21), (-s * .41, -1, -.84), (0, 23, 0))
        suffix = _side(s)
        elbow_height = self.head("calf" + suffix).z + .24 * self.length("thigh" + suffix)
        self.shift_end("upperarm" + suffix, "lowerarm" + suffix, elbow_height - self.head("lowerarm" + suffix).z)
        self.arm(-s, (-s * .32, -.38, -1), (s * .28, -1, -.18), (s * .19, -1, -.21), (0, 38, 0))

    def prone(self, extended):
        """Face down with the cheek turned clear of the floor."""
        s = self.active
        jitter = self.random.uniform
        # Keep the same +Y head direction as the supine variants.
        self.turn("pelvis", x=-90, y=180)
        self.turn("spine_02", y=s * jitter(-3, 4))
        self.turn("neck_01", y=s * jitter(31, 39))
        self.turn("head", y=s * jitter(29, 36))
        for i in (-1, 1):
            suffix = _side(i)
            spread = jitter(.08, .19) if i == s else jitter(.0, .09)
            self.aim("thigh" + suffix, (-i * spread, -1, -.11))
            self.aim("calf" + suffix, (-i * spread, -1, .12))
            self.aim("foot" + suffix, (-i * .62, -1, -.32))
        if extended:
            self.aim("clavicle" + _side(s), (-s, .23, -.07))
            self.arm(s, (-s * jitter(.39, .69), 1, -.25), (s * .22, 1, -.13),
                     (s * .33, 1, -.04), (10, -52, 0))
        else:
            self.arm(s, (-s, -.26, -.25), (s * .28, 1, -.11), (s * .52, 1, -.06), (0, -53, 0))
        self.arm(-s, (s * jitter(.30, .61), -1, -.23), (-s * .12, -1, -.15),
                 (-s * .14, -1, -.08), (0, 35, 0))

    def curled(self):
        """Side-lying with the lower arm folded in front of the face."""
        s = self.active
        jitter = self.random.uniform
        self.turn("pelvis", x=-90, y=s * 90)
        self.turn("spine_01", x=8, z=-s * 6)
        self.turn("spine_02", z=-s * jitter(6, 12))
        self.turn("spine_03", z=-s * 8, y=s * 5)
        self.turn("neck_01", x=-30, z=-s * 8)
        self.turn("head", x=-12, y=s * 4)
        bent = jitter(38, 51)
        for i in (s, -s):
            suffix = _side(i)
            lower = i == s
            flexion = radians(bent if lower else bent + jitter(6, 10))
            rise = -.07
            if not lower:
                # Rest the upper knee on the lower thigh, allowing for hip width.
                spacing = self.head("thigh" + suffix).z - self.head("calf" + _side(s)).z
                rise = .365 - spacing / self.length("thigh" + suffix)
            self.aim("thigh" + suffix, (s * sin(flexion), -cos(flexion), rise))
            fall = -.04
            if not lower:
                target = self.head("foot" + _side(s)).z + .69 * self.length("foot" + suffix)
                fall = (target - self.head("calf" + suffix).z) / self.length("calf" + suffix)
            self.aim("calf" + suffix, (-s * (.71 if lower else .58), -1, fall))
            self.aim("foot" + suffix, (s * .46, -1, 0))
        self.arm(s, (s, -.12, .03), (-s * .32, 1, -.06), (-s * .31, 1, .1))
        self.arm(-s, (s * .95, -1, -.34), (s * .45, .59, -1), (-s * .19, 1, -.1))

    def supine(self, extended=False):
        s = self.active
        jitter = self.random.uniform
        self.turn("pelvis", x=-90)
        self.turn("spine_03", x=-3)
        self.turn("neck_01", x=-9, y=s * jitter(15, 33))
        self.turn("head", x=-3, y=s * jitter(7, 18))
        for i in (s, -s):
            suffix = _side(i)
            spread = jitter(.03, .18)
            bend = jitter(.06, .15)
            self.aim("thigh" + suffix, (i * spread, -1, bend))
            hip = self.head("thigh" + suffix)
            knee = self.head("calf" + suffix)
            drop = .129 - self.length("foot" + suffix) * .53
            z = (hip.z - knee.z - drop) / self.length("calf" + suffix)
            self.aim("calf" + suffix, (i * spread, -sqrt(1 - z*z), z))
            self.aim("foot" + suffix, (i * .4, -.77, .85))
            if extended and i == s:
                # Abduct one shoulder and vary elbow flexion along the floor.
                self.arm(i, (i, jitter(-.55,-.16), -.17),
                         (i, jitter(-.08,.55), -.13), (i, jitter(-.16,.35), -.06),
                         (0,-52,0))
                continue
            reach = jitter(.7, 1.1) if i == s else jitter(.24, .46)
            self.arm(i, (i * reach, -1, -.19), (i * reach * .68, -1, -.19),
                     (i * reach * .6, -1, -.09), (0, -66, 0))

    def kneeling(self, look_down):
        s = self.active
        down = _side(-s)
        front = _side(s)
        self.turn("pelvis", x=5)
        self.turn("spine_02", x=8)
        self.turn("spine_03", x=6, y=s * 5)
        if look_down:
            # The trunk already leans forward by 19 degrees. Keep the gaze
            # near the forward axis when facing a companion on the ground.
            self.turn("neck_01", x=self.random.uniform(3, 9))
            self.turn("head", x=2, y=-s * 2, z=self.random.uniform(-6, 6))
        else:
            self.turn("neck_01", x=self.random.uniform(-18, -4))
            self.turn("head", z=self.random.uniform(-14, 22))
        self.aim("thigh" + down, (-s * .07, -.15, -1))
        self.aim("calf" + down, (-s * .04, 1, .315))
        self.aim("foot" + down, (-s * .08, .18, -1))
        drop = self.length("calf" + front) - self.length("thigh" + front)
        self.aim("thigh" + front, (s * .17, -1, drop / self.length("thigh" + front)))
        self.aim("calf" + front, (0, .08, -1))
        self.aim("foot" + front, (s * .12, -1, -.50))
        self.arm(s, (s * .34, -.15, -1), (-s * .38, -1, -.46), (-s * .09, -1, -.44), (0, 40, 0))
        self.arm(-s, (-s * .35, -.16, -1), (s, -.69, -.03), (s, .11, .10))

    def relax_hand(self, s, amount):
        suffix = _side(s)
        across = self.head("index_01" + suffix) - self.head("pinky_01" + suffix)
        for digit in ("index", "middle", "ring", "pinky"):
            factor = self.random.uniform(.85, 1.1)
            for i, tilt in enumerate((9, 21, 13), 1):
                self.rotate(f"{digit}_0{i}" + suffix,
                            Quaternion(across, radians(-s * tilt * factor * amount)))

    def set_rotation(self, key, rotation):
        self.rotate(key, rotation @ self.frame(key).to_quaternion().inverted())

    def shift_end(self, key, child, height):
        """Adjust a segment's pitch, preserving its length and its child's orientation."""
        if abs(height) < .0008:
            return
        old = self.posed(key).to_3x3().col[1]
        z = min(.995, max(-.995, old.z + height / self.length(key)))
        direction = Vector((old.x, old.y, 0)).normalized() * sqrt(1 - z * z)
        direction.z = z
        child_rotation = self.posed(child).to_quaternion()
        self.set_rotation(key, old.rotation_difference(direction) @ self.posed(key).to_quaternion())
        self.set_rotation(child, child_rotation)

    def rest_support(self, name, cloth, shoes, skin, hair):
        """Level the weight-bearing limb segments against the torso's support plane."""
        import numpy as np

        side = name == "curled"
        s = self.active
        hip = self.head("pelvis")
        # The low hip bears a side pose, while a prone body is usually
        # supported by the abdomen or chest.
        center, radius = (hip.y, .13) if side else (hip.y + .13, .24)
        seat = cloth[(np.abs(cloth[:, 1] - center) < radius) & (np.abs(cloth[:, 0]) < .15)]
        if not len(seat):
            return
        plane = float(seat[:, 2].min())

        def near(vertices, p, radius):
            return vertices[(vertices[:, 0]-p.x)**2 + (vertices[:, 1]-p.y)**2 < radius**2]

        def offset(region):
            return plane - float(region[:, 2].min()) if len(region) else 0.

        def settle(upper, lower, end, suffix, pivot, tip):
            # A pitch correction at the proximal joint carries the whole
            # distal segment. Compensate before placing its end on the floor.
            dz = max(-.145, min(.10, pivot))
            self.shift_end(upper + suffix, lower + suffix, dz)
            self.shift_end(lower + suffix, end + suffix, max(-.145, min(.10, tip - dz)))

        for i in ((s,) if side else (-1, 1)):
            suffix = _side(i)
            knee = self.head("calf" + suffix)
            foot = self.head("foot" + suffix)
            shoe = near(shoes, foot, .30) if side else shoes[shoes[:, 0] * i < 0]
            settle("thigh", "calf", "foot", suffix, offset(near(cloth, knee, .095)), offset(shoe))
            elbow = self.head("lowerarm" + suffix)
            wrist = self.head("hand" + suffix)
            fingers = self.head("middle_02" + suffix)
            distal = near(skin, wrist.lerp(fingers, .45), .14)
            settle("upperarm", "lowerarm", "hand", suffix,
                   offset(near(skin, elbow, .085)), offset(distal))

        neck = self.head("neck_01")
        head = self.head("head")
        crown = self.posed("head").to_3x3().col[1] * self.length("head")
        skull = near(hair if side and hair is not None else skin, head + crown * .46, .115)
        if len(skull):
            # A bent arm supports the cheek. Long sleeves provide thicker
            # padding than the bare wrist of a short-sleeved person.
            level = plane + .002
            if side:
                cuff = near(cloth, self.head("hand" + _side(s)), .12)
                level = plane + (.084 if len(cuff) else .061)
            yz = skull[:, 1:] - np.array((neck.y, neck.z))

            def error(step):
                pitch = radians(step)
                z = neck.z + (sin(pitch) * yz[:, 0] + cos(pitch) * yz[:, 1]).min()
                return abs(z - level) + .002 * abs(pitch)

            pitch = radians(min(range(-17 if side else -25, 12), key=error))
            self.set_rotation("neck_01", Quaternion((1, 0, 0), pitch)
                              @ self.posed("neck_01").to_quaternion())

    def support(self, rig, name):
        """Fit the support points to the actual outfit, hair and soles once, in rig space."""
        import bpy
        import numpy as np

        graph = bpy.context.evaluated_depsgraph_get()
        to_local = rig.matrix_world.inverted_safe()

        def points(ob):
            evaluated = ob.evaluated_get(graph)
            verts = evaluated.data.vertices
            coords = np.empty((len(verts), 3), dtype=np.float32)
            verts.foreach_get("co", coords.ravel())
            matrix = np.asarray(to_local @ evaluated.matrix_world, dtype=np.float32)
            return coords @ matrix[:3, :3].T + matrix[:3, 3]

        meshes = [ob for ob in rig.children if ob.type == "MESH"]
        shoes = next((ob for ob in meshes if ".shoes" in ob.name), None)
        suit = next((ob for ob in meshes if "suit" in ob.name), None)
        if shoes is None or suit is None:
            return
        footwear = points(shoes)
        cloth = points(suit)
        if not len(footwear) or not len(cloth):
            return
        if name in INJURY_REST_POSES:
            extra = {ob: points(ob) for ob in meshes if ob not in (suit, shoes)}
            hair = next((p for ob, p in extra.items()
                         if ob.get("MPFB_GEN_object_type") == "Hair" and len(p)), None)
            self.rest_support(name, cloth, footwear, np.concatenate([cloth, *extra.values()]), hair)
            return
        if name == "kneeling":
            knee = self.head("calf" + _side(-self.active))
            support = cloth[np.abs(cloth[:, 1] - knee.y) < .105]
        elif name == "seated":
            support = cloth[np.abs(cloth[:, 1] - self.head("pelvis").y) < .20]
        else:
            support = cloth[np.abs(cloth[:, 0]) < .23]
        if not len(support):
            return
        ground = float(support[:, 2].min())
        for i in (-1, 1):
            suffix = _side(i)
            sole = footwear[footwear[:, 0] * i > 0]
            if not len(sole):
                continue
            dz = ground - float(sole[:, 2].min())
            if name == "kneeling" and i == self.active:
                self.shift_end("thigh" + suffix, "calf" + suffix, dz)
                wrist_height = self.head("calf" + suffix).z + .285 * self.length("thigh" + suffix)
                self.shift_end("lowerarm" + suffix, "hand" + suffix,
                               wrist_height - self.head("hand" + suffix).z)
            else:
                self.shift_end("calf" + suffix, "foot" + suffix, dz)
        if name == "supine":
            # The back of the head (or tied hair) can be several cm above
            # the jacket if the neck stays in its upright rest posture.
            neck = self.head("neck_01")
            back = []
            surfaces = [cloth]
            for ob in meshes:
                if ob in (suit, shoes) or ".eye" in ob.name or "poly" in ob.name:
                    continue
                vertices = points(ob)
                surfaces.append(vertices)
                region = vertices[vertices[:, 1] > neck.y - .1]
                if len(region):
                    back.append(region[:, 1:])
            # The fingertips, hand or cuff may be the lowest part of each
            # arm, depending on wrist rotation and sleeve length.
            surfaces = np.concatenate(surfaces)
            for i in (-1, 1):
                suffix = _side(i)
                hand = self.head("hand" + suffix)
                selected = surfaces[(surfaces[:, 0] * i > .20)
                                    & (np.abs(surfaces[:, 1] - hand.y) < .17)]
                if len(selected):
                    dz = ground - float(selected[:, 2].min())
                    self.shift_end("lowerarm" + suffix, "hand" + suffix, max(-.065, min(.055, dz)))
            if back:
                # Select a small neck pitch using the actual moment arms of
                # the head vertices. A ponytail may lie behind the pivot.
                yz = np.concatenate(back) - np.array((neck.y, neck.z))
                scores = []
                for step in range(-14, 15):
                    pitch = radians(step)
                    level = neck.z + (sin(pitch) * yz[:, 0] + cos(pitch) * yz[:, 1]).min()
                    scores.append((abs(ground - level) + .002 * abs(pitch), pitch))
                angle = min(scores)[1]
                self.set_rotation("neck_01", Quaternion((1, 0, 0), angle)
                                  @ self.posed("neck_01").to_quaternion())


def pose(rig, name, seed, look_down=False):
    """Replace all pose-bone transforms and leave the armature object in place.

    For a kneeling companion, look_down pitches the gaze toward the ground.
    Call bpy.context.view_layer.update() before evaluating the character.
    """
    if name not in POSES:
        raise ValueError(f"Unknown MakeHuman pose {name!r}, expected one of {POSES}")
    p = _Pose(rig, seed)
    if name in CIVILIAN_POSES:
        p.civilian(name)
    elif name in ("signal", "guarded"):
        p.standing(name == "signal")
    elif name == "seated":
        p.seated()
    elif name == "curled":
        p.curled()
    elif name in ("prone", "prone_reach"):
        p.prone(extended=name == "prone_reach")
    elif name in ("supine","supine_reach"):
        p.supine(extended=name == "supine_reach")
        name = "supine"  # Both variants use the same head, hand and heel support solver.
    else:
        p.kneeling(look_down)
    for i in (-1, 1):
        if name in ("signal", "shading") and i == p.active:
            continue
        curl = p.random.uniform(.54, .95) if name in CIVILIAN_POSES else .9 if name in ("supine", "signal") else .19
        if name in INJURY_REST_POSES:
            curl = .12 if name == "prone_reach" and i == p.active else p.random.uniform(.35, .67)
        p.relax_hand(i, curl)
    if name in ("seated", "supine", "kneeling") + INJURY_REST_POSES:
        p.support(rig, name)

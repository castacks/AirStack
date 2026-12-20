"""Low-level metre-based geometry for the clothed survivor meshes."""

from collections import defaultdict
from math import cos, pi, sin

import bpy
from mathutils import Vector


def mix(a, b, t):
    t = max(0.0, min(1.0, t))
    if not t:
        return a
    if t == 1:
        return b
    t = t * t * (3 - 2 * t)
    return {a: 1 - t, b: t}


def linear_rgb(color):
    h = color.lstrip("#")

    def convert(c):
        v = int(c, 16) / 255
        return v / 12.92 if v < 0.04045 else ((v + 0.055) / 1.055) ** 2.4

    return tuple(convert(h[i : i + 2]) for i in (0, 2, 4)) + (1.0,)


class Geometry:
    def __init__(self, prefix):
        self.prefix = prefix
        self.verts, self.faces, self.weights, self.mats, self.smooth = [], [], [], [], []
        self.materials = {}
        self.slots = {}

    def material(self, key, srgb_hex_string, roughness=0.5, cloth=False, metallic=0.0):
        color = linear_rgb(srgb_hex_string)
        name = f"DW::{key}::{srgb_hex_string}::{roughness:g}::{metallic:g}"
        m = bpy.data.materials.get(name)
        if m is None:
            m = bpy.data.materials.new(name)
            m.use_nodes = True
            m.diffuse_color = color
            m.roughness = roughness
            m.metallic = metallic
            nt = m.node_tree
            bsdf = nt.nodes.get("Principled BSDF")
            bsdf.inputs["Base Color"].default_value = color
            bsdf.inputs["Roughness"].default_value = roughness
            bsdf.inputs["Metallic"].default_value = metallic
            if cloth:
                bsdf.inputs["Sheen Weight"].default_value = 0.17
                noise = nt.nodes.new("ShaderNodeTexNoise")
                noise.inputs["Scale"].default_value = 385
                noise.inputs["Detail"].default_value = 2
                coord = nt.nodes.new("ShaderNodeTexCoord")
                bump = nt.nodes.new("ShaderNodeBump")
                bump.inputs["Strength"].default_value = 0.26
                bump.inputs["Distance"].default_value = 0.00055
                nt.links.new(coord.outputs["Object"], noise.inputs["Vector"])
                nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
                nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
        self.materials[key] = m
        self.slots[key] = list(self.materials).index(key)
        return key

    def add(self, verts, faces, mat, weights="head", smooth=True):
        offset = len(self.verts)
        self.verts.extend(verts)
        self.weights.extend(weights if isinstance(weights, list) else [weights] * len(verts))
        self.faces.extend(tuple(offset + i for i in face) for face in faces)
        self.mats.extend([self.slots[mat]] * len(faces))
        self.smooth.extend([smooth] * len(faces))

    def loft(self, rows, mat, weights, reverse=False, caps=True, closed=True):
        n = len(rows[0])
        faces = []
        for i in range(len(rows) - 1):
            for j in range(n if closed else n - 1):
                a, b = i * n + j, i * n + ((j + 1) % n)
                faces.append((a, b, b + n, a + n))
        if caps:
            faces.extend([tuple(reversed(range(n))), tuple(range(n * (len(rows) - 1), n * len(rows)))])
        if reverse:
            faces = [tuple(reversed(f)) for f in faces]
        if isinstance(weights, list) and len(weights) == len(rows):
            weights = [w for w in weights for j in range(n)]
        self.add([p for row in rows for p in row], faces, mat, weights)

    def ball(self, center, radii_xyz, mat="skin", weights="head", segments=18, rings=10):
        x, y, z = center
        a, b, c = radii_xyz
        verts = [(x, y, z - c)]
        faces = []
        for i in range(1, rings):
            lat = pi * (i / rings - 0.5)
            for j in range(segments):
                t = 2 * pi * j / segments
                verts.append((x + a * cos(lat) * cos(t), y + b * cos(lat) * sin(t), z + c * sin(lat)))
                l = 1 + (i - 1) * segments + j
                r = 1 + (i - 1) * segments + (j + 1) % segments
                faces.append((0, r, l) if i == 1 else (l - segments, r - segments, r, l))
                if i == rings - 1:
                    faces.append((l, r, 1 + (rings - 1) * segments))
        verts.append((x, y, z + c))
        self.add(verts, faces, mat, weights)

    def pipe(self, points, radius_m, mat="hair", weights="head", segments=7):
        pts = list(map(Vector, points))
        v = None
        rows = []
        for i, p in enumerate(pts):
            axis = (pts[min(i + 1, len(pts) - 1)] - pts[max(0, i - 1)]).normalized()
            u = axis.orthogonal().normalized() if v is None else v.cross(axis).normalized()
            v = axis.cross(u).normalized()
            r = radius_m[i] if isinstance(radius_m, (list, tuple)) else radius_m
            rows.append(
                [
                    p + r * (u * cos(2 * pi * j / segments) + v * sin(2 * pi * j / segments))
                    for j in range(segments)
                ]
            )
        self.loft(rows, mat, weights)

    def build(self, rig):
        assert len(self.verts) == len(self.weights)
        mesh = bpy.data.meshes.new(self.prefix + " body")
        mesh.from_pydata(self.verts, [], self.faces)
        for m in self.materials.values():
            mesh.materials.append(m)
        mesh.polygons.foreach_set("material_index", self.mats)
        mesh.polygons.foreach_set("use_smooth", self.smooth)
        mesh.update()
        obj = bpy.data.objects.new(self.prefix + " clothes and body", mesh)
        rig.users_collection[0].objects.link(obj)
        obj.parent = rig
        groups = defaultdict(list)
        for i, w in enumerate(self.weights):
            for name, weight in ({w: 1} if isinstance(w, str) else w).items():
                assert name in rig.data.bones, name
                groups[name, round(weight, 5)].append(i)
        vgs = {name: obj.vertex_groups.new(name=name) for name in dict.fromkeys(k for k, t in groups)}
        for (name, w), indices in groups.items():
            vgs[name].add(indices, w, "REPLACE")
        mod = obj.modifiers.new("Skin", "ARMATURE")
        mod.object = rig
        mod.use_deform_preserve_volume = True
        return obj

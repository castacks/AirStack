"""Optional Residential pack furniture for assembled DisasterWorld scenes.

The shipped assets batch furniture with walls. Match the original item's
vertices before separating it. Never carve out a volume or modify a source
library. Each NVIDIA asset is imported once, with its original UVs and scale.
"""
from ast import literal_eval
from contextlib import contextmanager
from math import pi, isclose
from pathlib import Path
from random import Random
import re

import bpy
import bmesh
import numpy as np
from mathutils import Matrix
from pxr import Usd, UsdShade

import geo
import interiors
import suburb_homes
import suburb_multi
import fitout

if __package__:
    from .furniture_review import material
else:
    from furniture_review import material

FILES = {
    'chair': 'Furniture/FurnitureSets/Maplewood/Maplewood_Chair.usd',
    'sofa': 'Furniture/FurnitureSets/Maplewood/Maplewood_Sofa.usd',
    'end': 'Furniture/FurnitureSets/Appleseed/Appleseed_EndTable.usd',
    'lamp': 'Lighting/Table Lamps/BlackTableLamp.usd',
    'coffee': 'Furniture/CoffeeTables/Midtown.usd',
    'dining': 'Furniture/DiningSets/EastRural/EastRural_Chair.usd',
    'office': 'Furniture/Chairs/Chair_Desk.usd',
}


def _import(path):
    """Keep no loose USD roots, imported cameras, lights or world transforms."""
    if not path.is_file():
        return None
    stage = Usd.Stage.Open(str(path))
    params = {}
    for prim in stage.Traverse():
        if not prim.IsA(UsdShade.Shader):
            continue
        key = prim.GetParent().GetName()
        fields = {p.GetBaseName(): p.Get() for p in UsdShade.Shader(prim).GetInputs()}
        for name, val in fields.items():
            if name.endswith('_texture') and getattr(val, 'path', ''):
                if not (path.parent / val.path).is_file():
                    return None
        params[key] = fields
    if not params:
        return None
    before = set(bpy.data.objects)
    collection = None
    try:
        bpy.ops.wm.usd_import(filepath=str(path))
        bpy.context.view_layer.update()
        meshes = [o for o in bpy.data.objects if o not in before and o.type == 'MESH']
        if not meshes or any(not o.data.uv_layers or not o.material_slots or
                            any(s.name.split('.')[0] not in params for s in o.material_slots)
                            for o in meshes):
            return None
        mats = {k: material(path, fields, path.stem + ' ' + k) for k, fields in params.items()}
        collection = bpy.data.collections.new('Residential ' + path.stem)
        collection['dw_furniture'] = True
        for ob in meshes:
            for slot in ob.material_slots:
                slot.material = mats[slot.name.split('.')[0]]
            while len(ob.data.uv_layers) > 1:
                ob.data.uv_layers.remove(ob.data.uv_layers[-1])
            ob.data.uv_layers[0].name = 'st'
            ob['dw_furniture'] = ob.data['dw_furniture'] = True
            xf = ob.matrix_world.copy()
            ob.parent = None
            ob.matrix_world = xf
            for old in list(ob.users_collection):
                old.objects.unlink(ob)
            collection.objects.link(ob)
        return collection
    finally:
        for ob in list(bpy.data.objects):
            if ob not in before and (not collection or ob.name not in collection.objects):
                bpy.data.objects.remove(ob, do_unlink=True)


class Bank:
    def __init__(self, root):
        self.root = Path(root).expanduser().resolve()
        if (self.root / 'Assets/ArchVis/Residential').is_dir():
            self.root /= 'Assets/ArchVis/Residential'
        self.loaded = {}

    def get(self, key):
        if key not in self.loaded:
            try:
                self.loaded[key] = _import(self.root / FILES[key])
            except (RuntimeError, OSError, ValueError, KeyError) as exc:
                print(f'Using original {key} ({exc})')
                self.loaded[key] = None
        return self.loaded[key]


@contextmanager
def _capture():
    saved = geo.M, geo.cache, geo.warp, geo.tag
    geo.M, geo.cache, geo.warp, geo.tag = Matrix.Identity(4), {}, None, 'Furniture'
    try:
        yield
    finally:
        geo.M, geo.cache, geo.warp, geo.tag = saved


def _piece(func, *args):
    with geo.group('Signature'):
        func(*args)
    return np.asarray(geo.cache.pop(('Signature', False))[0], dtype=np.float32)


def _house(part, rng):
    """Detached and duplex houses share one level-room generator."""
    kind = part['kind']
    w, _, _, _, center, _, _, side = suburb_homes.plan(kind, part['seed'])
    front, z = part['setback_m'], suburb_homes.SILL
    with _capture(), geo.frame((center, front, z)):
        x = -side * w * .248
        # Set both rows of legs on the rug, clear of its back edge.
        if rng.random() < .78:
            yield _piece(suburb_homes._sofa, x, 'upholstery'), 'sofa', (center+x, front+3.34, z+.033), 0
        with geo.frame((x, 2.013, .019)):
            yield _piece(interiors.desk, 0, 0, 1.169, .78, .411, 'oak'), 'coffee', (center+x, front+2.013, z+.033), 0
        x = side * w * .241
        for s in (-1, 1):
            angle = (pi if s > 0 else 0) + s * .09
            yield _piece(suburb_homes._seat, x, s, 0), 'dining', (center+x, front+2.368+s*.813, z+.004), angle


def _unit(rng, raised):
    with _capture():
        if rng.random() < .8:
            # Shift the sofa back until its front feet clear the rug.
            # _room starts 12 mm above the structural slab. Only the ground
            # level has a 3 mm finish on top of that slab.
            floor = -.012 if raised else -.009
            yield _piece(suburb_multi._sofa, 'upholstery', 'white', False, None), 'sofa', (.28, 3.80, floor), 0
        yield _piece(suburb_multi._coffee, (.42, 2.1, .025), 0, 0), 'coffee', (.42, 2.1, .0165), 0


def _urban(usage, variant, rng):
    """Replay room randomness so each replacement has the actual chair angle."""
    from unittest.mock import patch
    result = []
    original_chair, original_sofa = interiors.chair, interiors.sofa

    def seat(x, y, ang=0, fallen=False):
        if fallen:
            return
        if usage == 'office' and geo.tag in ('East', 'West'):
            # Desk seat faces +X in the source file. Pull it out from the desk.
            key, yaw = 'office', ang - pi/2
            pos = (x, y-.22, .003)
        elif ((geo.tag == 'Rear rooms' and usage in ('flat','suite','office','hotel'))
              or (geo.tag == 'East' and usage in ('bakery','cafe','dining','books'))):
            key, yaw = 'dining', ang + pi
            pos = (x, y, .007)
        else:
            return
        if not geo.M.is_identity:
            return
        result.append((_piece(original_chair, x, y, ang), key, pos, yaw))

    def sofa(x, y, az=0, w=2.65, col=None):
        if geo.tag != 'East' or not geo.M.is_identity:
            return
        if isclose(w, 1.274) and isclose(y, -4.662):
            key, pos = 'chair', (x, y, .021)
        elif isclose(w, 3.737) and isclose(y, -.228) and rng.random() < .73:
            key, pos = 'sofa', (x, -.64, .021)
        else:
            return
        result.append((_piece(original_sofa, x, y, az, w, col), key, pos, az))

    # Only coordinate signatures are collected. No objects or lights are drawn.
    names = ('I', 'L', 'D', 'alternate', 'T', 'A', 'R', 'Q')
    saved = {name: getattr(interiors, name) for name in names if hasattr(interiors, name)}
    try:
        with _capture(), patch.object(interiors, 'chair', seat), patch.object(interiors, 'sofa', sofa):
            fitout.rooms(usage, variant, False, lighting=False)
    finally:
        for name in names:
            if name in saved:
                setattr(interiors, name, saved[name])
            else:
                vars(interiors).pop(name, None)
    return result


def _match(xyz, pattern):
    """Check complete, contiguous ordered vertices within 0.1 mm."""
    tol = .0001
    for start in np.flatnonzero(np.all(np.abs(xyz-pattern[0]) < tol, axis=1)):
        end = int(start) + len(pattern)
        if end <= len(xyz) and np.all(np.abs(xyz[start:end]-pattern)<tol):
            return range(int(start),end)
    return ()


def _cut(part, ob, indices):
    """Delete only matched islands, preserving other faces and their attributes."""
    bm = bmesh.new()
    try:
        bm.from_mesh(ob.data)
        bm.verts.ensure_lookup_table()
        selected = [bm.verts[i] for i in sorted(indices)]
        if any(edge.other_vert(v).index not in indices for v in selected for edge in v.link_edges):
            return False
        bmesh.ops.delete(bm, geom=selected, context='VERTS')
        clone = ob.copy()
        clone.data = ob.data.copy()
        bm.to_mesh(clone.data)
        clone.data.update()
        part.objects.unlink(ob)
        part.objects.link(clone)
        return True
    finally:
        bm.free()


def _furnish(part, patterns, bank, rng):
    """Inspect intact source meshes before importing any assets."""
    placed = []
    for ob in list(part.objects):
        if not patterns:
            break
        if ob.type != 'MESH' or ob.get('transparency') or not ob.matrix_basis.is_identity:
            continue
        coords = np.empty((len(ob.data.vertices), 3), np.float32)
        ob.data.vertices.foreach_get('co', coords.ravel())
        items, drop = [], set()
        for i, (pattern, key, pos, yaw) in enumerate(patterns):
            indices = _match(coords, pattern)
            if indices and drop.isdisjoint(indices) and bank.get(key):
                items.append(i)
                drop.update(indices)
        if drop and _cut(part, ob, drop):
            for i in reversed(items):
                placed.append(patterns.pop(i)[1:])
    replaced = len(placed)
    if sum(key == 'chair' for key, _, _ in placed) == 2 and bank.get('end'):
        placed.append(('end', (5.155, -4.67, .021), pi))
        if bank.get('lamp'):
            placed.append(('lamp', (5.169, -4.765, .65635), rng.uniform(-.91,-.48)))
    for key, pos, yaw in placed:
        asset = bank.get(key)
        ref = bpy.data.objects.new(asset.name, None)
        ref.instance_type = 'COLLECTION'
        ref.instance_collection = asset
        ref.empty_display_size = .04
        ref.location = pos
        ref.rotation_euler.z = yaw
        ref['dw_furniture'] = True
        ref['residential_asset'] = Path(FILES[key]).stem
        part.objects.link(ref)
    return replaced, len(placed)


def _room(part, seed, bank, raised):
    key = part.get('module', '')
    identity = key or re.sub(r'\.\d+$', '', part.name)
    rng = Random(f'furniture/{seed}/{identity}')
    if key.startswith("('rooms', "):
        signature = literal_eval(key)
        if len(signature) != 4 or signature[3] is not False:
            return None, (0,0)
        if signature[1] not in ('flat','suite','office','lobby','hotel','clinic','cafe','bakery','dining','books'):
            return None, (0,0)
        pieces = _urban(signature[1], signature[2], rng)
    elif re.match(r"Shared \('_room', \(\d+, False\)\)", part.name):
        pieces = list(_unit(rng, raised))
    else:
        return None, (0,0)
    if not pieces:
        return None, (0,0)
    copy = part.copy()
    counts = _furnish(copy, pieces, bank, rng)
    if not counts[0]:
        bpy.data.collections.remove(copy)
        return None, counts
    return copy, counts


def apply(residential, seed):
    """Return instance count including reused storeys. Safe to call twice."""
    scene = bpy.context.scene
    if scene.get('furniture_objects'):
        return scene['furniture_objects']
    if not residential:
        return 0
    bank = Bank(residential)
    if not any((bank.root / file).is_file() for file in FILES.values()):
        return 0
    rooms, lots = {}, {}
    n = removed = buildings = 0
    for ob in list(scene.objects):
        part = ob.instance_collection
        if not ob.get('asset_key') or not part or ob.get('collapsed'):
            continue
        # Disaster variants own any moved, burned, wet or destabilized contents.
        # Undamaged storeys of locally damaged blocks may still share an intact room.
        detached = part.get('kind') in suburb_homes.ENVELOPE
        flooded = ob.get('floor_depth_m',0.)
        if (ob.get('burnout') or ob.get('wind_structure')
                or detached and (ob.get('fire_scorched') or flooded > 0.
                                 or ob.get('wind_displaced') or part.get('wind_heavy'))):
            continue
        # A wet ground floor does not prevent a dry upper-floor replacement.
        # Broken panes can deposit glass or displace objects on their own floor.
        affected = frozenset(int(z / 3.6) for z in tuple(part.get('wind_points',()))[2::3])
        lot_key = (part, affected, flooded)
        if lot_key not in lots:
            variant = None
            count = changed = 0
            if (detached and part.get('grade', 2) < 2 and 'setback_m' in part and 'seed' in part):
                variant = part.copy()
                rng = Random(f"furniture/{seed}/{part['kind']}/{part['seed']}")
                changed, count = _furnish(variant, list(_house(part, rng)), bank, rng)
                if not count:
                    bpy.data.collections.remove(variant)
                    variant = None
            elif not detached:
                for sub in list(part.objects):
                    mod = sub.instance_collection
                    if not mod:
                        continue
                    if mod.name.startswith(('Fire module ', 'Wind contents ')):
                        continue
                    if flooded > 0. and sub.location.z < flooded + .5:
                        continue
                    if round(sub.location.z / 3.6) in affected:
                        continue
                    raised = mod.name.startswith("Shared ('_room',") and sub.location.z > 1.
                    room_key = (mod, raised)
                    if room_key not in rooms:
                        rooms[room_key] = _room(mod, seed, bank, raised)
                    replacement, (old, new) = rooms[room_key]
                    if replacement:
                        if variant is None:
                            variant = part.copy()
                        child = sub.copy()
                        child.instance_collection = replacement
                        variant.objects.unlink(sub)
                        variant.objects.link(child)
                        changed += old
                        count += new
            lots[lot_key] = variant, changed, count
        replacement, old, new = lots[lot_key]
        if replacement:
            ob.instance_collection = replacement
            buildings += 1
            removed += old
            n += new
    scene['furniture_objects'] = n
    scene['furniture_replacements'] = removed
    scene['furniture_buildings'] = buildings
    print('Residential furniture:', n, 'instances in', buildings, 'buildings,', removed, 'originals replaced')
    return n

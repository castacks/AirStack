"""Blender geometry checks. Run from citykit using

blender -b --factory-startup --python-exit-code 1 -P verify_damage.py
"""
from pathlib import Path
from random import Random
import sys
from unittest.mock import patch

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent)]

import geo
import interiors
import suburb_homes
from mathutils import Matrix


def vertices(draw):
    """Inspect real room-local geometry before batching it into Blender meshes."""
    geo.M = Matrix.Identity(4)
    geo.cache = {}
    with patch.object(interiors, 'light', return_value=None):
        draw()
    return [tuple(round(v, 5) for v in p) for points, *_ in geo.cache.values() for p in points]


def mounts(points, ceiling):
    anchors = sorted(p for p in points if p[2] >= ceiling - .002)
    assert anchors and max(p[2] for p in points) <= ceiling + .002
    return anchors


def check_rooms():
    for program in range(8):
        for floor in range(2):
            interiors.I, interiors.L = program, floor
            interiors.D = False
            before = vertices(interiors.fixtures)
            interiors.D = True
            for seed in range(5):
                def draw():
                    interiors.fixtures(Random(seed))
                after = vertices(draw)
                assert mounts(before, 3.343) == mounts(after, 3.343)
                assert after == vertices(draw)
                # Interior fallout must never add a new ceiling-mounted object.
                interiors.alternate = bool(seed % 2)
                interiors.R, interiors.Q = Random(seed), Random(seed + 1)
                debris = vertices(interiors.earthquake)
                assert max(p[2] for p in debris) < 3.30
    for ceiling in (3.45, 3.53, 3.62, 4.22, 4.90):
        for fitting, args in ((interiors.pendant, (2.18, 'steel', 'warm')),
                              (interiors.strip_light, (1.27, .57, .083, 'cool'))):
            rest = vertices(lambda: fitting(0, 0, ceiling, *args))
            tilted = vertices(lambda: fitting(0, 0, ceiling, *args, .52))
            assert rest != tilted
            assert mounts(rest, ceiling) == mounts(tilted, ceiling)


def check_garages():
    for seed in range(24):
        for width in (3.84, 5.34, 6.04):
            def draw():
                suburb_homes.garage(width, 7.9, 'brick2', 'white', 'slate', Random(seed),
                                    True, False, Random(seed+1))
            vertices(draw)
            # The projecting fascia can overhang. Exposed wood cannot pass
            # through the front plane of a standing garage.
            framing = [pts[i] for pts, faces, indices, slots in geo.cache.values()
                       if 'oak' in slots for face, material in zip(faces, indices)
                       if material == slots['oak'] for i in face]
            assert framing and min(p.y for p in framing) > 0, (seed, width)
            assert max(p.z for p in framing) < 3.10, (seed, width)


def check_upper_floor_fire():
    """A batched wall has a ground-level origin even at an upstairs window."""
    import bpy
    import fire_assets

    base = bpy.data.collections.new('School facade')

    def panels(name, y, heights):
        mesh = bpy.data.meshes.new(name)
        points = [(x, y, z + dz) for z in heights
                  for x, dz in ((-1, 0), (1, 0), (1, 1), (-1, 1))]
        mesh.from_pydata(points, [], [tuple(range(i, i+4)) for i in range(0, len(points), 4)])
        mesh.materials.append(geo.getmat('#886655'))
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        base.objects.link(obj)
        return obj

    panels('Window', 0, [5.3])['transparency'] = True
    wall = panels('Wall', 1, [0, 5.3])
    site = dict(id='school', lot={}, grade=1, yaw=0,
                fire_damage=dict(seed='school', strength=.54, direction=0, local_focus=(0, 0)))
    result = fire_assets.variant(base, site)
    assert result['fire_scorched'] == 1
    changed = next(obj for obj in result.objects if not obj.get('transparency'))
    assert changed.data.polygons[0].material_index == 0
    assert changed.data.polygons[1].material_index != 0
    assert all(f.material_index == 0 for f in wall.data.polygons)


if __name__ == '__main__':
    check_rooms()
    check_garages()
    check_upper_floor_fire()
    print('VERIFIED ceiling mounts, seeded poses, room debris, garage framing and upper-floor fire')

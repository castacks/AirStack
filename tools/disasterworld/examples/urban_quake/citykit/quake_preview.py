"""Render local JPEG views at the recorded survivor observations.

blender -b --factory-startup -t 4 --python-exit-code 1 -P quake_preview.py -- \
    populated.blend --out /tmp/quake-review [--ids S0001 S0008]

The source blend stays on disk unchanged. The temporary Cycles scene keeps
the full line of sight, including glazing, occluders and nearby survivors.
Cropping distant instances can change distant shadows and reflections.
"""
import argparse
import json
from pathlib import Path
import re
import sys

import bpy
from mathutils import Vector


def arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('blend', type=Path)
    parser.add_argument('--manifest', type=Path, help='Override the .survivors.json linked by the scene')
    parser.add_argument('--out', required=True, type=Path, help='Directory for review JPEGs')
    parser.add_argument('--ids', nargs='+', help='Explicit survivor IDs, in order, overriding --limit')
    parser.add_argument('--limit', default=8, type=int, help='Number of representative views')
    parser.add_argument('--size', default=512, type=int, help='Square image size in pixels')
    parser.add_argument('--samples', default=8, type=int, help='Cycles samples per pixel')
    parser.add_argument('--radius', default=12., type=float, help='Metres of context around the sightline')
    parser.add_argument('--span', type=float, help='Optional frame width at the subject, in metres')
    parser.add_argument('--exposure-ev', type=int, default=0, choices=range(-6, 7),
                        help='Review camera offset in stops. The source scene stays unchanged.')
    args = parser.parse_args(argv)
    if min(args.limit, args.samples) < 1 or args.size < 16 or not args.radius >= 2:
        parser.error('Use positive limit and samples, size >= 16 px and radius >= 2 m')
    if args.span is not None and not args.span > 0:
        parser.error('Use a positive frame width')
    return args


def tags(row):
    """Use actual labels only. A clear room view is not evidence of a breach."""
    zone = row['zone']
    labels = (zone, row['context'], row['pose'])
    result = {zone, row.get('visibility', 'direct')}
    if (row.get('visible_part') or '').endswith(('_arm', '_leg', '_hand', '_foot')):
        result.add('limb')
        if row.get('visible_fraction', 1.) < .2:
            result.add('arm_trace' if row['visible_part'].endswith(('_arm','_hand')) else 'leg_trace')
    if row.get('embedded'):
        result.add('rubble_embedded')
    if row['pose'].startswith(('supine', 'prone', 'lying')):
        result.add('lying')
    for label in ('breach', 'fallen'):
        if any(label in key for key in labels):
            result.add(label)
    if row['floor'] > 1:
        result.add('upper')
    if row['floor'] == 1:
        result.add('first')
    return result


def choose(rows, ids, limit):
    pool = {r['id']: r for r in rows}
    if len(pool) != len(rows):
        raise ValueError('Duplicate survivor IDs in the manifest')
    if ids:
        missing = sorted(set(ids) - pool.keys())
        if missing:
            raise ValueError(f'Unknown survivor IDs {missing}')
        return [pool[key] for key in dict.fromkeys(ids)]
    labels = {uid: tags(row) for uid, row in pool.items()}
    chosen, seen = [], set()
    dimensions = ('floor', 'zone', 'pose', 'site', 'building_kind')
    used = {k: set() for k in dimensions}
    priorities = ('arm_trace', 'leg_trace', 'limb', 'rubble_embedded', 'breach', 'fallen', 'through_glass',
                  'upper', 'first', 'collapse_void', 'rubble_surface', 'rubble_void',
                  'collapse_edge', 'lying', 'partial', 'direct')
    while pool and len(chosen) < limit:
        goal = next((tag for tag in priorities if tag not in seen
                     and any(tag in labels[uid] for uid in pool)), None)
        eligible = (r for uid, r in pool.items() if not goal or goal in labels[uid])

        def score(row):
            novelty = sum(row.get(k) not in used[k] for k in dimensions)
            if goal in ('arm_trace','leg_trace'):
                # The landmark is a witness, not a guarantee of limb-only exposure.
                # Prefer a coherent patch with both head and chest blocked.
                return (row.get('occluded_part') == 'head_and_chest',
                        row['connected_samples']/max(row['visible_samples'],1) >= .9,
                        -row['visible_fraction'],novelty,row['id'])
            return (novelty, row['floor'], -abs(row.get('visible_fraction', .5)-.3), row['id'])

        row = max(eligible, key=score)
        chosen.append(row)
        del pool[row['id']]
        seen.update(labels[row['id']])
        for key in dimensions:
            used[key].add(row.get(key))
    return chosen


def local_objects(graph, rows, radius):
    """Traverse nested instances once. Bounds include both endpoints of each ray."""
    def region(row):
        points = [row[k] for k in ('position', 'observation', 'head', 'chest')]
        points.extend(row.get('visible_points', ()))
        return tuple((min(axis)-radius, max(axis)+radius) for axis in zip(*points))

    regions = [region(r) for r in rows]
    frames = [[] for _ in rows]
    for inst in graph.object_instances:
        ob = inst.object
        if ob.hide_render or ob.type not in ('MESH', 'LIGHT'):
            continue
        transform = inst.matrix_world.copy()
        source = ob.original, transform
        if ob.type == 'LIGHT':
            if ob.data.type == 'SUN':
                for frame in frames:
                    frame.append(source)
                continue
            lo = hi = transform.translation
        else:
            if not ob.data.polygons:
                continue
            axes = list(zip(*(transform @ Vector(p) for p in ob.bound_box)))
            lo, hi = tuple(map(min, axes)), tuple(map(max, axes))
        for region_box, frame in zip(regions, frames):
            if all(a <= end and b >= start for a,b,(start,end) in zip(lo,hi,region_box)):
                frame.append(source)
    return frames


def review_scene(source, args):
    scene = bpy.data.scenes.new('Survivor observation review')
    scene.world = source.world
    scene.render.engine = 'CYCLES'
    scene.render.resolution_x = scene.render.resolution_y = args.size
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = 'JPEG'
    scene.render.image_settings.quality = 90
    scene.cycles.device = 'CPU'
    scene.cycles.samples = args.samples
    scene.cycles.max_bounces = 4
    scene.cycles.diffuse_bounces = 2
    scene.cycles.glossy_bounces = 1
    scene.cycles.transparent_max_bounces = 12
    scene.cycles.sample_clamp_indirect = 3
    scene.cycles.use_denoising = True
    scene.view_settings.view_transform = source.view_settings.view_transform
    scene.view_settings.look = source.view_settings.look
    scene.view_settings.exposure = source.view_settings.exposure + args.exposure_ev
    camera = bpy.data.objects.new('Recorded observer', bpy.data.cameras.new('Review lens'))
    scene.collection.objects.link(camera)
    camera.data.clip_start = .005
    camera.data.clip_end = 180.
    scene.camera = camera
    bpy.context.window.scene = scene
    return scene


def render(scene, row, objects, args):
    # Reuse original mesh and material data, flattening instance transforms
    # without editing the source hierarchy or the survivor's evaluated pose.
    clones, corners = [], []
    for ob, transform in objects:
        if ob.parent and ob.parent.get('survivor_id') == row['id'] and ob.type == 'MESH':
            corners.extend(transform @ Vector(p) for p in ob.bound_box)
        copy = ob.copy()
        copy.parent = None
        copy.animation_data_clear()
        copy.constraints.clear()
        copy.matrix_world = transform
        scene.collection.objects.link(copy)
        clones.append(copy)
    if not corners:
        raise ValueError(f"No renderable body for {row['id']}")
    middle = Vector(tuple((min(axis)+max(axis))*.5 for axis in zip(*corners)))
    eye = Vector(row['observation'])
    patch = row.get('visible_points')
    # Keep a small exposed limb near frame centre. Do not move the camera
    # around foreground geometry even when the recorded view is poor.
    target = middle.lerp(Vector(patch[0]), .85) if patch else middle.lerp(Vector(row['chest']), .25)
    width = args.span or (1.85 if patch else 2.9)
    camera = scene.camera
    camera.location = eye
    camera.rotation_euler = (target-eye).to_track_quat('-Z', 'Y').to_euler()
    camera.data.lens = camera.data.sensor_width * (target-eye).length / width
    name = '-'.join((args.blend.stem[:90], row['id'], row['zone'], f"f{row['floor']}",
                     row.get('visibility', 'direct'), row.get('visible_part') or '')).rstrip('-')
    if args.exposure_ev:
        name += f'_ev{args.exposure_ev}'
    path = args.out.resolve() / (re.sub(r'[^A-Za-z0-9_.-]+', '_', name)+'.jpg')
    scene.render.filepath = str(path)
    print('PREVIEW', row['id'], row['site'], row['pose'], row.get('visible_fraction'),
          len(clones), 'objects', path, flush=True)
    bpy.ops.render.render(write_still=True)
    bpy.data.batch_remove(ids=clones)


def main(args):
    path = args.blend.resolve(strict=True)
    if bpy.data.filepath != str(path):
        bpy.ops.wm.open_mainfile(filepath=str(path), use_scripts=False)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from quake_people import check_texture_paths
    check_texture_paths()
    source = bpy.context.scene
    manifest = args.manifest or path.with_name(source.get('survivor_manifest', path.stem+'.survivors.json'))
    data = json.loads(manifest.read_text())
    if ('survivor_seed' in source and str(source['survivor_seed']) != str(data['seed'])
            or 'manifest' in source and source['manifest'] != data['world']):
        raise ValueError('Wrong world or survivor seed for the loaded scene')
    rows = choose(data['survivors'], args.ids, args.limit)
    if not rows:
        raise ValueError('The supplied scene has no survivors to preview')
    parents = {ob['survivor_id']: ob for ob in source.objects if 'survivor_id' in ob}
    for row in rows:
        parent = parents.get(row['id'])
        if not parent or (parent.matrix_world.translation-Vector(row['position'])).length > .002:
            raise ValueError(f"Scene does not match the saved position of {row['id']}")
    frames = local_objects(bpy.context.evaluated_depsgraph_get(), rows, args.radius)
    args.out.mkdir(parents=True, exist_ok=True)
    scene = review_scene(source, args)
    for row, objects in zip(rows, frames):
        render(scene, row, objects, args)


if __name__ == '__main__':
    main(arguments(sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []))

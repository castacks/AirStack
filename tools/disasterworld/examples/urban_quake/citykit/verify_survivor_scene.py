"""Read-only verification after saving and reopening a populated scene.

blender -b --factory-startup -t 2 --python-exit-code 1 -P verify_survivor_scene.py -- /path/to/world.blend

Keep both the world plan and .survivors.json beside the .blend. Check the
recorded witnesses without generating new placements or loading the rig library.
Rebuild the posed mesh tree for each partial view, including the collision
and overhead panel tests for trapped people. Other people use conservative
enclosing spheres for mutual occlusion and separation. No global pathfinding.
"""
from collections import Counter, defaultdict
import json
from math import ceil, cos, floor, isfinite, sin
from pathlib import Path
import sys
from types import SimpleNamespace

import bpy
from mathutils import Quaternion, Vector
from mathutils.bvhtree import BVHTree
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(1, str(Path(__file__).resolve().parent.parent))
from survivors import access, bank, breach, collapse_search as pile, contact, exposure, placement, flood_rescue


def require(condition, message):
    if not condition:
        raise ValueError(message)


def index(items, key):
    result = {}
    for obj in items:
        uid = obj[key]
        require(uid and uid not in result, f'Missing or duplicate {key} {uid!r}')
        result[uid] = obj
    return result


def check_proposals(path, data):
    plan = json.loads(path.read_text())
    population = plan['population']
    from survivors import custom
    if population['model']==custom.MODEL:
        for key in ('survivor_count','requested','auto_target','count','shortfall','status','embedded','glass'):
            require(population[key]==data[key], f'Wrong custom {key}')
        expected = data['auto_target'] if data['survivor_count']=='auto' else data['survivor_count']
        require(len(data['survivors'])==data['count'] and data['shortfall']>=0 and
                data['count']+data['shortfall']==data['requested']==expected and
                data['status']==('shortfall' if data['shortfall'] else 'complete'),
                'Missing custom target accounting')
        sites=index(data['sites'],'site')
        require(all(s['placed']<=s['occupants'] for s in sites.values()), 'Occupancy exceeded')
        for r in data['survivors']:
            site=sites[r['site']]
            require(r['alive'] and r['injured'] and site['state']!='intact'
                    and site.get('search_weight',site.get('base_rate',0))*data['scale']>0, 'Unaffected or nonliving person')
            require((data['glass'] or r['visibility']!='through_glass')
                    and (data['embedded'] or not r['embedded']), 'Custom observation filter violated')
    if population['model'] in ('disasterworld.quake-search/1','disasterworld.hazard-search/1'):
        cache=json.loads(path.with_name(population['bank']).read_text())
        require(cache['world_key']==population['world_key'], 'Wrong bank')
        if population['model']=='disasterworld.hazard-search/1':
            require(cache['disaster']==plan['disaster'] and cache['schema']==bank.HAZARD_SCHEMA,
                    'Benchmark disaster and bank differ')
            require(cache['sampling_key']==bank.fingerprint({k:v for k,v in plan.items() if k!='population'}),
                    'Wrong source plan')
            for r in data['survivors']:
                host=cache['sites'][r['site']]
                require(host['state']!='intact' and host['occupants']>0 and
                        (not r['floor'] or host['eligible_load'][r['floor']-1]>0),
                        'Unaffected site or lost, unoccupied or flooded floor')
        replay=bank.draw(cache,population['seed'],population['limit'],
                         glass=population['glass'],embedded=population['embedded'])
        require(replay==data['survivors'], 'Cast differs from seeded bank selection')
        require(len(replay)+data['shortfall']==population['requested'], 'Missing target accounting')
        require(all(r['alive'] and r['injured'] and cache['sites'][r['site']]['mass']>0
                    for r in replay), 'Unaffected or nonliving person')
    for key in ('seed', 'model', 'period', 'scale', 'acute', 'limit'):
        require(population.get(key) == data.get(key), f'Plan and survivor manifest differ on {key}')
    for key, value in population['totals'].items():
        require(value == data['totals'][key], f'Plan and saved totals differ on {key}')
    planned_sites = index(population['sites'], 'site')
    saved_sites = index(data['sites'], 'site')
    require(planned_sites.keys() == saved_sites.keys(), 'Plan and saved sites differ')
    for uid, original in planned_sites.items():
        require(all(saved_sites[uid].get(k) == v for k,v in original.items()),
                f'{uid} planned occupancy or injury data changed')
    buildings = index(plan['buildings'], 'id')
    proposals = {(q['site'], q['case']): q for q in population['cases']}
    require(len(proposals) == len(population['cases']) == data['totals']['proposed'],
            'Duplicate or missing injury proposal')
    for row in data['survivors'] + data['rejected_cases']:
        case = row['site'], row['case']
        q = proposals.pop(case, None)
        require(q and all(q[k] == row[k] for k in ('zone', 'floor')), f'{case} wrong proposal')
        if row['zone'] == 'rubble_void':
            require(buildings[row['site']].get('collapse') and row['floor'] == 0,
                    f'{case} rubble case without a matching collapse')
        if 'id' not in row:
            continue
        uid = row['id']
        if row['zone'] == 'rubble_void':
            require(q['frontage'] == row.get('frontage') and
                    row['rubble_id'] == f"{row['site']}/apron/{q['frontage']:.6f}",
                    f'{uid} wrong collapse bay')
        require(q['pose'] == row['pose'] and q['pose_seed'] == row['pose_seed'],
                f'{uid} pose differs from original proposal {case}')
        b = placement._site(buildings[row['site']], q, population['seed'])
        unit = b.get('_unit') if row['zone'] not in ('debris_edge','vehicle_exit',*flood_rescue.ZONES) else None
        require(row.get('unit') == unit, f'{uid} expected unit {unit}')
        if row['floor']:
            x, y, _ = Vector(row['position']) - Vector(b['origin'])
            c, s = cos(b['yaw']), sin(b['yaw'])
            x0, x1, y0, y1 = b['_bounds']
            require(x0 <= c*x+s*y <= x1 and y0 <= c*y-s*x <= y1,
                    f'{uid} outside assigned building or unit {unit}')
    # Discard plan geometry before constructing a scene index.
    return {k: b['origin'][2]+b['height'] for k, b in buildings.items()}


def inventory(scene, data):
    rows = data['survivors']
    people = index((o for o in scene.objects if 'survivor_id' in o), 'survivor_id')
    sites = index((o for o in scene.objects if o.get('asset_key')), 'id')
    require(people.keys() == index(rows, 'id').keys(), 'Scene and manifest survivor IDs differ')
    require(sites.keys() == index(data['sites'], 'site').keys(), 'Site IDs differ')
    floats = index((o for o in scene.objects if 'survivor_float' in o),'survivor_float')
    require(set(floats)=={r['id'] for r in rows if r['zone']=='flood_float'}, 'Unpaired flotation aid')
    for uid,device in floats.items():
        require(device.type=='MESH' and not device.hide_render and
                all((a-b).length < .0005 for a,b in zip(people[uid].matrix_world, device.matrix_world)),
                f'{uid} detached float')
    total = data['totals']
    require(len(rows) == scene['survivor_count'] == total['placed'], 'Placed count differs')
    require(scene['estimated_present'] == total['occupants'] and
            scene['sampled_injured'] == total['injured'], 'Population counts differ')
    require(Counter(row['access'] for row in rows) == data['access_counts'], 'Access counts differ')
    if 'visibility_counts' in data or 'partial_survivors' in scene:
        counts = Counter(r['visibility'] for r in rows)
        under_cover = sum(r['zone'] == 'rubble_void' for r in rows)
        require(counts == data['visibility_counts'] and counts['partial'] == scene['partial_survivors']
                and counts['through_glass'] == scene.get('window_survivors',0)
                and under_cover == scene['rubble_survivors'] == data['rubble_survivors'],
                'Visibility counts differ')
        panels = index((o for o in scene.objects if o.get('rubble_site')), 'rubble_id')
        require(len(panels) == scene.get('collapse_fragments', 0), 'Collapse fragment count differs')
    rejected = data['rejected_cases']
    placed_by_site = Counter(r['site'] for r in rows)
    rejected_by_site = Counter(r['site'] for r in rejected)
    cases = {(r['site'], r['case']) for r in rows + rejected}
    require(len(cases) == len(rows) + len(rejected) == total['proposed'], 'Case ledger mismatch')
    for site in data['sites']:
        uid = site['site']
        require(site['placed'] == placed_by_site[uid] and
                site['geometry_rejected'] == rejected_by_site[uid] and
                site['proposed'] == site['placed'] + site['geometry_rejected'] and
                site['injured'] == site['proposed'] + site['excluded'] + site['capped'],
                f'{uid} inconsistent counts')
    for key in ('occupants', 'injured', 'excluded', 'capped', 'proposed', 'geometry_rejected', 'placed'):
        require(sum(s[key] for s in data['sites']) == total[key], f'Inconsistent {key} total')
    parts = defaultdict(list)
    for obj in scene.objects:
        if obj.parent and 'survivor_id' in obj.parent:
            parts[obj.parent['survivor_id']].append(obj)
    return people, parts, sites


def cells(x0, x1, y0, y1):
    return (range(floor(a / contact.STEP), floor(b / contact.STEP) + 1)
            for a, b in ((x0, x1), (y0, y1)))


def scene_queries(graph, rows):
    # Only keep geometry near the recorded rays, paths and footprints. Use
    # actual instance bounds since a shared object can span many grid cells.
    active = set()
    for row in rows:
        points = [row[k] for k in ('position', 'observation', 'head', 'chest')] + row['approach']
        points.extend(row.get('visible_points', ()))
        x, y, _ = zip(*points)
        pad = max(1., row['radius'] + .25)
        xs, ys = cells(min(x)-pad, max(x)+pad, min(y)-pad, max(y)+pad)
        active.update((i, j) for i in xs for j in ys)

    def geometry():
        for item in graph.object_instances:
            ob = item.object
            if (ob.type != 'MESH' or ob.hide_render or ob.get('volume_envelope')
                    or (ob.parent and 'survivor_id' in ob.parent) or not ob.data.polygons):
                continue
            matrix = item.matrix_world
            x, y, _ = zip(*(matrix @ Vector(corner) for corner in ob.bound_box))
            xs, ys = cells(min(x), max(x), min(y), max(y))
            if len(xs)*len(ys) <= 400 and not any((i, j) in active for i in xs for j in ys):
                continue
            yield item

    # World consumes its iterator once. Mesh BVHs subsequently need the
    # actual dependency graph, not the filtered iterator.
    world = contact.World(SimpleNamespace(object_instances=geometry()))
    world.graph = graph

    def water(x, y):
        return flood_rescue.water_level(world,x,y)

    return world, water


def read_body(parent, meshes, row):
    uid = row['id']
    require(parent.type == 'EMPTY' and meshes and not parent.hide_render, f'{uid} missing body')
    for key in ('pose', 'character', 'context', 'site', 'floor', 'support', 'pose_seed',
                'injured', 'access', 'zone', 'case'):
        require(parent[key] == row[key], f'{uid} wrong {key}')
    require(parent.get('unit') == row.get('unit'), f'{uid} wrong unit')
    require(parent.get('seismic_opening') == row.get('seismic_opening'),
            f'{uid} wrong seismic opening')
    # Older /2 scenes recorded four unobstructed upper-body rays only.
    visibility = row.get('visibility', 'direct')
    require(visibility in ('direct', 'partial', 'through_glass') and parent.get('visibility', 'direct') == visibility,
            f'{uid} wrong visibility')
    partial = visibility == 'partial'
    if 'dust_slots' in parent:
        from survivors.quake_dust import LOAD
        slots = [slot for mesh in meshes for slot in mesh.material_slots
                 if slot.material and slot.material.get('dw_dust')]
        require(len(slots)==parent['dust_slots'] and bool(slots)==(row['zone'] in LOAD)
                and all(s.link=='OBJECT' for s in slots), f'{uid} wrong dust assignment')
    if 'location' in row:
        require(all(parent.get(k)==row[k] for k in ('alive','location','exposure_class','candidate','embedded')),
                f'{uid} incorrect bank metadata')
        require(row['embedded']==(row['zone']=='rubble_embedded'), f'{uid} wrong embedding label')
    if partial:
        require(row.get('visible_part') and parent.get('visible_part') == row['visible_part'] and
                parent.get('occluded_part') == row.get('occluded_part') and
                row.get('visible_points') and len(row['visible_points']) == row['sight_rays'],
                f'{uid} missing or inconsistent partial view')
    trapped = row['zone'] == 'rubble_void'
    require((row['context'] == 'rubble_void') == trapped, f'{uid} wrong rubble context')
    if trapped:
        require(partial and row.get('rubble_id') and parent.get('rubble_id') == row['rubble_id'],
                f'{uid} missing partial view or overhead panel ID')
    require(row['injured'] and (row['context'] == 'inside') == (row['floor'] > 0),
            f'{uid} injury or floor mismatch')
    matrix = parent.matrix_world.copy()
    expected = Quaternion(row['rotation_wxyz']).to_matrix().to_4x4()
    expected.translation = Vector(row['position'])
    require(all((a-b).length < .0005 for a, b in zip(matrix, expected)), f'{uid} transform mismatch')
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    radius, patches = 0., {}
    vertices, triangles = [], []
    for ob in meshes:
        require(ob.type == 'MESH' and ob.data.polygons and not ob.hide_render and
                all((a-b).length < .0005 for a, b in zip(matrix, ob.matrix_world)),
                f'{uid} missing or displaced {ob.name}')
        xyz = np.empty((len(ob.data.vertices), 3), np.float32)
        ob.data.vertices.foreach_get('co', xyz.ravel())
        if partial or 'visible_fraction' in row:
            faces = np.empty((len(ob.data.loop_triangles), 3), np.int32)
            ob.data.loop_triangles.foreach_get('vertices', faces.ravel())
            triangles.extend((faces+len(vertices)).tolist())
            vertices.extend(xyz.tolist())
        lo, hi = np.minimum(lo, xyz.min(0)), np.maximum(hi, xyz.max(0))
        radius = max(radius, float(np.sqrt((xyz[:, :2]**2).sum(1).max())))
        # Reconstruct the lowest point of every 9 cm patch on the frozen
        # pose. Do not retain the mesh arrays between survivors.
        for p in xyz[xyz[:, 2] < .055]:
            cell = tuple(np.floor(p[:2] / .09))
            if cell not in patches or p[2] < patches[cell].z:
                patches[cell] = Vector(p)
    require(abs(lo[2]) < .0005 and abs(row['radius']-radius-.045) < .0005,
            f'{uid} footprint mismatch')
    require(patches and len(patches) == row['support_samples'], f'{uid} support count mismatch')
    for key in ('head', 'chest'):
        local = matrix.inverted() @ Vector(row[key])
        require(all(a-.02 <= v <= b+.02 for a, v, b in zip(lo, local, hi)), f'{uid} invalid {key}')
    bounds = Vector((hi+lo)*.5), float(np.linalg.norm(hi-lo)*.5)+.025
    tree = BVHTree.FromPolygons(vertices, triangles, all_triangles=True) if vertices else None
    return bounds, patches.values(), tree


def check_support(world, water, matrix, patches, row):
    uid, inside = row['id'], row['floor'] > 0
    up = contact.UP
    immersed = row['zone'] in ('flood_standing','flood_seated')
    if immersed or row['zone']=='flood_float':
        stage=water(*matrix.translation.xy)
        require(stage is not None and abs(stage-row['water_surface_m'])<.003, f'{uid} missing floodwater')
        for name,margin in [('head',.139),('chest',.034)]:
            x,y,z=row[name]
            level=water(x,y)
            require(level is not None and z-level>margin, f'{uid} submerged {name}')
        solid=flood_rescue.Solids(world)
        hit=solid.cast(Vector((*matrix.translation.xy,stage)), -12*up)
        require(contact.eligible(hit,False) and abs(stage-hit[0].z-row['water_depth_m'])<.003,
                f'{uid} incorrect depth')
        if immersed:
            require(row['water_depth_m']>=.075 and row['pose']==('guarded' if row['zone']=='flood_standing' else 'seated'),
                    f'{uid} wrong flood posture')
            world=solid
        else:
            minimum=flood_rescue.clearance(world,stage,matrix,row['float_size'])
            require(minimum is not None and abs(minimum-row['minimum_depth_m'])<.003 and
                    abs(matrix.translation.z-stage-flood_rescue.FREEBOARD)<.002 and
                    row['pose'] in ('supine','supine_reach') and row['water_depth_m']>=.4,
                    f'{uid} invalid flotation')
            for p in patches:
                base = matrix @ Vector((p.x,p.y,0.))
                hit = world.cast(base+.02*up,-.05*up,detail=True)
                require(hit and hit[3].obj.get('survivor_float')==uid and abs(base.z-hit[0].z-.003)<.001,
                        f'{uid} missing mattress deck support')
            return
    if row.get('embedded'):
        require(pile.check_support(world,matrix,patches,row),f'{uid} embedded support changed')
        return
    def valid(hit):
        if row['zone'] in pile.ZONES:
            return pile.valid_support(hit,row['zone'])
        return contact.eligible(hit,inside)
    center = world.cast(matrix.translation+.09*up, -.19*up)
    require(valid(center) and center[2].name.split('.')[0] == row['support'],
            f'{uid} support surface changed')
    gaps = []
    for p in patches:
        base = matrix @ Vector((p.x, p.y, 0.))
        hit = world.cast(base+.085*up, -.19*up)
        require(valid(hit), f'{uid} unsupported patch at {tuple(base)}')
        level = water(base.x, base.y)
        if immersed:
            require(level is not None and level-base.z>=.039 and abs(stage-level)<.026, f'{uid} dry flood pose')
        else:
            require(level is None or level <= hit[0].z+.0021, f'{uid} submerged support')
        gaps.append(base.z-hit[0].z)
    spread = max(gaps)-min(gaps)
    require(abs(min(gaps)-.003) < .001 and spread <= .023 and
            abs(spread-row['grade_residual_m']) < .001, f'{uid} ground gaps {min(gaps)}..{max(gaps)} m')


def panel_above(world, row, start):
    """Match the nearest upward hit to this collapse's recorded panel."""
    delta = contact.UP*1.65
    hit = world.cast(start, delta)
    if not hit:
        return False
    point, _, mat = hit
    if mat is None or not (mat.get('dw_rubble') or mat.name.lower().startswith(
            ('collapse /', 'collapse timber', 'collapse void'))):
        return False
    for inst in world.nearby(start+delta*.5, delta.length*.5+.001, (start, start+delta)):
        if (inst.obj.get('rubble_site') != row['site'] or
                inst.obj.get('rubble_id') != row['rubble_id']):
            continue
        ray = inst.inverse.to_3x3() @ delta
        p = world.tree(inst).ray_cast(inst.inverse @ start, ray.normalized(), ray.length)[0]
        if p is not None and (inst.matrix @ p - point).length < .001:
            return True
    return False


def check_view(world, water, site, top, row, matrix, bounds, tree):
    uid, kind = row['id'], row['access']
    eye, head, chest = (Vector(row[k]) for k in ('observation', 'head', 'chest'))
    route = [Vector(p) for p in row['approach']]
    if row.get('visibility') == 'partial':
        require(access.verify_partial(world, tree, matrix, row), f'{uid} invalid partial view')
    elif row.get('visibility') == 'through_glass':
        require(row['context'] == 'inside' and kind in ('outside_air','outside_ground')
                and row['sight_rays'] == 4 and access.through_glass(world,eye,head,chest),
                f'{uid} invalid window view')
    else:
        require(row['sight_rays'] == 4 and access._sees(world, eye, head, chest), f'{uid} blocked view')
    if 'visible_fraction' in row:
        measured=exposure.measure(world,tree,matrix,bounds,row)
        require(measured and abs(measured['visible_fraction']-row['visible_fraction'])<.025,
                f'{uid} exposure changed {measured} vs {row["visible_fraction"]}')
        if row['zone'] in pile.ZONES:
            require(site.get('collapsed') and pile.evidence(world,matrix,head,chest,row['zone'],row['site']),
                    f'{uid} missing source rubble')
        collision_world = flood_rescue.Solids(world) if row['zone'] in flood_rescue.ZONES else world
        require(not pile.collides(collision_world,matrix,bounds,tree,row['zone'],row['site']),
                f'{uid} invalid collision or missing embedding')
    if row['zone'] == 'rubble_void':
        require(site.get('collapsed') and any(panel_above(world, row, p) for p in (head, chest)),
                f'{uid} not under the assigned collapse panel')
        require(not any(obstacle.overlap(tree) for obstacle in world.obstacles(matrix, bounds)),
                f'{uid} trapped body intersects the surrounding scene')
    require((kind == 'outside_air' and not route) or (kind == 'outside_ground' and len(route) == 1)
            or (kind == 'open_entry' and len(route) > 1), f'{uid} invalid approach')
    height = access.EYE*contact.UP
    start = route[0]+height if route else eye
    require(access._open(world, start, top), f'{uid} enclosed observation or approach start')
    if not route:
        level = water(eye.x, eye.y)
        require(level is None or level < eye.z-.3, f'{uid} submerged observation')
        return
    require((route[-1]+height-eye).length < .001, f'{uid} approach ends away from observer')
    right = (site.matrix_world.to_3x3() @ access.X).normalized()
    previous = None
    for p in route:
        lanes = access._standing(world, p, right, water, first=previous is None)
        require(lanes and (lanes[0]-p).length < .001, f'{uid} missing approach support')
        if previous:
            for a, b in zip(previous, lanes):
                require((b-a).xy.length <= .241 and abs(b.z-a.z) <= .171 and
                        not any(world.cast(a+contact.UP*h, b-a) for h in (.19, .82, 1.67)),
                        f'{uid} blocked approach')
        previous = lanes


def verify(scene_file=None):
    args = ([str(scene_file)] if scene_file else
            sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else [])
    if args:
        require(len(args) == 1 and args[0].endswith('.blend'), 'Expected one .blend path')
        bpy.ops.wm.open_mainfile(filepath=str(Path(args[0]).resolve()), use_scripts=False)
    require(bpy.data.filepath, 'Load a generated .blend or supply its path after --')
    scene = bpy.context.scene
    path = Path(bpy.data.filepath).with_name(scene['survivor_manifest'])
    data = json.loads(path.read_text())
    if data.get('model') in ('disasterworld.quake-search/1','disasterworld.hazard-search/1'):
        from quake_people import check_texture_paths
        check_texture_paths()
    require(data['schema'] == 'disasterworld.survivors/2' and data['world'] == scene['manifest']
            and str(data['seed']) == scene['survivor_seed'], 'Wrong survivor manifest')
    tops = check_proposals(path.with_name(data['world']), data)
    people, parts, sites = inventory(scene, data)
    if any(r['zone'].startswith('breach') for r in data['survivors']):
        hosts=index(json.loads(path.with_name(data['world']).read_text())['buildings'],'id')
    rows = data['survivors']
    if rows:
        world, water = scene_queries(bpy.context.evaluated_depsgraph_get(), rows)
    # Only nearby people can obstruct each other. Search at least as far
    # as the 25 m broad phase in access.compatible, including both radii.
    reserved, largest = defaultdict(list), 0.
    for row in rows:
        uid = row['id']
        ob, site = people[uid], sites[row['site']]
        bounds, patches, tree = read_body(ob, parts[uid], row)
        sphere = flood_rescue.sphere(ob.matrix_world,bounds,row)
        center, radius = sphere
        for p, margin in [(row['position'], row['radius']), (row['observation'], .29),
                          *((point, .29) for point in row['approach'])]:
            require(all(isfinite(v) for v in p) and abs(p[0])+margin <= scene['width']/2+.001
                    and abs(p[1])+margin <= scene['depth']/2+.001, f'{uid} out of bounds')
        i, j = floor(center.x/32), floor(center.y/32)
        span = ceil((25.+radius+largest)/32)
        nearby = (pair for x in range(i-span, i+span+1) for y in range(j-span, j+span+1)
                  for pair in reserved.get((x, y), ()))
        require(access.compatible(row, sphere, nearby), f'{uid} person overlap or blocked witness')
        reserved[i, j].append((row, sphere))
        largest = max(radius, largest)
        check_support(world, water, ob.matrix_world, patches, row)
        check_view(world, water, site, tops[row['site']], row, ob.matrix_world, bounds, tree)
        if row['zone'].startswith('breach'):
            host=placement._site(hosts[row['site']],row,data['seed'])
            targets=row.get('visible_points') or [row['head'],row['chest']]
            bay=breach.crossing(world,host,row['floor'],row['observation'],targets)
            require(row.get('visibility','direct')!='through_glass' and bay is not None
                    and bay.opening==row.get('seismic_opening'), f'{uid} no view through assigned breach')
            if row['zone']=='breach_rubble':
                require(breach.near_rubble(world,row['position'],host,row['floor'],bay.opening),
                        f'{uid} no rubble in the breached room')
        del tree
    print('VERIFIED SURVIVORS', path.name, len(rows), 'people,',
          sum(r.get('visibility') == 'partial' for r in rows), 'partial views,',
          sum(r['zone'] == 'rubble_void' for r in rows), 'under rubble,',
          sum(r['sight_rays'] for r in rows), 'sight rays,',
          sum(r['support_samples'] for r in rows), 'support patches,',
          sum('unit' in r for r in rows), 'assigned units,', data['access_counts'], flush=True)


if __name__ == '__main__':
    verify()

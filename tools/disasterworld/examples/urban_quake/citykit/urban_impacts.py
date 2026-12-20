"""Link detached urban debris to curbside objects in the same world frame.

Only explicit debris and spalling subcollections contribute. Sampling the saved
assets, rather than regenerating a second fracture pattern from the placement
seed, works with linked packs and with a newly authored fracture seed.
"""
from array import array
from collections import Counter, defaultdict
import json
from math import cos, floor, pi, sin
from random import Random

import geo
import impact
from urban_source import urban_source
import landscape as land
import street_props
import streets

# Dimensions in metres along each instance's local X and Y axes.
FOOTPRINTS = {
    'car': None, 'bike': (1.78, .54), 'rack': (.84, .25),
    'lamp': (.45, .45), 'bench': (1.91, .61), 'mailbox': (.72, .66),
    'meter': (.39, .35), 'charger': (.51, .45), 'recycle': (1.22, .58),
    'sign': (.68, .12), 'cabinet': (1.03, .69), 'bollard': (.24, .24),
    'parcel': (2.61, .82), 'fountain': (.88, .43),
}


def external_debris(collection):
    """Return occupied one-metre bands measured from the front and side walls.

    Each band records the farthest exterior fragment and the height of the
    debris ridge. Indoor rubble can never reach through intact walls. The
    fixture queries use only bands with actual fragments in this instance.
    """
    banks = defaultdict(list)
    half = collection['width'] / 2
    for part in collection.objects:
        if not part.name.startswith(('Debris', 'Spalling')):
            continue
        for ob in part.instance_collection.objects:
            if ob.type != 'MESH':
                continue
            vertices = ob.data.vertices
            coords = array('f', [0]) * (3 * len(vertices))
            vertices.foreach_get('co', coords)
            matrix = part.matrix_local @ ob.matrix_local
            if not matrix.is_identity:
                from mathutils import Vector
                points = (matrix @ Vector(coords[i:i+3]) for i in range(0, len(coords), 3))
            else:
                iterator = iter(coords)
                points = zip(iterator, iterator, iterator)
            for x, y, z in points:
                front, side = -7-y, abs(x)-half
                if front > .1:
                    banks[0, floor(x)].append((front, z))
                if side > .1 and y > -7.5:
                    banks[1 if x>0 else -1, floor(y)].append((side, z))
    for (face, bin_id), samples in sorted(banks.items()):
        if len(samples)<3:
            continue
        reach = max(d for d,_ in samples)
        ridge = max(z for _,z in samples)
        if reach < .24:
            continue
        if face:
            x,y,a = face*half, bin_id+.5, (0 if face>0 else pi)
        else:
            x,y,a = bin_id+.5, -7, -pi/2
        yield x, y, a, reach, ridge, face, bin_id


def runout(key,x,y,a,base,limit,material,lip,blocked_by=None):
    """A narrowing trail beyond a heavy ridge. Place pieces on road or walk."""
    rr = Random(key)
    colors = (('#994f36','#a65b44','#7a4437','dust') if material=='brick'
              else ('concrete','#928f87','dust','#a8a197'))
    for i in range(max(8,round((limit-base)*14))):
        t = 1. if i==0 else rr.random()**1.42
        d = base+(limit-base)*t
        u = rr.uniform(-.42,.42)*(1-.35*t)
        h = rr.uniform(.04,.175)*(1-.43*t)
        # Reserve the rotated fragment's half diagonal against the wall.
        if blocked_by:
            d = min(d, limit-1.2*h)
        z = 0 if d < lip else streets.ROAD
        geo.box((x+d*cos(a)-u*sin(a),y+d*sin(a)+u*cos(a),z+h*.39),
                (1.7*h,1.2*h,.81*h),rr.choice(colors),
                (rr.uniform(-.17,.27),rr.uniform(-.19,.18),rr.uniform(-pi,pi)))


def source_regions(scene, rows):
    by_code = {r['code']:r for r in rows}
    sources = []
    for ob in list(scene.objects):
        if not ob.get('parcel') or ob['state']=='intact':
            continue
        asset = ob.instance_collection
        code = asset['code']
        r = by_code[code]
        assert r['damage']==ob['state']
        for band in external_debris(asset):
            source=urban_source(r,band)
            if source['reach']>source['mesh_reach']:
                lip=4 if not source['face'] else 19-asset['width']*.5
                runout(source['key'],source['x'],source['y'],source['angle'],
                       source['mesh_reach']-.34,source['reach'],source['material'],lip)
            sources.append(source)
    return sources


def replace(ob,kind,result):
    if kind=='car':
        hit = impact.car_hit(result)
        args=(ob['coat'],ob['model'],hit)
        ob.instance_collection=land.template(('car',)+args, streets.car,*args)
    elif kind=='lamp':
        ob.instance_collection=land.template(('lamp',(True,)),streets.lamp,True)
    else:
        args=(ob['fixture'],ob['fixture_variant'],True)
        ob.instance_collection=land.template(('curb',)+args, street_props.draw,*args)


def _contact_glass(shell, width, hits):
    """Rebuild only the clear layer of the affected ground floor."""
    import quake
    for ob in shell.objects:
        if not ob.get('transparency'):
            continue
        for face in ob.data.polygons:
            x, y, _ = face.center
            side = 1 if x > 0 else -1
            bay = round((y + 5) / 4)
            hit = hits.get((side, bay))
            verts = [tuple(ob.data.vertices[i].co) for i in face.vertices]
            # fronts.skin uses one recessed quad per intact opening. Leave
            # existing fragments, the opposite wall and rear glazing alone.
            if (not hit or len(verts) != 4 or abs(abs(x) - width/2 + .114) > .01
                    or abs(y - (4*bay - 5)) > .01):
                geo.poly(verts, [tuple(range(len(verts)))], 'glass')
                continue
            rng = Random(hit['seed'])
            half = max(abs(v[1]-y) for v in verts)
            lo, hi = min(v[2] for v in verts), max(v[2] for v in verts)
            with geo.frame((side*width/2, y, 0), (0, 0, side*pi/2)):
                quake.glazing(-half, half, lo, hi, rng)
                jamb = rng.choice((-1, 1))
                if half < 1.8:
                    quake.fissure(jamb*(half+.05), lo, rng.uniform(.35,.72), jamb*.35, rng)


def _stopped_mesh(ob, xf, face, edge):
    """Ease overhanging rubble into the final 35 cm before the adjacent wall.

    This continuous, monotone compression keeps the fragments in order without
    flattening every protruding vertex onto the same plane.
    """
    import numpy as np
    a = np.array(xf)
    points = np.empty((len(ob.data.vertices), 3), np.float32)
    ob.data.vertices.foreach_get('co', points.ravel())
    d = face*(points@a[0,:3] + a[0,3]) - edge + .35
    mask = d > 0.
    if not np.any(mask):
        return ob
    shift = d[mask]**2 / (.35+d[mask])
    points[mask] -= shift[:,None]*np.linalg.solve(a[:3,:3], [face,0.,0.])
    new = ob.copy()
    new.data = ob.data.copy()
    new.data.vertices.foreach_set('co', points.ravel())
    new.data.update()
    return new


def _confined(part, b):
    stop = b.get('side_stop')
    if not stop:
        return part
    edge = b['width']*.5 + stop['gap']
    if b.get('collapse') and part.type == 'MESH':
        return _stopped_mesh(part, part.matrix_basis, stop['face'], edge)
    if not part.name.startswith(('Debris','Spalling')) or not part.instance_collection:
        return part
    group = None
    for ob in part.instance_collection.objects:
        if ob.type != 'MESH':
            continue
        obj = _stopped_mesh(ob, part.matrix_basis@ob.matrix_basis, stop['face'], edge)
        if obj == ob:
            continue
        if group is None:
            group = part.instance_collection.copy()
        group.objects.unlink(ob)
        group.objects.link(obj)
    if group is None:
        return part
    new = part.copy()
    new.instance_collection = group
    return new


def contact_variant(base, b):
    """Constrain this pile and replace struck windows without mutating the pack."""
    import bpy
    hits = {(h['wall'], h['bay']): h for h in b.get('wall_impacts',())}
    result = bpy.data.collections.new('Impacted ' + b['id'])
    for key in base.keys():
        result[key] = base[key]
    for part in base.objects:
        if not hits or not part.name.startswith('L01 sides'):
            result.objects.link(_confined(part,b))
            continue
        shell = part.instance_collection
        replacement = land.template(('wall', b['id']), _contact_glass, shell, b['width'], hits)
        for ob in shell.objects:
            if not ob.get('transparency'):
                replacement.objects.link(ob)
        instance = part.copy()
        instance.instance_collection = replacement
        result.objects.link(instance)
    return result


def apply(scene, rows, output, planned=None, walls=None):
    geo.start('Masonry runout')
    sources=source_regions(scene,rows) if planned is None else planned
    geo.flush()
    # Search world-space candidates, including those in adjacent plots.
    cells=defaultdict(list)
    for src in sources:
        cells[floor(src['x']/16), floor(src['y']/16)].append(src)
    targets=[]
    counts=Counter()
    for ob in list(scene.objects):
        kind=ob.get('target_kind') or ob.get('fixture')
        if kind not in FOOTPRINTS:
            continue
        if kind=='rack' and ob['fixture_variant']!=2:
            kind='bike'
        x,y,z=ob.location
        a=ob.rotation_euler.z
        length,width=streets.FLEET[ob['model']].footprint if kind=='car' else FOOTPRINTS[kind]
        i,j=floor(x/16),floor(y/16)
        nearby=[s for u in (i-1,i,i+1) for v in (j-1,j,j+1) for s in cells.get((u,v),())]
        result=impact.resolve(nearby,x,y,a,length,width,kind)
        if result:
            replace(ob,kind,result)
            counts[kind]+=1
        tag=f'{kind}/{x:.3f}/{y:.3f}'
        ob['target_id']=tag
        impact.tag(ob,result)
        record=dict(id=tag,kind=kind,x=x,y=y,z=z,angle=a,length=length,width=width,result=result)
        if kind=='car':
            record.update(coat=ob['coat'],model=ob['model'])
        elif kind!='lamp':
            record.update(fixture=ob['fixture'],variant=ob['fixture_variant'])
        targets.append(record)
    scene['impact_count']=sum(counts.values())
    scene['debris_sources']=len(sources)
    scene['impact_manifest']=output.name
    report = dict(sources=sources, targets=targets)
    if walls:
        report['wall_impacts'] = walls
    output.write_text(json.dumps(report,separators=(',',':')))
    print('IMPACTS',output.name,dict(counts),flush=True)
    return sources,targets

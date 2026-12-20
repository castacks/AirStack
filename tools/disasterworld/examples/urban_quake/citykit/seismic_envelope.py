"""Fracture or remove the infill recorded in a plan without editing shared assets."""
from collections import defaultdict
from random import Random

import bmesh
import bpy
import geo
from mathutils import Euler, Vector
from quake import shard_shape
from seismic_scars import scar
from wind_envelope import Wall, _drop_shards, _finish, _frontage, _replace
from urban_source import BRICK, GLASS


def _broken_edges(bm,mesh,wall,style,seed):
    """Leave torn wall returns attached to the frame, not a rectangular cookie cut."""
    brick = style in BRICK
    if style in GLASS:
        return
    core = _finish(mesh,'Exposed mortar','#978775' if brick else '#928b81')
    # Match the surviving veneer at the outside of each broken course.
    skin = next((i for i,m in enumerate(mesh.materials)
                 if m and m.name.startswith('brick' if brick else 'cast')),core)
    for centre in wall.core:
        for sign in (-1,1):
            edge = centre+sign*(wall.pitch*.5-.12)
            r = Random(f'{seed}/return/{wall.side}/{centre:.3f}/{sign}')
            courses = 27 if brick else 14
            foot = r.uniform(.36,1.45)
            head = r.uniform(.18,1.1)
            toe = r.uniform(.14,.59)
            for j in range(courses):
                z = j*3.34/courses
                width = max(0.,1.-z/foot,1.-(3.34-z)/head)*toe
                width += r.uniform(-.09,.16)
                if width<.025:
                    continue
                height = 3.34/courses
                length = min(wall.pitch*.22,width)
                # Both broken ends meet the retained post. The exposed
                # aggregate has an irregular profile through the thickness.
                points = []
                for i,k,l in geo.cube:
                    size = length*r.uniform(.60,1.1) if i>0 else -.045
                    v = (.212 if k>0 else .004)+r.uniform(-.01,.01)
                    p = wall.xyz(edge-sign*size,v,z+(height-.004 if l>0 else .001))
                    points.append(bm.verts.new(p))
                for face in geo.quads:
                    vertices = [points[i] for i in face]
                    if sign==1:
                        vertices.reverse()
                    polygon = bm.faces.new(vertices)
                    polygon.material_index = skin if all(geo.cube[i][1]<0 for i in face) else core


def _inside(bm,mesh,wall,style,seed):
    """Scatter dislodged lining on the retained slab inside the lost wall."""
    plaster = _finish(mesh,'Fractured wall lining','#bcb4a3')
    if style in GLASS:
        finish = _finish(mesh,'Broken window casing','#858a8d',.42)
    elif style in BRICK:
        finish = _finish(mesh,'Broken brick core','#9d6248')
    else:
        finish = _finish(mesh,'Exposed aggregate','#8b877f')
    for centre in wall.core:
        r = Random(f'{seed}/inside/{wall.side}/{centre:.3f}')
        for _ in range(r.randint(14,34)):
            size = r.uniform(.045,.195)
            shape,faces = shard_shape(size*1.37,size,size*.36,r)
            rotation = Euler((.13,.12,r.uniform(-3.14,3.14))).to_matrix()
            points = [rotation@Vector(v) for v in shape]
            u = centre+r.uniform(-.4,.4)*wall.pitch
            v = r.triangular(.24,1.94,.56)
            floor = .003-min(p.z for p in points)
            vertices = [bm.verts.new(wall.xyz(u+p.x,v+p.y,floor+p.z)) for p in points]
            material = r.choice((plaster,finish))
            for face in faces:
                bm.faces.new([vertices[i] for i in face]).material_index = material


def _walls(bays,half):
    columns = defaultdict(list)
    for p in bays:
        side = {-1:'west',0:'front',1:'east'}[p['nx']]
        # U is wall-local, left to right for an outside observer.
        columns[side].append(p['nx']*p['y'] if p['nx'] else p['x'])
    return [Wall(side,half,centres,bays[0]['width'],centres) for side,centres in columns.items()]


def variant(base,site,seed):
    """Copy only touched facade modules, preserving rooms, decks and services."""
    groups = defaultdict(list)
    for p in (*site.get('seismic_openings',()), *site.get('seismic_scars',())):
        label = 'sides' if p['nx'] else 'facade'
        groups[f"L{p['floor']:02d} {label}"].append(p)
    result = base.copy()
    key = f"quake/infill/{seed}/{site['id']}"
    power = min(1.,.75*site['hazard']['response']+.25*site['hazard']['shaking'])
    for module in list(result.objects):
        label = module.name.split('.')[0]
        if label not in groups:
            continue
        panels = groups.pop(label)
        bays = [p for p in panels if p.get('severity','major')=='major']
        walls = _walls(bays,site['width']/2)
        marks = [(_walls([p],site['width']/2)[0],p['severity']=='moderate')
                 for p in panels if p.get('severity') in ('minor','moderate')]
        marked = set()
        edits = {}
        changed = 0
        for ob in module.instance_collection.objects:
            if ob.type!='MESH':
                continue
            mesh = ob.data.copy()
            bm = bmesh.new()
            try:
                bm.from_mesh(mesh)
                if ob.get('transparency'):
                    count = _drop_shards(bm,walls)
                else:
                    count = _frontage(bm,mesh,walls,site,module.location.z,power,[],seed=key) if walls else 0
                    if count and not changed:
                        for wall in walls:
                            _broken_edges(bm,mesh,wall,site['rule']['style'],f'{key}/{label}')
                            _inside(bm,mesh,wall,site['rule']['style'],f'{key}/{label}')
                    changed += count
                for wall,moderate in marks:
                    glass = bool(ob.get('transparency'))
                    if (glass and not moderate) or (not glass and wall in marked):
                        continue
                    if scar(bm,mesh,wall,f'{key}/{label}',moderate,glass):
                        count += 1
                        if not glass:
                            marked.add(wall)
                if count:
                    bm.normal_update()
                    bm.to_mesh(mesh)
                    mesh.update()
                    edits[ob] = mesh
                else:
                    bpy.data.meshes.remove(mesh)
            finally:
                bm.free()
        if len(marked)!=len(marks):
            raise ValueError(f"{site['id']} {label} missing retained infill panel")
        if changed<len(bays):
            raise ValueError(f"{site['id']} {label} missing structural wall material")
        _replace(result,module,edits)
    if groups:
        raise ValueError(f"{site['id']} missing planned modules {list(groups)}")
    return result

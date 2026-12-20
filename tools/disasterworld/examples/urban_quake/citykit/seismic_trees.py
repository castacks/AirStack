"""Street trees sheared by structural debris in an urban earthquake."""
from collections import defaultdict
from math import cos, floor, sin
from random import Random

import bpy
from mathutils import Vector
import geo
import impact


def _stump(source,sides,score,bearing,rng):
    """Keep the planted roots and lower rings of the nursery's swept trunk."""
    # botany.vegetation starts with the trunk and its buttress roots. Each
    # limb is a strip of quads followed by a cap, with its own vertices.
    faces = source.polygons
    cap = next(p for p in faces if len(p.vertices)!=4)
    end = max(cap.vertices)+1
    height = max(.84,2.14-.91*score+rng.uniform(-.22,.19))
    cut = next(i for i in range(2*sides,end,sides)
               if source.vertices[i].co.z>height-.18)
    points = [p.co.copy() for p in source.vertices[:cut]]
    shell = [tuple(p.vertices) for p in faces[:cut-sides]]
    # Preserve each original low root in full. Stop at the first high limb.
    start = cap.index+1
    base = end
    for i in range(start,len(faces)):
        if len(faces[i].vertices)==4:continue
        stop = max(faces[i].vertices)+1
        root = [p.co.copy() for p in source.vertices[base:stop]]
        if any(v.z>.76 for v in root):break
        offset = len(points)-base
        shell.extend(tuple(v+offset for v in p.vertices) for p in faces[start:i+1])
        points.extend(root)
        start,base = i+1,stop
    centre = sum(points[cut-sides:cut],Vector())/sides
    centre.z = height-.035
    tip = len(points)
    for i,v in enumerate(points[cut-sides:cut]):
        # Fibres on the tension side tear higher than the crushed face.
        x,y = v.x-centre.x,v.y-centre.y
        lift = max(0,-x*cos(bearing)-y*sin(bearing))
        z = height+rng.uniform(-.075,.089)+lift*rng.uniform(.25,1.7)
        points.append((v.x,v.y,z))
        j = (i+1)%sides
        shell.append((cut-sides+i,cut-sides+j,tip+j,tip+i))
    points.append(centre)
    bark = len(shell)
    shell.extend((tip+i,tip+(i+1)%sides,len(points)-1) for i in range(sides))
    mesh = bpy.data.meshes.new('Broken trunk')
    mesh.from_pydata(points,[],shell)
    mesh.materials.append(source.materials[faces[0].material_index])
    colour = geo.material('Splintered sapwood','#b28a5e',.94,noise=.59,scale=18)
    mesh.materials.append(geo.getmat(colour))
    for p in mesh.polygons[bark:]:p.material_index=1
    mesh.update()
    result = bpy.data.collections.new('Sheared street tree')
    result.objects.link(bpy.data.objects.new('Rooted remnant',mesh))
    return result


def apply(plan,surface):
    """After terrain fit, swap only trees with a direct heavy root impact."""
    if plan['disaster']!='earthquake' or plan['locality']!='urban' or not plan['level']:return
    scene=bpy.context.scene
    if 'earthquake_trees' in scene:return scene['earthquake_trees']
    cells=defaultdict(list)
    for s in plan['sources']:
        if s['grade']<2 or impact.WEIGHT.get(s['material'],0)<.75:continue
        r=1.15*s['reach']+.5*s['width']+1.
        for i in range(floor((s['x']-r)/32),floor((s['x']+r)/32)+1):
            for j in range(floor((s['y']-r)/32),floor((s['y']+r)/32)+1):
                cells[i,j].append(s)
    count=0
    for ob in list(scene.objects):
        part=ob.instance_collection
        if not part or "('block'," not in part.name:continue
        fresh=None
        for tree in list(part.objects):
            model=tree.instance_collection
            if not model or not model.name.startswith("Shared ('tree',"):continue
            world=ob.matrix_basis @ tree.matrix_basis
            x,y,_=world.translation
            sources=cells.get((floor(x/32),floor(y/32)))
            if not sources:continue
            mesh=next(o.data for o in model.objects if o.type=='MESH')
            sides=mesh.polygons[0].vertices[-1]
            radius=max(v.co.xy.length for v in mesh.vertices[sides:2*sides])
            diameter=2*radius*world.to_scale().x
            hit=impact.resolve(sources,x,y,0.,diameter,diameter,'tree')
            if not hit or hit['score']<.48 or hit['coverage']<.38:continue
            src=next(s for s in sources if s['key']==hit['source'])
            rng=Random(f"shear/{plan['seed']}/{src['key']}/{x:.3f}/{y:.3f}")
            if fresh is None:
                fresh=part.copy()
                ob.instance_collection=fresh
            clone=tree.copy()
            clone.instance_collection=_stump(mesh,sides,hit['score'],src['angle']-world.to_euler().z,rng)
            impact.tag(clone,hit)
            fresh.objects.unlink(tree)
            fresh.objects.link(clone)
            count+=1
    scene['earthquake_trees']=count
    return count

"""Evaluate the selected clothed MakeHuman bodies once, outside the disaster scene."""
from random import Random
from functools import lru_cache
from pathlib import Path
import json, hashlib
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
import bpy
import numpy as np
from . import mh_poses


class Body:
    """One frozen pose, metric mesh coordinates centered on its support footprint."""
    def __init__(self, rig, character, label, seed, look_down=False):
        self.label, self.character, self.seed = label, character, seed
        self.look_down = look_down
        mh_poses.pose(rig,label,seed,look_down=look_down)
        bpy.context.view_layer.update()
        graph = bpy.context.evaluated_depsgraph_get()
        rig_inverse = rig.matrix_world.inverted()
        self.meshes = []
        vertices = []
        for child in sorted(rig.children_recursive,key=lambda ob:ob.name):
            if child.type!='MESH' or child.hide_render:
                continue
            obj = child.evaluated_get(graph)
            mesh = bpy.data.meshes.new_from_object(obj,depsgraph=graph)
            if not mesh.polygons:
                bpy.data.meshes.remove(mesh)
                continue
            for m in mesh.materials:
                if m:
                    m['dw_human'] = True
            mesh.transform(rig_inverse @ obj.matrix_world)
            mesh.name = f'{character} {label} {child.name}'
            self.meshes.append(mesh)
            points = np.empty((len(mesh.vertices),3),np.float32)
            mesh.vertices.foreach_get('co',points.ravel())
            vertices.append(points)
        xyz = np.concatenate(vertices)
        bottom = xyz[:,2].min()
        if not np.isfinite(xyz).all() or np.ptp(xyz[:,2]) < .15:
            raise ValueError(f'Invalid body {character}/{label}')
        feet = xyz[xyz[:,2]<bottom+.055]
        origin = (feet.min(0)+feet.max(0))*.5
        origin[2] = bottom
        xyz -= origin
        for mesh in self.meshes:
            mesh.transform(Matrix.Translation(-Vector(origin)))
            mesh.update()
        self.head = rig.pose.bones['head'].head-Vector(origin)
        self.chest = rig.pose.bones['spine_03'].head-Vector(origin)
        # Bone samples guide rays, but only a real hit on the clothed mesh
        # can be recorded as a visible patch. Keep vectors in pose-local metres.
        def axis(bone, fractions):
            bone = rig.pose.bones[bone]
            return [bone.head.lerp(bone.tail,t)-Vector(origin) for t in fractions]
        samples = (.13,.50,.87)
        self.landmarks = dict(head=axis('head',(.08,.25,.42,.58,.72)),
                              torso=axis('spine_01',(.1,.68))+axis('spine_02',(.25,.75))+
                                    axis('spine_03',(.25,.7)))
        for side,suffix in (('left','_l'),('right','_r')):
            for limb,upper,lower in [('arm','upperarm','lowerarm'),('leg','thigh','calf')]:
                self.landmarks[side+'_'+limb] = axis(upper+suffix,samples)+axis(lower+suffix,samples)
            for name in ('hand','foot'):
                self.landmarks[side+'_'+name] = axis(name+suffix,samples)
        # Retain the lowest vertex in each 9 cm patch of the contact skin.
        # Sitting and prone poses can have several widely separated supports.
        near = xyz[xyz[:,2]<.055]
        patches = {}
        for pt in near:
            k = tuple(np.floor(pt[:2]/.09))
            if k not in patches or pt[2]<patches[k][2]:
                patches[k] = pt
        self.contact = [Vector(p) for p in patches.values()]
        lo,hi = xyz.min(0),xyz.max(0)
        self.bounds = Vector((lo+hi)*.5), float(np.linalg.norm(hi-lo)*.5)+.025
        self.radius = float(np.sqrt((xyz[:,:2]**2).sum(1).max()))+.045
        self.low,self.high = float(lo[2]),float(hi[2])

    @property
    @lru_cache(maxsize=3)
    def tree(self):
        if hasattr(self,"_frozen_tree"):
            return self._frozen_tree
        # Build collision geometry only for candidates with viable floor contact.
        vertices, faces = [], []
        offset = 0
        for mesh in self.meshes:
            xyz = np.empty((len(mesh.vertices),3),np.float32)
            mesh.vertices.foreach_get('co',xyz.ravel())
            tris = np.empty((len(mesh.loop_triangles),3),np.int32)
            mesh.loop_triangles.foreach_get('vertices',tris.ravel())
            vertices.extend(xyz.tolist())
            faces.extend((tris+offset).tolist())
            offset += len(xyz)
        tree = BVHTree.FromPolygons(vertices,faces,all_triangles=True)
        if getattr(self,'reuse_tree',False):
            self._frozen_tree=tree
        return tree

    def place(self, collection, row, matrix, *, earthquake=False):
        if row['zone']=='flood_float':
            from . import flotation
            flotation.place(collection,row,matrix)
        parent = bpy.data.objects.new(row['id']+' '+self.label, None)
        collection.objects.link(parent)
        parent.empty_display_size = .13
        parent.matrix_world = matrix
        parent['survivor_id'] = row['id']
        for k in ('pose','character','context','site','floor','support','pose_seed','injured','access','zone','case'):
            parent[k] = row[k]
        for k in ('visibility','visible_part','occluded_part','rubble_id','seismic_opening','water_surface_m','water_depth_m'):
            if k in row:
                parent[k] = row[k]
        if 'unit' in row:
            parent['unit'] = row['unit']
        placed = []
        for mesh in self.meshes:
            ob = bpy.data.objects.new(mesh.name,mesh)
            ob.parent = parent
            collection.objects.link(ob)
            placed.append(ob)
        if earthquake:
            from . import quake_dust
            parent['dust_slots'] = quake_dust.apply(placed, row)


def library(directory):
    """Only open batches that contain at least one sampled identity."""
    if (directory/'cast/index.json').is_file():
        directory = directory/'cast'
    index = directory/'index.json'
    if index.is_file():
        catalog = json.loads(index.read_text())
        if catalog['schema']!='disasterworld.makehuman/1':
            raise ValueError('Unknown population library format')
        records = {}
        for p in catalog['people']:
            path = (directory/p['library']).resolve()
            if path.parent != directory.resolve() or path.suffix!='.blend':
                raise ValueError('Use a local MakeHuman batch in the cast directory')
            if p['name'] in records:
                raise ValueError('Repeated MakeHuman identity '+p['name'])
            records[p['name']] = path
        return records
    records = {}
    # Older, small review kits can still be explicitly selected.
    for filename in ('CC0_survivors.blend','Adults.blend'):
        path = directory/filename
        if path.is_file():
            with bpy.data.libraries.load(str(path),link=False) as (src,dst):
                for name in src.collections:
                    if name in ('Signal','Shelter') or name.startswith('Adult'):
                        records[name] = path
    return records


def prepare(directory, requests):
    """Freeze bodies in an isolated scene so solving a knee never re-evaluates a city."""
    catalog = library(Path(directory).resolve())
    if not catalog:
        raise FileNotFoundError('No MakeHuman cast at '+str(directory)+' (use --people or --survivors 0)')
    inventory = sorted(catalog)
    batches, result = {}, [None]*len(requests)
    for i,(label,seed,*gaze) in enumerate(requests):
        if i%len(inventory)==0:
            Random(seed).shuffle(inventory)
        actor = inventory[i%len(inventory)]
        batches.setdefault(catalog[actor],{}).setdefault(actor,[]).append(
            (i,label,seed,bool(gaze and gaze[0])))
    images = {}
    window = bpy.context.window
    old = window.scene
    stage = bpy.data.scenes.new('MakeHuman pose workspace')
    window.scene = stage
    try:
        for path,batch in batches.items():
            names = sorted(batch)
            with bpy.data.libraries.load(str(path),link=False) as (src,dst):
                if not set(names).issubset(src.collections):
                    raise ValueError(f'Incomplete MakeHuman batch {path.name}')
                dst.collections = names[:]
            parts = dst.collections
            for name,part in zip(names,parts):
                stage.collection.children.link(part)
                rig, = (ob for ob in part.all_objects if ob.type=='ARMATURE')
                rig.matrix_world = Matrix.Identity(4)
                bpy.context.view_layer.update()
                cache = {}
                for i,label,seed,look_down in batch[name]:
                    # A reused identity can have a different pose in the same scene.
                    key = label,seed,look_down
                    if key not in cache:
                        cache[key] = Body(rig,name,label,seed,look_down)
                    result[i] = cache[key]
                stage.collection.children.unlink(part)
            # Identical packed images in different batches should be stored once.
            nodes = [node for part in parts for ob in part.all_objects if ob.type=='MESH'
                     for mat in ob.data.materials if mat and mat.use_nodes
                     for node in mat.node_tree.nodes if node.type=='TEX_IMAGE' and node.image]
            for image in {node.image for node in nodes}:
                if image.packed_file:
                    digest = hashlib.sha256(image.packed_file.data).digest()
                    source = images.setdefault((digest,image.colorspace_settings.name),image)
                    if source != image:
                        image.user_remap(source)
            objects = {o for part in parts for o in part.all_objects}
            bpy.data.batch_remove(ids=[*objects,*parts])
            print('POSED',path.name,len(names),'distinct adults',flush=True)
    finally:
        window.scene = old
        bpy.data.scenes.remove(stage)
        bpy.context.view_layer.update()
    return result

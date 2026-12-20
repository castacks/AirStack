"""Seeded damage to the actual branch and leaf topology in botany.vegetation."""
from random import Random

import bpy
import numpy as np
from mathutils import Vector

import geo

SAPWOOD = 'Wood from snapped limbs'


def sapwood():
    key = geo.material(SAPWOOD,'#cdab79',.89,noise=.58,scale=26)
    material = geo.getmat(key)
    material['plant_part'] = 'wood'
    return material


def _part(source, xyz, indices, slots, sizes, keep, name, seam=None):
    """Build a compact prototype retaining the source face materials."""
    loops = indices[np.repeat(keep, sizes)]
    lengths = sizes[keep]
    materials = slots[keep]
    if seam is not None:
        # Finish a torn stem with a fan of exposed sapwood, including the
        # jagged fibres at the rim. Both halves share the same cut profile.
        centre = len(xyz)
        xyz = np.vstack((xyz, xyz[seam].mean(axis=0)))
        cap = np.stack((seam, np.roll(seam,-1), np.full_like(seam,centre)),axis=1)
        loops = np.concatenate((loops,cap.ravel()))
        lengths = np.append(lengths, np.full(len(seam),3))
        materials = np.append(materials, np.full(len(seam),len(source.materials),'i'))
    used = np.zeros(len(xyz),dtype=bool)
    used[loops] = True
    remap = np.cumsum(used,dtype='i')-1
    mesh = bpy.data.meshes.new(name)
    mesh.vertices.add(int(used.sum()))
    mesh.vertices.foreach_set('co',xyz[used].ravel())
    mesh.loops.add(len(loops))
    mesh.loops.foreach_set('vertex_index',remap[loops])
    mesh.polygons.add(len(lengths))
    offsets = np.cumsum(lengths,dtype='i')-lengths.astype('i')
    mesh.polygons.foreach_set('loop_start',offsets)
    for mat in source.materials:mesh.materials.append(mat)
    if seam is not None or np.any(materials==len(source.materials)):
        mesh.materials.append(sapwood())
    mesh.polygons.foreach_set('material_index',materials)
    mesh.update(calc_edges=True)
    result = bpy.data.collections.new(name)
    result.objects.link(bpy.data.objects.new(name,mesh))
    return result


def variant(part, grade, seed, snapped=False):
    """Share progressively thinned crowns and split stems per nursery design.

    The branch sweeps, their smaller twigs and their two-face blades form
    families. Never leave a detached spray suspended in the air. Seeded scores
    persist across levels so that leaves cannot grow back as exposure rises.
    """
    source = next(o.data for o in part.objects if o.type=='MESH')
    xyz = np.empty((len(source.vertices),3),'f')
    indices = np.empty(len(source.loops),'i')
    starts = np.empty(len(source.polygons),'i')
    slots = np.empty_like(starts)
    source.vertices.foreach_get('co',xyz.ravel())
    source.loops.foreach_get('vertex_index',indices)
    source.polygons.foreach_get('loop_start',starts)
    source.polygons.foreach_get('material_index',slots)
    sizes = np.diff(starts,append=len(indices))
    leaf = np.array([m.get('plant_part')=='leaf' for m in source.materials])[slots]
    # botany.limb sweeps the stem, roots, scaffold branches and secondary
    # branches with respectively 13, 6, 7 and 5 sides. Each ends in one cap.
    caps = np.flatnonzero(sizes==7)
    blades = np.flatnonzero(leaf)
    count = len(caps)
    stem = np.flatnonzero(sizes==13)
    shoot = 15 if count==43 else 12
    if count not in (16,43) or len(stem)!=1 or not len(blades) or len(blades)%(2*count*shoot):
        # Unknown third-party tree topology. Keep it intact.
        return part,None,None,()
    main = caps-14
    n = len(blades)//2
    ids = indices[starts[blades]]
    # Leaf polygons are batched by colour but vertices retain shoot order.
    blade = (ids-ids.min())//5
    if blade.max()>=n or blade.min()<0:return part,None,None,()
    rng = np.random.default_rng(Random(seed).getrandbits(64))
    scores = rng.random(count)
    lost = scores < (0.,.03,.14,.40,.74)[grade]
    spray = np.repeat(rng.random(n//shoot),shoot)
    stripped = .73*spray+.27*rng.random(n) < (0.,.27,.52,.85,.99)[grade]
    pivot = stump = seam = None
    keep = np.ones(len(slots),bool)
    side = int(sizes[stem[0]])
    if grade==4:
        # Violent tornado cores can scour bark from surviving trunks. Follow
        # the cambium upward in torn strips, leaving the roots and bark islands.
        scars = np.random.default_rng(Random(f'{seed}/scour').getrandbits(64))
        offset = scars.integers(side)
        for j in range(1,stem[0]//side):
            offset += scars.integers(-1,2)
            width = scars.integers(3,9)
            slots[j*side+(offset+np.arange(width))%side]=len(source.materials)
    if snapped:
        # Cut through a complete trunk ring. Keep buttress roots attached to
        # the lower piece. Shed branches whose joints lie below the split.
        cut = int(rng.integers(3,6))*side
        ring = np.arange(cut,cut+side,dtype='i')
        xyz[ring,2] += rng.uniform(-.085,.23,len(ring))
        pivot = Vector(xyz[ring].mean(axis=0))
        lost |= xyz[indices[starts[main]],2] < max(xyz[ring,2])
        bottom = np.arange(len(slots))<cut
        bottom[stem[0]+1:main[0]] = True
        stump = _part(source,xyz,indices,slots,sizes,bottom,'Wind fracture',ring)
        keep &= ~bottom
        seam = ring[::-1]
    ends = np.append(main[1:],blades[0])
    for lo,hi in zip(main[lost],ends[lost]):keep[lo:hi] = False
    keep[blades] = ~(lost[blade//(n//count)]|stripped[blade])
    result = _part(source,xyz,indices,slots,sizes,keep,'Wind-stripped crown',seam)
    result['leaf_loss'] = 1.-float(keep[blades].mean())
    # Extract actual lengths and diameters to bound the fallen limb pieces.
    limbs = []
    for lo,cap in zip(main[lost],caps[lost]):
        first = xyz[indices[starts[lo]]:indices[starts[lo]]+7]
        end = xyz[indices[starts[cap]:starts[cap]+7]]
        length = float(np.linalg.norm(end.mean(axis=0)-first.mean(axis=0)))
        radius = float(np.linalg.norm(first-first.mean(axis=0),axis=1).mean())
        limbs.append((length,radius))
    return result,stump,pivot,tuple(limbs)

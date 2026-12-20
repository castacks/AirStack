"""Estimate the visible projected area of a posed, clothed survivor.

Use the approved observation, with the same pinhole camera for both masks.
The denominator is the first-hit silhouette of the body alone. The numerator
keeps just those hits reached through the final scene. This is a geometric
screen-space estimate, independent of image resolution, lighting or burial
volume. The scene index must exclude the body being measured.
"""
from math import sqrt

from mathutils import Vector
import numpy as np

from . import access


def _silhouette(tree, matrix, bounds, eye, patch, size):
    """Uniformly sample the bounding sphere's perspective projection."""
    center, radius = bounds
    forward = matrix @ center - eye
    distance = forward.length
    if distance <= radius:
        return [], [], None  # Cannot frame the sphere from inside it.
    forward.normalize()
    right = forward.cross(access.UP if abs(forward.z) < .9 else access.X).normalized()
    up = right.cross(forward)
    # Tangent to the sphere, not a disc through its centre. A close observer
    # would otherwise crop the outline and overestimate the exposed fraction.
    step = 2 * radius / sqrt(distance**2 - radius**2) / size
    anchor = None
    if patch is not None:
        delta = Vector(patch) - eye
        depth = delta.dot(forward)
        if depth <= 0:
            return [], [], None
        anchor = tuple(int(size/2 + delta.dot(axis)/(depth*step)) for axis in (right, up))

    inverse = matrix.inverted()
    start = inverse @ eye
    rotation = inverse.to_3x3()
    base = rotation @ forward
    dx, dy = rotation @ (right*step), rotation @ (up*step)
    xs = [dx * (x + .5 - size/2) for x in range(size)]
    pixels, rays = [], []
    cast = tree.ray_cast
    for y in range(size):
        line = base + dy * (y + .5 - size/2)
        # A square circumscribing the sphere has empty corners.
        margin = int(size/2 - sqrt((size/2)**2 - (y + .5 - size/2)**2))
        for x in range(margin, size - margin):
            point = cast(start, line + xs[x])[0]
            if point is not None:
                pixels.append((x, y))
                rays.append(matrix @ point - eye)
    return pixels, rays, anchor


def _visible(world, eye, rays, pane):
    """Query instance boxes once for the whole bundle, then exact finite rays.

    An opaque hit blocks regardless of instance order. Only the single glass
    sheet certified for this observation may transmit. Test the rest of the
    segment in the same mesh too, since walls and glazing can share a mesh.
    """
    offsets = np.asarray(rays, dtype=np.float64)
    low = Vector(np.minimum(offsets.min(axis=0), 0))
    high = Vector(np.maximum(offsets.max(axis=0), 0))
    middle = eye + (low+high)*.5
    radius = (high-low).length*.5 + .001
    # Substitute a tiny positive step so a parallel ray inside a padded
    # slab never divides by zero, and a ray outside misses the box.
    inv = 1. / np.where(offsets == 0., 1.e-20, offsets)
    visible = np.ones(len(rays), dtype=bool)
    transmitted = set()
    origin = np.asarray(eye)
    lo, hi = eye+low, eye+high
    for inst in world.nearby(middle, radius, (lo, hi)):
        # The spatial index is a grid of vertical columns. Most objects in
        # the same column as an elevated witness lie on unrelated floors.
        if any(a > d+.001 or b < c-.001 for a,b,c,d in zip(inst.lo, inst.hi, lo, hi)):
            continue
        a = (inst.lo - origin - .001) * inv
        b = (inst.hi - origin + .001) * inv
        near = np.maximum(np.minimum(a, b).max(axis=1), 0.)
        far = np.minimum(np.maximum(a, b).min(axis=1), 1.)
        indices = np.flatnonzero(visible & (near <= far))
        if not len(indices):
            continue
        cast = world.tree(inst).ray_cast
        start = inst.inverse @ eye
        rotation = inst.inverse.to_3x3()
        for i in indices:
            ray = rotation @ rays[i]
            point, normal, face, _ = cast(start, ray, ray.length)
            if point is None:
                continue
            if pane is not None and i not in transmitted:
                p, n, material = pane
                mesh = inst.mesh
                mat = mesh.materials[mesh.polygons[face].material_index] if mesh.materials else None
                hit = inst.matrix @ point
                surface = (rotation.transposed() @ normal).normalized()
                direction = rays[i].normalized()
                if (mat == material and abs(surface.dot(n)) >= .999
                        and abs((hit-p).dot(n)) <= .004 and abs(surface.dot(direction)) >= .75
                        and (hit-eye).length + .04 < rays[i].length):
                    after = inst.inverse @ (hit + direction*.001)
                    rest = start + ray - after
                    if cast(after, rest, rest.length)[0] is None:
                        transmitted.add(i)
                        continue
            visible[i] = False
        if not visible.any():
            break
    return visible


def _connected(mask, anchor):
    """Largest four-connected patch, at the exposed landmark for partial views."""
    largest = 0
    remaining = mask.copy()
    while remaining:
        stack = [remaining.pop()]
        count = 0
        near = anchor is None
        wide = False
        while stack:
            x, y = stack.pop()
            count += 1
            if not near and abs(x-anchor[0]) <= 1 and abs(y-anchor[1]) <= 1:
                near = True
            if not wide and (x+1, y) in mask and (x, y+1) in mask and (x+1, y+1) in mask:
                wide = True
            for adjacent in ((x-1,y), (x+1,y), (x,y-1), (x,y+1)):
                if adjacent in remaining:
                    remaining.remove(adjacent)
                    stack.append(adjacent)
        if near and wide:
            largest = max(largest, count)
    return largest


def measure(world, tree, matrix, bounds, row):
    """Return manifest fields or None after access certification.

    Pass the local posed BVH, its rigid transform and local bounding sphere.
    Visibility describes the access witness. Exposure is a separate measured
    fraction, so even a direct upper-body witness can have occluded legs.
    Thresholds are dataset quality controls, not epidemiological estimates.
    """
    eye = Vector(row['observation'])
    kind = row.get('visibility', 'direct')
    pane = patch = None
    if kind == 'through_glass':
        head, chest = Vector(row['head']), Vector(row['chest'])
        if (row.get('context') != 'inside' or row.get('access') not in ('outside_air', 'outside_ground')
                or not access.through_glass(world, eye, head, chest)):
            return None
        pane = world.cast(eye, head-eye)
    elif kind == 'partial':
        if not access.verify_partial(world, tree, matrix, row):
            return None
        patch = row['visible_points'][0]
    elif kind != 'direct':
        return None
    pixels, rays, anchor = _silhouette(tree, matrix, bounds, eye, patch, 64 if patch is not None else 40)
    total = len(pixels)
    if total < 48:
        return None
    visible = _visible(world, eye, rays, pane)
    count = int(visible.sum())
    fraction = count / total
    if fraction < .05 or (kind == 'partial' and fraction >= .95):
        return None
    connected = _connected({pixels[i] for i in np.flatnonzero(visible)}, anchor)
    if connected < max(4, .02*total):
        return None
    band = ('trace' if fraction < .2 else 'heavy' if fraction < .4 else
            'partial' if fraction < .8 else 'clear')
    return dict(visible_fraction=fraction, exposure_class=band, silhouette_samples=total,
                visible_samples=count, connected_samples=connected)

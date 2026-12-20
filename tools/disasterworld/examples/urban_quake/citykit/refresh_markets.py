"""Update earthquake stock in appended market rooms, never the source packs."""
from ast import literal_eval

import bpy
from mathutils import Matrix
import fitout, geo


def _rebuild(part, key):
    _,_,variant,damaged,*rest = key
    wing = None
    level = 0
    if isinstance(variant,str):
        # Bespoke rooms use a design code and storey instead of a shock key.
        import plan
        from damage import Wing
        m = next(m for m in plan.designs() if m.code==variant)
        level = damaged
        wing = Wing(m,None,None,False)
        variant = (m.variant+level//2)%2
    elif not damaged:
        return False
    geo.cache = {}
    # Replay the stock stream from the start of this room, including earlier
    # calls made by the kitchen and counter. Keep all other batches in place.
    fitout.rooms('market',variant,True,wing,level,rest[0] if rest else None,lighting=False)
    for ob in part.objects:
        if ob.type!='MESH' or ob.get('transparency'):continue
        group = ob.name.split(' · ')[-1].split('.')[0]
        if group not in ('East','West'):continue
        verts,faces,indices,slots = geo.cache[group,False]
        old = ob.data
        materials = {m.name.split('.')[0]:m for m in old.materials}
        mesh = bpy.data.meshes.new(old.name)
        mesh.from_pydata(verts,[],faces)
        for name in slots:
            mesh.materials.append(materials.get(name) or geo.getmat(name))
        mesh.polygons.foreach_set('material_index',indices)
        mesh.update()
        ob.data = mesh
        if not old.users:bpy.data.meshes.remove(old)
    return True


def refresh():
    """Refresh each damaged room once, preserving linked instances and lights."""
    state=geo.cache,geo.M,geo.warp
    count=0
    try:
        geo.M,geo.warp=Matrix.Identity(4),None
        for part in bpy.data.collections:
            if part.library or part.get('market_revision')==1:continue
            key=part.get('module','')
            if key.startswith("('rooms', 'market',") and _rebuild(part,literal_eval(key)):
                part['market_revision']=1
                count+=1
    finally:
        geo.cache,geo.M,geo.warp=state
    return count

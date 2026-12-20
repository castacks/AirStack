"""Upgrade local vehicle templates in place without disturbing instance transforms.

For offline packs use blender -b --factory-startup -P refresh_vehicles.py -- src.blend dst.blend
"""
from ast import literal_eval
from pathlib import Path
import sys
import bpy
from mathutils import Matrix

here=Path(__file__).resolve().parent
if __name__=='__main__':
    sys.path[:0]=[str(here),str(here.parent)]
import geo, streets, fitout


def _draw(part):
    if part.library or part.get('vehicle_revision')==streets.VEHICLE_REVISION:
        return
    if part.name.startswith("Shared ('car',"):
        # Blender can add a numeric suffix when appending a second library.
        key=literal_eval(part.name[7:part.name.rfind(')')+1])
        if len(key)==4:
            return streets.car,key[1:]
    if part.name.startswith("Shared ('bike',"):
        return streets.bike,()
    if part.name.startswith("Shared ('curb', 'rack',"):
        import street_props
        key=literal_eval(part.name[7:part.name.rfind(')')+1])
        if key[2]!=2:
            return street_props.draw,key[1:]
    key=part.get('module','')
    if key.startswith("('rooms', 'garage',"):
        args=literal_eval(key)
        if type(args[2]) is int:
            return fitout.rooms,('garage',args[2],args[3],None,0,args[4] if len(args)>4 else None)


def refresh():
    """Rebuild stale car meshes and garage modules (cars batched with shop fixtures)."""
    state=geo.parent,geo.cache,geo.M,geo.local_root,geo.warp
    count=0
    try:
        for part in list(bpy.data.collections):
            job=_draw(part)
            if not job:continue
            draw,args=job
            old=[o for o in part.objects if o.type in ('MESH','LIGHT')]
            geo.parent,geo.cache,geo.M,geo.local_root,geo.warp=part,{},Matrix.Identity(4),Matrix.Identity(4),None
            with geo.group('Detail'):draw(*args)
            geo.flush()
            for ob in old:
                part.objects.unlink(ob)
                if not ob.users:
                    mesh=ob.data
                    bpy.data.objects.remove(ob)
                    if not mesh.users:
                        data=bpy.data.lights if isinstance(mesh,bpy.types.Light) else bpy.data.meshes
                        data.remove(mesh)
            part['vehicle_revision']=streets.VEHICLE_REVISION
            count+=1
    finally:
        geo.parent,geo.cache,geo.M,geo.local_root,geo.warp=state
    return count


if __name__=='__main__':
    import build, fronts, finishes
    src,dst=[Path(x).resolve() for x in sys.argv[sys.argv.index('--')+1:]]
    if src==dst or dst.exists():raise ValueError('Choose a new output file')
    bpy.ops.wm.open_mainfile(filepath=str(src))
    geo.mats.update({m.name:m for m in bpy.data.materials if not m.library})
    geo.init()
    build.architecture.finishes()
    fronts.init()
    finishes.building()
    geo.material('tyre','#1C1D21',.81,noise=.44,scale=21)
    print('Updated',refresh(),'vehicle and garage collections')
    bpy.ops.wm.save_as_mainfile(filepath=str(dst),compress=True)

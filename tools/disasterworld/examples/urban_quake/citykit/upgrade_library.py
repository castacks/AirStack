"""Apply finishes and vehicle meshes to a copy, preserving relative library links.

Run inside Blender with -- input.blend output.blend. Copy linked .blend files
to their matching locations first. Inputs are never overwritten.
"""
import sys
from pathlib import Path

here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import bpy,geo,refresh_vehicles,surface_finish


def upgrade(src,dst):
    if src==dst or dst.exists():raise ValueError(f'Choose a new destination for {dst}')
    dst.parent.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=str(src))
    markers=sum(bool(c.asset_data) for c in bpy.data.collections if not c.library)
    geo.mats.update((m.name,m) for m in bpy.data.materials if not m.library)
    if any(refresh_vehicles._draw(c) for c in bpy.data.collections):
        import build,fronts,finishes
        geo.init()
        build.architecture.finishes()
        fronts.init()
        finishes.building()
        geo.material('tyre','#1C1D21',.81,noise=.44,scale=21)
    count=refresh_vehicles.refresh()
    surface_finish.apply()
    for lib in bpy.data.libraries:
        if not lib.filepath.startswith('//'):raise ValueError(lib.filepath)
        if not (dst.parent/lib.filepath[2:]).is_file():raise FileNotFoundError(lib.filepath)
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(dst),compress=True,relative_remap=False)
    bpy.ops.wm.open_mainfile(filepath=str(dst))
    assert not any(o.is_missing for o in bpy.data.objects)
    assert not any(lib.is_missing for lib in bpy.data.libraries)
    assert sum(bool(c.asset_data) for c in bpy.data.collections if not c.library)==markers
    assert all(m.get('dw_finish_version')==surface_finish.VERSION for m in bpy.data.materials
               if m.users and m.use_nodes and not m.library)
    print('UPGRADED',dst.name,markers,'marked collections',count,'vehicles and garages',flush=True)


if __name__=='__main__':
    upgrade(*(Path(p).resolve() for p in sys.argv[sys.argv.index('--')+1:]))

"""Build a self-contained, meter-scale layout of the intact park assets."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from district_scene import out,bpy,geo,build,plan,land,Vector
from park_design import sidewalk

build.setup()
scene=bpy.context.scene
land.init()
build.cameras=bpy.data.collections.new('Park views')
scene.collection.children.link(build.cameras)
items=[(k,j,kind,w,d) for k in (0,2) for j,(kind,_,_,w,d,_) in enumerate(plan.parks(k))]
items.sort(key=lambda row: -row[3]*row[4])
cols=[items[i:i+4] for i in range(0,len(items),4)]
y=0
for row in cols:
    depth=max(m[-1] for m in row)
    center=y-depth/2
    left=-sum(m[3]+21 for m in row)/2
    for k,j,kind,w,d in row:
        name=f'{plan.DISTRICTS[k].title()} {j+1:02} {kind} {w}x{d}'
        geo.start(name)
        part=geo.parent
        if kind in ('pocket','terrace'):geo.box((0,0,-.116),(w,d,.232),land.LIME)
        else:sidewalk(w,d)
        land.park(kind,w,d,j+21+100*k,False)
        geo.flush()
        part['area_m2']=w*d
        part.asset_mark()
        part.asset_data.description=f'{kind.title()} | {w} by {d} m excluding sidewalk | intact'
        for label in (kind,'Park',plan.DISTRICTS[k]):part.asset_data.tags.new(label)
        photo=out/(kind+'.jpg')
        if photo.exists() and plan.SEED==23:
            with bpy.context.temp_override(id=part):
                bpy.ops.ed.lib_id_load_custom_preview(filepath=str(photo))
        scene.collection.children.unlink(part)
        obj=bpy.data.objects.new(name,None)
        scene.collection.objects.link(obj)
        obj.instance_type='COLLECTION'
        obj.instance_collection=part
        x=left+(w+21)/2
        obj.location=(x,center,0)
        left+=w+21
        extent=max(w,d)
        build.camera(name,(x+.32*extent,center-.93*extent,extent*1.18),(x,center,0),27)
    y-=depth+25
scene.camera=build.camera('All parks',(0,y*.5,580),(0,y*.5,0),ortho=max(640,-y*1.55))
scene.camera.rotation_euler=(0,0,0)
scene['source']='Procedural urban parks, in meters'
if bpy.context.screen:
    for area in bpy.context.screen.areas:
        if area.type=='VIEW_3D':
            view=area.spaces.active
            view.shading.color_type='MATERIAL'
            view.overlay.show_overlays=False
            view.region_3d.view_distance=max(460,-y*1.13)
            view.region_3d.view_location=(0,y*.5,0)
            view.region_3d.view_rotation=Vector((0,.48,-1)).to_track_quat('-Z','Y')
file=str(out/'parks.blend')
import surface_finish
surface_finish.apply()
bpy.ops.wm.save_as_mainfile(filepath=file,compress=True)
bpy.ops.wm.open_mainfile(filepath=file)
assets=[c for c in bpy.data.collections if c.asset_data]
assert not bpy.data.libraries and len(assets)==len(items)
assert all(c.objects and c['area_m2'] for c in assets)
# Test the delivered geometry after serialization, including the shared plant meshes.
for mesh in bpy.data.meshes:
    assert not mesh.validate(clean_customdata=False),mesh.name
    leaves={i for i,m in enumerate(mesh.materials) if m.get('plant_part')=='leaf'}
    if leaves:
        # Each folded leaf has two faces. Catch a return to oversized canopy cards.
        largest=max(face.area for face in mesh.polygons if face.material_index in leaves)
        assert 0<largest<.015,(mesh.name,largest)
print('VERIFIED',len(assets),'park collections',flush=True)

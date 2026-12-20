"""Render a grid of isolated buildings and assign its tiles as Blender asset previews."""
import bpy,sys,os,math
from mathutils import Vector
from pathlib import Path
from array import array
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root))
import plan
out=Path(os.environ['CITY_DIR'])
batch=int(os.getenv('BATCH',0))
base='pack%02d'%batch
bpy.ops.wm.open_mainfile(filepath=str(out/(base+'.blend')))
bpy.context.preferences.filepaths.save_version=0
main=bpy.context.scene
models=plan.designs()[batch*100:(batch+1)*100]
if os.getenv('SAMPLE'):models=[next(m for m in plan.designs() if m.style==t[7]) for t in plan.TYPES]
size=int(os.getenv('TILE','174'))
scene=bpy.data.scenes.new('Asset photography')
scene.render.engine='CYCLES'
scene.world=main.world
scene.world.node_tree.nodes.get('Background').inputs[0].default_value=(.86,.873,.879,1)
scene.world.node_tree.nodes.get('Background').inputs[1].default_value=.92
scene.cycles.samples=int(os.getenv('SAMPLES','2'))
scene.cycles.max_bounces=1
scene.cycles.transparent_max_bounces=5
scene.cycles.use_denoising=True
scene.view_settings.look='AgX - Medium High Contrast'
scene.view_settings.exposure=.48
scene.render.resolution_x=10*size
scene.render.resolution_y=10*size
scene.render.resolution_percentage=100
scene.render.film_transparent=True
scene.render.image_settings.file_format='PNG'
scene.render.image_settings.color_mode='RGBA'
sun=next(o for o in main.objects if o.type=='LIGHT')
scene.collection.objects.link(sun)
d=bpy.data.cameras.new('Asset lens')
d.type='ORTHO'
d.ortho_scale=400
d.clip_end=1500
cam=bpy.data.objects.new('Camera',d)
cam.location=(0,-510,0)
cam.rotation_euler=(math.pi/2,0,0)
scene.collection.objects.link(cam)
scene.camera=cam
assets=[]
for j,m in enumerate(models):
    c=bpy.data.collections[m.code+' '+m.use+' '+os.getenv('PHASE','intact')]
    assets.append(c)
    ob=bpy.data.objects.new('Preview',None)
    scene.collection.objects.link(ob)
    ob.instance_type='COLLECTION'
    ob.instance_collection=c
    peak=15.4 if m.roof=='spire' else 7 if m.roof in ('hip','mansard','gable','mast') else 5.8
    # Tilt toward the orthographic camera, then fit each elevation in its tile.
    ob.rotation_euler=(.22,0,-.43)
    sc=35.4/max(m.width*.91+28*.417,(m.height+peak)*.98+8.5)
    ob.scale=(sc,)*3
    center=Vector((0,4,(m.height+peak)/2))
    ob.location=Vector(((j%10-4.5)*40,0,(4.5-j//10)*40))-sc*(ob.rotation_euler.to_matrix()@center)
scene.render.filepath=str(out/(base+'-'+os.getenv('PHASE','intact')+'.png'))
# Local room lights swamp the sun at thumbnail scale. Restore their exact
# visibility before persisting the asset browser previews.
lamps=[o for o in bpy.data.objects if o.type=='LIGHT' and o!=sun and not o.hide_render]
for o in lamps:o.hide_render=True
try:bpy.ops.render.render(scene=scene.name,write_still=True)
finally:
    for o in lamps:o.hide_render=False
img=bpy.data.images.load(scene.render.filepath)
pixels=array('f',[0])*(size*size*400)
img.pixels.foreach_get(pixels)
side=size*4
for j,c in enumerate(assets):
    image=array('f')
    for y in range(size):
        start=((9-j//10)*size+y)*side*10+(j%10)*side
        image.extend(pixels[start:start+side])
    preview=c.preview_ensure()
    preview.image_size=(size,size)
    preview.image_pixels_float=image
    preview.is_image_custom=True
bpy.data.images.remove(img)
for o in list(scene.objects):
    if o!=sun:bpy.data.objects.remove(o,do_unlink=True)
bpy.data.scenes.remove(scene)
main.world.node_tree.nodes.get('Background').inputs[0].default_value=(.52,.692,.97,1)
main.world.node_tree.nodes.get('Background').inputs[1].default_value=.49
bpy.ops.wm.save_as_mainfile(filepath=str(out/(base+'.blend')),compress=True)

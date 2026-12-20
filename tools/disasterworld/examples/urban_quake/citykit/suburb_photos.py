"""Cycle through named cameras in the supplied .blend. Only cull distant instances."""
from pathlib import Path
import os,sys
from math import hypot
import bpy
from mathutils import Vector

path,*names=sys.argv[sys.argv.index('--')+1:]
src=Path(path)
bpy.ops.wm.open_mainfile(filepath=str(src))
world=bpy.context.scene
dest=Path(os.getenv('VIEW_DIR',src.parent/'photos'))
dest.mkdir(parents=True,exist_ok=True)
for name in names:
    if name in ('Estate street','Back gardens','Estate overview'):
        # Extra views of the distributed layout 03, aligned with a local street.
        ob=next(o for o in world.objects if o.get('id')=='S03-0229')
        start,look,lens={
            'Estate street': ((-21,-9,1.77),(6,1.8,2.24),25),
            'Back gardens': ((-18,54,10.5),(2,26,1.8),32),
            'Estate overview': ((-71,-70,77),(3,12,1.9),33)}[name]
        camera=bpy.data.objects.new(name,bpy.data.cameras.new(name))
        world.collection.objects.link(camera)
        camera.location=ob.matrix_world@Vector(start)
        camera.rotation_euler=((ob.matrix_world@Vector(look))-camera.location).to_track_quat('-Z','Y').to_euler()
        camera.data.lens=lens
        bpy.context.view_layer.update()
    else:
        camera=world.objects[name]
    a=camera.location
    aerial=a.z>40
    target=a+camera.matrix_world.to_quaternion()@Vector((0,0,-1))*(a.z*1.47 if aerial else 24)
    radius=300 if aerial else 119
    scene=bpy.data.scenes.new('Review')
    scene.world=world.world
    scene.render.engine='CYCLES'
    scene.cycles.samples=int(os.getenv('SAMPLES','4'))
    scene.cycles.max_bounces=3
    scene.cycles.diffuse_bounces=2
    scene.cycles.glossy_bounces=1
    scene.cycles.transparent_max_bounces=10
    scene.cycles.sample_clamp_indirect=3
    scene.cycles.use_denoising=True
    scene.view_settings.view_transform='AgX'
    scene.view_settings.look='AgX - Medium High Contrast'
    scene.view_settings.exposure=.3
    scene.render.image_settings.file_format='JPEG'
    scene.render.image_settings.quality=95
    scene.render.resolution_percentage=int(os.getenv('PCT','100'))
    scene.render.resolution_x=1080
    scene.render.resolution_y=720
    for ob in world.objects:
        if ob.type=='CAMERA' and ob!=camera:continue
        if ob.instance_collection and a.z<500 and hypot(ob.location.x-target.x,ob.location.y-target.y)>radius:continue
        scene.collection.objects.link(ob)
    scene.camera=camera
    scene.render.filepath=str(dest/(src.stem+'-'+name.lower().replace(' ','-')+'.jpg'))
    bpy.ops.render.render(scene=scene.name,write_still=True)
    bpy.data.scenes.remove(scene)

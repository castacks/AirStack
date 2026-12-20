"""Matched studies of the library aisles and the two taller towers, rendered without saving extra cameras."""
import os,sys
from pathlib import Path
import bpy
from mathutils import Vector,Matrix

sys.path.insert(0,str(Path(__file__).resolve().parent))
from district import sites

scene=bpy.context.scene
dest=Path(os.environ.get('REVIEW_DIR',bpy.path.abspath('//details')))
dest.mkdir(parents=True,exist_ok=True)
camera=bpy.data.objects.new('Inspection',bpy.data.cameras.new('Inspection lens'))
scene.collection.objects.link(camera)
scene.camera=camera
scene.cycles.samples=4
scene.render.resolution_x=800
scene.render.resolution_y=560
for building,name,level,p,t,lens in [
    ('Atlas','Aisle',1,(-3.31,-5.88,3.053),(-6.76,-3.96,.34),23),
    ('Atlas','Desk',0,(2.37,-1.71,2.76),(5.94,-.92,.68),22),
    ('Meridian','Wall',9,(-8.4,-19.4,3.24),(0,-7,2.08),26),
    ('Pearl','Entry',0,(-13.4,-17.5,3.59),(-5,-7.25,2.95),26),
]:
    site=next(s for s in sites if s.name==building)
    local=Matrix.Translation(site.origin)@Matrix.Rotation(site.angle,4,'Z')
    origin=local@Matrix.Translation((0,0,level*3.6))
    camera.location=origin@Vector(p)
    camera.rotation_euler=(origin@Vector(t)-camera.location).to_track_quat('-Z','Y').to_euler()
    camera.data.lens=lens
    scene.render.filepath=str(dest/(scene['condition']+'_'+building+'-'+name+'.jpg'))
    bpy.ops.render.render(write_still=True)

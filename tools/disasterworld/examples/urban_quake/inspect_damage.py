"""Render oblique close-ups in memory, using the same poses for every seed."""
import os
from pathlib import Path

import bpy
from mathutils import Vector

scene = bpy.context.scene
dest = Path(os.environ.get('REVIEW_DIR', bpy.path.abspath('//details')))
dest.mkdir(parents=True, exist_ok=True)
optics = bpy.data.cameras.new('Inspection lens')
camera = bpy.data.objects.new('Inspection camera', optics)
scene.collection.objects.link(camera)
scene.camera = camera
scene.cycles.samples = 5
scene.render.resolution_x = 880
scene.render.resolution_y = 535

# World-space viewpoints. Leave the saved camera set untouched.
views = [
    ('Linden', (-69.7,-76,17.7), (-62.5,-68,12.4), 34),
    ('Alder', (-42.8,-76.7,5.3), (-35.3,-70,3.45), 30),
    ('Forma', (10.6,6.5,2.4), (17.6,10.3,2.0), 27),
    ('Crossing', (-4.7,-3.5,3.85), (.4,.2,-.91), 26),
]
for name,pos,target,lens in views:
    camera.location = pos
    camera.rotation_euler = (Vector(target)-Vector(pos)).to_track_quat('-Z','Y').to_euler()
    optics.lens = lens
    scene.render.filepath = str(dest / ('detail_'+name+'.jpg'))
    bpy.ops.render.render(write_still=True)

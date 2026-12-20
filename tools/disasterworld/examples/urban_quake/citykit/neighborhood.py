"""Render the district at neighborhood and pedestrian scales from saved geometry."""
from pathlib import Path
import sys,os
sys.path.insert(0,str(Path(__file__).resolve().parent))
from district_scene import out,slug,k,bpy,build,hypot,parks,plan
bpy.ops.wm.open_mainfile(filepath=str(out/(slug+'.blend')))
scene=bpy.context.scene
build.cameras=bpy.data.collections['Views']
x,y,z,offset,lens=[
    (-120,0,142,(135,-64),28),
    (-40,8,111,(-54,-126),30),
    (-334,-320,169,(34,-132),32)][k]
if plan.SEED!=23 and parks:
    _,x,y,_,_,_=max(parks,key=lambda p:p[3]*p[4])
scene.render.resolution_x=1200
scene.render.resolution_y=800
scene.render.resolution_percentage=100
# Cache the list before visibility edits so the scene iterator stays stable.
instances=[ob for ob in scene.objects if ob.instance_collection]
def shoot(name,cam,cx,cy,samples=4):
    if os.getenv('VIEW_ONLY') and os.environ['VIEW_ONLY']!=name:return
    for ob in instances:
        hidden=hypot(ob.location.x-cx,ob.location.y-cy)>250
        if ob.hide_render!=hidden:ob.hide_render=hidden
    if name!=slug:
        scene.render.resolution_x=1050
        scene.render.resolution_y=700

    scene.camera=cam
    scene.cycles.samples=samples
    scene.render.filepath=str(out/(name+'.jpg'))
    bpy.ops.render.render(write_still=True)
shoot(slug,build.camera('Survey',(x+offset[0],y+offset[1],z),(x,y,3),lens),x,y)
if plan.SEED==23 and k==2:
    for key,camera in [('bridge','Lake crossing'),('lawn','Common lawn'),('boardwalk','Wetland walk')]:
        cam=build.cameras.objects[camera]
        shoot(key,cam,cam.location.x,cam.location.y)
    for key,pos,at,lens in [
        ('swings',(-354.7,121.4,1.38),(-350.6,125,1.25),29),
        ('shelter',(-358,96,1.75),(-352.2,102,2.25),27),
        ('basketball',(190,-46,2.4),(182,-40,2.1),27),
        ('pavilion',(186,-27,2.04),(193,-20,2.25),26)]:
        shoot(key,build.camera(key,pos,at,lens),*pos[:2],samples=8)
if plan.SEED==23 and k==0:
    shoot('shaded-walk',build.camera('Under the canopy',(x-15,-34,1.78),(x-14,12,4.6),24),x,y)
# Fixed street addresses correspond to the distributed layout only.
if plan.SEED==23:
    studies=[
        [('bus-stop',(-117.8,-156.6,1.79),(-111.6,-151.5,1.61),27)],
        [('quay',(-39.9,48.6,1.13),(-47,58.4,.82),27)],
        [('heave',(16,-323,1.25),(22,-319,1.19),26),
         ('curb',(8,-318,1.56),(21,-315,1.47),32),
         ('loading',(23,-201.7,1.49),(17.8,-196.9,1.28),26),
         ('motor',(13,-240,1.14),(18,-235.6,1.21),31)]
    ]
    for key,pos,at,lens in studies[k]:
        shoot(key,build.camera(key,pos,at,lens),*pos[:2],samples=6)

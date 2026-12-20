"""Small, staged views of real building and landscape assets without loading a city."""
import os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import district_scene as ds
from district_scene import bpy,build,geo,land,place,b,frame,plan,out,pi

def add(index,x=0,y=0,yaw=0,state='intact'):
    m=models[index-1]
    key=m.code+' '+m.use+' '+state
    with bpy.data.libraries.load(str(out/('pack%02d.blend'%((index-1)//100))),link=True) as (src,dst):
        dst.collections=[key]
    return place(dst.collections[0],x,y,0,yaw)

def shot(key,pos,at,lens=27,inside=False):
    scene.camera=build.camera(key,pos,at,lens)
    scene.view_settings.exposure=(1.94 if hit else .47) if inside else .5
    scene.cycles.samples=8 if inside else 4
    scene.render.filepath=str(out/(key+'.jpg'))
    bpy.ops.render.render(write_still=True)

build.setup()
scene=bpy.context.scene
scene.render.resolution_x=900
scene.render.resolution_y=600
build.cameras=bpy.data.collections.new('Views')
scene.collection.children.link(build.cameras)
land.init()
geo.start('Study')
models=plan.designs()
target=os.environ['PHOTO']
b((0,0,-.273),(600,600,.246),'tarmac')
if target.isdigit():
    index=int(target)
    state=os.getenv('VIEW_STATE','intact')
    hit=state=='major'
    key='B%04d-'%index+state
    with frame((15,23,0)):ds.standard_block(5,hit)
    ds.avenue(15,-17,0)
    ds.avenue(-25,23,pi/2)
    geo.flush()
    add(index,state=state)
    add(83,30,0,0,state)
    add(519,0,46,pi,state)
    add(707,30,46,pi,state)
    h=models[index-1].height
    if h>20:
        shot(key,(-22-h*.35,-23-h*1.34,h*.71),(0,1,h*.53),30)
    elif index==966:
        shot(key,(17,-30,5.5),(1,-4,5.92),24)
    else:
        shot(key,(-20-h*.22,-32-h*.39,h*.58),(1,-2,h*.44),32)
    if index==966:
        shot('shelves-'+state,(-2.3,-5.82,1.81),(-6.11,-.594,1.19),19,True)
        shot('reading-'+state,(2.04,-5.91,1.68),(6.14,-1.043,1.148),20,True)
        shot('alley-'+state,(-18.05,22.53,2.048),(5,22.87,4.07),19)
else:
    k,j=map(int,target.split('-'))
    # Use the reference set for the review sheets even for a custom layout.
    kind,w,d={ (0,5):('pocket',20,22),(0,9):('terrace',58,21),
        (0,0):('orchard',60,60),(0,1):('promenade',60,140),
        (0,2):('garden',60,60),(0,3):('play',60,60),(0,4):('court',60,60),
        (2,1):('greenway',60,140),(2,0):('metropolitan',140,140),(2,2):('sports',140,60),(2,3):('lake',60,140)}[k,j]
    from park_design import sidewalk
    if kind not in ('pocket','terrace'):sidewalk(w,d)
    else:b((0,0,-.116),(w+8,d+8,.232),land.LIME)
    land.park(kind,w,d,j+21+100*k,False)
    geo.flush()
    if kind=='pocket':
        for s in (-1,1):
            add(519 if s>0 else 83,s*26,-5)
        add(210,0,31)
        shot(kind,(3,-21,11),(0,0,.8),24)
    else:
        for i in range(-4,5):
            add((1,149,270,321,767,930,550,83,412)[i],30*i,d/2+24)
        if kind=='metropolitan':shot(kind,(42,-125,130),(0,-1,0),24)
        elif d>w:shot(kind,(104,-76,88),(0,0,0),26)
        elif w>d*2:shot(kind,(26,-w*.842,w*.76),(0,0,0),30)
        else:shot(kind,(20,-53,51),(0,-1,0),24)
        if kind=='play':shot('playground',(2,-4,3.86),(0,5,1.42),18)

"""Batch renderer for the authored cameras. Defaults to the complete review."""
import bpy,os,sys,time
from pathlib import Path
scene=bpy.context.scene
root=Path(__file__).resolve().parent
out=Path(os.environ.get('REVIEW_DIR',root/'results'/'frames'))
out.mkdir(parents=True,exist_ok=True)
state=scene['condition']
cameras=bpy.data.collections['00 · Matched views'].objects
selected=os.getenv('VIEWS','').split(',')
for name in (selected if selected!=[''] else list(cameras.keys())):
    start=time.time()
    scene.camera=cameras[name]
    large='-' not in name
    inside='room' in name
    width=int(os.getenv('WIDTH', (1440 if large else 800)))
    scene.render.resolution_x=width
    scene.render.resolution_y=int(width*(1.19 if name.split('-')[0] in ('Meridian','Pearl') and not inside else .88 if name.split('-')[0] in ('Northline','Harbor') and not inside else .84 if name=='District' or name.startswith('Block') else .7))
    scene.cycles.samples=int(os.getenv('SAMPLES',5 if inside else 4))
    scene.render.filepath=str(out/(state+'_'+name+'.jpg'))
    bpy.ops.render.render(write_still=True)
    print('FRAME',state,name,round(time.time()-start,2),flush=True)

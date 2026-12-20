"""Run from Blender in background mode, see README.md."""
import os,sys,math,time,json
from pathlib import Path
import bpy
from mathutils import Vector,Matrix
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root))
import geo,architecture,streets,interiors,quake
from district import sites,STATES,DAMAGE_SEED,ALLEY_VIEWS
import brownstone
output=Path(os.getenv('URBAN_OUTPUT',str(root/'results')))
output.mkdir(parents=True,exist_ok=True)
state=os.getenv('STATE','intact')
scenario=STATES.index(state)
scene=bpy.context.scene

def setup():
    global scene
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.render.engine='CYCLES'
    scene.unit_settings.system='METRIC'
    scene.cycles.samples=6
    scene.cycles.max_bounces=3
    scene.cycles.diffuse_bounces=2
    scene.cycles.glossy_bounces=1
    scene.cycles.transparent_max_bounces=12
    scene.cycles.use_denoising=True
    scene.cycles.use_light_tree=True
    scene.cycles.sample_clamp_indirect=3
    scene.render.use_persistent_data=True
    scene.render.resolution_percentage=100
    scene.render.image_settings.file_format='JPEG'
    scene.render.image_settings.quality=91
    scene.view_settings.view_transform='AgX'
    scene.view_settings.look='AgX - Medium High Contrast'
    scene.view_settings.exposure=.32
    scene.world=bpy.data.worlds.new('Daylight')
    scene.world.use_nodes=True
    nt=scene.world.node_tree
    nt.nodes['Background'].inputs[0].default_value=(.52,.692,.97,1)
    nt.nodes['Background'].inputs[1].default_value=.49
    sun=bpy.data.lights.new('Sun','SUN')
    sun.energy=3.25;sun.angle=.085;sun.color=(1,.85,.686)
    ob=bpy.data.objects.new('Late morning',sun)
    scene.collection.objects.link(ob)
    ob.rotation_euler=Vector((.56,.72,-1)).to_track_quat('-Z','Y').to_euler()
    scene['source']='Procedural geometry only. See ASSETS.md for OSM measurement attribution.'
    scene['condition']=state
    scene['scenario']=scenario
    scene['damage_seed']=str(DAMAGE_SEED)
    bpy.context.preferences.filepaths.save_version=0
    geo.init();architecture.finishes()

def camera(name,pos,at,lens=28,ortho=0):
    d=bpy.data.cameras.new(name);d.lens=lens;d.clip_start=.045;d.clip_end=1000
    if ortho:d.type='ORTHO';d.ortho_scale=ortho
    o=bpy.data.objects.new(name,d);cameras.objects.link(o)
    o.location=pos;o.rotation_euler=(Vector(at)-Vector(pos)).to_track_quat('-Z','Y').to_euler()
    return o

def shots():
    global cameras
    cameras=bpy.data.collections.new('00 · Matched views')
    scene.collection.children.link(cameras)
    scene.camera=camera('District',(-92,-239,322),(0,0,12),ortho=254)
    camera('Junction',(-4.3,-5.1,1.66),(17,14,5),22)
    camera('Service',(-69,-39.48,1.72),(-41,-40,4.8),21)
    camera('Court',(10.4,39.78,3.8),(30,40,5.9),21)
    for name,view in ALLEY_VIEWS.items():camera(name,*view)
    camera('Aerial',(-178,-202,141),(0,0,18),34)
    camera('Road',(-10,-3.4,3.3),(2,.3,-.55),24)
    camera('Crossing',(11,5.2,4.5),(-2,0,-.5),27)
    camera('Pavement',(5,-16,29),(0,0,-.15),29)
    camera('Subsidence',(3,-22,2.2),(0,-34,-.6),25)
    camera('Curb',(-10,3.6,1.3),(-5,7.9,.16),25)
    camera('Skyline',(-119,-165,47),(0,0,24),27)
    for b in ('SW','SE','NW','NE'):
        x,y=(40 if b[1]=='E' else -40),(40 if b[0]=='N' else -40)
        sign=1 if y>0 else -1
        camera('Block'+b,(x+26,y+sign*94,140),(x,y,10),ortho=114 if b!='SE' else 136)
    for s in sites:
        xf=geo.transform(s.origin,(0,0,s.angle))
        def world(v):return xf@Vector(v)
        h=s.levels*3.6
        high=h+{1:15,11:12,2:6,4:6,13:9,7:4,0:4,3:5}.get(s.index,1)
        if s.levels>=7:
            k=high*.5
            o=camera(s.name+'-front',world((-19,-94,k+13)),world((0,-2,k)),ortho=high+(18 if s.index==9 else 12))
            o.data.clip_start=76
            o=camera(s.name+'-roof',world((27,93,h+48)),world((0,5,h*.64)),ortho=max(55,.92*high))
            o.data.clip_start=78
        else:
            z=max(6.65,high*.47)
            o=camera(s.name+'-front',world((-5.4,-24.85,z)),world((0,-6.5,z)),min(507/(s.width+6),394/(high+2.8)))
            o.data.clip_start=6.7
            o=camera(s.name+'-roof',world((12,27,h+20)),world((0,6,h*.68)),20)
            o.data.clip_start=12
        positions=brownstone.views(s) if s.index in (8,15) else interiors.views(s.i)
        for j,(l,p,t,lens) in enumerate(positions):
            if s.index==6 and l==0:p,t=(.85,-5.1,1.63),(-5.2,-.13,1.18)
            def locate(v):
                q=Vector(v)+Vector((0,0,l*3.6))
                if s.grade(scenario)>=2:q=quake.field(s,s.grade(scenario))(q)
                return world(q)
            camera(s.name+'-room'+str(j+1),locate(p),locate(t),lens)
        if s.name=='Linden':
            camera('Stairs',world((7.58,11.45,1.5)),world((7.24,15.68,2.29)),18)
            camera('Detail',world((-10.77,-16.43,2.73)),world((-6,-6.45,4.05)),28)
            camera('Plant',world((-9.7,10.25,h+4.95)),world((-3.94,3.14,h+2)),22)
    scene.render.resolution_x=1440
    scene.render.resolution_y=1210
    for a in bpy.context.screen.areas if bpy.context.screen else []:
        if a.type=='VIEW_3D':
            v=a.spaces.active
            v.clip_end=2000;v.region_3d.view_distance=192
            v.overlay.show_overlays=False
            v.shading.color_type='MATERIAL'
            v.shading.show_cavity=True
            v.shading.cavity_type='WORLD'
            v.region_3d.view_perspective='CAMERA'

def build():
    setup()
    geo.start('01 · Public realm')
    streets.streets(scenario)
    geo.flush()
    for s in sites:
        print('BUILD',s.name,flush=True)
        architecture.building(s,s.grade(scenario))
        geo.parent['grade']=s.grade(scenario)
        geo.parent['floors']=s.levels
    shots()
    bpy.context.view_layer.update()
    stats={'objects':len(scene.objects),'faces':sum(len(m.polygons) for m in bpy.data.meshes),
      'lights':len(bpy.data.lights),'cameras':len(cameras.objects),'materials':len(bpy.data.materials),
      'glass':sum(1 for o in scene.objects if o.get('transparency'))}
    stats['damage_seed']=DAMAGE_SEED
    print('TOTALS',stats,flush=True)
    (output/(state+'.json')).write_text(json.dumps(stats,indent=2))
    bpy.ops.wm.save_as_mainfile(filepath=str(output/(state+'.blend')),compress=True)
if __name__=='__main__':build()

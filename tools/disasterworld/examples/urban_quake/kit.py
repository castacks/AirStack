"""Build stand-alone Blender asset collections from the district's constructors."""
import sys,os,random
from pathlib import Path
import bpy
from mathutils import Vector
sys.path.insert(0,str(Path(__file__).resolve().parent))
import build,geo,interiors as I,streets as S,roofs as R,annex
from geo import frame,box,rod,light

build.setup()
sc=bpy.context.scene
sc['condition']='Shared kit'
R.finishes()
geo.material('go','#47F88D',emit=3.6)
geo.material('stop','#FF3220',emit=3.9)
geo.material('tyre','#1C1D21',rough=.81,noise=.44,scale=21)
for m in S.AUTO:geo.material(m,m,rough=.21,metal=.38)
I.I,I.L,I.D,I.T,I.A,I.R,I.Q=0,0,False,I.colors[0],I.accents[0],random.Random(503),random.Random(225)
def pendants():
    for j in range(-1,2):
        x=j*1.69
        z=2.413+.113*(j!=0)
        I.cyl(x,0,z+.18,.014,3.155-z,I.ink,6)
        I.cyl(x,0,3.26,.105,.08,I.ink)
        I.cyl(x,0,z,.253,.246,I.ink,18,.068)
        I.cyl(x,0,z-.018,.238,.019,'warm',18)
    light((0,0,2.345),310,2.95,(1,.736,.477))
def station():
    I.desk(0,0,1.62,.85)
    I.screen(0,.11,.767)
    I.chair(0,-.79,3.14159)
def steps():
    annex.stair(0,I.T)
def strip():
    annex.fitting(0,0,3.3,180)
def fallen_stack():
    I.D,I.alternate=True,False
    try:
        with frame((6,2.427,0)):
            I.shelving(-6,-2.427,1.927)
    finally:
        I.D=False
def loose_cartons():
    S.boxes(110,True)
    for j in range(3):
        with frame((-.56+j*.73,-.91-.42*(j%2),.263),rot=(0,1.570796,.31*j)):
            S.carton(random.Random(110+j))

assets=[
 ('Street','Signal',S.signal,(True,False)),
 ('Street','Signal - displaced',S.signal,(False,True)),
 ('Street','Lamp',S.lamp,(False,)),('Street','Lamp - fallen',S.lamp,(True,)),
 ('Street','Hydrant',S.hydrant,()),('Street','Slatted bench',S.bench,()),
 ('Street','Bicycle and rack',S.bike,()),('Street','Litter basket',S.litter,()),
 ('Street','Tree in grate',S.shade_tree,(4,1.18)),('Street','Tree in grate - autumn',S.shade_tree,(5,1.12)),
 ('Service','Dumpster',S.dumpster,(False,)),('Service','Dumpster - open',S.dumpster,(True,)),
 ('Service','Pallet and boxes',S.boxes,(110,)),
 ('Vehicle','Sedan',S.car,(S.AUTO[2],0)),('Vehicle','Five-door',S.car,(S.AUTO[0],1)),
 ('Vehicle','Panel van',S.car,(S.AUTO[3],2)),('Vehicle','Five-door - crushed',S.car,(S.AUTO[0],1,True)),
 ('Rooftop','Water tank',R.timber_tank,(1,False)),('Rooftop','Water tank - damaged',R.timber_tank,(1,True)),
 ('Rooftop','Air handler',R.rooftop_unit,(0,0,0)),('Rooftop','Air handler - shifted',R.rooftop_unit,(0,0,0,True)),
 ('Rooftop','Photovoltaic array',R.solar,(2,3)),('Rooftop','Antenna',R.mast,(4,False)),
 ('Service','AC condenser',R.split_ac,(0,0,False)),('Service','AC condenser - hanging',R.split_ac,(0,0,True)),
 ('Service','Fire escape',R.escape,(3,False)),('Service','Fire escape - damaged',R.escape,(3,True)),
 ('Interior','Return stair',steps,()),('Interior','Bookcase',I.shelving,(0,0)),
 ('Interior','Plant stand',I.shelving,(0,0,1.8,'pots')),('Interior','Chair',I.chair,(0,0)),
 ('Interior','Chair - fallen',I.chair,(0,0,0,True)),('Interior','Sofa',I.sofa,(0,0)),
 ('Interior','Workstation',station,()),('Interior','Potted plant',I.foliage,(0,0,0)),
 ('Interior','Café table',I.coffee,(0,0)),('Interior','Art panel',I.art,(0,0,0,1.254,1.309)),
 ('Interior','Bread display',I.patisserie,()),('Lighting','Pendant trio',pendants,()),
 ('Lighting','Linear ceiling light',strip,()),
 ('Interior','Fallen bookcase and books',fallen_stack,()),
 ('Service','Displaced cartons',loose_cartons,()),
 ('Service','Tied bag',S.refuse,(0,0,0,.294)),
 ('Interior','Overturned coffee table',I.coffee,(0,0,True))]
for idx,(category,name,func,params) in enumerate(assets):
    label=category+' · '+name
    geo.start(label)
    func(*params)
    geo.flush()
    col=geo.parent
    bpy.context.view_layer.update()
    pts=[o.matrix_world@Vector(p) for o in col.objects if o.type=='MESH' for p in o.bound_box]
    lo,hi=[Vector(tuple(f(p[j] for p in pts) for j in range(3))) for f in (min,max)]
    center=(lo+hi)*.5;center.z=hi.z if category=='Lighting' else lo.z
    if 'AC condenser' in name or 'Fire escape' in name:center.y=7
    col.instance_offset=center
    col.asset_mark()
    col.asset_data.description=label+' | generated in metres'
    col.asset_data.tags.new(category)
    col.asset_data.tags.new('DisasterWorld')
    sc.collection.children.unlink(col)
    ob=bpy.data.objects.new(label,None)
    ob.instance_type='COLLECTION';ob.instance_collection=col
    ob.location=((idx%8-3.5)*9,(2-idx//8)*8,3.34 if category=='Lighting' else 0)
    ob.empty_display_size=.14
    sc.collection.objects.link(ob)
if bpy.context.screen:
    for area in bpy.context.screen.areas:
        if area.type=='VIEW_3D':
            v=area.spaces.active
            v.shading.color_type='MATERIAL'
            v.shading.show_cavity=True
            v.overlay.show_overlays=False
            v.region_3d.view_distance=70
            v.region_3d.view_rotation=Vector((0,1,-1.25)).to_track_quat('-Z','Y')
sc['collection_assets']=len(assets)
assert len(assets)==44
assert not any(o.type=='FONT' for o in bpy.data.objects)
bpy.ops.wm.save_as_mainfile(filepath=str(build.output/'kit.blend'),compress=True)

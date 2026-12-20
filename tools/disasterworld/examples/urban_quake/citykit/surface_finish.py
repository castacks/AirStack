"""Site-wide Cycles finish pass, including appended collections and their interiors.

All noise and bump dimensions are in metres. Source graphs retain their authored
course lines, grain, glazing, dust and seasonal colours. Versioned so instancing
a finished collection in a scene never compounds the treatment.
"""
from collections import Counter
import math,re
import bpy
import ground_finish
import window_glass

VERSION=1
# Horizontal and vertical frequency, bump distance, tint variation, roughness
# spread, edge radius. Independent of the scene's damage seed.
SPEC={
    'masonry':(56,61,.0029,.42,.21,.0038),
    'aggregate':(78,74,.0027,.42,.22,.003),
    'render':(98,101,.0011,.24,.16,.0022),
    'metal':(66,14,.00026,.18,.21,.0016),
    'timber':(2.6,69,.0011,.48,.23,.0024),
    'siding':(3.2,73,.00081,.27,.15,.0021),
    'fabric':(182,162,.00082,.35,.14,.004),
    'floor':(52,57,.00065,.21,.24,.0006),
    'bitumen':(94,100,.0036,.34,.2,0),
    'soil':(63,55,.0042,.47,.18,0),
    'rubble':(45,47,.0036,.48,.23,.0024),
    'rubber':(94,93,.00058,.16,.2,.001),
    'enamel':(110,114,.00026,.16,.15,.0016),
    'ceramic':(83,86,.00036,.2,.22,.0019),
    'leaf':(47,65,.00032,.24,.12,0),
}
SOFT={'#205751','#215c75','#954834','#193d51','#465936','#98472f','#39706f','#a74332',
      '#586c76','#8e6d52','#f4ecda','#bc764e','#47676b','#d9d3bc','#e2dac3','#c7b391'}
WOOD={'#bc926a','#b38a65','#d3ab7d','#cda478','#96755c','#875132','#795342','#a98056','#83553a',
      '#b48d60','#cda97d','#a65b44','#ab7750','#b68d5c','#b5894a','#bb905f'}
ROAD={'#b6b3a9','#bebaae','#b9b6ae','#bbb8af','#b1b2ac'}
def category(name,bs):
    n=name.lower()
    if n.startswith(('automotive','vehicle','car paint','tire','headlamp','brake lens','reflector')):return 'vehicle'
    if n.startswith(('brick','cladding')):return 'masonry'
    if n.startswith(('cast','concrete','park granite','park paving','quay')) or n in ROAD:return 'aggregate'
    if n.startswith(('lap boards','porch siding')):return 'siding'
    if n.startswith(('water','channel','wet asphalt','storm pool','suspended silt','jet','wet stone')):return 'water'
    if n.startswith(('plaster','white','gypsum','stucco')):return 'render'
    if n.startswith(('plank','oak','walnut','cedar','treated timber','deck','slats','wood','storm wood')) or n in WOOD:return 'timber'
    if n.startswith(('upholstery','canvas','pulled canvas','curtain','fabric','linen','carpet')) or n in SOFT:return 'fabric'
    if n.startswith(('terrazzo','stone floor')):return 'floor'
    if n.startswith(('tarmac','service','gutter','patch','roof membrane','composition shingle','asphalt','shingles','cut asphalt','tar seam')):return 'bitumen'
    if n.startswith(('foliage','leaves')):return 'leaf'
    if n.startswith(('turf','bark','park loam','meadow','soil','summer lawn','rye lawn','common grass','park gravel','sand','furrowed','silver bark')):return 'soil'
    if any(t in n for t in ('dust','collapse','debris','broken','chip','base rock','rubble','fracture','shatter','spall','mortar')):return 'rubble'
    if 'rubber' in n or 'tyre' in n:return 'rubber'
    if n.startswith(('steel','brass','oxide','panel','zinc','roof •','rebar')) or bs.inputs['Metallic'].default_value>.1:return 'metal'
    if n in ('#eeeeea','#e7e3d7','#fffbee','#eeeae1','#fcf5ed','#ebe7db'):return 'ceramic'
    return 'enamel'


def finish(mat,d=None):
    if mat.library or not mat.use_nodes:return 'linked' if mat.library else 'solid'
    nt=mat.node_tree
    link=nt.links.new
    name=re.sub(r'(?:\.\d{3,})+$','',mat.name)
    # Repair legacy glazing even on already finished, appended assets.
    if window_glass.is_pane(mat):
        window_glass.clear(mat)
        mat['dw_finish'] = 'optical'
        mat['dw_finish_version'] = VERSION
        return 'optical'
    # Appended packs already carry version 1 of the general finish pass.
    # Upgrade only the ground graphs, never double up the building shaders.
    # In the public material table 'concrete' is used for curbs, steps
    # and aprons. Keep same-named building pack surfaces independent.
    ground=name.lower() in ground_finish.COLORS and (name!='concrete' or (d and mat.name=='concrete'))
    if ground and (mat.get('dw_ground_version')!=ground_finish.VERSION or
                   d and mat.get('dw_ground_seed')!=str(d['seed'])):
        ground_finish.Ground(mat,name.lower(),d)
    elif mat.get('dw_finish_version')==VERSION:return mat['dw_finish']
    bs=next((n for n in nt.nodes if n.type=='BSDF_PRINCIPLED'),None)
    if not bs:kind='optical'
    elif bs.inputs['Emission Strength'].default_value>0:kind='emissive'
    else:kind=category(name,bs)
    mat['dw_finish']=kind
    mat['dw_finish_version']=VERSION
    if mat.get('dw_ground'):return kind
    def node(t,x,y):
        o=nt.nodes.new('ShaderNode'+t)
        o.location=x,y
        return o
    def source(socket,target):
        if socket.links:link(socket.links[0].from_socket,target)
        else:target.default_value=socket.default_value
    def noise(vector,freq,x,y,detail):
        n=node('TexNoise',x,y)
        n.inputs['Scale'].default_value=freq
        n.inputs['Detail'].default_value=detail
        n.inputs['Roughness'].default_value=.66
        link(vector,n.inputs[0])
        return n.outputs[0]
    def ramp(v,lo,hi,x,y):
        n=node('MapRange',x,y)
        for key,value in zip(('From Min','From Max','To Min','To Max'),(.27,.73,lo,hi)):
            n.inputs[key].default_value=value
        link(v,n.inputs[0])
        return n.outputs[0]
    if kind not in SPEC:return kind
    freq,vertical,height,tint,width,edge=SPEC[kind]
    original=bs.inputs['Base Color']
    rough=bs.inputs['Roughness']
    # A slightly less saturated palette keeps the original albedo variation
    # while leaving glass, signalling colours and emissive sources alone.
    tone=node('HueSaturation',-180,550)
    tone.inputs['Saturation'].default_value=.91 if kind=='masonry' else .81 if kind in ('leaf','enamel','fabric') else .92
    tone.inputs['Value'].default_value=.77 if kind=='masonry' else .95 if kind!='render' else .89
    source(original,tone.inputs['Color'])
    local=node('TexCoord',-1740,-900).outputs['Object']
    vector=node('VectorMath',-1510,-900)
    vector.operation='MULTIPLY'
    vector.inputs[1].default_value=(freq,vertical,vertical)
    link(local,vector.inputs[0])
    grain=noise(vector.outputs[0],1,-1290,-900,3.1)
    broad=node('VectorMath',-1500,-1460)
    broad.operation='MULTIPLY'
    facade=kind in ('masonry','aggregate','render','siding','metal')
    broad.inputs[1].default_value=(3.6,3.6,.46) if facade else (.67,.67,.67)
    link(node('NewGeometry',-1750,-1460).outputs['Position'],broad.inputs[0])
    weather=noise(broad.outputs[0],1.13,-1270,-1460,5.1)
    mix=node('MixRGB',-1000,-1100)
    mix.inputs[0].default_value=.53
    link(grain,mix.inputs[1]);link(weather,mix.inputs[2])
    detail=mix.outputs[0]
    multiply=node('MixRGB',100,400)
    multiply.blend_type='MULTIPLY'
    multiply.inputs[0].default_value=1
    link(tone.outputs[0],multiply.inputs[1])
    link(ramp(detail,1-tint,1+tint*.67,-710,-1190),multiply.inputs[2])
    link(multiply.outputs[0],original)
    if kind in ('masonry','aggregate','siding','render'):
        # Directional weather streaks and accumulated grime in sheltered edges.
        dirt=node('AmbientOcclusion',-200,1350)
        dirt.samples=3
        dirt.inputs['Distance'].default_value=.32
        stain=node('MixRGB',15,1100)
        stain.inputs[0].default_value=.55
        link(ramp(weather,.37,1.06,-460,1580),stain.inputs[1])
        link(dirt.outputs['AO'],stain.inputs[2])
        dull=node('MixRGB',310,985)
        dull.blend_type='MULTIPLY'
        dull.inputs[0].default_value=.48
        link(multiply.outputs[0],dull.inputs[1])
        link(stain.outputs[0],dull.inputs[2])
        link(dull.outputs[0],original)
    if kind=='fabric':
        bs.inputs['Sheen Weight'].default_value=.29
        bs.inputs['Sheen Roughness'].default_value=.73
        rough.default_value=.79
    elif kind=='floor':rough.default_value=.36
    elif kind in ('masonry','aggregate','soil','bitumen','rubble'):rough.default_value=.84
    elif kind=='ceramic':rough.default_value=.28
    elif kind=='siding':rough.default_value=.56
    elif kind=='timber':rough.default_value=.51
    if not rough.links:
        base=rough.default_value
        link(ramp(detail,max(.09,base-width*.67),min(.98,base+width*.62),-505,-1060),rough)
    if kind in ('masonry','aggregate'):
        # Recess the mortar, and break the straight joint line by sub-mm
        # offsets in the projection. Preserve the incoming brick colour mix.
        tile=next((n for n in nt.nodes if n.type=='TEX_BRICK'),None)
        if tile:
            tile.inputs['Mortar Size'].default_value=.005 if kind=='masonry' else .0035
            tile.inputs['Mortar Smooth'].default_value=.6
            tile.inputs['Mortar'].default_value=(.26,.236,.204,1) if kind=='masonry' else (.204,.19,.16,1)
            wiggle=node('VectorMath',-1060,1020)
            wiggle.operation='SCALE'
            wiggle.inputs['Scale'].default_value=.004
            link(grain,wiggle.inputs[0])
            add=node('VectorMath',-820,1020)
            add.operation='ADD'
            source(tile.inputs[0],add.inputs[0])
            link(wiggle.outputs[0],add.inputs[1]);link(add.outputs[0],tile.inputs[0])
        for n in nt.nodes:
            if n.type=='BUMP':n.inputs['Distance'].default_value=min(.006,n.inputs['Distance'].default_value)
    bump=node('Bump',-115,-870)
    bump.inputs['Strength'].default_value=.4
    bump.inputs['Distance'].default_value=height
    link(grain,bump.inputs['Height'])
    normal=bs.inputs['Normal']
    if normal.links:link(normal.links[0].from_socket,bump.inputs['Normal'])
    if edge and kind not in ('enamel','rubber'):
        bevel=node('Bevel',135,-670)
        bevel.samples=3
        bevel.inputs['Radius'].default_value=edge
        link(bump.outputs[0],bevel.inputs['Normal']);link(bevel.outputs[0],normal)
    else:link(bump.outputs[0],normal)
    # Supply a useful constant fallback for delegates without Cycles nodes.
    if original.links:original.default_value=mat.diffuse_color
    bs.location=(465,80)
    for n in nt.nodes:
        if n.type=='OUTPUT_MATERIAL':n.location=(955,80)
    return kind


def daylight(scene):
    if not scene.world or not scene.world.use_nodes or scene.world.get('dw_daylight'):return
    nt=scene.world.node_tree
    bg=nt.nodes.get('Background')
    if not bg:return
    sky=nt.nodes.new('ShaderNodeTexSky')
    sky.sky_type='NISHITA'
    sky.sun_disc=False
    sky.sun_elevation=math.radians(43)
    sky.sun_rotation=math.radians(128)
    sky.air_density=1.15
    sky.dust_density=2.15
    sky.location=(-570,120)
    nt.links.new(sky.outputs[0],bg.inputs['Color'])
    bg.inputs['Strength'].default_value=.225
    for lamp in scene.objects:
        if lamp.type=='LIGHT' and lamp.data.type=='SUN' and not lamp.data.library:
            lamp.data.angle=.055
            lamp.data.energy=3.38
            lamp.data.color=(1,.913,.815)
    scene.world['dw_daylight']=True
    scene.cycles.max_bounces=6
    scene.cycles.diffuse_bounces=3
    scene.cycles.glossy_bounces=3
    scene.cycles.samples=20
    scene.cycles.use_denoising=True


def apply(d=None):
    ground_finish.road_coordinates(d)
    window_glass.separate_shards()
    stats=Counter(finish(m,d) for m in bpy.data.materials if m.users)
    daylight(bpy.context.scene)
    print('FINISHES',sum(stats.values()),dict(stats),flush=True)
    return stats

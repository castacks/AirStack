"""Metre-scale finishes for the linked city kit. No texture files required."""
import geo
import window_glass
from botany import weather


def glazing():
    """Mark the kit's physical panes and give them neutral transmission."""
    mat = geo.mats['glass']
    mat['glazed'] = True
    window_glass.clear(mat)


def courses(name,a,b,w,h,joint,grain,offset,rough):
    """Parquet, grouted tile or overlapping roof membranes on upward faces."""
    if name in geo.mats:return
    geo.material(name,a,rough)
    nt=geo.mats[name].node_tree
    def node(kind,x,y):
        n=nt.nodes.new('ShaderNode'+kind)
        n.location=x,y
        return n
    link=nt.links.new
    p=node('TexCoord',-1540,0).outputs['Object']
    tile=node('TexBrick',-1190,230)
    tile.offset=offset
    tile.offset_frequency=3 if offset else 2
    for key,val in [('Color1',(*geo.rgb(a),1)),('Color2',(*geo.rgb(b),1)),
                    ('Mortar',tuple(.44*x for x in geo.rgb(a))+(1,)),('Scale',1),
                    ('Mortar Size',joint),('Mortar Smooth',.36),('Brick Width',w),('Row Height',h)]:
        tile.inputs[key].default_value=val
    link(p,tile.inputs[0])
    stretch=node('VectorMath',-1300,-310)
    stretch.operation='MULTIPLY'
    stretch.inputs[1].default_value=grain
    link(p,stretch.inputs[0])
    noise=node('TexNoise',-1030,-330)
    noise.inputs['Scale'].default_value=19
    noise.inputs['Detail'].default_value=4
    link(stretch.outputs[0],noise.inputs[0])
    tint=node('MixRGB',-760,200)
    tint.blend_type='MULTIPLY'
    tint.inputs[0].default_value=.53
    link(tile.outputs[0],tint.inputs[1])
    link(noise.outputs[0],tint.inputs[2])
    sep=node('SeparateXYZ',-900,480)
    link(node('NewGeometry',-1180,590).outputs['Normal'],sep.inputs[0])
    finish=node('MixRGB',-460,330)
    finish.inputs[1].default_value=(*geo.rgb('#d2cab9'),1)
    link(sep.outputs[2],finish.inputs[0])
    link(tint.outputs[0],finish.inputs[2])
    bs=nt.nodes['Principled BSDF']
    link(finish.outputs[0],bs.inputs[0])
    bump=node('Bump',-520,-190)
    bump.inputs['Distance'].default_value=.0035
    bump.inputs['Strength'].default_value=.57
    bump.invert=True
    link(tile.outputs[1],bump.inputs['Height'])
    link(bump.outputs[0],bs.inputs['Normal'])


def patina(name,streak=.28):
    """Combine local relief with uneven rain streaking in world coordinates."""
    m=geo.mats[name]
    if m.get('patina'):return
    m['patina']=True
    nt=m.node_tree
    bs=nt.nodes.get('Principled BSDF')
    def node(kind,x,y):
        n=nt.nodes.new('ShaderNode'+kind)
        n.location=x,y
        return n
    link=nt.links.new
    p=node('NewGeometry',-1450,810)
    scale=node('VectorMath',-1230,810)
    scale.operation='MULTIPLY'
    scale.inputs[1].default_value=(2.1,2.1,.31)
    link(p.outputs['Position'],scale.inputs[0])
    noise=node('TexNoise',-1040,810)
    noise.inputs['Scale'].default_value=1.32
    noise.inputs['Detail'].default_value=5
    link(scale.outputs[0],noise.inputs[0])
    ramp=node('ValToRGB',-812,780)
    link(noise.outputs[0],ramp.inputs[0])
    for e,t,c in zip(ramp.color_ramp.elements,(.29,.57),((.21,.183,.142,1),(1,1,1,1))):
        e.position=t
        e.color=c
    mult=node('MixRGB',-274,620)
    mult.blend_type='MULTIPLY'
    mult.inputs[0].default_value=streak
    if bs.inputs[0].links:link(bs.inputs[0].links[0].from_socket,mult.inputs[1])
    else:mult.inputs[1].default_value=m.diffuse_color
    link(ramp.outputs[0],mult.inputs[2])
    link(mult.outputs[0],bs.inputs[0])


def building():
    glazing()
    for i in range(6):
        for k in ('brick','cast','panel'):
            patina(k+str(i),.39 if k!='panel' else .23)
    for k in ('plaster','concrete','dust','zinc'):patina(k,.26)
    courses('plank floor','#ac7c56','#dfb985',1.77,.146,.0022,(.24,5,1),.39,.5)
    courses('stone floor','#b5ada0','#d9d4c8',.609,.609,.003,(1,1,1),0,.48)
    courses('roof membrane','#5b5650','#77736e',7.7,1.21,.012,(1,1,1),.34,.89)
    weather('pulled canvas','#a6977e','#ebdfc9',5,94,.003)
    weather('soil','#32271e','#68553d',5,39,.016)
    weather('rubber mat','#252525','#52514c',4,94,.009)
    weather('mortar chips','#635951','#b5aca0',6,64,.019)
    weather('oxide','#412e26','#a46647',4,34,.009,.72,(1,1,.43),.33)
    weather('upholstery','#284447','#536662',3,135,.002)
    weather('terracotta pot','#88482d','#b37658',2,47,.004)
    for name in ('oak','walnut'):
        nt=geo.mats[name].node_tree
        noise=next(n for n in nt.nodes if n.type=='TEX_NOISE')
        if noise.inputs[0].links[0].from_node.type=='VECT_MATH':continue
        scale=nt.nodes.new('ShaderNodeVectorMath')
        scale.operation='MULTIPLY'
        scale.location=(-1250,-150)
        scale.inputs[1].default_value=(.28,5.6,4.1)
        nt.links.new(noise.inputs[0].links[0].from_socket,scale.inputs[0])
        nt.links.new(scale.outputs[0],noise.inputs[0])
        noise.inputs['Distortion'].default_value=.72
        next(n for n in nt.nodes if n.type=='BUMP').inputs['Distance'].default_value=.002

"""Physical-scale Cycles finishes for the public realm and appended yards.

Apply to complete scenes, after the roads have been conformed. All features
except mow direction use world coordinates so adjacent mesh tiles align.
"""
from math import hypot, pi
from random import Random
import bpy
import geo

VERSION = 2
# Midtones also drive the constant USD Preview Surface fallback.
TURF = {'turf':'#506837', 'rye lawn':'#425f32', 'summer lawn':'#6b793e',
        'common grass':'#566d39', 'meadow':'#707e46'}
PAVING = {'#b6b3a9':'#a09c92', '#bebaae':'#b1aca1', '#b9b6ae':'#a3a199',
          '#bbb8af':'#aba69c', '#b1b2ac':'#9b9c98', 'park paving':'#a3a095', 'concrete':'#9a9891'}
ASPHALT = {'tarmac':'#474644', 'service':'#64615b', 'patch':'#393938', 'gutter':'#646059'}
COLORS = {**TURF, **PAVING, **ASPHALT}


def road_coordinates(d):
    """Write signed lateral distance and arclength on curving suburban roads.

    One attribute per road mesh. Do this after tessellation. Interpolation
    across even a single triangle on a flat street preserves both wheel paths.
    """
    if not d or d['locality']!='suburban':return
    import numpy as np
    for road in d['roads']:
        group=bpy.data.collections.get('Road '+str(road['id']))
        if not group:continue
        for ob in group.objects:
            if ob.type!='MESH':continue
            mesh=ob.data
            if not any(m and m.name.startswith('tarmac') for m in mesh.materials):continue
            if mesh.attributes.get('dw_travel'):continue
            count=len(mesh.vertices)
            xyz=np.empty((count,3),np.float32)
            mesh.vertices.foreach_get('co',xyz.ravel())
            X,Y,_=xyz.T
            closest=np.full(count,np.inf)
            uv=np.zeros_like(xyz)
            station=0.
            for (x,y),(u,v) in zip(road['pts'],road['pts'][1:]):
                length=hypot(u-x,v-y)
                if length<1e-5:continue
                a,b=(u-x)/length,(v-y)/length
                # Resolve the closest segment even near the inside of a bend.
                along=(X-x)*a+(Y-y)*b
                lateral=(Y-y)*a-(X-x)*b
                s=np.clip(along,0,length)
                dist=(along-s)**2+lateral**2
                use=dist<closest
                closest[use]=dist[use]
                uv[use,0]=station+s[use]
                uv[use,1]=lateral[use]
                station+=length
            # Taper out before crossing streets and turning heads.
            end=[14.7 if tip else 6.0 for tip in road['ends']]
            uv[:,2]=np.clip(np.minimum(uv[:,0]-end[0],station-uv[:,0]-end[1])*.18,0,1)
            attr=mesh.attributes.new('dw_travel','FLOAT_VECTOR','POINT')
            attr.data.foreach_set('vector',uv.ravel())


class Ground:
    def __init__(self,mat,name,d):
        self.tree=mat.node_tree
        self.link=self.tree.links.new
        self.tree.nodes.clear()
        self.name=name
        self.base=geo.rgb(COLORS[name])+(1,)
        self.shared_lawn=bool(d and d.get('locality')=='suburban' and name in TURF and name!='meadow')
        if self.shared_lawn:
            # A gap between two separately authored lots used to show a third,
            # conspicuously different grass colour. The underlying soil and
            # the sod now sample one world field, also using one USD swatch.
            self.base=geo.rgb('#566e39')+(1,)
        self.bs=self.node('BsdfPrincipled',0,0)
        self.link(self.bs.outputs[0],self.node('OutputMaterial',320,0).inputs[0])
        self.bs.inputs['Base Color'].default_value=self.base
        mat.diffuse_color=self.base
        rough=.86 if name in TURF else .8 if name in ASPHALT else .77
        self.bs.inputs['Roughness'].default_value=mat.roughness=rough
        # Keep the same seed and pattern for every damage level and locality.
        seed=(d or bpy.context.scene).get('seed',0)
        rng=Random(f'ground/{seed}')
        offset=tuple(rng.uniform(-200,200) for _ in range(3))
        self.position=self.node('NewGeometry',-3550,0).outputs['Position']
        self.world=self.vector('ADD',self.position,offset,-3330,0)
        if name in TURF:
            mat['dw_ground']='lawn'
            self.lawn(seed)
        elif name in ASPHALT:
            mat['dw_ground']='asphalt'
            self.asphalt(d)
        else:
            mat['dw_ground']='paving'
            self.paving()
        mat['dw_ground_version']=VERSION
        mat['dw_ground_seed']=str(seed) if d else ''

    def node(self,kind,x,y):
        n=self.tree.nodes.new('ShaderNode'+kind)
        n.location=(x,y)
        return n

    def wire(self,value,target):
        if isinstance(value,bpy.types.NodeSocket):self.link(value,target)
        else:target.default_value=value

    def vector(self,op,a,b,x,y):
        n=self.node('VectorMath',x,y)
        n.operation=op
        self.wire(a,n.inputs[0])
        self.wire(b,n.inputs[1])
        return n.outputs[0]

    def math(self,op,a,b,x,y):
        n=self.node('Math',x,y)
        n.operation=op
        self.wire(a,n.inputs[0])
        if b is not None:self.wire(b,n.inputs[1])
        return n.outputs[0]

    def noise(self,f,detail,x,y,p=None,rough=.59):
        n=self.node('TexNoise',x,y)
        self.link(self.world if p is None else p,n.inputs['Vector'])
        n.inputs['Scale'].default_value=f
        n.inputs['Detail'].default_value=detail
        n.inputs['Roughness'].default_value=rough
        return n.outputs['Fac']

    def remap(self,v,lo,hi,x,y,a=.29,b=.71):
        n=self.node('MapRange',x,y)
        self.link(v,n.inputs[0])
        for i,val in enumerate((a,b,lo,hi),1):n.inputs[i].default_value=val
        return n.outputs[0]

    def mix(self,a,b,f,x,y,op='MIX'):
        n=self.node('MixRGB',x,y)
        n.blend_type=op
        for i,v in enumerate((f,a,b)):self.wire(v,n.inputs[i])
        return n.outputs[0]

    def relief(self,grain,distance,roughness,width,edge=0):
        bs=self.bs.inputs
        self.link(self.remap(grain,roughness-width,roughness+width,-420,-440),bs['Roughness'])
        bump=self.node('Bump',-700,-760)
        bump.inputs['Distance'].default_value=distance
        bump.inputs['Strength'].default_value=.45
        self.link(grain,bump.inputs['Height'])
        normal=bump.outputs[0]
        if edge:
            bevel=self.node('Bevel',-430,-800)
            bevel.samples=3
            bevel.inputs['Radius'].default_value=edge
            self.link(normal,bevel.inputs['Normal'])
            normal=bevel.outputs[0]
        self.link(normal,bs['Normal'])

    def dryness(self,seed):
        """Match fire fuel dryness in world metres, before local blade noise."""
        from fire_fuels import DRYNESS_WAVES,DRYNESS_OFFSET,dryness_phase
        phase=dryness_phase(seed)
        total=DRYNESS_OFFSET
        for i,(amp,ux,uy,scale) in enumerate(DRYNESS_WAVES):
            y=2010-300*i
            dot=self.node('VectorMath',-3260,y)
            dot.operation='DOT_PRODUCT'
            self.link(self.position,dot.inputs[0])
            dot.inputs[1].default_value=(ux,uy,0.)
            arg=self.math('ADD',dot.outputs['Value'],scale*phase,-3040,y)
            wave=self.math('SINE',arg,None,-2850,y)
            total=self.math('ADD',total,self.math('MULTIPLY',wave,amp,-2660,y),-2470+i*160,y)
        return self.remap(total,.26,.75,-2090,1570,.32,1.)

    def lawn(self,seed):
        # Different water stress within each plot. Reserve dry straw for
        # small irregular patches instead of a high-contrast overall wash.
        moisture=self.noise(.19,5,-2670,870)
        thatch=self.noise(6.5,4,-2670,410)
        stress=self.mix(moisture,thatch,.38,-2370,630)
        if self.shared_lawn:
            # Broad, irregular pockets of drier grass can span several yards.
            patch=self.mix(self.dryness(seed),self.noise(.063,3.5,-2670,1090),.33,-2240,1030)
            stress=self.mix(stress,patch,.40,-2150,800)
        ramp=self.node('ValToRGB',-1960,660)
        self.link(stress,ramp.inputs[0])
        colors=ramp.color_ramp.elements
        colors[0].position=.32
        colors[0].color=tuple(t*v for t,v in zip(self.base,(.47,.62,.56,1)))
        colors[1].position=.72
        straw='#978b50' if self.shared_lawn else '#a59456' if self.name in ('summer lawn','meadow') else '#8a8045'
        colors[1].color=(*geo.rgb(straw),1)
        colors.new(.515).color=self.base
        color=ramp.outputs[0]
        # Crisscrossed, independently textured blades. Use local coordinates
        # for the mower passes so the grain turns with the home's frontage.
        local=self.node('TexCoord',-3080,-80).outputs['Object']
        blade=self.vector('MULTIPLY',self.world if self.shared_lawn else local,(169,35,29),-2770,-100)
        tips=self.noise(1,1.7,-2520,-130,blade)
        leaf=self.noise(77,2,-2520,-560)
        grass=self.mix(tips,leaf,.44,-2180,-250)
        blades=self.remap(grass,.23,1.77,-1830,-220,.33,.67)
        color=self.mix(color,blades,1,-1300,620,'MULTIPLY')
        if self.name not in ('common grass','meadow'):
            # A little variation in reflected light from brushed blades.
            x=self.node('SeparateXYZ',-2050,1280)
            self.link(local,x.inputs[0])
            period={'summer lawn':1.64,'rye lawn':1.21,'turf':1.47}[self.name]
            phase=self.math('MULTIPLY',x.outputs[0],2*pi/period,-1820,1250)
            wave=self.math('SINE',self.math('ADD',phase,moisture,-1620,1250),None,-1420,1250)
            band=self.remap(wave,.942,1.058,-1180,1240,-.68,.68)
            color=self.mix(color,band,1,-890,580,'MULTIPLY')
        self.link(color,self.bs.inputs['Base Color'])
        self.bs.inputs['Specular IOR Level'].default_value=.16
        self.relief(grass,.013,.86,.11)

    def travel(self,d,aging):
        if d['locality']=='suburban':
            attr=self.node('Attribute',-3950,1980)
            attr.attribute_name='dw_travel'
            parts=self.node('SeparateXYZ',-3680,1980)
            self.link(attr.outputs['Vector'],parts.inputs[0])
            across=self.math('ABSOLUTE',parts.outputs[1],None,-3380,1890)
            fade=parts.outputs[2]
        else:
            # The urban layout has a continuous asphalt base under 80 m
            # blocks. Use the actual grid origin, including in scene crops.
            first=d['roads'][0]
            x,y=first['x'],first['y']
            if abs(first['angle'])<.1:x-=40
            else:y-=40
            p=self.node('NewGeometry',-4570,2000).outputs['Position']
            p=self.vector('ADD',p,(40-x,40-y,0),-4370,2000)
            p=self.vector('ABSOLUTE',p,(0,0,0),-4170,2000)
            p=self.vector('MODULO',p,(80,80,1),-3970,2000)
            p=self.vector('SUBTRACT',p,(40,40,0),-3770,2000)
            axes=self.node('SeparateXYZ',-3550,2000)
            self.link(p,axes.inputs[0])
            x,y=[self.math('ABSOLUTE',axes.outputs[i],None,-3300,2080-i*200) for i in (0,1)]
            across=self.math('MINIMUM',x,y,-3100,2010)
            along=self.math('MAXIMUM',x,y,-3100,1770)
            fade=self.remap(along,0,1,-2860,1770,5.6,10.)
        wander=self.remap(aging,-.22,.22,-2970,1210)
        dist=self.math('ADD',across,wander,-2640,2250)
        offset=1.71 if d['locality']=='urban' else 2.
        # Wear extends beyond the tyre footprint as individual paths vary.
        for i,pos in enumerate((offset-.77,offset+.77)):
            y=2410-345*i
            delta=self.math('SUBTRACT',dist,pos,-2420,y)
            delta=self.math('ABSOLUTE',delta,None,-2210,y)
            value=self.remap(delta,1,0,-2010,y,.055,.54)
            if i:track=self.math('MAXIMUM',track,value,-1780,2210)
            else:track=value
        return self.math('MULTIPLY',track,fade,-1570,1990)

    def asphalt(self,d):
        aged=self.noise(.31,4,-2670,860)
        weather=self.remap(aged,.86,1.14,-2340,860)
        color=self.mix(self.base,weather,1,-1970,860,'MULTIPLY')
        # Small packed gravel, exposed stones and binder. Limit relief to
        # millimetres so a grazing view doesn't turn into undulating waves.
        chips=self.noise(79,2,-2630,-80)
        flecks=self.node('TexVoronoi',-2630,-550)
        flecks.voronoi_dimensions='3D'
        flecks.inputs['Scale'].default_value=121
        self.link(self.world,flecks.inputs['Vector'])
        coarse=self.remap(flecks.outputs['Distance'],1,.03,-2340,-570,.13,.55)
        grain=self.mix(chips,coarse,.20,-2030,-170)
        # Between the individual stones and the full road, uneven
        # exposure of the mix remains visible from street height.
        wear=self.noise(16.,3.6,-2670,340)
        visible=self.mix(grain,wear,.53,-1790,330)
        aggregate=self.remap(visible,.61,1.47,-1490,330,.28,.69)
        color=self.mix(color,aggregate,1,-1500,820,'MULTIPLY')
        if self.name=='tarmac' and d and d['roads']:
            worn=self.travel(d,aged)
            polish=self.remap(self.noise(.86,4,-1460,1660),.67,.945,-1180,1660)
            color=self.mix(color,polish,worn,-860,980,'MULTIPLY')
        self.link(color,self.bs.inputs['Base Color'])
        self.relief(grain,.0033,.8,.13)

    def paving(self):
        # Only light weather variation crosses the cast panels. Existing
        # slab geometry and the five swatches provide the actual joints.
        weather=self.noise(.49,4,-2540,820)
        pore=self.noise(158,2,-2540,-170)
        brush=self.vector('MULTIPLY',self.world,(4.,215.,13.),-2910,-670)
        grooves=self.noise(1,2,-2540,-690,brush)
        grain=self.mix(pore,grooves,.39,-2080,-450)
        fines=self.noise(12.,4,-2510,340)
        texture=self.mix(grain,fines,.58,-2020,290)
        dry=self.remap(weather,.88,1.105,-2020,860)
        color=self.mix(self.base,dry,1,-1630,870,'MULTIPLY')
        fine=self.remap(texture,.695,1.245,-1670,260,.34,.66)
        color=self.mix(color,fine,1,-1320,820,'MULTIPLY')
        ao=self.node('AmbientOcclusion',-1300,410)
        ao.samples=3
        ao.inputs['Distance'].default_value=.115
        color=self.mix(color,ao.outputs['AO'],.35,-890,570,'MULTIPLY')
        self.link(color,self.bs.inputs['Base Color'])
        self.relief(grain,.0015,.77,.10,.002)

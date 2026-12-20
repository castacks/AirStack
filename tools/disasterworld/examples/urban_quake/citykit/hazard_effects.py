"""Blender weather effects. Each debris source comes from a changed mesh."""
from math import sin, cos, pi, tau
from random import Random
import geo
from geo import poly, group
from botany import weather


def _materials(disaster):
    if disaster=='fire':
        _smoke_material()
        return
    weather('oxidized sheet', '#574e46', '#9a9b98', 4, 50, .01, .45, metal=.61)
    weather('wet shingle', '#323133', '#665951', 5, 50, .017)


def _smoke_material():
    """Noise modulates a radial falloff inside a separate drifting volume."""
    name='residual smoke'
    if name in geo.mats:return
    geo.material(name,'#493f36')
    nt=geo.mats[name].node_tree
    nodes=nt.nodes
    link=nt.links.new
    nodes.remove(nodes['Principled BSDF'])
    coord=nodes.new('ShaderNodeTexCoord')
    distance=nodes.new('ShaderNodeVectorMath')
    distance.operation='DISTANCE'
    distance.inputs[1].default_value=(.5,.5,.5)
    link(coord.outputs['Generated'],distance.inputs[0])
    falloff=nodes.new('ShaderNodeMapRange')
    falloff.inputs['From Min'].default_value=.12
    falloff.inputs['From Max'].default_value=.51
    falloff.inputs['To Min'].default_value=1.
    falloff.inputs['To Max'].default_value=0.
    link(distance.outputs['Value'],falloff.inputs[0])
    noise=nodes.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value=1.63
    noise.inputs['Detail'].default_value=5.5
    noise.inputs['Distortion'].default_value=.43
    link(coord.outputs['Object'],noise.inputs[0])
    mask=nodes.new('ShaderNodeMapRange')
    mask.inputs['From Min'].default_value=.405
    mask.inputs['From Max'].default_value=.68
    mask.inputs['To Max'].default_value=.87
    link(noise.outputs[0],mask.inputs[0])
    mult=nodes.new('ShaderNodeMath')
    mult.operation='MULTIPLY'
    link(mask.outputs[0],mult.inputs[0])
    link(falloff.outputs[0],mult.inputs[1])
    volume=nodes.new('ShaderNodeVolumePrincipled')
    volume.inputs['Color'].default_value=(.24,.22,.21,1)
    volume.inputs['Density Attribute'].default_value=''
    link(mult.outputs[0],volume.inputs['Density'])
    link(volume.outputs[0],nodes['Material Output'].inputs['Volume'])



def _plume(b, point, normal, index):
    """Overlapping, softly bounded smoke volumes emerging from the broken pane."""
    x,y,z=point
    u,v=normal
    rng=Random(b['fire_damage']['seed']+'/plume')
    bearing=b['fire_damage']['direction']
    cross=v*cos(bearing)-u*sin(bearing)
    outward=u*cos(bearing)+v*sin(bearing)
    clearance=max(.0,b['origin'][2]+b['height']-z)+1.4
    phase=rng.uniform(0,tau)
    # Small initial volume with a foot inside the opening. Keep the centre
    # outside the facade until the whole puff is above the roof.
    for j in range(12):
        h=.092*j+.073*j*j
        r=(.32+.23*h)*rng.uniform(.92,1.12)
        drift=h*(.21+.025*h)
        side=cross*drift+.24*r*sin(phase+j*1.19)
        out=.17+.65*(1-1/(1+h))+.7*r+max(0,outward)*drift
        out+=min(0,outward)*max(0,h-clearance-r)*.5
        cx=x+u*out+v*side
        cy=y+v*out-u*side
        verts=[]
        for k in range(7):
            a=pi*(k/6-.5)
            radius=r*max(.025,cos(a))
            for i in range(10):
                t=tau*i/10
                verts.append((cx+radius*cos(t),cy+radius*sin(t),z+h+1.34*r*sin(a)))
        faces=[f for i in range(6) for f in geo.strip(10,i)]
        faces.extend([tuple(range(9,-1,-1)),tuple(range(60,70))])
        with group(f'Smoke {index}.{j}'):
            poly(verts,faces,'residual smoke')


def _fire(plan):
    import bpy
    scene=bpy.context.scene
    placed={o['id']:o for o in scene.objects if o.get('asset_key')}
    import fire_debris
    sites=sorted((b for b in plan['buildings'] if 'fire_damage' in b),
                 key=lambda b:(b['hazard']['spread_cost_m'],b['id']))
    plumes=fire_debris.smoke_sources(sites,placed)
    for b in sites:
        ob=placed[b['id']]
        for key in ('fire_plume_sources','fire_plumes','residual_smoke'):
            if key in ob:del ob[key]
    for index,(b,point,normal,suffix) in enumerate(plumes):
        ob=placed[b['id']]
        # One independent stream per real opening, stable under reordering.
        info=b['fire_damage']
        local=dict(b,fire_damage=dict(info,seed=info['seed']+suffix))
        _plume(local,point,normal,index)
        ob['residual_smoke']=True
        ob['fire_plume_sources']=list(ob.get('fire_plume_sources',()))+list(point)
        ob['fire_plumes']=len(ob['fire_plume_sources'])//3
    fire_debris.scatter(sites,placed)
    scene['fire_sites']=len(sites)
    scene['fire_burnouts']=sum(bool(ob.get('burnout')) for ob in placed.values())
    scene['fire_vents']=sum('fire_vent' in ob for ob in placed.values())
    scene['fire_plumes']=len(plumes)
    scene['fire_ignition']=plan['fire_spread']['ignition']


def apply(plan,surface=None):
    hazard=plan['disaster']
    if not plan['level']:return
    if hazard=='earthquake':
        if plan.get('seismic_glazing_model')==1:
            import seismic_glazing
            seismic_glazing.apply(plan)
        return
    geo.start('Weather effects / '+hazard)
    _materials(hazard)
    if hazard in ('hurricane','tornado'):
        import stormwater,wind
        if 'stormwater' in plan:stormwater.draw(plan,surface)
        wind.draw(plan,surface)
    elif hazard=='fire' and plan.get('fire_spread'):
        _fire(plan)
    geo.flush()
    for ob in geo.parent.objects:
        if 'Ponded water' in ob.name:
            ob['static_flood_water']=True
        if 'Smoke ' in ob.name:
            ob.display_type='WIRE'
            ob['volume_envelope']=True
    return geo.parent

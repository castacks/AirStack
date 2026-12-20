"""Build a self-contained vehicle collection library with no external textures.

blender -b --factory-startup --python-exit-code 1 -P vehicle_library.py -- vehicles.blend
"""
from pathlib import Path
import sys
here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import bpy
import build, geo, streets, street_props, surface_finish
import landscape as land


def create(output):
    output.parent.mkdir(parents=True,exist_ok=True)
    build.setup()
    land.init()
    scene=bpy.context.scene
    build.cameras=scene.collection
    geo.start('Display')
    geo.box((0,0,-.055),(36,22,.11),'tarmac')
    for n in range(5):
        cycle=n==4
        label='Commuter bicycle' if cycle else streets.FLEET[n].kind.capitalize()
        for state in range(3 if not cycle else 2):
            damage=(False,(1,1,'glass',-1),(2,0,'concrete',-1))[state]
            condition=('Intact','Fallen' if cycle else 'Damaged','Crushed')[state]
            if cycle:
                part=land.template(('curb','rack',0,bool(state)),street_props.draw,'rack',0,bool(state))
            else:
                color=streets.AUTO[(1,0,3,5)[n]]
                part=land.template(('car',color,n,damage),streets.car,color,n,damage)
            part.name=label+' - '+condition
            part.asset_mark()
            part.asset_data.description=f'{label}, {condition.lower()}. Metres, local +X forward.'
            part.asset_data.tags.new('Vehicle')
            part.asset_data.tags.new(condition)
            x,y=(n-2)*6.12,(state-1)*4.2
            land.place(part,x,y)
            if not cycle:
                spec=streets.FLEET[n]
                part['wheelbase_m']=spec.wheelbase
                part['length_m']=spec.length
                part['body_width_m']=spec.width
                part['model']=n
            part['condition']=condition
            for ob in part.objects:
                assert ob.type=='MESH' and not ob.data.validate(clean_customdata=False),part.name
    geo.flush()
    scene.camera=build.camera('Overview',(6,-28,25),(0,0,.4),ortho=34)
    scene.render.resolution_x=1800
    scene.render.resolution_y=790
    surface_finish.apply()
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                view=area.spaces.active
                view.region_3d.view_distance=23
                view.region_3d.view_rotation=scene.camera.rotation_euler.to_quaternion()
                view.shading.color_type='MATERIAL'
                view.overlay.show_overlays=False
    bpy.ops.wm.save_as_mainfile(filepath=str(output),compress=True)
    bpy.ops.wm.open_mainfile(filepath=str(output))
    assert len([p for p in bpy.data.collections if p.asset_data])==14
    assert not bpy.data.libraries and not any(o.type=='FONT' for o in bpy.data.objects)
    print('VERIFIED 14 vehicle assets')


if __name__=='__main__':
    create(Path(sys.argv[sys.argv.index('--')+1]).resolve())

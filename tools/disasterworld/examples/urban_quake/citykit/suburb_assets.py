"""Build self-contained packs of matched suburban parcels.

blender -b --factory-startup --python-exit-code 1 -P suburb_assets.py -- DIRECTORY
"""
from array import array
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from suburb_scene import bpy, build, land, fronts, finishes, geo, plan, parcel, Vector

# Names are Blender metadata only. Parcel origin is the street edge midpoint.
import parcel_catalog as catalog


def thumbnails(main, assets, size=132):
    """Render one transparent sheet with a common camera and embed the tiles."""
    cols = 12 if len(assets)>72 else 6
    rows = (len(assets)+cols-1)//cols
    scene=bpy.data.scenes.new('Parcel photography')
    scene.render.engine='CYCLES'
    scene.world=main.world
    scene.cycles.samples=1
    scene.cycles.max_bounces=1
    scene.cycles.max_bounces=1
    scene.cycles.transparent_max_bounces=5
    scene.cycles.use_denoising=True
    scene.view_settings.look='AgX - Medium High Contrast'
    scene.view_settings.exposure=.36
    scene.render.resolution_x=cols*size
    scene.render.resolution_y=rows*size
    scene.render.resolution_percentage=100
    scene.render.film_transparent=True
    scene.render.image_settings.file_format='PNG'
    scene.render.image_settings.color_mode='RGBA'
    sunlight=next(ob for ob in main.objects if ob.type=='LIGHT' and ob.data.type=='SUN')
    scene.collection.objects.link(sunlight)
    data=bpy.data.cameras.new('Asset lens')
    data.clip_end=1800
    data.type="ORTHO"
    data.ortho_scale=max(rows,cols)*40
    lens=bpy.data.objects.new('Camera',data)
    lens.location=(0,-510,0)
    lens.rotation_euler=(pi/2,0,0)
    scene.collection.objects.link(lens)
    scene.camera=lens
    for i,asset in enumerate(assets):
        w,d=asset['width_m'],asset['depth_m']
        ob=bpy.data.objects.new('Lot',None)
        scene.collection.objects.link(ob)
        ob.instance_type='COLLECTION'
        ob.instance_collection=asset
        ob.rotation_euler=(.44,0,-.265)
        height=14 if asset['kind'] in plan.HOMES else 18
        scale=36/max(.966*w+.264*d,.427*(d+.264*w)+.91*height)
        ob.scale=(scale,)*3
        center=Vector((0,d/2,height/2))
        target=Vector(((i%cols-(cols-1)/2)*40,0,((rows-1)/2-i//cols)*40))
        ob.location=target-scale*(ob.rotation_euler.to_matrix()@center)
    with TemporaryDirectory() as tmp:
        scene.render.filepath=str(Path(tmp)/'previews.png')
        bpy.ops.render.render(scene=scene.name,write_still=True)
        img=bpy.data.images.load(scene.render.filepath)
        stride=size*4
        pixels=array('f',[0])*(stride*size*cols*rows)
        img.pixels.foreach_get(pixels)
        for i,asset in enumerate(assets):
            values=array('f')
            for y in range(size):
                first=((rows-1-i//cols)*size+y)*stride*cols+(i%cols)*stride
                values.extend(pixels[first:first+stride])
            preview=asset.preview_ensure()
            preview.image_size=(size,size)
            preview.image_pixels_float=values
            preview.is_image_custom=True
        bpy.data.images.remove(img)
    for ob in list(scene.objects):
        if ob!=sunlight:bpy.data.objects.remove(ob,do_unlink=True)
    bpy.data.scenes.remove(scene)
    bpy.data.cameras.remove(data)


def build_library(path, entries):
    build.setup()
    land.init()
    fronts.init()
    finishes.building()
    scene=bpy.context.scene
    scene['source']='Suburban parcels in metres. Each design occupies three positions in a row.'
    scene['orientation']='Front edge midpoint at origin. Street faces -Y.'
    assets=[]
    build.cameras=bpy.data.collections.new('Comparison views')
    scene.collection.children.link(build.cameras)
    cols=3 if len(entries)>30 else 2
    rows=(len(entries)+cols-1)//cols
    pitch=max(plan.SIZES[k][0]+7 for k,s in entries)
    depth=max(plan.SIZES[k][1]+16 for k,s in entries)
    geo.start('Parcel library')
    for i,(kind,seed) in enumerate(entries):
        w,d,setback=plan.SIZES[kind]
        code=catalog.code(kind,seed)
        center=(i%cols-(cols-1)/2)*(3*pitch+12)
        cursor=(i//cols-rows/2)*depth
        for grade,condition in enumerate(catalog.CONDITIONS):
            part=land.template(('lot',kind,seed,grade),parcel,kind,seed,grade,w,d,setback)
            part.name=catalog.variant(kind,seed,grade)
            part['kind']=kind
            part['seed']=seed
            part['grade']=grade
            part['design_id']=code
            part['width_m']=w
            part['depth_m']=d
            part['setback_m']=setback
            part.asset_mark()
            part.asset_data.description=(f'{code}, {condition.lower()} state. '
                f'{w:g} by {d:g} m. Frontage centered at origin, street toward negative Y.')
            for tag in ('Suburban',catalog.category(kind,seed),kind,condition,'Parcel'):
                part.asset_data.tags.new(tag)
            assets.append(part)
            ob=land.place(part,center+(grade-1)*pitch,cursor,0)
            ob.name=part.name
        length=3*pitch
        cam=build.camera(code,(center,cursor-.72*length,.43*length),
                         (center,cursor+.42*d,2.8),ortho=length*1.04)
        if not i:scene.camera=cam
        if i%10==0:print('BUILT',code,flush=True)
    geo.flush()
    for area in bpy.context.screen.areas if bpy.context.screen else ():
        if area.type=='VIEW_3D':
            view=area.spaces.active
            view.shading.color_type='MATERIAL'
            view.overlay.show_overlays=False
            view.clip_end=5000
            view.region_3d.view_distance=max(cols*(3*pitch+12),depth*rows)*1.13
            view.region_3d.view_rotation=Vector((0,.65,-1)).to_track_quat('-Z','Y')
    thumbnails(scene,assets)
    import surface_finish
    surface_finish.apply()
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)


def verify(path,entries):
    bpy.ops.wm.open_mainfile(filepath=str(path))
    assert not bpy.data.libraries
    assert not any(ob.is_missing or ob.type=='FONT' for ob in bpy.data.objects)
    assert not any(image.source=='FILE' and image.filepath for image in bpy.data.images)
    expected={catalog.variant(k,s,g) for k,s in entries for g in range(3)}
    assets=[part for part in bpy.data.collections if part.asset_data]
    for part in assets:
        expected.remove(part.name)
        assert part.name==catalog.variant(part['kind'],part['seed'],part['grade'])
        assert part.objects and part.preview and min(part.preview.image_size)>=128
    assert not expected
    assert {ob.instance_collection for ob in bpy.context.scene.objects if ob.instance_collection}==set(assets)
    for mesh in bpy.data.meshes:
        assert not mesh.validate(clean_customdata=False),mesh.name
    print('VERIFIED',path.name,len(entries),'designs,',len(bpy.data.meshes),'meshes',flush=True)


if __name__=='__main__':
    target,*files=sys.argv[sys.argv.index('--')+1:]
    folder=Path(target).resolve()
    folder.mkdir(parents=True,exist_ok=True)
    packs=catalog.packs()
    for name in files or packs:
        geo.mats.clear()
        land.templates.clear()
        build_library(folder/name,packs[name])
        verify(folder/name,packs[name])

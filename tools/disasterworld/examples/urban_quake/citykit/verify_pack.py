"""Inspect asset names, intended condition and embedded thumbnail size on reload."""
import os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import bpy,plan
from library import catalog
out=Path(os.environ['CITY_DIR'])
models=plan.designs()
for i in range(12):
    bpy.ops.wm.open_mainfile(filepath=str(out/f'pack{i:02}.blend'))
    assert not bpy.data.libraries
    assert not any(ob.type=='FONT' for ob in bpy.data.objects)
    assert sum(bool(c.asset_data) for c in bpy.data.collections)==200
    for m in models[i*100:i*100+100]:
        for state in ('intact','major','local'):
            c=bpy.data.collections[m.code+' '+m.use+' '+state]
            assert c['condition']==state
            assert c['code']==m.code and c['levels']==m.levels
            assert all(ob.instance_collection and ob.instance_collection.objects for ob in c.objects)
            if state=='local':continue
            assert c.asset_data.catalog_id==catalog(m.category,state)
            assert c.preview and min(c.preview.image_size)>100
    print('CHECKED',i,flush=True)

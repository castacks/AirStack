"""Write one CSV row per intact Blender design and reject duplicate geometry.

blender -b -t 2 --python-exit-code 1 -P audit_buildings.py -- results/suburban
blender -b -t 2 --python-exit-code 1 -P audit_buildings.py -- results/city
"""
from collections import Counter
from pathlib import Path
import csv
import hashlib
import os
import sys

import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
import parcel_catalog as catalog


def shell_digest(part):
    """Sorted centimetre coordinates above doors. Ignore instanced props,
    materials, site position, low fences, pavement and parked vehicles.
    """
    points=[]
    for ob in part.objects:
        if ob.type!='MESH':continue
        xyz=np.empty(len(ob.data.vertices)*3,dtype=np.float32)
        ob.data.vertices.foreach_get('co',xyz)
        xyz=xyz.reshape(-1,3)
        assert np.isfinite(xyz).all()
        points.append(xyz[xyz[:,2]>2.35])
    v=np.concatenate(points)
    assert len(v)>30,part.name
    v[:,:2]-=v[:,:2].min(axis=0)
    coords=np.rint(100*v).astype('<i4')
    return hashlib.sha256(coords[np.lexsort(coords.T)].tobytes()).hexdigest()


def suburban(folder):
    import suburb_assets
    for file,entries in catalog.packs().items():
        suburb_assets.verify(folder/file,entries)
        for kind,seed in entries:
            name=catalog.variant(kind,seed,0)
            part=bpy.data.collections[name]
            yield (catalog.code(kind,seed),catalog.category(kind,seed),kind,
                   seed,file,name,shell_digest(part))


def urban(folder):
    os.environ['CITY_DIR']=str(folder)
    import library
    for i in range(12):
        file=f'pack{i:02}.blend'
        bpy.ops.wm.open_mainfile(filepath=str(folder/file))
        for m in library.all_models[i*100:i*100+100]:
            name=m.code+' '+m.use+' intact'
            part=bpy.data.collections[name]
            assert part.asset_data and part['condition']=='intact'
            yield (m.code,m.category,m.use,'',file,name,library.digest(part))


def audit(folder):
    city=(folder/'pack00.blend').is_file()
    rows=list(urban(folder) if city else suburban(folder))
    assert len(rows)==len({r[0] for r in rows})==(1200 if city else sum(catalog.COUNTS.values()))
    by_shape={}
    for row in rows:
        by_shape.setdefault(row[-1],[]).append(row[0])
    repeats=[ids for ids in by_shape.values() if len(ids)>1]
    assert not repeats, repeats
    with (folder/'designs.csv').open('w',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['id','category','type','seed','file','asset','geometry_sha256'])
        writer.writerows(rows)
    print('UNIQUE',len(rows),Counter(row[1] for row in rows),flush=True)


if __name__=='__main__':
    audit(Path(sys.argv[sys.argv.index('--')+1]).resolve())

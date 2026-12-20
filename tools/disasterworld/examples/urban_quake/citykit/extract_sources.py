"""Build a portable local-space debris index from a directory of asset packs.

CITY_DIR=directory blender -b --factory-startup --python-exit-code 1 -P extract_sources.py
"""
from pathlib import Path
import json
import os
import sys
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(1, str(Path(__file__).resolve().parent.parent))
from urban_impacts import external_debris


def extract(folder):
    index = {}
    for batch in range(12):
        name = folder / f'pack{batch:02d}.blend'
        bpy.ops.wm.open_mainfile(filepath=str(name))
        for c in bpy.data.collections:
            if c.get('condition') not in ('major','local'):
                continue
            key = c['code']+'/'+c['condition']
            assert key not in index
            index[key] = list(external_debris(c))
        print(name.name, len(index), 'assets indexed', flush=True)
    assert len(index)==2400
    path = folder/'urban-sources.json'
    path.write_text(json.dumps(index, sort_keys=True, separators=(',',':')))
    print('Indexed',len(index),'assets and',sum(map(len,index.values())),'bands in',path)


if __name__=='__main__':
    extract(Path(os.environ['CITY_DIR']))

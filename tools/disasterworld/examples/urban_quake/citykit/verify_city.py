"""Inspect persisted geometry and map membership after a fresh load."""
import sys
from pathlib import Path
from math import radians,cos,sin,isclose
sys.path.insert(0,str(Path(__file__).resolve().parent))
from district_scene import bpy,out,slug,k,quake,level,plan,parks,linked

bpy.ops.wm.open_mainfile(filepath=str(out/(slug+'.blend')))
scene=bpy.context.scene
assert scene['damage_seed']==str(plan.SEED)
assert not any(o.type=='FONT' for o in bpy.data.objects)
if linked:
    assert len(bpy.data.libraries)==12
    assert all(lib.filepath.startswith('//pack') and Path(bpy.path.abspath(lib.filepath)).is_file() for lib in bpy.data.libraries)
    assert not any(o.is_missing for o in bpy.data.objects)
else:
    assert not any(ob.library for ob in bpy.data.objects)
    assert not any(m.library for m in bpy.data.meshes)
    assert not any(c.library for c in bpy.data.collections)
    assert not list(bpy.data.libraries),list(bpy.data.libraries)
# Check the direct instances before inspecting the linked building packs.
from collections import Counter
fixtures=Counter(ob['fixture'] for ob in scene.objects if ob.get('fixture'))
assert all(fixtures[key] for key in ('rack','meter','cabinet','recycle','charger','mailbox','parcel','sign'))
assert fixtures['cone']==3*fixtures['barricade']
assert quake or not fixtures['barricade']
# The baseline and earthquake scenes must retain the same fixed furniture.
from hashlib import sha256
fixed=sorted((ob['fixture'],tuple(round(x,3) for x in ob.location),round(ob.rotation_euler.z,3))
             for ob in scene.objects if ob.get('fixture') not in (None,'cone','barricade'))
print('FIXTURES',slug,sha256(repr(fixed).encode()).hexdigest())
print('CURBSIDE',slug,dict(fixtures))
# Check the instances in the scene, not unused templates in the file.
by_name = {"Shared "+str(('street', index, grade)): grade
           for index in range(16) for grade in range(4)}
streets = [by_name[ob.instance_collection.name] for ob in scene.objects
           if ob.instance_collection and ob.instance_collection.name in by_name]
assert streets and max(streets) <= level
print("STREETS", slug, "segments by grade", [streets.count(i) for i in range(4)])
# Check that every shared species uses foliage colors, even on the quay and streets.
for i in range(10):
    species=bpy.data.collections.get("Shared ('tree', %d)"%i)
    if not species:continue
    for obj in species.objects:
        if obj.type!='MESH':continue
        leaves=[m for m in obj.data.materials if m.get('plant_part')!='wood']
        assert leaves and all(m.get("plant_part")=="leaf" and m.diffuse_color[1]>max(m.diffuse_color[0],m.diffuse_color[2]) for m in leaves),species.name
rows={r['code']:r for r in plan.layout(plan.designs(),k,level=level)}
assert len(rows)==528
for ob in scene.objects:
    if not ob.get('parcel'):continue
    c=ob.instance_collection
    r=rows.pop(c['code'])
    assert c['condition']==ob['state']==(r['damage'] if quake else 'intact')
    assert c['usage']==r['use'] and c['levels']==r['levels']
    assert ob['parcel']==r['block']
    assert abs(ob.location.x-r['x'])<.001 and abs(ob.location.y-r['y'])<.001
    assert cos(ob.rotation_euler.z-radians(r['yaw']))>.99999
    assert all(p.instance_collection and p.instance_collection.objects for p in c.objects)
assert not rows
assert len(parks)==scene['parks']
for i,(kind,x,y,w,d,yaw) in enumerate(parks):
    group=bpy.data.collections[f'Park {i+1:02} {kind}']
    assert group['area_m2']==w*d
    parts=[ob for ob in group.objects if ob.instance_collection]
    assert parts
    for ob in parts:
        dx,dy=ob.location.x-x,ob.location.y-y
        if yaw:dx,dy=dy,-dx
        assert abs(dx)<=w/2+1 and abs(dy)<=d/2+1,(kind,ob.name,dx,dy)
print('VERIFIED',slug,len(bpy.data.objects),'objects',len(bpy.data.meshes),'meshes',len(parks),'parks',flush=True)

# Recompute contacts from the emitted source set after reopening the file.
# No target may carry an untraceable damage state or move to manufacture a hit.
import json
from collections import defaultdict
from math import floor
import impact
manifest=json.loads((out/scene['impact_manifest']).read_text())
cells=defaultdict(list)
for src in manifest['sources']:
    assert src['reach']>=src['mesh_reach']>0
    cells[floor(src['x']/16),floor(src['y']/16)].append(src)
actual={ob['target_id']:ob for ob in scene.objects if ob.get('target_id')}
buildings={ob.instance_collection['code']:ob['state'] for ob in scene.objects if ob.get('parcel')}
assert all(buildings[q['building']]==('major' if q['grade']==2 else 'local') for q in manifest['sources'])
assert len(manifest['sources'])==scene['debris_sources']
assert len(actual)==len(manifest['targets'])
for t in manifest['targets']:
    x,y=t['x'],t['y']
    i,j=floor(x/16),floor(y/16)
    local=[s for u in (i-1,i,i+1) for v in (j-1,j,j+1) for s in cells.get((u,v),())]
    result=impact.resolve(local,x,y,t['angle'],t['length'],t['width'],t['kind'])
    assert t['result']==result,t['id']
    ob=actual.pop(t['id'])
    assert abs(ob.location.x-x)<.001 and abs(ob.location.y-y)<.001
    assert ob['impact_grade']==(result['severity'] if result else 0)
    if result:assert ob['impact_source']==result['source']
assert not actual
assert sum(bool(t['result']) for t in manifest['targets'])==scene['impact_count']
assert quake or not scene['impact_count']
print('CONTACTS',slug,scene['impact_count'],'of',len(manifest['targets']))

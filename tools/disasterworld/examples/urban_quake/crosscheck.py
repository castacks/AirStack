"""Compare finished Blender snapshots. Run from Blender with URBAN_OUTPUT set."""
import hashlib, os, sys
from array import array
from pathlib import Path
import bpy
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root))
from district import sites, STATES, DAMAGE_SEED

folder=Path(os.getenv('URBAN_OUTPUT',root/'results'))
def signature(objects):
    # Material indices may be reallocated in a different scene. Compare
    # physical geometry, transforms and light energy independently of IDs.
    keys=[]
    for obj in objects:
        h=hashlib.sha256(obj.type.encode())
        h.update(array('f',(v for row in obj.matrix_world for v in row)))
        if obj.type=='MESH':
            for seq,key,dim,kind in ((obj.data.vertices,'co',3,'f'),(obj.data.loops,'vertex_index',1,'i')):
                values=array(kind,[0])*(dim*len(seq))
                seq.foreach_get(key,values)
                h.update(values)
        elif obj.type=='LIGHT':
            h.update(array('f',[obj.data.energy]))
        keys.append(h.digest())
    return hashlib.sha256(b''.join(sorted(keys))).digest()

def inspected_parts(site,collection):
    """Compare only the facade and the furnished spaces seen by the room cameras."""
    import interiors,brownstone
    row=site.index in (8,15)
    views=brownstone.views(site) if row else interiors.views(site.i)
    facade='Brownstone' if row else 'Landmark frontage' if site.index in (2,4,13) else 'Envelope'
    yield 'exterior', [o for o in collection.objects if o.type=='MESH' and facade in o.name]
    for i,(level,p,t,lens) in enumerate(views,1):
        if row:
            unit=2+round(p[0]/(site.width/3))
            part='Millwork' if p[1]>0 else 'Apartment'
            marker=f'Row {unit} • L{level+1} • {part}'
        else:
            part='West room' if t[0]<0 else 'East room'
            marker=f'L{level+1:02} {part}'
        yield f'room{i}',[o for o in collection.objects if o.type=='MESH' and marker in o.name]

baseline={}
seen={}
cams={}
for scenario,state in enumerate(STATES):
    bpy.ops.wm.open_mainfile(filepath=str(folder/(state+'.blend')))
    bpy.context.view_layer.update()
    scene=bpy.context.scene
    assert scene['condition']==state
    assert int(scene.get('damage_seed','0'))==DAMAGE_SEED
    for obj in bpy.data.collections['00 · Matched views'].objects:
        if '-room' in obj.name:continue
        params=(tuple(v for row in obj.matrix_world for v in row),obj.data.lens,obj.data.ortho_scale,obj.data.clip_start)
        assert params==cams.setdefault(obj.name,params),obj.name
    for site in sites:
        k=site.grade(scenario)
        history=seen.setdefault(site.name,{})
        block=bpy.data.collections[site.block+' · '+site.name]
        digest=signature(block.objects)
        if state in ('intact','quake'):
            for part,objects in inspected_parts(site,block):
                key=(site.name,part)
                assert objects,('missing geometry',key)
                if state=='intact':baseline[key]=signature(objects)
                else:assert signature(objects)!=baseline[key],('unchanged in major quake',key)
        assert digest==history.setdefault(k,digest),(state,site.name,'unintended variation at equal grade')
        assert len(set(history.values()))==len(history),(state,site.name,'no physical change at new grade')
    print('MATCHED',state,len(cams),'fixed cameras',sum(s.grade(scenario)>0 for s in sites),'changed sites',flush=True)
print('VERIFIED',len(baseline),'changed exterior and room mesh groups across',len(sites),'sites')

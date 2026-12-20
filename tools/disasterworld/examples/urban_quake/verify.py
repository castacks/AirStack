"""Run with Blender on an existing pilot scene, without changing it on disk."""
import os,sys,json
from pathlib import Path
import bpy
from mathutils import Vector
sys.path.insert(0,str(Path(__file__).resolve().parent))
sc=bpy.context.scene
os.environ['URBAN_DAMAGE_SEED']=sc.get('damage_seed','0')
import geo,quake,deck
from district import sites,ALLEY_VIEWS
scenario=sc['scenario']
assert len(sites)==16 and len({s.name for s in sites})==16
assert not bpy.data.libraries
assert not [i for i in bpy.data.images if i.source=='FILE' and i.filepath]
assert not [f for f in bpy.data.fonts if f.filepath and f.filepath!='<builtin>']
assert not any(o.type=="FONT" for o in sc.objects)
assert len(bpy.data.cameras)==82+len(ALLEY_VIEWS)
assert all(sc.objects.get(n) for n in ALLEY_VIEWS)
glass=bpy.data.materials['glass']
out=next(n for n in glass.node_tree.nodes if n.type=='OUTPUT_MATERIAL')
bsdf=out.inputs['Surface'].links[0].from_node
assert bsdf.type=='BSDF_TRANSPARENT' and tuple(bsdf.inputs['Color'].default_value)==(1,1,1,1)
sc.view_layers[0].update()
deps=bpy.context.evaluated_depsgraph_get()
def check_tear(site,level,g,block):
    # The slab object is in site-local coordinates. Test its actual geometry
    # on each side of the planned break, excluding neighbouring joists and cables.
    tear=deck.scar(site,level,g)
    if not tear:return 0
    name=f'L{level+1:02} · Slab and finishes'
    slab=next(obj for obj in block.objects if name in obj.name)
    warp=quake.field(site,g)
    checked=0
    for a,b in zip(tear.edge,tear.edge[1:]):
        x=(a[0]+b[0])*.5
        y=tear.front(x)
        if y< -6.78:continue
        for offset,expected in ((-.12,False),(.12,True)):
            # Follow the shear of the slab through its thickness.
            p=warp((x,y+offset,level*3.6+.004))
            q=warp((x,y+offset,level*3.6-.26))
            hit,*_=slab.ray_cast(p+(p-q)*.5,(q-p).normalized(),distance=(q-p).length*2)
            assert hit==expected,(site.name,level,x,y,offset,hit)
        checked+=1
    assert checked>0
    return checked

for name in ALLEY_VIEWS:
    cam=sc.objects[name]
    look=cam.matrix_world.to_quaternion()@Vector((0,0,-1))
    assert not sc.ray_cast(deps,cam.location,look,distance=.5)[0],name
count=0
edges=0
for s in sites:
    block=bpy.data.collections[s.block+' · '+s.name]
    g=s.grade(scenario)
    assert block['grade']==g
    if scenario==3:
        assert g>0,s.name
        if s.index in (2,10):
            for level in range(s.levels):
                for part in ('Fallen stacks','Spilled books'):
                    marker=f'L{level+1:02} · {part}'
                    assert any(marker in o.name for o in block.objects),(s.name,marker)
    assert any(o.type=='LIGHT' and o.data.type=='AREA' for o in block.objects)
    assert sum(1 for o in block.objects if o.get('transparency'))>=s.levels
    for name in ('front','roof','room1','room2'):
        cam=bpy.data.objects[s.name+'-'+name]
        assert cam.type=='CAMERA'
        if not name.startswith('room'):continue
        # Test the central sight line for a misplaced camera inside wall or furniture.
        look=cam.matrix_world.to_quaternion()@Vector((0,0,-1))
        hit,p,n,face,obj,m=sc.ray_cast(deps,cam.location,look,distance=.2)
        assert not hit,(s.name,name,obj.name if obj else None)
        count+=1
    assert any('Impact' in o.name for o in block.objects)==bool(g),s.name
    xf=geo.transform(s.origin,(0,0,s.angle))
    for level in range(s.levels):
        edges+=check_tear(s,level+1,g,block)
        # Verify that no horizontal slab closes the central stair opening at the next level.
        z=(level+1)*3.6
        start=Vector((7.51,14.13,z-.38))
        end=Vector((7.51,14.13,z+.08))
        if g>=2:
            f=quake.field(s,g)
            start,end=f(start),f(end)
        start,end=xf@start,xf@end
        hit,p,n,face,obj,m=sc.ray_cast(deps,start,(end-start).normalized(),distance=(end-start).length)
        assert not hit or 'Slab' not in obj.name,(s.name,level,obj.name)
print('DECK EDGES',edges,'pairs of rays across broken slabs')
for m in bpy.data.meshes:
    assert not m.validate(verbose=False,clean_customdata=False),m.name
print('VERIFIED',sc['condition'],count,'room sight lines,',sum(s.levels for s in sites),'stair openings,',len(sites),'lit buildings, clear glazing, valid meshes, no linked assets')

def crossing_profile():
    # Cast only against the pavement object to exclude cars and street furniture.
    key='Faulted carriageways' if scenario else 'Roads and markings'
    road=bpy.data.objects['01 · Public realm · '+key]
    assert road.matrix_world.is_identity
    levels=[]
    for i in range(120):
        for j in range(120):
            found,p,_,_=road.ray_cast((-5.95+i*.1,-5.95+j*.1,6),(0,0,-1),distance=12)
            assert found,(i,j)
            levels.append(p.z+.15)
    levels.sort()
    moved=sum(abs(v)>.10 for v in levels)
    result={'changed_pct':round(100*moved/len(levels),1),'p05_m':round(levels[720],3),'p95_m':round(levels[-720],3)}
    assert (moved>0)==bool(scenario),result
    return result

profile=crossing_profile()
print('CROSSING',json.dumps(profile))
if os.getenv('CROSSING_OUTPUT'):
    Path(os.environ['CROSSING_OUTPUT']).write_text(json.dumps(profile,indent=2)+'\n')

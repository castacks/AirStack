"""Blender 4.5: build an asset batch, or add its matched earthquake variants."""
import os,sys,json,hashlib,uuid
from pathlib import Path
from math import pi
from array import array
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
root=Path(__file__).resolve().parent
sys.path[:0]=[str(root),str(root.parent)]
import plan,geo,build,streets,roofs,quake,fronts,fitout,finishes
from damage import Wing
from variation import stream
from district import DAMAGE_SEED
from geo import frame,group,box,rod

out=Path(os.environ['CITY_DIR'])
out.mkdir(exist_ok=True,parents=True)
batch=int(os.getenv('BATCH',0))
phase=os.getenv('PHASE','intact')
base='pack%02d'%batch
sample=os.getenv('SAMPLE')
all_models=plan.designs()
models=[next(m for m in all_models if m.style==t[7]) for t in plan.TYPES] if sample else all_models[batch*100:(batch+1)*100]
cache={}

def setup():
    if phase=='intact':
        build.setup()
    else:
        bpy.ops.wm.open_mainfile(filepath=str(out/(base+'.blend')))
        geo.mats.update({m.name:m for m in bpy.data.materials})
        geo.init()
        build.architecture.finishes()
        for c in bpy.data.collections:
            if c.get('module'):cache[c['module']]=c
    bpy.context.preferences.filepaths.save_version=0
    fronts.init()
    finishes.building()
    geo.material('tyre','#1C1D21',rough=.81,noise=.44,scale=21)
    for c in streets.AUTO:geo.material(c,c,rough=.21,metal=.38)
    geo.local_root=geo.transform((0,0,0),(0,0,0))

def component(key,func,*args):
    key=str(key)
    if key in cache:return cache[key]
    c=bpy.data.collections.new('part '+key[:51])
    c['module']=key
    cache[key]=c
    geo.parent=c
    func(*args)
    geo.flush()
    return c

def instance(owner,part,z=0,label=''):
    ob=bpy.data.objects.new(label or part.name,None)
    ob.instance_type='COLLECTION'
    ob.instance_collection=part
    ob.empty_display_size=.08
    ob.location.z=z
    owner.objects.link(ob)
    return ob

def rear(i,levels,hit):
    with frame((0,10,0)):roofs.rear(i,levels,hit)

def local_damage(m):
    rng=stream(m,"spalling")
    p=m.width/(m.bays if m.bays%2 else m.bays+1)
    x=m.hand*(m.width/2-.21)
    with frame((x,-7.172,0)):
        quake.fissure(0,.13,rng.uniform(1.54,3.09),-rng.uniform(.081,.32)*m.hand,rng)
        for k in range(38):
            r=rng.uniform(.033,.193)
            box((-m.hand*rng.random()*p,-rng.uniform(.11,1.89),r*.274),(r*1.37,r,r*.546),
                rng.choice(('concrete','dust',fronts.palette(m)[0])),(.161,.19,rng.random()*pi))

def catalog(category,state):
    return str(uuid.uuid5(uuid.NAMESPACE_URL,'disasterworld/citykit/'+category+'/'+state))

def make(m,state):
    major=state=='major'
    prefix=m.code+' '+m.use+' '+state
    c=bpy.data.collections.new(prefix)
    c['code']=m.code
    c['condition']=state
    c['levels']=m.levels
    c['usage']=m.use
    c['width']=m.width
    c['front']="-Y"
    c['style']=m.style
    c['roof']=m.roof
    c['failure']=m.failure if major else state
    wall,_,_=fronts.palette(m)
    if state!='intact':c['fracture_seed']=str(DAMAGE_SEED)
    brick=fronts.BRICK[m.finish] if m.style in fronts.OLD else None
    wing=Wing(m,wall,brick,m.style in fronts.MODERN) if major else None
    def add(key,func,*args,z=0,kind=''):
        return instance(c,component(key,func,*args),z,kind)
    for l in range(m.levels):
        width=m.span(l)
        z=l*3.6
        hit=major and m.hit(l)
        level='L%02d '%(l+1)
        edge=m.hand if hit and m.failure!='infill' else 0
        style='shop' if m.style in fronts.SHOPS and l==0 else 'glass' if m.style in fronts.MODERN else 'punched'
        fracture=wing if hit else None
        sidekey=(m.code,l,'sides') if fracture and edge else ('sides',width,wall,style,not l,edge)
        add(sidekey,fronts.skin,width,wall,style,not l,edge,fracture,l,z=z,kind=level+'sides')
        profile=l if hit or l==0 or l==m.levels-1 else 1+(l-1)%2
        add((m.code,'street',profile,width,hit),fronts.front,m,l,width,hit,fracture,z=z,kind=level+'facade')
        floorwidth=m.span(max(0,l-1))
        plate=wing.plates.get(l) if wing else None
        floorkey=(m.code,l,'floor') if plate else ('slab',floorwidth,not l,m.category)
        add(floorkey,fronts.slab,m,l,floorwidth,False,plate,z=z,kind=level+'floor')
        if width!=floorwidth:
            def terrace():
                for side in (-1,1):
                    box((side*(floorwidth/2-.09),5,.48),(.148,23.7,.966),fronts.STEEL)
            add(('terrace',floorwidth),terrace,z=z,kind=level+'edge')
        usage=m.upper if l else m.lobby
        variant=(m.variant+l//2)%2
        damage=hit or l==0 and state!='intact' or major and l==1
        # Reserve unique rooms for fractured plates and shop floors.
        # On towers, share the expensive furniture and vary damage separately.
        bespoke=damage and wing and (plate or usage in ('school','cafe','bakery'))
        shock=stream(m,'contents',l).randrange(4) if damage else None
        roomkey=('rooms',usage,m.code,l) if bespoke else ('rooms',usage,variant,damage,shock)
        if not damage:roomkey=roomkey[:-1]
        add(roomkey,fitout.rooms,usage,variant,damage,wing if bespoke else None,l,shock,z=z,kind=level+usage)
        if damage:
            add((m.code,state,l,'fallout'),fitout.fallout,m,l,fracture,z=z,kind=level+'scattered contents')
        home=m.category in ('Housing','Hotels')
        clear=edge if fracture else 0
        add(('core',width,home,hit,clear),fitout.services,width,home,hit,clear,z=z,kind=level+'stairs')
    width=m.span(m.levels-1)
    i=fitout.PROGRAM[m.lobby]
    cap=wing.plates.get(m.levels) if wing else None
    cut=bool(cap) or bool(wing and not wing.deep and m.failure=='corner')
    add(('roof',width,m.code if cut else 'solid'),fronts.slab,m,m.levels,width,cut,cap,z=m.height,kind='Roof slab')
    add((m.code,'crown',cut),fronts.crown,m,width,cut,cap,z=m.height,kind='Roofline')
    add(('plant',i,major),fitout.equipment,i,major,z=m.height,kind='Rooftop equipment')
    add(('rear',i,m.levels,major),rear,i,m.levels,major,kind='Rear services')
    if wing and wing.deep:add((m.code,'impact'),wing.debris,wall,fronts.palette(m)[1],kind='Debris')
    elif major:add((m.code,'impact'),fronts.debris,m,wing,kind='Debris')
    if state=='local':add((m.code,'local'),local_damage,m,kind='Spalling')
    if state!='local':
        c.asset_mark()
        meta=c.asset_data
        meta.catalog_id=catalog(m.category,state)
        meta.description=f'{m.use} | {m.levels} floors | {m.width} x 24 m | {m.roof} | {state}'
        for tag in [m.category,m.style,state,m.code,m.roof]:meta.tags.new(tag)
    else:c.use_fake_user=True
    return c

def digest(c):
    # Facade vertex coordinates only. Ignore material, collection IDs and transforms.
    h=hashlib.sha256()
    for o in c.objects:
        if not o.name.startswith('L') or 'facade' not in o.name:continue
        for a in o.instance_collection.objects:
            if a.type!='MESH':continue
            data=array('f',[0])*(len(a.data.vertices)*3)
            a.data.vertices.foreach_get('co',data)
            h.update(data)
    return h.hexdigest()

def validate(c,m,state):
    assert c.asset_data or state=='local'
    parts=[o.instance_collection for o in c.objects]
    assert all(p and len(p.objects) for p in parts)
    assert sum('stairs' in o.name for o in c.objects)==m.levels
    assert sum('floor' in o.name for o in c.objects)==m.levels
    assert any(o.get('transparency') for p in parts for o in p.objects)
    # Cast two short local rays at the stair cut and the sound landing of each deck.
    for o in c.objects:
        if 'floor' not in o.name and 'Roof slab' not in o.name:continue
        if o.location.z<1:continue
        slab=next(a for a in o.instance_collection.objects if 'Shell' in a.name)
        tree=BVHTree.FromPolygons([v.co for v in slab.data.vertices],[tuple(f.vertices) for f in slab.data.polygons])
        for y,expected in ((14,False),(11.9,True)):
            hit=tree.ray_cast((7.5,y,.08),(0,0,-1),.5)[0] is not None
            assert hit==expected,(c.name,o.name,y,hit)

def run():
    setup()
    records={}
    for j,m in enumerate(models):
        if j%10==0:print('MODEL',base,phase,j,m.code,flush=True)
        c=make(m,phase)
        if phase=='major':
            d=make(m,'local')
            validate(d,m,'local')
            intact=bpy.data.collections[m.code+' '+m.use+' intact']
            assert digest(intact)!=digest(c),m.code
            a={o.instance_collection['module'] for o in intact.objects}
            assert any(o.instance_collection['module'].startswith("('rooms'") and
                       o.instance_collection['module'] not in a for o in c.objects)
        validate(c,m,phase)
        records[m.code]=digest(c)
    assert not any(o.type=='FONT' for o in bpy.data.objects)
    assert len(set(records.values()))==len(records),[k for k,v in records.items() if list(records.values()).count(v)>1]
    for mesh in bpy.data.meshes:
        assert not mesh.validate(verbose=False,clean_customdata=False),mesh.name
    # Asset collections are reusable also outside the district files.
    if phase=='intact':
        gallery=bpy.data.collections.new('Intact buildings')
        bpy.context.scene.collection.children.link(gallery)
        for j,m in enumerate(models):
            ob=instance(gallery,bpy.data.collections[m.code+' '+m.use+' intact'],label=m.code)
            ob.location.x=(j%10-4.5)*41
            ob.location.y=(j//10-4.5)*53
    if bpy.context.screen:
        for area in bpy.context.screen.areas:
            if area.type=='VIEW_3D':
                v=area.spaces.active
                v.shading.color_type='MATERIAL'
                v.overlay.show_overlays=False
                v.region_3d.view_distance=370
                v.region_3d.view_rotation=Vector((-.48,1,-.86)).to_track_quat('-Z','Y')
    print('CHECKED',len(records),phase,len(cache),'modules',sum(len(m.polygons) for m in bpy.data.meshes),'faces',flush=True)
    import surface_finish
    surface_finish.apply()
    bpy.ops.wm.save_as_mainfile(filepath=str(out/(base+'.blend')),compress=True)
    (out/(base+'-'+phase+'.json')).write_text(json.dumps(records))

if __name__=='__main__':run()

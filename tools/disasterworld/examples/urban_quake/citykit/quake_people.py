"""Cache benchmark poses, build a bank on a frozen Blender world, or sample a cast."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE),str(HERE.parent)]
from survivors import bank
from world_plan import DEFAULT


def save(path,data):
    tmp = path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(data,separators=(',',':'),allow_nan=False)+'\n')
    tmp.replace(path)


def digest(path):
    h = sha256()
    with path.open('rb') as f:
        for buf in iter(lambda:f.read(1<<22),b''):
            h.update(buf)
    return h.hexdigest()


def pose_cache(folder, source, count, seed):
    """Save exact clothed meshes for reuse. No new rig solving between seeds."""
    import bpy
    from survivors import makehuman
    from occupancy import stream
    if count<7:
        raise ValueError('At least one body per pose family is needed')
    names = ['curled','prone','prone_reach','supine','supine_reach','guarded','seated']
    rng = stream(seed,'MakeHuman','library')
    requests = [(names[i%len(names)],rng.randrange(2**31),False) for i in range(count)]
    actors = makehuman.prepare(source,requests)
    records, meshes = [],set()
    for body in actors:
        meshes.update(body.meshes)
        records.append(dict(label=body.label,character=body.character,seed=body.seed,
            radius=body.radius,head=list(body.head),chest=list(body.chest),
            bounds=[list(body.bounds[0]),body.bounds[1]],contact=list(map(list,body.contact)),
            landmarks={k:list(map(list,v)) for k,v in body.landmarks.items()},
            meshes=[m.name for m in body.meshes]))
    folder.mkdir(parents=True,exist_ok=True)
    path = folder/'quake-poses.blend'
    bpy.data.libraries.write(str(path),meshes,fake_user=True,compress=True)
    save(path.with_suffix('.json'),dict(seed=seed,sha256=digest(path),poses=records))
    print('FROZEN',len(actors),path,flush=True)


def load_actors(folder, selected=None):
    import bpy
    from mathutils import Vector
    from survivors.makehuman import Body
    path = folder/'quake-poses.blend'
    if not path.exists():
        # The fixed benchmarks use one shared set of frozen clothed meshes.
        path = folder.parent/'quake-banks'/'quake-poses.blend'
    data = json.loads(path.with_suffix('.json').read_text())
    if digest(path)!=data['sha256']:
        raise ValueError('Pose library changed')
    info = data['poses']
    chosen = sorted(selected) if selected is not None else range(len(info))
    keys = sorted({name for i in chosen for name in info[i]['meshes']})
    if not keys:
        return {},bank.fingerprint(data)
    with bpy.data.libraries.load(str(path),link=False) as (_,dst):
        dst.meshes=keys[:]
    meshes = dict(zip(keys,dst.meshes,strict=True))
    result = {}
    for i in chosen:
        record=info[i]
        body=Body.__new__(Body)
        for k in ('label','character','seed','radius'):
            setattr(body,k,record[k])
        body.meshes=[meshes[k] for k in record['meshes']]
        for mesh in body.meshes:
            mesh.use_fake_user=False
        body.head,body.chest=Vector(record['head']),Vector(record['chest'])
        body.contact=list(map(Vector,record['contact']))
        body.landmarks={k:list(map(Vector,v)) for k,v in record['landmarks'].items()}
        body.bounds=Vector(record['bounds'][0]),record['bounds'][1]
        result[i]=body
    bpy.context.view_layer.update()
    return result,bank.fingerprint(data)


def check_texture_paths():
    """Catch stale relative references when a base scene has been moved."""
    import bpy
    missing = [im.filepath for im in bpy.data.images
               if im.source == 'FILE' and not im.packed_file and im.users
               and not Path(bpy.path.abspath(im.filepath, library=im.library)).is_file()]
    if missing:
        raise ValueError(f'{len(missing)} unresolved scene textures, including {missing[0]}. '
                         'Keep the relative asset paths intact or use Blender Save As '
                         'with relative path remapping before building the bank.')


def scene_base(path):
    import bpy
    bpy.ops.wm.open_mainfile(filepath=str(path),use_scripts=False)
    check_texture_paths()
    scene=bpy.context.scene
    plan=path.with_name(scene['manifest'])
    d=json.loads(plan.read_text())
    if (scene['disaster']!=d['disaster'] or scene.get('survivor_count')
        or d['disaster'] not in ('earthquake',*bank.EVENTS) or d['schema']!='disasterworld.scene/1'
        or any('survivor_id' in ob for ob in scene.objects)):
        raise ValueError('Use a people-free benchmark world created with --survivors 0')
    return d,plan


def require_benchmark_world(d):
    """Restrict new banks to the 24 reference scenes. Replay uses the saved hashes."""
    terrain = d.get('terrain') or {}
    level = d.get('level')
    custom = d.get('population',{}).get('model') == 'disasterworld.custom-search/1'
    benchmark = (d.get('disaster') in ('earthquake',*bank.EVENTS) and not d.get('wind_heading_override')
                 and d.get('locality') in ('urban','suburban')
                 and level in (1,2,3) and d.get('layout') == level
                 and d.get('width') == d.get('depth') == 1000 and d.get('seed') == 23
                 and terrain.get('profile') == 'rolling' and terrain.get('seed') == 23
                 and d.get('collapse_rate') == .17 and d.get('appearance') == 'auto')
    if custom or not benchmark:
        raise ValueError('Placement banks are reserved for the 24 reference scenes. '
                         'Use world.py --config for direct survivor placement in custom scenes.')


def build(path,multiplier,minimum,seed,period,scale,bake_seed=None):
    d,plan=scene_base(path)
    require_benchmark_world(d)
    from survivors.quake_catalog import Builder
    actors,pose_key=load_actors(path.parent)
    generator=Builder.from_base(d,path,actors,seed,period,scale)
    data=generator.generate(multiplier,minimum)
    data.update(world_key=digest(path),plan_key=digest(plan),pose_key=pose_key,base=path.name,
                sampling_key=bank.fingerprint({k:v for k,v in d.items() if k!='population'}))
    if d['disaster'] in bank.EVENTS:
        from survivors.vehicle_audit import audit as vehicle_counts
        import bpy
        data.update(disaster=d['disaster'],locality=d['locality'],level=d['level'],
                    vehicles=vehicle_counts(bpy.context.scene),
                    impacts_key=digest(path.with_suffix('.impacts.json')))
        print('VEHICLES',data['vehicles'],flush=True)
    data['audit']=bank.audit(data)
    out=path.with_suffix('.bank.json')
    save(out,data)
    print('BANK',out.name,data['audit'],flush=True)
    if bake_seed is not None:
        # Reuse the already measured scene and actor meshes. The CLI can also
        # replay this same cast from disk without rebuilding the bank.
        del generator
        for actor in actors.values():
            actor.__dict__.pop('_frozen_tree',None)
        rows=bank.draw(data,bake_seed)
        write_cast(out,d,data,actors,rows,bake_seed,None,True,True,True)


def destination(path,data,seed,limit,glass,embedded):
    stem=Path(data['base']).stem.removesuffix('-max0')+f'-cast{seed}'
    if limit is not None:
        stem+='-n'+str(limit)
    if not glass:
        stem+='-opaque'
    if not embedded:
        stem+='-strict'
    return path.with_name(stem+'.blend')


def sample(path,seed,limit,glass,embedded,bake,verify):
    """Draw with no geometry generation. Optionally instantiate the frozen meshes."""
    data=json.loads(path.read_text())
    rows=bank.draw(data,seed,limit,glass=glass,embedded=embedded)
    requested=data['target'] if limit is None else limit
    base=path.with_name(data['base'])
    if base.suffix!='.blend':
        raise ValueError('Invalid bank base')
    dest=destination(path,data,seed,limit,glass,embedded)
    assignment=dict(bank=path.name,world_key=data['world_key'],seed=seed,
                    requested=requested,placed=len(rows),shortfall=requested-len(rows),
                    glass=glass,embedded=embedded,survivors=rows)
    print('DRAW',seed,requested,'requested,',len(rows),'placed',Counter(r['zone'] for r in rows),flush=True)
    if not bake:
        save(dest.with_suffix('.draw.json'),assignment)
        return
    if digest(base)!=data['world_key']:
        raise ValueError('Static geometry file changed. Rebuild the bank.')
    d,plan=scene_base(base)
    if data['schema']==bank.HAZARD_SCHEMA and (
            data['disaster']!=d['disaster'] or digest(base.with_suffix('.impacts.json'))!=data['impacts_key']):
        raise ValueError('Changed benchmark hazard or debris record. Rebuild the bank.')
    if digest(plan)!=data['plan_key']:
        raise ValueError('Scene plan changed. Rebuild the bank.')
    actors,key=load_actors(path.parent,{r['actor'] for r in rows})
    if key!=data['pose_key']:
        raise ValueError('Clothed bodies changed. Rebuild the bank.')
    write_cast(path,d,data,actors,rows,seed,limit,glass,embedded,verify)


def write_cast(path,d,data,actors,rows,seed,limit,glass,embedded,verify):
    import bpy
    from mathutils import Quaternion,Vector
    requested=data['target'] if limit is None else limit
    dest=destination(path,data,seed,limit,glass,embedded)
    scene=bpy.context.scene
    collection=bpy.data.collections.new('Survivors')
    scene.collection.children.link(collection)
    for r in rows:
        body=actors[r['actor']]
        if (body.label,body.character,body.seed)!=(r['pose'],r['character'],r['pose_seed']):
            raise ValueError('Wrong template')
        xf=Quaternion(r['rotation_wxyz']).to_matrix().to_4x4()
        xf.translation=Vector(r['position'])
        body.place(collection,r,xf,earthquake=d['disaster']=='earthquake')
    for ob in collection.objects:
        if ob.get('survivor_id'):
            r=rows[int(ob['survivor_id'][1:])-1]
            for k in ('alive','location','exposure_class','embedded','visible_fraction','candidate'):
                ob[k]=r[k]
    by_site=Counter(r['site'] for r in rows)
    sites=[dict(site=uid,occupants=x['occupants'],state=x['state'],injured=by_site[uid],
                excluded=0,capped=0,proposed=by_site[uid]) for uid,x in data['sites'].items()]
    cases=[{k:r[k] for k in ('site','case','floor','unit','zone','pose','pose_seed','frontage',
                               'candidate','location') if k in r} for r in rows]
    totals={k:sum(x[k] for x in sites) for k in ('occupants','injured','excluded','capped','proposed')}
    model='disasterworld.quake-search/1' if d['disaster']=='earthquake' else 'disasterworld.hazard-search/1'
    pop=dict(model=model,seed=seed,period=data['period'],scale=data['scale'],
             limit=limit,count=len(rows),totals=totals,sites=sites,cases=cases,
             bank=path.name,requested=requested,world_key=data['world_key'],glass=glass,embedded=embedded)
    if data.get('workload_model'):
        pop['workload_model']=data['workload_model']
    d['population']=pop
    save(dest.with_suffix('.json'),d)
    visibility=Counter(r['visibility'] for r in rows)
    rubble=sum(r['zone']=='rubble_void' for r in rows)
    output=dest.with_suffix('.survivors.json')
    manifest=dict(pop,schema='disasterworld.survivors/2',world=dest.with_suffix('.json').name,
        totals=dict(totals,geometry_rejected=0,placed=len(rows)),
        sites=[dict(x,placed=x['proposed'],geometry_rejected=0) for x in sites],
        survivors=rows,access_counts=dict(Counter(r['access'] for r in rows)),visibility_counts=dict(visibility),
        rubble_survivors=rubble,rejected_cases=[],shortfall=requested-len(rows))
    save(output,manifest)
    scene['manifest']=manifest['world']
    scene['survivor_count']=len(rows)
    scene['sampled_injured']=len(rows)
    scene['estimated_present']=totals['occupants']
    scene['survivor_seed']=str(seed)
    scene['survivor_manifest']=output.name
    scene['partial_survivors']=visibility['partial']
    scene['window_survivors']=visibility['through_glass']
    scene['rubble_survivors']=rubble
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(dest),compress=True)
    if verify:
        import verify_survivor_scene
        verify_survivor_scene.verify(dest)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    poses=sub.add_parser('poses',help='Freeze the shared clothed library once, in Blender')
    poses.add_argument('folder',type=Path)
    poses.add_argument('--people',type=Path,default=DEFAULT/'people')
    poses.add_argument('--size',type=int,default=140)
    poses.add_argument('--seed',type=int,default=23)
    collect=sub.add_parser('build',help='Index a people-free benchmark .blend in Blender')
    collect.add_argument('scene',type=Path)
    collect.add_argument('--multiplier',type=int,default=10)
    collect.add_argument('--minimum',type=int,default=220)
    collect.add_argument('--bake-seed',type=int,help='Also save and verify one populated Blender scene')
    collect.add_argument('--catalog-seed',type=int,default=17)
    collect.add_argument('--period',choices=('day','night'),default='day')
    collect.add_argument('--workload-scale','--injury-scale',dest='injury_scale',type=float,default=1.)
    for name in ('draw','bake','audit'):
        p=sub.add_parser(name)
        p.add_argument('bank',type=Path)
        if name=='audit':
            continue
        p.add_argument('--survivor-seed',type=int,default=23)
        p.add_argument('--count',type=int)
        p.add_argument('--no-glass',action='store_true')
        p.add_argument('--no-embedding',action='store_true')
        if name=='bake':
            p.add_argument('--skip-verification',action='store_true')
    args=parser.parse_args(sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else None)
    if args.action=='poses':
        pose_cache(args.folder.resolve(),args.people,args.size,args.seed)
    elif args.action=='build':
        if args.multiplier<1 or args.minimum<0:
            parser.error('Use a positive multiplier and nonnegative minimum')
        build(args.scene.resolve(),args.multiplier,args.minimum,args.catalog_seed,args.period,args.injury_scale,args.bake_seed)
    elif args.action=='audit':
        print(json.dumps(bank.audit(json.loads(args.bank.read_text())),indent=2))
    else:
        sample(args.bank.resolve(),args.survivor_seed,args.count,not args.no_glass,not args.no_embedding,
               args.action=='bake',not getattr(args,'skip_verification',False))


if __name__=='__main__':
    main()

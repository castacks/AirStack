"""Build the 1 km urban earthquake reference layouts and their Blender asset packs."""
from pathlib import Path
from dataclasses import asdict
from collections import Counter
from itertools import combinations
from math import cos,radians,sin
import os,sys,subprocess,argparse,json,uuid
import plan

ROOT=Path(__file__).resolve().parent
STAGES=('light','moderate','major')
CONDITIONS=('intact',)+STAGES

def reference_levels(out,level=None,city=None):
    """Keep the saved level of every layout outside the current operation."""
    path=out/'urban-levels.json'
    levels={name:i+1 for i,name in enumerate(plan.DISTRICTS)}
    if path.exists():
        saved=json.loads(path.read_text())
        for name in levels:
            if name in saved:
                if saved[name] not in range(4):
                    raise ValueError(f'Invalid earthquake level for {name}')
                levels[name]=saved[name]
    if level is not None:
        for name in levels:
            if city is None or city==name:levels[name]=level
    return levels

def rectangle(x,y,w,d,yaw):
    a,b=(d,w) if yaw%180 else (w,d)
    return (x-a/2,y-b/2,x+a/2,y+b/2)

def footprint(r):
    a=radians(r['yaw'])
    return rectangle(r['x']-5*sin(a),r['y']+5*cos(a),r['width'],24,r['yaw'])

def metadata(out,hashes=True,level=None,city=None):
    out.mkdir(parents=True,exist_ok=True)
    levels=reference_levels(out,level,city)
    models=plan.designs()
    codes={m.code for m in models}
    assert len(models)==len(codes)==1200
    catalog=['VERSION 1','']
    for group in sorted({m.category for m in models}):
        for phase in ('intact','major'):
            uid=uuid.uuid5(uuid.NAMESPACE_URL,'disasterworld/citykit/'+group+'/'+phase)
            catalog.append(f'{uid}:{group}/{phase.title()}:{group} {phase.title()}')
    (out/'blender_assets.cats.txt').write_text('\n'.join(catalog)+'\n')
    if hashes:
        for state in ('intact','major'):
            signatures={}
            for i in range(12):
                signatures.update(json.loads((out/f'pack{i:02}-{state}.json').read_text()))
            assert set(signatures)==codes and len(set(signatures.values()))==1200,state
    modelsets=[]
    parkrows=[]
    for k,name in enumerate(plan.DISTRICTS):
        rows=plan.layout(models,k,level=levels[name])
        plan.write(out/(name+'.csv'),rows)
        modelsets.append({r['code'] for r in rows})
        assert len(modelsets[-1])==len(rows)==528
        boxes={r['code']:footprint(r) for r in rows}
        for i,(kind,x,y,w,d,yaw) in enumerate(plan.parks(k)):
            boxes[kind+str(i)]=rectangle(x,y,w,d,yaw)
            parkrows.append(dict(city=name,program=kind,x=x,y=y,width=w,depth=d,area=w*d,yaw=yaw))
        for r in boxes.values():assert min(r)>=-500 and max(r)<=500
        for (a,r),(b,s) in combinations(boxes.items(),2):
            assert r[0]>=s[2] or r[2]<=s[0] or r[1]>=s[3] or r[3]<=s[1],(a,b,r,s)
        print(name,Counter(r['damage'] for r in rows),sum(p['area'] for p in parkrows if p['city']==name))
    assert set.union(*modelsets)==codes and not set.intersection(*modelsets)
    assert all(len(a&b)==128 for a,b in combinations(modelsets,2))
    (out/'urban-levels.json').write_text(json.dumps(levels,indent=2)+'\n')
    plan.write(out/'parks.csv',parkrows)
    plan.write(out/'buildings.csv',[dict(**asdict(m),pack=f'pack{n//100:02}.blend',
        districts=' '.join(name for name,pool in zip(plan.DISTRICTS,modelsets) if m.code in pool))
        for n,m in enumerate(models)])

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--blender',default=os.getenv('BLENDER','blender'))
    p.add_argument('--out',type=Path,default=Path(os.getenv('CITY_DIR',ROOT/'results')))
    p.add_argument('step',nargs='?',default='all',choices=['all','intact','major','previews','cities','photos','parks','metadata','verify','plan'])
    p.add_argument('--damage-seed',type=int,default=int(os.getenv('URBAN_DAMAGE_SEED','0')),
                   help='Seed for building damage during the major or all build. Does not change layout.')
    p.add_argument('--standalone',action='store_true',help='Append each building into each city (slow). Default links the neighboring packs.')
    p.add_argument('--city',choices=plan.DISTRICTS)
    p.add_argument('--level',type=int,choices=range(4),default=os.getenv('LEVEL'),
                   help='Earthquake level. 0 builds only the baseline, 1–3 add light, moderate or major damage.')
    p.add_argument('--batch',type=int,choices=range(12))
    args=p.parse_args()
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    levels=reference_levels(out,args.level,args.city)
    def run(script,**env):
        print(script,env,flush=True)
        subprocess.run([args.blender,'-b','--factory-startup','--python-exit-code','1','-P',str(ROOT/script)],
                       env={**os.environ,'URBAN_DAMAGE_SEED':str(args.damage_seed),'CITY_DIR':str(out),'CITY_LINKS':'0' if args.standalone else '1',**env},check=True)
    batches=range(12) if args.batch is None else [args.batch]
    if args.step=='all' and args.batch is not None:p.error('Use --batch with individual building steps.')
    for phase in ('intact','major'):
        if args.step in ('all',phase):
            for n in batches:run('library.py',BATCH=str(n),PHASE=phase)
    if args.step in ('all','plan','metadata','cities'):
        metadata(out,hashes=args.step in ('all','metadata'),level=args.level,city=args.city)
    if args.step in ('all','previews'):
        for n in batches:
            for s in ('intact','major'):run('preview.py',BATCH=str(n),PHASE=s,TILE='156',SAMPLES='2')
    if args.step in ('all','verify'):
        run('verify_world.py')
        run('verify_pack.py')
    if args.step=='all':run('extract_sources.py')
    for step in ['cities','verify']:
        if args.step in ('all',step):
            for k,name in enumerate(plan.DISTRICTS):
                if args.city and args.city!=name:continue
                for condition in (('intact','quake') if levels[name] else ('intact',)):
                    run('district_scene.py' if step=='cities' else 'verify_city.py',
                        LAYOUT=str(k),CONDITION=condition,LEVEL=str(levels[name]))
    if args.step in ('all','photos'):
        for k,name in enumerate(plan.DISTRICTS):
            if not args.city or args.city==name:
                run('neighborhood.py',LAYOUT=str(k),LEVEL=str(levels[name]),
                    CONDITION='quake' if levels[name] else 'intact')
        for key in ('966','885','461','686','1'):
            for s in ('intact','major'):run('photograph.py',PHOTO=key,VIEW_STATE=s)
        for key in ('0-5','2-0','2-1','0-3','2-3','0-1','0-2','0-4','0-0','2-2','0-9'):
            run('photograph.py',PHOTO=key)
    if args.step in ('parks','all'):run('park_library.py')
if __name__=='__main__':main()

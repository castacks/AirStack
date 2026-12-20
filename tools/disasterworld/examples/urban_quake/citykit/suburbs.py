"""Build the 1 km suburban earthquake reference layouts and their Blender asset library."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import suburb_plan as model

ROOT=Path(__file__).resolve().parent
STAGES=('light','moderate','major')


def manifest(data,out):
    fields=('id','kind','x','y','angle','w','d','road','side','setback','seed','grade')
    with (out/(data['name']+'.csv')).open('w',newline='') as f:
        writer=csv.DictWriter(f,fields,extrasaction='ignore')
        writer.writeheader()
        writer.writerows(data['lots'])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('step',choices=['plan','build','verify','photos','library','all'])
    p.add_argument('--out',type=Path,default=ROOT/'results/suburban')
    p.add_argument('--blender',default=os.getenv('BLENDER','blender'))
    p.add_argument('--district',choices=model.NAMES)
    p.add_argument('--level',type=int,choices=range(4),default=os.getenv('LEVEL'),
                   help='Earthquake level. 0 builds only the baseline, 1–3 add light, moderate or major damage.')
    p.add_argument('--threads',type=int,default=4)
    args=p.parse_args()
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    def run(script,*parameters,level=None):
        env=os.environ.copy()
        if level is not None:env['LEVEL']=str(level)
        subprocess.run([args.blender,'-b','--factory-startup','-t',str(args.threads),
                        '--python-exit-code','1','-P',str(ROOT/script),'--',*map(str,parameters)],env=env,check=True)
    if args.step in ('all','library'):
        import parcel_catalog
        # Separate Blender processes release all shared data between packs.
        for name in parcel_catalog.packs():
            run('suburb_assets.py',out,name)
        run('audit_buildings.py',out)
        if args.step=='library':return
    for i,name in enumerate(model.NAMES):
        if args.district and args.district!=name:continue
        path=out/f'p{i}.json'
        if args.step in ('plan','all') or (args.step=='build' and not path.exists()):
            data=model.populate(model.network(i),level=args.level)
        else:
            data=json.loads(path.read_text())
            if data['name']!=name:raise ValueError(f'{path} does not describe {name}')
            if args.level is not None:model.set_level(data,args.level)
        model.verify(data)
        level=data.get('level',i+1)
        if args.step in ('plan','all','build'):
            path.write_text(json.dumps(data,separators=(',',':')))
            manifest(data,out)
        if args.step in ('all','build','verify'):
            for condition in (('intact','quake') if level else ('intact',)):
                run('suburb_scene.py',path,'verify' if args.step=='verify' else 'build',condition,level=level)
        if args.step in ('all','photos'):
            stages=('intact',STAGES[level-1]) if level else ('intact',)
            for stage,names in zip(stages,[
                [('Main street','estate','ranch'),('terrace','market','apartments'),
                 ('school','colonial','Woodland edge','Estate street','Estate overview','Back gardens')][i],
                [('cottage','diner','workshop'),('Main street','clinic','apartments'),
                 ('duplex','school','colonial')][i]]):
                run('suburb_photos.py',out/(name+'-'+stage+'.blend'),*names)


if __name__=='__main__':main()

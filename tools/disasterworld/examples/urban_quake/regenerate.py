"""Create and verify four scenarios and the shared kit. Add --review to build the offline comparison."""
import argparse, os, shutil, subprocess, sys, tempfile
from pathlib import Path

root=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--review',action='store_true')
parser.add_argument('--output',type=Path,default=root/'results')
parser.add_argument('--damage-seed',type=int,default=0,
                    help='Vary local damage details while keeping the district, grades and cameras fixed')
parser.add_argument('--threads',type=int,default=8)
parser.add_argument('--blender',default=os.getenv('BLENDER') or shutil.which('blender')
                    or str(Path.home()/'.local/opt/blender-current/blender'))
args=parser.parse_args()
dest=args.output.resolve()
dest.mkdir(parents=True,exist_ok=True)
if shutil.disk_usage(dest).free<512*1024**2:
    sys.exit('Less than 512 MiB free. Choose a different output directory.')
def run(script,state='intact',load=False,**options):
    env=dict(os.environ,URBAN_OUTPUT=str(dest),STATE=state,URBAN_DAMAGE_SEED=str(args.damage_seed),PYTHONDONTWRITEBYTECODE='1')
    env.update({k:str(v) for k,v in options.items()})
    src=[str(dest/(state+'.blend'))] if load else ['--factory-startup']
    cmd=[args.blender,'-b',*src,'-t',str(args.threads),'--python-exit-code','1','-P',str(root/script)]
    print(state,script,options.get('VIEWS',''),flush=True)
    subprocess.run(cmd,cwd=root,env=env,check=True)
from district import sites,STATES,ALLEY_VIEWS
for stage in STATES:
    run('build.py',stage)
    run('verify.py',stage,True,CROSSING_OUTPUT=dest/(stage+'-crossing.json'))
run('crosscheck.py')
run('kit.py')
if args.review:
    fronts=','.join(s.name+'-front' for s in sites)
    roads='Road,Pavement,Curb,Subsidence,Crossing'
    with tempfile.TemporaryDirectory(prefix='review-',dir=dest) as work:
        for stage in STATES:
            if stage in ('light','moderate'):
                groups=[(roads+','+fronts+',District,Aerial,Junction',650,3)]
            elif stage=='quake':
                focus=('Linden','Alder','Forma','Meridian','Harbor','Rye','Axis')
                groups=[(','.join(n+'-front' for n in focus)+',Detail,Road',900,4),
                        ('District,Aerial,Skyline,Junction,Service,Court,Plant,Stairs,BlockSW,BlockSE,BlockNW,BlockNE,Pavement,Curb,Subsidence,Crossing',850,3),
                        (','.join(s.name+'-front' for s in sites if s.name not in focus),715,3),
                        (','.join(s.name+'-'+v for s in sites for v in ('roof','room1','room2')),610,3)]
            else:
                tall=('Northline','Harbor','Meridian','Pearl')
                groups=[(roads,830,3),
                        (','.join(s.name+'-front' for s in sites if s.name not in tall),680,3),
                        (','.join(n+'-front' for n in tall),800,4),
                        (','.join(s.name+'-'+v for v in ('room1','room2','roof') for s in sites),610,3),
                        ('District,Aerial,Skyline,Junction,Service,Court,Detail,Plant,Stairs,BlockSW,BlockSE,BlockNW,BlockNE',940,3)]
            if stage in ('intact','quake'):
                groups.append((','.join(ALLEY_VIEWS),840,4))
            for views,width,samples in groups:
                run('render.py',stage,True,REVIEW_DIR=work,VIEWS=views,WIDTH=width,SAMPLES=samples)
            if stage in ('intact','quake'):
                run('inspect_closeups.py',stage,True,REVIEW_DIR=work)
        run('inspect_damage.py','quake',True,REVIEW_DIR=work)
        subprocess.run([sys.executable,str(root/'review.py'),work,str(dest)],check=True)

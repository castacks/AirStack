"""Create a renderer-neutral plan or assemble it using the provided Blender collections."""
import terrain
import scene_config
from survivors import custom
import argparse,json,os,subprocess
from pathlib import Path
from world_plan import DEFAULT,create,hazards

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--locality',choices=('urban','suburban'),default='suburban')
    parser.add_argument('--layout',type=int,choices=(1,2,3),default=1)
    parser.add_argument('--width',type=float,default=1000,help='East-west extent, metres')
    parser.add_argument('--depth',type=float,default=1000,help='North-south extent, metres')
    parser.add_argument('--disaster',choices=hazards.DISASTERS,default='earthquake')
    parser.add_argument('--level',type=int,choices=range(4),default=2)
    parser.add_argument('--seed',type=int,default=23)
    parser.add_argument('--survivors',type=int,help='Optional upper bound on injured candidates. Use 0 to skip all people.')
    parser.add_argument('--survivor-seed',type=int,help='Change population without changing the disaster')
    parser.add_argument('--occupancy-period',choices=('day','night'),help='Occupancy scenario (default day)')
    parser.add_argument('--workload-scale','--injury-scale',dest='injury_scale',type=float,help='Multiplier for the automatic search workload (default 1)')
    parser.add_argument('--survivor-bank',type=Path,help='Reuse one fixed benchmark bank. Outputs stay beside it.')
    parser.add_argument('--no-embedding',action='store_true',help='Exclude visual overlaps with loose rubble')
    parser.add_argument('--no-glass',action='store_true',help='Exclude through-glass witnesses')
    parser.add_argument('--people',type=Path,help='MakeHuman library directory, default <assets>/people')
    parser.add_argument('--appearance',choices=('auto','original'),help='Use available NVIDIA materials and furniture by default')
    parser.add_argument('--materials',type=Path,help='Base and vMaterials_2 parent, default <assets>/vendor/Materials')
    parser.add_argument('--residential',type=Path,help='NVIDIA Residential folder, default <assets>/vendor/Assets/ArchVis/Residential')
    parser.add_argument('--wind-heading',type=float,
                        help='Hurricane transport or tornado travel in degrees CCW from +X. Defaults to a seeded heading.')
    parser.add_argument('--collapse-rate',type=float,default=.17,
                        help='Fraction in expectation of eligible level 3 earthquake sites with total loss (0 to 1)')
    parser.add_argument('--terrain',choices=tuple(terrain.PROFILES),default='rolling')
    parser.add_argument('--terrain-seed',type=int,help='Defaults to the scene seed')
    parser.add_argument('--assets',type=Path,default=DEFAULT,help='Folder containing city/ or suburban/')
    parser.add_argument('--out',type=Path,default=Path('runs'))
    output=parser.add_mutually_exclusive_group()
    output.add_argument('--plan-only',action='store_true')
    output.add_argument('--usd',action='store_true',
                        help='Also export and verify a static USD stage beside the Blender scene')
    parser.add_argument('--from-plan',type=Path,help='Read a saved scene plan. Bank-based casts replay beside their original bank.')
    parser.add_argument('--blender',default=os.getenv('BLENDER','blender'))
    parser.add_argument('--threads',type=int,default=4)
    args=scene_config.parse(parser)
    if args.from_plan:
        if args.survivor_bank:
            parser.error('Choose either --from-plan or --survivor-bank')
        d=json.loads(args.from_plan.read_text())
        if d.get('schema')!='disasterworld.scene/1':parser.error('Unsupported plan schema')
        saved=d.get('population',{})
        if saved.get('model') in ('disasterworld.quake-search/1','disasterworld.hazard-search/1'):
            # The saved cast belongs to specific frozen geometry and poses.
            # Re-estimating injuries would silently replace the approved draw.
            name=saved.get('bank','')
            if not name.endswith('.bank.json') or Path(name).name!=name:
                parser.error('Invalid benchmark bank filename in scene plan')
            args.survivor_bank=args.from_plan.with_name(name)
            if args.survivor_seed is None:args.survivor_seed=saved['seed']
            if args.survivors is None:args.survivors=saved.get('limit')
            args.no_glass |= not saved['glass']
            args.no_embedding |= not saved['embedded']
    if args.survivor_bank:
        from quake_people import destination, sample
        if any(x is not None for x in (
                args.people,args.injury_scale,args.occupancy_period,
                args.appearance,args.materials,args.residential,args.wind_heading,args.terrain_seed)):
            parser.error('A bank already contains the world, poses and occupancy. Rebuild it to change them.')
        path=args.survivor_bank.resolve()
        if not path.is_file():parser.error(f'Missing benchmark bank {path}')
        data=json.loads(path.read_text())
        if args.from_plan:
            from survivors.bank import fingerprint
            if (saved['world_key']!=data['world_key'] or
                    fingerprint({k:v for k,v in d.items() if k!='population'})!=data['sampling_key']):
                parser.error('Scene plan and benchmark bank describe different worlds')
        seed=23 if args.survivor_seed is None else args.survivor_seed
        limit=None if args.survivors is None else min(args.survivors,data['target'])
        if args.survivor_count is not None:
            limit=None if args.survivor_count=='auto' else args.survivor_count
        if limit is not None and limit<0:
            parser.error('Survivors must be nonnegative')
        if args.plan_only:
            sample(path,seed,limit,not args.no_glass,not args.no_embedding,False,False)
            return
        command=[args.blender,'-b','--factory-startup','-t',str(args.threads),
                 '--python-exit-code','1','-P',str(Path(__file__).with_name('quake_people.py')),
                 '--','bake',str(path),'--survivor-seed',str(seed),'--skip-verification']
        if args.no_embedding:command.append('--no-embedding')
        if args.no_glass:command.append('--no-glass')
        if limit is not None:command.extend(('--count',str(limit)))
        subprocess.run(command,check=True)
        blend=destination(path,data,seed,limit,not args.no_glass,not args.no_embedding)
        # A fresh process avoids retaining the old city during reload of the
        # populated copy, which can otherwise double peak memory use.
        subprocess.run([args.blender,'-b','--factory-startup','-t',str(args.threads),
                        '--python-exit-code','1','-P',str(Path(__file__).with_name('verify_survivor_scene.py')),
                        '--',str(blend)],check=True)
        if args.usd:
            from usd_export import export_scene
            export_scene(blend,blend.with_suffix('.usdc'),args.blender,args.threads)
        return
    if not args.from_plan:
        d=create(args.locality,args.width,args.depth,args.disaster,args.level,args.seed,args.layout,args.assets,args.terrain,args.terrain_seed,args.collapse_rate,args.wind_heading)
    old=d.get('population',{})
    mode=args.survivor_count
    if args.survivors is not None and args.survivors < 0:
        parser.error('Survivors must be nonnegative')
    empty = old.get('model')==custom.BASE or old.get('limit')==0 or (old.get('strict') and old.get('count')==0)
    if empty and args.survivors is None and mode is None and old.get('model')!=custom.MODEL:
        args.survivors=0
    if old.get('model')==custom.MODEL:
        if args.survivors is not None:
            parser.error('Use --survivor-count to change the requested count in a custom scene')
        if mode is None:mode=old['survivor_count']
        args.no_glass |= not old['glass']
        args.no_embedding |= not old['embedded']
    if mode is None and args.survivors!=0:
        mode='auto'
    if mode is None and (args.no_embedding or args.no_glass):
        parser.error('Observation filters require a custom count, scene config or benchmark bank')
    if old.get('model') not in (custom.BASE,custom.MODEL) or not old.get('workload_model'):
        # Legacy medical scales and casualty draws are never search parameters.
        old={key:old[key] for key in ('seed','period') if key in old}
    def option(value,key,default=None):
        return value if value is not None else old.get(key,default)
    try:
        settings=dict(seed=option(args.survivor_seed,'seed',d['seed']),
            period=option(args.occupancy_period,'period','day'),scale=option(args.injury_scale,'scale',1.))
        if mode is not None:
            pop=custom.plan(d,mode,**settings,glass=not args.no_glass,embedded=not args.no_embedding)
            if args.survivors is not None:
                mode=min(args.survivors,pop['auto_target'])
                pop=custom.plan(d,mode,**settings,glass=not args.no_glass,embedded=not args.no_embedding)
        else:
            pop=custom.plan(d,0,**settings)
            pop['model']=custom.BASE
    except ValueError as exc:
        parser.error(str(exc))
    d['population']=pop
    print('Population before geometry checks',pop.get('totals',pop),flush=True)
    if not args.from_plan or args.appearance or args.materials or args.residential:
        d['appearance']=args.appearance or 'auto'
    stem=("{locality}-{layout:02d}-{width:g}x{depth:g}-{disaster}-L{level}-s{seed}").format(**d)
    if 'terrain' in d:
        stem+='-{profile}-t{seed}'.format(**d['terrain'])
    if d.get('wind_heading_override'):stem+=f"-w{d['wind_heading_deg']:g}"
    if d.get('collapse_rate',.17)!=.17:stem+=f"-c{d['collapse_rate']:g}"
    stem+=f"-inj-{pop['period']}-s{pop['seed']}"
    if mode is not None:
        stem+=f"-search-{mode}"
        if args.no_glass:stem+='-no-glass'
        if args.no_embedding:stem+='-no-embedding'
    elif pop['limit'] is not None:stem+=f"-max{pop['limit']}"
    if pop['scale']!=1.:stem+='-rate'+str(pop['scale']).replace('.','p')
    if d.get('appearance')=='original':stem+='-original'
    if Path(stem).name!=stem:parser.error("Invalid scenario identifier")
    args.out.mkdir(parents=True,exist_ok=True)
    path=args.out/(stem+'.json')
    path.write_text(json.dumps(d,separators=(',',':'),allow_nan=False))
    detail=(f"{sum('wind_damage' in b for b in d['buildings'])} wind sites, fragments measured in Blender"
            if d.get('wind_model') else f"{len(d['sources'])} planned debris sources")
    print(path,len(d['buildings']),'buildings,',detail,flush=True)
    if not d['buildings']:print('No complete asset fits this footprint.')
    if not args.plan_only:
        script=Path(__file__).with_name('world_blender.py')
        subprocess.run([args.blender,'-b','--factory-startup','-t',str(args.threads),
                        '--python-exit-code','1','-P',str(script),'--',str(path.resolve()),
                        str(args.assets.resolve()),*[str(q.resolve()) if q else ''
                            for q in (args.materials,args.residential,args.people)]],check=True)

        if mode is not None:
            subprocess.run([args.blender,'-b','--factory-startup','-t',str(args.threads),
                            '--python-exit-code','1','-P',str(Path(__file__).with_name('verify_survivor_scene.py')),
                            '--',str(path.with_suffix('.blend'))],check=True)
            result=json.loads(path.with_suffix('.survivors.json').read_text())
            print('Survivors',result['status'],result['count'],'of',result['requested'],
                  'requested, shortfall',result['shortfall'],flush=True)
        if args.usd:
            from usd_export import export_scene
            export_scene(path.with_suffix('.blend'),path.with_suffix('.usdc'),args.blender,args.threads)


if __name__=='__main__':main()

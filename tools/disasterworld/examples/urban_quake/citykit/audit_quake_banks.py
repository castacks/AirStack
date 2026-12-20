"""Re-run the location and seed checks from cached banks without launching Blender."""
import argparse
from collections import Counter,defaultdict
import csv
import json
from math import dist
from pathlib import Path

from quake_people import digest,save
from survivors import bank
from world_plan import DEFAULT


def inspect(path,update=False):
    d=json.loads(path.read_text())
    world=path.with_name(d['base'])
    if digest(world)!=d['world_key'] or digest(world.with_suffix('.json'))!=d['plan_key']:
        raise ValueError(f'Changed world {world}')
    plan=json.loads(world.with_suffix('.json').read_text())
    poses=json.loads(path.with_name('quake-poses.json').read_text())
    assert bank.fingerprint(poses)==d['pose_key']
    sites={b['id']:b for b in plan['buildings']}
    groups=defaultdict(list)
    for j,r in enumerate(d['rows']):
        assert j==r['candidate']
        b=sites[r['site']]
        assert d['sites'][r['site']]['mass']>0 and d['sites'][r['site']]['occupants']>0
        assert (b.get('collapse') or b['asset_grade'] or b.get('wall_impacts'))
        level=r['floor']
        assert r['source_floor']==(level or None)
        if level:
            assert level<=b['rule']['levels'] and not b.get('collapse')
            if b['kind'] in ('apartments','terrace'):
                assert b['rule']['loss'][r['unit']-1][level-1]>0
        if r['embedded']:
            assert b['collapse'] and r['zone']=='rubble_embedded'
        actor=poses['poses'][r['actor']]
        assert (r['pose'],r['character'],r['pose_seed'])==(actor['label'],actor['character'],actor['seed'])
        assert r['pose'] in ('seated','guarded','curled','prone','prone_reach','supine','supine_reach')
        assert r['visible_fraction']>=.05 and r['connected_samples']>=4
        assert bank.sheltered_surface(r)
        assert all(j in d['rows'][i]['conflicts'] for i in r['conflicts'])
        groups[r['location']].append(r)
    spatial=bank.Locations()
    for group in groups.values():
        assert spatial.find(group[0]['position']) is None
        assert spatial.add(group[0].copy())
    if update:
        bank.prepare(list(groups.values()),d['sites'])
    result=bank.audit(d)
    if update:
        d['audit']=result
        save(path,d)
    else:
        assert result==d['audit']
    rows=bank.draw(d,23)
    assert bank.draw(d,23)==rows and all(r['alive'] and r['injured'] for r in rows)
    counts=Counter(r['site'] for r in rows)
    assert all(v<=d['sites'][k]['occupants'] for k,v in counts.items())
    assert not any(r['site']==s['site'] or dist(r['position'],s['position'])<25.
                   for j,r in enumerate(rows) for s in rows[:j] if r['character']==s['character'])
    strict=bank.draw(d,23,embedded=False,glass=False)
    assert all(not r['embedded'] and r['visibility']!='through_glass' for r in strict)
    summary=dict(locality=plan['locality'],level=plan['level'],layout=plan['layout'],world_seed=plan['seed'],
                 catalog_seed=d['seed'],**{k:v for k,v in result.items() if not isinstance(v,dict)},
                 highest_floor=max((r['floor'] for r in d['rows']),default=0),
                 seed23_placed=len(rows),seed23_buildings=len(counts),
                 seed23_above_ground_floor=sum(r['floor']>1 for r in rows),
                 seed23_glass=sum(r['visibility']=='through_glass' for r in rows),
                 seed23_occluded_head_or_chest=sum(r['visibility']=='partial' for r in rows),
                 seed23_under_40pct=sum(r['visible_fraction']<.4 for r in rows),
                 seed23_under_20pct=sum(r['visible_fraction']<.2 for r in rows),
                 seed23_under_10pct=sum(r['visible_fraction']<.1 for r in rows),
                 seed23_arm_hand_under_20pct=sum(r['visible_fraction']<.2 and
                     r.get('visible_part','').endswith(('_arm','_hand')) for r in rows),
                 seed23_breach=sum(r['zone'].startswith('breach') for r in rows),
                 seed23_embedded=sum(r['embedded'] for r in rows),
                 seed23_strict_no_glass_count=len(strict))
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path,nargs='?',default=DEFAULT/'quake-banks')
    p.add_argument('--update',action='store_true',help='Refresh weights and audit after a sampler change')
    args=p.parse_args()
    library=args.folder/'quake-poses.blend'
    assert digest(library)==json.loads(library.with_suffix('.json').read_text())['sha256']
    results=[]
    for path in sorted(args.folder.glob('*.bank.json')):
        row=inspect(path,args.update)
        print(row,flush=True)
        results.append(row)
    if not results:
        raise ValueError('No banks')
    with (args.folder/'earthquake_placement_audit.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)


if __name__=='__main__':
    main()

"""Export a compact, offline map of the actual cached earthquake seed draws."""
import argparse
from base64 import b64encode
from math import cos,sin
from pathlib import Path
import json
from suburb_homes import ENVELOPE, plan as house_plan
from survivors import bank
from wind import bounds
from world_plan import DEFAULT


def footprint(b):
    if b['kind'] in ENVELOPE:
        w,h,_,_,center,*_=house_plan(b['kind'],b['lot']['seed'])
        y=b['lot']['setback']
        rect=center-w/2,center+w/2,y,y+h
    else:
        rect=bounds(b)
    x0,x1,y0,y1=rect
    a=b['yaw']
    x,y,z=b['origin']
    pts=[round(coord,1) for u,v in ((x0,y0),(x1,y0),(x1,y1),(x0,y1))
         for coord in (x+u*cos(a)-v*sin(a),y+v*cos(a)+u*sin(a))]
    return [3 if b.get('collapse') else b['asset_grade'],pts,b['id'],b['kind']]


def dataset(path,frames=None):
    d=json.loads(path.read_text())
    scene=json.loads(path.with_name(d['base']).with_suffix('.json').read_text())
    buildings=list(map(footprint,scene['buildings']))
    hosts={b[2]:i for i,b in enumerate(buildings)}
    rows=[[int(r['location'][1:]),round(r['position'][0],2),round(r['position'][1],2),
           r['floor'],hosts[r['site']],r['zone'],r['pose'],round(100*r['visible_fraction'],2),
           r['visibility'],r.get('visible_part','')] for r in d['rows']]
    draws=[[r['candidate'] for r in bank.draw(d,seed)] for seed in range(100)]
    views={}
    if frames:
        for plan in path.parent.glob(Path(d['base']).stem.removesuffix('-max0')+'-cast*.survivors.json'):
            cast=json.loads(plan.read_text())
            seed=cast['seed']
            if (cast['bank']!=path.name or cast['world_key']!=d['world_key'] or seed not in range(100)
                or cast['survivors']!=bank.draw(d,seed)):
                continue
            prefix=plan.name.removesuffix('.survivors.json')[:90]+'-'
            for pic in sorted(frames.glob(prefix+'S*.jpg')):
                uid=pic.name[len(prefix):].split('-')[0]
                if any(r['id']==uid for r in cast['survivors']):
                    views[f'{seed}/{int(uid[1:])}']=b64encode(pic.read_bytes()).decode('ascii')
    return scene['locality']+str(scene['level']),dict(b=buildings,r=rows,s=draws,v=views,
        n=d['audit']['locations'],w=scene['width'],h=scene['depth'],seed=scene['seed'])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',nargs='?',type=Path,default=DEFAULT/'quake-banks')
    p.add_argument('--frames',type=Path,help='Embed selected quake_preview JPEGs from the matching casts')
    args=p.parse_args()
    data=dict(dataset(path,args.frames) for path in sorted(args.folder.glob('*.bank.json')))
    if not data:
        raise ValueError('No banks available')
    payload=json.dumps(data,separators=(',',':'),ensure_ascii=True).replace('<',r'\u003c')
    out=args.folder/'earthquake_survivors.html'
    out.write_text(Path(__file__).with_suffix('.html').read_text().replace('/*BANKS*/',payload))
    print('MAP',list(data),out.stat().st_size,'bytes')


if __name__=='__main__':
    main()

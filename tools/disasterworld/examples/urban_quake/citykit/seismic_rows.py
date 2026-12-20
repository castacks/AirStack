"""Seeded groups of cracked, deglazed and breached storefronts or housing units."""
from math import cos
from random import Random

import impact
import seismic_regions
import residential_failure
import suburb_failure


ATTACHED = ('terrace', 'apartments')


def _select(b, seed, level):
    """Sample separated damage on previously intact wall sections."""
    rule = b['rule']
    attached = b['kind'] in ATTACHED
    columns = rule['loss'] if attached else list(zip(*rule['loss']))
    n = len(columns)
    levels = rule['levels']
    # Compare actual storey and bay indices. Keep a sound wall between
    # disjoint failures, including those stacked over the same footprint.
    existing = [(i,j) for i,column in enumerate(columns) for j,value in enumerate(column)
                if value==2] or [(rule['focus'],rule.get('origin_floor',0))]
    def separate(i,j,occupied):
        return all(abs(i-col)+abs(j-floor)>1 for col,floor in occupied)
    # The two corner returns, entrance supports and raised workshop door
    # are unsuitable for a new breach or a shower of window glass.
    eligible = [(i,j) for i,column in enumerate(columns)
                if (attached or (0<i<n-1 and abs(i-n//2)>1))
                and not (i==1 and b['kind']=='workshop')
                for j,value in enumerate(column) if not value
                and separate(i,j,existing)]
    key = f"quake/row/{seed}/{b['id']}/{b['design_id']}"
    # Select a maximal set before drawing severities. Higher loads retain
    # these same weak points. Favor distributing failures across the block.
    rng = Random(key+'/weak-pier')
    rng.shuffle(eligible)
    slots = []
    for i,j in eligible:
        if separate(i,j,slots):
            slots.append((i,j))
    seen = set()
    distinct = []
    stacked = []
    for slot in slots:
        (stacked if slot[0] in seen else distinct).append(slot)
        seen.add(slot[0])
    slots = distinct+stacked
    area = 2*(b['width']+b['depth'])*b['height']
    alignment = abs(cos(b['hazard']['direction']-b['yaw']))
    draws = seismic_regions.draw(b,seed,level,area,len(slots),bias=.84+.24*alignment)
    result = []
    occupied = existing+slots[:len(draws)]
    for (i,floor),severity in zip(slots,draws):
        r = Random(f'{key}/column/{i}/{floor}')
        count = 1
        if levels>1 and severity=='major':
            # A failed pier may carry the next storey with it. Preserve
            # separation from all previous and planned weak points.
            load = .65*b['hazard']['response']+.35*b['hazard']['shaking']
            if r.random()<.58*load*level/3:
                others = [p for p in occupied if p!=(i,floor)]
                for other in (floor-1,floor+1):
                    if (0<=other<levels and not columns[i][other]
                            and separate(i,other,others)):
                        count = 2
                        occupied.append((i,other))
                        floor = min(floor,other)
                        break
        result.append(dict(group=len(result)+1,severity=severity,column=i+1,
                           floor=floor+1,bays=count))
    return result


def _panels(regions):
    for region in regions:
        start = region['floor']-1
        for floor in range(start,start+region['bays']):
            yield [region['column']-1,floor]


def _recipe(b):
    lot = b['lot']
    grade = b.get('seismic_base_grade',b['asset_grade'])
    args = b['kind'],lot['seed'],grade,lot['w'],lot['d']
    # Legacy plans contain only through-wall losses indexed from zero.
    rows = b['seismic_rows']
    cracks,glazing = [],[]
    if 'seismic_regions' in b:
        def panels(severity):
            return list(_panels(r for r in b['seismic_regions'] if r['severity']==severity))
        rows,glazing,cracks = map(panels,('major','moderate','minor'))
    if b['kind'] in ATTACHED:
        recipe = residential_failure.attached_failure(*args,extra=rows,glazing=glazing)
    else:
        recipe = suburb_failure.describe(*args,damage_seed=0,extra=rows,glazing=glazing)
        if 'seismic_regions' in b:
            # The incident grade describes the entire parcel. The upper row
            # controls whether a nearby rooftop installation lost its mount.
            recipe['grade'] = b['asset_grade']
            recipe['failed_roof_bays'] = [j for j,g in enumerate(recipe['loss'][-1]) if g==2]
    # Cracking is confined to the skin. No missing glass, fan or room loss.
    if cracks:
        recipe['surface_cracks'] = cracks
    return recipe


def prepare(d):
    """Replace the affected source fans before any contacts are evaluated."""
    if d['disaster']!='earthquake' or d['locality']!='suburban' or not d['level']:
        return
    affected = set()
    sources = []
    for b in d['buildings']:
        if not b['asset_grade'] or b.get('collapse') or b.get('seismic_rows'):
            continue
        if b['kind'] not in ATTACHED and b['kind'] not in suburb_failure.PITCH:
            continue
        hits = _select(b,d['seed'],d['level'])
        if not hits:
            continue
        b['seismic_regions'] = hits
        b['seismic_rows'] = list(_panels(hits))
        if seismic_regions.local_base(b,d['seed']):
            b['seismic_base_grade'] = 1
        recipe = _recipe(b)
        for src in recipe.pop('sources'):
            sources.append(impact.transform(src,*b['origin'][:2],b['yaw'],b['id']+'/'))
        b['rule'] = recipe
        affected.add(b['id'])
    if affected:
        d['sources'] = [s for s in d['sources'] if s['key'].rsplit('/',1)[0] not in affected]+sources


def variant(base,b):
    """Rebuild only selected lots, including the displaced rooms and vehicles."""
    import landscape as land
    import suburb_scene
    p = b['lot']
    recipe = _recipe(b)
    key = ('fractured row',b['id'],b['asset'],b.get('seismic_base_grade'),
           tuple(map(tuple,b['seismic_rows'])),
           tuple(r['severity'] for r in b.get('seismic_regions',())))
    result = land.template(key,suburb_scene.parcel,b['kind'],p['seed'],b['asset_grade'],
                           p['w'],p['d'],p['setback'],recipe)
    for k,v in base.items():
        result[k] = v
    result['quake_row_losses'] = (seismic_regions.metrics(b)['quake_secondary_bays']
                                  if 'seismic_regions' in b else len(b['seismic_rows']))
    return result

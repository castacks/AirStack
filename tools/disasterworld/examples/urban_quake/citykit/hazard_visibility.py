"""Audit fixed hurricane, tornado and fire survivor banks without launching Blender.

Run from citykit with no arguments to include all three hazards. Use
--disaster hurricane (or multiple hazard names) to report completed sets.
Each selected hazard must have all six reference banks.
"""
import argparse
from base64 import b64encode
from collections import Counter
import csv
from itertools import product
import json
from math import isfinite
from pathlib import Path
import re

from survivors import bank


DEFAULT = Path(__file__).resolve().parent / 'results'
HAZARDS = bank.EVENTS
LOCALITIES = ('urban', 'suburban')
LEVELS = (1, 2, 3)
SEEDS = range(100)
BASES = ('options', 'sampled', 'seed23')
BANDS = ('0-20', '20-40', '40-60', '60-80', '80-100')
WET_ZONES = ('flood_seated', 'flood_standing', 'flood_float')
FEATURES = ('visible_pct', 'zone', 'pose', 'floor', 'view', 'access', 'detail')
VEHICLES = ('total', 'damaged', 'crushed', 'overturned', 'crushed_or_overturned',
            'fire_damaged', 'burned_out', 'flood_damaged', 'wet')


def attributes(row):
    """Use integer pixel counts to assign exact endpoints to the lower bin."""
    seen, total = row['visible_samples'], row['silhouette_samples']
    if (total <= 0 or not total <= 20 * seen <= 20 * total
            or row['visible_fraction'] != seen / total):
        raise ValueError(f"Invalid silhouette for candidate {row['candidate']}")
    band = BANDS[(5 * seen - 1) // total]
    floor = 'outside' if not row['floor'] else 'ground_floor' if row['floor'] == 1 else 'upper_floor'
    details = []
    if 10 * seen <= total:
        details.append('at_most_10_pct')
    if seen == total:
        details.append('fully_visible')
    if 5 * seen <= total and row.get('visible_part', '').endswith(('_hand', '_arm')):
        details.append('at_most_20_pct_arm_or_hand')
    return (band, row['zone'], row['pose'], floor, row['visibility'], row['access'], details)


def distribution(features, frequencies):
    result = {k: Counter() for k in FEATURES}
    for idx, n in frequencies.items():
        *values, detail = features[idx]
        for key, label in zip(FEATURES[:-1], values, strict=True):
            result[key][label] += n
        for label in detail:
            result['detail'][label] += n
    return result


def flood_depths(rows):
    """Depth at each verified body or float center, in metres, by posture."""
    depths = {zone: [] for zone in WET_ZONES}
    for row in rows:
        if row['zone'] in depths:
            value = row['water_depth_m']
            if not isfinite(value) or value <= 0:
                raise ValueError('In-water placement requires positive measured depth')
            depths[row['zone']].append(value)
    return {zone: [min(items), max(items)] for zone, items in depths.items() if items}


def inspect(path, hazard, locality, level):
    """Get candidate and draw counts for one scene. Never fill a missing placement."""
    data = json.loads(path.read_text())
    if (data['schema'] != bank.HAZARD_SCHEMA or data['disaster'] != hazard
            or data['locality'] != locality or data['level'] != level
            or data['period'] != 'day' or data['scale'] != 1
            or path.name != Path(data['base']).with_suffix('.bank.json').name):
        raise ValueError(f'Unexpected reference metadata in {path}')
    rows, target = data['rows'], data['target']
    locations = len({r['location'] for r in rows})
    audit = data.get('audit')
    if audit and (locations, len(rows)) != (audit['locations'], audit['variants']):
        raise ValueError(f'Bank size disagrees with audit in {path}')
    features = []
    for i, r in enumerate(rows):
        site = data['sites'][r['site']]
        if (r['candidate'] != i or site['mass'] <= 0 or site['occupants'] <= 0
                or site.get('state') == 'intact'):
            raise ValueError(f'Invalid candidate {i} in {path}')
        features.append(attributes(r))
    examples = []
    # Each gallery image belongs to one level 3 cast. Names without a seed
    # refer to the baked example. An ID can refer to different people across seeds.
    photos = {}
    if level == 3:
        for file in path.parent.glob(f'{locality}_*.jpg'):
            match = re.fullmatch(rf'{locality}_(?:seed([0-9]+)_)?(S[0-9]+)(?:_ev(-?[0-9]+))?', file.stem)
            if match:
                key = int(match[1] or '23'), match[2]
                photos.setdefault(key, []).append((int(match[3] or '0'), file))
    sampled, used, counts = Counter(), set(), []
    for seed in SEEDS:
        draw = bank.draw(data, seed)
        active = {r['location'] for r in draw}
        sites = Counter(r['site'] for r in draw)
        if (len(draw) > target or len(active) != len(draw)
                or any(n > data['sites'][uid]['occupants'] for uid, n in sites.items())
                or not all(r['alive'] and r['injured'] for r in draw)):
            raise ValueError(f'Invalid draw in {path}, seed {seed}')
        counts.append(len(draw))
        used.update(active)
        sampled.update(r['candidate'] for r in draw)
        if seed == 23:
            seed23 = Counter(r['candidate'] for r in draw)
            seed23_sites = len(sites)
        if photos:
            for r in draw:
                for ev, photo in sorted(photos.pop((seed, r['id']), [])):
                    examples.append(dict(seed=seed, uid=r['id'], zone=r['zone'], fraction=r['visible_fraction'],
                                         depth=r.get('water_depth_m'), ev=ev,
                                         jpeg=b64encode(photo.read_bytes()).decode('ascii')))
    if photos:
        raise ValueError(f'Gallery images have no matching survivor in {path}: {list(photos)}')
    if audit and audit['trials'] == len(SEEDS) and (
            min(counts), max(counts), len(used)) != (
            audit['placed_min'], audit['placed_max'], audit['distinct_used']):
        raise ValueError(f'Draw results disagree with audit in {path}')
    return dict(disaster=hazard, locality=locality, level=level, target=target,
                locations=locations, sites=len({r['site'] for r in rows}), depths=flood_depths(rows),
                examples=examples,vehicles=data.get('vehicles'), used_locations=len(used), seed23_sites=seed23_sites, counts=counts,
                options=distribution(features, dict.fromkeys(range(len(rows)), 1)),
                sampled=distribution(features, sampled), seed23=distribution(features, seed23))


def collect(folder, hazards):
    for event, place, level in product(hazards, LOCALITIES, LEVELS):
        name = (f'{place}-{level:02d}-1000x1000-{event}-L{level}'
                '-s23-rolling-t23-inj-day-s23-max0.bank.json')
        path = folder / f'{event}-banks' / name
        if not path.exists():
            raise FileNotFoundError(f'Missing reference bank {path}')
        yield inspect(path, event, place, level)


def summaries(records, hazards):
    """Aggregate raw counts. Each draw uses the same seed across included maps."""
    for scope in product((*hazards, 'all'), (*LOCALITIES, 'all'), (*LEVELS, 'all')):
        key = dict(zip(('disaster', 'locality', 'level'), scope))
        subset = [r for r in records if all(v == 'all' or r[k] == v for k, v in key.items())]
        if not subset:
            continue
        counts = [sum(r['counts'][s] for r in subset) for s in SEEDS]
        stats = {k: sum(r[k] for r in subset)
                 for k in ('target', 'locations', 'sites', 'used_locations', 'seed23_sites')}
        n = stats['target']
        for zone in WET_ZONES:
            limits = [z for r in subset for z in r['depths'].get(zone, [])]
            stats[zone+'_min_m'] = round(min(limits), 4) if limits else None
            stats[zone+'_max_m'] = round(max(limits), 4) if limits else None
            for basis in BASES:
                stats[zone+'_'+basis] = sum(r[basis]['zone'][zone] for r in subset)
        variants = sum(sum(r['options']['visible_pct'].values()) for r in subset)
        stats.update(variants=variants,
                     locations_per_target=round(stats['locations']/n, 4) if n else None,
                     variants_per_location=round(variants/stats['locations'], 4) if stats['locations'] else None,
                     seed23_placed=counts[23], placed_min=min(counts), placed_max=max(counts),
                     complete_seeds=counts.count(n), seeds=len(counts), sampled=sum(counts))
        for key_name in VEHICLES:
            stats['vehicles_'+key_name] = (sum(r['vehicles'][key_name] for r in subset)
                                          if all(key_name in (r['vehicles'] or {}) for r in subset)
                                          else None)
        distributions = []
        for basis in BASES:
            dist = {k: Counter() for k in FEATURES}
            for r in subset:
                for k in FEATURES:
                    dist[k].update(r[basis][k])
            total = sum(dist['visible_pct'].values())
            stats[basis+'_at_most_10_pct_count'] = dist['detail']['at_most_10_pct']
            for feature, frequencies in dist.items():
                if feature == 'visible_pct':
                    labels = BANDS
                elif feature == 'detail':
                    labels = ('at_most_10_pct', 'fully_visible', 'at_most_20_pct_arm_or_hand')
                else:
                    labels = sorted(frequencies)
                for label in labels:
                    count = frequencies[label]
                    distributions.append(dict(key, basis=basis, metric=feature, category=label,
                                              count=count, total=total,
                                              share_pct=round(100*count/total, 6) if total else None))
        yield dict(key, scenes=len(subset), **stats), distributions


def export(records, hazards, folder):
    folder.mkdir(parents=True, exist_ok=True)
    totals, distributions = zip(*summaries(records, hazards))
    for name, rows in (('hazard_placements', totals),
                       ('hazard_visibility', [row for group in distributions for row in group])):
        path = folder / f'{name}.csv'
        with path.open('w', encoding='utf-8', newline='') as out:
            writer = csv.DictWriter(out, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        print(path)
    path = folder / 'hazard_visibility.html'
    data = json.dumps(records, separators=(',', ':')).replace('<', r'\u003c')
    path.write_text(HTML.replace('/*DATA*/', data), encoding='utf-8')
    print(path)
    for s in totals:
        if s['locality'] != 'all' and s['level'] != 'all' and s['disaster'] != 'all':
            print('{disaster} {locality} L{level}   {locations:,} locations   {variants:,} options   '
                  'seed 23 placed {seed23_placed}/{target}   range {placed_min}–{placed_max}'.format(**s))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--disaster', choices=HAZARDS, nargs='+', default=HAZARDS)
    parser.add_argument('--results', type=Path, default=DEFAULT, help='Root containing the benchmark bank directories')
    parser.add_argument('--out', type=Path, help='Report directory, defaults to the results root')
    args = parser.parse_args()
    hazards = tuple(dict.fromkeys(args.disaster))
    records = list(collect(args.results, hazards))
    export(records, hazards, args.out or args.results)


HTML = """<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Survivor placements · DisasterWorld</title>
<style>
*{box-sizing:border-box}
:root{--ink:#132e38;--muted:#46616a;--line:#c4d4d2;--green:#006b5e;--ochre:#a64d10;--bg:#f7f9f6}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1120px;margin:auto;padding:24px clamp(14px,3vw,40px) 34px}
header{border-top:4px solid var(--ink);padding-top:16px}
small{font-size:11px;font-weight:750;color:var(--green);letter-spacing:1.6px;text-transform:uppercase}
h1,h2,h3,p{margin:0}
h1{font-size:clamp(26px,4vw,36px);letter-spacing:-1px;line-height:1.18;margin:6px 0}
h2{font-size:20px;letter-spacing:-.4px;margin-bottom:9px}
p{color:var(--muted);margin-bottom:5px}
nav{display:flex;align-items:flex-end;gap:14px;flex-wrap:wrap;margin:19px 0 16px}
#hazards{display:flex;gap:3px;flex-wrap:wrap;margin-right:auto}
button,select{font:inherit;font-size:14px;font-weight:600;background:#fff;color:inherit;height:38px;
 border-radius:5px;border:1px solid #adbfbc;padding:0 12px;cursor:pointer}
button[aria-pressed=true]{background:var(--ink);color:#fff;border-color:var(--ink)}
select{display:block;margin-top:4px}
label{font-size:12px;font-weight:600;color:var(--muted)}
#summary{display:grid;grid-template-columns:repeat(4,1fr);padding:14px 0;border-block:1px solid var(--line);gap:14px;font-size:13px;color:var(--muted)}
strong{display:block;font-size:clamp(20px,3vw,27px);letter-spacing:-.5px;line-height:1.23;font-weight:650;color:var(--ink);margin-bottom:2px}
article{margin-top:25px}
.panels{display:grid;grid-template-columns:1fr 1fr;gap:4%}
table{border-collapse:collapse;width:100%;text-align:right;white-space:nowrap}
th,td{font-size:14px;padding:6px}
th{font-weight:650}
th:first-child,td:first-child{text-align:left;padding-left:0}
th:last-child,td:last-child{padding-right:0}
tbody tr{border-top:1px solid #dce5e2}
thead th{font-size:12px;color:var(--muted)}
.green{color:var(--green)}
.ochre{color:var(--ochre)}
.hue:before{display:inline-block;content:"";width:.7em;height:.7em;background:currentColor;margin-right:5px}
.tracks{width:100%;padding-inline:4%}
.track{background:#e3ebe9;height:7px;margin:3px 0}
.track i{display:block;background:currentColor;height:100%}
.detail{font-size:13px;margin-top:9px}
#edges{border-block:1px solid var(--line);margin-top:14px}
#edges span{color:var(--muted);font-size:12px}
@media(max-width:530px),(min-width:861px) and (max-width:1060px){#edges span{display:block}}
.scroller{overflow-x:auto}
#counts tbody tr:nth-child(odd){background:#eaf0ef}
#counts td:last-child{padding-right:6px}
#counts td:first-child{padding-left:6px}
#counts .short{font-weight:700;color:#a63013}
footer{font-size:13px;border-top:1px solid var(--line);margin-top:22px;padding-top:14px}
a{color:var(--green);font-weight:600;text-underline-offset:2px}
@media(max-width:860px){.panels{grid-template-columns:1fr;gap:0}#summary{grid-template-columns:1fr 1fr}nav{gap:9px}#hazards{width:100%}}
@media(max-width:460px){button,select{font-size:12px;padding-inline:7px}th,td{font-size:12px;padding:4px 3px}.tracks{padding-inline:5px}#summary{font-size:12px;gap:8px}#hazards{gap:2px}}
@media print{body{background:#fff}article{break-inside:avoid}nav{margin-block:6px}.panels{display:block}main{padding:0}button[aria-pressed=false]{display:none}}
#gallery{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,235px),1fr));gap:16px}
figure{margin:0}figure img{display:block;width:100%;aspect-ratio:1;object-fit:cover;border-radius:8px}
figcaption{display:grid;gap:3px;margin-top:8px;color:var(--muted);font-size:13px}
figcaption b{color:var(--ink);font-size:15px}
</style>
<main>
<header>
<small>DisasterWorld &nbsp; / &nbsp; Search benchmark</small>
<h1>Survivor placement and visibility</h1>
<p id="coverage"></p>
</header>
<noscript>Enable JavaScript to change the selection or use the CSV files below.</noscript>
<nav aria-label="Scene selection">
<div id="hazards" role="group" aria-label="Disaster"></div>
<label>Setting<select id="locality"><option value="all">Urban and suburban</option><option value="urban">Urban</option><option value="suburban">Suburban</option></select></label>
<label>Damage<select id="level"><option value="all">All levels</option><option value="1">Level 1</option><option value="2">Level 2</option><option value="3">Level 3</option></select></label>
<label>Compare with<select id="basis"><option value="sampled">Seeds 0–99</option><option value="seed23">Seed 23</option></select></label>
</nav>
<section id="summary" aria-label="Selected totals" aria-live="polite"></section>
<div class="panels">
<article>
<h2>How much of the body is visible?</h2>
<div id="visibility"></div>
<p class="detail">Each range includes its upper end. The counts below are a subset of the first row.</p>
<div id="edges" class="detail"></div>
<p id="fully" class="detail"></p>
</article>
<article>
<h2>Where are people placed?</h2>
<div id="zones"></div>
<p id="locations" class="detail"></p>
</article>
</div>
<article>
<h2>Bank size and survivors per scene</h2>
<div id="counts" class="scroller"></div>
<p id="completion" class="detail"></p>
<p id="vehicles" class="detail"></p>
</article>
<article id="flood" hidden>
<h2>Survivors in hurricane floodwater</h2>
<div id="water" class="scroller"></div>
<p class="detail">The depth range covers verified bank options at the center of the body or mattress. Water hides submerged body parts. Every head and chest stays above the local water surface. Each float is a static mesh.</p>
</article>
<div class="panels">
<article><h2>Body position</h2><div id="poses"></div></article>
<article><h2>How can they be seen?</h2><div id="views"></div>
<p class="detail">A partial view shows a connected body patch when the upper body is obstructed. A clear pane permits observation without implying that a person can enter through it.</p></article>
</div>
<article id="examples" hidden>
<h2>Recorded views</h2>
<p class="detail">Blender renders use the recorded observation point. Framing varies. EV marks brighter or darker review exposures, with the scene lighting unchanged. Visibility measures geometry, so even a large visible area can be hard to see in shadow. Water depth is measured at the survivor’s position.</p>
<div id="gallery"></div>
</article>
<footer>
<p id="placement"></p>
<p>A location is one physical position within a scene. The bank counts each verified pose at that position separately. A draw selects at most one, subject to occupancy, conflicts and sightlines. Reuse across seeds is allowed.</p>
<p>Percentages pool individual bank options or selected survivors across the chosen scenes. Visibility measures a clothed silhouette at one recorded viewpoint. Cases below 5% are excluded. Lighting and the observer’s position may change detectability.</p>
<p>These benchmark targets do not predict injury counts or rescue needs in a real disaster.</p>
<p><a href="hazard_placements.csv">hazard_placements.csv</a> &nbsp; · &nbsp; <a href="hazard_visibility.csv">hazard_visibility.csv</a></p>
</footer>
</main>
<script>
const scenes=/*DATA*/;
const get=id=>document.getElementById(id);
const fmt=n=>n.toLocaleString('en-US');
const sum=(items,f)=>items.reduce((s,r)=>s+f(r),0);
const pct=(n,d)=>d?(100*n/d).toFixed(2)+'%':'—';
const title=s=>s[0].toUpperCase()+s.slice(1).replaceAll('_',' ');
const safe=s=>String(s).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;');
const hazards=[...new Set(scenes.map(r=>r.disaster))];
const label={room:'In a room',door:'Near an entrance',window:'Near a window',exit_apron:'Outside an exit',
  flood_seated:'Seated in shallow floodwater',flood_standing:'Standing injured in water',flood_float:'On a floating air mattress',
  vehicle_exit:'Beside a damaged vehicle',dry_exit:'Dry exterior',upper_refuge:'Dry upper floor',debris_edge:'Edge of fallen debris',
  direct:'Clear upper body',partial:'Partial view',through_glass:'Through clear glass',
  prone:'Face down',supine:'Face up',prone_reach:'Face down, reaching',supine_reach:'Face up, reaching',
  guarded:'Guarded',seated:'Seated',curled:'Curled up'};
const steps={
 hurricane:'Hurricane survivors can be seated or standing in floodwater, face up on improvised floats, on dry upper floors or near affected buildings. Faces must remain above water.',
 tornado:'Tornado placements use surviving rooms and entrances. Outdoor debris placements require a source at the damaged property.',
 fire:'Fire placements use affected rooms, window areas and exits. The search excludes burned-out interiors and the immediate vicinity of active vents.'};
let active=hazards.length>1?'all':hazards[0];
function lowVisibility(rows,basis){
 const events=[...new Set(rows.map(r=>r.disaster))];
 if(events.length>1)events.push('all');
 const lines=events.map(event=>{
   const selected=rows.filter(r=>event==='all'||r.disaster===event);
   const cell=key=>{
     const count=sum(selected,r=>r[key].detail.at_most_10_pct||0);
     const total=sum(selected,r=>sum(Object.values(r[key].visible_pct),v=>v));
     return `<td>${fmt(count)} of ${fmt(total)} <span>(${pct(count,total)})</span></td>`;
   };
   return `<tr><th scope="row">${title(event)}</th>${cell('options')}${cell(basis)}</tr>`;
 }).join('');
 return `<table><thead><tr><th scope="col">At most 10% visible</th><th scope="col" class="green">Bank options</th>
  <th scope="col" class="ochre">${basis==='sampled'?'Seeds 0–99':'Seed 23'}</th></tr></thead><tbody>${lines}</tbody></table>`;
}
function compare(rows,basis,metric,fixed){
 const distribution=which=>{
   const counts=Object.create(null);
   for(const r of rows)for(const [k,n] of Object.entries(r[which][metric]))counts[k]=(counts[k]||0)+n;
   return counts;
 };
 const a=distribution('options'), b=distribution(basis);
 const totalA=sum(Object.values(a),n=>n), totalB=sum(Object.values(b),n=>n);
 const track=(n,t,color)=>`<div class="track ${color}"><i style="width:${t?100*n/t:0}%"></i></div>`;
 const keys=fixed||[...new Set([...Object.keys(a),...Object.keys(b)])].sort((u,v)=>(b[v]||0)-(b[u]||0)||(a[v]||0)-(a[u]||0));
 const lines=keys.map(k=>{
   const x=a[k]||0,y=b[k]||0, name=safe(label[k]||title(k).replace('-','–')+(fixed?'%':''));
   return `<tr><th scope="row">${name}</th><td class="tracks" aria-hidden="true">${track(x,totalA,'green')}${track(y,totalB,'ochre')}</td>
    <td title="${fmt(x)} of ${fmt(totalA)}">${pct(x,totalA)}</td><td title="${fmt(y)} of ${fmt(totalB)}">${pct(y,totalB)}</td></tr>`;
 }).join('');
 const group={visible_pct:'Visible',zone:'Location',pose:'Pose',view:'View'}[metric];
 return `<table><thead><tr><th scope="col">${group}</th><th></th><th scope="col" class="green hue">Bank</th>
  <th scope="col" class="ochre hue">${basis==='sampled'?'Sampled':'Seed 23'}</th></tr></thead>
  <tbody>${lines||'<tr><td colspan="4">No eligible candidates</td></tr>'}</tbody></table>`;
}
function draw(){
 const locality=get('locality').value,level=get('level').value,basis=get('basis').value;
 const rows=scenes.filter(r=>(active==='all'||r.disaster===active)&&(locality==='all'||r.locality===locality)
   &&(level==='all'||String(r.level)===level));
 for(const btn of get('hazards').children)btn.setAttribute('aria-pressed',String(btn.value===active));
 const total=k=>sum(rows,r=>r[k]);
 const number=(k,m,v)=>sum(rows,r=>r[k][m][v]||0);
 const size=k=>sum(rows,r=>sum(Object.values(r[k].visible_pct),v=>v));
 const n=size(basis);
 get('summary').innerHTML=[[total('locations'),'Distinct locations'],[size('options'),'Pose and location options'],
   [size('seed23'),'Placed at seed 23'],[basis==='sampled'?n:total('seed23_sites'),basis==='sampled'?'Placements over 100 seeds':'Sites occupied at seed 23']]
   .map(([k,label])=>`<div><strong>${fmt(k)}</strong>${label}</div>`).join('');
 get('visibility').innerHTML=compare(rows,basis,'visible_pct',['0-20','20-40','40-60','60-80','80-100']);
 get('zones').innerHTML=compare(rows,basis,'zone');
 const storm=rows.filter(r=>r.disaster==='hurricane');
 get('flood').hidden=!storm.length;
 const depthRows=['flood_seated','flood_standing','flood_float'].map(zone=>{
   const limits=storm.flatMap(r=>r.depths[zone]||[]);
   const extent=limits.length?Math.min(...limits).toFixed(2)+'–'+Math.max(...limits).toFixed(2)+' m':'—';
   const values=['options','seed23','sampled'].map(k=>'<td>'+fmt(sum(storm,r=>r[k].zone[zone]||0))+'</td>').join('');
   return '<tr><th scope="row">'+label[zone]+'</th><td>'+extent+'</td>'+values+'</tr>';
 }).join('');
 get('water').innerHTML='<table><thead><tr><th>Position</th><th>Water depth</th><th>Bank options</th><th>Seed 23</th><th>Total in seeds 0–99</th></tr></thead><tbody>'+depthRows+'</tbody></table>';
 get('poses').innerHTML=compare(rows,basis,'pose');
 get('views').innerHTML=compare(rows,basis,'view');
 get('edges').innerHTML=lowVisibility(rows,basis);
 const full=k=>pct(number(k,'detail','fully_visible'),size(k));
 get('fully').textContent=n?`The entire silhouette is visible in ${full('options')} of bank options and ${full(basis)} of selected placements.`:'No survivors placed for this selection.';
 get('locations').textContent=n?`Among placements, ${pct(number(basis,'floor','outside'),n)} are outside, ${pct(number(basis,'floor','ground_floor'),n)} are on the ground floor and ${pct(number(basis,'floor','upper_floor'),n)} are on higher floors.`:'';
 const lines=rows.map(r=>{
   const min=Math.min(...r.counts),max=Math.max(...r.counts),sites=r.seed23_sites,placed=r.counts[23];
   return `<tr><td>${title(r.disaster)}</td><td>${title(r.locality)}</td><td>${r.level}</td><td>${fmt(r.locations)}</td>
    <td>${fmt(sum(Object.values(r.options.visible_pct),v=>v))}</td><td>${fmt(r.target)}</td>
    <td class="${placed<r.target?'short':''}">${fmt(placed)}</td><td>${fmt(sites)}</td>
    <td class="${min<r.target?'short':''}">${min===max?fmt(min):fmt(min)+'–'+fmt(max)}</td></tr>`;
 }).join('');
 get('counts').innerHTML='<table><thead><tr><th>Disaster</th><th>Setting</th><th>Level</th><th>Locations</th><th>Options</th><th>Target</th><th>Placed · seed 23</th><th>Sites · seed 23</th><th>Range · seeds 0–99</th></tr></thead><tbody>'+lines+'</tbody></table>';
 const trials=rows.length*100;
 const complete=sum(rows,r=>r.counts.filter(k=>k===r.target).length);
 get('completion').textContent=`${fmt(complete)} of ${fmt(trials)} draws reached the target. Seeds 0–99 used ${fmt(total('used_locations'))} distinct locations. Targets set the benchmark search workload based on occupied, damaged properties and damage severity. Sites include properties with at least one selected survivor. The last column shows the range of survivors per draw.`;
 const vehicles=key=>fmt(sum(rows,r=>r.vehicles[key]));
 get('vehicles').textContent=rows.every(r=>r.vehicles)?`Vehicle geometry · ${vehicles('total')} vehicles, ${vehicles('crushed')} crushed, ${vehicles('overturned')} overturned. A placement beside a vehicle requires an actual crushed or overturned car. The survivors remain outside the cabin.`:'';
 const photos=rows.flatMap(r=>(r.examples||[]).filter(p=>basis==='sampled'||p.seed===23).map(p=>({p,r})));
 get('examples').hidden=photos.length===0;
 get('gallery').innerHTML=photos.map(({p,r})=>{
   const name=safe(label[p.zone]||title(p.zone));
   const detail=(p.depth==null?'':(' · '+p.depth.toFixed(2)+' m of water'))+(p.ev?' · '+(p.ev>0?'+':'')+p.ev+' EV':'');
   return `<figure><img alt="${name}" loading="lazy" src="data:image/jpeg;base64,${p.jpeg}"><figcaption><b>${name}</b><span>${title(r.disaster)} · ${title(r.locality)} L${r.level} · Seed ${p.seed} · ${safe(p.uid)}</span><span>${(100*p.fraction).toFixed(1)}% visible${detail}</span></figcaption></figure>`;
 }).join('');
 get('placement').textContent=(active==='all'?hazards:[active]).map(k=>steps[k]).join(' ');
}
get('coverage').textContent=`${scenes.length} fixed 1 km² scenes · 100 survivor seeds per scene · injured survivors only`;
for(const value of (hazards.length>1?['all',...hazards]:hazards)){
 const btn=document.createElement('button');btn.value=value;btn.textContent=value==='all'?'All':title(value);
 btn.addEventListener('click',()=>{active=btn.value;draw()});get('hazards').append(btn);
}
for(const id of ['locality','level','basis'])get(id).addEventListener('change',draw);
draw();
</script>
</html>
"""


if __name__ == '__main__':
    main()

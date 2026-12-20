"""Visibility histograms for the six 1 km² reference earthquake banks.

Each fraction is measured at the candidate's recorded viewpoint. A location
with k certified poses contributes 1/k per pose to the equal-location series.
The seed series counts actual assignments, including reuse between draws.
"""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
from fractions import Fraction
import json
from pathlib import Path

from survivors import bank


DEFAULT = Path(__file__).resolve().parent / 'results' / 'quake-banks'
CUTS = (.10, .20, .40, .60, .80, 1.0)
BINS = ('<10', '10–<20', '20–<40', '40–<60', '60–<80', '80–<100', '100')


# Figure 7, https://arxiv.org/pdf/2309.09518#page=7
NOMAD = [1.01, 1.47, 1.93, 2.30, 3.68, 4.12, 4.89, 6.01, 8.70, 65.89]


def histogram(path, rubble=None):
    data = json.loads(path.read_text())
    if (data['schema'] != bank.SCHEMA or data['seed'] != 17
            or data['period'] != 'day' or data['scale'] != 1
            or path.name != Path(data['base']).with_suffix('.bank.json').name):
        raise ValueError(f'Unexpected reference bank metadata in {path}')
    rows = data['rows']
    sizes = Counter(r['location'] for r in rows)
    if (len(sizes), len(rows)) != (data['audit']['locations'], data['audit']['variants']):
        raise ValueError(f'Bank size disagrees with its audit in {path}')
    variants, locations, draws = Counter(), Counter(), Counter()
    indices = []
    for i, row in enumerate(rows):
        f = row['visible_fraction']
        total = row['silhouette_samples']
        if (row['candidate'] != i or total <= 0 or not .05 <= f <= 1
                or f != row['visible_samples'] / total):
            raise ValueError(f'Invalid measured visibility in {path}, candidate {i}')
        # Keep the original CSV bins and NOMAD's upper-inclusive bins distinct.
        # Integer arithmetic puts an exact 10% in the first NOMAD bin.
        key = bisect_right(CUTS, f), (10 * row['visible_samples'] - 1) // total
        indices.append(key)
        variants[key] += 1
        locations[key] += Fraction(1, sizes[row['location']])
    for seed in range(100):
        draw = bank.draw(data, seed)
        if (len(draw) != data['target'] or len({r['location'] for r in draw}) != len(draw)):
            raise ValueError(f'Incomplete or duplicated reference draw in {path}, seed {seed}')
        draws.update(indices[r['candidate']] for r in draw)
        if rubble is not None:
            rubble['total'] += len(draw)
            for r in draw:
                if r['zone'] in ('collapse_void', 'rubble_embedded', 'rubble_void'):
                    rubble['in_rubble'] += 1
                    rubble['curled'] += int(r['pose'] == 'curled')
    return {'pose_locations': variants, 'equal_locations': locations, 'seeds_0_99': draws}


def aggregate(folder, rubble=None):
    counts = defaultdict(Counter)
    for place in ('urban', 'suburban'):
        for level in (1, 2, 3):
            # Never mix custom scenes or alternate bank versions into the reference set.
            name = (f'{place}-{level:02d}-1000x1000-earthquake-L{level}'
                    '-s23-rolling-t23-inj-day-s23-max0.bank.json')
            for basis, hist in histogram(folder / name, rubble if level == 3 else None).items():
                for scope in ((place, level), (place, 'all'), ('all', 'all')):
                    counts[(*scope, basis)].update(hist)
    return counts


def report(counts):
    # Keep all six banks together, followed by locality and overall totals.
    def order(key):
        place, level, _ = key
        return (place == 'all', level == 'all', place, level)

    for place, level, basis in sorted(counts, key=order):
        hist = Counter()
        for (key, _), value in counts[place, level, basis].items():
            hist[key] += value
        total = sum(hist.values())
        for key, label in enumerate(BINS):
            value = hist[key]
            count = int(value) if value == int(value) else round(float(value), 8)
            yield place, level, basis, label, count, int(total), round(float(value * 100 / total), 6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?', default=DEFAULT)
    args = parser.parse_args()
    rubble = Counter()
    counts = aggregate(args.folder, rubble)
    rows = list(report(counts))
    path = args.folder / 'earthquake_visibility.csv'
    with path.open('w', newline='', encoding='utf-8') as out:
        writer = csv.writer(out)
        writer.writerow(('locality', 'level', 'basis', 'visible_pct', 'count', 'total', 'share_pct'))
        writer.writerows(rows)
    print(path)
    out = args.folder / 'earthquake_visibility.html'
    out.write_text(page(counts, rubble), encoding='utf-8')
    print(out)


def page(counts, rubble):
    """Embed all six histograms to allow any combination of level and locality."""
    scenes = []
    for (place, level, basis), hist in counts.items():
        if level == 'all':
            continue
        bins = [0] * 10
        for (_, key), value in hist.items():
            bins[key] += value
        scenes.append([place, level, basis, list(map(float, bins))])
    def share(n, total):
        return f'{n:,} of {total:,} ({n/total:.1%})' if total else 'No cases'
    return (HTML.replace('/*DATA*/', json.dumps([scenes, NOMAD], separators=(',', ':')))
            .replace('RUBBLE_SHARE', share(rubble['in_rubble'],rubble['total']))
            .replace('CURLED_SHARE', share(rubble['curled'],rubble['in_rubble'])))


HTML = """<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Survivor visibility · DisasterWorld</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f4f6f3;color:#172e35;font:15px/1.45 system-ui,sans-serif}
main{max-width:1070px;margin:auto;padding:clamp(12px,3vw,36px)}
header{border-top:4px solid #184d4d;padding-top:13px}
small{font-size:11px;letter-spacing:1.8px;color:#20625e;font-weight:750}
h1{font-size:clamp(27px,4vw,34px);line-height:1.16;letter-spacing:-1px;margin:6px 0}
p{margin:6px 0;color:#3a555a}
nav,.summary{display:grid;grid-template-columns:1fr 1fr 1.45fr;gap:16px}
nav{margin:17px 0}
label,th{font-size:13px;font-weight:650}
select{display:block;width:100%;margin-top:4px;padding:8px 6px;color:inherit;font:inherit;background:#fff;
border:1px solid #9db6af;border-radius:4px}
.summary{border-block:1px solid #bdceca;padding:13px 0;margin-bottom:8px;color:#365559;font-size:13px}
strong{display:block;line-height:1.24;font-size:24px;color:#143c42;font-weight:650;letter-spacing:-.5px}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums;text-align:right}
th,td{padding:5px 7px;white-space:nowrap}
th:first-child{padding-left:0;text-align:left}
td:last-child,th:last-child{padding-right:0}
tbody tr:nth-child(odd){background:#e9efec}
.bars{width:100%;padding-inline:2%}
.track{height:8px;background:#d5e1dc;margin:2px 0}
.bar{height:100%;background:#13655d}
.ref .bar{background:#aa5117}
.dw{color:#0a584f}
.nomad{color:#90400d}
.dw::before,.nomad::before{content:"";display:inline-block;width:10px;height:10px;background:currentColor;margin-right:5px}
#method,footer{font-size:13px}
footer{margin-top:12px;border-top:1px solid #bdceca;padding-top:6px}
a{color:#115e54;text-underline-offset:2px;font-weight:650}
@media(max-width:670px){
nav{grid-template-columns:1fr 1fr;gap:7px}
nav label:last-child{grid-column:1/-1}
body{font-size:13px}
th,td{font-size:12px;padding:5px 3px}
.bars{display:none}
.summary{grid-template-columns:repeat(3,1fr);gap:8px;font-size:11px}
strong{font-size:18px}
.dw::before,.nomad::before{display:none}
}
</style>
<main>
<header><small>DISASTERWORLD &nbsp; / &nbsp; EARTHQUAKE</small>
<h1>How much of each survivor is visible?</h1>
<p>Six simulated earthquake scenes compared with NOMAD drone footage of staged rescue scenarios.</p>
</header>
<nav aria-label="Distribution controls">
<label>Setting<select id="setting"><option value="all">Urban and suburban</option>
<option value="urban">Urban</option><option value="suburban">Suburban</option></select></label>
<label>Damage level<select id="level"><option value="all">All levels</option>
<option value="1">Level 1</option><option value="2">Level 2</option><option value="3">Level 3</option></select></label>
<label>What to count<select id="basis">
<option value="pose_locations">All poses at all locations</option>
<option value="equal_locations">Each location equally</option>
<option value="seeds_0_99">Sampled survivors · seeds 0–99</option></select></label>
</nav>
<section class="summary" aria-label="Selection summary" aria-live="polite">
<div><strong id="total"></strong><span id="unit"></span></div>
<div><strong id="low"></strong>Up to 20% visible</div>
<div><strong id="high"></strong>Over 90% visible</div></section>
<table aria-label="Visibility distribution by share of visible body" aria-describedby="method">
<thead><tr><th scope="col">Visible</th><th scope="col" class="bars">Share of observations · 0–100%</th>
<th scope="col" id="count">Count</th><th class="dw" scope="col">DisasterWorld</th><th class="nomad" scope="col">NOMAD</th></tr></thead>
<tbody id="rows"></tbody></table>
<div id="method"><p>Each range excludes its lower endpoint and includes its upper endpoint. Exactly 20% belongs in 10–20%.</p>
<p id="basisNote"></p></div>
<footer><p><b>DisasterWorld</b> measures the visible share of the projected silhouette at one verified viewpoint per pose.
Candidates below 5% visibility are excluded. A different observer may see more or less.</p>
<p><b>NOMAD</b> scores visible body parts in 42,825 real drone frames of 100 actors. Its published shares stay fixed across selections.
The methods differ, and neither dataset estimates visibility in actual earthquakes.
<a href="https://arxiv.org/pdf/2309.09518#page=7">NOMAD, Figure 7 and §4.4.1</a></p>
<h2>What earthquake teams recorded</h2>
<p>These studies describe where people were found and how they were positioned. Neither reports a percentage of the body visible to a camera.
The comparisons below always use both level 3 scenes and 100 seeds per scene, regardless of the filters above.</p>
<p><b>In or under rubble.</b> RUBBLE_SHARE simulated assignments were in a void, beneath a panel or partly embedded in debris.
In <a href="https://doi.org/10.1017/S1049023X23000493">Sarı et al., Table 1</a>, 182 of 414 adults aged 18 or older who arrived alive with traumatic injuries at two hospitals after the 2023 Türkiye earthquakes (44.0%) had been under rubble.
The sample excludes people who never came to those hospitals. The benchmark excludes fully hidden people.</p>
<p><b>Posture under rubble.</b> CURLED_SHARE of the simulated rubble cases used a curled pose.
A <a href="https://doi.org/10.1186/s12873-025-01174-3">study of earthquake rescues in Türkiye</a> reported 56 of 160 people (35.0%) in a fetal position.
The simulated pose is an approximate comparison.</p>
<p><a href="earthquake_visibility.csv">earthquake_visibility.csv</a> uses the original audit ranges, with a separate 100% bin.</p></footer>
</main>
<script>
const [scenes,nomad]=/*DATA*/;
const get=id=>document.getElementById(id);
const fmt=n=>n.toLocaleString('en-US',{maximumFractionDigits:3});
const pct=n=>n.toFixed(2)+'%';
const notes={
 pose_locations:['Pose and location pairs','Each verified combination contributes once. Multiple poses at the same location can have different visibility.'],
 equal_locations:['Distinct locations','Each location contributes one unit split equally across its poses. Fractional counts reflect this weighting.'],
 seeds_0_99:['Sampled assignments','Each selection contributes once per seed. A location can appear in multiple draws. The sampler weights damage and occupancy.']
};
function draw(){
 const place=get('setting').value,level=get('level').value,basis=get('basis').value;
 const numbers=Array(10).fill(0);
 for(const [s,l,b,bins] of scenes){
   if(b!==basis||(place!=='all'&&s!==place)||(level!=='all'&&String(l)!==level))continue;
   bins.forEach((v,i)=>numbers[i]+=v);
 }
 const total=numbers.reduce((a,b)=>a+b,0);
 get('total').textContent=fmt(total);
 get('unit').textContent=notes[basis][0];
 get('basisNote').textContent=notes[basis][1];
 get('count').textContent=basis==='equal_locations'?'Weight':'Count';
 get('low').textContent=pct(100*(numbers[0]+numbers[1])/total);
 get('high').textContent=pct(100*numbers[9]/total);
 get('rows').innerHTML=numbers.map((n,i)=>{
   const v=100*n/total;
   return `<tr><th scope="row">${10*i}–${10*i+10}%</th><td class="bars" aria-hidden="true">
      <div class="track"><div class="bar" style="width:${v}%"></div></div>
      <div class="track ref"><div class="bar" style="width:${nomad[i]}%"></div></div></td>
      <td>${fmt(n)}</td><td class="dw">${pct(v)}</td><td class="nomad">${pct(nomad[i])}</td></tr>`;
 }).join('');
}
for(const id of ['setting','level','basis'])get(id).addEventListener('change',draw);
draw();
</script>
</html>
"""


if __name__ == '__main__':
    main()

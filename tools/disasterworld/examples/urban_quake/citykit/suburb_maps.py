"""Draw the distributed 1 km suburban parcel and earthquake maps.

Usage: python suburb_maps.py DIRECTORY
Reads p0.json, p1.json and p2.json. Only ReportLab is required.
"""
import argparse
from collections import Counter
import json
from math import degrees
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.pdfgen.canvas import Canvas

WIDTH, HEIGHT = 1160, 856
INK, MUTED, RULE = '#193638', '#51696A', '#B8C8C2'
PAPER, MEADOW, PARK = '#FAFAF6', '#EAEDE5', '#8DC47C'
TREES = ('#8EAF90', '#659077', '#729877', '#47775F')
ROAD = {'collector': '#465258', 'local': '#8D9897', 'cul_de_sac': '#8D9897'}
LINE, COLLECTOR = '#E9B952', '#465258'
GRADES = (('Intact', '#6F9895'), ('Local', '#DCA547'), ('Major', '#AC4239'))
SCENARIOS = ('Intact baseline', 'Light earthquake', 'Moderate earthquake', 'Major earthquake')
# Each group uses related hues, with homes graded from light to dark.
USES = {
    'cottage': ('Cottage', '#D9BA86'),
    'ranch': ('Ranch house', '#C7985B'),
    'colonial': ('Colonial house', '#B07650'),
    'estate': ('Estate', '#825340'),
    'duplex': ('Duplex', '#79B3C4'),
    'terrace': ('Townhouse row', '#387E97'),
    'apartments': ('Apartments', '#254564'),
    'market': ('Market', '#C74B3D'),
    'diner': ('Diner', '#EB812D'),
    'workshop': ('Workshop', '#973459'),
    'clinic': ('Clinic', '#A679B3'),
    'school': ('School', '#614886'),
}


def paint(canvas, color):
    canvas.setFillColor(HexColor(color))


def box(canvas, x, y, w, h, color):
    paint(canvas, color)
    canvas.rect(x, y, w, h, fill=1, stroke=0)


def label(canvas, x, y, text, size=12, color=INK, bold=False, align='left'):
    paint(canvas, color)
    canvas.setFont('Helvetica-Bold' if bold else 'Helvetica', size)
    fn = {'left': canvas.drawString, 'right': canvas.drawRightString,
          'center': canvas.drawCentredString}[align]
    fn(x, y, str(text))


def line(canvas, x, y, u, v, color=RULE, width=.7):
    canvas.setStrokeColor(HexColor(color))
    canvas.setLineWidth(width)
    canvas.line(x, y, u, v)


def road_line(c, road, width, color, bulbs=False):
    pts = road['pts']
    path = c.beginPath()
    path.moveTo(*pts[0])
    for point in pts[1:]:
        path.lineTo(*point)
    c.setStrokeColor(HexColor(color))
    c.setLineWidth(width)
    c.drawPath(path)
    if bulbs:
        paint(c, color)
        for end, point in zip(road['ends'], (pts[0], pts[-1])):
            if end:
                c.circle(*point, 14.64, fill=1, stroke=0)


def draw_map(c, plan, left, bottom, side, damage=False):
    """Draw from front-centre anchors in the same frame as the lot meshes."""
    c.saveState()
    c.translate(left+side/2, bottom+side/2)
    c.scale(side/1000, side/1000)
    clip = c.beginPath()
    clip.rect(-500, -500, 1000, 1000)
    c.clipPath(clip, fill=0, stroke=0)
    box(c, -500, -500, 1000, 1000, MEADOW)
    if not damage:
        for x, y, scale, seed in plan['grove']:
            paint(c, TREES[seed % len(TREES)])
            c.circle(x, y, 3.7*scale, fill=1, stroke=0)
    for lot in plan['lots']:
        color = GRADES[lot['grade']][1] if damage else USES[lot['kind']][1]
        c.saveState()
        c.translate(lot['x'], lot['y'])
        c.rotate(degrees(lot['angle']))
        c.setStrokeColor(HexColor(PAPER))
        c.setLineWidth(.8)
        paint(c, color)
        c.rect(-lot['w']/2, 0, lot['w'], lot['d'], fill=1, stroke=1)
        c.restoreState()
    if plan['park']:
        x, y, w, d, kind = plan['park']
        box(c, x-w/2, y-d/2, w, d, '#C6D1C3' if damage else PARK)
        if not damage:
            title = {'metropolitan': 'District park', 'sports': 'Sports park'}[kind]
            label(c, x, y-5, title, 16, '#1A4C36', True, 'center')
    c.setLineJoin(1)
    c.setLineCap(1)
    roads = sorted(plan['roads'], key=lambda r: r['kind']=='collector')
    if not damage:
        for r in roads:
            road_line(c, r, r['width']+4, '#FFFFFF')
    for r in roads:
        road_line(c, r, r['width'], '#BBC6C0' if damage else ROAD[r['kind']], True)
    if not damage:
        for r in roads:
            if r['kind']=='collector':
                road_line(c, r, 2.2, LINE)
    c.restoreState()
    c.setStrokeColor(HexColor(RULE))
    c.setLineWidth(.8)
    c.rect(left, bottom, side, side)


def table(c, plan, counts):
    x = 776
    cols = (951, 1010, 1063, 1120)
    label(c, x, 759, 'Parcel use', 17, bold=True)
    label(c, cols[-1], 760, 'SELECTED SCENE', 10, MUTED, True, 'right')
    line(c, x, 748, cols[-1], 748, INK, 1.2)
    label(c, x, 728, 'Land use', 11, MUTED, True)
    for col, text in zip(cols, ['Total']+[g[0] for g in GRADES]):
        label(c, col, 728, text, 11, MUTED, True, 'right')
    y = 702
    for kind, (name, color) in USES.items():
        if kind in ('duplex', 'market', 'clinic'):
            line(c, x, y+14, cols[-1], y+14)
            y -= 6
        box(c, x, y-1, 12, 12, color)
        label(c, x+20, y, name, 12.5)
        row = [counts[kind, g] for g in range(3)]
        for j, (col, value) in enumerate(zip(cols, [sum(row)]+row)):
            label(c, col, y, value, 12.5, INK if not j else MUTED, not j, 'right')
        y -= 24
    line(c, x, y+12, cols[-1], y+12, INK, 1.2)
    y -= 9
    label(c, x, y, 'All parcels', 13, bold=True)
    totals = Counter(p['grade'] for p in plan['lots'])
    for col, value in zip(cols, [len(plan['lots'])]+[totals[i] for i in range(3)]):
        label(c, col, y, value, 13, INK, True, 'right')
    label(c, x, y-22, 'Counts refer to parcels. One parcel can contain several homes.', 10.8, MUTED)


def key(c, plan, side):
    # A 100 m bar is precisely one tenth of the main frame width.
    x, y = 40, 65
    line(c, x, y, x+side/10, y, INK, 2)
    for tick in (0, .05, .1):
        line(c, x+side*tick, y-4, x+side*tick, y+4, INK, 1.4)
    label(c, x, y-20, '0', 10, MUTED)
    label(c, x+side/10, y-20, '100 m', 10, MUTED, align='right')
    line(c, 155, y-16, 155, y+1, INK, 1.5)
    for v in (-4, 4):
        line(c, 155, y+1, 155+v, y-6, INK, 1.5)
    label(c, 164, y-11, 'N', 11, INK, True)
    for col, name, color in [(211, 'Collector', COLLECTOR), (327, 'Local street', ROAD['local'])]:
        line(c, col, y-6, col+26, y-6, color, 7)
        if color==COLLECTOR:
            line(c, col, y-6, col+26, y-6, LINE, 1.5)
        label(c, col+34, y-10, name, 11.5)
    for a, b, color in ((0,0,TREES[1]),(10,-1,TREES[2]),(6,4,TREES[3])):
        paint(c, color)
        c.circle(468+a, y-6+b, 4.3, fill=1, stroke=0)
    label(c, 489, y-10, 'Woodland', 11.5)
    if plan['park']:
        _, _, w, d, _ = plan['park']
        box(c, 593, y-12, 13, 13, PARK)
        label(c, 615, y-10, f'Park   {w*d/10000:.2f} ha', 11.5)
    else:
        label(c, 593, y-10, 'No reserved park', 11.5, MUTED)


def page(c, p):
    idx, n = p['index'], len(p['lots'])
    counts = Counter((q['kind'], q['grade']) for q in p['lots'])
    if sum(counts[k, g] for k in USES for g in range(3)) != n:
        raise ValueError('Unknown land use or grade in '+p['name'])
    box(c, 0, 0, WIDTH, HEIGHT, PAPER)
    label(c, 40, 824, 'DISASTERWORLD    /    SUBURBAN EARTHQUAKE', 10.5, MUTED, True)
    label(c, 40, 784, f'suburban-{idx+1:02}', 32, INK, True)
    level = p.get('level', idx + 1)
    label(c, 272, 788, f'{SCENARIOS[level]}    /    Layout seed {p["seed"]}', 15, MUTED)
    label(c, 724, 788, '1 km × 1 km', 14, INK, True, 'right')
    label(c, 1120, 824, f'PLAN    {idx+1:02}   /   03', 10.5, MUTED, True, 'right')
    draw_map(c, p, 40, 86, 684)
    key(c, p, 684)
    table(c, p, counts)
    line(c, 776, 329, 1120, 329)
    label(c, 776, 302, 'Damage by parcel', 17, bold=True)
    draw_map(c, p, 776, 85, 201, True)
    totals = Counter(l['grade'] for l in p['lots'])
    for i, (grade, color) in enumerate(GRADES):
        y = 265-i*49
        box(c, 998, y-1, 12, 12, color)
        label(c, 1018, y, grade, 12, bold=True)
        label(c, 1018, y-17, f'{totals[i]/n:.1%} of parcels', 11, MUTED)
    label(c, 776, 61, 'The intact baseline uses the same parcels and roads.', 11.5, MUTED)
    label(c, 776, 43, 'Damage grades describe modeled conditions.', 11.5, MUTED)
    c.showPage()


def render(folder):
    plans = [json.loads((folder/f'p{i}.json').read_text()) for i in range(3)]
    dest = folder/'suburban-plans.pdf'
    c = Canvas(str(dest), pagesize=(WIDTH, HEIGHT), pageCompression=1)
    c.setTitle('DisasterWorld | Suburban parcel plans and earthquake grades')
    c.setAuthor('DisasterWorld')
    for p in plans:
        page(c, p)
    c.save()
    print(dest)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    render(parser.parse_args().directory)

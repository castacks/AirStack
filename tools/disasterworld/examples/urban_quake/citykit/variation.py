"""Stable damage streams. The layout and the undamaged architecture never draw here."""
from district import damage_rng


def stream(m, part, level=0, bay=0):
    # Text keys are stable across Python processes and independent of batch order.
    return damage_rng(f'citykit/{m.code}/{part}/{level}/{bay}')


def spans(m):
    """One correlated footprint, in metres from the affected side on each level."""
    rng = stream(m, 'footprint')
    size = rng.uniform(4.5, 8.9)
    slope = rng.choice((-1, 1))*rng.uniform(1.15, 2.8)
    center = rng.uniform(.23, .46)
    result = {}
    for l in range(m.levels):
        if not m.hit(l):
            continue
        n = m.bays + int(not l and m.bays % 2 == 0)
        pitch = m.span(l) / n
        floor = stream(m, 'extent', l)
        reach = size + slope*(l-m.first-.65) + floor.uniform(-1.15, 1.15)
        count = min(n//2, max(1, round(reach/pitch)))
        start = 0
        if m.failure == 'infill':
            # Keep both end bearings and the ground-level entrance.
            count = min(count, n//2-1 if not l else n-2)
            start = max(1, min((n//2 if not l else n-1)-count, round(center*n-count/2)))
        result[l] = start*pitch, (start+count)*pitch
    return result

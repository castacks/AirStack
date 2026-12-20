"""Shared earthquake damage sampling for standing buildings.

Count sampled regions separately from any damage already on the asset. Area is the exposed wall area in
square metres, including each storey, excluding the roof and the lot. These
are appearance controls for synthetic scenes, not calibrated fragility data.
"""
from math import ceil
from random import Random


def response(site):
    h = site['hazard']
    load = .68*h['response'] + .32*h['shaking']
    return min(1.,max(0.,(load-.33)/.67))


def limits(site,level,area,capacity):
    """Bounds on extra regions, before any geometry-dependent exclusions."""
    if (not level or site.get('collapse') or not site['asset_grade']
            or area<=0 or capacity<=0):
        return 0,0
    # Correlated failures get larger as buildings grow. Independent regions
    # increase sublinearly, avoiding one independent break on every panel.
    size = (area/265.)**.60
    local = site['asset_grade']==1
    scale = size*(.57 if local else 1.)
    power = response(site)
    hi = ceil(scale*(0.,.74,1.48,2.32)[level]*(.67+.41*power))
    lo = int(scale*(0.,0.,.19,.51)[level]*power)
    return min(capacity,lo),min(capacity,hi)


def draw(site,seed,level,area,capacity,*,bias=1.):
    """Sample extra severities independently of placement, materials and people."""
    low,high = limits(site,level,area,capacity)
    if not high:
        return []
    power = response(site)
    local = site['asset_grade']==1
    key = f"quake/regions/{seed}/{site['id']}"
    # Stable trials support comparing levels at a fixed building and seed.
    # The lower bound promotes trials to guaranteed regions as demand grows.
    chance = min(.94,max(0.,bias*(.21+.40*power)*(0.,.48,.76,1.)[level]))
    count_rng = Random(key+'/count')
    count = sum(count_rng.random()<chance or i<low for i in range(high))
    severity_rng = Random(key+'/severity')
    rate = (0.,.40,.73,1.)[level]
    major = 0. if local else (.07+.48*power)*rate
    moderate_or_worse = (.09+.48*power if local else .45+.42*power)*rate
    result = []
    for _ in range(count):
        p = severity_rng.random()
        result.append('major' if p<major else 'moderate' if p<moderate_or_worse else 'minor')
    return result


def local_base(site,seed):
    """Move the dominant loss off the packed breach on a subset of major sites.

    Require at least one true replacement opening. A lighter street frontage
    may then coexist with a major side, rear or upper-storey failure.
    """
    if (site.get('collapse') or site['asset_grade']!=2 or
            not any(r['severity']=='major' for r in site.get('seismic_regions',()))):
        return False
    return Random(f"quake/main/{seed}/{site['id']}").random() < .62-.29*response(site)


REGION_FIELDS = ('quake_minor_regions','quake_moderate_regions','quake_major_regions')


def metrics(site):
    """Separate counts of sampled regions and actual open wall panels."""
    rows = site['seismic_regions']
    counts = {key:sum(r['severity']==severity for r in rows)
              for key,severity in zip(REGION_FIELDS,('minor','moderate','major'))}
    counts['quake_secondary_bays'] = sum(r['bays'] for r in rows if r['severity']=='major')
    return counts

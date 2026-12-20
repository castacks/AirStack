"""Seeded, continuous damage scenarios in metres. No Blender dependency.

These are artist-defined exposure fields, not measured loads, forecasts or a
physical propagation model. Intensities are unitless and comparable within
one disaster. Direction is radians CCW from +X in the direction of transport.
At a fixed seed and site, increasing level cannot reduce the damage grade.
"""
from functools import lru_cache
from math import atan, atan2, cos, exp, hypot, isfinite, pi, sin, tanh
from random import Random

DISASTERS = ('earthquake', 'fire', 'tornado', 'hurricane')


def _clamp(v):
    return max(0., min(1., v))


@lru_cache(maxsize=128)
def _pattern(seed, disaster):
    r = Random(f'dw-field/{disaster}/{seed}')
    return tuple(r.uniform(-pi, pi) for _ in range(8))


def _exposure(kind, disaster):
    """Modest differences for exposed roofs, timber and glazed facades."""
    name = str(kind).lower()
    if any(q in name for q in ('ranch','estate','colonial','duplex','cottage','timber')):
        return 1.16 if disaster == 'fire' else .90 if disaster == 'earthquake' else 1.09
    if any(q in name for q in ('brick','stone','school','library','mill')):
        return 1.10 if disaster == 'earthquake' else .93
    if any(q in name for q in ('glass','tower','garage','greenhouse','workshop')):
        return 1.12 if disaster in ('tornado','hurricane') else .95
    return 1.


def damage_grade(response):
    return 2 if response >= .672 else int(response >= .332)


def wind_at(plan,x,y,kind=''):
    """One flow field for components, debris, vegetation and open water."""
    return sample(plan['disaster'],plan['level'],plan['seed'],x,y,
                  plan['width'],plan['depth'],kind,heading_deg=plan.get('wind_heading_deg'))


def sample(disaster, level, seed, x, y, width, depth, kind='', site=None, heading_deg=None):
    """Read a single point from a centred rectangular layout at level 0–3.

    Asset kind modulates the grade only. The surrounding exposure field is
    continuous across parcels and independent of iteration order. Use the full
    layout dimensions for every point, including when generating tiled scenes.
    """
    if disaster not in DISASTERS and disaster not in ('intact','none'):
        raise ValueError(f'Unknown disaster {disaster!r}')
    if level not in (0,1,2,3):
        raise ValueError('level must be 0, 1, 2 or 3')
    if min(width, depth) <= 0 or not all(map(isfinite,(x,y,width,depth))):
        raise ValueError('Coordinates must be finite and dimensions positive')
    if disaster not in DISASTERS or not level:
        return dict(intensity=0., grade=0, direction=0.)
    a,b,c,d,e,f,g,h = _pattern(seed, disaster)
    if heading_deg is not None and disaster in ('tornado','hurricane'):
        a=heading_deg*pi/180
    span = min(width,depth)
    # Coherent variations at street, block and district scales.
    L = max(9., min(130., span*.137))
    if disaster == 'tornado':
        L = max(L,30.)
    if disaster == 'earthquake':
        # Small crops still cover real streets. Avoid compressing a district
        # into a single building when comparing adjacent sites.
        L = max(L, 62.)
    broad = .52*sin(.93*x/L+b)*cos(1.16*y/L+c)+.48*sin((y+.47*x)/L+d)
    fine = .56*cos((x-1.35*y)*3.63/L+e)+.44*sin((y+.79*x)*4.05/L+f)
    # A path through the central part of the domain in arbitrary orientation.
    u,v = cos(a)*x+sin(a)*y, cos(a)*y-sin(a)*x
    if disaster == 'fire':
        # An upwind ignition, downwind spot fires, and lateral growth.
        radius = min(span,720.)
        focus = -.087*radius
        cross = .056*radius*sin(c)
        s = u-focus
        offset = v-cross-.13*s*sin(s/L+g)
        scale = (.0,.088,.168,.273)[level]*radius
        length = scale*(1.49+.66*tanh(s/L))
        gap = (s/length)**2+(offset/(scale*.83))**2
        spot = ((s-.33*radius)/(.68*scale))**2+((v-.112*radius*sin(h))/(.57*scale))**2
        fire = max(exp(-.50*gap), .82*exp(-.51*spot))
        intensity = fire*(.64+.19*level+.17*fine+.17*broad)
        direction = a+.14*broad
        extra = dict(heat=_clamp(intensity), downwind_m=s, crosswind_m=offset)
    elif disaster == 'tornado':
        # A translating corridor with a curved centreline and a reversing
        # transverse component. Broken materials align with local transport.
        scale = min(950.,span)
        radius = max(200.,scale)*(.0,.032,.066,.115)[level]
        p,q = 1.17*u/L+c,3.35*u/L+d
        track = scale*(.096*sin(p)+.017*sin(q))
        slope = scale/L*(.096*1.17*cos(p)+.017*3.35*cos(q))
        dist = (v-track)/hypot(1,slope)
        axis = a+atan(slope)
        envelope = exp(-.5*(dist/(radius*(1+.24*broad)))**2)
        # Separate the peak load from path width. Clipping the previous field
        # at one gave almost identical direct hits at levels 2 and 3.
        peak = (0., .52, .81, 1.)[level]
        intensity = envelope * peak * min(1., .957+.083*fine+.049*broad)
        direction = axis-1.08*tanh(dist/radius)
        extra = dict(track_distance=dist, track_radius=radius, track_heading=axis,
                     wind=_clamp(intensity))
    elif disaster == 'hurricane':
        # Widespread directional pressure, localized gusts, and rain pools.
        rain = _clamp(.12+.21*level+.17*broad+.12*fine)
        direction = a+.19*broad+.09*fine
        wind = .047+.196*level+.22*broad+.146*fine
        intensity = wind
        extra = dict(rainfall=rain, wind=_clamp(wind))
    else:
        r = hypot(x-width*.17*sin(g), y-depth*.17*cos(h))
        near = exp(-r/(.42*span))
        intensity = -.086+.225*level+.31*near+.223*broad+.137*fine
        direction = atan2(y-depth*.17*cos(h), x-width*.17*sin(g))
        extra = dict(shaking=_clamp(intensity))
    intensity = _clamp(intensity)
    response = intensity*_exposure(kind,disaster)
    if disaster == 'earthquake' and site is not None:
        # Construction variability is persistent across levels and independent
        # of the neighbourhood shaking field and the terrain random stream.
        factor = Random(f'quake/response/{seed}/{site}').triangular(.74, 1.20, .96)
        response *= factor
        extra.update(response=response, vulnerability=factor)
    grade = damage_grade(response)
    return dict(grade=grade,intensity=intensity,
                direction=atan2(sin(direction),cos(direction)),**extra)

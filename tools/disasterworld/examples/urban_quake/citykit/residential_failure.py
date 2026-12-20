"""Lot-local residential failure plans. Geometry and contact decisions share origins.

The street is at y=0, the rear of the parcel at y=depth. Uses no Blender types.
"""
from math import pi
from random import Random

import suburb_homes as homes
import impact


def attached_layout(kind, seed, w, d):
    """Dimensioning stream shared with the attached-house builder."""
    flats = kind == 'apartments'
    sign = Random(f'access/{seed}').choice((-1, 1))
    center = -sign*(3.03 if flats else 2.18)
    span = w-(10.94 if flats else 8.1)
    rng = Random(f'{kind}/{seed}')
    units = min(6, max(3, round(span/rng.uniform(7.48 if flats else 6.44, 8.94 if flats else 7.51))))
    flat = rng.random() < (.51 if flats else .26)
    brick = rng.randrange(6)
    trim_index = rng.randrange(3)
    levels = rng.choice((3, 3, 4)) if flats else rng.choice((2, 2, 3))
    roof_index = rng.randrange(2)
    setback = rng.uniform(8.41,10.1) if flats else rng.uniform(5.22,5.61)
    back = min(d-14.93, setback+(16.98 if flats else 13.27))
    lap = rng.randrange(8)
    stagger=.84
    if seed>=1000:
        span-=rng.uniform(.1,2.15)
        units=rng.choice((4,5,6) if flats else (3,4))
        stagger=rng.choice((0.,.47,.94,1.38))
        back-=rng.uniform(0,1.25)
    return dict(center=center, span=span, units=units, pitch=span/units, flat=flat, stagger=stagger,
                brick=brick, trim_index=trim_index, levels=levels, roof_index=roof_index,
                setback=setback, back=back, lap=lap), rng


def attached_failure(kind,seed,grade,w,d,*,extra=(),glazing=()):
    layout,_ = attached_layout(kind,seed,w,d)
    flats = kind=='apartments'
    units,levels = layout['units'],layout['levels']
    pitch=layout['pitch']
    hit=Random(f'fault/{kind}/{seed}')
    target=hit.randrange(units)
    floor=hit.randrange(levels)
    sources=[]
    losses=[[0]*levels for _ in range(units)]
    reaches=[0.]*units
    if grade:
        losses[target][floor]=grade
        if grade==2:
            # A failed bearing pier transfers load into adjoining floors. Damage
            # diminishes away from the original failure rather than skipping a storey.
            for level in range(levels):
                distance=abs(level-floor)
                if distance==1:losses[target][level]=2 if level<floor or hit.random()<.59 else 1
                elif distance==2 or level<floor:losses[target][level]=1
            for j in (target-1,target+1):
                if 0<=j<units and hit.random()<.84:
                    losses[j][floor]=1
                    if floor and hit.random()<.48:losses[j][floor-1]=1
    # A second failed unit also loses its room front and, for flats,
    # the balcony. Derive impact sources from the final state.
    # Only new sources use an independent stream. A second loss on a
    # different floor in the same unit augments the original fan.
    existing={i for i,column in enumerate(losses) if any(column)}
    for unit,level in glazing:
        losses[unit][level]=1
    for unit,level in extra:
        losses[unit][level]=2
    for j,loss in enumerate(losses):
        amount=max(loss)
        if not amount:continue
        x=layout['center']+pitch*(j-(units-1)/2)+pitch/4
        y=layout['setback']+(layout['stagger'] if j%2 else 0)
        top=max(level for level,level_loss in enumerate(loss) if level_loss==amount)
        balcony=flats and top>0 and amount==2
        h=.44+(top+1)*3.1
        # Newly failed units were outside the primary damage zone. Keep
        # their runout draws separate from those of the original units.
        rng=Random(f'fault/{kind}/{seed}/unit/{j}') if j not in existing else hit
        reach=min(y-.29,rng.uniform(.53,.76)*h+.81) if amount==2 else rng.uniform(.92,1.58)
        reaches[j]=reach
        component='balcony' if balcony else 'bay'
        material='concrete' if balcony else 'brick'
        sources.append(impact.source(f'{component}-{j}',x,y,-pi/2,pitch*.5,reach,h,material,amount))
    return dict(material='brick',levels=levels,loss=losses,focus=target,origin_floor=floor,
                reaches=reaches,sources=sources)


def detached_failure(kind,seed,grade,setback):
    w,d,levels,wing,c,walk,drive,side=homes.plan(kind,seed)
    # Material and porch dimensions are independent of the failure stream.
    rng=Random(f'{kind}/{seed}/house')
    rng.choice(homes.PAINT)
    rng.randrange(len(homes.SHINGLE))
    rng.choice((0,1,2,3,5))
    masonry=rng.random()<(.79 if kind in ('estate','colonial') else .28)
    material='brick' if masonry else 'timber'
    canopy_width=rng.uniform(2.44,3.39)
    options=Random(f'{kind}/{seed}/finish')
    options.randrange(2 if kind in ('duplex','cottage','colonial') else 3)
    loft=kind=='duplex' or (kind=='estate' and options.random()<.62)
    hit=Random(f'load-path/{kind}/{seed}')
    # Wide garage headers supporting upper rooms are the most vulnerable.
    garage=bool(wing and grade==2 and hit.random()<(.80 if loft else .44))
    side_loss=side if garage else -side
    breach=c+((walk-c)+side_loss*(w/2+.33))/2
    porch=bool(grade==2 and hit.random()<.6)
    upper=bool(grade==2 and levels>1 and hit.random()<.66)
    span=min(w/2-side_loss*(walk-c)-.89,hit.uniform(2.07,3.18))
    if grade==1:
        span=min(w/2-side_loss*(walk-c)-1.36,rng.uniform(1.43,2.24))
    reach=hit.uniform(2.42,3.54)+.82*upper if grade==2 else 1.18
    garage_reach=min(setback-1,hit.uniform(3.,4.26)+1.05*loft)
    sources=[]
    if grade:
        sources.append(impact.source('wall',breach,setback,-pi/2,span,reach,3.25+upper*2.99,
                                     material if grade==2 else 'glass',grade))
        if porch:
            sources.append(impact.source('porch',walk,setback-1.27,-pi/2,canopy_width,1.96,
                                         2.9,'timber',2))
        if garage:
            sources.append(impact.source('garage',drive,setback-.6,-pi/2,wing-.37,
                                         garage_reach,6.09 if loft else 3.1,material,2))
    return dict(material=material,levels=levels,loft=loft,side=side_loss,garage=garage,
                porch=porch,upper=upper,span=span,breach=breach,reach=reach,
                garage_reach=garage_reach,sources=sources)


def describe(kind,seed,grade,w,d,setback):
    if kind in homes.DRIVES:
        return detached_failure(kind,seed,grade,setback)
    if kind in ('terrace','apartments'):
        return attached_failure(kind,seed,grade,w,d)
    raise ValueError(kind)

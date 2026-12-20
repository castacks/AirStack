"""Renderer-independent commercial parcel rules. Coordinates are lot-local metres.

The layout seed fixes colours and bay geometry. The damage seed chooses a
weak pier, a contiguous failure zone and individual slab and parapet losses.
Changing grades does not move the underlying structure or parked vehicles.
"""
from math import pi
from random import Random
import os
from impact import source

FRONT = 22.8
PITCH = {'workshop':5.79,'market':5.18,'school':4.35,'clinic':4.06,'diner':3.28}
HEIGHT = {'school':3.75,'clinic':3.84,'workshop':5.51,'market':4.44,'diner':3.67}
PALETTE = {'school':('brick0','brick1','brick2'),'clinic':('cast1','cast3','cast4'),
           'workshop':('panel3','panel2','panel4'),'market':('brick4','brick5','cast0'),
           'diner':('brick1','cast1','panel5')}


def describe(kind,seed,grade,w,d,damage_seed=None,*,extra=(),glazing=()):
    """JSON-ready per-part plan. Grades 0, 1 and 2 mean intact, cracked or lost."""
    if grade not in (0,1,2):
        raise ValueError('commercial parcel grade must be 0, 1 or 2')
    if damage_seed is None:
        damage_seed=int(os.environ.get('URBAN_DAMAGE_SEED','0'))
    width=w-14.4
    depth=d-FRONT-(24 if kind=='school' else 3.24)
    if kind=='diner':
        width=min(width,26)
        depth=min(depth,15)
    height=HEIGHT[kind]
    levels=2 if kind in ('school','clinic') else 1
    tenant=Random(f'tenant/{kind}/{seed}')
    finish=tenant.choice(PALETTE[kind])
    variant=tenant.choice((2,3,5) if kind=='diner' else (0,1,2,3,4,5))
    material='brick' if finish.startswith('brick') else 'concrete' if finish.startswith('cast') else 'metal'
    n=2*max(1,round((width/PITCH[kind]-1)/2))+1
    if seed>=1000:
        # Structural grid, wing length and depth vary independently of finishes.
        dims=Random(f'plan/{kind}/{seed}')
        n=dims.choice(dict(workshop=(5,7),market=(7,9,11),school=(15,17,19),
                           clinic=(5,7),diner=(5,7))[kind])
        width*=dims.uniform(.90,1.) if kind!='workshop' else dims.uniform(.96,1.)
        depth*=dims.uniform(.82,1.)
        if kind in ('market','workshop'):height+=dims.choice((0,.35,.68))
    span=width/n
    mid=n//2
    key=f'breach/{kind}/{seed}'
    r=Random(f'{damage_seed}/{key}' if damage_seed else key)
    # The return next to the portal and the ends of the two wings have
    # different failure modes. A single pier is shared by both storeys.
    portal=r.random()>.55
    side=r.choice((-1,1))
    focus=mid+side*(1 if portal else r.randint(1,max(1,mid-1)))
    loss=[[0]*n for _ in range(levels)]
    floor_cut=[0.]*n
    roof_cut=[0.]*n
    parapet=[0]*n
    sources=[]
    fans=[]
    if grade:
        # Partial floor loss is restricted to the first classroom line.
        # Both ends of the wing retain a return wall and a load path.
        count={'school':r.randint(3,5),'clinic':r.randint(2,3),
               'market':r.randint(2,3),'workshop':2,'diner':2}[kind]
        count=min(n-2,count)
        start=max(1,min(n-1-count,focus-count//2+r.randint(0,1)))
        end=start+count-1
        start=min(focus,start)
        end=max(focus,end)
        for level,row in enumerate(loss):
            a,b=start,end
            if level:
                a=min(focus,max(1,a+r.choice((-1,0,1))))
                b=max(focus,min(n-2,b+r.choice((-1,-1,0,1))))
            if grade==1:
                a=b=focus
            margin=3 if kind=='school' else 2
            for j in range(max(0,a-r.randint(1,margin)),min(n,b+1+r.randint(1,margin))):
                row[j]=2 if grade==2 and a<=j<=b else 1
        # Recompute additional failures after the original run. This keeps
        # the original slab cuts and fan reaches stable even if a cracked
        # bay becomes a full breach earlier in the row.
        extra_floors={}
        for value,panels in ((1,glazing),(2,extra)):
            for bay,floor in panels:
                extra_floors.setdefault(bay,[]).append((floor,value))
        records={}
        for step,j in enumerate([*range(n),*extra_floors]):
            if step>=n:
                for floor,value in extra_floors[j]:
                    loss[floor][j]=value
            base=loss[0][j]
            upper=loss[-1][j]
            worst=max(base,upper)
            if not worst:continue
            if levels==2 and base==upper==2:
                floor_cut[j]=r.uniform(2.22,3.73) if j==focus else r.uniform(.66,2.58)
            if upper==2:
                roof_cut[j]=r.uniform(2.82,4.26) if j==focus else r.uniform(.53,3.31)
            parapet[j]=upper if upper==2 else int(r.random()<.65)
            if step>=n and not upper:
                parapet[j]=0  # No lost parapet above a single broken ground-floor window.
            # Each fan is also the collision source, so a parked car beyond
            # the toe of broken glass cannot receive a heavy slab.
            x=2+(j-mid)*span
            if worst==2:
                origin_height=levels*height if upper==2 else height
                reach=origin_height*r.uniform(.74,1.14)+(.9 if j==focus else 0)
                mass=material if material!='metal' else 'metal'
            else:
                origin_height=levels*height if upper else height
                reach=r.uniform(1.3,2.74)
                mass=material if parapet[j] else 'glass'
            drift=r.uniform(-.14,.14)
            width_fan=span*r.uniform(.91,1.14)
            ident=f'{kind}-{seed}-bay-{j}'
            src=source(ident,x,FRONT,-pi/2+drift,width_fan,reach,origin_height,mass,worst)
            fan=dict(bay=j,x=x,reach=reach,width=width_fan,drift=drift,
                     mass=mass,grade=worst,source=ident)
            records[j]=(src,fan)
        for j in sorted(records):
            src,fan=records[j]
            sources.append(src)
            fans.append(fan)
    canopy=max(row[mid] for row in loss)
    if kind in ('clinic','school','market') and grade:
        if max(loss[0][mid-1],loss[0][mid+1])==2:canopy=2
        if canopy==2:
            sources.append(source(f'{kind}-{seed}-canopy',2,FRONT,-pi/2,span*1.5,
                                  3.41,3.37,'metal',2))
    return dict(kind=kind,seed=seed,grade=grade,width=width,depth=depth,levels=levels,
                height=height,material=material,finish=finish,variant=variant,span=span,
                focus=focus,side=side,loss=loss,floor_cut=floor_cut,roof_cut=roof_cut,
                parapet=parapet,canopy=canopy,sources=sources,fans=fans)

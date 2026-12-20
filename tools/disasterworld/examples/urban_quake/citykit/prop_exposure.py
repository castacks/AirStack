"""Static visual response of placed fixtures. All distances are in metres.

Sample the actual rotated footprint against the same fields as the structure.
Thresholds are artistic controls, not engineering fragilities or wind speeds.
No Blender dependency in the sampling or grading functions.
"""
from collections import defaultdict
from math import cos, sin, pi, floor, atan2, hypot
from random import Random

import hazards
import impact


# First visible change, substantial damage, severe damage. A threshold above
# one reserves that failure mode for a direct contact or a different hazard.
#                                      wind             fire             shaking
LIMITS = {
    'shed':      ((.30,.51,.77), (.20,.41,.64), (.54,.74,.94)),
    'round':     ((.24,.54,.82), (.12,.35,.66), (.46,.71,.92)),
    'recess':    ((.23,.47,.76), (.10,.30,.55), (.57,.80,.98)),
    'condenser': ((.54,.77,.95), (.23,.46,.73), (.54,.77,.96)),
    'garden':    ((.29,.54,.79), (.18,.38,.59), (.66,.84,1.2)),
    'cart':      ((.46,.64,.89), (.19,.34,.57), (.46,.68,.91)),
    'mailbox':   ((.43,.66,.88), (.26,.45,.72), (.62,.82,.99)),
    'light':     ((.55,.73,.91), (.30,.49,.69), (.64,.85,1.2)),
    'table':     ((.28,.48,.74), (.19,.38,.62), (.37,.58,.83)),
    'car':       ((.72,.91,1.2), (.31,.55,.76), (1.2,1.2,1.2)),
    'bike':      ((.32,.58,.86), (.30,.49,.72), (.38,.69,.93)),
    'bin':       ((.37,.61,.87), (.22,.42,.67), (.46,.69,.94)),
    'bench':     ((.62,.83,.98), (.26,.48,.73), (.74,.96,1.2)),
    'sign':      ((.49,.72,.93), (.39,.64,.88), (.63,.89,1.2)),
    'lamp':      ((.75,.92,1.2), (.46,.68,.90), (.77,.95,1.2)),
    'dumpster':  ((.48,.77,.97), (.32,.54,.82), (.67,.88,1.2)),
    'metal':     ((.65,.87,1.2), (.36,.60,.84), (.69,.91,1.2)),
    'wood':      ((.39,.64,.85), (.21,.40,.65), (.57,.82,.98)),
}


def pool_style(seed,site,x,y,grade=None):
    """Re-use fixed pool slots. A buried deck requires clear setbacks and a mild slope."""
    lot=site['lot']
    from suburb_homes import ENVELOPE
    back=lot['setback']+ENVELOPE[site['kind']][1]
    if (min(lot['w']/2-abs(x)-3,lot['d']-y-4,y-4-back)<.70
            or (abs(x)<5.58 and y-4<back+4.5)):
        return 'round'
    if grade is not None:
        heights=[float(grade.offset(x+i,y+j)) for i in (-3,3) for j in (-4,4)]
        if max(heights)-min(heights)>.65:return 'round'
    rng=Random(f"pool/{seed}/{site['id']}/{lot['seed']}")
    return rng.choice(('rect','rect','oval','oval','round'))


def points(kind,x,y,yaw,w,d,fire=False):
    """Centre, edges and corners. Sample just beyond the fireproof pool lip."""
    yield x,y
    c,s=cos(yaw),sin(yaw)
    if kind=='round':
        if fire:w+=.32;d+=.32
        for j in range(16):
            a=yaw+j*pi/8
            yield x+w*cos(a),y+d*sin(a)
        return
    if fire and kind=='recess':w+=.30;d+=.30
    if w+d<.95:return
    for i,j in ((-1,-1),(-1,1),(1,-1),(1,1),(0,-1),(0,1),(-1,0),(1,0)):
        yield x+c*w*i-s*d*j,y+s*w*i+c*d*j


def _cells(x,y,r):
    for i in range(floor((x-r)/16),floor((x+r)/16)+1):
        for j in range(floor((y-r)/16),floor((y+r)/16)+1):
            yield i,j


def structural_grade(state):
    """Grade applicable to torn roofs, bent rails and other mechanical effects."""
    if state['hazard']!='hurricane':return state['grade']
    return max(state.get('wind_grade',0),state.get('contact',{}).get('severity',0))


class Exposure:
    """Index transported pieces once. A flight path alone cannot score a hit."""
    def __init__(self,plan,heat=None,ash=None):
        self.plan=plan
        self.heat=heat
        self.ash=ash
        self.event=plan['disaster']
        self.near=defaultdict(list)
        for src in plan.get('sources',()):
            if not src.get('grade'):continue
            if src.get('wind') and 'landing' not in src:continue
            radius=src['reach']+src['width']
            for cell in _cells(src['x'],src['y'],radius):
                self.near[cell].append(src)
        self.water=None
        if self.event=='hurricane' and 'stormwater' in plan:
            import stormwater
            self.water=stormwater.stage_lookup(plan)

    def __call__(self,kind,matrix,halfwidth,halfdepth,height):
        return self.sample(kind,*matrix.translation,matrix.to_euler().z,halfwidth,halfdepth,height,
                           pose=matrix)

    def sample(self,kind,x,y,z,yaw,w,d,height,*,pose=None):
        plan=self.plan
        event=self.event
        out=dict(hazard=event,grade=0,angle=0.,source='',exposure=0.)
        if not plan['level']:return out
        pts=list(points(kind,x,y,yaw,w,d,event=='fire'))
        if event=='fire':
            if not self.heat:return out
            heating=[]
            for u,v in pts:
                for h in ((.23,height*.7) if height>1.3 else (.23,)):
                    hit=self.heat(u,v,z+h)
                    if hit:heating.append(hit)
            if self.ash and kind in ('round','recess') and max((h[0] for h in heating),default=0.)<.14:
                # Cool airborne residue alone can dirty a distant pool. It
                # cannot weaken a wall, burn the fence or ignite a new site.
                deposit=self.ash(x,y)
                if deposit:
                    uid,drift=deposit
                    out.update(grade=1,source=uid,angle=atan2(sin(drift-yaw),cos(drift-yaw)),ash_only=True)
                    return out
            if not heating:return out
            peak,source,bearing=max(heating)
            # Facing points back to the flame, whereas debris travels away.
            angle=bearing+pi
            intensity=.79*peak+.21*sum(a[0] for a in heating)/(len(pts)*(2 if height>1.3 else 1))
            index=1
        else:
            index=2 if event=='earthquake' else 0
            field=[hazards.wind_at(plan,u,v) for u,v in pts]
            angle=field[0]['direction']
            strengths=[h['intensity'] for h in field]
            intensity=.55*max(strengths)+.45*sum(strengths)/len(pts)
            source='shaking' if index else 'wind'
        intensity=min(1.,intensity)
        # Stable resistance for this fixture across levels, independent of
        # template allocation, list order and the fate of the main building.
        rng=Random(f"fixture/{plan['seed']}/{kind}/{x:.2f}/{y:.2f}")
        resistance=rng.triangular(.87,1.12,1.)
        grade=sum(intensity>=t*resistance for t in LIMITS[kind][index])
        # Separate the mechanical response from inundation. A submerged
        # slab is not evidence that the roof came off or a tank buckled.
        if event=='hurricane':out['wind_grade']=grade
        if self.water:
            # A car on a hill can have dry front wheels and a flooded rear
            # even with water entirely below its centre. Measure the water
            # against each fitted contact plane, including pitch and roll.
            wet=[]
            if pose is not None and kind=='car':
                samples=((x+i*pose[0][0]+j*pose[0][1],y+i*pose[1][0]+j*pose[1][1],
                          z+i*pose[2][0]+j*pose[2][1])
                         for i,j in points(kind,0.,0.,0.,w,d))
            else:
                samples=((u,v,z) for u,v in pts)
            for u,v,base in samples:
                stage=self.water(u,v)
                if stage is not None and stage-base>.03:
                    wet.append((stage-base,stage))
            if wet:
                depth=max(wet)[0]
                out['water_depth_m']=depth
                out['water_stages']=sorted({stage for _,stage in wet})
                flood=(1 if kind in ('round','recess','garden','condenser') else 0)+int(depth>.23)+int(depth>.68)
                if kind=='round' and depth<1.19:
                    # Only a sediment mark on the outer steel, below the rim.
                    flood=1
                out['flood_grade']=flood
                if flood>grade:grade,source=flood,'water'
        if self.near:
            src={s['key']:s for key in _cells(x,y,hypot(w,d)) for s in self.near.get(key,())}
            target=kind if kind in ('round','car') else 'prop'
            hit=impact.resolve(src.values(),x,y,yaw,2*w,2*d,target)
            if hit:
                out['contact']=hit
                # Keep the actual contact even if it is weaker than
                # the local event. A stray plank must not redirect an
                # already collapsing shed or erase the flood waterline.
                if hit['severity']>=grade:
                    source=hit['source']
                    grade=hit['severity']
                    angle=src[source].get('bearing',src[source]['angle'])
        out.update(grade=grade,source=source if grade else '',exposure=intensity,
                   angle=atan2(sin(angle-yaw),cos(angle-yaw)))
        return out

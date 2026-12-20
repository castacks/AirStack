"""Service drops fitted to actual rear walls, in block-local metres."""
from math import cos,sin
from random import Random
from urban_grading import support


def spans(block,slots,hit,surface):
    c,s=cos(block['angle']),sin(block['angle'])
    for i in (0,1):
        pair=slots.get(i),slots.get(i+2)
        if any(not b or b.get('collapse') or b['height']<7.2 for b in pair):continue
        # Rear piers at x=+/-2 m fall between windows, clear of the fire
        # escapes. The walls are at y=17 m in building space.
        rng=Random(f"service/{block['id']}/{block['design']}/{i}")
        offset=rng.uniform(1.84,2.16)
        ends=[]
        for b,side in zip(pair,(1,-1)):
            X,Y,Z=b['origin']
            dx,dy=X-block['x'],Y-block['y']
            ends.append((c*dx+s*dy+offset,-s*dx+c*dy+side*17.1,Z+6.76))
        (x0,y0,z0),(x1,y1,z1)=ends
        slack=rng.uniform(.66,.98)
        if hit and any(b['asset_grade']==2 for b in pair):slack+=.72
        # Keep the conductors above the actual alley and its steps.
        # If a straight span cannot clear them, omit the pair of boxes too.
        arc=[]
        for j in range(17):
            t=j/16
            x,y,z=x0+t*(x1-x0),y0+t*(y1-y0),z0+t*(z1-z0)
            bend=4*t*(1-t)
            if surface is not None:
                X,Y=block['x']+c*x-s*y,block['y']+s*x+c*y
                def clearance(k):
                    u,v=X+.13*k*c,Y+.13*k*s
                    return z-.14*k-4.5-support(surface,u,v,surface(u,v))
                margin=min(clearance(k) for k in (-1,0,1))
                if margin<0:break
                if bend:slack=min(slack,margin/bend)
            arc.append((x,y,z,bend))
        else:
            yield ends,[[(x+.13*k,y,z-.14*k-slack*bend) for x,y,z,bend in arc]
                         for k in (-1,0,1)]


def draw(block,slots,hit,surface):
    import geo,streets
    # Heights already include each pad's elevation. Skip pavement draping.
    with geo.group('Suspended wires'):
        for ends,cables in spans(block,slots,hit,surface):
            for point in ends:geo.box(point,(.54,.24,.54),streets.IRON)
            for i,cable in enumerate(cables):
                for a,b in zip(cable,cable[1:]):
                    geo.rod(a,b,.014 if i else .024,streets.IRON,6)

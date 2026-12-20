"""Local street grading on a sparse grid shared by planning and Blender.

This is a visual fit. Targets vary with land use and are not hard limits.
The plan stores only displacements, so gentle regions keep the original
terrain and the same recipe works in a cropped or reloaded scene.
"""
from math import floor, ceil, sin, cos, hypot

def grading(terrain,sites,natural,step=9):
    # Constrain the steepest street grades only across developed blocks.
    # Project the height differences while keeping each pair's mean fixed.
    # Rigid apartments, schools and shops require longer gentle approaches
    # than a detached house. Outside these areas the hills remain unchanged.
    bands={}
    for b in sites:
        lot=b['lot']
        a,d=lot['w']/2,lot['d']/2
        c,s=cos(b['yaw']),sin(b['yaw'])
        x,y=b['origin'][:2]
        x,y=x-d*s,y+d*c
        slope=.078 if lot["setback"] else min(.025,.60/a)
        # Allow the displaced grade to taper over several blocks.
        # Stopping at the property edge creates a cliff on the next road.
        reach=hypot(a,d)+90.
        for i in range(ceil((x-reach)/step),floor((x+reach)/step)+1):
            for j in range(ceil((y-reach)/step),floor((y+reach)/step)+1):
                dx,dy=i*step-x,j*step-y
                distance=hypot(max(0.,abs(c*dx+s*dy)-a),max(0.,abs(c*dy-s*dx)-d))
                limit=min(.17,slope+.0035*max(0,distance-7))
                if distance<90:bands[i,j]=min(bands.get((i,j),1.),limit)
    orig={(i,j):natural(terrain,i*step,j*step) for i,j in bands}
    edges=[]
    for i,j in sorted(bands):
        for dx,dy in ((1,0),(0,1),(1,1),(-1,1)):
            p,q=(i,j),(i+dx,j+dy)
            if q in bands:edges.append((p,q,.5*(bands[p]+bands[q])*step*hypot(dx,dy)))
    vals=dict(orig)
    # Alternate traversal to avoid biasing the uphill or downhill end.
    for _ in range(52):
        changed=False
        for p,q,limit in edges:
            diff=vals[p]-vals[q]
            if abs(diff)<=limit:continue
            diff=.5*(diff-limit if diff>0 else diff+limit)
            changed=True
            vals[p]-=diff
            vals[q]+=diff
        if not changed:break
        edges.reverse()
    heights={k:v-orig[k] for k,v in vals.items() if abs(v-orig[k])>.001}
    if not heights:return
    active={(i+dx,j+dy) for i,j in heights for dx in (-1,0,1) for dy in (-1,0,1)}
    heights={(i,j):(4*heights.get((i,j),0.)+sum(heights.get((i+u,j+v),0.) for u,v in
                             ((-1,0),(1,0),(0,-1),(0,1))))/8.
                 for (i,j) in active}
    if not any(abs(h)>.01 for h in heights.values()):return
    rows={}
    for (i,j),h in sorted(heights.items()):
        if abs(h)>.001:rows.setdefault(str(j),{})[str(i)]=round(h,5)
    return dict(step=step,rows=rows)


def adjust(grade,x,y,vector):
    step,rows=grade['step'],grade['rows']
    if not vector or not (hasattr(x,'shape') or hasattr(y,'shape')):
        a,b=x/step,y/step
        i,j=floor(a),floor(b)
        u,v=a-i,b-j
        r=rows.get(str(j),{})
        t=rows.get(str(j+1),{})
        return ((1-v)*((1-u)*r.get(str(i),0.)+u*r.get(str(i+1),0.))+
                v*((1-u)*t.get(str(i),0.)+u*t.get(str(i+1),0.)))
    import numpy as np
    i=np.floor(x/step).astype(int)
    j=np.floor(y/step).astype(int)
    u=x/step-i
    v=y/step-j
    left,top=i.min(),j.min()
    w,h=i.max()-left+2,j.max()-top+2
    control=np.zeros((h,w))
    for k,row in rows.items():
        dy=int(k)-top
        if 0<=dy<h:
            for l,value in row.items():
                dx=int(l)-left
                if 0<=dx<w:control[dy,dx]=value
    i=i-left
    j=j-top
    return ((1-v)*((1-u)*control[j,i]+u*control[j,i+1])+
            v*((1-u)*control[j+1,i]+u*control[j+1,i+1]))

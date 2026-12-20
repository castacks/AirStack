"""Urban facade emissions, shared by offline planners and Blender assembly."""
from math import cos, sin, radians
from random import Random

import impact

GLASS={'tower','glass','hotel','ribbon','gallery','clinic','greenhouse','brace','fins'}
BRICK={'brick','bay','factory','mill','school','bakery','inn','book','cafe','corner','workshop'}


def urban_source(row, band):
    """Map one exterior band to world space. The row uses metres and yaw in degrees."""
    dx,dy,b,reach,ridge,face,idx=band
    code=row['code']
    angle=radians(row['yaw'])
    grade={'major':2,'local':1}[row['damage']]
    height=(row['first']+1)*3.6 if grade==2 else 2.4
    material='glass' if row['style'] in GLASS else 'brick' if row['style'] in BRICK else 'concrete'
    x = row['x']+dx*cos(angle)-dy*sin(angle)
    y = row['y']+dx*sin(angle)+dy*cos(angle)
    key = f'{code}/{face}/{idx}'
    final = reach
    if grade==2 and material!='glass' and reach>2.36 and ridge>.32:
        # Only tall debris banks shed larger tumbling pieces beyond the pile.
        extra = min(3.1,.34*height**.5+ridge*.72)
        stream = row.get('debris_seed', '') + key + '/travel'
        final += extra*Random(stream).uniform(.64,1.22)
    source = impact.source(key,x,y,angle+b,1.,final,height,material,grade)
    source.update(building=code,face=face,band=idx,mesh_reach=reach,ridge=ridge)
    if 'debris_seed' in row and final > reach:
        source['runout_seed'] = row['debris_seed'] + key + '/fragments'
    return source

"""Program-specific interior modules. Reused at real scale, including stair flights."""
from math import pi
from random import Random
from variation import stream
import annex,interiors as room,streets,roofs,quake
from geo import group,frame,box as b,rod,ball,light

PROGRAM={'flat':0,'suite':3,'market':7,'cafe':0,'bakery':7,'books':2,'plants':4,
         'lobby':1,'office':1,'hotel':3,'studio':5,'dining':0,'clinic':6,'exam':6,
         'school':1,'hall':3,'art':5,'garage':5,'work':5,'stock':5}

def classroom(x,damaged,wing=None,level=0):
    b((x,.635,1.948),(4.81,.113,1.678),'#345c51')
    b((x,.524,1.097),(4.917,.214,.074),'oak')
    for j in (-1,0,1):
        for k in range(3):
            dx=x+j*2.01
            y=-.784-k*1.888
            if wing:
                plate=wing.plates.get(level)
                if plate and (y-1.07<plate.limit(dx-.84,dx+.84) or plate.drop(dx,y-.7)>.02):continue
                rng=room.Q
                near=x*wing.m.hand>0 and level in wing.runs
                upset=rng.random()<(.49 if near else .12)
                twist=rng.uniform(-.43,.43) if near else rng.uniform(-.11,.11)
                with frame((dx,y,.389 if upset else 0),(pi/2 if upset else 0,0,twist)):
                    room.desk(0,0,1.409,.773)
                room.chair(dx+.56,y-.66,pi+twist,rng.random()<(.76 if near else .29))
                if k<2 or not plate:
                    b((dx-.42,y-.59,.036),(.254,.329,.045),room.A,(0,0,rng.random()*pi))
                continue
            upset=damaged and j==0 and k==1
            with frame((dx,y,.387 if upset else 0),rot=(pi/2 if upset else 0,0,.28 if upset else 0)):
                room.desk(0,0,1.409,.773)
            room.chair(dx,y-.651,pi,damaged and (j+k)%3==1)
            b((dx-.176,y-.087,.792 if not upset else .047),(.254,.329,.045),room.A,(0,0,.15*j))

def _landing(rng,x,y,side,height,occupied,plate,colour):
    """Try the aisle immediately outside this shelf. Reserve a full box diagonal."""
    for _ in range(18):
        u=x+side*rng.uniform(.57,min(1.85,.76+.89*height))
        v=rng.gauss(y,.16+.26*height)
        if not (2.21<u<9.29 and -5.76<v<-.28):continue
        if plate and v-.20<plate.limit(u-.20,u+.20):continue
        if any((u-a)**2+(v-b)**2<.395**2 for a,b in occupied):continue
        occupied.append((u,v))
        # Settle on a complete face, including the original carton dimensions.
        axis=rng.choice((0,1,1,2,2))
        size=(.253,.26,.29)
        b((u,v,.003+size[axis]/2),size,colour,
          (pi/2 if axis==1 else 0,pi/2 if axis==0 else 0,rng.uniform(-pi,pi)))
        return True
    return False

def market(damaged,shock=None,plate=None):
    rng=shock or room.Q
    occupied=[]
    for j in range(3):
        x=3.57+j*2.438
        for side in (-1,1):
            # The stock stream is identical before and after the event.
            # A second stream selects clusters, favouring upper shelves.
            focus=rng.uniform(1,11) if damaged else None
            spread=rng.uniform(2.2,5.8) if damaged else None
            strength=rng.uniform(.52,1.) if damaged else None
            for k in range(4):
                z=.352+k*.393
                with frame((x+side*.162,-2.821,0),rot=(0,0,pi/2*side)):
                    b((0,0,z),(4.115,.381,.054),'oak')
                for q in range(13):
                    colour=room.R.choice(room.bindings)
                    offset=(q-6)*.303
                    if damaged:
                        chance=strength*(.28+.25*k)*max(0,1-abs(q-focus)/spread)
                        if rng.random()<chance and _landing(rng,x,-2.821+side*offset,
                                                            side,z,occupied,plate,colour):
                            continue
                    with frame((x+side*.162,-2.821,0),rot=(0,0,pi/2*side)):
                        b((offset,0,z+.174),(.253,.26,.29),colour)
            with frame((x+side*.162,-2.821,0),rot=(0,0,pi/2*side)):
                for s in (-1,1):b((2.036*s,0,.794),(.051,.408,1.588),'walnut')

def exhibit(x,damaged):
    for j in (-1,0,1):
        room.art(x+2.122*j,.754,1.787,1.933,2.134)
        u=x+j*1.938
        y=-3.1-j*.67
        toppled=damaged and j==0
        with frame((u,y,.472 if toppled else 0),rot=(pi/2 if toppled else 0,0,.28*j)):
            b((0,0,.54),(.942,.942,1.08),'white')
        with frame((u,y-1.68 if toppled else y,.54 if toppled else 1.08),rot=(0,1.34 if toppled else 0,.42*j)):
            for k in range(9):
                b((0,0,.064+.121*k),(.66,.406,.129),'brass' if j else room.T,(0,0,.19*k))

def industrial(usage,damaged):
    for x in (-5.63,5.63):
        if usage=='garage':
            with frame((x,-2.897,0),rot=(0,0,pi/2)):
                streets.car(streets.AUTO[1 if x<0 else 4],0,damaged)
            for sign in (-1,1):
                b((x+sign*1.649,-2.74,1.32),(.264,.291,2.64),'#305779')
                b((x+sign*1.142,-2.74,.127),(1.12,.214,.204),'#ddab4c')
        elif usage=='stock':
            for j in range(3):
                for s in (-1,1):
                    annex.shelf(x+s*1.738,-4.72+2.359*j,room.R,damaged and j==0)
        else:
            for j in range(2):
                y=-1.38-j*3.031
                room.desk(x,y,5.724,1.121,.916)
                for k in (-1,0,1):
                    room.chair(x+1.897*k,y-.87,pi,damaged and k==j)
                    b((x+1.891*k,y,.99),(.641,.649,.151),'steel')
                    b((x+1.891*k,y+.211,1.305),(.49,.264,.557),room.T)
                    rod((x+1.891*k,y-.15,1.111),(x+1.891*k,y-.15,1.45),.119,'brass')
        annex.shelf(x,5.878,room.R,damaged)
        for j in range(3):
            with frame((x-1.839+j*1.85,2.144,0)):streets.boxes(307+j,damaged)

def rooms(usage,variant,damaged,wing=None,level_index=0,shock=None,lighting=True):
    i=PROGRAM[usage]
    upstairs=usage in ('flat','suite','office','exam')
    level=int(upstairs)
    room.I,room.L,room.D,room.alternate=i,level,damaged,bool(variant)
    room.T,room.A=room.colors[(i+variant*3)%8],room.accents[(i+variant*3)%8]
    room.R,room.Q=Random(761+i+variant*53),Random(357+i+variant*239)
    plate=wing.plates.get(level_index) if wing else None
    def effect(part):
        if wing:return stream(wing.m,part,level_index)
        if damaged:return Random(f'{usage}/{variant}/{shock}/{part}')
    if damaged:room.Q=effect('displacement')
    with group('Ceilings and partitions'):
        if lighting:room.fixtures(effect("lighting"))
        if usage in ('garage','work','stock'):
            industrial(usage,damaged)
            if damaged:room.earthquake()
            return
        for sign in (-1,1):
            room.divider(sign*5.488,.899,8.453,sign*2.244,room.ivory)
        b((-1.343,3.798,1.67),(.154,5.845,3.34),room.ivory)
        room.washroom()
    with group('Rear rooms'):
        room.rear()
        room.east_room()
    with group('West'):
        if usage in ('flat','suite'):room.bed(plate)
        elif usage=='school':classroom(-5.79,damaged,wing,level_index)
        elif usage=='office':room.office(-5.92,True)
        elif usage=='exam':room.clinic(-5.879)
        elif usage=='art':exhibit(-5.87,damaged)
        elif usage=='books':
            for j in range(3):room.shelving(-8.051+j*1.98,.404,1.927)
            for j in range(2):room.shelving(-7.979+j*1.98,-2.427,1.927)
            room.sofa(-3.536,-1.65,-pi/2,2.334)
            room.coffee(-4.778,-1.745)
        else:room.reception(effect("counter"))
    with group('East'):
        if usage in ('cafe','bakery','dining'):room.bistro(effect('seating'))
        elif usage=='market':market(damaged,effect('stock'),plate)
        elif usage=='school':classroom(5.77,damaged,wing,level_index)
        elif usage=='hall':
            for j in range(5):
                for k in range(6):room.chair(3.35+1.046*k,-1.05-j*1.112,pi,damaged and (j+k)%4==0)
            b((6.02,.531,1.835),(4.873,.143,2.037),'white')
        elif usage=='art':exhibit(5.97,damaged)
        elif usage=='plants':room.nursery()
        elif usage=='books':room.library()
        elif usage=='studio':room.studio()
        elif usage=='office':room.office(6.059)
        elif usage=='exam':room.clinic(6.059)
        else:room.lounge(plate)
    if damaged:
        with group('Displaced contents'):room.earthquake(plate)

def services(width,residential,damaged,clear=0):
    annex.annex(0 if residential else 1,1,damaged,width/2)
    gap=(width-20)*.5
    if gap>0:
        for s in (-1,1):
            b((s*(9.7145+gap/2),.899,1.67),(gap,.148,3.34),room.ivory)
            if s==clear:continue
            with frame((s*(width/2-.48),-2.83,0),rot=(0,0,-s*pi/2)):
                b((0,0,.702),(5.37,.321,.079),'oak')
                for j in (-1,1):
                    b((j*1.522,0,.326),(1.84,.23,.652),'steel')
                if gap>=2:
                    room.sofa(0,-.819,0,3.28,'#935c42' if residential else '#4b6b73')

def equipment(i,damaged):
    with frame((0,10,0)):roofs.stair_house(i)
    for j in range(2):
        roofs.rooftop_unit(-7.11+4.07*j,13.26,pi/2,damaged and j==1)
    for j in range(2):
        roofs.line([(-7.04,11.93+j*.395,.167),(1.76,11.93+j*.395,.167),(1.76,11.93+j*.395,.005)],.111,roofs.METAL)
    if i==0:
        with frame((2.1,14.63,0)):roofs.timber_tank(.78,damaged)

def fallout(m,l,wing):
    """Floor-specific debris around a failed bay, separate from shared rooms."""
    rng=stream(m,'scatter',l)
    shape=stream(m,"fragments",l)
    plate=wing.plates.get(l) if wing else None
    a,bay=wing.runs[l] if wing else (0,m.span(l)*.25)
    focus=m.hand*(m.span(l)/2-rng.uniform(a,bay))
    for _ in range(rng.randint(34,79) if wing else rng.randint(9,24)):
        x=rng.gauss(focus,1.49)
        y=rng.uniform(-6.68,-3.56)
        if abs(x)>m.span(l)/2-.29:continue
        if plate and y-.25<plate.limit(x-.23,x+.23):continue
        r=rng.uniform(.047,.24)
        quake.shard(x,y,.16*r,r*1.49,r,.33*r,rng.choice(('dust','oak','concrete','#939897')),
          shape,(.13,.12,rng.random()*pi))
    if not wing:
        # Retain at least one resting chip even on a narrow shop floor.
        b((focus,-5.38,.04),(.19,.23,.071),'dust')
    else:
        # If the entire patch has torn away, use the surviving slab behind
        # the break. The front portion can be open as far back as y=-3.86.
        b((focus,-3.46,.033),(.14,.086,.057),'concrete',(.02,.07,rng.random()*pi))

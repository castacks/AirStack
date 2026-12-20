"""Seeded windthrow, crown stripping and grounded windfall in streets and yards."""
from collections import defaultdict
from math import cos, floor, pi, sin
from random import Random

import bpy
from mathutils import Matrix, Vector
import numpy as np

import geo
import hazards
import wind_canopy
from vehicles import FLEET


def _profile(collection):
    """Sample the outer branches of the actual shared tree, once per design."""
    mesh = next(o.data for o in collection.objects if o.type=='MESH')
    xyz = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get('co',xyz.ravel())
    xyz = xyz[xyz[:,2] > .87]  # Exclude naturally buried roots.
    x,y,z = xyz.T
    sector = np.floor(16*np.arctan2(y,x)/pi).astype(int)
    key = sector+16+32*np.floor(z*3).astype(int)
    # Retain the outer tip and steepest downward branch in each sector.
    r = np.hypot(x,y)
    keep = np.zeros(len(x),dtype=bool)
    for metric in (r,r/z):
        maximum = np.zeros(key.max()+1)
        np.maximum.at(maximum,key,metric)
        keep |= metric==maximum[key]
    keep[z.argmax()] = True
    return xyz[keep]


def _obstacles(plan,objects):
    """Index protected footprints by neighbourhood, including private yards."""
    grid = defaultdict(list)
    def add(x,y,a,b,angle=0.,height=100.):
        item = x,y,cos(angle),sin(angle),a,b,height
        r = np.hypot(a,b)+13
        for i in range(floor((x-r)/24),floor((x+r)/24)+1):
            for j in range(floor((y-r)/24),floor((y+r)/24)+1):
                grid[i,j].append(item)
    for block in plan.get('blocks',()):
        if block['park']:add(block['x'],block['y'],30,30)
    for b in plan['buildings']:
        x,y,_ = b['origin']
        a = b['yaw']
        if 'lot' not in b:
            add(x-5*sin(a),y+5*cos(a),b['width']/2,12,a)
            continue
        half = b['lot']['d']/2
        add(x-half*sin(a),y+half*cos(a),b['lot']['w']/2,half,a)
    for x,y,w,d,_ in plan.get('parks',()):add(x,y,w/2,d/2)
    for ob in objects:
        x,y,z = ob.location
        if ob.instance_collection and ob.instance_collection.name.startswith("Shared ('tree',"):
            add(x,y,.22,.22)
            continue
        if ob.instance_collection and "('block'," in ob.instance_collection.name:
            for child in ob.instance_collection.objects:
                if child.instance_collection and child.instance_collection.name.startswith("Shared ('tree',"):
                    i,j,k = (ob.matrix_basis @ child.matrix_basis).translation
                    add(i,j,.22,.22)
        if ob.get('target_kind')=='car' or ob.get('curb_vehicle'):
            v = FLEET[ob['model']]
            add(x,y,v.length/2+.18,v.width/2+.18,ob.rotation_euler.z,z+v.height+.25)
        elif ob.instance_collection and ob.instance_collection.name.startswith(("Shared ('lamp',","Shared ('power_pole',")):
            add(x,y,.38,.38)
        elif ob.get('fixture') and ob['fixture']!='drain':
            add(x,y,.65,.65,0,z+2.9)
    return grid


def _yard(b,parent):
    """Protect the house, parking spaces and perimeter of its level platform."""
    from wind import bounds
    x,y,z = b['origin']
    c,s = cos(b['yaw']),sin(b['yaw'])
    near = []
    def stop(i,j,w,d):
        near.append((x+c*i-s*j,y+s*i+c*j,c,s,w,d,100.))
    a,h,f,t = bounds(b)
    stop((a+h)*.5,(f+t)*.5,(h-a)*.5+.36,(t-f)*.5+.42)
    width,depth = b['lot']['w']/2,b['lot']['d']
    for side in (-1,1):
        stop(side*(width+6),depth/2,6.2,depth/2+12)
        stop(0,depth/2+side*(depth/2+6),width,6.2)
    for ob in parent.instance_collection.objects:
        if not ob.instance_collection:continue
        if "('car'," in ob.instance_collection.name:
            stop(*ob.location.xy,1.25,2.75)
        elif "('tree'," in ob.instance_collection.name:
            stop(*ob.location.xy,.19,.19)
        elif 'pool_style' in ob:
            stop(*ob.location.xy,3.,4. if ob['pool_recess'] else 3.2)
        elif "('_garden_shed'," in ob.instance_collection.name:
            stop(*ob.location.xy,1.82,1.55)
    return near


def _ground(plan,parent,surface,road,lot):
    """Vectorized support heights on the same datum as the street meshes."""
    if lot:
        grade=getattr(surface,'fronts',{}).get(lot['id'])
        if grade:return lambda a,b:grade.world(a,b)+.012
        return lambda a,b:np.full_like(a,lot['origin'][2]+.012)
    if plan['locality']=='urban':
        if not parent:return None
        cx,cy = parent.location.xy
        def urban(a,b):
            curb = np.maximum(abs(a-cx),abs(b-cy))>34
            return (surface.sample(a,b) if surface else 0)+np.where(curb,-.15,0.)
        return urban
    soil=surface.ground if surface else plan['_flat_ground']
    if not road:return soil.sample
    def suburban(a,b):
        distance = np.full_like(a,np.inf)
        for (i,j),(k,l) in zip(road['pts'],road['pts'][1:]):
            dx,dy=k-i,l-j
            r=np.clip(((a-i)*dx+(b-j)*dy)/max(dx*dx+dy*dy,.0001),0,1)
            distance = np.minimum(distance,np.hypot(a-i-dx*r,b-j-dy*r))
        gap = distance-road['width']/2
        grade = surface.street.sample(a,b) if surface else 0
        level = np.where(gap<0,-.118+.000026*(road['id']%59),np.where(gap<1.42,.004,.013))
        # A sidewalk slab ends 3.05 metres outside the curb.
        return np.where(gap<=3.05,grade+level,soil.sample(a,b))
    return suburban


def _clear(plan,near,x,y,z,margin):
    good = (abs(x)<plan['width']/2-margin)&(abs(y)<plan['depth']/2-margin)
    for ox,oy,c,s,w,d,top in near:
        dx,dy = x-ox,y-oy
        good &= (abs(c*dx+s*dy)>w+margin)|(abs(c*dy-s*dx)>d+margin)|(z>top)
    return good


def _tip(base,pivot,plan,ground,profile,near,direction,fall):
    """Rotate around the roots or the torn hinge to first crown contact."""
    x,y,z = base @ pivot
    u,v = cos(direction),sin(direction)
    world = (profile-np.array(pivot)) @ np.array(base.to_3x3()).T
    X,Y,h = world.T
    f,t = u*X+v*Y,u*Y-v*X
    length = np.maximum(np.hypot(f,h),.0001)
    # The grade at an elevated split's impact can differ substantially
    # from the grade at its origin. Refine the angle at the landing point.
    F = length
    for _ in range(2):
        floor_z = ground(x+u*F-v*t,y+v*F+u*t)
        theta = np.arctan2(h,f)-np.arcsin(np.clip((floor_z-z+.027)/length,-1,1))
        # The seam around an elevated hinge never reaches the pavement.
        theta[length<z-floor_z-.027] = pi
        tilt = min(float(theta.min()),fall)
        if tilt<.07:return
        F=f*cos(tilt)+h*sin(tilt)
    for angle in (tilt/2,tilt):
        F = f*cos(angle)+h*sin(angle)
        Z = z+h*cos(angle)-f*sin(angle)
        A,B = x+u*F-v*t,y+v*F+u*t
        if not _clear(plan,near,A,B,Z,.14).all():return
        if np.any(Z<ground(A,B)-.065):return
    return tilt


def _rotate(ob,angle,tilt,strength,pivot):
    m = ob.matrix_basis
    turn = Matrix.Rotation(tilt,4,(-sin(angle),cos(angle),0)) @ m
    turn.translation += (m @ pivot)-(turn @ pivot)
    ob.matrix_basis = turn
    ob['wind_deflection_rad'] = tilt
    ob['wind_strength'] = strength


def _scatter(plan,near,ground,base,direction,rng,stage,limbs,species):
    """Drop material from each damaged tree in a small number of gust trails."""
    from botany import Crown,PALETTES
    x,y,z = base.translation
    u,v = cos(direction),sin(direction)
    scale = base.to_scale().x
    length = scale*(1.55+stage*1.25)
    scatter = []
    # Position a few families of leaves together, with longer reach downwind.
    n = rng.randint(1,3)+stage*2
    for _ in range(n):
        f,t = rng.uniform(-.85,length),rng.gauss(0,1.15*scale)
        for _ in range(rng.randint(3,6)+stage*4):
            a,b = f+rng.gauss(0,.6),t+rng.gauss(0,.22)
            scatter.append((x+u*a-v*b,y+v*a+u*b))
    # Each large branch corresponds to a removed scaffold in the source.
    # Short twigs are shed alongside the stripped sprays.
    branches = []
    twigs = [(rng.uniform(.31,.71),.011) for _ in range(stage)]
    for size,radius in list(limbs[:stage])+twigs:
        h = rng.uniform(.18,length)
        t = rng.uniform(-1.31,1.31)*scale
        a = direction+rng.uniform(-1.02,1.02)
        dx,dy = cos(a),sin(a)
        p,q = x+u*h-v*t,y+v*h+u*t
        span = size*scale
        side = rng.choice((-1,1))
        bend = rng.uniform(-.12,.12)
        branches.append((len(scatter),radius*scale))
        for f,g in ((0,0),(.44,bend),(.74,bend*.6),(1,0),(.74,side*.31),(.87,-side*.16)):
            scatter.append((p+span*(f*dx-g*dy),q+span*(f*dy+g*dx)))
    X,Y = np.array(scatter).T
    Z = ground(X,Y)
    ok = _clear(plan,near,X,Y,Z,.13)
    litter = Crown(rng.randrange(1<<31),PALETTES[species%5])
    bark = 'silver bark' if species in (1,6) else 'furrowed bark'
    slim = species%5==3
    for j in range(branches[0][0]):
        if not ok[j]:continue
        p = Vector((X[j],Y[j],Z[j]+.017))
        a = direction+rng.uniform(-pi,pi)
        l = rng.uniform(.087,.192)
        width = l*(rng.uniform(.16,.24) if slim else rng.uniform(.37,.58))
        litter.leaf(p,a,l,width,rng.uniform(.08,.22),rng.randrange(4))
    dropped=0
    for i,r in branches:
        if not ok[i:i+6].all():continue
        # Do not bridge a curb or retaining edge with a floating limb.
        if np.ptp(Z[i:i+6])>.16:continue
        pts = [Vector((X[i+j],Y[i+j],Z[i+j]+.008+r*f))
               for j,f in enumerate((1,.84,.56,.32,.35,.26))]
        for j,k in ((0,1),(1,2),(2,3),(1,4),(2,5)):
            a,b = pts[j],pts[k]
            radius=r*(1,.73,.46,.45,.28)[k-1]
            geo.rod(a,b,radius,bark if r>.03 else 'twig',6,radius*.46)
        if r>.024:
            geo.rod(pts[0],pts[0]+(pts[0]-pts[1]).normalized()*.023,r,wind_canopy.SAPWOOD,7,r*.89)
            for j,k in ((2,3),(1,4),(2,5)):
                for _ in range(6):
                    p=pts[j].lerp(pts[k],rng.uniform(.25,1))
                    litter.leaf(p,rng.uniform(-pi,pi),.13,.027 if slim else .069,rng.uniform(.15,.74),rng.randrange(4))
            dropped+=1
    if litter.verts:litter.emit()
    return dropped


def apply(plan,surface):
    """Damage each tree in world space, sharing variants across the nursery."""
    event = plan['disaster']
    if not plan['level'] or event not in ('hurricane','tornado'):return
    scene = bpy.context.scene
    if 'wind_trees' in scene:return scene['wind_trees'],scene['wind_signs']
    objects = list(scene.objects)
    obstacles = _obstacles(plan,objects)
    roads = {'Road '+str(r['id']):r for r in plan['roads'] if 'pts' in r}
    lots = {b['id']:b for b in plan['buildings'] if b.get('lot')}
    cache,profiles = {},{}
    trees = signs = snapped = down = branches = 0
    geo.start('Windfall')
    wind_canopy.sapwood()
    def gust(x,y):
        h = hazards.wind_at(plan,x,y)
        rng = Random(f"{event}/gust/{plan['seed']}/{x:.3f}/{y:.3f}")
        return h['wind'],h['direction'],rng
    for ob in objects:
        if not ob.instance_collection:continue
        name = ob.instance_collection.name
        if ob.get('fixture') in ('sign','stop') and not ob.get('impact_grade'):
            w,a,rng = gust(ob.location.x,ob.location.y)
            if w>rng.uniform(.48,.96):
                _rotate(ob,a+rng.uniform(-.13,.13),rng.uniform(.16,.84)*w,w,Vector())
                signs+=1
            continue
        lot = lots.get(ob.get('id'))
        park = "('park'," in name
        if lot or park or "('block'," in name:
            parent = ob
            candidates = list(ob.instance_collection.objects)
        elif name.startswith("Shared ('tree',"):
            parent = None
            candidates = [ob]
        else:continue
        new = yard = None
        for tree in candidates:
            part = tree.instance_collection
            if not part or not part.name.startswith("Shared ('tree',"):continue
            base = parent.matrix_basis @ tree.matrix_basis if parent else tree.matrix_basis.copy()
            x,y,z = base.translation
            w,a,rng = gust(x,y)
            # Persistent differences within stands, independent of assembly order.
            vulnerability = rng.uniform(-.105,.105)
            pressure = w+vulnerability
            if pressure<.32:continue
            stage = 1+int(pressure>.475)+int(pressure>.675)
            if event=='tornado' and w>.84 and pressure>.9:stage=4
            design = part.name.split(')')[0]
            road = roads.get(tree.users_collection[0].name)
            ground = None if park else _ground(plan,parent,surface,road,lot)
            if lot:
                if yard is None:yard=_yard(lot,parent)
                nearby = yard
            else:nearby=obstacles[floor(x/24),floor(y/24)]
            near=[p for p in nearby if (abs(p[0]-x)>.002 or abs(p[1]-y)>.002)
                  and abs(p[0]-x)<p[4]+p[5]+13 and abs(p[1]-y)<p[4]+p[5]+13]
            a += rng.uniform(-.18,.18)
            snap = rng.random()<.61 and pressure>.675
            fall = 1.60 if pressure>rng.uniform(.56,.79) else rng.uniform(.15,.53)
            delta = rng.choice((-1,1))*.31
            tilt = None
            for split in ((True,False) if snap and ground else (False,)):
                key = design,stage,split
                if key not in cache:
                    cache[key]=wind_canopy.variant(part,stage,f"wind/{plan['seed']}/{design}",split)
                crown,stump,pivot,limbs = cache[key]
                if split and not stump:continue
                pivot = pivot or Vector()
                if pressure<.44 or not ground:break
                if key not in profiles:profiles[key]=_profile(crown)
                limit = 2.65 if split else fall
                choices=[(a,limit),(a+delta,limit),(a-delta,limit)]
                if not split:choices.append((a,.14))
                for angle,limit in choices:
                    tilt = _tip(base,pivot,plan,ground,profiles[key],near,angle,limit)
                    if tilt:
                        a=angle
                        break
                if tilt:break
            if parent:
                if new is None:
                    new = parent.instance_collection.copy()
                    parent.instance_collection = new
                clone = tree.copy()
                new.objects.unlink(tree)
                new.objects.link(clone)
                tree = clone
            if stump:
                rooted=tree.copy()
                rooted.instance_collection=stump
                rooted['wind_stump']=True
                (new if parent else tree.users_collection[0]).objects.link(rooted)
                snapped+=1
            tree.instance_collection=crown
            tree['wind_strength']=w
            tree['wind_leaf_loss']=crown.get('leaf_loss',0.)
            if tilt:
                _rotate(tree,a-(parent.rotation_euler.z if parent else 0),tilt,w,pivot)
                if tilt>.82:down+=1
            if ground and crown!=part:
                with geo.group('Broken branches and leaves'):
                    species = int(design.rsplit(',',1)[1])
                    branches += _scatter(plan,near,ground,base,a,rng,stage,limbs,species)
            trees+=1
            if trees%64==0:geo.flush()
    geo.flush()
    scene['wind_trees'],scene['wind_signs'] = trees,signs
    scene['wind_snapped_trees'],scene['wind_down_trees']=snapped,down
    scene['wind_branches']=branches
    return trees,signs

"""Seeded vegetation scorch from actual fire openings and burned footprints."""
from collections import defaultdict
from math import atan2, cos, floor, hypot, sin, tau
from random import Random

import bpy
import numpy as np

import botany
import geo
from fire_spread import footprint
import fire_ground


def _parcel_fuel(front,site,asset):
    """Add only the fuel and breaks present in this instance of the yard."""
    if asset is None or 'lot' not in site:return
    import suburb_fences
    x,y,_=site['origin']
    c,s=cos(site['yaw']),sin(site['yaw'])
    for ob in asset.objects:
        if not ob.instance_collection:continue
        if ob.get('yard_fence'):
            posts,_=suburb_fences.yard_route(site['lot'])
            for (a,b),(u,v) in zip(posts,posts[1:]):
                length=hypot(u-a,v-b)
                if length<.001:continue
                X,Y=(a+u)/2,(b+v)/2
                dx,dy=(u-a)/length,(v-b)/length
                front.fuels.add(x+c*X-s*Y,y+s*X+c*Y,c*dx-s*dy,s*dx+c*dy,
                                .5*length+.21,.69,1.36)
            continue
        name=ob.instance_collection.name
        if name.startswith(_PLANTS):
            r=max(.65,min(1.65,ob.scale.x*1.5))
            fuel=1.13
        elif name.startswith("Shared ('_pool',"):
            r,fuel=2.56,0.
        elif name.startswith("Shared ('_garden_shed',"):
            r,fuel=1.64,1.3
        elif name.startswith("Shared ('_kitchen_garden',"):
            r,fuel=1.47,1.08
        else:continue
        a,b=ob.location[:2]
        w,d=(3.,4.) if ob.get('pool_recess') else (r,r)
        front.fuels.add(x+c*a-s*b,y+s*a+c*b,c,s,w,d,fuel)


def _region_emitters(site,part):
    """Emit at each damaged bay, never across the intact span between bays."""
    x,y,z=site['origin']
    c,s=cos(site['yaw']),sin(site['yaw'])
    angle=site['fire_damage']['direction']
    # Include the real panel width when glazing measurements are available.
    # The position is local to the building, as are the panel normals.
    panes=part.get('fire_failed_glazing',())
    widths={tuple(panes[i:i+3]):panes[i+5] for i in range(0,len(panes),7)}
    rows=part.get('fire_region_sources',())
    records={tuple(rows[i:i+7]) for i in range(0,len(rows),7)}
    for a,b,h,nx,ny,power,vent in sorted(records):
        norm=hypot(nx,ny)
        if norm<.001 or power<=0.:continue
        X,Y=x+c*a-s*b,y+s*a+c*b
        u,v=(c*nx-s*ny)/norm,(s*nx+c*ny)/norm
        half=max(.18,.5*widths.get((a,b,h),1.56)) if vent else .48
        # Soot without an opening can warm nearby planting. It cannot
        # project ash downwind or light a separate patch of surface fuel.
        power=min(1.,power)*(1. if vent else .38)
        source=X,Y,z+h,u,v,0.,half,power,cos(angle),sin(angle),site['id']
        yield source,vent


def _sources(plan):
    """Index oriented vent strips, burned foundations and shielding walls."""
    cells = defaultdict(lambda: ([],[]))
    assets = {o['id']:o.instance_collection for o in bpy.context.scene.objects
              if o.get('id') and o.instance_collection}
    front=fire_ground.prepare(plan)
    emitters=[]
    def register(source,vent):
        if not front.ready and vent:emitters.append(source)
        x,y,_,_,_,w,d=source[:7]
        radius=hypot(w,d)+25
        for i in range(floor((x-radius)/24),floor((x+radius)/24)+1):
            for j in range(floor((y-radius)/24),floor((y+radius)/24)+1):
                cells[i,j][0].append(source)
    for b in sorted(plan['buildings'],key=lambda b:b['id']):
        fire = b.get('fire_damage')
        x0,y0,z0 = b['origin']
        cx,cy,((u,v),_), (w,d) = footprint(b)
        uid = b['id']
        if not front.ready:_parcel_fuel(front,b,assets.get(uid))
        loss = fire and fire.get('burnout')
        if not loss:
            # Screen direct heat reaching across an intervening property.
            item = uid,cx,cy,u,v,w,d,z0+b['height']
            radius = hypot(w,d)+25
            for i in range(floor((cx-radius)/24),floor((cx+radius)/24)+1):
                for j in range(floor((cy-radius)/24),floor((cy+radius)/24)+1):
                    cells[i,j][1].append(item)
        if not fire:continue
        power,angle = fire['strength'],fire['direction']
        part = assets.get(uid)
        if loss:
            # A burned-out timber house radiates from its entire envelope.
            x,y,z = cx,cy,z0+2.15
        elif fire.get('region_model')==1:
            if part is not None:
                for source,vent in _region_emitters(b,part):register(source,vent)
            continue
        else:
            opening = (part.get('fire_vent') or part.get('fire_focus')) if part is not None else None
            if part is not None and opening is None:continue
            px,py,h = opening if opening is not None else (*fire['local_focus'][:2],3.)
            x,y,z = x0+px*u-py*v,y0+px*v+py*u,z0+h
            normal = part.get('fire_normal') if part is not None else None
            nx,ny = normal or fire.get('normal',(0,-1))
            u,v = nx*u-ny*v,nx*v+ny*u
            # Use the measured span of the failed panes on this same facade.
            apertures = part.get('fire_openings',()) if part is not None else ()
            offsets = [0.]
            for i in range(0,len(apertures),3):
                dx,dy = apertures[i]-px,apertures[i+1]-py
                if abs(nx*dx+ny*dy)<.84:
                    offsets.append(nx*dy-ny*dx)
            mid = .5*(min(offsets)+max(offsets))
            x,y = x-mid*v,y+mid*u
            w,d = 0.,.78+.5*(max(offsets)-min(offsets))
        source = x,y,z,u,v,w,d,power,cos(angle),sin(angle),uid
        register(source,loss or part is None or part.get('fire_vent'))
    front.ignite(emitters)
    cells['front'] = front
    return cells


def _blocked(walls,uid,x,y,h,dx,dy,z):
    """Clip the ray to the closest opening against other oriented footprints."""
    for owner,X,Y,c,s,w,d,top in walls:
        if owner==uid or min(z,h)>top:continue
        a,b = x-X,y-Y
        lo,hi = .001,.999
        for point,delta,r in ((c*a+s*b,c*dx+s*dy,w),(c*b-s*a,c*dy-s*dx,d)):
            if abs(delta)<1.e-6:
                if abs(point)>r:break
                continue
            p,q = (point-r)/delta,(point+r)/delta
            lo,hi = max(lo,min(p,q)),min(hi,max(p,q))
            if lo>=hi:break
        else:
            if h+(z-h)*(hi if z<h else lo)<top:return True
    return False


def pool_ash(cells,x,y):
    """Light deposition downwind of a measured active opening or burned footprint."""
    sources,_=cells.get((floor(x/24),floor(y/24)),((),()))
    best=None
    for X,Y,Z,c,s,w,d,power,u,v,uid in sources:
        if power<.41:continue
        dx,dy=x-X,y-Y
        run,side=dx*u+dy*v,abs(dy*u-dx*v)
        radius=hypot(w,d) if w else min(3.,d)
        reach=radius+22.*power
        if not 0.<run<reach or side>radius+.30*run:continue
        score=power*(1.-run/reach)*(1.-side/(radius+.30*run))
        if score>.09 and (not best or (score,uid)>best[:2]):
            best=score,uid,atan2(v,u)
    return best[1:] if best else None


def _incident(cells,x,y,h,ground=False):
    sources,walls = cells.get((floor(x/24),floor(y/24)),((),()))
    front = fire_ground.exposure(cells['front'],x,y,h)
    best = None
    second = 0.
    for X,Y,Z,c,s,w,d,power,u,v,uid in sources:
        a,b = x-X,y-Y
        f,l = a*c+b*s,b*c-a*s
        if not w and f<-.45:continue
        f,l = f-max(-w,min(w,f)),l-max(-d,min(d,l))
        dx,dy = f*c-l*s,l*c+f*s
        along = (dx*u+dy*v)/max(.1,hypot(dx,dy))
        reach = (8.+power*(11.+5.*along) if w else 2.6+power*(10.5+5.*along))
        dist = hypot(dx,dy,(h-Z)*(.39 if w else .77))
        if dist>=reach:continue
        heat = power*(1.-.91*dist/reach)
        if uid in cells['front'].regional:
            # Seen almost edge-on, the aperture presents less hot area.
            outward=max(.35,f)
            heat*=.35+.65*outward/hypot(outward,l)
            # A nearby crown can be level with a hot bay while the lawn
            # below is shielded from the same upward venting flame.
            if Z-h>3.:heat/=1.+.09*(Z-h-3.)
        if heat<.13 or _blocked(walls,uid,x,y,h,dx,dy,Z):continue
        # A building contributes its strongest local source once. Only a
        # different building may add the secondary exposure below.
        if best and uid==best[1]:
            if heat>best[0]:best=heat,uid,atan2(-dy,-dx)
        elif not best or (heat,uid)>best[:2]:
            if best:second=best[0]
            best=heat,uid,atan2(-dy,-dx)
        else:second=max(second,heat)
    if not best:return front
    heat=best[0]+.21*second
    if ground:
        # The same radiation dries an irrigated lawn less than dry grass.
        # Impervious surfaces keep their own weaker ash-only material.
        fuel=cells['front'].fuels.sample(x,y)
        if fuel:heat*=min(1.,.56+.55*fuel)
    if front and front[0]>heat:return front
    return heat,best[1],best[2]


def _exposure(cells,matrix,seed,tree=True):
    x,y,z = matrix.translation
    h = z+(3.65 if tree else .42)*matrix.to_scale().z
    exposure = _incident(cells,x,y,h)
    if tree:
        # Ground fire can char the trunk even below an otherwise green crown.
        foot = _incident(cells,x,y,z+.24)
        if foot and (not exposure or .86*foot[0]>exposure[0]):
            exposure = (.86*foot[0],*foot[1:])
    if not exposure:return
    heat,uid,facing = exposure
    rng = Random(f'fire/tree/{seed}/{x:.3f}/{y:.3f}')
    heat *= rng.uniform(.82,1.15) if tree else rng.uniform(1.,1.23)
    if heat<.235:return
    # Keep a bounded set of nursery prototypes across large neighbourhoods.
    local = facing-matrix.to_euler().z
    return uid,heat,round(local*6/tau)%6


def _mesh(source,sector,stage,seed,herb=False):
    """Brown the exposed crown and consume whole leaf blades in hot patches."""
    xyz = np.empty((len(source.vertices),3),'f')
    indices = np.empty(len(source.loops),'i')
    starts = np.empty(len(source.polygons),'i')
    slots = np.empty_like(starts)
    source.vertices.foreach_get('co',xyz.ravel())
    source.loops.foreach_get('vertex_index',indices)
    source.polygons.foreach_get('loop_start',starts)
    source.polygons.foreach_get('material_index',slots)
    sizes = np.diff(starts,append=len(indices))
    x,y,z = (np.add.reduceat(xyz[indices],starts,axis=0)/sizes[:,None]).T
    wood = np.array([m.get('plant_part')=='wood' for m in source.materials])[slots]
    leaf = np.array([m.get('plant_part')=='leaf' for m in source.materials])[slots]
    # Adjacent leaves on the same limb share most of the heat and shielding.
    a = sector*tau/6
    rng = Random(seed)
    phase,shift = rng.uniform(0,tau),rng.uniform(0,tau)
    facing = x*cos(a)+y*sin(a)
    mottling = .098*np.sin(2.1*x+1.51*y+phase)*np.cos(1.96*z+shift)+.052*np.sin(5.2*y+1.7*z)
    # Camp Fire surveys show fire-consumed understory and surviving high
    # crowns. Keep mixed green and russet sprays on less exposed limbs.
    base = (.315,.51,.72,.965)[stage]
    heat = base+(.173 if stage<3 else .064)*facing-.037*(z-3.)+mottling
    if herb:
        # Low edging and flower beds dry out and burn down in place.
        leaf[:] = True
        xyz[:,2] *= (.88,.66,.30,.14)[stage]
    # Crown.leaf emits two consecutive folded faces per blade.
    blades = np.flatnonzero(leaf)
    if not herb and len(blades)%2==0:heat[blades[1::2]]=heat[blades[::2]]
    botany.weather('furrowed bark scorched','#1d1813','#523d2c',4,38,.021,.94,(1,1,.21))
    botany.weather('furrowed bark char','#0d0c0c','#312b28',3.7,45,.041,.98,(1.3,1.3,.18))
    burnt = [botany.leaf_finish(c) for c in ('#a97942','#764128','#433123')]
    burnt.extend(('furrowed bark scorched','furrowed bark char'))
    n = len(source.materials)
    slots[leaf & (heat>.36)] = n
    slots[leaf & (heat>.49)] = n+1
    slots[leaf & (heat>.61)] = n+2
    # A lightly scorched crown does not imply a ring of basal trunk char.
    basal = .19 if stage==0 else .24
    bark = heat+basal*np.clip((1.8-z)/1.8,0,1)
    slots[wood & (bark>.50)] = n+3
    slots[wood & (bark>.70)] = n+4
    if herb:slots[heat>.705] = n+4
    # Remove consumed blades completely, preserving twigs and exposed limbs.
    keep = np.ones(len(slots),bool) if herb else ~(leaf & (heat>.744))
    loops = indices[np.repeat(keep,sizes)]
    used = np.zeros(len(xyz),bool)
    used[loops] = True
    verts = np.cumsum(used,dtype=np.int32)-1
    mesh = bpy.data.meshes.new('Heat damaged crown')
    mesh.vertices.add(int(used.sum()))
    mesh.vertices.foreach_set('co',xyz[used].ravel())
    mesh.loops.add(len(loops))
    mesh.loops.foreach_set('vertex_index',verts[loops])
    mesh.polygons.add(int(keep.sum()))
    offsets = np.cumsum(sizes[keep],dtype=np.int32)-sizes[keep].astype('i')
    mesh.polygons.foreach_set('loop_start',offsets)
    for material in source.materials:mesh.materials.append(material)
    for key in burnt:mesh.materials.append(geo.getmat(key))
    mesh.polygons.foreach_set('material_index',slots[keep])
    mesh.update(calc_edges=True)
    mesh['fire_leaf_loss'] = float(np.count_nonzero(~keep)/max(1,len(blades)))
    return mesh


def grass(plan):
    """Apply world-space exposure to finished turf after pavement shading."""
    if not plan.get('fire_spread'):return
    import fire_grass
    fire_grass.apply(plan,_sources(plan),_incident)


_PLANTS = ("Shared ('tree',","Shared ('bush',","Shared ('understory',","Shared ('shrub',")
_HERBS = ("Shared ('grass edging',","Shared ('flowers',","Shared ('grass',")


def apply(plan,surface):
    """Run after terrain fitting. Only replace exposed plants, never their library sources."""
    if plan['disaster']!='fire' or not plan['level']:return
    scene = bpy.context.scene
    if 'fire_trees' in scene:return scene['fire_trees']
    cells = _sources(plan)
    cache = {}
    total = low = charred = 0
    for owner in list(scene.objects):
        part = owner.instance_collection
        if not part:continue
        direct = part.name.startswith(_PLANTS+_HERBS)
        if not direct and not (owner.get('asset_key') or "('block'," in part.name or "('park'," in part.name):continue
        fresh = None
        for plant in [owner] if direct else list(part.objects):
            library = plant.instance_collection
            if not library or not library.name.startswith(_PLANTS+_HERBS):continue
            tree = library.name.startswith(_PLANTS[0])
            herb = library.name.startswith(_HERBS)
            matrix = plant.matrix_basis if direct else owner.matrix_basis @ plant.matrix_basis
            damage = _exposure(cells,matrix,plan['seed'],tree)
            if not damage:continue
            uid,heat,sector = damage
            stage = int(heat>.415)+int(heat>.615)+int(heat>.81)
            if stage==3:sector=0
            elif stage==2:sector=2*(sector//2)
            design = library.name.split(')')[0]
            key = design,sector,stage
            if key not in cache:
                variant = bpy.data.collections.new('Singed crown' if tree else 'Burned planting')
                for obj in library.objects:
                    clone = obj.copy()
                    if obj.type=='MESH':
                        clone.data = _mesh(obj.data,sector,stage,f"canopy/{plan['seed']}/{design}",herb)
                        variant['fire_leaf_loss']=clone.data['fire_leaf_loss']
                    variant.objects.link(clone)
                cache[key]=variant
            if not direct:
                if fresh is None:
                    fresh = part.copy()
                    owner.instance_collection = fresh
                clone = plant.copy()
                fresh.objects.unlink(plant)
                fresh.objects.link(clone)
                plant = clone
            plant.instance_collection = cache[key]
            plant['fire_source'] = uid
            plant['fire_heat'] = heat
            if tree:
                total+=1
                if stage>=2:charred+=1
            else:low+=1
    scene['fire_trees']=total
    scene['fire_charred_trees']=charred
    scene['fire_plantings']=low
    return total

"""Attached houses and walk-up apartment courts, in lot coordinates (street at -Y)."""
from math import pi, atan, hypot
from random import Random

import finishes
import impact
import residential_failure
import geo
import roofs
import botany
import fronts
import interiors
import landscape as land
import quake
import streets
from geo import box, frame, poly, rod

PITCH = 3.10
FLOOR = .44
TRIM = '#e2dece'
IRON = '#32383a'
SLATE = '#455159'
DOORS = ('#263f44', '#8c442e', '#304260', '#516041', '#713937', '#564a41')
SIDING = ('#adaca0', '#899696', '#ccc3a6', '#e0d8bd', '#a0a494', '#9097a3')


def drives(kind, seed, w):
    """One shared rear lot access, 4.3 m wide at row houses or 6 m at flats."""
    sign = Random(f'access/{seed}').choice((-1, 1))
    return [sign * (w / 2 - (2.75 if kind == 'terrace' else 3.6))]


def _sofa(sofa,accent,damaged,motion):
    with frame((.28, 3.58, 0), (0, 0, motion.uniform(-.28,.26) if damaged else 0)):
        interiors.padded((0, 0, .31), (2.23, .87, .39), sofa)
        interiors.padded((0, .35, .68), (2.21, .22, .73), sofa)
        for s in (-1, 1):
            interiors.padded((s*1.04, 0, .61), (.18, .84, .39), sofa)
            interiors.padded((s*.71, .08, .71), (.43, .16, .45), accent, (-.21, -.33*s, 0))
            for t in (-1, 1):
                box((s*.9, t*.29, .07), (.09, .09, .14), 'walnut')


def _coffee(table,tilt,yaw):
    with frame(table,(tilt,0,yaw)):
        rod((0, 0, 0), (0, 0, .42), .21, 'walnut', 12)
        rod((0, 0, .42), (0, 0, .48), .456, 'oak', 18)


def _room(index, damaged, pose=None):
    """Reusable furnished front room, including the part seen through a breach."""
    rng = Random(index + 217)
    accent = rng.choice(interiors.colors)
    sofa = rng.choice(('upholstery', '#8e6d52', '#aca087', '#586c76'))
    motion = Random(f'room-motion/{index}/{pose}')
    _sofa(sofa,accent,damaged,motion)
    box((.33, 2.43, .009), (2.96, 1.83, .015), '#96755c' if index % 2 else '#c7b391')
    table=(.42,2.1,.025)
    tilt=yaw=0.
    if damaged:
        # A turned pedestal table comes to rest against the foot and the
        # rim together. A table sliding across the rug may stay upright.
        topple=(pose if pose is not None else index)%2
        tilt=atan(.48/(.456-.21)) if topple else 0.
        yaw=motion.uniform(-1.22,1.22)
        z=.025+(.21*.48/hypot(.48,.456-.21) if topple else 0.)
        table=(motion.uniform(-.32,.88),motion.uniform(1.89,2.19),z)
    _coffee(table,tilt,yaw)
    box((.41, 4.92, 1.45), (3.5, .12, 2.9), 'plaster')
    turn=motion.uniform(-1.07,1.07) if damaged else 0
    from math import sin,cos
    bottom=.625*abs(sin(turn))+.4*cos(turn)+.014
    with frame((.3, 4.82, bottom if damaged else 1.71), (0,turn,0)):
        box((0, 0, 0), (1.25, .063, .8), 'walnut')
        box((0, -.038, 0), (1.19, .016, .74), TRIM)
        box((0, -.051, 0), (1, .012, .55), accent)
    with frame((0, 2.67, 2.90), (motion.uniform(-.38,.42) if damaged else 0, 0, 0)):
        rod((0, 0, 0), (0, 0, -.48), .012, IRON, 5)
        rod((0, 0, -.48), (0, 0, -.67), .124, accent, 12, .29)
        rod((0, 0, -.67), (0, 0, -.68), .251, 'warm' if not damaged else TRIM, 12)
    if damaged:
        for _ in range(23):
            x, y = rng.uniform(-1.4, 1.6), rng.uniform(.29, 1.8)
            quake.shard(x, y, .05, .22, .13, .088, rng.choice(('mortar chips', 'dust')), rng, (0, .2, x))


def room_variant(base,site,seed):
    """Refresh only damaged living rooms in an existing apartment pack."""
    import bpy,re
    result=None
    for ob in base.objects:
        if not ob.instance_collection:continue
        match=re.match(r"Shared \('_room', \((\d+), True\)\)",ob.instance_collection.name)
        if not match:continue
        if result is None:result=base.copy()
        index=int(match[1])
        x,y,z=ob.location
        floor=round((z-FLOOR)/PITCH)
        column=Random(f"room/{seed}/{site['id']}/{x:.3f}/{y:.3f}").randrange(32)
        pose=(column+floor)%32
        clone=ob.copy()
        clone.instance_collection=land.template(('displaced room',index,pose),_room,index,True,pose)
        result.objects.unlink(ob)
        result.objects.link(clone)
    return result if result is not None else base


def _fracture(span, height, wall, rng):
    """Two irregular torn edges, with a broken head and exposed hanging studs."""
    for side in (-1, 1):
        base = side * span / 2
        x = rng.uniform(.23, .67)
        for i in range(13):
            z = i * height / 13
            x = max(.067, x + rng.uniform(-.25, .21))
            reach = min(span*.38, x + (.28 if i < 2 else 0))
            box((base-side*reach/2, .113, z+height/26), (reach, .224, height/13), wall)
        anchor = base - side*rng.uniform(.31, .78)
        rod((anchor, .16, height), (anchor+side*.13, -.14, height-rng.uniform(.53, 1.85)),
            .046, 'cedar', 5)
    box((0, .1, height-.092), (span, .215, .182), 'cedar', (.033, .028, 0))


def _bay(span, opening, wall, trim, accent, rng, damage=0, door=False, sliding=False, shutters=False):
    height = PITCH - .19
    if damage == 2:
        _fracture(span, height, wall, rng)
        return
    lo = .035 if door or sliding else .76
    hi = 2.41
    for s in (-1, 1):
        box((s*(span+opening)/4, .11, height/2), ((span-opening)/2, .22, height), wall)
    box((0, .11, lo/2), (opening, .22, lo), wall)
    box((0, .11, (height+hi)/2), (opening, .22, height-hi), wall)
    if door:
        box((0, .082, 1.06), (opening, .08, 2.12), accent)
        for x in (-.205, .205):
            for z, h in ((.53, .69), (1.51, .88)):
                box((x, .037, z), (.346, .024, h), accent)
        for x in (-1, 1):
            box((x*opening/2, .02, 1.19), (.104, .15, 2.39), trim)
        rod((.39, .02, .99), (.39, -.09, .99), .038, 'brass')
        fronts.opening(opening, 2.12, hi, trim, 3, 1, broken=rng if damage else None)
        box((.78, -.095, 1.78), (.154, .201, .277), 'warm' if rng.random() < .38 else TRIM)
        for z in (1.61, 1.95):
            box((.78, -.088, z), (.198, .222, .067), IRON)
        box((0, -.34, .012), (.884, .508, .024), 'rubber mat')
    else:
        shade = rng.choice((0, 0, .12, .51, 1.04)) if not sliding else 0
        fronts.opening(opening, lo, hi, trim, 3 if opening > 2.38 else 2,
                       1 if sliding else 2, broken=rng if damage else None, shade=shade)
        if shutters:
            for side in (-1, 1):
                x = side*(opening/2+.244)
                box((x, -.044, (lo+hi)/2), (.358, .062, hi-lo), accent)
                for z in (lo+.41, hi-.41):
                    box((x, -.079, z), (.296, .031, .72), accent)
    for z, overhang in ((hi+.065, .34), (lo-.045, .24)):
        box((0, -.017, z), (opening+overhang, .268, .106), trim)
    if damage:
        p = (opening/2, -.006, lo)
        for j in range(7):
            q = (min(span/2, p[0]+rng.uniform(-.022, .108)), -.006, p[2]-.102)
            rod(p, q, .013, '#463c38', 4)
            p = q


def _stoop(color, tilt):
    for i in range(3):
        h = .03+(FLOOR-.03)*(i+1)/3
        box((0, -1.79+.325*i, h/2), (1.83, .324, h), 'concrete')
    box((0, -.5, FLOOR/2), (2.17, 1, FLOOR), 'concrete')
    for side in (-1, 1):
        x = side*.869
        box((x, -.86, .68), (.257, .25, .49), 'concrete')
        box((x, -.86, 1.97), (.136, .136, 2.16), TRIM)
        for z in (.96, 2.88):
            box((x, -.86, z), (.224, .22, .105), TRIM)
        rod((x, -.86, 1.31), (x, -1.804, .961), .039, IRON, 7)
        rod((x, -1.804, .12), (x, -1.804, .961), .024, IRON, 7)
    with frame((0, 0, 3.167), (.17+tilt, 0, 0)):
        box((0, -.69, 0), (2.47, 1.41, .147), color)
        box((0, -1.38, -.064), (2.5, .092, .178), TRIM)
        for j in range(-3, 4):
            box((j*.349, -.69, .077), (.023, 1.41, .044), color)


def _pitched(w, depth, height, rise, wall, trim, material, vent):
    # Sloping shingle planes, fascia boards and a continuous ridge cap.
    overhang = .36
    a = atan(2*rise/w)
    run = hypot(w/2, rise)
    with frame((0, 0, height)):
        for y in (0, depth):
            poly([(-w/2, y, 0), (w/2, y, 0), (0, y, rise)], [(0, 1, 2)], wall)
        for s in (-1, 1):
            with frame((s*w/4, depth/2, rise/2), (0, s*a, 0)):
                box((0, 0, .06), (run+.015, depth+2*overhang, .119), material)
                for t in (-1, 1):
                    box((0, t*(depth/2+overhang), .018), (run+.027, .095, .205), trim)
        box((0, depth/2, rise+.126), (.22, depth+2*overhang, .067), material)
        if vent:
            box((0, -.04, rise*.42), (.86, .092, .532), trim)
            for i in range(6):
                box((0, -.093, rise*.42+(i-2.5)*.065), (.718, .042, .031), SLATE)
        else:
            rod((0, -.051, rise*.42), (0, .042, rise*.42), .282, trim, 14)
            rod((0, -.059, rise*.42), (0, -.048, rise*.42), .216, SLATE, 14)


def _debris(x, amount, finish, rng, reach, width):
    """Rubble apron. Fallen fragments follow a coherent ridge at the breach."""
    u = rng.uniform
    scale = .37 if amount == 1 else 1.
    radius = width/4
    for _ in range(int(115*scale)):
        distance = (reach-.23)*rng.random()**1.66
        dx = u(-1,1)*(radius+.15*distance)
        t = max(.0, 1-abs(dx)/radius)
        center = x+dx
        h = t * max(0, 1-distance/.96) * scale * .48
        if h > .13:
            quake.shard(center, -.23-distance, h/2, .39, .49, h+.04, 'dust',
                        rng, (.025, .21, u(-pi, pi)))
        size = u(.036, .22)
        quake.shard(center, -.23-distance, .023+h+size*.27, 1.52*size, size,
                    .67*size, rng.choice((finish, 'mortar chips', 'plaster')), rng,
                    (u(-.46, .46), u(-.52, .52), u(-pi, pi)))
    if amount == 2:
        if finish=='concrete':
            # Dropped edge of the balcony slab, rail still attached.
            with frame((x,-reach*.45,.291),(.13,.072,u(-.38,.38))):
                quake.shard(0,0,0,1.84,.77,.225,'concrete',rng)
                for k in range(7):
                    rod((-.78+.27*k,-.36,.09),(-.74+.25*k,-.87,.25),.022,IRON,5)
                rod((-.74,-.87,.25),(.76,-.87,.25),.028,IRON,7)
        for i in range(3):
            box((x+u(-.74, .74), -1.32, .22), (2.13, .125, .098), 'cedar',
                (.07, u(-.14, .14), u(-.72, .72)))


def _stair(height):
    """Dog-leg stair running into the hall at the back of the living room."""
    for side in (0, 1):
        for i in range(9):
            z = (i+1+9*side) * height / 18
            y = (8-i if side else i)*.256
            box((.916*side, y, z-.094), (.924, .272, .188), 'oak')
    box((.458, 2.65, height/2-.07), (1.84, .966, .14), 'oak')
    for x in (-.49, 1.405):
        rod((x, -.03, .97 if x<0 else height+.81),
            (x, 2.13, height/2+.81), .037, 'walnut', 7)


def _unit(width, depth, levels, flat, flats, edge, shell, cladding, accent, trim,
          roof, rhythm, loss, key, reach, cracks=()):
    """One structural module. The front is staggered but rear walls align."""
    rng = Random(key)
    damage_rng = Random('cracks/'+key)
    u = damage_rng.uniform
    apex = FLOOR + PITCH*levels
    box((0, depth/2, FLOOR/2), (width, depth, FLOOR), 'concrete')
    stair_x = -width/2+.73
    for level in range(levels):
        z = FLOOR+PITCH*level
        wall = shell if level == 0 or flat or rhythm == 0 else cladding
        broken = loss.get(level, 0)
        front = Random(f'{key}/{level}/window')
        with frame((0, 0, z)):
            if level:
                # Floor slab with stairwell. The back half contains a second room.
                for y, length in ((1.75, 3.5), ((depth+6.8)/2, depth-6.8)):
                    box((0, y, -.095), (width, length, .19), 'plank floor')
                box((1.125, 5.15, -.095), (width-2.25, 3.30, .19), 'plank floor')
            else:
                box((0, depth/2, -.004), (width-.2, depth-.2, .014), 'plank floor')
            if level+1 < levels:
                land.fixture(_stair, stair_x, 3.6, 0, 0, PITCH)
            box((0, .031, -.084), (width, .16, .144), trim if level else 'concrete')
            box((0, depth-.02, -.084), (width, .16, .142), trim)
            # The two exterior returns use actual window openings.
            for side in (-1, 1):
                if side in edge:
                    for j in range(3):
                        with frame((side*width/2, (j+.5)*depth/3, 0), (0, 0, side*pi/2)):
                            _bay(depth/3, 1.42, wall, trim, accent, front)
                else:
                    box((side*(width/2-.064), depth/2, 1.457), (.128, depth, 2.914), 'plaster')
            first = not level
            with frame((-width/4, 0, 0)):
                _bay(width/2, 1.026 if first else 1.54, wall, trim, accent, front,
                     int(broken > 0 and damage_rng.random() < .44), door=first,
                     shutters=not first and not flats)
                if first:
                    with frame((0, 0, -FLOOR)):
                        _stoop(IRON if flats else SLATE, u(.17, .67) if broken==2 else 0.)
            with frame((width/4, 0, 0)):
                deck = flats and level > 0
                _bay(width/2, min(2.52, width*.349), wall, trim, accent, front,
                     broken, sliding=deck)
                if level in cracks:
                    # Surface shear in the lintel and masonry below a window.
                    # Keep balcony doors glazed and their anchors in place.
                    hairline = Random(f'{key}/{level}/lintel')
                    side = hairline.choice((-1,1))
                    quake.fissure(-side*.34,2.55,.30,side*1.08,hairline)
                    if not deck:
                        quake.fissure(side*.36,.07,.55,-side*.87,hairline)
                if deck:
                    land.fixture(fronts.balcony, 0, 0, 0, 0, 2.94, IRON,
                                 rhythm == 1 and not broken, broken == 2)
            with frame((0, depth, 0), (0, 0, pi)):
                for s in (-1, 1):
                    is_exit = first and s == -1
                    with frame((s*width/4, 0, 0)):
                        _bay(width/2, 1.03 if is_exit else 1.86, wall, trim, accent,
                             front, door=is_exit)
                        if is_exit:
                            for j in range(3):
                                h = .15+j*.143
                                box((0, -1.1+j*.317, h/2-FLOOR), (1.63, .325, h), 'concrete')
                            box((0, -.155, -FLOOR/2), (1.63, .31, FLOOR), 'concrete')
            land.fixture(_room, .59, 0, 0, .012, rng.randrange(6), broken == 2)
            # Cabinet and counters visible from the rear parking side.
            box((-.87, depth-2.64, .446), (2.81, .647, .891), 'oak')
            box((-.87, depth-2.64, .928), (2.91, .694, .07), 'concrete')
    box((0, depth/2, apex-.095), (width, depth, .19), 'roof membrane')
    if flat:
        for y in (.078, depth-.078):
            box((0, y, apex+.216), (width, .165, .432), shell)
            box((0, y, apex+.466), (width, .269, .067), 'zinc')
        for side in (-1, 1):
            box((side*(width/2-.061), depth/2, apex+.19), (.122, depth, .38), shell)
        box((0, -.15, apex-.06), (width, .411, .215), trim)
        if not flats:
            for j in range(13):
                box(((j-6)*width/13, -.112, apex-.257), (.098, .237, .264), trim)
        else:
            land.fixture(roofs.rooftop_unit, 0, depth*.58, 0, apex, 0, 0, 0, max(loss.values(), default=0)==2)
    else:
        _pitched(width, depth, apex, width*(.16 if flats else .247),
                 cladding, trim, roof, rhythm != 0)
    # Galvanized stack boots and a vented chimney above the rear service wall.
    for k in range(1 + rhythm % 2):
        x = width*(.24+.12*k)
        y = depth*(.59+.22*k)
        h = 0 if flat else width*(.16 if flats else .247)*(1-2*x/width)
        rod((x, y, apex+h), (x, y, apex+h+.64), .074, 'zinc', 8)
        rod((x, y, apex+h+.58), (x, y, apex+h+.65), .124, 'steel', 8)
    if rhythm != 2:
        x = -width*.32
        box((x, depth*.78, apex+.64), (.746, .649, 1.36), shell)
        box((x, depth*.78, apex+1.34), (.82, .725, .092), 'concrete')
        for dx in (-.175, .175):
            rod((x+dx, depth*.78, apex+1.36), (x+dx, depth*.78, apex+1.61), .113, '#9e6851')
    x = -width/2+.144
    rod((x, -.107, .22), (x, -.107, apex), .068, 'zinc', 8)
    rod((x, -.107, .24), (x, -.41, .105), .07, 'zinc', 8)
    if loss:
        balcony=flats and any(i>0 and g==2 for i,g in loss.items())
        _debris(width/4,max(loss.values()),'concrete' if balcony else shell,damage_rng,reach,width)


def _parking(kind, seed, w, d, drive, sources):
    rng = Random(f'parking/{seed}')
    access = 4.3 if kind == 'terrace' else 6.
    box((drive, (d-7)/2, .015), (access, d-7, .03), 'tarmac')
    box((0, d-6.83, .016), (w-1.14, 11.32, .032), 'tarmac')
    sign = 1 if drive > 0 else -1
    n = int((w-access-3)/2.73)
    for i in range(n+1):
        x = sign*(w/2-access-1.86-i*2.73)
        box((x, d-9.887, .037), (.086, 5.11, .008), streets.PAINT)
        if i == n:
            break
        center = x-sign*1.365
        box((center, d-11.61, .109), (1.63, .151, .152), 'concrete')
        if rng.random() < .64:
            color = rng.choice(streets.AUTO)
            variant = rng.choice((0, 0, 1, 1, 2))
            angle = rng.choice((pi/2, -pi/2)) + rng.uniform(-.034, .034)
            contact=impact.resolve(sources,center,d-9.87,angle,*streets.FLEET[variant].footprint)
            hit=impact.car_hit(contact)
            part=land.template(('car',color,variant,hit),streets.car,color,variant,hit)
            impact.tag(land.place(part,center,d-9.87,.032,angle),contact)
    for j in range(2):
        x = sign*(w/2-.96-access-j*2.43)
        contact=impact.resolve(sources,x,d-2.1,pi,2.23,1.47,'dumpster')
        part=land.template(('yard dumpster',bool(contact)),streets.dumpster,bool(contact))
        impact.tag(land.place(part,x,d-2.1,.034,pi),contact)
    for i in range(3):
        x = sign*(-w/2+2+(w-access-8)*i/3)
        land.tree(x, d-.58, i+seed, .48+rng.random()*.212, .018)


def _mailbank(count):
    for x in (-.55, .55):
        box((x, 0, .437), (.093, .124, .874), IRON)
    box((0, 0, 1.138), (1.49, .418, .788), IRON)
    box((0, -.022, 1.55), (1.568, .494, .054), 'zinc')
    for i in range(count):
        x = 1.416*((i+.5)/count-.5)
        for j in range(3):
            z = .92+j*.226
            box((x, -.224, z), (1.416/count-.014, .043, .213), 'zinc')
            rod((x+.08, -.235, z), (x+.08, -.257, z), .017, IRON, 6)


def _lap(paint):
    # Continuous shadow and a bevel at each overlap, including the gable.
    name = 'Porch siding '+paint
    if name in geo.mats:
        return name
    geo.material(name, paint, noise=.27, scale=5)
    nt = geo.mats[name].node_tree
    bs = nt.nodes.get('Principled BSDF')
    wave = nt.nodes.new('ShaderNodeTexWave')
    wave.location = -990, -660
    wave.bands_direction = 'Z'
    wave.wave_profile = 'SAW'
    wave.inputs['Scale'].default_value = 11.6
    ramp = nt.nodes.new('ShaderNodeValToRGB')
    ramp.location = -742, -648
    ramp.color_ramp.elements[0].position = .89
    ramp.color_ramp.elements[0].color = (1,1,1,1)
    ramp.color_ramp.elements[1].color = (.35,.31,.28,1)
    tint = nt.nodes.new('ShaderNodeMixRGB')
    tint.location = -232, -528
    tint.blend_type = 'MULTIPLY'
    tint.inputs[0].default_value = .82
    link = nt.links.new
    link(next(n for n in nt.nodes if n.type == 'TEX_COORD').outputs['Object'], wave.inputs[0])
    link(wave.outputs['Fac'], ramp.inputs[0])
    link(bs.inputs[0].links[0].from_socket, tint.inputs[1])
    link(ramp.outputs[0], tint.inputs[2])
    link(tint.outputs[0], bs.inputs[0])
    link(wave.outputs['Fac'], next(n for n in nt.nodes if n.type == 'BUMP').inputs['Height'])
    return name


def _front_prop(sources,x,y,z,func,*args):
    mail=func is _mailbank
    contact=impact.resolve(sources,x,y,0,1.57 if mail else 1.95,.48 if mail else .61,
                           'mailbox' if mail else 'bench')
    part=land.template(('front prop',func.__name__,args),func,*args)
    tilt=0 if not contact else (.43 if mail else 1.43)
    with frame((x,y,z+(.297 if tilt and not mail else 0)),(tilt,0,0)):
        impact.tag(land.place(part,0,0),contact)


def draw(kind, seed, grade, w, d, *, state=None):
    """Build an intact, locally damaged or severely damaged residential lot."""
    flats = kind == 'apartments'
    drive, = drives(kind, seed, w)
    sign = 1 if drive > 0 else -1
    layout,rng=residential_failure.attached_layout(kind,seed,w,d)
    if state is None:
        state=residential_failure.attached_failure(kind,seed,grade,w,d)
    sources=state['sources']
    box((0,d/2,.003),(w-.01,d-.01,.03),'turf')
    _parking(kind,seed,w,d,drive,sources)
    center,span=layout['center'],layout['span']
    units,pitch=layout['units'],layout['pitch']
    # Link the individual front paths and the crossing at the shared drive.
    left, right = sorted((drive, center-sign*span/2))
    sections = round((right-left)/1.6)
    segment = (right-left)/sections
    for i in range(sections):
        box((left+(i+.5)*segment, .656, .019), (segment-.009, 1.31, .04), 'park paving')
    if flats:
        _front_prop(sources,center+sign*(span/2+1.03),1.788,.02,_mailbank,4)
    flat=layout['flat']
    brick=layout['brick']
    trim=(TRIM,'#eee8db','#c4b9a5')[layout['trim_index']]
    levels=layout['levels']
    roof=('slate shingles','warm shingles')[layout['roof_index']]
    finishes.courses('slate shingles', '#383942', '#64616a', .367, .175, .003, (1, 1, 1), .5, .87)
    finishes.courses('warm shingles', '#453b37', '#796963', .36, .17, .003, (1, 1, 1), .5, .91)
    setback,back,lap=layout['setback'],layout['back'],layout['lap']
    for j in range(units):
        x = center + pitch*(j-(units-1)/2)
        rhythm = j%3
        y = setback + (layout['stagger'] if j%2 else 0)
        cladding = _lap(SIDING[(lap + int(j%2 and not flats))%len(SIDING)])
        wall = 'brick'+str((brick+int(not flats and rhythm==1))%6)
        accent = rng.choice(DOORS)
        loss={level:g for level,g in enumerate(state['loss'][j]) if g}
        cracks = [level for column,level in state.get('surface_cracks',()) if column==j]
        edge = [s for s in (-1, 1) if j == (units-1 if s==1 else 0)]
        with frame((x, y, 0)):
            _unit(pitch, back-y, levels, flat, flats, edge, wall, cladding, accent,
                  trim, roof, rhythm, loss, f'{kind}/{seed}/{j}',state['reaches'][j],cracks)
        path = x-pitch/4
        pieces = max(2, round((y-1.94)/1.23))
        length = (y-1.94)/pieces
        for i in range(pieces):
            box((path, (i+.5)*length, .018), (1.41, length-.009, .036), 'park paving')
        bed_x = x+pitch/4
        length = d-12.49-back
        box((bed_x, back+length/2, .018), (1.31, length, .032), 'park paving')
        if length > 4.6:
            box((path, back+1.79, .025), (pitch*.42, 2.92, .034), 'park paving')
            land.fixture(streets.bench, path, back+1.03, pi, .042)
            land.place(land.template(('shrub', j%3), botany.bush, j%3),
                       path, back+length-.93, .02, j, .88)
        bed_contact=impact.resolve(sources,bed_x,y-1.16,0,pitch*.388,1.45,'plant')
        if not bed_contact or bed_contact['severity']<2:
            land.bed(bed_x, y-1.16, pitch*.388, 1.45, (seed+j)%5, .017)
            land.place(land.template(('shrub', j%3), botany.bush, j%3),
                       bed_x-.37, y-1.12, .196, j, .75)
        if j%2 == seed%2 or flats:
            tx,ty=bed_x+rng.uniform(-.52,.38),rng.uniform(1.98,2.68)
            contact=impact.resolve(sources,tx,ty,0,.32,.32,'tree')
            lean=.29 if contact and contact['severity']==2 else 0
            with frame((tx,ty,0),(lean,0,0)):
                part=land.template(('tree',(seed+3*j)%10),botany.vegetation,(seed+3*j)%10)
                impact.tag(land.place(part,0,0,.018,((seed+3*j)*.941)%(2*pi),rng.uniform(.54,.78)),contact)
        else:
            if j == 1:
                _front_prop(sources,bed_x,1.89,.019,_mailbank,3)
            else:
                box((bed_x, 1.919, .017), (2.38, 1.246, .031), 'park paving')
                _front_prop(sources,bed_x,2.11,.033,streets.bench)

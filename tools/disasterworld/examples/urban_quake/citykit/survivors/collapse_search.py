"""Seeded observations around the *existing* mesh of a collapsed parcel.

Only rubble_embedded allows visual overlap. Check both the original asset
instance and its triangle material because the collapsed house also contains
its yard, drive and foundations. Detached street panels are handled elsewhere.
"""
from math import atan2, cos, pi, sin

from mathutils import Matrix, Vector

from occupancy import stream
from . import contact

UP = contact.UP
ZONES = ('rubble_embedded', 'rubble_surface', 'collapse_void', 'collapse_edge')
_GROUND_DEBRIS = {'collapse fill', 'collapse grit', 'dust', 'old plaster'}
_TIMBER = _GROUND_DEBRIS | {'splintered pine', 'mortar chips', 'chimney brick',
                            'oak', 'walnut', 'cedar', 'plaster', 'shingle joint'}


def _owner(inst, site_id):
    # The original mesh object keeps this prefix after terrain fitting and
    # side-stop clipping, including Blender's numeric copy suffix.
    label = inst.obj.name
    prefix = ('Shared ' + str(('collapse',site_id)) + ' · ' if site_id is not None
              else "Shared ('collapse', ")
    return label.startswith(prefix)


def _debris(mat, loose=False):
    if not mat or mat.get('dw_ground') or mat.get('dw_furniture'):
        return False
    name = contact.support_name(mat)
    if not loose and (name == 'asphalt roof' or name.startswith('composition shingles ')):
        return True
    return (name.startswith(('collapse / #','lap boards ','brick','cast','panel'))
            or name in _TIMBER)


def _source(hit, site_id, loose=False):
    return bool(hit and _owner(hit[3],site_id) and _debris(hit[2],loose))


def _permitted(inst, face, site_id):
    if not _owner(inst,site_id):
        return False
    mesh = inst.mesh
    return bool(mesh.materials and _debris(mesh.materials[mesh.polygons[face].material_index],True))


def valid_support(hit, zone):
    """The standard pose fitter still tests every patch for grade and gaps."""
    if zone in ('collapse_void','collapse_edge') and contact.eligible(hit,False):
        return True
    if not hit or hit[1].z < .987 or not _debris(hit[2]):
        return False
    name = contact.support_name(hit[2])
    return (name in _GROUND_DEBRIS or name in ('asphalt roof','shingle joint')
            or name.startswith(('collapse / #','composition shingles ')))


def _cover(world, pos, site_id):
    hit = world.cast(pos,UP*1.65,detail=True)
    return _source(hit,site_id) and hit[1].z < -.35


def _near(world, pos, site_id):
    # Check visible material above grade. A buried foundation or a distant
    # pile behind a wall cannot make an ordinary sidewalk qualify.
    for i in range(10):
        a = i*pi/5
        hit = world.cast(pos+.19*UP,Vector((cos(a),sin(a),0))*1.4,detail=True)
        if _source(hit,site_id):
            return True
    return False


def evidence(world, matrix, head, chest, zone, site_id=None):
    """Recheck the label against mesh hits, with head and chest in world space."""
    p = matrix.translation
    if zone == 'collapse_void':
        return any(_cover(world,Vector(q),site_id) for q in (head,chest))
    if zone == 'collapse_edge':
        return _near(world,p,site_id)
    if zone == 'rubble_embedded':
        return _source(world.cast(p+.65*UP,-.69*UP,detail=True),site_id,True)
    if zone == 'rubble_surface':
        return _source(world.cast(p+.09*UP,-.19*UP,detail=True),site_id)
    return False


def collides(world, matrix, bounds, tree, zone, site_id=None):
    """Allow intersection only with actual debris of the assigned collapse."""
    if zone != 'rubble_embedded':
        return any(ob.overlap(tree) for ob in world.obstacles(matrix,bounds))
    def loose(inst,face):
        return _permitted(inst,face,site_id)
    if any(ob.overlap(tree) for ob in world.obstacles(matrix,bounds,ignore_face=loose)):
        return True
    # A hovering or merely adjacent person cannot be classified as embedded.
    return not any(ob.overlap(tree) for ob in world.obstacles(
        matrix,bounds,ignore_face=lambda inst,face: not loose(inst,face)))


def _burial(world, matrix, patches, site_id):
    """Measure support from the irregular pile rather than assuming a slab.

    A majority of the contact skin must lie on or within this pile. The
    remaining limbs may overhang, subject to the separate collision test.
    """
    depths = []
    count = 0
    for sample in patches:
        count += 1
        p = matrix @ sample
        hit = world.cast(p+.65*UP,-.76*UP,detail=True)
        if _source(hit,site_id,True):
            depths.append(hit[0].z-p.z)
        elif contact.eligible(hit,False) and hit[0].z > p.z+.003:
            return None
    if not depths or len(depths) < .6*count:
        return None
    if sum(z>.012 for z in depths) < .35*count:
        return None
    return max(depths)-min(depths)


def check_support(world, matrix, patches, row):
    """Verify a visually embedded pose on the saved scene's contact skin."""
    p = matrix.translation
    hit = world.cast(p+.65*UP,-.69*UP,detail=True)
    if not _source(hit,row['site'],True) or hit[2].name.split('.')[0]!=row['support']:
        return False
    depth = _burial(world,matrix,patches,row['site'])
    return depth is not None and abs(depth-row['grade_residual_m']) < .003


def _embedded(world, body, point, angle, site_id):
    # Sample the broad slope under the body. A single chip can have an
    # almost vertical normal even on a reasonably level bed of debris.
    turn = Matrix.Rotation(angle,3,'Z')
    gradients = []
    for axis,length in ((turn.col[0],.28),(turn.col[1],.64)):
        heights = []
        for sign in (-1,1):
            q = point+axis*(sign*length)
            hit = world.cast(q+.53*UP,-1.06*UP,detail=True)
            heights.append(hit[0].z if _source(hit,site_id) else point.z)
        gradients.append(max(-.5,min(.5,(heights[1]-heights[0])/(2*length))))
    normal = turn @ Vector((-gradients[0],-gradients[1],1.)).normalized()
    matrix = (UP.rotation_difference(normal).to_matrix() @ turn).to_4x4()
    # Vary the burial depth with the candidate and the actual pose.
    rng = stream(body.seed,site_id,('depth',tuple(round(x,3) for x in point)))
    matrix.translation = point-UP*min(.28,max(.075,body.chest.z*rng.uniform(.62,1.22)))
    hit = world.cast(matrix.translation+.65*UP,-.69*UP,detail=True)
    if not _source(hit,site_id,True):
        return None,'not_rubble'
    spread = _burial(world,matrix,body.contact,site_id)
    if spread is None:
        return None,'support'
    if collides(world,matrix,body.bounds,body.tree,'rubble_embedded',site_id):
        return None,'collision'
    return (matrix,hit[2].name.split('.')[0],spread),'ok'


def fit(world, body, point, angle, zone, site_id=None):
    if zone == 'rubble_embedded':
        return _embedded(world,body,Vector(point),angle,site_id)
    result,why = contact.fit(world,body,point,angle,False,lambda x,y:None,
                             under_cover=True,support_test=lambda hit:valid_support(hit,zone))
    if result is None:
        return None,why
    matrix = result[0]
    if not evidence(world,matrix,matrix @ body.head,matrix @ body.chest,zone,site_id):
        return None,'missing_debris'
    return result,'ok'


def proposals(world, site, seed):
    """Yield up to 96 measured (point, yaw, zone) proposals, lazily.

    Alternate around all sides of the original footprint. Rays use the
    settled mesh, so a blocked side or a changed slope changes what fits.
    """
    if not site.get('collapse'):
        return
    uid = site['id']
    rng = stream(seed,uid,'collapse positions')
    u = rng.uniform
    x0,x1,y0,y1 = site['_bounds']
    c,s = cos(site['yaw']),sin(site['yaw'])
    right,back = Vector((c,s,0.)),Vector((-s,c,0.))
    origin = Vector(site['origin'])
    sides = [(origin+x0*right+y0*back,right,x1-x0,-back),
             (origin+x0*right+y1*back,right,x1-x0,back),
             (origin+x0*right+y0*back,back,y1-y0,-right),
             (origin+x1*right+y0*back,back,y1-y0,right)]
    high = max(7.,site.get('height',0.)+2.)
    limits = dict(zip(ZONES,(48,20,12,16)))
    home = 'lot' in site
    for sweep in range(32):
        rng.shuffle(sides)
        for start,along,span,out in sides:
            edge = start+along*u(.06*span,.94*span)
            angle = atan2(out.y,out.x)+u(-.46,.46)+rng.choice((0.,pi))
            # Probe rubble shoulders, the original footprint and the top of
            # the remaining deck before looking for lower pockets.
            offset = (u(-.85,1.26) if home else u(.08,3.45))
            if sweep%3==1:
                offset = -u(.7, min(6.,.42*min(x1-x0,y1-y0)))
            q = edge+out*offset
            top = world.cast(q+UP*high,-UP*(high+1.),detail=True)
            if _source(top,uid) and top[1].z > .36:
                if limits['rubble_embedded'] and _debris(top[2],True):
                    limits['rubble_embedded'] -= 1
                    yield top[0],angle,'rubble_embedded'
                if limits['rubble_surface'] and valid_support(top,'rubble_surface'):
                    limits['rubble_surface'] -= 1
                    yield top[0],angle+pi*.5,'rubble_surface'
            if limits['collapse_void']:
                q = edge+out*u(-.7,1.6)
                lower = world.cast(q+.34*UP,-1.12*UP)
                if valid_support(lower,'collapse_void') and _cover(world,lower[0]+.25*UP,uid):
                    limits['collapse_void'] -= 1
                    yield lower[0],angle,'collapse_void'
            if limits['collapse_edge']:
                q = edge+out*(u(1.4,2.6) if home else u(.34,3.9))
                ground = world.cast(q+.58*UP,-1.55*UP)
                if contact.eligible(ground,False) and _near(world,ground[0],uid):
                    limits['collapse_edge'] -= 1
                    yield ground[0],angle,'collapse_edge'
            if not any(limits.values()):
                return

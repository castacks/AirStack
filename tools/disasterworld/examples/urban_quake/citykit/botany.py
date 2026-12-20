"""Shared, seeded park vegetation. Lengths are in metres at nursery scale."""
from math import sin, cos, tau, sqrt
from random import Random
from mathutils import Vector as V
import bpy
import geo

UP = V((0, 0, 1))


def weather(name, low, high, size, grain, relief, rough=.83, stretch=(1,1,1), metal=0):
    """Separate large changes in colour from aggregate, pores and wood fibres."""
    if name in geo.mats:
        return
    geo.material(name, high, rough, metal)
    nt = geo.mats[name].node_tree
    def node(kind, x, y):
        n = nt.nodes.new('ShaderNode'+kind)
        n.location = (x, y)
        return n
    link = nt.links.new
    p = node('TexCoord', -1430, 0).outputs['Object']
    scale = node('VectorMath', -1220, 0)
    scale.operation = 'MULTIPLY'
    scale.inputs[1].default_value = stretch
    link(p, scale.inputs[0])
    mix = node('MixRGB', -760, 200)
    mix.inputs[0].default_value = .43
    for i,freq in enumerate((size, grain)):
        noise = node('TexNoise', -990, 300-425*i)
        link(scale.outputs[0], noise.inputs[0])
        noise.inputs['Scale'].default_value = freq
        noise.inputs['Detail'].default_value = 5
        noise.inputs['Roughness'].default_value = .68
        link(noise.outputs[0], mix.inputs[i+1])
    ramp = node('ValToRGB', -520, 245)
    link(mix.outputs[0], ramp.inputs[0])
    for element, t, color in zip(ramp.color_ramp.elements, (.385,.615), (low,high)):
        element.position = t
        element.color = (*geo.rgb(color),1)
    bs = nt.nodes.get('Principled BSDF')
    link(ramp.outputs[0], bs.inputs[0])
    bump = node('Bump', -296, -160)
    bump.inputs['Strength'].default_value = .54
    bump.inputs['Distance'].default_value = relief
    link(noise.outputs[0], bump.inputs['Height'])
    link(bump.outputs[0], bs.inputs['Normal'])


def finishes():
    weather('turf','#374924','#929751',.53,44,.034)
    weather('meadow','#49572b','#b5ab6a',.21,37,.043)
    weather('park loam','#312c20','#79654a',3,56,.019)
    weather('park paving','#817d75','#d0c8b4',.7,59,.007)
    weather('park gravel','#796c53','#d7c7a7',1.4,45,.027)
    weather('park granite','#605f57','#a8a89c',1,31,.019)
    weather('bark mulch','#30231b','#8c6b4a',5,32,.032)
    weather('water','#1c3834','#466459',.32,3.7,.021,.135,(.65,2.6,1),.36)
    weather('channel','#203733','#47665c',.4,3.1,.021,.18,(1.8,.6,1),.36)
    weather('court','#385258','#648083',.63,66,.004)
    weather('court apron','#754c3e','#a77860',.5,57,.005)
    weather('court key','#91684b','#c5936b',.52,75,.005)
    weather('tennis apron','#355647','#668372',.35,62,.005)
    weather('safety rubber','#533e33','#936c51',17,146,.011)
    weather('belt rubber','#141618','#3a4040',3,110,.004,.64)
    weather('deck','#544031','#aa8970',2.4,34,.007,.69,(1,.084,1))
    weather('cedar','#513420','#a97950',3,40,.008,.71,(1,1,.074))
    weather('slats','#593d2a','#b78c61',2,36,.006,.68,(.076,1,1))
    for name,low,high in [('furrowed bark','#302920','#796856'),
                          ('silver bark','#4b473d','#a29681'),('twig','#48362a','#817258')]:
        weather(name,low,high,4,26,.036,.87,(1,1,.17))
        geo.mats[name]['plant_part'] = 'wood'
    for name in ('#868072','#a09b8b','#64695b'):
        weather(name,'#47463f',name,3,23,.034)
    # A bright horizon fills the underside of branches and reflects in the pond.
    world = bpy.context.scene.world
    if world and world.use_nodes:
        n = world.node_tree
        coord = n.nodes.new('ShaderNodeTexCoord')
        sep = n.nodes.new('ShaderNodeSeparateXYZ')
        ramp = n.nodes.new('ShaderNodeValToRGB')
        coord.location,sep.location,ramp.location = (-900,0),(-700,0),(-500,0)
        n.links.new(coord.outputs['Normal'],sep.inputs[0])
        altitude=n.nodes.new('ShaderNodeMath')
        altitude.operation='ABSOLUTE'
        altitude.location=(-505,-164)
        n.links.new(sep.outputs['Z'],altitude.inputs[0])
        n.links.new(altitude.outputs[0],ramp.inputs[0])
        ramp.color_ramp.elements[0].color = (.96,1.22,1.56,1)
        ramp.color_ramp.elements[1].position = .68
        ramp.color_ramp.elements[1].color = (.31,.56,.96,1)
        bg = n.nodes['Background']
        # Broad cloud bands follow the sky direction and reflect in windows.
        cloud=n.nodes.new('ShaderNodeTexNoise')
        cloud.inputs['Scale'].default_value=4.7
        cloud.inputs['Detail'].default_value=6
        cloud.location=(-710,-425)
        n.links.new(coord.outputs['Normal'],cloud.inputs[0])
        mask=n.nodes.new('ShaderNodeMapRange')
        mask.location=(-466,-410)
        mask.inputs['From Min'].default_value=.475
        mask.inputs['From Max'].default_value=.685
        mask.inputs['To Max'].default_value=.69
        n.links.new(cloud.outputs[0],mask.inputs[0])
        mix=n.nodes.new('ShaderNodeMixRGB')
        mix.location=(-188,-10)
        mix.inputs[2].default_value=(1.42,1.51,1.66,1)
        n.links.new(mask.outputs[0],mix.inputs[0])
        n.links.new(ramp.outputs[0],mix.inputs[1])
        n.links.new(mix.outputs[0],bg.inputs[0])
        bg.inputs[1].default_value = .65


def leaf_finish(c):
    name = 'Foliage '+c
    if name not in geo.mats:
        geo.material(name,c,.61,noise=.64,scale=2.8)
        m = geo.mats[name]
        m['plant_part'] = 'leaf'
        nt = m.node_tree
        bs = nt.nodes['Principled BSDF']
        bs.inputs['Specular IOR Level'].default_value = .23
        # Leave the silhouette opaque, scatter sunlight through each blade.
        trans = nt.nodes.new('ShaderNodeBsdfTranslucent')
        mix = nt.nodes.new('ShaderNodeMixShader')
        mix.inputs[0].default_value = .29
        trans.location,mix.location = (100,-425),(380,120)
        nt.nodes['Material Output'].location = (620,120)
        nt.links.new(bs.inputs[0].links[0].from_socket,trans.inputs[0])
        nt.links.new(bs.outputs[0],mix.inputs[1])
        nt.links.new(trans.outputs[0],mix.inputs[2])
        nt.links.new(mix.outputs[0],nt.nodes['Material Output'].inputs[0])
    return name


def radial(a,r,h=0):
    return V((r*cos(a),r*sin(a),h))


def limb(points, radii, mat, sides=6):
    """Sweep along a bent centreline, transporting the cross-section at each bend."""
    verts, faces = [], []
    side = V((1,0,0)) if abs((points[1]-points[0]).normalized().x)<.9 else UP
    for j,(p,r) in enumerate(zip(points,radii)):
        tangent = (points[min(j+1,len(points)-1)]-points[max(0,j-1)]).normalized()
        across = tangent.cross(side).normalized()
        side = across.cross(tangent)
        for k in range(sides):
            a = tau*k/sides
            verts.append(p+(side*cos(a)+across*sin(a))*r*(1+.078*sin(5*a+.27*j)))
            if j:
                u,v = j*sides+k,j*sides+(k+1)%sides
                faces.append((u-sides,v-sides,v,u))
    faces.append(tuple(range(len(verts)-sides,len(verts))))
    geo.poly(verts,faces,mat)


class Crown:
    def __init__(self,seed,palette):
        self.rng = Random(seed)
        self.colors = [leaf_finish(c) for c in palette]
        self.verts = []
        self.faces = [[] for c in palette]

    def leaf(self,base,a,length,width,pitch,tone):
        # A shallow fold at the midrib gives two distinct reflecting surfaces.
        i = len(self.verts)
        axis = radial(a,length,pitch*length)
        side = radial(a+tau/4,width*.5,width*self.rng.uniform(-.48,.48))
        mid = base+axis*.46
        tip = base+axis-UP*length*.16
        self.verts.extend((base,mid-side,mid+UP*(.17*width),mid+side,tip))
        self.faces[tone].extend(((i,i+1,i+4,i+2),(i,i+2,i+4,i+3)))

    def shoot(self,p,q,length,slim=False):
        rng = self.rng
        u = rng.uniform
        geo.rod(p,q,.007,'twig',4,.002)
        phase = u(0,tau)
        tone = rng.randrange(len(self.colors))
        for j in range(15 if slim else 12):
            t = (j+1)/(15 if slim else 12)
            a = phase+j*2.4+u(-.48,.48)
            l = length*u(.68,1.2)
            self.leaf(p.lerp(q,t),a,l,l*u(.16,.24) if slim else l*u(.47,.69),
                      u(-.65,.83)+.35*t,tone if rng.random()<.68 else rng.randrange(len(self.colors)))

    def emit(self):
        geo.surface_mesh(self.verts, zip(self.faces,self.colors))


PALETTES = (
    ('#355729','#587337','#789246','#50672c'),
    ('#3d5326','#698442','#506834','#899c4f'),
    ('#31502e','#58743d','#66804b','#445d32'),
    ('#254537','#355740','#446848','#58764d'),
    ('#374e24','#50642e','#68833d','#7d934a'),
)


def vegetation(index):
    crown = Crown(4231+index,PALETTES[index%5])
    rng = crown.rng
    u = rng.uniform
    pine, broad = index%5==3, index%5==4
    bark = 'silver bark' if index in (1,6) else 'furrowed bark'
    radius = .154 if pine else .235 if broad else u(.14,.205)
    h = u(7.3,8.3) if pine else u(5.05,5.9)
    lean = radial(u(0,tau),u(.08,.32) if pine else u(.28,.88))
    trunk = [V((0,0,-.04)),UP*.21]
    for j in range(1,13):
        t = j/12
        trunk.append(lean*t**1.5 + UP*(h*t)+radial(u(0,tau),u(.01,.039 if pine else .092)))
    limb(trunk,[radius*1.64,radius*1.16]+[radius*(1-.92*(j/12)**1.75) for j in range(1,13)],bark,13)
    for j in range(7):
        a = tau*j/7+u(-.2,.2)
        limb([UP*u(.31,.63),radial(a,.24,.083),radial(a+u(-.2,.2),u(.42,.8),-.034)],
             [radius*.67,radius*.47,.024],bark)
    start = 3 if pine else 6
    count = 43 if pine else 16
    for j in range(count):
        t = j/(count-1)
        a = j*2.4+u(-.49,.49)
        k = start+(13-start)*t
        root = trunk[int(k)].lerp(trunk[min(int(k)+1,13)],k%1)
        reach = (2.07*(1-t)**.84+.09 if pine else (2.57 if broad else 1.92)*(1-.77*t*t))*u(.72,1.23)
        rise = u(-.46,.19)+.4*t if pine else u(.39,1.49)+.34*t
        end = root+radial(a,reach,rise)
        bend = root+radial(a+u(-.27,.27),reach*.46,rise*.36+u(-.22,.21))
        r = (.048 if pine else .093)*(1-.78*t)
        limb([root,bend,end],[r,.6*r,.013],bark,7)
        for branch in range(8 if pine else 10):
            fraction = 1 if branch<2 else u(.12,1)
            p = root.lerp(bend,fraction*2) if fraction<.5 else bend.lerp(end,2*fraction-1)
            b = a+(-1 if branch%2 else 1)*u(.32,1.52)
            span = u(.21,.62)*(1-.8*t) if pine else u(.41,.96)
            q = p+radial(b,span,u(-.14,.18) if pine else u(.09,.83))
            fork = p.lerp(q,.53)+radial(b+1.2,.082,-.075)
            limb([p,fork,q],[.019,.013,.006],'twig',5)
            for i in range(10 if pine else 11):
                tip = fork.lerp(q,i/(9 if pine else 10))
                c = b+u(-1.9,1.9)
                v = tip+radial(c,u(.12,.36) if pine else u(.23,.56),
                               u(-.19,.13) if pine else u(-.24,.48))
                crown.shoot(tip,v,.13 if pine else .161 if broad else .148,pine)
    crown.emit()


def bush(index):
    crown = Crown(7902+index,PALETTES[(2,1,3)[index]])
    rng = crown.rng
    u = rng.uniform
    for j in range(31):
        a,r = j*2.4,sqrt(rng.random())
        root = radial(a,r*.29)
        end = radial(a,r*.95,u(.8,1.27)-.36*r)
        mid = root.lerp(end,.43)+radial(a+.4,.13)
        limb([root,mid,end],[.026,.013,.005],'twig',5)
        for i in range(9):
            p = mid.lerp(end,i/9)
            crown.shoot(p,p+radial(a+u(-2,2),u(.14,.36),u(-.11,.34)),.089)
    crown.emit()


def grasses(index,kind):
    """Arching sedges, beds of perennials and the grass at the mulch line."""
    rng = Random(6012+index)
    u = rng.uniform
    wet = kind=='rush'
    lawn = kind=='grass'
    tones = ('#44542b','#66733d','#81874c','#a59d5f') if wet else ('#465929','#647535','#839044','#a29656')
    for j in range(46 if wet else 64):
        if lawn:
            a = u(0,tau)
            p = radial(a,u(.61,.98),-.005)
        else:
            p = V((u(-.71,.71),u(-.47,.47),-.02))
        height = u(.45,1.25) if wet else u(.042,.161) if lawn else u(.19,.54)
        for i in range(11):
            a = i*2.4+u(-.43,.43)
            root = p+radial(a,u(0,.031))
            h = height*u(.54,1.16)
            w = u(.002,.006) if lawn else u(.005,.011) if wet else u(.013,.03)
            side = radial(a+tau/4,w)
            reach = u(.15,.96)*h
            bend = u(.12,.6)
            verts = []
            for t in (0,.38,.76):
                pt = root+radial(a,reach*t*t,h*t*(1-bend*t*t))
                verts.extend((pt-side*(1-.64*t*t),pt+side*(1-.64*t*t)))
            verts.append(root+radial(a,reach,h*(1-bend)))
            geo.poly(verts,[(0,1,3,2),(2,3,5,4),(4,5,6)],rng.choice(tones))
        if wet and j%5==0:
            q = p+radial(j,.083,height*1.03)
            geo.rod(p,q,.006,'#78733f',5)
            geo.rod(q,q+radial(j,.013,.153),.016,'#604429',7)
        if kind=='bed' and j%2==0:
            q = p+radial(j,.1,height+.17)
            geo.rod(p,q,.004,'#546532',4)
            for k in range(9):
                a = k*tau/9
                geo.poly([q,q+radial(a-.42,.026,.008),q+radial(a,.047,-.003),
                          q+radial(a+.42,.026,.008)],[(0,1,2,3)],
                         ('#dba842','#e2dac3','#cab56d','#a299ae')[index%4])
            geo.ball(q,(.013,.013,.014),'#90551b',6,3)
    if lawn:
        for j in range(96):
            a = j*2.4
            p = radial(a,u(.32,1.02),.011)
            b = u(0,tau)
            geo.poly([p,p+radial(b+.61,.039,.007),p+radial(b,.084,.001),
                      p+radial(b-.73,.042,.005)],[(0,1,2,3)],rng.choice(('#78643a','#99814b','#614927')))


def clump(index):
    grasses(index,'bed')


def rushes(index):
    grasses(index,'rush')


def shore_rock(x,y,r,seed,stone):
    rng = Random(777+seed)
    verts,faces = [],[]
    for j in range(11):
        a = j*tau/11
        v = radial(a,r*rng.uniform(.75,1.13))
        v.y *= .73
        for k,(scale,h) in enumerate(((1,-.12),(.94,.19),(.68,.39),(.37,.46))):
            p = v*scale
            verts.append((x+p.x,y+p.y,.058+r*(h+rng.uniform(-.072,.072))+.12*p.x))
            if k:
                i = 4*j+k
                b = (i+4)%44
                faces.append((i-1,b-1,b,i))
    faces.append(tuple(range(3,44,4)))
    geo.poly(verts,faces,stone)


def mown_grass(index):
    """Two metres square. Small blades share a prevailing lean within each tuft."""
    rng = Random(1117+index)
    u = rng.uniform
    tones = ('#5b702e','#75873f','#8e9545','#989755','#50632d')
    verts,faces = [],[[] for c in tones]
    for _ in range(2440):
        x,y = u(-1,1),u(-1,1)
        root = V((x,y,-.002))
        a = u(0,tau)
        h = u(.023,.065)*(1+.16*sin(4*x+3*y))
        for j in range(4):
            b = a+j*2.4
            p = root+radial(b,.006)
            w = radial(b+tau/4,u(.002,.0045))
            end = p+radial(b,h*u(.13,.66),h*u(.63,1.14))
            i = len(verts)
            verts.extend((p-w,p+w,end+V((.008,0,0))))
            faces[rng.randrange(len(tones))].append((i,i+1,i+2))
    geo.surface_mesh(verts,zip(faces,tones))

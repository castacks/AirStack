"""Small, metre-based mesh batching layer for Blender 4.5. All geometry is local."""
import bpy, math, random
from mathutils import Euler,Vector,Matrix
from math import pi,cos,sin,tau
from contextlib import contextmanager
from functools import lru_cache

M=Matrix.Identity(4)
tag='Shell'
cache={}
mats={}
parent=None
warp=None
local_root=None

def rgb(h):
    return tuple(((int(h[j:j+2],16)/255+.055)/1.055)**2.4 for j in (1,3,5))

def material(name,h,rough=.55,metal=0,noise=0,scale=4,emit=0,brick=0):
    if name in mats:return name
    mat=bpy.data.materials.new(name)
    mats[name]=mat
    mat.use_nodes=True
    C=rgb(h)+(1,)
    mat.diffuse_color=C
    nt=mat.node_tree
    bs=nt.nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value=C
    bs.inputs['Roughness'].default_value=rough
    bs.inputs['Metallic'].default_value=metal
    if emit:
        bs.inputs['Emission Color'].default_value=C
        bs.inputs['Emission Strength'].default_value=emit
        mat.cycles.emission_sampling='NONE'
    if name=='glass':
        nt.nodes.remove(bs)
        t=nt.nodes.new('ShaderNodeBsdfTransparent')
        nt.links.new(t.outputs[0],nt.nodes.get('Material Output').inputs[0])
        mat.diffuse_color=(1,1,1,0)
    if noise or brick:
        def node(t,x,y):
            nd=nt.nodes.new('ShaderNode'+t);nd.location=(x,y);return nd
        def link(a,b):nt.links.new(a,b)
        coord=node('TexCoord',-1540,200).outputs['Object']
        n=node('TexNoise',-910,-270)
        link(coord,n.inputs[0])
        n.inputs['Scale'].default_value=scale
        n.inputs['Detail'].default_value=4
        mix=node('MixRGB',-470,40)
        mix.inputs[1].default_value=tuple(x*(1-noise) for x in C[:3])+(1,)
        mix.inputs[2].default_value=tuple(x*(1+noise) for x in C[:3])+(1,)
        link(n.outputs[0],mix.inputs[0])
        bump=node('Bump',-140,-320)
        bump.inputs['Strength'].default_value=.55 if brick else .22
        bump.inputs['Distance'].default_value=.009 if brick else .016
        if brick:
            dot=node('VectorMath',-1310,330);dot.operation='DOT_PRODUCT'
            dot.inputs[1].default_value=(1,1,0);link(coord,dot.inputs[0])
            sep=node('SeparateXYZ',-1300,90);link(coord,sep.inputs[0])
            comb=node('CombineXYZ',-1090,260)
            link(dot.outputs['Value'],comb.inputs[0]);link(sep.outputs[2],comb.inputs[1])
            b=node('TexBrick',-750,470)
            link(comb.outputs[0],b.inputs[0])
            link(mix.outputs[0],b.inputs[1])
            b.inputs[2].default_value=tuple(.46*x for x in C[:3])+(1,)
            b.inputs[3].default_value=(.32,.27,.22,1) if brick==1 else (.18,.16,.14,1)
            b.inputs['Scale'].default_value=1
            b.inputs['Mortar Size'].default_value=.006
            b.inputs['Mortar Smooth'].default_value=.04
            b.inputs['Brick Width'].default_value=.27 if brick==1 else 1.08
            b.inputs['Row Height'].default_value=.10 if brick==1 else .43
            b.offset=.5 if brick==1 else 0
            link(b.outputs[0],bs.inputs[0]);link(b.outputs[1],bump.inputs['Height']);bump.invert=True
        else:
            link(mix.outputs[0],bs.inputs[0]);link(n.outputs[0],bump.inputs['Height'])
        link(bump.outputs[0],bs.inputs['Normal'])
    return name

def init():
    for a in [('black','#24292c',.38,.32),('steel','#92a0a3',.35,.68),('brass','#c99851',.29,.65),('white','#f7f4ea'),('glass','#ffffff'),('warm','#ffe1ae',.5,0,0,1,7),('cool','#e7f7ff',.5,0,0,1,5),('concrete','#adaaa1',.83,0,.75,8),('oak','#c79260',.49,0,.6,6),('walnut','#70442d',.46,0,.68,5)]:material(*a)

def getmat(m):
    if m not in mats:material(m,m)
    return mats[m]

def transform(p,r):return Matrix.LocRotScale(Vector(p),Euler(r),None)

@contextmanager
def frame(p,rot=(0,0,0)):
    global M
    old=M
    M=M@transform(p,rot)
    try:yield
    finally:M=old
@contextmanager
def group(name):
    global tag
    old=tag;tag=name
    try:yield
    finally:tag=old

def point(p):
    v=M@Vector(p)
    return warp(v) if warp else v

def start(name,pos=(0,0,0),angle=0,deform=None,collection=None):
    global parent,local_root,warp
    parent=bpy.data.collections.new(name)
    (collection or bpy.context.scene.collection).children.link(parent)
    local_root=transform(pos,(0,0,angle))
    warp=deform
def put(name,data,xf=None):
    ob=bpy.data.objects.new(name,data)
    parent.objects.link(ob)
    ob.matrix_world=local_root if xf is None else local_root@xf
    return ob

def flush():
    for (name,transparent),(vs,fs,indices,slots) in cache.items():
        if not fs:continue
        lbl=parent.name+' · '+name+(' · clear' if transparent else '')
        mesh=bpy.data.meshes.new(lbl)
        mesh.from_pydata(vs,[],fs)
        for m in slots:mesh.materials.append(getmat(m))
        mesh.polygons.foreach_set('material_index',indices)
        mesh.update()
        ob=put(lbl,mesh)
        if transparent:
            ob.display_type='WIRE';ob.visible_shadow=False
            ob['transparency']=1.0
    cache.clear()

def poly(verts,faces,mat):
    vs,fs,ids,slots=cache.setdefault((tag,mat=='glass'),([],[],[],{}))
    off=len(vs)
    vs.extend(point(p) for p in verts)
    fs.extend(tuple(off+i for i in face) for face in faces)
    ids.extend([slots.setdefault(mat,len(slots))]*len(faces))

def surface_mesh(verts, batches):
    """Batch faces with different finishes on the same opaque vertices."""
    vs,fs,ids,slots=cache.setdefault((tag,False),([],[],[],{}))
    off=len(vs)
    vs.extend(point(p) for p in verts)
    for faces,mat in batches:
        fs.extend(tuple(off+i for i in face) for face in faces)
        ids.extend([slots.setdefault(mat,len(slots))]*len(faces))

cube=[(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]
quads=[(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
def box(p,d,mat,rot=(0,0,0)):
    x,y,z=p;u,v,w=[a*.5 for a in d]
    if any(rot):
        r=Euler(rot).to_matrix()
        poly([r@Vector((a*u,b*v,c*w))+Vector(p) for a,b,c in cube],quads,mat)
    else:poly([(x+a*u,y+b*v,z+c*w) for a,b,c in cube],quads,mat)

@lru_cache(None)
def ring(n):return [(cos(tau*j/n),sin(tau*j/n)) for j in range(n)]
@lru_cache(None)
def strip(n,j=0):
    k=n*j
    return [(k+i,k+(i+1)%n,k+(i+1)%n+n,k+i+n) for i in range(n)]
def rod(a,b,radius,mat,n=10,r2=None):
    a,b=Vector(a),Vector(b)
    d=(b-a).normalized()
    if not d.length:return
    u=d.orthogonal().normalized();v=d.cross(u)
    pts=[u*co+v*si for co,si in ring(n)]
    poly([a+x*radius for x in pts]+[b+x*(radius if r2 is None else max(r2,.00001)) for x in pts],strip(n)+[tuple(reversed(range(n))),tuple(range(n,n*2))],mat)

def ball(p,r,mat,n=8,rings=5,rot=(0,0,0)):
    u,v,w=r; R=Euler(rot).to_matrix();c=Vector(p)
    vs=[c+R@Vector((0,0,-w))];fs=[]
    for j in range(1,rings):
        a=pi*j/rings-pi/2
        vs.extend(c+R@Vector((u*x*cos(a),v*y*cos(a),w*sin(a))) for x,y in ring(n))
        if j>1:fs.extend(tuple(x+1 for x in f) for f in strip(n,j-2))
    k=len(vs);vs.append(c+R@Vector((0,0,w)))
    for i in range(n):fs.extend([(0,1+(i+1)%n,i+1),(k,k-n+i,k-n+(i+1)%n)])
    poly(vs,fs,mat)

def light(p,watts,size,color=(1,.8,.61)):
    l=bpy.data.lights.new('Area','AREA');l.energy=watts;l.size=size;l.color=color
    xf=M.copy();xf.translation=point(p)
    put('Luminaire',l,xf)

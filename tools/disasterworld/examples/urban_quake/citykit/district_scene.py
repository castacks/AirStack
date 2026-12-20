"""Assemble a self-contained city with interchangeable building collections."""
import json,os,sys
from pathlib import Path
from math import pi,radians,sin,cos,tau,hypot
from random import Random
import bpy
from mathutils import Vector
root=Path(__file__).resolve().parent
sys.path[:0]=[str(root),str(root.parent)]
import build,geo,streets,street_props,landscape as land,plan,public_realm as realm
from geo import frame,group,box as b,rod,poly,ball
from landscape import tree,fixture,place,template,bed,table
out=Path(os.environ['CITY_DIR'])
k=int(os.getenv('LAYOUT',0))
name=plan.DISTRICTS[k]
level=0 if os.getenv('CONDITION')=='intact' else int(os.getenv('LEVEL',k+1 if os.getenv('CONDITION')=='quake' else 0))
if level not in range(4):raise ValueError('LEVEL must be 0, 1, 2 or 3')
quake=level>0
stage=['intact','light','moderate','major'][level]
slug=name+'-'+stage
parks=plan.parks(k)
BRIDGES=(1,4,6,9,11)

def avenue(x,y,angle):
    key=round(x*7+y*13)+int(bool(angle))*91
    rr=Random(f'{plan.SEED}/{k}/street/{key}/{x}/{y}')
    index=rr.randrange(16)
    damaged=quake and rr.random()<(.041,.17,.36)[level-1]
    grade=rr.randint(1,level) if damaged else 0
    place(template(('street',index,grade),realm.strip,index,grade),x,y,0,angle)

def standard_block(seed,hit):
    streets.paving(2 if hit else 0,seed)
    streets.alley(seed,hit,fixture=fixture)
    realm.alley_detail(seed,hit)
    for half in range(2):
        with frame((0,0,0),(0,0,pi*half)):
            for x,y in [(-10.43,-32.544),(21.64,-32.571),(32.622,-21.835),(32.622,11.885)]:
                fixture(realm.tree_grate,x,y,0,0)
                # Street-facing walls run along the 30 m half-block boundary.
                wall = (30-x, 0) if x>30 else (0, -30-y)
                tree(x,y,seed+half+round(y),.787+.11*(seed%4),.012,wall=wall)
            with frame((-33.11,-33.093,0)):streets.signal(True,.86 if hit and not half else 0)
            with frame((33.11,-33.093,0),(0,0,pi/2)):streets.signal(False,0)
            fixture(streets.hydrant,-28.13,-33.22,0,0)


def roadside(address,seed):
    """These must be unique instances. Buildings in blocks sharing pavement
    can fail at opposite ends, and a fixture may be hit by a neighbour."""
    rng=Random(f'{address}/cars')
    for half in range(2):
        with frame((0,0,0),(0,0,pi*half)):
            for x,y,ang in ((32.93,-8.28,pi/2),(32.93,24.51,pi/2),(-6.31,-33.05,0),(25.81,-33.05,0)):
                lamp=place(template(('lamp',(False,)),streets.lamp,False),x,y,0,ang)
                lamp['target_kind']='lamp'
            for x,y,az in [(-9.42,-35.374,pi),(-3.38,-35.374,pi),(19.09,-35.374,pi),(25.21,-35.374,pi),
                           (35.41,-24.47,-pi/2),(35.41,-18.87,-pi/2),(35.41,-12.24,-pi/2),
                           (35.41,9.51,-pi/2),(35.41,15.27,-pi/2),(35.41,21.71,-pi/2)]:
                if rng.random()<.39:continue
                style=rng.randrange(3)
                if Random(f'pickup/{seed}/{x}/{y}/{half}').random()<.13:style=3
                color=rng.choice(streets.AUTO)
                vehicle=template(('car',color,style,False),streets.car,color,style,False)
                ob=place(vehicle,x,y,-.15,az+rng.uniform(-.03,.03))
                ob['target_kind']='car'
                ob['model']=style
                ob['coat']=color


def resolve_impacts(rows):
    import urban_impacts
    return urban_impacts.apply(bpy.context.scene,rows,out/(slug+'.impacts.json'))

def shelter():
    realm.shelter_details()
    for x in (-2.429,2.429):
        for y in (-.963,.964):
            b((x,y,1.324),(.097,.099,2.648),land.IRON)
        b((x,0,1.378),(.063,1.87,2.328),'glass')
        b((x,.529,1.392),(.089,.787,1.45),'#346459')
    b((0,.983,1.374),(4.799,.054,2.374),'glass')
    b((0,.022,2.666),(5.269,2.379,.168),land.IRON)
    b((0,-1.181,2.679),(5.304,.084,.287),'#317169')
    for x in (-1.034,1.034):fixture(streets.bench,x,.514,0,.013)
    rod((3.247,-.842,0),(3.247,-.842,2.81),.058,land.IRON)
    b((3.247,-.842,2.447),(.568,.105,.725),'#278299')

def plaza(num):
    b((0,0,.017),(60,60,.035),land.STONE)
    for s in (-1,1):
        for j in range(8):tree(s*25,j*6.046-21,num+j,.93)
        bed(s*21.58,0,2.56,40.27,num)
    if num%2:
        for i in range(-6,7):
            for j in (-1,1):
                b((3.088*i,j*16,.052),(.115,6.07,.013),land.WHITE)
                if (i+j+num)%4:
                    color=streets.AUTO[(i+j)%7]
                    car=template(('car',color,i%3,False),streets.car,color,i%3)
                    place(car,3.088*i+1.456,j*15.924,.046,j*pi/2)
        for s in (-1,1):fixture(shelter,s*11,-26.54,0,.041)
    else:
        for i in (-1,1):
            for j in (-1,1):
                with frame((i*12,j*12,.041)):land.pavilion(11.03,9.212)
                for t in (-1,1):table(i*12+t*2.822,j*12,True)
        land.fountain(0,0,6.327,False)
        for j in range(4):fixture(streets.bike,6+j*1.22,26.12,0,.047)

def bank(y):return -40+4.82*sin(y*.015)+1.89*sin(y*.047)
def waterfront():
    with group('Canal and quay walls'):
        b((-40,0,-1.27),(64,1000,.081),'channel')
        for j in range(200):
            y=-500+5*j
            a,c=bank(y),bank(y+5)
            for s in (-1,1):
                u,v=-40+34*s,-40+16*s
                p,q=a+13*s,c+13*s
                vertices=[(x,t,z) for z in (-1.59,.041) for x,t in [(p,y),(u,y),(u,y+5),(q,y+5)]]
                poly(vertices,[(4,5,6,7),(0,4,7,3),(1,2,6,5)],'quay')
                rod((p,y,-1.12),(q,y+5,-1.12),.087,'#414638',7)
                b(((u+p)/2,y,.0425),(abs(u-p),.023,.003),'#655f57')
                if j%4==0:
                    for dx in (-.26,.26):
                        rod((p-s*.18,y+dx,-1.45),(p-s*.18,y+dx,.49),.032,'steel',8)
                        rod((p-s*.18,y+dx,.49),(p+s*.24,y+dx,.081),.032,'steel',8)
                    for n in range(6):
                        h=.28-.289*n
                        rod((p-s*.18,y-.258,h),(p-s*.18,y+.258,h),.022,'steel',7)
                # Coping and a dark timber handrail along the changing waterline.
                for z,r,color in ((.08,.139,land.PALE),(1.04,.052,land.IRON),(.482,.034,land.IRON)):
                    rod((p,y,z),(q,y+5,z),r,color,7)
                rod((p,y,.02),(p,y,1.07),.059,land.IRON)
                rod(((p+q)/2,y+2.5,.02),((p+q)/2,y+2.5,1.07),.042,land.IRON)
                if min(abs(y+480-jj*80) for jj in BRIDGES)>10:
                    if j%2:tree(-40+s*29.084,y,j+2*s,1.032)
                    if j%3==0:fixture(streets.bench,p+4.123*s,y,-s*pi/2,.047)
                    if j%4==0:fixture(streets.lamp,p+s*1.43,y,0,.041,quake and j%48==0)
        for j in BRIDGES:
            y=-480+80*j
            b((-40,y,.231),(68,16.27,.361),'concrete')
            b((-40,y,.428),(68,11.983,.041),'tarmac')
            for s in (-1,1):
                b((-40,y+s*7,.502),(68,2.057,.178),land.LIME)
                b((-40,y+s*.111,.459),(68,.114,.011),streets.YELLOW)
                for z in (.773,1.166,1.619):b((-40,y+s*7.99,z),(68,.088,.088),land.IRON)
                for i in range(35):b((-74+i*2,y+s*7.99,1.089),(.084,.091,1.083),land.IRON)
                for i in (-1,1):
                    x=-40+s*12
                    rod((x,y+i*4.862,-1.436),(x,y+i*4.862,.287),1.112,'concrete',12)
                # Ramp down to the adjacent street intersection.
                with frame((-40+34*s,y,.447),(0,s*.099,0)):
                    b((3*s,0,-.091),(6.05,11.994,.182),'tarmac')
        for j in range(12):
            if j not in BRIDGES:
                for s in (-1,1):
                    with frame((-40+s*29.58,-480+j*80,.056),(0,0,pi/2)):
                        bed(0,0,6.593,3.059,j)
        for y in (-316,-211,59,213,331):
            u=bank(y)
            b((u-9,y,-.67),(3.575,19.992,.32),'treated timber')
            for m in range(87):
                v=y-9.87+.2295*m
                b((u-9,v,-.493),(3.56,.222,.046),'slats')
                for s in (-1,1):
                    rod((u-9+1.57*s,v,-.47),(u-9+1.57*s,v,-.465),.013,land.IRON,6)
            for j in range(4):
                v=y-7.5+j*5
                b((u-5,v,-.802),(5.512,.844,.26),land.WOOD)
                for x in (u-10.239,u-2.464):rod((x,v,-1.392),(x,v,.072),.143,land.IRON,8)

def build_land(rows=None):
    import alley_services
    lots={}
    for row in rows if rows is not None else plan.layout(plan.designs(),k,level=level):
        lots.setdefault(row["block"],{})[row["slot"]]=row
    land.init()
    geo.start('Public realm')
    # Street surface under the pads. Leave the full water channel free.
    if k==1:
        for a,c in ((-500,-74),(-6,500)):b(((a+c)/2,0,-.272),(c-a,1000,.244),'tarmac')
        waterfront()
    else:b((0,0,-.272),(1000,1000,.244),'tarmac')
    groups={(i+a,j+d):n for n,(i,j,w,h,_) in enumerate(plan.PARKS[k]) for a in range(w) for d in range(h)}
    def through(a,b):
        return a not in groups or groups[a]!=groups.get(b)
    for j in range(13):
        for i in range(12):
            if k==1 and i==5:continue
            if not through((i,j-1),(i,j)):continue
            x,y=plan.center(k,i,j)
            if k==2 and j==6:
                for s in (-1,1):b((x-14,s*.105,-.146),(80,.115,.006),streets.YELLOW)
                continue
            avenue(x,y-40,0)
    for j in range(12):
        for i in range(13):
            if not through((i-1,j),(i,j)):continue
            x,y=plan.center(k,i,j)
            avenue(x-40,y,pi/2)
    geo.flush()
    for i in range(12):
        for j in range(12):
            x,y=plan.center(k,i,j)
            if (i,j) in plan.open_spaces(k):continue
            seed=(i*7+j*11+k)%13
            hit=quake and (seed<(1,4,10)[level-1])
            block=template(('block',seed,hit),standard_block,seed,hit)
            angle=pi/2*int(plan.rotated(k,i,j))
            place(block,x,y,angle=angle)
            address=f'{chr(65+j)}{i+1:02}'
            with frame((x,y,0),(0,0,angle)):
                key=f'{plan.SEED}/{k}/{address}'
                site=dict(id=key,x=x,y=y,angle=angle,design=seed)
                anchors={n:dict(origin=(r['x'],r['y'],0),height=3.6*r['levels'],
                                asset_grade=2 if r['damage']=='major' else 0)
                         for n,r in lots[address].items()}
                alley_services.draw(site,anchors,hit,None)
                roadside(key,seed)
                street_props.frontage(key,lots[address],hit)
            if not plan.rotated(k,i,j) and i%3==1 and j%3==1:
                fixture(shelter,x+8,y-31.729,0,.022)
    if not k:
        for idx,(i,j) in enumerate(sorted(plan.PLAZAS)):
            x,y=plan.center(k,i,j)
            with frame((x,y,0)):
                b((0,0,-.122),(68,68,.244),land.LIME)
                plaza(idx)
            geo.flush()
    for idx,(kind,x,y,w,d,yaw) in enumerate(parks):
        geo.start(f'Park {idx+1:02} {kind}',(x,y,0),radians(yaw))
        geo.parent['area_m2']=w*d
        if kind not in ('terrace','pocket'):
            from park_design import sidewalk
            sidewalk(w,d)
        land.park(kind,w,d,idx+21+100*k,quake and (level==3 or idx%5==1))
        geo.flush()

linked=os.getenv('CITY_LINKS','0')=='1'

def assemble(rows):
    for batch in range(12):
        take=[r for r in rows if (int(r['code'][1:])-1)//100==batch]
        need={r['code']+' '+r['use']+' '+(r['damage'] if quake else 'intact'):r for r in take}
        with bpy.data.libraries.load(str(out/('pack%02d.blend'%batch)),link=linked) as (src,dst):
            assert set(need)<=set(src.collections),set(need)-set(src.collections)
            dst.collections=list(need)
        for c,r in zip(dst.collections,need.values()):
            assert c['code']==r['code']
            if not linked:
                if c.asset_data:c.asset_clear()
                c.use_fake_user=False
            block='Block '+r['block']
            parent=bpy.data.collections.get(block)
            if not parent:
                parent=bpy.data.collections.new(block)
                bpy.context.scene.collection.children.link(parent)
            ob=bpy.data.objects.new(r['code']+' '+r['use'],None)
            parent.objects.link(ob)
            ob.instance_type='COLLECTION'
            ob.instance_collection=c
            ob.empty_display_size=.34
            ob.location=(r['x'],r['y'],0)
            ob.rotation_euler.z=radians(r['yaw'])
            ob['parcel']=r['block']
            ob['state']=c['condition']
        print('APPEND',batch,len(need),flush=True)

    if linked:
        for lib in bpy.data.libraries:
            lib.filepath='//'+Path(lib.filepath).name

def cameras():
    scene=bpy.context.scene
    build.cameras=bpy.data.collections.new('Views')
    scene.collection.children.link(build.cameras)
    scene.camera=build.camera('District',(0,-818,973),(0,0,0),ortho=1207)
    scene.camera.data.clip_end=3000
    camera=build.camera('Plan',(0,0,840),(0,0,0),ortho=1003)
    camera.rotation_euler=(0,0,0)
    if k==1:
        build.camera('Waterfront',(-58,-34,7),(-42,47,2),22)
        build.camera('Canal',(-113,-126,102),(-40,-12,0),31)
    for kind,x,y,w,d,yaw in parks:
        if kind=='metropolitan':
            build.camera('Lake crossing',(x+18,y-13,2.1),(x+43,y-12,1.7),25)
            build.camera('Common lawn',(x-25,y-16,1.75),(x+7,y+19,4),25)
        if kind=='lake':build.camera('Wetland walk',(x-12,y-6,2.1),(x+7,y-4,2),23)
        if build.cameras.objects.get(kind):continue
        build.camera(kind,(x+w*.367,y-d*.817,max(w,d)*.87),(x,y,.07),26)
    build.camera('Street',(0,-5,1.61),(44,-8,5),25)
    if k==2 and plan.SEED==23:
        build.camera('Service lane approach',(5.68,-235.31,1.55),(12.71,-232.53,1.32),27)
        build.camera('Corner seating',(49.85,-235.89,1.67),(43.49,-232.57,1.13),28)
    scene['scenario']=level
    scene['damage_seed']=str(plan.SEED)
    scene['district']=name
    scene['condition']=stage
    scene['parks']=len(parks)
    scene['footprint_m']=1000
    if bpy.context.screen:
        for area in bpy.context.screen.areas:
            if area.type=='VIEW_3D':
                v=area.spaces.active
                v.shading.color_type='MATERIAL'
                v.overlay.show_overlays=False
                v.region_3d.view_distance=952
                v.region_3d.view_rotation=Vector((-.42,1,-1.18)).to_track_quat('-Z','Y')

if __name__=='__main__':
    build.setup()
    rows=plan.layout(plan.designs(),k,level=level)
    build_land(rows)
    print('LAND',slug,flush=True)
    if not os.getenv('LAND_ONLY'):
        assemble(rows)
        resolve_impacts(rows)
    cameras()
    print('SAVE',slug,len(bpy.data.objects),len(bpy.data.meshes),flush=True)
    import surface_finish
    surface_finish.apply()
    bpy.ops.wm.save_as_mainfile(filepath=str(out/(slug+'.blend')),compress=True,relative_remap=False)

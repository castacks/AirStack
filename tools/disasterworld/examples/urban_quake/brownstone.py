"""Six original row houses, raised entries above garden flats. Local units are metres."""
from math import pi, sin, cos, hypot, atan2
from random import Random
import interiors as f
import annex
from geo import box, rod, ball, poly, frame, group, light, material

iron='#242928'
cream='#eee4cb'
gold='#c19357'
dark='#342921'
patina='#42584e'
BRICK=('#a45b40','#874936','#ad6f53','#c48b60','#a95c41','#854a33')
LIGHT=('#c58b64','#af7158','#d3996f','#e7bc8b','#d39365','#b57958')
WOOD=('#234339','#65352d','#23353c','#743532','#28403d','#2f3643')


def block(x,y,z,w,d,h,m):
    box((x,y,z),(w,d,h),m)


def span(a,b,y,d,z1,z2,m):
    if b>a and z2>z1:
        block((a+b)/2,y,(z1+z2)/2,b-a,d,z2-z1,m)


def extrusion(points,a,b,mat,flat=False):
    """Extrude a polygon in XZ, or in XY for bay bases and lids."""
    n=len(points)
    vs=[(x,z,v) if flat else (x,v,z) for v in (a,b) for x,z in points]
    faces=[tuple(range(n)),tuple(reversed(range(n,2*n)))]
    faces += [(i,n+i,n+(i+1)%n,(i+1)%n) for i in range(n)]
    if flat: faces=[tuple(reversed(face)) for face in faces]
    poly(vs,faces,mat)


def arch(x,z,r,stone,trim,is_door=False,tall=.44):
    # Fanlight. The radial cuts between voussoirs follow the actual arch.
    n=13 if is_door else 9
    def pos(a,dr=0):
        return (x+(r+dr)*cos(a),z+(tall+dr)*sin(a))
    for j in range(n):
        a=pi*j/n
        b=pi*(j+1)/n
        u,v=pos(a),pos(b)
        extrusion([u,(u[0],3.34),(v[0],3.34),v],0,.26,stone)
        dr=.216 if j==n//2 else .142
        extrusion([pos(a+.004),pos(a+.004,dr),pos(b-.004,dr),pos(b-.004)],
                  -.222 if j==n//2 else -.169,.003,trim if j%2==0 else stone)
        rod((u[0],-.002,u[1]),(v[0],-.002,v[1]),.032,iron,6)
        poly([(x,.034,z),(u[0],.034,u[1]),(v[0],.034,v[1])],[(0,1,2)],'glass')
        if j>0 and j%2:
            rod((x,-.011,z),(u[0],-.011,u[1]),.016,gold if is_door else iron,6)
    block(x,-.013,z,2*r,.108,.091,iron)
    for a in (-1,1):
        block(x+a*(r+.071),-.092,z-.049,.274,.285,.11,trim)


def sash(x,w,base,top,trim,pale=True):
    block(x,.074,(top+base)/2,w,.01,top-base,'glass')
    color=cream if pale else iron
    for a in (-1,1):
        span(x+a*(w/2-.037)-.037,x+a*(w/2-.037)+.037,.048,.128,base,top,color)
        block(x+a*(w/2+.04),-.039,(base+top)/2,.076,.136,top-base,trim)
    for z in (base,(top+base)/2+.159,top):
        block(x,.021,z,w,.107,.076,color)
    block(x,.042,(base+top)/2,.037,.084,top-base,color)
    block(x,-.072,base-.062,w+.24,.323,.131,trim)
    block(x,-.063,base-.149,w+.096,.253,.054,trim)


def doorway(x,k,l,stone,trim):
    w=1.362
    r=w/2
    h=2.392 if l else 2.198
    door=WOOD[k]
    arch(x,h,r,stone,trim,True,.639 if l else .427)
    for sign in (-1,1):
        xx=x+sign*.337
        block(xx,.05,h/2,.674,.114,h,door)
        for z,hh in ((.487,.626),(h-.803,1.202)):
            block(xx,-.019,z,.504,.061,hh,'walnut')
            block(xx,-.058,z,.409,.023,hh-.082,door)
            if z>1:
                block(xx,-.083,z,.341,.046,hh-.179,door)
        block(xx,-.049,.968,.296,.041,.064,'brass')
        ball((x+sign*.089,-.083,1.083),(.049,.063,.049),'brass')
        xx=x+sign*(r+.174)
        block(xx,-.109,h/2,.212,.279,h,stone)
        for z,ww,hh in ((.124,.346,.248),(.311,.274,.108),(h-.234,.291,.098),(h-.132,.351,.096)):
            block(xx,-.175,z,ww,.329,hh,trim)
        if l:
            rod((xx,-.123,1.576),(xx,-.123,h-.281),.127,trim,12)
            rod((xx,-.123,.361),(xx,-.123,1.581),.127,trim,12)
    if l:
        block(x,-.081,2.17,.694,.062,.183,dark)
        for xx in (x-1.083,x+1.083):
            block(xx,-.091,1.918,.117,.195,.363,iron)
            rod((xx,-.177,1.886),(xx,-.371,1.886),.027,iron,8)
            rod((xx,-.356,1.877),(xx,-.356,2.126),.084,'warm',6,.121)
            rod((xx,-.356,2.122),(xx,-.356,2.243),.151,iron,6,.025)
            for sign in (-1,1):
                rod((xx+sign*.084,-.369,1.877),(xx+sign*.113,-.369,2.126),.013,iron,5)


def post(x,y,z,tall=1.088):
    block(x,y,z+tall/2,.129,.129,tall,iron)
    for dz,w in ((.085,.199),(.217,.146),(tall-.143,.171),(tall,.195)):
        block(x,y,z+dz,w,w,.081,iron)
    ball((x,y,z+tall+.096),(.082,.082,.107),'brass',8,4)


def railing(a,b,count,h=.964):
    ax,ay,az=a
    bx,by,bz=b
    for dz,r in ((h,.037),(.186,.021),(h-.147,.019)):
        rod((ax,ay,az+dz),(bx,by,bz+dz),r,iron,8)
    for j in range(count):
        t=(j+.5)/count
        x,y,z=ax+t*(bx-ax),ay+t*(by-ay),az+t*(bz-az)
        rod((x,y,z+.166),(x,y,z+h),.017,iron,6)
        if j%2:
            rod((x,y,z+.431),(x,y,z+.566),.047,iron,6,.018)


def stoop(x,stone,trim,g):
    start,end=x-5.764,x-.824
    # A 1.28 m clear flight, parallel to the public pavement.
    span(end,x+.871,-1.494,2.996,3.36,3.6,stone)
    span(end-.054,x+.919,-1.508,3.057,3.494,3.579,trim)
    for xx in (end+.124,x+.741):
        block(xx,-2.776,1.676,.254,.254,3.352,stone)
        for z in (.183,3.203): block(xx,-2.776,z,.372,.372,.381,trim)
    for j in range(19):
        xx=start+j*.26
        h=.18*(j+1)
        span(xx,end,-2.316,1.347,h-.181,h,stone)
        span(xx-.019,xx+.247,-2.316,1.408,h-.038,h,trim)
    for yy in (-2.927,-1.705):
        post(start+.081,yy,.18)
        post(end+.05,yy,3.6)
        if not(g>=2 and yy< -2):
            railing((start+.081,yy,.18),(end+.05,yy,3.6),38)
        else:
            railing((start+.081,yy,.18),(start+2.26,yy,1.69),16)
            railing((end-1.56,yy,2.473),(end+.05,yy,3.6),12)
    railing((end,-2.927,3.6),(x+.791,-2.927,3.6),12)
    railing((x+.791,-2.927,3.6),(x+.791,-.176,3.6),19)
    railing((end,-1.705,3.6),(end,-.206,3.6),11)
    post(x+.791,-2.927,3.6)


def bay(x,l,stone,trim,k,last):
    # Projected trapezoidal oriel with genuine transparent side lights.
    a=.872 if k%2 else .827
    reach=1.036 if k<3 else .917
    pts=[(x-1.921,.031),(x-1.921+a,-reach),(x+1.921-a,-reach),(x+1.921,.031)]
    extrusion(pts,-.234,.01,stone,True)
    extrusion(pts,3.306,3.6,stone,True)
    for j,((ax,ay),(bx,by)) in enumerate(zip(pts,pts[1:])):
        width=hypot(bx-ax,by-ay)
        with frame(((ax+bx)/2,(ay+by)/2,0),rot=(0,0,atan2(by-ay,bx-ax))):
            span(-width/2,width/2,.103,.209,0,.659,stone)
            span(-width/2,width/2,.103,.209,2.8,3.34,stone)
            for sign in (-1,1):
                xx=sign*(width/2-.072)
                block(xx,.062,1.721,.149,.207,2.244,stone)
                rod((xx,-.017,.675),(xx,-.017,2.842),.065,trim,10)
                block(xx,-.03,2.779,.198,.21,.122,trim)
            w=width-.266
            if j==1:
                for sign in (-1,1):
                    sash(sign*w*.25,w*.5,.665,2.794,trim,k%2)
            else: sash(0,w,.665,2.794,trim,k%2)
            for z,h,d in ((.052,.12,.141),(.539,.079,.158),(2.885,.115,.149),(3.215,.092,.187),(3.347,.097,.245)):
                block(0,-.022,z,width+.093,d,h,trim)
            for u in (-1,1):
                block(u*width*.229,-.022,.29,width*.392,.074,.271,trim)
                block(u*width*.229,-.062,.29,width*.321,.049,.192,stone)
            if last:
                railing((-width/2,0,3.6),(width/2,0,3.6),int(width/.138),.812)
                post(-width/2,0,3.6,.83)
    if l==1:
        for q in (-1,1):
            xx=x+q*.842
            extrusion_y=[(-.865,-.178),(0,-.178),(0,-.791),(-.274,-.562)]
            with frame((xx,0,0),rot=(0,0,pi/2)):
                extrusion(extrusion_y,-.127,.127,trim)


def cornice(a,b,stone,trim,metal):
    for h,z,d,m in ((.102,3.039,.187,trim),(.261,3.225,.224,stone),(.115,3.394,.44,trim),
                    (.108,3.503,.549,metal),(.109,3.623,.467,metal),(.052,3.694,.636,metal)):
        span(a,b,-d/2+.025,d,z-h/2,z+h/2,m)
    count=max(2,round((b-a)/.462))
    for j in range(count):
        x=a+(j+.5)*(b-a)/count
        block(x,-.255,3.202,.118,.274,.284,metal)
        block(x,-.297,3.303,.176,.285,.114,metal)
        block(x,-.21,3.061,.142,.247,.099,metal)
        rod((x-.073,-.32,3.163),(x+.073,-.32,3.163),.08,metal,10)


def fissure(x,z,extent,rng):
    for j in range(17):
        xx=x+rng.uniform(-.082,.15)
        zz=z+extent/17
        rod((x,-.026,z),(xx,-.026,zz),.022-j*.00087,'#312523',4)
        if j in (4,10):
            rod((x,-.024,z),(x-.183,-.024,z+.209),.011,'#312523',5)
        x,z=xx,zz

def front(s,l,g,j,k,rng):
    half=s.width/6
    top=l==s.levels-1
    stone=material('Row sandstone %d'%k,BRICK[k],.85,noise=.63,scale=6)
    trim=material('Row carved brownstone %d'%k,LIGHT[k],.75,noise=.36,scale=9)
    panel=material('Row coursed masonry %d'%k,BRICK[k],.78,noise=.46,scale=7,brick=1)
    body=panel if k>=3 and l>0 else stone
    x=2.22
    major=(g>=3 and j==1 and (top or (s.index==8 and l==2)))
    broken=major or (g>=2 and j==1 and top)
    loc=g if j==1 else max(0,g-1)
    with frame((0,-7,0)):
        if l==0: stoop(x,stone,trim,loc)
        # Separate storey piers around real openings; no sheets behind windows.
        openings=[]
        raised=(l==1 or (l==2 and k<3 and not top))
        if major:
            # Remaining left window and a jagged taper of exposed stone.
            openings=[(-2.294,1.231)]
            edge=-1.488
            for q in range(19):
                z=q*3.34/19
                out=edge+.13+3.81*(1-q/19)+rng.uniform(-.147,.224)
                span(edge,out,.137,.274,z,z+3.34/19,body)
                span(out-.06,out+rng.uniform(.049,.207),.097,.257,z,z+.166,trim if q%3 else stone)
                if q%3==0:
                    rod((out-.133,.119,z+.06),(out+.249,.112,z+.013),.018,iron,6)
        elif raised:
            openings=[(-1.136,3.842)]
            edge=half
        else:
            openings=[(-2.241,1.316),(-.015,1.316)]
            edge=half
        if not major:
            openings.append((x,1.362 if l<=1 else 1.316))
        left=-half
        for xx,w in openings:
            a,b=xx-w/2,xx+w/2
            span(left,a,.13,.26,0,3.34,body)
            left=b
            if xx==x and l<=1:
                doorway(x,k,l,stone,trim)
            elif raised and xx<0:
                bay(xx,l,stone,trim,k,l==s.levels-2 or k>=3)
            else:
                base=.765 if l==0 else .617
                h=2.465 if l else 2.239
                span(a,b,.13,.26,0,base,body)
                if l or k%2:
                    arch(xx,h,w/2,body,trim,tall=.388 if top else .496)
                else:
                    span(a,b,.13,.26,h,3.34,stone)
                    block(xx,-.076,h+.073,w+.247,.251,.208,trim)
                sash(xx,w,base,h,trim,k%2)
                for q in (-1,1):
                    block(xx+q*.494,-.084,base-.239,.147,.203,.239,trim)
        span(left,edge,.13,.26,0,3.34,body)
        for z,h,d in ((.062,.126,.089),(.164,.068,.116)):
            span(-half,edge if not major else 2.29,-.051,d,z-h/2,z+h/2,trim)
        # Rusticated first-storey corner quoin blocks and fluted upper pilasters.
        for sign in (-1,1):
            if major and sign>0:continue
            for t in range(8):
                width=.421-.113*(t%2) if l==0 else .254
                block(sign*(half-width*.5),-.051,.209+t*.417,width,.117,.408,trim)
            if l:
                for u in (-1,0,1):
                    xx=sign*(half-.123)+u*.066
                    rod((xx,-.111,.213),(xx,-.111,2.954),.021,stone,6)
        if top:
            end=edge if not broken or major else .712
            cornice(-half,end,stone,trim,patina if k%3 else dark)
            if broken and not major:
                for q in range(8):
                    block(end+.214+q*.312,-.068,3.274,.312,.201,rng.uniform(.092,.244),stone)
                with frame((end,-.067,3.216),rot=(.171,.973,0)):
                    block(.556,0,0,1.299,.264,.137,trim)
                    block(.546,-.157,.094,1.257,.147,.071,patina)
            if not broken:
                # Raised centre cartouche over the crowning metal cap.
                for z,d,w,h,m in ((3.763,.293,1.898,.152,patina),(3.909,.232,1.467,.232,patina),
                                  (4.078,.301,1.629,.099,patina),(4.172,.264,1.286,.112,patina)):
                    block(0,-.117,z,w,d,h,m)
        if loc:
            fissure(-half+.321,.086,2.602,rng)
            if not major: fissure(.969,.794,2.281,rng)
        if l==0:
            for a,b in ((-half,-2.978),(-1.507,-.741),(.71,1.44),(2.954,half)):
                for t in range(9):
                    span(a,b,-.025,.059,.149+.351*t,.482+.351*t,stone)


def decorate(w,l,m):
    for side in (-1,1):
        x=side*(w-.135)
        block(x,1.228,.521,.096,15.93,1.039,m)
        for z,d in ((.085,.15),(.943,.113),(1.064,.14),(3.202,.172),(3.271,.232)):
            block(x,1.228,z,d,15.95,.089,cream)
        for q in range(14):
            yy=-6.053+q*1.128
            block(side*(w-.19),yy,.517,.043,.909,.591,cream)
            block(side*(w-.22),yy,.517,.026,.841,.514,m)


def pendant(x,y,m,failed):
    z=2.196 if failed else 2.536
    rod((x,y,z),(x,y,3.34),.021,'brass',8)
    rod((x,y,3.269),(x,y,3.34),.172,m,12,.221)
    ball((x,y,z),(.143,.143,.154),'brass')
    for q in range(5):
        a=q*2*pi/5
        xx,yy=x+.581*cos(a),y+.581*sin(a)
        rod((x,y,z),(xx,yy,z-.183),.026,'brass',7)
        rod((xx,yy,z-.183),(xx,yy,z+.009),.024,'brass',7)
        ball((xx,yy,z+.063),(.123,.123,.149),cream if failed and q not in (1,3) else 'warm',n=10,rings=5)
    # Two of the bulbs stay lit on dropped chandeliers.
    light((x,y,z-.199),108 if failed else 291,2.23,(1,.75,.527))


def hearth(y,w,m):
    with frame((-w+.203,y,0),rot=(0,0,pi/2)):
        block(0,-.103,1.67,2.114,.277,3.34,m)
        block(0,-.245,.638,1.23,.141,1.122,dark)
        for sign in (-1,1):
            block(sign*.724,-.299,.644,.294,.295,1.224,cream)
            for q in (-1,0,1):
                xx=sign*.724+.069*q
                rod((xx,-.444,.12),(xx,-.444,1.19),.022,'oak',8)
        block(0,-.353,.075,2.012,.737,.15,'concrete')
        for z,ww,d,h in ((1.193,1.934,.389,.194),(1.331,2.132,.517,.088),(1.432,2.242,.634,.113)):
            block(0,-.327,z,ww,d,h,cream)
        for q in (-1,0,1):
            rod((-.432,-.438+q*.066,.234),(.443,-.412+q*.063,.203),.068,'walnut',8)
        f.art(0,-.304,2.291,1.339,1.396)
        for xx in (-.859,.859):
            f.cyl(xx,-.412,1.49,.095,.18,'brass')
            f.cyl(xx,-.412,1.668,.036,.262,cream)
        for xx in (-1.947,1.947): f.shelving(xx,-.193,1.491,'boxes')


def pianoforte(x,y):
    with frame((x,y,0),rot=(0,0,-pi/2)):
        block(0,0,.689,1.656,.442,1.378,'walnut')
        block(0,0,1.394,1.713,.535,.073,dark)
        block(0,-.337,.701,1.686,.288,.137,dark)
        for q in range(49):
            xx=(q-24)*.0314
            block(xx,-.373,.787,.028,.187,.033,cream)
            if q%7 not in (2,6):block(xx+.0157,-.319,.821,.018,.117,.054,iron)
        for sign in (-1,1):
            block(sign*.779,-.406,.346,.069,.084,.684,'walnut')
            box((sign*.111,-.25,1.011),(.215,.039,.305),cream,rot=(-.186,0,0))
        f.desk(0,-.915,.973,.413,.47,'walnut')
        block(0,-.915,.514,.987,.421,.111,iron)


def sleeping(w,m,g):
    # Paneled bed alcove along party wall.
    with frame((-w+.287,-2.898,0),rot=(0,0,pi/2)):
        f.rug(0,-1.738,4.774,3.086,m)
        block(0,0,.769,2.732,.16,1.531,'walnut')
        for j in range(9):
            block(-1.192+j*.299,-.11,1.004,.276,.09,.932,m)
        block(0,-1.231,.202,2.638,2.41,.404,'oak')
        block(0,-1.231,.533,2.527,2.376,.258,cream)
        block(0,-1.514,.731,2.609,1.89,.166,'white')
        block(0,-2.106,.832,2.653,.611,.078,f.A)
        for sign in (-1,1):
            box((sign*.611,-.379,.838),(1.012,.539,.329),cream,rot=(.126,0,.047*sign))
            block(sign*1.86,-.416,.357,.758,.616,.719,'walnut')
            f.cyl(sign*1.86,-.416,.718,.083,.532,'brass')
            f.cyl(sign*1.86,-.416,1.109,.223,.271,'warm' if not g else cream,12,.181)
        if g>=2:
            with frame((0,-1.71,.937),rot=(-pi/2,0,.29)):f.art(0,0,0,1.891,1.141)
            f.fracture(-.44,-.133,1.38,1.85)
        else:f.art(0,-.108,2.264,1.891,1.141)
    f.desk(w-1.05,-2.833,.703,2.683)
    f.chair(w-1.931,-2.833,pi/2,g>=2)
    f.foliage(w-1.046,-2.123,.768,.68)


def salon(w,k,g):
    hearth(-2.946,w,f.T)
    f.rug(-.173,-2.936,4.019,5.073,'#904637' if k%2 else '#416159')
    f.sofa(.667,-2.857,-pi/2,3.029,f.T)
    f.sofa(-.754,-5.197,pi+.136,1.591,'#b97547')
    f.coffee(-.884,-2.951,g>=2)
    f.foliage(-w+.978,-5.936,0,1.147)
    if k%2: pianoforte(w-.564,-2.496)
    else:
        with frame((w-.519,-2.981,0),rot=(0,0,-pi/2)):
            f.millwork(0,0,2.56)
            f.art(0,-.026,2.16,1.56,1.51)
            f.foliage(.779,-.013,.962,.646)


def dining(w,k,g):
    # Separate galley and breakfast room.
    annex.passage(-w+.088,w-.088,.671,2.111,1.311,f.T)
    annex.passage(-w+.088,w-.088,9.071,1.516,1.373,f.T)
    block(-.809,.562,1.675,4.53,.13,3.326,f.T)
    f.art(-.793,.438,1.937,2.395,1.512)
    with frame((-w+.542,4.817,0),rot=(0,0,pi/2)):
        f.millwork(0,0,6.893)
        for q in range(8):
            xx=-2.861+.818*q
            if g>=2 and q in (2,3):
                with frame((xx,-.31,1.43),rot=(.57,.19,-.11)):
                    block(0,0,0,.807,.394,1.062,cream)
                    block(0,-.22,-.33,.167,.044,.038,'brass')
                continue
            block(xx,.079,2.319,.807,.394,1.062,cream)
            block(xx,-.136,1.993,.167,.044,.038,'brass')
        block(1.324,-.113,.972,1.462,.561,.048,iron)
        for a in (-1,1):
            for b in (-1,1):
                f.cyl(1.324+a*.291,-.117+b*.119,.999,.097,.021,'steel')
        block(-1.511,-.104,.976,1.016,.408,.044,'steel')
        f.cyl(-1.511,.115,.963,.027,.389,'steel')
        rod((-1.511,.115,1.352),(-1.511,-.148,1.352),.026,'steel')
        for t in range(3): f.cyl(-.674+t*.211,-.053,.96,.084,.262,f.T)
    f.desk(.103,4.832,1.415,3.346)
    for a in (-1,1):
        for j in (-1,0,1):
            f.chair(.103+1.019*a,4.832+1.048*j,-a*pi/2,g>1 and j==a)
            f.cyl(.103+.414*a,4.832+1.048*j,.768,.159,.031,cream,12)
    if g>=2:
        with frame((.036,4.476,.884),rot=(pi/2,0,-.39)):f.foliage(0,0,0,.487)
        for q in range(28):
            f.cube(f.Q.uniform(-1.49,1.76),f.Q.uniform(1.73,3.096),.037,.27,.137,.061,
                   f.Q.choice((cream,'oak','concrete')),f.Q.uniform(0,pi))
    else:f.foliage(.103,4.832,.768,.487)
    f.foliage(w-.896,7.539,0,1.41)

def service(s,l,g):
    """Shared rear landing and garden-level exit. No step through solid decks."""
    half=s.width/2
    annex.stair(l,patina)
    # Two washrooms, a short laundry and central through passage.
    for lo,hi in ((-half+.236,-6.156),(-5.997,-1.636),(1.671,5.407)):
        x=(lo+hi)/2
        annex.passage(lo,hi,11.675,x,1.046,patina)
        for end in (lo,hi):
            block(end,14.211,1.67,.149,5.213,3.34,cream)
        block(x,16.552,1.67,hi-lo,.163,3.34,cream)
        if hi>5:
            f.millwork(x,15.977,hi-lo-.49)
            for q in (-1,1):
                xx=x+.657*q
                block(xx,13.687,.526,1.207,.876,1.053,'white')
                rod((xx,13.235,.491),(xx,13.153,.491),.411,'steel',16)
                rod((xx,13.151,.491),(xx,13.126,.491),.322,iron,16)
                block(xx,13.24,.947,.352,.041,.101,iron)
        else:
            f.millwork(x-.811,15.999,1.386)
            ball((x-.811,15.948,.959),(.447,.193,.108),'white')
            block(x-.811,16.381,1.892,1.37,.06,1.411,'steel')
            block(x+.898,16.239,.501,.753,.425,.982,'white')
            ball((x+.908,15.641,.313),(.358,.532,.278),'white')
            ball((x+.908,15.612,.56),(.326,.457,.092),cream)
            block(x,12.964,.016,1.506,.874,.03,patina)
        annex.fitting(x,14.16,3.339,98)
    for x in (-half+.989,-1.346,half-.836):
        f.foliage(x,10.878,0,1.019)
    for x in (-7.261,0,7.361):
        annex.fitting(x,10.042,3.339,144 if not g or x<1 else 0)


def floor(s,l,grade):
    """Front, rooms and shared stair in the caller's floor-local frame."""
    rye=s.index==15
    w=s.width/6
    rng=Random(43611+s.index*23+l)
    saved=vars(f).copy()
    names='I L D T A R Q'.split()
    try:
        for j in (-1,0,1):
            k=j+1+3*rye
            g=grade if j==1 else max(0,grade-1)
            f.I,f.L,f.D=k,l,g>0
            f.T=('#24544d','#654139','#30475b','#713632','#2d5044','#324959')[k]
            f.A=('#b66b4a','#cd965c','#ae7451','#ca9852','#cb794d','#a65433')[k]
            f.R=Random(171+k*59+l)
            f.Q=Random(671+k*83+l)
            title='Row %d • L%d • '%(j+2,l+1)
            with frame((2*w*j,0,0)):
                with group(title+'Brownstone'):
                    front(s,l,grade,j,k,rng)
                with group(title+'Millwork'):
                    if j!=1:
                        block(w,1.16,1.67,.163,15.883,3.34,cream)
                    decorate(w,l,f.T)
                    dining(w,k,g)
                with group(title+'Apartment'):
                    if l==1 or (l==0 and k%2):
                        salon(w,k,g)
                    else:
                        sleeping(w,f.T,g)
                    pendant(-.586,-2.783,'brass',g>=2)
                    pendant(.104,4.826,'brass',g>=2)
                    if g:
                        f.fracture(-2.671,.484,.256,2.843)
                    if g>=2:
                        for q in range(43):
                            x=rng.uniform(-2.511,2.763)
                            y=rng.uniform(-6.482,-4.881)
                            r=rng.uniform(.03,.156)
                            ball((x,y,r*.267),(r,r*.561,r*.319),rng.choice((cream,'oak','concrete')),5,3)
                        box((-.586,-4.742,.109),(1.371,.241,.187),'walnut',rot=(.082,.01,.611))
        with group('L%d • Shared stair and washrooms'%(l+1)):
            service(s,l,grade)
    finally:
        for name in names:
            if name in saved: setattr(f,name,saved[name])
            else: vars(f).pop(name,None)


def views(s):
    x=s.width/3
    if s.index==15:
        return [(1,(x+2.326,-5.995,1.547),(x-1.924,-2.067,1.219),20),
                (2,(x+1.883,-5.932,1.391),(x-2.041,-2.441,1.197),20)]
    return [(1,(x+2.394,-5.819,1.545),(x-1.957,-2.461,1.362),20),
            (2,(2.773,1.371,1.577),(-1.123,5.087,1.241),21)]

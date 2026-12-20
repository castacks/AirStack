"""Two high-rise envelopes in local metres. All fittings are built from primitives."""
from math import pi, tau, sin, cos, hypot, atan2
from quake import failure
from geo import box, rod, poly, group, material, frame, ball

# Vertical datums and outer edges are shared with the host slab / wall builder.
def plan(s, l):
    if s.index == 1:
        return (14 if l < 4 else 12 if l < 13 else 10), -7.
    if s.index == 11:
        return (12 if l < 3 else 11 if l < 9 else 10), -7.
    return s.width / 2, -7.


TITANIUM = 'Meridian · satin aluminium'
GLACIER = 'Meridian · turquoise enamel'
NAVY = 'Meridian · graphite'
CREAM = 'Pearl · buff limestone'
OXIDE = 'Pearl · copper oxide'
PLUM = 'Pearl · bronze'
GILT = 'Pearl · gilt edging'


def finishes():
    for name,c,r,m,n in (
        (TITANIUM,'#d2dedd',.32,.44,.12),
        (GLACIER,'#378388',.31,.37,.2),
        (NAVY,'#1c3842',.39,.37,.1),
        (CREAM,'#dfcab0',.66,.03,.56),
        (OXIDE,'#49766d',.5,.45,.67),
        (PLUM,'#512f2e',.5,.37,.44),
        (GILT,'#cb9650',.31,.56,.21),
    ):
        material(name,c,rough=r,metal=m,noise=n,scale=6)


def beam(x0,z0,x1,z1,y,b,d,mat):
    dx,dz=x1-x0,z1-z0
    box(((x0+x1)/2,y,(z0+z1)/2),(b,d,hypot(dx,dz)),mat,rot=(0,atan2(dx,dz),0))


def terraces(s,l,w,grade):
    """Close any portion of the previous ceiling no longer under the tower."""
    if not l:
        return
    prior=plan(s,l-1)[0]
    depth=prior-w
    if depth<=0:
        return
    office=s.index==1
    rim=TITANIUM if office else CREAM
    for sign in (-1,1):
        x=sign*(w+depth/2)
        box((x,5,-.13),(depth,24,.26),'concrete')
        box((x,5,-.256),(depth-.005,23.995,.009),'white')
        for j in range(24):
            box((x,j-6.5,.021),(depth-.01,.983,.042),'#958e82')
        edge=sign*(prior-.06)
        box((edge,5,.115),(.2,24,.23),rim)
        for y in (-6.91,16.91):
            box((x,y,.49),(depth,.161,.94),rim)
            box((x,y,.98),(depth+.07,.218,.108),rim)
        if office:
            for z in (.41,.74,1.094):
                box((edge,5,z),(.052,24,.055),TITANIUM)
            for j in range(21):
                box((edge,-6.92+1.192*j,.61),(.072,.076,.97),NAVY)
            for y in (-3.,3.,9.,15.):
                box((x+sign*.31,y,.305),(.69,2.41,.55),NAVY)
                box((x+sign*.31,y,.571),(.63,2.33,.083),'#45382e')
                for k in range(7):
                    ball((x+sign*.31,y+(k-3)*.31,.748),(.298,.265,.29+.16*cos(k*2)),('#637044','#587556','#425d48')[k%3],6,4)
        else:
            for j in range(12):
                if grade>=3 and sign<0 and j==0 and l==3:
                    continue
                y=-6+2*j
                box((edge,y,.597),(.193,1.992,.78),'cladding11')
                box((edge,y,.974),(.32,1.992,.135),CREAM)
                box((edge,y,1.071),(.37,1.992,.062),OXIDE)


def blade(x,extension,slant):
    # Triangular return, one edge on a mullion. Continuous contrasting nosing.
    bottom=[(x-.077,-.091,0),(x+slant,-extension,0),(x+.077,-.091,0)]
    top=[(a,b,3.6) for a,b,_ in bottom]
    poly(bottom+top,[(2,1,0),(3,4,5),(0,1,4,3),(1,2,5,4),(2,0,3,5)],TITANIUM)
    box((x+slant,-extension,1.8),(.055,.058,3.6),GLACIER)


def office_elevation(s,l,width,front,grade):
    n=5 if front else 6
    spacing=width/n
    # Strong horizontal podium, narrow sun blades above. Leave the shop entrance free.
    for j in range(n):
        x=(j-(n-1)/2)*spacing
        if front and failure(s,l,j,0,grade):
            # A detached façade panel also takes its exterior blades.
            with frame((x-spacing*.4,-.32,3.49),(0,.59,.23)):
                box((.89,0,0),(1.87,.28,.109),TITANIUM)
                box((1.71,0,-.32),(.14,.26,.74),GLACIER)
            continue
        if grade>=2 and l<4 and front and (j==1 or (l==0 and j==0)):
            continue
        if front and l==0 and j==2:
            continue
        with frame((x,0,0)):
            if l<=3:
                for z in (3.19,3.44):
                    box((0,-.31,z),(spacing,.59,.095),TITANIUM)
                if j in (0,n-1):
                    box((0,-.25,1.72),(.21,.48,3.45),NAVY)
            else:
                # Narrow blades align with the two internal curtain wall mullions.
                for sign in (-1,1):
                    blade(sign*(spacing-.32)/6,.478+.106*cos(1.2*j),.107*sign)
                if l in (4,12,13,17):
                    box((0,-.29,3.404),(spacing,.54,.275),GLACIER)
                    box((0,-.58,3.52),(spacing,.06,.036),TITANIUM)
        if j==0:
            blade(-width/2+.056,.77,.099)
        blade(x+spacing/2-.056,.77,-.099)
    if not front and l>=4:
        # Paired diagrid frames on the side elevations. Reverse with each rise.
        a = l-4 if l<=12 else l-13
        for sign in (-1,1):
            start=sign*(width/2-.14)
            end=sign*(width/2-2*spacing)
            t=a%3
            if (a//3)%2:
                start,end=end,start
            u=start+(end-start)*t/3
            v=start+(end-start)*(t+1)/3
            beam(u,0,v,3.6,-.84,.223,.21,TITANIUM)
            if not t:
                box((u,-.561,0),(.388,.865,.42),NAVY)
                box((u,-.997,0),(.241,.083,.247),GLACIER)
            if l in (12,s.levels-1):
                box((v,-.57,3.51),(.38,.85,.36),NAVY)


def meridian(s,l,w,grade):
    office_elevation(s,l,2*w,True,grade)
    for sign in (-1,1):
        with frame((w*sign,5,0),rot=(0,0,sign*pi/2)):
            office_elevation(s,l,23.52,False,grade)
    if l==0:
        # Folded steel portal either side of the entrance canopy.
        for sign in (-1,1):
            if grade>=2 and sign<0:
                continue
            x=sign*2.99
            box((x,-7.495,1.8),(.38,.91,3.6),TITANIUM)
            box((x,-7.956,1.83),(.166,.041,3.36),GLACIER)
            box((x,-7.974,1.83),(.022,.035,3.31),'cool')
    if l in (3,12):
        box((0,-7.417,3.51),(2*w+.97,.95,.22),TITANIUM)
        box((0,-7.913,3.508),(2*w+.98,.066,.068),NAVY)
        for sign in (-1,1):
            box((sign*(w+.245),5,3.51),(.675,24.24,.218),TITANIUM)


def pearl_pier(x,width,major):
    d=.493 if major else .352
    box((x,-d/2+.01,1.8),(width,d,3.60),CREAM)
    for s in (-1,1):
        xx=x+s*width*.33
        box((xx,-d+.012,1.8),(.064,.079,3.6),GILT)
        box((x+s*width*.235,-d+.036,1.8),(.034,.089,3.6),PLUM)
    if major:
        box((x,-d-.03,1.83),(.083,.112,3.54),CREAM)


def sunburst(x,z,w):
    """Shallow gilded relief below the sill, in the face of a dark spandrel."""
    box((x,-.079,z),(w,.169,.718),PLUM)
    for k in range(-4,5):
        angle=k*.30
        beam(x,z-.25,x+.49*sin(angle),z-.25+.515*cos(angle),-.175,.032,.055,GILT)
    rod((x,-.183,z-.248),(x,-.215,z-.248),.087,GILT,n=12)
    for sign in (-1,1):
        for j in range(3):
            box((x+sign*(.62+j*.142),-.179,z-.065),(.074,.046,.413-j*.071),GILT)


def pearl(s,l,w,grade):
    n=5
    pitch=2*w/n
    failed = grade>=3 and l<=2
    for j in range(n):
        x=(j-2)*pitch
        # Keep decorative modules off the dropped corner and soft-storey void.
        if failed and (j<2 or l==1 and j<4):
            continue
        with frame((0,-7,0)):
            if l:
                sunburst(x,.411,2.48)
            elif j!=2:
                box((x,-.124,3.141),(pitch-.29,.278,.304),CREAM)
            if j==0:
                pearl_pier(-w+.241,.492,True)
            if j==4:
                pearl_pier(w-.241,.492,True)
            else:
                pearl_pier(x+pitch/2,.579 if l else .366,j in (1,2))
    # Ribbed side-wall pilasters on every second bay. Keep the windows clear.
    for sign in (-1,1):
        with frame((sign*w,5,0),rot=(0,0,sign*pi/2)):
            for k in (-2,0,2):
                if failed and sign<0 and k>0:
                    continue
                pearl_pier(k*3.92,.498,False)
    if l in (2,8,11) and not failed:
        for h,d,col in ((3.161,.334,PLUM),(3.31,.504,CREAM),(3.443,.597,GILT),(3.578,.716,OXIDE)):
            box((0,-7-d/2,h),(2*w+2*d,d,.14),col)
            for sign in (-1,1):
                box((sign*(w+d/2),5,h),(d,24,.14),col)
        for k in range(-int(w)+1,int(w)):
            box((k,-7.239,3.041),(.226,.477,.258),CREAM)
    if l==0 and grade<3:
        box((0,-8.034,2.686),(6.52,2.405,.176),PLUM)
        for h in (2.62,2.778):
            box((0,-9.258,h),(6.55,.094,.056),GILT)
        for k in range(-15,16):
            ball((k*.202,-9.235,2.69),(.039,.067,.042),'warm',6,4)
        for x in (-2.72,2.72):
            box((x,-8.181,2.562),(.142,1.92,.126),'warm')
    if l in (3,9):
        for sign in (-1,1):
            x=sign*(w-.53)
            box((x,-7.403,1.235),(.798,.832,2.469),CREAM)
            box((x,-7.461,2.539),(.934,.892,.172),OXIDE)
            rod((x,-7.461,2.6),(x,-7.461,3.62),.338,GILT,8,r2=.039)


def layer(s,l,grade):
    if s.index not in (1,11):
        return
    finishes()
    w=plan(s,l)[0]
    with group(f'L{l+1:02} · Tower trim and terraces'):
        terraces(s,l,w,grade)
        (meridian if s.index==1 else pearl)(s,l,w,grade)


def meridian_crown(grade):
    # A canted louver screen above the parapet. The roof remains open to the sky.
    for j in range(41):
        x=(j-20)*.48
        h=1.6+(.535*(x+9.6) if x<5.76 else 8.218-1.82*(x-5.76))
        if grade>=2 and j in (6,7,8):
            h*=.47
        box((x,-6.44,h/2),(.16,.39,h),TITANIUM,rot=(0,0,.28))
        box((x,-6.639,h*.5),(.071,.052,h),GLACIER)
        if j%2==0:
            rod((x,-6.39,h-.17),(x,-5.95,.05),.033,NAVY,6)
    for z in (.96,1.29):
        box((0,-6.221,z),(19.38,.11,.102),NAVY)
    for sign in (-1,1):
        for j in range(14):
            y=-6.15+.48*j
            h=(2.81 if sign>0 else 1.58)-j*.065
            box((sign*9.62,y,h/2),(.379,.16,h),TITANIUM)
    # A braced sail and spire above the right-hand service bay.
    x,y=5.96,-3.88
    box((x,y,.317),(1.414,1.52,.634),NAVY)
    rod((x,y,.47),(x,y,10.11),.376,TITANIUM,12,r2=.194)
    for sign in (-1,1):
        rod((x+sign*1.09,-6.35,.14),(x,y,9.6),.098,TITANIUM)
        rod((x+sign*.75,y+2.55,.05),(x,y,8.35),.063,NAVY)
    rod((x,y,9.75),(x,y,14.48),.18,NAVY,10,r2=.048)
    for z in (9.1,9.49,9.86):
        rod((x,y,z),(x,y,z+.151),.36,GLACIER,12)
    ball((x,y,14.49),(.102,.102,.121),'warm')
def clock():
    for r,d,c in ((1.29,.056,OXIDE),(1.212,.106,GILT),(1.126,.144,PLUM),(1.041,.166,'#f2e5c9')):
        rod((0,0,0),(0,-d,0),r,c,n=36)
    for k in range(12):
        a=k*tau/12
        box((.88*sin(a),-.183,.88*cos(a)),(.087 if k%3==0 else .052,.042,.192),PLUM,rot=(0,a,0))
    for a,d in ((-55*pi/180,.571),(60*pi/180,.791)):
        beam(0,0,sin(a)*d,cos(a)*d,-.211,.067,.051,PLUM)
    rod((0,-.224,0),(0,-.27,0),.086,GILT)


def copper_roof(half,top,bottom_z,top_z):
    pts=[(x*w,y*w,z) for w,z in ((half,bottom_z),(top,top_z))
         for x,y in ((-1,-1),(1,-1),(1,1),(-1,1))]
    poly(pts,[(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)],OXIDE)
    for side in range(4):
        with frame((0,0,0),rot=(0,0,side*pi/2)):
            for k in range(-4,4):
                rod((half*k/4,-half,bottom_z),(top*k/4,-top,top_z),.023,GILT,6)


def pearl_crown(grade):
    # Offset clock belfry on the vacant corner beside the water tank.
    with frame((-3.76,-3.921,0)):
        box((0,0,2.257),(4.89,4.89,4.514),'cladding11')
        for z,w,h,c in ((.216,5.448,.432,CREAM),(.563,5.132,.27,PLUM),
                         (1.131,5.19,.271,CREAM),(4.451,5.283,.29,CREAM),
                         (4.711,5.627,.23,OXIDE),(4.874,5.224,.131,GILT)):
            box((0,0,z),(w,w,h),c)
        for side in range(4):
            with frame((0,0,0),rot=(0,0,side*pi/2)):
                for sign in (-1,1):
                    x=sign*1.96
                    box((x,-2.452,2.721),(.514,.319,3.14),CREAM)
                    for k in (-1,0,1):
                        box((x+.128*k,-2.607,2.721),(.054,.062,3.12),GILT)
                with frame((0,-2.446,2.792)):
                    clock()
        copper_roof(2.736,1.372,4.904,6.708)
        box((0,0,7.285),(2.611,2.611,1.208),PLUM)
        for side in range(4):
            with frame((0,0,0),rot=(0,0,side*pi/2)):
                for k in range(7):
                    box((0,-1.337,6.797+k*.16),(2.036,.093,.085),OXIDE,rot=(.38,0,0))
                for x in (-1.132,1.132):
                    box((x,-1.286,7.22),(.217,.23,1.243),CREAM)
        box((0,0,7.912),(3.02,3.02,.246),GILT)
        copper_roof(1.661,.176,8.012,10.483)
        ball((0,0,10.56),(.272,.272,.322),GILT,n=12,rings=7)
        rod((0,0,10.77),(0,0,12.01),.088,GILT,8,r2=.008)
def crown(s,grade):
    if s.index in (1,11):
        finishes()
        with group('Skyline · spire' if s.index==1 else 'Skyline · clock and lantern'):
            (meridian_crown if s.index==1 else pearl_crown)(grade)

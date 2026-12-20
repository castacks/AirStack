"""Terrain recipe in world metres. Sampling the large grid also works outside Blender."""
from math import cos, sin, pi, hypot, ceil, floor
from copy import copy
from random import Random
from site_grading import adjust, grading

# Relative relief. The spectrum stays in physical metres when a map grows.
PROFILES = {'flat': 0., 'gentle': .48, 'rolling': 1., 'hilly': 1.72}


def prepare(plan, profile='rolling', seed=None):
    if profile not in PROFILES:
        raise ValueError('Unknown terrain profile')
    if seed is None:
        seed=plan['seed']
    rng=Random(f'dw/terrain/1/{seed}')
    scale=PROFILES[profile]*(.64 if plan['locality']=='urban' else 1.)
    # Broad, oblique ridges followed by nested spurs and swales. Paired waves
    # break up long parallel contours without putting bumps under every car.
    terms=[]
    angle=rng.uniform(-pi,pi)
    for length,amplitude in ((1510,10.6),(880,5.3),(495,2.4),(276,1.02),(148,.31),(82,.092)):
        for factor in (.82,.48):
            angle+=rng.uniform(.86,2.26)
            k=2*pi/(length*rng.uniform(.86,1.18))
            terms.append([k*cos(angle),k*sin(angle),rng.uniform(-pi,pi),scale*factor*amplitude])
    t=plan['terrain']=dict(version=1,profile=profile,seed=seed,terms=terms,pads=[])
    if not scale:return
    if plan['locality']=='suburban':
        grade=grading(t,plan['buildings'],natural)
        if grade:t['grading']=grade
    for b in plan['buildings']:
        x,y,_=b['origin']
        u,v=cos(b['yaw']),sin(b['yaw'])
        if 'lot' in b:
            w,d=b['lot']['w'],b['lot']['d']
            cx,cy=x-v*d/2,y+u*d/2
            # Grade the lot from the public end of its driveway. A broad lot
            # on a hillside can have very different heights at opposite ends.
            from suburb_homes import frontage, DRIVES
            lot=b['lot']
            if b['kind'] in DRIVES:
                driveway=frontage(b['kind'],lot['seed'])[1]
            elif b['kind'] in ('terrace','apartments'):
                side=Random(f"access/{lot['seed']}").choice((-1,1))
                driveway=side*(w/2-(2.75 if b['kind']=='terrace' else 3.6))
            else:
                driveway=-w/2+5.5
            z=natural(t,x+driveway*u,y+driveway*v)
            # On wide sites the service lane can be 40 m off centre. Share
            # the cut across the forecourt instead of anchoring a whole
            # hillside shopping centre at the elevation of its lowest corner.
            if b['kind'] in DRIVES:
                # Project the driveway elevation into the interval that
                # can join *both* ends of the public walk. Give the drive
                # at most a 15% peak longitudinal slope (smoothstep).
                run=max(1.,lot['setback']-1.65)
                rise=run*.32/1.5
                ends=[natural(t,x+i*u,y+i*v) for i in (-w/2,w/2)]
                lo,hi=max(ends)-rise,min(ends)+rise
                if lo>hi:lo=hi=sum(ends)*.5
                preferred=natural(t,x,y)
                preferred+=max(-.20,min(.20,z-preferred))
                dz=max(lo,min(hi,preferred))-z
                z+=max(-.10*run,min(.10*run,dz))
            else:
                headroom={'terrace':.32,'apartments':.64}.get(b['kind'],1.25)
                delta=natural(t,x,y)-z
                z+=max(-headroom,min(headroom,.83*delta))
        else:
            w,d=b['width'],b['depth']
            cx,cy=x-v*5,y+u*5
            z=natural(t,b['x'],b['y'])
        b['origin'][2]=z
        t['pads'].append([cx,cy,u,v,w/2,d/2,z])
    for x,y,w,d,_ in plan.get('parks',[]):
        t['pads'].append([x,y,1,0,w/2,d/2,natural(t,x,y)])
    for block in plan.get('blocks',[]):
        if block['park']:
            x,y=block['x'],block['y']
            t['pads'].append([x,y,1,0,30,30,natural(t,x,y)])


def natural(t,x,y,fn=sin):
    """Street datum after any planned cut and fill, before foundation fitting."""
    delta=adjust(t['grading'],x,y,fn is not sin) if 'grading' in t else 0.
    return delta+sum(a*(fn(k*x+l*y+p)-sin(p)) for k,l,p,a in t['terms'])


class FrontGrade:
    """A rigid building on a graded parcel. Its front edge follows the walk.

    The maximum *longitudinal* rise of a smoothstep is 1.5 times its
    average. Aim for a 4:1 lawn, allow just under 3:1 in tight cuts, and
    use a gentler vehicle forecourt. The remaining rise needs a wall.
    """
    def __init__(self,site,street):
        import numpy as np
        self.np=np
        self.x,self.y,self.z=site['origin']
        self.c,self.s=cos(site['yaw']),sin(site['yaw'])
        lot=site['lot']
        self.a,self.depth=lot['w']*.5,lot['d']
        self.field=None
        self.house=bool(lot['setback'])
        self.attached=site['kind'] in ('terrace','apartments')
        if lot['setback']:
            self.run=max(1.,lot['setback']-1.65)
            # The library's reserved house envelope includes the garage and
            # eaves. Keep the rear sitting area level but release both lawns.
            from suburb_homes import DRIVES, frontage
            self.side=site['width']*.5
            self.back=lot['setback']+site['depth']
            self.drive=frontage(site['kind'],lot['seed'])[1]
            self.lane=DRIVES[site['kind']]*.5+.1
            slope=.32
        elif self.attached:
            # Stop before the lowest stair of the closest unit.
            self.run=max(1.,(site['y']-self.y)*self.c-(site['x']-self.x)*self.s-2.1)
            slope=.25
        else:
            self.run=18.
            slope=.16
        self.limit=self.run*slope/1.5
        self.knots=np.linspace(-self.a,self.a,ceil(2*self.a)+1)
        raw=street.sample(self.x+self.c*self.knots,self.y+self.s*self.knots)-self.z
        self.edge=np.clip(raw,-self.limit,self.limit)

    def approach(self,u,v):
        np=self.np
        t=np.clip(v/self.run,0,1)
        return np.interp(u,self.knots,self.edge)*(1-t)**2*(1+2*t)

    def clearance(self,u,v):
        """Available run measured from the union of the protected surfaces."""
        np=self.np
        side=np.maximum(0,abs(u)-self.side)
        d=np.hypot(side,np.maximum(0,v-self.back))
        # The cottage's parking strip projects beyond the house envelope.
        lane=np.hypot(np.maximum(0,abs(u-self.drive)-self.lane),
                      np.maximum(0,v-self.run-1.65))
        patio=np.hypot(np.maximum(0,abs(u)-2.42),
                       np.maximum(0,v-self.back-4.31))
        return np.minimum(np.minimum(d,lane),patio)

    def allowance(self,d,v):
        """A rounded crest with a limiting grade of about one in three."""
        return .315*d*d/(d+.28)*self.np.clip(v/1.5,0,1)

    def offset(self,u,v):
        """Extra Z at lot-local coordinates, for geometry and contacts alike."""
        base=self.approach(u,v)
        if self.field is None:return base
        allowed=self.allowance(self.clearance(u,v),v)
        if not self.np.any(allowed):return base
        x,y=self.x+self.c*u-self.s*v,self.y+self.s*u+self.c*v
        land=self.field.sample(x,y)-self.z
        return self.np.clip(land,base-allowed,base+allowed)

    def world(self,x,y):
        a,b=x-self.x,y-self.y
        return self.z+self.offset(self.c*a+self.s*b,self.c*b-self.s*a)


class Surface:
    """One shared payload for road, pad, vegetation, contact and mesh queries.

    Grid rows progress south to north. Node (0,0) is the southwest corner.
    Triangles share the SW-NE diagonal. Points outside use the edge height.
    """
    def __init__(self,plan):
        import numpy as np
        self.np=np
        t=plan['terrain']
        if t['version']!=1:raise ValueError('Unsupported terrain version')
        self.w,self.d=plan['width'],plan['depth']
        self.nx,self.ny=ceil(self.w),ceil(self.d)
        self.dx,self.dy=self.w/self.nx,self.d/self.ny
        x=np.linspace(-self.w/2,self.w/2,self.nx+1)[None,:]
        y=np.linspace(-self.d/2,self.d/2,self.ny+1)[:,None]
        raw=natural(t,x,y,np.sin)
        self.fronts={}
        self._yards={}
        self.street=copy(self)
        self.street.h=raw.astype('<f4')
        if plan['locality']=='urban':
            import urban_grading
            urban_grading.grade(self,plan,x,y,raw)
            return
        h=raw.copy()
        ceiling=np.full_like(h,np.inf)
        limit=np.full_like(h,np.inf)
        pad_grades={}
        for site in plan.get('buildings',()):
            g=FrontGrade(site,self.street)
            self.fronts[site['id']]=g
            # Use lot coordinates, not list order. This also works with
            # plans sliced down to a subset of their original parcels.
            half=site['lot']['d']*.5
            pad_grades[round(g.x-g.s*half,4),round(g.y+g.c*half,4)]=g
            r=hypot(g.a,g.depth)
            for i in range(floor((g.x-r)/32),floor((g.x+r)/32)+1):
                for j in range(floor((g.y-r)/32),floor((g.y+r)/32)+1):
                    self._yards.setdefault((i,j),[]).append(g)
        # Keep the carriageways smooth through bends and intersections. Use
        # the same underlying land profile for all roads, including their joins.
        road=np.ones_like(h)
        verge_lift=np.ones_like(h)
        for r in plan['roads']:
            if 'pts' in r:
                points=r['pts']
                half=r['width']/2
            else:
                u,v=40*cos(r['angle']),40*sin(r['angle'])
                points=[(r['x']-u,r['y']-v),(r['x']+u,r['y']+v)]
                half=6
            runs=[(a,b,half) for a,b in zip(points,points[1:])]
            # Include the whole paved turning circle. A centreline alone
            # allows grass to grow through its outer half on inclined sites.
            for end,pt in zip(r.get('ends',()),(points[0],points[-1])):
                if end:runs.append((pt,pt,14.64))
            for (ax,ay),(bx,by),half in runs:
                # Include the whole blend. A four metre query used to stop
                # before the suburban shoulder even started to ease out.
                verge=3.05
                reach=half+verge+3.
                i,j=np.searchsorted(x[0],[min(ax,bx)-reach,max(ax,bx)+reach])
                k,l=np.searchsorted(y[:,0],[min(ay,by)-reach,max(ay,by)+reach])
                X,Y=x[:,i:j]-ax,y[k:l,:]-ay
                u,v=bx-ax,by-ay
                f=np.clip((X*u+Y*v)/max(.0001,u*u+v*v),0,1)
                dist=np.hypot(X-f*u,Y-f*v)
                taper=np.clip((dist-half-1.42)/.9,0.,1.)
                verge_lift[k:l,i:j]=np.minimum(verge_lift[k:l,i:j],taper*taper*(3-2*taper))
                blend=np.clip((dist-half-verge)/3.,0.,1.)
                road[k:l,i:j]=np.minimum(road[k:l,i:j],blend*blend*(3-2*blend))
        # Weight nearby platforms by distance from their rotated boundaries.
        # Only consider a small window per site, even on multi-kilometre plans.
        lower=np.full_like(h,-np.inf)
        lawn=np.zeros_like(h)
        weight=np.zeros_like(h)
        target=np.zeros_like(h)
        edge=np.full_like(h,np.inf)
        for cx,cy,u,v,a,b,z in t['pads']:
            margin=min(28,11+.38*b)
            rx,ry=abs(u)*a+abs(v)*b+margin,abs(v)*a+abs(u)*b+margin
            i,j=np.searchsorted(x[0],[cx-rx,cx+rx])
            k,l=np.searchsorted(y[:,0],[cy-ry,cy+ry])
            X,Y=x[:,i:j]-cx,y[k:l,:]-cy
            U,V=X*u+Y*v,Y*u-X*v
            dist=np.hypot(np.maximum(0,abs(U)-a),np.maximum(0,abs(V)-b))
            destination=z
            grade=pad_grades.get((round(cx,4),round(cy,4)))
            if grade:
                destination=z+grade.approach(U,b+V)
            # Include the subgrade on both sides of the boundary to
            # keep interpolated terrain facets below the finished lawn.
            patch=ceiling[k:l,i:j]
            # Follow the finished apron on both the cut and fill sides.
            # Clamping a rising corner to slab height digs a false ditch
            # between adjacent lawns that actually meet at street level.
            # Across a narrow gap a hard cutoff at one grid diagonal
            # produces periodic arches up a neighbour's retaining wall.
            # Continue a rounded shoulder from the lower lot. Release
            # the constraint inside distant pads so their anchors hold.
            gap=np.maximum(0,dist-.6*hypot(self.dx,self.dy))
            shoulder=.34*gap**2/(.6+gap)+.48*np.maximum(0,gap-1.)**2
            if grade and grade.house:
                # Solve the intervening slope once, in world space.
                # Each home contributes the elevations it can reach
                # within the available run. Only a conflict between
                # those intervals calls for a cut on the higher side.
                room=grade.clearance(U,b+V)
                rise=grade.allowance(room,b+V)
                release=shoulder+np.maximum(0,dist-1.)**2
                low=lower[k:l,i:j]
                np.maximum(low,destination-rise-release,out=low)
                np.minimum(patch,destination+rise+release,out=patch)
                # Continue turf through side and rear property lines.
                # The street keeps its own lower road bed.
                turf=lawn[k:l,i:j]
                lift=np.clip((room-.25)/1.81,0,1)
                np.maximum(turf,lift*np.clip((4.-dist)/2.5,0,1),out=turf)
                dist=np.hypot(room,np.maximum(0,-b-V))
            else:
                np.minimum(patch,destination+.020+shoulder,out=patch)
                if grade:
                    # Keep forecourts level. At the outer grass margins
                    # allow a little more cover under a curved approach.
                    rim=np.clip((np.maximum(abs(U)-a,V-b)+2.5)/1.15,0,1)
                    turf=lawn[k:l,i:j]
                    np.maximum(turf,rim*np.clip((4.-dist)/2.5,0,1),out=turf)
                    cover=.012*np.clip(grade.run+1-b-V,0,1)
                    top=.015 if grade.attached else .001
                    cap=limit[k:l,i:j]
                    np.minimum(cap,destination+top-cover+.45*np.maximum(0,dist-1.3)**2,out=cap)
            f=np.maximum(0,1-dist/margin)**2/np.maximum(.01,dist)**1.6
            weight[k:l,i:j]+=f
            target[k:l,i:j]+=destination*f
            edge[k:l,i:j]=np.minimum(edge[k:l,i:j],dist)
        fit=target/np.maximum(1.e-9,weight)
        mix=weight/(weight+.009)
        h+=(fit-h)*mix
        # Soften the cut/fill transition but lock the actual building platforms.
        # A free strip at the outer edge permits engineered retaining walls.
        locked=edge<.01
        for _ in range(18):
            p=np.pad(h,1,mode='edge')
            h=(4*h+p[2:,1:-1]+p[:-2,1:-1]+p[1:-1,2:]+p[1:-1,:-2])*.125
            h[locked]=fit[locked]
        # On an inclined street the walk elevation can differ markedly
        # from the terrace only a few metres behind it. Keep the soil below
        # both, closing only irreducible drops with a short retaining face.
        h=raw+road*(h-raw)
        # Round the toe and crest after applying the cut constraints.
        # Use two local passes so a cut cannot migrate far under a pad.
        for _ in range(2):
            np.maximum(h,lower,out=h)
            np.minimum(h,ceiling,out=h)
            p=np.pad(h,1,mode='edge')
            h=(4*h+p[2:,1:-1]+p[:-2,1:-1]+p[1:-1,2:]+p[1:-1,:-2])*.125
        np.maximum(h,lower,out=h)
        self.h=np.minimum(h,ceiling).astype('<f4')
        for grade in self.fronts.values():
            if grade.house:grade.field=self
        # The ground mesh runs below the carriageway. Continue through
        # the interlot strip to just under the turf (house top at +9 mm).
        self.ground=copy(self)
        skin=self.h-.144+.150*lawn*verge_lift
        # Road triangles interpolate across the 1 m grid. At a grade
        # change allow 2 cm of cover beneath sidewalks so that grass
        # cannot peek through the paving along the back of a curb.
        skin=np.where(road>0,skin,np.minimum(skin,raw-.010))
        self.ground.h=np.minimum(skin,limit).astype('<f4')
        del h,ceiling,lower,weight,edge,target,fit,mix,verge_lift,road,lawn,skin,limit
        self._clear_lawns()

    def _clear_lawns(self):
        """Keep interpolated triangles below even the rotated lot corners.

        A grid node can be outside the lot, yet a triangle containing it
        can project above the turf or paving. Lower only the supporting
        cells, once, taking the maximum requested clearance across lots.
        """
        np=self.np
        tuck=np.zeros_like(self.h)
        for g in self.fronts.values():
            u,v=np.meshgrid(np.linspace(-g.a,g.a,ceil(4*g.a)+1),
                            np.linspace(0,g.depth,ceil(2*g.depth)+1))
            x,y=g.x+g.c*u-g.s*v,g.y+g.s*u+g.c*v
            top=.006 if g.house else .015 if g.attached else .001
            excess=self.ground.sample(x,y)-(g.z+g.offset(u,v)+top)
            hit=excess>.0005
            if not hit.any():continue
            i=np.clip(((x[hit]+self.w/2)/self.dx).astype(int),0,self.nx-1)
            j=np.clip(((y[hit]+self.d/2)/self.dy).astype(int),0,self.ny-1)
            for a,b in ((0,0),(1,0),(0,1),(1,1)):
                np.maximum.at(tuck,(j+b,i+a),excess[hit]+.002)
        self.ground.h-=tuck

    def yard(self,x,y,z):
        """Finished private ground (before turf thickness) for a known pad."""
        for g in self._yards.get((floor(x/32),floor(y/32)),()):
            if abs(z-g.z)>.001:continue
            dx,dy=x-g.x,y-g.y
            u,v=g.c*dx+g.s*dy,g.c*dy-g.s*dx
            if -.0001<=v<=g.depth+.0001 and abs(u)<=g.a+.0001:
                return float(z+g.offset(u,v))
        return z

    def sample(self,x,y):
        np=self.np
        X=np.clip((x+self.w/2)/self.dx,0,self.nx)
        Y=np.clip((y+self.d/2)/self.dy,0,self.ny)
        i=np.minimum(X.astype(int),self.nx-1)
        j=np.minimum(Y.astype(int),self.ny-1)
        a,b=X-i,Y-j
        h=self.h
        return ((1-np.maximum(a,b))*h[j,i]+np.minimum(a,b)*h[j+1,i+1]
                +np.maximum(a-b,0)*h[j,i+1]+np.maximum(b-a,0)*h[j+1,i])

    def __call__(self,x,y):
        # Hot path for individual Blender instances.
        X=max(0,min(self.nx,(x+self.w/2)/self.dx))
        Y=max(0,min(self.ny,(y+self.d/2)/self.dy))
        i,j=min(int(X),self.nx-1),min(int(Y),self.ny-1)
        a,b=X-i,Y-j
        h=self.h
        return ((1-max(a,b))*float(h[j,i])+min(a,b)*float(h[j+1,i+1])
                +max(a-b,0)*float(h[j,i+1])+max(b-a,0)*float(h[j+1,i]))

"""Flat suburban ground and pool excavations on flat or graded terrain."""
from math import ceil,cos,sin
from terrain import Surface,FrontGrade


class PoolGrade(FrontGrade):
    """Bring the sod up to a level deck without moving the rear boundary."""
    def __init__(self,grade,x,y,tank=False):
        self.__dict__.update(vars(grade))
        np=self.np
        self.px,self.py=x,y
        self.tank=tank
        if tank:
            t=np.arange(48)*(np.pi/24)
            h=grade.offset(x+2.6*np.cos(t),y+2.6*np.sin(t))
            self.deck=float((h.min()+h.max())*.5)
            return
        corners=np.array([[-3,-4],[3,-4],[3,4],[-3,4]])
        u,v=np.linspace(corners,np.roll(corners,-1,axis=0),12,endpoint=False).reshape(-1,2).T
        levels=grade.offset(x+u,y+v)
        self.deck=float((levels.min()+levels.max())*.5)
        # Leave space for fence posts against the rear property line.
        self.apron=min(1.,grade.depth-y-4.-.24)
        # A corner of a patio can sit close to the long deck edge. End
        # the grade transition before reaching its protected surface.
        self.inner=min(1.,abs(x)-3.-2.42) if y-5<grade.back+4.31 else 1.

    def offset(self,u,v):
        np=self.np
        land=super().offset(u,v)
        if self.tank:
            # Grade the whole tank bed and a tongue under both ladder
            # rails. Round the shoulder back into the undisturbed grass.
            x,y=u-self.px,v-self.py
            bed=np.hypot(x,y)-2.69
            feet=np.hypot(np.maximum(0.,abs(x)-.25),np.maximum(0.,abs(y+2.86)-.26))-.24
            t=np.clip(np.minimum(bed/1.52,feet/.76),0,1)
            t=np.maximum(t,1.-self.clearance(u,v)/.36)
            return land+(self.deck-land)*(1-t)**2*(1+2*t)
        dx=np.maximum(0.,abs(u-self.px)-3.)
        dy=np.maximum(0.,abs(v-self.py)-4.)
        dx=dx/np.where((u-self.px)*self.px<0,self.inner,1.)
        t=np.minimum(1.,np.hypot(dx,dy/np.where(v>self.py,self.apron,1.)))
        return land+(self.deck-land)*(1-t)**2*(1+2*t)


def cut_ground(xyz,faces,holes):
    """Clip the terrain under decks in world space, including long flat spans.

    Each hole is an oriented rectangle (centre, axes, half-extents). Clipping
    the actual triangles preserves the height and triangulation of the verge
    outside each yard, including at tile boundaries and on rotated parcels.
    """
    import numpy as np
    changed=False
    for x,y,c,s,a,b in holes:
        rx,ry=a*abs(c)+b*abs(s),a*abs(s)+b*abs(c)
        if (x+rx<xyz[:,0].min() or x-rx>xyz[:,0].max() or
            y+ry<xyz[:,1].min() or y-ry>xyz[:,1].max()):continue
        u,v=xyz[:,0]-x,xyz[:,1]-y
        U,V=c*u+s*v,c*v-s*u
        hit=np.arange(len(faces))
        for t,r in ((v,ry),(u,rx),(U,a),(V,b)):
            q=t[faces[hit]]
            hit=hit[(q.min(axis=1)<r)&(q.max(axis=1)>-r)]
        if not len(hit):continue
        changed=True
        # Peel off the four outside strips in turn. The polygon remaining
        # after the last plane is the only part that needs to be discarded.
        fresh=[]
        clipped=[]
        cache={}
        def crossing(i,j,w):
            key=tuple(sorted((i,j)))
            if key not in cache:
                p=xyz[i] if i<len(xyz) else fresh[i-len(xyz)]
                q=xyz[j] if j<len(xyz) else fresh[j-len(xyz)]
                cache[key]=len(xyz)+len(fresh)
                fresh.append(p+(q-p)*w)
            return cache[key]
        for face in faces[hit]:
            ring=[(i,U[i],V[i]) for i in face]
            for du,dv,r in ((1,0,a),(-1,0,a),(0,1,b),(0,-1,b)):
                if len(ring)<3:break
                inner,outer=[],[]
                i,t,h=ring[-1]
                f=t*du+h*dv-r
                for j,g,k in ring:
                    e=g*du+k*dv-r
                    if f*e<0.:
                        w=f/(f-e)
                        p=(crossing(i,j,w),t+w*(g-t),h+w*(k-h))
                        inner.append(p)
                        outer.append(p)
                    if e<=0.:inner.append((j,g,k))
                    if e>=0.:outer.append((j,g,k))
                    i,t,h,f=j,g,k,e
                for n in range(2,len(outer)):
                    clipped.append((outer[0][0],outer[n-1][0],outer[n][0]))
                ring=inner
        if fresh:xyz=np.concatenate((xyz,fresh),axis=0)
        faces=np.concatenate((np.delete(faces,hit,axis=0),
                              np.asarray(clipped,dtype=faces.dtype).reshape(-1,3)))
    if changed:
        # Strip loose vertices inside the shell before exporting to USD.
        used=np.zeros(len(xyz),bool)
        used[faces]=True
        faces=np.cumsum(used,dtype=faces.dtype)[faces]-1
        xyz=xyz[used]
    return xyz,faces


class FlatGround(Surface):
    """The compact flat preset has no height map or elevated building pads.

    Roads sit 118 mm below the walk. Recessing the entire landscape below
    the road also recessed every gap between two lawns. Keep only the
    carriageway low, fading up under the verge before the sidewalk ends.
    """
    def __init__(self,plan):
        import numpy as np
        self.np=np
        self.w,self.d=plan['width'],plan['depth']
        self.nx,self.ny=ceil(self.w),ceil(self.d)
        self.dx,self.dy=self.w/self.nx,self.d/self.ny
        x=np.linspace(-self.w/2,self.w/2,self.nx+1)
        y=np.linspace(-self.d/2,self.d/2,self.ny+1)
        # Just below 9 mm house turf. Non-residential packs can have a
        # lower base, so reserve clearance under their whole rotated lot.
        self.h=np.full((len(y),len(x)),.007,dtype='<f4')
        for b in plan['buildings']:
            lot=b['lot']
            if lot['setback']:continue
            u,v=cos(b['yaw']),sin(b['yaw'])
            a,t=lot['w']/2+1.45,lot['d']/2+1.45
            X,Y=b['origin'][:2]
            X,Y=X-v*lot['d']/2,Y+u*lot['d']/2
            i,j=np.searchsorted(x,[X-a-t,X+a+t])
            k,l=np.searchsorted(y,[Y-a-t,Y+a+t])
            dx,dy=x[None,i:j]-X,y[k:l,None]-Y
            inside=(abs(u*dx+v*dy)<=a) & (abs(u*dy-v*dx)<=t)
            self.h[k:l,i:j][inside]=-.002
        def bed(p,q,r):
            u,v=q[0]-p[0],q[1]-p[1]
            # A triangle can reach sqrt(2) m from a grid vertex. Keep the
            # lip under the verge until every corner clears the road.
            extra=r+2.2
            i,j=np.searchsorted(x,[min(p[0],q[0])-extra,max(p[0],q[0])+extra])
            k,l=np.searchsorted(y,[min(p[1],q[1])-extra,max(p[1],q[1])+extra])
            X,Y=x[None,i:j]-p[0],y[k:l,None]-p[1]
            t=np.clip((X*u+Y*v)/max(1.e-8,u*u+v*v),0,1)
            f=np.clip((np.hypot(X-u*t,Y-v*t)-r-1.45)/.7,0,1)
            h=self.h[k:l,i:j]
            np.minimum(h,-.144+.151*f,out=h)
        for road in plan['roads']:
            points=road['pts']
            for p,q in zip(points,points[1:]):bed(p,q,road['width']/2)
            for end,p in zip(road['ends'],(points[0],points[-1])):
                if end:bed(p,p,14.64)

    def mesh(self):
        """Merge horizontal spans. Only the verge needs the full grid."""
        import bpy,geo
        from terrain_blender import write,pool_recesses
        np=self.np
        holes=pool_recesses(bpy.context.scene)
        for y0 in range(0,self.ny,256):
            h=self.h[y0:y0+257]
            vary=h[1:]!=h[:-1]
            change=(h[1:,1:]!=h[1:,:-1]) | (h[:-1,1:]!=h[:-1,:-1])
            # Keep both ends of every changing cell. Match diagonals in
            # Surface.sample, including where two roads overlap.
            keep=vary.copy()
            keep[:,0]=keep[:,-1]=True
            keep[:,1:] |= change | vary[:,:-1]
            keep[:,:-1] |= change | vary[:,1:]
            rows,cols=np.nonzero(keep)
            nodes=rows*(self.nx+1)+cols
            valid=rows[1:]==rows[:-1]
            a,b=nodes[:-1][valid],nodes[1:][valid]
            c,d=b+self.nx+1,a+self.nx+1
            idx,tri=np.unique(np.stack((a,b,c,a,c,d),axis=1).ravel(),return_inverse=True)
            j,i=np.divmod(idx,self.nx+1)
            xyz=np.column_stack((i*self.dx-self.w/2,(j+y0)*self.dy-self.d/2,h[j,i]))
            mesh=bpy.data.meshes.new(f'Level ground {y0}')
            write(mesh,*cut_ground(xyz,tri.astype(np.int32).reshape(-1,3),holes))
            mesh.materials.append(geo.getmat('common grass'))
            geo.put(mesh.name,mesh)

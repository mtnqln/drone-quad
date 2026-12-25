"""Linear strength calculation of printed parts joined by screws. Units: mm, N, MPa, g.
gmsh makes the mesh, scikit-fem the quadratic tetrahedra, CHOLMOD (cvxopt) solves. Proof on known beams: verify.py.
Each different part is solved once, free in space, for unit loads. A load case is then a sum of these results: it takes a second."""
import math,os,sys,tempfile
from pathlib import Path
CPUS=min(4,len(os.sched_getaffinity(0))) if hasattr(os,'sched_getaffinity') else 4
for _n in('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'): os.environ[_n]=str(CPUS)      # before numpy
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
sys.path+=[str(p) for p in Path(sys.prefix).parent.glob('fem/lib/python3*/site-packages')]      # installed by chassis/tools.sh
import cvxopt,cvxopt.cholmod as cholmod,gmsh,skfem

GRAVITY=9.80665
SPLIT=2        # each element is cut in 64 parts to integrate the stiffness: walls and infill share an element
def points(split):
    """Integration points as barycentric coordinates, and their share of the volume."""
    x,w=skfem.quadrature.get_quadrature(skfem.ElementTetP2(),2); L=np.c_[1-x.sum(0),x.T]; w=w*6; m=skfem.MeshTet(np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1.]]).T,np.array([[0,1,2,3]]).T).refined(split); T=m.p.T[m.t.T]
    v=abs(np.linalg.det(T[:,1:]-T[:,:1])); x=np.einsum('pc,eci->epi',L,T).reshape(-1,3); return np.c_[1-x.sum(1),x],np.outer(v,w).ravel()
PAIR=[(0,1),(1,2),(0,2),(0,3),(1,3),(2,3)]        # edges of the 6 middle nodes, order of scikit-fem
def shapes(L): return np.stack([L[:,i]*(2*L[:,i]-1) for i in range(4)]+[4*L[:,i]*L[:,j] for i,j in PAIR],1)
def slopes(L):
    """(point, node, corner): slope of each shape function along each barycentric coordinate."""
    d=np.zeros((len(L),10,4))
    for i in range(4): d[:,i,i]=4*L[:,i]-1
    for n,(i,j) in enumerate(PAIR): d[:,4+n,i],d[:,4+n,j]=4*L[:,j],4*L[:,i]
    return d
def tetrahedra(shape,size):
    """shape: CadQuery. size: largest element. Same shape and size: same mesh."""
    with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR','.')) as d:
        f=f'{d}/part.brep'; shape.val().exportBrep(f); gmsh.initialize(interruptible=False)
        try:
            o=gmsh.option.setNumber
            for k,v in {'General.Terminal':0,'General.NumThreads':1,'Mesh.MeshSizeMax':size,'Mesh.MeshSizeMin':size/4,'Mesh.MeshSizeFromCurvature':6,'Mesh.Algorithm3D':1,'Mesh.RandomSeed':1}.items(): o(k,v)
            gmsh.model.occ.importShapes(f); gmsh.model.occ.synchronize(); gmsh.model.mesh.generate(3); gmsh.model.mesh.optimize('Netgen')
            tag,xyz,_=gmsh.model.mesh.getNodes(); _,n=gmsh.model.mesh.getElementsByType(4)
        finally: gmsh.finalize()
    at=np.zeros(int(tag.max())+1,int); at[tag.astype(int)]=np.arange(len(tag)); used,t=np.unique(at[n.astype(int)],return_inverse=True)
    return skfem.MeshTet(np.ascontiguousarray(xyz.reshape(-1,3)[used].T),np.ascontiguousarray(t.reshape(-1,4).T))
def cross(v): x,y,z=v; return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
def rigid(p):
    """(3n,6): movement of the points for 3 unit translations and 3 unit rotations about the origin."""
    R=np.zeros((len(p),3,6)); R[:,:,:3]=np.eye(3)
    for k in range(3): R[:,:,3+k]=np.cross(np.eye(3)[k],p)
    return R.reshape(-1,6)
def ring(x,y,z,inner,outer):
    """Points of a flat ring, with the area of each."""
    n=4; r=inner+(outer-inner)*(np.arange(n)+.5)/n; a=2*np.pi*np.arange(16)/16; r,a=(v.ravel() for v in np.meshgrid(r,a))
    return np.c_[x+r*np.cos(a),y+r*np.sin(a),np.full(len(r),z)],r*(outer-inner)/n*2*np.pi/16
def rectangle(x,y,z,l,w,step=3.):
    a,b=(((np.arange(n)+.5)/n-.5)*s for s in(l,w) for n in[math.ceil(s/step)]); a,b=(v.ravel() for v in np.meshgrid(a,b))
    return np.c_[x+a,y+b,np.full(len(a),z)],np.full(len(a),l*w/len(a))

class Solid:
    """One part in its print position. fill(points) gives the share of plastic at each point, 1 for solid."""
    def __init__(self,shape,size,young,poisson,density,fill=None):
        m=self.mesh=tetrahedra(shape,size); b=skfem.Basis(m,skfem.ElementTetP2(),intorder=1); self.dofs=b.element_dofs.T; self.nodes=b.doflocs.T; self.n=len(self.nodes)
        near=coo_matrix((np.ones(self.dofs.size),(np.repeat(self.dofs[:,0],10),self.dofs.ravel())),shape=(self.n,)*2)
        if connected_components(near,False)[0]>1: raise RuntimeError('the part is in several pieces')
        self.corner=m.p.T[m.t.T]; T=np.concatenate([self.corner.transpose(0,2,1),np.ones((len(self.corner),1,4))],axis=1); self.inverse=np.linalg.inv(T); self.volume=abs(np.linalg.det(T))/6
        # The integrals are quadratic in each element: the many points of the infill are reduced, without any loss, to weights on the 10 nodes.
        at,w=points(SPLIT); N=shapes(at); self.dx=np.empty((len(self.volume),10)); self.at=np.r_[np.eye(4),[(np.eye(4)[i]+np.eye(4)[j])/2 for i,j in PAIR]]
        for e in self.chunks(): x=np.einsum('pc,eci->epi',at,self.corner[e]); self.dx[e]=((1. if fill is None else fill(x.reshape(-1,3)).reshape(x.shape[:2]))*w)@N*self.volume[e][:,None]
        self.lam,self.mu=young*poisson/(1+poisson)/(1-2*poisson),young/2/(1+poisson); self._factor()
        w=self.dx*density; x=self.where(self.at); self.mass=w.sum(); self.centre=np.einsum('ep,epi->i',w,x)/self.mass; move=rigid(x.reshape(-1,3)).reshape(*w.shape,3,6)
        f=w[...,None,None]*move; self.moments=np.einsum('epik,epil->kl',f,move)*1e-6        # g mm/s2 = 1e-6 N
        self.inertia=-self._gather(f)*1e-6; self.near=cKDTree(self.corner.mean(1)); self.at,w=points(0); self.points=self.where(self.at); self.dx=self.volume[:,None]*w
        self.loads=[]; self.keys={}
    def chunks(self): return [slice(i,i+4000) for i in range(0,len(self.dofs),4000)]
    def where(self,at): return np.einsum('pc,eci->epi',at,self.corner)
    def gradients(self,e): return np.einsum('pnc,eci->epin',slopes(self.at),self.inverse[e][:,:,:3])
    def _gather(self,f):
        out=np.zeros((self.n,3,f.shape[-1])); np.add.at(out,self.dofs,f); return out.reshape(-1,f.shape[-1])
    def _factor(self):
        low=np.tril_indices(30); I=(self.dofs[:,:,None]*3+np.arange(3)).reshape(-1,30); n=len(I); V=np.empty((n,len(low[0])))
        for e in self.chunks():
            G=self.gradients(e).transpose(0,1,3,2).reshape(-1,self.dx.shape[1],30); H=(G*self.dx[e][:,:,None]).transpose(0,2,1)@G; h=H.reshape(-1,10,3,10,3)
            K=self.lam*H+self.mu*h.transpose(0,1,4,3,2).reshape(H.shape); K+=self.mu*np.einsum('eab,ij->eaibj',np.einsum('eaibi->eab',h),np.eye(3)).reshape(H.shape); V[e]=K[:,low[0],low[1]]
        r,c=I[:,low[0]],I[:,low[1]]; r,c=np.maximum(r,c).ravel().astype(np.int32),np.minimum(r,c).ravel().astype(np.int32)
        # 6 supports that stop only the rigid movement. The loads of a case are in balance, so these supports carry nothing.
        p=self.nodes; a=np.argmin(p@[1,.9,.8]); b=np.argmax(np.linalg.norm(p-p[a],axis=1)); u=(p[b]-p[a])/np.linalg.norm(p[b]-p[a])
        d=np.cross(p-p[a],u); q=np.argmax(np.linalg.norm(d,axis=1)); i=int(np.argmax(abs(u))); j=int(np.argmax(abs(d[q]))) 
        fixed=[3*a,3*a+1,3*a+2]+[3*b+k for k in range(3) if k!=i]+[3*q+j]
        if np.linalg.cond(rigid(p-p[a])[fixed]/np.r_[1,1,1,[100]*3])>1e4: raise RuntimeError('bad choice of supports')
        self.free=np.setdiff1d(np.arange(3*self.n),fixed); at=np.full(3*self.n,-1,np.int32); at[self.free]=np.arange(len(self.free)); r,c=at[r],at[c]; ok=(r>=0)&(c>=0)
        K=coo_matrix((V.ravel()[ok],(r[ok],c[ok])),shape=(len(self.free),)*2); del V,r,c,ok; K=K.tocsc().tocoo()
        A=cvxopt.spmatrix(cvxopt.matrix(K.data),cvxopt.matrix(K.row.astype(np.int64)),cvxopt.matrix(K.col.astype(np.int64)),K.shape); del K
        self.chol=cholmod.symbolic(A); cholmod.numeric(A,self.chol)
    def solve(self,F):
        x=cvxopt.matrix(np.asfortranarray(F[self.free])); cholmod.solve(self.chol,x); U=np.zeros(F.shape); U[self.free]=np.array(x).reshape(len(self.free),-1,order='F'); return U
    def locate(self,p):
        """(element, barycentric coordinates) of each point, element -1 outside."""
        k=min(60,len(self.inverse)); near=self.near.query(p,k)[1].reshape(len(p),-1); L=np.einsum('pkij,pj->pki',self.inverse[near],np.c_[p,np.ones(len(p))]); best=L.min(2).argmax(1); i=np.arange(len(p))
        L=L[i,best]; return np.where(L.min(1)>-1e-3,near[i,best],-1),L
    def patch(self,key,c,points,area):
        """Unit forces and moments about c, centre of a small surface, spread over its points. Returns the number of the load and the centre."""
        if key in self.keys: return self.keys[key]
        e,L=self.locate(points); ok=e>=0
        if ok.sum()<3: raise RuntimeError(f'load surface outside the part: {key}')
        e,L,p,w=e[ok],L[ok],points[ok],area[ok]; R=rigid(p-c).reshape(-1,3,6); s=np.einsum('p,pik->pik',w,R); s=s@np.linalg.inv(np.einsum('pik,pil->kl',R,s))
        F=np.zeros((self.n,3,6)); np.add.at(F,self.dofs[e],np.einsum('pn,pik->pnik',shapes(L),s)); self.loads.append(F.reshape(-1,6)); self.keys[key]=len(self.loads),c; return self.keys[key]
    def finish(self):
        """Solves all unit loads, keeps the stress and the movement of the loaded surfaces for each. Load 0 is the inertia."""
        F=np.concatenate([self.inertia]+self.loads,axis=1); U=self.solve(F); self.chol=None; self.loads=[]; self.G=F.T@U; self.total=F.T@rigid(self.nodes); U=U.reshape(self.n,3,-1); lam,mu=self.lam,self.mu
        p=len(self.at); self.S=np.empty((len(self.dofs)*p*6,U.shape[2]),np.float32)
        for e in self.chunks():
            g=self.gradients(e); n=len(g); B=np.zeros((n,p,6,10,3))       # displacement of the nodes -> stress xx,yy,zz,xy,yz,xz
            for i in range(3):
                for j in range(3): B[:,:,i,:,j]=(lam+2*mu*(i==j))*g[:,:,j]
            for k,(i,j) in enumerate(((0,1),(1,2),(0,2)),3): B[:,:,k,:,i]=mu*g[:,:,j]; B[:,:,k,:,j]=mu*g[:,:,i]
            self.S[e.start*p*6:(e.start+n)*p*6]=(B.reshape(n,p*6,30)@U[self.dofs[e]].reshape(n,30,-1)).reshape(n*p*6,-1)
    def stress(self,c):
        """Stress in the plastic itself (xx,yy,zz,xy,yz,xz) at all points, for the factors c of the unit loads."""
        return (self.S@c.astype(np.float32)).reshape(*self.dx.shape,6)

def use(s,strength,layers):
    """Share of the strength used. In the layers: von Mises. Between the layers (z = print direction): tension and shear, no crushing."""
    x,y,z,xy,yz,xz=np.moveaxis(s,-1,0)
    return np.sqrt(((x-y)**2+(y-z)**2+(z-x)**2)/2+3*(xy**2+yz**2+xz**2))/strength,np.sqrt(np.maximum(z,0)**2+3*(yz**2+xz**2))/layers
def peak(u,dx,skip):
    """Highest use after leaving out the `skip` mm3 with the highest values, and its place in the arrays."""
    u,dx=u.ravel(),dx.ravel(); n=min(1000,len(u))
    while True:
        o=np.argpartition(-u,n-1)[:n]; o=o[np.lexsort((o,-u[o]))]; k=np.searchsorted(np.cumsum(dx[o]),skip)
        if k<n or n==len(u): i=o[min(k,n-1)]; return float(u[i]),i
        n=min(4*n,len(u))

class Instance:
    """One placed copy of a solid: drone position = R x print position + t."""
    def __init__(self,name,solid,R,t): self.name,self.solid,self.R,self.t=name,solid,R,t
    def local(self,p): return (np.asarray(p)-self.t)@self.R
    def turn(self,w): return np.r_[self.R.T@w[:3],self.R.T@w[3:]]
def wrench(force,at,centre): return np.r_[force,np.cross(np.asarray(at)-centre,force)]
class Assembly:
    """Copies of solids, tied together at the screws. Forces on it are balanced by its own acceleration: it is free in the air."""
    def __init__(self,instances): self.parts=instances; self.joints=[]
    def surface(self,name,points,area,size):
        """Finds the copy of the part under the points. Returns (instance number, load number, centre)."""
        c=np.average(points,axis=0,weights=area); best=(0,None,None)
        for i,p in enumerate(self.parts):
            if p.name!=name: continue
            for side in(-.02,.02):
                q=p.local(points+[0,0,side]); n=(p.solid.locate(q)[0]>=0).sum()
                if n>best[0]: best=(n,i,q)
        if best[1] is None: raise RuntimeError(f'no {name} at {np.round(c,1)}')
        p=self.parts[best[1]]; key=(*(np.round(p.local(c),3)+0.),size); n,c=p.solid.patch(key,p.local(c),best[2],area); return best[1],n,p.R@c+p.t
    def tie(self,a,b): self.joints.append((a,b))
    def finish(self):
        for s in {id(p.solid):p.solid for p in self.parts}.values(): s.finish()
    def solve(self,forces,items):
        """forces: [(surface, force, point)]. items: [(surface, mass in g, centre of mass)], rigid masses carried by a surface.
        Returns the factors of the unit loads of each part, and the acceleration."""
        M=np.zeros((6,6)); P=np.zeros(6)       # balance about the origin
        for p in self.parts:
            T=np.zeros((6,6)); T[:3,:3]=T[3:,3:]=p.R.T; X=np.eye(6); X[:3,3:]=-cross(p.t); A=T@X      # drone acceleration -> acceleration in the print position
            p.A=A; M+=A.T@p.solid.moments@A
        for _,m,c in items: J=rigid(np.array([c])); M+=J.T@J*m*1e-6
        for _,f,at in forces: P+=wrench(np.asarray(f,float),at,np.zeros(3))
        acc=np.linalg.solve(M,P); C=[np.zeros(len(p.solid.G)) for p in self.parts]; add=lambda s,w:C[s[0]].__setitem__(slice(6*s[1],6*s[1]+6),C[s[0]][6*s[1]:6*s[1]+6]+self.parts[s[0]].turn(w))
        for i,p in enumerate(self.parts): C[i][:6]=p.A@acc
        for s,f,at in forces: add(s,wrench(np.asarray(f,float),at,s[2]))
        for s,m,c in items: add(s,wrench(-(rigid(np.array([c]))@acc)*m*1e-6,c,s[2]))
        nj,n=len(self.joints),len(self.parts)
        if nj:      # unknown: 6 forces in each joint, 6 rigid movements of each part. Same movement on both sides, balance of each part
            S=np.zeros((6*(nj+n),)*2); B=np.zeros(6*(nj+n))
            for i,p in enumerate(self.parts):
                T=np.zeros((6,6)); T[:3,:3]=T[3:,3:]=p.R; own=[(j,sg,s) for j,ab in enumerate(self.joints) for sg,s in zip((1,-1),ab) if s[0]==i]; G=p.solid.G; free=C[i]
                total=p.solid.total; B[6*(nj+i):][:6]-=total.T@free
                for j,sg,s in own:
                    k=slice(6*s[1],6*s[1]+6); B[6*j:6*j+6]-=sg*T@(G[k]@free); S[6*j:6*j+6,6*(nj+i):][:,:6]+=sg*T@total[k]; S[6*(nj+i):,6*j:6*j+6][:6]+=sg*total[k].T@T.T
                    for j2,sg2,s2 in own: S[6*j:6*j+6,6*j2:6*j2+6]+=sg*sg2*T@G[k,6*s2[1]:6*s2[1]+6]@T.T
            S[6*nj:6*nj+6,6*nj:6*nj+6]+=np.eye(6)       # the first part does not move: only the relative movements matter
            d=1/np.sqrt(np.maximum(abs(S).max(1),1e-30)); x=d*np.linalg.solve(S*d[:,None]*d,B*d)
            for j,(a,b) in enumerate(self.joints): add(a,x[6*j:6*j+6]); add(b,-x[6*j:6*j+6])
        for c,p in zip(C,self.parts):
            left=p.solid.total.T@c; size=1+abs(c[6:]).max()
            if abs(left[:3]).max()>1e-5*size or abs(left[3:]).max()>1e-5*size*np.ptp(p.solid.nodes,axis=0).max(): raise RuntimeError(f'{p.name}: forces not in balance {left}')
        return C,acc

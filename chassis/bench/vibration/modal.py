"""Modal analysis of printed parts joined by screws with carried rigid masses. Units: mm, N, MPa, g, Hz.
Reuses mesh, quadrature and patches from ../strength/fem.py. Shift-invert with CHOLMOD and exact Schur complement:
each unique part is factored once (K + s M), then any mass case updates only the small interface matrix."""
import math,sys
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'strength')]
import fem,numpy as np
from fem import cvxopt,cholmod,skfem
from scipy.linalg import lu_factor,lu_solve
from scipy.sparse import csc_matrix,coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.sparse.linalg import LinearOperator,eigsh
from scipy.spatial import cKDTree

SHIFT_HZ=10.       # negative shift -(2 pi f0 / 1000)^2 makes K + s M strictly positive definite

class Solid:
    """One part in its print position, ready for shift-invert modal solves."""
    def __init__(self,shape,size,young,poisson,density,fill=None,shift=SHIFT_HZ):
        m=self.mesh=fem.tetrahedra(shape,size); b=skfem.Basis(m,skfem.ElementTetP2(),intorder=1)
        self.dofs=b.element_dofs.T; self.nodes=b.doflocs.T; self.n=len(self.nodes)
        near=coo_matrix((np.ones(self.dofs.size),(np.repeat(self.dofs[:,0],10),self.dofs.ravel())),shape=(self.n,)*2)
        if connected_components(near,False)[0]>1: raise RuntimeError('the part is in several pieces')
        self.corner=m.p.T[m.t.T]; T=np.concatenate([self.corner.transpose(0,2,1),np.ones((len(self.corner),1,4))],axis=1)
        self.inverse=np.linalg.inv(T); self.volume=abs(np.linalg.det(T))/6
        self.lam,self.mu=young*poisson/(1+poisson)/(1-2*poisson),young/2/(1+poisson)
        self.shift=(2*math.pi*shift/1000.)**2
        at,w=fem.points(fem.SPLIT); N=fem.shapes(at); low10=np.tril_indices(10); NN=N[:,low10[0]]*N[:,low10[1]]
        dx=np.empty((len(self.volume),10)); me=np.empty((len(self.volume),len(low10[0])))
        for e in self.chunks():
            x=np.einsum('pc,eci->epi',at,self.corner[e]); f=1. if fill is None else fill(x.reshape(-1,3)).reshape(x.shape[:2])
            fw=(f*w)*self.volume[e][:,None]; dx[e]=fw@N; me[e]=(fw*density)@NN
        self.mass=float(dx.sum()*density)
        # Scalar consistent mass matrix (n x n, grams): same on x, y, z
        r10,c10=self.dofs[:,low10[0]].ravel(),self.dofs[:,low10[1]].ravel(); v10=me.ravel(); off=r10!=c10
        self.M=coo_matrix((np.r_[v10,v10[off]],(np.r_[r10,c10[off]],np.r_[c10,r10[off]])),shape=(self.n,)*2).tocsr()
        self._factor(dx,me,low10)
        self.near=cKDTree(self.corner.mean(1)); self.loads=[]; self.keys={}; self.F=None; self.Z=None; self.G=np.zeros((0,0))
    def chunks(self): return [slice(i,i+4000) for i in range(0,len(self.dofs),4000)]
    def _factor(self,dx,me,low10):
        at=np.r_[np.eye(4),[(np.eye(4)[i]+np.eye(4)[j])/2 for i,j in fem.PAIR]]; sl=fem.slopes(at)
        low=np.tril_indices(30); I=(self.dofs[:,:,None]*3+np.arange(3)).reshape(-1,30); V=np.empty((len(I),len(low[0])))
        for e in self.chunks():
            g=np.einsum('pnc,eci->epin',sl,self.inverse[e][:,:,:3]); G=g.transpose(0,1,3,2).reshape(-1,10,30)
            H=(G*dx[e][:,:,None]).transpose(0,2,1)@G; h=H.reshape(-1,10,3,10,3)
            K=self.lam*H+self.mu*h.transpose(0,1,4,3,2).reshape(H.shape)
            K+=self.mu*np.einsum('eab,ij->eaibj',np.einsum('eaibi->eab',h),np.eye(3)).reshape(H.shape)
            ms=np.zeros((len(me[e]),10,10)); ms[:,low10[0],low10[1]]=me[e]; ms[:,low10[1],low10[0]]=me[e]
            K5=K.reshape(-1,10,3,10,3)
            for d in range(3): K5[:,:,d,:,d]+=self.shift*ms
            V[e]=K[:,low[0],low[1]]
        r,c=I[:,low[0]],I[:,low[1]]; r,c=np.maximum(r,c).ravel().astype(np.int32),np.minimum(r,c).ravel().astype(np.int32)
        K=coo_matrix((V.ravel(),(r,c)),shape=(3*self.n,)*2); del V,r,c; K=K.tocsc().tocoo()
        A=cvxopt.spmatrix(cvxopt.matrix(K.data),cvxopt.matrix(K.row.astype(np.int64)),cvxopt.matrix(K.col.astype(np.int64)),K.shape); del K
        self.chol=cholmod.symbolic(A); cholmod.numeric(A,self.chol)
    def solve(self,F):
        x=cvxopt.matrix(np.asfortranarray(F)); cholmod.solve(self.chol,x)
        return np.array(x).reshape(F.shape,order='F')
    def locate(self,p):
        k=min(60,len(self.inverse)); near=self.near.query(p,k)[1].reshape(len(p),-1)
        L=np.einsum('pkij,pj->pki',self.inverse[near],np.c_[p,np.ones(len(p))]); best=L.min(2).argmax(1); i=np.arange(len(p))
        L=L[i,best]; return np.where(L.min(1)>-1e-3,near[i,best],-1),L
    def patch(self,key,c,points,area):
        if key in self.keys: return self.keys[key]
        e,L=self.locate(points); ok=e>=0
        if ok.sum()<3: raise RuntimeError(f'load surface outside the part: {key}')
        e,L,p,w=e[ok],L[ok],points[ok],area[ok]; R=fem.rigid(p-c).reshape(-1,3,6); s=np.einsum('p,pik->pik',w,R)
        s=s@np.linalg.inv(np.einsum('pik,pil->kl',R,s))
        F=np.zeros((self.n,3,6)); np.add.at(F,self.dofs[e],np.einsum('pn,pik->pnik',fem.shapes(L),s))
        self.loads.append(csc_matrix(F.reshape(-1,6))); self.keys[key]=len(self.loads)-1,c; return self.keys[key]
    def finish(self):
        if not self.loads:
            self.F=csc_matrix((3*self.n,0)); self.Z=np.zeros((3*self.n,0)); self.G=np.zeros((0,0)); return
        from scipy.sparse import hstack
        self.F=hstack(self.loads,format='csc'); self.loads=[]; self.Z=self.solve(self.F.toarray()); self.G=self.F.T@self.Z

class Assembly:
    """Placed copies of solids, tied at screws, with carried rigid point masses."""
    def __init__(self,instances):
        self.parts=instances; self.joints=[]
        shifts={p.solid.shift for p in instances}
        if len(shifts)!=1: raise ValueError('all solids must use the same shift')
        self.shift=next(iter(shifts))
    def surface(self,name,points,area,size):
        c=np.average(points,axis=0,weights=area); best=(0,None,None)
        for i,p in enumerate(self.parts):
            if p.name!=name: continue
            for side in(-.02,.02):
                q=p.local(points+[0,0,side]); n=(p.solid.locate(q)[0]>=0).sum()
                if n>best[0]: best=(n,i,q)
        if best[1] is None: raise RuntimeError(f'no {name} at {np.round(c,1)}')
        p=self.parts[best[1]]; key=(*(np.round(p.local(c),3)+0.),size); k,c=p.solid.patch(key,p.local(c),best[2],area)
        return best[1],k,p.R@c+p.t
    def tie(self,a,b): self.joints.append((a,b))
    def finish(self):
        for s in {id(p.solid):p.solid for p in self.parts}.values(): s.finish()
    def modes(self,items,count=12):
        """Returns (elastic_hz, max_rigid_hz). items: [(surface, mass_g, com_xyz)]."""
        items=[(s,float(m),np.asarray(c,float)) for s,m,c in items if m>0]
        sl=[]; off=0
        for p in self.parts: sl.append(slice(off,off+3*p.solid.n)); off+=3*p.solid.n
        N=off; T=[np.block([[p.R,np.zeros((3,3))],[np.zeros((3,3)),p.R]]) for p in self.parts]
        # Rows of W^T: joints (6 rows each) then carried masses (3 rows each). Each row-group is a list of (inst, patch, L).
        rows=[]; row_sl=[]; r_off=0
        for a,b in self.joints:
            rows.append([(a[0],a[1],T[a[0]]),(b[0],b[1],-T[b[0]])]); row_sl.append(slice(r_off,r_off+6)); r_off+=6
        mass_info=[]
        for (i,k,cs),m,com in items:
            L=fem.rigid(np.array([com-cs]))@T[i]; rows.append([(i,k,L)]); row_sl.append(slice(r_off,r_off+3)); mass_info.append((i,k,L,m,r_off)); r_off+=3
        nw=r_off
        if nw:
            S=np.zeros((nw,nw)); by_inst=[[] for _ in self.parts]
            for a_idx,(terms,sa) in enumerate(zip(rows,row_sl)):
                for i,k,L in terms: by_inst[i].append((sa,k,L))
            for i,p in enumerate(self.parts):
                G=p.solid.G
                for sa,ka,La in by_inst[i]:
                    for sb,kb,Lb in by_inst[i]: S[sa,sb]+=La@G[6*ka:6*ka+6,6*kb:6*kb+6]@Lb.T
            for _,_,_,m,ro in mass_info: S[ro:ro+3,ro:ro+3]+=np.eye(3)/(self.shift*m)
            lu=lu_factor(S)
        def matM(v):
            out=np.empty(N)
            for i,p in enumerate(self.parts): out[sl[i]]=(p.solid.M@v[sl[i]].reshape(-1,3)).ravel()
            if mass_info:
                q=[p.solid.F.T@v[sl[i]] if p.solid.F.shape[1] else np.zeros(0) for i,p in enumerate(self.parts)]
                add=[np.zeros(len(qi)) for qi in q]
                for i,k,L,m,_ in mass_info:
                    vc=L@q[i][6*k:6*k+6]; add[i][6*k:6*k+6]+=L.T@(m*vc)
                for i,p in enumerate(self.parts):
                    if len(add[i]): out[sl[i]]+=p.solid.F@add[i]
            return out
        def opinv(r):
            u=np.empty(N)
            for i,p in enumerate(self.parts): u[sl[i]]=p.solid.solve(r[sl[i]])
            if not nw: return u
            rhs=np.zeros(nw)
            for i,p in enumerate(self.parts):
                if not by_inst[i]: continue
                qi=p.solid.F.T@u[sl[i]]
                for sa,k,L in by_inst[i]: rhs[sa]+=L@qi[6*k:6*k+6]
            eta=lu_solve(lu,rhs)
            for i,p in enumerate(self.parts):
                if not by_inst[i]: continue
                beta=np.zeros(p.solid.F.shape[1])
                for sa,k,L in by_inst[i]: beta[6*k:6*k+6]+=L.T@eta[sa]
                u[sl[i]]-=p.solid.Z@beta
            return u
        Mop=LinearOperator((N,N),matvec=matM,dtype=float); OP=LinearOperator((N,N),matvec=opinv,dtype=float)
        Kop=LinearOperator((N,N),matvec=lambda x:np.zeros_like(x),dtype=float)
        v0=np.random.default_rng(1).standard_normal(N)
        vals,_=eigsh(Kop,k=count+6,M=Mop,sigma=-self.shift,OPinv=OP,which='LM',v0=v0,tol=1e-6)
        vals=np.sort(vals)
        if vals[0]<-1e-3: raise RuntimeError(f'negative eigenvalue: {vals[0]}')
        hz=np.sqrt(np.maximum(vals,0.))*1000./(2*math.pi)
        return hz[6:],float(hz[5])

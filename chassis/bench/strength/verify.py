"""Proof of the solver on beams with a known answer, then a mesh size study. verify.py [largest error in %]
Bars are free in space: the same path as the drones (surfaces, unit loads, inertia, ties)."""
import sys,time
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1])]
import fem,numpy as np
E,NU,L,W,H=2500.,.35,120.,12.,8.
def bar(size,l=L,fill=None,density=1.24e-3):
    import cadquery as cq; return fem.Solid(cq.Workplane('XY').box(l,W,H),size,E,NU,density,fill)
def end(a,name,x,part=0):
    """Surface on an end face of a bar along x."""
    y,z=((np.arange(n)+.5)/n*s-s/2 for n,s in((12,W),(8,H))); y,z=(v.ravel() for v in np.meshgrid(y,z)); p=np.c_[np.full(len(y),x),y,z]; w=np.full(len(y),W*H/len(y))
    p[:,0]-=np.sign(x-a.parts[part].t[0])*1e-3; q=a.parts[part].local(p); return part,a.parts[part].solid.patch((*np.round(q.mean(0),3),name),q.mean(0),q,w)[0],p.mean(0)
def compare(s,c,want,reach):
    """Error of the highest stress, with the rule of the bench (2 mm3 left out), and typical error, both in share of the highest stress.
    want(points) gives the expected xx, xy, xz stresses. Only |x| < reach: the ends feel how the load is applied."""
    ok=abs(s.points[...,0])<reach; S=s.stress(c)[ok]; w=want(s.points[ok]); dx=s.dx[ok]; got=S[:,[0,3,5]]
    top=lambda v:fem.peak(np.sqrt(v[:,0]**2+3*v[:,1]**2+3*v[:,2]**2),dx,2)[0]; other=abs(S[:,[1,2,4]])
    e=np.concatenate([got-w,other],1); return abs(top(got)/top(w)-1),np.sqrt((dx@(e**2).sum(1))/dx.sum())/top(w)
def one(size,fill=None):
    s=bar(size,fill=fill); a=fem.Assembly([fem.Instance('bar',s,np.eye(3),np.zeros(3))]); p,q=end(a,'a',-L/2),end(a,'b',L/2); a.finish(); return s,p[1],q[1]
def couple(s,p,q,axis,M):
    """Opposite moments on both ends. Returns the unit loads and the angle between the ends."""
    c=np.zeros(len(s.G)); c[6*p+axis]=-M; c[6*q+axis]=M; return c,(s.G[6*q+axis]-s.G[6*p+axis])@c
def bending(size):
    """Moment M: stress M z / I, angle M L / (E I)."""
    s,p,q=one(size); M=1000.; I=W*H**3/12; c,turn=couple(s,p,q,4,M); o=lambda x:np.c_[M*x[:,2]/I,0*x[:,:2]]; return *compare(s,c,o,30),abs(turn/(M*L/E/I)-1)
def torsion(size):
    """Moment T: Saint-Venant series for a rectangle."""
    s,p,q=one(size); T=1000.; G=E/2/(1+NU); n=np.arange(1,80,2)[:,None]; J=W*H**3/3*(1-192/np.pi**5*H/W*np.sum(np.tanh(n*np.pi*W/2/H)/n**5)); c,turn=couple(s,p,q,3,T)
    def want(x):
        y,z=x[:,1],x[:,2]; k=n*np.pi/H; sg=(-1.)**((n-1)//2)/n**2*8*H/np.pi**2; r=np.exp(k*(abs(y)-W/2))/(1+np.exp(-k*W)); m=np.exp(-2*k*abs(y))
        return T/J*np.c_[0*y,-2*z+np.sum(sg*r*(1+m)*np.sin(k*z),0),np.sum(sg*r*(1-m)*np.sign(y)*np.cos(k*z),0)]
    return *compare(s,c,want,30),abs(turn/(T*L/G/J)-1)
def sparse(size):
    """Bending of a printed plate: 1 mm of solid plastic on both faces, 15 % of plastic between them. Limits inside the elements, as on the drones."""
    k=.15; h=H-2; I=W*(H**3-(1-k)*h**3)/12; s,p,q=one(size,lambda x:np.where(abs(x[:,2])>h/2,1,k)); M=1000.; c,turn=couple(s,p,q,4,M); o=lambda x:np.c_[M*x[:,2]/I,0*x[:,:2]]; return *compare(s,c,o,30),abs(turn/(M*L/E/I)-1)
def free(size):
    """Force F in the middle of a bar in the air, made of two halves tied together. Its inertia balances F: moment F (L/2-x)^2 / (2 L)."""
    s=bar(size,L/2); a=fem.Assembly([fem.Instance(n,s,np.eye(3),np.array([x,0,0])) for n,x in(('left',-L/4),('right',L/4))]); l,r=end(a,'m',0,0),end(a,'m',0,1); a.tie(l,r); a.finish()
    F=10.; I=W*H**3/12; C,acc=a.solve([(l,[0,0,F],[0,0,0])],[])
    def want(x): return F*(L/4+x[:,0])**2/2/L*x[:,2]/I
    ok=abs(s.points[...,0])<15; S=s.stress(C[0])[ok]; x=s.points[ok]; w=want(x); dx=s.dx[ok]; top=lambda v:fem.peak(abs(v),dx,2)[0]
    return abs(top(S[:,0])/top(w)-1),np.sqrt(dx@(S[:,0]-w)**2/dx.sum())/top(w),abs(acc[2]*2*s.mass*1e-6/F-1)
def main():
    most=float(sys.argv[1]) if len(sys.argv)>1 else 3; bad=0
    for name,f in(('bending',bending),('torsion',torsion),('bending with 15 % infill',sparse),('free bar in two halves',free)):
        for size in(8,5,3):
            t=time.time(); e=[100*v for v in f(size)]; ok=e[0]<=most and e[2]<=most; bad+=not ok and size==3
            print(f'{"OK  " if ok else "FAIL" if size==3 else "    "} {name}, elements of {size} mm: highest stress {e[0]:.2f} %, typical stress {e[1]:.2f} %, {"acceleration" if f is free else "stiffness"} {e[2]:.2f} %, {time.time()-t:.1f} s',flush=True)
    return bad>0
if __name__=='__main__': sys.exit(main())

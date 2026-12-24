"""Proof of the modal solver on beams with exact formulas. verify.py [largest error in %]
Bars are free in space: the same path as the drones (consistent mass, infill, ties, carried masses)."""
import math,sys,time
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1]),str(Path(__file__).resolve().parents[1]/'strength')]
import fem,modal,numpy as np
from scipy.optimize import brentq

E,NU,RHO=2500.,.35,1.24e-3
L,W,H=200.,12.,6.       # slender (H/L = 0.03): Euler-Bernoulli and Timoshenko agree within 0.3 %
B1=4.730040744862704    # first free-free bending root: cos(x) cosh(x) = 1

def bar(size,l=L,fill=None):
    import cadquery as cq; return modal.Solid(cq.Workplane('XY').box(l,W,H),size,E,NU,RHO,fill)
def end(a,name,x,part=0):
    y,z=((np.arange(n)+.5)/n*s-s/2 for n,s in((12,W),(8,H))); y,z=(v.ravel() for v in np.meshgrid(y,z)); p=np.c_[np.full(len(y),x),y,z]; w=np.full(len(y),W*H/len(y))
    p[:,0]-=np.sign(x-a.parts[part].t[0])*1e-3; q=a.parts[part].local(p); return part,a.parts[part].solid.patch((*np.round(q.mean(0),3),name),q.mean(0),q,w)[0],p.mean(0)
def bend_hz(I,A,bl=B1,l=L): return bl**2/(2*math.pi*l**2)*math.sqrt(E*I/(RHO*1e-6*A))
def torsion_hz(l=L):
    G=E/2/(1+NU); n=np.arange(1,80,2); J=W*H**3/3*(1-192/math.pi**5*H/W*np.sum(np.tanh(n*math.pi*W/2/H)/n**5)); Ip=W*H*(W**2+H**2)/12
    return 1/(2*l)*math.sqrt(G*J/(RHO*1e-6*Ip))
def center_mass_bl(alpha):
    def det(lam):
        c,ch,s,sh=math.cos(lam),math.cosh(lam),math.sin(lam),math.sinh(lam); k=-alpha*lam/2
        return (-c-k*(s+sh))*(sh-k*(c+ch))-(ch-k*(s+sh))*(s-k*(c+ch))
    return 2*brentq(det,1.8,2.4)
def closest(freqs,target): return min(abs(f/target-1) for f in freqs)

def plain(size):
    """Free-free bar: weak bending, strong bending and first torsion."""
    s=bar(size); a=modal.Assembly([fem.Instance('bar',s,np.eye(3),np.zeros(3))]); a.finish()
    f,rigid=a.modes([],count=8)
    assert rigid<1e-2,f'rigid mode not zero: {rigid} Hz'
    return abs(f[0]/bend_hz(W*H**3/12,W*H)-1),closest(f,bend_hz(H*W**3/12,W*H)),closest(f,torsion_hz())
def sparse(size):
    """1 mm solid skins on top and bottom, 15 % infill inside: both stiffness and mass drop."""
    k=.15; h=H-2; I=W*(H**3-(1-k)*h**3)/12; A=W*(H-(1-k)*h)
    s=bar(size,fill=lambda x:np.where(abs(x[:,2])>h/2,1.,k)); a=modal.Assembly([fem.Instance('bar',s,np.eye(3),np.zeros(3))]); a.finish()
    f,_=a.modes([],count=4); return abs(f[0]/bend_hz(I,A)-1),
def tied(size):
    """Two halves tied at x=0 must vibrate like one piece."""
    s=bar(size,L/2); a=modal.Assembly([fem.Instance(n,s,np.eye(3),np.array([x,0,0])) for n,x in(('left',-L/4),('right',L/4))])
    a.tie(end(a,'m',0,0),end(a,'m',0,1)); a.finish(); f,rigid=a.modes([],count=8)
    assert rigid<1e-2,f'rigid mode not zero: {rigid} Hz'
    return abs(f[0]/bend_hz(W*H**3/12,W*H)-1),closest(f,torsion_hz())
def mass(size):
    """Free-free bar with a point mass equal to its own mass carried on the centre face."""
    s=bar(size); a=modal.Assembly([fem.Instance('bar',s,np.eye(3),np.zeros(3))])
    p,w=fem.rectangle(0,0,H/2,6,W-1,step=2.); sup=a.surface('bar',p,w,'mid'); a.finish()
    f,_=a.modes([(sup,s.mass,np.zeros(3))],count=6)
    return abs(f[0]/bend_hz(W*H**3/12,W*H,center_mass_bl(1.))-1),
def main():
    most=float(sys.argv[1]) if len(sys.argv)>1 else 3; bad=0
    cases=(('free bar (bend1, bend2, torsion)',plain),('15 % infill (bend1)',sparse),('two halves tied (bend1, torsion)',tied),('carried centre mass (bend1)',mass))
    for name,fn in cases:
        for size in(8,5,3):
            t=time.time(); e=[100*v for v in fn(size)]; ok=max(e)<=most; bad+=not ok and size==3
            errs=', '.join(f'{v:.2f} %' for v in e)
            print(f'{"OK  " if ok else "FAIL" if size==3 else "    "} {name}, elements of {size} mm: {errs}, {time.time()-t:.1f} s',flush=True)
    return bad>0
if __name__=='__main__': sys.exit(main())

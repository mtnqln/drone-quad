"""Smallest wall of a part. In horizontal slices, a ray goes from each outline point into the material, along the normal.
It counts when it leaves through an opposite face (a wall), not through a side face (a corner or a wedge)."""
import math,numpy as np,trimesh
STEP=1.0        # mm between slices. A thin detail lower than this can be missed
SPACING=.5      # mm between rays along the outline
MIN_LENGTH=2.0  # mm of outline (both faces of the wall) in one slice. Less is a local detail and is ignored
ANGLE=20        # deg, how far from parallel the two faces of a wall can be

def outline(mesh,z):
    """Segments (start, end) of one horizontal slice and their outward normals, in xy."""
    s,f=trimesh.intersections.mesh_plane(mesh,(0,0,1),(0,0,z),return_faces=True)
    if not len(s): return np.zeros((0,2)),np.zeros((0,2)),np.zeros((0,2))
    a,b=s[:,0,:2],s[:,1,:2]; n=mesh.face_normals[f][:,:2]; l=np.linalg.norm(n,axis=1)
    k=(l>1e-6)&(np.linalg.norm(b-a,axis=1)>1e-6); return a[k],b[k],n[k]/l[k,None]
def rays(a,b,n):
    """For each point of the outline: thickness of the wall under it (inf if it is not a wall) and its length of outline."""
    L=np.linalg.norm(b-a,axis=1); k=np.maximum(1,np.ceil(L/SPACING)).astype(int); i=np.repeat(np.arange(len(a)),k)
    u=(np.arange(len(i))-np.repeat(np.cumsum(k)-k,k)+.5)/k[i]; P=a[i]+u[:,None]*(b-a)[i]; D=-n[i]
    e=b-a; T=np.full(len(i),np.inf); size=max(1,1_000_000//len(a))
    for s in range(0,len(i),size):
        d=D[s:s+size]; w=a[None]-P[s:s+size,None]; den=d[:,None,0]*e[:,1]-d[:,None,1]*e[:,0]
        with np.errstate(divide='ignore',invalid='ignore'):
            t=(w[...,0]*e[:,1]-w[...,1]*e[:,0])/den; v=(w[...,0]*d[:,None,1]-w[...,1]*d[:,None,0])/den
        t[~((t>1e-3)&(v>=-1e-6)&(v<=1+1e-6))]=np.inf; j=t.argmin(1); near=t[np.arange(len(j)),j]
        opposite=(n[j]*n[i[s:s+size]]).sum(1)<-math.cos(math.radians(ANGLE))
        T[s:s+size]=np.where(opposite,near,np.inf)
    return T,(L/k)[i]
def thinnest(mesh):
    """(thickness, height) of the smallest wall, or (None, None)."""
    lo,hi=mesh.bounds[:,2]; best=(None,None)
    for z in np.arange(lo+.1137,hi,STEP):
        a,b,n=outline(mesh,z)
        if not len(a): continue
        T,L=rays(a,b,n); o=np.argsort(T); c=np.searchsorted(np.cumsum(L[o]),MIN_LENGTH)
        if c<len(o) and np.isfinite(T[o[c]]) and (best[0] is None or T[o[c]]<best[0]): best=(float(T[o[c]]),float(z))
    return best

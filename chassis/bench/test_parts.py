"""Each printed part and plate: one closed solid, size on the bed, overhangs."""
import math,sys,cadquery as cq,trimesh
from common import Report,current
def solids(o): return [s for v in (o.vals() if isinstance(o,cq.Workplane) else [o]) for s in v.Solids()]
def mesh(o):
    v,t=cq.Compound.makeCompound(solids(o)).tessellate(.02,.1); return trimesh.Trimesh([p.toTuple() for p in v],t)
def size(R,name,m):
    b=m.bounds; R.measure('print.bed_xy',float((b[1]-b[0])[:2].max()),f'{name}: size on the bed'); R.measure('print.bed_z',float(b[1][2]-b[0][2]),f'{name}: height')
    R.check(f'{name}: lies on the bed',abs(b[0][2])<.01,f'lowest point z={b[0][2]:.3f}')
def main():
    R=Report(); a=current(); d=a.design(); angle=R.limit('print.max_overhang_angle')
    for n,p in {**d.parts,**d.modules}.items():
        m=mesh(p.shape); s=solids(p.shape); size(R,n,m)
        R.check(f'{n}: one closed solid',len(s)==1 and s[0].isValid() and m.is_watertight,f'{len(s)} solid(s)')
        k=(m.face_normals[:,2]<-math.sin(math.radians(angle))-1e-3)&(m.triangles_center[:,2]>.05)
        ok=R.measure('print.max_overhang_area',float(m.area_faces[k].sum()),f'{n}: area over {angle} deg'); R.check(f'{n}: no large overhang over {angle} deg',ok,limit='print.max_overhang_angle',show=False)
    for i in a.PLATES:
        m=trimesh.load(f'plateau_{i}.stl'); size(R,f'plate {i}',m)
        lo,hi=m.bounds; bed=R.limit('print.bed_xy'); R.check(f'plate {i}: inside the bed',lo[:2].min()>=0 and hi[:2].max()<=bed,f'{lo[:2].min():.1f} to {hi[:2].max():.1f} mm',limit='print.bed_xy')
    return R.done()
if __name__=='__main__': sys.exit(main())

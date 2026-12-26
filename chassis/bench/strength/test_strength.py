"""Strength of the frame in the air, at landing and at the screws. The adapter says where the loads act: Design.structure, see README.md.
  test_strength.py [--size mm] [--solid] [--all]     --solid: no infill, parts full of plastic. --all: every direction in the log"""
import argparse,itertools,json,math,sys,time
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1])]
import fem,numpy as np,trimesh,resource
from fem import CPUS
from scipy.spatial import cKDTree
from common import Report,current

# value, status, source. None is measured: print and break samples to replace them.
PLASTIC=dict(
 young=(2500,'hypothese','MPa, chassis/*/VERIFICATION.md, Assumptions'),
 strength=(45,'hypothese','MPa in the layers, chassis/*/VERIFICATION.md, Assumptions'),
 layers=(20,'hypothese','MPa in tension between the layers, chassis/*/VERIFICATION.md, Assumptions. In shear: 20/sqrt(3), von Mises rule, no source for PLA+'),
 poisson=(.35,'hypothese','usual value for PLA, not in the repository before this test'),
 density=(1.24e-3,'hypothese','g/mm3, chassis/*/src/modules.py'))
SKIP=2.          # mm3 left out at the highest stresses, same rule as VERIFICATION.md
SIDE=.5          # side force / vertical force at landing: 19.6 N / 39 N in chassis/grand-drone/VERIFICATION.md. hypothese
FRICTION=.2      # screw: force = torque / (0.2 x diameter), usual rule for dry steel. hypothese
def floor2(v): return math.floor(v*100+1e-9)/100 if math.isfinite(v) else v

def corners(o): return np.array([v.toTuple() for v in o.val().Vertices()])
def middle(o): return np.array(o.val().Center().toTuple()) if len(o.vals())==1 else None
def turns():
    """Rotations tried to find how a part is placed: 6 sides down, 24 angles."""
    X=lambda a:np.array([[1,0,0],[0,math.cos(a),-math.sin(a)],[0,math.sin(a),math.cos(a)]]); Y=lambda a:X(a)[[2,0,1]][:,[2,0,1]].T; Z=lambda a:np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
    return [Z(math.radians(15*k))@s for s in(np.eye(3),X(math.pi),X(math.pi/2),X(-math.pi/2),Y(math.pi/2),Y(-math.pi/2)) for k in range(24)]
def place(points,centre,target,where,tolerance=.05):
    """R and t that move the part onto the target points, or None."""
    tree=cKDTree(target)
    for R in turns():
        t=where-R@centre
        if tree.query(points@R.T+t)[0].max()<tolerance: return R,t
def filling(shape,columns):
    """Share of plastic at a point: 1 in the walls, the top and bottom layers and the solid columns, otherwise the infill of the print profile."""
    ini=dict(l.split(' = ',1) for l in (Path(__file__).resolve().parents[2]/'commun/n3pro_plaplus.ini').read_text().splitlines() if ' = ' in l)
    wall=float(ini['external_perimeter_extrusion_width'])+(int(ini['perimeters'])-1)*float(ini['perimeter_extrusion_width']); skin=min(int(ini['top_solid_layers']),int(ini['bottom_solid_layers']))*float(ini['layer_height']); low=float(ini['fill_density'].strip('% \n'))/100
    v,f=shape.val().tessellate(.05,.2); m=trimesh.Trimesh([p.toTuple() for p in v],f); n=int(m.area/.15); p,face=trimesh.sample.sample_surface(m,n,seed=1); flat=abs(m.face_normals[face][:,2])>.7
    side,face=cKDTree(p[~flat]),cKDTree(p[flat])
    def fill(x):
        full=(side.query(x,distance_upper_bound=wall,workers=CPUS)[0]<wall)|(face.query(x,distance_upper_bound=skin,workers=CPUS)[0]<skin)
        for a,b,r,h,_ in columns: full|=(np.hypot(x[:,0]-a,x[:,1]-b)<r)&(x[:,2]<h)
        return np.where(full,1.,low)
    return fill
def columns_of(shape,plates):
    """Solid columns of the print plates, moved to the print position of the part."""
    p,c=corners(shape),middle(shape)
    for i,mods in plates.items():
        for piece in trimesh.load(f'plateau_{i}.stl').split(only_watertight=False):
            if abs(piece.volume/shape.val().Volume()-1)>.01: continue
            at=place(p,c,piece.vertices,piece.center_mass,.08)
            if at is None: continue
            R,t=at; out=[]
            for x,y,r,h,*hole in mods:
                q=(np.array([x,y,0])-t)@R; near=np.hypot(p[:,0]-q[0],p[:,1]-q[1]).min()
                if near<r+30: out.append((q[0],q[1],r,h,hole))
            return out
    raise RuntimeError('a part of the structure is not on a print plate')

class Model:
    """The frame of an adapter, ready for any load."""
    def __init__(self,adapter,R,size=None,solid=False):
        self.d=d=adapter.design(); s=self.s=d.structure; self.R=R; self.size=size or s.get('size',6.); lim=R.limit
        if not s: raise RuntimeError('the adapter gives no structure: strength cannot be judged')
        P={k:v[0] for k,v in PLASTIC.items()}; mods=json.loads(Path('mods.json').read_text()); plates={i:mods.get(str(i),[]) for i in adapter.PLATES}
        copies=[]; self.printed=0
        for n in s['parts']:
            part=d.parts[n]; full=None if solid else filling(part.shape,columns_of(part.shape,plates)); t=time.time()
            o=fem.Solid(part.shape,self.size,P['young'],P['poisson'],P['density'],full); print(f'{n}: {len(o.dx)} elements, {3*o.n} unknowns, {o.mass:.0f} g, {time.time()-t:.0f} s',flush=True)
            for q in part.placed:
                at=place(corners(part.shape),middle(part.shape),corners(q),middle(q))
                if at is None: raise RuntimeError(f'{n}: position in the drone not found')
                copies.append(fem.Instance(n,o,*at)); self.printed+=o.mass
        a=self.a=fem.Assembly(copies); ring=lambda part,x,y,z,i,o:a.surface(part,*fem.ring(x,y,z,i,o),f'ring{i}-{o}')
        self.motors=[ring(s['motor_part'],x,y,z,*s['motor_ring']) for x,y,z in s['motors']]; self.feet=[ring(s['foot_part'],x,y,z,0,r) for x,y,z,r in s['feet']]
        for one,two,x,y,z,i,o in s.get('joints',[]): a.tie(ring(one,x,y,z,i,o),ring(two,x,y,z,i,o))
        # masses. Each one is held by one surface
        m={k:v[0] for k,v in d.masses.items()}; each=(m.pop('motors',0)+m.pop('propellers',0))/len(self.motors); self.items=[(q,each,np.array([x,y,z+d.motor_height/2])) for q,(x,y,z) in zip(self.motors,s['motors'])]
        self.hold={k:self.support(k,v) for k,v in s['carried'].items()}
        self.items.append((self.hold['stack'],sum(m.values()),np.array(s['carried']['stack']['centre'])))
        lost=sum(v[0] for v in d.masses.values())-sum(w for _,w,_ in self.items)
        if abs(lost)>.01: raise RuntimeError(f'{lost:.1f} g of the drone are not loaded')
        for n,part in d.parts.items():       # printed parts outside the structure, such as guards: on the nearest motor
            if n in s['parts']: continue
            for q in part.placed: c=middle(q); i=int(np.argmin([math.dist(c[:2],p[:2]) for p in s['motors']])); g=q.val().Volume()*P['density']; self.items.append((self.motors[i],g,c)); self.printed+=g
        t=time.time(); a.finish(); print(f'unit loads solved in {time.time()-t:.0f} s',flush=True)
    def support(self,name,v):
        sets=[fem.ring(x,y,v['z'],*v['ring']) for x,y in v['at']] if 'ring' in v else [fem.rectangle(x,y,v['z'],*v['size']) for x,y in v['at']]; return self.a.surface(v['part'],np.concatenate([p for p,_ in sets]),np.concatenate([w for _,w in sets]),name)
    def load(self,**g):
        """All masses on board, with the given ones: battery, centre, front (g)."""
        it=self.items+[(self.hold[k],m,np.array(self.s['carried'][k]['centre'],float)) for k,m in g.items() if m]; return it,sum(p.solid.mass for p in self.a.parts)+sum(m for _,m,_ in it)
    def factor(self,forces,items):
        """Smallest safety factor, with its place and its reason."""
        C,acc=self.a.solve(forces,items); best=(math.inf,'')
        for c,p in zip(C,self.a.parts):
            u=fem.use(p.solid.stress(c),PLASTIC['strength'][0],PLASTIC['layers'][0])
            for v,why in zip(u,('in the layers','between the layers')):
                top,i=fem.peak(v,p.solid.dx,SKIP)
                if 1/max(top,1e-9)<best[0]: x=p.R@p.solid.points.reshape(-1,3)[i]+p.t; best=(1/max(top,1e-9),f'{p.name} at {x[0]:.0f},{x[1]:.0f},{x[2]:.0f}, {why}')
        return best
def cases(M,R):
    """{name: (list of (detail, forces), items, total mass)}"""
    s=M.s; lim=lambda k:R.limit(k); thrust=M.d.loads['motor_thrust'][0]; g=lim('landing.design_load_factor'); up=lambda p,f:(p,[0,0,f],p[2]); n=len(M.motors); xy=[np.array(p[:2]) for p in s['motors']]
    far=lambda i,L:max(range(len(L)),key=lambda j:math.dist(L[i][:2],L[j][:2])); full=dict(battery=lim('mass.max_battery_mass'),centre=lim('modules.center_max_mass')); front=dict(battery=full['battery'],centre=s['centre_with_front'],front=lim('modules.front_max_mass'))
    pairs=sorted({tuple(sorted((i,far(i,s['motors'])))) for i in range(n)}); out={}
    it,m=M.load(**full); out['thrust, all motors']=([('',[up(p,thrust) for p in M.motors])],it,m); out['thrust, 2 opposite motors']=([(f'motors {i+1} {j+1}',[up(M.motors[i],thrust),up(M.motors[j],thrust)]) for i,j in pairs],it,m)
    F=lambda m:g*m*1e-3*fem.GRAVITY; ways=[(0,0)]+[(math.cos(a),math.sin(a)) for a in np.arange(8)*math.pi/4]; feet=range(len(M.feet))
    def land(m,groups): return [(f'feet {",".join(str(i+1) for i in f)}, side {math.degrees(math.atan2(y,x)):.0f} deg' if x or y else f'feet {",".join(str(i+1) for i in f)}, no side force',[(M.feet[i],np.array([SIDE*x,SIDE*y,1])*F(m)/len(f),M.feet[i][2]) for i in f]) for f in groups for x,y in ways]
    two=[f for f in itertools.combinations(feet,2)]
    out[f'{g} g landing on 2 feet']=(land(m,two),it,m); out[f'{g} g landing on 1 foot']=(land(m,[(i,) for i in feet]),it,m)
    t,ft=M.load(**front); out[f'{g} g landing on 2 feet, front module']=(land(ft,two),t,ft); out[f'{g} g landing on 1 foot, front module']=(land(ft,[(i,) for i in feet]),t,ft)
    out['side load on one arm']=([(f'motor {i+1}, {sg:+d}',[(p,np.array([-y,x,0])/math.hypot(x,y)*sg*SIDE*F(m),p[2])]) for i,(p,(x,y)) in enumerate(zip(M.motors,xy)) for sg in(-1,1)],it,m)
    return out
def clamp_area(shapes,x,y,z,head):
    """Contact area (mm2) under a circular head or washer at z from the CAD solids, holes and slots left out."""
    import cadquery as cq
    r=head/2; h=.02; best=0.
    for s in(-1,1):
        z0=z+s*.05; slab=cq.Workplane('XY',origin=(x,y,z0-h/2)).circle(r).extrude(h); area=0.
        for q in shapes:
            bb=q.val().BoundingBox()
            if bb.xmax<x-r or bb.xmin>x+r or bb.ymax<y-r or bb.ymin>y+r or bb.zmax<z0-h or bb.zmin>z0+h: continue
            area=max(area,sum(sol.Volume() for sol in q.intersect(slab).solids().vals())/h)
        best=max(best,area)
    return best
def clamping(M,R):
    """Average pressure under the head or washer at the largest torque allowed. The area comes from the CAD: holes and slots are left out.
    A declared torque above the limit refuses the design."""
    for c in M.s['clamps']:
        limit=R.limit(c['limit']); declared=c.get('torque')
        if declared is not None and declared>limit:
            yield f'clamping, {c["name"]}',0.,f'declared torque {declared:g} N.m above the limit {limit:g} N.m',c['limit']
            continue
        T=declared if declared is not None else limit; force=T*1000/(FRICTION*c['screw']); shapes=M.d.parts[c['part']].placed
        worst=min((clamp_area(shapes,x,y,c['z'],c['head']) for x,y in c['at']),default=0.)
        f=PLASTIC['strength'][0]*worst/force; yield f'clamping, {c["name"]}',f,f'{force:.0f} N on {worst:.1f} mm2 at {T:g} N.m',c['limit']
def main():
    o=argparse.ArgumentParser(); o.add_argument('--size',type=float); o.add_argument('--solid',action='store_true'); o.add_argument('--all',action='store_true'); o=o.parse_args(); start=time.time(); R=Report(); M=Model(current(),R,o.size,o.solid)
    for k,(v,st,src) in PLASTIC.items(): print(f'plastic {k}: {v:g} ({st}) {src}')
    print(f'side force {SIDE} x vertical force, 2 mm3 of peaks left out, printed frame {M.printed:.0f} g'); low={}; note='material not measured'
    for name,(loads,items,m) in cases(M,R).items():
        rows=[(*M.factor(f,items),w) for w,f in loads]; f,where,w=min(rows)
        if o.all: [print(f'       {name}, {b[2]}: {b[0]:.2f}, {b[1]}') for b in rows]
        low[name]=f; print(f'{name}: factor {f:.2f} at {m:.0f} g, {where}{", "+w if w else ""}',flush=True); R.measure('strength.min_safety_factor',floor2(f),name)
    g=R.limit('landing.design_load_factor'); land=lambda front:min(v for k,v in low.items() if 'landing' in k and ('front' in k)==front)
    R.measure('landing.design_load_factor',g*min(land(0),land(1)),f'landing load carried before the plastic breaks, {note}')
    # 0.01: a design at the limit must not depend on the last digit
    for ident,f,what in(('mass.max_battery_mass',min(land(0),land(1)),'battery'),('modules.center_max_mass',min(land(0),low['thrust, all motors'],low['thrust, 2 opposite motors']),'centre module'),('modules.front_max_mass',land(1),'front module')): R.check(f'the frame carries the {what} of {R.limit(ident):g} g',f>=1,f'factor {f:.2f}, must be above 1, {note}',ident)
    for name,f,detail,ident in clamping(M,R): R.measure('strength.min_safety_factor',floor2(f),name); R.check(f'{name}: the plastic is not crushed',f>=1,f'factor {f:.2f}, {detail}',ident)
    R.write(dict(name='drop',ok=None,detail='not judged: no drop height, floor or contact time in the project',limit='landing.min_survivable_drop_height')); print(f'drop: not judged, no drop height, floor or contact time in the project\n{time.time()-start:.0f} s, {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1e6:.1f} GB')
    return R.done()
if __name__=='__main__': sys.exit(main())

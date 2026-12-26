"""Assembly in the drone: parts, modules, batteries, central stack, motors, propellers, module holes."""
import itertools,math,sys,numpy as np,cadquery as cq
from common import Report,current,text,spec
from test_parts import solids,mesh
import motors
NOISE=.01    # mm3, error of the volume calculation
def volume(a,b):
    t=0
    for s in solids(a):
        A=s.BoundingBox()
        for u in solids(b):
            B=u.BoundingBox()
            if not any(getattr(A,k+'max')<=getattr(B,k+'min') or getattr(B,k+'max')<=getattr(A,k+'min') for k in 'xyz'): t+=s.intersect(u).Volume()
    return t
def cyl(x,y,r,z0,z1): return cq.Workplane('XY',origin=(x,y,z0)).circle(r).extrude(z1-z0)
def around(shape,points,z,r):
    """Smallest distance between a hole of radius r and any other edge of the part, in a cut at height z."""
    best=math.inf
    for line in mesh(shape).section((0,0,1),(0,0,z)).discrete:
        a,b=line[:-1],line[1:]; q=np.vstack([a+(b-a)*k for k in np.linspace(0,1,200)])[:,:2]
        for x,y in points:
            d=np.hypot(q[:,0]-x,q[:,1]-y)
            if d.max()>r+.05: best=min(best,d.min()-r)
    return float(best)
def main():
    R=Report(); a=current(); d=a.design(); lim=R.limit; hit='clearance.interference_volume'
    camera='clearance.camera_ground'
    if d.camera_z_min is not None:
        ground=min(z for x,y,z,r in d.structure['feet'])
        R.measure(camera,d.camera_z_min-ground,'camera and cradle at worst tilt')
    elif not any(camera in t['limits'] for t in getattr(a,'TESTS',{}).values()):
        R.write(dict(name='camera ground clearance',ok=None,detail='not judged: no camera on the frame yet',limit=camera))
    placed={(n if len(p.placed)==1 else f'{n} {i+1}'):o for n,p in {**d.parts,**d.modules}.items() for i,o in enumerate(p.placed)}
    everything=lambda o:{n:v for n,p in placed.items() if (v:=volume(o,p))>NOISE}
    say=lambda h:', '.join(f'{v:.1f} mm3 in {n}' for n,v in h.items()) or 'free'
    for a,b in itertools.combinations(placed,2): R.measure(hit,volume(placed[a],placed[b]),f'{a} / {b}',NOISE)
    for box in lim('assembly.battery_envelopes'):
        o=d.battery(*box); h=everything(o); R.check(f'battery {text(box)} fits',not h,say(h),'assembly.battery_envelopes')
    l,w,hh=lim('clearance.esc_stack_envelope'); x,y,z=d.stack
    stack=cq.Workplane('XY').box(l,w,hh,centered=(True,True,False)).translate((x,y,z)); h=everything(stack)
    R.check(f'stack {text([l,w,hh])} fits',not h,say(h),'clearance.esc_stack_envelope')
    # propellers
    R.measure('clearance.propeller_diameter',d.propeller,'propeller diameter')
    P=[cyl(x,y,d.propeller/2,*d.propeller_z) for x,y,_ in d.motors]
    for i,j in itertools.combinations(range(len(P)),2):
        gap=math.dist(d.motors[i][:2],d.motors[j][:2])-d.propeller; R.measure(hit,volume(P[i],P[j]),f'propellers {i+1} / {j+1}, gap {gap:.1f} mm',NOISE)
    for i,p in enumerate(P):
        h=everything(p); R.measure(hit,sum(h.values()),f'propeller {i+1} / parts and modules: {say(h)}',NOISE)
    for box in lim('assembly.battery_envelopes'): R.measure(hit,sum(volume(p,d.battery(*box)) for p in P),f'propellers / battery {text(box)}',NOISE)
    # motors
    D=lim('assembly.motor_max_diameter')
    for i,(x,y,z) in enumerate(d.motors): h=everything(cyl(x,y,D/2,z,z+d.motor_height)); R.check(f'motor {i+1} of {D} mm fits',not h,say(h),'assembly.motor_max_diameter')
    for i,(x,y,z) in enumerate(d.motors): R.check(f'motor {i+1} sits on a part',everything(cyl(x,y,D/2,z-1,z)))
    screw,head=(d.motor['screw'],d.motor['head']) if d.motor else (3,None)
    if d.motor:
        R.measure('assembly.motor_max_diameter',d.motor['diameter'],'chosen motor, diameter'); R.measure('assembly.motor_hole_patterns',list(d.motor['pattern']),'chosen motor, hole pattern')
    for a,b in lim('assembly.motor_hole_patterns'):
        for i,(x,y,z) in enumerate(d.motors):
            free=[]
            for t in range(0,180,15):     # a motor can be turned on its seat
                c,s=math.cos(math.radians(t)),math.sin(math.radians(t)); pts=[(a/2*c,a/2*s),(-a/2*c,-a/2*s),(-b/2*s,b/2*c),(b/2*s,-b/2*c)]
                rod=lambda d,z0,z1:cq.Workplane('XY',origin=(x,y,z0)).pushPoints(pts).circle(d/2).extrude(z1-z0)
                if everything(rod(screw,z-100,z)): continue
                if head and any(everything(rod(head,z-100,z-under)) for _,under in d.motor_screws[:1]): continue      # the head and the screwdriver come from below
                free.append(t)
            R.check(f'motor {i+1}: M{screw:g} holes {a}x{b}',free,f'motor turned by {free} deg' if free else 'screws blocked at every angle','assembly.motor_hole_patterns')
    for length,under in d.motor_screws:
        for k in('min','max'): R.measure(f'assembly.motor_screw_engagement_{k}',round(length-under,6),f'M{screw:g}x{length:g} screw in the motor, {k}')
    # module holes
    for m in d.mounts:
        shape=d.parts[m.part].shape; pts=[p for q in m.pairs for p in q]
        pins=cq.Workplane('XY',origin=(0,0,-1)).pushPoints(pts).circle(m.diameter/2-.05).extrude(200)
        R.check(f'{m.part}: module holes are open',volume(pins,shape)<=NOISE)
        for a,b in m.pairs: R.measure('modules.hole_pattern',round(math.dist(a,b),6),f'{m.part}: hole pair {text(a)} / {text(b)}')
        R.measure('strength.material_around_module_holes',around(shape,pts,m.z,m.diameter/2),f'{m.part}: material around module holes',.02)
    R.measure('modules.front_cog_x',d.front_module_x,'front module centre of gravity')
    depth=motors.motor(R.drone,spec)['thread_depth']      # only the real motor can prove it, but it is never silent
    if depth is None: R.write(dict(name='motor thread depth',ok=None,detail='not measured on the real motor: a screw too long destroys the winding',limit='assembly.motor_thread_depth'))
    else: R.measure('assembly.motor_thread_depth',depth[0],f'motor thread depth ({depth[1]})')
    return R.done()
if __name__=='__main__': sys.exit(main())

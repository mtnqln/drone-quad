"""Assembly checks, drone frame (z=0 top of the plate). Run from build/:
python3 ../src/test_modules.py [interf|camera|reste]   (no argument: all; sabotage: checks that intentional errors are detected)"""
import sys,os,math,pathlib,subprocess,numpy as np,cadquery as cq,trimesh
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'bench'))
from common import Report
from scipy.spatial import cKDTree
import frame as f, modules as m
from frame import P,M,ETAGE,BORD,PI,ZERO,FC,PATTERNS,comp
from modules import CAM,ET
SAB=dict(protection_miroir=('interf',"g0=f.protection; f.protection=lambda:g0().mirror('XZ')"),
 etage_bas=('interf',"ET['col']=20.0"), pivot_recule=('camera',"CAM['pivot_x']=80.0"), pied_decale=('interf',"P['foot_x']=112.0"),
 pied_court=('interf',"P['foot_h']=40.0"), camera_large=('camera',"CAM['ear_y']=15.0"), fente_oubliee=('interf',"f.trous_moteur=lambda w,d,z=0,s=1:f.trous(w,[(x,s*y) for x,y in PATTERNS[0]],d,z)"), trous_au_bord=('reste',"BORD[:]=[(68.0*x/64,y) for x,y in BORD]"),
 surplomb=('reste',"e0=m.etage; m.etage=lambda:e0().union(cq.Workplane('XY',origin=(0,20,2)).box(8,30,1))"))
if sys.argv[1:]==['sabotage']:
    L=list(SAB.items()); bad=0
    for i in range(0,len(L),4):
        ps=[(n,subprocess.Popen([sys.executable,__file__,q],env=os.environ|{'SABOTAGE':n},stdout=subprocess.PIPE,text=True)) for n,(q,_) in L[i:i+4]]
        for n,p in ps:
            o=p.communicate()[0]; e=[l for l in o.splitlines() if l.startswith('FAIL')]; v=p.returncode!=0 and e and 'SUMMARY' in o; bad+=not v
            print('DETECTED' if v else 'MISSED  ',n,'|',(e or ['no FAIL'])[0])
    print('SABOTAGE SUMMARY',f'{len(L)-bad}/{len(L)} detected'); sys.exit(bad>0)
if os.environ.get('SABOTAGE'): exec(SAB[os.environ['SABOTAGE']][1])
Q=sys.argv[1:]
if not Q:       # the three groups in parallel
    ps=[subprocess.Popen([sys.executable,__file__,q],stdout=subprocess.PIPE,text=True) for q in('interf','camera','reste')]
    for p in ps: print(''.join(l for l in p.communicate()[0].splitlines(True) if not l.startswith('SUMMARY')),end='')
    bad=any(p.returncode for p in ps); print('SUMMARY','FAIL' if bad else 'ALL OK'); sys.exit(bad)
T=P['plate_t'];H=P['arm_h'];ZG=2.5;ok=True      # ZG: base of the guard
MH,DZ=M['prop'],(-1.0,9.0)                        # height of the propeller seat (../../motors/mounts.yaml); blade: -1 to +9 mm around it
R=Report('petit-drone')      # common limits: chassis/bench/limits.yaml
def chk(n,c,v='',lim=None):
    global ok; ok&=bool(c); print(('OK   ' if c else 'FAIL '),n,v,flush=True); R.check(n,c,v,lim,show=False)
def bb(x0,x1,y0,y1,z0,z1): return cq.Workplane('XY').box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def cyl(pts,r,z0,z1): return cq.Workplane('XY',origin=(0,0,z0)).pushPoints(pts).circle(r).extrude(z1-z0)
def vol(a,b):
    t=0
    for s in a.solids().vals():
        A=s.BoundingBox()
        for u in b.solids().vals():
            B=u.BoundingBox()
            if any(getattr(A,k+'max')<=getattr(B,k+'min') or getattr(B,k+'max')<=getattr(A,k+'min') for k in 'xyz'): continue
            t+=s.intersect(u).Volume()
    return t
def libre(n,a,b): v=vol(a,b); chk(n,v<.01,f'{v:.2f} mm3','clearance.interference_volume')
def tm(o): q=comp([o]).val().tessellate(.02,.1); return trimesh.Trimesh([v.toTuple() for v in q[0]],q[1])
D=P['R']/math.sqrt(2); AX=[(sx*D,sy*D) for sx in(-1,1) for sy in(-1,1)]
def bras(x,y,q): a=math.radians(45+90*q); return x*math.cos(a)-y*math.sin(a),x*math.sin(a)+y*math.cos(a)
VMS={f'{a}x{b}':[bras(P['R']+x,-y,q) for q in range(4) for x,y in pts] for (a,b),pts in zip(M['patterns'],PATTERNS)}      # motor holes of the flipped body: y changes sign
cor=f.drone(f.corps()); pro=comp(f.monte_protections()); struct=comp([cor,pro])
RV,RT=M['screw']/2,M['head']/2; L1,L2=M['lengths']; mot=cyl(AX,R.limit('assembly.motor_max_diameter')/2,ZG,ZG+MH); hel=cyl(AX,P['prop_r'],ZG+MH+DZ[0],ZG+MH+DZ[1]); hel0=cyl(AX,P['prop_r'],MH+DZ[0],MH+DZ[1])
vmot={n:comp([cyl(V,RV,-P['seat_t'],L1-P['seat_t']),cyl(V,RT,-P['seat_t']-3,-P['seat_t'])]) for n,V in VMS.items()}
bat={f'{l}x{w}x{h}':bb(-l/2,l/2,-w/2,w/2,-T-P['rail_h']-h,-T-P['rail_h']) for l,w,h in R.limit('assembly.battery_envelopes')}
def sangle(w,h):
    z=-T-P['rail_h']-h
    return comp([bb(-10,10,-w/2-2,w/2+2,z-2,z)]+[bb(-10,10,*sorted((s*w/2,s*(w/2+2))),z,-T-P['rail_h']) for s in(-1,1)]+[bb(-10,10,*sorted((s*20.4,s*22.4)),-T-P['rail_h'],2) for s in(-1,1)]+[bb(-10,10,-20.4,20.4,0,2)])
san={f'{l}x{w}x{h}':sangle(w,h) for l,w,h in R.limit('assembly.battery_envelopes')}
# heads under the plate and through-bolts; r = head, washer or nut on corners
vc={'Pi':comp([cyl(PI,1.25,-T,10),cyl(PI,2.9,-T-3.5,-T)]),'Pi Zero':comp([cyl(ZERO,1.25,-T,10),cyl(ZERO,2.9,-T-3.5,-T)]),
 'FC 30.5':comp([cyl(FC,1.5,-T,16),cyl(FC,3.2,-T-3.5,-T),cyl(FC,2.75,0,5)])}
# Pi 5: 85x56 + 3 mm connectors, 17 mm above the board
def carte(n,z): return {'Pi':bb(-32.5,55.5,-29.5,28,z+3.5,z+23.6),'Pi Zero':bb(-32.5,32.5,-15,15,z+3.5,z+12),'FC 30.5':bb(-20,20,-20,20,z+5,z+22)}[n]
et=m.monte_etage(); col=m.colonnes(3.2); ZE=ET['col']
vet=comp([cyl(ETAGE,1.5,-H,20-H),cyl(ETAGE,3.5,-H-3.5,-H)]); vet2=cyl(ETAGE,3.5,ZE+ET['t'],ZE+ET['t']+3.5)
so=m.monte_socle(); be=m.cam_berceau()
vso=comp([cyl([(64,-20),(64,20)],1.5,-T-CAM['ep']-5,0),cyl([(64,-20),(64,20)],3.5,0,3.5),cyl([(64,-20),(64,20)],3.5,-T-CAM['ep']-4.5,-T-CAM['ep'])])
zp=-T-CAM['pivot_z']; piv=comp([bb(CAM['pivot_x']-3.2,CAM['pivot_x']+3.2,*sorted((s*20.8,s*25.3)),zp-3.2,zp+3.2) for s in(-1,1)])
def cam(t):
    y0=-CAM['axe']; e=cq.Workplane('XY').box(25,23.862,1.12,centered=(True,False,False)).translate((0,y0,-1.12))
    e=e.union(cq.Workplane('XY').box(10.8,10.8,6.8,centered=(True,True,False)).translate((0,y0+14.4,-7.9)))
    return m.monte_cam(e.union(cq.Workplane('XY').box(19.61,5.71,2.75,centered=(True,False,False)).translate((0,y0+23.862-5.71,0))),t)
if 'interf' in Q:
    PL,PW,PH=R.limit('clearance.esc_stack_envelope'); pile=bb(-PL/2,PL/2,-PW/2,PW/2,0,PH); v4=comp([cyl(FC,1.5,-T,26),cyl(FC,3.2,-T-3.5,-T)])      # 4-in-1 ESC + controller, M3x30 screws from underneath
    libre('central stack 62x62x27 / body+guards+deck+propellers',pile,comp([struct,et,col,hel,hel0])); chk('stack and M3x30 screws under deck >= 3 mm',ZE-PH>=3 and ZE-26>=3,f'{ZE-PH} mm')
    libre('stack screws / body+battery+strap+deck',v4,comp([cor,bat['80x38x30'],san['80x38x30'],et,col]))
    print('--- interferences')
    libre('guards / body',pro,cor)
    for n,V in VMS.items():      # material under a screw head: body cross-section just above the seat
        libre(f"motor screws {n} M{M['screw']}x{L1} / body+guards (aligned holes)",vmot[n],struct); libre(f"motor screws {n} M{M['screw']}x{L2} / body (without guards)",cyl(V,RV,-P['seat_t'],L2-P['seat_t']),cor)
        A=[vol(cyl([p],RT,-P['seat_t'],-P['seat_t']+.1),cor)/.1 for p in V[:4]]; chk(f'head seating area {n} >= 6 mm2',min(A)>=6,f'{min(A):.1f} to {max(A):.1f} mm2')
    e=L1-P['seat_t']-ZG; e2=L2-P['seat_t']; E0,E1=R.limit('assembly.motor_screw_engagement_min'),R.limit('assembly.motor_screw_engagement_max'); chk('engagement in motor',E0<=round(e,6)<=E1 and E0<=round(e2,6)<=E1,f"{e:.1f} mm with guards (length {L1}), {e2:.1f} mm without (length {L2})")
    libre('motors / body+guards',mot,struct); libre('disks / body+guards+modules+camera',comp([hel,hel0]),comp([struct,et,col,vet2,so,cam(0)]))
    # Radial gap between the propeller discs and the guard ring (above the spokes, z>4), on the real shapes. 3.5 mm: design value of protection() in frame.py
    ring=tm(pro).sample(400000,seed=6); gap=float(cKDTree(ring[ring[:,2]>4][:,:2]).query(tm(hel).sample(150000,seed=5)[:,:2])[0].min())
    chk('blade to guard, 3.5 mm',abs(gap-3.5)<=.2,f'{gap:.2f} mm; guard z=0..8, blade z={ZG+MH+DZ[0]:.1f}..{ZG+MH+DZ[1]:.1f}')
    for k in bat: libre(f'battery {k}+strap / body+modules+underside hardware',comp([bat[k],san[k]]),comp([cor,so,vso,piv,vet,m.monte_cam(be),cam(0)]))
    for n,v in vc.items():
        libre(f'{n}: hardware / body+battery+strap',v,comp([cor,bat['80x38x30'],san['80x38x30']]))
        libre(f'{n} on plate / body+guards+motors+disks+strap+deck+screws',carte(n,0),comp([struct,mot,hel,hel0,san['80x38x30'],col,et,vet,vso]))
        libre(f'{n} on deck / disks+motors+screws',carte(n,ZE+ET['t']),comp([hel,mot,vet2]))
        if True: 
            pts={'Pi':PI,'Pi Zero':ZERO,'FC 30.5':FC}[n]; libre(f'{n}: screws in deck',comp([cyl(pts,1.5 if n=='FC 30.5' else 1.25,ZE-1,ZE+10),cyl(pts,3.2 if n=='FC 30.5' else 2.9,ZE-3.5,ZE)]),comp([et,col,carte('Pi',0)]))
    libre('deck+standoffs / body+guards+motors',comp([et,col]),comp([struct,mot])); libre('deck screws M3x20 / body+battery',vet,comp([cor,bat['80x38x30']]))
    chk('deck screws: engagement 5 to 7 mm',5<=20-H<=7,f'{20-H} mm in the standoff')
    libre('camera base+screws / body+guards+battery',comp([so]),comp([struct,bat['80x38x30']])); libre('base M3 screws / body+base+Pi',vso,comp([cor,so,carte('Pi',0)]))
    print('--- motor screwdriver')
    ob=comp([cor,san['80x38x30'],bat['80x38x30'],so]); r=0
    VT=[]
    for V in VMS.values(): VT+=[q for q in V[:4] if all(math.dist(q,u)>.1 for u in VT)]      # one cylinder at a time: overlapping ones give zero volume
    for k in(2,3,4,5,6,7):
        if max(vol(cyl([q],k,-P['foot_h']-30,-P['pad_t']-2),ob) for q in VT)>.01: break
        r=k
    chk('straight shaft, clear radius >= 3 mm',r>=3,f'{r} mm'); v=max(vol(cyl([q],9,-P['foot_h']-60,-P['foot_h']+15),cor) for q in VT); chk('handle r=9 under foot tip',v<.01,f'{v:.2f} mm3')
    print('--- ground clearance')
    for k,b in san.items(): z=b.val().BoundingBox().zmin; chk(f'strap under battery {k} >= 8 mm',P['foot_h']+z>=8,f"{P['foot_h']+z:.1f} mm")
if 'camera' in Q:
    print('--- camera'); fixe=comp([struct,so,piv,vso,bat['80x38x30'],mot,hel,hel0,carte('Pi',0)]); g=[]
    for t in range(-10,41,10):
        c=comp([m.monte_cam(be,t),cam(t)]); g.append(P['foot_h']+c.val().BoundingBox().zmin); libre(f'cradle+camera at {t} deg',c,fixe)
    GC=R.limit('clearance.camera_ground'); chk(f'camera ground clearance >= {GC:g} mm',min(g)>=GC,f'{min(g):.1f} mm (worst tilt)','clearance.camera_ground')
    x=CAM['pivot_x']; nap=comp([bb(x+3,x+6,-8.5,8.5,3,25),bb(50,x+6,-8.5,8.5,23,25)]); libre('ribbon passage 17x2 to the top',nap,comp([struct,so,vso,bat['80x38x30'],et,col,mot]))
    rng=np.random.default_rng(0); pts=lambda o,n:np.array(tm(o).sample(n,seed=0))
    def disque(z,n=60000):
        r=P['prop_r']*np.sqrt(rng.random(n)); a=2*np.pi*rng.random(n); r[:n//3]=P['prop_r']; a[:n//3]=np.linspace(0,2*np.pi,n//3)
        return np.vstack([np.c_[r*np.cos(a)+D,r*np.sin(a)+s*D,np.full(n,z)] for s in(-1,1)])
    S={'body+feet+base':pts(comp([cor,so]),150000),'motors':pts(mot,40000),'guards':pts(pro,300000),'propellers':np.vstack([disque(z) for z in np.linspace(MH+DZ[0],ZG+MH+DZ[1],7)])}
    def vu(X,t,h,v):
        th=math.radians(t);c,s=math.cos(th),math.sin(th); a,b=CAM['recul']+7.0,14.4-CAM['axe']
        d=X-np.array([x+a*c+b*s,0,zp-a*s+b*c]); X1=d[:,0]*c-d[:,2]*s; Z1=d[:,0]*s+d[:,2]*c; k=X1>1
        return int(((np.abs(d[k,1])<X1[k]*math.tan(math.radians(h/2)))&(np.abs(Z1[k])<X1[k]*math.tan(math.radians(v/2)))).sum())
    for n,h,v in(('standard 66x41',66,41),('wide 102x67',102,67)):
        q={k:next((t for t in range(0,41) if vu(X,t,h,v)==0),99) for k,X in S.items()}; full=[t for t in range(-10,41) if sum(vu(X,t,h,v) for X in S.values())==0]
        chk(f'{n}: field clear at a tilt <= 15 deg',full and abs(min(full,key=abs))<=15,f'clear tilts {full[0] if full else "-"}..{full[-1] if full else "-"} deg ; min per obstacle {q} ; visible at 0 deg {({k:vu(X,0,h,v) for k,X in S.items()})}')
if 'reste' in Q:
    print('--- material around M3 holes (cuts at 1 mm below face)')
    def matiere(o,pts,z,r):
        L=tm(o).section((0,0,1),(0,0,z)).discrete; best=9e9
        R=[np.vstack([a+(b-a)*k for k in np.linspace(0,1,200)[:,None,None]])[:,:2] for l in L for a,b in [(l[:-1],l[1:])]]
        for px,py in pts:
            for q in R:
                d=np.hypot(q[:,0]-px,q[:,1]-py)
                if d.max()>r+.05: best=min(best,d.min()-r)
        return best
    b0=f.corps(); so0,et0=m.cam_socle(),m.etage(); BM=[bras(P['R']+x,y,q) for q in range(4) for x,y in PATTERNS[0]]
    for n,o,pts,z in(('body ETAGE',b0,ETAGE,1),('body BORD',b0,BORD,1),('body FC 30.5',b0,FC,1),('deck 70 square',et0,ETAGE,1),('deck FC 30.5',et0,FC,1),('camera base',so0,[(64,-20),(64,20)],1)):
        v=matiere(o,pts,z,1.7); MINI=R.limit('strength.material_around_module_holes'); chk(f'{n} >= {MINI:g} mm',v>=MINI-.02,f'{v:.2f} mm','strength.material_around_module_holes')
    for n,o,pts,z,r in(('body motor',b0,BM,1,M['hole']/2),('guard motor',f.protection(),[(x,-y) for x,y in PATTERNS[0]],1,M['hole']/2)): print('EXCEPTION (round holes only)',n,f'{matiere(o,pts,z,r):.2f} mm')
    print('EXCEPTION (imposed by the motor) body, outer edge of counterbores: %.2f mm'%(P['pad_r']-max(b for _,b in M['patterns'])/2-M['bore']/2))
    print('--- printing')
    for n,o in(('body',b0),('guard',f.protection()),('base',so0),('cradle',be),('deck',et0)):
        t=tm(o); k=(t.face_normals[:,2]<-math.sin(math.radians(R.limit('print.max_overhang_angle')))-1e-3)&(t.triangles_center[:,2]>.05); a=t.area_faces[k].sum()
        chk(f'{n}: 1 solid, watertight, overhang > 45 deg < 60 mm2',a<R.limit('print.max_overhang_area') and t.is_watertight and o.solids().size()==1 and o.val().isValid() and abs(t.bounds[0][2])<.01,f'{a:.1f} mm2')
    for i in(1,2,3):
        t=trimesh.load(f'plateau_{i}.stl'); B=t.bounds; w=t.split(only_watertight=False)
        ec=min([np.inf]+[cKDTree(w[a].sample(40000,seed=0)).query(w[b].sample(40000,seed=1))[0].min() for a in range(len(w)) for b in range(a)])
        chk(f'plate {i} inside 225x225',B[0][:2].min()>=2 and B[1][:2].max()<=223 and B[1][2]<=265 and abs(B[0][2])<.01 and ec>=3,f'{B.round(1).tolist()} ; {len(w)} parts, min gap {ec:.1f} mm')
print('SUMMARY','ALL OK' if ok else 'FAIL'); R.done(); sys.exit(not ok)

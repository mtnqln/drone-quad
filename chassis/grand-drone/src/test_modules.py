"""Controles de l'interface modulaire. Lancer depuis build/ : python3 ../src/test_modules.py [interf|camera|reste|pile] (sans argument: tout)"""
import os,sys,math,pathlib,numpy as np,cadquery as cq,trimesh
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'bench'))
from common import Report
import frame as f
from modules import *
Q=sys.argv[1:] or ['interf','camera','reste','pile']
T=P['plate_t'];ZT=T+P['arm_h'];ok=True
R=Report('grand-drone');BAT=R.limit('assembly.battery_envelopes')     # limites communes: chassis/bench/limits.yaml
def chk(n,c,v='',lim=None):
    global ok; ok&=bool(c); print(('OK   ' if c else 'ECHEC'),n,v); R.check(n,c,v,lim,show=False)
def bb(x0,x1,y0,y1,z0,z1): return cq.Workplane('XY').box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def cyl(x,y,r,z0,z1): return cq.Workplane('XY',origin=(x,y,z0)).circle(r).extrude(z1-z0)
def comp(l): return cq.Workplane(obj=cq.Compound.makeCompound([s for o in l for s in o.solids().vals()]))
def vol(a,b):
    A,B=a.val().BoundingBox(),b.val().BoundingBox()
    if any(getattr(A,k+'max')<=getattr(B,k+'min') or getattr(B,k+'max')<=getattr(A,k+'min') for k in 'xyz'): return 0
    t=0
    for s in a.solids().vals():
        for u in b.solids().vals():
            t+=s.intersect(u).Volume()
    return t
bot,top=f.bottom(),f.top().translate((0,0,ZT))
arms=comp([f.assembly_arm(f.arm(),q) for q in range(4)])
batt={f'{l}x{w}x{h}':bb(-l/2,l/2,-w/2,w/2,T,T+h) for l,w,h in BAT}
# tete+rondelle ou ecrou nylstop: cylindre r3.5 h4.5 de chaque cote des 24 trous (enveloppe majorante)
quinc=comp([cyl(x,y,3.5,z,z+4.5) for x,y in MOD_PTS for z in(-4.5,T,ZT-4.5,ZT+T)])
bras_vis=comp([cyl(r*math.cos(t)-y*math.sin(t),r*math.sin(t)+y*math.cos(t),4.0,z,z+5) for q in range(4) for t in[math.radians(45+90*q)] for r in P['bolt_r'] for y in(-11,11) for z in(-5,ZT+T)])
Z0=ZT+T; pi=bb(-32.5,55.5,-29.5,28,Z0+3.5,Z0+6+1.6+17)   # Pi 5: carte, USB depassant de 3 mm, 17 mm de haut suppose
uno=bb(-36,34.3+3,-26.7,26.7,Z0+3.5,Z0+6+1.6+12)
COL=30; col=comp([cyl(x,y,3.2,Z0,Z0+COL) for x,y in MOD_PTS[:4]]); ZE=Z0+COL; et=etage().translate((0,0,ZE))
et_vis=comp([cyl(x,y,3.5,ZE+4,ZE+7) for x,y in MOD_PTS[:4]])
jet=bb(-46.95,53.05,-45.7,33.3,ZE+4+8-4.3,ZE+4+8+1.6+16.7) # carte porteuse 100x79 sur entretoises 8 mm, composants dessous 4.3
be=cam_berceau()
def cam(t):
    y0=-CAM['axe']
    e=cq.Workplane('XY').box(25,23.862,1.12,centered=(True,False,False)).translate((0,y0,-1.12))
    e=e.union(cq.Workplane('XY').box(10.8,10.8,5.9,centered=(True,True,False)).translate((0,y0+14.4,-7.0)))
    e=e.union(cq.Workplane('XY').box(19.61,5.71,2.75,centered=(True,False,False)).translate((0,y0+23.862-5.71,0)))
    return monte_cam(e,t)
so=monte_socle(); piv=comp([bb(CAM['pivot_x']-3,CAM['pivot_x']+3,*sorted((s*20.8,s*24.5)),10,16) for s in(-1,1)])
struct=comp([bot,top,arms])
if 'reste' in Q:
    print('--- matiere autour des trous (plan)')
    for n,o in(('basse',f.bottom()),('haute',f.top())):
        fa=max(cq.Workplane(obj=o.val().intersect(cq.Workplane('XY',origin=(0,0,2)).rect(400,400).extrude(.01).val())).faces('<Z').vals(),key=lambda a:a.Area())
        rings=[[(v.x,v.y) for v in w.positions(np.linspace(0,1,1500))] for w in [fa.outerWire()]+fa.innerWires()]
        best=9e9
        for x,y in MOD_PTS:
            for r in rings:
                q=np.array(r); d=np.hypot(q[:,0]-x,q[:,1]-y)
                if d.max()<MOD['d']/2+.05: continue
                if d.min()-MOD['d']/2<best: best=d.min()-MOD['d']/2; w=(x,y)
        MINI=R.limit('strength.material_around_module_holes'); chk(f'plaque {n}: matiere mini >= {MINI:g} mm',best>=MINI-.02,f'{best:.2f} mm au trou {w}','strength.material_around_module_holes')
if 'interf' in Q:
    print('--- interferences (mm3)')
    for n,o in{'quincaillerie des 24 trous':quinc,'socle camera':so,'colonnes+etage':comp([col,et,et_vis])}.items():
        v=vol(o,struct); chk(n+' / plaques+bras',v<.01,f'{v:.3f}','clearance.interference_volume')
        v=vol(o,comp([bras_vis,pi,uno])); chk(n+' / vis de bras+Pi+Uno',v<.01,f'{v:.3f}')
        for k,b in batt.items():
            v=vol(o,b); chk(n+f' / batterie {k}',v<.01,f'{v:.3f}')
    chk('Jetson / etage+vis+colonnes',vol(jet,comp([et,et_vis,col]))<.01)
    for q in range(4):
        for z in(0,ZT):
            o=so.rotate((0,0,0),(0,0,1),90*q).translate((0,0,z)); v=vol(o,comp([struct,batt['155x48x24'],pi,et,col])); chk(f'socle cote {90*q} plaque {"haute" if z else "basse"}',v<.01,f'{v:.3f}')
if 'camera' in Q:
    fixe=comp([struct,so,piv,batt['155x48x24'],quinc,pi]); 
    for t in(-10,0,10,20,30,40):
        c=monte_cam(be,t).union(cam(t)); v=vol(c,fixe); z=c.val().BoundingBox().zmin
        chk(f'berceau+camera a {t} deg',v<.01 and 20+z>=R.limit('clearance.camera_ground'),f'{v:.3f} ; point bas z={z:.1f} donc garde {20+z:.1f} mm','clearance.camera_ground')
    # nappe CSI 16 mm: du connecteur vers le dessus de la plaque haute
    for l,w,hh in BAT[:0:-1]:
        v=vol(bb(-250,l/2,-w/2,w/2,T,T+hh),comp([struct,quinc,so])); chk(f'batterie {l} glissee par l arriere, camera montee',v<.01,f'{v:.3f}')
    nap=comp([bb(82,97,-8.5,8.5,29.5,31.5),bb(82,84,-8.5,8.5,29.5,48),bb(56,84,-8.5,8.5,46,48)])
    v=vol(nap,comp([struct,quinc,batt['155x48x24'],pi,so,col,et])); chk('passage nappe CSI 17x2',v<.01,f'{v:.3f}')
if 'reste' in Q:
    print('--- helices')
    D=P['R']/math.sqrt(2)
    def dist(o):
        V=np.array([v.toTuple() for v in o.val().tessellate(.1)[0]]); return min(np.hypot(V[:,0]-a,V[:,1]-b).min() for a in(-D,D) for b in(-D,D))-127
    for n,o in{'camera+socle':comp([so,monte_cam(be,0),cam(0)]),'etage':et,'Jetson':jet,'Pi':pi}.items():
        d=dist(o); chk(f'{n} hors du disque (projection, toute hauteur)',d>10,f'{d:.1f} mm')
    print('--- champ camera')
    rng=np.random.default_rng(0)
    msh=lambda o:np.array(trimesh.Trimesh(*[np.array(a) for a in(lambda q:([v.toTuple() for v in q[0]],q[1]))(o.val().tessellate(.1))]).sample(60000,seed=0))
    S=msh(comp([struct,so])); 
    def disque(z):
        r=127*np.sqrt(rng.random(40000));a=2*np.pi*rng.random(40000);a[:15000]=np.linspace(0,2*np.pi,15000);r[:15000]=127
        return np.vstack([np.c_[r*np.cos(a)+D,r*np.sin(a)+s*D,np.full(40000,z)] for s in(-1,1)])
    HP=ZT+f.M['prop']-1; rm=R.limit('assembly.motor_max_diameter')/2 if os.environ.get('BENCH_VERSION') else 14      # lowest blade height; 14: motor of the published version
    mot=np.array([(D+rm*math.cos(a),s*D+rm*math.sin(a),z) for s in(-1,1) for a in np.linspace(0,6.28,60) for z in range(40,int(HP)+8)])
    def vu(X,t,h,v):
        th=math.radians(t);c,s=math.cos(th),math.sin(th); a,b=CAM['recul']+7.0,14.4-CAM['axe']
        O=np.array([CAM['pivot_x']+a*c+b*s,0,P['plate_t']+CAM['pivot_z']-a*s+b*c]); d=X-O
        x=d[:,0]*c-d[:,2]*s; z=d[:,0]*s+d[:,2]*c
        k=x>1; return int(((np.abs(d[:,1][k])<x[k]*math.tan(math.radians(h/2)))&(np.abs(z[k])<x[k]*math.tan(math.radians(v/2)))).sum()),O
    for n,h,v in(('standard',66,41),('wide',102,67)):
        for t in range(0,41): 
            if vu(np.vstack([S,mot]),t,h,v)[0]==0: break
        print(f'{n}: structure+moteurs hors champ des {t} deg')
        for z in(HP,HP+5,HP+10):
            X=np.vstack([S,mot,disque(z)])
            for t in range(0,41):
                if vu(X,t,h,v)[0]==0: break
            print(f'   pale au plus bas a z={z}: champ entierement libre des {t} deg vers le bas'); 
            if z==HP: chk(n+' degageable dans la course 0-40 deg',t<40,f'{t} deg')
        sans=vu(disque(HP+5),0,h,v)[0]; print('   points de disque visibles a 0 deg:',sans,'sur 80000; optique',vu(S,0,h,v)[1].round(1))
    print('--- surplombs (sens impression)')
    for n,o,rot in(('socle',cam_socle(),'y'),('berceau',cam_berceau(),'x'),('etage',etage(),None),('basse',f.bottom(),None),('haute',f.top(),None)):
        q=o.val().tessellate(.02,.1);t=trimesh.Trimesh([v.toTuple() for v in q[0]],q[1])
        k=(t.face_normals[:,2]<-math.sin(math.radians(R.limit('print.max_overhang_angle')))-1e-3)&(t.triangles_center[:,2]>.05)
        zz=t.triangles_center[k][:,2]; chk(f'{n}: surplomb > 45 deg hors lit',t.area_faces[k].sum()<R.limit('print.max_overhang_area'),f'{t.area_faces[k].sum():.1f} mm2 (voutes des trous horizontaux 3.4 mm); etanche {t.is_watertight}')
if 'pile' in Q:
    print('--- pile centrale: ESC 4 en 1 + controleur 30.5, sous l etage')
    L,_,HP=R.limit('clearance.esc_stack_envelope');LV=30; pile=bb(-L/2,L/2,-L/2,L/2,Z0,Z0+HP); etg=comp([col,et])
    v4=comp([cyl(x,y,1.5,ZT,ZT+LV) for x,y in f.FC]); tetes=comp([cyl(x,y,3.5,ZT-3.5,ZT) for x,y in f.FC])   # M3x30 par le dessous
    ec=comp([cyl(x,y,3.5,z,z+3.5) for x,y in MOD_PTS[:4] for z in(ZT-3.5,)])
    def lib(n,a,b): v=vol(a,b); chk(n,v<.01,f'{v:.3f}')
    lib(f'enveloppe {L}x{L}x{HP} / plaques+bras+etage+vis de bras',pile,comp([struct,etg,bras_vis]))
    chk('marge sous l etage >= 3 mm',ZE-(Z0+HP)>=3,f'{ZE-Z0-HP} mm'); chk(f'vis M3x{LV}: bout sous l etage',ZE-(ZT+LV)>=3,f'{ZE-ZT-LV} mm')
    lib('vis M3x30 / plaque haute+etage',v4,comp([top,etg])); lib('tetes / plaque+bras+vis etage',tetes,comp([struct,ec]))
    for l,w,h in BAT:
        lib(f'tetes / batterie {l}x{w}x{h}+sangle 2 mm',tetes,bb(-l/2,l/2,-w/2-2,w/2+2,T,T+h+2))
    # 3 fils 18 AWG par bras: nappe 8x3 sur le bras, entre les boulons, puis a cote de l entretoise
    def fils(q):
        n=comp([bb(98,200,-4,4,ZT,ZT+3),bb(95,98,-4,4,ZT,Z0+3),bb(60,98,-4,4,Z0,Z0+3)]).rotate((0,0,0),(0,0,1),45)
        return comp([n,bb(39.5,47.5,18,46,Z0,Z0+3),bb(31,47.5,18,28,Z0,Z0+3)]).rotate((0,0,0),(0,0,1),90*q)
    F=comp([fils(q) for q in range(4)]); xt=bb(-68,-59,-8.5,8.5,T,Z0+20); cond=bb(-14,14,32,45,Z0,Z0+13)
    lib('fils moteurs / tout',F,comp([struct,etg,bras_vis,pile])); lib('condensateur 13x28 / tout',cond,comp([struct,etg,bras_vis,pile,F]))
    for l,w,h in BAT[:2]: lib(f'XT60 par la fenetre arriere / tout, batterie {l}',xt,comp([struct,etg,bras_vis,pile,F,cond,bb(-l/2,l/2,-w/2,w/2,T,T+h)]))
    lg=(200-60)+4+(46-18)+(47.5-31); print(f'   trajet moteur (r=200) -> bord de l enveloppe: environ {lg:.0f} mm')
print('BILAN','TOUT OK' if ok else 'ECHEC')
R.done(); sys.exit(not ok)

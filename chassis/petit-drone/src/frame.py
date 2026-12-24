"""Petit drone d'interieur: quad X 260 en UN bloc - unites mm.
Sens d'impression: dessus du drone sur le lit (z=0), pieds vers le haut. Repere drone: z=0 dessus, z negatif vers le bas, +X = avant."""
import cadquery as cq, math, json, pathlib, sys
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'commun'))
import motors
P=dict(R=130.0,r0=43.0,arm_h=14.0,root_x=62.0,plate_t=4.0,hw_root=10.0,hw_tip=8.0,pad_r=14.5,pad_t=6.0,seat_t=4.0,
 foot_h=50.0,foot_x=101.0,rail_h=6.0,bay_w=38.0,bat_h=30.0,prop_r=63.5)
M=motors.mount('petit-drone'); P.update(pad_r=M['pad']/2,seat_t=M['seat'])      # motor version, see ../../motors.yaml
s2=math.sqrt(2)
ETAGE=[(sx*35.0,sy*35.0) for sx in(-1,1) for sy in(-1,1)]     # meme carre 70x70 que le grand drone
BORD=[(sx*64.0,sy*20.0) for sx in(-1,1) for sy in(-1,1)]      # modules avant et arriere: paire a 40 mm
PI=[(sx*29,sy*24.5) for sx in(-1,1) for sy in(-1,1)]
ZERO=[(sx*29,sy*11.5) for sx in(-1,1) for sy in(-1,1)]
FC=[(sx*15.25,sy*15.25) for sx in(-1,1) for sy in(-1,1)]
def motor_holes(a,b): return [(r*math.cos(math.radians(t)),r*math.sin(math.radians(t))) for r,t in((a/2,45),(b/2,135),(a/2,225),(b/2,315))]
PATTERNS=[motor_holes(*p) for p in M['patterns']]            # one list of 4 screws per accepted pattern
ASSISE=4.0                                                   # matiere sous les ecrous des cartes
def trous(w,pts,d,z=0): return w.cut(cq.Workplane('XY',origin=(0,0,z)).pushPoints(pts).circle(d/2).extrude(80))
def trous_moteur(w,d,z=0,s=1):
    """2 round holes on one axis. On the other axis: 2 slots that accept all PATTERNS, or 2 round holes if there is one pattern. s=-1: part not turned over in the drone."""
    lo,hi=(k(b for _,b in M['patterns'])/2 for k in(min,max))
    w=trous(w,[(x,s*y) for x,y in PATTERNS[0][::1 if lo==hi else 2]],d,z)
    for a in(135,315) if lo<hi else(): w=w.cut(cq.Workplane('XY',origin=(0,0,z)).center((lo+hi)/2,0).slot2D(hi-lo+d,d).extrude(80).rotate((0,0,0),(0,0,1),s*a))
    return w
def bras():
    """Bras selon +X, soude a la plaque, pied compris."""
    p=P; R=p['R']
    plan=cq.Workplane('XY').polyline([(p['r0'],-p['hw_root']),(p['root_x'],-p['hw_root']),(R-8,-p['hw_tip']),(R-8,p['hw_tip']),(p['root_x'],p['hw_root']),(p['r0'],p['hw_root'])]).close().extrude(30)
    plan=plan.edges('|Z and <X').fillet(4)
    cote=cq.Workplane('XZ').polyline([(p['r0'],0),(R-8,0),(R-8,p['pad_t']),(R-13,p['pad_t']+2),(p['root_x'],p['arm_h']),(p['r0'],p['arm_h'])]).close().extrude(50,both=True)
    a=plan.intersect(cote)
    a=a.union(cq.Workplane('XY').center(R,0).circle(p['pad_r']).extrude(p['pad_t']))
    pied=cq.Workplane('XY',origin=(p['foot_x'],0,2)).rect(26,15).workplane(offset=p['foot_h']-2).rect(11,10).loft(ruled=True).edges('not(#Z)').edges('not(|X or |Y)').fillet(3)
    a=a.union(pied)
    a=trous(a,[(R,0)],M['shaft']).translate((-R,0,0)); a=trous_moteur(trous_moteur(a,M['hole']),M['bore'],p['seat_t']).translate((R,0,0))
    a=trous(a,[(R,0)],M['patterns'][0][0],p['seat_t'])       # pas de lamelles entre lamages et trou d'axe
    for x in(70,86):                        # gorges colliers ESC
        hw=p['hw_root']+(p['hw_tip']-p['hw_root'])*(x-p['root_x'])/(R-8-p['root_x'])
        for s in(-1,1): a=a.cut(cq.Workplane('XY').box(4,2,80,centered=(True,True,False)).translate((x,s*hw,0)))
    return a
def corps():
    """Plaque, 4 bras, rails de batterie et nervures: une seule piece."""
    t=P['plate_t']
    w=cq.Workplane('XY').rect(140,52).extrude(t).union(cq.Workplane('XY').rect(90,66).extrude(t)).edges('|Z').fillet(3)
    for q in range(4): w=w.union(bras().rotate((0,0,0),(0,0,1),45+90*q))
    croix=cq.Workplane('XZ').polyline([(0,0),(60,0),(60,P['arm_h']),(43,P['arm_h']),(39,t+P['rail_h']),(0,t+P['rail_h'])]).close().extrude(P['hw_root'],both=True)
    for q in range(4): w=w.union(croix.rotate((0,0,0),(0,0,1),45+90*q))     # bras prolonges sous la batterie: sans elle la plaque s'arrache (securite 1 a l'atterrissage)
    for s in(-1,1):
        w=w.union(cq.Workplane('XY').box(112,3,P['rail_h'],centered=(True,True,False)).translate((0,s*6,t)))        # rails: place pour les ecrous sous la carte
        w=w.union(cq.Workplane('XY').box(66,2.4,P['arm_h']-t,centered=(True,True,False)).translate((0,s*30.2,t)))   # nervures entre bras
        w=w.cut(cq.Workplane('XY').center(0,s*21.4).slot2D(23,3.4).extrude(20))                                     # sangle 20 mm
    for pts,d in((ETAGE,3.4),(BORD,3.4),(PI,3.0),(ZERO,3.0),(FC,3.4),([(0,0)],14)): w=trous(w,pts,d)
    for pts,d in((FC,6.6),(PI,5.8),(ZERO,5.8)): w=trous(w,pts,d,ASSISE)     # lamages des ecrous dans la croix
    return w
def protection():
    """Pare-choc d'une helice, serre entre moteur et bras. Exterieur du drone = +X."""
    ri=P['prop_r']+3.5; re=ri+2.4
    sect=[(0,0)]+[(200*math.cos(math.radians(a)),200*math.sin(math.radians(a))) for a in range(-110,111,20)]
    w=cq.Workplane('XY').circle(re).circle(ri).extrude(8).intersect(cq.Workplane('XY').polyline(sect).close().extrude(8))
    for a in(-85,0,85): w=w.union(cq.Workplane('XY').box(ri+1-10,5,4,centered=(False,True,False)).translate((10,0,0)).rotate((0,0,0),(0,0,1),a))
    w=w.cut(cq.Workplane('XY',origin=(0,0,2.5)).circle(P['pad_r']+.5).extrude(9)).union(cq.Workplane('XY').circle(P['pad_r']).extrude(2.5))
    return trous_moteur(trous(w,[(0,0)],M['shaft']),M['hole'],s=-1)       # le corps est retourne au montage, pas la protection
def exp(s,f): cq.exporters.export(s,f,tolerance=0.02,angularTolerance=0.1)
def comp(l): return cq.Workplane(obj=cq.Compound.makeCompound([s for o in l for s in o.solids().vals()]))
def drone(o): return o.rotate((0,0,0),(1,0,0),180)            # impression -> drone (z=0 dessus, pieds vers le bas)
def monte_protections(): return [protection().rotate((0,0,0),(0,0,1),45+90*q).translate((P['R']*math.cos(math.radians(45+90*q)),P['R']*math.sin(math.radians(45+90*q)),0)) for q in range(4)]
if __name__=='__main__':
    c,g=corps(),protection()
    for n,o in dict(corps=c,protection=g).items():
        v=o.val(); b=v.BoundingBox(); print(n,'solids',o.solids().size(),'valid',v.isValid(),'vol cm3',round(v.Volume()/1000,1),[round(q,1) for q in(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)])
        exp(o,n+'.stl'); cq.exporters.export(o,n+'.step')
    m=112.5; exp(c.translate((m,m,0)),'plateau_1.stl')
    exp(comp([g.translate((36,112.5,0)),g.translate((136,112.5,0))]),'plateau_2.stl')        # a imprimer 2 fois
    mods=[]
    for q in range(4):
        f=lambda x,y:(m+x*math.cos(math.radians(45+90*q))-y*math.sin(math.radians(45+90*q)),m+x*math.sin(math.radians(45+90*q))+y*math.cos(math.radians(45+90*q)))
        mods+=[(*f(P['R'],0),20.0,8.2),(*f(P['foot_x'],0),7.0,15.0),(*f(36,0),12.0,P['arm_h']+.2)]     # moteur, pied, raccord croix-bras
    mods+=[(m+x,m+y,4.5,P['arm_h']+.2,1.7) for x,y in ETAGE]+[(m+x,m+y,5.0,4.2) for x,y in BORD]
    json.dump({1:mods},open('mods.json','w'))
    asm=cq.Assembly(); asm.add(drone(c),name='corps')
    for i,o in enumerate(monte_protections()): asm.add(o,name=f'protection{i}')
    asm.export('assemblage.step'); exp(comp([drone(c)]+monte_protections()),'assemblage.stl')

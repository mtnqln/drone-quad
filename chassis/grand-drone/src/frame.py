"""Chassis quad X 440 - unites mm. Repere drone: z=0 dessous plaque basse, +X = avant, baie batterie selon X."""
import cadquery as cq, math, json, pathlib, sys
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'commun'))
import motors
P=dict(R=220.0,r0=56.0,arm_h=36.0,plate_t=4.0,hw_root=17.0,hw_tip=11.0,pad_r=18.0,pad_t=6.0,seat_t=4.6,
 foot_h=60.0,foot_x=189.0,bolt_r=(64.0,86.0),bolt_y=11.0,bolt_d=3.6,land_r=94.0,land_hw=18.0,bay_w=52.0)
M=motors.mount('grand-drone'); P.update(pad_r=M['pad']/2,seat_t=M['seat'])      # motor version, see ../../motors.yaml. Only the arm uses it
s2=math.sqrt(2)
# Interface modulaire, identique sur les 2 plaques: paires M3 a l'entraxe unique de 70 mm.
# 4 trous au centre (carre 70x70, colonnes d'etage) + 2 par cote a 74 mm du centre (modules exterieurs).
MOD=dict(e=70.0,bord=74.0,d=3.4)
MOD_PTS=[(x*MOD['e']/2,y*MOD['e']/2) for x in(-1,1) for y in(-1,1)]
MOD_PTS+=[p for s in(-1,1) for y in(-MOD['e']/2,MOD['e']/2) for p in((s*MOD['bord'],y),(y,s*MOD['bord']))]
def arm():
    """Orientation impression: face superieure (moteur/ESC) sur le lit z=0, axe radial = +X"""
    p=P; R=p['R']
    plan=(cq.Workplane('XY').polyline([(p['r0'],-p['hw_root']),(96,-p['hw_root']),(R-14,-p['hw_tip']),(R-14,p['hw_tip']),(96,p['hw_root']),(p['r0'],p['hw_root'])]).close().extrude(70))
    plan=plan.edges('|Z and <X').fillet(4)
    side=(cq.Workplane('XZ').polyline([(p['r0'],0),(R-12,0),(R-12,p['pad_t']),(R-20,13),(100,p['arm_h']),(p['r0'],p['arm_h'])]).close().extrude(50,both=True))
    body=plan.intersect(side)
    pad=cq.Workplane('XY').center(R,0).circle(p['pad_r']).extrude(p['pad_t'])
    foot=(cq.Workplane('XY',origin=(p['foot_x']-2,0,2)).rect(30,20).workplane(offset=p['foot_h']-2).center(2,0).rect(12,12).loft(ruled=True).edges('not(#Z)').edges('not(|X or |Y)').fillet(4))
    a=body.union(pad).union(foot)
    # percages tronc
    for x in p['bolt_r']:
        for y in (-p['bolt_y'],p['bolt_y']):
            a=a.cut(cq.Workplane('XY').center(x,y).circle(p['bolt_d']/2).extrude(80))
    # motor: shaft hole, 4 holes of the reference pattern, counterbores for the screw heads
    a=a.cut(cq.Workplane('XY').center(R,0).circle(M['shaft']/2).extrude(80))
    for k in range(4):
        ang=45+90*k; rr=M['patterns'][0][k%2]/2   # 2212: 16 on one axis, 19 on the other
        X=R+rr*math.cos(math.radians(ang)); Y=rr*math.sin(math.radians(ang))
        a=a.cut(cq.Workplane('XY').center(X,Y).circle(M['hole']/2).extrude(80))
        a=a.cut(cq.Workplane('XY').workplane(offset=p['seat_t']).center(X,Y).circle(M['bore']/2).extrude(80))
    # degagement central: evite des lamelles < 0.4 mm entre lamages et trou d'axe
    a=a.cut(cq.Workplane('XY').workplane(offset=p['seat_t']).center(R,0).circle(M['patterns'][0][0]/2).extrude(80))
    # gorges colliers ESC
    for x in (112,146):
        hw=p['hw_root']+(p['hw_tip']-p['hw_root'])*(x-96)/(R-14-96)
        for sgn in(-1,1):
            a=a.cut(cq.Workplane('XY').box(5,2.4,80,centered=(True,True,False)).translate((x,sgn*(hw),0)))
    return a
def outline(t):
    L,w=P['land_r'],P['land_hw']; a=(L+w)/s2; b=(L-w)/s2
    pts=[(a,b),(b,a),(-b,a),(-a,b),(-a,-b),(-b,-a),(b,-a),(a,-b)]
    return cq.Workplane('XY').polyline(pts).close().extrude(t).edges('|Z').fillet(6)
def bolts(w):
    for q in range(4):
        for x in P['bolt_r']:
            for y in(-P['bolt_y'],P['bolt_y']):
                th=math.radians(45+90*q); X=x*math.cos(th)-y*math.sin(th); Y=x*math.sin(th)+y*math.cos(th)
                w=w.cut(cq.Workplane('XY').center(X,Y).circle(P['bolt_d']/2).extrude(20))
    return w
def windows(w,axes=(0,90,180,270)):
    for a in axes:
        c=cq.Workplane('XY').polyline([(-9,39),(9,39),(39,69),(-39,69)]).close().extrude(20).edges('|Z').fillet(3).rotate((0,0,0),(0,0,1),a)
        w=w.cut(c)
    return w
def plate():
    return windows(bolts(outline(P['plate_t']))).cut(cq.Workplane('XY').pushPoints(MOD_PTS).circle(MOD['d']/2).extrude(20))
def bottom():
    w=plate()
    for s in(-1,1):
        rib=cq.Workplane('XY').box(34,2.4,7,centered=(True,True,False)).translate((0,s*(P['bay_w']/2+1.2),P['plate_t']-0.0))
        w=w.union(rib)
        for x in(-31,31):
            for y in(20.0,28.5):
                w=w.cut(cq.Workplane('XY').center(x,s*y).slot2D(23,3.6).extrude(20))
    return w
PI=[(sx*29,sy*24.5) for sx in(-1,1) for sy in(-1,1)]
UNO=[(13.97-34.29,2.54-26.67),(15.24-34.29,50.8-26.67),(66.04-34.29,7.62-26.67),(66.04-34.29,35.56-26.67)]
FC=[(sx*15.25,sy*15.25) for sx in(-1,1) for sy in(-1,1)]
def top():
    w=plate()
    for pts,d in((PI,3.0),(UNO,3.0),(FC,3.4)):
        w=w.cut(cq.Workplane('XY').pushPoints(pts).circle(d/2).extrude(20))
    return w.cut(cq.Workplane('XY').rect(20,20).extrude(20).edges('|Z').fillet(4))
def spacer(): return cq.Workplane('XY').circle(2.5).circle(1.45).extrude(6)  # OD 5: ne touche pas la broche SCL de l'Uno
def assembly_arm(a,q):
    return a.rotate((0,0,0),(1,0,0),180).translate((0,0,P['plate_t']+P['arm_h'])).rotate((0,0,0),(0,0,1),45+90*q)
def exp(s,f): cq.exporters.export(s,f,tolerance=0.02,angularTolerance=0.1)
if __name__=='__main__':
    a,b,t,sp=arm(),bottom(),top(),spacer()
    for n,o in dict(arm=a,bottom=b,top=t,spacer=sp).items():
        v=o.val(); bb=v.BoundingBox(); print(n,'solids',o.solids().size(),'valid',v.isValid(),'vol cm3',round(v.Volume()/1000,1),[round(q,1) for q in(bb.xmin,bb.xmax,bb.ymin,bb.ymax,bb.zmin,bb.zmax)])
        exp(o,n+'.stl'); cq.exporters.export(o,n+'.step')
    # placement plateau 225x225
    A0=a.translate((-P['r0'],0,0)); L=P['R']+P['pad_r']-P['r0']
    lo=7.0; hi=lo+L; edge=218.0
    armH=A0.translate((lo,edge-P['pad_r'],0)); armV=A0.rotate((0,0,0),(0,0,1),90).translate((edge-P['pad_r'],lo,0))
    pc=8+ (P['land_r']+P['land_hw'])/s2
    def comp(l): return cq.Workplane(obj=cq.Compound.makeCompound([s for o in l for s in o.solids().vals()]))
    exp(comp([b.translate((pc,pc,0)),armH,armV]),'plateau_1.stl')
    sps=[sp.translate((174,20+14*i,0)) for i in range(6)]
    exp(comp([t.translate((pc,pc,0)),armH,armV]+sps),'plateau_2.stl')
    # zones de remplissage 100% (modificateurs slicer), en coordonnees plateau
    mods=[]
    def armpt(o,x,y): return (x-P['r0']+lo, edge-P['pad_r']+y) if o=='H' else (edge-P['pad_r']-y, x-P['r0']+lo)
    for o in 'HV':
        mods.append((*armpt(o,P['R'],0),19.0,6.2))
        for x in P['bolt_r']:   # colonnes pleines: sans elles le serrage ecrase le remplissage a 15 %
            for y in(-P['bolt_y'],P['bolt_y']): mods.append((*armpt(o,x,y),4.5,P['arm_h']+.2,1.8))
    for q in range(4):
        for x in P['bolt_r']:
            for y in(-P['bolt_y'],P['bolt_y']):
                th=math.radians(45+90*q); mods.append((pc+x*math.cos(th)-y*math.sin(th),pc+x*math.sin(th)+y*math.cos(th),6.0,P['plate_t']+1))
    json.dump({1:mods,2:mods},open('mods.json','w'))
    asm=cq.Assembly(); 
    asm.add(b,name='bottom').add(t.translate((0,0,P['plate_t']+P['arm_h'])),name='top')
    for q in range(4): asm.add(assembly_arm(a,q),name=f'arm{q}')
    asm.save('assemblage.step')
    asm_l=[b,t.translate((0,0,P['plate_t']+P['arm_h']))]+[assembly_arm(a,q) for q in range(4)]
    exp(comp(asm_l),'assemblage.stl')
    # interferences
    for i in range(len(asm_l)):
        for j in range(i+1,len(asm_l)):
            v=asm_l[i].intersect(asm_l[j]).val()
            vol=v.Volume() if v else 0
            if vol>0.01: print('INTERF',i,j,vol)

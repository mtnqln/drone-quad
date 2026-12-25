"""Architecture 2: 2-plate sandwich + 4 bolted arms for petit-drone.
Plates on plate 1, 4 replaceable arms on plate 2 (zero overhangs, zero supports)."""
import json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import common_idea as ci

DEFAULTS=dict(arm_w=15.0,arm_h=8.5,plate_t=3.5,R=130.0)
BOLT_R=(30.0,41.0)     # 2 M3 bolts per arm along the 45 deg axis (clear of FC at r=21.6 and ETAGE at r=49.5)
BOLT_D=3.4

def bolt_pts():
    pts=[]
    for k in range(4):
        rad=math.radians(45+90*k); c,s=math.cos(rad),math.sin(rad)
        for r in BOLT_R: pts.append((r*c,r*s))
    return pts

def foot_h(p):
    """Height from arm top (z=0 in print/drone) down to ground: clears arm_h + plate_t + 30 mm battery + 4 mm."""
    return p['arm_h']+p['plate_t']+34.0

def plate(p):
    """Bottom or top plate, lying flat on z=0."""
    import cadquery as cq
    pt=p['plate_t']; w=ci.plate_shape(pt)
    for pts,dia in ((ci.ETAGE+ci.BORD,ci.MOD_HOLE),(ci.FC,3.4),(bolt_pts(),BOLT_D)):
        w=w.cut(cq.Workplane('XY').pushPoints(pts).circle(dia/2).extrude(pt+1))
    return w

def arm(p):
    """Single bolted arm in print position (along +X, upside-down: top face on z=0, foot pointing +Z)."""
    import cadquery as cq
    M,_=ci.motor_info()
    R=p['R']; aw=p['arm_w']; ah=p['arm_h']; st=ci.SEAT_T; fh=foot_h(p)
    pad_r=M['pad']/2+0.5; x0=24.0; x1=R-13.5
    w=cq.Workplane('XY').rect(x1-x0,aw).extrude(ah).translate(((x0+x1)/2,0,0))
    # Motor pad
    w=w.union(cq.Workplane('XY',origin=(R,0,0)).circle(pad_r).extrude(st))
    # Integrated landing foot at R - 24
    w=w.union(cq.Workplane('XY',origin=(R-24.0,0,0)).circle(6.0).extrude(fh))
    # 2 arm bolt holes
    for r in BOLT_R:
        w=w.cut(cq.Workplane('XY',origin=(r,0,0)).circle(BOLT_D/2).extrude(ah+1))
    # Motor mount holes
    w=ci.cut_motor_mount(w,R,0,0,st+1,0.0,M)
    return w

def placed_arms(a):
    """4 arms in drone position: flipped 180 deg around X (top face at z=0), rotated to 45/135/225/315 deg."""
    flipped=a.rotate((0,0,0),(1,0,0),180)
    return [flipped.rotate((0,0,0),(0,0,1),45+90*k) for k in range(4)]

def export(p,out_dir='.'):
    import cadquery as cq
    out=Path(out_dir); pt=p['plate_t']; ah=p['arm_h']
    bot=plate(p); top=plate(p); a=arm(p)
    # Plate 1: bottom + top plates side by side in Y (84 mm each -> 168 + 14 gap = 182 mm < 225 mm)
    p1_pts=[(112.5,62.0),(112.5,163.0)]
    p1=bot.translate((p1_pts[0][0],p1_pts[0][1],0)).union(top.translate((p1_pts[1][0],p1_pts[1][1],0)))
    cq.exporters.export(p1,str(out/'plateau_1.stl'),tolerance=.02,angularTolerance=.1)
    c1=[]
    for cx,cy in p1_pts:
        c1+=[[cx+x,cy+y,5.5,pt,ci.MOD_HOLE/2] for x,y in ci.ETAGE+ci.BORD]
        c1+=[[cx+x,cy+y,5.0,pt,1.7] for x,y in ci.FC]
        c1+=[[cx+x,cy+y,5.0,pt,BOLT_D/2] for x,y in bolt_pts()]
    # Plate 2: 4 arms laid out in Y
    p2=None; c2=[]; bx=25.0
    for i,cy in enumerate((38.0,88.0,138.0,188.0)):
        piece=a.translate((bx,cy,0))
        p2=piece if p2 is None else p2.union(piece)
        for r in BOLT_R: c2.append([bx+r,cy,5.5,ah,BOLT_D/2])
    cq.exporters.export(p2,str(out/'plateau_2.stl'),tolerance=.02,angularTolerance=.1)
    (out/'mods.json').write_text(json.dumps({'1':c1,'2':c2}))

if __name__=='__main__':
    p=ci.load_params(DEFAULTS)
    if len(sys.argv)>1: p=dict(p,**json.loads(sys.argv[1]))
    export(p)

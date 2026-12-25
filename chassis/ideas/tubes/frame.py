"""Architecture 3: Central clamp hub + 4 hollow tubular arms for petit-drone.
Closed hollow chamfered-box tubes with a 48 deg self-supporting internal bore (0 overhang > 45 deg,
continuous axial filament strands along the boom, replaceable per arm)."""
import json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import common_idea as ci

DEFAULTS=dict(tube_w=16.0,tube_h=14.0,wall_t=2.2,hub_t=3.5,R=130.0)
BOLT_R=(30.0,41.0)     # 2 M3 bolts per arm along the 45 deg axis (clear of FC at r=21.6 and ETAGE at r=49.5)
BOLT_D=3.4

def bolt_pts():
    pts=[]
    for k in range(4):
        rad=math.radians(45+90*k); c,s=math.cos(rad),math.sin(rad)
        for r in BOLT_R: pts.append((r*c,r*s))
    return pts

def foot_h(p):
    return p['tube_h']+p['hub_t']+34.0

def hub_plate(p):
    """Bottom or top hub plate, lying flat on z=0."""
    import cadquery as cq
    ht=p['hub_t']; w=ci.plate_shape(ht)
    for pts,dia in ((ci.ETAGE+ci.BORD,ci.MOD_HOLE),(ci.FC,3.4),(bolt_pts(),BOLT_D)):
        w=w.cut(cq.Workplane('XY').pushPoints(pts).circle(dia/2).extrude(ht+1))
    return w

def tube_arm(p):
    """Hollow tubular arm in print position (along +X, upside-down: top face on z=0, foot pointing +Z)."""
    import cadquery as cq
    M,_=ci.motor_info()
    R=p['R']; tw=p['tube_w']; th=p['tube_h']; wt=p['wall_t']; st=ci.SEAT_T; fh=foot_h(p)
    pad_r=M['pad']/2+0.5; x0=24.0; x1=R-13.5
    # Outer tube profile in YZ extruded along +X from x0 to x1 (flat bottom & top, 45 deg top chamfers)
    ch=min(2.5,tw/4,th/4)
    outer=[(-tw/2,0),(tw/2,0),(tw/2,th-ch),(tw/2-ch,th),(-tw/2+ch,th),(-tw/2,th-ch)]
    w=cq.Workplane('YZ',origin=(x0,0,0)).polyline(outer).close().extrude(x1-x0)
    # Hollow internal bore with 48 deg self-supporting gable roof (between hub root x=58 and foot x=R-32)
    bx0,bx1=49.0,R-32.0
    hw=tw/2-wt; z_top=th-wt; roof_h=hw*math.tan(math.radians(48.0)); z_knee=z_top-roof_h
    if bx1>bx0+4.0 and hw>1.0 and z_top>wt+1.5:
        if z_knee>wt+0.5:
            inner=[(-hw,wt),(hw,wt),(hw,z_knee),(0,z_top),(-hw,z_knee)]
        else:
            # Pure triangular 48 deg bore if tube is shallow
            hw2=min(hw,(z_top-wt)/math.tan(math.radians(48.0)))
            inner=[(-hw2,wt),(hw2,wt),(0,z_top)]
        bore=cq.Workplane('YZ',origin=(bx0,0,0)).polyline(inner).close().extrude(bx1-bx0)
        w=w.cut(bore)
        # Wire-entry vent on top face (z=0 in print, top in drone) connects the hollow bore to the outer surface (single mesh shell, zero overhang)
        vent=cq.Workplane('XY',origin=(bx0+4.0,0,0)).rect(6.0,min(4.0,2*hw-1.0)).extrude(wt+1.0)
        w=w.cut(vent)
    # Motor pad
    w=w.union(cq.Workplane('XY',origin=(R,0,0)).circle(pad_r).extrude(st))
    # Integrated landing foot at R - 24
    w=w.union(cq.Workplane('XY',origin=(R-24.0,0,0)).circle(6.0).extrude(fh))
    # 2 hub clamp bolt holes
    for r in BOLT_R:
        w=w.cut(cq.Workplane('XY',origin=(r,0,0)).circle(BOLT_D/2).extrude(th+1))
    # Motor mount holes
    w=ci.cut_motor_mount(w,R,0,0,st+1,0.0,M)
    return w

def placed_tubes(t):
    flipped=t.rotate((0,0,0),(1,0,0),180)
    return [flipped.rotate((0,0,0),(0,0,1),45+90*k) for k in range(4)]

def export(p,out_dir='.'):
    import cadquery as cq
    out=Path(out_dir); ht=p['hub_t']; th=p['tube_h']
    bot=hub_plate(p); top=hub_plate(p); t=tube_arm(p)
    p1_pts=[(112.5,62.0),(112.5,163.0)]
    p1=bot.translate((p1_pts[0][0],p1_pts[0][1],0)).union(top.translate((p1_pts[1][0],p1_pts[1][1],0)))
    cq.exporters.export(p1,str(out/'plateau_1.stl'),tolerance=.02,angularTolerance=.1)
    c1=[]
    for cx,cy in p1_pts:
        c1+=[[cx+x,cy+y,5.5,ht,ci.MOD_HOLE/2] for x,y in ci.ETAGE+ci.BORD]
        c1+=[[cx+x,cy+y,5.0,ht,1.7] for x,y in ci.FC]
        c1+=[[cx+x,cy+y,5.0,ht,BOLT_D/2] for x,y in bolt_pts()]
    p2=None; c2=[]; bx=25.0
    for cy in (38.0,88.0,138.0,188.0):
        piece=t.translate((bx,cy,0))
        p2=piece if p2 is None else p2.union(piece)
        for r in BOLT_R: c2.append([bx+r,cy,5.5,th,BOLT_D/2])
    cq.exporters.export(p2,str(out/'plateau_2.stl'),tolerance=.02,angularTolerance=.1)
    (out/'mods.json').write_text(json.dumps({'1':c1,'2':c2}))

if __name__=='__main__':
    p=ci.load_params(DEFAULTS)
    if len(sys.argv)>1: p=dict(p,**json.loads(sys.argv[1]))
    export(p)

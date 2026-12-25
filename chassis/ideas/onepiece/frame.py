"""Architecture 1: Monobloc single-piece X-frame for petit-drone.
Printed upside-down on 1 plate (zero overhangs, zero supports, no arm bolts)."""
import json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import common_idea as ci

DEFAULTS=dict(arm_w=16.0,arm_h=8.5,plate_t=4.5,R=130.0)
def foot_h(p):
    """Height from z=0 (top of plate) down to ground: clears arm_h + 30 mm battery + 4 mm."""
    return p['arm_h']+34.0

def body(p):
    """Single-piece body in print position (upside-down: top face on z=0, feet pointing +Z)."""
    import cadquery as cq
    M,_=ci.motor_info()
    R=p['R']; aw=p['arm_w']; ah=p['arm_h']; pt=p['plate_t']; st=ci.SEAT_T
    pad_r=M['pad']/2+0.5
    w=ci.plate_shape(pt)
    # 4 diagonal arms + motor pads + integrated landing feet
    for k in range(4):
        ang=45+90*k; rad=math.radians(ang); c,s=math.cos(rad),math.sin(rad)
        mx,my=R*c,R*s
        arm_len=R-13.5
        # Arm beam from center to just before motor pad
        bar=cq.Workplane('XY').rect(arm_len,aw).extrude(ah).translate((arm_len/2,0,0)).rotate((0,0,0),(0,0,1),ang)
        w=w.union(bar)
        # Motor pad (flat on z=0, height seat_t)
        pad=cq.Workplane('XY',origin=(mx,my,0)).circle(pad_r).extrude(st)
        w=w.union(pad)
        # Foot column under arm, clear of motor screw head (radius R - 24 mm)
        fr=R-24.0; fx,fy=fr*c,fr*s
        foot=cq.Workplane('XY',origin=(fx,fy,0)).circle(6.0).extrude(foot_h(p))
        w=w.union(foot)
    # Cut module holes (4 center + 4 front/rear) and FC 30.5x30.5 holes
    for pts,dia in ((ci.ETAGE+ci.BORD,ci.MOD_HOLE),(ci.FC,3.4)):
        w=w.cut(cq.Workplane('XY').pushPoints(pts).circle(dia/2).extrude(max(pt,ah)+1))
    # Cut motor mount holes
    for k in range(4):
        ang=45+90*k; rad=math.radians(ang)
        w=ci.cut_motor_mount(w,R*math.cos(rad),R*math.sin(rad),0,st+1,ang,M)
    return w

def export(p,out_dir='.'):
    import cadquery as cq
    out=Path(out_dir); M,_=ci.motor_info()
    b=body(p)
    cx,cy=112.5,112.5
    cq.exporters.export(b.translate((cx,cy,0)),str(out/'plateau_1.stl'),tolerance=.02,angularTolerance=.1)
    cols=[[cx+x,cy+y,5.5,p['plate_t'],ci.MOD_HOLE/2] for x,y in ci.ETAGE+ci.BORD]
    cols+=[[cx+x,cy+y,5.0,p['plate_t'],1.7] for x,y in ci.FC]
    (out/'mods.json').write_text(json.dumps({'1':cols}))

if __name__=='__main__':
    p=ci.load_params(DEFAULTS)
    if len(sys.argv)>1: p=dict(p,**json.loads(sys.argv[1]))
    export(p)

"""Bench adapter for Architecture 2: 2-plate sandwich + 4 bolted arms (petit-drone)."""
import json,math,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent)]
import common_idea as ci
f=ci.load_frame(HERE)

ARCH_NAME='bolted'
ARCH_DESC='2-plate sandwich with 4 replaceable bolted arms'
REPAIR_PART='arm'
REPAIR_PLATE=(2,4)     # 4 arms on plate 2 -> 1/4 of plate 2 gcode to replace 1 broken arm
DRONE=ci.DRONE
PARAMS=ci.load_params(f.DEFAULTS)
BUILD=[['frame.py',json.dumps(PARAMS)]]
PLATES={1:1,2:1}
SLICER=['--brim-width','5']

VARIANTS=[
    dict(name='light',params=dict(arm_w=13.0,arm_h=7.5,plate_t=3.0,R=128.0)),
    dict(name='balanced',params=dict(arm_w=16.0,arm_h=7.8,plate_t=3.5,R=130.0)),
    dict(name='stiff',params=dict(arm_w=19.0,arm_h=7.8,plate_t=4.0,R=130.0)),
    dict(name='bad_prop_overlap',params=dict(arm_w=15.0,arm_h=7.5,plate_t=3.5,R=85.0)),
    dict(name='bad_thin_plate',params=dict(arm_w=15.0,arm_h=7.5,plate_t=0.3,R=130.0)),
]

def quick_check(p,limits):
    M,_=ci.motor_info()
    R=p['R']; aw=p['arm_w']; ah=p['arm_h']; pt=p['plate_t']; pad_r=M['pad']/2+0.5
    bed_xy=max(126.0,182.0,R+pad_r+25.0)
    bed_z=f.foot_h(p)
    min_wall=min(aw,ah,pt)
    vol_plates=2*126*84*pt
    vol_one_arm=(R-26)*aw*ah+math.pi*pad_r**2*ci.SEAT_T+math.pi*6**2*(f.foot_h(p)-ah)
    vol=vol_plates+4*vol_one_arm
    est_mass=vol*ci.PLA_DENSITY*ci.EFF_FILL
    ok,reasons,tw=ci.common_analytical_checks(p,limits,bed_xy,bed_z,min_wall,est_mass,screws_g=24.0)
    sec_z=aw*ah**2/6.0
    if sec_z<100.0: ok=False; reasons.append(f'arm section modulus {sec_z:.0f} < 100 mm3 (too weak)')
    stiff=aw*ah**3/12.0/max(1.0,(R-50)**3)*1e6
    return ok,reasons,dict(mass_g=round(est_mass,1),tw=round(tw,2),stiffness_index=round(stiff,2),repair_fraction=round(vol_one_arm/vol,3))

def design():
    import cadquery as cq
    from common import Design,Part,Mount,spec
    p=PARAMS; M,motor=ci.motor_info(); R=p['R']; pt=p['plate_t']; ah=p['arm_h']; st=ci.SEAT_T; fh=f.foot_h(p)
    bot=f.plate(p); top=f.plate(p); a=f.arm(p)
    bot_d=bot.translate((0,0,-ah-pt)); top_d=top
    r=R/math.sqrt(2); seats=[(x,y,0.0) for x in(-r,r) for y in(-r,r)]
    fr=(R-24.0)/math.sqrt(2); feet=[(x,y,-fh,5.0) for x in(-fr,fr) for y in(-fr,fr)]
    bolts=f.bolt_pts()
    structure=dict(
        parts=['arm','bottom','top'],size=6.5,motor_part='arm',motors=seats,
        motor_ring=(M['shaft']/2,max(max(q) for q in M['patterns'])/2+1.5),
        foot_part='arm',feet=feet,
        joints=[('top','arm',x,y,0.0,f.BOLT_D/2,3.5) for x,y in bolts]+[('bottom','arm',x,y,-ah,f.BOLT_D/2,3.5) for x,y in bolts],
        carried=dict(
            stack=dict(part='top',z=pt,at=ci.FC,ring=(1.7,2.9),centre=(0,0,pt+13)),
            battery=dict(part='bottom',z=-ah-pt,at=[(0,0)],size=(60,34),centre=(0,0,-ah-pt-15)),
            centre=dict(part='top',z=pt,at=ci.ETAGE,ring=(1.7,2.9),centre=(0,0,pt+43)),
            front=dict(part='bottom',z=-ah-pt,at=[q for q in ci.BORD if q[0]>0],size=(12,10),centre=(ci.FRONT_COG_X,0,-ah-pt-10)),
        ),
        centre_with_front=150,
        clamps=[
            dict(name='arm bolts, head 5.5 mm',part='top',z=pt,at=bolts,screw=3,head=5.5,limit='assembly.frame_screw_torque'),
            dict(name=f'motor screws, head {M["head"]} mm',part='arm',z=-st,at=ci.motor_clamp_pts(seats,M),screw=M['screw'],head=M['head'],torque=M['torque'],limit='assembly.motor_screw_torque'),
        ],
    )
    return Design(
        parts=dict(arm=Part(a,f.placed_arms(a)),bottom=Part(bot,[bot_d]),top=Part(top,[top_d])),modules={},
        mounts=[Mount('bottom',ci.MOD_PAIRS,ci.MOD_HOLE,z=1.0),Mount('top',ci.MOD_PAIRS,ci.MOD_HOLE,z=1.0)],
        motors=seats,motor_height=M['prop']-1,propeller_z=(M['prop']-1,M['prop']+9),
        motor_screws=[(8.0,st)],
        motor=dict(diameter=motor['diameter'],pattern=motor['pattern'],screw=M['screw'],head=M['head']),
        propeller=spec(DRONE,'electronique','helice.diametre')[0],
        battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,-ah-pt-h)),
        stack=(0,0,pt),front_module_x=ci.FRONT_COG_X,thrust=motor['thrust'],
        masses=ci.board_masses(screws_g=24.0),
        loads=dict(motor_thrust=(12,'N','partage/interfaces/petit-drone/chassis.yaml moteur.poussee_max_verifiee')),
        structure=structure,
    )

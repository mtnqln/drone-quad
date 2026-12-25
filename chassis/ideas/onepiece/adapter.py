"""Bench adapter for Architecture 1: Monobloc single-piece X-frame (petit-drone)."""
import json,math,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent)]
import common_idea as ci
f=ci.load_frame(HERE)

ARCH_NAME='onepiece'
ARCH_DESC='Single-piece monobloc X-frame (1 printed part, no arm bolts)'
REPAIR_PART='body'
REPAIR_PLATE=(1,1)     # (plate_number, copies_on_plate) for exact slicer repair mass/time
DRONE=ci.DRONE
PARAMS=ci.load_params(f.DEFAULTS)
BUILD=[['frame.py',json.dumps(PARAMS)]]
PLATES={1:1}
SLICER=['--brim-width','5']

VARIANTS=[
    dict(name='light',params=dict(arm_w=13.0,arm_h=7.5,plate_t=4.0,R=126.0)),
    dict(name='balanced',params=dict(arm_w=16.0,arm_h=8.5,plate_t=4.5,R=130.0)),
    dict(name='stiff',params=dict(arm_w=19.0,arm_h=10.0,plate_t=5.0,R=130.0)),
    dict(name='bad_too_wide',params=dict(arm_w=16.0,arm_h=8.5,plate_t=4.5,R=145.0)),
    dict(name='bad_thin_arm',params=dict(arm_w=6.0,arm_h=4.0,plate_t=4.0,R=130.0)),
]

def quick_check(p,limits):
    M,_=ci.motor_info()
    R=p['R']; aw=p['arm_w']; ah=p['arm_h']; pt=p['plate_t']; pad_r=M['pad']/2+0.5
    bed_xy=2*(R/math.sqrt(2)+pad_r)
    bed_z=f.foot_h(p)
    min_wall=min(aw,ah,pt)
    # Volume estimate (mm3): plate + 4 arms + 4 pads + 4 feet
    vol=126*84*pt+4*(R-35)*aw*ah+4*math.pi*pad_r**2*ci.SEAT_T+4*math.pi*6**2*(f.foot_h(p)-ah)
    est_mass=vol*ci.PLA_DENSITY*ci.EFF_FILL
    ok,reasons,tw=ci.common_analytical_checks(p,limits,bed_xy,bed_z,min_wall,est_mass,screws_g=16.0)
    # Minimum bending section modulus Z = b*h^2/6 for 5 g landing survival proxy
    sec_z=aw*ah**2/6.0
    if sec_z<100.0: ok=False; reasons.append(f'arm section modulus {sec_z:.0f} < 100 mm3 (too weak)')
    stiff=aw*ah**3/12.0/max(1.0,(R-40)**3)*1e6
    return ok,reasons,dict(mass_g=round(est_mass,1),tw=round(tw,2),stiffness_index=round(stiff,2),repair_fraction=1.0)

def design():
    import cadquery as cq
    from common import Design,Part,Mount,spec
    p=PARAMS; M,motor=ci.motor_info(); R=p['R']; pt=p['plate_t']; ah=p['arm_h']; st=ci.SEAT_T; fh=f.foot_h(p)
    b=f.body(p); b_drone=b.rotate((0,0,0),(1,0,0),180)
    r=R/math.sqrt(2); seats=[(x,y,0.0) for x in(-r,r) for y in(-r,r)]
    fr=(R-24.0)/math.sqrt(2); feet=[(x,y,-fh,5.0) for x in(-fr,fr) for y in(-fr,fr)]
    structure=dict(
        parts=['body'],size=6.5,motor_part='body',motors=seats,
        motor_ring=(M['shaft']/2,max(max(q) for q in M['patterns'])/2+1.5),
        foot_part='body',feet=feet,
        carried=dict(
            stack=dict(part='body',z=0.0,at=ci.FC,ring=(1.7,2.9),centre=(0,0,13)),
            battery=dict(part='body',z=-ah,at=[(0,0)],size=(22,22),centre=(0,0,-ah-15)),
            centre=dict(part='body',z=0.0,at=ci.ETAGE,ring=(1.7,2.9),centre=(0,0,43)),
            front=dict(part='body',z=-pt,at=[q for q in ci.BORD if q[0]>0],size=(12,10),centre=(ci.FRONT_COG_X,0,-pt-10)),
        ),
        centre_with_front=150,
        clamps=[
            dict(name='upper deck screws, head 5.5 mm',part='body',z=-pt,at=ci.ETAGE,screw=3,head=5.5,limit='assembly.frame_screw_torque'),
            dict(name=f'motor screws, head {M["head"]} mm',part='body',z=-st,at=ci.motor_clamp_pts(seats,M),screw=M['screw'],head=M['head'],torque=M['torque'],limit='assembly.motor_screw_torque'),
        ],
    )
    return Design(
        parts=dict(body=Part(b,[b_drone])),modules={},
        mounts=[Mount('body',ci.MOD_PAIRS,ci.MOD_HOLE,z=1.0)],
        motors=seats,motor_height=M['prop']-1,propeller_z=(M['prop']-1,M['prop']+9),
        motor_screws=[(8.0,st)],
        motor=dict(diameter=motor['diameter'],pattern=motor['pattern'],screw=M['screw'],head=M['head']),
        propeller=spec(DRONE,'electronique','helice.diametre')[0],
        battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,-ah-h)),
        stack=(0,0,0),front_module_x=ci.FRONT_COG_X,thrust=motor['thrust'],
        masses=ci.board_masses(screws_g=16.0),
        loads=dict(motor_thrust=(12,'N','partage/interfaces/petit-drone/chassis.yaml moteur.poussee_max_verifiee')),
        structure=structure,
    )

"""Bench adapter for Architecture 3: Central hub + 4 hollow tubular arms (petit-drone)."""
import json,math,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent)]
import common_idea as ci
f=ci.load_frame(HERE)

ARCH_NAME='tubes'
ARCH_DESC='Central clamp hub with 4 replaceable hollow tubular arms (48 deg self-supporting bore)'
REPAIR_PART='tube'
REPAIR_PLATE=(2,4)     # 4 hollow tubes on plate 2 -> 1/4 of plate 2 gcode to replace 1 broken arm
DRONE=ci.DRONE
PARAMS=ci.load_params(f.DEFAULTS)
BUILD=[['frame.py',json.dumps(PARAMS)]]
PLATES={1:1,2:1}
SLICER=['--brim-width','5']

VARIANTS=[
    dict(name='light',params=dict(tube_w=14.0,tube_h=14.0,wall_t=2.0,hub_t=3.0,R=128.0)),
    dict(name='balanced',params=dict(tube_w=16.0,tube_h=15.0,wall_t=2.2,hub_t=3.5,R=130.0)),
    dict(name='stiff',params=dict(tube_w=18.0,tube_h=16.0,wall_t=2.6,hub_t=4.0,R=130.0)),
    dict(name='bad_thin_wall',params=dict(tube_w=16.0,tube_h=14.0,wall_t=0.3,hub_t=3.5,R=130.0)),
    dict(name='bad_prop_overlap',params=dict(tube_w=16.0,tube_h=14.0,wall_t=2.2,hub_t=3.5,R=85.0)),
]

def quick_check(p,limits):
    M,_=ci.motor_info()
    R=p['R']; tw=p['tube_w']; th=p['tube_h']; wt=p['wall_t']; ht=p['hub_t']; pad_r=M['pad']/2+0.5
    bed_xy=max(126.0,182.0,R+pad_r+25.0)
    bed_z=f.foot_h(p)
    min_wall=min(wt,ht)
    vol_plates=2*126*84*ht
    # Hollow tube volume estimate: outer minus bore
    bore_a=max(0.0,(tw-2*wt)*(th-2*wt)*0.75)
    vol_one_tube=(R-26)*(tw*th-bore_a)+math.pi*pad_r**2*ci.SEAT_T+math.pi*6**2*(f.foot_h(p)-th)
    vol=vol_plates+4*vol_one_tube
    est_mass=vol*ci.PLA_DENSITY*0.70    # hollow walls are mostly solid perimeters
    ok,reasons,tw_ratio=ci.common_analytical_checks(p,limits,bed_xy,bed_z,min_wall,est_mass,screws_g=24.0)
    # Hollow box section modulus
    ix=(tw*th**3-max(0.0,tw-2*wt)*max(0.0,th-2*wt)**3)/12.0
    sec_z=ix/(th/2.0)
    if sec_z<120.0: ok=False; reasons.append(f'tube section modulus {sec_z:.0f} < 120 mm3 (too weak)')
    stiff=ix/max(1.0,(R-50)**3)*1e6
    return ok,reasons,dict(mass_g=round(est_mass,1),tw=round(tw_ratio,2),stiffness_index=round(stiff,2),repair_fraction=round(vol_one_tube/vol,3))

def design():
    import cadquery as cq
    from common import Design,Part,Mount,spec
    p=PARAMS; M,motor=ci.motor_info(); R=p['R']; ht=p['hub_t']; th=p['tube_h']; st=ci.SEAT_T; fh=f.foot_h(p)
    bot=f.hub_plate(p); top=f.hub_plate(p); t=f.tube_arm(p)
    bot_d=bot.translate((0,0,-th-ht)); top_d=top
    r=R/math.sqrt(2); seats=[(x,y,0.0) for x in(-r,r) for y in(-r,r)]
    fr=(R-24.0)/math.sqrt(2); feet=[(x,y,-fh,5.0) for x in(-fr,fr) for y in(-fr,fr)]
    bolts=f.bolt_pts()
    structure=dict(
        parts=['tube','hub_bottom','hub_top'],size=6.5,motor_part='tube',motors=seats,
        motor_ring=(M['shaft']/2,max(max(q) for q in M['patterns'])/2+1.5),
        foot_part='tube',feet=feet,
        joints=[('hub_top','tube',x,y,0.0,f.BOLT_D/2,3.5) for x,y in bolts]+[('hub_bottom','tube',x,y,-th,f.BOLT_D/2,3.5) for x,y in bolts],
        carried=dict(
            stack=dict(part='hub_top',z=ht,at=ci.FC,ring=(1.7,2.9),centre=(0,0,ht+13)),
            battery=dict(part='hub_bottom',z=-th-ht,at=[(0,0)],size=(60,34),centre=(0,0,-th-ht-15)),
            centre=dict(part='hub_top',z=ht,at=ci.ETAGE,ring=(1.7,2.9),centre=(0,0,ht+43)),
            front=dict(part='hub_bottom',z=-th-ht,at=[q for q in ci.BORD if q[0]>0],size=(12,10),centre=(ci.FRONT_COG_X,0,-th-ht-10)),
        ),
        centre_with_front=150,
        clamps=[
            dict(name='hub bolts, head 5.5 mm',part='hub_top',z=ht,at=bolts,screw=3,head=5.5,limit='assembly.frame_screw_torque'),
            dict(name=f'motor screws, head {M["head"]} mm',part='tube',z=-st,at=ci.motor_clamp_pts(seats,M),screw=M['screw'],head=M['head'],torque=M['torque'],limit='assembly.motor_screw_torque'),
        ],
    )
    return Design(
        parts=dict(tube=Part(t,f.placed_tubes(t)),hub_bottom=Part(bot,[bot_d]),hub_top=Part(top,[top_d])),modules={},
        mounts=[Mount('hub_bottom',ci.MOD_PAIRS,ci.MOD_HOLE,z=1.0),Mount('hub_top',ci.MOD_PAIRS,ci.MOD_HOLE,z=1.0)],
        motors=seats,motor_height=M['prop']-1,propeller_z=(M['prop']-1,M['prop']+9),
        motor_screws=[(8.0,st)],
        motor=dict(diameter=motor['diameter'],pattern=motor['pattern'],screw=M['screw'],head=M['head']),
        propeller=spec(DRONE,'electronique','helice.diametre')[0],
        battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,-th-ht-h)),
        stack=(0,0,ht),front_module_x=ci.FRONT_COG_X,thrust=motor['thrust'],
        masses=ci.board_masses(screws_g=24.0),
        loads=dict(motor_thrust=(12,'N','partage/interfaces/petit-drone/chassis.yaml moteur.poussee_max_verifiee')),
        structure=structure,
    )

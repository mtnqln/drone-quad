"""Shared helpers for chassis/ideas/ architectures (petit-drone target).
Reads real specs from partage/interfaces/petit-drone/ and chassis/motors.yaml."""
import importlib.util,json,math,os,sys
from pathlib import Path

IDEAS=Path(__file__).resolve().parent
CHASSIS=IDEAS.parent
BENCH=CHASSIS/'bench'
for p in (str(BENCH),str(CHASSIS/'commun')):
    if p not in sys.path: sys.path.insert(0,p)

from common import spec
import motors as mot

def load_frame(folder):
    """Loads folder/frame.py under a unique module name so multiple ideas never collide in sys.modules."""
    folder=Path(folder).resolve(); name=f'idea_frame_{folder.name}'
    s=importlib.util.spec_from_file_location(name,folder/'frame.py'); m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
    return m

DRONE='petit-drone'
PLA_DENSITY=1.24e-3        # g/mm3, hypothese (same as test_strength.py)
EFF_FILL=0.55              # rough shell+infill density factor for Stage-1 mass estimate, hypothese
SEAT_T=4.5                 # mm under motor screw head; M3x8 -> 3.5 mm engagement (limit 3..4 mm)
MOD_HOLE=3.4               # mm for M3 module screws
ETAGE=[(-35.0,-35.0),(-35.0,35.0),(35.0,-35.0),(35.0,35.0)]
BORD_X=56.0
BORD=[(-BORD_X,-20.0),(-BORD_X,20.0),(BORD_X,-20.0),(BORD_X,20.0)]
MOD_PAIRS=[((-35.0,-35.0),(-35.0,35.0)),((35.0,-35.0),(35.0,35.0)),
           ((-BORD_X,-20.0),(-BORD_X,20.0)),((BORD_X,-20.0),(BORD_X,20.0))]
FC=[(-15.25,-15.25),(-15.25,15.25),(15.25,-15.25),(15.25,15.25)]
FRONT_COG_X=90.0

def load_params(defaults):
    raw=os.environ.get('IDEA_PARAMS')
    return dict(defaults,**(json.loads(raw) if raw else {}))

def motor_info():
    M=mot.mount(DRONE); m=mot.motor(DRONE,spec)
    return M,m

def board_masses(screws_g):
    """Fixed onboard masses from partage/interfaces + assumed hardware mass."""
    _,m=motor_info()
    S=lambda part,name:spec(DRONE,part,name)
    return dict(
        motors=(4*m['mass'][0],m['mass'][1]),
        propellers=S('electronique','helice.masse_totale'),
        esc=S('electronique','esc.masse_totale'),
        boards_and_wires=S('electronique','divers.masse_cablage_et_cartes'),
        screws=(float(screws_g),'hypothese'),
    )

def fixed_total_g(screws_g,limits):
    m=board_masses(screws_g)
    bat=limits['mass.max_battery_mass']['value'][DRONE]
    mod=limits['modules.center_max_mass']['value'][DRONE]
    return sum(v for v,_ in m.values())+bat+mod

def common_analytical_checks(p,limits,bed_xy,bed_z,min_wall,est_mass_g,screws_g,seat_t=SEAT_T,screw_len=8.0):
    """Fast analytical checks against limits.yaml. Returns (ok, reasons, tw)."""
    reasons=[]
    lim=lambda k:limits[k]['value'][DRONE]
    R=p['R']; prop=lim('clearance.propeller_diameter')
    if bed_xy>lim('print.bed_xy'): reasons.append(f'bed_xy {bed_xy:.1f} > {lim("print.bed_xy")}')
    if bed_z>lim('print.bed_z'): reasons.append(f'bed_z {bed_z:.1f} > {lim("print.bed_z")}')
    if min_wall<lim('print.min_wall_thickness'): reasons.append(f'min_wall {min_wall:.2f} < {lim("print.min_wall_thickness")}')
    adj=R*math.sqrt(2)
    if adj<=prop+2.0: reasons.append(f'propeller overlap: adjacent {adj:.1f} <= {prop}')
    eng=screw_len-seat_t
    if eng<lim('assembly.motor_screw_engagement_min') or eng>lim('assembly.motor_screw_engagement_max'):
        reasons.append(f'screw engagement {eng:.2f} outside [3, 4]')
    _,m=motor_info()
    total_g=est_mass_g+fixed_total_g(screws_g,limits)
    tw=4*m['thrust'][0]/total_g
    if tw<lim('mass.thrust_to_weight'): reasons.append(f'estimated T/W {tw:.2f} < {lim("mass.thrust_to_weight")}')
    return (not reasons),reasons,tw

def cut_motor_mount(wp,x,y,z0,h,angle_deg,M):
    """Cuts central shaft hole + 2 round M3 holes (16 mm) + 2 slots (16..19 mm) through [z0, z0+h]."""
    import cadquery as cq
    rad=math.radians(angle_deg); c,s=math.cos(rad),math.sin(rad)
    # Center shaft hole
    wp=wp.cut(cq.Workplane('XY',origin=(x,y,z0)).circle(M['shaft']/2+0.1).extrude(h))
    # 2 round holes along arm axis (16 mm spacing -> +/- 8 mm)
    for sg in (-1,1):
        hx,hy=x+sg*8.0*c,y+sg*8.0*s
        wp=wp.cut(cq.Workplane('XY',origin=(hx,hy,z0)).circle(M['hole']/2).extrude(h))
    # 2 slots perpendicular to arm axis (covering 16..19 mm -> r from 8.0 to 9.5 mm)
    for sg in (-1,1):
        sx,sy=x-sg*8.75*s,y+sg*8.75*c
        slot=cq.Workplane('XY',origin=(sx,sy,z0)).transformed(rotate=(0,0,angle_deg+90)).slot2D(1.5+M['hole'],M['hole']).extrude(h)
        wp=wp.cut(slot)
    return wp

def motor_clamp_pts(seats,M):
    """All motor screw hole positions in drone XY for clamping pressure check."""
    pts=[]
    for x,y,_ in seats:
        ang=math.atan2(y,x)
        for q in M['patterns']:
            for k in range(4):
                h=q[k%2]/2; a=ang-math.radians(45+90*k)
                pts.append((x+h*math.cos(a),y+h*math.sin(a)))
    return pts

def plate_outline(w=126.0,d=84.0,chamfer=14.0):
    """Octagonal/chamfered central plate covering ETAGE (+/-35,+/-35) and BORD (+/-56,+/-20) with >=6 mm margin."""
    import cadquery as cq
    return cq.Workplane('XY').rect(w,d).extrude(1.0).edges('|Z').chamfer(chamfer)

def plate_shape(thick,w=126.0,d=84.0,chamfer=14.0):
    import cadquery as cq
    return cq.Workplane('XY').rect(w,d).extrude(thick).edges('|Z').chamfer(chamfer)

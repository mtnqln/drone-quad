"""Parameterized 2-part bolted grand-drone frame for limit-boundary tests in chassis/bench/tests/.
Plate (plate 1) + 4 identical arms (plate 2). Coordinates fit 225x225 bed and clear 254 mm propellers."""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
HOLE = 3.4
POSTS = [(x, y) for x in (-35, 35) for y in (-35, 35)]
PLATE_L, PLATE_W = 164.0, 148.0
ARM_START = 46.0
PAD_R = 19.0
BOLT_LOCAL = [(60.0, 0.0), (90.0, 0.0)]

BASE = dict(
    motor_r=168.0,          # motor centre at (+-168, +-168) mm -> clears 255 mm prop + chamfered plate
    arm_w=40.0,
    arm_t=22.0,
    plate_t=15.0,           # >= 15 mm for stiffness (SF >= 2) and test_gcode column slice (6.5, h-6.5)
    bay=50.0,               # fits 155x48x24 battery with 1 mm clearance per side
    bay_h=6.0,
    camera_z=15.1,          # grand-drone limit >= 15 mm
    prop=254.0,             # grand-drone limit <= 254 mm
    stack_z=-15.5,          # 62x62x27 occupies z in [-15.5, 11.5], below arm_t=12
    front_x=100.0,          # grand-drone limit <= 100 mm
    engage=3.5,             # motor screw engagement (3..4 mm)
    components=450.0,       # base mass for thrust-to-weight tests
    thrust=900.0,           # g per motor (4*900 = 3600 g)
    motor_thrust=12.0,      # N per motor for FEM load case
    motor_dia=36.0,         # grand-drone limit <= 36 mm
    motor_pat=[16, 19],     # grand-drone 22xx default; 28xx uses [19, 19]
    motor_screw=3,
    motor_head=5.5,
    post_torque=None,       # declared arm-bolt torque (None -> use limit)
    motor_torque=None,      # declared motor-screw torque (None -> use limit)
    hole_span=None,         # optional front M3 pair spacing along Y (40 fails, 70 passes)
    version='',             # optional motor version ('28xx')
    slicer=[],
    size=14.0,              # FEM element size (fast for CI)
)


def _rot(x, y, deg):
    r = math.radians(deg)
    return x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)


def extra_holes(c):
    if c['hole_span'] is None:
        return []
    span = float(c['hole_span'])
    return [(74.0, -span / 2), (74.0, span / 2)]


def all_bolts():
    return [_rot(bx, by, 45 + 90 * q) for q in range(4) for bx, by in BOLT_LOCAL]


def plate(c):
    import cadquery as cq
    T = c['plate_t']
    w = cq.Workplane('XY').box(PLATE_L, PLATE_W, T, centered=(True, True, False)).edges('|Z').chamfer(15.0)
    for s in (-1, 1):
        w = w.union(
            cq.Workplane('XY')
            .box(100.0, 2.4, c['bay_h'], centered=(True, True, False))
            .translate((0, s * (c['bay'] / 2 + 1.2), T))
        )
    holes = POSTS + all_bolts() + extra_holes(c)
    w = w.cut(cq.Workplane('XY').pushPoints(holes).circle(HOLE / 2).extrude(T))
    return w


def arm(c):
    import cadquery as cq
    R_mot = c['motor_r'] * math.sqrt(2.0)
    T = c['arm_t']
    bar_l = R_mot - ARM_START
    w = (
        cq.Workplane('XY')
        .box(bar_l, c['arm_w'], T, centered=(True, True, False))
        .translate((ARM_START + bar_l / 2, 0, 0))
    )
    w = w.union(cq.Workplane('XY', origin=(R_mot, 0, 0)).circle(PAD_R).extrude(T))
    w = w.cut(cq.Workplane('XY').pushPoints(BOLT_LOCAL).circle(HOLE / 2).extrude(T))
    # Motor pattern holes: drill [19, 19] for 28xx, [16, 19] otherwise.
    if c['version'] == '28xx':
        pts = [(R_mot + 9.5, 0), (R_mot - 9.5, 0), (R_mot, 9.5), (R_mot, -9.5)]
    else:
        pts = [(R_mot + 8.0, 0), (R_mot - 8.0, 0), (R_mot, 9.5), (R_mot, -9.5)]
    w = w.cut(cq.Workplane('XY').pushPoints(pts).circle(1.75).extrude(T))
    return w


def _arm_shift_x(c):
    R_mot = c['motor_r'] * math.sqrt(2.0)
    return 112.5 - (ARM_START + R_mot + PAD_R) / 2


def _arm_cols(c):
    dx = _arm_shift_x(c)
    return [(bx + dx, y + by, 8.0, c['arm_t']) for y in (30, 80, 130, 180) for bx, by in BOLT_LOCAL]


def adapter(**change):
    c = BASE | change

    def design():
        import cadquery as cq
        from common import Design, Mount, Part
        p = plate(c)
        a = arm(c)
        T = c['plate_t']
        ZT = c['arm_t']
        r = c['motor_r']
        seats = [(x, y, ZT) for x in (-r, r) for y in (-r, r)]
        placed_arms = [a.rotate((0, 0, 0), (0, 0, 1), 45 + 90 * q) for q in range(4)]
        bolts = all_bolts()
        if c['version'] == '28xx':
            m_offs = [(9.5, 0), (-9.5, 0), (0, 9.5), (0, -9.5)]
        else:
            m_offs = [(8.0, 0), (-8.0, 0), (0, 9.5), (0, -9.5)]
        motor_at = [(x + ox, y + oy) for q, (x, y) in enumerate((
            _rot(r * math.sqrt(2), 0, 45 + 90 * k) for k in range(4)
        )) for ox, oy in (_rot(dx, dy, 45 + 90 * q) for dx, dy in m_offs)]
        on_plate = dict(part='plate', ring=(HOLE / 2, 2.9))
        structure = dict(
            parts=['plate', 'arm'],
            size=c['size'],
            motor_part='arm',
            motors=seats,
            motor_ring=(4.5, 11.0),
            foot_part='arm',
            feet=[(x, y, 0.0, 6.0) for x in (-100.0, 100.0) for y in (-100.0, 100.0)],
            joints=[('plate', 'arm', x, y, ZT, HOLE / 2, 7.0) for x, y in bolts],
            carried=dict(
                stack=dict(on_plate, z=ZT, at=POSTS, centre=(0, 0, ZT - 13)),
                battery=dict(part='plate', z=ZT + T, at=[(0, 0)], size=(106, 35), centre=(0, 0, ZT + T + 15)),
                centre=dict(on_plate, z=ZT + T, at=POSTS, centre=(0, 0, ZT + T + 30)),
                front=dict(part='plate', z=ZT + T, at=[(35, -35), (35, 35)], size=(12, 12), centre=(100, 0, ZT + T + 10)),
            ),
            centre_with_front=29,   # 275 - 1.64 * 150
            clamps=[
                dict(name='arm bolts', part='plate', z=ZT + T, at=bolts, screw=3, head=7.0,
                     limit='assembly.frame_screw_torque',
                     **({'torque': c['post_torque']} if c['post_torque'] is not None else {})),
                dict(name='motor screws', part='arm', z=0.0, at=motor_at, screw=c['motor_screw'], head=c['motor_head'],
                     limit='assembly.motor_screw_torque',
                     **({'torque': c['motor_torque']} if c['motor_torque'] is not None else {})),
            ],
        )
        pairs = [((-35, -35), (-35, 35)), ((35, -35), (35, 35))]
        if pts := extra_holes(c):
            pairs.append((pts[0], pts[1]))
        cols = {
            1: [(112.5 + x, 112.5 + y, 8.0, T, HOLE / 2) for x, y in POSTS + bolts],
            2: _arm_cols(c),
        }
        return Design(
            camera_z_min=c['camera_z'],
            parts=dict(
                plate=Part(p, [p.translate((0, 0, ZT))]),
                arm=Part(a, placed_arms),
            ),
            modules={},
            mounts=[Mount('plate', pairs, HOLE, 2.0)],
            motors=seats,
            motor_height=28,
            propeller_z=(ZT + 28, ZT + 38),
            motor_screws=[(ZT + c['engage'], ZT)],
            motor=dict(diameter=c['motor_dia'], pattern=c['motor_pat'], screw=c['motor_screw'], head=c['motor_head']),
            propeller=c['prop'],
            battery=lambda l, w, h: cq.Workplane('XY').box(l, w, h, centered=(True, True, False)).translate((0, 0, ZT + T)),
            stack=(0, 0, c['stack_z']),
            front_module_x=c['front_x'],
            thrust=(c['thrust'], 'test'),
            masses=dict(components=(c['components'], 'test')),
            columns=cols,
            loads=dict(motor_thrust=(c['motor_thrust'], 'N', 'test')),
            structure=structure,
        )

    out = dict(
        DRONE='grand-drone',
        BUILD=[[str(HERE), json.dumps(c)]],
        PLATES={1: 1, 2: 1},
        SLICER=list(c['slicer']),
        design=design,
    )
    if c['version']:
        out['VERSION'] = c['version']
    return out


if __name__ == '__main__':
    import cadquery as cq
    c = json.loads(sys.argv[1])
    cq.exporters.export(plate(c).translate((112.5, 112.5, 0)), 'plateau_1.stl', tolerance=.02, angularTolerance=.1)
    a = arm(c)
    dx = _arm_shift_x(c)
    arms = a.translate((dx, 30, 0))
    for y in (80, 130, 180):
        arms = arms.union(a.translate((dx, y, 0)))
    cq.exporters.export(arms, 'plateau_2.stl', tolerance=.02, angularTolerance=.1)
    mods = {
        '1': [(112.5 + x, 112.5 + y, 8.0, c['plate_t'], HOLE / 2) for x, y in POSTS + all_bolts()],
        '2': _arm_cols(c),
    }
    json.dump(mods, open('mods.json', 'w'))

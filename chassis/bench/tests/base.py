"""Parameterized flat frame for limit-boundary tests in chassis/bench/tests/.
Run as a build step: base.py '{"prop": 128}' writes plateau_1.stl (and plateau_2.stl if tower_h) and mods.json."""
import json, math, sys
from pathlib import Path

HERE = Path(__file__).resolve()
POST, HOLE = 7.0, 3.4
POSTS = [(x, y) for x in (-35, 35) for y in (-35, 35)]
BASE = dict(
    motor=[80, 80], arm=32, thick=6.5, bay=42, bay_h=2.0,
    camera_z=8.1, prop=127.0, stack_z=-27.5, front_x=0.0,
    engage=3.5, components=200.0, thrust=500.0, motor_thrust=12.0,
    post_head=5.5, motor_head=5.5,
    motor_dia=28, motor_pat=[16, 19], motor_screw=3,
    version='',                 # optional motor version ('25xx', '20xx')
    post_torque=None,           # declared torque for post screws (None: not declared, use the limit)
    motor_torque=None,          # declared torque for motor screws (None: not declared, use the limit)
    mount_margin=None,          # front M3 pair: distance from hole edge to +X plate edge
    hole_span=None,             # front M3 pair: spacing along Y (40 mm is valid for petit-drone)
    overhang=None,              # [angle_deg, width_mm, height_mm] sloped ledge on -X plate edge
    tower_h=None,               # optional tall module on plate 2 (PLATES={1:1, 2:0})
    slicer=[],                  # extra PrusaSlicer options
    size=8.5,                   # FEM element size
)


def extra_holes(c):
    """Optional front module hole pair on the central plate (at x near +45)."""
    if c['mount_margin'] is None and c['hole_span'] is None:
        return []
    span = 40.0 if c['hole_span'] is None else float(c['hole_span'])
    x = 38.0 if c['mount_margin'] is None else 45.0 - HOLE / 2 - float(c['mount_margin'])
    return [(x, -span / 2), (x, span / 2)]


def frame(c):
    import cadquery as cq
    X, Y = c['motor']
    T = c['thick']
    w = cq.Workplane('XY').rect(90, 90).extrude(T)
    for s in (-1, 1):
        bar = (cq.Workplane('XY').rect(2 * math.hypot(X, Y), c['arm']).extrude(T)
               .rotate((0, 0, 0), (0, 0, 1), s * math.degrees(math.atan2(Y, X))))
        w = w.union(bar)
        w = w.union(cq.Workplane('XY').box(50, 2.4, c['bay_h'], centered=(True, True, False))
                    .translate((0, s * (c['bay'] / 2 + 1.2), T)))
    w = (w.union(cq.Workplane('XY').pushPoints([(x, y) for x in (-X, X) for y in (-Y, Y)]).circle(14.5).extrude(T))
         .union(cq.Workplane('XY').pushPoints(POSTS).circle(10).extrude(POST)))
    if c['overhang']:
        ang, width, h = c['overhang']
        dx = h * math.tan(math.radians(ang))
        ledge = (cq.Workplane('XZ')
                 .polyline([(-44.0, 1.0), (-45.0, 1.0), (-45.0 - dx, 1.0 + h),
                            (-45.0 - dx, T), (-44.0, T)]).close()
                 .extrude(width / 2, both=True))
        w = w.union(ledge)
    w = w.cut(cq.Workplane('XY').pushPoints(POSTS).circle(HOLE / 2).extrude(POST))
    if pts := extra_holes(c):
        w = w.cut(cq.Workplane('XY').pushPoints(pts).circle(HOLE / 2).extrude(T))
    for x in (-X, X):
        for y in (-Y, Y):
            if c['version'] == '20xx':
                pts_m = [(x + 6.0, y), (x - 6.0, y), (x, y + 6.0), (x, y - 6.0)]
                r_hole = 1.2
            else:
                pts_m = [(x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a)))
                         for r in (8, 9.5) for a in ((0, 180) if r == 9.5 else (0, 90, 180, 270))]
                r_hole = 1.75
            for cx, cy in pts_m:
                w = w.cut(cq.Workplane('XY').center(cx, cy).circle(r_hole).extrude(T))
    return w


def tower(h):
    import cadquery as cq
    return cq.Workplane('XY').box(12, 12, float(h), centered=(True, True, False))


def adapter(**change):
    c = BASE | change
    X, Y = c['motor']
    T = c['thick']
    plates = {1: 1, 2: 0} if c['tower_h'] else {1: 1}

    def design():
        import cadquery as cq
        from common import Design, Mount, Part
        f = frame(c)
        seats = [(x, y, T) for x in (-X, X) for y in (-Y, Y)]
        on = dict(part='frame', ring=(HOLE / 2, 2.9))
        structure = dict(
            parts=['frame'], size=c['size'], motor_part='frame', motors=seats, motor_ring=(4.5, 11),
            foot_part='frame', feet=[(x, y, 0, 5) for x, y, _ in seats],
            carried=dict(
                stack=dict(on, z=0, at=POSTS, centre=(0, 0, -13)),
                battery=dict(part='frame', z=T, at=[(0, 0)], size=(72, 36), centre=(0, 0, T + 15)),
                centre=dict(on, z=POST, at=POSTS, centre=(0, 0, POST + 10)),
                front=dict(part='frame', z=POST, at=POSTS[2:], size=(12, 12), centre=(95, 0, POST + 10)),
            ),
            centre_with_front=150,
            clamps=[
                dict(name='post screws', part='frame', z=POST, at=POSTS, screw=3,
                     head=c['post_head'], limit='assembly.frame_screw_torque',
                     **({'torque': c['post_torque']} if c['post_torque'] is not None else {})),
                dict(name='motor screws', part='frame', z=0,
                     at=[(x + a, y + b) for x, y, _ in seats for a, b in (((6, 0), (-6, 0), (0, 6), (0, -6)) if c['version'] == '20xx' else ((8, 0), (-8, 0), (0, 8), (0, -8)))],
                     screw=c['motor_screw'], head=c['motor_head'], limit='assembly.motor_screw_torque',
                     **({'torque': c['motor_torque']} if c['motor_torque'] is not None else {})),
            ],
        )
        pairs = [((x, -35), (x, 35)) for x in (-35, 35)]
        if pts := extra_holes(c):
            pairs.append((pts[0], pts[1]))
        modules = dict(tower=Part(tower(c['tower_h']), [])) if c['tower_h'] else {}
        cols = {1: [(112.5 + x, 112.5 + y, 6, POST, HOLE / 2) for x, y in POSTS]}
        if c['tower_h']:
            cols[2] = []
        return Design(
            camera_z_min=c["camera_z"],
            parts=dict(frame=Part(f, [f])), modules=modules,
            mounts=[Mount('frame', pairs, HOLE)],
            motors=seats, motor_height=16, propeller_z=(T + 16, T + 26),
            motor_screws=[(T + c['engage'], T)],
            motor=dict(diameter=c['motor_dia'], pattern=c['motor_pat'], screw=c['motor_screw'], head=c['motor_head']),
            propeller=c['prop'],
            battery=lambda l, w, h: cq.Workplane('XY').box(l, w, h, centered=(True, True, False)).translate((0, 0, T)),
            stack=(0, 0, c['stack_z']), front_module_x=c['front_x'],
            thrust=(c['thrust'], 'test'),
            masses=dict(components=(c['components'], 'test')),
            columns=cols,
            loads=dict(motor_thrust=(c['motor_thrust'], 'N', 'test')),
            structure=structure,
        )

    out = dict(DRONE='petit-drone', BUILD=[[str(HERE), json.dumps(c)]], PLATES=plates, SLICER=list(c['slicer']), design=design)
    if c['version']:
        out['VERSION'] = c['version']
    return out


if __name__ == '__main__':
    import cadquery as cq
    c = json.loads(sys.argv[1])
    cq.exporters.export(frame(c).translate((112.5, 112.5, 0)), 'plateau_1.stl', tolerance=.02, angularTolerance=.1)
    mods = {'1': [(112.5 + x, 112.5 + y, 6, POST, HOLE / 2) for x, y in POSTS]}
    if c['tower_h']:
        cq.exporters.export(tower(c['tower_h']).translate((112.5, 112.5, 0)), 'plateau_2.stl', tolerance=.02, angularTolerance=.1)
        mods['2'] = []
    json.dump(mods, open('mods.json', 'w'))

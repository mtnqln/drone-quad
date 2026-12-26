"""Checks of the thrust stand: print, fit, propeller, screws, strength by hand, tip-over, measuring error, gcode, and bad designs that must fail.
Run from build/ after stand.py and slice.py: python3 ../src/test_stand.py"""
import contextlib, io, itertools, json, math, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'bench'), str(ROOT / 'bench' / 'print'), str(ROOT / 'commun')]
import cadquery as cq
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from common import Report
from info import setting, time_and_mass
from test_gcode import controle, lire, points
from test_parts import mesh, size, solids
from walls import thinnest
import calc, motors, stand as s

SAFETY = 3.                      # asked in issue 298
CLEAR = 8.                       # mm around the propeller, the blades bend
SCALE = (15., 35.)               # height of the scale plate above the board
MAX_HOURS, MAX_GRAMS = 4.5, 80
WOOD = 13.                       # N per mm of thread, allowed pull of a 4 mm wood screw in pine, hypothese


def cyl_x(x0, x1, r, y, z):
    return cq.Workplane('YZ', origin=(x0, 0, 0)).center(y, z).circle(r).extrude(x1 - x0)


def cyl_z(x, y, r, z0, z1):
    return cq.Workplane('XY', origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def vol(a, b):
    return sum(v.Volume() for v in a.intersect(b).solids().vals())


def lean(o, deg):
    """Lever turned about the pivot. Positive: forwards, the foot goes down."""
    z = s.P['pivot']
    return o.rotate((0, 0, z), (0, 1, z), deg)


def printing(R, name, o):
    m, one, angle = mesh(o), solids(o), R.limit('print.max_overhang_angle')
    size(R, name, m)
    R.check(f'{name}: one closed solid', len(one) == 1 and one[0].isValid() and m.is_watertight, f'{len(one)} solid(s)')
    k = (m.face_normals[:, 2] < -math.sin(math.radians(angle)) - 1e-3) & (m.triangles_center[:, 2] > .05)
    R.measure('print.max_overhang_area', float(m.area_faces[k].sum()), f'{name}: area over {angle} deg')
    t, _ = thinnest(m)
    R.check(f'{name}: a wall was found', t is not None)
    if t is not None:
        R.measure('print.min_wall_thickness', t, f'{name}: smallest wall', .01)


def disc(m, grow=0.):
    """Room of the largest propeller, from the lowest to the highest seat known in mounts.yaml."""
    seats = [f['mount']['prop'] for d in motors.table().values() for f in d.values()]
    x = s.P['col'] / 2 + m['seat']
    return cyl_x(x + min(seats) - grow, x + max(seats) + 10, s.P['prop'] / 2 + grow, 0, s.axis_height())


def stop_angle():
    """Backward swing, in degrees, when the tail touches the wall."""
    lo, hi, base, lever = 0., 15., s.base(), s.lever()
    if vol(lean(lever, -hi), base) < .01:
        return None
    for _ in range(9):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if vol(lean(lever, -mid), base) > .01 else (mid, hi)
    return lo


def fit(R, m):
    p, lever, base = s.P, s.lever(), s.base()
    plate = s.plate_stand(s.plate(m))
    R.check('parts do not touch where they should not', max(vol(lever, base), vol(lever, plate), vol(base, plate)) < .01)
    R.check('motor axis and foot at the same distance from the pivot', p['a'] == p['b'], f'{p["a"]:g} and {p["b"]:g} mm')
    x = p['col'] / 2 + m['seat']
    motor = cyl_x(x, x + 28, m['pad'] / 2, 0, s.axis_height())
    R.check('largest motor touches neither lever nor plate', vol(motor, lever) + vol(motor, plate) < .01, f'{m["pad"]:g} mm')
    room = disc(m, CLEAR)
    R.check(f'{p["prop"]:g} mm propeller: {CLEAR:g} mm free around it', vol(room, lever) + vol(room, plate) + vol(room, base) < .01)
    hole = 4 * math.pi * p['vent'] ** 2 / 4 + math.pi * m['shaft'] ** 2 / 4
    behind = cyl_x(p['col'] / 2 - 30, p['col'] / 2 - .01, m['pad'] / 2 + 2, 0, s.axis_height())
    R.check('cooling: 100 mm2 open under the motor, nothing behind', hole >= 100 and vol(behind, lever) < .01, f'{hole:.0f} mm2')

    # movement
    a = stop_angle()
    R.check('backward swing stopped by the tail', a is not None and 3 <= a <= 8, f'{a and round(a, 1)} deg')
    R.check('free 3 deg forwards', vol(lean(lever, 3), base) < .01)
    fall = 0       # the scale slips away: the leg falls until the foot screw or the leg meets the board
    while lean(lever, fall + 1).val().BoundingBox().zmin > 0:
        fall += 1
    still, board = disc(m), s.box(-150, 300, -200, 200, -18, 0)
    for deg in (-(a or 0), 3, fall):
        d = lean(still, deg)
        R.check(f'propeller free with the lever at {deg:.0f} deg', vol(d, base) + vol(d, board) < .01)

    # scale and foot: M3x50, head down, nut in the leg and a second one on top
    scale = s.box(p['b'] - 100, p['b'] + 100, -100, 100, 0, SCALE[1])
    R.check('scale 200 mm deep: free of the base, the lever and the propeller', vol(scale, base) + vol(scale, lever) + vol(scale, room) < .01)
    high = p['pivot'] - p['leg'] / 2 - 3 - 1
    low = p['pivot'] + p['leg'] / 2 + 2.4 - 50 - 3
    R.check(f'foot reaches a scale of {SCALE[0]:g} to {SCALE[1]:g} mm', low <= SCALE[0] and high >= SCALE[1], f'{max(0, low):.0f} to {high:.0f} mm')
    stick = cyl_z(p['b'], 0, 1.5, SCALE[1], SCALE[1] + 53)
    R.check('foot screw far from the propeller', vol(stick, room) < .01)

    # screws
    length = m['lengths'][-1]
    enter = length - m['seat']
    R.check('motor screw: 4 to 5 mm of plastic, 3 to 4 mm in the motor', 4 <= m['seat'] <= 5 and 3 <= enter <= 4, f'M{m["screw"]}x{length}, {m["seat"]} mm of plastic, {enter:.1f} mm in the motor')
    flat, face, keys = s.plate(m), [], 0.
    for pat in m['patterns']:
        for x, y in ((pat[0] / 2, 0), (-pat[0] / 2, 0), (0, pat[1] / 2), (0, -pat[1] / 2)):
            keys += vol(cyl_z(x, y, m['screw'] / 2, 0, m['seat']), flat)
            face.append(vol(cyl_z(x, y, m['head'] / 2, 0, .1).cut(cyl_z(x, y, m['screw'] / 2, 0, .1)), flat) / .1)
            keys += vol(s.plate_stand(cyl_z(x, y, m['head'] / 2 + .5, -80, 0)), lever)
    R.check(f'motor screws of {m["patterns"]}: free holes, key room behind', keys < .01, f'{keys:.3f} mm3')
    want = 6 if m['screw'] == 3 else 3
    R.check(f'motor screw heads: {want} mm2 of plastic or more', min(face) >= want, f'{min(face):.1f} mm2')
    under = p['plate_t'] - p['plate_bore']
    end = 12 - under                                     # M3x12: how far it goes in the lever
    R.check('plate screws M3x12: through the nut, not to the bottom', 4 + 2.4 <= end <= 9.5, f'{end:.1f} mm in the lever, nut from 4 to 6.4')
    path = [cyl_x(p['col'] / 2 + under, 120, 2.75, 0, z) for z in s.screw_heights()]
    R.check('plate screws: key room in front, motor in place', sum(vol(q, motor) + vol(q, plate) for q in path) < .01)
    y0, y1 = s.posts_y()
    grip = y1 - y0 + 2 * p['post_t'] + 1 + 4             # two washers and a lock nut
    R.check('pivot: M3x50 long enough', grip <= 50, f'{grip:.0f} mm needed')
    head = [vol(cyl_z(x, y, 4, p['floor'], 60), base.union(lever)) for x, y in s.wood_screws()]
    R.check('wood screws: free from above', max(head) < .01)


def forces(R, m, label=''):
    for k, f in calc.strength(m).items():
        R.check(f'{label}{k}: safety factor {SAFETY:g} or more', f >= SAFETY, f'{f:.1f}')


def holding(R):
    f, b = calc.fixing(), calc.board()
    R.check('base: each wood screw holds 3 times its pull', WOOD * 12 >= SAFETY * f['screw'], f'{f["screw"]:.0f} N, {WOOD * 12:.0f} N allowed with 12 mm in the wood (hypothese): factor {WOOD * 12 / f["screw"]:.1f}')
    R.check('a board only laid on the table is NOT enough: clamps are needed', min(b.values()) < SAFETY, f'factor {b["tip"]:.1f} against tipping, {b["slide"]:.1f} against sliding')
    R.check('2 hand clamps are enough', calc.clamp_force() <= 100, f'{calc.clamp_force():.0f} N each, factor {SAFETY:g}')


def accuracy(R):
    axis = calc.upstream(np.array([[x, 0, 0] for x in (60, 127, 300)]), 12, 254)
    exact = [-calc.induced(12, 254) * (1 - x / math.hypot(x, 127)) for x in (60, 127, 300)]
    R.check('air model agrees with the exact formula on the axis', np.allclose(axis[:, 0], exact, rtol=.02) and abs(axis[:, 1:]).max() < .05, f'{np.round(axis[:, 0], 2)} m/s')
    for d, f in ((s.P['prop'], calc.THRUST), (152.4, 5), (127, 3)):
        lo, hi = calc.error(d, f)
        R.check(f'error inside the 12 % margin, {d:g} mm at {f:g} N', -.12 < lo and hi < .12,
                f'{100 * lo:.1f} to {100 * hi:+.1f} %: air on the lever {-100 * calc.drag(d, f):.1f}, air on the scale {-100 * calc.suction(d, f) / f:.1f}, pivot {-100 * calc.friction():.1f}')
    print(f'       reaction torque {calc.torque() / 1000:.2f} N.m, first vibrations about {calc.sway()[0]:.0f} Hz forwards and {calc.sway()[1]:.0f} Hz sideways')


def gcode(R, plate, hours, grams):
    f = Path(f'plateau_{plate}.gcode')
    if not R.check(f'{f} exists', f.is_file()):
        return
    controle(str(f), R, colonnes=[])
    text = f.read_text(errors='replace')
    sec, g = time_and_mass(text)
    R.check(f'plate {plate}: under {hours:g} h and {grams:g} g', sec is not None and g is not None and sec < hours * 3600 and g < grams, f'{sec // 3600} h {sec % 3600 // 60:02d}, {g:.0f} g')
    want = dict(zip([k[2:].replace('-', '_') for k in s.SLICER[::2]], s.SLICER[1::2]), perimeters='3', fill_density='15%', support_material='0')
    got = {k: setting(text, k) for k in want}
    if plate == 1:        # full of plastic around the pivot. Not the check of test_gcode.py: that one counts layers of 0.2 mm
        x, y, r, h, hole = json.loads(Path('mods.json').read_text())['1'][0]
        S, _ = lire(str(f))
        S = S[(S[:, 5] > 0) & (S[:, 7] > 0) & (S[:, 4] > 3) & (S[:, 4] < h - 3) & (np.hypot(S[:, 2] - S[:, 0], S[:, 3] - S[:, 1]) > 0)]      # no return of the filament
        a, b, v = points(S, .1)
        d = np.hypot(a - x, b - y)
        full = v[(d > hole) & (d < r)].sum() / (math.pi * (r ** 2 - hole ** 2) * float(got['layer_height']) * len(np.unique(S[:, 4])))
        R.check('pivot: solid plastic around the bolt', .85 <= full <= 1.15, f'{100 * full:.0f} %')
    R.check(f'plate {plate}: print settings', got == want, str({k: v for k, v in got.items() if v != want[k]} or 'as planned'))


def bed(R, plate, parts):
    m = trimesh.load(f'plateau_{plate}.stl')
    lo, hi = m.bounds
    R.check(f'plate {plate}: on the bed with its brim', lo[:2].min() >= 5 and hi[:2].max() <= R.limit('print.bed_xy') - 5 and abs(lo[2]) < .01, f'{lo[:2].min():.0f} to {hi[:2].max():.0f} mm')
    pieces = m.split()
    dots = [trimesh.sample.sample_surface(q, 20000, seed=1)[0][:, :2] for q in pieces]
    near = min((cKDTree(a).query(b)[0].min() for a, b in itertools.combinations(dots, 2)), default=99)
    R.check(f'plate {plate}: {parts} part(s), room for the brims', len(pieces) == parts and near > 10, f'{len(pieces)}, {near:.0f} mm apart')


@contextlib.contextmanager
def changed(**k):
    old = dict(s.P)
    s.P.update(k)
    try:
        yield
    finally:
        s.P.clear()
        s.P.update(old)


def bad(R, name, check, **k):
    """The same check must refuse this design."""
    with changed(**k), contextlib.redirect_stdout(io.StringIO()):
        r = Report('petit-drone')
        r.file = None
        check(r, s.mount())
        ok = r.ok
    R.check(f'refused: {name}', not ok)


def main():
    if '--mount' in sys.argv:
        s.P['mount'] = sys.argv[sys.argv.index('--mount') + 1]
    R, m = Report('petit-drone'), s.mount()
    for n, o in s.parts().items():
        printing(R, n, o)
    fit(R, m)
    forces(R, m)
    holding(R)
    accuracy(R)
    bed(R, 1, 3)
    bed(R, 2, 1)
    gcode(R, 1, MAX_HOURS, MAX_GRAMS)
    gcode(R, 2, 1, 15)
    for drone, fams in motors.table().items():          # every other hole pattern gives a good plate
        for fam in fams:
            name = f'{drone}/{fam}'
            if name != s.P['mount']:
                other = s.mount(name)
                printing(R, f'motor plate {name}', s.plate(other))
                fit(R, other)
                forces(R, other, f'{name}, ')
    bad(R, 'propeller too low', fit, a=130., b=130.)
    bad(R, 'no stop at the back', fit, stop_gap=12.)
    bad(R, 'lever ratio not 1', fit, b=140.)
    bad(R, 'weak lever', forces, t=5.)
    bad(R, 'column behind the motor screws', fit, top=5.)
    return R.done()


if __name__ == '__main__':
    sys.exit(main())

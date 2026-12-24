"""Print and CAD checks for the small motor-mount test print. Run from build/:
python3 ../src/test_motor_print.py"""
import math, pathlib, sys, cadquery as cq, trimesh
ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'bench'), str(ROOT / 'bench' / 'print'), str(ROOT / 'commun'), str(pathlib.Path(__file__).resolve().parent)]
from common import Report
from test_parts import solids, mesh, size
from test_gcode import controle
from walls import thinnest
from info import setting, time_and_mass
import frame as f, motor_test as mt

MAX_SECONDS = 30 * 60
MAX_GRAMS = 10.0

def vol(a, b):
    t = 0.0
    for s in a.solids().vals():
        A = s.BoundingBox()
        for u in b.solids().vals():
            B = u.BoundingBox()
            if any(getattr(A, k + 'max') <= getattr(B, k + 'min') or getattr(B, k + 'max') <= getattr(A, k + 'min') for k in 'xyz'):
                continue
            t += s.intersect(u).Volume()
    return t

def cyl(pts, r, z0, z1):
    return cq.Workplane('XY', origin=(0, 0, z0)).pushPoints(pts).circle(r).extrude(z1 - z0)

def main():
    R = Report('petit-drone')
    angle = R.limit('print.max_overhang_angle')
    arm = mt.arm_end()

    # Same part checks as bench/test_parts.py and bench/print/test_print.py
    m = mesh(arm)
    s = solids(arm)
    size(R, 'motor_test_arm', m)
    R.check('motor_test_arm: one closed solid', len(s) == 1 and s[0].isValid() and m.is_watertight, f'{len(s)} solid(s)')
    k = (m.face_normals[:, 2] < -math.sin(math.radians(angle)) - 1e-3) & (m.triangles_center[:, 2] > .05)
    ok = R.measure('print.max_overhang_area', float(m.area_faces[k].sum()), f'motor_test_arm: area over {angle} deg')
    R.check(f'motor_test_arm: no large overhang over {angle} deg', ok, limit='print.max_overhang_angle', show=False)
    t, _ = thinnest(m)
    if t is not None:
        R.measure('print.min_wall_thickness', t, 'motor_test_arm: smallest wall', .01)

    # Plate STL checks
    stl = pathlib.Path('motor_test.stl')
    R.check('motor_test.stl exists', stl.is_file(), str(stl))
    if stl.is_file():
        pm = trimesh.load(stl)
        size(R, 'motor_test plate', pm)
        lo, hi = pm.bounds
        bed = R.limit('print.bed_xy')
        R.check('motor_test plate: inside the bed', lo[:2].min() >= 0 and hi[:2].max() <= bed, f'{lo[:2].min():.1f} to {hi[:2].max():.1f} mm', limit='print.bed_xy')

    # Cut from the real CAD: arm end is strictly a subset of frame.corps()
    diff_arm = arm.cut(f.corps()).val().Volume()
    R.check('arm end is cut from frame.corps()', diff_arm < .01, f'extra volume {diff_arm:.4f} mm3')

    # Real motor screw fit on the flipped arm end for every accepted pattern
    P, M = f.P, f.M
    a45 = math.radians(45)
    mx, my = P['R'] * math.cos(a45), P['R'] * math.sin(a45)
    arm_drone = f.drone(arm)  # motor seat at z=0, centered at (mx, -my)
    rv, rt = M['screw'] / 2, M['head'] / 2
    L2 = M['lengths'][1]      # without guard
    for (pa, pb), pts in zip(M['patterns'], f.PATTERNS):
        screw_pts = [(mx + x * math.cos(-a45) - (-y) * math.sin(-a45), -my + x * math.sin(-a45) + (-y) * math.cos(-a45)) for x, y in pts]
        screws = f.comp([cyl(screw_pts, rv, -P['seat_t'], L2 - P['seat_t']), cyl(screw_pts, rt, -P['seat_t'] - 3, -P['seat_t'])])
        iv = vol(screws, arm_drone)
        R.check(f'motor screws {pa}x{pb} M{M["screw"]}x{L2} pass cleanly', iv < .01, f'interference {iv:.3f} mm3')
        area = [vol(cyl([p], rt, -P['seat_t'], -P['seat_t'] + .1), arm_drone) / .1 for p in screw_pts]
        R.check(f'head seating area {pa}x{pb} >= 6 mm2', min(area) >= 6, f'{min(area):.1f} to {max(area):.1f} mm2')

    # Gcode checks: same as commun/test_gcode.py plus time < 30 min, mass < 10 g, same profile settings
    gcode = pathlib.Path('motor_test.gcode')
    R.check('motor_test.gcode exists', gcode.is_file(), str(gcode))
    if gcode.is_file():
        controle(str(gcode), R, colonnes=[])
        text = gcode.read_text(errors='replace')
        secs, grams = time_and_mass(text)
        R.check('motor_test print time under 30 min', secs is not None and secs < MAX_SECONDS, f'{secs // 60} min {secs % 60:02d} s' if secs is not None else 'missing')
        R.check('motor_test filament under 10 g', grams is not None and grams < MAX_GRAMS, f'{grams:.2f} g' if grams is not None else 'missing')
        for key, expected in [('perimeters', '3'), ('layer_height', '0.2'), ('nozzle_diameter', '0.4'), ('brim_width', '5')]:
            got = setting(text, key)
            R.check(f'motor_test profile {key} = {expected}', got == expected, f'got {got}')

    return R.done()

if __name__ == '__main__':
    sys.exit(main())

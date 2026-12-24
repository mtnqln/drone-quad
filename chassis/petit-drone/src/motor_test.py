"""Small test print for one motor mount: arm end cut directly out of frame.corps().
Run from build/: python3 ../src/motor_test.py   (uses BENCH_VERSION for 22xx, 25xx, 20xx)."""
import json, math, pathlib, shutil, subprocess, sys, cadquery as cq
import frame as f

CUT_X = 114.0      # right past the foot (foot_x + 13 = 114.0), keeps full motor pad up to pad_r=16
BED_POS = (112.5, 112.5)
SLICER = ['--brim-width', '5']

def arm_end():
    """One arm end (q=0, at 45 deg) cut directly out of frame.corps(), same orientation and z=0."""
    box = cq.Workplane('XY').box(45, 50, 20, centered=(False, True, False)).translate((CUT_X, 0, 0)).rotate((0, 0, 0), (0, 0, 1), 45)
    return f.corps().intersect(box)

def plate():
    """Arm end centered on the bed, keeping the exact print orientation of corps()."""
    a45 = math.radians(45)
    mx, my = f.P['R'] * math.cos(a45), f.P['R'] * math.sin(a45)
    return arm_end().translate((BED_POS[0] - mx, BED_POS[1] - my, 0))

def build():
    f.exp(plate(), 'motor_test.stl')
    tmp = pathlib.Path('motor_test_slice')
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir()
    try:
        shutil.copy('motor_test.stl', tmp / 'plateau_0.stl')
        (tmp / 'mods.json').write_text(json.dumps({'0': [[BED_POS[0], BED_POS[1], 20.0, 8.2]]}))
        slice_py = pathlib.Path(__file__).resolve().parents[2] / 'commun' / 'slice.py'
        subprocess.run([sys.executable, '-B', str(slice_py), '0', '--', *SLICER], cwd=tmp, check=True)
        shutil.move(tmp / 'plateau_0.3mf', 'motor_test.3mf')
        shutil.move(tmp / 'plateau_0.gcode', 'motor_test.gcode')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

if __name__ == '__main__':
    build()

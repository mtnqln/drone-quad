"""Fast unit tests for chassis/commun/test_gcode.py: python3 -B chassis/commun/test_gcode_unit.py"""
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

COMMUN = Path(__file__).resolve().parent
CHASSIS = COMMUN.parent
BENCH = CHASSIS / 'bench'

if __name__ == '__main__' and not os.environ.get('BENCH_PYTHON'):
    p = subprocess.run([str(CHASSIS / 'tools.sh'), '--path'], stdout=subprocess.PIPE, text=True, check=True).stdout.strip()
    py = p.split(':')[0] + '/python3'
    os.environ.update(PATH=p + ':' + os.environ['PATH'], BENCH_PYTHON=py)
    os.execv(py, [py, '-B', *sys.argv])

sys.path[:0] = [str(COMMUN), str(BENCH)]
import test_gcode
from common import Report


def _header(nozzle=0.4, hotend='M104 S210', bed='M140 S60', layer=0.2, first=0.2):
    return [
        f'; nozzle_diameter = {nozzle}',
        f'; layer_height = {layer}',
        f'; first_layer_height = {first}',
        hotend,
        bed,
        'M83',
        ';TYPE:Perimeter',
    ]


def _square_layer(z, x0=50.0, y0=50.0, size=10.0, e=0.5, f=1800.0):
    x1, y1 = x0 + size, y0 + size
    return [
        f'G0 X{x0:.3f} Y{y0:.3f} Z{z:.3f} F6000',
        f'G1 X{x1:.3f} Y{y0:.3f} Z{z:.3f} E{e:.4f} F{f:.1f}',
        f'G1 X{x1:.3f} Y{y1:.3f} Z{z:.3f} E{e:.4f} F{f:.1f}',
        f'G1 X{x0:.3f} Y{y1:.3f} Z{z:.3f} E{e:.4f} F{f:.1f}',
        f'G1 X{x0:.3f} Y{y0:.3f} Z{z:.3f} E{e:.4f} F{f:.1f}',
    ]


def _column_layer(z, cx, cy, r_in=2.0, r_out=5.5, step=0.25):
    lines = []
    # Concentric rings approximating 100% fill over annulus [r_in, r_out].
    r = r_in + step / 2
    import math
    while r < r_out:
        n = max(12, int(2 * math.pi * r / step))
        x0, y0 = cx + r, cy
        lines.append(f'G0 X{x0:.3f} Y{y0:.3f} Z{z:.3f} F6000')
        # Exact extrusion volume for width=step, height=0.2, filament d=1.75:
        # E = L * width * layer_h / A_fil
        for i in range(1, n + 1):
            a = 2 * math.pi * i / n
            x1, y1 = cx + r * math.cos(a), cy + r * math.sin(a)
            L = math.hypot(x1 - x0, y1 - y0)
            e = L * step * 0.2 / test_gcode.A_FIL
            lines.append(f'G1 X{x1:.3f} Y{y1:.3f} Z{z:.3f} E{e:.5f} F1800')
            x0, y0 = x1, y1
        r += step
    return lines


class GcodeChecks(unittest.TestCase):
    def setUp(self):
        base = BENCH / 'build'
        base.mkdir(exist_ok=True)
        self._td = tempfile.TemporaryDirectory(dir=base)
        self.addCleanup(self._td.cleanup)
        self.dir = Path(self._td.name)

    def _run_controle(self, lines, colonnes=None, name='plateau_1.gcode', mods=None):
        gcode = self.dir / name
        gcode.write_text('\n'.join(lines) + '\n')
        if mods is not None:
            (self.dir / 'mods.json').write_text(json.dumps(mods))
        res_file = self.dir / 'result.jsonl'
        res_file.unlink(missing_ok=True)
        old_env = os.environ.get('BENCH_RESULT')
        os.environ['BENCH_RESULT'] = str(res_file)
        try:
            R = Report('petit-drone')
            test_gcode.controle(str(gcode), R, colonnes=colonnes)
            R.done()
        finally:
            if old_env is None:
                os.environ.pop('BENCH_RESULT', None)
            else:
                os.environ['BENCH_RESULT'] = old_env
        rows = [json.loads(l) for l in res_file.read_text().splitlines() if l.strip()]
        return [r for r in rows if not r.get('done')]

    def _failed_limits(self, rows):
        return {r['limit'] for r in rows if r['ok'] is False}

    def test_valid_minimal_gcode_passes(self):
        lines = _header() + _square_layer(0.2) + _square_layer(0.4)
        rows = self._run_controle(lines, colonnes=[])
        self.assertEqual(self._failed_limits(rows), set(), rows)

    def test_decimal_hotend_temp_rejected(self):
        bad = _header(hotend='M104 S230.5') + _square_layer(0.2)
        rows_bad = self._run_controle(bad, colonnes=[])
        self.assertIn('print.max_hotend_temperature', self._failed_limits(rows_bad), rows_bad)

        good = _header(hotend='M104 S230.0') + _square_layer(0.2)
        rows_good = self._run_controle(good, colonnes=[])
        self.assertNotIn('print.max_hotend_temperature', self._failed_limits(rows_good), rows_good)

    def test_decimal_bed_temp_rejected(self):
        bad = _header(bed='M140 S70.5') + _square_layer(0.2)
        rows_bad = self._run_controle(bad, colonnes=[])
        self.assertIn('print.max_bed_temperature', self._failed_limits(rows_bad), rows_bad)

        good = _header(bed='M140 S70.0') + _square_layer(0.2)
        rows_good = self._run_controle(good, colonnes=[])
        self.assertNotIn('print.max_bed_temperature', self._failed_limits(rows_good), rows_good)

    def test_wait_temp_R_parameter_rejected(self):
        bad_hotend = _header(hotend='M109 R235') + _square_layer(0.2)
        rows_h = self._run_controle(bad_hotend, colonnes=[])
        self.assertIn('print.max_hotend_temperature', self._failed_limits(rows_h), rows_h)

        bad_bed = _header(bed='M190 R75') + _square_layer(0.2)
        rows_b = self._run_controle(bad_bed, colonnes=[])
        self.assertIn('print.max_bed_temperature', self._failed_limits(rows_b), rows_b)

    def test_vertical_z_gap_floating_layer_rejected(self):
        bad = _header() + _square_layer(0.2) + _square_layer(5.0)
        rows_bad = self._run_controle(bad, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows_bad), rows_bad)

        good = _header() + _square_layer(0.2) + _square_layer(0.4)
        rows_good = self._run_controle(good, colonnes=[])
        self.assertNotIn('print.no_floating_islands', self._failed_limits(rows_good), rows_good)

    def _islands(self, *zs, **header):
        lines = _header(**header)
        for z in zs:
            lines += _square_layer(z)
        return 'print.no_floating_islands' in self._failed_limits(self._run_controle(lines, colonnes=[]))

    def test_one_missing_layer_rejected(self):
        self.assertTrue(self._islands(0.2, 0.4, 0.8))
        self.assertFalse(self._islands(0.2, 0.4, 0.6, 0.8))

    def test_missing_first_layer_rejected(self):
        self.assertTrue(self._islands(0.4, 0.6))
        self.assertFalse(self._islands(0.2, 0.4))

    def test_gap_follows_the_layer_height_of_the_gcode(self):
        thick = dict(layer=0.28, first=0.2)
        self.assertFalse(self._islands(0.2, 0.48, 0.76, **thick))
        self.assertTrue(self._islands(0.2, 0.48, 1.04, **thick))
        self.assertTrue(self._islands(0.1, 0.3, layer=0.1, first=0.1))
        self.assertFalse(self._islands(0.3, 0.5, first=0.3))

    def test_layer_of_short_segments_is_a_layer(self):
        # A small round pin is printed with segments under 0.5 mm: its layers are printed layers.
        def dot(z, x):
            return [f'G0 X{x:.1f} Y50.0 Z{z:.1f} F6000'] + [
                f'G1 X{x + 0.4 * (i % 2 == 0):.1f} Y50.0 E0.02 F1800' for i in range(6)]
        good = _header() + _square_layer(0.2) + dot(0.4, 50.0) + _square_layer(0.6)
        self.assertEqual(self._failed_limits(self._run_controle(good, colonnes=[])), set())
        bad = _header() + _square_layer(0.2) + _square_layer(0.4) + dot(0.4, 100.0)
        self.assertIn('print.no_floating_islands', self._failed_limits(self._run_controle(bad, colonnes=[])))

    def test_off_bed_gcode_move_rejected(self):
        bad_neg = _header() + ['G0 X-1.0 Y50.0 Z0.2 F6000'] + _square_layer(0.2)
        self.assertIn('print.bed_xy', self._failed_limits(self._run_controle(bad_neg, colonnes=[])), 'X-1.0 not rejected')

        bad_hi = _header() + ['G0 X226.0 Y50.0 Z0.2 F6000'] + _square_layer(0.2)
        self.assertIn('print.bed_xy', self._failed_limits(self._run_controle(bad_hi, colonnes=[])), 'X226.0 not rejected')

    def test_one_hollow_column_of_four_rejected(self):
        centers = [(40.0, 40.0), (80.0, 40.0), (40.0, 80.0), (80.0, 80.0)]
        colonnes = [(x, y, 5.5, 6.0, 2.0) for x, y in centers]
        lines = _header()
        for z in [round(0.2 * k, 1) for k in range(1, 28)]:
            # First 3 columns solid, 4th column hollow (only faint outer stroke).
            for cx, cy in centers[:3]:
                lines += _column_layer(z, cx, cy, r_in=2.0, r_out=5.5, step=0.25)
            lines += _square_layer(z, x0=centers[3][0] - 5.0, y0=centers[3][1] - 5.0, size=10.0, e=0.05)
        rows = self._run_controle(lines, colonnes=colonnes)
        self.assertIn('strength.screw_column_fill', self._failed_limits(rows), rows)

    def _var_layer(self, z, h, extra=()):
        return [';LAYER_CHANGE', f';Z:{z:g}', f';HEIGHT:{h:g}', *extra, *_square_layer(z)]

    def test_missing_layer_height_lines_refused_clearly(self):
        for drop in (('layer_height', 'first_layer_height'), ('layer_height',), ('first_layer_height',)):
            with self.subTest(drop=drop):
                hdr = [l for l in _header() if not any(l.startswith(f'; {k} =') for k in drop)]
                rows = self._run_controle(hdr + _square_layer(0.2) + _square_layer(0.4), colonnes=[])
                failed = [r for r in rows if r['ok'] is False]
                self.assertIn('print.no_floating_islands', {r['limit'] for r in failed}, rows)
                msg = ' '.join(r['detail'] for r in failed if r['limit'] == 'print.no_floating_islands')
                for k in drop:
                    self.assertIn(k, msg, failed)

    def test_variable_thick_layer_accepted(self):
        lines = _header(layer=0.2, first=0.2)
        lines += self._var_layer(0.2, 0.2)
        lines += self._var_layer(0.48, 0.28)
        lines += self._var_layer(0.76, 0.28)
        rows = self._run_controle(lines, colonnes=[])
        self.assertEqual(self._failed_limits(rows), set(), rows)

    def test_variable_missing_thin_layer_rejected(self):
        good = _header(layer=0.2, first=0.2)
        good += self._var_layer(0.2, 0.2)
        good += self._var_layer(0.3, 0.1)
        self.assertEqual(self._failed_limits(self._run_controle(good, colonnes=[])), set())

        bad = _header(layer=0.2, first=0.2)
        bad += self._var_layer(0.2, 0.2)
        bad += self._var_layer(0.4, 0.1)
        rows = self._run_controle(bad, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

    def test_bridge_height_comment_does_not_override_layer_height(self):
        lines = _header(layer=0.2, first=0.2)
        lines += self._var_layer(0.2, 0.2)
        # Missing layer at z=0.4; bridge infill emits ;HEIGHT:0.4 which is NOT a layer height.
        lines += self._var_layer(0.6, 0.2, extra=[';TYPE:Bridge infill', ';HEIGHT:0.4'])
        rows = self._run_controle(lines, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

    def test_forged_high_layer_height_cannot_hide_missing_layer(self):
        lines = _header(layer=0.2, first=0.2) + ['; max_layer_height = 0.28']
        lines += self._var_layer(0.2, 0.2)
        lines += self._var_layer(0.8, 5.0)
        rows = self._run_controle(lines, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

        # Even if max_layer_height itself is forged, the nozzle limit (0.75 * 0.4 = 0.30) still refuses it.
        forged_profile = _header(layer=0.2, first=0.2) + ['; max_layer_height = 5.0']
        forged_profile += self._var_layer(0.2, 0.2)
        forged_profile += self._var_layer(0.8, 5.0)
        rows_forged = self._run_controle(forged_profile, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows_forged), rows_forged)

    def test_layer_height_above_profile_or_nozzle_max_refused(self):
        # Above profile max_layer_height (0.28) even though below nozzle max (0.30).
        lines = _header(layer=0.2, first=0.2) + ['; max_layer_height = 0.28']
        lines += self._var_layer(0.2, 0.2)
        lines += self._var_layer(0.49, 0.29)
        rows = self._run_controle(lines, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

        # Without max_layer_height header, above nozzle limit (0.75 * 0.4 = 0.30) is refused.
        lines_no_prof = _header(nozzle=0.4, layer=0.2, first=0.2)
        lines_no_prof += self._var_layer(0.2, 0.2)
        lines_no_prof += self._var_layer(0.55, 0.35)
        rows_np = self._run_controle(lines_no_prof, colonnes=[])
        self.assertIn('print.no_floating_islands', self._failed_limits(rows_np), rows_np)

        # PrusaSlicer rounding slightly above 0.28 (seen in thrust_stand.gcode: 0.280003) stays valid.
        ok = _header(layer=0.2, first=0.2) + ['; max_layer_height = 0.28']
        ok += self._var_layer(0.2, 0.2)
        ok += self._var_layer(0.48, 0.280003)
        self.assertEqual(self._failed_limits(self._run_controle(ok, colonnes=[])), set())

    def test_zero_negative_or_non_numeric_layer_height_refused(self):
        for bad_h in ('0', '0.0', '-0.2', 'abc', 'nan', 'inf', ''):
            with self.subTest(source='per_layer', bad_h=bad_h):
                lines = _header(layer=0.2, first=0.2)
                lines += self._var_layer(0.2, 0.2)
                lines += [';LAYER_CHANGE', ';Z:0.4', f';HEIGHT:{bad_h}', *_square_layer(0.4)]
                rows = self._run_controle(lines, colonnes=[])
                self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

        for key in ('first_layer_height', 'layer_height'):
            for bad_h in ('0', '0.0', '-0.2', 'abc', 'nan', 'inf', ''):
                with self.subTest(source=key, bad_h=bad_h):
                    hdr = [f'; {key} = {bad_h}' if l.startswith(f'; {key} =') else l for l in _header()]
                    lines = hdr + _square_layer(0.2) + _square_layer(0.4)
                    rows = self._run_controle(lines, colonnes=[])
                    self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

        for bad_h in ('0', '0.0', '-0.2', 'abc', 'nan', 'inf', ''):
            with self.subTest(source='max_layer_height', bad_h=bad_h):
                lines = _header() + [f'; max_layer_height = {bad_h}'] + _square_layer(0.2) + _square_layer(0.4)
                rows = self._run_controle(lines, colonnes=[])
                self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)

        # Header layer_height above profile/nozzle maximum is also refused.
        for hdr_extra in ([], ['; max_layer_height = 0.28']):
            with self.subTest(source='header_above_max', hdr_extra=hdr_extra):
                lines = _header(layer=0.35, first=0.2) + hdr_extra + _square_layer(0.2) + _square_layer(0.55)
                rows = self._run_controle(lines, colonnes=[])
                self.assertIn('print.no_floating_islands', self._failed_limits(rows), rows)


if __name__ == '__main__':
    unittest.main()

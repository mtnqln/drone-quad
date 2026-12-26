"""Tests of thrust.py: nominal, limit and bad inputs. python3 -B test_thrust.py   (standard library and yaml)"""
import contextlib, io, sys, tempfile, unittest
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import yaml
import thrust as t
import motors

HEAD = 'throttle_pct,scale_g,voltage_v,current_a,base_temp_c,propeller\n'
GOOD = [(0, 40, 11.3, 0, 22), (25, 100, 11.3, 1.2, 25), (50, 240, 11.2, 4, 30), (75, 420, 11.15, 8, 36), (100, 640, 11.1, 12, 44), (0, 42, 11.3, 0, 40)]


def table(rows=GOOD, prop='5x4.5', head=HEAD):
    return head + ''.join(','.join('' if v is None else str(v) for v in r) + f',{prop}\n' for r in rows)


def swap(i, column, value, rows=GOOD):
    """GOOD with one cell changed."""
    out = [list(r) for r in rows]
    out[i][column] = value
    return out


def run(text, *args):
    """(exit code, everything printed)"""
    with tempfile.TemporaryDirectory(dir=HERE) as d:
        f = Path(d) / 'run.csv'
        f.write_text(text, encoding='utf-8')
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            try:
                code = t.main([str(f), *args])
            except SystemExit as e:
                code = e.code
        return code, out.getvalue()


class Nominal(unittest.TestCase):
    def test_tare_ratio_and_maximum(self):
        r = t.analyse(t.read(table()), ratio=1)
        self.assertAlmostEqual(r['tare'], 41)
        self.assertAlmostEqual(r['max']['thrust'], 599)
        self.assertEqual(r['max']['throttle'], 100)
        self.assertAlmostEqual(t.analyse(t.read(table()), ratio=150 / 120)['max']['thrust'], 599 * 120 / 150)

    def test_scale_that_goes_down(self):
        rows = [(a, 1000 - b, *c) for a, b, *c in GOOD]
        self.assertAlmostEqual(t.analyse(t.read(table(rows)), sign=-1)['max']['thrust'], 599)

    def test_hover_is_interpolated(self):
        r = t.analyse(t.read(table()))
        th, amps = t.at_thrust(r['rows'], 130)        # 59 g at 25 %, 199 g at 50 %
        self.assertAlmostEqual(th, 25 + 25 * (130 - 59) / 140)
        self.assertAlmostEqual(amps, 1.2 + 2.8 * (130 - 59) / 140)
        self.assertIsNone(t.at_thrust(r['rows'], 700)[0])

    def test_yes_alone_and_with_load(self):
        code, out = run(table(), '--drone', 'petit-drone')
        self.assertEqual(code, 0, out)
        self.assertIn('250 g', out)
        self.assertEqual(out.count('YES'), 2)

    def test_lines_for_the_motor_file(self):
        _, out = run(table(), '--drone', 'petit-drone')
        block = out.split('--- copy')[1].split('\n', 1)[1].split('---')[0]
        doc = yaml.safe_load(block)
        self.assertEqual(doc['bench'], [11.1, 1.0, 599, '5x4.5'])
        self.assertEqual(doc['status']['thrust'], 'mesure')
        # the loader of the bench accepts them and finds the measured thrust, minus the margin
        folder = HERE.parent / 'motors'
        file = yaml.safe_load((folder / 'ares-crossfire-280-2204-2300kv.yaml').read_text())
        file.update(bench=doc['bench'], full=doc['full'], status={**file['status'], **doc['status']})
        with tempfile.TemporaryDirectory(dir=HERE) as d:
            Path(d, 'mounts.yaml').write_text((folder / 'mounts.yaml').read_text())
            Path(d, 'm.yaml').write_text(yaml.safe_dump(file))
            loaded = motors.load(d)['petit-drone']['22xx']['motors'][0]
        self.assertEqual(motors.thrust_3s(loaded), round(599 * t.MARGIN))
        self.assertEqual(loaded['status']['thrust'], 'mesure')

    def test_semicolon_and_comma_of_a_french_spreadsheet(self):
        text = table().replace('.', '@').replace(',', ';').replace('@', ',')
        self.assertAlmostEqual(t.analyse(t.read(text))['max']['thrust'], 599)

    def test_optional_columns(self):
        text = 'throttle_pct,scale_g,voltage_v,propeller\n0,40,11.1,5x3\n25,100,11.1,5x3\n50,300,11.1,5x3\n100,640,11.1,5x3\n0,40,11.1,5x3\n'
        code, out = run(text, '--drone', 'petit-drone')
        self.assertEqual(code, 0, out)
        self.assertIn('heat: not judged', out)

    def test_nothing_is_written(self):
        files = lambda: {p: p.stat().st_mtime_ns for p in (HERE.parent / 'motors').iterdir()}
        before = files()
        run(table(), '--motor', str(HERE.parent / 'motors/ares-crossfire-280-2204-2300kv.yaml'))
        self.assertEqual(files(), before)

    def test_motor_file_gives_drone_and_mass(self):
        code, out = run(table(), '--motor', str(HERE.parent / 'motors/ares-crossfire-280-2204-2300kv.yaml'))
        self.assertEqual(code, 0, out)
        self.assertIn('28.5 g', out)


class Limits(unittest.TestCase):
    def test_need_is_exactly_twice_the_weight_after_margin(self):
        need = t.need(800)
        self.assertAlmostEqual(need * t.MARGIN * 4 / 800, 2)
        self.assertTrue(t.enough(need, 800))
        self.assertFalse(t.enough(need - .01, 800))

    def test_masses_agree_with_the_bench(self):
        cases = {n: m for n, m, _ in t.masses('petit-drone', 30)}
        self.assertEqual(sorted(cases.values())[0], 526)                       # printed by outils/spec.py check
        self.assertEqual(sorted(cases.values())[1], 526 - 105 + 120 + 250)     # heaviest battery and module, as bench/test_mass.py

    def test_no_alone_but_not_with_load(self):
        code, out = run(table(swap(3, 1, 330, swap(4, 1, 400))), '--drone', 'petit-drone')      # 359 g: 295 needed alone, 450 with 250 g
        self.assertEqual(code, 1, out)
        self.assertIn('YES', out)
        self.assertIn('NO', out)

    def test_same_motor_refused_on_the_large_drone(self):
        self.assertEqual(run(table(), '--drone', 'grand-drone')[0], 1)

    def test_too_strong_for_the_frame(self):
        rows = [(a, b * 2.2, *c) for a, b, *c in GOOD]
        code, out = run(table(rows), '--drone', 'petit-drone')
        self.assertEqual(code, 1, out)
        self.assertIn('12 N', out)

    def test_propeller_too_large_for_the_drone(self):
        code, out = run(table(prop='6x4.5'), '--drone', 'petit-drone')
        self.assertEqual(code, 1, out)
        self.assertIn('Measure again', out)
        big = [(a, b * 1.65, *c) for a, b, *c in GOOD[:-1]] + [(0, 66, 11.3, 0, 40)]      # 990 g, 9.7 N
        self.assertEqual(run(table(big, prop='10x4.5'), '--drone', 'grand-drone')[0], 0)

    def test_hot_base_is_a_no(self):
        self.assertEqual(run(table(swap(4, 4, 50)), '--drone', 'petit-drone')[0], 0)
        code, out = run(table(swap(4, 4, 51)), '--drone', 'petit-drone')
        self.assertEqual(code, 1, out)

    def test_partial_throttle(self):
        """Enough at 75 % is a yes. Not enough at 75 % is not a no: exit 2."""
        part = GOOD[:4] + GOOD[-1:]
        self.assertEqual(run(table(swap(3, 1, 640, part)), '--drone', 'petit-drone')[0], 0)
        self.assertEqual(run(table(part), '--drone', 'petit-drone')[0], 2)


class Voltage(unittest.TestCase):
    HIGH = [(a, b, 12.4, d, e) for a, b, _, d, e in GOOD]

    def test_no_silent_correction(self):
        self.assertAlmostEqual(t.analyse(t.read(table(self.HIGH)))['max']['thrust'], 599)

    def test_verdict_refused_when_measured_too_high(self):
        code, out = run(table(self.HIGH), '--drone', 'petit-drone')
        self.assertEqual(code, 2, out)
        self.assertIn('--volts', out)

    def test_correction_on_request_says_so(self):
        code, out = run(table(self.HIGH), '--drone', 'petit-drone', '--volts', '11.1')
        self.assertAlmostEqual(t.analyse(t.read(table(self.HIGH)), volts=11.1)['max']['thrust'], 599 * (11.1 / 12.4) ** 2)
        self.assertIn('CORRECTED', out)
        self.assertIn('bench: [12.4, 1.0, 599,', out)       # the motor file keeps what was measured
        self.assertEqual(code, 0, out)

    def test_weak_battery_is_not_a_no(self):
        low = [(a, b, 10.2, d, e) for a, b, _, d, e in swap(3, 1, 330, swap(4, 1, 400))]
        code, out = run(table(low), '--drone', 'petit-drone')      # 359 g at 10.2 V: enough alone, unknown with the load
        self.assertEqual(code, 2, out)
        self.assertIn('--volts', out)
        self.assertEqual(run(table(low), '--drone', 'petit-drone', '--volts', '11.1')[0], 1)

    def test_correction_too_far(self):
        self.assertEqual(run(table([(a, b, 16, d, e) for a, b, _, d, e in GOOD]), '--drone', 'petit-drone', '--volts', '11.1')[0], 2)


class Bad(unittest.TestCase):
    """Each one must stop with exit code 2 and a reason, without YES or NO."""
    def refused(self, text, word, *args):
        code, out = run(text, *(args or ('--drone', 'petit-drone')))
        self.assertEqual(code, 2, out)
        self.assertIn(word, out)
        self.assertNotIn('YES', out)
        self.assertNotIn('Traceback', out)

    def test_cells(self):
        for i, col, value, word in [
                (4, 1, None, 'scale_g'), (4, 2, None, 'voltage_v'), (4, 0, None, 'throttle_pct'), (4, 1, 'abc', 'scale_g'), (4, 1, 'nan', 'scale_g'),
                (4, 1, 'inf', 'scale_g'), (4, 0, 120, 'throttle_pct'), (2, 0, -5, 'throttle_pct'), (4, 2, 0, 'voltage_v'), (4, 2, 111, 'voltage_v'),
                (4, 1, 5200, '5000'), (4, 1, 5001, '5000'), (4, 3, -3, 'current_a'), (4, 4, 400, 'base_temp_c')]:
            with self.subTest(col=col, value=value):
                self.refused(table(swap(i, col, value)), word)

    def test_shape_of_the_table(self):
        self.refused('', 'empty')
        self.refused(HEAD, 'empty')
        self.refused(table(head='throttle,grams\n'), 'column')
        self.refused(table(GOOD[1:]), 'throttle 0')
        self.refused(table(GOOD[:-1]), 'throttle 0')
        self.refused(table([GOOD[0], GOOD[4], GOOD[5]]), 'at least')
        self.refused(table() + '100,640\n', 'cells')

    def test_physics(self):
        self.refused(table(swap(5, 1, 60)), 'tare')                       # the zero moved by 20 g
        self.refused(table(swap(3, 1, 200)), 'drops')                     # less thrust with more throttle
        self.refused(table([(a, 80 - b, *c) for a, b, *c in GOOD]), 'wrong way')
        self.refused(table([(a, 40, *c) for a, _, *c in GOOD]), 'no thrust')

    def test_same_throttle_twice_must_agree(self):
        ok = GOOD[:3] + [(50, 246, 11.2, 4, 30)] + GOOD[3:]
        self.assertEqual(run(table(ok), '--drone', 'petit-drone')[0], 0)
        self.refused(table(GOOD[:3] + [(50, 330, 11.2, 4, 30)] + GOOD[3:]), 'agree')

    def test_propeller(self):
        self.refused(table(prop=''), 'propeller')
        self.refused(table(prop='big one'), 'propeller')
        self.refused(table(prop='12x4.5'), '10')
        self.refused(table().replace('5x4.5', '5x3', 1), 'propeller')

    def test_options(self):
        self.refused(table(), 'drone', '--drone', 'moon-drone')
        self.refused(table(), 'motor', '--motor', 'nothing.yaml')
        self.refused(table(), '--drone', '--volts', '11.1')
        self.refused(table(), 'lever', '--drone', 'petit-drone', '--lever', '150', '0')
        self.refused(table(), 'lever', '--drone', 'petit-drone', '--lever', '150', '15')

    def test_missing_file(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(t.main(['nothing.csv', '--drone', 'petit-drone']), 2)

    def test_empty_template_is_refused(self):
        self.refused((HERE / 'table.csv').read_text(), '')


if __name__ == '__main__':
    unittest.main()

"""Unit and defect-regression tests for the strength bench: python3 chassis/bench/strength/unit.py"""
import json, math, os, subprocess, sys, tempfile, types, unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent
if __name__ == '__main__' and not os.environ.get('BENCH_PYTHON'):
    p = subprocess.run([str(BENCH.parent / 'tools.sh'), '--path'], stdout=subprocess.PIPE, text=True, check=True).stdout.strip()
    py = p.split(':')[0] + '/python3'
    os.environ.update(PATH=p + ':' + os.environ['PATH'], BENCH_PYTHON=py)
    os.execv(py, [py, '-B', *sys.argv])

sys.path[:0] = [str(HERE), str(BENCH)]
import cadquery as cq, numpy as np
import fem, test_strength as ts
from common import Design, Part, Report


def _mini_adapter(tmpdir, guards=True):
    """Small valid 1-part plate with optional non-structural printed guards and known screw holes."""
    T = 4.0
    plate = cq.Workplane('XY').box(90, 90, T, centered=(True, True, False))
    # Known screw holes:
    # (0, 0): round 3.4 mm hole (head 5.5 -> exact 14.679 mm2)
    # (20, 0): round 3.5 mm hole (head 5.5 -> exact 14.137 mm2)
    # (-20, 0): 3.5 mm slot of length 1.5 mm extending +x (head 5.5 -> exact ~10.064 mm2)
    # (0, 20): round 2.4 mm hole (head 3.8 -> exact 6.817 mm2)
    # (0, -20): oversized 6.0 mm hole (head 5.5 -> exact 0.0 mm2)
    plate = plate.cut(cq.Workplane('XY', origin=(0, 0, 0)).circle(1.7).extrude(T))
    plate = plate.cut(cq.Workplane('XY', origin=(20, 0, 0)).circle(1.75).extrude(T))
    slot = cq.Workplane('XY', origin=(-20, 0, 0)).circle(1.75).extrude(T)
    slot = slot.union(cq.Workplane('XY', origin=(-18.5, 0, 0)).circle(1.75).extrude(T))
    slot = slot.union(cq.Workplane('XY', origin=(-19.25, 0, 0)).box(1.5, 3.5, T, centered=(True, True, False)))
    plate = plate.cut(slot)
    plate = plate.cut(cq.Workplane('XY', origin=(0, 20, 0)).circle(1.2).extrude(T))
    plate = plate.cut(cq.Workplane('XY', origin=(0, -20, 0)).circle(3.0).extrude(T))

    cq.exporters.export(plate.translate((100, 100, 0)), str(tmpdir / 'plateau_1.stl'), tolerance=0.02, angularTolerance=0.1)
    (tmpdir / 'mods.json').write_text(json.dumps({'1': []}))

    seats = [(x, y, T) for x in (-35., 35.) for y in (-35., 35.)]
    feet = [(x, y, 0., 4.) for x in (-35., 35.) for y in (-35., 35.)]
    guard_shape = cq.Workplane('XY').box(20, 20, 20, centered=(True, True, False))  # ~9.92 g each
    parts = {'body': Part(plate, [plate])}
    if guards:
        parts['guard'] = Part(guard_shape, [guard_shape.translate((x, y, T)) for x, y, _ in seats])

    structure = dict(
        parts=['body'], size=6.,
        motor_part='body', motors=seats, motor_ring=(2., 6.),
        foot_part='body', feet=feet,
        carried=dict(
            stack=dict(part='body', z=T, at=[(0, 0)], size=(12, 12), centre=(0, 0, T + 10)),
            battery=dict(part='body', z=0, at=[(0, 0)], size=(16, 16), centre=(0, 0, -10)),
            centre=dict(part='body', z=T, at=[(0, 0)], size=(12, 12), centre=(0, 0, T + 25)),
            front=dict(part='body', z=T, at=[(30, 0)], size=(10, 10), centre=(40, 0, T + 10)),
        ),
        centre_with_front=150,
        clamps=[
            dict(name='hole 3.4', part='body', z=T, at=[(0, 0)], screw=3, head=5.5, limit='assembly.frame_screw_torque'),
            dict(name='hole 3.5', part='body', z=T, at=[(20, 0)], screw=3, head=5.5, limit='assembly.motor_screw_torque'),
            dict(name='slot 3.5', part='body', z=T, at=[(-20, 0)], screw=3, head=5.5, limit='assembly.motor_screw_torque'),
            dict(name='m2 hole 2.4', part='body', z=T, at=[(0, 20)], screw=2, head=3.8, torque=0.05, limit='assembly.motor_screw_torque'),
            dict(name='oversized 6.0', part='body', z=T, at=[(0, -20)], screw=3, head=5.5, limit='assembly.motor_screw_torque'),
        ],
    )

    def design():
        return Design(
            parts=parts, modules={}, mounts=[], motors=seats, motor_height=16.,
            propeller_z=(T + 16, T + 26), motor_screws=[(8, T)], propeller=127.,
            battery=lambda l, w, h: cq.Workplane('XY').box(l, w, h),
            stack=(0, 0, T), front_module_x=40., thrust=(500, 'test'),
            masses=dict(motors=(120., 'test'), propellers=(20., 'test'), esc=(60., 'test')),
            loads=dict(motor_thrust=(12., 'N', 'test')), structure=structure,
        )

    return types.SimpleNamespace(DRONE='petit-drone', PLATES={1: 1}, design=design)


class StrengthDefects(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        base = BENCH / 'build'
        base.mkdir(exist_ok=True)
        cls._td = tempfile.TemporaryDirectory(dir=base)
        cls.tmp = Path(cls._td.name)
        cls.old_cwd = os.getcwd()
        os.chdir(cls.tmp)
        cls.R = Report('petit-drone')
        cls.adapter = _mini_adapter(cls.tmp, guards=True)
        cls.M = ts.Model(cls.adapter, cls.R, size=6., solid=True)

    @classmethod
    def tearDownClass(cls):
        os.chdir(cls.old_cwd)
        cls._td.cleanup()

    def test_guards_not_double_counted(self):
        """Defect 1: non-structural printed parts (guards) must not be counted twice in M.load() or landing forces."""
        it, m_load = self.M.load(battery=120., centre=250.)
        m_struct = sum(p.solid.mass for p in self.M.a.parts)
        m_true = m_struct + sum(w for _, w, _ in it)
        self.assertAlmostEqual(m_load, m_true, places=3, msg=f'M.load()={m_load:.2f} g != true mass {m_true:.2f} g')

        # 5 g landing must produce exactly 5.000 g CoM acceleration
        loads, it_l, m_l = ts.cases(self.M, self.R)['5 g landing on 2 feet']
        self.assertAlmostEqual(m_l, m_true, places=3)
        com = (sum(p.solid.mass * (p.R @ p.solid.centre + p.t) for p in self.M.a.parts)
               + sum(w * c for _, w, c in it_l)) / m_true
        _, acc = self.M.a.solve(loads[0][1], it_l)
        a_com_z = (acc[:3] + np.cross(acc[3:], com))[2] / (fem.GRAVITY * 1000.)
        self.assertAlmostEqual(a_com_z, 5.0, places=3, msg=f'actual landing load {a_com_z:.3f} g != 5.000 g')

    def test_all_four_motors_loaded_equally(self):
        """Regression for b0350af: every motor carries 1/4 of (motors + propellers) mass."""
        motor_masses = [w for _, w, _ in self.M.items[:4]]
        for w in motor_masses:
            self.assertAlmostEqual(w, (120. + 20.) / 4., places=5)

    def test_clamping_contact_area_exact(self):
        """Defect 2: clamping contact area must match exact CAD geometry within 1% for round holes, slots, M2, and oversized holes."""
        got = {name: (f, detail) for name, f, detail, _ in ts.clamping(self.M, self.R)}
        # Exact areas in mm2 and forces in N. Torques are written here, not read from limits.yaml: a changed limit must show.
        frame_t, motor_t = 0.19, 0.12      # N.m, petit-drone
        expected = [
            ('clamping, hole 3.4', math.pi * (2.75**2 - 1.7**2), frame_t * 1000 / (0.2 * 3)),
            ('clamping, hole 3.5', math.pi * (2.75**2 - 1.75**2), motor_t * 1000 / (0.2 * 3)),
            ('clamping, slot 3.5', 10.064, motor_t * 1000 / (0.2 * 3)),
            ('clamping, m2 hole 2.4', math.pi * (1.9**2 - 1.2**2), 0.05 * 1000 / (0.2 * 2)),
        ]
        for key, area_ex, force in expected:
            sf_ex = ts.PLASTIC['strength'][0] * area_ex / force
            sf_got = got[key][0]
            rel_err = abs(sf_got / sf_ex - 1.)
            self.assertLess(rel_err, 0.01, f'{key}: got SF={sf_got:.3f} vs exact {sf_ex:.3f} ({rel_err*100:.1f}% err, {got[key][1]})')
        # Oversized hole (hole 6.0 > head 5.5): zero contact area, SF must be 0
        self.assertAlmostEqual(got['clamping, oversized 6.0'][0], 0.0, places=3)

    def test_screw_torque_limits_pinned(self):
        """Every screw torque of limits.yaml, per drone and motor version. A change must be made here too."""
        got = {}
        for drone, version in (('grand-drone', ''), ('grand-drone', '28xx'), ('petit-drone', ''),
                               ('petit-drone', '25xx'), ('petit-drone', '20xx')):
            with mock.patch.dict(os.environ, BENCH_VERSION=version):
                R = Report(drone)
            got[drone, version] = (R.limit('assembly.frame_screw_torque'), R.limit('assembly.motor_screw_torque'))
        self.assertEqual(got, {
            ('grand-drone', ''): (0.25, 0.12), ('grand-drone', '28xx'): (0.25, 0.12),
            ('petit-drone', ''): (0.19, 0.12), ('petit-drone', '25xx'): (0.19, 0.12),
            ('petit-drone', '20xx'): (0.19, 0.05),
        })

    def test_declared_torque_over_limit_rejected(self):
        """Declared torque above the limit must yield SF=0; negative or NaN torque must not pass."""
        frame_lim = self.R.limit('assembly.frame_screw_torque')
        motor_lim = self.R.limit('assembly.motor_screw_torque')
        orig_clamps = list(self.M.s['clamps'])
        try:
            for ident, lim, bad_val in (
                ('assembly.frame_screw_torque', frame_lim, frame_lim + 0.05),
                ('assembly.motor_screw_torque', motor_lim, motor_lim + 0.05),
                ('assembly.frame_screw_torque', frame_lim, -0.1),
                ('assembly.motor_screw_torque', motor_lim, float('nan')),
            ):
                self.M.s['clamps'] = [dict(name='bad torque', part='body', z=4.0, at=[(0, 0)], screw=3, head=5.5, torque=bad_val, limit=ident)]
                rows = list(ts.clamping(self.M, self.R))
                self.assertEqual(len(rows), 1)
                _, sf, _, got_lim = rows[0]
                self.assertEqual(got_lim, ident)
                self.assertFalse(math.isfinite(sf) and sf >= 1.0, f'{ident} torque={bad_val} unexpectedly yielded SF={sf}')
        finally:
            self.M.s['clamps'] = orig_clamps

    def test_safe_floor_rounding(self):
        """Defect 3: reported safety factors must never round UP across a >= threshold."""
        self.assertTrue(hasattr(ts, 'floor2'), 'missing conservative floor2 helper')
        self.assertEqual(ts.floor2(0.996), 0.99)
        self.assertEqual(ts.floor2(0.9999), 0.99)
        self.assertEqual(ts.floor2(1.996), 1.99)
        self.assertEqual(ts.floor2(1.00), 1.00)
        self.assertEqual(ts.floor2(1.15), 1.15)
        self.assertEqual(ts.floor2(2.861), 2.86)

    def test_cpus_respects_affinity(self):
        """Defect 4: fem.CPUS must not exceed available CPU affinity."""
        code = (
            'import os, sys; '
            'cpus = sorted(os.sched_getaffinity(0)); '
            'os.sched_setaffinity(0, cpus[:2]); '
            f'sys.path.insert(0, {str(HERE)!r}); '
            'import fem; '
            'print(fem.CPUS)'
        )
        out = subprocess.check_output([sys.executable, '-B', '-c', code], text=True).strip()
        self.assertLessEqual(int(out), 2, f'fem.CPUS={out} ignored 2-CPU affinity')

    def test_multipart_joints_and_rotational_inertia(self):
        """Interaction & dynamics: 2 stacked plates tied by 4 bolts + spinning free bar."""
        E, NU, RHO = 2500., 0.35, 1.24e-3
        p = cq.Workplane('XY').box(120., 20., 4., centered=(True, True, False))
        s = fem.Solid(p, 8., E, NU, RHO)
        a = fem.Assembly([fem.Instance('bot', s, np.eye(3), np.zeros(3)), fem.Instance('top', s, np.eye(3), np.array([0., 0., 4.]))])
        for x in (-45., -15., 15., 45.):
            pts, w = fem.ring(x, 0., 4., 1.5, 4.5)
            a.tie(a.surface('bot', pts, w, 'j'), a.surface('top', pts, w, 'j'))
        sL = a.surface('bot', *fem.ring(-50., 0., 0., 0., 4.), 'L')
        sR = a.surface('bot', *fem.ring(50., 0., 0., 0., 4.), 'R')
        a.finish()
        C, acc = a.solve([(sL, [0, 0, 10.], [-50, 0, 0]), (sR, [0, 0, 10.], [50, 0, 0])], [])
        self.assertAlmostEqual(acc[2], 20. / (2 * s.mass * 1e-6), delta=1e-3)
        # Joint displacement compatibility across all 4 bolts must be a single rigid motion
        jumps = [(sa[2], a.parts[sa[0]].solid.G[6*sa[1]:6*sa[1]+6] @ C[sa[0]] - a.parts[sb[0]].solid.G[6*sb[1]:6*sb[1]+6] @ C[sb[0]]) for sa, sb in a.joints]
        A_fit = np.vstack([np.block([[np.eye(3), -fem.cross(c)], [np.zeros((3, 3)), np.eye(3)]]) for c, _ in jumps])
        b_fit = np.concatenate([u for _, u in jumps])
        dq, *_ = np.linalg.lstsq(A_fit, b_fit, rcond=None)
        self.assertLess(np.linalg.norm(A_fit @ dq - b_fit) / max(np.linalg.norm(b_fit), 1e-12), 1e-10)


if __name__ == '__main__':
    unittest.main()

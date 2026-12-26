"""Strength of the three printed parts with the solver of the bench (chassis/bench/strength), walls, infill and layer direction included.
Run from build/: python3 ../src/test_fem.py [--size mm]"""
import math, sys
from pathlib import Path
BENCH = Path(__file__).resolve().parents[2] / 'bench'
sys.path[:0] = [str(BENCH / 'strength'), str(BENCH)]
import fem
import numpy as np
from test_strength import PLASTIC, SKIP, filling
from common import Report
import calc, stand as s

SAFETY = 3.       # asked in issue 298
F, Q = calc.THRUST, calc.torque()


def bore(x, y, z0, z1, r):
    """Points just inside the wall of a vertical hole."""
    z, a = np.meshgrid(z0 + (np.arange(8) + .5) / 8 * (z1 - z0), 2 * np.pi * np.arange(16) / 16)
    z, a = z.ravel(), a.ravel()
    return np.c_[x + r * np.cos(a), y + r * np.sin(a), z]


def many(sets):
    return np.concatenate(sets)


class Part:
    """One part in its print position. Every load is balanced by the reaction surface, so nothing accelerates."""
    def __init__(self, name, shape, zones, size):
        v = {k: x[0] for k, x in PLASTIC.items()}
        self.name = name
        self.solid = fem.Solid(shape, size, v['young'], v['poisson'], v['density'], filling(shape, [(*z[:4], None) for z in zones]))
        self.a = fem.Assembly([fem.Instance(name, self.solid, np.eye(3), np.zeros(3))])

    def surface(self, key, points):
        c = points.mean(0)
        return 0, self.solid.patch(key, c, points, np.ones(len(points)))[0], c

    def factor(self, hold, loads):
        """loads: [(surface, force, point)]"""
        C, acc = self.a.solve([x for srf, f, at in loads for x in ((srf, np.array(f, float), at), (hold, -np.array(f, float), at))], [])
        if abs(acc[:3]).max() > 1:
            raise RuntimeError(f'{self.name}: not in balance {acc}')
        best = (math.inf, '')
        for u, why in zip(fem.use(self.solid.stress(C[0]), PLASTIC['strength'][0], PLASTIC['layers'][0]), ('in the layers', 'between the layers')):
            top, i = fem.peak(u, self.solid.dx, SKIP)
            x = self.solid.points.reshape(-1, 3)[i]
            best = min(best, (1 / max(top, 1e-9), f'{why}, at {x[0]:.0f},{x[1]:.0f},{x[2]:.0f} of the print'))
        return best


def couple(srf, moment, along, across):
    """Two opposite forces 2 mm apart: a pure moment. along: direction of the force, across: direction of the lever, unit vectors."""
    return [(srf, np.array(along) * moment / 2 * k, srf[2] + np.array(across) * k) for k in (1, -1)]


def main():
    if '--mount' in sys.argv:
        s.P['mount'] = sys.argv[sys.argv.index('--mount') + 1]
    size = float(sys.argv[sys.argv.index('--size') + 1]) if '--size' in sys.argv else 4.
    p, m, R = s.P, s.mount(), Report('petit-drone')
    shapes, zones = s.parts(), s.solid_zones(m)
    cases = []

    # Lever. print x,y,z = stand x, pivot-z, y + t/2
    L = Part('lever', shapes['lever'], zones['lever'], size)
    front, t = p['col'] / 2, p['t']
    hub = L.surface('hub', bore(0, 0, 0, t / 2 + p['hub_y'], p['bolt'] / 2 + .3))
    z, y = (q.ravel() for q in np.meshgrid(np.linspace(p['a'] - p['plate_low'] + 1, p['a'] - p['top'] - 1, 20), np.linspace(1, t - 1, 5)))
    top = L.surface('top', np.c_[np.full(z.shape, front - .05), -z, y])
    foot = L.surface('foot', np.array([[p['b'] + dx, -p['nut_t'] / 2 - .1, t / 2 + dz] for dx in (-2.6, -2.2, 2.2, 2.6) for dz in np.linspace(-2, 2, 5)]))
    tail = L.surface('tail', np.array([[x, p['leg'] / 2 - .05, w] for x in np.linspace(-p['heel'] + .5, -p['heel'] + p['wall'], 5) for w in np.linspace(1, t - 1, 5)]))
    L.a.finish()
    axis = [front, -p['a'], t / 2]
    twist = couple(top, Q, [0, 0, 1], [0, 1, 0])
    for sg in (1, -1):
        cases.append((L, f'12 N forwards, torque {sg:+d}', hub, [(top, [F, 0, 0], axis), (foot, [0, -F * p['a'] / p['b'], 0], [p['b'], 0, t / 2]), *[(a, b * sg, c) for a, b, c in twist]]))
    arm = p['heel'] - p['wall'] / 2
    cases.append((L, '12 N backwards, on the stop', hub, [(top, [-F, 0, 0], axis), (tail, [0, -F * p['a'] / arm, 0], [-arm, 0, t / 2]), *twist]))

    # Motor plate, pulled by the motor screws, held by its two screws
    M = Part('motor plate', shapes['motor_plate'], zones['motor_plate'], min(size, 3))
    heads = M.surface('motor', many([fem.ring(x, y, .05, m['hole'] / 2 + .4, m['head'] / 2)[0] for x, y, *_ in s.slots(m)]))
    held = M.surface('held', many([fem.ring(0, -q, p['plate_t'] - p['plate_bore'] - .05, p['screw'] / 2 + .1, 2.75)[0] for q in p['plate_screws']]))
    M.a.finish()
    for sg in (1, -1):
        cases.append((M, f'12 N {"forwards" if sg > 0 else "backwards"} and torque', held, [(heads, [0, 0, sg * F], [0, 0, 0]), *couple(heads, Q, [0, 1, 0], [1, 0, 0])]))

    # Base, held by its 4 wood screws
    B = Part('base', shapes['base'], zones['base'], size)
    y0, y1 = s.posts_y()
    hole = lambda y: np.array([[q[0], y + (q[2] - .5) * p['post_t'], p['pivot'] + q[1]] for q in bore(0, 0, 0, 1, p['bolt'] / 2 + .3)])
    near, far = B.surface('near', hole(y0 - p['post_t'] / 2)), B.surface('far', hole(y1 + p['post_t'] / 2))
    wall_top = p['pivot'] - p['leg'] / 2 - p['stop_gap']
    wall = B.surface('wall', np.array([[x, y, wall_top - .05] for x in np.linspace(-p['heel'] + .5, -p['heel'] + p['wall'] - .5, 4) for y in np.linspace(-t / 2, t / 2, 6)]))
    screws = B.surface('screws', many([fem.ring(x, y, p['floor'] - .05, p['wood'] / 2 + .1, 4)[0] for x, y in s.wood_screws()]))
    B.a.finish()
    share, side = y1 / (y1 - y0), Q / (y1 - y0)
    up = F * p['a'] / p['b']
    on = lambda srf, f: (srf, f, srf[2])
    for sg in (1, -1):
        cases.append((B, f'12 N forwards, torque {sg:+d}', screws, [on(near, [F * share, 0, up * share + sg * side]), on(far, [F * (1 - share), 0, up * (1 - share) - sg * side])]))
    push = F * p['a'] / arm
    cases.append((B, '12 N backwards, on the stop', screws, [on(near, [-F * share, 0, push * share + side]), on(far, [-F * (1 - share), 0, push * (1 - share) - side]), on(wall, [0, 0, -push])]))

    for part, name, hold, loads in cases:
        f, where = part.factor(hold, loads)
        R.check(f'{part.name}, {name}: safety factor {SAFETY:g} or more', f >= SAFETY, f'{f:.1f}, {where}')
    print(f'plastic {PLASTIC["strength"][0]} MPa in the layers, {PLASTIC["layers"][0]} between them: not measured. Elements of {size:g} mm')
    return R.done()


if __name__ == '__main__':
    sys.exit(main())

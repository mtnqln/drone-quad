"""Hand formulas of the thrust stand: strength, tip-over, air, measuring error. N, mm, MPa unless written. Every assumption is named here."""
import math
import numpy as np
import stand as s

THRUST = 12.                    # N, design load
STRONG, LAYERS = 45., 20.       # MPa, PLA+ in the layers and between them: hypothese, same values as bench/strength/test_strength.py
YOUNG = 2500.                   # MPa, hypothese, same source
INFILL, WALL = .15, 1.32        # share of plastic inside, 3 walls (n3pro_plaplus.ini)
AIR = 1.2                       # kg/m3
FRICTION_BOLT, FRICTION_TABLE = .3, .3      # hypothese: steel on PLA, wood on wood
RPM, MERIT = 9000, .5           # 254 mm propeller at 12 N: hypothese, gives a torque on the high side
SCALE_PLATE = 200.              # mm, square plate under the foot


def induced(thrust, d):
    """Air speed through the disc, m/s: momentum theory."""
    return math.sqrt(thrust / (2 * AIR * math.pi * (d / 2000) ** 2))


def torque():
    """N.mm, reaction of the motor."""
    return THRUST * induced(THRUST, s.P['prop']) / MERIT / (RPM * 2 * math.pi / 60) * 1000


def modulus(width, depth, solid=False, wall=WALL):
    """Section modulus of a printed bar bent along its depth, mm3: solid walls, 15 % inside."""
    inner = 0 if solid else (1 - INFILL) * max(0, width - 2 * wall) * max(0, depth - 2 * wall) ** 3
    return (width * depth ** 3 - inner) / 6 / depth


def strength(m):
    """{case: safety factor} at 12 N with the reaction torque. m: mount of the motor plate."""
    p, F, Q = s.P, THRUST, torque()
    t, out = p['t'], {}
    bend = F * p['a']
    out['lever, foot of the column'] = STRONG / (bend / modulus(t, p['col']) + Q / modulus(p['col'], t))
    out['lever, start of the leg'] = STRONG / (F * p['b'] / modulus(t, p['leg']) + Q / modulus(p['leg'], t))
    # column at the lowest nut slot: full of plastic there (solid zone), minus the slot
    d, cut, x = p['col'], t / 2 + p['nut_r'], p['col'] / 2 - 4 - p['nut_t'] / 2
    area = t * d - cut * p['nut_t']
    c = -cut * p['nut_t'] * x / area
    inertia = t * d ** 3 / 12 + t * d * c ** 2 - cut * p['nut_t'] ** 3 / 12 - cut * p['nut_t'] * (x - c) ** 2
    out['lever, nut slot'] = STRONG / (F * max(p['plate_screws']) * (d / 2 + abs(c)) / inertia)
    y = m['pad'] / 2 + 1
    chord = max(p['plate_w'], 2 * math.sqrt(max(0, s.pad_radius(m) ** 2 - y ** 2)))
    out['motor plate, edge of the motor (stress x 2)'] = STRONG / (2 * (F * y / modulus(chord, m['seat'], True) + Q / modulus(m['seat'], chord, True)))
    out['motor plate, first screw'] = STRONG / (F * p['plate_screws'][0] / modulus(p['plate_w'] - 6.2, p['plate_t'], True))
    # screws of the plate: the lower end of the tongue is the hinge
    low = p['plate_low']
    pull = F * low / (low - p['plate_screws'][0])
    face = p['nut_w'] ** 2 * .866 - math.pi * p['screw'] ** 2 / 4
    out['lever, plastic under the nut'] = STRONG / (pull / face)
    head = math.pi * (2.75 ** 2 - (p['screw'] / 2) ** 2)
    out['motor plate, plastic under the screw head'] = STRONG / (pull / head)
    # pivot: thrust and scale force on one bolt, more on the post near the lever
    y0, y1 = s.posts_y()
    near, side = y1 / (y1 - y0), Q / (y1 - y0)
    post = math.hypot(F, F * p['a'] / p['b']) * near + side
    out['base, bolt in the post'] = STRONG / (post / (p['bolt'] * p['post_t']))
    out['base, foot of one post, between the layers'] = LAYERS / (F * near * (p['pivot'] - p['floor']) / modulus(p['post_t'], p['heel'] + 8)
                                                               + (F * near + side) / (.5 * p['post_t'] * (p['heel'] + 8)))
    # wrong direction, 12 N backwards: the tail stops on the wall
    stop = F * p['a'] / (p['heel'] - p['wall'])
    out['backwards, tail of the lever'] = STRONG / (stop * (p['heel'] - p['wall']) / modulus(t, p['leg']))
    out['backwards, bolt in the post'] = STRONG / (math.hypot(F, stop) * near / (p['bolt'] * p['post_t']))
    out['backwards, post pulled up, between the layers'] = LAYERS / (stop * near / (2 * (p['hub_r'] - p['bolt'] / 2) * p['post_t'] * .5))
    return out


def fixing():
    """Forces to hold, N, for 12 N forwards and backwards. No safety factor here."""
    p, F, h = s.P, THRUST, s.axis_height()
    rear, front = p['wood_x']
    up = F * p['a'] / p['b']                                 # the scale pushes the foot up, so the base wants to rise
    # forwards: the scale takes its part; moments about the rear, then the front screws
    lift = [abs(up * (0 - o) - F * p['pivot']) / (front - rear) for o in (rear, front)]
    back = F * h / (front - p['x0'])                         # backwards: the scale does not help, the base turns about its rear edge
    return dict(screw=max(max(lift) + up, back) / 2, slide=F, back=back)


def board(length=400., width=300., mass=1.4, scale=.4):
    """Safety factors of the board only laid on a table, not clamped: thickness 18 mm, pine."""
    weight = (mass + scale + .15) * 9.81
    return dict(tip=weight * width / 2 / (THRUST * (s.axis_height() + 18)), slide=FRICTION_TABLE * weight / THRUST)


def clamp_force():
    """N for each of the 2 clamps, safety factor 3 against sliding, weight ignored."""
    return 3 * THRUST / FRICTION_TABLE / 2


def upstream(points, thrust, d, centres=((0, 0, 0),)):
    """Air speed (m/s) at points in front of propellers that face +x: discs of sinks, exact on the axis: v (1 - x / sqrt(x2 + R2))."""
    v, R = induced(thrust, d), d / 2
    r, a = (np.arange(24) + .5) / 24 * R, (np.arange(48) + .5) / 48 * 2 * math.pi
    r, a = (q.ravel() for q in np.meshgrid(r, a))
    dA = r * (R / 24) * (2 * math.pi / 48)
    V = np.zeros((len(points), 3))
    for c in centres:
        D = np.asarray(points, float)[:, None] - (np.stack([0 * r, r * np.cos(a), r * np.sin(a)], 1) + c)
        V -= ((2 * v * dA / (4 * math.pi))[None, :, None] * D / np.linalg.norm(D, axis=2)[..., None] ** 3).sum(1)
    return V


def suction(d=None, thrust=THRUST, top=35.):
    """N, lift on the scale plate by the air drawn into the propeller, with its mirror in the table. Bernoulli, upper bound: still air
    under the plate. top: height of the plate, near the highest scale."""
    x0, h, n = s.P['col'] / 2 + 4 + 14.7, s.axis_height(), 40
    g = (np.arange(n) + .5) / n * SCALE_PLATE
    X, Y = (q.ravel() for q in np.meshgrid(s.P['b'] - SCALE_PLATE / 2 + g, g - SCALE_PLATE / 2))
    V = upstream(np.c_[X, Y, 0 * X + top], thrust, d or s.P['prop'], ((x0, 0, h), (x0, 0, -h)))
    return float((.5 * AIR * (V ** 2).sum(1)).sum() * (SCALE_PLATE / n / 1000) ** 2)


def drag(d=None, thrust=THRUST):
    """Share of the thrust lost by the air that hits the column and the motor plate, seen by the lever. Flat bar, coefficient 2, still thick wake."""
    p = s.P
    d = d or p['prop']
    v = induced(thrust, d) * 1.2                             # speed of the air 20 to 30 mm behind the disc
    top, tongue, low = p['a'] - p['top'], p['a'] - p['plate_low'], max(p['a'] - d / 2, p['leg'] / 2)
    part = lambda w, z0, z1: w * max(0, z1 ** 2 - max(z0, low) ** 2) / 2
    return .5 * AIR * v ** 2 * 2 * (part(p['plate_w'], tongue, top) + part(p['t'], 0, min(tongue, top))) * 1e-6 / (thrust * p['a'])


def friction():
    """Share of the thrust lost in the pivot."""
    y0, y1 = s.posts_y()
    return FRICTION_BOLT * s.P['bolt'] / 2 * (math.hypot(THRUST, THRUST) + 2 * torque() / (y1 - y0)) / (THRUST * s.P['a'])


def level(deg=2., low=20.):
    """Error when the lever is not level: the foot, low mm under the pivot, comes closer or further."""
    q = math.radians(deg)
    return abs(1 / (math.cos(q) - low / s.P['b'] * math.sin(q)) - 1)


def error(d, thrust):
    """(lowest, highest) error of the reading, share of the thrust. Sum of the worst cases; random: level, lengths within 1 mm, 2 g."""
    spread = level() + 1 / s.P['a'] + 2 * .00981 / thrust
    return -(drag(d, thrust) + friction() + suction(d, thrust) / thrust + spread), spread + friction()


def sway(mass=80.):
    """Hz, lowest forward and sideways vibration with this mass (g) at the motor. The scale is taken as rigid."""
    p = s.P
    I = lambda w, h: modulus(w, h) * h / 2
    fwd = p['a'] ** 3 / (3 * YOUNG * I(p['t'], p['col'])) + p['a'] ** 2 * p['b'] / (3 * YOUNG * I(p['t'], p['leg']))
    side = p['a'] ** 3 / (3 * YOUNG * I(p['col'], p['t']))
    return tuple(math.sqrt(1000 / k / (mass * 1e-3)) / 2 / math.pi for k in (fwd, side))


if __name__ == '__main__':
    print('torque N.mm', torque()); [print(f'{v:6.1f}  {k}') for k, v in strength(s.mount()).items()]
    print(fixing(), board(), clamp_force()); print('Hz', sway())
    for d, f in ((254, 12), (210, 6), (152, 5), (127, 3)): print(d, f, [round(100 * x, 2) for x in (suction(d, f) / f, drag(d, f), *error(d, f))])
    print('friction', friction(), 'level', level())

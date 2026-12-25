"""Deep adversarial checks: infill peak locations, cubic infill stiffness sensitivity, grand-drone arm beam vs FEM, 2-bolt joint verification, and all motor versions clamping."""
import json, math, os, sys
from pathlib import Path
import numpy as np
import cadquery as cq

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / 'chassis/bench'
sys.path[:0] = [str(BENCH / 'strength'), str(BENCH)]
import fem, test_strength
from common import load_adapter, Report

def test_2bolt_joint():
    print('=== 1. MULTI-BOLT JOINT VERIFICATION (2-part beam with 2 bolts vs monolithic) ===')
    # Cantilever-like free bar 120x20x10 mm: left half (-60..10) overlaps right half (-10..60) with 2 bolts at x=-5 and x=+5!
    # Actually simpler: two 120x20x4 mm plates stacked (bottom z=0..4, top z=4..8) tied at 4 bolts (x=-40,-20,20,40, y=0)
    # Wait: even cleaner: two halves of a 120x24x8 bar split at x=0, joined by TWO rings at (0, -6, 0) and (0, +6, 0) (r=0..4)
    # Subject to pure bending M_y AND pure torsion M_x AND transverse shear!
    # Actually ring() is flat in XY (constant z), so let's stack two bars along Z:
    # Bottom plate: 120 x 20 x 4 (z=0..4), Top plate: 120 x 20 x 4 (z=4..8), tied by 6 rings along x = -50,-30,-10,10,30,50 (r=1..5) at z=4.
    E, NU, RHO = 2500.0, 0.35, 1.24e-3
    L, W, H = 120.0, 20.0, 4.0
    p1 = cq.Workplane('XY').box(L, W, H, centered=(True, True, False))
    s1 = fem.Solid(p1, 5.0, E, NU, RHO)
    a = fem.Assembly([fem.Instance('bot', s1, np.eye(3), np.zeros(3)), fem.Instance('top', s1, np.eye(3), np.array([0., 0., H]))])
    for x in (-45.0, -15.0, 15.0, 45.0):
        pts, area = fem.ring(x, 0.0, H, 1.5, 4.5)
        a.tie(a.surface('bot', pts, area, 'j'), a.surface('top', pts, area, 'j'))
    # Apply F_z = 20 N upward at x=-50 (bot) and x=+50 (bot), balanced by inertia -> pure bending!
    ptsL, wL = fem.ring(-50, 0, 0, 0, 4)
    ptsR, wR = fem.ring(50, 0, 0, 0, 4)
    sL = a.surface('bot', ptsL, wL, 'L')
    sR = a.surface('bot', ptsR, wR, 'R')
    a.finish()
    C, acc = a.solve([(sL, [0, 0, 10.0], [-50, 0, 0]), (sR, [0, 0, 10.0], [50, 0, 0])], [])
    # Check global equilibrium, part-by-part equilibrium, and joint compatibility!
    print(f'acc_z={acc[2]:.2f} vs exact={20.0/(2*s1.mass*1e-6):.2f} (err={(acc[2]/(20.0/(2*s1.mass*1e-6))-1)*100:+.4f}%)')
    for idx, p in enumerate(a.parts):
        res = p.solid.total.T @ C[idx]
        print(f'  Part {p.name} residual: F={np.linalg.norm(res[:3]):.2e} N, M={np.linalg.norm(res[3:]):.2e} N.mm')
    # Check displacement compatibility at every joint!
    # Reconstruct joint forces & rigid motions
    nj, n = len(a.joints), len(a.parts)
    # Check elastic displacement jump u_bot - u_top at joints (must be a single rigid motion of top relative to bot!)
    jumps = []
    for j, (sa, sb) in enumerate(a.joints):
        ua = a.parts[sa[0]].solid.G[6*sa[1]:6*sa[1]+6] @ C[sa[0]]
        ub = a.parts[sb[0]].solid.G[6*sb[1]:6*sb[1]+6] @ C[sb[0]]
        # In drone frame (R=I), ua - ub should equal -total_b @ q_b + total_a @ q_a = rigid(c_j) @ dq
        jumps.append((sa[2], ua - ub))
    # Fit a single rigid motion dq to all 4 joint jumps!
    A_fit = np.vstack([np.block([[np.eye(3), -fem.cross(c)], [np.zeros((3,3)), np.eye(3)]]) for c, _ in jumps])
    b_fit = np.concatenate([u for _, u in jumps])
    dq, *_ = np.linalg.lstsq(A_fit, b_fit, rcond=None)
    compat_err = np.linalg.norm(A_fit @ dq - b_fit) / max(np.linalg.norm(b_fit), 1e-12)
    print(f'  Joint displacement compatibility residual across 4 joints: {compat_err:.2e}')
    # Also check: shear force transferred to top plate!
    # For symmetric bending of two stacked identical plates, top plate carries compression on top, bottom plate tension on bottom -> shear in bolts!
    for j, (sa, sb) in enumerate(a.joints):
        w = C[sa[0]][6*sa[1]:6*sa[1]+6]
        print(f'  Joint {j} at x={sa[2][0]:+5.1f}: Fx={w[0]:+6.2f} N, Fz={w[2]:+6.2f} N, My={w[4]:+6.2f} N.mm')

def check_peaks_and_beam(drone):
    print(f'\n=== 2. PEAK LOCATIONS (SOLID vs INFILL) & BEAM CHECK ({drone}) ===')
    adapter_path = ROOT / f'chassis/{drone}/adapter.py'
    build_dir = ROOT / f'chassis/{drone}/build'
    os.chdir(build_dir)
    os.environ['BENCH_ADAPTER'] = str(adapter_path)
    os.environ['BENCH_DRONE'] = drone
    os.environ['BENCH_VERSION'] = ''
    os.environ.pop('BENCH_RESULT', None)
    R = Report(drone)
    adapter = load_adapter(adapter_path)
    M = test_strength.Model(adapter, R)
    d = M.d
    mods = json.load(open('mods.json'))
    plates = {i: mods.get(str(i), []) for i in adapter.PLATES}
    fills = {n: test_strength.filling(d.parts[n].shape, test_strength.columns_of(d.parts[n].shape, plates)) for n in d.structure['parts']}

    # Check if extra modifiers captured by columns_of() actually touch the part!
    for n in d.structure['parts']:
        cols = test_strength.columns_of(d.parts[n].shape, plates)
        pts = M.a.parts[[p.name for p in M.a.parts].index(n)].solid.points.reshape(-1, 3)
        active = 0
        for a, b, r, h, _ in cols:
            hit = ((np.hypot(pts[:, 0] - a, pts[:, 1] - b) < r) & (pts[:, 2] < h)).sum()
            if hit > 0:
                active += 1
        print(f'  Part {n}: columns_of returned {len(cols)}, of which {active} actually intersect part points')

    # Check if peak stress points in every case are in SOLID (fill=1) or INFILL (fill=0.15)!
    all_cases = test_strength.cases(M, R)
    for cname, (loads, items, _) in all_cases.items():
        worst = (math.inf, None, None, None, None)
        for det, f in loads:
            C, _ = M.a.solve(f, items)
            for c, p in zip(C, M.a.parts):
                u = fem.use(p.solid.stress(c), 45.0, 20.0)
                for v, why in zip(u, ('in-plane', 'between-layers')):
                    top, idx = fem.peak(v, p.solid.dx, 2.0)
                    sf = 1.0 / max(top, 1e-9)
                    if sf < worst[0]:
                        pt_loc = p.solid.points.reshape(-1, 3)[idx]
                        pt_dr = p.R @ pt_loc + p.t
                        fl = float(fills[p.name](pt_loc[None, :])[0])
                        # Also check top 20 points above SKIP
                        s_pt = p.solid.stress(c).reshape(-1, 6)[idx]
                        worst = (sf, p.name, pt_dr, why, (fl, s_pt, float(p.solid.dx.ravel()[idx])))
        sf, pname, pt, why, (fl, s_pt, dx_v) = worst
        tag = 'SOLID' if fl > 0.5 else 'INFILL(15%)'
        print(f'  {cname:36s}: SF={sf:5.2f} {pname:6s} ({pt[0]:+4.0f},{pt[1]:+4.0f},{pt[2]:+3.0f}) {why:14s} [{tag:11s}] dx={dx_v:.2f}mm3 stress=[{s_pt[0]:+.1f},{s_pt[1]:+.1f},{s_pt[2]:+.1f},{s_pt[3]:+.1f},{s_pt[4]:+.1f},{s_pt[5]:+.1f}]')

    # Grand-drone arm root beam check (properly matching arm0 to its own motor!)
    if drone == 'grand-drone':
        import frame as f
        P = f.P
        p0 = M.a.parts[0]  # arm 0 (at 45 deg, motor (+r, +r))
        # Find motor on arm 0
        # Wait: in arm local frame, radial axis IS +X, vertical is -Z (since flipped 180 around X)!
        it, _ = M.load(battery=R.limit('mass.max_battery_mass'), centre=R.limit('modules.center_max_mass'))
        forces_4m = [(p, [0, 0, 12.0], p[2]) for p in M.motors]
        C, acc = M.a.solve(forces_4m, it)
        S0 = p0.solid.stress(C[0]).reshape(-1, 6)
        pts_loc = p0.solid.points.reshape(-1, 3)
        # Check at r = 105 mm (well clear of bolts at 86 and root fillet at 96) and r = 140 mm (mid-arm)
        for r_sec in (105.0, 140.0):
            # Exact beam section at x = r_sec from arm() solid
            slice_box = cq.Workplane('XY', origin=(r_sec - 0.1, -50, -5)).box(0.2, 100, 80, centered=(False, False, False))
            sec = d.parts['arm'].shape.intersect(slice_box)
            bb = sec.val().BoundingBox()
            b = bb.ymax - bb.ymin
            h = bb.zmax - bb.zmin
            wall, skin, low = 1.32, 1.0, 0.15
            bi, hi = max(0, b - 2*wall), max(0, h - 2*skin)
            I_eff = (b * h**3 - (1 - low) * bi * hi**3) / 12.0
            # Outboard mass & CoM beyond r_sec
            out_box = cq.Workplane('XY', origin=(r_sec, -50, -5)).box(200, 100, 80, centered=(False, False, False))
            out_s = d.parts['arm'].shape.intersect(out_box)
            # Compute actual outboard mass using FEM element masses!
            # Better: independent mass from fill_fn on out_s? Use ratio of FEM mass / solid mass * vol
            out_m = out_s.val().Volume() * 1.24e-3 * (p0.solid.mass / (d.parts['arm'].shape.val().Volume() * 1.24e-3))
            out_x = out_s.val().Center().x
            m_mot = (d.masses['motors'][0] + d.masses['propellers'][0]) / 4.0
            M_hand = (12.0 - m_mot * acc[2] * 1e-6) * (P['R'] - r_sec) - (out_m * acc[2] * 1e-6) * (out_x - r_sec)
            sig_hand = M_hand * (h / 2.0) / I_eff
            sel = abs(pts_loc[:, 0] - r_sec) < 3.0
            sig_fem_max = np.abs(S0[sel, 0]).max()
            sig_fem_p95 = np.percentile(np.abs(S0[sel, 0]), 95)
            print(f'  Grand-drone arm beam at r={r_sec:.0f} mm (b={b:.1f}, h={h:.1f}, I_eff={I_eff:.0f}): M={M_hand:.1f} N.mm -> hand sigma_xx={sig_hand:.3f} MPa vs FEM max={sig_fem_max:.3f}, p95={sig_fem_p95:.3f} MPa')

def check_infill_sensitivity():
    print('\n=== 3. INFILL STIFFNESS SENSITIVITY (0.15 E vs 0.05 E on petit-drone & grand-drone arm) ===')
    # Test on petit-drone (fast, ~15s) with low=0.15 vs low=0.05 (realistic cubic lattice shear stiffness)
    os.chdir(ROOT / 'chassis/petit-drone/build')
    os.environ['BENCH_ADAPTER'] = str(ROOT / 'chassis/petit-drone/adapter.py')
    os.environ['BENCH_DRONE'] = 'petit-drone'
    os.environ['BENCH_VERSION'] = ''
    R = Report('petit-drone')
    adapter = load_adapter(ROOT / 'chassis/petit-drone/adapter.py')
    orig_filling = test_strength.filling
    for low_eff in (0.15, 0.05):
        def make_fill(shape, columns, le=low_eff):
            f0 = orig_filling(shape, columns)
            return lambda x: np.where(f0(x) > 0.5, 1.0, le)
        test_strength.filling = make_fill
        M = test_strength.Model(adapter, R)
        cs = test_strength.cases(M, R)
        res = []
        for cn in ('thrust, all motors', '5 g landing on 1 foot', '5 g landing on 1 foot, front module', 'side load on one arm'):
            loads, it, _ = cs[cn]
            sf = min(M.factor(f, it)[0] for _, f in loads)
            res.append(f'{cn}={sf:.2f}')
        print(f'  petit-drone E_infill={low_eff:.2f}*E (mass={M.a.parts[0].solid.mass:.1f} g): ' + ', '.join(res))
    test_strength.filling = orig_filling

def check_motor_versions_clamping():
    print('\n=== 4. EXACT CAD CLAMPING AREA FOR MOTOR VERSIONS ===')
    # Check grand-drone 28xx, petit-drone 25xx, petit-drone 20xx analytically!
    # Motors.yaml:
    # grand-drone 22xx: hole=3.5, head=5.5, screw=3, T=0.12 -> round hole
    # grand-drone 28xx: hole=3.5, head=5.5, screw=3, T=0.12 -> round hole
    # petit-drone 22xx/25xx: hole=3.5, head=5.5, screw=3, T=0.12 -> 2 round + 2 slots (len 1.5 mm)
    # petit-drone 20xx: hole=2.4, head=3.8, screw=2, T=0.05 -> round hole
    for name, d_hole, d_head, d_screw, T, is_slot in [
        ('grand/22xx & 28xx motor', 3.5, 5.5, 3, 0.12, False),
        ('grand arm bolts', 3.6, 7.0, 3, 0.25, False),
        ('petit upper deck', 3.4, 5.5, 3, 0.20, False),
        ('petit/22xx & 25xx motor (slot)', 3.5, 5.5, 3, 0.12, True),
        ('petit/20xx motor (M2)', 2.4, 3.8, 2, 0.05, False),
    ]:
        r_h, r_o = d_hole / 2, d_head / 2
        if not is_slot:
            A_exact = math.pi * (r_o**2 - r_h**2)
        else:
            # Disk radius r_o minus capsule of width d_hole extending to one side by 1.5 mm (worst case: screw at end of slot)
            # Circle of radius r_h + rectangle of width d_hole extending from x=0 to x=1.5 clipped to circle r_o
            # Exact area of circle r_o minus (circle r_h union shifted circle r_h union rect)
            # Numerical integration on 1000x1000 grid:
            g = np.linspace(-r_o, r_o, 1000)
            X, Y = np.meshgrid(g, g)
            in_head = (X**2 + Y**2) <= r_o**2
            in_slot = ((X**2 + Y**2) <= r_h**2) | (((X - 1.5)**2 + Y**2) <= r_h**2) | ((X >= 0) & (X <= 1.5) & (np.abs(Y) <= r_h))
            A_exact = (in_head & ~in_slot).sum() * (2 * r_o / 1000)**2
        # What fem.ring(0,0,0,0,r_o) gives on exact circle/slot:
        pts, w = fem.ring(0, 0, 0, 0, r_o)
        X, Y = pts[:, 0], pts[:, 1]
        if not is_slot:
            in_h = (X**2 + Y**2) <= r_h**2
        else:
            in_h = ((X**2 + Y**2) <= r_h**2) | (((X - 1.5)**2 + Y**2) <= r_h**2) | ((X >= 0) & (X <= 1.5) & (np.abs(Y) <= r_h))
        A_ring = w[~in_h].sum()
        F = T * 1000.0 / (0.2 * d_screw)
        print(f'  {name:32s}: exact={A_exact:5.2f} mm2 (SF={45*A_exact/F:.2f}), ring_on_exact={A_ring:5.2f} mm2 ({(A_ring/A_exact-1)*100:+5.1f}%), F={F:.0f} N')

if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    if mode in ('all', 'joints'):
        test_2bolt_joint()
    if mode in ('all', 'petit'):
        check_peaks_and_beam('petit-drone')
    if mode in ('all', 'grand'):
        check_peaks_and_beam('grand-drone')
    if mode in ('all', 'infill'):
        check_infill_sensitivity()
    if mode in ('all', 'clamp'):
        check_motor_versions_clamping()

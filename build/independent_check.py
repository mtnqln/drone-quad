"""Independent adversarial verification of chassis/bench/strength/ without using fem.py for hand calculations."""
import json, math, os, re, sys
from pathlib import Path
import numpy as np
import cadquery as cq

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / 'chassis/bench'
sys.path[:0] = [str(BENCH / 'strength'), str(BENCH)]
from common import load_adapter, Report

GRAVITY = 9.80665
DENSITY = 1.24e-3  # g/mm3
E_PLA = 2500.0     # MPa
S_IN = 45.0        # MPa
S_LAYER = 20.0     # MPa
TAU_LAYER = 20.0 / math.sqrt(3)
FRICTION = 0.2
SIDE = 0.5

def exact_clamp_area(part_shapes_placed, x, y, z, head_d):
    """Exact B-Rep intersection area of disk (diameter head_d) at z +/- 0.05 mm with placed CAD solids."""
    r = head_d / 2.0
    best = 0.0
    for sgn in (-1, 1):
        # Thin slice disk at z + sgn*0.05 mm
        slab = cq.Workplane('XY', origin=(x, y, z + sgn * 0.05 - 0.01)).circle(r).extrude(0.02)
        area = 0.0
        for q in part_shapes_placed:
            try:
                inter = q.intersect(slab)
                vol = sum(sol.Volume() for sol in inter.solids().vals())
                area = max(area, vol / 0.02)
            except Exception:
                pass
        best = max(best, area)
    return best

def arm_beam_check(drone, d, M_model, R):
    """Independent beam calculation at the root of one arm, compared against FEM."""
    print(f'\n--- ARM BEAM CHECK ({drone}) ---')
    s = d.structure
    thrust = d.loads['motor_thrust'][0]
    g_lim = R.limit('landing.design_load_factor')
    bat = R.limit('mass.max_battery_mass')
    ctr = R.limit('modules.center_max_mass')

    # Independent true total mass (structural printed parts + items, NO double counting)
    m_struct = sum(p.solid.mass for p in M_model.a.parts)
    it, m_reported = M_model.load(battery=bat, centre=ctr)
    m_items = sum(w for _, w, _ in it)
    m_true = m_struct + m_items
    print(f'Masses: struct={m_struct:.2f} g, items={m_items:.2f} g, true_total={m_true:.2f} g, M.load_total={m_reported:.2f} g (diff={m_reported-m_true:+.2f} g)')

    # 4-motor thrust: independent hand calc of arm root moment and shear
    # Total upward thrust = 4 * thrust. Acceleration a_z = 4*thrust / (m_true * 1e-3) [m/s2] = 4*thrust / (m_true * 1e-6) [mm/s2]
    a_z_true = 4 * thrust / (m_true * 1e-6)  # mm/s2
    # Mass outboard of root on one arm: motor + prop (+ guard if petit-drone) + arm mass outboard of root
    m_mot_each = (d.masses['motors'][0] + d.masses['propellers'][0]) / 4.0
    m_guard_each = 0.0
    if 'guard' in d.parts:
        m_guard_each = d.parts['guard'].placed[0].val().Volume() * DENSITY

    # Extract arm cross section at root (just outboard of bolts/plate)
    if drone == 'grand-drone':
        import frame as f
        P = f.P
        r_root = 96.0       # just outboard of outer bolt (bolt_r=86, pad/land_r=94)
        r_motor = P['R']    # 220 mm
        r_foot = P['foot_x'] # 189 mm
        b = 2 * P['hw_root'] # 34 mm
        h = P['arm_h']       # 36 mm
        wall, skin, low = 1.32, 1.0, 0.15
        # Effective I_yy of hollow-core rectangular beam: outer b x h solid, inner (b-2*wall) x (h-2*skin) at 15%
        bi, hi = b - 2 * wall, h - 2 * skin
        I_solid = b * h**3 / 12.0
        I_infill = I_solid - (1 - low) * bi * hi**3 / 12.0
        I_zz_infill = (h * b**3 - (1 - low) * hi * bi**3) / 12.0
        # Shear Q/(I*t_eff) at neutral axis for rectangular beam with 2 side walls of thickness wall + 15% core
        Q_na = (b * (h/2)**2 / 2.0) - (1 - low) * (bi * (hi/2)**2 / 2.0)
        t_eff_shear = 2 * wall + low * bi
        # Outboard arm mass (r > 96): estimate from CAD solid slice
        arm_shape = d.parts['arm'].shape
        cut_box = cq.Workplane('XY', origin=(r_root, -50, -5)).box(200, 100, 80, centered=(False, False, False))
        out_vol = arm_shape.intersect(cut_box).val().Volume()
        out_mass = out_vol * DENSITY * (M_model.a.parts[0].solid.mass / (arm_shape.val().Volume() * DENSITY))
        out_cog_r = arm_shape.intersect(cut_box).val().Center().x
    else:
        import frame as f
        P = f.P
        r_root = P['root_x'] # 62 mm (where arm meets plate/cross)
        r_motor = P['R']     # 130 mm
        r_foot = P['foot_x'] # 101 mm
        b = 2 * P['hw_root'] # 20 mm
        h = P['arm_h']       # 14 mm
        wall, skin, low = 1.32, 1.0, 0.15
        bi, hi = b - 2 * wall, h - 2 * skin
        I_solid = b * h**3 / 12.0
        I_infill = I_solid - (1 - low) * bi * hi**3 / 12.0
        I_zz_infill = (h * b**3 - (1 - low) * hi * bi**3) / 12.0
        Q_na = (b * (h/2)**2 / 2.0) - (1 - low) * (bi * (hi/2)**2 / 2.0)
        t_eff_shear = 2 * wall + low * bi
        # Rough outboard arm mass
        arm_s = f.bras()
        cut_box = cq.Workplane('XY', origin=(r_root, -50, -5)).box(120, 100, 70, centered=(False, False, False))
        out_vol = arm_s.intersect(cut_box).val().Volume()
        body_fill_ratio = M_model.a.parts[0].solid.mass / (d.parts['body'].shape.val().Volume() * DENSITY)
        out_mass = out_vol * DENSITY * body_fill_ratio
        out_cog_r = arm_s.intersect(cut_box).val().Center().x

    L_mot = r_motor - r_root
    L_arm = out_cog_r - r_root
    # Thrust 4 motors: upward force at motor = 12 N, downward inertia of motor+prop+guard and outboard arm
    F_in_mot = (m_mot_each + m_guard_each) * a_z_true * 1e-6
    F_in_arm = out_mass * a_z_true * 1e-6
    V_thrust = thrust - F_in_mot - F_in_arm
    M_thrust = (thrust - F_in_mot) * L_mot - F_in_arm * L_arm
    sigma_bend_thrust = M_thrust * (h / 2.0) / I_infill
    tau_shear_thrust = V_thrust * Q_na / (I_infill * t_eff_shear)
    sf_bend_thrust = S_IN / sigma_bend_thrust
    sf_shear_thrust = TAU_LAYER / tau_shear_thrust
    print(f'Arm root at r={r_root} mm: b={b}, h={h}, I_infill={I_infill:.1f} mm4, t_eff_shear={t_eff_shear:.2f} mm')
    print(f'4-motor thrust (12 N): V={V_thrust:.2f} N, M={M_thrust:.1f} N.mm -> sigma_xx={sigma_bend_thrust:.2f} MPa (SF_in={sf_bend_thrust:.2f}), tau_xz={tau_shear_thrust:.2f} MPa (SF_layer={sf_shear_thrust:.2f})')

    # Side load on one arm: F_side = SIDE * 5 * m_true * g * 1e-3
    F_side = SIDE * g_lim * m_true * 1e-3 * GRAVITY
    # Approximate horizontal inertia of tip (small relative to F_side, ~10%)
    M_side = F_side * L_mot * 0.85  # rough with inertia
    sigma_side = M_side * (b / 2.0) / I_zz_infill
    print(f'Side load ({F_side:.1f} N at tip): M_est={M_side:.0f} N.mm -> sigma_xx~{sigma_side:.2f} MPa (SF_in~{S_IN/sigma_side:.2f})')

    # Compare FEM stress at r_root slice for 4-motor thrust!
    forces_4m = [(p, [0, 0, thrust], p[2]) for p in M_model.motors]
    C, acc = M_model.a.solve(forces_4m, it)
    print(f'FEM 4-motor acc_z={acc[2]:.1f} mm/s2 vs hand={a_z_true:.1f} mm/s2 (err={(acc[2]/a_z_true-1)*100:+.3f}%)')
    # Extract FEM stresses on arm 0 near r_root (+/- 4 mm)
    p0 = M_model.a.parts[0]
    S0 = p0.solid.stress(C[0]).reshape(-1, 6)
    pts_drone = p0.solid.points.reshape(-1, 3) @ p0.R.T + p0.t
    # Arm 0 direction in drone XY
    mx, my = s['motors'][0][:2]
    ux, uy = mx / math.hypot(mx, my), my / math.hypot(mx, my)
    rad = pts_drone[:, 0] * ux + pts_drone[:, 1] * uy
    lat = -pts_drone[:, 0] * uy + pts_drone[:, 1] * ux
    sel = (abs(rad - r_root) < 4.0) & (abs(lat) < b / 2 + 1.0)
    if sel.any():
        # Transform stress tensor to radial axis (for grand-drone arm local X IS radial! For petit-drone body, arm is at 45 deg!)
        s_sel = S0[sel]
        if drone == 'grand-drone':
            sig_rr = s_sel[:, 0]
            tau_rz = s_sel[:, 5]
        else:
            # In petit-drone body print frame, arm 0 is at +/- 45 deg in XY
            # Check angle in print frame
            pts_loc = p0.solid.points.reshape(-1, 3)[sel]
            ang = math.atan2(pts_loc[:, 1].mean(), pts_loc[:, 0].mean())
            ca, sa = math.cos(ang), math.sin(ang)
            sig_rr = ca**2 * s_sel[:, 0] + sa**2 * s_sel[:, 1] + 2 * ca * sa * s_sel[:, 3]
            tau_rz = ca * s_sel[:, 5] + sa * s_sel[:, 4]
        print(f'FEM at r={r_root}+/-4 mm ({sel.sum()} pts): max |sigma_rr|={abs(sig_rr).max():.2f} MPa (95%={np.percentile(abs(sig_rr),95):.2f}), max |tau_rz|={abs(tau_rz).max():.2f} MPa')

def check_drone(drone):
    print('=' * 72)
    print(f'INDEPENDENT CHECK: {drone}')
    print('=' * 72)
    adapter_path = ROOT / f'chassis/{drone}/adapter.py'
    build_dir = ROOT / f'chassis/{drone}/build'
    os.chdir(build_dir)
    os.environ['BENCH_ADAPTER'] = str(adapter_path)
    os.environ['BENCH_DRONE'] = drone
    os.environ['BENCH_VERSION'] = ''
    os.environ.pop('BENCH_RESULT', None)

    import fem, test_strength
    R = Report(drone)
    adapter = load_adapter(adapter_path)
    M = test_strength.Model(adapter, R)
    d = M.d

    # 1. MASS & CENTRE OF MASS CHECK vs test_mass.py (gcode)
    print('\n--- 1. MASS & CENTRE OF MASS ---')
    gcode_mass = 0.0
    for i, n in adapter.PLATES.items():
        if n:
            g = re.search(r'^; total filament used \[g\] = ([\d.]+)', (build_dir / f'plateau_{i}.gcode').read_text(), re.M)
            gcode_mass += float(g[1]) * n
    m_struct = sum(p.solid.mass for p in M.a.parts)
    m_nonstruct_printed = sum(q.val().Volume() * DENSITY for n, part in d.parts.items() if n not in d.structure['parts'] for q in part.placed)
    print(f'Printed struct (FEM): {m_struct:.2f} g')
    print(f'Printed non-struct (CAD solid vol*rho): {m_nonstruct_printed:.2f} g')
    print(f'M.printed: {M.printed:.2f} g (sum={m_struct + m_nonstruct_printed:.2f} g)')
    print(f'Gcode total (incl brim): {gcode_mass:.2f} g')

    full = dict(battery=R.limit('mass.max_battery_mass'), centre=R.limit('modules.center_max_mass'))
    front = dict(battery=full['battery'], centre=d.structure['centre_with_front'], front=R.limit('modules.front_max_mass'))
    for label, cfg in [('full', full), ('front', front)]:
        it, m_load = M.load(**cfg)
        m_items = sum(w for _, w, _ in it)
        m_true = m_struct + m_items
        # CoM independent calculation
        com_num = sum(p.solid.mass * (p.R @ p.solid.centre + p.t) for p in M.a.parts) + sum(w * c for _, w, c in it)
        com = com_num / m_true
        print(f'Config {label}: m_true={m_true:.2f} g, M.load()={m_load:.2f} g, ERROR={m_load-m_true:+.2f} g ({(m_load/m_true-1)*100:+.2f}%), CoM=({com[0]:.1f}, {com[1]:.1f}, {com[2]:.1f}) mm')

    # Compare against test_mass.py total mass
    tm_total = sum(v[0] for v in d.masses.values()) + gcode_mass + full['battery'] + full['centre']
    it_full, m_load_full = M.load(**full)
    m_true_full = m_struct + sum(w for _, w, _ in it_full)
    print(f'test_mass.py total (gcode w/ brim): {tm_total:.2f} g vs strength true: {m_true_full:.2f} g (diff={m_true_full-tm_total:+.2f} g) vs M.load: {m_load_full:.2f} g')

    # 2. FORCE & MOMENT EQUILIBRIUM OF EVERY LOAD CASE (INDEPENDENT)
    print('\n--- 2. FORCE & MOMENT EQUILIBRIUM + ACTUAL LOAD FACTOR ---')
    all_cases = test_strength.cases(M, R)
    for cname, (loads, items, m_rep) in all_cases.items():
        m_true = m_struct + sum(w for _, w, _ in items)
        com = (sum(p.solid.mass * (p.R @ p.solid.centre + p.t) for p in M.a.parts) + sum(w * c for _, w, c in items)) / m_true
        max_f_err = 0.0
        max_m_err = 0.0
        az_vals = []
        for detail, forces in loads:
            C, acc = M.a.solve(forces, items)
            # Independent check: sum external forces + sum inertia forces = 0
            F_ext = sum(np.asarray(f, float) for _, f, _ in forces)
            M_ext = sum(np.cross(np.asarray(at, float), np.asarray(f, float)) for _, f, at in forces)
            # Inertia of parts + items from acc:
            F_in = np.zeros(3)
            M_in = np.zeros(3)
            for p in M.a.parts:
                # Transform part moments back to drone frame
                w_part = -(p.A.T @ p.solid.moments @ (p.A @ acc))
                F_in += w_part[:3]
                M_in += w_part[3:]
            for _, w, c in items:
                a_c = acc[:3] + np.cross(acc[3:], c)
                f_i = -w * a_c * 1e-6
                F_in += f_i
                M_in += np.cross(c, f_i)
            max_f_err = max(max_f_err, np.linalg.norm(F_ext + F_in))
            max_m_err = max(max_m_err, np.linalg.norm(M_ext + M_in))
            a_com = acc[:3] + np.cross(acc[3:], com)
            az_vals.append(a_com[2] / (GRAVITY * 1000.0))
        print(f'  {cname:36s}: max|dF|={max_f_err:.2e} N, max|dM|={max_m_err:.2e} N.mm, a_CoM_z={min(az_vals):.3f}..{max(az_vals):.3f} g')

    # 3. ARM BEAM CHECK
    arm_beam_check(drone, d, M, R)

    # 4. GLUED JOINTS CHECK (grand-drone)
    if M.a.joints:
        print('\n--- 4. GLUED JOINTS FORCES vs BOLT PRELOAD ---')
        # Re-solve joints directly on worst landing case and inspect forces
        T_bolt = R.limit('assembly.frame_screw_torque')
        F_clamp = T_bolt * 1000.0 / (FRICTION * 3.0)
        print(f'Bolt clamping force at T={T_bolt} N.m (K=0.2, d=3): F_clamp = {F_clamp:.1f} N; friction slip (mu=0.2) = {0.2*F_clamp:.1f} N')
        for cname in ['5 g landing on 2 feet', '5 g landing on 1 foot', '5 g landing on 1 foot, front module', 'side load on one arm']:
            loads, items, _ = all_cases[cname]
            max_fz_tens = 0.0
            max_fxy = 0.0
            max_m_bend = 0.0
            for detail, forces in loads:
                C, acc = M.a.solve(forces, items)
                # Joint wrench on side a of each joint: read directly from C of plate (side a)
                for j, (sa, sb) in enumerate(M.a.joints):
                    # sa is (inst, load_idx, centre); load_idx is unique on bottom/top!
                    p_a = M.a.parts[sa[0]]
                    w_loc = C[sa[0]][6*sa[1]:6*sa[1]+6]
                    w_dr = np.r_[p_a.R @ w_loc[:3], p_a.R @ w_loc[3:]]
                    # Bottom plate is at z=4 (arm above), so Fz > 0 on bottom pulls plate UP into arm (tension in bolt!)
                    # Top plate is at z=40 (arm below), so Fz < 0 on top pulls plate DOWN into arm (tension in bolt!)
                    fz_tens = w_dr[2] if p_a.name == 'bottom' else -w_dr[2]
                    fxy = math.hypot(w_dr[0], w_dr[1])
                    mb = math.hypot(w_dr[3], w_dr[4])
                    max_fz_tens = max(max_fz_tens, fz_tens)
                    max_fxy = max(max_fxy, fxy)
                    max_m_bend = max(max_m_bend, mb)
            print(f'  {cname:36s}: max bolt tension={max_fz_tens:6.1f} N ({max_fz_tens/F_clamp*100:4.1f}% F_clamp), max shear={max_fxy:6.1f} N ({max_fxy/(0.2*F_clamp)*100:5.1f}% slip), max bend M={max_m_bend:5.1f} N.mm')

    # 5. CLAMPING CONTACT AREA: EXACT CAD vs test_strength.py
    print('\n--- 5. CLAMPING CONTACT AREA: EXACT CAD vs FEM RING ---')
    for c in d.structure['clamps']:
        T = min(R.limit(c['limit']), c.get('torque', math.inf))
        force = T * 1000.0 / (FRICTION * c['screw'])
        fem_areas = []
        cad_areas = []
        placed = d.parts[c['part']].placed
        for x, y in c['at']:
            pts, w = fem.ring(x, y, c['z'], 0, c['head']/2)
            area_f = 0.0
            for p in M.a.parts:
                if p.name == c['part']:
                    area_f = max(area_f, *(w[p.solid.locate(p.local(pts + [0, 0, s * 0.05]))[0] >= 0].sum() for s in (-1, 1)))
            fem_areas.append(area_f)
            cad_areas.append(exact_clamp_area(placed, x, y, c['z'], c['head']))
        wf, wc = min(fem_areas), min(cad_areas)
        sf_f, sf_c = S_IN * wf / force, S_IN * wc / force
        print(f'  {c["name"]:32s}: FEM worst={wf:5.2f} mm2 (SF={sf_f:.2f}) | EXACT CAD worst={wc:5.2f} mm2 (SF={sf_c:.2f}) | err={(wf/wc-1)*100:+.1f}% (range CAD {min(cad_areas):.2f}..{max(cad_areas):.2f}, FEM {min(fem_areas):.2f}..{max(fem_areas):.2f})')

    # 6. SKIP & INFILL STRESS DIAGNOSTICS
    print('\n--- 6. SKIP SENSITIVITY & PEAK LOCATION (INFILL vs SOLID) ---')
    for p in M.a.parts[:1]:
        dx_all = p.solid.dx.ravel()
        print(f'Part {p.name} Gauss pt vol dx: min={dx_all.min():.4f}, median={np.median(dx_all):.3f}, p90={np.percentile(dx_all,90):.3f}, max={dx_all.max():.3f} mm3 (fraction > 2mm3: {(dx_all>2).mean()*100:.1f}%)')
    for cname in ['thrust, all motors', '5 g landing on 2 feet', '5 g landing on 1 foot', '5 g landing on 1 foot, front module', 'side load on one arm']:
        loads, items, _ = all_cases[cname]
        # Find worst load under default SKIP=2
        worst_f, worst_load, worst_detail = math.inf, None, ''
        for det, f in loads:
            sf, where = M.factor(f, items)
            if sf < worst_f:
                worst_f, worst_load, worst_detail = sf, f, det
        C, _ = M.a.solve(worst_load, items)
        sfs = {}
        for sk in (0.0, 0.5, 1.0, 2.0, 4.0):
            best = math.inf
            for c, p in zip(C, M.a.parts):
                for v in fem.use(p.solid.stress(c), S_IN, S_LAYER):
                    top, _ = fem.peak(v, p.solid.dx, sk)
                    best = min(best, 1.0 / max(top, 1e-9))
            sfs[sk] = best
        # Also check whole-drone SKIP=2 vs per-part SKIP=2
        all_v0 = np.concatenate([fem.use(p.solid.stress(c), S_IN, S_LAYER)[0].ravel() for c, p in zip(C, M.a.parts)])
        all_v1 = np.concatenate([fem.use(p.solid.stress(c), S_IN, S_LAYER)[1].ravel() for c, p in zip(C, M.a.parts)])
        all_dx = np.concatenate([p.solid.dx.ravel() for p in M.a.parts])
        sf_global = min(1.0 / max(fem.peak(all_v0, all_dx, 2.0)[0], 1e-9), 1.0 / max(fem.peak(all_v1, all_dx, 2.0)[0], 1e-9))
        print(f'  {cname:36s}: SKIP 0={sfs[0]:.2f}, 0.5={sfs[0.5]:.2f}, 1={sfs[1]:.2f}, 2={sfs[2]:.2f}, 4={sfs[4]:.2f} | global_SKIP2={sf_global:.2f}')

    # 7. COLUMNS_OF CHECK: verify all intended modifiers on the plate are captured
    print('\n--- 7. SOLID MODIFIERS (columns_of) CHECK ---')
    mods = json.load(open('mods.json'))
    plates = {i: mods.get(str(i), []) for i in adapter.PLATES}
    for n in d.structure['parts']:
        cols = test_strength.columns_of(d.parts[n].shape, plates)
        print(f'  Part {n}: captured {len(cols)} modifiers (plate 1 has {len(plates.get(1,[]))} total)')

if __name__ == '__main__':
    drones = sys.argv[1:] or ['petit-drone', 'grand-drone']
    for dr in drones:
        check_drone(dr)

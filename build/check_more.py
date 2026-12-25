"""Check: (1) surface patch point coverage & conditioning, (2) infill stiffness separated from mass (0.15 vs 0.075 vs 0.05) and where peaks go, (3) motor version adapters."""
import json, math, os, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / 'chassis/bench'
sys.path[:0] = [str(BENCH / 'strength'), str(BENCH)]
import fem, test_strength
from common import load_adapter, Report

def check_surfaces_and_infill(drone):
    print(f'\n================ {drone} ================')
    adapter_path = ROOT / f'chassis/{drone}/adapter.py'
    build_dir = ROOT / f'chassis/{drone}/build'
    os.chdir(build_dir)
    os.environ['BENCH_ADAPTER'] = str(adapter_path)
    os.environ['BENCH_DRONE'] = drone
    os.environ['BENCH_VERSION'] = ''
    os.environ.pop('BENCH_RESULT', None)

    R = Report(drone)
    adapter = load_adapter(adapter_path)
    d = adapter.design()
    s = d.structure

    # Instrument patch() to see hit counts and R^T W R condition number!
    orig_patch = fem.Solid.patch
    stats = []
    def spy_patch(self, key, c, points, area):
        if key not in self.keys:
            e, L = self.locate(points)
            ok = e >= 0
            p_ok, w_ok = points[ok], area[ok]
            Rm = fem.rigid(p_ok - c).reshape(-1, 3, 6)
            sm = np.einsum('p,pik->pik', w_ok, Rm)
            G = np.einsum('pik,pil->kl', Rm, sm)
            cond = np.linalg.cond(G)
            stats.append((key, int(ok.sum()), len(points), cond))
        return orig_patch(self, key, c, points, area)
    fem.Solid.patch = spy_patch
    M = test_strength.Model(adapter, R)
    fem.Solid.patch = orig_patch

    print('Surface patch stats (key, ok/total, cond(R^T W R)):')
    for k, ok_n, tot_n, cond in stats:
        flag = '  <-- LOW COVERAGE!' if ok_n < 0.5 * tot_n else ''
        flag2 = '  <-- HIGH COND!' if cond > 1e5 else ''
        print(f'  {str(k):42s}: {ok_n:3d}/{tot_n:3d} ({ok_n/tot_n*100:5.1f}%) cond={cond:.1e}{flag}{flag2}')

    # Print all items (mass and CoM)
    print('\nItems in M.items:')
    for surf, w, c in M.items:
        print(f'  part={M.a.parts[surf[0]].name:6s} surf_c={np.round(surf[2],1)} mass={w:6.2f} g, CoM={np.round(c,1)}')

    # Check peak stress locations when infill stiffness is reduced to Hashin-Shtrikman / cubic lattice value (0.075 E and 0.05 E)
    # while KEEPING mass at 0.15!
    print('\nInfill stiffness sensitivity (FIXED mass at 0.15, varying ONLY stiffness E_infill/E):')
    mods = json.load(open('mods.json'))
    plates = {i: mods.get(str(i), []) for i in adapter.PLATES}
    fills = {n: test_strength.filling(d.parts[n].shape, test_strength.columns_of(d.parts[n].shape, plates)) for n in s['parts']}
    for e_ratio in (0.15, 0.075, 0.05):
        # Monkeypatch Solid.__init__ locally? Easier: scale only stiffness dx before _factor, restore mass dx after!
        orig_factor = fem.Solid._factor
        # Actually Solid.__init__ computes self.dx from fill, calls _factor(), then computes mass from self.dx!
        # So we can pass fill_stiff to Solid, or compute exact separately:
        # Let's just create a tiny wrapper on Solid._factor that uses e_ratio while __init__ uses 0.15!
        def run_with_eratio(er):
            # Temporarily patch filling so we build solids with er for stiffness, 0.15 for mass!
            # Wait: easiest is to compute dx_mass in a subclass or patch Solid._factor!
            orig_init = fem.Solid.__init__
            def patched_init(self_s, shape, size, young, poisson, density, fill=None):
                if fill is None or abs(er - 0.15) < 1e-9:
                    return orig_init(self_s, shape, size, young, poisson, density, fill)
                # Run with stiff_fill for _factor, but restore mass/centre/moments/inertia from mass_fill!
                # Even simpler: call orig_init with mass_fill? No, _factor runs inside orig_init.
                # Replace _factor temporarily to swap self.dx!
                stiff_fill = lambda x: np.where(fill(x) > 0.5, 1.0, er)
                at, w = fem.points(fem.SPLIT)
                N = fem.shapes(at)
                def custom_factor(ss):
                    dx_mass = ss.dx.copy()
                    for e in ss.chunks():
                        x = np.einsum('pc,eci->epi', at, ss.corner[e])
                        ss.dx[e] = (stiff_fill(x.reshape(-1, 3)).reshape(x.shape[:2]) * w) @ N * ss.volume[e][:, None]
                    orig_factor(ss)
                    ss.dx = dx_mass
                fem.Solid._factor = custom_factor
                try:
                    orig_init(self_s, shape, size, young, poisson, density, fill)
                finally:
                    fem.Solid._factor = orig_factor
            fem.Solid.__init__ = patched_init
            try:
                M2 = test_strength.Model(adapter, R)
            finally:
                fem.Solid.__init__ = orig_init
            cs = test_strength.cases(M2, R)
            print(f'  E_infill={er:.3f}*E (printed={M2.printed:.1f} g):')
            for cn in ('thrust, all motors', '5 g landing on 2 feet', '5 g landing on 1 foot', '5 g landing on 1 foot, front module', 'side load on one arm'):
                loads, it, _ = cs[cn]
                worst = (math.inf, '', '')
                for det, f in loads:
                    C, _ = M2.a.solve(f, it)
                    for c, p in zip(C, M2.a.parts):
                        for v, why in zip(fem.use(p.solid.stress(c), 45.0, 20.0), ('in', 'lay')):
                            top, idx = fem.peak(v, p.solid.dx, 2.0)
                            sf = 1.0 / max(top, 1e-9)
                            if sf < worst[0]:
                                pt_loc = p.solid.points.reshape(-1, 3)[idx]
                                fl = float(fills[p.name](pt_loc[None, :])[0])
                                worst = (sf, f'{p.name}({why},{"SOL" if fl>0.5 else "INF"})', det)
                print(f'    {cn:36s}: SF={worst[0]:5.2f} {worst[1]}')
        run_with_eratio(e_ratio)

if __name__ == '__main__':
    check_surfaces_and_infill(sys.argv[1])

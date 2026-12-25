"""Independent checks of fem.py internals: P2 basis order, quadrature, rotational inertia, filling() geometry, infill shear."""
import math, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / 'chassis/bench'
sys.path[:0] = [str(BENCH / 'strength'), str(BENCH)]
import fem, skfem, cadquery as cq, test_strength

print('=== 1. CHECK P2 BASIS ORDER & QUADRATURE AGAINST SKFEM ===')
m = skfem.MeshTet(np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1.]]).T, np.array([[0,1,2,3]]).T)
b = skfem.Basis(m, skfem.ElementTetP2(), intorder=2)
locs = b.doflocs.T[b.element_dofs[:, 0]]
expected_at = np.r_[np.eye(4), [(np.eye(4)[i] + np.eye(4)[j]) / 2 for i, j in fem.PAIR]]
# Map barycentric expected_at to xyz of reference tet
V_ref = np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1.]])
fem_locs = expected_at @ V_ref
err_nodes = np.abs(locs - fem_locs).max()
print(f'P2 node ordering max diff vs skfem: {err_nodes:.2e}')
# Check shapes(L) Kronecker delta at P2 nodes
S_at = fem.shapes(expected_at)
print(f'shapes(P2_nodes) - I max err: {np.abs(S_at - np.eye(10)).max():.2e}')
# Check slopes(L) via finite difference
rng = np.random.default_rng(0)
L_test = rng.dirichlet([1,1,1,1], size=20)
d_ana = fem.slopes(L_test)
eps = 1e-7
d_num = np.zeros_like(d_ana)
for c in range(4):
    Lp = L_test.copy(); Lp[:, c] += eps
    Lm = L_test.copy(); Lm[:, c] -= eps
    d_num[:, :, c] = (fem.shapes(Lp) - fem.shapes(Lm)) / (2 * eps)
print(f'slopes(L) max diff vs finite diff: {np.abs(d_ana - d_num).max():.2e}')
# Check quadrature weights sum and polynomial exactness up to degree 2
for sp in (0, 1, 2):
    L, w = fem.points(sp)
    # Exact int_tet L0^a L1^b L2^c L3^d dV / V = 6 * a! b! c! d! / (a+b+c+d+3)!
    errs = []
    for deg in ((0,0,0,0), (1,0,0,0), (2,0,0,0), (1,1,0,0)):
        num = np.sum(w * np.prod([L[:, i]**p for i, p in enumerate(deg)], axis=0))
        ex = 6 * math.prod(math.factorial(p) for p in deg) / math.factorial(sum(deg) + 3)
        errs.append(abs(num - ex))
    print(f'points(split={sp}): n={len(w)}, sum(w)={w.sum():.10f}, max deg<=2 err={max(errs):.2e}')

print('\n=== 2. CHECK ROTATIONAL INERTIA CONSISTENCY ON SPINNING BAR ===')
# Free bar of length L=120, W=12, H=8 along X, loaded by pure moment M_y=1000 N.mm at center (x=0)!
# Analytical angular acceleration: alpha_y = M_y / I_yy_mass, where I_yy_mass = m * (L^2 + H^2) / 12
L, W, H = 120.0, 12.0, 8.0
E, NU, RHO = 2500.0, 0.35, 1.24e-3
bar = cq.Workplane('XY').box(L, W, H)
s = fem.Solid(bar, 4.0, E, NU, RHO)
m_exact = L * W * H * RHO
Iyy_exact = m_exact * (L**2 + H**2) / 12.0 * 1e-6  # N.mm / (rad/s2)
Iyy_fem = s.moments[4, 4]
print(f'Bar mass: exact={m_exact:.4f} g, fem={s.mass:.4f} g (err={(s.mass/m_exact-1)*100:+.4f}%)')
print(f'Bar Iyy:  exact={Iyy_exact:.6e}, fem={Iyy_fem:.6e} (err={(Iyy_fem/Iyy_exact-1)*100:+.4f}%)')
# Apply F_z = 10 N at x = +L/2 (tip) of free bar!
# Both linear acc a_z and angular acc alpha_y are excited!
# Exact analytical shear and bending moment at x (with x in [-L/2, L/2]):
# a_z = F/m, alpha_y = -(F * L/2) / Iyy_mass  (Wait: torque about y is r x F = (L/2,0,0) x (0,0,F) = (0, -F*L/2, 0)!)
# Linear z-acceleration at x: a(x) = a_z - alpha_y * x = (F/m) * (1 + 6 * x / L)  (neglecting H^2/L^2)
# Exact bending moment at x=0: integrate from x=-L/2 to 0 of rho*A*a(u)*(0 - u) du
# = (F/L) * int_{-L/2}^0 (1 + 6u/L)*(-u) du = (F/L) * [ -u^2/2 - 2u^3/L ]_{-L/2}^0
# = (F/L) * ( L^2/8 - 2*L^3/(8*L) ) = (F/L) * (-L^2/8) = -F*L/8! Wait: check from +L/2 side!
# From +L/2 side: M(0) = F*(L/2) - int_0^{L/2} (F/L)*(1 + 6u/L)*u du = F*L/2 - (F/L)*(L^2/8 + 2*L^2/8) = F*L/2 - 3*F*L/8 = +F*L/8!
# Check sign! Exact M(0) = F*L/8 (exact including H^2: F*L/2 - F*L/8 - (F*L/2)/(L^2+H^2)*L^2/2? Let's compute exact with H^2!)
F_tip = 10.0
a_z_ex = F_tip / (m_exact * 1e-6)
alpha_y_ex = -(F_tip * (L / 2.0)) / Iyy_exact  # negative y rotation (lifts +x end up!)
# Moment at x=0 from left half [-L/2, 0]: inertia force per length is -rho*W*H*(a_z_ex - alpha_y_ex*u)*1e-6
# Wait: (0, alpha_y, 0) x (u, 0, 0) = (0, 0, -alpha_y * u)! So a_z(u) = a_z_ex - alpha_y_ex * u!
# Since alpha_y_ex < 0, at u > 0 a_z(u) > a_z_ex (positive end accelerates more up!). Correct!
# Moment at x=0: int_{-L/2}^0 (-u) * [ - (m_exact/L)*1e-6 * (a_z_ex - alpha_y_ex * u) ] du
# Plus rotary inertia of left half: - int_{-L/2}^0 (m_exact/L)*(H^2/12)*1e-6 * alpha_y_ex du (tiny)
M0_exact = (m_exact / L) * 1e-6 * (a_z_ex * (L**2 / 8.0) + alpha_y_ex * (L**3 / 24.0))  # wait check sign
# Better: from right half [0, L/2]: M(0) = F_tip*(L/2) - int_0^{L/2} u * (m_exact/L)*1e-6 * (a_z_ex - alpha_y_ex*u) du
M0_exact = F_tip * (L / 2.0) - (m_exact / L) * 1e-6 * (a_z_ex * (L**2 / 8.0) - alpha_y_ex * (L**3 / 24.0))
I_beam = W * H**3 / 12.0
sig_max_exact = M0_exact * (H / 2.0) / I_beam

a = fem.Assembly([fem.Instance('bar', s, np.eye(3), np.zeros(3))])
y, z = ((np.arange(n) + 0.5) / n * sz - sz / 2 for n, sz in ((12, W), (8, H)))
y, z = (v.ravel() for v in np.meshgrid(y, z))
p_end = np.c_[np.full(len(y), L/2 - 1e-3), y, z]
w_end = np.full(len(y), W * H / len(y))
surf_end = (0, s.patch(('tip',), np.array([L/2, 0., 0.]), p_end, w_end)[0], np.array([L/2, 0., 0.]))
a.finish()
C, acc = a.solve([(surf_end, [0, 0, F_tip], [L/2, 0, 0])], [])
S = s.stress(C[0])
ok = abs(s.points[..., 0]) < 3.0
sig_fem = np.max(np.abs(S[ok, 0]))
# Exact bending stress at the sampled points themselves:
pts = s.points[ok]
# M(x) for x near 0:
M_x = F_tip * (L/2 - pts[:, 0]) - (m_exact/L)*1e-6 * (a_z_ex*(L/2 - pts[:, 0])**2/2 - alpha_y_ex*((L/2)**3/3 - pts[:,0]*(L/2)**2/2 + pts[:,0]**3/6))
sig_ex_pts = np.abs(M_x * pts[:, 2] / I_beam)
print(f'Tip load F=10N: acc_z err={(acc[2]/a_z_ex-1)*100:+.4f}%, alpha_y err={(acc[4]/alpha_y_ex-1)*100:+.4f}%')
print(f'Midspan stress: exact max at pts={sig_ex_pts.max():.3f} MPa, fem max={sig_fem:.3f} MPa (err={(sig_fem/sig_ex_pts.max()-1)*100:+.2f}%)')

print('\n=== 3. CHECK filling() ACCURACY ON A SIMPLE BOX (60 x 34 x 36 mm) ===')
bx, by, bz = 60.0, 34.0, 36.0
wall, skin, low = 1.32, 1.0, 0.15
box = cq.Workplane('XY').box(bx, by, bz, centered=(True, True, False))
fill_fn = test_strength.filling(box, [])
# Exact analytical filled volume fraction:
vol_tot = bx * by * bz
vol_core = (bx - 2*wall) * (by - 2*wall) * (bz - 2*skin)
frac_exact = ((vol_tot - vol_core) * 1.0 + vol_core * low) / vol_tot
s_box = fem.Solid(box, 5.0, E, NU, RHO, fill_fn)
frac_fem = s_box.mass / (vol_tot * RHO)
print(f'Box 60x34x36: exact fill frac={frac_exact:.4f} (mass={frac_exact*vol_tot*RHO:.2f} g), fem={frac_fem:.4f} (mass={s_box.mass:.2f} g), err={(frac_fem/frac_exact-1)*100:+.2f}%')

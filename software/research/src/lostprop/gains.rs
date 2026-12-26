//! Gains of the tilt control for each spin, computed on the PC, stored as a table on the board.
//!
//! Tilt u, rotation w and torque t are complex numbers: roll + i pitch. For a spin r:
//! `u' = i (w - r u)`, `w' = i f r w + b t`, `t' = (c - t) / motor delay`.
//! A linear quadratic regulator gives the command `c = -(K0 u + K1 w + K2 t)`.
use super::board::{Model, Table, SPIN_STEP};

type C = [f64; 2];
fn mul(a: C, b: C) -> C {
    [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
}
fn add(a: C, b: C) -> C {
    [a[0] + b[0], a[1] + b[1]]
}
fn conj(a: C) -> C {
    [a[0], -a[1]]
}

/// `tilt` and `turn`: prices of a tilt (rad²) and of a rotation (rad²/s²), for a unit command.
pub fn table(m: &Model, tilt: f64, turn: f64) -> Table {
    let mut out = [[[0.; 2]; 3]; 9];
    for (n, row) in out.iter_mut().enumerate() {
        let k = regulator(m, n as f64 * f64::from(SPIN_STEP), tilt, turn);
        *row = k.map(|c| c.map(|x| x as f32));
    }
    out
}

fn regulator(m: &Model, r: f64, tilt: f64, turn: f64) -> [C; 3] {
    const DT: f64 = 0.001;
    let b = 4. * f64::from(m.effect[0]);
    let lag = 1. / f64::from(m.motor_s).max(0.004);
    let f = f64::from(m.flat);
    // Second order steps are not needed at 1 ms.
    let a = [
        [[1., -r * DT], [0., DT], [0.; 2]],
        [[0.; 2], [1., f * r * DT], [b * DT, 0.]],
        [[0.; 2], [0.; 2], [1. - lag * DT, 0.]],
    ];
    let input = lag * DT;
    let mut p = [[[0.; 2]; 3]; 3];
    let price = [tilt * DT, turn * DT, 0.];
    let mut k = [[0.; 2]; 3];
    for _ in 0..3000 {
        // pa = P A, and the last row of P with the only input.
        let mut pa = [[[0.; 2]; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                for (l, row) in a.iter().enumerate() {
                    pa[i][j] = add(pa[i][j], mul(p[i][l], row[j]));
                }
            }
        }
        let s = DT + input * input * p[2][2][0];
        k = pa[2].map(|x| x.map(|v| input * v / s));
        for i in 0..3 {
            for j in 0..3 {
                let mut v = if i == j { [price[i], 0.] } else { [0.; 2] };
                for l in 0..3 {
                    v = add(v, mul(conj(a[l][i]), pa[l][j]));
                }
                let less = mul(conj(k[i]), k[j]).map(|x| -s * x);
                p[i][j] = add(v, less);
            }
        }
    }
    k
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lostprop::flight::board_model;
    use simu::params_generes::TOUS;

    /// The linear drone comes back upright at each spin, also with a wrong motor delay.
    #[test]
    fn tilt_settles_at_every_spin() {
        for p in TOUS {
            let m = board_model(p, 1., 1.);
            let gains = table(&m, 0.3, 0.0005);
            for (n, k) in gains.iter().enumerate() {
                println!("{} {n} {k:.3?}", p.nom);
                for slow in [0.6, 1., 1.5] {
                    let r = n as f64 * 5.;
                    let (mut u, mut w, mut t) = ([0.3, 0.], [0.; 2], [0.; 2]);
                    let dt = 0.0005;
                    for _ in 0..6000 {
                        let k = k.map(|c| c.map(f64::from));
                        let c = add(add(mul(k[0], u), mul(k[1], w)), mul(k[2], t));
                        let i_u = mul([0., 1.], add(w, u.map(|x| -r * x)));
                        let i_w = mul([0., f64::from(m.flat) * r], w);
                        let b = 4. * f64::from(m.effect[0]);
                        u = add(u, i_u.map(|x| x * dt));
                        w = add(w, [0, 1].map(|i| dt * (i_w[i] + b * t[i])));
                        t = [0, 1]
                            .map(|i| t[i] - dt * (c[i] + t[i]) / (slow * f64::from(m.motor_s)));
                    }
                    assert!(u[0].hypot(u[1]) < 0.03, "{} {r} {slow} {u:?}", p.nom);
                }
            }
        }
    }
}

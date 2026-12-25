//! Pure-Rust training for C (ridge), D (i8 QAT MLP residual), and E (JEPA + linear readout).
//! Zero external dependencies; completely deterministic from seeds.

use crate::{
    data::Sample,
    model::{
        AxisModel, BaseKind, JepaParams, LinearParams, MlpParams, D_HIDDEN, E_HIDDEN, E_LATENT,
        MAX_CORR_MRAD, N_FEAT,
    },
};
use simu::alea::Alea;

/// Solve SPD linear system A x = b via Cholesky decomposition.
fn solve_spd<const N: usize>(a: &[[f64; N]; N], b: &[f64; N]) -> Option<[f64; N]> {
    let mut l = [[0.0f64; N]; N];
    for i in 0..N {
        for j in 0..=i {
            let mut sum = a[i][j];
            for (li, lj) in l[i].iter().zip(&l[j]).take(j) {
                sum -= li * lj;
            }
            if i == j {
                if sum <= 1e-12 {
                    return None;
                }
                l[i][j] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    let mut y = [0.0f64; N];
    for i in 0..N {
        let mut sum = b[i];
        for k in 0..i {
            sum -= l[i][k] * y[k];
        }
        y[i] = sum / l[i][i];
    }
    let mut x = [0.0f64; N];
    for i in (0..N).rev() {
        let mut sum = y[i];
        for k in (i + 1)..N {
            sum -= l[k][i] * x[k];
        }
        x[i] = sum / l[i][i];
    }
    Some(x)
}

/// Fit Candidate C (zero-bias ridge regression) and pick lambda on internal val split.
pub fn fit_linear_ridge(train: &[Sample], val: &[Sample]) -> (LinearParams, f64, f64) {
    let mut xtx = [[0.0f64; N_FEAT]; N_FEAT];
    let mut xty = [0.0f64; N_FEAT];
    for s in train {
        for i in 0..N_FEAT {
            let xi = s.x[i] as f64;
            xty[i] += xi * s.target_mrad;
            for (cell, &xj) in xtx[i].iter_mut().zip(&s.x).skip(i) {
                *cell += xi * (xj as f64);
            }
        }
    }
    #[allow(clippy::needless_range_loop)]
    for i in 0..N_FEAT {
        for j in 0..i {
            xtx[i][j] = xtx[j][i];
        }
    }

    let n = train.len().max(1) as f64;
    let lambdas = [1e-2, 1e-1, 1.0, 10.0, 100.0, 1000.0, 10_000.0];
    let mut best_params = LinearParams::zero();
    let mut best_val_rmse = f64::INFINITY;
    let mut best_lam = lambdas[0];

    for &lam in &lambdas {
        let mut a = xtx;
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += lam * n;
        }
        let Some(wf) = solve_spd(&a, &xty) else {
            continue;
        };
        // Pick largest power-of-two shift <= 12 so NO weight ever clips in i16.
        let max_abs = wf.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
        let mut shift = 0u8;
        for s in (0u8..=12).rev() {
            if max_abs * (1u64 << s) as f64 <= 30_000.0 {
                shift = s;
                break;
            }
        }
        let scale = (1u64 << shift) as f64;
        let mut w = [0i16; N_FEAT];
        for i in 0..N_FEAT {
            w[i] = (wf[i] * scale).round().clamp(-32_767.0, 32_767.0) as i16;
        }
        let p = LinearParams { w, shift };
        let lim = MAX_CORR_MRAD as i64;
        let mut mse = 0.0;
        for s in val {
            let mut acc: i64 = 0;
            for (&xi, &wi) in s.x.iter().zip(&w) {
                acc += (xi as i64) * (wi as i64);
            }
            let bias = if acc < 0 { (1i64 << shift) - 1 } else { 0 };
            let pred = ((acc + bias) >> shift).clamp(-lim, lim) as f64;
            let e = pred - s.target_mrad;
            mse += e * e;
        }
        let rmse = (mse / val.len().max(1) as f64).sqrt();
        if rmse < best_val_rmse {
            best_val_rmse = rmse;
            best_params = p;
            best_lam = lam;
        }
    }
    (best_params, best_val_rmse, best_lam)
}

/// Compute per-feature scale mapping typical 3*std to ~90 in `[-127, 127]` (`in_scale_q12`).
pub fn compute_in_scale(data: &[Sample]) -> ([i16; N_FEAT], [f64; N_FEAT]) {
    let mut sum_sq = [0.0f64; N_FEAT];
    let n = data.len().max(1) as f64;
    for s in data {
        for (sq, &xi) in sum_sq.iter_mut().zip(&s.x) {
            let v = xi as f64;
            *sq += v * v;
        }
    }
    let mut scale_q12 = [0i16; N_FEAT];
    let mut scale_f = [0.0f64; N_FEAT];
    for i in 0..N_FEAT {
        let rms = (sum_sq[i] / n).sqrt().max(1.0);
        // Map 3 * rms -> 96 (leaves headroom before ±127 clamp).
        let sf = (96.0 / (3.0 * rms)).clamp(1.0 / 4096.0, 4.0);
        let q = (sf * 4096.0).round().clamp(1.0, 16_384.0) as i16;
        scale_q12[i] = q;
        scale_f[i] = q as f64 / 4096.0;
    }
    (scale_q12, scale_f)
}

#[inline]
fn x_to_q8_f(x: &[i16; N_FEAT], scale_q12: &[i16; N_FEAT]) -> [f64; N_FEAT] {
    let mut out = [0.0f64; N_FEAT];
    for i in 0..N_FEAT {
        let v = ((x[i] as i32) * (scale_q12[i] as i32)) / 4096;
        out[i] = v.clamp(-127, 127) as f64 / 127.0;
    }
    out
}

#[derive(Clone, Copy)]
struct AdamState {
    m: f64,
    v: f64,
}

impl AdamState {
    const fn zero() -> Self {
        Self { m: 0.0, v: 0.0 }
    }
    fn step(&mut self, param: &mut f64, grad: f64, lr: f64, wd: f64, t: f64) {
        let g = grad + wd * *param;
        const B1: f64 = 0.9;
        const B2: f64 = 0.999;
        const EPS: f64 = 1e-8;
        self.m = B1 * self.m + (1.0 - B1) * g;
        self.v = B2 * self.v + (1.0 - B2) * g * g;
        let mhat = self.m / (1.0 - B1.powf(t));
        let vhat = self.v / (1.0 - B2.powf(t));
        *param -= lr * mhat / (vhat.sqrt() + EPS);
    }
}

fn pick_shift_and_quantize_mat<const R: usize, const C: usize>(
    w: &[[f64; C]; R],
) -> ([[i8; C]; R], f64) {
    let mut max_abs = 0.0f64;
    for row in w {
        for &v in row {
            max_abs = max_abs.max(v.abs());
        }
    }
    let scale = if max_abs > 1e-9 { 127.0 / max_abs } else { 1.0 };
    let mut q = [[0i8; C]; R];
    for r in 0..R {
        for c in 0..C {
            q[r][c] = (w[r][c] * scale).round().clamp(-127.0, 127.0) as i8;
        }
    }
    (q, scale)
}

fn pick_shift_and_quantize_vec<const N: usize>(w: &[f64; N]) -> ([i8; N], f64) {
    let mut max_abs = 0.0f64;
    for &v in w {
        max_abs = max_abs.max(v.abs());
    }
    let scale = if max_abs > 1e-9 { 127.0 / max_abs } else { 1.0 };
    let mut q = [0i8; N];
    for i in 0..N {
        q[i] = (w[i] * scale).round().clamp(-127.0, 127.0) as i8;
    }
    (q, scale)
}

fn eval_int_residual_mlp(p: &MlpParams, x: &[i16; N_FEAT]) -> i16 {
    let mut m = AxisModel::zero();
    m.base = BaseKind::Linear;
    m.mlp = *p;
    crate::model::SafePredictor::eval_raw_features(crate::model::Kind::Mlp, &m, x, 0, 0, 0)
}

/// Choose integer right-shift so `max_abs * (1 / 2^shift)` fits cleanly in `[0, 127]` or `[-127, 127]`.
fn choose_shift_for_act(max_acc: f64, target_max: f64) -> u8 {
    let mut s = 0u8;
    while s < 20 && (max_acc / (1u32 << s) as f64) > target_max {
        s += 1;
    }
    s
}

/// Convert float `out_factor` (`raw_acc * out_factor ≈ residual_mrad`) into `(out_scale, out_shift)`.
fn factor_to_scale_shift(factor: f64) -> (i16, u8) {
    let abs_f = factor.abs().max(1e-9);
    // Pick largest shift <= 20 such that scale fits in i16 without losing precision.
    let mut best = (0i16, 12u8);
    for shift in (0u8..=20).rev() {
        let s = factor * (1u64 << shift) as f64;
        if s.abs() >= 64.0 && s.abs() <= 24_000.0 {
            best = (s.round() as i16, shift);
            break;
        }
        if s.abs() <= 24_000.0 {
            best = (s.round() as i16, shift);
        }
    }
    let _ = abs_f;
    best
}

fn quantize_mlp(
    in_scale_q12: [i16; N_FEAT],
    w1: &[[f64; N_FEAT]; D_HIDDEN],
    b1: &[f64; D_HIDDEN],
    w2: &[f64; D_HIDDEN],
    b2: f64,
    y_scale: f64,
    calib: &[Sample],
) -> MlpParams {
    let (w1q, s1) = pick_shift_and_quantize_mat(w1);
    let (w2q, s2) = pick_shift_and_quantize_vec(w2);

    // Biases in layer-1 integer accumulator space (x_q8 is scaled by 127, w1 by s1).
    let b1_scale = 127.0 * s1;
    let mut b1q = [0i16; D_HIDDEN];
    for j in 0..D_HIDDEN {
        b1q[j] = (b1[j] * b1_scale).round().clamp(-32_000.0, 32_000.0) as i16;
    }

    // Measure peak pre-shift layer-1 accumulator on calibration slice.
    let mut max_acc1 = 1.0f64;
    for s in calib.iter().take(2000) {
        let xq: [i32; N_FEAT] = std::array::from_fn(|i| {
            (((s.x[i] as i32) * (in_scale_q12[i] as i32)) / 4096).clamp(-127, 127)
        });
        for j in 0..D_HIDDEN {
            let mut acc = b1q[j] as i32;
            for i in 0..N_FEAT {
                acc += xq[i] * w1q[j][i] as i32;
            }
            if acc > 0 {
                max_acc1 = max_acc1.max(acc as f64);
            }
        }
    }
    let h_shift = choose_shift_for_act(max_acc1, 120.0);
    let h_scale = b1_scale / (1u32 << h_shift) as f64;

    let b2_scale = h_scale * s2;
    let b2q = (b2 * b2_scale).round().clamp(-32_000.0, 32_000.0) as i16;

    // Integer output accumulator needs to be multiplied by y_scale / b2_scale to get mrad/s.
    let out_factor = y_scale / b2_scale.max(1e-9);
    let (out_scale, out_shift) = factor_to_scale_shift(out_factor);

    MlpParams {
        in_scale_q12,
        w1: w1q,
        b1: b1q,
        h_shift,
        w2: w2q,
        b2: b2q,
        out_scale,
        out_shift,
    }
}

/// Candidate D: train 16 -> 16 (ReLU) -> 1 neural net on the residual left by `base`.
/// Returns `(MlpParams, val_rmse_mrad_of_total_with_base)`.
pub fn train_mlp_residual(
    train: &[Sample],
    train_res: &[f64],
    val: &[Sample],
    val_res: &[f64],
    base_model: &AxisModel,
    seed: u64,
    epochs: usize,
) -> (MlpParams, f64) {
    let (in_scale_q12, _) = compute_in_scale(train);
    let mut rng = Alea::new(seed);

    let y_rms = (train_res.iter().map(|r| r * r).sum::<f64>() / train_res.len().max(1) as f64)
        .sqrt()
        .max(10.0);
    let y_scale = y_rms;

    let mut w1 = [[0.0f64; N_FEAT]; D_HIDDEN];
    let mut b1 = [0.0f64; D_HIDDEN];
    let mut w2 = [0.0f64; D_HIDDEN];
    let mut b2 = 0.0f64;
    let s1 = (2.0 / N_FEAT as f64).sqrt();
    let s2 = (2.0 / D_HIDDEN as f64).sqrt();
    for row in &mut w1 {
        for v in row.iter_mut() {
            *v = rng.entre(-s1, s1);
        }
    }
    for v in &mut w2 {
        *v = rng.entre(-s2, s2);
    }

    let mut aw1 = [[AdamState::zero(); N_FEAT]; D_HIDDEN];
    let mut ab1 = [AdamState::zero(); D_HIDDEN];
    let mut aw2 = [AdamState::zero(); D_HIDDEN];
    let mut ab2 = AdamState::zero();

    // Precompute normalized inputs once.
    let xs: Vec<[f64; N_FEAT]> = train
        .iter()
        .map(|s| x_to_q8_f(&s.x, &in_scale_q12))
        .collect();
    let ys: Vec<f64> = train_res.iter().map(|r| r / y_scale).collect();
    let mut idx: Vec<usize> = (0..train.len()).collect();

    let batch = 128usize;
    let mut step_t = 0.0f64;
    let mut best_params = quantize_mlp(in_scale_q12, &w1, &b1, &w2, b2, y_scale, train);
    let mut best_val_rmse = f64::INFINITY;

    let _ = base_model;
    for ep in 0..epochs {
        // Fisher-Yates shuffle.
        for i in (1..idx.len()).rev() {
            let j = rng.parmi(i + 1);
            idx.swap(i, j);
        }
        let lr = 0.008 * (0.5 * (1.0 + (std::f64::consts::PI * ep as f64 / epochs as f64).cos()));
        let wd = 1e-4;

        for chunk in idx.chunks(batch) {
            let mut gw1 = [[0.0f64; N_FEAT]; D_HIDDEN];
            let mut gb1 = [0.0f64; D_HIDDEN];
            let mut gw2 = [0.0f64; D_HIDDEN];
            let mut gb2 = 0.0f64;
            let inv_b = 1.0 / chunk.len() as f64;

            for &id in chunk {
                let x = &xs[id];
                let mut h = [0.0f64; D_HIDDEN];
                for j in 0..D_HIDDEN {
                    let mut z = b1[j];
                    for i in 0..N_FEAT {
                        z += w1[j][i] * x[i];
                    }
                    h[j] = if z > 0.0 { z } else { 0.0 };
                }
                let mut pred = b2;
                for j in 0..D_HIDDEN {
                    pred += w2[j] * h[j];
                }
                let d_out = 2.0 * (pred - ys[id]) * inv_b;
                gb2 += d_out;
                for j in 0..D_HIDDEN {
                    gw2[j] += d_out * h[j];
                    if h[j] > 0.0 {
                        let dh = d_out * w2[j];
                        gb1[j] += dh;
                        for i in 0..N_FEAT {
                            gw1[j][i] += dh * x[i];
                        }
                    }
                }
            }
            step_t += 1.0;
            ab2.step(&mut b2, gb2, lr, 0.0, step_t);
            for j in 0..D_HIDDEN {
                aw2[j].step(&mut w2[j], gw2[j], lr, wd, step_t);
                ab1[j].step(&mut b1[j], gb1[j], lr, 0.0, step_t);
                for i in 0..N_FEAT {
                    aw1[j][i].step(&mut w1[j][i], gw1[j][i], lr, wd, step_t);
                }
            }
        }

        // Quantize and check real integer inference RMSE on internal validation split.
        let cand = quantize_mlp(in_scale_q12, &w1, &b1, &w2, b2, y_scale, train);
        let mut mse = 0.0;
        for (s, &r_true) in val.iter().zip(val_res.iter()) {
            let pred = eval_int_residual_mlp(&cand, &s.x) as f64;
            let e = pred - r_true;
            mse += e * e;
        }
        let rmse = (mse / val.len().max(1) as f64).sqrt();
        if rmse < best_val_rmse {
            best_val_rmse = rmse;
            best_params = cand;
        }
    }
    (best_params, best_val_rmse)
}

#[derive(Clone, Copy, Debug)]
pub struct JepaStats {
    pub val_rmse_mrad: f64,
    pub latent_min_std: f64,
    pub latent_mean_std: f64,
    pub pred_latent_mse: f64,
}

#[allow(clippy::too_many_arguments)]
fn quantize_jepa(
    in_scale_q12: [i16; N_FEAT],
    pw1: &[[f64; N_FEAT]; E_HIDDEN],
    pb1: &[f64; E_HIDDEN],
    pw2: &[[f64; E_HIDDEN]; E_LATENT],
    pb2: &[f64; E_LATENT],
    w_out: &[f64; E_LATENT],
    b_out: f64,
    y_scale: f64,
    calib: &[Sample],
) -> JepaParams {
    let (w1q, s1) = pick_shift_and_quantize_mat(pw1);
    let (w2q, s2) = pick_shift_and_quantize_mat(pw2);
    let (woq, so) = pick_shift_and_quantize_vec(w_out);

    let b1_scale = 127.0 * s1;
    let mut b1q = [0i16; E_HIDDEN];
    for j in 0..E_HIDDEN {
        b1q[j] = (pb1[j] * b1_scale).round().clamp(-32_000.0, 32_000.0) as i16;
    }

    let mut max_acc1 = 1.0f64;
    for s in calib.iter().take(2000) {
        let xq: [i32; N_FEAT] = std::array::from_fn(|i| {
            (((s.x[i] as i32) * (in_scale_q12[i] as i32)) / 4096).clamp(-127, 127)
        });
        for j in 0..E_HIDDEN {
            let mut acc = b1q[j] as i32;
            for i in 0..N_FEAT {
                acc += xq[i] * w1q[j][i] as i32;
            }
            if acc > 0 {
                max_acc1 = max_acc1.max(acc as f64);
            }
        }
    }
    let h1_shift = choose_shift_for_act(max_acc1, 120.0);
    let h1_scale = b1_scale / (1u32 << h1_shift) as f64;

    let b2_scale = h1_scale * s2;
    let mut b2q = [0i16; E_LATENT];
    for k in 0..E_LATENT {
        b2q[k] = (pb2[k] * b2_scale).round().clamp(-32_000.0, 32_000.0) as i16;
    }

    let mut max_acc2 = 1.0f64;
    for s in calib.iter().take(2000) {
        let xq: [i32; N_FEAT] = std::array::from_fn(|i| {
            (((s.x[i] as i32) * (in_scale_q12[i] as i32)) / 4096).clamp(-127, 127)
        });
        let mut h = [0i32; E_HIDDEN];
        for j in 0..E_HIDDEN {
            let mut acc = b1q[j] as i32;
            for i in 0..N_FEAT {
                acc += xq[i] * w1q[j][i] as i32;
            }
            h[j] = (acc / (1i32 << h1_shift)).clamp(0, 127);
        }
        for k in 0..E_LATENT {
            let mut acc = b2q[k] as i32;
            for j in 0..E_HIDDEN {
                acc += h[j] * w2q[k][j] as i32;
            }
            max_acc2 = max_acc2.max(acc.abs() as f64);
        }
    }
    let h2_shift = choose_shift_for_act(max_acc2, 120.0);
    let z_scale = b2_scale / (1u32 << h2_shift) as f64;

    let bo_scale = z_scale * so;
    let b_out_q = (b_out * bo_scale).round().clamp(-32_000.0, 32_000.0) as i16;

    let out_factor = y_scale / bo_scale.max(1e-9);
    let (out_scale, out_shift) = factor_to_scale_shift(out_factor);

    JepaParams {
        in_scale_q12,
        w1: w1q,
        b1: b1q,
        h1_shift,
        w2: w2q,
        b2: b2q,
        h2_shift,
        w_out: woq,
        b_out: b_out_q,
        out_scale,
        out_shift,
    }
}

/// Candidate E: JEPA training on PC.
/// - Online encoder E_theta: x_future (16) -> 16 (ReLU) -> 8 (latent z_future)
/// - Target encoder E_xi: EMA copy of E_theta (stop-gradient!)
/// - On-board predictor P_phi: x_t (16) -> 11 (ReLU) -> 8 (predicts z_future)
/// - Frozen linear readout head (8 -> 1) fitted by ridge regression on P_phi(x_t) -> residual
///
/// Total on-board i8 weights = 16*11 + 11*8 + 8 = 272 (identical to D).
pub fn train_jepa_residual(
    train: &[Sample],
    train_res: &[f64],
    val: &[Sample],
    val_res: &[f64],
    seed: u64,
    epochs: usize,
) -> (JepaParams, JepaStats) {
    let (in_scale_q12, _) = compute_in_scale(train);
    let mut rng = Alea::new(seed);

    let y_rms = (train_res.iter().map(|r| r * r).sum::<f64>() / train_res.len().max(1) as f64)
        .sqrt()
        .max(10.0);
    let y_scale = y_rms;

    // Encoder: 16 -> 16 (ReLU) -> 8 (PC only).
    const ENC_H: usize = 16;
    let se1 = (2.0 / N_FEAT as f64).sqrt();
    let se2 = (2.0 / ENC_H as f64).sqrt();
    let mut ew1 = [[0.0f64; N_FEAT]; ENC_H];
    let mut eb1 = [0.0f64; ENC_H];
    let mut ew2 = [[0.0f64; ENC_H]; E_LATENT];
    let mut eb2 = [0.0f64; E_LATENT];
    for row in &mut ew1 {
        for v in row.iter_mut() {
            *v = rng.entre(-se1, se1);
        }
    }
    for row in &mut ew2 {
        for v in row.iter_mut() {
            *v = rng.entre(-se2, se2);
        }
    }
    // EMA target encoder (stop-gradient).
    let mut tw1 = ew1;
    let mut tb1 = eb1;
    let mut tw2 = ew2;
    let mut tb2 = eb2;

    // On-board predictor: 16 -> 11 (ReLU) -> 8.
    let sp1 = (2.0 / N_FEAT as f64).sqrt();
    let sp2 = (2.0 / E_HIDDEN as f64).sqrt();
    let mut pw1 = [[0.0f64; N_FEAT]; E_HIDDEN];
    let mut pb1 = [0.0f64; E_HIDDEN];
    let mut pw2 = [[0.0f64; E_HIDDEN]; E_LATENT];
    let mut pb2 = [0.0f64; E_LATENT];
    for row in &mut pw1 {
        for v in row.iter_mut() {
            *v = rng.entre(-sp1, sp1);
        }
    }
    for row in &mut pw2 {
        for v in row.iter_mut() {
            *v = rng.entre(-sp2, sp2);
        }
    }

    let mut aew1 = [[AdamState::zero(); N_FEAT]; ENC_H];
    let mut aeb1 = [AdamState::zero(); ENC_H];
    let mut aew2 = [[AdamState::zero(); ENC_H]; E_LATENT];
    let mut aeb2 = [AdamState::zero(); E_LATENT];
    let mut apw1 = [[AdamState::zero(); N_FEAT]; E_HIDDEN];
    let mut apb1 = [AdamState::zero(); E_HIDDEN];
    let mut apw2 = [[AdamState::zero(); E_HIDDEN]; E_LATENT];
    let mut apb2 = [AdamState::zero(); E_LATENT];

    let xs: Vec<[f64; N_FEAT]> = train
        .iter()
        .map(|s| x_to_q8_f(&s.x, &in_scale_q12))
        .collect();
    let xfs: Vec<[f64; N_FEAT]> = train
        .iter()
        .map(|s| x_to_q8_f(&s.x_future, &in_scale_q12))
        .collect();
    let val_xs: Vec<[f64; N_FEAT]> = val.iter().map(|s| x_to_q8_f(&s.x, &in_scale_q12)).collect();
    let val_xfs: Vec<[f64; N_FEAT]> = val
        .iter()
        .map(|s| x_to_q8_f(&s.x_future, &in_scale_q12))
        .collect();

    let mut idx: Vec<usize> = (0..train.len()).collect();
    let batch = 128usize;
    let ema = 0.985;
    let mut step_t = 0.0f64;

    for ep in 0..epochs {
        for i in (1..idx.len()).rev() {
            let j = rng.parmi(i + 1);
            idx.swap(i, j);
        }
        let lr = 0.006 * (0.5 * (1.0 + (std::f64::consts::PI * ep as f64 / epochs as f64).cos()));
        let wd = 1e-4;

        for chunk in idx.chunks(batch) {
            let bsz = chunk.len();
            let inv_b = 1.0 / bsz as f64;

            // Forward target encoder on x_future (stop-grad), online encoder on x_future (for VICReg),
            // and predictor on x_t.
            let mut z_enc = vec![[0.0f64; E_LATENT]; bsz];
            let mut h_enc = vec![[0.0f64; ENC_H]; bsz];
            let mut z_tgt = vec![[0.0f64; E_LATENT]; bsz];
            let mut z_pred = vec![[0.0f64; E_LATENT]; bsz];
            let mut h_pred = vec![[0.0f64; E_HIDDEN]; bsz];

            for (bi, &id) in chunk.iter().enumerate() {
                let xf = &xfs[id];
                let x = &xs[id];

                // Online encoder on x_future (used for variance/covariance regularization).
                for j in 0..ENC_H {
                    let mut v = eb1[j];
                    for i in 0..N_FEAT {
                        v += ew1[j][i] * xf[i];
                    }
                    h_enc[bi][j] = v.max(0.0);
                }
                for k in 0..E_LATENT {
                    let mut v = eb2[k];
                    for j in 0..ENC_H {
                        v += ew2[k][j] * h_enc[bi][j];
                    }
                    z_enc[bi][k] = v;
                }

                // Target EMA encoder on x_future (stop-grad).
                let mut ht = [0.0f64; ENC_H];
                for j in 0..ENC_H {
                    let mut v = tb1[j];
                    for i in 0..N_FEAT {
                        v += tw1[j][i] * xf[i];
                    }
                    ht[j] = v.max(0.0);
                }
                for k in 0..E_LATENT {
                    let mut v = tb2[k];
                    for j in 0..ENC_H {
                        v += tw2[k][j] * ht[j];
                    }
                    z_tgt[bi][k] = v;
                }

                // On-board predictor on x_t.
                for j in 0..E_HIDDEN {
                    let mut v = pb1[j];
                    for i in 0..N_FEAT {
                        v += pw1[j][i] * x[i];
                    }
                    h_pred[bi][j] = v.max(0.0);
                }
                for k in 0..E_LATENT {
                    let mut v = pb2[k];
                    for j in 0..E_HIDDEN {
                        v += pw2[k][j] * h_pred[bi][j];
                    }
                    z_pred[bi][k] = v;
                }
            }

            // Compute VICReg mean, std, and covariance on online encoder outputs z_enc.
            let mut mean = [0.0f64; E_LATENT];
            for z in &z_enc {
                for k in 0..E_LATENT {
                    mean[k] += z[k] * inv_b;
                }
            }
            let mut var = [0.0f64; E_LATENT];
            for z in &z_enc {
                for k in 0..E_LATENT {
                    let d = z[k] - mean[k];
                    var[k] += d * d * inv_b;
                }
            }
            let mut std_z = [0.0f64; E_LATENT];
            for k in 0..E_LATENT {
                std_z[k] = (var[k] + 1e-4).sqrt();
            }
            let mut cov = [[0.0f64; E_LATENT]; E_LATENT];
            for z in &z_enc {
                for a in 0..E_LATENT {
                    let da = z[a] - mean[a];
                    for b in 0..E_LATENT {
                        cov[a][b] += da * (z[b] - mean[b]) * inv_b;
                    }
                }
            }

            // Gradients.
            let mut gew1 = [[0.0f64; N_FEAT]; ENC_H];
            let mut geb1 = [0.0f64; ENC_H];
            let mut gew2 = [[0.0f64; ENC_H]; E_LATENT];
            let mut geb2 = [0.0f64; E_LATENT];
            let mut gpw1 = [[0.0f64; N_FEAT]; E_HIDDEN];
            let mut gpb1 = [0.0f64; E_HIDDEN];
            let mut gpw2 = [[0.0f64; E_HIDDEN]; E_LATENT];
            let mut gpb2 = [0.0f64; E_LATENT];

            const W_PRED: f64 = 1.0;
            const W_VAR: f64 = 0.8;
            const W_COV: f64 = 0.15;

            for (bi, &id) in chunk.iter().enumerate() {
                let x = &xs[id];
                let xf = &xfs[id];

                // Predictor loss: MSE(z_pred, stopgrad(z_tgt)).
                for k in 0..E_LATENT {
                    let d_p =
                        2.0 * W_PRED * (z_pred[bi][k] - z_tgt[bi][k]) * inv_b / E_LATENT as f64;
                    gpb2[k] += d_p;
                    for j in 0..E_HIDDEN {
                        gpw2[k][j] += d_p * h_pred[bi][j];
                    }
                }
                for j in 0..E_HIDDEN {
                    if h_pred[bi][j] > 0.0 {
                        let mut dh = 0.0;
                        for k in 0..E_LATENT {
                            let d_p = 2.0 * W_PRED * (z_pred[bi][k] - z_tgt[bi][k]) * inv_b
                                / E_LATENT as f64;
                            dh += d_p * pw2[k][j];
                        }
                        gpb1[j] += dh;
                        for i in 0..N_FEAT {
                            gpw1[j][i] += dh * x[i];
                        }
                    }
                }

                // Online encoder loss: invariance to z_pred (symmetric pull) + VICReg var/cov.
                let mut dz_e = [0.0f64; E_LATENT];
                for k in 0..E_LATENT {
                    // Pull encoder lightly toward predictor for bidirectional alignment.
                    dz_e[k] +=
                        0.25 * 2.0 * (z_enc[bi][k] - z_pred[bi][k]) * inv_b / E_LATENT as f64;
                    // Variance hinge: encourage std >= 1.0.
                    if std_z[k] < 1.0 {
                        dz_e[k] += W_VAR
                            * (-1.0 / (std_z[k] * E_LATENT as f64))
                            * ((z_enc[bi][k] - mean[k]) * inv_b);
                    }
                    // Off-diagonal covariance penalty.
                    let mut csum = 0.0;
                    for b in 0..E_LATENT {
                        if b != k {
                            csum += cov[k][b] * (z_enc[bi][b] - mean[b]);
                        }
                    }
                    dz_e[k] += W_COV * 2.0 * csum * inv_b / E_LATENT as f64;
                }
                for k in 0..E_LATENT {
                    geb2[k] += dz_e[k];
                    for j in 0..ENC_H {
                        gew2[k][j] += dz_e[k] * h_enc[bi][j];
                    }
                }
                for j in 0..ENC_H {
                    if h_enc[bi][j] > 0.0 {
                        let mut dh = 0.0;
                        for k in 0..E_LATENT {
                            dh += dz_e[k] * ew2[k][j];
                        }
                        geb1[j] += dh;
                        for i in 0..N_FEAT {
                            gew1[j][i] += dh * xf[i];
                        }
                    }
                }
            }

            step_t += 1.0;
            for j in 0..ENC_H {
                aeb1[j].step(&mut eb1[j], geb1[j], lr, 0.0, step_t);
                for i in 0..N_FEAT {
                    aew1[j][i].step(&mut ew1[j][i], gew1[j][i], lr, wd, step_t);
                }
            }
            for k in 0..E_LATENT {
                aeb2[k].step(&mut eb2[k], geb2[k], lr, 0.0, step_t);
                for j in 0..ENC_H {
                    aew2[k][j].step(&mut ew2[k][j], gew2[k][j], lr, wd, step_t);
                }
            }
            for j in 0..E_HIDDEN {
                apb1[j].step(&mut pb1[j], gpb1[j], lr, 0.0, step_t);
                for i in 0..N_FEAT {
                    apw1[j][i].step(&mut pw1[j][i], gpw1[j][i], lr, wd, step_t);
                }
            }
            for k in 0..E_LATENT {
                apb2[k].step(&mut pb2[k], gpb2[k], lr, 0.0, step_t);
                for j in 0..E_HIDDEN {
                    apw2[k][j].step(&mut pw2[k][j], gpw2[k][j], lr, wd, step_t);
                }
            }

            // EMA update for target encoder.
            for j in 0..ENC_H {
                tb1[j] = ema * tb1[j] + (1.0 - ema) * eb1[j];
                for i in 0..N_FEAT {
                    tw1[j][i] = ema * tw1[j][i] + (1.0 - ema) * ew1[j][i];
                }
            }
            for k in 0..E_LATENT {
                tb2[k] = ema * tb2[k] + (1.0 - ema) * eb2[k];
                for j in 0..ENC_H {
                    tw2[k][j] = ema * tw2[k][j] + (1.0 - ema) * ew2[k][j];
                }
            }
        }
    }

    // Measure JEPA latent health on internal validation split (check non-collapse!).
    let mut val_zp = Vec::with_capacity(val.len());
    let mut pred_lat_mse = 0.0;
    for (x, xf) in val_xs.iter().zip(val_xfs.iter()) {
        let mut h = [0.0f64; E_HIDDEN];
        for j in 0..E_HIDDEN {
            let mut v = pb1[j];
            for i in 0..N_FEAT {
                v += pw1[j][i] * x[i];
            }
            h[j] = v.max(0.0);
        }
        let mut zp = [0.0f64; E_LATENT];
        for k in 0..E_LATENT {
            let mut v = pb2[k];
            for j in 0..E_HIDDEN {
                v += pw2[k][j] * h[j];
            }
            zp[k] = v;
        }
        let mut ht = [0.0f64; ENC_H];
        for j in 0..ENC_H {
            let mut v = tb1[j];
            for i in 0..N_FEAT {
                v += tw1[j][i] * xf[i];
            }
            ht[j] = v.max(0.0);
        }
        for k in 0..E_LATENT {
            let mut v = tb2[k];
            for j in 0..ENC_H {
                v += tw2[k][j] * ht[j];
            }
            let e = zp[k] - v;
            pred_lat_mse += e * e;
        }
        val_zp.push(zp);
    }
    pred_lat_mse /= (val.len().max(1) * E_LATENT) as f64;

    let mut mean_z = [0.0f64; E_LATENT];
    for z in &val_zp {
        for k in 0..E_LATENT {
            mean_z[k] += z[k] / val_zp.len().max(1) as f64;
        }
    }
    let mut std_z = [0.0f64; E_LATENT];
    for z in &val_zp {
        for k in 0..E_LATENT {
            let d = z[k] - mean_z[k];
            std_z[k] += d * d / val_zp.len().max(1) as f64;
        }
    }
    for s in &mut std_z {
        *s = s.sqrt();
    }
    let latent_min_std = std_z.iter().copied().fold(f64::INFINITY, f64::min);
    let latent_mean_std = std_z.iter().sum::<f64>() / E_LATENT as f64;

    // Fit frozen linear readout probe (ridge regression on predicted future latent z_hat -> residual).
    const R_DIM: usize = E_LATENT + 1;
    let mut xtx = [[0.0f64; R_DIM]; R_DIM];
    let mut xty = [0.0f64; R_DIM];
    for (x, &r_true) in xs.iter().zip(train_res.iter()) {
        let mut h = [0.0f64; E_HIDDEN];
        for j in 0..E_HIDDEN {
            let mut v = pb1[j];
            for i in 0..N_FEAT {
                v += pw1[j][i] * x[i];
            }
            h[j] = v.max(0.0);
        }
        let mut feat = [1.0f64; R_DIM];
        for k in 0..E_LATENT {
            let mut v = pb2[k];
            for j in 0..E_HIDDEN {
                v += pw2[k][j] * h[j];
            }
            feat[k] = v;
        }
        let yt = r_true / y_scale;
        for i in 0..R_DIM {
            xty[i] += feat[i] * yt;
            for j in i..R_DIM {
                xtx[i][j] += feat[i] * feat[j];
            }
        }
    }
    #[allow(clippy::needless_range_loop)]
    for i in 0..R_DIM {
        for j in 0..i {
            xtx[i][j] = xtx[j][i];
        }
        xtx[i][i] += 1e-2 * train.len().max(1) as f64;
    }
    let sol = solve_spd(&xtx, &xty).unwrap_or([0.0; R_DIM]);
    let mut w_out = [0.0f64; E_LATENT];
    w_out.copy_from_slice(&sol[..E_LATENT]);
    let b_out = sol[E_LATENT];

    let params = quantize_jepa(
        in_scale_q12,
        &pw1,
        &pb1,
        &pw2,
        &pb2,
        &w_out,
        b_out,
        y_scale,
        train,
    );
    let mut m = AxisModel::zero();
    m.base = BaseKind::Linear;
    m.jepa = params;
    let mut mse = 0.0;
    for (s, &r_true) in val.iter().zip(val_res.iter()) {
        let pred = crate::model::SafePredictor::eval_raw_features(
            crate::model::Kind::Jepa,
            &m,
            &s.x,
            0,
            0,
            0,
        ) as f64;
        let e = pred - r_true;
        mse += e * e;
    }
    let val_rmse_mrad = (mse / val.len().max(1) as f64).sqrt();

    (
        params,
        JepaStats {
            val_rmse_mrad,
            latent_min_std,
            latent_mean_std,
            pred_latent_mse: pred_lat_mse,
        },
    )
}

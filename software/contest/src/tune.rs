//! Equal-budget deterministic tuner: 24 quasi-random + 24 coordinate-refinement evals on `train`,
//! then top-4 distinct candidates evaluated on `choose`.

use crate::{
    classic::ClassicParams,
    fleets::{FlightSpec, Group},
    indi::IndiParams,
    present::CascadeGains,
    sim::{run_fleet, ControllerKind},
    stats::{composite_score_point, DroneGroupResults},
};

pub const N_QUASI: usize = 24;
pub const N_REFINE: usize = 24;
pub const TOP_K_CHOOSE: usize = 4;

fn lerp(lo: f32, hi: f32, u: f64) -> f32 {
    let t = u.clamp(0.0, 1.0) as f32;
    lo + (hi - lo) * t
}

/// Deterministic R-sequence (generalized golden ratio low-discrepancy sequence) in `[0, 1)^D`.
fn quasi_sample(dim: usize, idx: usize) -> Vec<f64> {
    let d = dim.max(1) as i32;
    let mut g = 1.5_f64;
    for _ in 0..30 {
        let f = g.powi(d + 1) - g - 1.0;
        let df = f64::from(d + 1) * g.powi(d) - 1.0;
        g -= f / df;
    }
    let mut out = Vec::with_capacity(dim);
    let n = (idx + 1) as f64;
    for j in 0..dim {
        let alpha = g.powi(-(j as i32 + 1));
        out.push((0.5 + n * alpha).fract());
    }
    out
}

fn quantize_key(u: &[f64]) -> Vec<i32> {
    u.iter()
        .map(|x| (x.clamp(0.0, 1.0) * 1000.0).round() as i32)
        .collect()
}

pub fn cascade_from_unit(u: &[f64]) -> CascadeGains {
    CascadeGains {
        angle_kp: lerp(3.0, 14.0, u[0]),
        kp: lerp(0.06, 0.35, u[1]),
        ki: lerp(0.01, 0.45, u[2]),
        kd: lerp(0.0003, 0.006, u[3]),
        yaw_kp: lerp(0.15, 0.60, u[4]),
        yaw_ki: lerp(0.01, 0.20, u[5]),
        d_clamp: 0.065,
    }
}

pub fn classic_from_unit(u: &[f64]) -> ClassicParams {
    ClassicParams {
        angle_kp: lerp(3.0, 14.0, u[0]),
        kp: lerp(0.06, 0.35, u[1]),
        ki: lerp(0.01, 0.45, u[2]),
        kd: lerp(0.0003, 0.006, u[3]),
        k_ff: lerp(0.0, 0.015, u[4]),
        d_lpf_hz: lerp(20.0, 120.0, u[5]),
        gyro_lpf_hz: lerp(60.0, 180.0, u[6]),
        yaw_kp: lerp(0.15, 0.60, u[7]),
        yaw_ki: lerp(0.01, 0.20, u[8]),
    }
}

pub fn indi_from_unit(u: &[f64], adaptive: bool) -> IndiParams {
    let (mu_g, mu_tau) = if adaptive {
        (lerp(0.01, 0.16, u[6]), lerp(0.0002, 0.003, u[7]))
    } else {
        (0.0, 0.0)
    };
    IndiParams {
        angle_kp: lerp(3.0, 14.0, u[0]),
        k_rate: lerp(15.0, 110.0, u[1]),
        k_ff: lerp(0.0, 1.8, u[2]),
        fc_hz: lerp(20.0, 65.0, u[3]),
        lambda: lerp(0.75, 1.0, u[4]),
        k_rate_z: lerp(4.0, 35.0, u[5]),
        mu_g,
        mu_tau,
    }
}

fn train_loss(cand: &DroneGroupResults, base: &DroneGroupResults) -> f64 {
    let s = composite_score_point(cand, base);
    let crashes = cand.total_crashes() as f64;
    let act_ratio = cand.mean_motor_act() / base.mean_motor_act().max(1e-9);
    s + 10.0 * crashes + 5.0 * (act_ratio - 0.98).max(0.0)
}

fn choose_key(cand: &DroneGroupResults, base: &DroneGroupResults) -> (bool, f64) {
    let s = composite_score_point(cand, base);
    let c_cand = cand.total_crashes();
    let c_base = base.total_crashes();
    let a_cand = cand.mean_motor_act();
    let a_base = base.mean_motor_act();
    let feasible = c_cand <= c_base && a_cand <= a_base + 1e-12;
    let excess_c = c_cand.saturating_sub(c_base) as f64;
    let excess_a = (a_cand / a_base.max(1e-9) - 1.0).max(0.0);
    let penalized = s + 10.0 * excess_c + 5.0 * excess_a;
    (feasible, if feasible { s } else { penalized })
}

fn run_search<F>(
    dim: usize,
    n_quasi: usize,
    n_refine: usize,
    top_k: usize,
    mut eval_train: F,
) -> Vec<(Vec<f64>, f64)>
where
    F: FnMut(&[f64]) -> f64,
{
    let mut evaluated: Vec<(Vec<f64>, f64)> = Vec::with_capacity(n_quasi + n_refine);
    let mut best_u = vec![0.5; dim];
    let mut best_loss = f64::INFINITY;

    // Stage 1: quasi-random global search.
    for i in 0..n_quasi {
        let u = quasi_sample(dim, i);
        let loss = eval_train(&u);
        if loss < best_loss {
            best_loss = loss;
            best_u = u.clone();
        }
        evaluated.push((u, loss));
    }

    // Stage 2: coordinate refinement with shrinking step size (0.20 -> 0.10 -> 0.05).
    let rounds = [0.20_f64, 0.10, 0.05];
    let mut used = 0usize;
    let mut axis = 0usize;
    let mut sign = 1.0_f64;
    while used < n_refine {
        let round_idx = (used * rounds.len() / n_refine.max(1)).min(rounds.len() - 1);
        let step = rounds[round_idx];
        let mut cand = best_u.clone();
        cand[axis] = (cand[axis] + sign * step).clamp(0.0, 1.0);
        let loss = eval_train(&cand);
        if loss < best_loss {
            best_loss = loss;
            best_u = cand.clone();
        }
        evaluated.push((cand, loss));
        used += 1;
        if sign > 0.0 {
            sign = -1.0;
        } else {
            sign = 1.0;
            axis = (axis + 1) % dim;
        }
    }

    evaluated.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
    let mut distinct: Vec<(Vec<f64>, f64)> = Vec::new();
    for (u, loss) in evaluated {
        let key = quantize_key(&u);
        if !distinct.iter().any(|(prev, _)| quantize_key(prev) == key) {
            distinct.push((u, loss));
            if distinct.len() >= top_k.max(1) {
                break;
            }
        }
    }
    distinct
}

/// Tune a per-drone controller (`PresentTuned` or `Classic`) on `train` then select on `choose`.
#[allow(clippy::too_many_arguments)]
pub fn tune_single_drone<P: Copy>(
    dim: usize,
    decode: impl Fn(&[f64]) -> P,
    to_kind: impl Fn(P) -> ControllerKind,
    train_specs: &[FlightSpec],
    train_per_group: usize,
    train_base: &DroneGroupResults,
    choose_specs: &[FlightSpec],
    choose_per_group: usize,
    choose_base: &DroneGroupResults,
    jobs: usize,
    n_quasi: usize,
    n_refine: usize,
) -> (P, f64) {
    let top = run_search(dim, n_quasi, n_refine, TOP_K_CHOOSE, |u| {
        let kind = to_kind(decode(u));
        let flat = run_fleet(train_specs, kind, 2000, jobs);
        let res = DroneGroupResults::from_flat(&Group::TRAIN, train_per_group, flat);
        train_loss(&res, train_base)
    });

    let mut best_param = decode(&top[0].0);
    let mut best_score = (false, f64::INFINITY);
    let mut best_s = f64::INFINITY;
    for (u, _) in &top {
        let param = decode(u);
        let kind = to_kind(param);
        let flat = run_fleet(choose_specs, kind, 2000, jobs);
        let res = DroneGroupResults::from_flat(&Group::ALL, choose_per_group, flat);
        let (feasible, score) = choose_key(&res, choose_base);
        let s = composite_score_point(&res, choose_base);
        let better = match (feasible, best_score.0) {
            (true, false) => true,
            (false, true) => false,
            _ => score < best_score.1,
        };
        if better {
            best_score = (feasible, score);
            best_param = param;
            best_s = s;
        }
    }
    (best_param, best_s)
}

/// Tune shared parameters (`Indi` or `IndiAdapt`) once across both drones.
#[allow(clippy::too_many_arguments)]
pub fn tune_shared<P: Copy>(
    dim: usize,
    decode: impl Fn(&[f64]) -> P,
    to_kind: impl Fn(P) -> ControllerKind,
    train_specs: &[&[FlightSpec]; 2],
    train_per_group: usize,
    train_base: &[DroneGroupResults; 2],
    choose_specs: &[&[FlightSpec]; 2],
    choose_per_group: usize,
    choose_base: &[DroneGroupResults; 2],
    jobs: usize,
    n_quasi: usize,
    n_refine: usize,
) -> (P, [f64; 2]) {
    let top = run_search(dim, n_quasi, n_refine, TOP_K_CHOOSE, |u| {
        let kind = to_kind(decode(u));
        let mut total = 0.0;
        for d in 0..2 {
            let flat = run_fleet(train_specs[d], kind, 2000, jobs);
            let res = DroneGroupResults::from_flat(&Group::TRAIN, train_per_group, flat);
            total += train_loss(&res, &train_base[d]);
        }
        0.5 * total
    });

    let mut best_param = decode(&top[0].0);
    let mut best_key = (false, f64::INFINITY);
    let mut best_s = [f64::INFINITY; 2];
    for (u, _) in &top {
        let param = decode(u);
        let kind = to_kind(param);
        let mut all_feasible = true;
        let mut sum_metric = 0.0;
        let mut s_pair = [0.0; 2];
        for d in 0..2 {
            let flat = run_fleet(choose_specs[d], kind, 2000, jobs);
            let res = DroneGroupResults::from_flat(&Group::ALL, choose_per_group, flat);
            let (feas, metric) = choose_key(&res, &choose_base[d]);
            all_feasible &= feas;
            sum_metric += metric;
            s_pair[d] = composite_score_point(&res, &choose_base[d]);
        }
        let key = (all_feasible, 0.5 * sum_metric);
        let better = match (key.0, best_key.0) {
            (true, false) => true,
            (false, true) => false,
            _ => key.1 < best_key.1,
        };
        if better {
            best_key = key;
            best_param = param;
            best_s = s_pair;
        }
    }
    (best_param, best_s)
}

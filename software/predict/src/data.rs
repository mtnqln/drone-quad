//! Collect training/validation datasets from disjoint simulated flights.

use crate::{
    controller::{PredictController, RateGains},
    drones::{DroneConfig, Scenario, SimConfig},
    model::{AxisModel, BaseKind, Kind, PredictorWeights, HORIZON_TICKS, N_FEAT},
};
use simu::boucle::simuler;

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub x: [i16; N_FEAT],
    pub x_future: [i16; N_FEAT],
    /// True future angular velocity minus current filtered gyro, in mrad/s.
    pub target_mrad: f64,
    pub q_phys_q15: i32,
    pub u_now: i16,
    pub w_now: i16,
}

pub struct Dataset {
    pub rp: Vec<Sample>,
    pub yaw: Vec<Sample>,
}

/// Collect samples using baseline A (via zero-weight Linear so the ring buffer warms up).
pub fn collect(
    seed_base: u64,
    n_flights: usize,
    stride_ms: usize,
    sim: SimConfig,
    base_weights: PredictorWeights,
) -> Dataset {
    let mut rp = Vec::new();
    let mut yaw = Vec::new();

    let mut zero_lin = base_weights;
    zero_lin.rp.linear.w = [0; N_FEAT];
    zero_lin.yaw.linear.w = [0; N_FEAT];

    let tpm = sim.ticks_per_ms();
    let horizon = HORIZON_TICKS * tpm;
    let stride = stride_ms.max(1) * tpm;
    let scenarios = [Scenario::Tracking, Scenario::Gust, Scenario::Damaged];

    for i in 0..n_flights {
        let sc = scenarios[i % scenarios.len()];
        let cfg = DroneConfig::sample(seed_base, i as u64, sc, sim);
        let (essai, pilot) = cfg.build_trial(sim);
        let mut ctrl = PredictController::new(
            Kind::Linear,
            zero_lin,
            RateGains::DEFAULT,
            sim.loop_hz,
            true,
        );
        let cap = (essai.duree_us / 1000) as usize * tpm + 1;
        let mut true_omega: Vec<[f64; 3]> = Vec::with_capacity(cap);

        let res = simuler(&essai, sim.loop_hz, &mut ctrl, &pilot, None, |tour| {
            true_omega.push(tour.avant.omega);
        });
        if res.is_err() {
            continue;
        }
        let Some(trace) = ctrl.trace else {
            continue;
        };
        let n = trace.len().min(true_omega.len());
        if n <= horizon {
            continue;
        }
        let mut k = 0;
        while k + horizon < n {
            let t0 = &trace[k];
            let tf = &trace[k + horizon];
            if t0.valid && tf.valid {
                for (axis, (&tw, &gf)) in true_omega[k + horizon]
                    .iter()
                    .zip(&t0.gyro_filt)
                    .enumerate()
                {
                    if let (Some(x), Some(xf)) = (t0.features[axis], tf.features[axis]) {
                        let target_mrad = (tw - gf as f64) * 1000.0;
                        if target_mrad.is_finite() && target_mrad.abs() <= 4000.0 {
                            let s = Sample {
                                x,
                                x_future: xf,
                                target_mrad,
                                q_phys_q15: t0.q_phys_q15[axis],
                                u_now: t0.prev_effort_i16[axis],
                                w_now: x[0],
                            };
                            if axis < 2 {
                                rp.push(s);
                            } else {
                                yaw.push(s);
                            }
                        }
                    }
                }
            }
            k += stride;
        }
    }

    Dataset { rp, yaw }
}

/// Evaluate offline prediction RMSE (mrad/s) of a model on a dataset.
pub fn offline_rmse(kind: Kind, m: &AxisModel, data: &[Sample]) -> f64 {
    if data.is_empty() {
        return 0.0;
    }
    let mut sum_sq = 0.0;
    for s in data {
        let pred = crate::model::SafePredictor::eval_raw_features(
            kind,
            m,
            &s.x,
            s.q_phys_q15,
            s.u_now,
            s.w_now,
        ) as f64;
        let err = pred - s.target_mrad;
        sum_sq += err * err;
    }
    (sum_sq / data.len() as f64).sqrt()
}

/// Compute base prediction (B or C) for each sample, returning residual targets.
pub fn residuals(base: BaseKind, m: &AxisModel, data: &[Sample]) -> Vec<f64> {
    let kind = match base {
        BaseKind::Physics => Kind::Physics,
        BaseKind::Linear => Kind::Linear,
    };
    data.iter()
        .map(|s| {
            let b = crate::model::SafePredictor::eval_raw_features(
                kind,
                m,
                &s.x,
                s.q_phys_q15,
                s.u_now,
                s.w_now,
            ) as f64;
            s.target_mrad - b
        })
        .collect()
}

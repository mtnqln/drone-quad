//! Parallel (max 5 threads), deterministic flight evaluation and safety campaign.

use crate::{
    controller::{PredictController, RateGains},
    drones::{DroneConfig, Scenario, DT_S, LOOP_HZ},
    model::{Kind, PredictorWeights, HORIZON_TICKS, MAX_CORR_MRAD},
};
use simu::boucle::simuler;
use std::sync::atomic::{AtomicUsize, Ordering};

pub const MAX_THREADS: usize = 5;

#[derive(Clone, Copy, Debug, Default)]
pub struct FlightMetrics {
    pub pred_rmse_mrad: f64,
    pub rate_rmse_rad_s: f64,
    pub angle_rmse_deg: f64,
    pub gust_peak_deg: f64,
    pub gust_rmse_deg: f64,
    pub motor_activity: f64,
    pub crashed: bool,
    pub scenario: u8, // 0=Tracking, 1=Gust, 2=Damaged
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stat {
    pub mean: f64,
    pub std: f64,
}

impl Stat {
    pub fn from_vals(vals: &[f64]) -> Self {
        if vals.is_empty() {
            return Self::default();
        }
        let n = vals.len() as f64;
        let mean = vals.iter().sum::<f64>() / n;
        let var = vals.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / n;
        Self {
            mean,
            std: var.sqrt(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Summary {
    pub n_flights: usize,
    pub pred_rmse_mrad: Stat,
    pub rate_rmse_rad_s: Stat,
    pub angle_rmse_deg: Stat,
    pub gust_peak_deg: Stat,
    pub gust_rmse_deg: Stat,
    pub motor_activity: Stat,
    pub crashes: usize,
    pub crash_rate: f64,
    /// Binomial standard deviation of crash rate across seeds: sqrt(p*(1-p)/n).
    pub crash_std: f64,
}

impl Summary {
    pub fn from_flights(flights: &[FlightMetrics]) -> Self {
        let n = flights.len();
        if n == 0 {
            return Self::default();
        }
        let collect =
            |f: fn(&FlightMetrics) -> f64| -> Vec<f64> { flights.iter().map(f).collect() };
        let tracking: Vec<f64> = flights
            .iter()
            .filter(|f| f.scenario == 0)
            .map(|f| f.angle_rmse_deg)
            .collect();
        let gust_peak: Vec<f64> = flights
            .iter()
            .filter(|f| f.scenario == 1)
            .map(|f| f.gust_peak_deg)
            .collect();
        let gust_rmse: Vec<f64> = flights
            .iter()
            .filter(|f| f.scenario == 1)
            .map(|f| f.gust_rmse_deg)
            .collect();

        let crashes = flights.iter().filter(|f| f.crashed).count();
        let p = crashes as f64 / n as f64;
        let crash_std = (p * (1.0 - p) / n as f64).sqrt();

        Self {
            n_flights: n,
            pred_rmse_mrad: Stat::from_vals(&collect(|f| f.pred_rmse_mrad)),
            rate_rmse_rad_s: Stat::from_vals(&collect(|f| f.rate_rmse_rad_s)),
            angle_rmse_deg: if tracking.is_empty() {
                Stat::from_vals(&collect(|f| f.angle_rmse_deg))
            } else {
                Stat::from_vals(&tracking)
            },
            gust_peak_deg: if gust_peak.is_empty() {
                Stat::from_vals(&collect(|f| f.gust_peak_deg))
            } else {
                Stat::from_vals(&gust_peak)
            },
            gust_rmse_deg: if gust_rmse.is_empty() {
                Stat::from_vals(&collect(|f| f.gust_rmse_deg))
            } else {
                Stat::from_vals(&gust_rmse)
            },
            motor_activity: Stat::from_vals(&collect(|f| f.motor_activity)),
            crashes,
            crash_rate: p,
            crash_std,
        }
    }

    /// Composite tuning score (lower is better). Used ONLY on the tuning set.
    pub fn tune_score(&self) -> f64 {
        self.angle_rmse_deg.mean
            + 0.6 * self.gust_rmse_deg.mean
            + 0.05 * self.gust_peak_deg.mean
            + 20.0 * self.crash_rate
            + 0.01 * self.motor_activity.mean
    }
}

pub fn run_one_flight(
    cfg: &DroneConfig,
    kind: Kind,
    weights: &PredictorWeights,
    gains: RateGains,
    forced_output: Option<i16>,
    freeze_gyro_window: Option<(u64, u64)>,
) -> FlightMetrics {
    let (mut essai, pilot) = cfg.build_trial();
    if let Some((t0, t1)) = freeze_gyro_window {
        essai.injecteur = simu::capteurs::Injecteur::new(&[simu::capteurs::Panne::new(
            simu::capteurs::TypePanne::GyroFige,
            t0,
            t1,
        )]);
    }

    let mut ctrl = PredictController::new(kind, *weights, gains, true);
    ctrl.predictor.forced_output = forced_output;

    let n_cap = (essai.duree_us / 1000) as usize + 1;
    let mut true_omega: Vec<[f64; 3]> = Vec::with_capacity(n_cap);

    let mut angle_sq = 0.0f64;
    let mut gust_peak_rad = 0.0f64;
    let mut du_sq = 0.0f64;
    let mut prev_m = [0.0f64; 4];
    let mut have_m = false;
    let mut ticks = 0usize;
    let mut crashed = false;

    let res = simuler(&essai, LOOP_HZ, &mut ctrl, &pilot, None, |tour| {
        let ang_true = tour.avant.angles();
        let target_ang = tour.radio.axes;
        let er = ang_true[0] - target_ang[0];
        let ep = ang_true[1] - target_ang[1];
        let a_err2 = 0.5 * (er * er + ep * ep);
        angle_sq += a_err2;
        let peak = er.abs().max(ep.abs());
        if peak > gust_peak_rad {
            gust_peak_rad = peak;
        }

        if have_m {
            let s: f64 = tour
                .sortie
                .moteurs
                .iter()
                .zip(&prev_m)
                .map(|(a, b)| (a - b) * (a - b))
                .sum();
            du_sq += s;
        }
        prev_m = tour.sortie.moteurs;
        have_m = true;

        if tour.apres.au_sol || tour.apres.position[2] <= 0.02 || tour.apres.cos_inclinaison() < 0.0
        {
            crashed = true;
        }

        true_omega.push(tour.avant.omega);
        ticks += 1;
    });

    if res.is_err() {
        crashed = true;
    }

    let mut rate_sq = 0.0f64;
    let mut pred_sq = 0.0;
    let mut pred_n = 0usize;
    if let Some(trace) = &ctrl.trace {
        let n = trace.len().min(true_omega.len());
        for (k, tr) in trace.iter().take(n).enumerate() {
            for (&rt, &tw) in tr.rate_target.iter().zip(&true_omega[k]) {
                let re = rt as f64 - tw;
                rate_sq += re * re / 3.0;
            }
            if k >= 30 && k + HORIZON_TICKS < n {
                for ((&tw, &gf), &pm) in true_omega[k + HORIZON_TICKS]
                    .iter()
                    .zip(&tr.gyro_filt)
                    .zip(&tr.pred_delta_mrad)
                {
                    let target_mrad = (tw - gf as f64) * 1000.0;
                    let pred_mrad = pm as f64;
                    if target_mrad.is_finite() && target_mrad.abs() <= 4000.0 {
                        let e = pred_mrad - target_mrad;
                        pred_sq += e * e;
                        pred_n += 1;
                    }
                }
            }
        }
    }

    let t = ticks.max(1) as f64;
    let rad_to_deg = 180.0 / std::f64::consts::PI;
    let sc = match cfg.scenario {
        Scenario::Tracking => 0,
        Scenario::Gust => 1,
        Scenario::Damaged => 2,
    };
    let _ = DT_S;

    FlightMetrics {
        pred_rmse_mrad: if pred_n > 0 {
            (pred_sq / pred_n as f64).sqrt()
        } else {
            0.0
        },
        rate_rmse_rad_s: (rate_sq / t).sqrt(),
        angle_rmse_deg: (angle_sq / t).sqrt() * rad_to_deg,
        gust_peak_deg: gust_peak_rad * rad_to_deg,
        gust_rmse_deg: (angle_sq / t).sqrt() * rad_to_deg,
        // RMS motor step in permille per 1 ms tick.
        motor_activity: (du_sq / ticks.saturating_sub(1).max(1) as f64).sqrt() * 1000.0,
        crashed,
        scenario: sc,
    }
}

/// Evaluate a candidate across `n_flights` (1/3 Tracking, 1/3 Gust, 1/3 Damaged) with at most 5 threads.
pub fn eval_fleet(
    seed_base: u64,
    n_flights: usize,
    kind: Kind,
    weights: &PredictorWeights,
    gains: RateGains,
    forced_output: Option<i16>,
    freeze_gyro_window: Option<(u64, u64)>,
) -> Summary {
    let scenarios = [Scenario::Tracking, Scenario::Gust, Scenario::Damaged];
    let n_threads = MAX_THREADS
        .min(n_flights.max(1))
        .min(std::thread::available_parallelism().map_or(1, |n| n.get()));
    let next = AtomicUsize::new(0);

    let mut all: Vec<(usize, FlightMetrics)> = std::thread::scope(|s| {
        let handles: Vec<_> = (0..n_threads)
            .map(|_| {
                s.spawn(|| {
                    let mut local = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= n_flights {
                            break;
                        }
                        let cfg = DroneConfig::sample(seed_base, i as u64, scenarios[i % 3]);
                        let m = run_one_flight(
                            &cfg,
                            kind,
                            weights,
                            gains,
                            forced_output,
                            freeze_gyro_window,
                        );
                        local.push((i, m));
                    }
                    local
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("eval worker panicked"))
            .collect()
    });
    all.sort_unstable_by_key(|(i, _)| *i);
    let flights: Vec<FlightMetrics> = all.into_iter().map(|(_, m)| m).collect();
    Summary::from_flights(&flights)
}

/// Tune `(kp, ki, kd)` for one candidate on the tuning fleet.
pub fn tune_gains(
    tune_seed_base: u64,
    n_tune_flights: usize,
    kind: Kind,
    weights: &PredictorWeights,
) -> (RateGains, Summary) {
    let mut best_g = RateGains::DEFAULT;
    let mut best_s = eval_fleet(
        tune_seed_base,
        n_tune_flights,
        kind,
        weights,
        best_g,
        None,
        None,
    );
    let mut best_score = best_s.tune_score();

    // Stage 1: coarse grid over kp and kd.
    for &kp in &[0.08f32, 0.10, 0.12, 0.15, 0.18, 0.22] {
        for &kd in &[0.0f32, 0.0015, 0.003, 0.005] {
            let g = RateGains { kp, ki: 0.04, kd };
            let s = eval_fleet(tune_seed_base, n_tune_flights, kind, weights, g, None, None);
            let sc = s.tune_score();
            if sc < best_score {
                best_score = sc;
                best_g = g;
                best_s = s;
            }
        }
    }

    // Stage 2: refine ki and local kp/kd neighborhood.
    let (kp0, kd0) = (best_g.kp, best_g.kd);
    for &ki in &[0.02f32, 0.04, 0.07] {
        for &kp in &[(kp0 * 0.85).max(0.05), kp0, (kp0 * 1.15).min(0.30)] {
            for &kd in &[(kd0 - 0.001).max(0.0), kd0, (kd0 + 0.001).min(0.008)] {
                let g = RateGains { kp, ki, kd };
                let s = eval_fleet(tune_seed_base, n_tune_flights, kind, weights, g, None, None);
                let sc = s.tune_score();
                if sc < best_score {
                    best_score = sc;
                    best_g = g;
                    best_s = s;
                }
            }
        }
    }

    let _ = MAX_CORR_MRAD;
    (best_g, best_s)
}

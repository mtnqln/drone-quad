//! Parallel (max 5 threads), deterministic flight evaluation, paired bootstrap, and safety campaign.

use crate::{
    controller::{PredictController, RateGains},
    drones::{DroneConfig, Scenario, SimConfig},
    model::{Kind, PredictorWeights, HORIZON_TICKS, MAX_CORR_MRAD},
};
use simu::{alea::Alea, boucle::simuler};
use std::sync::atomic::{AtomicUsize, Ordering};

pub const MAX_THREADS: usize = 5;
pub const BOOTSTRAP_RESAMPLES: usize = 4_000;

#[derive(Clone, Copy, Debug, Default)]
pub struct FlightMetrics {
    pub pred_rmse_mrad: f64,
    pub rate_rmse_rad_s: f64,
    pub angle_rmse_deg: f64,
    pub gust_peak_deg: f64,
    pub gust_rmse_deg: f64,
    /// RMS motor step normalized to permille per 1 ms (comparable across 1 kHz and 2 kHz).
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
pub struct PairedStats {
    pub n: usize,
    pub mean_base: f64,
    pub mean_cand: f64,
    pub mean_diff_abs: f64,
    pub abs_ci_lo: f64,
    pub abs_ci_hi: f64,
    /// Relative percent change: 100 * (mean_cand - mean_base) / mean_base (negative = better).
    pub rel_pct: f64,
    pub rel_ci_lo: f64,
    pub rel_ci_hi: f64,
    /// Share of paired flights where cand < base (strictly lower error).
    pub share_better: f64,
}

/// Deterministic paired bootstrap over identical flights/drones/gusts.
pub fn paired_bootstrap(
    cand: &[FlightMetrics],
    base: &[FlightMetrics],
    scenario_filter: Option<u8>,
    metric: impl Fn(&FlightMetrics) -> f64,
    seed: u64,
) -> PairedStats {
    assert_eq!(cand.len(), base.len(), "paired slices must match length");
    let pairs: Vec<(f64, f64)> = cand
        .iter()
        .zip(base.iter())
        .filter(|(c, b)| {
            assert_eq!(c.scenario, b.scenario, "paired scenarios must match");
            scenario_filter.is_none_or(|sc| c.scenario == sc)
        })
        .map(|(c, b)| (metric(c), metric(b)))
        .collect();
    let n = pairs.len();
    if n == 0 {
        return PairedStats::default();
    }
    let nf = n as f64;
    let sum_c: f64 = pairs.iter().map(|p| p.0).sum();
    let sum_b: f64 = pairs.iter().map(|p| p.1).sum();
    let mean_cand = sum_c / nf;
    let mean_base = sum_b / nf;
    let mean_diff_abs = mean_cand - mean_base;
    let rel_pct = if mean_base.abs() > 1e-12 {
        100.0 * mean_diff_abs / mean_base
    } else {
        0.0
    };
    let better = pairs.iter().filter(|(c, b)| c < b).count();
    let share_better = better as f64 / nf;

    let mut rng = Alea::new(seed);
    let mut boot_abs = Vec::with_capacity(BOOTSTRAP_RESAMPLES);
    let mut boot_rel = Vec::with_capacity(BOOTSTRAP_RESAMPLES);
    for _ in 0..BOOTSTRAP_RESAMPLES {
        let mut sc = 0.0;
        let mut sb = 0.0;
        for _ in 0..n {
            let idx = rng.parmi(n);
            sc += pairs[idx].0;
            sb += pairs[idx].1;
        }
        let d = (sc - sb) / nf;
        boot_abs.push(d);
        let r = if sb.abs() > 1e-12 {
            100.0 * (sc - sb) / sb
        } else {
            0.0
        };
        boot_rel.push(r);
    }
    boot_abs.sort_by(|a, b| a.total_cmp(b));
    boot_rel.sort_by(|a, b| a.total_cmp(b));
    let lo_i = ((BOOTSTRAP_RESAMPLES - 1) as f64 * 0.025).floor() as usize;
    let hi_i = ((BOOTSTRAP_RESAMPLES - 1) as f64 * 0.975).ceil() as usize;

    PairedStats {
        n,
        mean_base,
        mean_cand,
        mean_diff_abs,
        abs_ci_lo: boot_abs[lo_i],
        abs_ci_hi: boot_abs[hi_i],
        rel_pct,
        rel_ci_lo: boot_rel[lo_i],
        rel_ci_hi: boot_rel[hi_i],
        share_better,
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

    /// Equal-activity error score: balanced tracking + gust RMSE (lower is better).
    pub fn err_score(&self) -> f64 {
        0.5 * self.angle_rmse_deg.mean + 0.5 * self.gust_rmse_deg.mean + 100.0 * self.crash_rate
    }
}

#[allow(clippy::too_many_arguments)]
pub fn run_one_flight(
    cfg: &DroneConfig,
    sim: SimConfig,
    kind: Kind,
    weights: &PredictorWeights,
    gains: RateGains,
    forced_output: Option<i16>,
    freeze_gyro_window: Option<(u64, u64)>,
) -> FlightMetrics {
    let (mut essai, pilot) = cfg.build_trial(sim);
    if let Some((t0, t1)) = freeze_gyro_window {
        essai.injecteur = simu::capteurs::Injecteur::new(&[simu::capteurs::Panne::new(
            simu::capteurs::TypePanne::GyroFige,
            t0,
            t1,
        )]);
    }

    let mut ctrl = PredictController::new(kind, *weights, gains, sim.loop_hz, true);
    ctrl.predictor.forced_output = forced_output;

    let tpm = sim.ticks_per_ms();
    let horizon = HORIZON_TICKS * tpm;
    let n_cap = (essai.duree_us / 1000) as usize * tpm + 1;
    let mut true_omega: Vec<[f64; 3]> = Vec::with_capacity(n_cap);

    let mut angle_sq = 0.0f64;
    let mut gust_peak_rad = 0.0f64;
    let mut du_sq = 0.0f64;
    let mut prev_m = [0.0f64; 4];
    let mut have_m = false;
    let mut ticks = 0usize;
    let mut crashed = false;

    let res = simuler(&essai, sim.loop_hz, &mut ctrl, &pilot, None, |tour| {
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
    let warm_skip = 30 * tpm;
    if let Some(trace) = &ctrl.trace {
        let n = trace.len().min(true_omega.len());
        for (k, tr) in trace.iter().take(n).enumerate() {
            for (&rt, &tw) in tr.rate_target.iter().zip(&true_omega[k]) {
                let re = rt as f64 - tw;
                rate_sq += re * re / 3.0;
            }
            if k >= warm_skip && k + horizon < n {
                for ((&tw, &gf), &pm) in true_omega[k + horizon]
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
    let dt_ms = 1000.0 / sim.loop_hz as f64;
    let sc = match cfg.scenario {
        Scenario::Tracking => 0,
        Scenario::Gust => 1,
        Scenario::Damaged => 2,
    };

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
        // RMS motor step in permille per 1 ms (equals permille/tick at 1 kHz).
        motor_activity: (du_sq / ticks.saturating_sub(1).max(1) as f64).sqrt() * 1000.0 / dt_ms,
        crashed,
        scenario: sc,
    }
}

/// Evaluate a candidate across `n_flights` returning ordered per-flight metrics (for paired tests).
#[allow(clippy::too_many_arguments)]
pub fn eval_fleet_flights(
    seed_base: u64,
    n_flights: usize,
    sim: SimConfig,
    kind: Kind,
    weights: &PredictorWeights,
    gains: RateGains,
    forced_output: Option<i16>,
    freeze_gyro_window: Option<(u64, u64)>,
) -> Vec<FlightMetrics> {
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
                        let cfg = DroneConfig::sample(seed_base, i as u64, scenarios[i % 3], sim);
                        let m = run_one_flight(
                            &cfg,
                            sim,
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
    all.into_iter().map(|(_, m)| m).collect()
}

#[allow(clippy::too_many_arguments)]
pub fn eval_fleet(
    seed_base: u64,
    n_flights: usize,
    sim: SimConfig,
    kind: Kind,
    weights: &PredictorWeights,
    gains: RateGains,
    forced_output: Option<i16>,
    freeze_gyro_window: Option<(u64, u64)>,
) -> Summary {
    let flights = eval_fleet_flights(
        seed_base,
        n_flights,
        sim,
        kind,
        weights,
        gains,
        forced_output,
        freeze_gyro_window,
    );
    Summary::from_flights(&flights)
}

#[derive(Clone, Copy, Debug)]
pub struct TunePoint {
    pub gains: RateGains,
    pub summary: Summary,
}

/// Sweep `angle_kp` for baseline A on the tuning fleet to determine its stability ceiling.
pub fn find_a_stable_angle_kp(
    tune_seed_base: u64,
    n_tune_flights: usize,
    sim: SimConfig,
    weights: &PredictorWeights,
) -> (f32, Vec<(f32, Summary)>) {
    let candidates = [3.0f32, 4.5, 6.0, 7.5, 9.0, 11.0, 13.0, 15.0, 18.0];
    let mut rows = Vec::with_capacity(candidates.len());
    let mut best_err = f64::INFINITY;
    for &akp in &candidates {
        let g = RateGains {
            angle_kp: akp,
            ..RateGains::DEFAULT
        };
        let s = eval_fleet(
            tune_seed_base,
            n_tune_flights,
            sim,
            Kind::None,
            weights,
            g,
            None,
            None,
        );
        if s.crashes == 0 {
            best_err = best_err.min(s.err_score());
        }
        rows.push((akp, s));
    }
    // Stable = zero crashes and error within 1.25x of A's minimum error across angle_kp.
    // (Captures the point before phase lag induces overshoot/oscillation or crashes.)
    let mut max_stable = 4.5f32;
    for &(akp, s) in &rows {
        if s.crashes == 0 && s.err_score() <= best_err * 1.25 {
            max_stable = akp;
        }
    }
    (max_stable, rows)
}

/// Two-stage widened search over `(angle_kp, kp, ki, kd)` for one candidate.
/// Stage 1 scans `(angle_kp, kp, kd)` on `tune_seed_stage1` (also building Pareto cloud).
/// Stage 2 refines widened `ki` and fine `kd` around the best equal-activity point on `tune_seed_stage2`.
#[allow(clippy::too_many_arguments)]
pub fn tune_equal_activity(
    tune_seed_stage1: u64,
    n_stage1: usize,
    tune_seed_stage2: u64,
    n_stage2: usize,
    sim: SimConfig,
    kind: Kind,
    weights: &PredictorWeights,
    angle_kp_max: f32,
    activity_limit_s1: f64,
    activity_limit_s2: f64,
    activity_caps_for_pareto: &[f64],
) -> (TunePoint, TunePoint, Vec<(f64, Option<TunePoint>)>) {
    let all_akp = [3.5f32, 4.5, 6.0, 8.0, 10.5, 13.5, 16.5];
    let akps: Vec<f32> = all_akp
        .iter()
        .copied()
        .filter(|&a| a <= angle_kp_max + 1e-4)
        .collect();
    let kps = [0.06f32, 0.09, 0.12, 0.16, 0.21];
    let kds = [0.0f32, 0.002];

    let mut cloud: Vec<TunePoint> = Vec::new();
    for &akp in &akps {
        for &kp in &kps {
            for &kd in &kds {
                let g = RateGains {
                    angle_kp: akp,
                    kp,
                    ki: 0.07,
                    kd,
                };
                let s = eval_fleet(
                    tune_seed_stage1,
                    n_stage1,
                    sim,
                    kind,
                    weights,
                    g,
                    None,
                    None,
                );
                cloud.push(TunePoint {
                    gains: g,
                    summary: s,
                });
            }
        }
    }

    // Also probe A's exact default gains so A is always feasible under its own cap.
    let s_def = eval_fleet(
        tune_seed_stage1,
        n_stage1,
        sim,
        kind,
        weights,
        RateGains::DEFAULT,
        None,
        None,
    );
    cloud.push(TunePoint {
        gains: RateGains::DEFAULT,
        summary: s_def,
    });

    // Pick best Stage 1 feasible point (activity <= limit, zero crashes) and best unconstrained.
    let best_in_cap = |pts: &[TunePoint], cap: f64| -> Option<TunePoint> {
        pts.iter()
            .copied()
            .filter(|p| p.summary.crashes == 0 && p.summary.motor_activity.mean <= cap)
            .min_by(|a, b| a.summary.err_score().total_cmp(&b.summary.err_score()))
    };
    let best_any = |pts: &[TunePoint]| -> TunePoint {
        pts.iter()
            .copied()
            .min_by(|a, b| a.summary.err_score().total_cmp(&b.summary.err_score()))
            .expect("non-empty cloud")
    };

    let seed_eq = best_in_cap(&cloud, activity_limit_s1).unwrap_or_else(|| {
        cloud
            .iter()
            .copied()
            .min_by(|a, b| {
                a.summary
                    .motor_activity
                    .mean
                    .total_cmp(&b.summary.motor_activity.mean)
            })
            .expect("non-empty")
    });
    let seed_free = best_any(&cloud);

    // Stage 2: refine widened ki (0.02..0.65) and fine kd (0.0..0.008) on stage2 tune fleet
    // (for nominal 1 kHz, stage2 is OLD_FINAL_SEED_BASE, already seen in Round 1!).
    let mut refine_cloud: Vec<TunePoint> = Vec::new();
    let kis = [0.02f32, 0.04, 0.07, 0.12, 0.20, 0.30, 0.45, 0.65];
    let fine_kds = [0.0f32, 0.0003, 0.0008, 0.0015, 0.003, 0.006];

    let mut stage2_candidates: Vec<RateGains> = Vec::new();
    stage2_candidates.push(seed_eq.gains);
    stage2_candidates.push(seed_free.gains);
    stage2_candidates.push(RateGains::DEFAULT);
    for &ki in &kis {
        stage2_candidates.push(RateGains {
            ki,
            ..seed_eq.gains
        });
        if (seed_free.gains.kp - seed_eq.gains.kp).abs() > 1e-4 {
            stage2_candidates.push(RateGains {
                ki,
                ..seed_free.gains
            });
        }
    }
    for &kd in &fine_kds {
        stage2_candidates.push(RateGains {
            kd,
            ..seed_eq.gains
        });
    }
    for &akp in &akps {
        if (akp - seed_eq.gains.angle_kp).abs() > 0.1 {
            stage2_candidates.push(RateGains {
                angle_kp: akp,
                ..seed_eq.gains
            });
        }
    }

    stage2_candidates.dedup_by(|a, b| {
        (a.angle_kp - b.angle_kp).abs() < 1e-4
            && (a.kp - b.kp).abs() < 1e-4
            && (a.ki - b.ki).abs() < 1e-4
            && (a.kd - b.kd).abs() < 1e-5
    });

    for g in stage2_candidates {
        let s = eval_fleet(
            tune_seed_stage2,
            n_stage2,
            sim,
            kind,
            weights,
            g,
            None,
            None,
        );
        refine_cloud.push(TunePoint {
            gains: g,
            summary: s,
        });
    }

    let best_ki_eq = best_in_cap(&refine_cloud, activity_limit_s2);
    let mut final_eq = best_ki_eq.unwrap_or_else(|| {
        refine_cloud
            .iter()
            .copied()
            .min_by(|a, b| {
                a.summary
                    .motor_activity
                    .mean
                    .total_cmp(&b.summary.motor_activity.mean)
            })
            .expect("non-empty")
    });

    // Local cross-refinement combining best ki with neighbor angle_kp / kp / kd.
    let mut comb = Vec::new();
    for &akp in &akps {
        comb.push(RateGains {
            angle_kp: akp,
            ..final_eq.gains
        });
    }
    for &kp in &[0.06f32, 0.08, 0.10, 0.12, 0.15, 0.18, 0.22] {
        comb.push(RateGains {
            kp,
            ..final_eq.gains
        });
    }
    for &kd in &[0.0f32, 0.0005, 0.0015, 0.003] {
        comb.push(RateGains {
            kd,
            ..final_eq.gains
        });
    }
    for g in comb {
        let s = eval_fleet(
            tune_seed_stage2,
            n_stage2,
            sim,
            kind,
            weights,
            g,
            None,
            None,
        );
        let tp = TunePoint {
            gains: g,
            summary: s,
        };
        if s.crashes == 0
            && s.motor_activity.mean <= activity_limit_s2
            && s.err_score() < final_eq.summary.err_score()
        {
            final_eq = tp;
        }
        refine_cloud.push(tp);
    }

    let final_free = best_any(&refine_cloud);
    let pareto: Vec<(f64, Option<TunePoint>)> = activity_caps_for_pareto
        .iter()
        .map(|&cap| (cap, best_in_cap(&cloud, cap)))
        .collect();

    let _ = MAX_CORR_MRAD;
    (final_eq, final_free, pareto)
}

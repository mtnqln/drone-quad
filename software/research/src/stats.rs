//! Paired statistics, 95% confidence intervals, and motor-activity helpers.

/// Summary of a paired sample `diffs[i] = candidate[i] - baseline[i]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairedStats {
    pub n: usize,
    pub base_mean: f64,
    pub cand_mean: f64,
    pub diff_mean: f64,
    pub diff_ci95_lo: f64,
    pub diff_ci95_hi: f64,
    /// Relative change `(cand_mean - base_mean) / base_mean` in percent (paired CI).
    pub pct_mean: f64,
    pub pct_ci95_lo: f64,
    pub pct_ci95_hi: f64,
}

/// Two-sided Student-t critical value `t_{0.975, df}` for 95% CI.
pub fn t_crit_95(df: usize) -> f64 {
    const TABLE: &[(usize, f64)] = &[
        (1, 12.706),
        (2, 4.303),
        (3, 3.182),
        (4, 2.776),
        (5, 2.571),
        (6, 2.447),
        (7, 2.365),
        (8, 2.306),
        (9, 2.262),
        (10, 2.228),
        (15, 2.131),
        (20, 2.086),
        (25, 2.060),
        (30, 2.042),
        (39, 2.023),
        (40, 2.021),
        (50, 2.009),
        (59, 2.001),
        (60, 2.000),
        (80, 1.990),
        (100, 1.984),
        (119, 1.980),
        (120, 1.980),
        (200, 1.972),
    ];
    if df == 0 {
        return f64::NAN;
    }
    if df >= 1000 {
        return 1.960;
    }
    let mut prev = TABLE[0];
    if df <= prev.0 {
        return prev.1;
    }
    for &cur in &TABLE[1..] {
        if df <= cur.0 {
            let frac = (df - prev.0) as f64 / (cur.0 - prev.0) as f64;
            return prev.1 + frac * (cur.1 - prev.1);
        }
        prev = cur;
    }
    1.960
}

pub fn mean(xs: &[f64]) -> f64 {
    if xs.is_empty() {
        return f64::NAN;
    }
    xs.iter().sum::<f64>() / xs.len() as f64
}

pub fn sample_std(xs: &[f64], m: f64) -> f64 {
    if xs.len() < 2 {
        return 0.0;
    }
    let var = xs.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / (xs.len() - 1) as f64;
    var.sqrt()
}

/// Paired comparison using Student-t 95% CI on `candidate - baseline`.
/// Relative percent CI scales the paired difference CI by `100 / base_mean`
/// (with zero guard if `base_mean.abs() < 1e-12`).
pub fn paired_ci95(baseline: &[f64], candidate: &[f64]) -> PairedStats {
    assert_eq!(baseline.len(), candidate.len(), "paired slices must match");
    let n = baseline.len();
    assert!(n >= 2, "need at least 2 paired samples");
    let base_mean = mean(baseline);
    let cand_mean = mean(candidate);
    let diffs: Vec<f64> = baseline
        .iter()
        .zip(candidate.iter())
        .map(|(b, c)| c - b)
        .collect();
    let diff_mean = mean(&diffs);
    let sd = sample_std(&diffs, diff_mean);
    let half = t_crit_95(n - 1) * sd / (n as f64).sqrt();
    let diff_ci95_lo = diff_mean - half;
    let diff_ci95_hi = diff_mean + half;
    let (pct_mean, pct_ci95_lo, pct_ci95_hi) = if base_mean.abs() > 1e-12 {
        let s = 100.0 / base_mean;
        if s >= 0.0 {
            (diff_mean * s, diff_ci95_lo * s, diff_ci95_hi * s)
        } else {
            (diff_mean * s, diff_ci95_hi * s, diff_ci95_lo * s)
        }
    } else {
        (0.0, 0.0, 0.0)
    };
    PairedStats {
        n,
        base_mean,
        cand_mean,
        diff_mean,
        diff_ci95_lo,
        diff_ci95_hi,
        pct_mean,
        pct_ci95_lo,
        pct_ci95_hi,
    }
}

/// Wilson score 95% confidence interval for a binomial proportion `k / n`.
pub fn wilson_ci95(k: usize, n: usize) -> (f64, f64) {
    if n == 0 {
        return (0.0, 1.0);
    }
    let z = 1.959_963_984_540_054;
    let nf = n as f64;
    let p = k as f64 / nf;
    let z2 = z * z;
    let den = 1.0 + z2 / nf;
    let center = (p + z2 / (2.0 * nf)) / den;
    let half = z * ((p * (1.0 - p) / nf + z2 / (4.0 * nf * nf)).sqrt()) / den;
    ((center - half).max(0.0), (center + half).min(1.0))
}

/// Tracks step-to-step motor-command RMS activity (`du_rms`) and mean spread.
#[derive(Clone, Copy, Debug, Default)]
pub struct ActivityMeter {
    prev: Option<[f64; 4]>,
    du2_sum: f64,
    spread2_sum: f64,
    count: u64,
}

impl ActivityMeter {
    pub fn push(&mut self, motors: [f64; 4]) {
        if let Some(p) = self.prev {
            for i in 0..4 {
                let d = motors[i] - p[i];
                self.du2_sum += d * d;
            }
            let m = 0.25 * (motors[0] + motors[1] + motors[2] + motors[3]);
            for &u in &motors {
                let s = u - m;
                self.spread2_sum += s * s;
            }
            self.count += 1;
        }
        self.prev = Some(motors);
    }

    /// RMS per-motor step-to-step change (unitless motor fraction per step).
    pub fn du_rms(&self) -> f64 {
        if self.count == 0 {
            0.0
        } else {
            (self.du2_sum / (4.0 * self.count as f64)).sqrt()
        }
    }

    /// RMS deviation of a motor command around the mean of all four motors.
    pub fn spread_rms(&self) -> f64 {
        if self.count == 0 {
            0.0
        } else {
            (self.spread2_sum / (4.0 * self.count as f64)).sqrt()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paired_ci_constant_shift() {
        let base = vec![10.0; 20];
        let cand = vec![9.0; 20];
        let s = paired_ci95(&base, &cand);
        assert!((s.diff_mean - (-1.0)).abs() < 1e-12);
        assert!((s.diff_ci95_lo - (-1.0)).abs() < 1e-12);
        assert!((s.diff_ci95_hi - (-1.0)).abs() < 1e-12);
        assert!((s.pct_mean - (-10.0)).abs() < 1e-12);
    }

    #[test]
    fn paired_ci_known_variance() {
        let base = [10.0, 10.0, 10.0, 10.0];
        let cand = [8.0, 9.0, 10.0, 11.0];
        let s = paired_ci95(&base, &cand);
        // diffs = [-2, -1, 0, +1], mean = -0.5, var = 5/3, sd = sqrt(5/3)
        let expected_half = t_crit_95(3) * (5.0_f64 / 3.0).sqrt() / 2.0;
        assert!((s.diff_mean - (-0.5)).abs() < 1e-12);
        assert!((s.diff_ci95_hi - (-0.5 + expected_half)).abs() < 1e-12);
        assert!((s.diff_ci95_lo - (-0.5 - expected_half)).abs() < 1e-12);
    }

    #[test]
    fn zero_baseline_pct_safe() {
        let base = [0.0, 0.0, 0.0];
        let cand = [0.1, 0.2, 0.3];
        let s = paired_ci95(&base, &cand);
        assert_eq!(s.pct_mean, 0.0);
        assert_eq!(s.pct_ci95_lo, 0.0);
        assert_eq!(s.pct_ci95_hi, 0.0);
    }

    #[test]
    fn wilson_bounds() {
        let (lo, hi) = wilson_ci95(0, 120);
        assert_eq!(lo, 0.0);
        assert!(hi > 0.02 && hi < 0.04);
        let (lo2, hi2) = wilson_ci95(120, 120);
        assert!(lo2 > 0.96 && lo2 < 0.98);
        assert_eq!(hi2, 1.0);
    }

    #[test]
    fn activity_meter_values() {
        let mut m = ActivityMeter::default();
        m.push([0.5, 0.5, 0.5, 0.5]);
        m.push([0.6, 0.4, 0.6, 0.4]);
        assert!((m.du_rms() - 0.1).abs() < 1e-12);
        assert!((m.spread_rms() - 0.1).abs() < 1e-12);
    }
}

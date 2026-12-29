//! Paired bootstrap confidence intervals, composite score, and 5-part acceptance rule.

use crate::{
    fleets::{Attack, Group},
    sim::FlightResult,
};
use simu::alea::Alea;

pub const BOOTSTRAP_RESAMPLES: usize = 4_000;

#[derive(Clone, Copy, Debug, Default)]
pub struct PairedCi {
    pub n: usize,
    pub mean_base: f64,
    pub mean_cand: f64,
    /// Relative change in percent: `100 * (cand - base) / base` (negative is better for lower-is-better metrics).
    pub rel_pct: f64,
    /// Lower bound of paired 95% bootstrap CI of `rel_pct`.
    pub ci_lo: f64,
    /// Upper bound of paired 95% bootstrap CI of `rel_pct`.
    pub ci_hi: f64,
    /// Share of paired flights (or bootstrap draws for composite) where candidate beats baseline.
    pub win_share: f64,
}

/// Flight results grouped by the 8 standard contest groups.
#[derive(Clone, Debug, Default)]
pub struct DroneGroupResults {
    pub by_group: [Vec<FlightResult>; 8],
}

impl DroneGroupResults {
    pub fn from_flat(groups: &[Group], per_group: usize, flat: Vec<FlightResult>) -> Self {
        let mut out = Self::default();
        for (gi, &g) in groups.iter().enumerate() {
            let start = gi * per_group;
            let end = (start + per_group).min(flat.len());
            if start < end {
                out.by_group[g.index()] = flat[start..end].to_vec();
            }
        }
        out
    }

    pub fn group(&self, g: Group) -> &[FlightResult] {
        &self.by_group[g.index()]
    }

    pub fn crashes_by_group(&self) -> [usize; 8] {
        std::array::from_fn(|i| self.by_group[i].iter().filter(|r| r.crashed).count())
    }

    pub fn total_crashes(&self) -> usize {
        self.crashes_by_group().iter().sum()
    }

    pub fn mean_gust_err(&self) -> f64 {
        mean_of(self.group(Group::Gust), |r| r.gust_err_deg)
    }

    pub fn mean_delay_ms(&self) -> f64 {
        mean_of(self.group(Group::Step), |r| r.delay_ms)
    }

    pub fn mean_delay_old_ms(&self) -> f64 {
        mean_of(self.group(Group::Step), |r| r.delay_old_ms)
    }

    pub fn mean_angle_err(&self, g: Group) -> f64 {
        mean_of(self.group(g), |r| r.angle_err_deg)
    }

    pub fn mean_overshoot_pct(&self) -> f64 {
        mean_of(self.group(Group::Step), |r| r.overshoot_pct)
    }

    pub fn mean_wobble(&self) -> f64 {
        mean_of(self.group(Group::Descent), |r| r.wobble_rad_s)
    }

    pub fn mean_wobble_real(&self) -> f64 {
        mean_of(self.group(Group::DescentReal), |r| r.wobble_rad_s)
    }

    pub fn mean_motor_act_gust(&self) -> f64 {
        mean_of(self.group(Group::Gust), |r| r.motor_act_du_ms)
    }

    /// Mean motor activity (`dU/ms`) across all non-empty flight groups.
    pub fn mean_motor_act(&self) -> f64 {
        let (mut sum, mut cnt) = (0.0, 0usize);
        for g in &self.by_group {
            for r in g {
                sum += r.motor_act_du_ms;
                cnt += 1;
            }
        }
        if cnt > 0 {
            sum / cnt as f64
        } else {
            0.0
        }
    }

    pub fn fallback_count(&self) -> usize {
        self.by_group
            .iter()
            .flat_map(|v| v.iter())
            .filter(|r| r.fell_back)
            .count()
    }

    pub fn total_flights(&self) -> usize {
        self.by_group.iter().map(Vec::len).sum()
    }

    pub fn mean_adapt_updates(&self) -> f64 {
        let (mut sum, mut cnt) = (0.0, 0usize);
        for g in &self.by_group {
            for r in g {
                sum += f64::from(r.adapt_updates);
                cnt += 1;
            }
        }
        if cnt > 0 {
            sum / cnt as f64
        } else {
            0.0
        }
    }

    pub fn mean_g_hat_ratio(&self) -> f64 {
        let (mut sum, mut cnt) = (0.0, 0usize);
        for g in &self.by_group {
            for r in g {
                if r.g_hat_ratio > 0.0 {
                    sum += r.g_hat_ratio;
                    cnt += 1;
                }
            }
        }
        if cnt > 0 {
            sum / cnt as f64
        } else {
            1.0
        }
    }

    pub fn mean_tau_hat_s(&self) -> f64 {
        let (mut sum, mut cnt) = (0.0, 0usize);
        for g in &self.by_group {
            for r in g {
                if r.tau_hat_s > 0.0 {
                    sum += r.tau_hat_s;
                    cnt += 1;
                }
            }
        }
        if cnt > 0 {
            sum / cnt as f64
        } else {
            0.0
        }
    }
}

/// Attack flight results grouped by the 6 adversarial attacks.
#[derive(Clone, Debug, Default)]
pub struct DroneAttackResults {
    pub by_attack: [Vec<FlightResult>; 6],
}

impl DroneAttackResults {
    pub fn from_flat(per_attack: usize, flat: Vec<FlightResult>) -> Self {
        let mut out = Self::default();
        for a in Attack::ALL {
            let start = a.index() * per_attack;
            let end = (start + per_attack).min(flat.len());
            if start < end {
                out.by_attack[a.index()] = flat[start..end].to_vec();
            }
        }
        out
    }

    pub fn attack(&self, a: Attack) -> &[FlightResult] {
        &self.by_attack[a.index()]
    }

    pub fn crashes(&self, a: Attack) -> usize {
        self.attack(a).iter().filter(|r| r.crashed).count()
    }

    pub fn mean_angle_err(&self, a: Attack) -> f64 {
        mean_of(self.attack(a), |r| r.angle_err_deg)
    }
}

fn mean_of(xs: &[FlightResult], f: impl Fn(&FlightResult) -> f64) -> f64 {
    if xs.is_empty() {
        return 0.0;
    }
    xs.iter().map(f).sum::<f64>() / xs.len() as f64
}

fn composite_from_means(cand: [f64; 4], base: [f64; 4]) -> f64 {
    0.35 * (cand[0] / base[0].max(1e-9))
        + 0.25 * (cand[1] / base[1].max(1e-9))
        + 0.20 * ((cand[2] + 2.0) / (base[2] + 2.0).max(1e-9))
        + 0.20 * (cand[3] / base[3].max(1e-9))
}

/// Pre-registered composite score `S` using `Group::Descent` (lower is better; `Present = 1.000`).
pub fn composite_score_point(cand: &DroneGroupResults, base: &DroneGroupResults) -> f64 {
    composite_from_means(
        [
            cand.mean_gust_err(),
            cand.mean_delay_ms(),
            cand.mean_overshoot_pct(),
            cand.mean_wobble(),
        ],
        [
            base.mean_gust_err(),
            base.mean_delay_ms(),
            base.mean_overshoot_pct(),
            base.mean_wobble(),
        ],
    )
}

/// Composite score `S` using `Group::DescentReal` wobble (zero oracle crashes).
pub fn composite_score_point_real(cand: &DroneGroupResults, base: &DroneGroupResults) -> f64 {
    composite_from_means(
        [
            cand.mean_gust_err(),
            cand.mean_delay_ms(),
            cand.mean_overshoot_pct(),
            cand.mean_wobble_real(),
        ],
        [
            base.mean_gust_err(),
            base.mean_delay_ms(),
            base.mean_overshoot_pct(),
            base.mean_wobble_real(),
        ],
    )
}

/// Paired bootstrap 95% CI of composite score change `100 * (S - 1.0)` using `Group::DescentReal`.
pub fn composite_bootstrap_real(
    cand: &DroneGroupResults,
    base: &DroneGroupResults,
    seed: u64,
) -> PairedCi {
    composite_bootstrap_group(cand, base, Group::DescentReal, seed)
}

/// Paired bootstrap 95% CI of `100 * (S(cand) / S(base) - 1.0)` using `Group::DescentReal`.
pub fn composite_ratio_bootstrap_real(
    cand: &DroneGroupResults,
    other: &DroneGroupResults,
    base: &DroneGroupResults,
    seed: u64,
) -> PairedCi {
    let sc = composite_score_point_real(cand, base);
    let so = composite_score_point_real(other, base);
    let gust_c = cand.group(Group::Gust);
    let gust_o = other.group(Group::Gust);
    let gust_b = base.group(Group::Gust);
    let step_c = cand.group(Group::Step);
    let step_o = other.group(Group::Step);
    let step_b = base.group(Group::Step);
    let desc_c = cand.group(Group::DescentReal);
    let desc_o = other.group(Group::DescentReal);
    let desc_b = base.group(Group::DescentReal);
    let ng = gust_c.len().min(gust_o.len()).min(gust_b.len());
    let ns = step_c.len().min(step_o.len()).min(step_b.len());
    let nd = desc_c.len().min(desc_o.len()).min(desc_b.len());
    if ng == 0 || ns == 0 || nd == 0 {
        return PairedCi::default();
    }
    let mut rng = Alea::new(seed);
    let mut draws = Vec::with_capacity(BOOTSTRAP_RESAMPLES);
    let mut wins = 0usize;
    for _ in 0..BOOTSTRAP_RESAMPLES {
        let (mut gc, mut go, mut gb) = (0.0, 0.0, 0.0);
        for _ in 0..ng {
            let j = rng.parmi(ng);
            gc += gust_c[j].gust_err_deg;
            go += gust_o[j].gust_err_deg;
            gb += gust_b[j].gust_err_deg;
        }
        let (mut dc, mut d_o, mut db) = (0.0, 0.0, 0.0);
        let (mut oc, mut oo, mut ob) = (0.0, 0.0, 0.0);
        for _ in 0..ns {
            let j = rng.parmi(ns);
            dc += step_c[j].delay_ms;
            d_o += step_o[j].delay_ms;
            db += step_b[j].delay_ms;
            oc += step_c[j].overshoot_pct;
            oo += step_o[j].overshoot_pct;
            ob += step_b[j].overshoot_pct;
        }
        let (mut wc, mut wo, mut wb) = (0.0, 0.0, 0.0);
        for _ in 0..nd {
            let j = rng.parmi(nd);
            wc += desc_c[j].wobble_rad_s;
            wo += desc_o[j].wobble_rad_s;
            wb += desc_b[j].wobble_rad_s;
        }
        let b_arr = [
            gb / ng as f64,
            db / ns as f64,
            ob / ns as f64,
            wb / nd as f64,
        ];
        let s_c = composite_from_means(
            [
                gc / ng as f64,
                dc / ns as f64,
                oc / ns as f64,
                wc / nd as f64,
            ],
            b_arr,
        );
        let s_o = composite_from_means(
            [
                go / ng as f64,
                d_o / ns as f64,
                oo / ns as f64,
                wo / nd as f64,
            ],
            b_arr,
        );
        if s_c <= s_o {
            wins += 1;
        }
        draws.push(100.0 * (s_c - s_o) / s_o.max(1e-12));
    }
    draws.sort_unstable_by(f64::total_cmp);
    let lo_idx = (0.025 * BOOTSTRAP_RESAMPLES as f64) as usize;
    let hi_idx = ((0.975 * BOOTSTRAP_RESAMPLES as f64) as usize).min(BOOTSTRAP_RESAMPLES - 1);
    PairedCi {
        n: ng + ns + nd,
        mean_base: so,
        mean_cand: sc,
        rel_pct: 100.0 * (sc - so) / so.max(1e-12),
        ci_lo: draws[lo_idx],
        ci_hi: draws[hi_idx],
        win_share: wins as f64 / BOOTSTRAP_RESAMPLES as f64,
    }
}

/// Paired bootstrap 95% CI of relative percent change `100 * (cand - base) / base`.
pub fn paired_bootstrap(
    cand: &[FlightResult],
    base: &[FlightResult],
    metric: impl Fn(&FlightResult) -> f64,
    seed: u64,
) -> PairedCi {
    let n = cand.len().min(base.len());
    if n == 0 {
        return PairedCi::default();
    }
    let mut sum_c = 0.0;
    let mut sum_b = 0.0;
    let mut wins = 0usize;
    let mut pairs = Vec::with_capacity(n);
    for i in 0..n {
        let vc = metric(&cand[i]);
        let vb = metric(&base[i]);
        sum_c += vc;
        sum_b += vb;
        if vc < vb {
            wins += 1;
        }
        pairs.push((vc, vb));
    }
    let mean_cand = sum_c / n as f64;
    let mean_base = sum_b / n as f64;
    let rel_pct = if mean_base.abs() > 1e-12 {
        100.0 * (mean_cand - mean_base) / mean_base
    } else {
        0.0
    };

    let mut rng = Alea::new(seed);
    let mut draws = Vec::with_capacity(BOOTSTRAP_RESAMPLES);
    for _ in 0..BOOTSTRAP_RESAMPLES {
        let mut sc = 0.0;
        let mut sb = 0.0;
        for _ in 0..n {
            let (vc, vb) = pairs[rng.parmi(n)];
            sc += vc;
            sb += vb;
        }
        let d = if sb.abs() > 1e-12 {
            100.0 * (sc - sb) / sb
        } else {
            0.0
        };
        draws.push(d);
    }
    draws.sort_unstable_by(f64::total_cmp);
    let lo_idx = (0.025 * BOOTSTRAP_RESAMPLES as f64) as usize;
    let hi_idx = ((0.975 * BOOTSTRAP_RESAMPLES as f64) as usize).min(BOOTSTRAP_RESAMPLES - 1);

    PairedCi {
        n,
        mean_base,
        mean_cand,
        rel_pct,
        ci_lo: draws[lo_idx],
        ci_hi: draws[hi_idx],
        win_share: wins as f64 / n as f64,
    }
}

/// Paired bootstrap 95% CI of composite score change `100 * (S - 1.0)`.
pub fn composite_bootstrap(
    cand: &DroneGroupResults,
    base: &DroneGroupResults,
    seed: u64,
) -> PairedCi {
    composite_bootstrap_group(cand, base, Group::Descent, seed)
}

fn composite_bootstrap_group(
    cand: &DroneGroupResults,
    base: &DroneGroupResults,
    descent_group: Group,
    seed: u64,
) -> PairedCi {
    let s_point = if descent_group == Group::DescentReal {
        composite_score_point_real(cand, base)
    } else {
        composite_score_point(cand, base)
    };
    let gust_c = cand.group(Group::Gust);
    let gust_b = base.group(Group::Gust);
    let step_c = cand.group(Group::Step);
    let step_b = base.group(Group::Step);
    let desc_c = cand.group(descent_group);
    let desc_b = base.group(descent_group);

    let ng = gust_c.len().min(gust_b.len());
    let ns = step_c.len().min(step_b.len());
    let nd = desc_c.len().min(desc_b.len());
    if ng == 0 || ns == 0 || nd == 0 {
        return PairedCi {
            n: ng + ns + nd,
            mean_base: 1.0,
            mean_cand: s_point,
            rel_pct: 100.0 * (s_point - 1.0),
            ..PairedCi::default()
        };
    }

    let mut rng = Alea::new(seed);
    let mut draws = Vec::with_capacity(BOOTSTRAP_RESAMPLES);
    let mut wins = 0usize;
    for _ in 0..BOOTSTRAP_RESAMPLES {
        let (mut gc, mut gb) = (0.0, 0.0);
        for _ in 0..ng {
            let j = rng.parmi(ng);
            gc += gust_c[j].gust_err_deg;
            gb += gust_b[j].gust_err_deg;
        }
        let (mut dc, mut db, mut oc, mut ob) = (0.0, 0.0, 0.0, 0.0);
        for _ in 0..ns {
            let j = rng.parmi(ns);
            dc += step_c[j].delay_ms;
            db += step_b[j].delay_ms;
            oc += step_c[j].overshoot_pct;
            ob += step_b[j].overshoot_pct;
        }
        let (mut wc, mut wb) = (0.0, 0.0);
        for _ in 0..nd {
            let j = rng.parmi(nd);
            wc += desc_c[j].wobble_rad_s;
            wb += desc_b[j].wobble_rad_s;
        }
        let s = composite_from_means(
            [
                gc / ng as f64,
                dc / ns as f64,
                oc / ns as f64,
                wc / nd as f64,
            ],
            [
                gb / ng as f64,
                db / ns as f64,
                ob / ns as f64,
                wb / nd as f64,
            ],
        );
        if s < 1.0 {
            wins += 1;
        }
        draws.push(100.0 * (s - 1.0));
    }
    draws.sort_unstable_by(f64::total_cmp);
    let lo_idx = (0.025 * BOOTSTRAP_RESAMPLES as f64) as usize;
    let hi_idx = ((0.975 * BOOTSTRAP_RESAMPLES as f64) as usize).min(BOOTSTRAP_RESAMPLES - 1);

    PairedCi {
        n: ng + ns + nd,
        mean_base: 1.0,
        mean_cand: s_point,
        rel_pct: 100.0 * (s_point - 1.0),
        ci_lo: draws[lo_idx],
        ci_hi: draws[hi_idx],
        win_share: wins as f64 / BOOTSTRAP_RESAMPLES as f64,
    }
}

#[derive(Clone, Debug)]
pub struct Verdict {
    pub kept: bool,
    pub reasons: Vec<String>,
}

/// Evaluate all 5 pre-registered acceptance rules from README.md section 4.
/// Array index `0` = `grand-drone`, `1` = `petit-drone`.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_rule(
    cand_2k: &[DroneGroupResults; 2],
    base_2k: &[DroneGroupResults; 2],
    classic_2k: Option<&[DroneGroupResults; 2]>,
    cand_8k: &[DroneGroupResults; 2],
    base_8k: &[DroneGroupResults; 2],
    cand_atk: &[DroneAttackResults; 2],
    base_atk: &[DroneAttackResults; 2],
    ci_2k: &[PairedCi; 2],
    cycles_8k: Option<f64>,
) -> Verdict {
    let drone_names = [
        simu::params_generes::TOUS[0].nom,
        simu::params_generes::TOUS[1].nom,
    ];
    let mut reasons = Vec::new();

    // Rule 1: 95% CI upper bound <= -5.0% on both drones at 2 kHz, and point S <= Classic.
    for d in 0..2 {
        if ci_2k[d].ci_hi > -5.0 {
            reasons.push(format!(
                "rule 1 ({}): 95% CI hi {:.2}% > -5.0%",
                drone_names[d], ci_2k[d].ci_hi
            ));
        }
        if let Some(cls) = classic_2k {
            let s_cand = composite_score_point(&cand_2k[d], &base_2k[d]);
            let s_cls = composite_score_point(&cls[d], &base_2k[d]);
            if s_cand > s_cls + 1e-12 {
                reasons.push(format!(
                    "rule 1 ({}): S {:.4} worse than Classic {:.4}",
                    drone_names[d], s_cand, s_cls
                ));
            }
        }
    }

    // Rule 2: Crash count <= Present in EVERY ONE of the 7 groups on both drones at 2 kHz and 8 kHz.
    for (rate, c_set, b_set) in [("2k", cand_2k, base_2k), ("8k", cand_8k, base_8k)] {
        for d in 0..2 {
            let cc = c_set[d].crashes_by_group();
            let bc = b_set[d].crashes_by_group();
            for g in Group::ALL {
                if cc[g.index()] > bc[g.index()] {
                    reasons.push(format!(
                        "rule 2 ({} {} {}): crashes {} > Present {}",
                        drone_names[d],
                        rate,
                        g.name(),
                        cc[g.index()],
                        bc[g.index()]
                    ));
                }
            }
        }
    }

    // Rule 3: Mean motor activity (dU/ms) <= Present on both drones at 2 kHz and 8 kHz.
    for (rate, c_set, b_set) in [("2k", cand_2k, base_2k), ("8k", cand_8k, base_8k)] {
        for d in 0..2 {
            let ca = c_set[d].mean_motor_act();
            let ba = b_set[d].mean_motor_act();
            if ca > ba + 1e-12 {
                reasons.push(format!(
                    "rule 3 ({} {}): motor act {:.4} > Present {:.4} dU/ms",
                    drone_names[d], rate, ca, ba
                ));
            }
        }
    }

    // Rule 4: All 6 attacks on both drones: crashes <= Present and angle error <= +15%.
    for d in 0..2 {
        for a in Attack::ALL {
            let cc = cand_atk[d].crashes(a);
            let bc = base_atk[d].crashes(a);
            if cc > bc {
                reasons.push(format!(
                    "rule 4 ({} {}): crashes {} > Present {}",
                    drone_names[d],
                    a.name(),
                    cc,
                    bc
                ));
            }
            let ce = cand_atk[d].mean_angle_err(a);
            let be = base_atk[d].mean_angle_err(a);
            if be > 1e-9 {
                let pct = 100.0 * (ce - be) / be;
                if pct > 15.0 {
                    reasons.push(format!(
                        "rule 4 ({} {}): angle err {:+.1}% > +15.0%",
                        drone_names[d],
                        a.name(),
                        pct
                    ));
                }
            }
        }
    }

    // Rule 5: Cortex-M4F 8 kHz cycle budget (< 21,000 cycles/tick).
    match cycles_8k {
        Some(c) if c < 21_000.0 => {}
        Some(c) => reasons.push(format!("rule 5: M4F cycles {:.0} >= 21,000", c)),
        None => reasons.push("rule 5: M4F cycles not measured".to_string()),
    }

    Verdict {
        kept: reasons.is_empty(),
        reasons,
    }
}

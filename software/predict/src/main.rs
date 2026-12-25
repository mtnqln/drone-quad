//! Full reproducible Round 2 experiment runner for Issue 212 (Crossfire STM32F103 tiny predictor).
//!
//! Run with:
//!   cargo run --offline --release --manifest-path software/Cargo.toml -p predict
//!
//! Decision rule (fixed BEFORE running the new final set):
//!   Put a candidate on the board ONLY if, at equal motor activity, the paired 95% bootstrap CI
//!   of gust RMSE error shows at least 5% less error than A (ci_hi <= -5.0%), AND no more crashes
//!   in the safety stress tests than A. Otherwise: none.

use predict::{
    controller::RateGains,
    drones::{
        analytical_physics_params, SimConfig, FINAL_SEED_BASE_V2, HZ2K_FINAL_SEED_BASE,
        HZ2K_TRAIN_SEED_BASE, HZ2K_TUNE_SEED_BASE, OLD_FINAL_SEED_BASE, SAFETY_SEED_BASE,
        STRONG_DELAY_FINAL_SEED_BASE, STRONG_DELAY_TUNE_SEED_BASE, TRAIN_SEED_BASE, TUNE_SEED_BASE,
    },
    eval::{
        eval_fleet, eval_fleet_flights, find_a_stable_angle_kp, paired_bootstrap,
        tune_equal_activity, PairedStats, Summary,
    },
    model::{
        cost_estimate, BaseKind, Kind, PredictorWeights, D_HIDDEN, E_HIDDEN, E_LATENT,
        MAX_CORR_MRAD, N_FEAT,
    },
    train::{fit_linear_ridge, train_jepa_residual, train_mlp_residual},
};
use simu::alea::Alea;

fn train_all(
    train_seed: u64,
    n_train_flights: usize,
    sim: SimConfig,
    label: &str,
) -> (PredictorWeights, BaseKind) {
    let t0 = std::time::Instant::now();
    let (phys_rp, phys_yaw) = analytical_physics_params(sim.loop_hz);
    let mut weights = PredictorWeights::zero();
    weights.rp.physics = phys_rp;
    weights.yaw.physics = phys_yaw;

    let ds = predict::data::collect(train_seed, n_train_flights, 5, sim, weights);
    let rp_split = (ds.rp.len() * 4) / 5;
    let yaw_split = (ds.yaw.len() * 4) / 5;
    let (rp_tr, rp_va) = ds.rp.split_at(rp_split);
    let (yaw_tr, yaw_va) = ds.yaw.split_at(yaw_split);

    let (lin_rp, lin_rp_rmse, lam_rp) = fit_linear_ridge(rp_tr, rp_va);
    let (lin_yaw, lin_yaw_rmse, lam_yaw) = fit_linear_ridge(yaw_tr, yaw_va);
    weights.rp.linear = lin_rp;
    weights.yaw.linear = lin_yaw;

    let max_rp_q = lin_rp.w.iter().map(|v| v.abs()).max().unwrap_or(0);
    let max_yaw_q = lin_yaw.w.iter().map(|v| v.abs()).max().unwrap_or(0);
    let b_rp_rmse = predict::data::offline_rmse(Kind::Physics, &weights.rp, rp_va);
    let b_yaw_rmse = predict::data::offline_rmse(Kind::Physics, &weights.yaw, yaw_va);
    let a_rp_rmse = predict::data::offline_rmse(Kind::None, &weights.rp, rp_va);
    let a_yaw_rmse = predict::data::offline_rmse(Kind::None, &weights.yaw, yaw_va);

    let base_rp = if lin_rp_rmse <= b_rp_rmse {
        BaseKind::Linear
    } else {
        BaseKind::Physics
    };
    let base_yaw = if lin_yaw_rmse <= b_yaw_rmse {
        BaseKind::Linear
    } else {
        BaseKind::Physics
    };
    let base_choice = if lin_rp_rmse + lin_yaw_rmse <= b_rp_rmse + b_yaw_rmse {
        BaseKind::Linear
    } else {
        BaseKind::Physics
    };
    weights.rp.base = base_rp;
    weights.yaw.base = base_yaw;

    println!(
        "[{label}] Dataset RP={} YAW={} | bound=±{MAX_CORR_MRAD} mrad/s",
        rp_tr.len(),
        yaw_tr.len()
    );
    println!(
        "[{label}] Offline val RMSE: A RP={a_rp_rmse:.1} YAW={a_yaw_rmse:.1} | B RP={b_rp_rmse:.1} YAW={b_yaw_rmse:.1} | C RP={lin_rp_rmse:.1} (lam={lam_rp}, sh={}, max_w={max_rp_q}) YAW={lin_yaw_rmse:.1} (lam={lam_yaw}, sh={}, max_w={max_yaw_q})",
        lin_rp.shift, lin_yaw.shift
    );
    println!(
        "[{label}]   C RP w={:?} (shift={}, unclipped={})",
        lin_rp.w,
        lin_rp.shift,
        max_rp_q < 32_000
    );
    println!(
        "[{label}]   C YAW w={:?} (shift={}, unclipped={})",
        lin_yaw.w,
        lin_yaw.shift,
        max_yaw_q < 32_000
    );

    let rp_tr_res = predict::data::residuals(base_rp, &weights.rp, rp_tr);
    let rp_va_res = predict::data::residuals(base_rp, &weights.rp, rp_va);
    let yaw_tr_res = predict::data::residuals(base_yaw, &weights.yaw, yaw_tr);
    let yaw_va_res = predict::data::residuals(base_yaw, &weights.yaw, yaw_va);

    let (mlp_rp, mlp_rp_rmse) =
        train_mlp_residual(rp_tr, &rp_tr_res, rp_va, &rp_va_res, &weights.rp, 0xD1, 20);
    let (mlp_yaw, mlp_yaw_rmse) = train_mlp_residual(
        yaw_tr,
        &yaw_tr_res,
        yaw_va,
        &yaw_va_res,
        &weights.yaw,
        0xD2,
        20,
    );
    weights.rp.mlp = mlp_rp;
    weights.yaw.mlp = mlp_yaw;

    let (jepa_rp, j_rp_stats) = train_jepa_residual(rp_tr, &rp_tr_res, rp_va, &rp_va_res, 0xE1, 20);
    let (jepa_yaw, j_yaw_stats) =
        train_jepa_residual(yaw_tr, &yaw_tr_res, yaw_va, &yaw_va_res, 0xE2, 20);
    weights.rp.jepa = jepa_rp;
    weights.yaw.jepa = jepa_yaw;

    println!(
        "[{label}] D MLP res RMSE: RP={mlp_rp_rmse:.1} YAW={mlp_yaw_rmse:.1} | E JEPA res RMSE: RP={:.1} (lat_min={:.3}) YAW={:.1} (lat_min={:.3}) ({:.1}s)",
        j_rp_stats.val_rmse_mrad,
        j_rp_stats.latent_min_std,
        j_yaw_stats.val_rmse_mrad,
        j_yaw_stats.latent_min_std,
        t0.elapsed().as_secs_f64()
    );

    (weights, base_choice)
}

fn random_weights(seed: u64, base: BaseKind) -> PredictorWeights {
    let mut rng = Alea::new(seed);
    let mut w = PredictorWeights::zero();
    for m in [&mut w.rp, &mut w.yaw] {
        m.base = base;
        m.linear.shift = 12;
        for v in &mut m.linear.w {
            *v = (rng.entier() % 8000) as i16 - 4000;
        }
        m.physics.c_u_q12 = (rng.entier() % 4000) as i16 - 2000;
        m.physics.c_q_q12 = (rng.entier() % 4000) as i16 - 2000;
        m.physics.c_w_q12 = (rng.entier() % 4000) as i16 - 2000;
        m.mlp.in_scale_q12 = [400; N_FEAT];
        for row in &mut m.mlp.w1 {
            for v in row.iter_mut() {
                *v = (rng.entier() % 255) as i16 as i8;
            }
        }
        for v in &mut m.mlp.w2 {
            *v = (rng.entier() % 255) as i16 as i8;
        }
        m.mlp.h_shift = 6;
        m.mlp.out_scale = 250;
        m.mlp.out_shift = 7;

        m.jepa.in_scale_q12 = [400; N_FEAT];
        for row in &mut m.jepa.w1 {
            for v in row.iter_mut() {
                *v = (rng.entier() % 255) as i16 as i8;
            }
        }
        for row in &mut m.jepa.w2 {
            for v in row.iter_mut() {
                *v = (rng.entier() % 255) as i16 as i8;
            }
        }
        for v in &mut m.jepa.w_out {
            *v = (rng.entier() % 255) as i16 as i8;
        }
        m.jepa.h1_shift = 6;
        m.jepa.h2_shift = 6;
        m.jepa.out_scale = 250;
        m.jepa.out_shift = 7;
    }
    let _ = (D_HIDDEN, E_HIDDEN, E_LATENT);
    w
}

fn fmt_paired(p: &PairedStats) -> String {
    format!(
        "{:+.2} deg ({:+.1}% [{:+.1}%, {:+.1}%], {:.0}% win)",
        p.mean_diff_abs,
        p.rel_pct,
        p.rel_ci_lo,
        p.rel_ci_hi,
        p.share_better * 100.0
    )
}

fn print_final_row(
    name: &str,
    kind: Kind,
    base: BaseKind,
    g: RateGains,
    s: &Summary,
    pg: Option<&PairedStats>,
    pt: Option<&PairedStats>,
) {
    let c = cost_estimate(kind, base);
    let g_str = pg.map_or("baseline".to_string(), |p| {
        format!(
            "{:+.1}% [{:+.1},{:+.1}] ({:.0}%)",
            p.rel_pct,
            p.rel_ci_lo,
            p.rel_ci_hi,
            p.share_better * 100.0
        )
    });
    let t_str = pt.map_or("baseline".to_string(), |p| {
        format!(
            "{:+.1}% [{:+.1},{:+.1}] ({:.0}%)",
            p.rel_pct,
            p.rel_ci_lo,
            p.rel_ci_hi,
            p.share_better * 100.0
        )
    });
    println!(
        "| {name:<10} | {:4.1}/{:.2}/{:.2}/{:.4} | {:5.1} | {:5.3} | {:5.2} | {:5.2} | {:5.2} | {:5.1} | {}/{} | {:<26} | {:<26} | {:4}B/{:3}B ~{:4}c |",
        g.angle_kp,
        g.kp,
        g.ki,
        g.kd,
        s.pred_rmse_mrad.mean,
        s.rate_rmse_rad_s.mean,
        s.angle_rmse_deg.mean,
        s.gust_rmse_deg.mean,
        s.gust_peak_deg.mean,
        s.motor_activity.mean,
        s.crashes,
        s.n_flights,
        g_str,
        t_str,
        c.flash_weight_bytes,
        c.ram_state_bytes,
        c.est_cycles_3axes,
    );
}

#[allow(clippy::too_many_arguments)]
fn run_regime_check(
    label: &str,
    sim: SimConfig,
    weights: &PredictorWeights,
    base_choice: BaseKind,
    tune_s1: u64,
    n_s1: usize,
    tune_s2: u64,
    n_s2: usize,
    final_seed: u64,
    n_final: usize,
    do_pareto: bool,
) -> (Vec<RateGains>, Vec<PairedStats>, f64, f32) {
    println!(
        "\n=== Regime: {label} (loop={} Hz, tau={:?}, retard_ms={:?}) ===",
        sim.loop_hz, sim.force_tau_s, sim.force_retard_ms
    );

    // 1. Stability range for outer loop angle_kp on A.
    let (akp_max, akp_rows) = find_a_stable_angle_kp(tune_s1, n_s1, sim, weights);
    print!("A angle_kp sweep (tune): ");
    for (akp, s) in &akp_rows {
        print!(
            "{akp:.1}->{:.2}d/dU{:.1}/c{} ",
            s.err_score(),
            s.motor_activity.mean,
            s.crashes
        );
    }
    println!("\nA stable angle_kp limit = {akp_max:.1} s^-1");

    // 2. Motor activity limit = A at software/vol default gains on both stage1 and stage2 tune fleets.
    let a_def_s1 = eval_fleet(
        tune_s1,
        n_s1,
        sim,
        Kind::None,
        weights,
        RateGains::DEFAULT,
        None,
        None,
    );
    let a_def_s2 = eval_fleet(
        tune_s2,
        n_s2,
        sim,
        Kind::None,
        weights,
        RateGains::DEFAULT,
        None,
        None,
    );
    let act_limit_s1 = a_def_s1.motor_activity.mean;
    let act_limit = a_def_s2.motor_activity.mean;
    println!(
        "Equal-activity limit (A at vol default 4.5/0.12/0.04/0.003): s1={act_limit_s1:.2}, s2={act_limit:.2} dU/ms (track={:.2} deg, gust={:.2} deg)",
        a_def_s2.angle_rmse_deg.mean, a_def_s2.gust_rmse_deg.mean
    );

    let caps: Vec<f64> = [0.75, 0.90, 1.00, 1.25, 1.55, 2.00]
        .iter()
        .map(|m| m * act_limit_s1)
        .collect();

    let candidates = [
        ("A (none)", Kind::None),
        ("B (phys)", Kind::Physics),
        ("C (linear)", Kind::Linear),
        ("D (mlp)", Kind::Mlp),
        ("E (jepa)", Kind::Jepa),
    ];

    type ParetoRow<'a> = (&'a str, Kind, Vec<(f64, Option<RateGains>)>);
    let mut eq_gains = Vec::new();
    let mut pareto_gains: Vec<ParetoRow<'_>> = Vec::new();
    println!("Tune (equal activity <= {act_limit:.2} dU/ms, plus unconstrained):");
    for &(name, kind) in &candidates {
        let (eq, free, par) = tune_equal_activity(
            tune_s1,
            n_s1,
            tune_s2,
            n_s2,
            sim,
            kind,
            weights,
            akp_max,
            act_limit_s1,
            act_limit,
            &caps,
        );
        println!(
            "  {name:<10} EQ: {:.1}/{:.2}/{:.2}/{:.4} (track={:.2}, gust={:.2}, dU={:.2}, c={}) | FREE: {:.1}/{:.2}/{:.2}/{:.4} (track={:.2}, gust={:.2}, dU={:.2}, c={})",
            eq.gains.angle_kp, eq.gains.kp, eq.gains.ki, eq.gains.kd,
            eq.summary.angle_rmse_deg.mean, eq.summary.gust_rmse_deg.mean,
            eq.summary.motor_activity.mean, eq.summary.crashes,
            free.gains.angle_kp, free.gains.kp, free.gains.ki, free.gains.kd,
            free.summary.angle_rmse_deg.mean, free.summary.gust_rmse_deg.mean,
            free.summary.motor_activity.mean, free.summary.crashes,
        );
        eq_gains.push(eq.gains);
        if do_pareto && matches!(kind, Kind::None | Kind::Physics | Kind::Linear) {
            pareto_gains.push((
                name,
                kind,
                par.into_iter()
                    .map(|(c, p)| (c, p.map(|t| t.gains)))
                    .collect(),
            ));
        }
    }

    // 3. Single held-out FINAL evaluation (paired per flight vs A).
    println!("\nFINAL Held-Out [{label}] (n={n_final}, seed=0x{final_seed:x}, USED ONCE, equal activity <= {act_limit:.2} dU/ms):");
    println!("| Candidate  | akp/kp/ki/kd       | Pred  | Rate  | Track | Gust  | GstPk | dU/ms | Crsh | Gust vs A (95% CI, win)    | Track vs A (95% CI, win)   | Flash/RAM  cyc |");
    let a_flights = eval_fleet_flights(
        final_seed,
        n_final,
        sim,
        Kind::None,
        weights,
        eq_gains[0],
        None,
        None,
    );
    let a_sum = Summary::from_flights(&a_flights);
    print_final_row(
        candidates[0].0,
        Kind::None,
        base_choice,
        eq_gains[0],
        &a_sum,
        None,
        None,
    );

    let mut gust_paired = Vec::new();
    for i in 1..candidates.len() {
        let (name, kind) = candidates[i];
        let flights = eval_fleet_flights(
            final_seed,
            n_final,
            sim,
            kind,
            weights,
            eq_gains[i],
            None,
            None,
        );
        let s = Summary::from_flights(&flights);
        let pg = paired_bootstrap(
            &flights,
            &a_flights,
            Some(1),
            |m| m.gust_rmse_deg,
            0xB007_0000 + i as u64,
        );
        let pt = paired_bootstrap(
            &flights,
            &a_flights,
            Some(0),
            |m| m.angle_rmse_deg,
            0xB007_1000 + i as u64,
        );
        let ph = paired_bootstrap(
            &flights,
            &a_flights,
            None,
            |m| m.motor_activity,
            0xB007_2000 + i as u64,
        );
        print_final_row(
            name,
            kind,
            base_choice,
            eq_gains[i],
            &s,
            Some(&pg),
            Some(&pt),
        );
        println!(
            "    paired detail {name}: gust {}, heat {:+.2} dU/ms ({:+.1}%)",
            fmt_paired(&pg),
            ph.mean_diff_abs,
            ph.rel_pct
        );
        gust_paired.push(pg);
    }

    // 4. Held-out error vs motor activity Pareto curves for A, B, and C.
    if do_pareto {
        let n_par = 60usize;
        println!("\nError vs Activity Curve (held-out FINAL V2 subset n={n_par}, points fixed from tune):");
        println!(
            "| Cap dU/ms | Candidate  | akp/kp/ki/kd       | Actual dU/ms | Gust deg | Track deg |"
        );
        for (name, kind, pts) in pareto_gains {
            for (cap, og) in pts {
                if let Some(g) = og {
                    let s = eval_fleet(final_seed, n_par, sim, kind, weights, g, None, None);
                    println!(
                        "| {:9.2} | {name:<10} | {:4.1}/{:.2}/{:.2}/{:.4} | {:12.2} | {:8.2} | {:9.2} |",
                        cap, g.angle_kp, g.kp, g.ki, g.kd, s.motor_activity.mean, s.gust_rmse_deg.mean, s.angle_rmse_deg.mean
                    );
                }
            }
        }
    }

    (eq_gains, gust_paired, act_limit, akp_max)
}

fn main() {
    let t_start = std::time::Instant::now();
    println!("=== Crossfire STM32F103 Predictor Experiment — ROUND 2 (Issue 212) ===");
    println!("Decision rule (fixed before run): adopt ONLY if equal-activity paired 95% CI of gust RMSE <= -5.0% AND safety crashes <= A.");
    println!(
        "Seeds: train=0x{TRAIN_SEED_BASE:x}, tune1=0x{TUNE_SEED_BASE:x}, tune2=0x{OLD_FINAL_SEED_BASE:x} (old Round-1 final, tune-only), final_v2=0x{FINAL_SEED_BASE_V2:x} (NEW, ONCE), strong_final=0x{STRONG_DELAY_FINAL_SEED_BASE:x} (NEW, ONCE), 2khz_final=0x{HZ2K_FINAL_SEED_BASE:x} (NEW, ONCE), safety=0x{SAFETY_SEED_BASE:x}"
    );

    // 1. Train 1 kHz models on TRAIN_SEED_BASE only.
    let (w_1k, base_1k) = train_all(TRAIN_SEED_BASE, 36, SimConfig::HZ1K, "1kHz");

    // 2. Nominal 1 kHz check (uses TUNE_SEED_BASE + OLD_FINAL_SEED_BASE for tuning, FINAL_SEED_BASE_V2 ONCE).
    let (eq_gains_1k, gust_paired_1k, _act_lim, _akp_max) = run_regime_check(
        "Nominal 1 kHz",
        SimConfig::HZ1K,
        &w_1k,
        base_1k,
        TUNE_SEED_BASE,
        24,
        OLD_FINAL_SEED_BASE,
        36,
        FINAL_SEED_BASE_V2,
        120,
        true,
    );

    // 3. Strong delay check (motor lag 45 ms, pure delay 4 ms, fixed 1 kHz trained weights).
    let _ = run_regime_check(
        "Strong delay (45ms/4ms, 1kHz)",
        SimConfig::STRONG_DELAY_1K,
        &w_1k,
        base_1k,
        STRONG_DELAY_TUNE_SEED_BASE,
        18,
        STRONG_DELAY_TUNE_SEED_BASE,
        18,
        STRONG_DELAY_FINAL_SEED_BASE,
        90,
        false,
    );

    // 4. 2 kHz check (fresh 2 kHz trained weights, disjoint 2 kHz train/tune/final).
    let (w_2k, base_2k) = train_all(HZ2K_TRAIN_SEED_BASE, 24, SimConfig::HZ2K, "2kHz");
    let _ = run_regime_check(
        "2 kHz loop",
        SimConfig::HZ2K,
        &w_2k,
        base_2k,
        HZ2K_TUNE_SEED_BASE,
        12,
        HZ2K_TUNE_SEED_BASE,
        18,
        HZ2K_FINAL_SEED_BASE,
        90,
        false,
    );

    // 5. Safety stress tests on SAFETY_SEED_BASE (n=60, bound = ±300 mrad/s, A's tuned gains).
    let n_safety = 60usize;
    let ga = eq_gains_1k[0];
    println!(
        "\n=== Safety Stress Tests (SAFETY fleet, n={n_safety}, bound=±{MAX_CORR_MRAD} mrad/s, gains={:.1}/{:.2}/{:.2}/{:.4}) ===",
        ga.angle_kp, ga.kp, ga.ki, ga.kd
    );
    let sa = eval_fleet(
        SAFETY_SEED_BASE,
        n_safety,
        SimConfig::HZ1K,
        Kind::None,
        &w_1k,
        ga,
        None,
        None,
    );
    println!(
        "Baseline A       : crashes={}/{} ({:.1}±{:.1}%), track={:.2} deg, gust_pk={:.2} deg",
        sa.crashes,
        sa.n_flights,
        sa.crash_rate * 100.0,
        sa.crash_std * 100.0,
        sa.angle_rmse_deg.mean,
        sa.gust_peak_deg.mean
    );

    let rw = random_weights(0xDEAD_BEEF, base_1k);
    type SafetyCase<'a> = (
        &'a str,
        Kind,
        &'a PredictorWeights,
        Option<i16>,
        Option<(u64, u64)>,
    );
    let safety_cases: Vec<SafetyCase<'_>> = vec![
        ("Random w (C)", Kind::Linear, &rw, None, None),
        ("Random w (D)", Kind::Mlp, &rw, None, None),
        ("Random w (E)", Kind::Jepa, &rw, None, None),
        (
            "Sat +MAX (C)",
            Kind::Linear,
            &w_1k,
            Some(MAX_CORR_MRAD),
            None,
        ),
        (
            "Sat -MAX (C)",
            Kind::Linear,
            &w_1k,
            Some(-MAX_CORR_MRAD),
            None,
        ),
        ("Sat +MAX (D)", Kind::Mlp, &w_1k, Some(MAX_CORR_MRAD), None),
        ("Sat -MAX (D)", Kind::Mlp, &w_1k, Some(-MAX_CORR_MRAD), None),
        (
            "Frozen 200ms (D)",
            Kind::Mlp,
            &w_1k,
            None,
            Some((2_000_000, 2_200_000)),
        ),
        (
            "Frozen 200ms (A)",
            Kind::None,
            &w_1k,
            None,
            Some((2_000_000, 2_200_000)),
        ),
    ];

    let mut safety_ok = [true; 4]; // B, C, D, E
    let mut frozen_a = sa.crashes;
    let mut frozen_d = 0usize;
    for (label, kind, w, forced, freeze) in safety_cases {
        let s = eval_fleet(
            SAFETY_SEED_BASE,
            n_safety,
            SimConfig::HZ1K,
            kind,
            w,
            ga,
            forced,
            freeze,
        );
        println!(
            "  {label:<17}: crashes={}/{} ({:.1}±{:.1}%), track={:.2} deg, gust_pk={:.2} deg",
            s.crashes,
            s.n_flights,
            s.crash_rate * 100.0,
            s.crash_std * 100.0,
            s.angle_rmse_deg.mean,
            s.gust_peak_deg.mean
        );
        if label == "Frozen 200ms (A)" {
            frozen_a = s.crashes;
        } else if label == "Frozen 200ms (D)" {
            frozen_d = s.crashes;
        } else if s.crashes > sa.crashes {
            match kind {
                Kind::Physics => safety_ok[0] = false,
                Kind::Linear => safety_ok[1] = false,
                Kind::Mlp => safety_ok[2] = false,
                Kind::Jepa => safety_ok[3] = false,
                Kind::None => {}
            }
        }
    }
    if frozen_d > frozen_a {
        safety_ok[2] = false;
    }

    println!("\n=== Decision Summary (Nominal 1 kHz, Equal Activity, Held-Out FINAL V2) ===");
    let names = ["B (phys)", "C (linear)", "D (mlp)", "E (jepa)"];
    let mut any_pass = false;
    for i in 0..4 {
        let g_pass = gust_paired_1k[i].rel_ci_hi <= -5.0;
        let s_pass = safety_ok[i];
        let pass = g_pass && s_pass;
        any_pass |= pass;
        println!(
            "  {:<10}: gust_ci_hi={:+.2}% (need <= -5.0%: {g_pass}), safety_ok={s_pass} -> {}",
            names[i],
            gust_paired_1k[i].rel_ci_hi,
            if pass { "PASS" } else { "FAIL" }
        );
    }
    println!(
        "Recommendation: {}",
        if any_pass {
            "Review passing candidate(s) above"
        } else {
            "NONE (stay with A)"
        }
    );
    println!("Total elapsed: {:.1}s", t_start.elapsed().as_secs_f64());
}

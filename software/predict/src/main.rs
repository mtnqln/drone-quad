//! Full reproducible experiment runner for Issue 212 (Crossfire STM32F103 tiny predictor).
//!
//! Run with:
//!   cargo run --offline --release --manifest-path software/Cargo.toml -p predict
//!
//! Uses disjoint seed bases and randomized drones for train, tune, final (used ONCE), and safety.

use predict::{
    drones::{
        analytical_physics_params, FINAL_SEED_BASE, SAFETY_SEED_BASE, TRAIN_SEED_BASE,
        TUNE_SEED_BASE,
    },
    eval::{eval_fleet, tune_gains, Summary},
    model::{
        cost_estimate, BaseKind, Kind, PredictorWeights, D_HIDDEN, E_HIDDEN, E_LATENT,
        MAX_CORR_MRAD, N_FEAT,
    },
    train::{fit_linear_ridge, train_jepa_residual, train_mlp_residual},
};
use simu::alea::Alea;

fn print_row(name: &str, kind: Kind, base: BaseKind, gains: (f32, f32, f32), s: &Summary) {
    let c = cost_estimate(kind, base);
    println!(
        "| {name:<10} | {:.2}/{:.2}/{:.4} | {:6.1}±{:<5.1} | {:5.3}±{:<5.3} | {:5.2}±{:<4.2} | {:5.2}±{:<4.2} | {:5.2}±{:<4.2} | {:5.1}±{:<4.1} | {:2}/{:<2} ({:.1}±{:.1}%) | {:4}M/{:4}A | {:4}B/{:3}B | ~{:5} cyc |",
        gains.0,
        gains.1,
        gains.2,
        s.pred_rmse_mrad.mean,
        s.pred_rmse_mrad.std,
        s.rate_rmse_rad_s.mean,
        s.rate_rmse_rad_s.std,
        s.angle_rmse_deg.mean,
        s.angle_rmse_deg.std,
        s.gust_rmse_deg.mean,
        s.gust_rmse_deg.std,
        s.gust_peak_deg.mean,
        s.gust_peak_deg.std,
        s.motor_activity.mean,
        s.motor_activity.std,
        s.crashes,
        s.n_flights,
        s.crash_rate * 100.0,
        s.crash_std * 100.0,
        c.mul_ops_per_axis,
        c.add_ops_per_axis,
        c.flash_weight_bytes,
        c.ram_state_bytes,
        c.est_cycles_3axes,
    );
}

fn random_weights(seed: u64, base: BaseKind) -> PredictorWeights {
    let mut rng = Alea::new(seed);
    let mut w = PredictorWeights::zero();
    for m in [&mut w.rp, &mut w.yaw] {
        m.base = base;
        for v in &mut m.linear.w_q12 {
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

fn main() {
    let t_start = std::time::Instant::now();
    let n_train_flights = 36;
    let n_tune_flights = 36;
    let n_final_flights = 90;
    let n_safety_flights = 60;

    println!("=== Crossfire STM32F103 Predictor Experiment (Issue 212) ===");
    println!(
        "Seeds: train=0x{TRAIN_SEED_BASE:x} ({n_train_flights} flt), tune=0x{TUNE_SEED_BASE:x} ({n_tune_flights} flt), final=0x{FINAL_SEED_BASE:x} ({n_final_flights} flt, ONCE), safety=0x{SAFETY_SEED_BASE:x} ({n_safety_flights} flt)"
    );

    // 1. Candidate B: analytical midpoint physics (NOT fitted to data).
    let (phys_rp, phys_yaw) = analytical_physics_params();
    println!(
        "B analytical physics (Q12): RP=(cu={}, cq={}, cw={}, alpha_q15={}) YAW=(cu={}, cq={}, cw={})",
        phys_rp.c_u_q12,
        phys_rp.c_q_q12,
        phys_rp.c_w_q12,
        phys_rp.alpha_q15,
        phys_yaw.c_u_q12,
        phys_yaw.c_q_q12,
        phys_yaw.c_w_q12
    );

    let mut weights = PredictorWeights::zero();
    weights.rp.physics = phys_rp;
    weights.yaw.physics = phys_yaw;

    // 2. Collect training data (baseline A on TRAIN fleet only).
    let ds = predict::data::collect(TRAIN_SEED_BASE, n_train_flights, 5, weights);
    let rp_split = (ds.rp.len() * 4) / 5;
    let yaw_split = (ds.yaw.len() * 4) / 5;
    let (rp_tr, rp_va) = ds.rp.split_at(rp_split);
    let (yaw_tr, yaw_va) = ds.yaw.split_at(yaw_split);
    println!(
        "Dataset: RP train={} val={}, YAW train={} val={} ({:.1}s)",
        rp_tr.len(),
        rp_va.len(),
        yaw_tr.len(),
        yaw_va.len(),
        t_start.elapsed().as_secs_f64()
    );

    // 3. Fit Candidate C (zero-bias ridge regression).
    let (lin_rp, lin_rp_rmse, lam_rp) = fit_linear_ridge(rp_tr, rp_va);
    let (lin_yaw, lin_yaw_rmse, lam_yaw) = fit_linear_ridge(yaw_tr, yaw_va);
    weights.rp.linear = lin_rp;
    weights.yaw.linear = lin_yaw;
    println!(
        "C linear ridge: RP val RMSE={lin_rp_rmse:.1} mrad/s (lam={lam_rp}), YAW val RMSE={lin_yaw_rmse:.1} mrad/s (lam={lam_yaw})"
    );
    println!(
        "  RP w_q12={:?}\n  YAW w_q12={:?}",
        lin_rp.w_q12, lin_yaw.w_q12
    );

    // Offline comparison on internal val split to pick base for D and E (B vs C).
    let b_rp_rmse = predict::data::offline_rmse(Kind::Physics, &weights.rp, rp_va);
    let b_yaw_rmse = predict::data::offline_rmse(Kind::Physics, &weights.yaw, yaw_va);
    let a_rp_rmse = predict::data::offline_rmse(Kind::None, &weights.rp, rp_va);
    let a_yaw_rmse = predict::data::offline_rmse(Kind::None, &weights.yaw, yaw_va);
    println!(
        "Offline val RMSE (mrad/s): A RP={a_rp_rmse:.1} YAW={a_yaw_rmse:.1} | B RP={b_rp_rmse:.1} YAW={b_yaw_rmse:.1} | C RP={lin_rp_rmse:.1} YAW={lin_yaw_rmse:.1}"
    );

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
    println!("Residual base for D & E: RP={base_rp:?}, YAW={base_yaw:?} (overall={base_choice:?})");

    // Compute residuals on train & internal val splits.
    let rp_tr_res = predict::data::residuals(base_rp, &weights.rp, rp_tr);
    let rp_va_res = predict::data::residuals(base_rp, &weights.rp, rp_va);
    let yaw_tr_res = predict::data::residuals(base_yaw, &weights.yaw, yaw_tr);
    let yaw_va_res = predict::data::residuals(base_yaw, &weights.yaw, yaw_va);

    // 4. Train Candidate D (16->16->1 i8 MLP on residual).
    let t_d = std::time::Instant::now();
    let (mlp_rp, mlp_rp_rmse) =
        train_mlp_residual(rp_tr, &rp_tr_res, rp_va, &rp_va_res, &weights.rp, 0xD1, 25);
    let (mlp_yaw, mlp_yaw_rmse) = train_mlp_residual(
        yaw_tr,
        &yaw_tr_res,
        yaw_va,
        &yaw_va_res,
        &weights.yaw,
        0xD2,
        25,
    );
    weights.rp.mlp = mlp_rp;
    weights.yaw.mlp = mlp_yaw;
    println!(
        "D MLP i8 (272 w): RP val res RMSE={mlp_rp_rmse:.1} mrad/s, YAW val res RMSE={mlp_yaw_rmse:.1} mrad/s ({:.1}s)",
        t_d.elapsed().as_secs_f64()
    );

    // 5. Train Candidate E (JEPA 16->11->8 + 8->1 readout = 272 i8 weights).
    let t_e = std::time::Instant::now();
    let (jepa_rp, j_rp_stats) = train_jepa_residual(rp_tr, &rp_tr_res, rp_va, &rp_va_res, 0xE1, 25);
    let (jepa_yaw, j_yaw_stats) =
        train_jepa_residual(yaw_tr, &yaw_tr_res, yaw_va, &yaw_va_res, 0xE2, 25);
    weights.rp.jepa = jepa_rp;
    weights.yaw.jepa = jepa_yaw;
    println!(
        "E JEPA i8 (272 w): RP val res RMSE={:.1} (lat_std min={:.3} mean={:.3}, lat_mse={:.3}) | YAW val res RMSE={:.1} (lat_std min={:.3} mean={:.3}, lat_mse={:.3}) ({:.1}s)",
        j_rp_stats.val_rmse_mrad,
        j_rp_stats.latent_min_std,
        j_rp_stats.latent_mean_std,
        j_rp_stats.pred_latent_mse,
        j_yaw_stats.val_rmse_mrad,
        j_yaw_stats.latent_min_std,
        j_yaw_stats.latent_mean_std,
        j_yaw_stats.pred_latent_mse,
        t_e.elapsed().as_secs_f64()
    );

    let d_tot_rp = predict::data::offline_rmse(Kind::Mlp, &weights.rp, rp_va);
    let d_tot_yaw = predict::data::offline_rmse(Kind::Mlp, &weights.yaw, yaw_va);
    let e_tot_rp = predict::data::offline_rmse(Kind::Jepa, &weights.rp, rp_va);
    let e_tot_yaw = predict::data::offline_rmse(Kind::Jepa, &weights.yaw, yaw_va);
    println!(
        "Offline TOTAL val RMSE (mrad/s): D RP={d_tot_rp:.1} YAW={d_tot_yaw:.1} | E RP={e_tot_rp:.1} YAW={e_tot_yaw:.1}"
    );

    // 6. Tune PID gains per candidate on the TUNE fleet.
    let candidates = [
        ("A (none)", Kind::None),
        ("B (phys)", Kind::Physics),
        ("C (linear)", Kind::Linear),
        ("D (mlp)", Kind::Mlp),
        ("E (jepa)", Kind::Jepa),
    ];

    println!("\n=== Tuning Results (TUNE fleet, n={n_tune_flights}) ===");
    println!("| Candidate  | kp/ki/kd       | Pred mrad/s   | Rate rad/s  | Track deg  | Gust deg   | GustPk deg | Heat dU    | Crashes       | Ops/axis  | Flash/RAM | Est Cycles |");
    let mut best_gains = Vec::new();
    let mut tune_scores = Vec::new();
    for &(name, kind) in &candidates {
        let (g, s) = tune_gains(TUNE_SEED_BASE, n_tune_flights, kind, &weights);
        print_row(name, kind, base_choice, (g.kp, g.ki, g.kd), &s);
        best_gains.push(g);
        tune_scores.push(s.tune_score());
    }

    // Progression rule: each candidate must beat the previous kept one on tuning set.
    let mut kept_idx = 0usize;
    println!("\nProgression (tuning score, lower is better):");
    for i in 0..candidates.len() {
        let tag = if i == 0 {
            "baseline"
        } else if tune_scores[i] < tune_scores[kept_idx] {
            kept_idx = i;
            "KEPT (beats prev)"
        } else {
            "DROPPED"
        };
        println!(
            "  {}: score={:.3} -> {tag}",
            candidates[i].0, tune_scores[i]
        );
    }

    // 7. Single final evaluation on held-out FINAL fleet (USED ONCE!).
    println!("\n=== FINAL Held-Out Results (FINAL fleet, n={n_final_flights}, USED ONCE) ===");
    println!("| Candidate  | kp/ki/kd       | Pred mrad/s   | Rate rad/s  | Track deg  | Gust deg   | GustPk deg | Heat dU    | Crashes       | Ops/axis  | Flash/RAM | Est Cycles |");
    for (i, &(name, kind)) in candidates.iter().enumerate() {
        let g = best_gains[i];
        let s = eval_fleet(
            FINAL_SEED_BASE,
            n_final_flights,
            kind,
            &weights,
            g,
            None,
            None,
        );
        print_row(name, kind, base_choice, (g.kp, g.ki, g.kd), &s);
    }

    // 8. Safety stress tests on SAFETY fleet (completely separate from train/tune/final).
    println!("\n=== Safety Stress Tests (SAFETY fleet, n={n_safety_flights}) ===");
    let ga = best_gains[0];
    let sa = eval_fleet(
        SAFETY_SEED_BASE,
        n_safety_flights,
        Kind::None,
        &weights,
        ga,
        None,
        None,
    );
    println!(
        "Baseline A: crashes={}/{} ({:.1}±{:.1}%), track={:.2} deg, gust_pk={:.2} deg",
        sa.crashes,
        sa.n_flights,
        sa.crash_rate * 100.0,
        sa.crash_std * 100.0,
        sa.angle_rmse_deg.mean,
        sa.gust_peak_deg.mean
    );

    let rw = random_weights(0xDEAD_BEEF, base_choice);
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
            "Sat +MAX (D)",
            Kind::Mlp,
            &weights,
            Some(MAX_CORR_MRAD),
            None,
        ),
        (
            "Sat -MAX (D)",
            Kind::Mlp,
            &weights,
            Some(-MAX_CORR_MRAD),
            None,
        ),
        (
            "Frozen 200ms (D)",
            Kind::Mlp,
            &weights,
            None,
            Some((2_000_000, 2_200_000)),
        ),
        (
            "Frozen 200ms (A)",
            Kind::None,
            &weights,
            None,
            Some((2_000_000, 2_200_000)),
        ),
    ];

    for (label, kind, w, forced, freeze) in safety_cases {
        let s = eval_fleet(
            SAFETY_SEED_BASE,
            n_safety_flights,
            kind,
            w,
            ga,
            forced,
            freeze,
        );
        println!(
            "  {label:<18}: crashes={}/{} ({:.1}±{:.1}%), track={:.2} deg, gust_pk={:.2} deg",
            s.crashes,
            s.n_flights,
            s.crash_rate * 100.0,
            s.crash_std * 100.0,
            s.angle_rmse_deg.mean,
            s.gust_peak_deg.mean
        );
    }

    println!("\nTotal elapsed: {:.1}s", t_start.elapsed().as_secs_f64());
}

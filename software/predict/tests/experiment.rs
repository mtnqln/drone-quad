use predict::{
    controller::{PredictController, RateGains},
    drones::{
        analytical_physics_params, DroneConfig, Scenario, SimConfig, FINAL_SEED_BASE_V2,
        HZ2K_FINAL_SEED_BASE, OLD_FINAL_SEED_BASE, SAFETY_SEED_BASE, STRONG_DELAY_FINAL_SEED_BASE,
        TRAIN_SEED_BASE, TUNE_SEED_BASE,
    },
    eval::{eval_fleet, paired_bootstrap, FlightMetrics},
    model::{Kind, PredictorWeights, MAX_CORR_MRAD},
};
use simu::controleur::{Consigne, Controleur, Mesures, Mode};

#[test]
fn drone_pools_disjoint_and_within_prompt_ranges() {
    let mut seeds = std::collections::HashSet::new();
    for &base in &[
        TRAIN_SEED_BASE,
        TUNE_SEED_BASE,
        OLD_FINAL_SEED_BASE,
        SAFETY_SEED_BASE,
        FINAL_SEED_BASE_V2,
        STRONG_DELAY_FINAL_SEED_BASE,
        HZ2K_FINAL_SEED_BASE,
    ] {
        for i in 0..40 {
            let c = DroneConfig::sample(base, i, Scenario::Tracking, SimConfig::HZ1K);
            assert!(seeds.insert(c.seed), "duplicate seed across splits");
            assert!(
                (300.0..=500.0).contains(&c.thrust_per_motor_g),
                "thrust out of 300..500 g: {}",
                c.thrust_per_motor_g
            );
            assert!(
                (0.025..=0.045).contains(&c.tau_s),
                "tau out of 25..45 ms: {}",
                c.tau_s
            );
            assert!((2..=4).contains(&c.retard), "retard out of 2..4 ticks");
        }
    }
}

#[test]
fn strong_delay_and_2khz_configs_apply_exact_lags() {
    let sd = DroneConfig::sample(
        STRONG_DELAY_FINAL_SEED_BASE,
        0,
        Scenario::Gust,
        SimConfig::STRONG_DELAY_1K,
    );
    assert!((sd.tau_s - 0.045).abs() < 1e-9);
    assert_eq!(sd.retard, 4);

    let hz2 = DroneConfig::sample(HZ2K_FINAL_SEED_BASE, 0, Scenario::Gust, SimConfig::HZ2K);
    assert!(
        (4..=8).contains(&hz2.retard),
        "2 kHz retard must be 4..8 ticks"
    );
    let (essai, _) = hz2.build_trial(SimConfig::HZ2K);
    assert_eq!(essai.imu_hz, 2000);
}

#[test]
fn paired_bootstrap_detects_gain_and_null() {
    let base: Vec<FlightMetrics> = (0..30)
        .map(|i| FlightMetrics {
            gust_rmse_deg: 4.0 + (i % 5) as f64 * 0.5,
            scenario: 1,
            ..Default::default()
        })
        .collect();

    // Identical flights: delta 0, CI [0, 0], share better 0.
    let same = paired_bootstrap(&base, &base, Some(1), |m| m.gust_rmse_deg, 0x123);
    assert_eq!(same.mean_diff_abs, 0.0);
    assert_eq!(same.rel_pct, 0.0);
    assert_eq!(same.rel_ci_lo, 0.0);
    assert_eq!(same.rel_ci_hi, 0.0);
    assert_eq!(same.share_better, 0.0);

    // Uniform 10% improvement: entire 95% CI should be -10%, well below -5%.
    let better: Vec<FlightMetrics> = base
        .iter()
        .map(|m| FlightMetrics {
            gust_rmse_deg: m.gust_rmse_deg * 0.90,
            ..*m
        })
        .collect();
    let imp = paired_bootstrap(&better, &base, Some(1), |m| m.gust_rmse_deg, 0x123);
    assert!((imp.rel_pct - (-10.0)).abs() < 1e-9);
    assert!(imp.rel_ci_hi <= -5.0);
    assert!((imp.share_better - 1.0).abs() < 1e-9);
}

#[test]
fn radio_loss_and_disarm_bypass_predictor() {
    let mut w = PredictorWeights::zero();
    let (rp, yaw) = analytical_physics_params(1000);
    w.rp.physics = rp;
    w.yaw.physics = yaw;
    let mut ctrl = PredictController::new(Kind::Physics, w, RateGains::DEFAULT, 1000, false);
    ctrl.predictor.forced_output = Some(MAX_CORR_MRAD);

    let m = Mesures {
        temps_us: 1000,
        imu_us: 1000,
        gyro: [0.1, -0.2, 0.3],
        accel: [0.0, 0.0, 9.81],
        regime: None,
        aide_demandee: false,
    };

    // Radio loss -> Descent, motors off.
    let s1 = ctrl.pas(&m, None, None);
    assert_eq!(s1.mode, Mode::Descente);
    assert_eq!(s1.moteurs, [0.0; 4]);

    // Disarmed -> Repos, motors off.
    let disarmed = Consigne {
        age_us: 0,
        active: false,
        axes: [0.0; 3],
        gaz: 0.5,
    };
    let s2 = ctrl.pas(&m, Some(disarmed), None);
    assert_eq!(s2.mode, Mode::Repos);
    assert_eq!(s2.moteurs, [0.0; 4]);

    // NaN gyro -> Coupure, motors off.
    let armed = Consigne {
        age_us: 0,
        active: true,
        axes: [0.0; 3],
        gaz: 0.5,
    };
    let bad_m = Mesures {
        gyro: [f64::NAN, 0.0, 0.0],
        ..m
    };
    let s3 = ctrl.pas(&bad_m, Some(armed), None);
    assert_eq!(s3.mode, Mode::Coupure);
    assert_eq!(s3.moteurs, [0.0; 4]);
}

#[test]
fn eval_fleet_is_deterministic() {
    let mut w = PredictorWeights::zero();
    let (rp, yaw) = analytical_physics_params(1000);
    w.rp.physics = rp;
    w.yaw.physics = yaw;
    let s1 = eval_fleet(
        TUNE_SEED_BASE,
        6,
        SimConfig::HZ1K,
        Kind::Physics,
        &w,
        RateGains::DEFAULT,
        None,
        None,
    );
    let s2 = eval_fleet(
        TUNE_SEED_BASE,
        6,
        SimConfig::HZ1K,
        Kind::Physics,
        &w,
        RateGains::DEFAULT,
        None,
        None,
    );
    assert_eq!(
        s1.angle_rmse_deg.mean.to_bits(),
        s2.angle_rmse_deg.mean.to_bits()
    );
    assert_eq!(
        s1.pred_rmse_mrad.mean.to_bits(),
        s2.pred_rmse_mrad.mean.to_bits()
    );
    assert_eq!(s1.crashes, s2.crashes);
}

#[test]
fn analytical_physics_has_positive_torque_response() {
    let (rp, yaw) = analytical_physics_params(1000);
    assert!(rp.c_u_q12 > 0, "RP c_u must be positive");
    assert!(rp.c_q_q12 > rp.c_u_q12, "RP c_q must exceed c_u");
    assert!(rp.c_w_q12 >= 0, "RP damping must be non-negative");
    assert!(yaw.c_u_q12 > 0, "YAW c_u must be positive");
    assert!(yaw.c_q_q12 > yaw.c_u_q12, "YAW c_q must exceed c_u");
}

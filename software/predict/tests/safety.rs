use predict::model::{
    cost_estimate, AxisModel, BaseKind, Kind, LinearParams, MlpParams, PhysicsParams,
    PredictorWeights, SafePredictor, D_WEIGHTS, EFFORT_LIMIT, E_WEIGHTS, FROZEN_TICKS, HIST_LEN,
    MAX_CORR_MRAD, N_FEAT, RATE_LIMIT_MRAD,
};

fn active_weights() -> PredictorWeights {
    let mut rp = AxisModel::zero();
    rp.physics = PhysicsParams {
        c_u_q12: 400,
        c_q_q12: 1200,
        c_w_q12: 100,
        alpha_q15: 936,
        retard: 3,
    };
    rp.linear = LinearParams {
        w: [512; N_FEAT],
        shift: 12,
    };
    rp.base = BaseKind::Linear;
    rp.mlp = MlpParams {
        in_scale_q12: [200; N_FEAT],
        w1: [[127; N_FEAT]; 16],
        b1: [0; 16],
        h_shift: 7,
        w2: [127; 16],
        b2: 0,
        out_scale: 200,
        out_shift: 8,
    };
    rp.jepa.in_scale_q12 = [200; N_FEAT];
    rp.jepa.w1 = [[127; N_FEAT]; 11];
    rp.jepa.w2 = [[127; 11]; 8];
    rp.jepa.w_out = [127; 8];
    rp.jepa.out_scale = 200;
    PredictorWeights { rp, yaw: rp }
}

fn warmup(p: &mut SafePredictor) {
    let n = HIST_LEN * p.lag_mul.max(1) as usize;
    for k in 0..n {
        let g = 100 + (k as i16) * 7 * if k % 2 == 0 { 1 } else { -1 };
        let u = 200 + (k as i16) * 3;
        p.step([g, -g, g / 2], [u, -u, u / 2], true);
    }
}

#[test]
fn predictor_bound_is_300_mrad() {
    assert_eq!(MAX_CORR_MRAD, 300);
}

#[test]
fn d_and_e_have_identical_i8_weight_count() {
    assert_eq!(D_WEIGHTS, 272);
    assert_eq!(E_WEIGHTS, 272);
}

#[test]
fn none_always_outputs_zero() {
    let mut p = SafePredictor::new(Kind::None, active_weights());
    warmup(&mut p);
    for k in 0..50 {
        let g = (k * 13 % 1000) as i16;
        assert_eq!(p.step([g, -g, g], [300, -300, 100], true), [0, 0, 0]);
    }
}

#[test]
fn warmup_outputs_zero_before_history_is_full() {
    let mut p = SafePredictor::new(Kind::Linear, active_weights());
    for k in 0..25 {
        let g = 50 + (k as i16) * 11;
        assert_eq!(p.step([g, g, g], [100, 100, 100], true), [0, 0, 0]);
    }
}

#[test]
fn warmup_and_frozen_scale_at_2khz() {
    let mut p = SafePredictor::new(Kind::Linear, active_weights());
    p.set_rate_div(2);
    // At 2 kHz, warmup requires 26 * 2 = 52 ticks (26 ms), so 51 ticks must output 0.
    for k in 0..51 {
        let g = 100 + (k as i16) * 7 * if k % 2 == 0 { 1 } else { -1 };
        assert_eq!(p.step_axis(0, g, 200, true), 0, "tick {k} must be warmup");
    }
    // Frozen for 20 ms = 40 identical ticks at 2 kHz must output 0.
    let mut last = 1;
    for _ in 0..(FROZEN_TICKS * 2 + 2) {
        last = p.step_axis(0, 420, 300, true);
    }
    assert_eq!(last, 0, "2 kHz frozen gyro must output 0");
}

#[test]
fn out_of_range_and_invalid_inputs_output_zero() {
    let kinds = [Kind::Physics, Kind::Linear, Kind::Mlp, Kind::Jepa];
    for kind in kinds {
        let mut p = SafePredictor::new(kind, active_weights());
        warmup(&mut p);
        assert_eq!(p.step_axis(0, RATE_LIMIT_MRAD + 1, 100, true), 0);
        warmup(&mut p);
        assert_eq!(p.step_axis(0, -RATE_LIMIT_MRAD - 1, 100, true), 0);
        warmup(&mut p);
        assert_eq!(p.step_axis(0, i16::MIN, 100, true), 0);
        warmup(&mut p);
        assert_eq!(p.step_axis(0, 100, EFFORT_LIMIT + 1, true), 0);
        warmup(&mut p);
        assert_eq!(p.step_axis(0, 100, -EFFORT_LIMIT - 1, true), 0);
        warmup(&mut p);
        assert_eq!(p.step_axis(0, 100, i16::MIN, true), 0);
        warmup(&mut p);
        assert_eq!(p.step_axis(0, 100, 100, false), 0);
    }
}

#[test]
fn frozen_gyro_outputs_zero() {
    for kind in [Kind::Physics, Kind::Linear, Kind::Mlp, Kind::Jepa] {
        let mut p = SafePredictor::new(kind, active_weights());
        warmup(&mut p);
        let mut last = 1;
        for _ in 0..(FROZEN_TICKS + 2) {
            last = p.step_axis(0, 420, 300, true);
        }
        assert_eq!(last, 0, "{kind:?} must output 0 on frozen input");
    }
}

#[test]
fn linear_unclipped_large_weight_does_not_overflow() {
    // Represent a weight of -12.0 (exceeds old Q12 max of ±7.81) using shift = 10 -> -12288.
    let mut m = AxisModel::zero();
    m.linear = LinearParams {
        w: [0; N_FEAT],
        shift: 10,
    };
    m.linear.w[13] = 10_240; // +10.0 * q_fast
    m.linear.w[14] = -12_288; // -12.0 * q_slow
    let mut x = [0i16; N_FEAT];
    x[13] = 200;
    x[14] = 150;
    // Expected: 10.0 * 200 - 12.0 * 150 = 2000 - 1800 = +200 mrad/s (within ±300).
    let out = SafePredictor::eval_raw_features(Kind::Linear, &m, &x, 0, 0, 0);
    assert_eq!(out, 200);

    // Extreme valid values across all 16 features must clamp cleanly to ±MAX_CORR_MRAD, not wrap/zero.
    m.linear = LinearParams {
        w: [30_000; N_FEAT],
        shift: 10,
    };
    let big_x = [RATE_LIMIT_MRAD; N_FEAT];
    let clamped = SafePredictor::eval_raw_features(Kind::Linear, &m, &big_x, 0, 0, 0);
    assert_eq!(clamped, MAX_CORR_MRAD);
}

#[test]
fn extreme_weights_and_inputs_stay_bounded_and_never_panic() {
    let mut w = active_weights();
    w.rp.linear = LinearParams {
        w: [i16::MAX; N_FEAT],
        shift: 12,
    };
    w.rp.mlp.w1 = [[i8::MIN; N_FEAT]; 16];
    w.rp.mlp.w2 = [i8::MAX; 16];
    w.rp.mlp.b1 = [i16::MAX; 16];
    w.rp.mlp.b2 = i16::MIN;
    w.rp.mlp.out_scale = i16::MAX;
    w.rp.mlp.out_shift = 0;
    w.rp.jepa.w1 = [[i8::MIN; N_FEAT]; 11];
    w.rp.jepa.w2 = [[i8::MAX; 11]; 8];
    w.rp.jepa.w_out = [i8::MAX; 8];
    w.rp.jepa.out_scale = i16::MAX;
    w.rp.jepa.out_shift = 0;
    for kind in [Kind::Physics, Kind::Linear, Kind::Mlp, Kind::Jepa] {
        let mut p = SafePredictor::new(kind, w);
        warmup(&mut p);
        for k in 0..40 {
            let g = if k % 2 == 0 {
                RATE_LIMIT_MRAD
            } else {
                -RATE_LIMIT_MRAD
            };
            let u = if k % 3 == 0 {
                EFFORT_LIMIT
            } else {
                -EFFORT_LIMIT
            };
            let out = p.step_axis(0, g, u, true);
            assert!(out.abs() <= MAX_CORR_MRAD, "{kind:?} exceeded bound: {out}");
        }
    }
}

#[test]
fn linear_and_physics_are_odd_symmetric() {
    let w = active_weights();
    for kind in [Kind::Physics, Kind::Linear] {
        let mut pos = SafePredictor::new(kind, w);
        let mut neg = SafePredictor::new(kind, w);
        for k in 0..(HIST_LEN + 20) {
            let g = ((k * 37) % 900) as i16 - 450;
            let u = ((k * 29) % 600) as i16 - 300;
            let a = pos.step_axis(0, g, u, true);
            let b = neg.step_axis(0, -g, -u, true);
            assert!((a + b).abs() <= 1, "{kind:?} asymmetry at {k}: {a} vs {b}");
        }
    }
}

#[test]
fn cost_estimates_ordered_and_fit_stm32f103() {
    let a = cost_estimate(Kind::None, BaseKind::Linear);
    let b = cost_estimate(Kind::Physics, BaseKind::Physics);
    let c = cost_estimate(Kind::Linear, BaseKind::Linear);
    let d = cost_estimate(Kind::Mlp, BaseKind::Linear);
    let e = cost_estimate(Kind::Jepa, BaseKind::Linear);
    assert_eq!(a.est_cycles_3axes, 0);
    assert!(b.est_cycles_3axes > 0);
    assert!(c.est_cycles_3axes > b.est_cycles_3axes);
    assert!(d.est_cycles_3axes > c.est_cycles_3axes);
    assert!(e.ram_state_bytes < 1024);
    assert!(d.ram_state_bytes < 1024);
    // 1 kHz at 72 MHz = 72 000 cycles total; predictor must stay well under 25%.
    assert!(d.est_cycles_3axes < 18_000);
    assert!(e.est_cycles_3axes < 18_000);
}

//! Unit tests for `contest::indi` (`IndiLaw` and `IndiAdaptLaw`).

use contest::{
    indi::{DronePrior, IndiAdaptLaw, IndiLaw, IndiParams},
    math::mix_limited,
    present::present,
    shell::{ControlLaw, LawInput},
};
use core::f32::consts::TAU;

/// Deterministic xorshift32 PRNG returning approximately uniform values in `[-1, 1]`.
struct Lcg(u32);

impl Lcg {
    fn next_signed(&mut self) -> f32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        (x as f32 / (u32::MAX as f32)) * 2.0 - 1.0
    }
}

fn invert_mixer([m0, m1, m2, m3]: [f32; 4]) -> [f32; 3] {
    [
        0.25 * (-m0 - m1 + m2 + m3),
        0.25 * (m0 - m1 + m2 - m3),
        0.25 * (m0 - m1 - m2 + m3),
    ]
}

fn default_prior() -> DronePrior {
    DronePrior::new([100.0, 100.0, 40.0], 0.025, 180.0, None)
}

fn base_input(hz: f32) -> LawInput {
    LawInput {
        target: [0.0; 3],
        angles: [0.0; 3],
        raw_gyro: [0.0; 3],
        filt_gyro: [0.0; 3],
        bias: [0.0; 2],
        rpm: None,
        throttle: 0.5,
        dt_us: (1_000_000.0 / hz) as u32,
        dt: 1.0 / hz,
        hz,
        imu_fresh: true,
        prev_motors: [0.5; 4],
        takeoff_confirmed: true,
    }
}

/// Runs a synthetic 3-DOF rigid-body + 1st-order motor plant driven by `IndiAdaptLaw`.
#[allow(clippy::too_many_arguments)]
fn run_synthetic_plant(
    prior: DronePrior,
    params: IndiParams,
    g_true: [f32; 3],
    tau_true: f32,
    hz: f32,
    secs: f32,
    excite: bool,
    noise_amp: f32,
) -> IndiAdaptLaw {
    let mut law = IndiAdaptLaw::new(prior, params);
    let mut rng = Lcg(0xC0FFEE42);
    let dt = 1.0 / hz;
    let dt_us = (1_000_000.0 / hz) as u32;
    let steps = (secs * hz) as usize;

    let mut angle = [0.0_f32; 3];
    let mut omega = [0.0_f32; 3];
    let mut u_true = [0.0_f32; 3];
    let mut prev_motors = [0.5_f32; 4];

    for k in 0..steps {
        let t = k as f32 * dt;
        let target = if excite {
            [
                0.35 * (TAU * 1.1 * t).sin() + 0.20 * (TAU * 2.3 * t).sin(),
                0.30 * (TAU * 0.9 * t).sin() - 0.18 * (TAU * 2.1 * t).sin(),
                0.80 * (TAU * 0.7 * t).sin() + 0.40 * (TAU * 1.7 * t).sin(),
            ]
        } else {
            [0.0; 3]
        };

        // 1st-order motor actuator + decoupled 3-axis rigid-body plant.
        let u_cmd = invert_mixer(prev_motors);
        let a_m = dt / (tau_true + dt);
        for a in 0..3 {
            u_true[a] += a_m * (u_cmd[a] - u_true[a]);
            omega[a] += g_true[a] * u_true[a] * dt;
            angle[a] += omega[a] * dt;
        }

        let raw_gyro = [
            omega[0] + noise_amp * rng.next_signed(),
            omega[1] + noise_amp * rng.next_signed(),
            omega[2] + noise_amp * rng.next_signed(),
        ];

        let inp = LawInput {
            target,
            angles: angle,
            raw_gyro,
            filt_gyro: raw_gyro,
            bias: [0.0; 2],
            rpm: None,
            throttle: 0.5,
            dt_us,
            dt,
            hz,
            imu_fresh: true,
            prev_motors,
            takeoff_confirmed: true,
        };

        let out = law.step(&inp).expect("IndiAdaptLaw must return Some");
        for m in out {
            assert!(
                m.is_finite() && (0.0..=1.0).contains(&m),
                "bad motor output: {m}"
            );
        }
        prev_motors = out;
    }

    law
}

#[test]
fn adapt_converges_when_true_g_is_half_prior() {
    let prior = default_prior();
    let g_true = [50.0, 50.0, 20.0];
    let law = run_synthetic_plant(
        prior,
        IndiParams::DEFAULT_ADAPT,
        g_true,
        0.025,
        2000.0,
        4.0,
        true,
        0.002,
    );
    let g_hat = law.g_hat();
    assert!(!law.fell_back(), "unexpected fallback");
    assert!(
        law.updates() > 100,
        "expected adaptation updates, got {}",
        law.updates()
    );
    for a in 0..3 {
        let rel_err = (g_hat[a] - g_true[a]).abs() / g_true[a];
        assert!(
            rel_err < 0.25,
            "axis {a}: g_hat={} too far from g_true={} (rel_err={rel_err:.3})",
            g_hat[a],
            g_true[a]
        );
    }
}

#[test]
fn adapt_converges_when_true_g_is_double_prior() {
    let prior = default_prior();
    let g_true = [200.0, 200.0, 80.0];
    let law = run_synthetic_plant(
        prior,
        IndiParams::DEFAULT_ADAPT,
        g_true,
        0.025,
        2000.0,
        4.0,
        true,
        0.002,
    );
    let g_hat = law.g_hat();
    assert!(!law.fell_back(), "unexpected fallback");
    assert!(
        law.updates() > 100,
        "expected adaptation updates, got {}",
        law.updates()
    );
    for a in 0..3 {
        let rel_err = (g_hat[a] - g_true[a]).abs() / g_true[a];
        assert!(
            rel_err < 0.25,
            "axis {a}: g_hat={} too far from g_true={} (rel_err={rel_err:.3})",
            g_hat[a],
            g_true[a]
        );
    }
}

#[test]
fn adapt_tracks_slower_motor_time_constant() {
    let prior = default_prior();
    let tau_true = 0.055;
    let law = run_synthetic_plant(
        prior,
        IndiParams::DEFAULT_ADAPT,
        prior.g0,
        tau_true,
        2000.0,
        5.0,
        true,
        0.002,
    );
    let tau_hat = law.tau_hat();
    assert!(!law.fell_back(), "unexpected fallback");
    assert!(
        tau_hat > prior.tau0 + 0.015 && tau_hat <= 0.080,
        "tau_hat={tau_hat:.4} did not move cleanly from {} toward {tau_true}",
        prior.tau0
    );
}

#[test]
fn adapt_converges_consistently_at_8khz() {
    let prior = default_prior();
    let g_true = [50.0, 50.0, 20.0];
    let law = run_synthetic_plant(
        prior,
        IndiParams::DEFAULT_ADAPT,
        g_true,
        0.025,
        8000.0,
        4.0,
        true,
        0.002,
    );
    let g_hat = law.g_hat();
    assert!(!law.fell_back(), "unexpected fallback at 8 kHz");
    for a in 0..2 {
        let rel_err = (g_hat[a] - g_true[a]).abs() / g_true[a];
        assert!(
            rel_err < 0.25,
            "8 kHz axis {a}: g_hat={} too far from g_true={} (rel_err={rel_err:.3})",
            g_hat[a],
            g_true[a]
        );
    }
}

#[test]
fn excitation_gate_blocks_updates_on_quiet_flight() {
    let prior = default_prior();
    let law = run_synthetic_plant(
        prior,
        IndiParams::DEFAULT_ADAPT,
        prior.g0,
        prior.tau0,
        2000.0,
        3.0,
        false,
        0.002,
    );
    assert_eq!(
        law.updates(),
        0,
        "quiet flight with tiny noise must not trigger updates"
    );
    assert_eq!(law.g_hat(), prior.g0, "g_hat must remain exact prior");
    assert_eq!(law.tau_hat(), prior.tau0, "tau_hat must remain exact prior");
    assert!(!law.fell_back());
}

#[test]
fn stale_imu_freezes_learning() {
    let prior = default_prior();
    let mut law = IndiAdaptLaw::new(prior, IndiParams::DEFAULT_ADAPT);
    let mut prev_motors = [0.5; 4];
    for k in 0..200 {
        let t = k as f32 * 0.0005;
        let inp = LawInput {
            target: [
                0.4 * (TAU * 2.0 * t).sin(),
                -0.4 * (TAU * 2.0 * t).sin(),
                0.8,
            ],
            raw_gyro: [
                2.0 * (TAU * 4.0 * t).sin(),
                -2.0 * (TAU * 4.0 * t).sin(),
                1.0,
            ],
            filt_gyro: [0.0; 3],
            imu_fresh: false,
            prev_motors,
            ..base_input(2000.0)
        };
        let out = law.step(&inp).expect("must return Some");
        for m in out {
            assert!(m.is_finite() && (0.0..=1.0).contains(&m));
        }
        prev_motors = out;
    }
    assert_eq!(law.updates(), 0, "stale IMU must freeze adaptation");
    assert_eq!(law.g_hat(), prior.g0);
    assert_eq!(law.tau_hat(), prior.tau0);
}

#[test]
fn adversarial_spikes_respect_parameter_and_output_bounds() {
    let prior = default_prior();
    let mut law = IndiAdaptLaw::new(prior, IndiParams::DEFAULT_ADAPT);
    let mut prev_motors = [0.5; 4];

    for k in 0..1000 {
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        let inp = LawInput {
            target: [sign * 0.6, -sign * 0.6, sign * 2.0],
            angles: [-sign * 0.3, sign * 0.3, 0.0],
            raw_gyro: [sign * 50.0, -sign * 50.0, sign * 20.0],
            filt_gyro: [sign * 5.0, -sign * 5.0, sign * 2.0],
            prev_motors,
            ..base_input(2000.0)
        };
        let out = law.step(&inp).expect("must return Some");
        for m in out {
            assert!(
                m.is_finite() && (0.0..=1.0).contains(&m),
                "out-of-bounds motor {m}"
            );
        }
        let g_hat = law.g_hat();
        for (a, &ga) in g_hat.iter().enumerate() {
            assert!(
                ga >= 0.35 * prior.g0[a] && ga <= 2.5 * prior.g0[a],
                "g_hat[{a}]={ga} outside bounds"
            );
        }
        assert!(
            (0.010..=0.060).contains(&law.tau_hat()),
            "tau_hat={} outside [0.010, 0.060]",
            law.tau_hat()
        );
        prev_motors = out;
    }
}

#[test]
fn nan_gyro_triggers_immediate_fallback_to_exact_present_law() {
    let prior = default_prior();
    let mut adapt = IndiAdaptLaw::new(prior, IndiParams::DEFAULT_ADAPT);
    let mut shadow = present();

    let nan_inp = LawInput {
        raw_gyro: [f32::NAN, 0.0, 0.0],
        ..base_input(2000.0)
    };
    let out = adapt.step(&nan_inp).expect("must return Some on NaN");
    let _ = shadow.step(&nan_inp);
    assert!(adapt.fell_back(), "NaN gyro must latch fallback");
    for m in out {
        assert!(m.is_finite() && (0.0..=1.0).contains(&m));
    }

    // Subsequent clean ticks must match PresentLaw bit-for-bit.
    for k in 0..20 {
        let inp = LawInput {
            target: [0.2, -0.15, 0.3],
            angles: [0.05, -0.02, 0.0],
            raw_gyro: [0.1, -0.05, 0.02],
            filt_gyro: [0.1, -0.05, 0.02],
            ..base_input(2000.0)
        };
        let a_out = adapt.step(&inp).expect("adapt output");
        let p_out = shadow.step(&inp).expect("present output");
        assert_eq!(
            a_out, p_out,
            "tick {k}: fell-back output must exactly match PresentLaw"
        );
    }

    // Full reset clears fallback and restores prior.
    adapt.reset();
    assert!(!adapt.fell_back());
    assert_eq!(adapt.g_hat(), prior.g0);
    assert_eq!(adapt.tau_hat(), prior.tau0);
    assert_eq!(adapt.updates(), 0);
}

#[test]
fn sustained_chatter_triggers_smooth_fallback_to_present_law() {
    let prior = default_prior();
    let mut adapt = IndiAdaptLaw::new(prior, IndiParams::DEFAULT_ADAPT);
    let mut shadow = present();
    let mut tripped_at = None;

    // Alternating severe angle/gyro swings drive high-frequency motor chatter > 220 permille/ms.
    for k in 0..600 {
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        let inp = LawInput {
            target: [sign * 0.8, -sign * 0.8, sign * 2.0],
            angles: [-sign * 0.4, sign * 0.4, 0.0],
            raw_gyro: [sign * 12.0, -sign * 12.0, sign * 4.0],
            filt_gyro: [sign * 0.5, -sign * 0.5, 0.0],
            ..base_input(2000.0)
        };
        let out = adapt.step(&inp).expect("adapt output");
        let _ = shadow.step(&inp);
        for m in out {
            assert!(m.is_finite() && (0.0..=1.0).contains(&m));
        }
        if adapt.fell_back() && tripped_at.is_none() {
            tripped_at = Some(k);
        }
    }
    assert!(tripped_at.is_some(), "sustained chatter must trip fallback");

    // Verify smooth ramp completes over 50 ms (100 ticks at 2 kHz) and reaches exact PresentLaw.
    for _ in 0..120 {
        let inp = LawInput {
            target: [0.15, -0.1, 0.25],
            angles: [0.02, -0.01, 0.0],
            raw_gyro: [0.05, -0.03, 0.01],
            filt_gyro: [0.05, -0.03, 0.01],
            ..base_input(2000.0)
        };
        let _ = adapt.step(&inp).expect("adapt output");
        let _ = shadow.step(&inp).expect("present output");
    }

    let final_inp = LawInput {
        target: [0.15, -0.1, 0.25],
        angles: [0.02, -0.01, 0.0],
        raw_gyro: [0.05, -0.03, 0.01],
        filt_gyro: [0.05, -0.03, 0.01],
        ..base_input(2000.0)
    };
    let a_out = adapt.step(&final_inp).expect("adapt output");
    let p_out = shadow.step(&final_inp).expect("present output");
    assert_eq!(
        a_out, p_out,
        "after 50 ms ramp, output must equal PresentLaw bit-for-bit"
    );

    // Soft reset (throttle < 0.08) preserves fell_back flag.
    let idle_inp = LawInput {
        throttle: 0.0,
        ..base_input(2000.0)
    };
    let _ = adapt.step(&idle_inp);
    assert!(
        adapt.fell_back(),
        "soft reset must preserve latched fallback"
    );
}

#[test]
fn invalid_prior_does_not_panic_or_emit_nan() {
    let bad = DronePrior::new([0.0, -10.0, f32::NAN], 0.0, -5.0, None);
    let mut indi = IndiLaw::new(bad, IndiParams::DEFAULT);
    let mut adapt = IndiAdaptLaw::new(bad, IndiParams::DEFAULT_ADAPT);
    let inp = base_input(2000.0);

    for m in indi.step(&inp).expect("indi output") {
        assert!(m.is_finite() && (0.0..=1.0).contains(&m));
    }
    for m in adapt.step(&inp).expect("adapt output") {
        assert!(m.is_finite() && (0.0..=1.0).contains(&m));
    }
    assert!(adapt.fell_back());
}

#[test]
fn mixer_inversion_matches_math_mix_limited() {
    let effort = [0.12, -0.08, 0.05];
    let (motors, sat) = mix_limited(0.5, effort).expect("unsaturated mix");
    assert!(!sat);
    let recovered = invert_mixer(motors);
    for a in 0..3 {
        assert!(
            (recovered[a] - effort[a]).abs() < 1e-6,
            "axis {a}: recovered={} != effort={}",
            recovered[a],
            effort[a]
        );
    }
}

#[test]
fn indi_law_sign_bounds_reset_and_rpm_notch() {
    let prior = DronePrior::new([100.0, 100.0, 40.0], 0.025, 180.0, Some([50.0, 350.0]));
    let mut law = IndiLaw::new(prior, IndiParams::DEFAULT);

    // Positive roll target error -> positive roll effort (+x: m2,m3 > m0,m1).
    let roll_inp = LawInput {
        target: [0.3, 0.0, 0.0],
        rpm: Some(12_000.0), // 200 Hz inside [50, 350] Hz band
        ..base_input(2000.0)
    };
    let m_roll = law.step(&roll_inp).expect("roll step");
    let u_roll = invert_mixer(m_roll);
    assert!(
        u_roll[0] > 0.0,
        "positive roll error must produce +x effort, got {u_roll:?}"
    );

    // Positive pitch target error -> positive pitch effort (+y: m0,m2 > m1,m3).
    law.reset();
    let pitch_inp = LawInput {
        target: [0.0, 0.3, 0.0],
        ..base_input(2000.0)
    };
    let m_pitch = law.step(&pitch_inp).expect("pitch step");
    let u_pitch = invert_mixer(m_pitch);
    assert!(
        u_pitch[1] > 0.0,
        "positive pitch error must produce +y effort, got {u_pitch:?}"
    );

    // Positive yaw rate target error -> positive yaw effort (+z: m0,m3 > m1,m2).
    law.reset();
    let yaw_inp = LawInput {
        target: [0.0, 0.0, 1.0],
        ..base_input(2000.0)
    };
    let m_yaw = law.step(&yaw_inp).expect("yaw step");
    let u_yaw = invert_mixer(m_yaw);
    assert!(
        u_yaw[2] > 0.0,
        "positive yaw error must produce +z effort, got {u_yaw:?}"
    );

    // Replay after reset must match identically.
    law.reset();
    let m_yaw_replay = law.step(&yaw_inp).expect("yaw replay");
    assert_eq!(m_yaw, m_yaw_replay);

    // Rate-frequency change (2 kHz -> 4 kHz) and edge throttles stay bounded & finite.
    for (hz, thr) in [(4000.0, 0.0), (4000.0, 0.07), (4000.0, 0.5), (4000.0, 1.0)] {
        let inp = LawInput {
            throttle: thr,
            target: [0.2, -0.2, 0.5],
            rpm: Some(9_000.0),
            ..base_input(hz)
        };
        let out = law.step(&inp).expect("edge step");
        for m in out {
            assert!(m.is_finite() && (0.0..=1.0).contains(&m));
        }
    }

    // NaN gyro resets cleanly and yields zero effort.
    let nan_out = law
        .step(&LawInput {
            raw_gyro: [f32::NAN, 0.0, 0.0],
            throttle: 0.5,
            ..base_input(2000.0)
        })
        .expect("nan step");
    assert_eq!(nan_out, [0.5; 4]);
}

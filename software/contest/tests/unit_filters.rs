use core::f32::consts::TAU;

use contest::{
    classic::{step_rpm_notch, ClassicLaw, ClassicParams, RegaliaNotch},
    math::LatticeNotch,
    shell::{ControlLaw, LawInput},
};

fn base_input(hz: f32) -> LawInput {
    LawInput {
        target: [0.0; 3],
        angles: [0.0; 3],
        raw_gyro: [0.0; 3],
        filt_gyro: [0.0; 3],
        bias: [0.0; 2],
        rpm: None,
        throttle: 0.45,
        dt_us: (1_000_000.0 / hz) as u32,
        dt: 1.0 / hz,
        hz,
        imu_fresh: true,
        prev_motors: [0.45; 4],
        takeoff_confirmed: true,
    }
}

fn run_regalia(f_vib_hz: f32, fs_hz: f32, n_sec: f32, man_amp: f32, man_hz: f32) -> (f32, f32) {
    let mut notch = RegaliaNotch::new();
    let n = (n_sec * fs_hz) as usize;
    let eval_start = n * 3 / 4;
    let mut vib_sq = 0.0_f32;
    let mut out_sq = 0.0_f32;
    let mut eval_notch = LatticeNotch::default();

    for k in 0..n {
        let t = k as f32 / fs_hz;
        let vib = (TAU * f_vib_hz * t).sin();
        let man = man_amp * (TAU * man_hz * t).sin();
        let y = notch.step(vib + man, fs_hz, true);
        assert!(y.is_finite(), "Regalia output became non-finite");

        // Measure attenuation of the vibration component using the tracked frequency.
        let rot = contest::math::cos_sin(TAU * notch.freq_hz() / fs_hz);
        let y_vib = eval_notch.apply_with_bw(vib, rot, RegaliaNotch::BW);
        if k >= eval_start {
            vib_sq += vib * vib;
            out_sq += y_vib * y_vib;
        }
    }
    let ratio = (out_sq / vib_sq.max(1e-12)).max(1e-12);
    let atten_db = 10.0 * ratio.log10();
    (notch.freq_hz(), atten_db)
}

#[test]
fn regalia_converges_with_maneuver_at_1khz() {
    for &f_vib in &[45.0_f32, 85.0, 130.0] {
        let (est_hz, atten_db) = run_regalia(f_vib, 1000.0, 2.0, 3.0, 3.0);
        assert!(
            (est_hz - f_vib).abs() < 2.0,
            "1kHz: expected ~{f_vib} Hz, got {est_hz} Hz"
        );
        assert!(
            atten_db < -20.0,
            "1kHz: expected < -20 dB attenuation at {f_vib} Hz, got {atten_db} dB"
        );
    }
}

#[test]
fn regalia_converges_with_maneuver_at_2khz() {
    for &f_vib in &[45.0_f32, 85.0, 130.0] {
        let (est_hz, atten_db) = run_regalia(f_vib, 2000.0, 2.0, 3.0, 3.0);
        assert!(
            (est_hz - f_vib).abs() < 2.5,
            "2kHz: expected ~{f_vib} Hz, got {est_hz} Hz"
        );
        assert!(
            atten_db < -18.0,
            "2kHz: expected < -18 dB attenuation at {f_vib} Hz, got {atten_db} dB"
        );
    }
}

#[test]
fn regalia_tracks_frequency_steps() {
    let fs = 1000.0_f32;
    let mut notch = RegaliaNotch::new();
    let mut phase = 0.0_f32;
    let mut sample_idx = 0usize;
    let targets = [(45.0_f32, 1000usize), (130.0, 1200), (85.0, 1000)];
    for &(f_target, steps) in &targets {
        for _ in 0..steps {
            let t = sample_idx as f32 / fs;
            sample_idx += 1;
            phase += TAU * f_target / fs;
            let x = phase.sin() + 2.0 * (TAU * 3.0 * t).sin();
            let y = notch.step(x, fs, true);
            assert!(y.is_finite());
        }
        assert!(
            (notch.freq_hz() - f_target).abs() < 3.0,
            "expected tracking to ~{f_target} Hz, got {} Hz",
            notch.freq_hz()
        );
    }
}

#[test]
fn regalia_freezes_on_zoh_and_clamps_bounds() {
    let fs = 1000.0_f32;
    let mut notch = RegaliaNotch::new();
    assert_eq!(notch.freq_hz(), RegaliaNotch::INIT_HZ);

    // Move away from init first with a 130 Hz tone.
    for k in 0..800 {
        let t = k as f32 / fs;
        notch.step((TAU * 130.0 * t).sin(), fs, true);
    }
    let locked = notch.freq_hz();
    assert!((locked - 130.0).abs() < 3.0);

    // Feeding a 45 Hz signal with update_freq = false must not move the notch.
    for k in 0..500 {
        let t = k as f32 / fs;
        let y = notch.step((TAU * 45.0 * t).sin(), fs, false);
        assert!(y.is_finite());
    }
    assert_eq!(notch.freq_hz(), locked);

    // Out-of-range frequencies stay clamped to [30 Hz, min(220 Hz, 0.42 * fs)].
    for k in 0..2000 {
        let t = k as f32 / fs;
        notch.step((TAU * 350.0 * t).sin(), fs, true);
    }
    assert!(notch.freq_hz() <= 220.0 + 1e-4);
    assert!(notch.freq_hz() >= RegaliaNotch::MIN_HZ - 1e-4);

    // Low out-of-range tone clamps at MIN_HZ (30 Hz).
    notch.reset();
    for k in 0..2000 {
        let t = k as f32 / fs;
        notch.step((TAU * 20.0 * t).sin(), fs, true);
    }
    assert!(notch.freq_hz() >= RegaliaNotch::MIN_HZ - 1e-4);
    assert!(notch.freq_hz() <= RegaliaNotch::MIN_HZ + 1.0);

    // Reset restores 75 Hz default.
    notch.reset();
    assert_eq!(notch.freq_hz(), RegaliaNotch::INIT_HZ);

    // Zero/tiny signal stays at init frequency (power floor).
    for _ in 0..500 {
        notch.step(0.001, fs, true);
    }
    assert_eq!(notch.freq_hz(), RegaliaNotch::INIT_HZ);

    // NaN resets cleanly and returns 0.0.
    let out = notch.step(f32::NAN, fs, true);
    assert_eq!(out, 0.0);
    assert_eq!(notch.freq_hz(), RegaliaNotch::INIT_HZ);
}

#[test]
fn regalia_preserves_low_frequency_maneuver() {
    let fs = 1000.0_f32;
    let mut notch = RegaliaNotch::new();
    let n = 1500usize;
    let eval_start = 1000usize;
    let mut man_sq = 0.0_f32;
    let mut out_sq = 0.0_f32;

    for k in 0..n {
        let t = k as f32 / fs;
        let vib = (TAU * 90.0 * t).sin();
        let man = 2.0 * (TAU * 3.0 * t).sin();
        let y = notch.step(vib + man, fs, true);
        if k >= eval_start {
            man_sq += man * man;
            out_sq += y * y;
        }
    }
    let rms_ratio = (out_sq / man_sq).sqrt();
    assert!(
        (rms_ratio - 1.0).abs() < 0.1,
        "expected maneuver preserved near 1.0x RMS, got {rms_ratio}"
    );
}

#[test]
fn rpm_notch_rejects_first_and_second_harmonics_and_bypasses_invalid() {
    let fs = 1000.0_f32;
    let rpm = 6000.0_f32; // 100 Hz fundamental, 200 Hz 2nd harmonic
    let mut bank = [LatticeNotch::default(); 2];
    let mut in_sq = 0.0_f32;
    let mut out_sq = 0.0_f32;
    for k in 0..1000 {
        let t = k as f32 / fs;
        let x = (TAU * 100.0 * t).sin() + (TAU * 200.0 * t).sin();
        let y = step_rpm_notch(&mut bank, x, Some(rpm), fs);
        assert!(y.is_finite());
        if k >= 500 {
            in_sq += x * x;
            out_sq += y * y;
        }
    }
    let atten_db = 10.0 * (out_sq / in_sq).max(1e-12).log10();
    assert!(
        atten_db < -25.0,
        "expected < -25 dB dual-harmonic rejection, got {atten_db} dB"
    );

    // Missing / non-finite / out-of-band RPM passes signal through unchanged.
    assert_eq!(step_rpm_notch(&mut bank, 1.25, None, fs), 1.25);
    assert_eq!(step_rpm_notch(&mut bank, 1.25, Some(f32::NAN), fs), 1.25);
    assert_eq!(step_rpm_notch(&mut bank, 1.25, Some(600.0), fs), 1.25); // 10 Hz & 20 Hz < 25 Hz
    assert_eq!(step_rpm_notch(&mut bank, 1.25, Some(30_000.0), fs), 1.25); // 500 Hz > 440 Hz

    // NaN sample resets and returns 0.0.
    assert_eq!(step_rpm_notch(&mut bank, f32::NAN, Some(rpm), fs), 0.0);
}

#[test]
fn rpm_notch_skips_only_out_of_band_second_harmonic() {
    let fs = 1000.0_f32;
    let rpm = 18_000.0_f32; // 300 Hz fundamental (in band), 600 Hz 2nd harmonic (> 440 Hz)
    let mut bank = [LatticeNotch::default(); 2];
    let mut in_sq = 0.0_f32;
    let mut out_sq = 0.0_f32;
    for k in 0..1000 {
        let t = k as f32 / fs;
        let x = (TAU * 300.0 * t).sin();
        let y = step_rpm_notch(&mut bank, x, Some(rpm), fs);
        assert!(y.is_finite());
        if k >= 500 {
            in_sq += x * x;
            out_sq += y * y;
        }
    }
    let atten_db = 10.0 * (out_sq / in_sq).max(1e-12).log10();
    assert!(
        atten_db < -25.0,
        "expected 1st harmonic notched, got {atten_db} dB"
    );
}

#[test]
fn classic_params_default_and_from_vec() {
    let d = ClassicParams::DEFAULT;
    assert_eq!(d.angle_kp, 6.5);
    assert_eq!(d.kp, 0.12);
    assert_eq!(d.ki, 0.08);
    assert_eq!(d.kd, 0.0025);
    assert_eq!(d.k_ff, 0.003);
    assert_eq!(d.d_lpf_hz, 60.0);
    assert_eq!(d.gyro_lpf_hz, 110.0);
    assert_eq!(d.yaw_kp, 0.25);
    assert_eq!(d.yaw_ki, 0.06);

    let p = ClassicParams::from_vec(&[7.0, f32::NAN, 0.1]);
    assert_eq!(p.angle_kp, 7.0);
    assert_eq!(p.kp, d.kp);
    assert_eq!(p.ki, 0.1);
    assert_eq!(p.yaw_ki, d.yaw_ki);
}

#[test]
fn classic_law_reset_low_throttle_and_invalid_inputs() {
    let mut law = ClassicLaw::new(ClassicParams::DEFAULT);
    assert_eq!(law.dyn_notch_hz(0), 75.0);
    assert_eq!(law.dyn_notch_hz(3), 0.0);

    let mut inp = base_input(1000.0);
    inp.target[0] = 0.2;
    let m = law.step(&inp).expect("nominal tick should succeed");
    assert!(m.iter().all(|v| v.is_finite() && (0.0..=1.0).contains(v)));

    // Invalid NaN input returns None.
    let mut bad = inp;
    bad.raw_gyro[0] = f32::NAN;
    assert!(law.step(&bad).is_none());

    // Low throttle clears state cleanly and still outputs bounded commands.
    let mut low = inp;
    low.throttle = 0.05;
    let m_low = law.step(&low).expect("low throttle tick should succeed");
    assert!(m_low
        .iter()
        .all(|v| v.is_finite() && (0.0..=1.0).contains(v)));

    // Reset restores dynamic notches to 75 Hz.
    for k in 0..800 {
        let mut vib = base_input(1000.0);
        vib.raw_gyro[0] = (TAU * 130.0 * k as f32 / 1000.0).sin();
        law.step(&vib).unwrap();
    }
    assert!((law.dyn_notch_hz(0) - 130.0).abs() < 4.0);
    law.reset();
    assert_eq!(law.dyn_notch_hz(0), 75.0);
}

#[test]
fn classic_law_feedforward_and_d_term_signs() {
    let mut law_ff = ClassicLaw::new(ClassicParams {
        k_ff: 0.02,
        kp: 0.0,
        ki: 0.0,
        kd: 0.0,
        ..ClassicParams::DEFAULT
    });
    let mut inp = base_input(1000.0);
    // Prime prev_sp_filt at zero.
    law_ff.step(&inp).unwrap();
    // Positive roll step -> positive roll effort (increases motors 2,3 vs 0,1 in mix_limited).
    inp.target[0] = 0.3;
    let m = law_ff.step(&inp).unwrap();
    let roll_moment = (m[2] + m[3]) - (m[0] + m[1]);
    assert!(
        roll_moment > 0.0,
        "expected positive roll FF, got {roll_moment}"
    );

    let mut law_d = ClassicLaw::new(ClassicParams {
        k_ff: 0.0,
        kp: 0.0,
        ki: 0.0,
        kd: 0.01,
        ..ClassicParams::DEFAULT
    });
    let mut inp_d = base_input(1000.0);
    law_d.step(&inp_d).unwrap();
    // Sudden positive roll gyro -> D-term opposes it (negative roll moment).
    inp_d.raw_gyro[0] = 2.0;
    let m_d = law_d.step(&inp_d).unwrap();
    let d_moment = (m_d[2] + m_d[3]) - (m_d[0] + m_d[1]);
    assert!(
        d_moment < 0.0,
        "expected negative D damping moment, got {d_moment}"
    );
}

#[test]
fn classic_law_iterm_relax_reduces_growth_during_step() {
    let params = ClassicParams {
        kp: 0.0,
        ki: 0.2,
        kd: 0.0,
        k_ff: 0.0,
        ..ClassicParams::DEFAULT
    };
    // Steady angle error (d_sp ~ 0 after settling, well below I_CLAMP = 0.2).
    let mut steady = ClassicLaw::new(params);
    let mut inp = base_input(1000.0);
    inp.target[0] = 0.05;
    let mut prev_roll = 0.0_f32;
    for _ in 0..100 {
        let m = steady.step(&inp).unwrap();
        prev_roll = (m[2] + m[3]) - (m[0] + m[1]);
    }
    let m_after = steady.step(&inp).unwrap();
    let steady_growth = ((m_after[2] + m_after[3]) - (m_after[0] + m_after[1])) - prev_roll;
    assert!(steady_growth > 0.0, "expected positive steady I growth");

    // Rapidly reversing setpoint creates large |d_sp|, reducing I growth.
    let mut fast = ClassicLaw::new(params);
    let mut f_inp = base_input(1000.0);
    f_inp.target[0] = 0.05;
    let m0 = fast.step(&f_inp).unwrap();
    let r0 = (m0[2] + m0[3]) - (m0[0] + m0[1]);
    f_inp.target[0] = -0.05;
    let m1 = fast.step(&f_inp).unwrap();
    let r1 = (m1[2] + m1[3]) - (m1[0] + m1[1]);
    let relaxed_step = (r1 - r0).abs();

    assert!(
        relaxed_step < steady_growth,
        "expected I-term relax ({relaxed_step}) < steady growth ({steady_growth})"
    );
}

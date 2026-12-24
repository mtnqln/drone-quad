use controle::guard::*;

fn sample() -> Input {
    Input {
        radio: Some(Request {
            age: 0.,
            enabled: true,
            axes: [0.; 3],
            throttle: 0.02,
        }),
        assist: None,
        assist_requested: true,
        gyro: [0.; 3],
        accel: [0., 0., 9.81],
    }
}
#[test]
fn transition_boundaries() {
    let mut g = Guard::default();
    let mut f = sample();
    f.radio.as_mut().unwrap().throttle = 0.051;
    assert_eq!(g.step(f).mode, Mode::Idle);
    f.radio.as_mut().unwrap().throttle = 0.05;
    assert_eq!(g.step(f).mode, Mode::Pilot);
    f.radio.as_mut().unwrap().age = 0.5;
    assert_eq!(g.step(f).mode, Mode::Pilot);
    f.radio = None;
    for i in 0..1200 {
        f.gyro[0] = i as f64 / 1200.;
        assert_eq!(g.step(f).mode, Mode::Descent);
    }
    f.gyro[0] = 1.;
    assert_eq!(g.step(f).mode, Mode::Cut);
    assert_eq!(g.step(sample()).mode, Mode::Cut);
    let mut off = sample();
    off.radio.as_mut().unwrap().enabled = false;
    assert_eq!(g.step(off).mode, Mode::Idle);
    assert_eq!(g.step(sample()).mode, Mode::Pilot);
}
#[test]
fn frozen_sensor_and_lockout() {
    let mut g = Guard::default();
    for _ in 0..19 {
        assert_eq!(g.step(sample()).mode, Mode::Pilot);
    }
    assert_eq!(g.step(sample()).mode, Mode::Stop);
    let mut f = sample();
    f.gyro[1] = 0.1;
    assert_eq!(g.step(f).mode, Mode::Stop);
}
#[test]
fn human_priority_and_invalid_assist() {
    let mut g = Guard::default();
    let mut f = sample();
    g.step(f);
    f.radio.as_mut().unwrap().throttle = 0.4;
    f.assist = Some(Request {
        age: 0.2,
        enabled: true,
        axes: [5.; 3],
        throttle: 2.,
    });
    f.assist_requested = false;
    assert!(!g.step(f).assisted);
    f.assist_requested = true;
    let d = g.step(f);
    assert!(d.assisted);
    assert_eq!(d.request.unwrap().axes, [0.25, 0.25, 1.]);
    f.radio.as_mut().unwrap().axes[0] = 0.041;
    assert!(!g.step(f).assisted);
    f.radio.as_mut().unwrap().axes[0] = 0.;
    for age in [-0.01, 0.201, f64::NAN] {
        f.assist.as_mut().unwrap().age = age;
        assert!(!g.step(f).assisted);
    }
}

#[test]
fn first_tick_and_link_loss_override_assistance() {
    let mut guard = Guard::default();
    let mut f = sample();
    f.assist = Some(Request {
        age: 0.,
        enabled: true,
        axes: [0.1; 3],
        throttle: 0.6,
    });
    let start = guard.step(f);
    assert!(!start.assisted);
    assert_eq!(start.request.unwrap().throttle, 0.02);
    f.radio = None;
    let lost = guard.step(f);
    assert_eq!(lost.mode, Mode::Descent);
    assert!(!lost.assisted);
}

#[test]
fn combined_faults_lock_and_need_healthy_reset() {
    for v in [f64::NAN, f64::INFINITY, -161., 161.] {
        for axis in 0..3 {
            let mut g = Guard::default();
            g.step(sample());
            let mut f = sample();
            f.accel[axis] = v;
            f.radio = None;
            assert_eq!(g.step(f).mode, Mode::Stop);
            assert!(g.step(sample()).request.is_none());
            let mut off = sample();
            off.radio.as_mut().unwrap().enabled = false;
            assert_eq!(g.step(off).mode, Mode::Idle);
        }
    }
}

#[test]
fn reproducible_stress() {
    for seed in 1..=16_u32 {
        let mut state = seed;
        let mut next = || {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            state
        };
        let mut g = Guard::default();
        for _ in 0..10000 {
            let mut f = sample();
            f.gyro[1] = f64::from(next() % 200) / 20.;
            let mut tx = f.radio.unwrap();
            tx.throttle = f64::from(next() % 101) / 100.;
            tx.axes = [f64::from(next() % 1000) - 500.; 3];
            f.assist = Some(tx);
            match next() % 23 {
                0 => f.gyro[0] = f64::NAN,
                1 => tx.age = 0.51,
                2 => tx.enabled = false,
                3 => tx.throttle = f64::NAN,
                4 => tx.axes = [0.; 3],
                _ => {}
            }
            f.radio = Some(tx);
            let d = g.step(f);
            assert_eq!(
                d.request.is_some(),
                matches!(d.mode, Mode::Pilot | Mode::Descent)
            );
            if let Some(req) = d.request {
                assert!((0.0..=1.0).contains(&req.throttle));
                assert!(
                    req.axes[0].abs() <= 0.65
                        && req.axes[1].abs() <= 0.65
                        && req.axes[2].abs() <= 4.5
                );
            }
            if d.assisted {
                assert_eq!(tx.axes, [0.; 3]);
            }
        }
    }
}

#[test]
fn healthy_disarm_required_after_gyro_fault() {
    for bad in [35.01, -35.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut g = Guard::default();
        let mut f = sample();
        f.gyro = [35., -35., 0.];
        f.accel = [160., -160., 0.];
        assert_eq!(g.step(f).mode, Mode::Pilot);
        f.gyro[2] = bad;
        f.radio.as_mut().unwrap().enabled = false;
        assert_eq!(g.step(f).mode, Mode::Stop);
        assert!(g.step(sample()).request.is_none());
        f.gyro[2] = 0.;
        assert_eq!(g.step(f).mode, Mode::Idle);
        assert_eq!(g.step(sample()).mode, Mode::Pilot);
    }
}

#[test]
fn recovered_link_restarts_descent_timer() {
    let mut g = Guard::default();
    for _ in 0..60 {
        assert_eq!(g.step(sample()).mode, Mode::Pilot);
        for i in 1..=3 * HZ {
            let f = Input {
                radio: None,
                gyro: [f64::from(i % 2); 3],
                ..sample()
            };
            assert_eq!(g.step(f).mode, Mode::Descent);
        }
    }
}

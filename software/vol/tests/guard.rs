use controle::guard::*;

fn sample() -> Input {
    Input {
        radio: Some(Request {
            age_us: 0,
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
    f.radio.as_mut().unwrap().age_us = 500000;
    assert_eq!(g.step(f).mode, Mode::Pilot);
    f.radio.as_mut().unwrap().throttle = 0.051;
    assert_eq!(g.step(f).mode, Mode::Pilot);
    f.radio = None;
    for i in 0..1200 {
        f.gyro[0] = i as f32 / 1200.;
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
        age_us: 200000,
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
    for age in [-10000, 201000, i64::MAX] {
        f.assist.as_mut().unwrap().age_us = age;
        assert!(!g.step(f).assisted);
    }
}

#[test]
fn first_tick_and_link_loss_override_assistance() {
    let mut guard = Guard::default();
    let mut f = sample();
    f.assist = Some(Request {
        age_us: 0,
        enabled: true,
        axes: [0.1; 3],
        throttle: 0.6,
    });
    let start = guard.step(f);
    assert!(!start.assisted);
    assert_eq!(start.request.unwrap().throttle, 0.02);
    f.radio.as_mut().unwrap().throttle = 0.4;
    assert!(guard.step(f).assisted);
    f.radio = None;
    let lost = guard.step(f);
    assert_eq!(lost.mode, Mode::Descent);
    assert!(!lost.assisted);
}

#[test]
fn combined_faults_lock_and_need_healthy_reset() {
    for v in [f32::NAN, f32::INFINITY, -161., 161.] {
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
            f.gyro[1] = (next() % 200) as f32 / 20.;
            let mut tx = f.radio.unwrap();
            tx.throttle = (next() % 101) as f32 / 100.;
            tx.axes = [(next() % 1000) as f32 - 500.; 3];
            f.assist = Some(tx);
            match next() % 23 {
                0 => f.gyro[0] = f32::NAN,
                1 => tx.age_us = 510000,
                2 => tx.enabled = false,
                3 => tx.throttle = f32::NAN,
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
    for bad in [35.01, -35.01, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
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
    g.step(sample());
    let mut flying = sample();
    flying.radio.as_mut().unwrap().throttle = 0.4;
    for _ in 0..60 {
        assert_eq!(g.step(flying).mode, Mode::Pilot);
        for i in 1..=3 * HZ {
            let f = Input {
                radio: None,
                gyro: [(i % 2) as f32; 3],
                ..sample()
            };
            assert_eq!(g.step(f).mode, Mode::Descent);
        }
    }
}

#[test]
fn exact_age_limits() {
    let mut g = Guard::default();
    let mut f = sample();
    g.step(f);
    f.radio.as_mut().unwrap().throttle = 0.4;
    f.assist = f.radio;
    for age in [199999, 200000, 200001, -1] {
        f.assist.as_mut().unwrap().age_us = age;
        assert_eq!(g.step(f).assisted, (0..=200000).contains(&age));
    }
    for age in [499999, 500000, 500001, -1] {
        f.radio.as_mut().unwrap().age_us = age;
        assert_eq!(g.step(f).mode == Mode::Pilot, (0..=500000).contains(&age));
    }
}

fn with_throttle(throttle: f32) -> Input {
    let mut f = sample();
    f.radio.as_mut().unwrap().throttle = throttle;
    f
}
fn lost(i: usize) -> Input {
    Input {
        radio: None,
        gyro: [(i % 2) as f32; 3],
        ..sample()
    }
}
#[test]
fn radio_loss_cuts_only_before_the_first_flight() {
    for (highest, mode) in [
        (0., Mode::Cut),
        (0.05, Mode::Cut),
        (0.05_f32.next_up(), Mode::Descent),
        (0.6, Mode::Descent),
    ] {
        let mut g = Guard::default();
        g.step(sample());
        g.step(with_throttle(highest));
        // Back to low throttle in the air: still a flight.
        g.step(with_throttle(0.));
        assert_eq!(g.step(lost(0)).mode, mode, "{highest}");
        // A new arming forgets the last flight.
        let mut off = sample();
        off.radio.as_mut().unwrap().enabled = false;
        assert_eq!(g.step(off).mode, Mode::Idle);
        assert_eq!(g.step(sample()).mode, Mode::Pilot);
        assert_eq!(g.step(lost(1)).mode, Mode::Cut);
    }
}
#[test]
fn second_radio_loss_at_low_throttle_still_descends() {
    let mut g = Guard::default();
    g.step(sample());
    g.step(with_throttle(0.4));
    for i in 0..3 {
        assert_eq!(g.step(lost(i)).mode, Mode::Descent);
        assert_eq!(g.step(with_throttle(0.)).mode, Mode::Pilot);
    }
}
#[test]
fn assist_needs_a_raised_throttle() {
    let mut g = Guard::default();
    g.step(sample());
    for (throttle, assisted) in [
        (0.05, false),
        (0.05_f32.next_up(), true),
        (0.4, true),
        (0., false),
        (0.4, true),
    ] {
        let mut f = with_throttle(throttle);
        f.assist = with_throttle(0.6).radio;
        let d = g.step(f);
        assert_eq!(d.assisted, assisted, "{throttle}");
        assert_eq!(
            d.request.unwrap().throttle,
            if assisted { 0.6 } else { throttle }
        );
    }
}

/// Pilot at `stick`, assist at `assist`. The gyro moves, so the stuck sensor stop stays out.
fn helped(stick: f32, assist: f32, i: usize) -> Input {
    Input {
        assist: with_throttle(assist).radio,
        gyro: [(i % 2) as f32; 3],
        ..with_throttle(stick)
    }
}
fn flying() -> Guard {
    let mut g = Guard::default();
    g.step(sample());
    g.step(with_throttle(0.4));
    g
}
#[test]
fn a_frozen_low_assist_gives_control_back() {
    // Below 0.15 the limit makes different requests equal.
    for assist in [[0.3; 2], [0., 0.1]] {
        let mut g = flying();
        for i in 0..=80 {
            assert!(g.step(helped(0.4, assist[i % 2], i)).assisted, "{i}");
        }
        for i in 81..2000 {
            let d = g.step(helped(0.4, assist[i % 2], i));
            assert!(!d.assisted && d.mode == Mode::Pilot, "{i}");
            assert_eq!(d.request.unwrap().throttle, 0.4);
        }
        // Neither a lower stick nor the assist switch gives control to the same command.
        assert!(!g.step(helped(0.1, assist[0], 0)).assisted);
        let mut off = helped(0.4, assist[0], 1);
        off.assist_requested = false;
        assert!(!g.step(off).assisted);
        assert!(!g.step(helped(0.4, assist[0], 0)).assisted);
        // A new throttle does.
        assert!(g.step(helped(0.4, 0.31, 1)).assisted);
    }
}
#[test]
fn moving_axes_do_not_hide_a_frozen_throttle() {
    let mut g = flying();
    for i in 0..200 {
        let mut f = helped(0.4, 0.3, i);
        f.assist.as_mut().unwrap().axes = [i as f32 * 1e-3; 3];
        assert_eq!(g.step(f).assisted, i <= 80, "{i}");
    }
}
#[test]
fn gaps_do_not_restart_the_time_of_a_frozen_assist() {
    let mut g = flying();
    let mut followed = 0;
    for i in 0..1000 {
        let mut f = helped(0.4, 0.3, i);
        if i % 40 >= 20 {
            f.assist = None;
        }
        followed += usize::from(g.step(f).assisted);
    }
    assert_eq!(followed, 81);
}
#[test]
fn a_live_or_high_assist_keeps_control() {
    // Same throttle as the pilot or more: the drone cannot fall because of the assist.
    for assist in [0.4, 0.6] {
        let mut g = flying();
        assert!((0..2000).all(|i| g.step(helped(0.4, assist, i)).assisted));
        // The pilot asks for more: the control comes back at once.
        assert!(!g.step(helped(0.61, assist, 0)).assisted);
    }
    // A low throttle that changes every 0.2 s, for example a descent.
    let mut g = flying();
    assert!((0..2000).all(|i| {
        let assist = 0.3 + 0.001 * (i / 80 % 2) as f32;
        g.step(helped(0.4, assist, i)).assisted
    }));
}

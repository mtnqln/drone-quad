use controle::cascade::Cascade;

fn load(pid: &mut Cascade, yaw: f32, t: f32) -> f32 {
    let m = pid
        .step([-0.06, 0.06, 0.], [0.; 2], [0., 0., yaw], t, 0.001)
        .unwrap();
    (m[2] + m[3] - m[0] - m[1]) * 0.25 + 0.12 * 0.27
}

#[test]
fn no_extra_on_ground_or_after_imbalanced_spool_up() {
    let mut pid = Cascade::default();
    for _ in 0..2000 {
        assert!(load(&mut pid, 0., 0.45).abs() <= 0.00801);
    }
    pid.reset();
    for i in 0..5000 {
        let t = 0.1 + 0.35 * i as f32 / 5000.;
        assert!(load(&mut pid, -0.15, t).abs() <= 0.00801);
    }
}

#[test]
fn trim_survives_a_knock_then_clears_smoothly_at_low_throttle() {
    let mut pid = Cascade::default();
    for _ in 0..2000 {
        load(&mut pid, -0.15, 0.45);
    }
    let before = load(&mut pid, -0.15, 0.45);
    assert!(before < -0.02, "no extra {before}");
    // A yaw impulse closes the gate without adding a roll derivative.
    let after = load(&mut pid, 3.5, 0.45);
    assert!((after - before).abs() < 0.002);
    let mut prior = [0.; 4];
    for i in 0..30 {
        let t = if i == 0 { 0.45 } else { 0.079 };
        let m = pid.step([0.; 3], [0.; 2], [0.; 3], t, 0.001).unwrap();
        let delta = m.map(|v| v - t);
        if i > 0 {
            for j in 0..4 {
                assert!(
                    (delta[j] - prior[j]).abs() <= 0.010001,
                    "{prior:?} -> {delta:?}"
                );
            }
        }
        prior = delta;
    }
    assert_eq!(prior, [0.; 4]);
}

#[test]
fn throttle_sweep_preserves_motor_continuity() {
    let mut pid = Cascade::default();
    let mut step = |t| {
        pid.step([0.2, -0.15, 0.], [0.; 2], [0.; 3], t, 0.001)
            .unwrap()
    };
    for _ in 0..1499 {
        step(0.85);
    }
    let mut old = step(0.85);
    for i in 1..=770 {
        let next = step(0.85 - i as f32 * 0.001);
        assert!(next
            .into_iter()
            .zip(old)
            .all(|(m, p)| (m - p).abs() <= 0.005));
        old = next;
    }
}

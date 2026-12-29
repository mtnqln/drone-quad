#[test]
fn wait_boundary_k_and_cancel() {
    let mut s = roll(true);
    s.wait_rate2 = 4.;
    s.wait_us = 17_500;
    assert_eq!(tick(&mut s, 1.99, 0.3, 10.), None);
    assert_eq!(s.wait_us, 20_000);
    assert_eq!(tick(&mut s, 2., 0.3, 10.), Some(CutReason::WildTakeoff));

    let mut s = roll(true);
    s.wait_rate2 = 4.;
    assert_eq!(tick(&mut s, 1.8, 0.3, 10.), None);
    assert_eq!(s.wait_rate2, 4.);
    assert_eq!(tick(&mut s, 1.799, 0.3, 10.), None);
    assert_eq!(s.wait_rate2, 0.);
}

#[test]
fn spin_boundary_and_inversion_priority() {
    let mut s = roll(true);
    let sample = |s: &mut Safety, z| {
        s.step(
            [0.; 3],
            [0.; 3],
            [2., 0., 8.],
            [0., 0., z],
            [0.5; 4],
            0.5,
            500,
            0.0005,
        )
    };
    for _ in 0..199 {
        assert_eq!(sample(&mut s, 10.), None);
    }
    assert_eq!(sample(&mut s, 10.), Some(CutReason::WildTakeoff));
    s.accel_filt[2] = -9.;
    s.inverted_us = 79_500;
    s.wait_rate2 = 4.;
    s.wait_us = 19_500;
    assert_eq!(sample(&mut s, -9.), Some(CutReason::UpsideDown));
}

#[test]
fn yaw_runaway_boundary() {
    let mut s = roll(true);
    let sample = |s: &mut Safety, yaw| {
        s.step(
            [0.; 3],
            [0.; 3],
            [0., 0., yaw],
            [0., 0., 10.],
            [0.3, 0.7, 0.7, 0.3],
            0.5,
            500,
            0.0005,
        )
    };
    assert_eq!(sample(&mut s, 0.1), None);
    for _ in 0..119 {
        assert_eq!(sample(&mut s, 2.), None);
    }
    assert_eq!(sample(&mut s, 2.), Some(CutReason::WildTakeoff));
}

#[test]
fn roll_and_spiral_hold_boundary_after_the_same_tick() {
    let mut s = roll(true);
    let sample = |s: &mut Safety, rate| {
        s.step(
            [0.; 3],
            [0.3, 0., 0.],
            [rate, 0., 0.],
            [0., 0., 10.],
            [0.7, 0.7, 0.3, 0.3],
            0.5,
            500,
            0.0005,
        )
    };
    assert_eq!(sample(&mut s, 0.5), None);
    s.spiral_active = true;
    s.spiral_min2 = 0.25;
    for _ in 0..109 {
        assert_eq!(sample(&mut s, 3.), None);
        assert_eq!(s.wait_rate2, 0.);
    }
    assert_eq!(sample(&mut s, 3.), None);
    assert_eq!(s.runaway_us[0], 55_000);
    assert_eq!(s.spiral_us, 55_000);
    assert_eq!(s.wait_rate2, 9.);
}

#[test]
fn inversion_tick_edges_and_powered_idle_cancel() {
    let do_step = |s: &mut Safety, drive, z| {
        s.step(
            [0.; 3],
            [0.; 3],
            [2., 0., 0.],
            [0., 0., z],
            [0.5; 4],
            drive,
            500,
            0.0005,
        )
    };
    let mut s = roll(true);
    s.on_arm([0., 0., -1000.], true);
    for _ in 0..199 {
        assert_eq!(do_step(&mut s, 0.5, 10.), None);
    }
    assert_eq!(s.inverted_us, 99_500);
    assert_eq!(do_step(&mut s, 0.5, 10.), Some(CutReason::UpsideDown));

    let mut s = roll(true);
    s.on_arm([0., 0., -9.], true);
    s.inverted_us = 79_000;
    assert_eq!(do_step(&mut s, 0.5, -9.), None);
    assert_eq!(do_step(&mut s, 0.5, -9.), Some(CutReason::UpsideDown));

    let mut s = roll(true);
    s.wait_rate2 = 4.;
    assert_eq!(do_step(&mut s, 0.05, 10.), None);
    assert_eq!(s.wait_rate2, 0.);
    assert!(s.proven);
}

#[test]
fn wait_boundary_k_cancel_and_integer_rounding() {
    let mut s = roll(true);
    s.wait_rate2 = 4_000_000;
    s.wait = 17_500;
    assert_eq!(tick(&mut s, 1_999_999, 300_000, 2000), None);
    assert_eq!(s.wait, 20_000);
    assert_eq!(
        tick(&mut s, 2_000_000, 300_000, 2000),
        Some(CutReason::WildTakeoff)
    );

    let mut s = roll(true);
    s.wait_rate2 = 4_000_000;
    assert_eq!(tick(&mut s, 1_800_000, 300_000, 2000), None);
    assert_eq!(s.wait_rate2, 4_000_000);
    assert_eq!(tick(&mut s, 1_799_999, 300_000, 2000), None);
    assert_eq!(s.wait_rate2, 0);
}

#[test]
fn spin_boundary_and_inversion_priority() {
    let mut s = roll(true);
    let d = Drive {
        axes: [0; 3],
        motors: [0; 4],
        error: [0; 3],
    };
    let sample = |s: &mut Safety, z| {
        s.check(
            [0; 3],
            [0; 3],
            [2_000_000, 0, 8_000_000],
            z,
            &d,
            [500, 500_000],
        )
    };
    for _ in 0..199 {
        assert_eq!(sample(&mut s, 2000), None);
    }
    assert_eq!(sample(&mut s, 2000), Some(CutReason::WildTakeoff));
    s.z = Some(-9_000_000);
    s.inverted = 79_500;
    s.wait_rate2 = 4_000_000;
    s.wait = 19_500;
    assert_eq!(sample(&mut s, -1800), Some(CutReason::UpsideDown));
}

#[test]
fn yaw_runaway_boundary() {
    let mut s = roll(true);
    let d = Drive {
        axes: [0, 0, -200_000],
        motors: [0; 4],
        error: [0; 3],
    };
    let sample =
        |s: &mut Safety, yaw| s.check([0; 3], [0; 3], [0, 0, yaw], 2000, &d, [500, 500_000]);
    assert_eq!(sample(&mut s, 100_000), None);
    for _ in 0..119 {
        assert_eq!(sample(&mut s, 2_000_000), None);
    }
    assert_eq!(sample(&mut s, 2_000_000), Some(CutReason::WildTakeoff));
}

#[test]
fn roll_and_spiral_hold_at_55_ms() {
    let mut s = roll(true);
    let d = Drive {
        axes: [-200_000, 0, 0],
        motors: [0; 4],
        error: [0; 3],
    };
    let sample =
        |s: &mut Safety, r| s.check([0; 3], [300_000, 0, 0], [r, 0, 0], 2000, &d, [500, 500_000]);
    assert_eq!(sample(&mut s, 500_000), None);
    s.spiral_min = Some(250_000);
    for _ in 0..109 {
        assert_eq!(sample(&mut s, 3_000_000), None);
        assert_eq!(s.wait_rate2, 0);
    }
    assert_eq!(sample(&mut s, 3_000_000), None);
    assert_eq!(s.axes[0].runaway, 55_000);
    assert_eq!(s.spiral, 55_000);
    assert_eq!(s.wait_rate2, 9_000_000);
}

#[test]
fn inversion_tick_edges_and_powered_idle_cancel() {
    let d = Drive {
        axes: [0; 3],
        motors: [0; 4],
        error: [0; 3],
    };
    let do_step = |s: &mut Safety, throttle, z| {
        s.check([0; 3], [0; 3], [2_000_000, 0, 0], z, &d, [500, throttle])
    };
    let mut s = roll(true);
    s.arm(-200_000);
    for _ in 0..199 {
        assert_eq!(do_step(&mut s, 500_000, 2000), None);
    }
    assert_eq!(s.inverted, 99_500);
    assert_eq!(do_step(&mut s, 500_000, 2000), Some(CutReason::UpsideDown));

    let mut s = roll(true);
    s.arm(-1800);
    s.inverted = 79_000;
    assert_eq!(do_step(&mut s, 500_000, -1800), None);
    assert_eq!(do_step(&mut s, 500_000, -1800), Some(CutReason::UpsideDown));

    let mut s = roll(true);
    s.wait_rate2 = 4_000_000;
    assert_eq!(do_step(&mut s, 50_000, 2000), None);
    assert_eq!(s.wait_rate2, 0);
    assert!(s.proven);
}

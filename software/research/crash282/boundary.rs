// Included inside each instrumented study-three Safety module.
use super::super::super::crash282 as trace;
use super::*;

fn step(
    safety: &mut Safety,
    axis: usize,
    rate: f64,
    angle: f64,
    drive: f64,
    throttle: f64,
    yaw: f64,
    z: f64,
) -> (Option<CutReason>, trace::Window) {
    trace::enable(true);
    super::super::super::ignore_stops(false);
    let result = native_step(safety, axis, rate, angle, drive, throttle, yaw, z);
    (result, trace::take().unwrap())
}

fn roll(
    safety: &mut Safety,
    rate: f64,
    angle: f64,
    drive: f64,
) -> (Option<CutReason>, trace::Window) {
    step(safety, 0, rate, angle, drive, 0.5, 0., 10.)
}

#[test]
fn braking_hold_boundaries_and_confirmation() {
    for confirmed in [false, true] {
        let mut s = Setup::safety(confirmed);
        for tick in 1..26 {
            let (cut, w) = roll(&mut s, 9., 0.75, 0.25);
            assert_eq!(cut, None);
            assert_eq!(w.confirmed, confirmed);
            assert_eq!(w.after[6], 2500 * tick);
            assert_eq!(w.brake_gates, Some([false, true, true, true]));
        }
        let (cut, w) = roll(&mut s, 9., 0.75, 0.25);
        assert_eq!(cut, Some(CutReason::Crash));
        assert_eq!(w.site, Some("braking"));
        assert_eq!(w.after[6], 65000);
        assert_eq!(w.brake_gates, Some([true; 4]));
    }
}

#[test]
fn braking_dot_tilt_and_rate_boundaries() {
    let mut s = Setup::safety(true);
    let (_, below) = roll(&mut s, 8., 0.75, 0.074999);
    assert!(below.brake_evaluated && below.brake_gates.is_none());
    assert_eq!(below.after[6], 0);
    let (_, equal) = roll(&mut s, 8., 0.75, 0.075);
    assert_eq!(equal.brake_gates, Some([false, true, false, true]));
    assert_eq!(equal.after[6], 2500);
    for (rate, angle, gates) in [
        (9., 0.749999, [true, false, true, true]),
        (8.999999, 0.75, [true, true, false, true]),
    ] {
        let mut s = Setup::safety(true);
        for _ in 0..25 {
            assert_eq!(roll(&mut s, rate, angle, 0.25).0, None);
        }
        let (cut, w) = roll(&mut s, rate, angle, 0.25);
        assert_eq!(cut, None);
        assert_eq!(w.brake_gates, Some(gates));
    }
}

#[test]
fn peak_interruption_and_idle_are_visible() {
    let mut s = Setup::safety(true);
    roll(&mut s, 10., 0.75, 0.25);
    for _ in 0..24 {
        assert_eq!(roll(&mut s, 9., 0.75, 0.25).0, None);
    }
    let (cut, falling) = roll(&mut s, 9., 0.75, 0.25);
    assert_eq!(cut, None);
    assert_eq!(falling.brake_gates, Some([true, true, true, false]));
    assert!(falling.speed2 < falling.peak2);
    assert_eq!(roll(&mut s, 10., 0.75, 0.25).1.site, Some("braking"));

    let (_, interrupted) = roll(&mut s, 9., 0.75, 0.);
    assert_eq!((interrupted.before[6], interrupted.after[6]), (67500, 0));
    let (_, restarted) = roll(&mut s, 9., 0.75, 0.25);
    assert_eq!(restarted.brake_gates, Some([false, true, true, true]));
    assert_eq!(restarted.peak2, restarted.speed2);
    let (_, idle) = step(&mut s, 0, 9., 0.75, 0.25, 0.05, 0., 10.);
    assert!(idle.idle && !idle.brake_evaluated);
    assert_eq!((idle.before[6], idle.after[6]), (2500, 0));
    assert_eq!(roll(&mut s, 9., 0.75, 0.25).1.after[6], 2500);
}

#[test]
fn native_axis_labels_and_competing_returns() {
    for (axis, site) in ["roll_tumble", "pitch_tumble"].into_iter().enumerate() {
        let mut s = Setup::safety(true);
        Setup::prime_tumble(&mut s, axis);
        let (cut, w) = step(&mut s, axis, 6., 1., 0.25, 0.5, 0., 10.);
        assert_eq!(cut, Some(CutReason::Crash));
        assert_eq!(w.site, Some(site));
    }
    let spin_event = |s: &mut Safety| step(s, 0, 9., 0.75, 0.4, 0.5, 6.1, 157.);
    let mut s = Setup::safety(true);
    Setup::prime_spin(&mut s);
    assert_eq!(spin_event(&mut s).1.site, Some("spin_impact"));
    let mut s = Setup::safety(true);
    Setup::prime_spin(&mut s);
    s.braking_us = 62500;
    let (cut, w) = spin_event(&mut s);
    assert_eq!(cut, Some(CutReason::Crash));
    assert_eq!(w.site, Some("braking"));

    let mut s = Setup::safety(true);
    Setup::prime_inversion(&mut s);
    s.braking_us = 62500;
    let (cut, w) = step(&mut s, 0, 9., 1.25, 0.25, 0.5, 0., -10.);
    assert_eq!(cut, Some(CutReason::UpsideDown));
    assert_eq!(w.site, None);
    assert!(!w.brake_evaluated);
}

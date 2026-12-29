use super::*;
use std::f64::consts::FRAC_PI_2;

fn cmd(axes: [f64; 3]) -> Consigne {
    Consigne {
        age_us: 0,
        active: true,
        axes,
        gaz: 0.37,
    }
}

fn sight(position: [f64; 2], heading: f64) -> Option<Sight> {
    Some(Sight { position, heading })
}

fn drift(pilot: &mut Pilot, first: u64, last: u64, velocity: [f64; 2], heading: f64) {
    for t in (first..=last).step_by(10_000) {
        let s = sight(velocity.map(|x| x * t as f64 * 1e-6), heading);
        pilot.radio(t, Some(cmd([0.0; 3])), s, true);
    }
}

#[test]
fn signed_dominant_axis_and_rotated_heading() {
    for (velocity, yaw, expected) in [
        ([0.2, 0.8], 0.0, [6, 0]),
        ([0.8, 0.2], 0.0, [0, -6]),
        ([-0.8, -0.2], 0.0, [0, 6]),
        ([0.2, -0.8], 0.0, [-6, 0]),
        ([0.8, 0.2], FRAC_PI_2, [-6, 0]),
        ([0.2, 0.8], FRAC_PI_2, [0, -6]),
    ] {
        let mut p = Pilot::new(Some(NOMINAL), [0; 2]);
        drift(&mut p, 0, 750_000, velocity, yaw);
        assert_eq!(p.trim, expected, "{velocity:?}, {yaw}");
    }
}

#[test]
fn delay_and_minimum_cadence() {
    let mut p = Pilot::new(Some(NOMINAL), [0; 2]);
    drift(&mut p, 0, 740_000, [1.0, 0.0], 0.0);
    assert_eq!(p.trim, [0; 2]);
    drift(&mut p, 750_000, 1_240_000, [1.0, 0.0], 0.0);
    assert_eq!(p.trim, [0, -6]);
    drift(&mut p, 1_250_000, 1_250_000, [1.0, 0.0], 0.0);
    assert_eq!(p.trim, [0, -12]);
}

#[test]
fn zero_small_and_reversing_drift_do_not_click() {
    for velocity in [[0.0; 2], [0.02, -0.03]] {
        let mut p = Pilot::new(Some(NOMINAL), [0; 2]);
        drift(&mut p, 0, 2_000_000, velocity, 0.0);
        assert_eq!(p.trim, [0; 2]);
    }
    let mut p = Pilot::new(Some(NOMINAL), [0; 2]);
    for t in (0..=750_000).step_by(10_000) {
        let x = 0.25 - (t as f64 * 1e-6 - 0.25).abs();
        p.radio(t, Some(cmd([0.0; 3])), sight([x, 0.0], 0.0), true);
    }
    assert_eq!(p.trim, [0; 2]);
}

#[test]
fn saturation_and_reversal() {
    let mut p = Pilot::new(Some(NOMINAL), [0; 2]);
    drift(&mut p, 0, 6_000_000, [1.0, 0.0], 0.0);
    assert_eq!(p.trim, [0, -60]);
    assert_eq!(p.clicks, 10);
    assert!(p.blocked > 0);
    drift(&mut p, 6_010_000, 6_500_000, [-1.0, 0.0], 0.0);
    assert_eq!(p.trim, [0, -60]);
    drift(&mut p, 6_510_000, 7_000_000, [-1.0, 0.0], 0.0);
    assert_eq!(p.trim, [0, -54]);
}

#[test]
fn trims_only_roll_and_pitch_keep_held_frame_and_preserve_zero_trim() {
    let raw = cmd([0.30, -0.07, 0.823]);
    let mut plain = Pilot::new(None, [0; 2]);
    assert_eq!(
        plain.radio(0, Some(raw), None, false).unwrap().axes,
        raw.axes
    );
    let mut p = Pilot::new(None, [24, -24]);
    let first = p.radio(0, Some(raw), None, false).unwrap();
    assert!(first.axes[0] > raw.axes[0] && first.axes[1] < raw.axes[1]);
    assert_eq!((first.gaz, first.axes[2]), (raw.gaz, raw.axes[2]));
    p.trim = [-24, 24];
    let held = Consigne {
        age_us: 1000,
        ..raw
    };
    let again = p.radio(1000, Some(held), None, false).unwrap();
    assert_eq!((again.age_us, again.axes), (1000, first.axes));
    assert_ne!(
        p.radio(20_000, Some(raw), None, false).unwrap().axes,
        first.axes
    );
}

#[test]
fn missing_disarmed_manoeuvring_and_deliberate_descent_break_observation() {
    for pause in [
        None,
        Some(Consigne {
            active: false,
            ..cmd([0.0; 3])
        }),
        Some(cmd([0.1, 0.0, 0.0])),
        Some(cmd([0.0, 0.2, 0.0])),
        Some(cmd([0.0, 0.0, 1.0])),
        Some(cmd([0.0; 3])),
    ] {
        let mut p = Pilot::new(Some(NOMINAL), [0; 2]);
        drift(&mut p, 0, 500_000, [1.0, 0.0], 0.0);
        let eligible = !pause.is_some_and(|c| c.active && c.axes == [0.0; 3]);
        let got = p.radio(510_000, pause, sight([0.51, 0.0], 0.0), eligible);
        assert_eq!(got.is_some(), pause.is_some());
        if let (Some(expected), Some(actual)) = (pause, got) {
            assert_eq!(actual.active, expected.active);
        }
        drift(&mut p, 520_000, 1_260_000, [1.0, 0.0], 0.0);
        assert_eq!(p.trim, [0; 2]);
    }
    let mut p = Pilot::new(None, [24, -24]);
    let off = Consigne {
        active: false,
        ..cmd([0.0; 3])
    };
    let got = p.radio(0, Some(off), None, false).unwrap();
    assert_eq!((got.active, got.axes), (false, [0.0; 3]));
    assert_eq!(p.trim, [24, -24]);
}

#[test]
fn radio_deadband_uses_driver_calm_curve_and_clamps() {
    assert_eq!(adjust(0.0, 6), 0.0);
    assert_eq!(adjust(0.0, -8), 0.0);
    let a = adjust(0.0, 12);
    assert!((a - 0.00164584).abs() < 1e-8, "{a}");
    assert_eq!(adjust(0.0, -12), -a);
    assert_eq!(adjust(0.5, 60), 0.5);
    assert_eq!(adjust(-0.5, -60), -0.5);
}

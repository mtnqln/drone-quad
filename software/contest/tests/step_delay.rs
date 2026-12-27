//! Tests for step delay measurement (issue 316).
//!
//! A controller made slower on purpose (`angle_kp` 3.6 instead of 4.5) must get a clearly worse
//! step delay (more than 10 %). The old rotation-rate peak-delta measure failed this check.

use contest::{
    fleets::{FlightSpec, Group},
    present::CascadeGains,
    sim::{run_fleet, ControllerKind, FlightResult},
    stats::{composite_score_point, composite_score_point_real, DroneGroupResults},
};
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

const TUNE_BASE: u64 = 1_390_000;

#[test]
fn slower_controller_has_more_than_10_pct_worse_step_delay() {
    let base_gains = CascadeGains::PRESENT;
    let slow_gains = CascadeGains {
        angle_kp: 3.6,
        ..base_gains
    };
    assert_eq!(base_gains.angle_kp, 4.5);

    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for hz in [1000u32, 2000] {
            let specs = FlightSpec::fleet(drone, TUNE_BASE, &[Group::Step], 12, hz);
            let fast = DroneGroupResults::from_flat(
                &[Group::Step],
                12,
                run_fleet(&specs, ControllerKind::Present, hz, 4),
            );
            let slow = DroneGroupResults::from_flat(
                &[Group::Step],
                12,
                run_fleet(&specs, ControllerKind::PresentTuned(slow_gains), hz, 4),
            );
            let d_fast = fast.mean_delay_ms();
            let d_slow = slow.mean_delay_ms();
            let pct = 100.0 * (d_slow - d_fast) / d_fast;
            assert!(
                pct > 10.0,
                "{} {} Hz: expected slower controller (angle_kp 3.6 vs 4.5) to have >10% worse delay, got {d_fast:.3} -> {d_slow:.3} ms ({pct:+.2}%)",
                drone.nom,
                hz
            );
            let d_old_fast = fast.mean_delay_old_ms();
            let d_old_slow = slow.mean_delay_old_ms();
            assert!(
                d_old_fast > 0.0 && d_old_slow > 0.0,
                "delay_old_ms must stay readable"
            );
            let old_pct = 100.0 * (d_old_slow - d_old_fast) / d_old_fast;
            assert!(
                old_pct < 10.0,
                "{} {} Hz: old measure should fail the >10% check, got {d_old_fast:.3} -> {d_old_slow:.3} ms ({old_pct:+.2}%)",
                drone.nom,
                hz
            );
            eprintln!(
                "{:11} {hz} Hz: new {:.2} -> {:.2} ms ({pct:+.2}%) | old {:.2} -> {:.2} ms ({old_pct:+.2}%)",
                drone.nom, d_fast, d_slow, d_old_fast, d_old_slow
            );
        }
    }
}

#[test]
fn composite_score_uses_new_delay_not_old() {
    let mk = |delay_ms, delay_old_ms| {
        let mut r = DroneGroupResults::default();
        let f = FlightResult {
            gust_err_deg: 2.0,
            delay_ms,
            delay_old_ms,
            overshoot_pct: 2.0,
            wobble_rad_s: 0.5,
            ..FlightResult::default()
        };
        r.by_group[Group::Gust.index()].push(f);
        r.by_group[Group::Step.index()].push(f);
        r.by_group[Group::Descent.index()].push(f);
        r.by_group[Group::DescentReal.index()].push(f);
        r
    };
    let base = mk(50.0, 50.0);
    // Double new delay (+0.25 to score), halve old delay (must be ignored).
    let cand = mk(100.0, 25.0);
    assert!((composite_score_point(&cand, &base) - 1.25).abs() < 1e-12);
    assert!((composite_score_point_real(&cand, &base) - 1.25).abs() < 1e-12);
}

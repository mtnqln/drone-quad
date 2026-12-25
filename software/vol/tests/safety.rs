//! Unit and boundary tests for wild takeoff, blocked, upside-down and crash protection.
use controle::{
    battery::BatteryLimits,
    guard::{Mode, Request},
    safety::CutReason,
    Mesures, Profil, Vol,
};

fn profil() -> Profil {
    Profil {
        gaz_descente: 0.25,
        drag: 0.1344,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    }
}

fn radio(enabled: bool, throttle: f32, axes: [f32; 3]) -> Option<Request> {
    Some(Request {
        age_us: 0,
        enabled,
        axes,
        throttle,
    })
}

fn sample(t: u64, gyro: [f32; 3], accel: [f32; 3]) -> Mesures {
    // 251 is prime, so this tiny dither changes at every supported rate (400..8000 Hz)
    // and never triggers the 50 ms frozen-gyro detector.
    let jitter = (t % 251) as f32 * 1e-6;
    Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [gyro[0] + jitter, gyro[1], gyro[2]],
        accel,
        rpm: None,
        aide_demandee: false,
    }
}

/// After any safety cut, motors stay zero while switch is ON (even at zero throttle or radio loss),
/// and require switch OFF then switch ON (with low throttle and upright attitude) to restart.
fn verify_switch_cycle_restart<const F: u32>(v: &mut Vol<F>, mut t: u64, expected: CutReason) {
    let dt = 1_000_000 / u64::from(F);
    assert_eq!(v.cut_reason(), Some(expected));

    // Switch still ON at zero throttle, upright: must STAY Mode::Stop with zero motors.
    for _ in 0..40 {
        t += dt;
        let s = v.pas(
            sample(t, [0.; 3], [0., 0., 9.81]),
            radio(true, 0.0, [0.; 3]),
            None,
        );
        assert_eq!(s.mode, Mode::Stop);
        assert_eq!(s.moteurs, [0.; 4]);
    }
    // Radio loss while in Stop: must STAY Mode::Stop.
    t += dt;
    let s = v.pas(sample(t, [0.; 3], [0., 0., 9.81]), None, None);
    assert_eq!(s.mode, Mode::Stop);
    assert_eq!(s.moteurs, [0.; 4]);

    // Switch OFF with upright still IMU: enters Mode::Idle and lets attitude settle if tilted.
    for _ in 0..(F as u64 / 2) {
        t += dt;
        let s = v.pas(
            sample(t, [0.; 3], [0., 0., 9.81]),
            radio(false, 0.0, [0.; 3]),
            None,
        );
        assert_eq!(s.mode, Mode::Idle);
        assert_eq!(s.moteurs, [0.; 4]);
    }
    // Last cut reason remains readable while Idle until the next arming.
    assert_eq!(v.cut_reason(), Some(expected));

    // Switch ON with high throttle (> 0.05): refused.
    t += dt;
    let s = v.pas(
        sample(t, [0.; 3], [0., 0., 9.81]),
        radio(true, 0.2, [0.; 3]),
        None,
    );
    assert_eq!(s.mode, Mode::Idle);
    assert_eq!(s.moteurs, [0.; 4]);

    // Switch ON with low throttle (<= 0.05): restarts cleanly and clears cut_reason.
    t += dt;
    let s = v.pas(
        sample(t, [0.; 3], [0., 0., 9.81]),
        radio(true, 0.02, [0.; 3]),
        None,
    );
    assert_eq!(s.mode, Mode::Pilot);
    assert_eq!(v.cut_reason(), None);
}

#[test]
fn wild_takeoff_opposing_roll_pitch_yaw_cut_and_need_restart_cycle() {
    fn run_axis<const F: u32>(axis: usize) {
        let dt = 1_000_000 / u64::from(F);
        let mut v = Vol::<F>::initialiser(profil()).unwrap();
        let mut t = 0u64;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 0., 9.81]),
                radio(true, 0.02, [0.; 3]),
                None
            )
            .mode,
            Mode::Pilot
        );

        let mut cut_at = None;
        for step in 1..(u64::from(F) / 2) {
            t = step * dt;
            let s_sec = t as f32 * 1e-6;
            // Accelerating against zero command (positive feedback ramp).
            let mut gyro = [0.; 3];
            gyro[axis] = (s_sec * 35.0).min(15.0);
            let out = v.pas(
                sample(t, gyro, [0., 0., 9.81]),
                radio(true, 0.45, [0.; 3]),
                None,
            );
            if out.mode == Mode::Stop {
                assert_eq!(out.moteurs, [0.; 4]);
                cut_at = Some(t);
                break;
            }
        }
        let cut_us = cut_at.unwrap_or_else(|| panic!("axis {axis} F={F} did not cut"));
        assert!(
            cut_us < 250_000,
            "axis {axis} F={F} cut too late: {cut_us} us"
        );
        verify_switch_cycle_restart(&mut v, t, CutReason::WildTakeoff);
    }

    for axis in 0..3 {
        run_axis::<400>(axis);
        run_axis::<1000>(axis);
        run_axis::<2000>(axis);
        run_axis::<4000>(axis);
        run_axis::<8000>(axis);
    }
}

#[test]
fn upside_down_refuses_arming_and_cuts_if_flipped_while_armed() {
    fn run<const F: u32>() {
        let dt = 1_000_000 / u64::from(F);
        // 1. Disarmed upside down with [0, 0, 0] init angles -> refuses arming immediately.
        let mut v = Vol::<F>::initialiser(profil()).unwrap();
        let out = v.pas(
            sample(0, [0.; 3], [0., 0., -9.81]),
            radio(true, 0.02, [0.; 3]),
            None,
        );
        assert_eq!(out.mode, Mode::Idle);
        assert_eq!(out.moteurs, [0.; 4]);

        // 2. Armed upright, then flipped upside down -> cuts even at zero throttle, needs OFF->ON.
        let mut v = Vol::<F>::initialiser(profil()).unwrap();
        let mut t = 0u64;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 0., 9.81]),
                radio(true, 0.02, [0.; 3]),
                None
            )
            .mode,
            Mode::Pilot
        );
        let mut cut_us = None;
        for step in 1..(u64::from(F) / 2) {
            t = step * dt;
            let out = v.pas(
                sample(t, [0.; 3], [0., 0., -9.81]),
                radio(true, 0.02, [0.; 3]),
                None,
            );
            if out.mode == Mode::Stop {
                assert_eq!(out.moteurs, [0.; 4]);
                cut_us = Some(t);
                break;
            }
        }
        let cut_us = cut_us.expect("must cut when flipped upside down");
        assert!((80_000..=160_000).contains(&cut_us), "F={F} cut={cut_us}");
        // Still upside down: cycling OFF then ON refuses to arm.
        t += dt;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 0., -9.81]),
                radio(false, 0.0, [0.; 3]),
                None
            )
            .mode,
            Mode::Idle
        );
        t += dt;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 0., -9.81]),
                radio(true, 0.02, [0.; 3]),
                None
            )
            .mode,
            Mode::Idle
        );
        // Placed upright again and cycled OFF -> ON: restarts cleanly.
        for _ in 0..(u64::from(F) / 2) {
            t += dt;
            v.pas(
                sample(t, [0.; 3], [0., 0., 9.81]),
                radio(false, 0.0, [0.; 3]),
                None,
            );
        }
        t += dt;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 0., 9.81]),
                radio(true, 0.02, [0.; 3]),
                None
            )
            .mode,
            Mode::Pilot
        );
    }

    run::<400>();
    run::<8000>();
}

#[test]
fn blocked_on_ground_cuts_at_takeoff_throttle_but_not_at_low_idle() {
    fn run<const F: u32>() {
        let dt = 1_000_000 / u64::from(F);
        let p = Profil {
            angles: [0.30, 0., 0.],
            ..profil()
        };
        let mut v = Vol::<F>::initialiser(p).unwrap();
        let mut t = 0u64;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 2.9, 9.37]),
                radio(true, 0.02, [0.; 3]),
                None
            )
            .mode,
            Mode::Pilot
        );
        // Sitting at low throttle (0.25 <= 0.35) on a 17 deg slope for 1 s must NOT cut.
        for _ in 0..u64::from(F) {
            t += dt;
            let out = v.pas(
                sample(t, [0.; 3], [0., 2.9, 9.37]),
                radio(true, 0.25, [0.; 3]),
                None,
            );
            assert_eq!(out.mode, Mode::Pilot);
        }
        // Raising throttle to 0.65 while physically held at 0.30 rad (zero gyro) MUST cut.
        let mut cut_after_us = None;
        let start_t = t;
        for _ in 0..u64::from(F) {
            t += dt;
            let out = v.pas(
                sample(t, [0.; 3], [0., 2.9, 9.37]),
                radio(true, 0.65, [0.; 3]),
                None,
            );
            if out.mode == Mode::Stop {
                assert_eq!(out.moteurs, [0.; 4]);
                cut_after_us = Some(t - start_t);
                break;
            }
        }
        let d = cut_after_us.expect("blocked drone must cut");
        assert!((560_000..=660_000).contains(&d), "F={F} blocked cut={d}");
        verify_switch_cycle_restart(&mut v, t, CutReason::Blocked);
    }

    run::<400>();
    run::<8000>();
}

#[test]
fn a_tumble_cuts_but_a_hard_landing_or_a_side_shock_does_not() {
    fn fly_calm<const F: u32>(v: &mut Vol<F>, t: &mut u64, secs: u64) {
        let dt = 1_000_000 / u64::from(F);
        for _ in 0..(secs * u64::from(F)) {
            *t += dt;
            let out = v.pas(
                sample(*t, [0.; 3], [0., 0., 9.81]),
                radio(true, 0.40, [0.; 3]),
                None,
            );
            assert_eq!(out.mode, Mode::Pilot);
        }
    }

    fn run<const F: u32>() {
        let dt = 1_000_000 / u64::from(F);
        let mut v = Vol::<F>::initialiser(profil()).unwrap();
        let mut t = 0u64;
        assert_eq!(
            v.pas(
                sample(t, [0.; 3], [0., 0., 9.81]),
                radio(true, 0.02, [0.; 3]),
                None
            )
            .mode,
            Mode::Pilot
        );
        // 2 s of calm flight confirms takeoff.
        fly_calm::<F>(&mut v, &mut t, 2);

        // Hard upright landing shock: +110 m/s^2 vertical, +25 m/s^2 horizontal for 30 ms, upright.
        for _ in 0..(30 * u64::from(F) / 1000) {
            t += dt;
            let out = v.pas(
                sample(t, [0.3, -0.2, 0.], [25., -10., 110.]),
                radio(true, 0.25, [0.; 3]),
                None,
            );
            assert_eq!(out.mode, Mode::Pilot, "hard landing false cut at F={F}");
        }
        fly_calm::<F>(&mut v, &mut t, 1);

        // A strong side shock alone: the drone can recover, so it is not cut.
        for _ in 0..(30 * u64::from(F) / 1000) {
            t += dt;
            let out = v.pas(
                sample(t, [0.5, -2.0, 0.], [-85., 0., 9.81]),
                radio(true, 0.45, [0., 0.3, 0.]),
                None,
            );
            assert_eq!(out.mode, Mode::Pilot, "side shock false cut at F={F}");
        }
        fly_calm::<F>(&mut v, &mut t, 1);

        // A tumble that gets faster against the motors must cut.
        let start = t;
        while v.cut_reason().is_none() {
            t += dt;
            let s = (t - start) as f32 * 1e-6;
            assert!(s < 0.6, "tumble not cut at F={F}");
            let out = v.pas(
                sample(t, [(s * 40.).min(15.), 0., 0.], [0., 0., 9.81]),
                radio(true, 0.45, [0.; 3]),
                None,
            );
            assert_eq!(out.mode == Mode::Stop, out.moteurs == [0.; 4]);
        }
        verify_switch_cycle_restart(&mut v, t, CutReason::Crash);
    }

    run::<400>();
    run::<8000>();
}

#[test]
fn safety_interacts_cleanly_with_low_battery_and_32bit_wrap() {
    let dt = 2500u64;
    let base = u64::from(u32::MAX) - 100 * dt;
    let mut v = Vol::<400>::initialiser(profil()).unwrap();
    v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
    let mut t = base;
    assert_eq!(
        v.pas_battery(
            sample(t, [0.; 3], [0., 0., 9.81]),
            radio(true, 0.02, [0.; 3]),
            None,
            Some(12.2)
        )
        .mode,
        Mode::Pilot
    );
    // Cross u32::MAX cleanly in calm flight, then tumble.
    for _ in 0..200 {
        t += dt;
        assert_eq!(
            v.pas_battery(
                sample(t, [0.; 3], [0., 0., 9.81]),
                radio(true, 0.4, [0.; 3]),
                None,
                Some(11.8)
            )
            .mode,
            Mode::Pilot
        );
    }
    let mut cut = false;
    for i in 0..200 {
        t += dt;
        let out = v.pas_battery(
            sample(t, [(i as f32 * 0.1).min(15.), 0., 0.], [0., 0., 9.81]),
            radio(true, 0.4, [0.; 3]),
            None,
            Some(11.8),
        );
        if out.mode == Mode::Stop {
            cut = true;
            break;
        }
    }
    assert!(cut);
    // Only 0.5 s after the start: still a takeoff.
    assert_eq!(v.cut_reason(), Some(CutReason::WildTakeoff));
}

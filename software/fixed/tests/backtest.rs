//! Backtests of the old Python tests (software/vol/test_vol.py, removed in issue 31)
//! and of the untested limits listed in build/holes.md, for the cases where the
//! fixed integer kernel has the same behaviour as the vol kernel. Row numbers refer
//! to build/map.md section 1. Tests only: no file in src/ is changed.
//!
//! Not applicable here: map rows 1-4 (the fixed filter is a 120 Hz integer notch,
//! and there is no rpm input), row 10 and F4 (no assist input), and the NaN or
//! infinite radio axes of F24 (the fixed axes are i16 counts).

use fixed::{Command, Fault, Kernel, Level, Mode, Sample, Settings};

fn sample(t: u64) -> Sample {
    Sample {
        time_us: t,
        imu_us: t,
        gyro: [(t % 7) as i16 - 3, 0, 0],
        accel: [0, 0, 1962],
        gyro_valid: true,
        accel_valid: true,
        battery_mv: Some(12000),
    }
}

fn cmd(throttle: u16) -> Command {
    Command {
        age_us: 0,
        enabled: true,
        axes: [0; 3],
        throttle,
    }
}

#[test]
fn first_tick_refuses_lost_or_out_of_range_radio() {
    // Map row 5 in the fixed kernel: on the very first tick a lost link or an
    // out-of-range throttle (> 2000) stays Idle with motors [0;4].
    let cfg = Settings::default();
    let mut k = Kernel::new(&cfg);
    let out = k.step(&sample(0), None);
    assert_eq!(out.mode, Mode::Idle);
    assert_eq!(out.motors, [0; 4]);
    let mut k = Kernel::new(&cfg);
    let out = k.step(&sample(0), Some(cmd(2001)));
    assert_eq!(out.mode, Mode::Idle);
    assert_eq!(out.motors, [0; 4]);
    // The start throttle boundary: 100 (0.05) arms, 101 does not.
    let mut k = Kernel::new(&cfg);
    assert_eq!(k.step(&sample(0), Some(cmd(100))).mode, Mode::Pilot);
    let mut k = Kernel::new(&cfg);
    assert_eq!(k.step(&sample(0), Some(cmd(101))).mode, Mode::Idle);
}

#[test]
fn out_of_range_throttle_in_flight_descends_and_on_the_ground_cuts() {
    // Map row 8 / holes.md F5 in the fixed kernel: a throttle above 2000 is dropped
    // like a lost frame: Descent once flown, Cut before the first flight. 2000
    // itself is a valid frame.
    let cfg = Settings::default();
    for (throttle, expected) in [(2001, Mode::Descent), (2000, Mode::Pilot)] {
        let mut k = Kernel::new(&cfg);
        k.step(&sample(0), Some(cmd(100)));
        k.step(&sample(1000), Some(cmd(900)));
        let mut s = sample(2000);
        s.gyro = [1, 0, 0];
        let out = k.step(&s, Some(cmd(throttle)));
        assert_eq!(out.mode, expected, "{throttle}");
    }
    // Never flown: the same frame on the ground cuts.
    let mut k = Kernel::new(&cfg);
    k.step(&sample(0), Some(cmd(100)));
    let mut s = sample(1000);
    s.gyro = [1, 0, 0];
    assert_eq!(k.step(&s, Some(cmd(2001))).mode, Mode::Cut);
}

#[test]
fn can_arm_accel_z_boundary_at_minus_2_ms2() {
    // holes.md F18, the fixed version of F17: can_arm refuses below -2 m/s^2
    // (-400 counts at 200 counts per m/s^2) and accepts -400 exactly, so a sign
    // reversal of the threshold cannot hide.
    let cfg = Settings::default();
    for (az, expected) in [
        (1962, Mode::Pilot),
        (200, Mode::Pilot),
        (-400, Mode::Pilot),
        (-401, Mode::Idle),
        (-500, Mode::Idle),
    ] {
        let mut k = Kernel::new(&cfg);
        let mut s = sample(0);
        s.accel = [0, 0, az];
        let out = k.step(&s, Some(cmd(100)));
        assert_eq!(out.mode, expected, "{az}");
        if expected == Mode::Idle {
            assert_eq!(out.motors, [0; 4], "{az}");
        }
    }
}

/// Disarmed ticks (switch off) at 1 kHz with this gyro and accel. Gives the next
/// free timestamp.
fn disarmed_ticks(k: &mut Kernel, from: u64, ticks: u64, gyro: [i16; 3], accel: [i16; 3]) -> u64 {
    let mut t = from;
    for _ in 0..ticks {
        let mut s = sample(t);
        s.gyro = gyro;
        s.accel = accel;
        let out = k.step(
            &s,
            Some(Command {
                enabled: false,
                ..cmd(0)
            }),
        );
        assert_eq!(out.mode, Mode::Idle);
        assert_eq!(out.motors, [0; 4]);
        t += 1000;
    }
    t
}

#[test]
fn f8_rearm_from_gravity_needs_one_g_and_a_still_gyro() {
    // holes.md F8 in the fixed kernel: the restart from gravity needs a force in
    // 3640000..=4040000 counts^2 (about 1 g, the same window as vol) and rates at
    // or below 50000 µrad/s (0.05 rad/s). Without the force window a tilted drone
    // with accel [0,0,0] would reset to "level" and arm.
    let cfg = Settings::default();
    // Tilt by hand: 0.8 s at 1 rad/s roll (1024 counts) with no gravity reading.
    let tilt = |k: &mut Kernel| disarmed_ticks(k, 0, 800, [1024, 0, 0], [0, 0, 0]);
    let switch_on = |k: &mut Kernel, t: u64| {
        let mut s = sample(t);
        s.gyro = [1, 0, 0];
        k.step(&s, Some(cmd(100)))
    };

    // A. Tilted, still, accel [0,0,0]: no reset, no arm.
    let mut k = Kernel::new(&cfg);
    let t = tilt(&mut k);
    let t = disarmed_ticks(&mut k, t, 40, [0, 0, 0], [0, 0, 0]);
    let out = switch_on(&mut k, t);
    assert_eq!(
        out.mode,
        Mode::Idle,
        "zero force must not reset the attitude"
    );
    assert_eq!(out.motors, [0; 4]);

    // B. Control: same tilt, then a real 1 g level reading: reset and arm.
    let mut k = Kernel::new(&cfg);
    let t = tilt(&mut k);
    let t = disarmed_ticks(&mut k, t, 40, [0, 0, 0], [0, 0, 1962]);
    let out = switch_on(&mut k, t);
    assert_eq!(
        out.mode,
        Mode::Pilot,
        "1 g must allow the restart from gravity"
    );

    // C. Tilted, 1 g, but the gyro turns at 0.2 rad/s (200 counts): no reset, no arm.
    let mut k = Kernel::new(&cfg);
    let t = tilt(&mut k);
    let t = disarmed_ticks(&mut k, t, 40, [200, 0, 0], [0, 0, 1962]);
    let out = switch_on(&mut k, t);
    assert_eq!(
        out.mode,
        Mode::Idle,
        "a turning gyro must block the restart"
    );
    assert_eq!(out.motors, [0; 4]);
}

#[test]
fn f24_all_sensors_silent_at_once_stop_at_50_ms_with_zero_motors() {
    // holes.md F24 in the fixed kernel: radio None + frozen gyro + frozen accel +
    // battery None together in flight. The frozen gyro check runs before the radio
    // loss: Descent until 50 ms, then Stop with motors [0;4]. The battery reports
    // Missing after 500 ms of silence.
    let cfg = Settings::default();
    let mut k = Kernel::new(&cfg);
    k.step(&sample(0), Some(cmd(100)));
    k.step(&sample(1000), Some(cmd(900)));
    for i in 1..=600_u64 {
        let mut s = sample(1000 + i * 1000);
        s.gyro = [5, -5, 0]; // frozen gyro
        s.accel = [0, 0, 1962]; // frozen accel
        s.battery_mv = None;
        let out = k.step(&s, None);
        assert!(out.motors.iter().all(|&m| m <= 2000), "{i}");
        if i < 50 {
            assert_eq!(out.mode, Mode::Descent, "{i}");
        } else {
            assert_eq!(out.mode, Mode::Stop, "{i}");
            assert_eq!(out.motors, [0; 4], "{i}");
        }
        if i >= 500 {
            assert_eq!(out.fault, Fault::Missing, "{i}");
        }
    }
}

#[test]
fn f24_u64_time_wrap_stops_the_kernel() {
    // holes.md F24 in the fixed kernel: checked_sub on the clock gives None and a
    // latched Stop with motors [0;4].
    let cfg = Settings::default();
    let mut k = Kernel::new(&cfg);
    let t0 = u64::MAX - 2000;
    k.step(&sample(t0), Some(cmd(100)));
    k.step(&sample(t0 + 1000), Some(cmd(900)));
    // The clock wraps to 0.
    let out = k.step(&sample(0), Some(cmd(900)));
    assert_eq!(out.mode, Mode::Stop);
    assert_eq!(out.motors, [0; 4]);
    // A wrapped imu timestamp with a healthy loop clock.
    let mut k = Kernel::new(&cfg);
    k.step(&sample(0), Some(cmd(100)));
    let mut s = sample(1000);
    s.imu_us = u64::MAX;
    let out = k.step(&s, Some(cmd(100)));
    assert_eq!(out.mode, Mode::Stop);
    assert_eq!(out.motors, [0; 4]);
}

#[test]
fn f24_battery_missing_in_flight_while_limited_keeps_level_and_cap() {
    // holes.md F24 in the fixed kernel: power.rs keeps the level and the cap when
    // the ADC drops in flight (idle=false); the fault becomes Missing at 500 ms.
    // The battery never cuts the motors.
    let cfg = Settings::default();
    let mut k = Kernel::new(&cfg);
    k.step(&sample(0), Some(cmd(100)));
    // 7 s at 9.2 V at throttle 900: Warning at 2 s, Limited at 4 s, cap lowering.
    for i in 1..=7000_u64 {
        let mut s = sample(i * 1000);
        s.battery_mv = Some(if i % 2 == 0 { 9200 } else { 9205 });
        let out = k.step(&s, Some(cmd(900)));
        assert_eq!(out.mode, Mode::Pilot, "{i}");
    }
    // ADC silent for 1 s in flight at full throttle: the frozen cap still limits
    // the motors (mean near 1920 of 2000, not 2000), level stays Limited.
    let mut first_mean = 0_i64;
    for i in 1..=1000_u64 {
        let mut s = sample(7_000_000 + i * 1000);
        s.battery_mv = None;
        s.gyro = [(i % 7) as i16 - 3, 0, 0];
        let out = k.step(&s, Some(cmd(2000)));
        assert_eq!(out.mode, Mode::Pilot, "{i}");
        assert_eq!(out.level, Level::Limited, "{i}");
        if i < 500 {
            assert_eq!(out.fault, Fault::None, "{i}");
        } else {
            assert_eq!(out.fault, Fault::Missing, "{i}");
        }
        let mean = i64::from(out.motors.iter().map(|&m| u32::from(m)).sum::<u32>() / 4);
        if i == 1 {
            first_mean = mean;
            assert!(mean < 1990 && mean > 1710, "{mean}");
        } else {
            assert!((mean - first_mean).abs() < 20, "{i}");
        }
    }
}

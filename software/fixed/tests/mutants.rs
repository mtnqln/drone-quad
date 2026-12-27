//! Tests added from the mutation campaign (issue #304). Each test pins one
//! boundary or branch whose mutant passed the existing suite.
use fixed::{Command, CutReason, Fault, Kernel, Level, Mode, Sample, Settings};

const LEVEL: [i16; 3] = [0, 0, 1962];

fn cmd(throttle: u16, axes: [i16; 3], enabled: bool) -> Option<Command> {
    Some(Command {
        age_us: 0,
        enabled,
        axes,
        throttle,
    })
}

fn sample(t: u64, mut gyro: [i16; 3], accel: [i16; 3]) -> Sample {
    let d = (t % 7) as i16 - 3;
    gyro[0] += d;
    Sample {
        time_us: t,
        imu_us: t,
        gyro,
        accel,
        gyro_valid: true,
        accel_valid: true,
        battery_mv: Some(12_000),
    }
}

#[test]
fn rail_timer_stops_at_exactly_50_ms() {
    let mut k = Kernel::new(&Settings::default());
    let accel = [31380, 0, 1962];
    for i in 0..=49u64 {
        let out = k.step(&sample(i * 1000, [0; 3], accel), cmd(100, [0; 3], true));
        if i < 49 {
            assert_eq!(out.mode, Mode::Pilot, "tick {i}");
        } else {
            assert_eq!(out.mode, Mode::Stop, "tick {i}");
            assert_eq!(out.motors, [0; 4]);
        }
    }
}

#[test]
fn restart_requires_off_on_after_high_throttle_frame() {
    let mut k = Kernel::new(&Settings::default());
    assert_eq!(
        k.step(&sample(0, [0; 3], LEVEL), cmd(0, [0; 3], false))
            .mode,
        Mode::Idle
    );
    assert_eq!(
        k.step(&sample(5000, [0; 3], LEVEL), cmd(0, [0; 3], false))
            .mode,
        Mode::Stop
    );
    assert_eq!(
        k.step(&sample(6000, [0; 3], LEVEL), cmd(0, [0; 3], false))
            .mode,
        Mode::Idle
    );
    assert_eq!(
        k.step(&sample(7000, [0; 3], LEVEL), cmd(200, [0; 3], true))
            .mode,
        Mode::Idle
    );
    let out = k.step(&sample(8000, [0; 3], LEVEL), cmd(0, [0; 3], true));
    assert_eq!(out.mode, Mode::Stop);
    assert_eq!(out.motors, [0; 4]);
}

#[test]
fn battery_bad_time_resets_on_valid_idle_voltage() {
    let mut k = Kernel::new(&Settings::default());
    let mut out = k.step(&sample(0, [0; 3], LEVEL), cmd(0, [0; 3], false));
    assert_eq!(out.mode, Mode::Idle);
    assert_eq!(out.level, Level::Normal);
    for i in 1..=999u64 {
        let mut s = sample(i * 1000, [0; 3], LEVEL);
        if i % 2 == 1 {
            s.battery_mv = Some(0);
        }
        out = k.step(&s, cmd(0, [0; 3], false));
        assert_eq!(out.mode, Mode::Idle, "tick {i}");
    }
    assert_eq!(
        out.level,
        Level::Normal,
        "intermittent invalid readings cleared the resting level"
    );
}

#[test]
fn battery_frozen_threshold_excludes_half_throttle() {
    let mut k = Kernel::new(&Settings::default());
    let mut out = k.step(&sample(0, [0; 3], LEVEL), cmd(100, [0; 3], true));
    assert_eq!(out.mode, Mode::Pilot);
    for i in 1..6000u64 {
        out = k.step(&sample(i * 1000, [0; 3], LEVEL), cmd(100, [0; 3], true));
    }
    assert_eq!(out.mode, Mode::Pilot);
    assert_eq!(
        out.fault,
        Fault::None,
        "static voltage at exactly half throttle must not count as frozen"
    );
}

#[test]
fn spin_timer_resets_between_yaw_bursts() {
    let mut k = Kernel::new(&Settings::default());
    let mut t = 0u64;
    assert_eq!(
        k.step(&sample(t, [0; 3], LEVEL), cmd(40, [0; 3], true))
            .mode,
        Mode::Pilot
    );
    for _ in 0..160 {
        t += 1000;
        let out = k.step(&sample(t, [0, 0, 8192], LEVEL), cmd(1900, [0; 3], true));
        assert_eq!(out.mode, Mode::Pilot, "first burst at {t}");
    }
    for _ in 0..10 {
        t += 1000;
        let out = k.step(&sample(t, [0, 0, 4096], LEVEL), cmd(1900, [0; 3], true));
        assert_eq!(out.mode, Mode::Pilot, "reset gap at {t}");
    }
    let start = t;
    let mut cut = None;
    for _ in 0..400 {
        t += 1000;
        let out = k.step(&sample(t, [0, 0, 8192], LEVEL), cmd(1900, [0; 3], true));
        if out.mode == Mode::Stop {
            cut = Some((t - start, out.reason));
            break;
        }
    }
    let (elapsed, reason) = cut.expect("continuous yaw spin must cut");
    assert_eq!(reason, Some(CutReason::WildTakeoff));
    assert!(
        elapsed >= 170_000,
        "the spin timer was not reset by the 10 ms gap: cut {elapsed} us after it"
    );
}

#[test]
fn dead_corner_requires_target_pitch_at_most_40_mrad() {
    let mut k = Kernel::new(&Settings::default());
    let mut t = 0u64;
    assert_eq!(
        k.step(&sample(t, [0; 3], LEVEL), cmd(40, [0; 3], true))
            .mode,
        Mode::Pilot
    );
    for _ in 0..250 {
        t += 1000;
        let out = k.step(
            &sample(t, [512, 512, 0], LEVEL),
            cmd(1000, [0, 45, 0], true),
        );
        assert_eq!(out.mode, Mode::Pilot, "corner cut at {t}");
    }
}

#[test]
fn healthy_confirmation_requires_vertical_above_4_ms2() {
    let mut k = Kernel::new(&Settings::default());
    let mut t = 0u64;
    let accel = [0, 0, 880];
    assert_eq!(
        k.step(&sample(t, [0; 3], accel), cmd(40, [0; 3], true))
            .mode,
        Mode::Pilot
    );
    for _ in 0..2000 {
        t += 1000;
        let out = k.step(&sample(t, [0; 3], accel), cmd(800, [0; 3], true));
        assert_eq!(out.mode, Mode::Pilot, "calm at {t}");
    }
    let start = t;
    let mut cut = None;
    while t - start <= 400_000 {
        t += 1000;
        let since = t - start;
        let a = if (150_000..160_000).contains(&since) {
            [0, 0, 32000]
        } else {
            accel
        };
        let out = k.step(&sample(t, [5120, 0, 8192], a), cmd(1900, [0; 3], true));
        if out.mode == Mode::Stop {
            cut = Some((since, out.reason));
            break;
        }
    }
    let (since, reason) = cut.expect("confirmed spin plus impact must cut");
    assert_eq!(reason, Some(CutReason::Crash));
    assert!((150_000..=170_000).contains(&since), "cut at {since}");
}

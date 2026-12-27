//! Synthetic 400 Hz samples. Gyro in 1/1024 rad/s, acceleration in 1/200 m/s²,
//! sticks in mrad or mrad/s and throttle in 1/2000 of full scale.
use fixed::{Command, CutReason, Kernel, Mode, Output, Sample, Settings};

const LEVEL: i16 = 1962;
const TICK: u64 = 2500;

fn command(throttle: u16, axes: [i16; 3]) -> Command {
    Command {
        age_us: 0,
        enabled: true,
        axes,
        throttle,
    }
}

struct Bench {
    kernel: Kernel,
    sample: Sample,
}

impl Bench {
    fn new(z: i16) -> Self {
        Self {
            kernel: Kernel::new(&Settings {
                hz: 400,
                ..Settings::default()
            }),
            sample: Sample {
                time_us: 0,
                imu_us: 0,
                gyro: [0; 3],
                accel: [0, 0, z],
                gyro_valid: true,
                accel_valid: true,
                battery_mv: None,
            },
        }
    }

    fn step(&mut self, radio: Option<Command>) -> Output {
        self.sample.time_us += TICK;
        self.sample.imu_us = self.sample.time_us;
        self.kernel.step(&self.sample, radio)
    }

    fn armed(z: i16) -> Self {
        let mut b = Self::new(z);
        assert_eq!(b.step(Some(command(0, [0; 3]))).mode, Mode::Pilot);
        b
    }

    // One count of dither on an unrelated axis keeps the gyro live.
    fn tick(&mut self, mut gyro: [i16; 3], cmd: Command) -> Output {
        gyro[0] += ((self.sample.time_us / TICK) % 2) as i16;
        self.sample.gyro = gyro;
        self.step(Some(cmd))
    }
}

fn expect(out: Output, reason: Option<CutReason>) {
    assert_eq!(out.reason, reason);
    if reason.is_some() {
        assert_eq!((out.mode, out.motors), (Mode::Stop, [0; 4]));
    } else {
        assert_eq!(out.mode, Mode::Pilot);
    }
}

#[test]
fn spin_needs_a_fresh_100_ms_after_throttle_dips() {
    // At 95% thrust yaw has too little authority to trip the opposing-drive check.
    let mut b = Bench::armed(LEVEL);
    let mut spin = |t| b.tick([0, 0, 8192], command(t, [0; 3]));
    for _ in 0..30 {
        expect(spin(1900), None);
    }
    expect(spin(240), None); // 12%, still above idle
    for i in 1..=41 {
        expect(spin(1900), (i >= 40).then_some(CutReason::WildTakeoff));
    }
}

#[test]
fn dead_corner_requires_level_sticks_for_70_ms() {
    for pitch in [39, 40, 41] {
        let mut b = Bench::armed(LEVEL);
        // Establish outward motion on both axes before raising throttle.
        for _ in 0..20 {
            expect(b.tick([1024, 1024, 0], command(100, [0; 3])), None);
        }
        for i in 1..=29 {
            let out = b.tick([1024, 1024, 0], command(1000, [0, -pitch, 0]));
            expect(out, (pitch <= 40 && i >= 28).then_some(CutReason::Blocked));
        }
    }
}

#[test]
fn flight_confirmation_requires_vertical_force_above_four() {
    for z in [799, 800, 801] {
        let mut b = Bench::armed(z);
        let cmd = command(1900, [0; 3]);
        for _ in 0..600 {
            expect(b.tick([0; 3], cmd), None);
        }
        // Only a confirmed flight may survive a level spin without impact.
        for _ in 0..120 {
            b.tick([0, 0, 8192], cmd);
        }
        expect(
            b.tick([0, 0, 8192], cmd),
            (z <= 800).then_some(CutReason::WildTakeoff),
        );
    }
}

#[test]
fn a_wedged_takeoff_needs_more_than_35_percent_for_580_ms() {
    for throttle in [699, 700, 701] {
        let mut b = Bench::armed(LEVEL);
        for i in 1..=233 {
            let out = b.tick([0; 3], command(throttle, [400, 0, 0]));
            expect(
                out,
                (throttle > 700 && i >= 232).then_some(CutReason::Blocked),
            );
        }
    }
}

#[test]
fn opposing_yaw_must_grow_by_half() {
    for yaw in [3071, 3072, 3073] {
        let mut b = Bench::armed(LEVEL);
        for _ in 0..60 {
            expect(b.tick([0, 0, 2048], command(100, [0; 3])), None);
        }
        let cmd = command(1000, [0; 3]);
        expect(b.tick([0, 0, 2048], cmd), None);
        for _ in 0..100 {
            b.tick([0, 0, yaw], cmd);
        }
        expect(
            b.tick([0, 0, yaw], cmd),
            (yaw >= 3072).then_some(CutReason::WildTakeoff),
        );
    }
}

#[test]
fn opposing_power_starts_a_spiral_at_one_quarter() {
    for rate in [511, 512, 513] {
        let mut b = Bench::armed(LEVEL);
        let mut motion = |r, t| {
            b.sample.gyro = [r, r, ((b.sample.time_us / TICK) % 2) as i16];
            b.step(Some(command(t, [-650, -650, 0])))
        };
        for _ in 0..60 {
            expect(motion(rate, 100), None);
        }
        // Saturated equal roll and pitch give 1/4 effort each at 1/2 rad/s.
        expect(motion(rate, 1000), None);
        // Jump past the starting power, then settle below the single-axis
        // runaway rate but above 2.2 rad/s combined for longer than 55 ms.
        expect(motion(3072, 1000), None);
        for _ in 0..50 {
            motion(1650, 1000);
        }
        expect(
            motion(1650, 1000),
            (rate >= 512).then_some(CutReason::WildTakeoff),
        );
    }
}

#[test]
fn good_voltage_restarts_the_half_second_dropout_grace() {
    use fixed::Level;
    let mut b = Bench::new(LEVEL);
    for _ in 0..100 {
        b.step(None);
    }
    b.sample.battery_mv = Some(10_000);
    assert_eq!(b.step(None).level, Level::Warning);
    b.sample.battery_mv = None;
    for i in 1..=201 {
        let expected = if i < 200 {
            Level::Warning
        } else {
            Level::Unknown
        };
        assert_eq!(b.step(None).level, expected);
    }
}

#[test]
fn frozen_voltage_clock_only_runs_above_idle() {
    use fixed::Fault;
    for throttle in [99, 100, 101] {
        let mut b = Bench::armed(LEVEL);
        b.sample.battery_mv = Some(12000);
        for i in 0..=2001 {
            let out = b.tick([0; 3], command(throttle, [0; 3]));
            expect(out, None);
            let frozen = throttle > 100 && i >= 2000;
            assert_eq!(out.fault, if frozen { Fault::Frozen } else { Fault::None });
        }
    }
}

fn descending() -> Bench {
    let mut b = Bench::armed(LEVEL);
    expect(b.tick([0; 3], command(900, [0; 3])), None);
    b
}

fn descent_tick(b: &mut Bench, z: i16) -> i32 {
    b.sample.accel[2] = z;
    b.sample.gyro[2] = ((b.sample.time_us / TICK) % 2) as i16;
    let out = b.step(None);
    assert_eq!(out.mode, Mode::Descent);
    // Mean motor command in 1/2000 thrust units, rounded to the nearest count.
    (out.motors.map(i32::from).iter().sum::<i32>() + 2) / 4
}

#[test]
fn loss_of_radio_limits_thrust_changes_per_50_ms() {
    let base = i32::from(Settings::default().descent);
    // At motor resolution these live readings ask for +119, +120, +121
    // and -179, -180, -181 counts. The limits are +6% and -9%.
    for (low, high, rise, fall) in [
        (985, 2662, 119, 179),
        (978, 2667, 120, 180),
        (972, 2673, 120, 180),
    ] {
        let mut b = descending();
        let mut window = |z| {
            for _ in 0..19 {
                descent_tick(&mut b, z);
            }
            descent_tick(&mut b, z + 1)
        };
        for _ in 0..5 {
            window(LEVEL);
        }
        let raised = window(low);
        assert_eq!(raised - base, rise);
        // A second rise leaves enough room for a full downward step.
        let before = window(low);
        assert_eq!(before - window(high), fall);
    }
}

#[test]
fn support_unloads_the_motors_from_2600_ms() {
    for age in [2_599_999, 2_600_000, 2_600_001] {
        let mut b = descending();
        // Loss age starts at zero. Delay two samples so the 52nd window
        // ends at the requested age without exceeding the 5 ms tick limit.
        for _ in 0..1038 {
            descent_tick(&mut b, LEVEL);
        }
        b.sample.time_us += 1250;
        descent_tick(&mut b, LEVEL);
        b.sample.time_us += age - 2_598_750;
        let thrust = descent_tick(&mut b, LEVEL);
        let base = i32::from(Settings::default().descent);
        assert_eq!(thrust, if age < 2_600_000 { base } else { base * 2 / 5 });
    }
}

#[test]
fn large_tilt_commands_stop_at_four_rad_per_second() {
    for sign in [-1, 1] {
        let span = |offset| {
            // Rest on a slope, then request the opposite tilt.
            let mut b = Bench::new(LEVEL);
            b.sample.accel = [0, sign * 580, 1874];
            for i in 0..800 {
                b.sample.gyro[2] = i % 2;
                b.step(None);
            }
            let arm = b.step(Some(command(0, [0; 3])));
            expect(arm, None);
            // At gain 4.5, 888889 µrad is the first error to reach 4 rad/s.
            // Use the nearest stick that reaches the cap from this slope.
            let roll = arm.angles_urad.unwrap()[0].unsigned_abs();
            let edge = (888_889 - roll).div_ceil(1000) as i16;
            let out = b.step(Some(command(1000, [-sign * (edge + offset), 0, 0])));
            expect(out, None);
            out.motors[0].abs_diff(out.motors[2])
        };
        let limit = span(0);
        // 48% proportional effort on each side, plus one tick of integral.
        assert!((1920..=1923).contains(&limit));
        // A single stick count can round to the same motor output.
        assert!(span(-2) < limit);
        assert!(span(-1) <= limit);
        assert_eq!(span(1), limit);
    }
}

#[test]
fn only_below_eight_percent_releases_trim_after_a_loaded_start() {
    for throttle in [159, 160, 161] {
        let mut b = Bench::armed(LEVEL);
        let load = [-60, 60, 0];
        // A load while spooling up inhibits trim until throttle drops.
        for _ in 0..40 {
            expect(b.tick([0; 3], command(250, load)), None);
        }
        expect(b.tick([0; 3], command(throttle, [0; 3])), None);
        // Sustained three-axis load with uncommanded yaw. Within 300 ms
        // boost must exceed the normal 0.8% integral authority per axis.
        let mut out = b.tick([0, 0, -154], command(900, load));
        for _ in 1..120 {
            out = b.tick([0, 0, -154], command(900, load));
        }
        expect(out, None);
        // M1 and M4 have the same yaw. Their difference measures both axes.
        let effort = f32::from(out.motors[0].abs_diff(out.motors[3])) / 8000.;
        let proportional = 0.12 * 4.5 * 0.06;
        assert_eq!(
            effort > proportional + 0.008 + 0.001,
            throttle < 160,
            "{effort}"
        );
    }
}

#[test]
fn low_throttle_correction_caps_mean_thrust_at_fifteen_percent() {
    // At rest a roll stick near 278 mrad requests 15% differential.
    // The grounded pair stays stopped, so the other pair may reach 30%.
    for stick in [277, 278, 279, 320] {
        let mut b = Bench::armed(LEVEL);
        let out = b.step(Some(command(100, [stick, 0, 0])));
        expect(out, None);
        assert_eq!(&out.motors[..2], &[0, 0]);
        for m in &out.motors[2..] {
            if stick == 277 {
                assert!(*m < 600);
            } else {
                assert_eq!(*m, 600);
            }
        }
    }
}

#[test]
fn continuous_accelerometer_clipping_stops_at_50_ms() {
    let mut b = Bench::armed(LEVEL);
    let cmd = command(900, [0; 3]);
    expect(b.tick([0; 3], cmd), None);
    b.sample.accel[2] = 31400;
    for i in 1..=21 {
        let out = b.tick([0; 3], cmd);
        if i < 20 {
            expect(out, None);
        } else {
            assert_eq!((out.mode, out.motors), (Mode::Stop, [0; 4]));
        }
    }
}

#[test]
fn high_throttle_after_a_gap_requires_another_switch_cycle() {
    for throttle in [99, 100, 101] {
        let mut b = Bench::new(LEVEL);
        let low = command(0, [0; 3]);
        let off = Command {
            enabled: false,
            ..low
        };
        assert_eq!(b.step(Some(off)).mode, Mode::Idle);
        b.sample.time_us += 2501;
        assert_eq!(b.step(Some(off)).mode, Mode::Stop);
        assert_eq!(b.step(Some(off)).mode, Mode::Idle);
        let first = b.step(Some(command(throttle, [0; 3])));
        let next = b.step(Some(low));
        if throttle <= 100 {
            expect(first, None);
            expect(next, None);
        } else {
            assert_eq!(first.mode, Mode::Idle);
            assert_eq!((next.mode, next.motors), (Mode::Stop, [0; 4]));
            assert_eq!(b.step(Some(off)).mode, Mode::Idle);
            expect(b.step(Some(low)), None);
        }
    }
}

#[test]
fn disarm_clears_all_effort_even_with_yaw_loaded() {
    let mut b = Bench::armed(LEVEL);
    // Build both roll and yaw integral. At idle yaw alone could consume
    // the entire slew allowance, but switching off must reset both at once.
    for i in 0..180 {
        b.sample.gyro[2] = i % 2;
        expect(b.step(Some(command(1000, [150, 0, 500]))), None);
    }
    let low = command(0, [0; 3]);
    let off = Command {
        enabled: false,
        ..low
    };
    assert_eq!(b.step(Some(off)).mode, Mode::Idle);
    let restart = b.step(Some(low));
    expect(restart, None);
    assert_eq!(restart.motors, [0; 4]);
}

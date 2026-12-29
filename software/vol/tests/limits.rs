//! Boundary tests for the safety limits and stop conditions in src/safety.rs
//! (issue #342). Values are literals copied from the source, never imported, so
//! moving a threshold makes these tests fail. The detector is included directly
//! to feed exact motor efforts, gyro rates, tilt and acceleration.

#[allow(dead_code)]
#[path = "../src/battery.rs"]
mod battery;
#[allow(dead_code)]
#[path = "../src/descent.rs"]
mod descent;
#[allow(dead_code)]
#[path = "../src/guard.rs"]
mod guard;
#[allow(dead_code)]
#[path = "../src/safety.rs"]
mod safety;

mod limits {
    use super::safety::{CutReason, Safety};

    const LEVEL: [f32; 3] = [0., 0., 9.81];

    fn motors(dx: f32, dy: f32, dz: f32) -> [f32; 4] {
        [2. * (dy + dz), 0., 2. * (dx + dy), 2. * (dx + dz)]
    }

    #[allow(clippy::too_many_arguments)]
    fn tick(
        s: &mut Safety,
        target: [f32; 3],
        angles: [f32; 3],
        gyro: [f32; 3],
        accel: [f32; 3],
        m: [f32; 4],
        throttle: f32,
        dt_us: u32,
    ) -> Option<CutReason> {
        s.step(
            target,
            angles,
            gyro,
            accel,
            m,
            throttle,
            dt_us,
            dt_us as f32 * 1e-6,
        )
    }

    fn fresh(z: f32) -> Safety {
        let mut s = Safety::default();
        s.on_arm([0., 0., z], true);
        s
    }

    fn confirmed() -> Safety {
        let mut s = fresh(9.81);
        for _ in 0..600 {
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [0.; 3],
                    LEVEL,
                    motors(0., 0., 0.),
                    0.5,
                    2500,
                ),
                None
            );
        }
        s
    }

    #[test]
    fn upside_down_limit_and_hold_are_pinned() {
        // INVERTED_ACCEL_Z = -3.5 and INVERTED_HOLD_US = 80_000.
        let mut at = fresh(-3.5);
        for _ in 0..200 {
            assert_eq!(
                tick(
                    &mut at,
                    [0.; 3],
                    [0.; 3],
                    [0.; 3],
                    [0., 0., -3.5],
                    motors(0., 0., 0.),
                    0.0,
                    1000,
                ),
                None
            );
        }
        let below_z = (-3.5_f32).next_down();
        let mut below = fresh(below_z);
        for i in 1..=80 {
            let cut = tick(
                &mut below,
                [0.; 3],
                [0.; 3],
                [0.; 3],
                [0., 0., below_z],
                motors(0., 0., 0.),
                0.0,
                1000,
            );
            assert_eq!(cut, (i == 80).then_some(CutReason::UpsideDown), "tick {i}");
        }
    }

    fn rp_script(
        dx: f32,
        tilt: f32,
        first_rate: f32,
        rate: f32,
        ticks: usize,
        dt_us: u32,
    ) -> Option<(usize, CutReason)> {
        let mut s = fresh(9.81);
        let m = motors(dx, 0., 0.);
        for i in 1..=ticks {
            let g = if i == 1 { first_rate } else { rate };
            let cut = tick(
                &mut s,
                [0.; 3],
                [-tilt, 0., 0.],
                [-g, 0., 0.],
                LEVEL,
                m,
                0.5,
                dt_us,
            );
            if let Some(reason) = cut {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn roll_runaway_drive_rate_gain_tilt_and_hold_are_pinned() {
        // RP_DRIVE_MIN = 0.08, RP_OPP_RATE = 1.8, RP_OPP_GAIN = 1.2,
        // RP_TILT_MIN = 0.16, RP_OPP_HOLD_US = 55_000.
        let hold = |dx, tilt, first, rate| rp_script(dx, tilt, first, rate, 80, 1000);
        assert_eq!(
            hold(0.08, 0.2, 1.0, 3.0),
            Some((56, CutReason::WildTakeoff))
        );
        assert_eq!(hold(0.08_f32.next_down(), 0.2, 1.0, 3.0), None);
        assert!(hold(0.08, 0.16, 1.0, 2.2).is_some());
        assert_eq!(hold(0.08, 0.16_f32.next_down(), 1.0, 2.2), None);
        // Rate boundary: a gain of 1.3 leaves only RP_OPP_RATE to decide.
        assert!(hold(0.08, 0.2, 0.5, 1.8).is_some());
        assert_eq!(hold(0.08, 0.2, 0.5, 1.8_f32.next_down()), None);
        // Gain boundary at r = 2.2, min = 1.0, rate 2.2 >= 1.8.
        assert!(hold(0.08, 0.2, 1.0, 2.2).is_some());
        assert_eq!(hold(0.08, 0.2, 1.0, 2.2_f32.next_down()), None);
        // Exact 55 ms hold once the condition starts on tick 2.
        let mut s = fresh(9.81);
        for i in 1..=55 {
            let g = if i == 1 { 1.0 } else { 3.0 };
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [-0.2, 0., 0.],
                    [-g, 0., 0.],
                    LEVEL,
                    motors(0.08, 0., 0.),
                    0.5,
                    1000,
                ),
                None,
                "tick {i}"
            );
        }
        assert_eq!(
            tick(
                &mut s,
                [0.; 3],
                [-0.2, 0., 0.],
                [-3.0, 0., 0.],
                LEVEL,
                motors(0.08, 0., 0.),
                0.5,
                1000,
            ),
            Some(CutReason::WildTakeoff)
        );
    }

    fn yaw_script(
        dz: f32,
        first_rate: f32,
        rate: f32,
        ticks: usize,
        dt_us: u32,
    ) -> Option<(usize, CutReason)> {
        let mut s = fresh(9.81);
        let m = motors(0., 0., dz);
        for i in 1..=ticks {
            let g = if i == 1 { first_rate } else { rate };
            let cut = tick(&mut s, [0.; 3], [0.; 3], [0., 0., -g], LEVEL, m, 0.5, dt_us);
            if let Some(reason) = cut {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn yaw_runaway_drive_rate_gain_and_hold_are_pinned() {
        // YAW_DRIVE_MIN = 0.06, YAW_OPP_RATE = 1.2, YAW_OPP_GAIN = 0.8,
        // YAW_OPP_HOLD_US = 60_000.
        let run = |dz, first, rate| yaw_script(dz, first, rate, 80, 1000);
        assert_eq!(run(0.06, 0.5, 2.0), Some((61, CutReason::WildTakeoff)));
        assert_eq!(run(0.06_f32.next_down(), 0.5, 2.0), None);
        // Rate boundary with min 0.2 so the gain is still above 0.8.
        assert!(run(0.06, 0.2, 1.2).is_some());
        assert_eq!(run(0.06, 0.2, 1.2_f32.next_down()), None);
        // Gain boundary: min 1.0, rate just above 1.8 gives gain >= 0.8;
        // 1.8 exactly gives 0.79999995 and must not cut.
        assert!(run(0.06, 1.0, 1.8_f32.next_up()).is_some());
        assert_eq!(run(0.06, 1.0, 1.8), None);
        // Exact 60 ms hold.
        let mut s = fresh(9.81);
        for i in 1..=60 {
            let g = if i == 1 { 0.5 } else { 2.0 };
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [0., 0., -g],
                    LEVEL,
                    motors(0., 0., 0.06),
                    0.5,
                    1000,
                ),
                None,
                "tick {i}"
            );
        }
        assert_eq!(
            tick(
                &mut s,
                [0.; 3],
                [0.; 3],
                [0., 0., -2.0],
                LEVEL,
                motors(0., 0., 0.06),
                0.5,
                1000,
            ),
            Some(CutReason::WildTakeoff)
        );
    }

    #[test]
    fn arming_accel_and_accel_filter_time_constant_are_pinned() {
        // ARM_MIN_ACCEL_Z = -2.0 m/s^2.
        let s = Safety::default();
        assert!(s.can_arm([0., 0., -2.0]));
        assert!(!s.can_arm([0., 0., (-2.0_f32).next_down()]));
        // INV_TAU_ACCEL = 1 / 0.030 s. Start at 0, one 15 ms tick with -4.4
        // must give -2.2 (below arming limit); a 36 ms constant would give -1.83.
        let mut filtered = fresh(0.);
        assert_eq!(
            tick(
                &mut filtered,
                [0.; 3],
                [0.; 3],
                [0.; 3],
                [0., 0., -4.4],
                motors(0., 0., 0.),
                0.0,
                15_000,
            ),
            None
        );
        assert!(!filtered.can_arm([0., 0., 9.81]));
        // Upper bound on INV_TAU_ACCEL: with -4.0 over 15 ms, a_slow = 0.5
        // gives -2.0 (still armable); a faster gain (1.2 / 0.030) overshoots below -2.0.
        let mut filtered_at = fresh(0.);
        assert_eq!(
            tick(
                &mut filtered_at,
                [0.; 3],
                [0.; 3],
                [0.; 3],
                [0., 0., -4.0],
                motors(0., 0., 0.),
                0.0,
                15_000,
            ),
            None
        );
        assert!(filtered_at.can_arm([0., 0., 9.81]));
        // a_slow clamps at 1.0 when dt > 0.030 s: -2.0 over 50 ms must stay at -2.0.
        let mut clamped = fresh(0.);
        assert_eq!(
            tick(
                &mut clamped,
                [0.; 3],
                [0.; 3],
                [0.; 3],
                [0., 0., -2.0],
                motors(0., 0., 0.),
                0.0,
                50_000,
            ),
            None
        );
        assert!(clamped.can_arm([0., 0., 9.81]));
    }

    fn spiral_run(pre_g: [f32; 2], high_g: [f32; 2], ticks: usize) -> Option<(usize, CutReason)> {
        let mut s = fresh(9.81);
        for i in 1..=ticks {
            let g = if i == 1 { pre_g } else { high_g };
            let cut = tick(
                &mut s,
                [0.05, 0.05, 0.05],
                [-0.2, -0.2, 0.],
                [-g[0], -g[1], 0.],
                LEVEL,
                motors(0.3, 0.3, 0.),
                0.5,
                1000,
            );
            if let Some(reason) = cut {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn spiral_power_rate_gain_and_hold_are_pinned() {
        // SPIRAL_POWER = 0.25, SPIRAL_RATE2 = 2.2 * 2.2 (combined rp_rate2),
        // SPIRAL_GAIN2 = 4.0, SPIRAL_HOLD_US = 55_000.
        let pre = [0.5, 0.5];
        // Power exactly 0.25: dx=dy=0.08, gyro=1.5625 on both axes.
        let power_run = |high_g: f32| -> Option<(usize, CutReason)> {
            let mut s = fresh(9.81);
            for i in 1..=120 {
                let (g, d) = if i == 1 { (0.64, 0.3) } else { (high_g, 0.08) };
                if let Some(reason) = tick(
                    &mut s,
                    [0.05, 0.05, 0.05],
                    [-0.2, -0.2, 0.],
                    [-g, -g, 0.],
                    LEVEL,
                    motors(d, d, 0.),
                    0.5,
                    1000,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(power_run(1.5625), Some((56, CutReason::WildTakeoff)));
        assert_eq!(power_run(1.5625_f32.next_down()), None);

        // Rate squared exactly 4.84 (1.3^2 + 1.774_824^2 in f32).
        let high_rate = [1.3, 1.774_824];
        assert_eq!(
            spiral_run(pre, high_rate, 120),
            Some((56, CutReason::WildTakeoff))
        );
        let low_rate = [1.3, 1.774_824_f32.next_down()];
        assert_eq!(spiral_run(pre, low_rate, 120), None);

        // Gain exactly 4.0 over the earlier minimum (5.1400003 - 1.1400001).
        let high_gain = [1.7, 1.5];
        let low_min = [0.754_977_6, 0.754_989_3];
        assert_eq!(
            spiral_run(low_min, high_gain, 120),
            Some((56, CutReason::WildTakeoff))
        );
        let low_gain = [1.7, 1.5_f32.next_down()];
        assert_eq!(spiral_run(low_min, low_gain, 120), None);

        // Hold: 54 high ticks reach 54 ms and do not cut; the 56th tick cuts.
        assert_eq!(spiral_run(pre, high_rate, 55), None);
        let power_config = [1.5625, 1.5625];
        assert_eq!(spiral_run([0.64, 0.64], power_config, 55), None);
    }

    fn blocked_script(
        throttle: f32,
        dx: f32,
        target: [f32; 3],
        gyro: [f32; 3],
        ticks: usize,
    ) -> Option<(usize, CutReason)> {
        let mut s = fresh(9.81);
        let m = motors(dx, 0., 0.);
        for i in 1..=ticks {
            let cut = tick(&mut s, target, [0.; 3], gyro, LEVEL, m, throttle, 1000);
            if let Some(reason) = cut {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn blocked_thresholds_and_hold_are_pinned() {
        // BLOCKED_THROTTLE = 0.35, BLOCKED_DRIVE = 0.12, BLOCKED_ERR = 1.0,
        // BLOCKED_GYRO = 0.35, BLOCKED_HOLD_US = 580_000.
        let base_target = [0.25, 0., 0.];
        let base_gyro = [0.125, 0., 0.]; // rc = 1.125, error = 1.0 exactly
        let mut got = blocked_script(0.5, 0.12, base_target, base_gyro, 600);
        assert_eq!(got, Some((580, CutReason::Blocked)));
        // Exactly 579 ticks must not cut; 580 does.
        got = blocked_script(0.5, 0.12, base_target, base_gyro, 579);
        assert_eq!(got, None);
        // Just below throttle limit (0.35 exact must not count).
        assert_eq!(
            blocked_script(0.35, 0.12, base_target, base_gyro, 600),
            None
        );
        // Just above throttle limit does count.
        assert!(blocked_script(0.35_f32.next_up(), 0.12, base_target, base_gyro, 600).is_some());
        // Drive at 0.12 exact counts; just below does not.
        assert!(blocked_script(0.5, 0.12, base_target, base_gyro, 600).is_some());
        assert_eq!(
            blocked_script(0.5, 0.12_f32.next_down(), base_target, base_gyro, 600),
            None
        );
        // Error at exactly 1.0 counts; just below does not.
        // target next_down(0.3) gives rc=1.3499999, gyro 0.35 -> error 0.9999999.
        assert_eq!(
            blocked_script(
                0.5,
                0.12,
                [0.3_f32.next_down(), 0., 0.],
                [0.35, 0., 0.],
                600
            ),
            None
        );
        // Gyro at 0.35 exact counts (target 0.4 => rc 1.8, error 1.45);
        // just above does not.
        assert!(blocked_script(0.5, 0.12, [0.4, 0., 0.], [0.35, 0., 0.], 600).is_some());
        assert_eq!(
            blocked_script(0.5, 0.12, [0.4, 0., 0.], [0.35_f32.next_up(), 0., 0.], 600),
            None
        );
    }

    fn confirmed_blocked(
        throttle: f32,
        dx: f32,
        target: [f32; 3],
        gyro: [f32; 3],
        ticks: usize,
    ) -> Option<(usize, CutReason)> {
        let mut s = confirmed();
        let m = motors(dx, 0., 0.);
        for i in 1..=ticks {
            let cut = tick(&mut s, target, [0.; 3], gyro, LEVEL, m, throttle, 1000);
            if let Some(reason) = cut {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn confirmed_blocked_thresholds_are_pinned() {
        // Confirmed branch: throttle > 0.20, drive >= 0.24, error >= 2.2,
        // gyro <= 0.35, hold 580 ms.
        let target = [0.5, 0., 0.];
        let gyro = [0.05, 0., 0.]; // rc = 2.25, error = 2.2 exactly
        assert_eq!(
            confirmed_blocked(0.5, 0.24, target, gyro, 600),
            Some((580, CutReason::Blocked))
        );
        assert_eq!(
            confirmed_blocked(0.20, 0.24, target, gyro, 600),
            None,
            "throttle 0.20 exactly is not above the confirmed limit"
        );
        assert!(confirmed_blocked(0.20_f32.next_up(), 0.24, target, gyro, 600).is_some());
        assert!(confirmed_blocked(0.5, 0.24, target, gyro, 600).is_some());
        assert_eq!(
            confirmed_blocked(0.5, 0.24_f32.next_down(), target, gyro, 600),
            None
        );
        // target next_down(0.5) gives rc=2.2499998, error 2.1999998 < 2.2.
        assert_eq!(
            confirmed_blocked(0.5, 0.24, [0.5_f32.next_down(), 0., 0.], gyro, 600),
            None
        );
        assert!(confirmed_blocked(0.5, 0.24, [0.6, 0., 0.], [0.35, 0., 0.], 600).is_some());
        assert_eq!(
            confirmed_blocked(0.5, 0.24, [0.6, 0., 0.], [0.35_f32.next_up(), 0., 0.], 600),
            None
        );
    }

    #[test]
    fn confirmed_spin_and_impact_thresholds_are_pinned() {
        // FLIGHT_YAW_RATE = 6.0, drive sum >= 0.35, hold 100 ms, impact rail 156.9.
        let run = |dx: f32, dy: f32, yaw: f32, ticks: usize| -> Option<(usize, CutReason)> {
            let mut s = confirmed();
            let m = motors(dx, dy, 0.);
            for i in 1..=ticks {
                let cut = tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [0., 0., yaw],
                    [0., 0., 157.],
                    m,
                    0.5,
                    1000,
                );
                if let Some(reason) = cut {
                    return Some((i, reason));
                }
            }
            None
        };
        // dx+dy = 0.2 + 0.15 >= 0.35 exactly; 0.175+0.175 falls below in f32.
        assert_eq!(run(0.2, 0.15, 6.0, 120), Some((100, CutReason::Crash)));
        assert_eq!(run(0.2, 0.15, 6.0, 99), None);
        assert_eq!(run(0.2, 0.15, 6.0_f32.next_down(), 120), None);
        assert_eq!(run(0.175, 0.175, 6.0, 120), None);
        // Below the impact rail, however long the spin, no Crash.
        let mut s = confirmed();
        let m = motors(0.2, 0.15, 0.);
        for _ in 0..160 {
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [0., 0., 8.],
                    [0., 0., 156.9_f32.next_down()],
                    m,
                    0.5,
                    1000,
                ),
                None
            );
        }
    }

    fn flight_axis_run(
        axis: usize,
        drive: f32,
        tilt: f32,
        first_rate: f32,
        rate: f32,
        ticks: usize,
    ) -> Option<(usize, CutReason)> {
        let mut s = confirmed();
        for i in 1..=ticks {
            let g = if i == 1 { first_rate } else { rate };
            let mut angles = [0.; 3];
            let mut gyro = [0.; 3];
            let m = if axis == 0 {
                angles[0] = -tilt;
                motors(drive, 0., 0.)
            } else if axis == 1 {
                angles[1] = -tilt;
                motors(0., drive, 0.)
            } else {
                motors(0., 0., drive)
            };
            gyro[axis] = -g;
            let cut = tick(&mut s, [0.; 3], angles, gyro, LEVEL, m, 0.5, 1000);
            if let Some(reason) = cut {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn flight_tumble_drive_rate_gain_tilt_and_hold_are_pinned() {
        // FLIGHT_DRIVE_MIN = 0.20, FLIGHT_OPP_RATE = 5.0, FLIGHT_OPP_GAIN = 1.5,
        // FLIGHT_OPP_HOLD_US = 100_000, tumbled tilt = 1.0 rad.
        let exact = flight_axis_run(0, 0.20, 1.0, 3.5, 5.0, 140);
        assert_eq!(exact, Some((101, CutReason::Crash)));
        assert_eq!(flight_axis_run(0, 0.20, 1.0, 3.5, 5.0, 100), None);
        assert_eq!(
            flight_axis_run(0, 0.20, 1.0_f32.next_down(), 3.5, 5.0, 140),
            None
        );
        assert_eq!(
            flight_axis_run(0, 0.20_f32.next_down(), 1.0, 3.5, 5.0, 140),
            None
        );
        // Rate exact 5.0 with gain 1.6 (first rate 3.4).
        assert!(flight_axis_run(0, 0.20, 1.0, 3.4, 5.0, 140).is_some());
        assert_eq!(
            flight_axis_run(0, 0.20, 1.0, 3.4, 5.0_f32.next_down(), 140),
            None
        );
        // Gain exact 1.5: first 3.5, steady 5.0. Just below with first next_up.
        assert!(flight_axis_run(0, 0.20, 1.0, 3.5, 5.0, 140).is_some());
        assert_eq!(
            flight_axis_run(0, 0.20, 1.0, 3.5_f32.next_up(), 5.0, 140),
            None
        );
        // Pitch branch uses the same limits.
        assert!(flight_axis_run(1, 0.20, 1.0, 3.5, 5.0, 140).is_some());
    }

    #[test]
    fn flight_flip_and_yaw_tumble_thresholds_are_pinned() {
        // FLIGHT_FLIP_RAD = 1.25, FLIGHT_FLIP_RATE = 2.5,
        // FLIGHT_FLIP_GAIN = 1.0, FLIGHT_FLIP_HOLD_US = 100_000.
        let flip = |tilt, drive, first, rate| flight_axis_run(0, drive, tilt, first, rate, 140);
        assert_eq!(flip(1.25, 0.20, 1.5, 2.5), Some((101, CutReason::Crash)));
        assert_eq!(flip(1.25_f32.next_down(), 0.20, 1.5, 2.5,), None);
        assert_eq!(flip(1.25, 0.20_f32.next_down(), 1.5, 2.5), None);
        assert!(flip(1.25, 0.20, 1.4, 2.5).is_some());
        assert_eq!(flip(1.25, 0.20, 1.4, 2.5_f32.next_down()), None);
        // Gain exactly 1.0; just below with first next_up.
        assert!(flip(1.25, 0.20, 1.5, 2.5).is_some());
        assert_eq!(flip(1.25, 0.20, 1.5_f32.next_up(), 2.5), None);

        // FLIGHT_YAW_DRIVE = 0.25, FLIGHT_YAW_RATE = 6.0,
        // FLIGHT_YAW_GAIN = 1.5, FLIGHT_YAW_HOLD_US = 80_000.
        let yaw = |drive, first, rate| flight_axis_run(2, drive, 0., first, rate, 120);
        assert_eq!(yaw(0.25, 4.5, 6.0), Some((81, CutReason::Crash)));
        assert_eq!(yaw(0.25, 4.5, 6.0,), Some((81, CutReason::Crash)));
        assert_eq!(flight_axis_run(2, 0.25, 0., 4.5, 6.0, 80), None);
        assert_eq!(yaw(0.25_f32.next_down(), 4.5, 6.0), None);
        assert!(yaw(0.25, 4.4, 6.0).is_some());
        assert_eq!(yaw(0.25, 4.4, 6.0_f32.next_down()), None);
        assert!(yaw(0.25, 4.5, 6.0).is_some());
        assert_eq!(yaw(0.25, 4.5_f32.next_up(), 6.0), None);
    }

    fn probe(s: &mut Safety) -> bool {
        let probe_m = motors(0.2, 0.15, 0.);
        for _ in 0..120 {
            if tick(
                s,
                [0.; 3],
                [0.; 3],
                [0., 0., 6.],
                [0., 0., 157.],
                probe_m,
                0.5,
                1000,
            )
            .is_some()
            {
                return true;
            }
        }
        false
    }

    fn healthy_after(
        ticks: usize,
        throttle: f32,
        accel_z: f32,
        target: [f32; 3],
        angles: [f32; 3],
        gyro: [f32; 3],
        m: [f32; 4],
    ) -> bool {
        let mut s = fresh(accel_z);
        for _ in 0..ticks {
            if tick(
                &mut s,
                target,
                angles,
                gyro,
                [0., 0., accel_z],
                m,
                throttle,
                2500,
            )
            .is_some()
            {
                return false;
            }
        }
        probe(&mut s)
    }

    fn healthy_confirms(
        throttle: f32,
        accel_z: f32,
        target: [f32; 3],
        angles: [f32; 3],
        gyro: [f32; 3],
        m: [f32; 4],
    ) -> bool {
        healthy_after(600, throttle, accel_z, target, angles, gyro, m)
    }

    fn healthy_gain(axis: usize, throttle: f32, accel_z: f32, first: f32, rate: f32) -> bool {
        let mut s = fresh(accel_z);
        let m = if axis == 0 {
            motors(0.08, 0., 0.)
        } else {
            motors(0., 0.08, 0.)
        };
        for i in 0..600 {
            let g = if i == 0 { first } else { rate };
            let mut gyro = [0.; 3];
            gyro[axis] = -g;
            if tick(
                &mut s,
                [0.; 3],
                [0.; 3],
                gyro,
                [0., 0., accel_z],
                m,
                throttle,
                2500,
            )
            .is_some()
            {
                return false;
            }
        }
        probe(&mut s)
    }

    #[test]
    fn healthy_flight_qualification_boundaries_are_pinned() {
        // Healthy: throttle > 0.15, accel > 4.0, tilt < 0.75,
        // yaw_ok or2 < 0.35, |target2| > 0.25 or (|gyro2| < 0.10 and |dz| < 0.10),
        // gains og0,og1 < 0.8, and 1_500_000 us.
        let t = [0.; 3];
        let a = [0.; 3];
        let g = [0.; 3];
        let m = motors(0., 0., 0.);
        assert!(healthy_confirms(0.5, 9.81, t, a, g, m));
        // HEALTHY_FLIGHT_US boundary: 599 ticks at 2500 us is 1_497_500 us,
        // 600 ticks is the exact 1_500_000 us threshold.
        assert!(!healthy_after(599, 0.5, 9.81, t, a, g, m));
        assert!(healthy_after(600, 0.5, 9.81, t, a, g, m));
        assert!(!healthy_confirms(0.15, 9.81, t, a, g, m));
        assert!(healthy_confirms(0.15_f32.next_up(), 9.81, t, a, g, m));
        assert!(!healthy_confirms(0.5, 4.0, t, a, g, m));
        assert!(healthy_confirms(0.5, 4.0_f32.next_up(), t, a, g, m));
        assert!(!healthy_confirms(0.5, 9.81, t, [-0.75, 0., 0.], g, m));
        assert!(healthy_confirms(
            0.5,
            9.81,
            t,
            [(-0.75_f32).next_up(), 0., 0.],
            g,
            m
        ));
        // Yaw opposing rate or2 < 0.35 (target yaw > 0.25 isolates or2).
        let yaw_m = motors(0., 0., 0.06);
        assert!(!healthy_confirms(
            0.5,
            9.81,
            [0., 0., 0.3],
            a,
            [0., 0., -0.35],
            yaw_m
        ));
        assert!(healthy_confirms(
            0.5,
            9.81,
            [0., 0., 0.3],
            a,
            [0., 0., -0.35_f32.next_down()],
            yaw_m
        ));
        // Target yaw > 0.25 with both second-clause checks false.
        assert!(!healthy_confirms(
            0.5,
            9.81,
            [0., 0., 0.25],
            a,
            [0., 0., 0.1],
            m
        ));
        assert!(healthy_confirms(
            0.5,
            9.81,
            [0., 0., 0.25_f32.next_up()],
            a,
            [0., 0., 0.1],
            m
        ));
        // Gyro yaw < 0.10 alternate clause.
        assert!(!healthy_confirms(0.5, 9.81, t, a, [0., 0., 0.1], m));
        assert!(healthy_confirms(
            0.5,
            9.81,
            t,
            a,
            [0., 0., 0.1_f32.next_down()],
            m
        ));
        // Yaw drive < 0.10 alternate clause.
        assert!(!healthy_confirms(0.5, 9.81, t, a, g, motors(0., 0., 0.1)));
        assert!(healthy_confirms(
            0.5,
            9.81,
            t,
            a,
            g,
            motors(0., 0., 0.1_f32.next_down())
        ));
        // Gains og0, og1 < 0.8: first rate 1.0, then 1.8 gives 0.79999995;
        // next_up(1.8) gives 0.80000007 and must not qualify.
        assert!(healthy_gain(0, 0.5, 9.81, 1.0, 1.8));
        assert!(!healthy_gain(0, 0.5, 9.81, 1.0, 1.8_f32.next_up()));
        assert!(healthy_gain(1, 0.5, 9.81, 1.0, 1.8));
        assert!(!healthy_gain(1, 0.5, 9.81, 1.0, 1.8_f32.next_up()));
    }

    #[test]
    fn diagonal_and_dead_corner_thresholds_are_pinned() {
        // Diagonal: throttle > 0.35, |dx| >= 0.20, |dy| >= 0.20, or0 > 0, or1 > 0,
        // max_tilt >= 0.16, hold 200 ms.
        let diag = |dx: f32, dy: f32, ticks: usize| -> Option<(usize, CutReason)> {
            let mut s = fresh(9.81);
            let m = motors(dx, dy, 0.);
            for i in 1..=ticks {
                if let Some(reason) = tick(
                    &mut s,
                    [0.; 3],
                    [0.16, 0.16, 0.],
                    [-0.1, -0.1, 0.],
                    LEVEL,
                    m,
                    0.5,
                    1000,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(diag(0.20, 0.20, 210), Some((200, CutReason::Blocked)));
        assert_eq!(diag(0.20, 0.20, 199), None);
        assert_eq!(diag(0.20_f32.next_down(), 0.20, 220), None);
        assert_eq!(diag(0.20, 0.20_f32.next_down(), 220), None);

        // Dead corner: or0, or1 in [0.35, 3.0], |target0|, |target1| <= 0.04,
        // angles*gyro > 0 on both axes, hold 70 ms.
        let corner =
            |g0: f32, g1: f32, t0: f32, t1: f32, ticks: usize| -> Option<(usize, CutReason)> {
                let mut s = fresh(9.81);
                let m = motors(0.10, 0.10, 0.);
                for i in 1..=ticks {
                    if let Some(reason) = tick(
                        &mut s,
                        [t0, t1, 0.],
                        [-0.1, -0.1, 0.],
                        [-g0, -g1, 0.],
                        LEVEL,
                        m,
                        0.5,
                        1000,
                    ) {
                        return Some((i, reason));
                    }
                }
                None
            };
        assert_eq!(
            corner(3.0, 0.5, 0.04, 0.04, 80),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(corner(3.0, 0.5, 0.04, 0.04, 69), None);
        assert_eq!(corner(3.0_f32.next_up(), 0.5, 0.04, 0.04, 80), None);
        assert_eq!(
            corner(0.5, 3.0, 0.04, 0.04, 80),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(corner(0.5, 3.0_f32.next_up(), 0.04, 0.04, 80), None);
        assert_eq!(corner(0.5, 0.5, 0.04_f32.next_up(), 0.04, 80), None);
        assert_eq!(corner(0.5, 0.5, 0.04, 0.04_f32.next_up(), 80), None);
    }

    #[test]
    fn runaway_relative_growth_and_blocked_rate_clamp_are_pinned() {
        // Roll and pitch relative growth: or >= 1.5 * opp_min (with gain >= 1.2).
        // Start at 3.0, jump to 4.5 (exact 1.5x, gain 1.5 >= 1.2).
        assert_eq!(
            rp_script(0.08, 0.2, 3.0, 4.5, 80, 1000),
            Some((56, CutReason::WildTakeoff))
        );
        assert_eq!(
            rp_script(0.08, 0.2, 3.0, 4.5_f32.next_down(), 80, 1000),
            None
        );

        // Pitch relative growth: or1 >= 1.5 * opp_min[1].
        let pitch_run = |first: f32, rate: f32| -> Option<(usize, CutReason)> {
            let mut s = fresh(9.81);
            let m = motors(0., 0.08, 0.);
            for i in 1..=80 {
                let g = if i == 1 { first } else { rate };
                if let Some(reason) = tick(
                    &mut s,
                    [0.; 3],
                    [0., -0.2, 0.],
                    [0., -g, 0.],
                    LEVEL,
                    m,
                    0.5,
                    1000,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(pitch_run(3.0, 4.5), Some((56, CutReason::WildTakeoff)));
        assert_eq!(pitch_run(3.0, 4.5_f32.next_down()), None);

        // Yaw relative growth: or2 >= 1.5 * opp_min[2] (start 2.0, jump to 3.0, gain 1.0 >= 0.8).
        assert_eq!(
            yaw_script(0.06, 2.0, 3.0, 80, 1000),
            Some((61, CutReason::WildTakeoff))
        );
        assert_eq!(yaw_script(0.06, 2.0, 3.0_f32.next_down(), 80, 1000), None);

        // Blocked rate command gain 4.5 and clamp [-4.0, 4.0] on both roll and pitch.
        // Confirmed blocked needs |rc - gyro| >= 2.2. With target=1.0 -> rc clamps at 4.0;
        // if clamp were 4.8, gyro=2.0 would still be outside BLOCKED_GYRO, so test via
        // pitch 4.5*(0.5 - 0.0) - 0.05 = 2.2 exact, and clamp via target=1.0, angle=0.0 -> rc=4.0
        // vs target=-1.0 -> rc=-4.0 on pitch and roll.
        let mut s_pitch = confirmed();
        let m_pitch = motors(0., 0.24, 0.);
        for i in 1..=580 {
            let cut = tick(
                &mut s_pitch,
                [0., 0.5_f32.next_down(), 0.],
                [0.; 3],
                [0., 0.05, 0.],
                LEVEL,
                m_pitch,
                0.5,
                1000,
            );
            assert_eq!(cut, None, "pitch gain below limit tick {i}");
        }
        let mut s_pitch_ok = confirmed();
        let mut pitch_cut = None;
        for i in 1..=580 {
            if let Some(r) = tick(
                &mut s_pitch_ok,
                [0., 0.5, 0.],
                [0.; 3],
                [0., 0.05, 0.],
                LEVEL,
                m_pitch,
                0.5,
                1000,
            ) {
                pitch_cut = Some((i, r));
                break;
            }
        }
        assert_eq!(pitch_cut, Some((580, CutReason::Blocked)));
    }

    #[test]
    fn yaw_spin_99_percent_recheck_is_pinned() {
        // Peak 8 rad/s, then exactly 99 % of it: still the same spin at 100 ms.
        // One ulp lower restarts the timer, so the cut needs another 100 ms.
        let run = |later: f32, ticks: usize| -> Option<usize> {
            let mut s = fresh(9.81);
            (1..=ticks).find(|&i| {
                let yaw = if i == 1 { 8.0 } else { later };
                tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [0., 0., yaw],
                    LEVEL,
                    motors(0., 0., 0.),
                    0.5,
                    1000,
                ) == Some(CutReason::WildTakeoff)
            })
        };
        let edge = 0.99_f32 * 8.0;
        assert_eq!(run(edge, 120), Some(100));
        assert_eq!(run(edge.next_down(), 199), None);
        assert_eq!(run(edge.next_down(), 200), Some(200));
    }

    #[test]
    fn rp_peak2_smoothing_rate_and_hold_are_exact() {
        // rp_peak2 decays by `dt * 100. * (rp_rate2 - rp_peak2)` when
        // held == 0 or held >= 55_000, and stays frozen while 0 < held < 55_000.
        // Tick 1 seeds opp_min = 1.0; tick 2 spikes to 4.0 (rp_peak2 = 16.0)
        // with level angle so runaway does not start; tick 3 starts runaway
        // (held == 0) and decays rp_peak2 once by 0.1 * (g^2 - 16.0).
        // Exact f32 threshold: g^2 >= 0.9 * (16.0 + 0.1 * (g^2 - 16.0)).
        let run = |rate: f32| -> (Option<CutReason>, Option<CutReason>) {
            let mut s = fresh(9.81);
            let m = motors(0.08, 0., 0.);
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [-1.0, 0., 0.],
                    LEVEL,
                    m,
                    0.5,
                    1000
                ),
                None
            );
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [0.; 3],
                    [-4.0, 0., 0.],
                    LEVEL,
                    m,
                    0.5,
                    1000
                ),
                None
            );
            for i in 0..53 {
                assert_eq!(
                    tick(
                        &mut s,
                        [0.; 3],
                        [-0.2, 0., 0.],
                        [-rate, 0., 0.],
                        LEVEL,
                        m,
                        0.5,
                        1000
                    ),
                    None,
                    "tick {i}"
                );
            }
            // Advance runaway_us to 54_999 us (still < 55_000).
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [-0.2, 0., 0.],
                    [-rate, 0., 0.],
                    LEVEL,
                    m,
                    0.5,
                    1999
                ),
                None
            );
            // Tick at held == 54_999 reaches runaway_us == 55_000 without decaying rp_peak2.
            let at_55ms = tick(
                &mut s,
                [0.; 3],
                [-0.2, 0., 0.],
                [-rate, 0., 0.],
                LEVEL,
                m,
                0.5,
                1,
            );
            // Next tick sees held == 55_000 and decays rp_peak2 again.
            let after_55ms = tick(
                &mut s,
                [0.; 3],
                [-0.2, 0., 0.],
                [-rate, 0., 0.],
                LEVEL,
                m,
                0.5,
                1000,
            );
            (at_55ms, after_55ms)
        };
        let threshold = (12.96_f32 / 0.91_f32).sqrt();
        // Find the exact f32 boundary around threshold.
        let mut hi = threshold;
        while hi * hi < 0.9_f32 * (16.0_f32 + 0.001_f32 * 100.0_f32 * (hi * hi - 16.0_f32)) {
            hi = hi.next_up();
        }
        let lo = hi.next_down();
        assert_eq!(run(hi).0, Some(CutReason::WildTakeoff));
        assert_eq!(run(lo), (None, Some(CutReason::WildTakeoff)));
    }

    #[test]
    fn opposing_drive_sign_flip_resets_minimum_and_timer() {
        // Flipping drive from negative (-1i8) to positive (1i8) must reset
        // opp_min and runaway_us (kills 1i8 -> -1i8 and 1i8 -> 0i8; any
        // distinct tag outside {0, -1}, such as 2i8, is equivalent).
        let mut s = fresh(9.81);
        for i in 1..=30 {
            let g = if i == 1 { 1.0 } else { 3.0 };
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [0.2, 0., 0.],
                    [g, 0., 0.],
                    LEVEL,
                    motors(-0.08, 0., 0.),
                    0.5,
                    1000,
                ),
                None,
                "neg tick {i}"
            );
        }
        for i in 1..=60 {
            assert_eq!(
                tick(
                    &mut s,
                    [0.; 3],
                    [-0.2, 0., 0.],
                    [-3.0, 0., 0.],
                    LEVEL,
                    motors(0.08, 0., 0.),
                    0.5,
                    1000,
                ),
                None,
                "pos tick {i}"
            );
        }
    }

    #[test]
    fn descent_hard_timeout_and_support_edges_are_exact() {
        use super::descent::Descent;
        let ground = [0., 0., 9.81];
        // LONGEST = 10_000_000 us.
        let at = |age| Descent::default().step(ground, 1_000, age, 0.25);
        assert!(at(9_999_999).is_some());
        assert_eq!(at(10_000_000), None);

        // Cut at 300_000 us of support: four 50 ms windows and one longer one.
        let support = |last_window| {
            let mut d = Descent::default();
            for i in 0..4 {
                assert!(d
                    .step(ground, 50_000, 3_000_000 + i * 50_000, 0.25)
                    .is_some());
            }
            assert!(d.step(ground, 50_000, 3_200_000, 0.25).is_some());
            d.step(ground, last_window, 3_250_000, 0.25)
        };
        // 250_000 us so far; one more window of at least 50_000 us lands.
        assert_eq!(support(50_000), None);
        let just_short = |last_window| {
            let mut d = Descent::default();
            for i in 0..3 {
                assert!(d
                    .step(ground, 50_000, 3_000_000 + i * 50_000, 0.25)
                    .is_some());
            }
            assert!(d.step(ground, 50_000, 3_150_000, 0.25).is_some());
            d.step(ground, last_window, 3_200_000, 0.25)
        };
        assert!(just_short(99_999).is_some(), "299_999 us must not land");
        assert_eq!(just_short(100_000), None, "300_000 us must land");

        // Support counts from age 2_600_000 and lands from age 3_000_000.
        let first_counted = |first_age| {
            let mut d = Descent::default();
            d.step(ground, 50_000, first_age, 0.25);
            for _ in 0..4 {
                d.step(ground, 50_000, 2_800_000, 0.25);
            }
            d.step(ground, 50_000, 3_000_000, 0.25)
        };
        assert!(first_counted(2_599_999).is_some());
        assert_eq!(first_counted(2_600_000), None);
        let landing_at = |age| {
            let mut d = Descent::default();
            for _ in 0..5 {
                d.step(ground, 50_000, 2_700_000, 0.25);
            }
            d.step(ground, 50_000, age, 0.25)
        };
        assert!(landing_at(2_999_999).is_some());
        assert_eq!(landing_at(3_000_000), None);
    }
}

mod crate_limits {
    use super::battery::{Battery, BatteryFault, BatteryLevel, BatteryLimits};
    use controle::guard::{Guard, Input, Mode, Request};
    use controle::{Mesures, Profil, Vol};

    fn radio(throttle: f32, axes: [f32; 3]) -> Request {
        Request {
            age_us: 0,
            enabled: true,
            axes,
            throttle,
        }
    }

    #[test]
    fn guard_assist_neutral_deadband_is_pinned() {
        // neutral = |x| <= 0.04 && |y| <= 0.04 && |z| <= 0.08.
        let check_assist = |axes: [f32; 3]| -> bool {
            let mut g = Guard::default();
            let arm = Input {
                radio: Some(radio(0.0, [0.; 3])),
                assist: None,
                assist_requested: false,
                gyro: [0.01, 0., 0.],
                accel: [0., 0., 9.81],
            };
            assert_eq!(g.step(arm).mode, Mode::Pilot);
            let fly = Input {
                radio: Some(radio(0.5, axes)),
                assist: Some(radio(0.4, [0.; 3])),
                assist_requested: true,
                gyro: [0.02, 0., 0.],
                accel: [0., 0., 9.81],
            };
            g.step(fly).assisted
        };
        assert!(check_assist([0.04, 0.04, 0.08]));
        assert!(!check_assist([0.04_f32.next_up(), 0., 0.]));
        assert!(!check_assist([0., 0.04_f32.next_up(), 0.]));
        assert!(!check_assist([0., 0., 0.08_f32.next_up()]));
    }

    #[test]
    fn battery_valid_range_frozen_and_limit_rate_are_pinned() {
        // valid_min_v = 5.0, valid_max_v = 14.0 for both drones.
        for limits in [BatteryLimits::GRAND_DRONE, BatteryLimits::PETIT_DRONE] {
            let mut b = Battery::disabled();
            b.configure(limits).unwrap();
            b.step(Some(5.0), 1000, 1e-3, true, 0.0);
            assert_eq!(b.status().fault, BatteryFault::None);
            b.step(Some(5.0_f32.next_down()), 1000, 1e-3, true, 0.0);
            assert_eq!(b.status().fault, BatteryFault::Absurd);

            let mut b2 = Battery::disabled();
            b2.configure(limits).unwrap();
            b2.step(Some(14.0), 1000, 1e-3, true, 0.0);
            assert_eq!(b2.status().fault, BatteryFault::None);
            b2.step(Some(14.0_f32.next_up()), 1000, 1e-3, true, 0.0);
            assert_eq!(b2.status().fault, BatteryFault::Absurd);
        }

        // FROZEN_US = 5_000_000 with constant throttle; FROZEN_MOVE_US = 2_000_000
        // when throttle span >= FROZEN_THROTTLE_SPAN (0.20).
        let mut steady = Battery::disabled();
        steady.configure(BatteryLimits::GRAND_DRONE).unwrap();
        steady.step(Some(12.0), 10_000, 0.01, false, 0.5);
        for _ in 0..499 {
            steady.step(Some(12.0), 10_000, 0.01, false, 0.5);
            assert_eq!(steady.status().fault, BatteryFault::None);
        }
        steady.step(Some(12.0), 10_000, 0.01, false, 0.5);
        assert_eq!(steady.status().fault, BatteryFault::Frozen);

        let frozen_with_span = |high_throttle: f32| -> BatteryFault {
            let mut b = Battery::disabled();
            b.configure(BatteryLimits::GRAND_DRONE).unwrap();
            b.step(Some(12.0), 10_000, 0.01, false, 0.4);
            for i in 0..200 {
                let thr = if i == 0 { high_throttle } else { 0.4 };
                b.step(Some(12.0), 10_000, 0.01, false, thr);
            }
            b.status().fault
        };
        assert_eq!(frozen_with_span(0.6), BatteryFault::Frozen);
        assert_eq!(frozen_with_span(0.6_f32.next_down()), BatteryFault::None);

        // LIMIT_RATE_PER_S = 0.04: after entering Limited, 1 s lowers cap from 1.0 to 0.96.
        let mut lim = Battery::disabled();
        lim.configure(BatteryLimits::GRAND_DRONE).unwrap();
        for i in 0..401 {
            let v = 9.5 + if i % 2 == 0 { 0.0 } else { 0.005 };
            lim.step(Some(v), 10_000, 0.01, false, 0.5);
        }
        let s0 = lim.status();
        assert_eq!(s0.level, BatteryLevel::Limited);
        let cap_before = s0.throttle_cap;
        for i in 0..100 {
            let v = 9.5 + if i % 2 == 0 { 0.0 } else { 0.005 };
            lim.step(Some(v), 10_000, 0.01, false, 0.5);
        }
        let drop = cap_before - lim.status().throttle_cap;
        assert!(
            (drop - 0.04).abs() < 1e-4,
            "expected 0.04/s cap drop, got {drop}"
        );
    }

    #[test]
    fn start_tilt_limit_is_pinned() {
        // START_TILT = 0.4 rad: roll tilt at 0.39 arms, at 0.41 refuses.
        let try_arm = |tilt_rad: f32| -> Mode {
            let profil = Profil {
                gaz_descente: 0.25,
                angles: [0.0, 0.0, 0.0],
                drag: 0.1,
                frequence: 68.,
                bande: None,
            };
            let mut v: Vol<400> = Vol::initialiser(profil).unwrap();
            let ax = 0.0;
            let ay = -9.81 * tilt_rad.sin();
            let az = 9.81 * tilt_rad.cos();
            let mut t = 0u64;
            for i in 0..2000 {
                t += 2500;
                let g = 1e-4 * (i % 2) as f32;
                let m = Mesures {
                    temps_us: t,
                    imu_us: t,
                    gyro: [g, 0., 0.],
                    accel: [ax, ay, az],
                    rpm: None,
                    aide_demandee: false,
                };
                let _ = v.pas(
                    m,
                    Some(Request {
                        age_us: 0,
                        enabled: false,
                        axes: [0.; 3],
                        throttle: 0.,
                    }),
                    None,
                );
            }
            t += 2500;
            let m = Mesures {
                temps_us: t,
                imu_us: t,
                gyro: [2e-4, 0., 0.],
                accel: [ax, ay, az],
                rpm: None,
                aide_demandee: false,
            };
            v.pas(m, Some(radio(0.0, [0.; 3])), None).mode
        };
        assert_eq!(try_arm(0.39), Mode::Pilot);
        assert_eq!(try_arm(0.41), Mode::Idle);
    }

    #[test]
    fn descent_landing_and_full_stick_limits_are_pinned() {
        use super::descent::Descent;
        // Full-stick low thrust (0.15 * base) holds while age < 700_000 us.
        let mut d = Descent::default();
        d.full_stick = true;
        let base = 0.25_f32;
        // Entry at age = 0 immediately applies 0.15 * base before the first 50 ms window.
        let t0 = d.step([0., 0., 9.81], 1_000, 0, base).unwrap();
        assert!((t0 - base * 0.15).abs() < 1e-6);
        let mut d = Descent::default();
        d.full_stick = true;
        let mut t = 0.0;
        for step in 0..14 {
            // 14 windows of 50 ms: last window at age = 650_000 < 700_000.
            let age = step * 50_000;
            t = d.step([0., 0., 9.81], 50_000, age, base).unwrap();
        }
        assert!((t - base * 0.15).abs() < 1e-6);
        // At age = 700_000, full_stick unload ends and throttle returns to base (unchanged z).
        let t_after = d.step([0., 0., 9.81], 50_000, 700_000, base).unwrap();
        assert!((t_after - base).abs() < 1e-6);

        // Landing detection: supported counts windows with age >= 2_600_000 and
        // |force - 9.81| < 0.5; cuts when age >= 3_000_000 && supported >= 300_000.
        let run_land = |force_z: f32, start_age: u32, windows: u32| -> Option<f32> {
            let mut d = Descent::default();
            let mut last = None;
            for i in 0..windows {
                let age = start_age + i * 50_000;
                last = d.step([0., 0., force_z], 50_000, age, base);
            }
            last
        };
        // 5 windows from 2_600_000 -> supported = 250_000 (< 300_000), age = 2_800_000 -> Some.
        // 6 windows from 2_750_000 -> ages 2_750k..=3_000k, supported = 300_000 -> None!
        assert!(run_land(9.81, 2_750_000, 5).is_some());
        assert_eq!(run_land(9.81, 2_750_000, 6), None);
        // Just outside |force - 9.81| < 0.5 (9.81 + 0.5 = 10.31) must not land.
        assert!(run_land(10.31, 2_750_000, 6).is_some());
        assert_eq!(run_land(10.30, 2_750_000, 6), None);
        // Starting at 2_550_000: first window does not count (< 2_600_000), so 6 windows only
        // give 250_000 supported and must not cut even if age reaches 3_000_000.
        let mut early = Descent::default();
        assert!(early
            .step([0., 0., 9.81], 50_000, 2_550_000, base)
            .is_some());
        for i in 0..5 {
            assert!(early
                .step([0., 0., 9.81], 50_000, 2_800_000 + i * 50_000, base)
                .is_some());
        }
        // Sixth window at 2_800k + 250k = 3_050_000 reaches 300_000 supported and cuts.
        assert_eq!(early.step([0., 0., 9.81], 50_000, 3_050_000, base), None);
    }

    #[test]
    fn start_tilt_exact_limit_arms_and_one_ulp_more_refuses() {
        // The estimate starts exactly at the profile angle. The side reading is
        // gravity at 0.4 rad, so the estimate does not move. The vertical one is
        // low: the norm is under 9.54 m/s², so a tilted kernel cannot restart
        // from gravity and hide the refusal.
        let try_arm = |axis: usize, want: f32| -> Mode {
            let side = 9.81 * 0.4_f32.sin();
            let accel = if axis == 0 {
                [0., side, 8.5]
            } else {
                [-side, 0., 8.5]
            };
            let mut angles = [0.; 3];
            angles[axis] = want;
            let mut v: Vol<400> = Vol::initialiser(Profil {
                gaz_descente: 0.25,
                angles,
                drag: 0.1,
                frequence: 68.,
                bande: None,
            })
            .unwrap();
            let mut pas = |t: u64, enabled: bool| {
                v.pas(
                    Mesures {
                        temps_us: t,
                        imu_us: t,
                        gyro: [0.; 3],
                        accel,
                        rpm: None,
                        aide_demandee: false,
                    },
                    Some(Request {
                        age_us: 0,
                        enabled,
                        axes: [0.; 3],
                        throttle: 0.,
                    }),
                    None,
                )
            };
            for i in 1..=10 {
                let out = pas(i * 2500, false);
                assert_eq!(out.angles[axis], want, "tick {i}");
            }
            pas(11 * 2500, true).mode
        };
        // START_TILT = 0.4 rad, on roll and on pitch.
        for axis in [0, 1] {
            assert_eq!(try_arm(axis, 0.4), Mode::Pilot, "axis {axis}");
            assert_eq!(try_arm(axis, 0.4_f32.next_up()), Mode::Idle, "axis {axis}");
        }
    }
}

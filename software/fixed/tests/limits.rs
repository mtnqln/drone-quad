//! Boundary tests for the safety limits and stop conditions of the fixed
//! kernel (issue #342). Literals are copied from `src/safety.rs`, never
//! imported, so moving a threshold makes the test fail.

mod control {
    pub(crate) struct Drive {
        pub axes: [i32; 3],
        pub error: [i32; 3],
        #[allow(dead_code)]
        pub motors: [u16; 4],
    }
}
#[allow(dead_code)]
#[path = "../src/power.rs"]
mod power;
#[allow(dead_code)]
#[path = "../src/safety.rs"]
mod safety;

mod limits {
    use super::control::Drive;
    use super::safety::{CutReason, Safety};

    const LEVEL: i32 = 1962; // 9.81 m/s² * 200 counts
    const CONFIRMED_TICKS: usize = 600; // 600 * 2500 us = 1_500_000 us
    const DT: u32 = 1000;
    const THROTTLE: u32 = 500_000;

    fn drive(axes: [i32; 3], error: [i32; 3]) -> Drive {
        Drive {
            axes,
            error,
            motors: [0; 4],
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn check(
        s: &mut Safety,
        target: [i32; 3],
        angles: [i32; 3],
        gyro: [i32; 3],
        z: i32,
        d: &Drive,
        dt: u32,
        throttle: u32,
    ) -> Option<CutReason> {
        s.check(target, angles, gyro, z, d, [dt, throttle])
    }

    fn fresh(z: i32) -> Safety {
        let mut s = Safety::default();
        s.arm(z);
        s
    }

    fn confirmed() -> Safety {
        let mut s = fresh(LEVEL);
        let d = drive([0; 3], [0; 3]);
        for i in 0..CONFIRMED_TICKS {
            assert_eq!(
                check(&mut s, [0; 3], [0; 3], [0; 3], LEVEL, &d, 2500, THROTTLE),
                None,
                "healthy tick {i}"
            );
        }
        s
    }

    /// Probes the private `confirmed` flag through the confirmed spin+impact
    /// rule: unconfirmed flight can never cut on yaw 6 rad/s (takeoff needs 7).
    fn probe_confirmed(s: &mut Safety) -> bool {
        let d = drive([175_000, 175_000, 0], [0; 3]);
        for i in 0..101 {
            if check(
                s,
                [0; 3],
                [0; 3],
                [0, 0, 6_000_000],
                31_380,
                &d,
                DT,
                THROTTLE,
            )
            .is_some()
            {
                return true;
            }
            let _ = i;
        }
        false
    }

    fn healthy_run(
        ticks: usize,
        throttle: u32,
        z: i32,
        target: [i32; 3],
        angles: [i32; 3],
        gyro: [i32; 3],
        d: &Drive,
    ) -> bool {
        let mut s = fresh(z);
        for i in 0..ticks {
            assert_eq!(
                check(&mut s, target, angles, gyro, z, d, 2500, throttle),
                None,
                "healthy run tick {i}"
            );
        }
        probe_confirmed(&mut s)
    }

    #[test]
    fn arm_filter_and_accel_rail_boundaries_are_pinned() {
        // ARM_MIN_ACCEL_Z = -2.0 m/s² = -400 counts * 5000.
        let s = Safety::default();
        assert!(s.can_arm(-400));
        assert!(!s.can_arm(-401));

        // The shock filter runs only while |z| < 31380 counts.
        let zero = drive([0; 3], [0; 3]);
        let mut filtered = Safety::default();
        filtered.arm(0);
        assert_eq!(
            check(&mut filtered, [0; 3], [0; 3], [0; 3], -31_379, &zero, DT, 0),
            None
        );
        // One tick at 1 ms moved vertical by -31_379 * 5000 / 30, below -2 m/s².
        assert!(!filtered.can_arm(LEVEL));

        let mut clipped = Safety::default();
        clipped.arm(0);
        assert_eq!(
            check(&mut clipped, [0; 3], [0; 3], [0; 3], -31_380, &zero, DT, 0),
            None
        );
        assert!(clipped.can_arm(LEVEL));
    }

    #[test]
    fn upside_down_limit_hold_and_decay_are_pinned() {
        // vertical < -3_500_000 (−3.5 m/s² = −700 counts * 5000), held 80 ms.
        let d = drive([0; 3], [0; 3]);
        let mut at = fresh(-700);
        for _ in 0..120 {
            assert_eq!(
                check(&mut at, [0; 3], [0; 3], [0; 3], -700, &d, DT, 0),
                None
            );
        }
        let mut below = fresh(-701);
        for i in 1..=80 {
            let cut = check(&mut below, [0; 3], [0; 3], [0; 3], -701, &d, DT, 0);
            assert_eq!(
                cut,
                (i == 80).then_some(CutReason::UpsideDown),
                "inverted tick {i}"
            );
        }

        // A non-inverted tick subtracts 2*dt from the persistence timer.
        let mut decay = fresh(-701);
        for _ in 0..60 {
            assert_eq!(
                check(&mut decay, [0; 3], [0; 3], [0; 3], -701, &d, DT, 0),
                None
            );
        }
        assert_eq!(
            check(&mut decay, [0; 3], [0; 3], [0; 3], -695, &d, 5000, 0),
            None
        );
        // 60 ms - 2*5 ms = 50 ms left; exact 30 ticks of 1 ms reach 80 ms.
        for i in 1..=30 {
            let cut = check(&mut decay, [0; 3], [0; 3], [0; 3], -701, &d, DT, 0);
            assert_eq!(
                cut,
                (i == 30).then_some(CutReason::UpsideDown),
                "decay tick {i}"
            );
        }
    }

    #[test]
    fn low_throttle_reset_boundary_is_pinned() {
        // LOW branch is `throttle <= 50_000`. Build 500 ms of the
        // unconfirmed Blocked timer, then one tick at the boundary.
        let d = drive([120_000, 0, 0], [1_000_000, 0, 0]);
        let run = |low_throttle: u32| -> Option<usize> {
            let mut s = fresh(LEVEL);
            for i in 0..500 {
                assert_eq!(
                    check(&mut s, [0; 3], [0; 3], [0; 3], LEVEL, &d, DT, 400_000),
                    None,
                    "build tick {i}"
                );
            }
            assert_eq!(
                check(&mut s, [0; 3], [0; 3], [0; 3], LEVEL, &d, DT, low_throttle),
                None
            );
            (1..=700)
                .find(|_| check(&mut s, [0; 3], [0; 3], [0; 3], LEVEL, &d, DT, 400_000).is_some())
        };
        assert_eq!(run(50_000), Some(580), "50_000 must reset the timer");
        assert_eq!(run(50_001), Some(82), "50_001 must keep 498 ms");
    }

    #[test]
    fn takeoff_yaw_spin_thresholds_hold_and_99_percent_are_pinned() {
        // throttle > 120_000, yaw >= 7_000_000, spinning 100 ms.
        let zero = drive([0; 3], [0; 3]);
        let run = |throttle: u32, start_rate: i32, drop_rate: i32, ticks: usize| {
            let mut s = fresh(LEVEL);
            for i in 1..=ticks {
                let yaw = if i == 1 { start_rate } else { drop_rate };
                if let Some(reason) = check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, yaw],
                    LEVEL,
                    &zero,
                    DT,
                    throttle,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(
            run(200_000, 7_000_000, 7_000_000, 120),
            Some((100, CutReason::WildTakeoff))
        );
        assert_eq!(run(200_000, 7_000_000, 7_000_000, 99), None);
        assert_eq!(run(200_000, 6_999_999, 6_999_999, 150), None);
        assert_eq!(run(120_000, 7_000_000, 7_000_000, 150), None);
        assert_eq!(
            run(120_001, 7_000_000, 7_000_000, 120),
            Some((100, CutReason::WildTakeoff))
        );

        // Spinning's 99 % recheck: peak 8 rad/s, rate exactly 7.92 rad/s
        // (still >= 7 rad/s) must cut at 100 ms; one count below resets.
        assert_eq!(
            run(200_000, 8_000_000, 7_920_000, 120),
            Some((100, CutReason::WildTakeoff))
        );
        assert_eq!(run(200_000, 8_000_000, 7_919_999, 199), None);
        assert_eq!(
            run(200_000, 8_000_000, 7_919_999, 200),
            Some((200, CutReason::WildTakeoff))
        );
    }

    fn diagonal_run(
        throttle: u32,
        d: &Drive,
        gyro: [i32; 3],
        tilt: i32,
        ticks: usize,
    ) -> Option<(usize, CutReason)> {
        let mut s = fresh(LEVEL);
        let angles = [tilt, tilt, 0];
        for i in 1..=ticks {
            if let Some(reason) = check(&mut s, [0; 3], angles, gyro, LEVEL, d, DT, throttle) {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn diagonal_thresholds_and_hold_are_pinned() {
        // throttle > 350_000, |dx|,|dy| >= 200_000, both r > 0,
        // tilt >= 160_000, held 200 ms.
        let d = drive([200_000, 200_000, 0], [0; 3]);
        let g = [-1, -1, 0];
        assert_eq!(
            diagonal_run(350_001, &d, g, 160_000, 220),
            Some((200, CutReason::Blocked))
        );
        assert_eq!(diagonal_run(350_001, &d, g, 160_000, 199), None);
        assert_eq!(diagonal_run(350_000, &d, g, 160_000, 220), None);
        assert_eq!(
            diagonal_run(
                350_001,
                &drive([199_999, 200_000, 0], [0; 3]),
                g,
                160_000,
                220
            ),
            None
        );
        assert_eq!(
            diagonal_run(
                350_001,
                &drive([200_000, 199_999, 0], [0; 3]),
                g,
                160_000,
                220
            ),
            None
        );
        assert_eq!(diagonal_run(350_001, &d, [0, -1, 0], 160_000, 220), None);
        assert_eq!(diagonal_run(350_001, &d, [-1, 0, 0], 160_000, 220), None);
        assert_eq!(diagonal_run(350_001, &d, g, 159_999, 220), None);
    }

    fn corner_run(
        throttle: u32,
        drive_axes: [i32; 3],
        gyro: [i32; 3],
        target: [i32; 3],
        angles: [i32; 3],
        ticks: usize,
    ) -> Option<(usize, CutReason)> {
        let mut s = fresh(LEVEL);
        let d = drive(drive_axes, [0; 3]);
        for i in 1..=ticks {
            if let Some(reason) = check(&mut s, target, angles, gyro, LEVEL, &d, DT, throttle) {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn dead_corner_thresholds_and_hold_are_pinned() {
        // throttle > 350000, r0/r1 in [350000, 3000000], |target| <= 40000,
        // angle*gyro signum same both axes, held 70 ms.
        let dd = [100_000, 100_000, 0];
        let aa = [-100_000, -100_000, 0];
        let gg = [-500_000, -500_000, 0];
        assert_eq!(
            corner_run(350_001, dd, gg, [0; 3], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(corner_run(350_001, dd, gg, [0; 3], aa, 69), None);
        assert_eq!(corner_run(350_000, dd, gg, [0; 3], aa, 90), None);

        // Lower/upper r range both axes.
        assert_eq!(
            corner_run(350_001, dd, [-350_000, -500_000, 0], [0; 3], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(
            corner_run(350_001, dd, [-349_999, -500_000, 0], [0; 3], aa, 90),
            None
        );
        assert_eq!(
            corner_run(350_001, dd, [-500_000, -350_000, 0], [0; 3], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(
            corner_run(350_001, dd, [-500_000, -349_999, 0], [0; 3], aa, 90),
            None
        );
        assert_eq!(
            corner_run(350_001, dd, [-3_000_000, -500_000, 0], [0; 3], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(
            corner_run(350_001, dd, [-3_000_001, -500_000, 0], [0; 3], aa, 90),
            None
        );
        assert_eq!(
            corner_run(350_001, dd, [-500_000, -3_000_000, 0], [0; 3], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(
            corner_run(350_001, dd, [-500_000, -3_000_001, 0], [0; 3], aa, 90),
            None
        );

        // Target neutral window <= 40000 on both axes.
        assert_eq!(
            corner_run(350_001, dd, gg, [40_000, 0, 0], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(corner_run(350_001, dd, gg, [40_001, 0, 0], aa, 90), None);
        assert_eq!(
            corner_run(350_001, dd, gg, [0, 40_000, 0], aa, 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(corner_run(350_001, dd, gg, [0, 40_001, 0], aa, 90), None);

        // Same sign angle and gyro strictly > 0 on both axes.
        assert_eq!(
            corner_run(350_001, dd, gg, [0; 3], [0, -100_000, 0], 90),
            None
        );
        assert_eq!(
            corner_run(350_001, dd, gg, [0; 3], [-1, -100_000, 0], 90),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(
            corner_run(350_001, dd, gg, [0; 3], [-100_000, 0, 0], 90),
            None
        );
        assert_eq!(
            corner_run(350_001, dd, gg, [0; 3], [-100_000, -1, 0], 90),
            Some((70, CutReason::Blocked))
        );

        // Ranked drive threshold: rp needs 80000, yaw needs 60000.
        assert_eq!(
            corner_run(
                350_001,
                [80_000, 80_000, 0],
                [-500_000, -500_000, 0],
                [0; 3],
                aa,
                90
            ),
            Some((70, CutReason::Blocked))
        );
        assert_eq!(
            corner_run(
                350_001,
                [79_999, 80_000, 0],
                [-500_000, -500_000, 0],
                [0; 3],
                aa,
                90
            ),
            None
        );
    }

    #[test]
    fn healthy_qualification_thresholds_are_pinned() {
        let zero = drive([0; 3], [0; 3]);
        // 599 ticks = 1_497_500 us < 1_500_000; 600 ticks exact.
        assert!(!healthy_run(
            599, THROTTLE, LEVEL, [0; 3], [0; 3], [0; 3], &zero
        ));
        assert!(healthy_run(
            600, THROTTLE, LEVEL, [0; 3], [0; 3], [0; 3], &zero
        ));

        // throttle > 150_000.
        assert!(!healthy_run(
            600, 150_000, LEVEL, [0; 3], [0; 3], [0; 3], &zero
        ));
        assert!(healthy_run(
            600, 150_001, LEVEL, [0; 3], [0; 3], [0; 3], &zero
        ));

        // vertical > 4_000_000 (800 counts * 5000).
        assert!(!healthy_run(
            600, THROTTLE, 800, [0; 3], [0; 3], [0; 3], &zero
        ));
        assert!(healthy_run(
            600, THROTTLE, 801, [0; 3], [0; 3], [0; 3], &zero
        ));

        // tilt < 750_000 on roll or pitch.
        assert!(!healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [750_000, 0, 0],
            [0; 3],
            &zero
        ));
        assert!(healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [749_999, 0, 0],
            [0; 3],
            &zero
        ));
        assert!(!healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [0, 750_000, 0],
            [0; 3],
            &zero
        ));
        assert!(healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [0, 749_999, 0],
            [0; 3],
            &zero
        ));

        // Yaw r[2] < 350_000 (track threshold 60000, gyro opposite sign).
        let yaw_d = drive([0, 0, 60_000], [0; 3]);
        assert!(!healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0, 0, 300_000],
            [0; 3],
            [0, 0, -350_000],
            &yaw_d
        ));
        assert!(healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0, 0, 300_000],
            [0; 3],
            [0, 0, -349_999],
            &yaw_d
        ));

        // Yaw healthy clause: |target2| > 250_000 OR
        // (|gyro2| < 100_000 AND |drive2| < 100_000).
        assert!(!healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0, 0, 250_000],
            [0; 3],
            [0, 0, 100_000],
            &zero
        ));
        assert!(healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0, 0, 250_001],
            [0; 3],
            [0, 0, 100_000],
            &zero
        ));
        assert!(!healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [0; 3],
            [0, 0, 100_000],
            &zero
        ));
        assert!(healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [0; 3],
            [0, 0, 99_999],
            &zero
        ));
        assert!(!healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [0; 3],
            [0; 3],
            &drive([0, 0, 100_000], [0; 3])
        ));
        assert!(healthy_run(
            600,
            THROTTLE,
            LEVEL,
            [0; 3],
            [0; 3],
            [0; 3],
            &drive([0, 0, 99_999], [0; 3])
        ));

        // gains < 800_000 on roll and pitch: seed min=1.0 at tick 1, then
        // settle at 1.8 (gain 800000 exact) or 1.799999 (gain 799999).
        let gain_run = |axis: usize, high: i32| -> bool {
            let mut s = fresh(LEVEL);
            let d = if axis == 0 {
                drive([80_000, 0, 0], [0; 3])
            } else {
                drive([0, 80_000, 0], [0; 3])
            };
            for i in 0..600 {
                let rate = if i == 0 { 1_000_000 } else { high };
                let mut gyro = [0; 3];
                gyro[axis] = -rate;
                assert_eq!(
                    check(&mut s, [0; 3], [0; 3], gyro, LEVEL, &d, 2500, THROTTLE),
                    None
                );
            }
            probe_confirmed(&mut s)
        };
        assert!(!gain_run(0, 1_800_000));
        assert!(gain_run(0, 1_799_999));
        assert!(!gain_run(1, 1_800_000));
        assert!(gain_run(1, 1_799_999));
    }

    #[test]
    fn confirmed_spin_impact_thresholds_and_hold_are_pinned() {
        // yaw >= 6_000_000, |dx|+|dy| >= 350_000, held 100 ms, impact z >= 31380.
        let run = |dx: i32, dy: i32, yaw: i32, z: i32, ticks: usize| {
            let mut s = confirmed();
            let d = drive([dx, dy, 0], [0; 3]);
            for i in 1..=ticks {
                if let Some(reason) =
                    check(&mut s, [0; 3], [0; 3], [0, 0, yaw], z, &d, DT, THROTTLE)
                {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(
            run(175_000, 175_000, 6_000_000, 31_380, 120),
            Some((100, CutReason::Crash))
        );
        assert_eq!(run(175_000, 175_000, 6_000_000, 31_380, 99), None);
        assert_eq!(run(175_000, 175_000, 5_999_999, 31_380, 150), None);
        assert_eq!(run(174_999, 175_000, 6_000_000, 31_380, 150), None);
        assert_eq!(run(175_000, 174_999, 6_000_000, 31_380, 150), None);
        assert_eq!(run(175_000, 175_000, 6_000_000, 31_379, 150), None);
        // Delayed impact: 100 ms spin without impact, then z=31380 at tick 101.
        let mut s = confirmed();
        let d = drive([175_000, 175_000, 0], [0; 3]);
        for _ in 0..100 {
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, 6_000_000],
                    31_379,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
        }
        assert_eq!(
            check(
                &mut s,
                [0; 3],
                [0; 3],
                [0, 0, 6_000_000],
                31_380,
                &d,
                DT,
                THROTTLE
            ),
            Some(CutReason::Crash)
        );
    }

    fn confirmed_axis(
        axis: usize,
        first: i32,
        high: i32,
        tilt: i32,
        mag: i32,
        ticks: usize,
    ) -> Option<(usize, CutReason)> {
        let mut s = confirmed();
        let mut d_axes = [0; 3];
        let mut gyro = [0; 3];
        let mut angles = [0; 3];
        d_axes[axis] = mag;
        angles[axis] = tilt;
        let d = drive(d_axes, [0; 3]);
        gyro[axis] = -first;
        assert_eq!(
            check(&mut s, [0; 3], angles, gyro, LEVEL, &d, DT, THROTTLE),
            None,
            "setup tick"
        );
        gyro[axis] = -high;
        for i in 1..=ticks {
            if let Some(reason) = check(&mut s, [0; 3], angles, gyro, LEVEL, &d, DT, THROTTLE) {
                return Some((i, reason));
            }
        }
        None
    }

    #[test]
    fn flight_tumble_thresholds_and_hold_are_pinned() {
        // tilt >= 1_000_000, mag >= 200_000, r >= 5_000_000,
        // gain >= 1_500_000, held 100 ms. tilt=1.0 also keeps flip (<1.25) off.
        let base = |axis, first, high, tilt, mag, ticks| {
            confirmed_axis(axis, first, high, tilt, mag, ticks)
        };
        assert_eq!(
            base(0, 3_500_000, 5_000_000, 1_000_000, 200_000, 120),
            Some((100, CutReason::Crash))
        );
        assert_eq!(base(0, 3_500_000, 5_000_000, 1_000_000, 200_000, 99), None);
        assert_eq!(
            base(1, 3_500_000, 5_000_000, 1_000_000, 200_000, 120),
            Some((100, CutReason::Crash))
        );
        assert_eq!(base(0, 3_500_000, 5_000_000, 999_999, 200_000, 150), None);
        assert_eq!(base(0, 3_500_000, 5_000_000, 1_000_000, 199_999, 150), None);
        assert_eq!(
            base(0, 2_000_000, 5_000_000, 1_000_000, 200_000, 150),
            Some((100, CutReason::Crash))
        );
        assert_eq!(base(0, 2_000_000, 4_999_999, 1_000_000, 200_000, 150), None);
        assert_eq!(base(0, 3_500_001, 5_000_000, 1_000_000, 200_000, 150), None);
    }

    #[test]
    fn flight_flip_thresholds_and_hold_are_pinned() {
        // tilt >= 1_250_000 and any axis strong>=200_000, r>=2_500_000,
        // gain>=1_000_000, held 100 ms.
        let base = |axis, first, high, tilt, mag, ticks| {
            confirmed_axis(axis, first, high, tilt, mag, ticks)
        };
        assert_eq!(
            base(0, 2_000_000, 3_000_000, 1_250_000, 200_000, 120),
            Some((100, CutReason::Crash))
        );
        assert_eq!(base(0, 2_000_000, 3_000_000, 1_250_000, 200_000, 99), None);
        assert_eq!(
            base(1, 2_000_000, 3_000_000, 1_250_000, 200_000, 120),
            Some((100, CutReason::Crash))
        );
        assert_eq!(base(0, 2_000_000, 3_000_000, 1_249_999, 200_000, 150), None);
        assert_eq!(base(0, 2_000_000, 3_000_000, 1_250_000, 199_999, 150), None);
        assert_eq!(
            base(0, 1_000_000, 2_500_000, 1_250_000, 200_000, 120),
            Some((100, CutReason::Crash))
        );
        assert_eq!(base(0, 1_000_000, 2_499_999, 1_250_000, 200_000, 150), None);
        assert_eq!(base(0, 2_000_001, 3_000_000, 1_250_000, 200_000, 150), None);
    }

    #[test]
    fn yaw_tumble_thresholds_hold_and_99_percent_are_pinned() {
        // drive z >= 250_000, r >= 6_000_000, gain >= 1_500_000, spinning 80 ms.
        let run = |first: i32, high: i32, drop: Option<i32>, mag: i32, ticks: usize| {
            let mut s = confirmed();
            let mut d = drive([0, 0, mag], [0; 3]);
            d.motors = [0; 4];
            // Seed the minimum rate without starting the detector.
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, -first],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
            for i in 1..=ticks {
                let r = if i == 1 { high } else { drop.unwrap_or(high) };
                if let Some(reason) =
                    check(&mut s, [0; 3], [0; 3], [0, 0, -r], LEVEL, &d, DT, THROTTLE)
                {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(
            run(4_500_000, 6_000_000, None, 250_000, 100),
            Some((80, CutReason::Crash))
        );
        assert_eq!(run(4_500_000, 6_000_000, None, 250_000, 79), None);
        assert_eq!(run(4_000_000, 5_999_999, None, 250_000, 150), None);
        assert_eq!(run(4_500_001, 6_000_000, None, 250_000, 150), None);
        assert_eq!(run(4_500_000, 6_000_000, None, 249_999, 150), None);

        // yaw spinning 99 %: peak 7.0 rad/s, drop to 6.93 exactly at 80 ms.
        assert_eq!(
            run(1_000_000, 7_000_000, Some(6_930_000), 250_000, 100),
            Some((80, CutReason::Crash))
        );
        assert_eq!(
            run(1_000_000, 7_000_000, Some(6_929_999), 250_000, 159),
            None
        );
        assert_eq!(
            run(1_000_000, 7_000_000, Some(6_929_999), 250_000, 160),
            Some((160, CutReason::Crash))
        );
    }

    #[test]
    fn blocked_confirmed_and_unconfirmed_thresholds_and_hold_are_pinned() {
        let run = |confirmed_state: bool,
                   throttle: u32,
                   mag: i32,
                   err: i32,
                   gyro_x: i32,
                   ticks: usize| {
            let mut s = if confirmed_state {
                confirmed()
            } else {
                fresh(LEVEL)
            };
            let d = drive([mag, 0, 0], [err, 0, 0]);
            for i in 1..=ticks {
                if let Some(reason) = check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [gyro_x, 0, 0],
                    LEVEL,
                    &d,
                    DT,
                    throttle,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        // Unconfirmed: throttle>350000, mag>=120000, error>=1_000_000,
        // |gyro|<=350000, held 580 ms.
        assert_eq!(
            run(false, 350_001, 120_000, 1_000_000, 0, 600),
            Some((580, CutReason::Blocked))
        );
        assert_eq!(run(false, 350_001, 120_000, 1_000_000, 0, 579), None);
        assert_eq!(run(false, 350_000, 120_000, 1_000_000, 0, 650), None);
        assert_eq!(run(false, 350_001, 119_999, 1_000_000, 0, 650), None);
        assert_eq!(run(false, 350_001, 120_000, 999_999, 0, 650), None);
        assert_eq!(
            run(false, 350_001, 120_000, 1_000_000, 350_000, 600),
            Some((580, CutReason::Blocked))
        );
        assert_eq!(run(false, 350_001, 120_000, 1_000_000, 350_001, 650), None);

        // Confirmed: throttle>200000, mag>=240000, error>=2_200_000,
        // |gyro|<=350000, held 580 ms.
        assert_eq!(
            run(true, 200_001, 240_000, 2_200_000, 0, 600),
            Some((580, CutReason::Blocked))
        );
        assert_eq!(run(true, 200_001, 240_000, 2_200_000, 0, 579), None);
        assert_eq!(run(true, 200_000, 240_000, 2_200_000, 0, 650), None);
        assert_eq!(run(true, 200_001, 239_999, 2_200_000, 0, 650), None);
        assert_eq!(run(true, 200_001, 240_000, 2_199_999, 0, 650), None);
        assert_eq!(
            run(true, 200_001, 240_000, 2_200_000, 350_000, 600),
            Some((580, CutReason::Blocked))
        );
        assert_eq!(run(true, 200_001, 240_000, 2_200_000, 350_001, 650), None);
    }

    #[test]
    fn confirmed_spin_cap_and_yaw_tumble_decay_are_pinned() {
        // Spin timer caps at 200_000 us (200 ms). Build for 250 ms, then drop
        // for 51 ms (decay 2 * 51 = 102 ms -> 98 ms < 100 ms): impact must not cut.
        // Drop for 50 ms (decay 100 ms -> 100 ms >= 100 ms): impact must cut.
        let run_cap = |drop_ms: usize| -> Option<CutReason> {
            let mut s = confirmed();
            let d = drive([175_000, 175_000, 0], [0; 3]);
            for _ in 0..250 {
                assert_eq!(
                    check(
                        &mut s,
                        [0; 3],
                        [0; 3],
                        [0, 0, 6_000_000],
                        LEVEL,
                        &d,
                        DT,
                        THROTTLE
                    ),
                    None
                );
            }
            for _ in 0..drop_ms {
                assert_eq!(
                    check(&mut s, [0; 3], [0; 3], [0; 3], LEVEL, &d, DT, THROTTLE),
                    None
                );
            }
            check(
                &mut s,
                [0; 3],
                [0; 3],
                [0, 0, 6_000_000],
                31_380,
                &d,
                DT,
                THROTTLE,
            )
        };
        assert_eq!(run_cap(50), Some(CutReason::Crash));
        assert_eq!(run_cap(51), None);

        // Confirmed yaw tumble timer decays by 2 * dt when condition drops.
        let mut s = confirmed();
        let d = drive([0, 0, 250_000], [0; 3]);
        // Seed min = 1.0 rad/s.
        assert_eq!(
            check(
                &mut s,
                [0; 3],
                [0; 3],
                [0, 0, -1_000_000],
                LEVEL,
                &d,
                DT,
                THROTTLE
            ),
            None
        );
        // Build 60 ms.
        for _ in 0..60 {
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, -6_000_000],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
        }
        // Drop for 10 ms -> 60 - 20 = 40 ms remaining (rate stays above 1.0 to keep min).
        for _ in 0..10 {
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, -2_000_000],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
        }
        // Exact 40 ms more reaches 80 ms and cuts on tick 40 (not 39).
        for i in 1..=40 {
            let cut = check(
                &mut s,
                [0; 3],
                [0; 3],
                [0, 0, -6_000_000],
                LEVEL,
                &d,
                DT,
                THROTTLE,
            );
            assert_eq!(
                cut,
                (i == 40).then_some(CutReason::Crash),
                "yaw decay tick {i}"
            );
        }
    }

    #[test]
    fn takeoff_roll_runaway_and_spiral_thresholds_are_pinned() {
        // Takeoff roll runaway: throttle > 120_000, tilt >= 160_000,
        // gain >= 1_200_000, r * 2 >= 3 * min, speed * 10 >= peak * 9, hold 55 ms.
        let rp = |throttle: u32, tilt: i32, first: i32, rate: i32, ticks: usize| {
            let mut s = fresh(LEVEL);
            let d = drive([80_000, 0, 0], [0; 3]);
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [-tilt, 0, 0],
                    [-first, 0, 0],
                    LEVEL,
                    &d,
                    DT,
                    throttle
                ),
                None
            );
            for i in 1..=ticks {
                if let Some(reason) = check(
                    &mut s,
                    [0; 3],
                    [-tilt, 0, 0],
                    [-rate, 0, 0],
                    LEVEL,
                    &d,
                    DT,
                    throttle,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(
            rp(120_001, 160_000, 1_000_000, 2_200_000, 60),
            Some((55, CutReason::WildTakeoff))
        );
        assert_eq!(rp(120_001, 160_000, 1_000_000, 2_200_000, 54), None);
        assert_eq!(rp(120_000, 160_000, 1_000_000, 2_200_000, 80), None);
        assert_eq!(rp(120_001, 159_999, 1_000_000, 2_200_000, 80), None);
        // Gain boundary: min 1.0, rate 2.199999 gives gain 1_199_999 < 1_200_000.
        assert_eq!(rp(120_001, 160_000, 1_000_000, 2_199_999, 80), None);
        // Relative growth r * 2 >= 3 * min: min 3.0, rate 4.5 exact cuts; 4.499999 does not.
        assert_eq!(
            rp(120_001, 160_000, 3_000_000, 4_500_000, 60),
            Some((55, CutReason::WildTakeoff))
        );
        assert_eq!(rp(120_001, 160_000, 3_000_000, 4_499_999, 80), None);

        // Diverging check: speed * 10 >= peak * 9. Peak = 4.0^2 = 16_000_000,
        // 90% is 14_400_000 (sqrt = 3.794_733 -> 3_794_734^2/1e6 = 14_400_006, 3_794_733^2/1e6 = 14_399_998).
        let peak_check = |dropped_rate: i32| -> Option<CutReason> {
            let mut s = fresh(LEVEL);
            let d = drive([80_000, 0, 0], [0; 3]);
            // Tick 0: seed min = 1.0.
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [-200_000, 0, 0],
                    [-1_000_000, 0, 0],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
            // Tick 1: spike to 4.0 (sets peak = 16_000_000, starts runaway = 1 ms).
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [-200_000, 0, 0],
                    [-4_000_000, 0, 0],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
            // Hold 54 more ms at dropped_rate: peak stays frozen at 16_000_000 while held < 55 ms.
            let mut last = None;
            for _ in 0..54 {
                last = check(
                    &mut s,
                    [0; 3],
                    [-200_000, 0, 0],
                    [-dropped_rate, 0, 0],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE,
                );
            }
            last
        };
        assert_eq!(peak_check(3_794_734), Some(CutReason::WildTakeoff));
        assert_eq!(peak_check(3_794_733), None);

        // Spiral runaway: speed * 4 >= 9 * min and hold 55 ms.
        // Choose min speed = 4_000_000 (g = [2.0, 0]), then speed = 9_000_000 (g = [3.0, 0]) -> 9*4 == 4*9, gain 5_000_000 >= 4_000_000.
        // Use symmetric axes g = [g0, g0] with d = [300_000, 300_000] so -dot(d) >= 250e9.
        let spiral = |min_g: i32, high_g: i32, ticks: usize| -> Option<(usize, CutReason)> {
            let mut s = fresh(LEVEL);
            // Tick 0: seed spiral_min with non-opposing? No, keep -dot(d) >= 250e9 and dot(angles)>dot(target).
            // Use small tilt [-200_000, -200_000] and target [-200_000, -200_000]? Need dot(angles) > dot(target) -> angles=[-200_000,-200_000], target=[0,0], gyro=[-g,-g] -> dot(angles)=+400e9 > 0.
            // To avoid single-axis roll/pitch runaway firing at 55 ms, keep per-axis rate < 1.8 rad/s? Wait: 1.7^2*2 = 5.78M, 4/9 * 5.78M = 2.57M, gain = 3.21M < 4M.
            // Instead make target = [-100_000, -100_000] and angles = [-200_000, -200_000], and set drive = [70_000, 70_000] (below 80_000 single-axis threshold!)?
            // Check -dot(d) = 2 * 70_000 * g >= 250_000_000_000 => g >= 1_785_715.
            // At g_min = 2_000_000 (speed = 8_000_000), g_high = 3_000_000 (speed = 18_000_000): 18*4 == 9*8, gain = 10M >= 4M, -dot(d) = 2*70_000*2_000_000 = 280e9 >= 250e9!
            let d = drive([70_000, 70_000, 0], [0; 3]);
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [-200_000, -200_000, 0],
                    [-min_g, -min_g, 0],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
            for i in 1..=ticks {
                if let Some(reason) = check(
                    &mut s,
                    [0; 3],
                    [-200_000, -200_000, 0],
                    [-high_g, -high_g, 0],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE,
                ) {
                    return Some((i, reason));
                }
            }
            None
        };
        assert_eq!(
            spiral(2_000_000, 3_000_000, 60),
            Some((55, CutReason::WildTakeoff))
        );
        assert_eq!(spiral(2_000_000, 3_000_000, 54), None);
        assert_eq!(spiral(2_000_000, 2_999_999, 80), None);

        // Takeoff yaw runaway decay 2 * dt when condition drops.
        let mut s = fresh(LEVEL);
        let d = drive([0, 0, 60_000], [0; 3]);
        assert_eq!(
            check(
                &mut s,
                [0; 3],
                [0; 3],
                [0, 0, -500_000],
                LEVEL,
                &d,
                DT,
                THROTTLE
            ),
            None
        );
        for _ in 0..40 {
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, -2_000_000],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
        }
        for _ in 0..10 {
            assert_eq!(
                check(
                    &mut s,
                    [0; 3],
                    [0; 3],
                    [0, 0, -600_000],
                    LEVEL,
                    &d,
                    DT,
                    THROTTLE
                ),
                None
            );
        }
        // 40 - 2*10 = 20 ms left; exact 40 ms more reaches 60 ms.
        for i in 1..=40 {
            let cut = check(
                &mut s,
                [0; 3],
                [0; 3],
                [0, 0, -2_000_000],
                LEVEL,
                &d,
                DT,
                THROTTLE,
            );
            assert_eq!(
                cut,
                (i == 40).then_some(CutReason::WildTakeoff),
                "yaw runaway decay tick {i}"
            );
        }
    }
}

mod crate_limits {
    use fixed::{Command, Kernel, Mode, Sample, Settings};

    #[test]
    fn start_tilt_limit_is_pinned() {
        // small(): |x| <= 400_000 && |y| <= 400_000 urad (0.4 rad).
        let try_arm = |tilt_rad: f64| -> Mode {
            let mut k = Kernel::new(&Settings::default());
            let ay = (-1962.0 * tilt_rad.sin()).round() as i16;
            let az = (1962.0 * tilt_rad.cos()).round() as i16;
            let mut t = 0u64;
            for i in 0..2000 {
                t += 1000;
                let s = Sample {
                    time_us: t,
                    imu_us: t,
                    gyro: [(i % 2) as i16, 0, 0],
                    accel: [0, ay, az],
                    gyro_valid: true,
                    accel_valid: true,
                    battery_mv: Some(12_000),
                };
                let off = Command {
                    age_us: 0,
                    enabled: false,
                    axes: [0; 3],
                    throttle: 0,
                };
                let _ = k.step(&s, Some(off));
            }
            t += 1000;
            let s = Sample {
                time_us: t,
                imu_us: t,
                gyro: [2, 0, 0],
                accel: [0, ay, az],
                gyro_valid: true,
                accel_valid: true,
                battery_mv: Some(12_000),
            };
            let arm = Command {
                age_us: 0,
                enabled: true,
                axes: [0; 3],
                throttle: 0,
            };
            k.step(&s, Some(arm)).mode
        };
        assert_eq!(try_arm(0.39), Mode::Pilot);
        assert_eq!(try_arm(0.41), Mode::Idle);
    }

    #[test]
    fn power_descent_landing_and_battery_limits_are_pinned() {
        use super::power::{Battery, Descent, Fault};
        // Battery valid range: 5000..=14000 mV.
        let mut b = Battery::default();
        b.step(Some(5000), 1000, true, 0);
        assert_eq!(b.fault, Fault::None);
        b.step(Some(4999), 1000, true, 0);
        assert_eq!(b.fault, Fault::Absurd);

        let mut b2 = Battery::default();
        b2.step(Some(14000), 1000, true, 0);
        assert_eq!(b2.fault, Fault::None);
        b2.step(Some(14001), 1000, true, 0);
        assert_eq!(b2.fault, Fault::Absurd);

        // Descent landing: age >= 2_600_000 and |force - 9_810_000| < 500_000
        // accumulates supported; cuts when age >= 3_000_000 && supported >= 300_000.
        let base = 250_000;
        let run_land = |z_counts: i32, start_age: u32, windows: u32| -> Option<i32> {
            let mut d = Descent::default();
            let mut last = None;
            for i in 0..windows {
                let age = start_age + i * 50_000;
                last = d.step([0, 0, z_counts], 50_000, age, base);
            }
            last
        };
        assert!(run_land(1962, 2_750_000, 5).is_some());
        assert_eq!(run_land(1962, 2_750_000, 6), None);
        // 1962 + 100 counts = 2062 -> 10_310_000 -> |force - 9_810_000| == 500_000 (not < 500_000).
        assert!(run_land(2062, 2_750_000, 6).is_some());
        assert_eq!(run_land(2061, 2_750_000, 6), None);
    }
}

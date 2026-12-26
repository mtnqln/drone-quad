//! Backtest safety tests for findings F7, F18 and F19 of build/holes.md (crate fixed).
//!
//! F7: most WildTakeoff/Blocked detector branches of src/safety.rs had no test.
//! F18: the can_arm accel threshold (-2.0 m/s^2, -400 counts) had no boundary test.
//! F19: the stale-IMU age limit (2500 us) was never tested with a frozen imu_us and
//! an unchanged gyro, which lib.rs allows. Each scenario drives the public Kernel (or
//! the Fast/Slow split) so that only the named branch can produce the observed cut
//! (reason and time), and says why in a comment. Thresholds come from src/safety.rs
//! and src/lib.rs; cut times were measured on this main.
//!
//! Units: gyro 1024 counts per rad/s, accel 200 counts per m/s^2, axes in mrad and
//! mrad/s, throttle 0..=2000 (x500 = millionths). Safety works in millionths.

use fixed::{Command, CutReason, Kernel, Mode, Sample, Settings};

fn cmd(throttle: u16, axes: [i16; 3], enabled: bool) -> Option<Command> {
    Some(Command {
        age_us: 0,
        enabled,
        axes,
        throttle,
    })
}

/// Sample with a small dither on gyro roll so the 50 ms frozen-gyro guard never
/// fires (same trick as tests/reference.rs). Not used for the stale-IMU tests,
/// which need an identical gyro.
fn sample(t: u64, gyro: [i16; 3], accel: [i16; 3]) -> Sample {
    let d = (t % 7) as i16 - 3;
    Sample {
        time_us: t,
        imu_us: t,
        gyro: [gyro[0] + d, gyro[1], gyro[2]],
        accel,
        gyro_valid: true,
        accel_valid: true,
        battery_mv: None,
    }
}

/// Level gravity and a 0.2 rad roll gravity (200 counts per m/s^2).
const LEVEL: [i16; 3] = [0, 0, 1962];
const TILT: [i16; 3] = [0, 390, 1922];

fn kernel(hz: u32) -> Kernel {
    Kernel::new(&Settings {
        hz,
        ..Default::default()
    })
}

/// Idle for 2 s with a 0.2 rad roll gravity and the switch off, so the observer
/// rest correction tilts the estimated angles to ~0.2 rad (time constant 0.5 s).
/// Returns the next free timestamp.
fn pretilt(k: &mut Kernel, hz: u32, t: &mut u64) {
    let dt = 1_000_000 / u64::from(hz);
    for _ in 0..(2_000_000 / dt) {
        *t += dt;
        let out = k.step(&sample(*t, [0; 3], TILT), cmd(0, [0; 3], false));
        assert_eq!(out.mode, Mode::Idle, "hz={hz} pre-tilt must stay idle");
    }
    *t += dt;
}

/// Arm at low throttle, then run one scenario. Returns the cut time in µs since
/// arming and the reason, or None if no cut within `max_us`.
fn run(
    hz: u32,
    pre_tilt: bool,
    accel: [i16; 3],
    throttle: u16,
    axes: impl Fn(u64) -> [i16; 3],
    gyro: impl Fn(u64) -> [i16; 3],
    max_us: u64,
) -> Option<(u64, CutReason)> {
    let dt = 1_000_000 / u64::from(hz);
    let mut k = kernel(hz);
    let mut t = 0u64;
    if pre_tilt {
        pretilt(&mut k, hz, &mut t);
    }
    let arm = k.step(&sample(t, [0; 3], accel), cmd(40, [0; 3], true));
    assert_eq!(arm.mode, Mode::Pilot, "hz={hz} arming must succeed");
    let start = t;
    while t - start < max_us {
        t += dt;
        let s = t - start;
        let out = k.step(&sample(t, gyro(s), accel), cmd(throttle, axes(s), true));
        if out.mode == Mode::Stop {
            assert_eq!(out.motors, [0; 4], "hz={hz} cut motors must be zero");
            return Some((s, out.reason.expect("hz={hz} cut reason")));
        }
    }
    None
}

/// Arm, fly calm for 2 s at throttle 0.4 (this confirms the takeoff after 1.5 s of
/// healthy flight), then run a scenario at the given throttle. `impact` is an accel
/// reading applied in [150, 160) ms after the scenario start.
fn run_confirmed(
    hz: u32,
    gyro: [i16; 3],
    throttle: u16,
    impact: Option<[i16; 3]>,
    max_us: u64,
) -> Option<(u64, CutReason)> {
    let dt = 1_000_000 / u64::from(hz);
    let mut k = kernel(hz);
    let mut t = 0u64;
    let arm = k.step(&sample(t, [0; 3], LEVEL), cmd(40, [0; 3], true));
    assert_eq!(arm.mode, Mode::Pilot, "hz={hz} arming must succeed");
    for _ in 0..(2_000_000 / dt) {
        t += dt;
        let out = k.step(&sample(t, [0; 3], LEVEL), cmd(800, [0; 3], true));
        assert_eq!(out.mode, Mode::Pilot, "hz={hz} calm flight must not cut");
    }
    let start = t;
    while t - start < max_us {
        t += dt;
        let s = t - start;
        let accel = match impact {
            Some(a) if (150_000..160_000).contains(&s) => a,
            _ => LEVEL,
        };
        let out = k.step(&sample(t, gyro, accel), cmd(throttle, [0; 3], true));
        if out.mode == Mode::Stop {
            assert_eq!(out.motors, [0; 4], "hz={hz} cut motors must be zero");
            return Some((s, out.reason.expect("hz={hz} cut reason")));
        }
    }
    None
}

/// F7 pre-confirmation yaw spin (safety.rs: throttle > 0.12, yaw >= 7.0 rad/s held
/// 100 ms -> WildTakeoff).
///
/// At throttle 1900 (0.95) the mixer yaw headroom is 50000, below the 60000 yaw drive
/// threshold, so the yaw runaway check never sees an opposing drive and cannot cut
/// first: the cut at ~205 ms can only be this branch. Roll and pitch stay at zero,
/// so the runaway, spiral, diagonal and corner checks are all dead.
#[test]
fn f7_takeoff_yaw_spin_branch() {
    for hz in [400, 1000, 8000] {
        let cut = run(
            hz,
            false,
            LEVEL,
            1900,
            |_| [0; 3],
            |_| [0, 0, 8192],
            600_000,
        );
        let (t, reason) = cut.unwrap_or_else(|| panic!("hz={hz} an 8 rad/s yaw spin must cut"));
        assert_eq!(reason, CutReason::WildTakeoff, "hz={hz}");
        // Measured 205 ms at every rate. A removed hold cuts at ~10 ms, a removed
        // branch or a threshold above 8 rad/s never cuts.
        assert!((150_000..=400_000).contains(&t), "hz={hz} cut at {t} us");
    }
}

/// F7 spin boundary: the threshold is 7.0 rad/s (7168 counts). 7066 counts (6.9) held
/// for 600 ms must not cut, 7219 counts (7.05) must cut.
#[test]
fn f7_spin_rate_boundary() {
    for hz in [400, 1000, 8000] {
        let below = run(
            hz,
            false,
            LEVEL,
            1900,
            |_| [0; 3],
            |_| [0, 0, 7066],
            600_000,
        );
        assert!(below.is_none(), "hz={hz} 6.9 rad/s must not cut: {below:?}");
        let above = run(
            hz,
            false,
            LEVEL,
            1900,
            |_| [0; 3],
            |_| [0, 0, 7219],
            600_000,
        );
        let (t, reason) = above.unwrap_or_else(|| panic!("hz={hz} 7.05 rad/s must cut"));
        assert_eq!(reason, CutReason::WildTakeoff, "hz={hz}");
        // Measured 121 ms at 1 kHz. A threshold raised to 7.1 rad/s never cuts here.
        assert!((100_000..=400_000).contains(&t), "hz={hz} cut at {t} us");
    }
}

/// F7 roll/pitch runaway (safety.rs: r >= 1.8 rad/s, gain >= 1.2 rad/s, r*2 >= 3*min,
/// diverging, held 55 ms -> WildTakeoff).
///
/// The drone starts tilted 0.2 rad (pre-tilt), so diverging (tilt >= 0.16) holds from
/// the start. Gyro roll ramps at 20 rad/s² capped at 2.0 rad/s: below 2.2 rad/s the
/// spiral timer can never start (needs speed >= 4.84e6), the corner needs the pitch
/// axis (dead at zero), the stuck check needs |gyro| <= 0.35 (dead), so the cut at
/// ~147 ms is this branch. A 30 ms knock (< 55 ms) must not cut.
#[test]
fn f7_roll_runaway_branch_and_hold() {
    for hz in [400, 1000, 8000] {
        let held = run(
            hz,
            true,
            TILT,
            900,
            |_| [0; 3],
            |s| [((20.48 * s as f32 * 1e-3) as i16).min(2048), 0, 0],
            400_000,
        );
        let (t, reason) = held.unwrap_or_else(|| panic!("hz={hz} a held roll runaway must cut"));
        assert_eq!(reason, CutReason::WildTakeoff, "hz={hz}");
        // Measured 145-147 ms at every rate. The condition is met at ~93 ms, so a
        // removed 55 ms hold cuts at ~93 ms, outside this window.
        assert!((125_000..=250_000).contains(&t), "hz={hz} cut at {t} us");
        let knock = run(
            hz,
            true,
            TILT,
            900,
            |_| [0; 3],
            |s| {
                [
                    if s < 30_000 {
                        ((102.4 * s as f32 * 1e-3) as i16).min(2048)
                    } else {
                        0
                    },
                    0,
                    0,
                ]
            },
            400_000,
        );
        assert!(
            knock.is_none(),
            "hz={hz} a 30 ms knock must not cut: {knock:?}"
        );
    }
}

/// F7 yaw runaway (safety.rs: r >= 1.2 rad/s, gain >= 0.8, r*2 >= 3*min, spinning
/// 60 ms -> WildTakeoff).
///
/// Pure yaw: gyro yaw ramps at 30 rad/s² capped at 3.0 rad/s, below the 7.0 spin
/// rate, roll and pitch at zero (runaway, spiral, diagonal, corner and stuck all
/// dead), so the cut at ~101 ms is this branch. A 30 ms knock (< 60 ms) must not cut.
#[test]
fn f7_yaw_runaway_branch_and_hold() {
    for hz in [400, 1000, 8000] {
        let held = run(
            hz,
            false,
            LEVEL,
            900,
            |_| [0; 3],
            |s| [0, 0, ((30.72 * s as f32 * 1e-3) as i16).min(3072)],
            400_000,
        );
        let (t, reason) = held.unwrap_or_else(|| panic!("hz={hz} a held yaw runaway must cut"));
        assert_eq!(reason, CutReason::WildTakeoff, "hz={hz}");
        // Measured 100-102 ms at every rate. The condition is met at ~45 ms, so a
        // removed 60 ms hold cuts at ~45 ms, outside this window.
        assert!((85_000..=200_000).contains(&t), "hz={hz} cut at {t} us");
        let knock = run(
            hz,
            false,
            LEVEL,
            900,
            |_| [0; 3],
            |s| {
                [
                    0,
                    0,
                    if s < 30_000 {
                        ((102.4 * s as f32 * 1e-3) as i16).min(3072)
                    } else {
                        0
                    },
                ]
            },
            400_000,
        );
        assert!(
            knock.is_none(),
            "hz={hz} a 30 ms knock must not cut: {knock:?}"
        );
    }
}

/// F7 spiral (safety.rs: -dot(drive, gyro) >= 250e9, dot(angles) > dot(target),
/// speed >= 4.84e6 growing 4e6 and 2.25x over its minimum, diverging, 55 ms).
///
/// Pre-tilted 0.2 rad (diverging from the start). Phase 1 (first 120 ms) commands
/// roll 0.65 rad while the gyro ramps at 15 rad/s²: the drive assists the gyro, so
/// the opposing-rate tracker stays reset and the roll runaway cannot arm. At 120 ms
/// the command drops to zero: the drive opposes, the tracker starts with min ~= 1.8
/// rad/s, and dot(angles) > dot(target) turns true. The gyro is capped at 2.9 rad/s:
/// the roll runaway needs gain >= 1.2 rad/s over min, i.e. r >= 3.0 (dead at the cap),
/// while the spiral needs r >= ~2.76 (alive). The cut at ~235 ms is therefore the
/// spiral; the control with the cap at 2.5 rad/s (below the spiral threshold) must
/// not cut. Corner needs both axes (pitch dead), diagonal needs |dy| >= 0.2 (dead),
/// stuck needs |gyro| <= 0.35 (dead).
#[test]
fn f7_spiral_branch() {
    for hz in [400, 1000, 8000] {
        let axes = |s: u64| if s < 120_000 { [650, 0, 0] } else { [0; 3] };
        let gyro = |s: u64| [((15.36 * s as f32 * 1e-3) as i16).min(2967), 0, 0];
        let cut = run(hz, true, TILT, 900, axes, gyro, 600_000);
        let (t, reason) = cut.unwrap_or_else(|| panic!("hz={hz} the spiral must cut"));
        assert_eq!(reason, CutReason::WildTakeoff, "hz={hz}");
        // Measured 232-235 ms at every rate.
        assert!((200_000..=300_000).contains(&t), "hz={hz} cut at {t} us");
        let control = run(
            hz,
            true,
            TILT,
            900,
            axes,
            |s| [((15.36 * s as f32 * 1e-3) as i16).min(2560), 0, 0],
            600_000,
        );
        assert!(
            control.is_none(),
            "hz={hz} below the spiral threshold must not cut: {control:?}"
        );
    }
}

/// F7 diagonal (safety.rs: throttle > 0.35, |dx| and |dy| >= 0.2, both rates opposing,
/// tilt >= 0.16 rad, held 200 ms -> Blocked).
///
/// Target roll+pitch 0.65 rad, drone held at -0.5 rad/s on both axes. The corner
/// needs |target| <= 0.04 (dead), the stuck check needs |gyro| <= 0.35 (dead at 0.5),
/// so the Blocked cut at ~518 ms is this branch. The 200 ms hold starts when the
/// integrated tilt reaches 0.16 rad (~318 ms).
#[test]
fn f7_diagonal_branch() {
    for hz in [400, 1000, 8000] {
        let cut = run(
            hz,
            false,
            LEVEL,
            1000,
            |_| [650, 650, 0],
            |_| [-512, -512, 0],
            900_000,
        );
        let (t, reason) = cut.unwrap_or_else(|| panic!("hz={hz} a held diagonal must cut"));
        assert_eq!(reason, CutReason::Blocked, "hz={hz}");
        // Measured 517-519 ms at every rate. A removed hold cuts at ~318 ms.
        assert!((450_000..=700_000).contains(&t), "hz={hz} cut at {t} us");
    }
}

/// F7 dead corner (safety.rs: throttle > 0.35, both opposing rates in [0.35, 3.0],
/// |target| <= 0.04, angle and gyro same sign on both axes, 70 ms -> Blocked).
///
/// Neutral sticks, +0.5 rad/s on roll and pitch. The diagonal needs tilt >= 0.16
/// (0.07 rad at cut time, dead) and the stuck check needs |gyro| <= 0.35 (dead), so
/// the Blocked cut at ~143 ms is this branch.
#[test]
fn f7_dead_corner_branch() {
    for hz in [400, 1000, 8000] {
        let cut = run(
            hz,
            false,
            LEVEL,
            1000,
            |_| [0; 3],
            |_| [512, 512, 0],
            900_000,
        );
        let (t, reason) = cut.unwrap_or_else(|| panic!("hz={hz} a dead corner must cut"));
        assert_eq!(reason, CutReason::Blocked, "hz={hz}");
        // Measured 142-147 ms at every rate. A removed hold cuts at ~20 ms.
        assert!((100_000..=300_000).contains(&t), "hz={hz} cut at {t} us");
    }
}

/// F7 confirmed spin+impact (safety.rs: yaw >= 6.0 rad/s with |dx| + |dy| >= 0.35
/// held 100 ms, then accel z >= 31380 counts (156.9 m/s^2) -> Crash).
///
/// After 2 s of calm flight the takeoff is confirmed. At throttle 1900 the mixer
/// leaves no yaw headroom, so the confirmed yaw tumble (needs |dz| >= 0.25) is dead,
/// and the roll tumble needs tilt >= 1.0 rad (0.75 rad at cut time, dead): the Crash
/// inside the impact window can only be this branch. Without the impact the same spin
/// must not cut within 150 ms.
#[test]
fn f7_confirmed_spin_needs_impact() {
    for hz in [400, 1000, 8000] {
        let cut = run_confirmed(hz, [5120, 0, 8192], 1900, Some([0, 0, 32000]), 400_000);
        let (t, reason) = cut.unwrap_or_else(|| panic!("hz={hz} spin plus impact must cut"));
        assert_eq!(reason, CutReason::Crash, "hz={hz}");
        // Measured 150-152 ms (impact window starts at 150 ms). Without the accel
        // rail condition the cut would come at ~105 ms, before the window.
        assert!((150_000..=170_000).contains(&t), "hz={hz} cut at {t} us");
        let calm = run_confirmed(hz, [5120, 0, 8192], 1900, None, 150_000);
        assert!(
            calm.is_none(),
            "hz={hz} spin without impact must not cut: {calm:?}"
        );
    }
}

/// F7 confirmed flip (safety.rs: tilt >= 1.25 rad with |d| >= 0.2, r >= 2.5 rad/s and
/// gain >= 1.0 on roll or pitch, held 100 ms -> Crash).
///
/// Confirmed flight, then a constant 3.0 rad/s roll at throttle 0.45. The roll tumble
/// needs r >= 5.0 rad/s (dead at 3.0), the spin+impact and yaw tumble need yaw (dead
/// at zero), the stuck check needs |gyro| <= 0.35 (dead), so the Crash at ~520 ms
/// (tilt reaches 1.25 rad at ~417 ms, then the 100 ms hold) is the flip branch.
#[test]
fn f7_confirmed_flip_branch() {
    for hz in [400, 1000, 8000] {
        let cut = run_confirmed(hz, [3072, 0, 0], 900, None, 900_000);
        let (t, reason) = cut.unwrap_or_else(|| panic!("hz={hz} a sustained flip must cut"));
        assert_eq!(reason, CutReason::Crash, "hz={hz}");
        // Measured 520-521 ms at every rate. A removed hold cuts at ~417 ms.
        assert!((450_000..=600_000).contains(&t), "hz={hz} cut at {t} us");
    }
}

/// F18: can_arm refuses when the filtered accel z is below -2.0 m/s^2
/// (safety.rs: z * 5000 >= -2_000_000, z in counts of 200 per m/s^2).
///
/// Fresh kernel, switch on at low throttle (100 = 0.05), level attitude, so only
/// can_arm can refuse. -401 counts (-2.005 m/s^2) must refuse, -400 counts (-2.0
/// exactly) must arm: the boundary is exact. -500 and +1962 (1 g) pin the sides.
#[test]
fn f18_can_arm_accel_boundary() {
    for (z, armed) in [(-500, false), (-401, false), (-400, true), (1962, true)] {
        let mut k = kernel(1000);
        for i in 0..30u64 {
            let out = k.step(&sample(i * 1000, [0; 3], [0, 0, z]), cmd(100, [0; 3], true));
            assert_eq!(out.armed, armed, "z={z} tick {i} mode {:?}", out.mode);
            assert_eq!(out.mode == Mode::Pilot, armed, "z={z} tick {i}");
            if !armed {
                assert_eq!(out.motors, [0; 4], "z={z} tick {i} refused motors");
            }
        }
    }
}

/// F19: a sample older than 2500 us is invalid (lib.rs: time_us - imu_us > 2500),
/// which latches Stop. A frozen imu_us with an identical gyro and accel is allowed,
/// so the age limit is the only thing that can stop the kernel here.
///
/// Run A freezes imu_us at 0 and steps 125 us (8 kHz): at age 2500 the kernel must
/// still fly, at age 2625 it must be stopped. Run B starts at t=1 so that age 2501
/// is hit exactly: it must stop there. Together they pin the boundary to 2500/2501.
/// The gyro and accel stay identical, so no other rule can fire (the frozen-gyro
/// guard needs 50 ms, far beyond these 2.6 ms).
#[test]
fn f19_stale_imu_age_boundary() {
    let cfg = Settings {
        hz: 8000,
        ..Default::default()
    };
    let frozen_sample = |t: u64| Sample {
        time_us: t,
        imu_us: 0,
        gyro: [0; 3],
        accel: LEVEL,
        gyro_valid: true,
        accel_valid: true,
        battery_mv: None,
    };
    // Run A: ages 0, 125, ..., 2500 (must fly), 2625 (must stop).
    let mut k = Kernel::new(&cfg);
    for i in 0..=21u64 {
        let t = i * 125;
        let throttle = if i == 0 { 40 } else { 900 };
        let out = k.step(&frozen_sample(t), cmd(throttle, [0; 3], true));
        if t == 2500 {
            assert_eq!(out.mode, Mode::Pilot, "age 2500 us must still fly");
            assert_ne!(out.motors, [0; 4], "age 2500 us motors must turn");
        }
        if t == 2625 {
            assert_eq!(out.mode, Mode::Stop, "age 2625 us must stop");
            assert_eq!(out.motors, [0; 4]);
            assert_eq!(out.reason, None, "the age stop is not a safety cut");
        }
    }
    // Run B: first tick at t=1, then +125 us: age 2376 must fly, age 2501 must stop.
    let mut k = Kernel::new(&cfg);
    for i in 0..=20u64 {
        let t = 1 + i * 125;
        let throttle = if i == 0 { 40 } else { 900 };
        let out = k.step(&frozen_sample(t), cmd(throttle, [0; 3], true));
        if t == 2376 {
            assert_eq!(out.mode, Mode::Pilot, "age 2376 us must still fly");
        }
        if t == 2501 {
            assert_eq!(out.mode, Mode::Stop, "age 2501 us must stop");
            assert_eq!(out.motors, [0; 4]);
            assert_eq!(out.reason, None, "the age stop is not a safety cut");
        }
    }
}

/// F19 through the Fast/Slow split (split.rs: now - imu_us > MAX_AGE = 2500 fails the
/// fast path; the slow kernel applies the same 2500 us rule). Fly a few fresh ticks,
/// then freeze imu_us with an identical gyro and accel: at age 2500 the fast path
/// must still output motors and the slow decision must stay Pilot; at age 2625 both
/// must stop.
#[test]
fn f19_stale_imu_age_split_path() {
    let cfg = Settings {
        hz: 8000,
        ..Default::default()
    };
    let (mut fast, mut slow) = Kernel::split(&cfg);
    let mut t = 0u64;
    for i in 0..4u64 {
        let throttle = if i == 0 { 40 } else { 900 };
        let s = sample(t, [0; 3], LEVEL);
        let (_, job) = fast.fast(&s, s.imu_us, cmd(throttle, [0; 3], true));
        let d = slow.slow(job).unwrap();
        assert!(!fast.publish(d), "fresh tick {i} must not stop");
        t += 125;
    }
    let frozen = t;
    for _ in 0..30u64 {
        let s = Sample {
            time_us: t,
            imu_us: frozen,
            gyro: [0; 3],
            accel: LEVEL,
            gyro_valid: true,
            accel_valid: true,
            battery_mv: None,
        };
        let (motors, job) = fast.fast(&s, frozen, cmd(900, [0; 3], true));
        let d = slow.slow(job).unwrap();
        let mode = d.output().mode;
        let reason = d.output().reason;
        let stop = fast.publish(d);
        let age = t - frozen;
        if age == 2500 {
            assert_ne!(motors, [0; 4], "age 2500 us fast motors must turn");
            assert_eq!(mode, Mode::Pilot, "age 2500 us slow mode");
            assert!(!stop, "age 2500 us must not stop the fast path");
        }
        if age == 2625 {
            assert_eq!(motors, [0; 4], "age 2625 us fast motors must stop");
            assert_eq!(mode, Mode::Stop, "age 2625 us slow mode");
            assert_eq!(reason, None, "the age stop is not a safety cut");
            assert!(stop, "age 2625 us must stop the fast path");
        }
        t += 125;
    }
}

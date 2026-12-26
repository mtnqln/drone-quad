//! Backtest safety tests for findings F6 and F16 of build/holes.md (crate controle).
//!
//! F6: the takeoff yaw-spin, diagonal, dead-corner and confirmed spin+impact cut
//! branches of src/safety.rs had no test. F16: the runaway hold times (55 ms roll/
//! pitch, 60 ms yaw) had no lower-bound assertion, so a removed hold would not fail
//! any test. Each scenario below drives the public Vol API so that only the named
//! branch can produce the observed cut (reason and time), and says why in a comment.
//! All thresholds come from src/safety.rs; cut times were measured on this main.

use controle::{
    guard::{Mode, Request},
    safety::CutReason,
    Mesures, Profil, Vol,
};

fn profil(angles: [f32; 3]) -> Profil {
    Profil {
        gaz_descente: 0.25,
        drag: 0.1344,
        angles,
        frequence: 68.,
        bande: None,
    }
}

fn radio(throttle: f32, axes: [f32; 3]) -> Option<Request> {
    Some(Request {
        age_us: 0,
        enabled: true,
        axes,
        throttle,
    })
}

fn sample(t: u64, gyro: [f32; 3], accel: [f32; 3]) -> Mesures {
    // 251 is prime, so this tiny dither changes at every supported rate and never
    // triggers the 50 ms frozen-gyro detector (same trick as tests/safety.rs).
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

/// Level gravity and a 0.2 rad roll gravity (matches Profil angles [0.2, 0, 0]).
const LEVEL: [f32; 3] = [0., 0., 9.81];
const TILT: [f32; 3] = [0., 1.95, 9.61];

/// Arm at low throttle, then run one scenario. Returns the cut time in µs since
/// arming and the cut reason, or None if no cut within `max_us`.
fn run<const F: u32>(
    angles: [f32; 3],
    accel: [f32; 3],
    throttle: f32,
    axes: [f32; 3],
    gyro: impl Fn(u64) -> [f32; 3],
    max_us: u64,
) -> Option<(u64, CutReason)> {
    let dt = 1_000_000 / u64::from(F);
    let mut v = Vol::<F>::initialiser(profil(angles)).unwrap();
    let mut t = 0u64;
    let arm = v.pas(sample(t, [0.; 3], accel), radio(0.02, [0.; 3]), None);
    assert_eq!(arm.mode, Mode::Pilot, "F={F} arming must succeed");
    while t < max_us {
        t += dt;
        let out = v.pas(sample(t, gyro(t), accel), radio(throttle, axes), None);
        if out.mode == Mode::Stop {
            assert_eq!(out.moteurs, [0.; 4], "F={F} cut motors must be zero");
            return Some((t, v.cut_reason().expect("F={F} cut reason")));
        }
    }
    None
}

/// Arm, fly calm for 2 s (this confirms the takeoff after 1.5 s of healthy flight),
/// then run a spin scenario. `impact` is an accel reading applied in [150, 160) ms.
/// Returns the cut time in µs since the spin start and the reason.
fn run_confirmed<const F: u32>(
    gyro: [f32; 3],
    throttle: f32,
    impact: Option<[f32; 3]>,
    max_us: u64,
) -> Option<(u64, CutReason)> {
    let dt = 1_000_000 / u64::from(F);
    let mut v = Vol::<F>::initialiser(profil([0.; 3])).unwrap();
    let mut t = 0u64;
    let arm = v.pas(sample(t, [0.; 3], LEVEL), radio(0.02, [0.; 3]), None);
    assert_eq!(arm.mode, Mode::Pilot, "F={F} arming must succeed");
    for _ in 0..(2_000_000 / dt) {
        t += dt;
        let out = v.pas(sample(t, [0.; 3], LEVEL), radio(0.4, [0.; 3]), None);
        assert_eq!(out.mode, Mode::Pilot, "F={F} calm flight must not cut");
    }
    let start = t;
    while t - start < max_us {
        t += dt;
        let since = t - start;
        let accel = match impact {
            Some(a) if (150_000..160_000).contains(&since) => a,
            _ => LEVEL,
        };
        let out = v.pas(sample(t, gyro, accel), radio(throttle, [0.; 3]), None);
        if out.mode == Mode::Stop {
            assert_eq!(out.moteurs, [0.; 4], "F={F} cut motors must be zero");
            return Some((since, v.cut_reason().expect("F={F} cut reason")));
        }
    }
    None
}

/// F6a: takeoff yaw-spin branch (safety.rs: SPIN_RATE 7.0 rad/s, SPIN_HOLD_US 100 ms).
///
/// At throttle 0.95 the mixer yaw headroom is 0.05, below YAW_DRIVE_MIN 0.06, so the
/// yaw runaway check 3c never sees an opposing drive and cannot cut first: at 0.45 the
/// same gyro cuts at ~121 ms through 3c, here the cut at ~207 ms can only be this branch.
/// Roll and pitch stay at zero, so 3a, the spiral, the diagonal and the corner are dead.
#[test]
fn f6_takeoff_yaw_spin_cut_branch() {
    fn check<const F: u32>() {
        let cut = run::<F>([0.; 3], LEVEL, 0.95, [0.; 3], |_| [0., 0., 8.0], 600_000);
        let (t, reason) = cut.expect("F={F} an 8 rad/s yaw spin must cut");
        assert_eq!(reason, CutReason::WildTakeoff, "F={F}");
        // Measured 207 ms at every rate. A removed hold cuts at ~10 ms, a removed
        // branch never cuts, a SPIN_RATE above 8 never cuts.
        assert!((150_000..=400_000).contains(&t), "F={F} cut at {t} us");
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

/// F6a boundary: SPIN_RATE is 7.0 rad/s. 6.9 held for 600 ms must not cut (at 0.95
/// no other branch can fire either), 7.05 must cut.
#[test]
fn f6_spin_rate_boundary() {
    fn check<const F: u32>() {
        let below = run::<F>([0.; 3], LEVEL, 0.95, [0.; 3], |_| [0., 0., 6.9], 600_000);
        assert!(below.is_none(), "F={F} 6.9 rad/s must not cut: {below:?}");
        let above = run::<F>([0.; 3], LEVEL, 0.95, [0.; 3], |_| [0., 0., 7.05], 600_000);
        let (t, reason) = above.expect("F={F} 7.05 rad/s must cut");
        assert_eq!(reason, CutReason::WildTakeoff, "F={F}");
        // Measured 137 ms at 1 kHz. A SPIN_RATE raised to 7.1 makes this never cut.
        assert!((100_000..=400_000).contains(&t), "F={F} cut at {t} us");
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

/// F6b: diagonal branch (safety.rs: throttle > 0.35, |dx| and |dy| >= 0.20, both
/// axes opposing, tilt >= 0.16 rad, held 200 ms -> Blocked).
///
/// Target roll+pitch 0.65 rad with the drone held at -0.5 rad/s on both axes. The
/// corner branch needs |target| <= 0.04 (dead here), the stuck check needs
/// |gyro| <= 0.35 (dead at 0.5), so the Blocked cut at ~519 ms is this branch.
/// The 200 ms hold starts when the integrated tilt reaches 0.16 rad (~320 ms).
#[test]
fn f6_diagonal_blocked_branch() {
    fn check<const F: u32>() {
        let cut = run::<F>(
            [0.; 3],
            LEVEL,
            0.5,
            [0.65, 0.65, 0.],
            |_| [-0.5, -0.5, 0.],
            900_000,
        );
        let (t, reason) = cut.expect("F={F} a held diagonal must cut");
        assert_eq!(reason, CutReason::Blocked, "F={F}");
        // Measured 519-520 ms at every rate. A removed hold cuts at ~320 ms.
        assert!((450_000..=700_000).contains(&t), "F={F} cut at {t} us");
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

/// F6c: dead-corner branch (safety.rs: throttle > 0.35, both opposing rates in
/// [0.35, 3.0], |target| <= 0.04, angle and gyro same sign on both axes, 70 ms).
///
/// Neutral sticks, +0.5 rad/s on roll and pitch. The diagonal needs tilt >= 0.16
/// (0.07 rad at cut time, dead) and the stuck check needs |gyro| <= 0.35 (dead), so
/// the Blocked cut at ~139 ms is this branch.
#[test]
fn f6_dead_corner_blocked_branch() {
    fn check<const F: u32>() {
        let cut = run::<F>([0.; 3], LEVEL, 0.5, [0.; 3], |_| [0.5, 0.5, 0.], 900_000);
        let (t, reason) = cut.expect("F={F} a dead corner must cut");
        assert_eq!(reason, CutReason::Blocked, "F={F}");
        // Measured 137-140 ms at every rate. A removed hold cuts at ~20 ms.
        assert!((100_000..=300_000).contains(&t), "F={F} cut at {t} us");
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

/// F6d: confirmed-flight spin+impact branch (safety.rs: gyro yaw >= 6.0 with
/// |dx| + |dy| >= 0.35 held 100 ms, then accel z at the 156.9 rail -> Crash).
///
/// After 2 s of calm flight the takeoff is confirmed. At throttle 0.95 the mixer
/// leaves no yaw headroom, so the confirmed yaw tumble (needs |dz| >= 0.25) is dead,
/// and the roll tumble needs tilt >= 1.0 rad (0.75 rad at cut time, dead): the Crash
/// inside the impact window can only be this branch. Without the impact the same spin
/// must not cut within 150 ms (a shock alone never cuts).
#[test]
fn f6_confirmed_spin_needs_impact() {
    fn check<const F: u32>() {
        let cut = run_confirmed::<F>([5.0, 0., 8.0], 0.95, Some([0., 0., 160.]), 400_000);
        let (t, reason) = cut.expect("F={F} spin plus rail impact must cut");
        assert_eq!(reason, CutReason::Crash, "F={F}");
        // Measured 150-152 ms (impact window starts at 150 ms). Without the accel
        // rail condition the cut would come at ~105 ms, before the window.
        assert!((150_000..=170_000).contains(&t), "F={F} cut at {t} us");
        let calm = run_confirmed::<F>([5.0, 0., 8.0], 0.95, None, 150_000);
        assert!(
            calm.is_none(),
            "F={F} spin without impact must not cut: {calm:?}"
        );
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

/// F16 roll/pitch: RP_OPP_HOLD_US is 55 ms (safety.rs check 3a).
///
/// The drone starts tilted 0.2 rad (Profil angles + matching gravity), so the
/// diverging condition (tilt >= 0.16) holds from the start. Gyro roll ramps at
/// 20 rad/s² capped at 2.0 rad/s: below 2.2 rad/s the spiral timer can never start
/// (needs rate² >= 4.84), the corner needs the pitch axis (dead at zero), the stuck
/// check needs |gyro| <= 0.35 (dead), so the WildTakeoff cut at ~147 ms is check 3a.
/// A 30 ms knock (< 55 ms hold) that satisfies the same condition must not cut.
#[test]
fn f16_roll_runaway_hold_time() {
    fn check<const F: u32>() {
        let held = run::<F>(
            [0.2, 0., 0.],
            TILT,
            0.45,
            [0.; 3],
            |t| [(20. * t as f32 * 1e-6).min(2.0), 0., 0.],
            400_000,
        );
        let (t, reason) = held.expect("F={F} a held roll runaway must cut");
        assert_eq!(reason, CutReason::WildTakeoff, "F={F}");
        // Measured 147 ms at every rate. The runaway condition is met at ~93 ms,
        // so a removed 55 ms hold cuts at ~93 ms, outside this window.
        assert!((125_000..=250_000).contains(&t), "F={F} cut at {t} us");
        let knock = run::<F>(
            [0.2, 0., 0.],
            TILT,
            0.45,
            [0.; 3],
            |t| {
                let s = t as f32 * 1e-6;
                [if s < 0.03 { (100. * s).min(2.0) } else { 0. }, 0., 0.]
            },
            400_000,
        );
        assert!(
            knock.is_none(),
            "F={F} a 30 ms knock must not cut: {knock:?}"
        );
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

/// F16 yaw: YAW_OPP_HOLD_US is 60 ms (safety.rs check 3c).
///
/// Pure yaw scenario: gyro yaw ramps at 30 rad/s² capped at 3.0 rad/s, below the
/// 7.0 spin rate, with roll and pitch at zero (3a, spiral, diagonal, corner and the
/// stuck check all dead), so the WildTakeoff cut at ~101 ms is check 3c. A 30 ms
/// knock (< 60 ms hold) must not cut.
#[test]
fn f16_yaw_runaway_hold_time() {
    fn check<const F: u32>() {
        let held = run::<F>(
            [0.; 3],
            LEVEL,
            0.45,
            [0.; 3],
            |t| [0., 0., (30. * t as f32 * 1e-6).min(3.0)],
            400_000,
        );
        let (t, reason) = held.expect("F={F} a held yaw runaway must cut");
        assert_eq!(reason, CutReason::WildTakeoff, "F={F}");
        // Measured 101-102 ms at every rate. The condition is met at ~45 ms, so a
        // removed 60 ms hold cuts at ~45 ms, outside this window.
        assert!((85_000..=200_000).contains(&t), "F={F} cut at {t} us");
        let knock = run::<F>(
            [0.; 3],
            LEVEL,
            0.45,
            [0.; 3],
            |t| {
                let s = t as f32 * 1e-6;
                [0., 0., if s < 0.03 { (100. * s).min(3.0) } else { 0. }]
            },
            400_000,
        );
        assert!(
            knock.is_none(),
            "F={F} a 30 ms knock must not cut: {knock:?}"
        );
    }
    check::<400>();
    check::<1000>();
    check::<8000>();
}

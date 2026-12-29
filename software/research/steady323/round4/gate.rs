//! Shared sensor traces. Each adapter exposes roll integral effort in thrust fractions.

#[derive(Clone, Copy)]
struct Reading {
    throttle: f32,
    z: f32,
    rate: f32,
    fresh: bool,
    pilot: bool,
}

const LEVEL: Reading = Reading {
    throttle: 0.45,
    z: 9.81,
    rate: 0.,
    fresh: true,
    pilot: true,
};
const ORDINARY: f32 = 0.008001;

fn series<C>(
    controller: &mut C,
    dt: u32,
    us: u32,
    waveform: impl Fn(u32) -> Reading,
    mut check: impl FnMut(u32, f32),
) where
    C: Gate,
{
    for i in 0..us / dt {
        check(i * dt, controller.tick(waveform(i * dt), dt));
    }
}

fn ordinary(at: u32, effort: f32) {
    assert!(
        effort <= ORDINARY,
        "extra integral effort {effort:.6} at {at} us"
    );
}

fn restrained<C: Gate>(waveform: impl Fn(u32) -> Reading) {
    for dt in [500, 1000] {
        let mut controller = C::loaded();
        series(&mut controller, dt, 1_400_000, &waveform, ordinary);
    }
}

#[test]
fn separated_excursions_expire() {
    restrained::<UnderTest>(|at| {
        // Confirm a response in the first burst. Later pulses would cross
        // 60 ms while that response is still valid if evidence did not decay.
        let r = lift(at.min(40_000));
        if at < 40_000 || at % 20_000 < 8_000 {
            r
        } else {
            Reading { z: 9.81, ..r }
        }
    });
}

#[test]
fn restrained_constant_bias() {
    restrained::<UnderTest>(|at| Reading { z: 11., ..lift(at) });
}

#[test]
fn biased_pivot_without_thrust_response() {
    restrained::<UnderTest>(|at| Reading {
        throttle: 0.40 + 0.0000005 * at.min(130_000) as f32,
        z: 11.,
        rate: if at % 240_000 < 120_000 { -0.08 } else { 0.08 },
        ..LEVEL
    });
}

#[test]
fn restrained_alternating_vibration() {
    restrained::<UnderTest>(|at| {
        // The slow drift can meet the response check if the controller also
        // counts the low half of each vibration cycle as vertical evidence.
        let r = lift(at.min(130_000));
        let vibration = if at % 2000 < 1000 { 1.2 } else { -1.2 };
        Reading {
            z: r.z + vibration,
            ..r
        }
    });
}

#[test]
fn a_held_timestamp_adds_no_evidence() {
    for dt in [500, 1000] {
        let mut controller = UnderTest::loaded();
        // The fresh prefix confirms a response but falls short of 60 ms.
        // Replaying the last reading as fresh would complete qualification.
        series(
            &mut controller,
            dt,
            150_000,
            |at| Reading {
                fresh: at < 45_000,
                ..lift(at.min(45_000 - dt))
            },
            ordinary,
        );
    }
}

#[test]
fn a_pivot_with_rotation_reversals_is_still_supported() {
    for sign in [-1., 1.] {
        restrained::<UnderTest>(|at| Reading {
            rate: if at % 40_000 < 20_000 { sign } else { -sign } * 0.08,
            ..lift(at.min(130_000))
        });
    }
}

// Climb from support, then keep accelerating as the rotor thrust responds
// to rising throttle and the induced roll is corrected. The gyro sign agrees
// with the loaded roll axis. The other two axes carry no sustained demand.
fn lift(at: u32) -> Reading {
    Reading {
        throttle: 0.32 + (at.min(450_000) as f32 * 0.0000005),
        z: 10.15 + (at.min(450_000) as f32 * 0.000006),
        rate: -0.07 - (at.min(170_000) as f32 * 0.00000015),
        ..LEVEL
    }
}

fn flying<C: Gate>(dt: u32) -> (C, f32) {
    let mut controller = C::loaded();
    let mut last = 0.;
    series(&mut controller, dt, 450_000, lift, |_, e| last = e);
    assert!(
        last > 0.009,
        "positive lateral control had {last:.6} effort"
    );
    (controller, last)
}

#[test]
fn distinct_1khz_samples_can_qualify_at_2khz() {
    let mut controller = UnderTest::loaded();
    let mut last = 0.;
    series(
        &mut controller,
        500,
        450_000,
        |at| Reading {
            fresh: at % 1000 == 0,
            ..lift(at / 1000 * 1000)
        },
        |_, effort| last = effort,
    );
    assert!(
        last > 0.009,
        "ordinary 1 kHz stream cannot qualify: {last:.6}"
    );
}

#[test]
fn held_ticks_are_credited_once_on_the_next_sample() {
    let mut controller = UnderTest::loaded();
    series(
        &mut controller,
        500,
        60_500,
        |at| Reading {
            fresh: at % 1000 == 0,
            ..lift(at / 1000 * 1000)
        },
        |at, effort| {
            if at < 60_000 {
                ordinary(at, effort);
            } else {
                assert!(
                    effort > ORDINARY,
                    "fresh update lost held elapsed time: {effort:.6}"
                );
            }
        },
    );
}

#[test]
fn a_long_hold_clears_qualified_evidence() {
    for dt in [500, 1000] {
        let (mut controller, _) = flying::<UnderTest>(dt);
        let held = Reading {
            fresh: false,
            ..lift(450_000 - dt)
        };
        for elapsed in (dt..=2500).step_by(dt as usize) {
            assert!(controller.tick(held, dt) > ORDINARY);
            assert!(controller.has_extra(), "evidence cleared at {elapsed} us");
        }
        controller.tick(held, dt);
        assert!(!controller.has_extra(), "expired hold retained evidence");
        series(
            &mut controller,
            dt,
            55_000,
            |_| Reading {
                fresh: true,
                ..held
            },
            |at, effort| {
                if at >= 35_000 {
                    ordinary(at, effort);
                }
            },
        );
    }
}

#[test]
fn biased_support_next_to_the_throttle_boundary() {
    for throttle in [0.2195, 0.22, 0.2205] {
        restrained::<UnderTest>(|_| Reading {
            throttle,
            z: 11.,
            rate: -0.08,
            ..LEVEL
        });
    }
}

#[test]
fn inhibition_wins_on_the_triggering_tick_and_after_throttle_rises() {
    for dt in [500, 1000] {
        let mut controller = UnderTest::loaded();
        let unloading = Reading {
            throttle: 0.10,
            z: 4.,
            rate: -0.1125,
            ..LEVEL
        };
        controller.below_inhibit_boundary();
        series(&mut controller, dt, 60_000 - dt, |_| unloading, ordinary);
        assert!(!controller.inhibited());
        controller.reach_lateral_load();
        ordinary(60_000, controller.tick(unloading, dt));
        assert!(
            !controller.has_extra(),
            "authority active on inhibition tick"
        );
        assert!(controller.inhibited());
        series(&mut controller, dt, 450_000, lift, ordinary);
    }
}

#[test]
fn touchdown_with_throttle_held_releases_authority() {
    for dt in [500, 1000] {
        let (mut controller, mut last) = flying::<UnderTest>(dt);
        let throttle = lift(450_000 - dt).throttle;
        series(
            &mut controller,
            dt,
            500_000,
            |at| Reading {
                throttle,
                z: match at {
                    0..=3999 => 30.,
                    4000..=17999 => 4.,
                    _ => 9.81,
                },
                ..LEVEL
            },
            |at, effort| {
                assert!((effort - last).abs() <= 0.001002, "touchdown slew at {at}");
                last = effort;
                if at >= 100_000 {
                    ordinary(at, effort);
                }
            },
        );
        series(
            &mut controller,
            dt,
            350_000,
            |_| Reading {
                throttle,
                z: 11.,
                ..LEVEL
            },
            ordinary,
        );
    }
}

#[test]
fn radio_loss_releases_trim_even_with_continued_motion() {
    for dt in [500, 1000] {
        let (mut controller, mut last) = flying::<UnderTest>(dt);
        series(
            &mut controller,
            dt,
            450_000,
            |at| Reading {
                pilot: false,
                ..lift(at)
            },
            |at, effort| {
                assert!((effort - last).abs() <= 0.001002, "descent slew at {at}");
                last = effort;
                if at >= 35_000 {
                    ordinary(at, effort);
                }
            },
        );
        series(&mut controller, dt, 100_000, |_| LEVEL, ordinary);
    }
}

#[test]
fn reset_and_idle_discard_previous_evidence() {
    for dt in [500, 1000] {
        let (mut controller, _) = flying::<UnderTest>(dt);
        Gate::reset(&mut controller);
        series(&mut controller, dt, 400_000, |_| LEVEL, ordinary);
        let (mut controller, _) = flying::<UnderTest>(dt);
        let idle = Reading {
            throttle: 0.079,
            ..LEVEL
        };
        series(&mut controller, dt, 40_000, |_| idle, |_, _| {});
        series(&mut controller, dt, 400_000, |_| LEVEL, ordinary);
    }
}

trait Gate: Sized {
    fn loaded() -> Self;
    fn tick(&mut self, r: Reading, dt: u32) -> f32;
    fn below_inhibit_boundary(&mut self);
    fn reach_lateral_load(&mut self);
    fn has_extra(&self) -> bool;
    fn inhibited(&self) -> bool;
    fn reset(&mut self);
}

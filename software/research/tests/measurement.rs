#![cfg(feature = "shadow")]

use research::{
    lostprop::flight::Reading,
    shadow,
    takeoff::{fly, Brain, Change, Pins},
};
use simu::{
    controleur::{Consigne, Controleur, Mesures},
    params_generes::TOUS,
};

#[test]
fn confirmation_before_a_cut_is_not_erased_by_idle() {
    for int in [false, true] {
        let mut pins = Pins::new(TOUS[0], int);
        for k in 0..5000 {
            let time = k * 500;
            let m = Mesures {
                temps_us: time,
                imu_us: time,
                gyro: [0., 0., (k % 2) as f64 * 0.002],
                accel: [0., 0., if k < 4000 { 9.8 } else { -9.8 }],
                regime: None,
                aide_demandee: false,
            };
            pins.pas(
                &m,
                Some(Consigne {
                    age_us: 0,
                    active: true,
                    axes: [0.; 3],
                    gaz: 0.4,
                }),
                None,
            );
            if k == 3999 {
                assert_eq!(pins.raised_us, Some(400_000));
                assert!(pins.confirmed, "{int} {:?}", pins.why());
            }
        }
        assert_eq!(pins.why(), Some("UpsideDown"));
        assert!(pins.confirmed, "integer {int}");
    }
}

#[test]
fn ignoring_a_cut_only_changes_the_output_at_the_cut() {
    for int in [false, true] {
        let run = |ignore| {
            shadow::ignore_stops(ignore);
            let mut brain = Brain::new(TOUS[0], int);
            let mut commands = vec![];
            for k in 0..1000 {
                let r = Reading {
                    gyro: [0., 0., (k % 2) as f64 * 0.002],
                    accel: [0., 0., if k < 400 { 9.8 } else { -9.8 }],
                    messages: [None; 4],
                    volts: 12.6,
                };
                let o = brain.step(k, &r, [0.; 3], if k < 100 { 0.02 } else { 0.4 });
                if let Some(reason) = shadow::asked() {
                    assert_eq!(reason, "UpsideDown");
                    assert_eq!(o.motors == [0.; 4], !ignore);
                    return commands;
                }
                commands.push(o.motors);
            }
            panic!("missing cut {int} {ignore} {:?}", commands.last())
        };
        assert_eq!(run(true), run(false));
    }
}

#[test]
fn a_late_cut_gets_two_full_seconds_to_recover() {
    let mut end = 0.;
    let petit = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with("petit"))
        .unwrap();
    let f = fly(petit, 40006, false, &Change::NONE, |s, _| end = s.t);
    let stop = f.stop.expect("baseline cut near the end of the flight");
    assert_eq!(f.legacy, Some(false));
    assert_eq!(stop.recovers, Some(true));
    assert!(end - stop.t >= 2., "{stop:?} end {end}");
}

/// A growing rate can fit inside a 25% margin. After the slow drift it
/// accelerates against the pilot. Only the takeoff detector sees 2 rad/s.
#[test]
fn growing_yaw_then_runaway() {
    for int in [true, false] {
        shadow::ignore_stops(false);
        let mut brain = Brain::new(TOUS[0], int);
        let mut confirmed = None;
        for k in 0..4800 {
            let yaw = match k {
                0..400 => 0.,
                400..4000 => 0.16 + 0.03 * (k - 400) as f64 / 3600.,
                _ => 2.,
            };
            let r = Reading {
                gyro: [(k % 2) as f64 * 0.002, 0., yaw],
                accel: [0., 0., if (400..800).contains(&k) { 14. } else { 9.8 }],
                messages: [None; 4],
                volts: 12.,
            };
            let o = brain.step(k, &r, [0.; 3], if k < 400 { 0.02 } else { 0.4 });
            if o.confirmed {
                confirmed.get_or_insert(k);
            }
            if o.off {
                break;
            }
        }
        assert_eq!(
            shadow::asked(),
            Some("WildTakeoff"),
            "integer {int}, confirmed at {confirmed:?}"
        );
    }
}

#[test]
fn rounding_can_move_a_sample_to_the_rail() {
    // At 200 counts per m/s², 156.899 rounds to the 156.9 rail.
    for int in [false, true] {
        shadow::ignore_stops(false);
        let mut brain = Brain::new(TOUS[0], int);
        let mut off = false;
        for k in 0..510 {
            let r = Reading {
                gyro: [0., 0., (k % 2) as f64 * 0.002],
                accel: [0., 0., if k < 400 { 9.8 } else { 156.899 }],
                messages: [None; 4],
                volts: 12.,
            };
            let o = brain.step(k, &r, [0.; 3], if k < 100 { 0.02 } else { 0.4 });
            off |= k > 0 && o.off;
        }
        assert_eq!(off, int);
        assert_eq!(shadow::asked(), None);
    }
}

#[test]
fn a_short_recovery_does_not_count_as_two_seconds() {
    let grand = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with("grand"))
        .unwrap();
    let f = fly(grand, 940037, false, &Change::NONE, |_, _| {});
    assert_eq!(f.legacy, Some(true));
    assert_eq!(f.stop.unwrap().recovers, Some(false));
}

#[test]
fn first_ground_contact_past_sixty_degrees_is_not_the_end() {
    let grand = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with("grand"))
        .unwrap();
    // Issue 363: the flight of seed 945200 is now cut before 16 s. This one has the property
    // with the kernels before and after PR 317.
    let f = fly(grand, 2_800_471, false, &Change::NONE, |_, _| {});
    assert!(f.ended_over);
    assert_eq!(f.contact_peak, 1.);
    let cut = f.stop.unwrap();
    assert_eq!(cut.reason, "UpsideDown");
    assert!(cut.t > 16. && cut.touching);
    assert!(f.at_horizon_ms < f64::from(f.powered_ticks) / 2.);
}

#[test]
fn hooks_agree_with_the_linked_kernels_on_a_throw() {
    use research::lostprop::flight::kernel;
    use research::takeoff::HZ;

    let p = TOUS[0];
    let mut float = kernel::<HZ>(p);
    let mut integer = fixed::Kernel::new(&fixed::Settings {
        hz: HZ,
        descent: (p.commande_equilibre() * 1492.) as u16,
        drag_milli: (p.trainee_lineaire_n_s_m / p.masse_totale_kg * 1000.) as u16,
        soft_descent: true,
    });
    for int in [false, true] {
        shadow::ignore_stops(false);
        let mut brain = Brain::new(p, int);
        let mut saw_cut = false;
        for k in 0..1000 {
            let time_us = k * 500;
            let age_us = (time_us % 20000) as i64;
            let throttle = if k < 120 { 0.02 } else { 0.4 };
            let r = Reading {
                gyro: [0., 0., (k % 2) as f64 / 512.],
                accel: [0., 0., if k < 400 { 9.8 } else { -9.8 }],
                messages: [None; 4],
                volts: 12.,
            };
            let o = brain.step(k, &r, [0.; 3], throttle);
            let (commands, cut) = if int {
                let v = integer.step(
                    &fixed::Sample {
                        time_us,
                        imu_us: time_us,
                        gyro: [0, 0, (k % 2) as i16 * 2],
                        accel: [0, 0, if k < 400 { 1960 } else { -1960 }],
                        gyro_valid: true,
                        accel_valid: true,
                        battery_mv: None,
                    },
                    Some(fixed::Command {
                        age_us,
                        enabled: true,
                        axes: [0; 3],
                        throttle: if k < 120 { 40 } else { 800 },
                    }),
                );
                (
                    v.motors.map(|x| f64::from(x) / 2000.),
                    v.reason == Some(fixed::CutReason::UpsideDown),
                )
            } else {
                let v = float.pas_battery(
                    controle::Mesures {
                        temps_us: time_us,
                        imu_us: time_us,
                        gyro: r.gyro.map(|x| x as f32),
                        accel: r.accel.map(|x| x as f32),
                        rpm: None,
                        aide_demandee: false,
                    },
                    Some(controle::guard::Request {
                        age_us,
                        enabled: true,
                        axes: [0.; 3],
                        throttle: throttle as f32,
                    }),
                    None,
                    Some(12.),
                );
                (
                    v.moteurs.map(f64::from),
                    float.cut_reason() == Some(controle::safety::CutReason::UpsideDown),
                )
            };
            assert_eq!(commands, o.motors);
            assert_eq!(shadow::asked(), cut.then_some("UpsideDown"));
            if cut {
                saw_cut = true;
                break;
            }
        }
        assert!(saw_cut);
    }
}

/// The 433 ms delay in the second study starts well after the first
/// contact. Keep separate clocks for contact, tipping and the cut.
#[test]
fn rolling_contact_has_three_distinct_times() {
    let f = fly(TOUS[0], 1_106_573, true, &Change::NONE, |_, _| {});
    let stop = f.stop.unwrap();
    assert!(stop.touching);
    assert_eq!(stop.reason, "WildTakeoff");
    assert_eq!(f.first_command, 1.);
    // The tick of the tip-over depends on the kernel (issue 363): check the clocks, not values.
    let (contact, wreck) = (f.contact.unwrap(), f.wreck.unwrap());
    assert!(contact < wreck && wreck < stop.t);
    // On the ground and over from the tip-over to the cut.
    let ms = f64::from(f.powered_ticks) / 2.;
    assert!((ms - 1000. * (stop.t - wreck)).abs() < 1e-6, "{ms}");
    assert_eq!(f.at_horizon_ms, ms);
}

#[test]
fn study_angles_are_in_radians_in_both_kernels() {
    for int in [false, true] {
        let mut brain = Brain::new(TOUS[0], int);
        shadow::ignore_stops(true);
        let mut angle = 0.;
        for k in 0..400 {
            let r = Reading {
                gyro: [if k < 200 { 0. } else { 4. }, 0., (k % 2) as f64 * 0.002],
                accel: [0., 0., 9.8],
                messages: [None; 4],
                volts: 12.,
            };
            let o = brain.step(k, &r, [0.; 3], if k < 100 { 0.02 } else { 0.4 });
            angle = o.angles.unwrap()[0];
        }
        assert!((0.35..0.45).contains(&angle), "{int}: {angle}");
    }
}

//! Lost propeller study (issue 264): the bench, the detector and the descent.
use research::lostprop::{
    board::{Speeds, WatchSet},
    flight::{fly, fly_traced, Case, Phase, Policy, Without, PHASES},
    healthy::healthy,
    link::{decode, encode, Link, Quality},
    plant::{Body, Fault},
    settings::spin_set,
};
use simu::{
    controleur::Mode,
    faults::{run_fault, FaultTrial, PlantFault},
    modele::{Dynamique, Etat, ParamsPhysique},
    params_generes::TOUS,
};

fn case(drone: usize, height: f64, fault: Fault, policy: Policy) -> Case {
    Case {
        drone: TOUS[drone],
        height,
        phase: Phase::Hover,
        fault,
        policy,
        watch: WatchSet::CHOSEN,
        speeds: true,
        without: Without::Nothing,
    }
}

#[test]
fn motor_periods_are_rounded_like_the_real_link() {
    for period in [1., 80., 366., 511., 512., 714., 1957., 9_999., 65_408.] {
        let read = decode(encode(period));
        assert!(
            (read - period).abs() <= period / 256. + 1.,
            "{period} {read}"
        );
    }
    assert!(decode(encode(1e9)) > 65_000.);
}

#[test]
fn messages_are_lost_and_damaged_as_asked() {
    let quality = Quality {
        lost: 0.05,
        damaged: 0.16,
        late: 3,
    };
    let mut link = Link::new(quality, 120., 1);
    let (mut none, mut wrong) = (0, 0);
    for _ in 0..50_000 {
        match link.read([0.36; 4], [false; 4])[0] {
            None => none += 1,
            Some(s) if (s - 0.36).abs() > 0.01 => wrong += 1,
            _ => {}
        }
    }
    assert!((9_500..10_500).contains(&none), "{none}");
    assert!((300..700).contains(&wrong), "{wrong}");
    assert_eq!(link.read([0.36; 4], [true, false, true, true])[0], None);
}

#[test]
fn one_damaged_message_does_not_change_the_speed() {
    let mut s = Speeds::default();
    for _ in 0..3 {
        s.read([Some(0.4); 4], 0.0005);
    }
    s.read([Some(3.9), Some(0.), None, Some(0.42)], 0.0005);
    assert_eq!(s.held, [0.4, 0.4, 0.4, 0.42]);
    s.read([Some(0.4), Some(0.), None, None], 0.0005);
    assert_eq!(s.held, [0.4, 0., 0.4, 0.42]);
}

/// Without a fault the body moves like the one of `simu`.
#[test]
fn healthy_body_matches_the_simulator() {
    for p in TOUS {
        let hover = p.commande_equilibre();
        let mut body = Body::new(p, 10.);
        let mut other = Dynamique::new(
            ParamsPhysique::nominal(p),
            Etat::stationnaire(p, 10., [0.; 3]),
            0.0005,
        )
        .unwrap();
        for k in 0..1500 {
            // Only rising commands: this body brakes its motors more slowly.
            let more = [0.01, 0.012, 0.0105, 0.011].map(|x| x * k as f64 / 1500.);
            let u = more.map(|m| hover + m);
            body.step(u, [0.; 3], ([0.; 3], [0.; 3]), [0.; 4], 0.0005);
            other.pas(u).unwrap();
        }
        let e = other.etat();
        for i in 0..3 {
            assert!((body.position[i] - e.position[i]).abs() < 0.01);
            assert!((body.omega[i] - e.omega[i]).abs() < 0.01 + 0.02 * e.omega[i].abs());
        }
        assert!(e.omega[0].abs() + e.omega[1].abs() > 0.05);
    }
}

#[test]
fn a_motor_without_propeller_turns_and_lifts_nothing() {
    let p = TOUS[0];
    let mut b = Body::new(p, 10.);
    (b.fault, b.bad) = (Fault::Propeller, 2);
    let u = [p.commande_equilibre(); 4];
    let mut fall = 0.;
    for _ in 0..100 {
        b.step(u, [0.; 3], ([0.; 3], [0.; 3]), [0.; 4], 0.0005);
        fall = 9.81 - b.force[2];
    }
    assert!(b.spin2[2] > 1.2 * u[2], "{:?}", b.spin2);
    assert!((fall - 9.81 / 4.).abs() < 0.1, "{fall}");
    // Falls to its corner: rear left, so to the back (negative pitch) and to the left.
    assert!(b.omega[0] < -1. && b.omega[1] < -1., "{:?}", b.omega);
}

/// The contradiction between issues 223 and 258: only the date of the loss changes.
#[test]
fn present_kernel_cuts_only_before_its_takeoff_check() {
    for p in TOUS {
        for (at_us, cut) in [(1_000_000, true), (2_500_000, false)] {
            let fault = PlantFault::MidAirPropLoss { motor: 0, at_us };
            let mut t = FaultTrial::in_flight(p, fault, 604);
            t.start = Etat::stationnaire(p, 20., [0.; 3]);
            t.duration_us = at_us + 1_500_000;
            let r = run_fault(&t, 2000).unwrap();
            assert_eq!(r.final_mode == Mode::Arret, cut, "{r:?}");
            // Not cut does not mean saved: it goes down.
            assert!(r.end.position[2] < 19.);
        }
    }
}

#[test]
fn every_lost_motor_is_found_and_the_right_one() {
    for drone in 0..2 {
        for fault in [
            Fault::Propeller,
            Fault::Stops(0.01),
            Fault::Stops(0.1),
            Fault::Reset,
        ] {
            let mut motors = [false; 4];
            for seed in 0..32 {
                let c = case(drone, 15., fault, Policy::Cut);
                let o = fly_traced::<2000>(&c, seed, |t, b, _| {
                    if t > 0. {
                        motors[b.bad] = true;
                    }
                });
                assert!(!o.false_alarm);
                if let Some(ms) = o.found_ms {
                    assert!(o.right && ms < 400., "{seed} {fault:?} {o:?}");
                } else {
                    // A motor back after 0.3 s can also be no loss at all.
                    let back = matches!(fault, Fault::Reset) && o.landed;
                    assert!(o.kernel_stop || back, "{seed} {fault:?} {o:?}");
                }
            }
            assert_eq!(motors, [true; 4]);
        }
    }
}

#[test]
fn hard_healthy_flights_give_no_alarm() {
    for p in TOUS {
        for seed in 0..12 {
            let h = healthy::<2000>(p, seed, WatchSet::CHOSEN, true, Policy::Kernel);
            assert!(h.alarm.is_none(), "{} {seed} {h:?}", p.nom);
        }
    }
}

/// A sensor away from the centre reads a false force while the drone turns. An earlier version
/// trusted it, climbed to 100 m and fell from there.
#[test]
fn the_descent_never_climbs_away_and_stops_on_the_ground() {
    for (drone, p) in TOUS.into_iter().enumerate() {
        for seed in 100..116 {
            let mut c = case(drone, 8., Fault::Propeller, Policy::New(spin_set(p)));
            c.phase = PHASES[(seed % 4) as usize];
            let mut top = 0_f64;
            let o = fly_traced::<2000>(&c, seed, |t, b, _| {
                if t > 0. && !b.touching {
                    top = top.max(b.position[2]);
                }
            });
            assert!(o.landed && o.time < 20., "{seed} {o:?}");
            assert!(top < 11., "{} {seed} {top}", p.nom);
            assert!(o.after_s < 0.6, "{seed} {o:?}");
        }
    }
}

/// Found by the first final flights: seen late, this loss made the drone climb 130 m.
#[test]
fn a_loss_seen_late_does_not_teach_a_wrong_thrust() {
    let p = TOUS[1];
    let mut c = case(1, 15., Fault::Propeller, Policy::New(spin_set(p)));
    c.phase = PHASES[(900_290 % 4) as usize];
    let mut top = 0_f64;
    let o = fly_traced::<2000>(&c, 900_290, |t, b, _| {
        if t > 0. {
            top = top.max(b.position[2]);
        }
    });
    assert!(o.landed && top < 18., "{top} {o:?}");
}

#[test]
fn the_same_seed_gives_the_same_flight() {
    let c = case(1, 4., Fault::Propeller, Policy::New(spin_set(TOUS[1])));
    let (a, b) = (fly::<2000>(&c, 5), fly::<2000>(&c, 5));
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
}

use super::*;
use simu::params_generes::GRAND_DRONE;

#[test]
#[ignore = "issue 257 replay"]
fn wiring_judge() {
    assert_eq!(contacts(3, 1000, true), [0; 3]);
}

#[test]
#[ignore = "independent wiring sample"]
fn fresh_wiring() {
    for row in four(4000, |i| {
        let seed = graine_du_vol(26703 + i / 2000, i % 2000);
        let (t, s, want, _) = contact(3, seed);
        let pair = [true, false].map(|int| {
            let (r, rig) = fly_contact(&t, s, int);
            assert!(r.stayed_cut_while_on && !r.motors_after_cut);
            assert_eq!(
                judge_contact(want, &r, &rig, t.duration_us),
                None,
                "seed={seed} int={int}: {r:?}"
            );
            format!(
                "ok {:.1} {:.2} {:.2} {:.3}",
                r.time_to_cut_ms.unwrap_or(-1.),
                r.max_tilt_before_cut_deg,
                r.max_omega_before_cut,
                r.max_altitude_m
            )
        });
        format!("{seed} {:?} | {} | {}", t.fault, pair[0], pair[1])
    }) {
        println!("{row}");
    }
}

#[test]
fn one_corner_must_stop() {
    for seed in [
        769502878, 112905026, 2106764299, 3562341315, 1988924436, 2475907480,
    ] {
        let (t, s, _, _) = contact(3, seed);
        for int in [true, false] {
            let (r, _) = fly_contact(&t, s, int);
            assert!(
                r.time_to_cut_ms.is_some_and(|ms| ms < 300.)
                    && r.stayed_cut_while_on
                    && !r.motors_after_cut,
                "seed={seed} int={int}: {r:?}"
            );
        }
    }
}

const DRONES: [&ParamsDrone; 3] = [&GRAND_DRONE, &PETIT_DRONE, &CROSSFIRE];

fn faults() -> Vec<PlantFault> {
    use PlantFault::*;
    let mut cases = vec![];
    for a in 0..4 {
        for b in 0..4 {
            for c in 0..4 {
                if a != b && b != c && c != a {
                    cases.push(MotorOrder([a, b, c, 6 - a - b - c]));
                }
            }
        }
        cases.extend([WrongProp(a), MissingProp(a), BlockedGround { arm: Some(a) }]);
    }
    for mask in 1..16 {
        cases.push(ReversedMotors(std::array::from_fn(|i| {
            mask & (1 << i) != 0
        })));
    }
    cases.extend([AllYawReversed, BoardInverted, UpsideDown { unaware: true }]);
    cases.extend([90, 180, 270].map(BoardYawDeg));
    cases.extend([0, 1, 2].map(GyroInverted));
    cases
}

#[test]
fn wiring_model() {
    use simu::faults::run_fault;
    use PlantFault::*;
    let run = |fault| run_fault(&FaultTrial::takeoff(&PETIT_DRONE, fault, 267), 400);
    assert_eq!(faults().len(), 60);
    assert!(run(MotorOrder([0, 0, 1, 2])).is_err());
    assert!(run(MotorOrder([0, 1, 2, 4])).is_err());
    assert!(run(GyroInverted(3)).is_err());
    for (a, b) in [
        (MotorOrder([0, 1, 2, 3]), None),
        (MotorOrder([1, 0, 2, 3]), SwappedMotors(0, 1)),
        (
            ReversedMotors([false, false, true, false]),
            ReversedMotor(2),
        ),
    ] {
        assert_eq!(run(a).unwrap().end.omega, run(b).unwrap().end.omega);
    }
}

#[test]
#[ignore = "four second runs, both kernels"]
fn matrix() {
    let list = faults();
    for drone in DRONES {
        for row in four(list.len() as u64, |i| {
            let fault = list[i as usize];
            let mut t = FaultTrial::takeoff(drone, fault, 267);
            t.physique.facteurs = [1., 0.97, 1., 0.97];
            t.duration_us = 4_000_000;
            let sensors = contact(3, 267).1;
            let results = [true, false].map(|int| {
                let (r, _) = fly_contact(&t, sensors, int);
                assert!(r.stayed_cut_while_on && !r.motors_after_cut);
                use PlantFault::{
                    AllYawReversed, BlockedGround, BoardInverted, GyroInverted, MotorOrder,
                    ReversedMotors, UpsideDown,
                };
                let limit = match fault {
                    BoardInverted => {
                        assert!(r.zero_output && r.final_mode == Mode::Repos && r.cut_us.is_none());
                        None
                    }
                    MotorOrder([0, 1, 2, 3]) => {
                        assert!(
                            r.cut_us.is_none() && !r.zero_output && r.final_mode == Mode::Pilote
                        );
                        None
                    }
                    MotorOrder(_) => Some(800.),
                    BlockedGround { .. } => Some(1000.),
                    AllYawReversed | GyroInverted(2) => Some(2200.),
                    UpsideDown { .. } => Some(200.),
                    // Multiple simultaneous reversals are reported separately.
                    ReversedMotors(m) if m.iter().filter(|&&b| b).count() > 1 => None,
                    _ => Some(1500.),
                };
                if let Some(ms) = limit {
                    assert!(
                        r.time_to_cut_ms.is_some_and(|t| t < ms),
                        "{} {fault:?} int={int}: {r:?}",
                        drone.nom
                    );
                }
                let time = r.time_to_cut_ms.map_or_else(
                    || {
                        if r.final_mode == Mode::Repos {
                            "idle".into()
                        } else {
                            "on".into()
                        }
                    },
                    |ms| format!("{ms:.1}"),
                );
                format!(
                    "{time} {:.2} {:.2} {:.3}",
                    r.max_tilt_before_cut_deg, r.max_omega_before_cut, r.max_altitude_m
                )
            });
            format!(
                "{} | {fault:?} | {} | {}",
                drone.nom, results[0], results[1]
            )
        }) {
            println!("{row}");
        }
    }
}

fn stops_on_takeoff(drone: &'static ParamsDrone, i: u64) -> [bool; 2] {
    let seed = graine_du_vol(26701 + i / 2000, i % 2000);
    let i = i % 2000;
    let mut rng = Alea::new(seed);
    let mut t = FaultTrial::takeoff(drone, PlantFault::None, seed);
    t.start = tilted_ground(rng.entre(-0.12, 0.12), rng.entre(-0.12, 0.12));
    t.duration_us = 2_500_000;
    let plan = draw(seed, true);
    t.gusts = plan.run.gusts;
    t.power = plan.run.power;
    let p = &mut t.physique;
    p.effects = plan.run.physique.effects;
    p.vent = plan.run.physique.vent;
    p.facteurs = plan.run.physique.facteurs;
    let mut factor = |k| match k {
        0 => 0.5,
        1 => 2.,
        _ => rng.entre(0.5, 2.),
    };
    p.poussee_max_moteur *= factor(i % 10);
    p.tau_moteur *= factor((i / 10) % 10);
    let delay_ticks = 2 + rng.parmi(5);
    t.program = match i % 3 {
        0 => StickProgram::FastManoeuvres { seed },
        1 => StickProgram::Standard,
        _ => StickProgram::SlowTakeoff {
            ramp_us: rng.entre(20e3, 1e6) as u64,
            peak: rng.entre(0.6, 1.),
        },
    };
    let sensors = Sensors {
        trouble_us: 0,
        frozen_us: None,
        ..plan.sensors
    };
    [true, false].map(|int| {
        let mut rig = Rig::new(int, sensors, &t.start, seed, 10_000);
        rig.delay_ticks = delay_ticks;
        let r = run_fault_with(&t, LOOP_HZ, &mut rig).unwrap();
        if let Some(reason) = judge_contact(Contact::FlyOn, &r, &rig, t.duration_us) {
            println!(
                "{} {seed} int={int} {reason} {:?} {:?} last free {} us peak T/W {:.3} ground {}",
                drone.nom,
                r.cut_reason,
                r.cut_us,
                rig.last_air_us,
                rig.peak_thrust / drone.poids_n(),
                t.physique.effects.ground
            );
            true
        } else {
            false
        }
    })
}

#[test]
fn braking_after_a_stick_reversal_is_not_runaway() {
    for i in [513, 1326, 1617, 2234, 2525, 3113] {
        assert_eq!(stops_on_takeoff(&GRAND_DRONE, i), [false; 2], "draw {i}");
    }
}

#[test]
#[ignore = "strict random takeoff campaign including underpowered starts"]
fn fleet() {
    let mut total = 0;
    for drone in DRONES {
        let stops = four(4000, |i| stops_on_takeoff(drone, i));
        println!(
            "{} stopped {:?}",
            drone.nom,
            [0, 1].map(|k| stops.iter().filter(|s| s[k]).count())
        );
        total += stops.iter().filter(|s| **s != [false; 2]).count();
    }
    assert_eq!(total, 0);
}

#[test]
#[ignore = "issue 257 early impacts"]
fn early_knocks() {
    assert_eq!(contacts(1, 1000, true), [0; 3]);
}

#[test]
#[ignore = "radio loss and tumble diagnostics"]
fn other_faults() {
    for hard in [false, true] {
        four(2000, |i| {
            let seed = graine_du_vol(257, i);
            let plan = draw(seed, hard);
            if !matches!(plan.event, Event::Silence(_)) {
                return;
            }
            for int in [true, false] {
                let (b, _) = plan.fly(int);
                if b.montee_sans_radio <= 1. {
                    continue;
                }
                let e = &plan.run;
                let mut rig = Rig::new(int, plan.sensors, &e.depart, e.graine, plan.base);
                simu::boucle::simuler(e, LOOP_HZ, &mut rig, &plan.pilot, None, |t| {
                    if Some(t.t_us) == b.descente_us {
                        println!(
                            "climb {hard} {int} {seed} {:.3} {:.3} {}",
                            b.montee_sans_radio,
                            t.avant.vitesse[2],
                            t.t_us - plan.at_us
                        );
                    }
                })
                .unwrap();
            }
        });
    }
    four(1000, |i| {
        let seed = graine_du_vol(260, i);
        let (t, s, _, _) = contact(2, seed);
        for int in [true, false] {
            let (r, rig) = fly_contact(&t, s, int);
            if let (Some(ms), None) = (r.time_to_cut_ms, r.cut_reason) {
                println!(
                    "stop {int} {seed} {ms:.1} {} {:?}",
                    rig.raw_peak, rig.first_stop
                );
            }
        }
    });
}

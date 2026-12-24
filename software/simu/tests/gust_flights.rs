//! The kernel in gusts, with a used battery and a motor curve. `known_limit_*` tests lock a
//! weakness that is not fixed: if one fails after a kernel change, read the new value first.
use simu::{
    aide::{Aide, Genre},
    boucle::{simuler, Essai, Tour},
    campagne::{campaign, graine_du_vol, observer, play_gusts, Bilan, Incident},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Battery, Gusts, Power},
    modele::{Erreur, Etat},
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE, TOUS},
    pilote::{Manoeuvre, Pilote},
    study::{descent, worst, Case},
};

/// Without optimisation only the fast rate is flown.
const RATES: &[u32] = if cfg!(debug_assertions) {
    &[400]
} else {
    &[400, 8000]
};

fn case(drone: &'static ParamsDrone, hz: u32) -> Case {
    Case {
        drone,
        hz,
        held: false,
        wind: 6.0,
        gusts: Some(Gusts::STRONG),
        power: None,
        bias: 0.0,
    }
}

/// Known answers of the power model, and refusal of invalid values.
#[test]
fn power_model() {
    let full = Power::severe(1.0);
    let mut b = Battery::new(full).unwrap();
    // No load, full battery: only the curve is left.
    assert_eq!(
        b.step([0.0, 0.5, 1.0, 1.0], 0.0, 1.0),
        [0.0, 0.375, 1.0, 1.0]
    );
    assert_eq!(b.charge(), 1.0);
    // Full load: 10 % less voltage, 19 % less thrust. Empty after 180 s.
    assert!((b.step([1.0; 4], 1.0, 90.0)[0] - 0.81).abs() < 1e-12);
    assert!((b.charge() - 0.5).abs() < 1e-12);
    b.step([1.0; 4], 1.0, 100.0);
    assert_eq!(b.charge(), 0.0);
    // Empty without load: 10.5 V out of 12.6 V.
    assert!((b.step([1.0; 4], 0.0, 1.0)[0] - (10.5_f64 / 12.6).powi(2)).abs() < 1e-12);
    for curve in [0.0, 0.5, 1.0] {
        let p = Power { curve, ..full };
        let u = p.command_for(0.35);
        assert!(((1.0 - curve) * u + curve * u * u - 0.35).abs() < 1e-12);
    }
    for bad in [
        Power { curve: 1.1, ..full },
        Power::severe(f64::NAN),
        Power {
            full_thrust_s: 0.0,
            ..full
        },
        Power {
            load_drop: 1.0,
            ..full
        },
    ] {
        assert_eq!(Battery::new(bad).err(), Some(Erreur::Parametre));
    }
}

/// One minute, 6 m/s of wind with gusts, also with a battery at 20 % and a motor curve.
#[test]
fn gusts_never_crash_a_drone_with_a_good_gyro() {
    for drone in TOUS {
        for &hz in RATES {
            for held in [false, true] {
                for power in [None, Some(Power::severe(0.2))] {
                    let c = Case {
                        held,
                        power,
                        ..case(drone, hz)
                    };
                    let w = worst(&c, 8);
                    assert_eq!(w.lost, 0, "{w:?}");
                    assert!(w.error.0.to_degrees() < 9.0, "{w:?}");
                    let tilt = if held { 25.0 } else { 9.0 };
                    assert!(w.tilt.0.to_degrees() < tilt, "{w:?}");
                    assert!(w.saturated_s.0 < 0.1, "{w:?}");
                }
            }
        }
    }
}

/// Same judge as the normal campaign.
#[test]
fn gust_campaign() {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    for drone in TOUS {
        for &hz in RATES {
            for r in campaign(drone, hz, 1, 500, threads, play_gusts) {
                assert!(r.echec.is_none(), "{} {hz} Hz {r:?}", drone.nom);
            }
        }
    }
}

/// A frozen assistant asks for a plausible constant throttle (0.35) for up to 1 s. With weaker
/// motors this is less than the weight. These two flights used to touch the ground from 2 m.
#[test]
fn frozen_assistant_with_weak_motors() {
    for (drone, seed) in [(&GRAND_DRONE, 3_763_908_561), (&PETIT_DRONE, 4_220_803_424)] {
        for &hz in RATES {
            let r = play_gusts(drone, hz, seed);
            let b: Bilan = r.bilan.unwrap();
            assert_eq!((r.incident, r.echec), (Incident::AideFigee, None));
            assert!(b.aide_suivie && b.impact.is_none(), "{b:?}");
        }
    }
}

/// Changes the throttle of the assistant on its way to the kernel.
struct Throttle<const F: u32>(Noyau<F>, fn(f64) -> f64);
impl<const F: u32> Controleur for Throttle<F> {
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let a = a.map(|a| Consigne {
            gaz: self.1(a.gaz),
            ..a
        });
        self.0.pas(m, r, a)
    }
}

/// From 1 s the assistant flies. The pilot holds 2 m.
fn assisted<const F: u32>(
    drone: &'static ParamsDrone,
    genre: Genre,
    throttle: fn(f64) -> f64,
    power: Option<Power>,
    observer: impl FnMut(&Tour),
) {
    let start = Etat::stationnaire(drone, 2.0, [0.0; 3]);
    let mut e = Essai::new(drone, start, 7_000_000, 1);
    e.power = power;
    let mut pilot = Pilote::new(drone, Some(2.0));
    pilot.aide_us = Some((1_000_000, u64::MAX));
    let mut c = Throttle::<F>(Noyau::new(drone, [0.0; 3]).unwrap(), throttle);
    let aide = Some(Aide::new(drone, genre));
    simuler(&e, F, &mut c, &pilot, aide, observer).unwrap();
}

/// The assistant asks for no throttle until the end. The drone drops, then the pilot catches it.
#[test]
fn assistant_frozen_at_zero_throttle() {
    fn fly<const F: u32>(drone: &'static ParamsDrone) {
        let genre = Genre::Figee {
            date_s: None,
            apres: u64::MAX,
        };
        let (mut lowest, mut followed) = (2.0_f64, 0);
        assisted::<F>(
            drone,
            genre,
            |_| 0.0,
            None,
            |t| {
                lowest = lowest.min(t.apres.position[2]);
                followed += u32::from(t.sortie.aide_suivie);
            },
        );
        assert!((1.0..1.9).contains(&lowest), "{} {lowest}", drone.nom);
        assert_eq!(followed, F / 5 + 1);
    }
    for drone in TOUS {
        fly::<400>(drone);
        fly::<8000>(drone);
    }
}

/// A good assistant still lands, also if its throttle has steps of 0.01. In a smooth descent this
/// throttle can stay the same for 0.2 s. The pilot then flies until the assistant changes it,
/// two frames of 20 ms at most.
#[test]
fn good_assistant_lands() {
    let landing = Genre::Atterrissage {
        vitesse: -0.5,
        coupure: 0.05,
    };
    for drone in TOUS {
        for throttle in [|x| x, |x: f64| (100.0 * x).round() / 100.0] {
            for power in [None, Some(Power::severe(0.2))] {
                let (mut landed, mut gap, mut longest, mut speed) = (false, 0, 0, 0.0_f64);
                assisted::<400>(drone, landing, throttle, power, |t| {
                    // Under 7 cm the assistant can already see 5 cm and stop.
                    landed |= t.avant.position[2] < 0.07;
                    if t.t_us >= 1_000_000 && !landed {
                        gap = if t.sortie.aide_suivie { 0 } else { gap + 1 };
                        longest = longest.max(gap);
                        speed = speed.min(t.avant.vitesse[2]);
                    }
                });
                assert!(landed && longest <= 16, "{} {longest}", drone.nom);
                assert!(speed > -1.6, "{} {speed}", drone.nom);
            }
        }
    }
}

/// Gusts and a gyro bias together, for a drone that starts in the air and never saw its bias.
/// The observer used to bound its correction and reached 10.4 deg (bias 0.01, petit-drone).
/// 5 deg is out of reach here: a filter that knows the exact gusts, drag and size of the bias
/// still reaches 5.8 deg on these seeds. The test below starts from the ground.
#[test]
fn gusts_and_gyro_bias_without_rest() {
    for drone in TOUS {
        for &hz in RATES {
            for (bias, in_gusts, in_calm) in [(0.01, 6.5, 2.5), (0.02, 9.0, 5.0)] {
                for held in [false, true] {
                    let gusts = Case {
                        held,
                        bias,
                        ..case(drone, hz)
                    };
                    let calm = Case {
                        gusts: None,
                        ..gusts
                    };
                    for (c, limit) in [(gusts, in_gusts), (calm, in_calm)] {
                        let w = worst(&c, 8);
                        println!("{} {hz} {bias} {held} {w:?}", drone.nom);
                        assert!(w.lost == 0 && w.error.0.to_degrees() < limit, "{w:?}");
                    }
                }
            }
        }
    }
}

/// The radio keeps the motors off until this date.
struct Rest<C>(C, u64);

impl<C: Controleur> Controleur for Rest<C> {
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let active = m.temps_us >= self.1;
        self.0.pas(m, r.map(|r| Consigne { active, ..r }), a)
    }
}

/// Three seconds on the ground with the motors off, then one minute of flight.
/// `change` receives the flight and the sign of the bias of each axis.
fn after_rest(c: &Case, seed: u64, change: impl Fn(&mut Essai, &mut Pilote, [f64; 3])) -> Bilan {
    const REST: u64 = 3_000_000;
    let (mut e, mut pilot) = c.trial(seed);
    let signs = [3, 4, 5].map(|bit| if seed >> bit & 1 == 1 { 1.0 } else { -1.0 });
    e.depart = Etat::default();
    e.duree_us += REST;
    e.capteurs.biais_gyro = signs.map(|s| s * c.bias);
    change(&mut e, &mut pilot, signs);
    pilot.gaz_bas_us = REST + 100_000;
    for m in pilot.manoeuvres.iter_mut().flatten() {
        m.debut_us += REST;
        m.fin_us += REST;
    }
    fn fly<const F: u32>(e: &Essai, pilot: &Pilote) -> Bilan {
        let mut kernel = Rest(Noyau::<F>::new(e.drone, [0.0; 3]).unwrap(), REST);
        observer(e, F, &mut kernel, pilot, None).unwrap()
    }
    let b = match c.hz {
        400 => fly::<400>(&e, &pilot),
        _ => fly::<8000>(&e, &pilot),
    };
    assert!(b.impact.is_none() && b.mode == Mode::Pilote, "{seed} {b:?}");
    b
}

/// The real use: the drone rests before takeoff and learns its bias there. Other seeds than the
/// study, all signs of the bias, a wrong drag, a long turn and an accelerometer bias.
#[test]
fn gusts_and_gyro_bias_after_a_rest() {
    let turn = |start: u64, end: u64, axes| {
        Some(Manoeuvre {
            debut_us: start * 1_000_000,
            fin_us: end * 1_000_000,
            axes,
        })
    };
    // Drag factor, accelerometer bias (m/s2), long turns.
    let cases = [
        (1.0, 0.0, false),
        (0.5, 0.0, false),
        (1.5, 0.0, false),
        (1.0, 0.0, true),
        (1.0, 0.1, false),
    ];
    for drone in TOUS {
        for &hz in RATES {
            for bias in [0.01, 0.02] {
                for (drag, accel, turns) in cases {
                    let c = Case {
                        held: true,
                        bias,
                        ..case(drone, hz)
                    };
                    let fly = |seed| {
                        let b = after_rest(&c, seed, |e, pilot, [x, y, _]| {
                            e.physique.trainee *= drag;
                            e.capteurs.biais_accel = [accel * x, accel * y, 0.0];
                            if turns {
                                pilot.manoeuvres = [
                                    turn(3, 25, [0.3, 0.0, 1.5]),
                                    turn(30, 50, [-0.2, 0.2, -1.5]),
                                    None,
                                    None,
                                ];
                            }
                        });
                        (b.erreur_angle_max.to_degrees(), seed)
                    };
                    let worst = std::thread::scope(|s| {
                        [0, 1, 2, 3, 4, 5, 6, 7]
                            .map(|i| s.spawn(move || fly(graine_du_vol(7, i))))
                            .map(|flight| flight.join().unwrap())
                            .into_iter()
                            .fold((0.0, 0), |a, b| if b.0 > a.0 { b } else { a })
                    });
                    println!(
                        "{} {hz} {bias} k {drag} a {accel} {turns} {worst:?}",
                        drone.nom
                    );
                    assert!(worst.0 < 5.0, "{worst:?}");
                }
            }
        }
    }
}

/// The descent throttle is fixed. It ignores the battery and the motor curve, so the drone hits
/// the ground faster. Setting it with the real curve gives back a part of the loss.
#[test]
fn known_limit_fixed_descent_throttle() {
    for drone in TOUS {
        let speed = |power, tuned| {
            let b = descent(drone, 5.0, power, tuned).unwrap();
            assert_eq!(b.mode, Mode::Coupure);
            assert!(b.montee_sans_radio < 0.01);
            -b.impact.unwrap()
        };
        let weak = Some(Power::severe(0.2));
        let (ideal, present, tuned) = (speed(None, false), speed(weak, false), speed(weak, true));
        assert!((4.0..4.7).contains(&ideal), "{ideal}");
        assert!((6.7..7.4).contains(&present), "{present}");
        assert!(ideal < tuned && tuned < 6.1, "{tuned}");
    }
}

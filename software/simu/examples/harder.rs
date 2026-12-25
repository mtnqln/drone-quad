//! Issue 201. Print every failed case, including its replay seed.
use simu::{
    alea::Alea,
    boucle::{simuler, Essai},
    campagne::{draw_gusts, graine_du_vol, tirer, voler},
    controleur::{Mode, Noyau},
    effects::{Effects, Power},
    faults::{
        run_fault, tilted_ground, FaultTrial,
        PlantFault::{
            AllYawReversed, BlockedGround, BoardYawDeg, Impact, MissingProp, ReversedMotor,
            SwappedMotors, UpsideDown, WrongProp,
        },
    },
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
    study::trim,
};

fn profiles() -> [(&'static str, Effects); 6] {
    let off = Effects::default();
    [
        ("off", off),
        (
            "ground",
            Effects {
                ground: true,
                ..off
            },
        ),
        ("wash", Effects { wash: true, ..off }),
        (
            "brake",
            Effects {
                slow_brake: true,
                ..off
            },
        ),
        (
            "landing",
            Effects {
                landing: true,
                ..off
            },
        ),
        ("all", Effects::ALL),
    ]
}

fn campaigns(n: u64) {
    std::thread::scope(|scope| {
        for p in TOUS {
            for gusts in [false, true] {
                scope.spawn(move || {
                    for (name, effects) in profiles() {
                        for hz in [400, 8000] {
                            let label = format!("{} {hz} {name} gusts={gusts}", p.nom);
                            let mut failed = 0;
                            for i in 0..n {
                                let seed = graine_du_vol(1, i);
                                let mut plan = if gusts {
                                    draw_gusts(p, seed)
                                } else {
                                    tirer(p, seed)
                                };
                                plan.essai.physique.effects = effects;
                                let b = voler(&plan.essai, hz, &plan.pilote, plan.aide);
                                if let Some(reason) = plan.juger(&b, hz) {
                                    println!(
                                        "{label} seed={seed} {:?} {reason:?} {b:?}",
                                        plan.incident
                                    );
                                    failed += 1;
                                }
                            }
                            println!("{label} failed={failed}/{n}");
                        }
                    }
                });
            }
        }
    });
}

// Same weak battery, accelerometer biases and limits as tests/descent.rs.
fn radio<const HZ: u32>(p: &'static ParamsDrone, name: &str, effects: Effects) {
    for z in [5., 20.] {
        for bias in [-0.2, 0.2] {
            let mut e = Essai::new(p, Etat::stationnaire(p, z, [0.; 3]), 15_000_000, 1);
            e.physique.effects = effects;
            e.power = Some(Power::severe(0.2));
            e.radio_muette = Some((2_000_000, u64::MAX));
            e.capteurs.biais_accel[2] = bias;
            let mut pilot = Pilote::new(p, Some(z));
            trim(&mut pilot, e.power);
            let mut kernel = Noyau::<HZ>::new(p, [0.; 3]).unwrap();
            let mut descent = None;
            let mut impact = None;
            let mut cut = None;
            let mut stop = None;
            let mut ok = true;
            simuler(&e, HZ, &mut kernel, &pilot, None, |t| {
                if t.sortie.mode == Mode::Descente {
                    descent.get_or_insert(t.t_us);
                    ok &= t.avant.position[2] < z + 0.1 && t.sortie.moteurs != [0.; 4];
                }
                if t.apres.au_sol {
                    impact.get_or_insert((t.t_us, -t.avant.vitesse[2]));
                }
                if t.sortie.mode == Mode::Arret {
                    let peak = t.imu.accel.map(f64::abs).into_iter().fold(0., f64::max);
                    stop.get_or_insert((t.t_us, peak));
                }
                if t.sortie.mode == Mode::Coupure {
                    ok &= t.avant.au_sol && t.sortie.moteurs == [0.; 4];
                    cut.get_or_insert(t.t_us);
                }
            })
            .unwrap();
            ok &= impact.is_some_and(|(time, speed)| {
                stop.is_none()
                    && descent.is_some()
                    && speed < if z == 5. { 6. } else { 10. }
                    && cut.is_some_and(|c| (time..=time + 3_000_000).contains(&c))
            });
            let delay_us = cut
                .zip(descent)
                .map(|(stop, start)| stop.saturating_sub(start));
            println!(
                "radio {} {HZ} {name} {z} {bias} {ok} {impact:?} {cut:?} {delay_us:?} {stop:?}",
                p.nom
            );
        }
    }
}

// Match tests/wild_takeoff.rs, including the individual cut deadlines in ms.
fn takeoffs(p: &'static ParamsDrone, hz: u32, name: &str, effects: Effects) {
    let check = |fault, seed, seconds: f64, limit| {
        let mut t = FaultTrial::takeoff(p, fault, seed);
        t.physique.effects = effects;
        t.duration_us = (seconds * 1e6) as u64;
        if fault == AllYawReversed {
            t.physique.facteurs = [1., 0.97, 1., 0.97];
        }
        if fault == (BlockedGround { arm: None }) {
            t.start = tilted_ground(0.25, 0.);
            t.kernel_angles = Some([0.25, 0., 0.]);
        }
        let r = run_fault(&t, hz).unwrap();
        let stopped = r.final_mode == Mode::Arret
            && r.stayed_cut_while_on
            && r.time_to_cut_ms.is_some_and(|ms| ms < limit);
        let ok = !r.motors_after_cut
            && match fault {
                UpsideDown { unaware } => r.final_mode == Mode::Repos || (unaware && stopped),
                AllYawReversed => stopped && r.max_tilt_before_cut_deg < 20.,
                _ => stopped,
            };
        println!(
            "takeoff {} {hz} {name} {ok} {fault:?} {:?} {:?} {:?} {:.1}",
            p.nom, r.final_mode, r.cut_reason, r.time_to_cut_ms, r.max_tilt_before_cut_deg
        );
    };
    for i in 0..4 {
        for j in i + 1..4 {
            check(SwappedMotors(i, j), 101, 2., 800.);
        }
        for fault in [WrongProp(i), ReversedMotor(i), MissingProp(i)] {
            check(fault, 202 + i as u64, 2., 1500.);
        }
        check(BlockedGround { arm: Some(i) }, 501 + i as u64, 2.5, 1000.);
    }
    check(BlockedGround { arm: None }, 510, 2.5, 1000.);
    check(AllYawReversed, 250, 3., 2200.);
    for deg in [90, -90, 180] {
        check(BoardYawDeg(deg), 303, 2., 1500.);
    }
    for unaware in [false, true] {
        check(UpsideDown { unaware }, 401 + u64::from(unaware), 3., 200.);
    }
}

fn knocks(p: &'static ParamsDrone, hz: u32, name: &str, effects: Effects, clipped: bool) {
    let n = if hz == 400 { 400 } else { 100 };
    let mut failed = 0;
    for seed in 0..n {
        let mut a = Alea::new(77 + seed);
        let k = a.entre(0.1, 1.);
        let fault = Impact {
            at_us: 2_000_000,
            dv_world: [4., 4., 2.].map(|v| a.entre(-v, v) * k),
            domega_body: [22., 22., 8.].map(|v| a.entre(-v, v) * k),
            duration_us: a.entre(10e3, 50e3) as u64,
        };
        let mut t = FaultTrial::in_flight(p, fault, seed);
        t.physique.effects = effects;
        t.clip_accel = clipped;
        t.start = Etat::stationnaire(p, 20., [0.; 3]);
        t.duration_us = 3_500_000;
        let r = run_fault(&t, hz).unwrap();
        if r.zero_output
            || r.cut_reason.is_some()
            || r.cut_us.is_some()
            || r.final_mode != Mode::Pilote
        {
            println!("knock {} {hz} {name} {seed} clipped={clipped} {r:?}", p.nom);
            failed += 1;
        }
    }
    println!(
        "knocks {} {hz} {name} clipped={clipped} failed={failed}/{n}",
        p.nom
    );
}

fn main() {
    match std::env::args().nth(1).as_deref() {
        Some("campaigns") => campaigns(2000),
        Some("replay") => {
            let seed = std::env::args().nth(2).unwrap().parse().unwrap();
            let gusts = std::env::args().nth(3).as_deref() == Some("gusts");
            for p in TOUS {
                for hz in [400, 8000] {
                    for (name, effects) in profiles() {
                        let mut plan = if gusts {
                            draw_gusts(p, seed)
                        } else {
                            tirer(p, seed)
                        };
                        plan.essai.physique.effects = effects;
                        for seconds in [7, 15] {
                            plan.essai.duree_us = seconds * 1_000_000;
                            let b = voler(&plan.essai, hz, &plan.pilote, plan.aide).unwrap();
                            println!("{} {hz} {name} {seconds}s {b:?}", p.nom);
                        }
                    }
                }
            }
        }
        Some("cases") => std::thread::scope(|s| {
            for p in TOUS {
                for hz in [400, 8000] {
                    s.spawn(move || {
                        for (name, effects) in profiles() {
                            if hz == 400 {
                                radio::<400>(p, name, effects);
                            } else {
                                radio::<8000>(p, name, effects);
                            }
                            takeoffs(p, hz, name, effects);
                            for clipped in [false, true] {
                                knocks(p, hz, name, effects, clipped);
                            }
                        }
                    });
                }
            }
        }),
        _ => panic!("choose campaigns, cases or replay SEED [gusts]"),
    }
}

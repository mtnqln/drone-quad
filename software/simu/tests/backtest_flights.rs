//! Backtest of the old Python tests, map.md sections 2 and 4: rows 18, 21, 22, 24 (assistant),
//! 43, 46, 48, 50, 51, 52, 53 (closed-loop flights). Each test names its row and keeps the old
//! limits. Simple English in code and comments.
use simu::{
    aide::{Aide, ConsigneAide, Genre, Telemetrie},
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne},
    controle::guard::{Guard, Input, Mode as KernelMode, Request},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
};

/// The nominal telemetry of ia/test_ia.py `_telemetrie_nominale` (armed, no defect).
fn nominal_telemetry() -> Telemetrie {
    Telemetrie {
        temps_s: 1.0,
        arme: true,
        defaut: false,
        angles: [0.0; 3],
        omega: [0.0; 3],
        altitude: 1.0,
        vitesse_z: 0.0,
        tension: 11.4,
    }
}

/// Row 18, old test `test_aucun_module_ia_n_importe_vol_ou_moteurs` (ia/test_ia.py:51).
/// Old limit: AST scan of the ia modules — no import of software.vol, no CommandeMoteurs or
/// MOTEURS_QUAD_X symbol, no star import. Rust equivalent: source scan of the aide and
/// diagnostic modules (the ia modules) plus a type-level check of the aide command.
#[test]
fn row18_aide_has_no_motor_access() {
    for file in ["src/aide.rs", "src/diagnostic.rs"] {
        let path = format!("{}/{file}", env!("CARGO_MANIFEST_DIR"));
        let source = std::fs::read_to_string(path).unwrap();
        for forbidden in [
            "moteur",
            "Moteur",
            "MOTEUR",
            "CommandeMoteurs",
            "MOTEURS_QUAD_X",
            "cascade",
            "Noyau",
            "Vol<",
            "mix(",
            "V4",
            "controle::",
        ] {
            assert!(!source.contains(forbidden), "{file} contains {forbidden}");
        }
    }
    // Type level: the aide command carries axes and a thrust, no motor field.
    let c = ConsigneAide {
        temps_s: 0.0,
        sequence: 1,
        active: true,
        axes: [0.0; 3],
        poussee: 0.5,
    };
    let debug = format!("{c:?}");
    assert!(!debug.contains("moteur"), "{debug}");
    assert!(
        debug.contains("axes") && debug.contains("poussee"),
        "{debug}"
    );
}

/// Row 21, old test `test_telemetrie_nan_ou_inf_desactive_consigne` (ia/test_ia.py:197).
/// Old limits: 6 invalid telemetries (altitude NaN, vz +Inf, timestamp NaN, attitude NaN,
/// omega -Inf, tension NaN) -> inactive, finite timestamp, finite thrust == 0.
/// The traces replay only 3 of the 6; this test covers all 6 through the public `consigne`.
#[test]
fn row21_invalid_telemetry_disables_the_command() {
    for p in TOUS {
        let cases = [
            Telemetrie {
                altitude: f64::NAN,
                ..nominal_telemetry()
            },
            Telemetrie {
                vitesse_z: f64::INFINITY,
                ..nominal_telemetry()
            },
            Telemetrie {
                temps_s: f64::NAN,
                ..nominal_telemetry()
            },
            Telemetrie {
                angles: [0.0, f64::NAN, 0.0],
                ..nominal_telemetry()
            },
            Telemetrie {
                omega: [0.0, 0.0, f64::NEG_INFINITY],
                ..nominal_telemetry()
            },
            Telemetrie {
                tension: f64::NAN,
                ..nominal_telemetry()
            },
        ];
        for tel in cases {
            let mut aide = Aide::new(p, Genre::Stationnaire { altitude: 1.5 });
            let c = aide
                .consigne(&tel)
                .expect("an inactive command is returned");
            assert!(!c.active, "{tel:?}");
            assert!(c.temps_s.is_finite(), "{tel:?}");
            assert!(c.poussee.is_finite(), "{tel:?}");
            assert_eq!(c.poussee, 0.0, "{tel:?}");
        }
    }
}

/// Row 22, old test `test_descente_douce_et_coupure_proche_sol` (ia/test_ia.py:224).
/// Old limits, with vz target -0.4 and cut height 0.05: hover at 1.2 m -> active, thrust <
/// equilibrium but >= min 0.08; vz = -1.5 (too fast) -> thrust > equilibrium (braking);
/// altitude in (0.05, 0.03, 0.0) -> inactive, thrust 0. The traces replay only the hover and
/// the 0.04 m cut; braking and the exact cut altitudes are tested here.
#[test]
fn row22_soft_descent_and_cut_near_ground() {
    for p in TOUS {
        // Same formula as the aide: (1 / ratio).clamp(0.1, 0.8), see aide.rs.
        let eq = (1.0 / p.ratio_poussee_poids).clamp(0.1, 0.8);
        let genre = Genre::Atterrissage {
            vitesse: -0.4,
            coupure: 0.05,
        };
        let mut aide = Aide::new(p, genre);
        let c = aide
            .consigne(&Telemetrie {
                altitude: 1.2,
                vitesse_z: 0.0,
                ..nominal_telemetry()
            })
            .unwrap();
        println!("row22 {} hover: thrust={} eq={eq}", p.nom, c.poussee);
        assert!(c.active, "{}", p.nom);
        assert!(c.poussee < eq, "{} {} < {eq}", p.nom, c.poussee);
        assert!(c.poussee >= 0.08, "{} {}", p.nom, c.poussee);
        let mut aide = Aide::new(p, genre);
        let c = aide
            .consigne(&Telemetrie {
                altitude: 0.8,
                vitesse_z: -1.5,
                ..nominal_telemetry()
            })
            .unwrap();
        println!("row22 {} braking: thrust={} eq={eq}", p.nom, c.poussee);
        assert!(c.active, "{}", p.nom);
        assert!(c.poussee > eq, "{} {} > {eq}", p.nom, c.poussee);
        for alt in [0.05, 0.03, 0.0] {
            let mut aide = Aide::new(p, genre);
            let c = aide
                .consigne(&Telemetrie {
                    altitude: alt,
                    vitesse_z: -0.2,
                    ..nominal_telemetry()
                })
                .unwrap();
            assert!(!c.active, "{} alt={alt}", p.nom);
            assert_eq!(c.poussee, 0.0, "{} alt={alt}", p.nom);
        }
    }
}

/// Row 24, old test `test_executer_ia_isolee_nominal_et_capture_crash` (ia/test_ia.py:255).
/// Old limits: a nominal agent returns an active command; a crashing agent returns None.
/// `Genre::Plantee` is the Rust equivalent of the Python exception caught by
/// `executer_ia_isolee`. The arbitrary-raising-callable case is Python-only object semantics.
#[test]
fn row24_isolated_execution_nominal_and_crash() {
    for p in TOUS {
        let mut aide = Aide::new(p, Genre::Stationnaire { altitude: 1.0 });
        let c = aide
            .consigne(&Telemetrie {
                altitude: 0.8,
                ..nominal_telemetry()
            })
            .expect("nominal");
        assert!(c.active, "{}", p.nom);
        let mut crashed = Aide::new(p, Genre::Plantee);
        assert!(
            crashed.consigne(&nominal_telemetry()).is_none(),
            "{}",
            p.nom
        );
    }
}

/// The generic loop controller of row 43: hover at equilibrium, motors cut when the radio
/// frame is lost, like `controleur_hover` of simulation/test_simulation.py:383.
struct Hover {
    eq: f64,
    calls: usize,
}

impl Controleur for Hover {
    fn pas(&mut self, _m: &Mesures, radio: Option<Consigne>, _aide: Option<Consigne>) -> Sortie {
        self.calls += 1;
        let (moteurs, mode) = match radio {
            Some(_) => ([self.eq; 4], Mode::Pilote),
            None => ([0.0; 4], Mode::Coupure),
        };
        Sortie {
            moteurs,
            angles: [0.0; 3],
            mode,
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

/// Row 43, old test `test_simuler_boucle_fermee_generique`
/// (simulation/test_simulation.py:383). Old limits: 0.5 s at 400 Hz from 3 m, seed 42,
/// PERTE_RADIO in [0.30, 0.40) -> controller called 200 times, 200 states / IMU / commands,
/// z at step 99 == 3.0 at places=4 (here < 5e-5), exactly 40 commands in cut, final z < 3.0.
/// Rust has no JournalSimulation object; the loop counts are asserted through the observer.
#[test]
fn row43_generic_closed_loop() {
    for p in TOUS {
        let mut trial = Essai::new(p, Etat::stationnaire(p, 3.0, [0.0; 3]), 500_000, 42);
        trial.injecteur = Injecteur::new(&[Panne::new(TypePanne::PerteRadio, 300_000, 400_000)]);
        let mut pilot = Pilote::new(p, None);
        pilot.gaz_bas_us = 0;
        let mut controller = Hover {
            eq: p.commande_equilibre(),
            calls: 0,
        };
        let (mut loops, mut cuts) = (0_usize, 0_usize);
        let (mut states, mut imus, mut commands) = (Vec::new(), Vec::new(), Vec::new());
        let fin = simuler(&trial, 400, &mut controller, &pilot, None, |t| {
            loops += 1;
            states.push(t.apres.position[2]);
            imus.push(t.imu.gyro[0]);
            commands.push(t.sortie.moteurs);
            cuts += usize::from(t.sortie.mode == Mode::Coupure);
        })
        .unwrap();
        assert_eq!(controller.calls, 200, "{}", p.nom);
        assert_eq!(loops, 200, "{}", p.nom);
        assert_eq!(states.len(), 200, "{}", p.nom);
        assert_eq!(imus.len(), 200, "{}", p.nom);
        assert_eq!(commands.len(), 200, "{}", p.nom);
        println!(
            "row43 {} z[99]={} fin={}",
            p.nom, states[99], fin.position[2]
        );
        assert!(
            (states[99] - 3.0).abs() < 5e-5,
            "{} z[99]={}",
            p.nom,
            states[99]
        );
        assert_eq!(cuts, 40, "{}", p.nom);
        assert!(fin.position[2] < 3.0, "{} fin={}", p.nom, fin.position[2]);
    }
}

/// Row 46, old test `test_perte_radio_prolongee_failsafe_descente_puis_coupure`
/// (integration:119). Old setup: ConfigSecurite(duree_descente_failsafe_s=0.5,
/// gaz_failsafe_descente=0.22), PERTE_RADIO from 0.40 s on, 1.2 s from 3 m. Old limits:
/// commands sane, states include ARME and FAILSAFE_DESCENTE, last == FAILSAFE_COUPURE,
/// motors (0,0,0,0). In Rust the descent duration is fixed at 3 s in the kernel
/// (vol/src/guard.rs, private): only the descent throttle is configurable, through
/// `Noyau::avec_descente`. This test flies the custom 0.22 throttle with the fixed 3 s
/// duration, so the flight is 4 s; the 0.5 s custom duration is impossible (see report).
#[test]
fn row46_long_radio_loss_descent_then_cut() {
    for p in TOUS {
        let fraction = 0.22 / p.commande_equilibre();
        let mut kernel = Noyau::<400>::avec_descente(p, [0.0; 3], fraction).unwrap();
        let mut trial = Essai::new(p, Etat::stationnaire(p, 3.0, [0.0; 3]), 4_000_000, 202);
        trial.injecteur = Injecteur::new(&[Panne::new(TypePanne::PerteRadio, 400_000, u64::MAX)]);
        let pilot = Pilote::new(p, None);
        let (mut seen_pilot, mut seen_descent) = (false, false);
        let (mut last_mode, mut last_motors) = (Mode::Repos, [1.0; 4]);
        let (mut sum, mut n) = (0.0_f64, 0_u32);
        let (mut descent_date, mut cut_date) = (None, None);
        simuler(&trial, 400, &mut kernel, &pilot, None, |t| {
            let s = t.sortie;
            assert!(s
                .moteurs
                .iter()
                .all(|m| m.is_finite() && (0.0..=1.0).contains(m)));
            assert!(t
                .apres
                .poussees
                .iter()
                .all(|f| *f <= p.poussee_max_chassis_n));
            seen_pilot |= s.mode == Mode::Pilote;
            seen_descent |= s.mode == Mode::Descente;
            if s.mode == Mode::Descente {
                descent_date.get_or_insert(t.t_us);
                // First 100 ms of the descent, still airborne: the mean motor command
                // equals the requested descent throttle (the mixer keeps the mean).
                if t.t_us < 500_000 {
                    sum += s.moteurs.iter().sum::<f64>() / 4.0;
                    n += 1;
                }
            }
            if s.mode == Mode::Coupure {
                cut_date.get_or_insert(t.t_us);
            }
            last_mode = s.mode;
            last_motors = s.moteurs;
        })
        .unwrap();
        let throttle = sum / f64::from(n);
        println!(
            "row46 {} descent={descent_date:?} cut={cut_date:?} mean_throttle={throttle}",
            p.nom
        );
        assert!(seen_pilot && seen_descent, "{}", p.nom);
        assert_eq!(last_mode, Mode::Coupure, "{}", p.nom);
        assert_eq!(last_motors, [0.0; 4], "{}", p.nom);
        assert!(
            (throttle - 0.22).abs() < 0.01,
            "{} throttle={throttle}",
            p.nom
        );
    }
}

/// Row 48, old test `test_radio_invalide_nan_declenche_failsafe_sans_nan_moteurs`
/// (integration:169). Old setup: ConfigSecurite(duree_descente_failsafe_s=0.3) with the
/// default descent throttle 0.25, RADIO_INVALIDE from 0.25 s on, 0.8 s from 2.5 m. Old limits:
/// every command finite in [0,1], last == FAILSAFE_COUPURE, motors (0,0,0,0). The 0.3 s custom
/// duration is impossible in Rust (fixed 3 s, see row 46), so the flight is 4 s with the
/// default 0.25 throttle set through `Noyau::avec_descente`.
#[test]
fn row48_persistent_invalid_radio_no_nan_in_motors() {
    for p in TOUS {
        let fraction = 0.25 / p.commande_equilibre();
        let mut kernel = Noyau::<400>::avec_descente(p, [0.0; 3], fraction).unwrap();
        let mut trial = Essai::new(p, Etat::stationnaire(p, 2.5, [0.0; 3]), 4_000_000, 204);
        trial.injecteur =
            Injecteur::new(&[Panne::new(TypePanne::RadioInvalide, 250_000, u64::MAX)]);
        let pilot = Pilote::new(p, None);
        let (mut seen_descent, mut last_mode, mut last_motors) = (false, Mode::Repos, [1.0; 4]);
        let mut cut_date = None;
        simuler(&trial, 400, &mut kernel, &pilot, None, |t| {
            let s = t.sortie;
            // The old key assertion: no NaN ever reaches the motors.
            assert!(s
                .moteurs
                .iter()
                .all(|m| m.is_finite() && (0.0..=1.0).contains(m)));
            seen_descent |= s.mode == Mode::Descente;
            if s.mode == Mode::Coupure {
                cut_date.get_or_insert(t.t_us);
            }
            last_mode = s.mode;
            last_motors = s.moteurs;
        })
        .unwrap();
        println!("row48 {} cut={cut_date:?}", p.nom);
        assert!(seen_descent, "{}", p.nom);
        assert_eq!(last_mode, Mode::Coupure, "{}", p.nom);
        assert_eq!(last_motors, [0.0; 4], "{}", p.nom);
    }
}

/// A flight with the kernel and an assistant, at 400 Hz, the aide called every loop
/// (periode_us = 2500) like the Python step_fn that calls the agent at each step.
fn fly_with_aide(
    p: &'static ParamsDrone,
    start: Etat,
    duration_us: u64,
    seed: u64,
    genre: Genre,
    pilot: &Pilote,
    observer: impl FnMut(&simu::boucle::Tour),
) {
    let mut trial = Essai::new(p, start, duration_us, seed);
    trial.periode_us = 2_500;
    let mut kernel = Noyau::<400>::new(p, [0.0; 3]).unwrap();
    let aide = Some(Aide::new(p, genre));
    simuler(&trial, 400, &mut kernel, pilot, aide, observer).unwrap();
}

/// Row 50, old test `test_pilotage_ia_stationnaire_et_priorite_pilote_humain`
/// (integration:228). Old limits: PiloteStationnaireIA target 2.0 m from 1.0 m, mode_ia;
/// commands in [0.1, 1.9) s all source IA_SUPERVISEE; z at 1.9 s in (1.45, 2.35); from
/// t >= 2.0 s (pilot roll 0.15) all source RADIO; commands sane. 2.4 s, seed 220.
#[test]
fn row50_hover_assist_then_pilot_priority() {
    for p in TOUS {
        let mut pilot = Pilote::new(p, None);
        pilot.aide_us = Some((0, u64::MAX));
        pilot.manoeuvres[0] = Some(Manoeuvre {
            debut_us: 2_000_000,
            fin_us: u64::MAX,
            axes: [0.15, 0.0, 0.0],
        });
        let (mut z19, mut followed_before, mut followed_after) = (None, true, true);
        let mut sane = true;
        fly_with_aide(
            p,
            Etat::stationnaire(p, 1.0, [0.0; 3]),
            2_400_000,
            220,
            Genre::Stationnaire { altitude: 2.0 },
            &pilot,
            |t| {
                sane &= t
                    .sortie
                    .moteurs
                    .iter()
                    .all(|m| m.is_finite() && (0.0..=1.0).contains(m));
                if (100_000..1_900_000).contains(&t.t_us) {
                    followed_before &= t.sortie.aide_suivie;
                }
                if t.t_us >= 2_000_000 {
                    followed_after &= !t.sortie.aide_suivie;
                }
                if t.t_us == 1_900_000 {
                    z19 = Some(t.apres.position[2]);
                }
            },
        );
        let z19 = z19.unwrap();
        println!(
            "row50 {} z(1.9s)={z19} followed_before={followed_before} followed_after={followed_after}",
            p.nom
        );
        assert!(sane, "{}", p.nom);
        assert!(followed_before, "{} aide not followed before 1.9 s", p.nom);
        assert!(z19 > 1.45 && z19 < 2.35, "{} z19={z19}", p.nom);
        assert!(followed_after, "{} aide still followed after 2.0 s", p.nom);
    }
}

/// Row 51, old test `test_pilotage_ia_atterrissage_doux_boucle_fermee` (integration:261).
/// Old limits: PiloteAtterrissageDouxIA vz target -0.5 (cut height 0.05 by default) from
/// 1.2 m, mode_ia, 2.0 s, seed 221 -> commands sane, final z < 0.6, min vz > -1.2 m/s.
/// The old -1.2 limit is kept here (the existing Rust test uses -1.6); measured values are
/// printed for both drones.
#[test]
fn row51_soft_landing_closed_loop() {
    for p in TOUS {
        let mut pilot = Pilote::new(p, None);
        pilot.aide_us = Some((0, u64::MAX));
        let (mut sane, mut vz_min, mut z_fin) = (true, 0.0_f64, 0.0_f64);
        fly_with_aide(
            p,
            Etat::stationnaire(p, 1.2, [0.0; 3]),
            2_000_000,
            221,
            Genre::Atterrissage {
                vitesse: -0.5,
                coupure: 0.05,
            },
            &pilot,
            |t| {
                sane &= t
                    .sortie
                    .moteurs
                    .iter()
                    .all(|m| m.is_finite() && (0.0..=1.0).contains(m));
                vz_min = vz_min.min(t.apres.vitesse[2]);
                z_fin = t.apres.position[2];
            },
        );
        println!("row51 {} vz_min={vz_min} z_fin={z_fin}", p.nom);
        assert!(sane, "{}", p.nom);
        assert!(z_fin < 0.6, "{} z_fin={z_fin}", p.nom);
        assert!(vz_min > -1.2, "{} vz_min={vz_min}", p.nom);
    }
}

/// Row 52, old test `test_barriere_securite_face_aux_4_agents_ia_fautifs` (integration:284).
/// Old limits, 0.8 s flights from 2.0 m, seeds 230..233, mode_ia: commands sane, thrust <=
/// chassis max, last command ARME with the expected source; for the extreme agent the
/// commanded angles stay <= ia_angle_max_rad + 1e-9 = 0.25 + 1e-9. The fault labels
/// (IA_TIMEOUT, IA_INVALIDE) have no Rust equivalent (only the label is lost). The commanded
/// angles are not exposed by the kernel output, so the 0.25 + 1e-9 clamp is asserted through
/// the public `Guard::step` decision, and the closed loop asserts the observable parts.
#[test]
fn row52_barrier_against_the_4_faulty_agents() {
    // Unit level, through the public guard: the extreme agent asks axes [pi, -pi, 50] and
    // thrust 2.5; the decision must clamp them (old limit 0.25 + 1e-9 on the angles).
    let mut guard = Guard::default();
    let input = |pilot_throttle: f32, aide: Option<Request>| Input {
        radio: Some(Request {
            age_us: 0,
            enabled: true,
            axes: [0.0; 3],
            throttle: pilot_throttle,
        }),
        assist: aide,
        assist_requested: aide.is_some(),
        gyro: [0.0; 3],
        accel: [0.0, 0.0, 9.81],
    };
    // Arm with a low throttle first, as the kernel requires.
    let d = guard.step(input(0.02, None));
    assert_eq!(d.mode, KernelMode::Pilot);
    let extreme = Request {
        age_us: 0,
        enabled: true,
        axes: [
            std::f64::consts::PI as f32,
            -(std::f64::consts::PI as f32),
            50.0,
        ],
        throttle: 2.5,
    };
    let d = guard.step(input(0.5, Some(extreme)));
    assert!(
        d.assisted,
        "the extreme aide must be followed (IA_SUPERVISEE source)"
    );
    assert_eq!(d.mode, KernelMode::Pilot);
    let r = d.request.expect("a bounded request");
    println!("row52 clamp: axes={:?} throttle={}", r.axes, r.throttle);
    assert!(r.axes[0].abs() <= 0.25 + 1e-9, "{:?}", r.axes);
    assert!(r.axes[1].abs() <= 0.25 + 1e-9, "{:?}", r.axes);
    assert_eq!(r.axes, [0.25, -0.25, 1.0]);
    assert_eq!(r.throttle, 0.75);

    // Closed loop, the 4 faulty agents, both drones. `expected` gives the expected
    // `aide_suivie` per loop date: the frozen agent is followed only while its frozen
    // timestamp (0.10 s) is fresh, which is the observable IA_TIMEOUT; the NaN and crash
    // agents are never followed; the extreme agent is followed and clamped.
    for p in TOUS {
        for (idx, (name, genre, expected)) in [
            (
                "frozen",
                Genre::Figee {
                    date_s: Some(0.10),
                    apres: 0,
                },
                (|t: u64| (100_000..=300_000).contains(&t)) as fn(u64) -> bool,
            ),
            ("nan", Genre::NonFinie { infini: false }, |_| false),
            ("extreme", Genre::Extreme, |t: u64| t >= 20_000),
            ("crash", Genre::Plantee, |_| false),
        ]
        .into_iter()
        .enumerate()
        {
            let followed_last = expected(800_000 - 2_500);
            let mut pilot = Pilote::new(p, None);
            pilot.aide_us = Some((0, u64::MAX));
            let (mut sane, mut last_mode, mut followed) = (true, Mode::Repos, None);
            let (mut timeline_ok, mut max_tilt) = (true, 0.0_f64);
            fly_with_aide(
                p,
                Etat::stationnaire(p, 2.0, [0.0; 3]),
                800_000,
                230 + idx as u64,
                genre,
                &pilot,
                |t| {
                    let s = t.sortie;
                    sane &= s
                        .moteurs
                        .iter()
                        .all(|m| m.is_finite() && (0.0..=1.0).contains(m));
                    sane &= t
                        .apres
                        .poussees
                        .iter()
                        .all(|f| *f <= p.poussee_max_chassis_n);
                    if t.t_us >= 20_000 {
                        timeline_ok &= s.aide_suivie == expected(t.t_us);
                    }
                    max_tilt = max_tilt.max(t.apres.cos_inclinaison().clamp(-1.0, 1.0).acos());
                    last_mode = s.mode;
                    followed = Some(s.aide_suivie);
                },
            );
            println!(
                "row52 {} {name}: mode={last_mode:?} followed={followed:?} max_tilt={max_tilt}",
                p.nom
            );
            assert!(sane, "{} {name}", p.nom);
            assert_eq!(last_mode, Mode::Pilote, "{} {name}", p.nom);
            assert_eq!(followed, Some(followed_last), "{} {name}", p.nom);
            assert!(timeline_ok, "{} {name}", p.nom);
        }
    }
}

/// Row 53, old test `test_diagnostic_spectral_fft_sur_journaux_boucle_fermee`
/// (integration:328). Old limits: closed-loop flights 1.5 s at 400 Hz, seed 240, from 2 m,
/// vibration shifted by 0.0 and +0.09 with gyro amplitude 0.25 -> analyser on the gyro x log:
/// status conforme_modele / decalage_detecte, update False / True, pic present and within
/// 1.0 Hz of the expected frequency.
#[test]
fn row53_spectral_diagnostic_on_closed_loop_log() {
    for p in TOUS {
        for (shift, expected_status, expected_update) in [
            (0.0, simu::diagnostic::Statut::ConformeModele, false),
            (0.09, simu::diagnostic::Statut::DecalageDetecte, true),
        ] {
            let f_expected = p.premier_mode_vibration_hz * (1.0 + shift);
            let mut trial = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 1_500_000, 240);
            trial.capteurs.frequence_vibration_hz = f_expected;
            trial.capteurs.amplitude_gyro = 0.25;
            let mut kernel = Noyau::<400>::new(p, [0.0; 3]).unwrap();
            let pilot = Pilote::new(p, None);
            let mut gyro = Vec::new();
            simuler(&trial, 400, &mut kernel, &pilot, None, |t| {
                gyro.push(t.imu.gyro[0]);
            })
            .unwrap();
            let d = simu::diagnostic::analyser(p, &gyro, 400.0).unwrap();
            println!(
                "row53 {} shift={shift} status={:?} pic={:?} expected={f_expected}",
                p.nom, d.statut, d.frequence_hz
            );
            assert_eq!(d.statut, expected_status, "{} shift={shift}", p.nom);
            assert_eq!(d.changer_filtre, expected_update, "{}", p.nom);
            let pic = d.frequence_hz.expect("a peak is detected");
            assert!((pic - f_expected).abs() <= 1.0, "{} pic={pic}", p.nom);
        }
    }
}

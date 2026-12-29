//! The flight kernel in the loop, at both extreme rates.
use simu::{
    boucle::{simuler, Essai},
    campagne::{campagne, graine_du_vol, jouer, tirer, voler, Bilan, Echec, INCIDENTS},
    controleur::{Mode, Noyau},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
    scenarios,
};

/// Without optimization, the computation is twenty times slower: fewer flights and rates.
/// Complete tests: `cargo test --release -p simu`.
const RAPIDE: bool = cfg!(debug_assertions);
const CADENCES: &[u32] = if RAPIDE {
    &[400, 8000]
} else {
    &[400, 1000, 2000, 4000, 8000]
};

#[test]
fn scenarios_du_noyau() {
    for p in TOUS {
        for &hz in CADENCES {
            for s in scenarios::noyau(p, hz).unwrap() {
                assert!(s.reussi, "{} {hz} Hz {} {:?}", p.nom, s.nom, s.observe);
            }
        }
    }
}

/// Flight tilted at the start, without vibration, with a nearly perfect gyro (a perfect gyro
/// at rest would repeat the same value and would look frozen).
fn calme(p: &'static ParamsDrone, duree_us: u64, angles: [f64; 3]) -> Essai {
    let mut e = Essai::new(p, Etat::stationnaire(p, 2.0, angles), duree_us, 1);
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    e.capteurs.bruit_gyro = 1e-5;
    e.capteurs.bruit_accel = 0.0;
    e
}

/// What the loop tolerates before oscillating: command delay and stronger motor response.
#[test]
fn marges_de_stabilite() {
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let petit = ParamsDrone::par_nom("petit-drone").unwrap();
    for (p, retard_us, gain) in [(grand, 12_500, 4.0), (petit, 2_500, 1.8)] {
        for &hz in CADENCES {
            let essayer = |retard_us: u32, gain: f64| {
                let mut e = calme(p, 8_000_000, [0.15, -0.12, 0.0]);
                e.retard = (retard_us / (1_000_000 / hz)) as usize;
                e.physique.inertie = e.physique.inertie.map(|i| i / gain);
                voler(&e, hz, &Pilote::new(p, Some(2.0)), None).unwrap()
            };
            let stable = |b: Bilan| b.impact.is_none() && b.agitation < 0.05;
            if !RAPIDE && matches!(hz, 400 | 8000) {
                let limite = |mut haut: u32, gain: bool| {
                    let mut bas = 0;
                    while haut - bas > 1 {
                        let m = (bas + haut) / 2;
                        if stable(if gain {
                            essayer(0, 1. + f64::from(m) / 10.)
                        } else {
                            essayer(m * (1_000_000 / hz), 1.)
                        }) {
                            bas = m
                        } else {
                            haut = m
                        }
                    }
                    bas
                };
                println!(
                    "marges {} {hz} {} us gain {:.1}",
                    p.nom,
                    limite(hz / 30, false) * (1_000_000 / hz),
                    1. + f64::from(limite(70, true)) / 10.
                );
            }
            let nominal = essayer(0, 1.0);
            assert!(stable(nominal) && nominal.agitation < 0.005, "{nominal:?}");
            assert!(stable(essayer(retard_us, 1.0)), "{} {hz} Hz, retard", p.nom);
            assert!(stable(essayer(0, gain)), "{} {hz} Hz, gain", p.nom);
            // The criterion does detect an unstable loop.
            assert!(!stable(essayer(30_000, 1.0)), "{} {hz} Hz, instable", p.nom);
        }
    }
}

/// Any judge failure is blocking.
#[test]
fn campagne_sans_perte_de_controle() {
    for p in TOUS {
        for (hz, vols) in if RAPIDE {
            [(400, 300), (8000, 32)]
        } else {
            [(400, 2000), (8000, 400)]
        } {
            let r = campagne(p, hz, 1, vols, 16);
            for r in &r {
                assert!(r.echec.is_none(), "{} {hz} Hz {r:#?}", p.nom);
            }
            for i in INCIDENTS.into_iter().filter(|_| vols >= 300) {
                assert!(r.iter().any(|r| r.incident == i), "{i:?} jamais tiré");
            }
        }
    }
}

#[test]
fn sans_vibration_aucune_saturation() {
    for p in TOUS {
        for (hz, vols) in if RAPIDE {
            [(400, 100), (8000, 8)]
        } else {
            [(400, 500), (8000, 100)]
        } {
            for i in 0..vols {
                let graine = graine_du_vol(1, i);
                let mut plan = tirer(p, graine);
                plan.essai.capteurs.amplitude_gyro = 0.0;
                plan.essai.capteurs.amplitude_accel = 0.0;
                let b = voler(&plan.essai, hz, &plan.pilote, plan.aide);
                let echec = plan.juger(&b, hz);
                assert!(echec.is_none(), "{} {hz} Hz {graine} {echec:?}", p.nom);
            }
        }
    }
}

#[test]
fn resultat_independant_du_nombre_de_fils() {
    let petit = ParamsDrone::par_nom("petit-drone").unwrap();
    let r = campagne(petit, 400, 9, 64, 1);
    // A result containing NaN would differ from itself: equality reveals it too.
    for fils in [3, 16] {
        assert_eq!(r, campagne(petit, 400, 9, 64, fils));
    }
    assert_eq!(r[10], jouer(petit, 400, r[10].graine));
    assert_ne!(r, campagne(petit, 400, 10, 64, 16));
}

/// The judge must reject a missing reaction: same failure, but flight replayed without it.
#[test]
fn le_juge_refuse_une_panne_ignoree() {
    use simu::campagne::Incident::*;
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let mut vus = 0;
    for i in 0..200 {
        let mut plan = tirer(grand, graine_du_vol(2, i));
        let genres = [RadioLongue, RadioMuette, RadioCourte, RadioInvalide];
        let genres = [
            &genres[..],
            &[GyroFige, PicFort, GyroInvalide, AccelInvalide],
        ]
        .concat();
        if genres.contains(&plan.incident) {
            plan.essai.injecteur = Default::default();
            plan.essai.radio_muette = None;
            let b = voler(&plan.essai, 400, &plan.pilote, None);
            assert_eq!(plan.juger(&b, 400), Some(Echec::MauvaiseReaction));
            vus += 1;
        }
    }
    assert!(vus > 50);
}

fn manche_tenu(p: &'static ParamsDrone, hz: u32, axes: [f64; 3], secondes: u64) -> Bilan {
    let mut pilote = Pilote::new(p, Some(2.0));
    pilote.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 500_000,
        fin_us: u64::MAX,
        axes,
    });
    let e = calme(p, 500_000 + secondes * 1_000_000, [0.0; 3]);
    voler(&e, hz, &pilote, None).unwrap()
}

#[test]
fn inclinaison_bornee_manche_tenu() {
    for hz in [400, 8000] {
        for p in TOUS {
            let b = manche_tenu(p, hz, [0.3, 0.0, 0.0], 4);
            assert_eq!(b.mode, Mode::Pilote);
            assert!(b.inclinaison_max < 0.35, "{} {hz} {b:?}", p.nom);
        }
    }
}

#[test]
fn angles_en_virage_incline() {
    for hz in [400, 8000] {
        for p in TOUS {
            let b = manche_tenu(p, hz, [0.3, 0.0, 1.5], 3);
            assert!(b.erreur_angle_max < 0.04, "{} {hz} {b:?}", p.nom);
        }
    }
}

#[test]
fn descente_sans_radio_du_grand() {
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let mut e = calme(grand, 5_000_000, [0.0; 3]);
    e.radio_muette = Some((500_000, u64::MAX));
    let b = voler(&e, 400, &Pilote::new(grand, Some(2.0)), None).unwrap();
    assert!(b.impact.unwrap() > -3.0, "{b:?}");
}

#[test]
fn le_petit_ne_monte_pas_sans_radio() {
    let petit = ParamsDrone::par_nom("petit-drone").unwrap();
    for hz in [400, 8000] {
        let r = jouer(petit, hz, 3_935_308_148);
        assert_ne!(r.echec, Some(Echec::MonteeSansRadio), "{r:?}");
        // Only the mass changes: 10 % less is enough.
        let mut e = calme(petit, 7_000_000, [0.0; 3]);
        e.physique.masse *= 0.9;
        e.radio_muette = Some((500_000, u64::MAX));
        let b = voler(&e, hz, &Pilote::new(petit, Some(2.0)), None).unwrap();
        assert!(b.altitude_max < 2.1 && b.impact.unwrap() > -4.0, "{b:?}");
    }
}

/// Each stick acts on its axis, in the right direction.
#[test]
fn chaque_manche_agit_sur_son_axe() {
    for hz in [400, 8000] {
        for p in TOUS {
            for axe in 0..3 {
                let mut axes = [0.0; 3];
                axes[axe] = 0.2;
                let fin = manche_tenu(p, hz, axes, 1).fin;
                let [roulis, tangage, _] = fin.angles();
                let vu = [roulis, tangage, fin.omega[2]];
                for (i, v) in vu.iter().enumerate() {
                    let attendu = if i == axe { 0.15..0.27 } else { -0.03..0.03 };
                    assert!(attendu.contains(v), "{} {hz} Hz axe {axe} {vu:?}", p.nom);
                }
            }
        }
    }
}

/// The simulated motor speed falls in the kernel's band, except when it is not measured. At 400 Hz,
/// the small drone's band exceeds half the rate: its filter stays off.
#[test]
fn regime_suivi_en_stationnaire() {
    fn part_suivie<const F: u32>(p: &'static ParamsDrone) -> [f64; 2] {
        let mut e = calme(p, 2_000_000, [0.0; 3]);
        e.regime_perdu = Some((1_500_000, u64::MAX));
        let mut noyau = Noyau::<F>::new(p, [0.0; 3]).unwrap();
        let mut suivis = [0.0; 2];
        let pilote = Pilote::new(p, Some(2.0));
        simuler(&e, F, &mut noyau, &pilote, None, |t| {
            if t.t_us >= 1_000_000 {
                let i = usize::from(t.t_us >= 1_500_000);
                suivis[i] += f64::from(t.sortie.regime_suivi) / f64::from(F / 2);
            }
        })
        .unwrap();
        suivis
    }
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let petit = ParamsDrone::par_nom("petit-drone").unwrap();
    for (p, a_400) in [(grand, 1.0), (petit, 0.0)] {
        for (vu, attendu) in [
            (part_suivie::<400>(p), a_400),
            (part_suivie::<8000>(p), 1.0),
        ] {
            assert!(
                (vu[0] - attendu).abs() < 1e-9 && vu[1] == 0.0,
                "{} {vu:?}",
                p.nom
            );
        }
    }
}

/// A loop made unstable by a delay must be rejected by the campaign.
#[test]
fn le_juge_voit_une_oscillation() {
    use simu::campagne::Incident::Aucun;
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let mut plans = (0..200).map(|i| tirer(grand, graine_du_vol(3, i)));
    let mut plan = plans.find(|plan| plan.incident == Aucun).unwrap();
    plan.essai = calme(grand, 7_000_000, [0.1, 0.0, 0.0]);
    for (retard, attendu) in [(0, None), (10, Some(Echec::Oscillation))] {
        plan.essai.retard = retard;
        let b = voler(&plan.essai, 400, &plan.pilote, None);
        assert_eq!(plan.juger(&b, 400), attendu, "{retard} {b:?}");
    }
}
#[test]
fn dispersion_sans_radio() {
    for p in TOUS {
        let mut meilleur = (0., f64::INFINITY);
        for i in 720..=783 {
            let fraction = f64::from(i) / 1000.;
            let mut pire = 0_f64;
            for (m, t) in [(0.9, 1.15), (1., 1.), (1.1, 0.85 * 0.93)] {
                let mut e = calme(p, 10_000_000, [0.; 3]);
                e.physique.masse *= m;
                e.physique.poussee_max_moteur *= t;
                e.radio_muette = Some((4_000_000, u64::MAX));
                let mut n = Noyau::<400>::avec_descente(p, [0.; 3], fraction).unwrap();
                let b = simu::campagne::observer(&e, 400, &mut n, &Pilote::new(p, Some(2.)), None)
                    .unwrap();
                if i == if p.nom == "grand-drone" { 746 } else { 744 } {
                    assert_eq!(b.montee_sans_radio, 0.);
                    let mut ancien =
                        Noyau::<400>::avec_descente(p, [0.; 3], 0.25 / p.commande_equilibre())
                            .unwrap();
                    let avant = simu::campagne::observer(
                        &e,
                        400,
                        &mut ancien,
                        &Pilote::new(p, Some(2.)),
                        None,
                    )
                    .unwrap();
                    println!("ancien {} {m} {:?}", p.nom, avant.impact);
                    println!(
                        "{} masse {m} impact {:?} montée {}",
                        p.nom, b.impact, b.montee_sans_radio
                    );
                }
                pire = pire.max(-b.impact.unwrap());
                if fraction * 1.15 > 0.9 || b.montee_sans_radio > 0. {
                    pire = f64::INFINITY;
                }
            }
            if pire < meilleur.1 {
                meilleur = (fraction, pire);
            }
        }
        println!("{} {meilleur:?}", p.nom);
        assert_eq!(
            meilleur.0,
            if p.nom == "grand-drone" { 0.746 } else { 0.744 }
        );
        assert!(meilleur.1 < 3.6);
    }
}
#[test]
fn trajectoires() {
    let mut max = 0_f64;
    for p in TOUS {
        for hz in [400, 8000] {
            let mut erreurs = vec![];
            for (d, lacet, biais, fin, angle) in [
                (4, 0., 0., 20, 0.),
                (15, 0., 0., 20, 0.),
                (4, 1.5, 0., 20, 0.),
                (8, 0., 0., 4, 0.),
                (15, 0., 0.01, 20, 0.),
                (4, 0., 0., 0, 0.3),
            ] {
                let mut e = calme(p, 500_000 + d * 1_000_000, [angle, -angle, 0.]);
                e.capteurs.biais_gyro = [biais, -biais, biais];
                let mut pilote = Pilote::new(p, Some(2.));
                pilote.manoeuvres[0] = Some(Manoeuvre {
                    debut_us: 500_000,
                    fin_us: 500_000 + fin * 1_000_000,
                    axes: [0.3, 0., lacet],
                });
                let b = voler(&e, hz, &pilote, None).unwrap();
                assert_eq!(b.mode, Mode::Pilote);
                assert!(b.impact.is_none());
                if biais == 0. {
                    assert!(b.erreur_angle_max < 0.02);
                    if lacet == 0. {
                        assert!(
                            (b.fin.angles()[0] - if fin == 20 { 0.3 } else { 0. }).abs() < 0.02
                        );
                    }
                }
                erreurs.push((b.erreur_angle_max, b.fin.angles()[0]));
                max = max.max(b.erreur_angle_max);
            }
            println!("{} {hz} {erreurs:.5?}", p.nom);
        }
    }
    assert!(max < 0.2);
}
#[test]
fn vibrations() {
    for p in TOUS {
        for hz in [400, 8000] {
            for graine in [2574072546, 1600148816, 1214172697, 1964654005] {
                let r = jouer(p, hz, graine);
                assert_ne!(r.echec, Some(Echec::MoteursSatures), "{r:?}");
            }
        }
    }
}
#[test]
fn incidents_temps() {
    for p in TOUS {
        for hz in [400, 8000] {
            assert!(simu::campagne::incidents_temps(p, hz));
        }
    }
}

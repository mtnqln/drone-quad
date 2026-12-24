//! Le noyau de vol dans la boucle, aux deux cadences extrêmes.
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

/// Sans optimisation, le calcul est vingt fois plus lent : moins de vols et de cadences.
/// Essais complets : `cargo test --release -p simu`.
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

/// Vol incliné au départ, sans vibration, avec un gyro presque parfait (un gyro parfait
/// au repos répéterait la même valeur et passerait pour figé).
fn calme(p: &'static ParamsDrone, duree_us: u64, angles: [f64; 3]) -> Essai {
    let mut e = Essai::new(p, Etat::stationnaire(p, 2.0, angles), duree_us, 1);
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    e.capteurs.bruit_gyro = 1e-5;
    e.capteurs.bruit_accel = 0.0;
    e
}

/// Ce que la boucle supporte avant d'osciller : retard de commande et moteurs plus vifs.
/// Mesuré : 5 à 6,5 ms et un gain de 2,1 à 3,9 pour le petit, 17,5 ms et 5,5 pour le grand.
#[test]
fn marges_de_stabilite() {
    for (p, retard_us, gain) in [(TOUS[0], 12_500, 4.0), (TOUS[1], 2_500, 1.8)] {
        for &hz in CADENCES {
            let essayer = |retard_us: u32, gain: f64| {
                let mut e = calme(p, 8_000_000, [0.15, -0.12, 0.0]);
                e.retard = (retard_us / (1_000_000 / hz)) as usize;
                e.physique.inertie = e.physique.inertie.map(|i| i / gain);
                voler(&e, hz, &Pilote::new(p, Some(2.0)), None).unwrap()
            };
            let stable = |b: Bilan| b.impact.is_none() && b.agitation < 0.05;
            let nominal = essayer(0, 1.0);
            assert!(stable(nominal) && nominal.agitation < 0.005, "{nominal:?}");
            assert!(stable(essayer(retard_us, 1.0)), "{} {hz} Hz, retard", p.nom);
            assert!(stable(essayer(0, gain)), "{} {hz} Hz, gain", p.nom);
            // Le critère voit bien une boucle instable.
            assert!(!stable(essayer(30_000, 1.0)), "{} {hz} Hz, instable", p.nom);
        }
    }
}

/// Dispersion des paramètres, bruit, vibrations et pannes. Aucune oscillation, bascule, chute
/// ni mauvaise réaction. Deux échecs restent admis : des commandes saturées, causées par la
/// vibration comme le montre le test suivant, et la montée sans radio du petit drone.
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
                let attendu = match r.echec {
                    None | Some(Echec::MoteursSatures) => true,
                    // Défaut connu du petit drone, voir plus bas.
                    Some(Echec::MonteeSansRadio) => p.nom == "petit-drone",
                    _ => false,
                };
                assert!(attendu, "{} {hz} Hz {r:#?}", p.nom);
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
                let connu = p.nom == "petit-drone" && echec == Some(Echec::MonteeSansRadio);
                assert!(
                    echec.is_none() || connu,
                    "{} {hz} Hz {graine} {echec:?}",
                    p.nom
                );
            }
        }
    }
}

#[test]
fn resultat_independant_du_nombre_de_fils() {
    let r = campagne(TOUS[1], 400, 9, 64, 1);
    // Un résultat contenant NaN serait différent de lui-même : l'égalité le révèle aussi.
    for fils in [3, 16] {
        assert_eq!(r, campagne(TOUS[1], 400, 9, 64, fils));
    }
    assert_eq!(r[10], jouer(TOUS[1], 400, r[10].graine));
    assert_ne!(r, campagne(TOUS[1], 400, 10, 64, 16));
}

/// Le juge doit refuser une réaction absente : même panne, mais vol rejoué sans elle.
#[test]
fn le_juge_refuse_une_panne_ignoree() {
    use simu::campagne::Incident::*;
    let mut vus = 0;
    for i in 0..200 {
        let mut plan = tirer(TOUS[0], graine_du_vol(2, i));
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

/// DÉFAUT CONNU du noyau, constaté ici pour ne pas l'oublier. En vol incliné,
/// l'accéléromètre ne voit presque que la poussée et indique « à plat ». Le filtre de 2 s
/// ramène l'angle estimé vers zéro et le drone penche de plus en plus.
/// À remplacer par la borne inverse quand l'estimateur sera corrigé.
#[test]
fn defaut_connu_inclinaison_qui_augmente_manche_tenu() {
    for hz in [400, 8000] {
        for (p, vrai) in [(TOUS[0], 0.6), (TOUS[1], 0.5)] {
            let b = manche_tenu(p, hz, [0.3, 0.0, 0.0], 4);
            assert_eq!(b.mode, Mode::Pilote);
            assert!(b.inclinaison_max > vrai, "corrigé ? {} {hz} {b:?}", p.nom);
        }
    }
}

/// DÉFAUT CONNU : l'estimateur ajoute les vitesses du corps aux angles sans les coupler.
/// En virage incliné, roulis et tangage estimés deviennent faux de plus de 0,4 rad.
#[test]
fn defaut_connu_angles_faux_en_virage_incline() {
    for hz in [400, 8000] {
        for p in TOUS {
            let b = manche_tenu(p, hz, [0.3, 0.0, 1.5], 3);
            assert!(b.erreur_angle_max > 0.4, "corrigé ? {} {hz} {b:?}", p.nom);
        }
    }
}

/// LIMITE CONNUE : la descente sans radio utilise 0,25 de gaz pour les deux drones. Le grand
/// a besoin de 0,35 pour tenir en l'air : depuis 2 m il touche le sol à plus de 3 m/s.
#[test]
fn limite_connue_descente_sans_radio_rapide() {
    let mut e = calme(TOUS[0], 5_000_000, [0.0; 3]);
    e.radio_muette = Some((500_000, u64::MAX));
    let b = voler(&e, 400, &Pilote::new(TOUS[0], Some(2.0)), None).unwrap();
    assert!(b.impact.unwrap() < -3.0, "corrigé ? {b:?}");
}

/// DÉFAUT CONNU : ce même gaz de 0,25 est presque l'équilibre du petit drone (0,263). S'il est
/// un peu plus léger ou plus puissant que prévu, il monte sans radio, puis tombe à la coupure.
#[test]
fn defaut_connu_le_petit_monte_sans_radio() {
    for hz in [400, 8000] {
        let r = jouer(TOUS[1], hz, 3_935_308_148);
        assert_eq!(r.echec, Some(Echec::MonteeSansRadio), "corrigé ? {r:?}");
        // Seule la masse change : 10 % de moins suffisent.
        let mut e = calme(TOUS[1], 7_000_000, [0.0; 3]);
        e.physique.masse *= 0.9;
        e.radio_muette = Some((500_000, u64::MAX));
        let b = voler(&e, hz, &Pilote::new(TOUS[1], Some(2.0)), None).unwrap();
        assert!(
            b.altitude_max > 2.5 && b.impact.unwrap() < -4.0,
            "corrigé ? {b:?}"
        );
    }
}

/// Chaque manche agit sur son axe, dans le bon sens.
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
                    // La consigne est dépassée d'environ 0,05 en 1 s, voir le défaut connu.
                    let attendu = if i == axe { 0.15..0.27 } else { -0.03..0.03 };
                    assert!(attendu.contains(v), "{} {hz} Hz axe {axe} {vu:?}", p.nom);
                }
            }
        }
    }
}

/// Le régime simulé tombe dans la bande du noyau, sauf quand il n'est pas mesuré. À 400 Hz,
/// la bande du petit drone dépasse la moitié de la cadence : son filtre reste coupé.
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
    for (p, a_400) in [(TOUS[0], 1.0), (TOUS[1], 0.0)] {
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

/// Une boucle rendue instable par un retard doit être refusée par la campagne.
#[test]
fn le_juge_voit_une_oscillation() {
    use simu::campagne::Incident::Aucun;
    let mut plans = (0..200).map(|i| tirer(TOUS[0], graine_du_vol(3, i)));
    let mut plan = plans.find(|plan| plan.incident == Aucun).unwrap();
    plan.essai = calme(TOUS[0], 7_000_000, [0.1, 0.0, 0.0]);
    for (retard, attendu) in [(0, None), (10, Some(Echec::Oscillation))] {
        plan.essai.retard = retard;
        let b = voler(&plan.essai, 400, &plan.pilote, None);
        assert_eq!(plan.juger(&b, 400), attendu, "{retard} {b:?}");
    }
}

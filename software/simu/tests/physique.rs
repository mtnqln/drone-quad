use simu::{
    alea::Alea,
    boucle::{simuler, Essai, RETARD_MAX},
    capteurs::{Capteurs, ConfigCapteurs, Injecteur, Panne, TypePanne},
    controleur::Fixe,
    diagnostic::{analyser, pic_spectral},
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params_generes::TOUS,
    pilote::Pilote,
};

/// Un type `Copy` ne peut pas posséder de mémoire allouée : la compilation prouve que la
/// boucle n'en transporte pas. Le noyau, `no_std` sans `alloc`, ne peut pas en demander.
#[test]
fn boucle_sans_allocation() {
    fn copiable<T: Copy>() {}
    copiable::<Dynamique>();
    copiable::<Capteurs>();
    copiable::<Injecteur>();
    copiable::<Essai>();
    copiable::<Pilote>();
    copiable::<Alea>();
    copiable::<simu::aide::Aide>();
}

/// La commande reste constante pendant un tour. On joue une seconde de commandes agitées,
/// avec le pas de la boucle à 400 Hz puis avec un pas vingt fois plus fin (8 kHz).
#[test]
fn pas_de_la_physique_suffisant() {
    for p in TOUS {
        let depart = Etat::stationnaire(p, 5.0, [0.3, -0.2, 1.0]);
        let finir = |division: u32| {
            let mut alea = Alea::new(5);
            let dt = 0.0025 / f64::from(division);
            let mut d = Dynamique::new(ParamsPhysique::nominal(p), depart, dt).unwrap();
            for _ in 0..400 {
                let c = [(); 4].map(|_| p.commande_equilibre() + alea.entre(-0.1, 0.1));
                for _ in 0..division {
                    d.pas(c).unwrap();
                }
            }
            *d.etat()
        };
        let ecart = |a: Etat, b: Etat| {
            let ecarts =
                |x: [f64; 3], y: [f64; 3]| (0..3).map(|i| (x[i] - y[i]).abs()).fold(0.0, f64::max);
            [
                ecarts(a.position, b.position),
                ecarts(a.angles(), b.angles()),
            ]
        };
        let (gros, fin) = (finir(1), finir(20));
        let e = ecart(gros, fin);
        println!("{} : {:.1e} m, {:.1e} rad", p.nom, e[0], e[1]);
        // Bien en dessous du bruit des capteurs (0,004 rad/s et 0,05 m/s²).
        assert!(e[0] < 1e-5 && e[1] < 1e-5, "{e:?}");
    }
}

#[test]
fn chute_libre_et_vitesse_limite() {
    let p = TOUS[0];
    let mut physique = ParamsPhysique::nominal(p);
    physique.trainee = 0.0;
    let mut depart = Etat::stationnaire(p, 100.0, [0.0; 3]);
    depart.poussees = [0.0; 4];
    let mut d = Dynamique::new(physique, depart, 0.001).unwrap();
    assert_eq!(d.force(), [0.0; 3]);
    for _ in 0..1000 {
        d.pas([0.0; 4]).unwrap();
    }
    assert!((d.etat().position[2] - (100.0 - 0.5 * 9.81)).abs() < 1e-9);
    // Puis il se pose sans traverser le sol, et n'en repart qu'avec assez de poussée.
    for _ in 0..5000 {
        d.pas([0.0; 4]).unwrap();
    }
    assert!(d.etat().au_sol && d.etat().position[2] == 0.0);
    let eq = p.commande_equilibre();
    for (gaz, au_sol) in [(0.99 * eq, true), (1.01 * eq, false)] {
        for _ in 0..1000 {
            d.pas([gaz; 4]).unwrap();
        }
        assert_eq!(d.etat().au_sol, au_sol);
    }
}

#[test]
fn entrees_invalides_refusees() {
    let p = TOUS[1];
    let bon = ParamsPhysique::nominal(p);
    let e = Etat::default();
    for dt in [0.0, -0.001, f64::NAN, f64::INFINITY] {
        assert!(Dynamique::new(bon, e, dt).is_err(), "{dt}");
    }
    let change: [fn(&mut ParamsPhysique); 7] = [
        |p| p.masse = 0.0,
        |p| p.inertie[1] = -1.0,
        |p| p.bras = f64::NAN,
        |p| p.poussee_max_moteur = 0.0,
        |p| p.tau_moteur = -1.0,
        |p| p.facteurs[3] = -0.1,
        |p| p.vent[0] = f64::INFINITY,
    ];
    for (i, f) in change.iter().enumerate() {
        let mut x = bon;
        f(&mut x);
        assert_eq!(
            Dynamique::new(x, e, 0.001).err(),
            Some(Erreur::Parametre),
            "cas {i}"
        );
    }
    let mut d = Dynamique::new(bon, e, 0.001).unwrap();
    let avant = *d.etat();
    for c in [-0.001, 1.001, f64::NAN, f64::INFINITY] {
        assert_eq!(d.pas([0.5, 0.5, c, 0.5]), Err(Erreur::Commande));
    }
    assert_eq!(*d.etat(), avant);
    let essai = Essai::new(p, e, 1_000_000, 1);
    let lancer = |essai: &Essai, hz| {
        let pilote = Pilote::new(p, None);
        simuler(essai, hz, &mut Fixe([0.0; 4]), &pilote, None, |_| ()).is_ok()
    };
    assert!(lancer(&essai, 400));
    assert!(!lancer(&essai, 0) && !lancer(&essai, 300));
    let trop = Essai {
        retard: RETARD_MAX + 1,
        ..essai
    };
    assert!(!lancer(&trop, 400));
}

#[test]
fn retard_et_capteur_lent() {
    let p = TOUS[0];
    // Commande maximale retardée de 10 tours : poussée nulle pendant 10 tours exactement.
    let mut essai = Essai::new(p, Etat::default(), 50_000, 1);
    essai.retard = 10;
    let pilote = Pilote::new(p, None);
    let mut premier = None;
    simuler(&essai, 1000, &mut Fixe([1.0; 4]), &pilote, None, |t| {
        if t.apres.poussees[0] > 0.0 {
            premier.get_or_insert(t.t_us);
        }
    })
    .unwrap();
    assert_eq!(premier, Some(10_000));

    let mut essai = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 100_000, 1);
    essai.imu_hz = 1000;
    let mut lues = Vec::new();
    simuler(&essai, 8000, &mut Fixe([0.3; 4]), &pilote, None, |t| {
        lues.push(t.imu.gyro[0].to_bits());
    })
    .unwrap();
    assert_eq!(lues.len(), 800);
    lues.dedup();
    assert_eq!(lues.len(), 100);
}

#[test]
fn raie_des_rotors_visible() {
    let p = TOUS[1];
    let mut essai = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 1_000_000, 3);
    essai.capteurs = ConfigCapteurs {
        // Le mode du châssis est éloigné : seule la raie à 200 Hz doit dominer.
        ponderation_gyro: [1.0; 3],
        part_rotor: 3.0,
        ..essai.capteurs
    };
    let mut gyro = Vec::new();
    let pilote = Pilote::new(p, None);
    let eq = [p.commande_equilibre(); 4];
    simuler(&essai, 1000, &mut Fixe(eq), &pilote, None, |t| {
        gyro.push(t.imu.gyro[2]);
    })
    .unwrap();
    let (f, rapport) = pic_spectral(&gyro, 1000.0).unwrap();
    assert!((f - 200.0).abs() <= 1.0 && rapport > 20.0, "{f} {rapport}");
}

#[test]
fn diagnostic_refuse_un_mauvais_signal() {
    let p = TOUS[0];
    assert!(analyser(p, &[0.0; 63], 400.0).is_none());
    assert!(analyser(p, &[0.0; 64], 400.0).is_some());
    for fs in [20.0, 0.0, f64::NAN] {
        assert!(analyser(p, &[0.0; 64], fs).is_none());
    }
    let mut x = [0.0; 64];
    x[5] = f64::NAN;
    assert!(analyser(p, &x, 400.0).is_none());
}

#[test]
fn fenetre_de_panne() {
    let p = Panne::new(TypePanne::GyroPic, 100, 200);
    let actives = [99, 100, 199, 200].map(|t| p.est_active(t));
    assert_eq!(actives, [false, true, true, false]);
}

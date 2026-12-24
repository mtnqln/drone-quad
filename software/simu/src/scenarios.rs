//! The seven physical scenarios of `scenarios.py`, then test flights with the kernel.
use crate::{
    aide::{Aide, Genre},
    boucle::{simuler, Essai},
    campagne::{voler, Bilan},
    capteurs::{Injecteur, Panne, TypePanne},
    controleur::{Fixe, Mode},
    diagnostic::pic_spectral,
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params::ParamsDrone,
    pilote::{Manoeuvre, Pilote},
    V3, V4,
};

pub struct Scenario {
    pub nom: &'static str,
    pub graine: u64,
    pub reussi: bool,
    pub observe: Vec<(&'static str, f64)>,
}

const HZ: u32 = 400;

/// Open-loop flight at 400 Hz, recorded at each step: state then measurements.
fn noter(essai: &Essai, commandes: V4) -> Result<Vec<Note>, Erreur> {
    let mut notes = Vec::new();
    let mut pilote = Pilote::new(essai.drone, None);
    pilote.gaz_bas_us = 0;
    simuler(essai, HZ, &mut Fixe(commandes), &pilote, None, |t| {
        notes.push(Note {
            t_us: t.t_us,
            etat: *t.apres,
            gyro: t.imu.gyro,
            accel: t.imu.accel,
            imu_valide: t.imu.valide,
            lien_ok: t.radio.lien_ok,
            gaz: t.radio.gaz,
        });
    })?;
    Ok(notes)
}

#[derive(Clone, Copy, PartialEq)]
struct Note {
    t_us: u64,
    etat: Etat,
    gyro: V3,
    accel: V3,
    imu_valide: bool,
    lien_ok: bool,
    gaz: f64,
}

pub fn physiques(p: &'static ParamsDrone) -> Result<Vec<Scenario>, Erreur> {
    let eq = p.commande_equilibre();
    let vol = Etat::stationnaire(p, 2.0, [0.0; 3]);
    let mut out = Vec::new();
    let mut noter_scenario = |nom, graine, reussi, observe: &[(&'static str, f64)]| {
        out.push(Scenario {
            nom,
            graine,
            reussi,
            observe: observe.to_vec(),
        });
    };

    let sol = noter(&Essai::new(p, Etat::default(), 1_000_000, 101), [0.0; 4])?;
    let z = |f: fn(f64, f64) -> f64| sol.iter().map(|n| n.etat.position[2]).fold(0.0, f);
    let pose = sol.iter().all(|n| n.etat.au_sol);
    noter_scenario(
        "repos_au_sol",
        101,
        pose && z(f64::min) == 0.0 && z(f64::max) == 0.0,
        &[
            ("z_min_m", z(f64::min)),
            ("z_max_m", z(f64::max)),
            ("au_sol", f64::from(pose)),
        ],
    );

    let notes = noter(&Essai::new(p, vol, 2_000_000, 102), [eq; 4])?;
    let fin = notes[notes.len() - 1].etat.position[2];
    let angles = notes.iter().flat_map(|n| n.etat.angles());
    let derive = angles.map(f64::abs).fold(0.0, f64::max);
    let poussees = notes.iter().flat_map(|n| n.etat.poussees);
    let poussee = poussees.fold(0.0, f64::max);
    noter_scenario(
        "stationnaire_equilibre",
        102,
        (fin - 2.0).abs() < 1e-4 && derive < 1e-6 && poussee <= p.poussee_max_chassis_n,
        &[
            ("altitude_finale_m", fin),
            ("derive_attitude_max_rad", derive),
            ("poussee_max_observee_N", poussee),
        ],
    );

    const DELTA: f64 = 0.05;
    let tourner = |axe: usize, signes: V4| -> Result<f64, Erreur> {
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), vol, 1.0 / f64::from(HZ))?;
        for _ in 0..20 {
            d.pas(signes.map(|s| eq + s * DELTA))?;
        }
        Ok(d.etat().omega[axe])
    };
    let r = [
        tourner(0, [-1.0, -1.0, 1.0, 1.0])?,
        tourner(1, [1.0, -1.0, 1.0, -1.0])?,
        tourner(2, [1.0, -1.0, -1.0, 1.0])?,
    ];
    noter_scenario(
        "signes_couples_quad_x_flu",
        103,
        r.iter().all(|v| *v > 0.0),
        &[("roulis_p", r[0]), ("tangage_q", r[1]), ("lacet_r", r[2])],
    );

    let mut e = Essai::new(p, vol, 150_000, 104);
    e.physique.facteurs = [0.5, 1.0, 1.0, 1.0];
    let panne = noter(&e, [eq; 4])?;
    let o = panne[panne.len() - 1].etat.omega;
    noter_scenario(
        "panne_moteur_partielle_m1",
        104,
        o[0] > 0.2 && o[1] < -0.2 && o[2] < -0.01,
        &[("p_rad_s", o[0]), ("q_rad_s", o[1]), ("r_rad_s", o[2])],
    );

    let gyro: Vec<f64> = notes.iter().map(|n| n.gyro[0]).collect();
    let (f, rapport) = pic_spectral(&gyro, f64::from(HZ)).ok_or(Erreur::Parametre)?;
    noter_scenario(
        "vibration_structurale_fft",
        102,
        (f - p.premier_mode_vibration_hz).abs() <= 1.0 && rapport >= 20.0,
        &[("frequence_pic_hz", f), ("snr", rapport)],
    );

    let fenetre = |i: u64| (100_000 * (i + 1), 100_000 * (i + 1) + 50_000);
    let genres = [
        TypePanne::PerteRadio,
        TypePanne::RadioInvalide,
        TypePanne::GyroFige,
        TypePanne::GyroPic,
        TypePanne::GyroInvalide,
        TypePanne::AccelInvalide,
    ];
    let mut pannes = [Panne::new(TypePanne::GyroPic, 0, 1); 6];
    for (i, (p, genre)) in pannes.iter_mut().zip(genres).enumerate() {
        let (debut, fin) = fenetre(i as u64);
        *p = Panne::new(genre, debut, fin);
        p.amplitude = 30.0;
    }
    let mut e = Essai::new(p, vol, 750_000, 106);
    e.injecteur = Injecteur::new(&pannes);
    let notes = noter(&e, [eq; 4])?;
    let compter = |i: u64, f: &dyn Fn(&Note) -> bool| {
        let (a, b) = fenetre(i);
        let dedans = notes.iter().filter(|n| (a..b).contains(&n.t_us) && f(n));
        dedans.count() as f64
    };
    let nan = |v: &V3| v.iter().all(|x| x.is_nan());
    let mut figes: Vec<_> = notes
        .iter()
        .filter(|n| (300_000..350_000).contains(&n.t_us))
        .map(|n| n.gyro.map(f64::to_bits))
        .collect();
    figes.dedup();
    let vu = [
        ("perte_radio", compter(0, &|n| !n.lien_ok)),
        ("radio_invalide", compter(1, &|n| n.gaz.is_nan())),
        ("gyro_fige_valeurs_uniques", figes.len() as f64),
        (
            "gyro_pic",
            compter(3, &|n| n.gyro.iter().any(|v| v.abs() > 20.0)),
        ),
        (
            "gyro_invalide",
            compter(4, &|n| !n.imu_valide && nan(&n.gyro)),
        ),
        (
            "accel_invalide",
            compter(5, &|n| !n.imu_valide && nan(&n.accel)),
        ),
    ];
    noter_scenario(
        "injection_pannes_radio_imu",
        106,
        vu.iter()
            .enumerate()
            .all(|(i, (_, v))| *v == if i == 2 { 1.0 } else { 20.0 }),
        &vu,
    );

    let e = Essai::new(p, vol, 500_000, 107);
    let identique = noter(&e, [eq; 4])? == noter(&e, [eq; 4])?;
    noter_scenario(
        "reproductibilite_graine_fixe",
        107,
        identique,
        &[("identique_bit_a_bit", f64::from(identique))],
    );
    Ok(out)
}

/// Reference test flights of the kernel, with noise and chassis vibration.
pub fn noyau(p: &'static ParamsDrone, hz: u32) -> Result<Vec<Scenario>, Erreur> {
    let mut out = Vec::new();
    let mut essayer = |nom,
                       graine,
                       prepare: &dyn Fn(&mut Essai, &mut Pilote) -> Option<Aide>,
                       attendu: &dyn Fn(&Bilan) -> bool|
     -> Result<(), Erreur> {
        let mut e = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 3_000_000, graine);
        let mut pilote = Pilote::new(p, Some(2.0));
        let aide = prepare(&mut e, &mut pilote);
        let b = voler(&e, hz, &pilote, aide)?;
        let sain = !b.commande_invalide && !b.moteurs_apres_arret;
        out.push(Scenario {
            nom,
            graine,
            reussi: sain && attendu(&b),
            observe: vec![
                ("altitude_m", b.fin.position[2]),
                ("inclinaison_max_rad", b.inclinaison_max),
                ("rotation_finale_rad_s", b.agitation),
            ],
        });
        Ok(())
    };
    let stable = |b: &Bilan| {
        let [roulis, tangage, _] = b.fin.angles();
        b.mode == Mode::Pilote
            && b.agitation < 0.1
            && roulis.abs().max(tangage.abs()) < 0.05
            && (b.fin.position[2] - 2.0).abs() < 0.3
    };
    let en_vol = |b: &Bilan| stable(b) && b.descente_us.is_none();
    let panne = |e: &mut Essai, genre, fin_us, amplitude| {
        let mut x = Panne::new(genre, 1_000_000, fin_us);
        x.amplitude = amplitude;
        e.injecteur = Injecteur::new(&[x]);
        None
    };
    let aide = |pilote: &mut Pilote, genre| {
        pilote.aide_us = Some((500_000, u64::MAX));
        Some(Aide::new(p, genre))
    };

    essayer(
        "redressement",
        201,
        &|e, _| {
            e.depart = Etat::stationnaire(p, 2.0, [0.15, -0.12, 0.0]);
            None
        },
        &en_vol,
    )?;
    essayer(
        "decollage",
        202,
        &|e, _| {
            e.depart = Etat::default();
            e.duree_us = 5_000_000;
            None
        },
        &en_vol,
    )?;
    for (nom, graine, part) in [
        ("mode_chassis_moins_15_pct", 203, 0.85),
        ("mode_chassis_plus_15_pct", 204, 1.15),
    ] {
        let regler = |e: &mut Essai, _: &mut Pilote| {
            e.capteurs.frequence_vibration_hz *= part;
            None
        };
        essayer(nom, graine, &regler, &en_vol)?;
    }
    essayer(
        "vibration_des_rotors",
        205,
        &|e, _| {
            e.capteurs.part_rotor = 1.0;
            None
        },
        &en_vol,
    )?;
    essayer(
        "manche_puis_neutre",
        206,
        &|_, pilote| {
            pilote.manoeuvres[0] = Some(Manoeuvre {
                debut_us: 500_000,
                fin_us: 1_000_000,
                axes: [0.3, -0.2, 0.0],
            });
            None
        },
        &|b| b.mode == Mode::Pilote && b.agitation < 0.1 && b.inclinaison_max > 0.25,
    )?;
    essayer(
        "radio_perdue_200_ms",
        207,
        &|e, _| panne(e, TypePanne::PerteRadio, 1_200_000, 0.0),
        &|b| stable(b) && b.descente_us == Some(1_000_000),
    )?;
    essayer(
        "radio_perdue_puis_coupure",
        208,
        &|e, _| {
            e.duree_us = 4_500_000;
            panne(e, TypePanne::PerteRadio, u64::MAX, 0.0)
        },
        &|b| b.coupure_us == Some(4_000_000),
    )?;
    for (nom, graine, genre, amplitude, limite) in [
        ("gyro_fige", 209, TypePanne::GyroFige, 0.0, 1_050_000),
        ("pic_gyro_40", 210, TypePanne::GyroPic, 40.0, 1_000_000),
        (
            "gyro_invalide",
            211,
            TypePanne::GyroInvalide,
            0.0,
            1_000_000,
        ),
        (
            "accel_invalide",
            212,
            TypePanne::AccelInvalide,
            0.0,
            1_000_000,
        ),
    ] {
        essayer(
            nom,
            graine,
            &|e, _| panne(e, genre, 1_100_000, amplitude),
            &|b| {
                b.mode == Mode::Arret
                    && b.arret_us
                        .is_some_and(|t| (1_000_000..=limite).contains(&t))
            },
        )?;
    }
    essayer(
        "aide_stationnaire",
        213,
        &|_, pilote| aide(pilote, Genre::Stationnaire { altitude: 2.0 }),
        &|b| en_vol(b) && b.aide_suivie,
    )?;
    for (nom, graine, genre) in [
        (
            "aide_figee",
            214,
            Genre::Figee {
                date_s: None,
                apres: 0,
            },
        ),
        ("aide_nan", 215, Genre::NonFinie { infini: false }),
        ("aide_infinie", 216, Genre::NonFinie { infini: true }),
        ("aide_plantee", 217, Genre::Plantee),
    ] {
        essayer(nom, graine, &|_, pilote| aide(pilote, genre), &|b| {
            en_vol(b) && !b.aide_suivie
        })?;
    }
    essayer(
        "aide_extreme_une_seconde",
        218,
        &|_, pilote| {
            let a = aide(pilote, Genre::Extreme);
            pilote.aide_us = Some((500_000, 1_500_000));
            a
        },
        // The helper demands 180°: the kernel clamps it to 0.25 rad per axis.
        &|b| b.mode == Mode::Pilote && b.aide_suivie && b.inclinaison_max < 0.7,
    )?;
    Ok(out)
}

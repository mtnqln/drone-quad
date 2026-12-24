//! Scénarios de sécurité historiques de simulation/backtest.py, au pas de 2,5 ms.
use simu::{
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne::*},
    controleur::*,
    modele::Etat,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
};

struct Rejeu(Noyau<400>, bool);
impl Controleur for Rejeu {
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        let t = m.temps_us;
        let aide = self.1.then(|| Consigne {
            age_us: if (450_000..950_000).contains(&t) {
                (t - 450_000) as i64
            } else {
                0
            },
            active: true,
            axes: [
                if (950_000..1_100_000).contains(&t) {
                    f64::NAN
                } else {
                    0.02
                },
                0.,
                0.,
            ],
            gaz: r.unwrap().gaz,
        });
        self.0.pas(m, r, aide)
    }
}
#[test]
fn historique() {
    for p in TOUS {
        // Fréquences de charger_specs(...).frequences_rejeu_hz du 24 décembre.
        let frequences = if p.nom == "grand-drone" {
            [63., 68., 70., 77., 80.]
        } else {
            [38.25, 42.75, 45., 47.25, 51.75]
        };
        for graine in [201, 202, 203, 210, 211, 212, 213, 214, 215, 216, 220] {
            let angles = if graine % 2 == 1 {
                [0.15, -0.12, 0.]
            } else {
                [-0.12, 0.15, 0.]
            };
            let panne = match graine {
                210 | 211 => Some(PerteRadio),
                212 => Some(RadioInvalide),
                213 => Some(GyroFige),
                214 => Some(GyroPic),
                215 => Some(GyroInvalide),
                216 => Some(AccelInvalide),
                _ => None,
            };
            for &hz in if graine <= 203 {
                &frequences[..]
            } else {
                std::slice::from_ref(&p.premier_mode_vibration_hz)
            } {
                let mut e = Essai::new(
                    p,
                    Etat::stationnaire(p, 2., angles),
                    if graine == 210 { 3_600_000 } else { 2_000_000 },
                    graine,
                );
                e.periode_us = 2500;
                e.capteurs.frequence_vibration_hz = hz;
                let mut pilote = Pilote::new(p, None);
                if let Some(genre) = panne {
                    let mut f = Panne::new(
                        genre,
                        400_000,
                        if matches!(graine, 211 | 212) {
                            600_000
                        } else {
                            u64::MAX
                        },
                    );
                    f.amplitude = 80.;
                    e.injecteur = Injecteur::new(&[f]);
                } else {
                    pilote.manoeuvres[0] = Some(Manoeuvre {
                        debut_us: 250_000,
                        fin_us: 450_000,
                        axes: [0.05, -0.03, 0.15],
                    });
                }
                if graine == 220 {
                    pilote.aide_us = Some((100_000, 1_500_000));
                }
                let mut c = Rejeu(Noyau::new(p, angles).unwrap(), graine == 220);
                let mut precedent = [0.; 3];
                simuler(&e, 400, &mut c, &pilote, None, |tour| {
                    let t = tour.t_us;
                    let s = tour.sortie;
                    let mode = match graine {
                        210 if t >= 3_400_000 => Mode::Coupure,
                        210 if t >= 400_000 => Mode::Descente,
                        211 | 212 if (400_000..600_000).contains(&t) => Mode::Descente,
                        213 if t >= 445_000 => Mode::Arret,
                        214..=216 if t >= 400_000 => Mode::Arret,
                        _ => Mode::Pilote,
                    };
                    assert_eq!(s.mode, mode, "{graine} {t}");
                    assert_eq!(
                        s.aide_suivie,
                        graine == 220
                            && matches!(t,100_000..250_000|450_000..=650_000|1_100_000..1_500_000)
                    );
                    assert!(s.moteurs.iter().all(|u| (0.0..=1.).contains(u)));
                    assert!(tour
                        .apres
                        .poussees
                        .iter()
                        .all(|v| *v <= p.poussee_max_chassis_n));
                    if matches!(mode, Mode::Arret | Mode::Coupure) {
                        assert_eq!(s.moteurs, [0.; 4]);
                    }
                    if graine == 214 && t >= 400_000 {
                        assert_eq!(s.angles, precedent);
                    }
                    precedent = s.angles;
                    if panne.is_none() {
                        assert!(!tour.apres.au_sol);
                        if t >= 1_500_000 {
                            assert!(tour.apres.angles()[..2].iter().all(|x| x.abs() < 0.05));
                        }
                    }
                })
                .unwrap();
            }
        }
    }
}

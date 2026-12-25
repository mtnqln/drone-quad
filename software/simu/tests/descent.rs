use simu::{
    boucle::{simuler, Essai},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Effects, Power},
    modele::Etat,
    params_generes::TOUS,
    pilote::Pilote,
    study::trim,
};

fn landing<const F: u32>(effects: Effects) {
    for p in TOUS {
        for z in [5., 20.] {
            for bias in [-0.2, 0.2] {
                let mut e = Essai::new(p, Etat::stationnaire(p, z, [0.; 3]), 12_000_000, 1);
                e.physique.effects = effects;
                e.power = Some(Power::severe(0.2));
                e.radio_muette = Some((2_000_000, u64::MAX));
                e.capteurs.biais_accel[2] = bias;
                let mut pilot = Pilote::new(p, Some(z));
                trim(&mut pilot, e.power);
                let mut kernel = Noyau::<F>::new(p, [0.; 3]).unwrap();
                let mut ground = None;
                let mut cut = None;
                simuler(&e, F, &mut kernel, &pilot, None, |t| {
                    if t.sortie.mode == Mode::Descente {
                        assert_ne!(t.sortie.moteurs, [0.; 4]);
                        assert!(t.avant.position[2] < z + 0.1);
                    }
                    if t.apres.au_sol && ground.is_none() {
                        ground = Some(t.t_us);
                        assert!(
                            -t.avant.vitesse[2] < if z == 5. { 6. } else { 10. },
                            "{:?}",
                            t.avant
                        );
                    }
                    assert_ne!(t.sortie.mode, Mode::Arret);
                    if t.sortie.mode == Mode::Coupure {
                        assert!(t.avant.au_sol);
                        assert_eq!(t.sortie.moteurs, [0.; 4]);
                        cut.get_or_insert(t.t_us);
                    }
                })
                .unwrap();
                assert!(cut.unwrap() - ground.unwrap() <= 3_000_000);
            }
        }
    }
}
#[test]
fn weak_pack_landing() {
    landing::<400>(Effects::default());
    landing::<8000>(Effects::default());
}

// Simulate an abrupt voltage recovery from 10.5 V to 12.6 V on a
// linear motor. The kernel gets no voltage or altitude signal.
struct Recovery<const F: u32>(Noyau<F>);
impl<const F: u32> Controleur for Recovery<F> {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut out = self.0.pas(m, radio, aide);
        if m.temps_us < 3_000_000 {
            out.moteurs = out.moteurs.map(|u| u * (10.5_f64 / 12.6).powi(2));
        }
        out
    }
}

fn recovery<const F: u32>() {
    for p in TOUS {
        let mut e = Essai::new(p, Etat::stationnaire(p, 10., [0.; 3]), 10_000_000, 42);
        e.radio_muette = Some((2_000_000, u64::MAX));
        e.physique.masse *= 0.9;
        e.capteurs.biais_accel[2] = -0.2;
        let mut pilot = Pilote::new(p, Some(10.));
        pilot.equilibre *= 0.9 * (12.6_f64 / 10.5).powi(2);
        let mut kernel = Recovery(Noyau::<F>::new(p, [0.; 3]).unwrap());
        let mut entry = None;
        let mut cut = false;
        simuler(&e, F, &mut kernel, &pilot, None, |t| {
            if t.sortie.mode == Mode::Descente {
                let start = *entry.get_or_insert(t.avant.position[2]);
                assert!(t.apres.position[2] <= start + 0.01);
                assert_ne!(t.sortie.moteurs, [0.; 4]);
            }
            if t.sortie.mode == Mode::Coupure {
                assert!(t.avant.au_sol);
                cut = true;
            }
        })
        .unwrap();
        assert!(entry.is_some() && cut);
    }
}
#[test]
fn light_airframe_voltage_recovery() {
    recovery::<400>();
    recovery::<8000>();
}

#[test]
fn bouncing_on_a_slope() {
    for effects in [
        Effects {
            landing: true,
            ..Effects::default()
        },
        Effects::ALL,
    ] {
        landing::<400>(effects);
        landing::<8000>(effects);
    }
}

#[test]
fn bouncing_after_sustained_radio_loss() {
    use simu::campagne::{tirer, voler};
    for hz in [400, 8000] {
        let landing = Effects {
            landing: true,
            ..Effects::default()
        };
        // The last case used to time out mid-bounce at 400 Hz.
        for (seed, effects, seconds) in [
            (3782962452, landing, 7),
            (3782962452, Effects::ALL, 7),
            (725159701, landing, 15),
        ] {
            let mut plan = tirer(TOUS[0], seed);
            plan.essai.physique.effects = effects;
            plan.essai.duree_us = seconds * 1_000_000;
            let b = voler(&plan.essai, hz, &plan.pilote, plan.aide);
            assert_eq!(plan.juger(&b, hz), None, "{b:?}");
            let b = b.unwrap();
            assert!(b.coupure_us.unwrap() - b.descente_us.unwrap() < 5_000_000);
        }
    }
}

/// A knock in the air, seen by the accelerometer only, `at_us` microseconds after the start.
struct Knock<const F: u32>(Noyau<F>, u64);
impl<const F: u32> Controleur for Knock<F> {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut m = *m;
        if (self.1..self.1 + 10_000).contains(&m.temps_us) {
            m.accel[0] += 70.;
            m.accel[2] += 140.;
        }
        self.0.pas(&m, radio, aide)
    }
}

fn impact<const F: u32>(p: &'static simu::params::ParamsDrone, at_us: u64) -> f64 {
    let mut e = Essai::new(p, Etat::stationnaire(p, 5., [0.; 3]), 8_000_000, 1);
    e.radio_muette = Some((2_000_000, u64::MAX));
    let mut kernel = Knock::<F>(Noyau::new(p, [0.; 3]).unwrap(), at_us);
    let mut speed = None;
    simuler(&e, F, &mut kernel, &Pilote::new(p, Some(5.)), None, |t| {
        if t.apres.au_sol {
            speed.get_or_insert(-t.avant.vitesse[2]);
        } else {
            assert!(!matches!(t.sortie.mode, Mode::Arret | Mode::Coupure));
        }
    })
    .unwrap();
    speed.unwrap()
}

#[test]
fn a_knock_in_the_air_does_not_become_a_fall() {
    for p in TOUS {
        let calm = [
            impact::<400>(p, u64::MAX / 2),
            impact::<8000>(p, u64::MAX / 2),
        ];
        for at in (2_600_000..4_000_000).step_by(100_000) {
            let hit = [impact::<400>(p, at), impact::<8000>(p, at)];
            for (hit, calm) in hit.into_iter().zip(calm) {
                assert!(hit < calm + 1., "{} {at}: {hit} {calm}", p.nom);
            }
        }
    }
}

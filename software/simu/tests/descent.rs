use simu::{
    boucle::{simuler, Essai},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::Power,
    modele::Etat,
    params_generes::TOUS,
    pilote::Pilote,
    study::trim,
};

fn landing<const F: u32>() {
    for p in TOUS {
        for z in [5., 20.] {
            for bias in [-0.2, 0.2] {
                let mut e = Essai::new(p, Etat::stationnaire(p, z, [0.; 3]), 12_000_000, 1);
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
    landing::<400>();
    landing::<8000>();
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

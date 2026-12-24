//! A constant gyro bias must not tilt the drone without limit.
use simu::{
    boucle::Essai,
    campagne::{voler, Bilan},
    controleur::Mode,
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
};

const RATES: [u32; 2] = [400, 8000];

/// Hover at 2 m, no vibration, almost no noise, so the bias is the only cause of error.
fn hover(p: &'static ParamsDrone, seconds: u64, bias: f64) -> Essai {
    let mut e = Essai::new(
        p,
        Etat::stationnaire(p, 2.0, [0.0; 3]),
        seconds * 1_000_000,
        1,
    );
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    e.capteurs.bruit_gyro = 1e-5;
    e.capteurs.bruit_accel = 0.0;
    e.capteurs.biais_gyro = [bias, -bias, 0.0];
    e
}

fn fly(e: &Essai, hz: u32, pilot: &Pilote) -> Bilan {
    let b = voler(e, hz, pilot, None).unwrap();
    println!(
        "{} {hz} Hz, tilt {:.2} deg, estimate error {:.2} deg, final tilt {:.2} deg",
        e.drone.nom,
        b.inclinaison_max.to_degrees(),
        b.erreur_angle_max.to_degrees(),
        b.fin.cos_inclinaison().min(1.0).acos().to_degrees()
    );
    assert_eq!(b.mode, Mode::Pilote);
    assert!(b.impact.is_none());
    b
}

/// The first commit with a 2 s complementary filter reached 3.9 deg (grand) and 2.9 deg (petit).
/// The bound is well under both. The error must also vanish once the bias is learned.
#[test]
fn sticks_released_for_one_minute() {
    for p in TOUS {
        for hz in RATES {
            let b = fly(&hover(p, 60, 0.01), hz, &Pilote::new(p, Some(2.0)));
            assert!(b.inclinaison_max.to_degrees() < 2.5, "{b:?}");
            assert!(
                b.fin.cos_inclinaison() > 0.1_f64.to_radians().cos(),
                "{b:?}"
            );
        }
    }
}

/// Long held sticks on each axis, with a turn. The first hold starts at 3 s, when the bias is
/// only partly known: this sets the largest error.
#[test]
fn bias_with_held_sticks() {
    for p in TOUS {
        for hz in RATES {
            let mut pilot = Pilote::new(p, Some(2.0));
            for (m, (start, end, axes)) in pilot.manoeuvres.iter_mut().zip([
                (3, 13, [0.3, 0.0, 0.0]),
                (18, 28, [0.0, -0.3, 0.0]),
                (33, 43, [0.2, 0.2, 1.0]),
                (46, 48, [-0.3, 0.1, 0.0]),
            ]) {
                *m = Some(Manoeuvre {
                    debut_us: start * 1_000_000,
                    fin_us: end * 1_000_000,
                    axes,
                });
            }
            let b = fly(&hover(p, 60, 0.01), hz, &pilot);
            assert!(b.erreur_angle_max.to_degrees() < 2.5, "{b:?}");
            assert!(b.inclinaison_max < 0.35, "{b:?}");
            assert!(
                b.fin.cos_inclinaison() > 0.5_f64.to_radians().cos(),
                "{b:?}"
            );
        }
    }
}

/// The drag is an assumption, so the estimate must accept half or twice the expected value,
/// and a drone that starts in a 5 m/s wind. A long held tilt with a wrong drag stays the
/// weak point: the error is large there, but it stops growing and vanishes at the end.
#[test]
fn wrong_drag_and_wind() {
    for p in TOUS {
        for (drag, wind) in [(0.5, 0.0), (2.0, 0.0), (1.0, 5.0)] {
            let mut e = hover(p, 60, if wind == 0.0 { 0.01 } else { 0.0 });
            e.physique.trainee *= drag;
            e.physique.vent = [wind, 0.0, 0.0];
            let mut pilot = Pilote::new(p, Some(2.0));
            let b = fly(&e, 400, &pilot);
            assert!(b.erreur_angle_max.to_degrees() < 3.0, "{b:?}");
            pilot.manoeuvres[0] = Some(Manoeuvre {
                debut_us: 5_000_000,
                fin_us: 25_000_000,
                axes: [0.3, 0.0, 0.0],
            });
            let b = fly(&e, 400, &pilot);
            assert!(b.erreur_angle_max.to_degrees() < 14.0, "{b:?}");
            assert!(b.fin.cos_inclinaison() > 1_f64.to_radians().cos(), "{b:?}");
        }
    }
}

/// With a quarter of the expected drag, a held tilt looks like a gyro bias. The bias must not be
/// learned there, or the drone would still lean long after the sticks are released.
#[test]
fn held_tilt_is_not_learned_as_a_bias() {
    for p in TOUS {
        let mut e = hover(p, 60, 0.0);
        e.physique.trainee *= 0.25;
        let mut pilot = Pilote::new(p, Some(2.0));
        pilot.manoeuvres[0] = Some(Manoeuvre {
            debut_us: 5_000_000,
            fin_us: 25_000_000,
            axes: [0.3, 0.0, 0.0],
        });
        let b = fly(&e, 400, &pilot);
        assert!(b.fin.cos_inclinaison() > 5_f64.to_radians().cos(), "{b:?}");
    }
}

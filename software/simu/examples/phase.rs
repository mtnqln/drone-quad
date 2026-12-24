//! Marge de phase en roulis au stationnaire, par injection sinusoïdale.
//! Pour une perturbation d ajoutée après le régulateur, L = -u / (d + u).
use simu::{
    boucle::{simuler, Essai},
    controleur::*,
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
};
use std::f64::consts::TAU;

struct Injection<const F: u32> {
    noyau: Noyau<F>,
    hz: f64,
    reel: f64,
    imag: f64,
}
impl<const F: u32> Controleur for Injection<F> {
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let mut s = self.noyau.pas(m, r, a);
        let (sin, cos) = (TAU * self.hz * m.temps_us as f64 * 1e-6).sin_cos();
        if m.temps_us >= 2_000_000 {
            let [a, b, c, d] = s.moteurs;
            let u = (c + d - a - b) / 4.;
            self.reel += u * cos;
            self.imag -= u * sin;
        }
        if m.temps_us >= 500_000 {
            for (x, signe) in s.moteurs.iter_mut().zip([-1., -1., 1., 1.]) {
                *x += signe * 0.001 * cos;
            }
        }
        s
    }
}
fn marge<const F: u32>(p: &'static ParamsDrone) {
    let mut e = Essai::new(p, Etat::stationnaire(p, 2., [0.; 3]), 6_000_000, 1);
    e.capteurs.amplitude_gyro = 0.;
    e.capteurs.amplitude_accel = 0.;
    e.capteurs.bruit_gyro = 1e-6;
    e.capteurs.bruit_accel = 0.;
    let mesure = |i: u32| {
        let mut c = Injection {
            noyau: Noyau::<F>::new(p, [0.; 3]).unwrap(),
            hz: f64::from(i) / 4.,
            reel: 0.,
            imag: 0.,
        };
        simuler(&e, F, &mut c, &Pilote::new(p, Some(2.)), None, |t| {
            assert_eq!(t.sortie.mode, Mode::Pilote)
        })
        .unwrap();
        let (x, y) = (c.reel, c.imag);
        let z = x + 0.001 * 2. * f64::from(F);
        (
            x.hypot(y) / z.hypot(y),
            (y.atan2(x) - y.atan2(z)).to_degrees().rem_euclid(360.),
        )
    };
    let (mut a, mut b) = (4, 160);
    assert!(mesure(a).0 > 1. && mesure(b).0 < 1.);
    while b - a > 1 {
        let m = (a + b) / 2;
        if mesure(m).0 > 1. {
            a = m
        } else {
            b = m
        }
    }
    let (u, r) = mesure(a);
    let (v, s) = mesure(b);
    let t = (1. - u) / (v - u);
    println!(
        "{} {F} Hz, croisement {:.2} Hz, marge {:.2}°",
        p.nom,
        (f64::from(a) + t) / 4.,
        r + t * (s - r)
    );
}
fn main() {
    for p in TOUS {
        marge::<400>(p);
        marge::<8000>(p);
    }
}

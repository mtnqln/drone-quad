//! One minute flights in gusts. It reports the worst values and judges nothing.
use crate::{
    boucle::Essai,
    campagne::{graine_du_vol, voler, Bilan},
    controleur::Mode,
    effects::Gusts,
    modele::Etat,
    params::ParamsDrone,
    pilote::{Manoeuvre, Pilote},
    V3,
};

/// Start, end (s) and sticks of the long holds.
const HOLDS: [(u64, u64, V3); 4] = [
    (3, 13, [0.3, 0.0, 0.0]),
    (18, 28, [0.0, -0.3, 0.0]),
    (33, 43, [0.2, 0.2, 1.0]),
    (46, 48, [-0.3, 0.1, 0.0]),
];

#[derive(Clone, Copy)]
pub struct Case {
    pub drone: &'static ParamsDrone,
    pub hz: u32,
    pub held: bool,
    /// Mean wind along +x, m/s.
    pub wind: f64,
    pub gusts: Option<Gusts>,
    /// Constant roll and pitch gyro error, rad/s.
    pub bias: f64,
}

impl Case {
    /// Hover at 2 m with nominal noise and vibration.
    pub fn trial(&self, seed: u64) -> (Essai, Pilote) {
        let start = Etat::stationnaire(self.drone, 2.0, [0.0; 3]);
        let mut e = Essai::new(self.drone, start, 60_000_000, seed);
        e.physique.vent = [self.wind, 0.0, 0.0];
        e.gusts = self.gusts;
        e.capteurs.biais_gyro = [self.bias, -self.bias, 0.0];
        let mut pilot = Pilote::new(self.drone, Some(2.0));
        if self.held {
            pilot.manoeuvres = HOLDS.map(|(start, end, axes)| {
                Some(Manoeuvre {
                    debut_us: start * 1_000_000,
                    fin_us: end * 1_000_000,
                    axes,
                })
            });
        }
        (e, pilot)
    }
    pub fn fly(&self, seed: u64) -> Bilan {
        let (e, pilot) = self.trial(seed);
        voler(&e, self.hz, &pilot, None).expect("valid study case")
    }
}

/// Worst values of several flights, each with its seed.
#[derive(Clone, Copy, Debug, Default)]
pub struct Worst {
    pub tilt: (f64, u64),
    pub error: (f64, u64),
    pub saturated_s: (f64, u64),
    /// Flights that touched the ground or left the pilot mode.
    pub lost: usize,
}

impl Worst {
    pub fn add(&mut self, b: &Bilan, seed: u64) {
        for (worst, x) in [
            (&mut self.tilt, b.inclinaison_max),
            (&mut self.error, b.erreur_angle_max),
            (&mut self.saturated_s, b.saturated_s),
        ] {
            if x > worst.0 {
                *worst = (x, seed);
            }
        }
        self.lost += usize::from(b.impact.is_some() || b.mode != Mode::Pilote);
    }
}

/// `seeds` flights of one case, one thread each.
pub fn worst(case: &Case, seeds: u64) -> Worst {
    let mut w = Worst::default();
    std::thread::scope(|s| {
        let flights: Vec<_> = (0..seeds)
            .map(|i| graine_du_vol(1, i))
            .map(|seed| (seed, s.spawn(move || case.fly(seed))))
            .collect();
        for (seed, f) in flights {
            w.add(&f.join().expect("a study thread stopped"), seed);
        }
    });
    w
}

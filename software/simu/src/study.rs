//! One minute flights in gusts. It reports the worst values and judges nothing.
use crate::{
    boucle::Essai,
    campagne::{graine_du_vol, observer, voler, Bilan},
    controleur::{Mode, Noyau},
    effects::{Gusts, Power},
    modele::{Erreur, Etat},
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

/// The virtual pilot knows the motor curve, as a human does after one flight, not the battery.
pub fn trim(pilot: &mut Pilote, power: Option<Power>) {
    if let Some(p) = power {
        pilot.equilibre = p.command_for(pilot.equilibre);
    }
}

/// Fixed descent throttle of the kernel in this simulator, as a part of the hover throttle.
/// Same values as `Noyau::new`.
fn descent_part(p: &ParamsDrone) -> f64 {
    if p.nom == "grand-drone" {
        0.746
    } else {
        0.744
    }
}

/// Radio silent from 2 s, so the kernel goes down blindly from about `altitude`.
/// `tuned` sets the descent throttle with the motor curve. Otherwise it assumes a linear motor.
pub fn descent(
    p: &'static ParamsDrone,
    altitude: f64,
    power: Option<Power>,
    tuned: bool,
) -> Result<Bilan, Erreur> {
    let start = Etat::stationnaire(p, altitude, [0.0; 3]);
    let mut e = Essai::new(p, start, 7_000_000, 1);
    e.power = power;
    e.radio_muette = Some((2_000_000, u64::MAX));
    let mut pilot = Pilote::new(p, Some(altitude));
    trim(&mut pilot, power);
    let hover = p.commande_equilibre();
    let part = match power {
        Some(w) if tuned => w.command_for(hover * descent_part(p)) / hover,
        _ => descent_part(p),
    };
    let mut kernel = Noyau::<400>::avec_descente(p, [0.0; 3], part).ok_or(Erreur::Parametre)?;
    observer(&e, 400, &mut kernel, &pilot, None)
}

#[derive(Clone, Copy)]
pub struct Case {
    pub drone: &'static ParamsDrone,
    pub hz: u32,
    pub held: bool,
    /// Mean wind along +x, m/s.
    pub wind: f64,
    pub gusts: Option<Gusts>,
    pub power: Option<Power>,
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
        e.power = self.power;
        e.capteurs.biais_gyro = [self.bias, -self.bias, 0.0];
        let mut pilot = Pilote::new(self.drone, Some(2.0));
        trim(&mut pilot, self.power);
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

/// `seeds` flights of one case, spread across at most `jobs` threads.
pub fn worst_jobs(case: &Case, seeds: u64, jobs: usize) -> Worst {
    use std::sync::atomic::{AtomicU64, Ordering};
    let next = AtomicU64::new(0);
    let threads = jobs.max(1).min(seeds.max(1) as usize);
    let mut w = Worst::default();
    let results: Vec<(u64, Bilan)> = std::thread::scope(|s| {
        let workers: Vec<_> = (0..threads)
            .map(|_| {
                s.spawn(|| {
                    let mut local = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= seeds {
                            return local;
                        }
                        let seed = graine_du_vol(1, i);
                        local.push((i, seed, case.fly(seed)));
                    }
                })
            })
            .collect();
        let mut all: Vec<(u64, u64, Bilan)> = workers
            .into_iter()
            .flat_map(|f| f.join().expect("a study thread stopped"))
            .collect();
        // Keep seed order deterministic for tie-breaking.
        all.sort_unstable_by_key(|(i, _, _)| *i);
        all.into_iter().map(|(_, seed, b)| (seed, b)).collect()
    });
    for (seed, b) in results {
        w.add(&b, seed);
    }
    w
}

/// `seeds` flights of one case, using all available CPU cores.
pub fn worst(case: &Case, seeds: u64) -> Worst {
    let jobs = std::thread::available_parallelism().map_or(1, |n| n.get());
    worst_jobs(case, seeds, jobs)
}

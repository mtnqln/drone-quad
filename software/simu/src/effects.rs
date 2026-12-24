//! Harsher air. Off by default (`Essai::gusts` is `None`).
//!
//! Every number here is an assumption chosen to be severe. Nothing was measured.
use crate::{
    alea::{melanger, Alea},
    modele::Erreur,
    V3,
};
use std::f64::consts::PI;

/// The gusts change at most this often. All loop rates divide it, so the wind of a seed
/// is the same at 400 Hz and at 8 kHz.
const WIND_STEP_US: u64 = 5_000;

/// Random wind added to the constant wind `ParamsPhysique::vent`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gusts {
    /// Standard deviation of the continuous part, world axes, m/s.
    pub rms: V3,
    /// Time constant of its first order low-pass filter, s.
    pub tau_s: f64,
    /// Highest speed of a single horizontal gust, m/s. Each one draws half to all of it.
    pub peak: f64,
    /// Length of a single gust, s. Its shape is (1 - cos) / 2.
    pub length_s: f64,
    /// Mean pause between two single gusts, s. Each one draws half to one and a half of it.
    pub pause_s: f64,
}

impl Gusts {
    /// Assumption: strong gusts for such small drones, far above indoor air.
    pub const STRONG: Self = Self {
        rms: [1.5, 1.5, 0.75],
        tau_s: 1.0,
        peak: 5.0,
        length_s: 1.5,
        pause_s: 6.0,
    };
    /// Same rhythm, all speeds multiplied by `k`.
    pub fn scaled(self, k: f64) -> Self {
        Self {
            rms: self.rms.map(|x| x * k),
            peak: self.peak * k,
            ..self
        }
    }
    fn valid(&self) -> bool {
        let speeds = self.rms.iter().chain([&self.peak]);
        let times = [self.tau_s, self.length_s, self.pause_s];
        speeds.into_iter().all(|x| x.is_finite() && *x >= 0.0)
            && times.iter().all(|x| x.is_finite() && *x > 0.0)
    }
}

/// The wind of one flight. It has its own random stream: sensor noise does not change.
#[derive(Clone, Copy)]
pub struct Wind {
    gusts: Gusts,
    random: Alea,
    keep: f64,
    step: u64,
    slow: V3,
    /// Start (s) and horizontal speed (m/s) of the current or next single gust.
    start_s: f64,
    single: [f64; 2],
    total: V3,
}

impl Wind {
    pub fn new(gusts: Gusts, seed: u64) -> Result<Self, Erreur> {
        if !gusts.valid() {
            return Err(Erreur::Parametre);
        }
        let mut random = Alea::new(melanger(seed ^ 0x6775_7374));
        let [first, _] = random.bruit();
        let slow = std::array::from_fn(|i| gusts.rms[i] * first[i]);
        let mut w = Self {
            gusts,
            random,
            keep: (-(WIND_STEP_US as f64) * 1e-6 / gusts.tau_s).exp(),
            step: 0,
            slow,
            start_s: 0.0,
            single: [0.0; 2],
            total: slow,
        };
        w.next_single(0.0);
        Ok(w)
    }
    fn next_single(&mut self, after_s: f64) {
        let g = self.gusts;
        self.start_s = after_s + g.pause_s * self.random.entre(0.5, 1.5);
        let speed = g.peak * self.random.entre(0.5, 1.0);
        let (s, c) = self.random.entre(-PI, PI).sin_cos();
        self.single = [speed * c, speed * s];
    }
    /// Gust speed at `t_us`, world axes, m/s. The dates must not go back.
    pub fn at(&mut self, t_us: u64) -> V3 {
        while self.step < t_us / WIND_STEP_US {
            self.step += 1;
            let g = self.gusts;
            let [n, _] = self.random.bruit();
            // This gain keeps the standard deviation equal to `rms` for any time step.
            let gain = (1.0 - self.keep * self.keep).sqrt();
            self.slow = std::array::from_fn(|i| self.keep * self.slow[i] + gain * g.rms[i] * n[i]);
            let t = (self.step * WIND_STEP_US) as f64 * 1e-6;
            if t >= self.start_s + g.length_s {
                self.next_single(t);
            }
            let phase = (t - self.start_s).max(0.0) / g.length_s;
            let shape = 0.5 * (1.0 - (2.0 * PI * phase).cos());
            let [x, y, z] = self.slow;
            self.total = [x + shape * self.single[0], y + shape * self.single[1], z];
        }
        self.total
    }
}

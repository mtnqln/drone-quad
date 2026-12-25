//! Harsher air and weaker motors. Off by default (`Essai::gusts` and `Essai::power` are `None`).
//!
//! Every number here is an assumption chosen to be severe. Nothing was measured.
use crate::{
    alea::{melanger, Alea},
    modele::Erreur,
    V3, V4,
};
use std::f64::consts::PI;

/// Independent stress tests. All magnitudes are guesses, see harder.md.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Effects {
    pub ground: bool,
    pub wash: bool,
    pub slow_brake: bool,
    pub landing: bool,
}

impl Effects {
    pub const ALL: Self = Self {
        ground: true,
        wash: true,
        slow_brake: true,
        landing: true,
    };

    // A short ramp rising along +x, with level ground at either end.
    pub(crate) fn terrain(self, x: f64) -> (f64, f64) {
        let slope = if self.landing { 0.12 } else { 0. };
        let half = 0.5;
        (
            slope * x.clamp(-half, half),
            if x.abs() < half { slope } else { 0. },
        )
    }

    pub(crate) fn lift(self, pos: V3, descent: f64, arm: f64) -> f64 {
        let mut gain = 1.;
        if self.ground {
            let clearance = pos[2] - self.terrain(pos[0]).0;
            gain += 0.15 * (1. - clearance / (2. * arm)).clamp(0., 1.);
        }
        if self.wash {
            gain *= 1. - 0.25 * ((descent - 2.) / 3.).clamp(0., 1.);
        }
        gain
    }
}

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

/// Full 3S LiPo voltage assumed by `Power::severe` and `Power::weak`, in V. Assumption.
pub const FULL_VOLTAGE_V: f64 = 12.6;

/// Weaker motors. `Essai::power` is `None` by default: thrust = command x maximum thrust.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Power {
    /// Thrust curve: thrust / maximum = (1 - curve) u + curve u^2 for a command u. From 0 to 1.
    pub curve: f64,
    /// Charge at the start, from 0 (empty) to 1 (full).
    pub charge: f64,
    /// Part of the full voltage lost, without load, between full and empty.
    pub empty_drop: f64,
    /// Part of the full voltage lost at full thrust. The current follows thrust^1.5.
    pub load_drop: f64,
    /// Time from full to empty at full thrust, s.
    pub full_thrust_s: f64,
}

impl Power {
    /// Assumptions: a 3S battery from 12.6 V to 10.5 V, 10 % lost at full load, empty in 3 min
    /// at full thrust, and a curve half linear, half quadratic. The interface maximum thrust is
    /// taken at 12.6 V without load, so these effects only remove thrust.
    pub fn severe(charge: f64) -> Self {
        Self {
            curve: 0.5,
            charge,
            empty_drop: 2.1 / 12.6,
            load_drop: 0.1,
            full_thrust_s: 180.0,
        }
    }
    /// Assumptions: weak end-of-pack 3S battery dropping from 12.6 V toward 6.0 V as its
    /// remaining reserve runs out (25 s at full thrust, 12 % sag at full load). Used to test
    /// weak-battery warning and throttle limiting before thrust collapses.
    pub fn weak(charge: f64) -> Self {
        Self {
            curve: 0.5,
            charge,
            empty_drop: 6.6 / FULL_VOLTAGE_V,
            load_drop: 0.12,
            full_thrust_s: 25.0,
        }
    }
    fn valid(&self) -> bool {
        let part = |x: f64| (0.0..=1.0).contains(&x);
        part(self.curve)
            && part(self.charge)
            && self.empty_drop >= 0.0
            && self.load_drop >= 0.0
            && self.empty_drop + self.load_drop < 1.0
            && self.full_thrust_s.is_finite()
            && self.full_thrust_s > 0.0
    }
    /// Command that gives this part of the maximum thrust with a full battery and no load.
    pub fn command_for(&self, thrust: f64) -> f64 {
        let (a, b) = (self.curve, 1.0 - self.curve);
        if a == 0.0 {
            return thrust;
        }
        ((b * b + 4.0 * a * thrust).sqrt() - b) / (2.0 * a)
    }
}

/// State of the battery during one flight.
#[derive(Clone, Copy)]
pub struct Battery {
    power: Power,
    charge: f64,
    voltage_v: f64,
}

impl Battery {
    pub fn new(power: Power) -> Result<Self, Erreur> {
        if !power.valid() {
            return Err(Erreur::Parametre);
        }
        let voltage_v = FULL_VOLTAGE_V * (1.0 - power.empty_drop * (1.0 - power.charge));
        Ok(Self {
            power,
            charge: power.charge,
            voltage_v,
        })
    }
    pub fn charge(&self) -> f64 {
        self.charge
    }
    /// Terminal voltage in V (under the last step's load, or open-circuit before step 0).
    pub fn voltage_v(&self) -> f64 {
        self.voltage_v
    }
    /// Part of the maximum thrust asked by each command, for a load from 0 to 1 (present
    /// thrust / maximum). Uses the charge of `dt` seconds. Thrust follows the voltage squared.
    pub fn step(&mut self, commands: V4, load: f64, dt: f64) -> V4 {
        let p = self.power;
        let current = load.clamp(0.0, 1.0).powf(1.5);
        let voltage = 1.0 - p.empty_drop * (1.0 - self.charge) - p.load_drop * current;
        self.voltage_v = FULL_VOLTAGE_V * voltage;
        self.charge = (self.charge - current * dt / p.full_thrust_s).max(0.0);
        commands.map(|u| ((1.0 - p.curve) * u + p.curve * u * u) * voltage * voltage)
    }
}

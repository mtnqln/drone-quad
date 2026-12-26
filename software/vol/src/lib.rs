#![no_std]
#![forbid(unsafe_code)]
//! Simulation bench only. No driver, arming or motor signal.
//! Vol::<8000>::initialiser(profil) checks the initial angles (rad), fixed filter
//! and optional RPM band (Hz). Supported rates in Hz are 400, 1000, 2000, 4000 and 8000.
//! Call pas(mesures, radio, aide) on every tick. Both commands are
//! Option<guard::Request> (ages in µs, axes in rad, rad, rad/s and throttle from 0 to 1).
//! Sortie holds four normalized commands, the mode, the source and the estimates.
//! A late tick can recover only from idle, after a new off/on switch cycle.
//! Missing or out-of-band RPM skips the RPM filter and flight continues.
//! An inconsistent radio frame counts as radio loss. The soft descent stops the motors on the ground, after 10 s at most.
//! Cut power immediately if throttle has never exceeded 0.05 since arming.
pub mod attitude;
pub mod battery;
pub mod cascade;
mod descent;
pub mod frames;
pub mod guard;
pub mod gyro;
pub mod notch;
mod observer;
pub mod rate;
pub mod safety;
mod stage;

pub use cascade::Gains;
use notch::RpmNotch;
use rate::RateController;

/// Shared simulation clock with 1 ms steps. Axes point forward, left and up.
#[derive(Clone, Copy)]
pub struct Frame {
    pub tick_ms: u64,
    pub radio_ms: u64,
    pub gyro_ms: u64,
    /// Angular rates in rad/s.
    pub target: [f32; 3],
    pub gyro: [f32; 3],
    /// Timestamp in ms and shared simulated mechanical speed in rpm.
    pub rpm: Option<(u64, f32)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    Clock,
    Radio,
    Gyro,
    Signal,
    Rpm,
}

#[derive(Default)]
/// Adapter for the historical 1 kHz torque tests. It retains the bench PI
/// controller and 50 ms delay without generating motor commands.
pub struct Loop {
    previous: Option<(u64, [f32; 3])>,
    band: Option<[f32; 2]>,
    fault: Option<Fault>,
    rate: RateController,
    capteurs: Acquisition,
}

impl Loop {
    /// Normalized torque per axis. The first fault ends this test permanently.
    pub fn step(&mut self, f: Frame) -> Result<[f32; 3], Fault> {
        self.step_in_band(f, RpmNotch::DEFAULT_HZ)
    }

    pub fn step_in_band(&mut self, f: Frame, band_hz: [f32; 2]) -> Result<[f32; 3], Fault> {
        if let Some(reason) = self.fault {
            return Err(reason);
        }
        let result = self.advance(f, band_hz);
        if let Err(reason) = result {
            self.fault = Some(reason);
        }
        result
    }

    fn advance(&mut self, f: Frame, band_hz: [f32; 2]) -> Result<[f32; 3], Fault> {
        self.capteurs.top(f.tick_ms, 1)?;
        if let Some((radio, target)) = self.previous {
            if f.radio_ms < radio || (f.radio_ms == radio && target != f.target) {
                return Err(Fault::Radio);
            }
            if self.band != f.rpm.map(|_| band_hz) {
                return Err(Fault::Rpm);
            }
        }
        if f.gyro_ms != f.tick_ms {
            return Err(Fault::Gyro);
        }
        if !matches!(f.tick_ms.checked_sub(f.radio_ms), Some(0..=50)) {
            return Err(Fault::Radio);
        }
        let mut gyro = f.gyro;
        if gyro.iter().any(|v| !(-32.0..=32.0).contains(v)) {
            return Err(Fault::Signal);
        }
        self.capteurs
            .filtrer::<1000>(&mut gyro, f.tick_ms, f.rpm, f.rpm.map(|_| band_hz))?;
        self.previous = Some((f.radio_ms, f.target));
        self.band = f.rpm.map(|_| band_hz);
        self.rate.update(f.target, gyro, 0.001).ok_or(Fault::Signal)
    }
}

#[derive(Default)]
struct Acquisition {
    precedent: Option<u64>,
    axes: [RpmNotch; 3],
    dernier: f32,
    rotation: (f32, f32),
}
impl Acquisition {
    fn top(&mut self, t: u64, periode: u64) -> Result<(), Fault> {
        if self
            .precedent
            .is_some_and(|p| t.checked_sub(p) != Some(periode))
        {
            return Err(Fault::Clock);
        }
        self.precedent = Some(t);
        Ok(())
    }
    #[inline(always)]
    fn filtrer<const F: u32>(
        &mut self,
        g: &mut [f32; 3],
        t: u64,
        mesure: Option<(u64, f32)>,
        bande: Option<[f32; 2]>,
    ) -> Result<(), Fault> {
        match (bande, mesure) {
            (Some(b), Some((stamp, r))) if stamp == t => {
                self.update::<F>(g, r, b).ok_or(Fault::Rpm)
            }
            (None, None) => Ok(()),
            _ => Err(Fault::Rpm),
        }
    }

    fn update<const F: u32>(
        &mut self,
        g: &mut [f32; 3],
        rpm: f32,
        [min, max]: [f32; 2],
    ) -> Option<()> {
        if !(0. < min
            && min < max
            && max < F as f32 * 0.5
            && (min * 60. ..=max * 60.).contains(&rpm))
        {
            return None;
        }
        if rpm != self.dernier {
            self.rotation = notch::cos_sin(rpm * (core::f32::consts::TAU / (60. * F as f32)));
            self.dernier = rpm;
        }
        for (a, x) in self.axes.iter_mut().zip(g) {
            *x = a.apply(*x, self.rotation)?;
        }
        Some(())
    }
}
mod vol;
pub use vol::*;

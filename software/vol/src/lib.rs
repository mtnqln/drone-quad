#![no_std]
#![forbid(unsafe_code)]
//! Banc numérique uniquement. Aucun pilote, armement ou signal moteur.
pub mod attitude;
pub mod cascade;
pub mod frames;
pub mod guard;
pub mod gyro;
pub mod notch;
pub mod rate;

use notch::RpmNotch;
use rate::RateController;

/// Horloge simulée commune, pas de 1 ms. Axes avant, gauche, haut.
#[derive(Clone, Copy)]
pub struct Frame {
    pub tick_ms: u64,
    pub radio_ms: u64,
    pub gyro_ms: u64,
    /// Vitesses angulaires en rad/s.
    pub target: [f32; 3],
    pub gyro: [f32; 3],
    /// Horodatage en ms et régime commun simulé en tr/min mécaniques.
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
pub struct Loop {
    previous: Option<(u64, u64, [f32; 3])>,
    band: Option<[f32; 2]>,
    fault: Option<Fault>,
    rate: RateController,
    filters: [RpmNotch; 3],
}

impl Loop {
    /// Couple normalisé par axe. Le premier défaut termine définitivement cet essai.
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
        if let Some((tick, radio, target)) = self.previous {
            if tick.checked_add(1) != Some(f.tick_ms) {
                return Err(Fault::Clock);
            }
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
        if let Some((stamp, rpm)) = f.rpm {
            if stamp != f.tick_ms {
                return Err(Fault::Rpm);
            }
            for (filter, sample) in self.filters.iter_mut().zip(&mut gyro) {
                *sample = filter
                    .update_in_band(*sample, rpm, band_hz)
                    .ok_or(Fault::Rpm)?;
            }
        }
        self.previous = Some((f.tick_ms, f.radio_ms, f.target));
        self.band = f.rpm.map(|_| band_hz);
        self.rate.update(f.target, gyro, 0.001).ok_or(Fault::Signal)
    }
}

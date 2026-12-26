#![forbid(unsafe_code)]
//! Drone simulator, in f64. No hardware connected.
//!
//! `modele` (physics) and `capteurs` (IMU, radio, failures) reproduce the Python of
//! `software/simulation/`, `aide` and `diagnostic` that of `software/ia/`.
//! `boucle` links them to a `Controleur` without allocating memory during the flight.
//! Frames: world East-North-Up, body forward-left-up. SI units, dates in µs.
/// The f32 kernel, for tests that compare another one with it.
pub use controle;

pub mod aide;
pub mod alea;
pub mod boucle;
pub mod campagne;
pub mod capteurs;
pub mod controleur;
pub mod diagnostic;
pub mod effects;
pub mod faults;
pub mod modele;
pub mod outside;
pub mod params;
#[rustfmt::skip]
pub mod params_generes;
pub mod pilote;
pub mod scenarios;
pub mod study;

pub type V3 = [f64; 3];
pub type V4 = [f64; 4];

#![forbid(unsafe_code)]
//! Simulateur du drone, en f64. Aucun matériel connecté.
//!
//! `modele` (physique) et `capteurs` (IMU, radio, pannes) reproduisent le Python de
//! `software/simulation/`, `aide` et `diagnostic` celui de `software/ia/`.
//! `boucle` les relie à un `Controleur` sans allouer de mémoire pendant le vol.
//! Repères : monde Est-Nord-Haut, corps avant-gauche-haut. Unités SI, dates en µs.
pub mod aide;
pub mod alea;
pub mod boucle;
pub mod campagne;
pub mod capteurs;
pub mod controleur;
pub mod diagnostic;
pub mod effects;
pub mod modele;
pub mod params;
#[rustfmt::skip]
pub mod params_generes;
pub mod pilote;
pub mod scenarios;
pub mod study;

pub type V3 = [f64; 3];
pub type V4 = [f64; 4];

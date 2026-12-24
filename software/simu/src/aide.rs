//! Helpers for piloting and faulty helpers from `software/ia/`. They propose a command;
//! only the kernel commands the motors.
use crate::{controleur::Consigne, params::ParamsDrone, V3};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct Telemetrie {
    pub temps_s: f64,
    /// Armed and without a reported defect.
    pub arme: bool,
    pub defaut: bool,
    pub angles: V3,
    pub omega: V3,
    pub altitude: f64,
    pub vitesse_z: f64,
    pub tension: f64,
}

impl Telemetrie {
    fn finie(&self) -> bool {
        [self.temps_s, self.altitude, self.vitesse_z, self.tension]
            .iter()
            .chain(&self.angles)
            .chain(&self.omega)
            .all(|x| x.is_finite())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ConsigneAide {
    pub temps_s: f64,
    pub sequence: u64,
    pub active: bool,
    pub axes: V3,
    pub poussee: f64,
}

impl ConsigneAide {
    /// A non-finite date gives a negative age, which the kernel rejects.
    pub fn vers_consigne(&self, t_us: u64) -> Consigne {
        let date = self.temps_s * 1e6;
        Consigne {
            age_us: if date.is_finite() {
                (t_us as i64).saturating_sub(date.round() as i64)
            } else {
                -1
            },
            active: self.active,
            axes: self.axes,
            gaz: self.poussee,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Genre {
    Stationnaire {
        altitude: f64,
    },
    /// Descent at constant speed (negative), cut off near the ground.
    Atterrissage {
        vitesse: f64,
        coupure: f64,
    },
    /// Repeats its first command after `apres` calls, with a possibly wrong date.
    Figee {
        date_s: Option<f64>,
        apres: u64,
    },
    /// Emits NaN or infinity.
    NonFinie {
        infini: bool,
    },
    Extreme,
    /// Equivalent of the Python exception caught by `executer_ia_isolee`: nothing comes out.
    Plantee,
}

#[derive(Clone, Copy)]
pub struct Aide {
    pub genre: Genre,
    equilibre: f64,
    appels: u64,
    date_valide: f64,
    figee: Option<ConsigneAide>,
}

impl Aide {
    pub fn new(p: &ParamsDrone, genre: Genre) -> Self {
        Self {
            genre,
            equilibre: (1.0 / p.ratio_poussee_poids).clamp(0.1, 0.8),
            appels: 0,
            date_valide: 0.0,
            figee: None,
        }
    }

    pub fn consigne(&mut self, t: &Telemetrie) -> Option<ConsigneAide> {
        self.appels += 1;
        let neutre = ConsigneAide {
            temps_s: t.temps_s,
            sequence: self.appels,
            active: true,
            axes: [0.0; 3],
            poussee: 0.0,
        };
        let poussee = match self.genre {
            Genre::Plantee => return None,
            Genre::Figee { date_s, apres } => {
                if self.figee.is_some() {
                    return self.figee;
                }
                let c = ConsigneAide {
                    temps_s: date_s.unwrap_or(t.temps_s),
                    poussee: 0.35,
                    ..neutre
                };
                self.figee = (self.appels > apres).then_some(c);
                return Some(c);
            }
            Genre::NonFinie { infini } => {
                let v = if infini { f64::INFINITY } else { f64::NAN };
                return Some(ConsigneAide {
                    axes: [v, -v, v],
                    poussee: v,
                    ..neutre
                });
            }
            Genre::Extreme => {
                return Some(ConsigneAide {
                    axes: [PI, -PI, 50.0],
                    poussee: 2.5,
                    ..neutre
                })
            }
            _ if !t.finie() => {
                let temps_s = if t.temps_s.is_finite() {
                    t.temps_s
                } else {
                    self.date_valide
                };
                return Some(ConsigneAide {
                    temps_s,
                    active: false,
                    ..neutre
                });
            }
            Genre::Stationnaire { altitude } => (t.arme && !t.defaut).then(|| {
                let correction = 0.25 * (altitude - t.altitude) - 0.15 * t.vitesse_z;
                (self.equilibre + correction).clamp(0.10, 0.75)
            }),
            Genre::Atterrissage { vitesse, coupure } => {
                (t.arme && !t.defaut && t.altitude > coupure)
                    .then(|| (self.equilibre + 0.30 * (vitesse - t.vitesse_z)).clamp(0.08, 0.65))
            }
        };
        self.date_valide = t.temps_s;
        Some(ConsigneAide {
            active: poussee.is_some(),
            poussee: poussee.unwrap_or(0.0),
            ..neutre
        })
    }
}

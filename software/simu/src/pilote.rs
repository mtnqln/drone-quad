//! Virtual pilot. It sees true altitude, holds throttle and follows a stick program.
use crate::{capteurs::Radio, modele::Etat, params::ParamsDrone, V3};

#[derive(Clone, Copy, Debug)]
pub struct Manoeuvre {
    pub debut_us: u64,
    pub fin_us: u64,
    /// Roll (rad), pitch (rad), yaw (rad/s).
    pub axes: V3,
}

#[derive(Clone, Copy, Debug)]
pub struct Pilote {
    /// Throttle low until this date: the kernel requires it to start.
    pub gaz_bas_us: u64,
    pub equilibre: f64,
    /// Held altitude, or constant throttle at equilibrium if absent.
    pub altitude: Option<f64>,
    pub manoeuvres: [Option<Manoeuvre>; 4],
    /// Assistance is requested during this window.
    pub aide_us: Option<(u64, u64)>,
}

impl Pilote {
    pub fn new(p: &ParamsDrone, altitude: Option<f64>) -> Self {
        Self {
            gaz_bas_us: 20_000,
            equilibre: p.commande_equilibre(),
            altitude,
            manoeuvres: [None; 4],
            aide_us: None,
        }
    }
    pub fn trame(&self, t_us: u64, e: &Etat) -> Radio {
        let gaz = if t_us < self.gaz_bas_us {
            0.02
        } else if let Some(z) = self.altitude {
            // Same gains as stationary assistance.
            let correction = 0.25 * (z - e.position[2]) - 0.15 * e.vitesse[2];
            (self.equilibre + correction).clamp(0.10, 0.75)
        } else {
            self.equilibre
        };
        let mut manoeuvres = self.manoeuvres.iter().flatten();
        let axes = manoeuvres
            .find(|m| (m.debut_us..m.fin_us).contains(&t_us))
            .map_or([0.0; 3], |m| m.axes);
        Radio {
            date_us: t_us,
            lien_ok: true,
            armement: true,
            aide_demandee: self
                .aide_us
                .is_some_and(|(debut, fin)| (debut..fin).contains(&t_us)),
            gaz,
            axes,
            rssi_pct: 100.0,
        }
    }
}

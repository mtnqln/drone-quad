//! Pilote virtuel. Il voit la vraie altitude, tient les gaz et suit un programme de manches.
use crate::{capteurs::Radio, modele::Etat, params::ParamsDrone, V3};

#[derive(Clone, Copy, Debug)]
pub struct Manoeuvre {
    pub debut_us: u64,
    pub fin_us: u64,
    /// Roulis (rad), tangage (rad), lacet (rad/s).
    pub axes: V3,
}

#[derive(Clone, Copy, Debug)]
pub struct Pilote {
    /// Gaz bas jusqu'à cette date : le noyau l'exige pour démarrer.
    pub gaz_bas_us: u64,
    pub equilibre: f64,
    /// Altitude tenue, ou gaz constants à l'équilibre si absente.
    pub altitude: Option<f64>,
    pub manoeuvres: [Option<Manoeuvre>; 4],
    /// L'aide est demandée pendant cette fenêtre.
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
            // Mêmes gains que l'aide stationnaire.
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

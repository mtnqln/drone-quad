//! Drone parameters. Values are in `params_generes.rs`, produced by
//! `reference/generer_params.py` from `specs.py` and `partage/interfaces/`.
use crate::{
    params_generes::{GRAVITE_M_S2, TOUS},
    V3,
};
use controle::battery::BatteryLimits;

pub struct ParamsDrone {
    pub nom: &'static str,
    pub masse_totale_kg: f64,
    pub inertie_kg_m2: V3,
    pub bras_levier_xy_m: f64,
    pub poussee_max_moteur_n: f64,
    pub poussee_max_chassis_n: f64,
    pub constante_temps_moteur_s: f64,
    pub ratio_couple_poussee_m: f64,
    pub trainee_lineaire_n_s_m: f64,
    pub amortissement_angulaire: f64,
    pub premier_mode_vibration_hz: f64,
    pub amplitude_vibration_gyro_rad_s: f64,
    pub amplitude_vibration_accel_m_s2: f64,
    pub bruit_gyro_rad_s: f64,
    pub bruit_accel_m_s2: f64,
    pub ponderation_vibration_gyro: V3,
    pub ponderation_vibration_accel: V3,
    pub ratio_poussee_poids: f64,
    pub filtre_coupe_bande_hz: f64,
    pub tension_nominale_v: f64,
    pub timeout_failsafe_radio_s: f64,
    pub timeout_superviseur_ia_s: f64,
    pub rotation_stationnaire_hz: [f64; 2],
    /// Descent throttle fraction of hover in the simulator (simulation assumption).
    pub fraction_descente: f64,
    /// Per-drone low-battery voltage and throttle limits (assumptions, not verified on hardware).
    pub batterie: BatteryLimits,
    /// Confidence status of each value (`hypothese`, `calcule`...).
    pub statuts: &'static [(&'static str, &'static str)],
}

impl ParamsDrone {
    /// Look up a generated drone by name.
    pub fn par_nom(nom: &str) -> Option<&'static ParamsDrone> {
        TOUS.iter().copied().find(|d| d.nom == nom)
    }
    pub fn poids_n(&self) -> f64 {
        self.masse_totale_kg * GRAVITE_M_S2
    }
    /// Command of each motor, from 0 to 1, that compensates weight.
    pub fn commande_equilibre(&self) -> f64 {
        self.poids_n() / (4.0 * self.poussee_max_moteur_n.min(self.poussee_max_chassis_n))
    }
}

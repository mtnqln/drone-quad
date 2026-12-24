//! IMU bruitée et vibrante, trame radio et pannes programmées, comme `capteurs.py`.
//!
//! Ajout au Python : une raie facultative à la vitesse des rotors, coupée par défaut.
use crate::{alea::Alea, modele::Etat, params::ParamsDrone, V3};
use std::f64::consts::TAU;

/// Trame du pilote. Axes roulis (rad), tangage (rad), lacet (rad/s), gaz de 0 à 1.
#[derive(Clone, Copy, Debug)]
pub struct Radio {
    pub date_us: u64,
    pub lien_ok: bool,
    pub armement: bool,
    pub aide_demandee: bool,
    pub gaz: f64,
    pub axes: V3,
    pub rssi_pct: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Imu {
    pub gyro: V3,
    pub accel: V3,
    pub valide: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TypePanne {
    PerteRadio,
    RadioInvalide,
    GyroFige,
    GyroPic,
    GyroInvalide,
    AccelInvalide,
}

/// Panne active de `debut_us` inclus à `fin_us` exclu.
#[derive(Clone, Copy, Debug)]
pub struct Panne {
    pub genre: TypePanne,
    pub debut_us: u64,
    pub fin_us: u64,
    /// Rad/s ajoutés par un pic, sur un axe ou sur les trois.
    pub amplitude: f64,
    pub axe: Option<usize>,
}

impl Panne {
    pub fn new(genre: TypePanne, debut_us: u64, fin_us: u64) -> Self {
        Self {
            genre,
            debut_us,
            fin_us,
            amplitude: 25.0,
            axe: None,
        }
    }
    pub fn est_active(&self, t_us: u64) -> bool {
        (self.debut_us..self.fin_us).contains(&t_us)
    }
}

#[derive(Clone, Copy, Default)]
pub struct Injecteur {
    pub pannes: [Option<Panne>; 8],
    dernier_sain: Option<V3>,
    fige: Option<V3>,
}

impl Injecteur {
    /// Au plus huit pannes ; une neuvième est une erreur d'écriture de l'essai.
    pub fn new(pannes: &[Panne]) -> Self {
        assert!(pannes.len() <= 8, "huit pannes au plus");
        Self {
            pannes: std::array::from_fn(|i| pannes.get(i).copied()),
            ..Self::default()
        }
    }
    pub fn active(&self, genre: TypePanne, t_us: u64) -> Option<Panne> {
        let mut pannes = self.pannes.iter().flatten();
        pannes
            .find(|p| p.genre == genre && p.est_active(t_us))
            .copied()
    }
    pub fn radio(&self, mut r: Radio, t_us: u64) -> Radio {
        if self.active(TypePanne::PerteRadio, t_us).is_some() {
            r.lien_ok = false;
            r.rssi_pct = 0.0;
        }
        if self.active(TypePanne::RadioInvalide, t_us).is_some() {
            r.gaz = f64::NAN;
            r.axes = [f64::NAN; 3];
            r.rssi_pct = -1.0;
        }
        r
    }
    pub fn imu(&mut self, mut m: Imu, t_us: u64) -> Imu {
        if self.active(TypePanne::GyroFige, t_us).is_some() {
            let v = self.fige.or(self.dernier_sain).unwrap_or(m.gyro);
            self.fige = Some(v);
            m.gyro = v;
        } else {
            self.fige = None;
            if m.valide && m.gyro.iter().all(|v| v.is_finite()) {
                self.dernier_sain = Some(m.gyro);
            }
        }
        if let Some(p) = self.active(TypePanne::GyroPic, t_us) {
            for (i, v) in m.gyro.iter_mut().enumerate() {
                if p.axe.is_none_or(|a| a == i) {
                    *v += p.amplitude;
                }
            }
        }
        if self.active(TypePanne::GyroInvalide, t_us).is_some() {
            m.gyro = [f64::NAN; 3];
            m.valide = false;
        }
        if self.active(TypePanne::AccelInvalide, t_us).is_some() {
            m.accel = [f64::NAN; 3];
            m.valide = false;
        }
        m
    }
}

#[derive(Clone, Copy)]
pub struct ConfigCapteurs {
    pub frequence_vibration_hz: f64,
    pub amplitude_gyro: f64,
    pub amplitude_accel: f64,
    /// Écart type par échantillon.
    pub bruit_gyro: f64,
    pub bruit_accel: f64,
    pub biais_gyro: V3,
    pub biais_accel: V3,
    pub ponderation_gyro: V3,
    pub ponderation_accel: V3,
    pub proportionnelle_poussee: bool,
    /// Raie des rotors, en part des amplitudes ci-dessus. Hypothèse d'essai, 0 par défaut.
    pub part_rotor: f64,
}

impl ConfigCapteurs {
    pub fn nominale(p: &ParamsDrone) -> Self {
        Self {
            frequence_vibration_hz: p.premier_mode_vibration_hz,
            amplitude_gyro: p.amplitude_vibration_gyro_rad_s,
            amplitude_accel: p.amplitude_vibration_accel_m_s2,
            bruit_gyro: p.bruit_gyro_rad_s,
            bruit_accel: p.bruit_accel_m_s2,
            biais_gyro: [0.0; 3],
            biais_accel: [0.0; 3],
            ponderation_gyro: p.ponderation_vibration_gyro,
            ponderation_accel: p.ponderation_vibration_accel,
            proportionnelle_poussee: true,
            part_rotor: 0.0,
        }
    }
}

#[derive(Clone, Copy)]
pub struct Capteurs {
    config: ConfigCapteurs,
    poids_n: f64,
    /// (sinus, cosinus) des phases : trois axes de gyro, puis trois d'accéléromètre.
    phases: [[(f64, f64); 3]; 2],
}

impl Capteurs {
    pub fn new(p: &ParamsDrone, config: ConfigCapteurs, phases: [V3; 2]) -> Self {
        Self {
            config,
            poids_n: p.poids_n(),
            phases: phases.map(|v| v.map(f64::sin_cos)),
        }
    }
    pub fn phases(alea: &mut Alea) -> [V3; 2] {
        [(); 2].map(|_| [(); 3].map(|_| alea.entre(0.0, TAU)))
    }
    /// `bruit` : tirages gaussiens réduits. `rotor` : angle des rotors en radians.
    pub fn mesurer(&self, t_s: f64, e: &Etat, force: V3, rotor: f64, bruit: &[V3; 2]) -> Imu {
        let c = &self.config;
        let echelle = if c.proportionnelle_poussee {
            e.poussees.iter().sum::<f64>() / self.poids_n
        } else {
            1.0
        };
        // sin(a + phase) développé : un seul couple sinus-cosinus pour les six axes.
        let (mut s, mut co) = (TAU * c.frequence_vibration_hz * t_s).sin_cos();
        if c.part_rotor > 0.0 {
            let (sr, cr) = rotor.sin_cos();
            s += c.part_rotor * sr;
            co += c.part_rotor * cr;
        }
        let axe = |n: usize, amplitude: f64, poids: V3, sigma: f64, vrai: V3, biais: V3| {
            std::array::from_fn(|k| {
                let (sp, cp) = self.phases[n][k];
                let vibration = echelle * amplitude * poids[k] * (s * cp + co * sp);
                vrai[k] + biais[k] + vibration + sigma * bruit[n][k]
            })
        };
        Imu {
            gyro: axe(
                0,
                c.amplitude_gyro,
                c.ponderation_gyro,
                c.bruit_gyro,
                e.omega,
                c.biais_gyro,
            ),
            accel: axe(
                1,
                c.amplitude_accel,
                c.ponderation_accel,
                c.bruit_accel,
                force,
                c.biais_accel,
            ),
            valide: true,
        }
    }
}

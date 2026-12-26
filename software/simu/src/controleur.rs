//! What the simulator expects from an autopilot, and the flight kernel behind that trait.
use crate::{modele::Etat, params::ParamsDrone, V3, V4};
use controle::{
    battery::{BatteryLimits, BatteryStatus},
    guard::{self, Request},
    Profil, Vol,
};

/// Command from the pilot or the helper. Axes in rad, rad, rad/s; throttle from 0 to 1.
#[derive(Clone, Copy, Debug)]
pub struct Consigne {
    pub age_us: i64,
    pub active: bool,
    pub axes: V3,
    pub gaz: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Mesures {
    pub temps_us: u64,
    pub imu_us: u64,
    pub gyro: V3,
    pub accel: V3,
    /// Mechanical motor speed in rpm, dated at the current step.
    pub regime: Option<f64>,
    pub aide_demandee: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Repos,
    Pilote,
    Descente,
    Coupure,
    Arret,
}

#[derive(Clone, Copy, Debug)]
pub struct Sortie {
    /// Commands for M1 to M4, from 0 to 1.
    pub moteurs: V4,
    pub angles: V3,
    pub mode: Mode,
    pub aide_suivie: bool,
    pub regime_suivi: bool,
}

/// Called once per loop iteration, at a fixed period.
pub trait Controleur {
    /// Called before `pas` with the measured state, once per loop.
    fn etat(&mut self, _t_us: u64, _e: &Etat) {}
    /// Called before `pas` with the simulated battery terminal voltage in V, if simulated.
    fn tension(&mut self, _v: Option<f64>) {}
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie;
    /// Why the crash monitor cut the motors.
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        None
    }
}

/// Open-loop test flights: always the same commands.
pub struct Fixe(pub V4);

impl Controleur for Fixe {
    fn pas(&mut self, _: &Mesures, _: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        Sortie {
            moteurs: self.0,
            angles: [0.0; 3],
            mode: Mode::Pilote,
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

/// The embedded kernel (`software/vol`), in f32, at `F` iterations per second.
pub struct Noyau<const F: u32> {
    vol: Vol<F>,
    tension_v: Option<f32>,
}

/// Motor speed varies like the square root of the thrust. Throttle range of the helper.
/// Tracking is disabled if the range crosses Nyquist.
pub fn bande_regime(p: &ParamsDrone, hz: u32) -> Option<[f32; 2]> {
    let [a, b] = p.rotation_stationnaire_hz;
    let eq = p.commande_equilibre();
    let bande = [
        (a * (0.15 / eq).sqrt()) as f32,
        (b * (0.75 / eq).sqrt()) as f32,
    ];
    (bande[1] < hz as f32 * 0.5).then_some(bande)
}

impl<const F: u32> Noyau<F> {
    pub fn new(p: &ParamsDrone, angles: V3) -> Option<Self> {
        let mut kernel = Self::avec_descente(
            p,
            angles,
            if p.nom == "grand-drone" { 0.746 } else { 0.744 },
        )?;
        kernel.vol = kernel.vol.with_soft_descent();
        Some(kernel)
    }
    pub fn with_battery(p: &ParamsDrone, angles: V3, limits: BatteryLimits) -> Option<Self> {
        let mut n = Self::new(p, angles)?;
        n.vol.set_battery(limits)?;
        Some(n)
    }
    pub fn battery_limits(mut self, limits: BatteryLimits) -> Option<Self> {
        self.vol.set_battery(limits)?;
        Some(self)
    }
    pub fn with_gains(mut self, gains: controle::Gains) -> Option<Self> {
        self.vol.set_gains(gains)?;
        Some(self)
    }
    /// Gains after the takeoff check, see `Vol::set_flight_gains`.
    pub fn with_flight_gains(mut self, gains: controle::Gains) -> Option<Self> {
        self.vol.set_flight_gains(gains)?;
        Some(self)
    }
    /// Gains in use now.
    pub fn gains(&self) -> controle::Gains {
        self.vol.gains()
    }
    pub fn battery(&self) -> BatteryStatus {
        self.vol.battery()
    }
    pub fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.vol.cut_reason()
    }
    pub fn avec_descente(p: &ParamsDrone, angles: V3, fraction: f64) -> Option<Self> {
        Vol::initialiser(Profil {
            gaz_descente: (p.commande_equilibre() * fraction) as f32,
            angles: angles.map(|x| x as f32),
            drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
            frequence: p.filtre_coupe_bande_hz as f32,
            bande: bande_regime(p, F),
        })
        .map(|vol| Self {
            vol,
            tension_v: None,
        })
    }
}

impl<const F: u32> Controleur for Noyau<F> {
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.vol.cut_reason()
    }
    fn tension(&mut self, v: Option<f64>) {
        self.tension_v = v.map(|x| x as f32);
    }
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let requete = |c: Consigne| Request {
            age_us: c.age_us,
            enabled: c.active,
            axes: c.axes.map(|x| x as f32),
            throttle: c.gaz as f32,
        };
        let s = self.vol.pas_battery(
            controle::Mesures {
                temps_us: m.temps_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|x| x as f32),
                accel: m.accel.map(|x| x as f32),
                rpm: m.regime.map(|r| (m.temps_us, r as f32)),
                aide_demandee: m.aide_demandee,
            },
            radio.map(requete),
            aide.map(requete),
            self.tension_v,
        );
        Sortie {
            moteurs: s.moteurs.map(f64::from),
            angles: s.angles.map(f64::from),
            mode: match s.mode {
                guard::Mode::Idle => Mode::Repos,
                guard::Mode::Pilot => Mode::Pilote,
                guard::Mode::Descent => Mode::Descente,
                guard::Mode::Cut => Mode::Coupure,
                guard::Mode::Stop => Mode::Arret,
            },
            aide_suivie: s.assisted,
            regime_suivi: s.regime_suivi,
        }
    }
}

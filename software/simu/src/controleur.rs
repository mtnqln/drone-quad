//! Ce que le simulateur attend d'un pilote automatique, et le noyau de vol derrière ce trait.
use crate::{params::ParamsDrone, V3, V4};
use controle::{
    guard::{self, Request},
    Profil, Vol,
};

/// Demande du pilote ou de l'aide. Axes en rad, rad, rad/s ; gaz de 0 à 1.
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
    /// Régime mécanique en tr/min, daté du pas courant.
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
    /// Commandes de M1 à M4, de 0 à 1.
    pub moteurs: V4,
    pub angles: V3,
    pub mode: Mode,
    pub aide_suivie: bool,
    pub regime_suivi: bool,
}

/// Appelé une fois par tour de boucle, à période fixe.
pub trait Controleur {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie;
}

/// Essais en boucle ouverte : toujours les mêmes commandes.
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

/// Le noyau embarqué (`software/vol`), en f32, à `F` tours par seconde.
pub struct Noyau<const F: u32>(Vol<F>);

/// Le régime varie comme la racine de la poussée. Plage de gaz de l'aide.
/// On désactive le suivi si la plage franchit Nyquist.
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
        Self::avec_descente(
            p,
            angles,
            if p.nom == "grand-drone" { 0.746 } else { 0.744 },
        )
    }
    pub fn avec_descente(p: &ParamsDrone, angles: V3, fraction: f64) -> Option<Self> {
        Vol::initialiser(Profil {
            gaz_descente: (p.commande_equilibre() * fraction) as f32,
            angles: angles.map(|x| x as f32),
            drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
            frequence: p.filtre_coupe_bande_hz as f32,
            bande: bande_regime(p, F),
        })
        .map(Self)
    }
}

impl<const F: u32> Controleur for Noyau<F> {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let requete = |c: Consigne| Request {
            age_us: c.age_us,
            enabled: c.active,
            axes: c.axes.map(|x| x as f32),
            throttle: c.gaz as f32,
        };
        let s = self.0.pas(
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

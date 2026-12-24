//! Un vol : capteurs, radio, aide, contrôleur, puis physique. Rien n'est alloué.
//!
//! La physique avance au pas du contrôleur : la commande est constante entre deux tours,
//! et `tests/physique.rs` mesure que réduire encore ce pas ne change pas le vol.
use crate::{
    aide::{Aide, ConsigneAide, Telemetrie},
    alea::Alea,
    capteurs::{Capteurs, ConfigCapteurs, Imu, Injecteur, Radio},
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    effects::{Battery, Gusts, Power, Wind},
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params::ParamsDrone,
    pilote::Pilote,
};
use std::f64::consts::TAU;

pub const RETARD_MAX: usize = 255;

#[derive(Clone, Copy)]
pub struct Essai {
    pub drone: &'static ParamsDrone,
    pub physique: ParamsPhysique,
    pub capteurs: ConfigCapteurs,
    pub injecteur: Injecteur,
    pub depart: Etat,
    pub graine: u64,
    pub duree_us: u64,
    /// Une trame radio et une consigne d'aide toutes les `periode_us`, au moins une par pas.
    pub periode_us: u64,
    /// Fenêtre sans nouvelle trame : la dernière reçue vieillit.
    pub radio_muette: Option<(u64, u64)>,
    /// Lectures de l'IMU par seconde, au plus une par tour. La valeur est tenue entre deux.
    pub imu_hz: u32,
    /// Tours entre le calcul d'une commande et son effet, au plus `RETARD_MAX`.
    pub retard: usize,
    /// Régime des hélices en stationnaire. Il suit la racine de la poussée totale.
    pub rotor_hz: f64,
    /// Fenêtre où le régime n'est pas mesuré.
    pub regime_perdu: Option<(u64, u64)>,
    /// Random wind added to the constant one.
    pub gusts: Option<Gusts>,
    /// Battery sag and motor curve.
    pub power: Option<Power>,
}

impl Essai {
    pub fn new(drone: &'static ParamsDrone, depart: Etat, duree_us: u64, graine: u64) -> Self {
        let [a, b] = drone.rotation_stationnaire_hz;
        Self {
            drone,
            physique: ParamsPhysique::nominal(drone),
            capteurs: ConfigCapteurs::nominale(drone),
            injecteur: Injecteur::default(),
            depart,
            graine,
            duree_us,
            periode_us: 20_000,
            radio_muette: None,
            imu_hz: 8000,
            retard: 0,
            rotor_hz: 0.5 * (a + b),
            regime_perdu: None,
            gusts: None,
            power: None,
        }
    }
}

/// Un tour de boucle. `avant` est l'état mesuré, `apres` celui obtenu avec `commandes`.
pub struct Tour<'a> {
    pub t_us: u64,
    pub avant: &'a Etat,
    pub apres: &'a Etat,
    pub radio: &'a Radio,
    pub imu: &'a Imu,
    pub sortie: &'a Sortie,
}

fn dans(fenetre: Option<(u64, u64)>, t: u64) -> bool {
    fenetre.is_some_and(|(a, b)| (a..b).contains(&t))
}

/// Joue l'essai à `hz` tours par seconde et montre chaque tour à `observer`.
pub fn simuler(
    essai: &Essai,
    hz: u32,
    controleur: &mut impl Controleur,
    pilote: &Pilote,
    mut aide: Option<Aide>,
    mut observer: impl FnMut(&Tour),
) -> Result<Etat, Erreur> {
    // Les dates entières doivent tomber juste.
    if hz == 0
        || !1_000_000u32.is_multiple_of(hz)
        || essai.retard > RETARD_MAX
        || essai.imu_hz == 0
        || essai.duree_us == 0
    {
        return Err(Erreur::Parametre);
    }
    let periode = u64::from(1_000_000 / hz);
    let diviseur_imu = u64::from((hz / essai.imu_hz).max(1));
    let dt = 1.0 / f64::from(hz);
    let poids = essai.drone.poids_n();
    let mut dynamique = Dynamique::new(essai.physique, essai.depart, dt)?;
    let mut alea = Alea::new(essai.graine);
    let phases = Capteurs::phases(&mut alea);
    let capteurs = Capteurs::new(essai.drone, essai.capteurs, phases);
    let mut injecteur = essai.injecteur;
    let mut wind = essai
        .gusts
        .map(|g| Wind::new(g, essai.graine))
        .transpose()?;

    let mut battery = essai.power.map(Battery::new).transpose()?;
    let physique = &essai.physique;
    let full_thrust = 4.0
        * physique
            .poussee_max_moteur
            .min(physique.poussee_max_chassis);

    let mut attente = [[0.0; 4]; RETARD_MAX + 1];
    let mut trame = pilote.trame(0, &essai.depart);
    let mut proposition: Option<ConsigneAide> = None;
    let mut brute = None;
    let mut date_imu = 0;
    let mut precedente = None;
    let mut mode = Mode::Repos;
    let mut rotor = 0.0;

    for k in 0..essai.duree_us / periode {
        let t_us = k * periode;
        let avant = *dynamique.etat();

        if t_us.is_multiple_of(essai.periode_us.max(periode)) {
            if !dans(essai.radio_muette, t_us) {
                trame = pilote.trame(t_us, &avant);
            }
            if let Some(a) = &mut aide {
                proposition = a.consigne(&Telemetrie {
                    temps_s: t_us as f64 * 1e-6,
                    arme: mode == Mode::Pilote,
                    defaut: false,
                    angles: avant.angles(),
                    omega: avant.omega,
                    altitude: avant.position[2],
                    vitesse_z: avant.vitesse[2],
                    tension: essai.drone.tension_nominale_v,
                });
            }
        }
        let radio = injecteur.radio(trame, t_us);
        let consigne = radio.lien_ok.then(|| Consigne {
            age_us: t_us as i64 - radio.date_us as i64,
            active: radio.armement,
            axes: radio.axes,
            gaz: radio.gaz,
        });

        let lue = match brute {
            Some(m) if !k.is_multiple_of(diviseur_imu) => m,
            _ => capteurs.mesurer(
                t_us as f64 * 1e-6,
                &avant,
                dynamique.force(),
                rotor,
                &alea.bruit(),
            ),
        };
        brute = Some(lue);
        // Une panne injectée peut modifier la sortie entre deux acquisitions.
        let imu = injecteur.imu(lue, t_us);
        if k.is_multiple_of(diviseur_imu) || precedente != Some(imu) {
            date_imu = t_us;
        }
        precedente = Some(imu);

        let tours_hz =
            essai.rotor_hz * (avant.poussees.iter().sum::<f64>().max(0.0) / poids).sqrt();
        rotor = (rotor + TAU * tours_hz * dt) % TAU;

        let mesures = Mesures {
            temps_us: t_us,
            imu_us: date_imu,
            gyro: if imu.valide { imu.gyro } else { [f64::NAN; 3] },
            accel: imu.accel,
            regime: (!dans(essai.regime_perdu, t_us)).then_some(tours_hz * 60.0),
            aide_demandee: radio.aide_demandee,
        };
        let aide = proposition.map(|c| c.vers_consigne(t_us));
        let sortie = controleur.pas(&mesures, consigne, aide);
        mode = sortie.mode;

        let i = k as usize % (RETARD_MAX + 1);
        attente[i] = sortie.moteurs;
        let mut effet = attente[(i + RETARD_MAX + 1 - essai.retard) % (RETARD_MAX + 1)];
        if let Some(w) = &mut wind {
            let (mean, gust) = (essai.physique.vent, w.at(t_us));
            dynamique.set_wind(std::array::from_fn(|i| mean[i] + gust[i]))?;
        }
        if let Some(b) = &mut battery {
            let load = avant.poussees.iter().sum::<f64>() / full_thrust;
            effet = b.step(effet, load, dt);
        }
        dynamique.pas(effet)?;
        observer(&Tour {
            t_us,
            avant: &avant,
            apres: dynamique.etat(),
            radio: &radio,
            imu: &imu,
            sortie: &sortie,
        });
    }
    Ok(*dynamique.etat())
}

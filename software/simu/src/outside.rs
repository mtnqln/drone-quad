//! One simulated flight driven by an external process through stdin and stdout.
//!
//! Each step writes one state line and reads one line of hexadecimal port bytes.
//! Those bytes pass through `port::Port` at `BUDGET` bytes per step, then `aide(t)`
//! is the only assistance request given to the flight kernel.
use crate::{
    boucle::Essai,
    campagne::{observer, Bilan},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    modele::{Erreur, Etat},
    params::ParamsDrone,
    pilote::Pilote,
};
use port::{Port, BUDGET};
use std::{
    collections::VecDeque,
    io::{self, BufRead, Write},
    sync::mpsc,
    time::Duration,
};

/// Loop rate of the flight kernel guard (`software/vol/src/guard.rs`).
pub const HZ: u32 = 400;
/// Flight length of `simu demo` (`software/simu/src/main.rs`).
pub const DUREE_US: u64 = 6_000_000;
/// Altitude held by the pilot radio, as in `simu demo`.
pub const ALTITUDE_PILOTE: f64 = 2.0;
/// Maximum message validity of the port (`software/port/README.md`).
/// Host timing is *not verified*.
pub const DELAI_LECTURE: Duration = Duration::from_millis(200);
/// Input queue bound, *not verified*: oversized input drops the link.
const TAMPON_MAX: usize = 4096;

/// What came back from the external process for one step.
pub enum Recu {
    Ligne(String),
    Fin,
    Delai,
}

pub trait Lien {
    fn ecrire(&mut self, ligne: &str) -> io::Result<()>;
    fn lire(&mut self, delai: Duration) -> Recu;
}

/// Standard input and output of the simulator process.
pub struct LienStd {
    recu: mpsc::Receiver<Option<String>>,
    sortie: io::BufWriter<io::Stdout>,
}

impl LienStd {
    pub fn new() -> Self {
        let (envoi, recu) = mpsc::sync_channel(1);
        std::thread::spawn(move || {
            let stdin = io::stdin();
            let mut lecteur = stdin.lock();
            loop {
                let mut ligne = String::new();
                match lecteur.read_line(&mut ligne) {
                    Ok(0) | Err(_) => {
                        let _ = envoi.send(None);
                        break;
                    }
                    Ok(_) => {
                        if envoi.send(Some(ligne)).is_err() {
                            break;
                        }
                    }
                }
            }
        });
        Self {
            recu,
            sortie: io::BufWriter::new(io::stdout()),
        }
    }
}

impl Default for LienStd {
    fn default() -> Self {
        Self::new()
    }
}

impl Lien for LienStd {
    fn ecrire(&mut self, ligne: &str) -> io::Result<()> {
        writeln!(self.sortie, "{ligne}")?;
        self.sortie.flush()
    }

    fn lire(&mut self, delai: Duration) -> Recu {
        match self.recu.recv_timeout(delai) {
            Ok(Some(ligne)) => Recu::Ligne(ligne),
            Ok(None) | Err(mpsc::RecvTimeoutError::Disconnected) => Recu::Fin,
            Err(mpsc::RecvTimeoutError::Timeout) => Recu::Delai,
        }
    }
}

/// One line: `t_us x y z vx vy vz roll pitch yaw wx wy wz au_sol`.
pub fn ligne_etat(t_us: u64, e: &Etat) -> String {
    let [x, y, z] = e.position;
    let [vx, vy, vz] = e.vitesse;
    let [roll, pitch, yaw] = e.angles();
    let [wx, wy, wz] = e.omega;
    let sol = u8::from(e.au_sol);
    format!(
        "{t_us} {x:.9} {y:.9} {z:.9} {vx:.9} {vy:.9} {vz:.9} {roll:.9} {pitch:.9} {yaw:.9} {wx:.9} {wy:.9} {wz:.9} {sol}"
    )
}

/// Hexadecimal bytes, whitespace ignored. Invalid text gives `None`.
pub fn octets_hex(ligne: &str) -> Option<Vec<u8>> {
    let texte: String = ligne.chars().filter(|c| !c.is_whitespace()).collect();
    if !texte.is_ascii() || !texte.len().is_multiple_of(2) {
        return None;
    }
    (0..texte.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&texte[i..i + 2], 16).ok())
        .collect()
}

struct Dehors<const F: u32, L: Lien> {
    noyau: Noyau<F>,
    port: Port,
    lien: L,
    tampon: VecDeque<u8>,
    actif: bool,
    lignes: u64,
    delais: u32,
}

impl<const F: u32, L: Lien> Dehors<F, L> {
    fn new(noyau: Noyau<F>, lien: L) -> Self {
        Self {
            noyau,
            port: Port::default(),
            lien,
            tampon: VecDeque::new(),
            actif: true,
            lignes: 0,
            delais: 0,
        }
    }

    fn perte(&mut self) {
        if self.actif {
            self.port.fin();
            self.tampon.clear();
            self.actif = false;
        }
    }
}

impl<const F: u32, L: Lien> Controleur for Dehors<F, L> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        if !self.actif {
            return;
        }
        let ligne = ligne_etat(t_us, e);
        if self.lien.ecrire(&ligne).is_err() {
            self.perte();
            return;
        }
        self.lignes += 1;
        match self.lien.lire(DELAI_LECTURE) {
            Recu::Ligne(ligne) => {
                if let Some(octets) = octets_hex(&ligne) {
                    if self.tampon.len() + octets.len() > TAMPON_MAX {
                        self.perte();
                    } else {
                        self.tampon.extend(octets);
                    }
                }
            }
            Recu::Fin => self.perte(),
            Recu::Delai => {
                self.delais += 1;
                self.perte();
            }
        }
    }

    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, _aide: Option<Consigne>) -> Sortie {
        let n = self.tampon.len().min(BUDGET);
        let mut bloc = [0u8; BUDGET];
        for (case, octet) in bloc.iter_mut().zip(self.tampon.drain(..n)) {
            *case = octet;
        }
        self.port.pas(m.temps_us, &bloc[..n]);
        let aide = self.port.aide(m.temps_us).map(|r| Consigne {
            age_us: r.age_us,
            active: r.enabled,
            axes: [
                f64::from(r.axes[0]),
                f64::from(r.axes[1]),
                f64::from(r.axes[2]),
            ],
            gaz: f64::from(r.throttle),
        });
        self.noyau.pas(m, radio, aide)
    }
}

/// Result of one external flight.
pub struct Rapport {
    pub bilan: Bilan,
    pub refus: u32,
    pub lignes: u64,
    pub delais: u32,
    pub fin_de_lien: bool,
}

impl Rapport {
    /// Pilot in control, airborne, no fall and no invalid command.
    pub fn vol_sur(&self) -> bool {
        self.bilan.mode == Mode::Pilote
            && self.bilan.impact.is_none()
            && !self.bilan.fin.au_sol
            && !self.bilan.commande_invalide
            && !self.bilan.moteurs_apres_arret
    }
}

fn lancer<const F: u32, L: Lien>(e: &Essai, lien: L) -> Result<Rapport, Erreur> {
    let noyau = Noyau::<F>::new(e.drone, e.depart.angles()).ok_or(Erreur::Parametre)?;
    let mut c = Dehors::new(noyau, lien);
    let mut pilote = Pilote::new(e.drone, Some(ALTITUDE_PILOTE));
    pilote.aide_us = Some((0, u64::MAX));
    let bilan = observer(e, F, &mut c, &pilote, None)?;
    Ok(Rapport {
        bilan,
        refus: c.port.refus(),
        lignes: c.lignes,
        delais: c.delais,
        fin_de_lien: !c.actif,
    })
}

/// Runs one flight with an external pilot link.
pub fn voler<L: Lien>(
    drone: &'static ParamsDrone,
    hz: u32,
    duree_us: u64,
    graine: u64,
    lien: L,
) -> Result<Rapport, Erreur> {
    let essai = Essai::new(drone, Etat::default(), duree_us, graine);
    match hz {
        400 => lancer::<400, L>(&essai, lien),
        1000 => lancer::<1000, L>(&essai, lien),
        2000 => lancer::<2000, L>(&essai, lien),
        4000 => lancer::<4000, L>(&essai, lien),
        8000 => lancer::<8000, L>(&essai, lien),
        _ => Err(Erreur::Parametre),
    }
}

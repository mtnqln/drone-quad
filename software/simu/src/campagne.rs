//! Random flights, all replayable by their seed, spread across several threads.
use crate::{
    aide::{Aide, Genre},
    alea::{melanger, Alea},
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne},
    controleur::{Controleur, Mode, Noyau},
    effects::{Gusts, Power},
    modele::{Erreur, Etat},
    params::ParamsDrone,
    pilote::{Manoeuvre, Pilote},
};
use std::{
    f64::consts::PI,
    sync::atomic::{AtomicUsize, Ordering},
};

/// What is kept from a flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bilan {
    pub fin: Etat,
    pub mode: Mode,
    /// First date of descent, cutoff and stop.
    pub descente_us: Option<u64>,
    pub coupure_us: Option<u64>,
    /// A radio loss stopped all motors while airborne.
    pub air_cut: bool,
    pub arret_us: Option<u64>,
    /// Angle between propeller axis and vertical (rad), in pilot mode.
    pub inclinaison_max: f64,
    /// Largest difference between true and estimated angles, roll and pitch (rad), in pilot mode.
    pub erreur_angle_max: f64,
    /// During the last second in pilot mode: RMS true rotation (rad/s, per axis),
    /// RMS variation of a motor command around the mean of the four,
    /// and share of time when a command touches 0 or 1.
    pub agitation: f64,
    pub ecart_moteurs: f64,
    pub saturation: f64,
    /// Time with a motor command at 0 or 1 during the whole piloted flight, throttle > 0.2 (s).
    pub saturated_s: f64,
    pub altitude_max: f64,
    /// Height gained during the descent without radio (m). Should stay close to zero.
    pub montee_sans_radio: f64,
    /// Vertical speed at first contact after takeoff (m/s, negative).
    pub impact: Option<f64>,
    pub aide_suivie: bool,
    /// Non-zero command while the kernel says it is stopped, cut off or at rest.
    pub moteurs_apres_arret: bool,
    pub commande_invalide: bool,
}

pub fn observer(
    essai: &Essai,
    hz: u32,
    c: &mut impl Controleur,
    pilote: &Pilote,
    aide: Option<Aide>,
) -> Result<Bilan, Erreur> {
    let mut b = Bilan {
        fin: essai.depart,
        mode: Mode::Repos,
        descente_us: None,
        coupure_us: None,
        air_cut: false,
        arret_us: None,
        inclinaison_max: 0.0,
        erreur_angle_max: 0.0,
        agitation: 0.0,
        ecart_moteurs: 0.0,
        saturation: 0.0,
        saturated_s: 0.0,
        altitude_max: essai.depart.position[2],
        montee_sans_radio: 0.0,
        impact: None,
        aide_suivie: false,
        moteurs_apres_arret: false,
        commande_invalide: false,
    };
    let (mut cos_min, mut n) = (1.0f64, 0.0);
    let mut altitude_perte = None;
    let milliseconde = u64::from(hz / 1000).max(1);
    let mut k = 0u64;
    let mut next_angle_k = 0u64;
    b.fin = simuler(essai, hz, c, pilote, aide, |t| {
        let s = t.sortie;
        let check_angle = k == next_angle_k;
        if check_angle {
            next_angle_k += milliseconde;
        }
        b.mode = s.mode;
        b.aide_suivie |= s.aide_suivie;
        b.commande_invalide |= !s.moteurs.iter().all(|m| (0.0..=1.0).contains(m));
        b.altitude_max = b.altitude_max.max(t.apres.position[2]);
        if !t.avant.au_sol && t.apres.au_sol && b.altitude_max > 0.2 {
            b.impact.get_or_insert(t.avant.vitesse[2]);
        }
        if !t.avant.au_sol && b.coupure_us.is_none() {
            b.air_cut |=
                s.mode == Mode::Coupure || (s.mode == Mode::Descente && s.moteurs == [0.; 4]);
        }
        let date = match s.mode {
            Mode::Descente => Some(&mut b.descente_us),
            Mode::Coupure => Some(&mut b.coupure_us),
            Mode::Arret => Some(&mut b.arret_us),
            _ => None,
        };
        if let Some(d) = date {
            d.get_or_insert(t.t_us);
        }
        if s.mode == Mode::Descente {
            let z = t.avant.position[2];
            let gagnee = t.apres.position[2] - *altitude_perte.get_or_insert(z);
            b.montee_sans_radio = b.montee_sans_radio.max(gagnee);
        }
        if matches!(s.mode, Mode::Repos | Mode::Coupure | Mode::Arret) {
            b.moteurs_apres_arret |= s.moteurs != [0.0; 4];
        }
        if s.mode == Mode::Pilote && !t.avant.au_sol {
            cos_min = cos_min.min(t.avant.cos_inclinaison());
            // True angles are expensive: once per millisecond is enough.
            if check_angle {
                let vrais = t.avant.angles();
                for (vrai, estime) in vrais.iter().zip(s.angles).take(2) {
                    b.erreur_angle_max = b.erreur_angle_max.max((vrai - estime).abs());
                }
            }
            if t.radio.gaz > 0.2 && s.moteurs.iter().any(|m| *m <= 0.0 || *m >= 1.0) {
                b.saturated_s += 1.0 / f64::from(hz);
            }
            if t.t_us + 1_000_000 >= essai.duree_us {
                let moyenne = s.moteurs.iter().sum::<f64>() / 4.0;
                b.agitation += t.avant.omega.iter().map(|o| o * o).sum::<f64>() / 3.0;
                b.ecart_moteurs +=
                    s.moteurs.iter().map(|m| (m - moyenne).powi(2)).sum::<f64>() / 4.0;
                // Throttle almost cut, touching 0 comes from the pilot and not from agitation.
                if t.radio.gaz > 0.2 {
                    b.saturation += f64::from(s.moteurs.iter().any(|m| *m <= 0.0 || *m >= 1.0));
                }
                n += 1.0;
            }
        }
        k += 1;
    })?;
    if n > 0.0 {
        b.agitation = (b.agitation / n).sqrt();
        b.ecart_moteurs = (b.ecart_moteurs / n).sqrt();
        b.saturation /= n;
    }
    b.inclinaison_max = cos_min.clamp(-1.0, 1.0).acos();
    Ok(b)
}

/// Flies the kernel. Rates: 400, 1000, 2000, 4000 and 8000 Hz.
pub fn voler(essai: &Essai, hz: u32, pilote: &Pilote, aide: Option<Aide>) -> Result<Bilan, Erreur> {
    fn lancer<const F: u32>(e: &Essai, p: &Pilote, aide: Option<Aide>) -> Result<Bilan, Erreur> {
        let mut noyau = Noyau::<F>::new(e.drone, e.depart.angles()).ok_or(Erreur::Parametre)?;
        observer(e, F, &mut noyau, p, aide)
    }
    match hz {
        400 => lancer::<400>(essai, pilote, aide),
        1000 => lancer::<1000>(essai, pilote, aide),
        2000 => lancer::<2000>(essai, pilote, aide),
        4000 => lancer::<4000>(essai, pilote, aide),
        8000 => lancer::<8000>(essai, pilote, aide),
        _ => Err(Erreur::Parametre),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Incident {
    Aucun,
    RadioCourte,
    RadioLongue,
    RadioMuette,
    RadioInvalide,
    GyroFige,
    PicFort,
    PicFaible,
    GyroInvalide,
    AccelInvalide,
    RegimePerdu,
    AideSaine,
    AideFigee,
    AideNonFinie,
    AideExtreme,
    AidePlantee,
}

pub const INCIDENTS: [Incident; 16] = [
    Incident::Aucun,
    Incident::RadioCourte,
    Incident::RadioLongue,
    Incident::RadioMuette,
    Incident::RadioInvalide,
    Incident::GyroFige,
    Incident::PicFort,
    Incident::PicFaible,
    Incident::GyroInvalide,
    Incident::AccelInvalide,
    Incident::RegimePerdu,
    Incident::AideSaine,
    Incident::AideFigee,
    Incident::AideNonFinie,
    Incident::AideExtreme,
    Incident::AidePlantee,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Echec {
    /// Impossible calculation or infinite state.
    Calcul(Erreur),
    CommandeInvalide,
    MoteursApresArret,
    /// Final mode or reaction date different from what the failure requires.
    MauvaiseReaction,
    /// More than 60° tilt under pilot control.
    Bascule,
    /// The drone still turns at more than 0.3 rad/s RMS, sticks at neutral.
    Oscillation,
    /// Sticks at neutral, a command touches 0 or 1 more than one loop out of five.
    MoteursSatures,
    /// More than 1 m gained during the descent without radio.
    MonteeSansRadio,
    /// Contact with the ground without a failure that explains it.
    Chute,
}

/// A randomly drawn flight, fully determined by its seed and its drone.
pub struct Plan {
    pub essai: Essai,
    pub pilote: Pilote,
    pub aide: Option<Aide>,
    pub incident: Incident,
    pub debut_us: u64,
}

pub fn tirer(drone: &'static ParamsDrone, graine: u64) -> Plan {
    let a = &mut Alea::new(graine);
    let au_sol = a.parmi(2) == 0;
    let depart = if au_sol {
        Etat::default()
    } else {
        let angles = [a.entre(-0.2, 0.2), a.entre(-0.2, 0.2), a.entre(-PI, PI)];
        Etat::stationnaire(drone, 2.0, angles)
    };
    let mut e = Essai::new(drone, depart, 7_000_000, melanger(graine));

    // Variations chosen for the test flight, not measured: most of the project's
    // physical parameters are still hypotheses.
    let p = &mut e.physique;
    p.masse *= a.entre(0.9, 1.1);
    p.inertie = p.inertie.map(|i| i * a.entre(0.8, 1.25));
    p.tau_moteur *= a.entre(0.6, 1.5);
    p.poussee_max_moteur *= a.entre(0.85, 1.15);
    p.facteurs = p.facteurs.map(|_| a.entre(0.93, 1.0));
    p.vent = [a.entre(-2.0, 2.0), a.entre(-2.0, 2.0), 0.0];
    let c = &mut e.capteurs;
    c.frequence_vibration_hz *= a.entre(0.85, 1.15);
    let vibration = a.entre(0.0, 2.0);
    c.amplitude_gyro *= vibration;
    c.amplitude_accel *= vibration;
    let bruit = a.entre(0.5, 4.0);
    c.bruit_gyro *= bruit;
    c.bruit_accel *= bruit;
    c.biais_gyro = c.biais_gyro.map(|_| a.entre(-0.01, 0.01));
    c.biais_accel = c.biais_accel.map(|_| a.entre(-0.2, 0.2));
    c.part_rotor = a.unite();
    let [bas, haut] = drone.rotation_stationnaire_hz;
    e.rotor_hz = a.entre(bas, haut);
    e.imu_hz = 1000 << a.parmi(4);

    let mut pilote = Pilote::new(drone, Some(2.0));
    let axes = |a: &mut Alea| {
        [
            a.entre(-0.35, 0.35),
            a.entre(-0.35, 0.35),
            a.entre(-1.5, 1.5),
        ]
    };
    for (m, debut_us) in pilote.manoeuvres.iter_mut().zip([1_200_000, 4_000_000]) {
        *m = Some(Manoeuvre {
            debut_us,
            fin_us: debut_us + a.entre(200e3, 800e3) as u64,
            axes: axes(a),
        });
    }

    let incident = INCIDENTS[a.parmi(INCIDENTS.len())];
    let debut_us = a.entre(2_200e3, 2_900e3) as u64;
    let jusqu_au_bout = u64::MAX;
    let duree = a.entre(100e3, 900e3) as u64;
    let panne = |genre, fin| Injecteur::new(&[Panne::new(genre, debut_us, fin)]);
    let mut aide = None;
    let mut aider = |genre| {
        aide = Some(Aide::new(drone, genre));
        pilote.aide_us = Some((debut_us, debut_us + 1_000_000));
    };
    match incident {
        Incident::Aucun => {}
        Incident::RadioCourte => {
            e.injecteur = panne(TypePanne::PerteRadio, debut_us + duree / 2);
        }
        Incident::RadioLongue => e.injecteur = panne(TypePanne::PerteRadio, jusqu_au_bout),
        Incident::RadioMuette => e.radio_muette = Some((debut_us, jusqu_au_bout)),
        Incident::RadioInvalide => {
            e.injecteur = panne(TypePanne::RadioInvalide, debut_us + duree / 2);
        }
        Incident::GyroFige => e.injecteur = panne(TypePanne::GyroFige, jusqu_au_bout),
        Incident::PicFort | Incident::PicFaible => {
            let fort = incident == Incident::PicFort;
            let mut p = Panne::new(TypePanne::GyroPic, debut_us, debut_us + 5_000);
            p.amplitude = if fort {
                a.entre(45.0, 80.0)
            } else {
                a.entre(-10.0, 10.0)
            };
            p.axe = Some(a.parmi(3));
            e.injecteur = Injecteur::new(&[p]);
        }
        Incident::GyroInvalide => {
            e.injecteur = panne(TypePanne::GyroInvalide, debut_us + 2_500);
        }
        Incident::AccelInvalide => {
            e.injecteur = panne(TypePanne::AccelInvalide, debut_us + 2_500);
        }
        Incident::RegimePerdu => e.regime_perdu = Some((debut_us, debut_us + duree)),
        Incident::AideSaine => aider(Genre::Stationnaire { altitude: 2.0 }),
        Incident::AideFigee => aider(Genre::Figee {
            date_s: None,
            apres: a.parmi(200) as u64,
        }),
        Incident::AideNonFinie => aider(Genre::NonFinie {
            infini: a.parmi(2) == 0,
        }),
        Incident::AideExtreme => aider(Genre::Extreme),
        Incident::AidePlantee => aider(Genre::Plantee),
    }
    Plan {
        essai: e,
        pilote,
        aide,
        incident,
        debut_us,
    }
}

/// The same flight as `tirer` with more wind, gusts, a used battery and a motor curve.
/// The added draws have their own random stream. Ranges are assumptions.
pub fn draw_gusts(drone: &'static ParamsDrone, seed: u64) -> Plan {
    let mut plan = tirer(drone, seed);
    let a = &mut Alea::new(melanger(seed ^ 0x6861_7273));
    // Up to 6 m/s per axis instead of 2.
    let wind = &mut plan.essai.physique.vent;
    *wind = wind.map(|w| 3.0 * w);
    plan.essai.gusts = Some(Gusts::STRONG.scaled(a.entre(0.0, 1.5)));
    let mut power = Power::severe(a.entre(0.2, 1.0));
    power.curve = a.entre(0.0, 0.6);
    plan.essai.power = Some(power);
    crate::study::trim(&mut plan.pilote, plan.essai.power);
    plan
}

impl Plan {
    /// Compares the flight to what `software/vol` promises for this incident.
    pub fn juger(&self, b: &Result<Bilan, Erreur>, hz: u32) -> Option<Echec> {
        let b = match b {
            Ok(b) => b,
            Err(e) => return Some(Echec::Calcul(*e)),
        };
        if b.commande_invalide {
            return Some(Echec::CommandeInvalide);
        }
        if b.moteurs_apres_arret {
            return Some(Echec::MoteursApresArret);
        }
        let t = self.debut_us;
        let tour = u64::from(1_000_000 / hz);
        let entre = |d: Option<u64>, min: u64, max: u64| {
            d.is_some_and(|d| (min..=max + 2 * tour).contains(&d))
        };
        // The soft descent stops the motors once on the ground, after 10 s at most.
        let landed = b.fin.au_sol && b.impact.is_some();
        let stop = |loss: u64| loss + if landed { 10_000_000 } else { 3_000_000 };
        use Incident::*;
        let reaction = match self.incident {
            GyroFige => entre(b.arret_us, t, t + 50_000),
            PicFort | GyroInvalide | AccelInvalide => entre(b.arret_us, t, t),
            RadioLongue => {
                entre(b.descente_us, t, t) && entre(b.coupure_us, t + 3_000_000, stop(t))
            }
            // The last frame has up to 20 ms at the start of the window, then 500 ms of grace.
            RadioMuette => {
                entre(b.descente_us, t + 480_000, t + 500_000)
                    && entre(b.coupure_us, t + 3_480_000, stop(t + 500_000))
            }
            RadioCourte | RadioInvalide => entre(b.descente_us, t, t) && b.mode == Mode::Pilote,
            _ => b.mode == Mode::Pilote && b.descente_us.is_none(),
        };
        if b.air_cut || !reaction || (b.mode == Mode::Pilote && b.arret_us.is_some()) {
            return Some(Echec::MauvaiseReaction);
        }
        if b.inclinaison_max > PI / 3.0 {
            return Some(Echec::Bascule);
        }
        if b.montee_sans_radio > 1.0 {
            return Some(Echec::MonteeSansRadio);
        }
        if b.mode == Mode::Pilote {
            if b.agitation > 0.3 {
                return Some(Echec::Oscillation);
            }
            if b.saturation > 0.2 {
                return Some(Echec::MoteursSatures);
            }
            // A descent can land the drone; the pilot then makes it take off again.
            if b.impact.is_some() && b.descente_us.is_none() {
                return Some(Echec::Chute);
            }
        }
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resultat {
    pub graine: u64,
    pub incident: Incident,
    pub bilan: Result<Bilan, Erreur>,
    pub echec: Option<Echec>,
}

/// Seed of flight `i`: it is enough to replay it with `jouer`.
pub fn graine_du_vol(base: u64, i: u64) -> u64 {
    // 32 bits to stay easy to copy.
    melanger(base ^ melanger(i)) >> 32
}

pub fn jouer(drone: &'static ParamsDrone, hz: u32, graine: u64) -> Resultat {
    play(tirer(drone, graine), hz, graine)
}

pub fn play_gusts(drone: &'static ParamsDrone, hz: u32, seed: u64) -> Resultat {
    play(draw_gusts(drone, seed), hz, seed)
}

fn play(plan: Plan, hz: u32, graine: u64) -> Resultat {
    let bilan = voler(&plan.essai, hz, &plan.pilote, plan.aide);
    Resultat {
        graine,
        incident: plan.incident,
        echec: plan.juger(&bilan, hz),
        bilan,
    }
}

/// Results in flight order, identical whatever the number of threads.
pub fn campagne(
    drone: &'static ParamsDrone,
    hz: u32,
    base: u64,
    vols: usize,
    fils: usize,
) -> Vec<Resultat> {
    campaign(drone, hz, base, vols, fils, jouer)
}

/// `player` is `jouer` or `play_gusts`. Both use the same judge.
pub type Player = fn(&'static ParamsDrone, u32, u64) -> Resultat;

pub fn campaign(
    drone: &'static ParamsDrone,
    hz: u32,
    base: u64,
    vols: usize,
    fils: usize,
    player: Player,
) -> Vec<Resultat> {
    let suivant = AtomicUsize::new(0);
    let mut tous: Vec<(usize, Resultat)> = std::thread::scope(|s| {
        let equipe: Vec<_> = (0..fils.max(1))
            .map(|_| {
                s.spawn(|| {
                    let mut faits = Vec::new();
                    loop {
                        let i = suivant.fetch_add(1, Ordering::Relaxed);
                        if i >= vols {
                            return faits;
                        }
                        faits.push((i, player(drone, hz, graine_du_vol(base, i as u64))));
                    }
                })
            })
            .collect();
        equipe
            .into_iter()
            .flat_map(|f| f.join().expect("un fil de calcul s'est arrêté"))
            .collect()
    });
    tous.sort_unstable_by_key(|(i, _)| *i);
    tous.into_iter().map(|(_, r)| r).collect()
}

/// Four additional flights without changing the draw of historical seeds.
/// At 1 s, suspend the ticks or hold the last IMU, up to the limit and then beyond.
pub fn incidents_temps(p: &'static ParamsDrone, hz: u32) -> bool {
    use crate::controleur::{Consigne, Mesures, Sortie};
    struct Retard<C> {
        noyau: C,
        top: bool,
        fin: u64,
        dernier: Option<(Mesures, Sortie)>,
    }
    impl<C: Controleur> Controleur for Retard<C> {
        fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
            let mut x = *m;
            if (1_000_000..self.fin).contains(&m.temps_us) {
                let (ancien, s) = self.dernier.unwrap();
                if self.top {
                    return s;
                }
                x.imu_us = ancien.imu_us;
                x.gyro = ancien.gyro;
                x.accel = ancien.accel;
            }
            let s = self.noyau.pas(&x, r, a);
            self.dernier = Some((x, s));
            s
        }
    }
    fn verifier<const F: u32>(p: &'static ParamsDrone) -> bool {
        let tour = 1_000_000 / u64::from(F);
        let e = Essai::new(p, Etat::stationnaire(p, 2., [0.; 3]), 3_000_000, 1);
        for top in [true, false] {
            for long in [false, true] {
                let fin = 1_002_500 + if long { tour } else { 0 };
                let mut c = Retard {
                    noyau: Noyau::<F>::new(p, [0.; 3]).unwrap(),
                    top,
                    fin,
                    dernier: None,
                };
                let Ok(b) = observer(&e, F, &mut c, &Pilote::new(p, Some(2.)), None) else {
                    return false;
                };
                let ok = if long {
                    b.mode == Mode::Arret && b.arret_us == Some(if top { fin } else { 1_002_500 })
                } else {
                    b.mode == Mode::Pilote
                        && b.arret_us.is_none()
                        && b.impact.is_none()
                        && b.agitation < 0.05
                };
                if !ok || b.moteurs_apres_arret || b.commande_invalide {
                    eprintln!("top {top} long {long} {b:?}");
                    return false;
                }
            }
        }
        true
    }
    match hz {
        400 => verifier::<400>(p),
        8000 => verifier::<8000>(p),
        _ => false,
    }
}

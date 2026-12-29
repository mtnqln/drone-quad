//! Replays the flights recorded from Python in Rust (`reference/traces/`).
use simu::{
    aide::{Aide, Genre, Telemetrie},
    capteurs::{Capteurs, ConfigCapteurs, Imu, Injecteur, Panne, Radio, TypePanne},
    diagnostic::{analyser, Statut},
    modele::{quaternion, Dynamique, Etat, ParamsPhysique},
    params::ParamsDrone,
    scenarios::physiques,
};
use std::{collections::BTreeMap, f64::consts::TAU};

/// Largest difference seen per quantity, and tolerance. Each tolerance is at least five times
/// the difference measured on 24 December 2026 (visible with `cargo test -- --nocapture`).
#[derive(Default)]
struct Ecarts(BTreeMap<&'static str, (f64, f64)>);

impl Ecarts {
    fn noter(&mut self, nom: &'static str, tolerance: f64, a: &[f64], b: &[f64]) {
        assert_eq!(a.len(), b.len(), "{nom}");
        let max = &mut self.0.entry(nom).or_insert((0.0, tolerance)).0;
        for (x, y) in a.iter().zip(b) {
            assert_eq!(x.is_nan(), y.is_nan(), "{nom} : {a:?} et {b:?}");
            if x != y && !x.is_nan() {
                *max = max.max((x - y).abs());
            }
        }
    }
    fn conclure(self, drone: &str) {
        for (nom, (max, _)) in &self.0 {
            println!("{drone} {nom:<22} {max:.1e}");
        }
        for (nom, (max, tolerance)) in self.0 {
            assert!(max <= tolerance, "{drone} {nom} : {max:e} > {tolerance:e}");
        }
    }
}

fn nombres(mots: &[&str]) -> Vec<f64> {
    mots.iter().map(|m| m.parse().unwrap()).collect()
}
fn trois(v: &[f64]) -> [f64; 3] {
    v[..3].try_into().unwrap()
}
fn quatre(v: &[f64]) -> [f64; 4] {
    v[..4].try_into().unwrap()
}
fn us(s: f64) -> u64 {
    (s * 1e6).round() as u64
}

/// Position, velocity, angles, rotation, thrusts, ground contact, specific force.
fn comparer_etat(ec: &mut Ecarts, d: &Dynamique, v: &[f64]) {
    let e = d.etat();
    ec.noter("position m", 5e-13, &e.position, &v[..3]);
    ec.noter("vitesse m/s", 1e-12, &e.vitesse, &v[3..6]);
    let ecart = e.angles().into_iter().zip(&v[6..9]).map(|(a, b)| {
        let x = (a - b).rem_euclid(TAU);
        x.min(TAU - x)
    });
    ec.noter("angles rad", 3e-12, &ecart.collect::<Vec<_>>(), &[0.0; 3]);
    ec.noter("rotation rad/s", 5e-13, &e.omega, &v[9..12]);
    ec.noter("poussées N", 5e-14, &e.poussees, &v[12..16]);
    assert_eq!(e.au_sol, v[16] == 1.0);
    ec.noter("force spécifique m/s²", 5e-13, &d.force(), &v[17..20]);
}

struct Cas {
    dt: f64,
    physique: ParamsPhysique,
    config: ConfigCapteurs,
    phases: [[f64; 3]; 2],
    pannes: Vec<Panne>,
    vol: Option<(Dynamique, Injecteur)>,
    instant: Option<Dynamique>,
    pas: u64,
}

fn rejouer(p: &'static ParamsDrone) {
    let chemin = format!(
        "{}/reference/traces/{}.txt",
        env!("CARGO_MANIFEST_DIR"),
        p.nom
    );
    let texte = std::fs::read_to_string(chemin).unwrap();
    let scenarios = physiques(p).unwrap();
    let ec = &mut Ecarts::default();
    let mut cas: Option<Cas> = None;
    let mut signal = (0.0, Vec::new());
    let mut aide: Option<(String, Aide)> = None;
    let mut lus = BTreeMap::new();

    for ligne in texte.lines().filter(|l| !l.starts_with('#')) {
        let mots: Vec<&str> = ligne.split_whitespace().collect();
        *lus.entry(mots[0].to_string()).or_insert(0) += 1;
        match mots[0] {
            "DRONE" => assert_eq!(mots[1], p.nom),
            "CAS" => {
                cas = Some(Cas {
                    dt: mots[2].parse().unwrap(),
                    physique: ParamsPhysique::nominal(p),
                    config: ConfigCapteurs::nominale(p),
                    phases: [[0.0; 3]; 2],
                    pannes: Vec::new(),
                    vol: None,
                    instant: None,
                    pas: 0,
                });
            }
            "PARAMS" => {
                let (v, q) = (nombres(&mots[1..]), &mut cas.as_mut().unwrap().physique);
                (q.poussee_max_moteur, q.tau_moteur) = (v[0], v[1]);
                (q.facteurs, q.vent) = (quatre(&v[2..]), trois(&v[6..]));
                q.couple_parasite = trois(&v[9..]);
            }
            "CAPT" => {
                let (v, c) = (nombres(&mots[2..]), cas.as_mut().unwrap());
                c.phases = [trois(&v), trois(&v[3..])];
                c.config.frequence_vibration_hz = v[6];
                (c.config.amplitude_gyro, c.config.amplitude_accel) = (v[7], v[8]);
                (c.config.bruit_gyro, c.config.bruit_accel) = (v[9], v[10]);
            }
            "FAUTE" => {
                let genre = match mots[1] {
                    "perte_radio" => TypePanne::PerteRadio,
                    "radio_invalide" => TypePanne::RadioInvalide,
                    "gyro_fige" => TypePanne::GyroFige,
                    "gyro_pic" => TypePanne::GyroPic,
                    "gyro_invalide" => TypePanne::GyroInvalide,
                    "accel_invalide" => TypePanne::AccelInvalide,
                    autre => panic!("panne inconnue {autre}"),
                };
                let v = nombres(&mots[2..]);
                let mut x = Panne::new(genre, us(v[0]), us(v[1]));
                x.amplitude = v[2];
                x.axe = (v[3] >= 0.0).then_some(v[3] as usize);
                cas.as_mut().unwrap().pannes.push(x);
            }
            "INIT" => {
                let (v, c) = (nombres(&mots[2..]), cas.as_mut().unwrap());
                let depart = Etat {
                    position: trois(&v),
                    vitesse: trois(&v[3..]),
                    q: quaternion(trois(&v[6..])),
                    omega: trois(&v[9..]),
                    poussees: quatre(&v[12..]),
                    au_sol: v[16] == 1.0,
                };
                // Python still uses old thrust at k1, then target at k2..k4.
                // A 1 ns lag reproduces that exact history at 2.5 ms. The true
                // zero-lag step is checked against closed forms in physics_check.
                let mut replay = c.physique;
                if replay.tau_moteur == 0. {
                    assert_eq!(c.dt, 0.0025);
                    c.instant = Some(Dynamique::new(replay, depart, c.dt).unwrap());
                    replay.tau_moteur = 1e-9;
                }
                let d = Dynamique::new(replay, depart, c.dt).unwrap();
                c.vol = Some((d, Injecteur::new(&c.pannes)));
            }
            "C" => {
                let c = cas.as_mut().unwrap();
                let cmd = quatre(&nombres(&mots[1..]));
                c.vol.as_mut().unwrap().0.pas(cmd).unwrap();
                // Also fly every recorded step at zero lag. It must match motors
                // already at the target, independent of the preceding command.
                if let Some(d) = &mut c.instant {
                    let mut spun = *d.etat();
                    spun.poussees = cmd.map(|u| u * c.physique.poussee_max_moteur);
                    let mut reference = Dynamique::new(c.physique, spun, c.dt).unwrap();
                    reference.pas(cmd).unwrap();
                    d.pas(cmd).unwrap();
                    assert_eq!(d.etat(), reference.etat());
                    assert_eq!(d.force(), reference.force());
                }
                c.pas += 1;
            }
            "E" => {
                let c = cas.as_ref().unwrap();
                assert_eq!(mots[1].parse::<i64>().unwrap() + 1, c.pas as i64);
                comparer_etat(ec, &c.vol.as_ref().unwrap().0, &nombres(&mots[2..]));
            }
            "M" => {
                let (v, c) = (nombres(&mots[2..]), cas.as_mut().unwrap());
                let (d, injecteur) = c.vol.as_mut().unwrap();
                assert_eq!(mots[1].parse(), Ok(c.pas));
                let t = c.pas as f64 * c.dt;
                // Python draws gyro then accelerometer, axis by axis.
                let bruit = [[v[0], v[2], v[4]], [v[1], v[3], v[5]]];
                let m = Capteurs::new(p, c.config, c.phases).mesurer(
                    t,
                    d.etat(),
                    d.force(),
                    0.0,
                    &bruit,
                );
                let m: Imu = injecteur.imu(m, us(t));
                ec.noter("gyro mesuré rad/s", 5e-13, &m.gyro, &v[6..9]);
                ec.noter("accel mesurée m/s²", 5e-13, &m.accel, &v[9..12]);
                assert_eq!(m.valide, v[12] == 1.0);
            }
            "R" => {
                let (v, c) = (nombres(&mots[2..]), cas.as_ref().unwrap());
                let t = us(c.pas as f64 * c.dt);
                assert_eq!(mots[1].parse(), Ok(c.pas));
                // Only the effects of faults are compared: outside a fault, the frame is the input.
                let injecteur = &c.vol.as_ref().unwrap().1;
                let invalide = injecteur.active(TypePanne::RadioInvalide, t).is_some();
                let entree = Radio {
                    date_us: t,
                    lien_ok: true,
                    armement: true,
                    aide_demandee: v[2] == 1.0,
                    gaz: if invalide { 0.5 } else { v[3] },
                    axes: if invalide { [0.1; 3] } else { trois(&v[4..]) },
                    rssi_pct: 100.0,
                };
                let r = injecteur.radio(entree, t);
                assert_eq!((r.lien_ok, r.armement), (v[0] == 1.0, v[1] == 1.0));
                ec.noter("radio", 0.0, &[r.gaz, r.rssi_pct], &[v[3], v[7]]);
                ec.noter("radio", 0.0, &r.axes, &v[4..7]);
            }
            "FIN" => cas = None,
            "S" => {
                let s = scenarios.iter().find(|s| s.nom == mots[1]).unwrap();
                assert!(s.reussi && mots[2] == "1", "{} {:?}", s.nom, s.observe);
                assert_eq!(s.observe.len(), mots.len() - 3);
                for ((nom, vu), attendu) in s.observe.iter().zip(&mots[3..]) {
                    let (cle, valeur) = attendu.split_once('=').unwrap();
                    assert_eq!(cle, *nom);
                    // The peak-to-noise ratio depends on the random draw: it only has a threshold.
                    if cle != "snr" {
                        ec.noter("scénarios", 5e-14, &[*vu], &nombres(&[valeur]));
                    }
                }
            }
            "V" => signal.0 = mots[2].parse().unwrap(),
            "X" => signal.1 = nombres(&mots[1..]),
            "VR" => {
                let d = analyser(p, &signal.1, signal.0).unwrap();
                let statut = match d.statut {
                    Statut::ConformeModele => "conforme_modele",
                    Statut::DecalageDetecte => "decalage_detecte",
                    Statut::HorsToleranceModele => "hors_tolerance_modele",
                    Statut::SignalCalme => "signal_calme",
                };
                assert_eq!(statut, mots[1]);
                let vu = [
                    d.frequence_hz.unwrap_or(-1.0),
                    d.amplitude,
                    d.rapport,
                    d.filtre_conseille_hz.unwrap_or(-1.0),
                    f64::from(d.changer_filtre),
                ];
                ec.noter("diagnostic", 1e-11, &vu, &nombres(&mots[2..]));
            }
            "A" => {
                if aide.as_ref().is_none_or(|(nom, _)| nom != mots[1]) {
                    let figee = |date_s, apres| Genre::Figee { date_s, apres };
                    let genre = match mots[1] {
                        "stationnaire" => Genre::Stationnaire { altitude: 1.5 },
                        "atterrissage" => Genre::Atterrissage {
                            vitesse: -0.4,
                            coupure: 0.05,
                        },
                        "fige" => figee(Some(0.10), 0),
                        "fige_apres_3" => figee(None, 3),
                        "nan" => Genre::NonFinie { infini: false },
                        "inf" => Genre::NonFinie { infini: true },
                        "extreme" => Genre::Extreme,
                        autre => panic!("aide inconnue {autre}"),
                    };
                    aide = Some((mots[1].to_string(), Aide::new(p, genre)));
                }
                let fleche = mots.iter().position(|m| *m == "=>").unwrap();
                let (v, w) = (nombres(&mots[3..fleche]), nombres(&mots[fleche + 1..]));
                let c = aide.as_mut().unwrap().1.consigne(&Telemetrie {
                    temps_s: v[0],
                    arme: v[1] == 1.0,
                    angles: trois(&v[2..]),
                    omega: trois(&v[5..]),
                    altitude: v[8],
                    vitesse_z: v[9],
                    tension: v[10],
                    defaut: v[11] == 1.0,
                });
                let c = c.unwrap();
                assert_eq!(
                    (c.active, c.sequence as f64),
                    (w[0] == 1.0, w[1]),
                    "{ligne}"
                );
                let vu = [c.temps_s, c.axes[0], c.axes[1], c.axes[2], c.poussee];
                ec.noter("aides", 2e-14, &vu, &w[2..]);
            }
            autre => panic!("ligne inconnue {autre}"),
        }
    }
    // A truncated file must not pass as a success.
    let attendu = [
        ("C", 1204),
        ("E", 153),
        ("M", 148),
        ("R", 104),
        ("S", 7),
        ("VR", 4),
        ("A", 84),
    ];
    for (genre, n) in attendu {
        assert_eq!(lus[genre], n, "lignes {genre}");
    }
    std::mem::take(ec).conclure(p.nom);
}

#[test]
fn grand_drone() {
    rejouer(ParamsDrone::par_nom("grand-drone").unwrap());
}
#[test]
fn petit_drone() {
    rejouer(ParamsDrone::par_nom("petit-drone").unwrap());
}

#![forbid(unsafe_code)]
use simu::{
    boucle::Essai,
    campagne::{campagne, jouer, voler, Echec, INCIDENTS},
    effects::Gusts,
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
    scenarios,
    study::{worst, Case},
};
use std::{process::ExitCode, time::Instant};

const AIDE: &str = "Simulateur, aucun matériel connecté.
  simu demo                      un décollage et un virage, à 400 Hz et 8 kHz
  simu scenarios                 essais de référence des deux drones
  simu campagne N [GRAINE]       N vols au hasard par drone et par cadence
  simu study N                   60 s flights in gusts, worst of N seeds per line
  simu rejouer DRONE HZ GRAINE   un vol de campagne en détail";
const CADENCES: [u32; 2] = [400, 8000];

fn nombre<T: std::str::FromStr>(s: &str) -> Result<T, String> {
    s.parse().map_err(|_| format!("nombre attendu : {s}"))
}

fn demo() -> Result<bool, String> {
    let mut ok = true;
    for p in TOUS {
        for hz in CADENCES {
            let e = Essai::new(p, Etat::default(), 6_000_000, 1);
            let mut pilote = Pilote::new(p, Some(2.0));
            pilote.manoeuvres[0] = Some(Manoeuvre {
                debut_us: 3_000_000,
                fin_us: 3_500_000,
                axes: [0.2, 0.0, 0.5],
            });
            let b = voler(&e, hz, &pilote, None).map_err(|e| format!("calcul : {e:?}"))?;
            let bien = (b.fin.position[2] - 2.0).abs() < 0.3 && b.agitation < 0.1;
            ok &= bien;
            println!(
                "{:<12} {hz:>4} Hz  {}  altitude {:.2} m, inclinaison max {:.0}°, rotation finale {:.3} rad/s",
                p.nom,
                if bien { "stable  " } else { "INSTABLE" },
                b.fin.position[2],
                b.inclinaison_max.to_degrees(),
                b.agitation
            );
        }
    }
    Ok(ok)
}

fn lister(titre: &str, s: Result<Vec<scenarios::Scenario>, simu::modele::Erreur>) -> bool {
    let s = match s {
        Ok(s) => s,
        Err(e) => {
            println!("{titre} : calcul impossible ({e:?})");
            return false;
        }
    };
    let reussis = s.iter().filter(|x| x.reussi).count();
    println!("{titre} : {reussis}/{} réussis", s.len());
    for x in s.iter().filter(|x| !x.reussi) {
        println!("  ECHEC {} (graine {}) {:?}", x.nom, x.graine, x.observe);
    }
    reussis == s.len()
}

fn tous_les_scenarios() -> bool {
    let mut ok = true;
    for p in TOUS {
        ok &= lister(&format!("{}, physique", p.nom), scenarios::physiques(p));
        for hz in CADENCES {
            let titre = format!("{}, noyau à {hz} Hz", p.nom);
            ok &= lister(&titre, scenarios::noyau(p, hz));
        }
    }
    ok
}

fn lancer_campagne(vols: usize, base: u64) -> bool {
    let fils = std::thread::available_parallelism().map_or(1, |n| n.get());
    let mut ok = true;
    for p in TOUS {
        for hz in CADENCES {
            let debut = Instant::now();
            ok &= simu::campagne::incidents_temps(p, hz);
            let r = campagne(p, hz, base, vols, fils);
            let duree = debut.elapsed().as_secs_f64();
            let echecs: Vec<_> = r.iter().filter(|r| r.echec.is_some()).collect();
            ok &= echecs.is_empty();
            println!(
                "{:<12} {hz:>4} Hz  {vols} vols en {duree:.1} s, {} échecs",
                p.nom,
                echecs.len()
            );
            let montee = r
                .iter()
                .filter_map(|r| r.bilan.ok())
                .map(|b| b.montee_sans_radio)
                .fold(0., f64::max);
            println!("    Gain transitoire maximal en descente {montee:.4} m");
            // Une ligne par couple incident et échec : aucun type d'échec n'en cache un autre.
            for i in INCIDENTS {
                let mut reste: Vec<_> = echecs.iter().filter(|r| r.incident == i).collect();
                while let Some(premier) = reste.first().copied() {
                    let avant = reste.len();
                    reste.retain(|r| r.echec != premier.echec);
                    println!(
                        "    {i:?}, {:?} : {} vols, par exemple graine {}",
                        premier.echec.unwrap_or(Echec::Chute),
                        avant - reste.len(),
                        premier.graine
                    );
                }
            }
        }
    }
    ok
}

fn study(seeds: u64) {
    println!("drone         rate sticks    wind gusts bias | tilt deg (seed) | error deg (seed) | saturated s | lost");
    for drone in TOUS {
        for hz in CADENCES {
            for held in [false, true] {
                for gusts in [None, Some(Gusts::STRONG)] {
                    for wind in [0.0, 3.0, 6.0] {
                        for bias in [0.0, 0.01] {
                            let w = worst(
                                &Case {
                                    drone,
                                    hz,
                                    held,
                                    wind,
                                    gusts,
                                    bias,
                                },
                                seeds,
                            );
                            println!(
                                "{:<12} {hz:>5} {:<8} {wind:>4} {:>5} {bias:<4} | {:>5.2} ({:>10}) | {:>5.2} ({:>10}) | {:>6.3} | {}/{seeds}",
                                drone.nom,
                                if held { "held" } else { "released" },
                                if gusts.is_some() { "yes" } else { "no" },
                                w.tilt.0.to_degrees(),
                                w.tilt.1,
                                w.error.0.to_degrees(),
                                w.error.1,
                                w.saturated_s.0,
                                w.lost
                            );
                        }
                    }
                }
            }
        }
    }
}

fn trouver(nom: &str) -> Result<&'static ParamsDrone, String> {
    let mut drones = TOUS.into_iter();
    drones
        .find(|p| p.nom == nom)
        .ok_or(format!("drone inconnu : {nom}"))
}

fn executer(args: &[&str]) -> Result<bool, String> {
    match args {
        ["demo"] => demo(),
        ["scenarios"] => Ok(tous_les_scenarios()),
        ["campagne", n] => Ok(lancer_campagne(nombre(n)?, 1)),
        ["campagne", n, base] => Ok(lancer_campagne(nombre(n)?, nombre(base)?)),
        ["study", n] => {
            study(nombre(n)?);
            Ok(true)
        }
        ["rejouer", nom, hz, graine] => {
            let r = jouer(trouver(nom)?, nombre(hz)?, nombre(graine)?);
            println!("{r:#?}");
            Ok(r.echec.is_none())
        }
        _ => Err(AIDE.into()),
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    match executer(&args) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(message) => {
            eprintln!("{message}");
            ExitCode::from(2)
        }
    }
}

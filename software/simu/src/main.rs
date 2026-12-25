#![forbid(unsafe_code)]
use simu::{
    boucle::Essai,
    campagne::{campaign, jouer, play_gusts, voler, Echec, Player, INCIDENTS},
    effects::{Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
    scenarios,
    study::{descent, worst_jobs, Case},
};
use std::{process::ExitCode, time::Instant};

const AIDE: &str = "Simulateur, aucun matériel connecté.
  simu demo                          un décollage et un virage, à 400 Hz et 8 kHz
  simu scenarios                     essais de référence des deux drones
  simu campagne N [GRAINE] [--jobs J] N vols au hasard par drone et par cadence
  simu gusts N [SEED] [--jobs J]     same campaign with gusts, used battery and motor curve
  simu study N [--jobs J]            60 s flights in gusts, worst of N seeds per line
  simu rejouer DRONE HZ GRAINE       un vol de campagne en détail
  simu replay-gusts DRONE HZ SEED
  simu outside DRONE                 one flight driven by an external process (stdin/stdout)";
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

fn lancer_campagne(vols: usize, base: u64, jobs: usize, player: Player) -> bool {
    let mut ok = true;
    for p in TOUS {
        for hz in CADENCES {
            let debut = Instant::now();
            ok &= simu::campagne::incidents_temps(p, hz);
            let r = campaign(p, hz, base, vols, jobs, player);
            let duree = debut.elapsed().as_secs_f64();
            let echecs: Vec<_> = r.iter().filter(|r| r.echec.is_some()).collect();
            ok &= echecs.is_empty();
            let rate = vols as f64 / duree.max(1e-9);
            println!(
                "{:<12} {hz:>4} Hz  {vols} vols en {duree:.2} s ({rate:.0} vols/s, {jobs} jobs), {} échecs",
                p.nom,
                echecs.len()
            );
            let montee = r
                .iter()
                .filter_map(|r| r.bilan.ok())
                .map(|b| b.montee_sans_radio)
                .fold(0., f64::max);
            println!("    Gain transitoire maximal en descente {montee:.4} m");
            // One line per incident and failure pair: no failure type hides another.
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

fn study(seeds: u64, jobs: usize) {
    let table = |held: &[bool], winds: &[f64], power: Option<Power>| {
        println!("drone         rate sticks    wind gusts bias | tilt deg (seed) | error deg (seed) | saturated s | lost");
        for drone in TOUS {
            for hz in CADENCES {
                for &held in held {
                    for gusts in [None, Some(Gusts::STRONG)] {
                        for &wind in winds {
                            for bias in [0.0, 0.01] {
                                let case = Case {
                                    drone,
                                    hz,
                                    held,
                                    wind,
                                    gusts,
                                    power,
                                    bias,
                                };
                                let w = worst_jobs(&case, seeds, jobs);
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
    };
    table(&[false, true], &[0.0, 3.0, 6.0], None);
    println!("\nBattery at 20 % and motor curve");
    table(&[false, true], &[6.0], Some(Power::severe(0.2)));
    println!("\nRadio lost at 5 m: speed at the ground, m/s, 400 Hz");
    for drone in TOUS {
        for (name, power) in descents() {
            let speed = |tuned| {
                let b = descent(drone, 5.0, power, tuned).ok();
                b.and_then(|b| b.impact).unwrap_or(f64::NAN)
            };
            println!(
                "{:<12} {name:<28} descent throttle: present {:.1}, set with the curve {:.1}",
                drone.nom,
                speed(false),
                speed(true)
            );
        }
    }
}

fn descents() -> [(&'static str, Option<Power>); 4] {
    let linear = Power {
        curve: 0.0,
        ..Power::severe(0.2)
    };
    [
        ("ideal", None),
        ("battery 20 %", Some(linear)),
        ("battery 100 % and curve", Some(Power::severe(1.0))),
        ("battery 20 % and curve", Some(Power::severe(0.2))),
    ]
}

fn trouver(nom: &str) -> Result<&'static ParamsDrone, String> {
    let mut drones = TOUS.into_iter();
    drones
        .find(|p| p.nom == nom)
        .ok_or(format!("drone inconnu : {nom}"))
}

fn parse_jobs<'a>(args: &'a [&'a str]) -> Result<(usize, Vec<&'a str>), String> {
    let mut jobs = None;
    let mut rest = Vec::with_capacity(args.len());
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--jobs" {
            let val = args
                .get(i + 1)
                .ok_or_else(|| "missing value after --jobs".to_string())?;
            let n: usize = nombre(val)?;
            if n == 0 {
                return Err("--jobs must be at least 1".into());
            }
            jobs = Some(n);
            i += 2;
        } else if let Some(val) = args[i].strip_prefix("--jobs=") {
            let n: usize = nombre(val)?;
            if n == 0 {
                return Err("--jobs must be at least 1".into());
            }
            jobs = Some(n);
            i += 1;
        } else {
            rest.push(args[i]);
            i += 1;
        }
    }
    let default_jobs = std::thread::available_parallelism().map_or(1, |n| n.get());
    Ok((jobs.unwrap_or(default_jobs), rest))
}

fn executer(args: &[&str]) -> Result<bool, String> {
    let (jobs, rest) = parse_jobs(args)?;
    match rest.as_slice() {
        ["demo"] => demo(),
        ["scenarios"] => Ok(tous_les_scenarios()),
        ["campagne", n] => Ok(lancer_campagne(nombre(n)?, 1, jobs, jouer)),
        ["campagne", n, base] => Ok(lancer_campagne(nombre(n)?, nombre(base)?, jobs, jouer)),
        ["gusts", n] => Ok(lancer_campagne(nombre(n)?, 1, jobs, play_gusts)),
        ["gusts", n, base] => Ok(lancer_campagne(nombre(n)?, nombre(base)?, jobs, play_gusts)),
        ["study", n] => {
            study(nombre(n)?, jobs);
            Ok(true)
        }
        ["outside", nom] => {
            let p = trouver(nom)?;
            let r = simu::outside::voler(
                p,
                simu::outside::HZ,
                simu::outside::DUREE_US,
                1,
                simu::outside::LienStd::new(),
            )
            .map_err(|e| format!("calcul : {e:?}"))?;
            Ok(r.vol_sur())
        }
        [mode @ ("rejouer" | "replay-gusts"), nom, hz, graine] => {
            let player = if *mode == "rejouer" {
                jouer
            } else {
                play_gusts
            };
            let r = player(trouver(nom)?, nombre(hz)?, nombre(graine)?);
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

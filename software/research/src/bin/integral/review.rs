//! Round two of #313. Always run the two compiled kernels on matching inputs.
use super::*;

#[path = "prop318.rs"]
pub(super) mod prop318;

pub(super) fn weak() {
    for d in [&GRAND_DRONE, &PETIT_DRONE] {
        for hz in [1000, 2000] {
            for i in 0..24 {
                let spec = FlightSpec::sample(d, TUNE_BASE, Group::WeakMotor, i, hz);
                let v = if hz == 1000 {
                    run_vol_real::<1000>(&spec)
                } else {
                    run_vol_real::<2000>(&spec)
                };
                let f = run_fixed_real(&spec, hz);
                println!("{} {hz} {i} {} {}", d.nom, v.angle_err_deg, f.angle_err_deg);
            }
        }
    }
}

#[derive(Clone, Copy)]
enum Case {
    Healthy,
    Loss,
    Slow(PlantFault, u64),
}

fn trial(drone: &'static ParamsDrone, case: Case, seed: u64) -> (FaultTrial, u64) {
    let mut draw = simu::alea::Alea::new(seed);
    let motor = draw.parmi(4);
    let (mut t, ramp) = match case {
        Case::Healthy => (FaultTrial::in_flight(drone, PlantFault::None, seed), 0),
        Case::Loss => {
            let at_us = 1_000_000 + 2_500 * draw.parmi(1200) as u64;
            let mut t =
                FaultTrial::in_flight(drone, PlantFault::MidAirPropLoss { motor, at_us }, seed);
            t.duration_us = at_us + 1_500_000;
            (t, 0)
        }
        Case::Slow(fault, ramp) => {
            let fault = match fault {
                PlantFault::WrongProp(_) => PlantFault::WrongProp(motor),
                PlantFault::MissingProp(_) => PlantFault::MissingProp(motor),
                f => f,
            };
            let mut t = FaultTrial::takeoff(drone, fault, seed);
            t.duration_us = ramp + 1_500_000;
            t.program = StickProgram::SlowTakeoff {
                ramp_us: ramp,
                peak: drone.commande_equilibre() * draw.entre(1.1, 1.5),
            };
            (t, ramp)
        }
    };
    t.clip_accel = true;

    (t, ramp)
}

pub(super) fn loss() {
    for seed in 1_440_000..1_440_040 {
        let (t, _) = trial(&GRAND_DRONE, Case::Loss, seed);
        println!("seed {seed} {:?}", t.fault);
        let [v, f] = both::<2000>(&t);
        println!("times {:?} {:?}", v.time_to_cut_ms, f.time_to_cut_ms);
    }
}

pub(super) fn faults(base: u64, n: u64) {
    let mut cases = vec![("lost_prop", Case::Loss)];
    for ramp in [1_500_000u64, 3_000_000, 5_000_000] {
        cases.push(("wrong_prop", Case::Slow(PlantFault::WrongProp(0), ramp)));
        cases.push(("missing_prop", Case::Slow(PlantFault::MissingProp(0), ramp)));
        cases.push(("board_180", Case::Slow(PlantFault::BoardYawDeg(180), ramp)));
        cases.push(("healthy", Case::Slow(PlantFault::None, ramp)));
    }

    let review = base == 1_440_000;
    if review {
        println!("drone\tcase\tramp_ms\tkernel\tflights\tstops\tmean_stop_ms\tworst_tilt_deg\tmean_tilt_deg\tmean_alt_m");
    } else {
        cases.push(("healthy", Case::Healthy));
        println!("hz drone case ramp_ms kernel seed stop_us");
    }
    let mut tasks = Vec::new();
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for hz in if review {
            &[2000][..]
        } else {
            &[1000, 2000][..]
        } {
            for &(name, case) in &cases {
                tasks.push((drone, *hz, name, case));
            }
        }
    }
    for chunk in tasks.chunks(3) {
        std::thread::scope(|scope| {
            for &(drone, hz, name, case) in chunk {
                scope.spawn(move || {
                    let mut reports = [Vec::new(), Vec::new()];
                    for i in 0..n {
                        let seed = base + i;
                        let (t, ramp) = trial(drone, case, seed);
                        let rs = if hz == 1000 {
                            both::<1000>(&t)
                        } else {
                            both::<2000>(&t)
                        };
                        if review {
                            for (rows, r) in reports.iter_mut().zip(rs) {
                                rows.push(r);
                            }
                            continue;
                        }
                        for (k, r) in ["vol", "fixed"].into_iter().zip(rs) {
                            assert!(!r.motors_after_cut && r.stayed_cut_while_on);
                            let time = r
                                .time_to_cut_ms
                                .map_or(-1, |ms| (ms * 1000.).round() as i64);
                            println!(
                                "{hz} {} {name} {} {k} {seed} {time}",
                                drone.nom,
                                ramp / 1000
                            );
                        }
                    }
                    if review {
                        let ramp = if let Case::Slow(_, r) = case {
                            r / 1000
                        } else {
                            0
                        };
                        for (k, rs) in ["vol", "fixed"].into_iter().zip(reports) {
                            let cuts: Vec<_> = rs.iter().filter_map(|r| r.time_to_cut_ms).collect();
                            let tilt = rs.iter().map(|r| r.max_tilt_before_cut_deg);
                            println!(
                                "{}\t{name}\t{ramp}\t{k}\t{n}\t{}\t{:.0}\t{:.1}\t{:.1}\t{:.2}",
                                drone.nom,
                                cuts.len(),
                                cuts.iter().sum::<f64>() / cuts.len().max(1) as f64,
                                tilt.clone().fold(0., f64::max),
                                tilt.sum::<f64>() / n as f64,
                                rs.iter().map(|r| r.max_altitude_m).sum::<f64>() / n as f64
                            );
                        }
                    }
                });
            }
            // Join this batch before starting more workers.
        });
    }
}

// Keep the original knock limits. The same test also runs on the real kernels.
pub(super) fn knock<C: Controleur>(
    drone: &'static ParamsDrone,
    make: impl Fn() -> C,
) -> (bool, String) {
    let wanted = match drone.nom {
        "grand-drone" => [20.0, 50.2, 42.3, 115.5],
        _ => [12.6, 29.4, 24.6, 63.0],
    };
    let mut worst_msg = String::new();
    let mut ok = true;
    for share in [1.0, 0.6, 0.15] {
        for (i, limit) in wanted.into_iter().enumerate() {
            let (rate, diagonal) = ([10.0, 18.0][i % 2], (i / 2) as f64);
            let mut start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
            start.omega = [rate, rate * diagonal, 0.0];
            let mut e = Essai::new(drone, start, 4_000_000, 7);
            e.periode_us = 2_500;
            let mut pilot = Pilote::new(drone, None);
            pilot.gaz_bas_us = 2_500;
            pilot.equilibre *= share;
            let (mut worst, mut back, mut mode) = (0.0_f64, 0.0, Mode::Repos);
            simuler(&e, 400, &mut make(), &pilot, None, |t| {
                let tilt = t
                    .apres
                    .cos_inclinaison()
                    .clamp(-1.0, 1.0)
                    .acos()
                    .to_degrees();
                worst = worst.max(tilt);
                if tilt > 5.0 {
                    back = t.t_us as f64 * 1e-6;
                }
                mode = t.sortie.mode;
            })
            .unwrap();
            if mode != Mode::Pilote || worst > limit * 1.03 || back >= 0.8 {
                ok = false;
                if worst_msg.is_empty() {
                    worst_msg = format!(
                        "{} s={share} d={diagonal} r={rate}: {:.1}°(lim {:.1}°), back={:.2}s",
                        drone.nom,
                        worst,
                        limit * 1.03,
                        back
                    );
                }
            }
        }
    }
    (ok, worst_msg)
}

fn both<const F: u32>(t: &FaultTrial) -> [simu::faults::FaultReport; 2] {
    let d = t.drone;
    let mut v = simu::controleur::Noyau::<F>::new(d, t.start.angles()).unwrap();
    let mut f = sim_eval::FixedCtrl::new(d, F, false);
    [
        run_fault_with(t, F, &mut v).unwrap(),
        run_fault_with(t, F, &mut f).unwrap(),
    ]
}

pub(super) fn probe(base: u64) {
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let d = drone.nom;
        let mut ground = FaultTrial::takeoff(drone, PlantFault::None, 950);
        ground.start = tilted_ground(0.25, -0.2);
        ground.duration_us = 2_000_000;
        ground.program = StickProgram::SlowTakeoff {
            ramp_us: 2_000_000,
            peak: 0.07,
        };
        let mut bounce = FaultTrial::in_flight(drone, PlantFault::None, 701);
        bounce.start = Etat::stationnaire(drone, 1.3, [0.; 3]);
        bounce.physique.vent = [2.5, -1.5, 0.];
        bounce.gusts = Some(Gusts::STRONG);
        bounce.program = StickProgram::HardLanding {
            drop_us: 800_000,
            low_throttle: drone.commande_equilibre() * 0.60,
            catch_z: 0.,
            touch_and_go: true,
        };
        for (case, t) in [("ground", ground), ("bounce", bounce)] {
            for (k, r) in ["vol", "fixed"].into_iter().zip(both::<400>(&t)) {
                println!("{d} {k} {case} {:?} {:?}", r.final_mode, r.cut_us);
            }
        }
        let mut t = FaultTrial::takeoff(drone, PlantFault::WrongProp(0), 960);
        t.program = StickProgram::SlowTakeoff {
            ramp_us: 1_500_000,
            peak: drone.commande_equilibre() * 1.4,
        };
        for (hz, rs) in [(400, both::<400>(&t)), (8000, both::<8000>(&t))] {
            for (k, r) in ["vol", "fixed"].into_iter().zip(rs) {
                println!("{d} {k} wrong {hz} {:?}", r.time_to_cut_ms);
            }
        }
        for at_us in [1_000_000, 2_000_000] {
            let mut loss =
                FaultTrial::in_flight(drone, PlantFault::MidAirPropLoss { motor: 0, at_us }, 604);
            loss.clip_accel = true;
            loss.duration_us = at_us + 2_000_000;
            for (k, r) in ["vol", "fixed"].into_iter().zip(both::<400>(&loss)) {
                println!("{d} {k} loss {at_us} {:?}", r.time_to_cut_ms);
            }
        }
        println!(
            "{d} vol knock {:?}",
            knock(drone, || simu::controleur::Noyau::<400>::new(
                drone, [0.; 3]
            )
            .unwrap())
        );
        println!(
            "{d} fixed knock {:?}",
            knock(drone, || sim_eval::FixedCtrl::new(drone, 400, false))
        );
        for hz in [1000, 2000] {
            for i in 0..24 {
                let mut spec = FlightSpec::sample(drone, base, Group::WeakMotor, i, hz);
                spec.knock = Some(fleets::KnockSpec {
                    at_us: 2_500_000,
                    dv_world: [0.; 3],
                    domega_body: [6., -6., 0.],
                });
                let v = if hz == 1000 {
                    run_vol_real::<1000>(&spec)
                } else {
                    run_vol_real::<2000>(&spec)
                };
                let f = run_fixed_real(&spec, hz);
                println!(
                    "{d} {hz} weak_knock {i} {} {}",
                    v.stopped_or_cut, f.stopped_or_cut
                );
            }
        }
    }
}

/// Diagnostic only. Different seed and short horizon, no change to margin scoring.
pub(super) fn counts() {
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for hz in [1000, 2000] {
            let mut e = Essai::new(
                drone,
                Etat::stationnaire(drone, 2., [0.15, -0.12, 0.]),
                100_000,
                2,
            );
            e.capteurs.amplitude_gyro = 0.;
            e.capteurs.amplitude_accel = 0.;
            e.capteurs.bruit_gyro = 1e-5;
            e.capteurs.bruit_accel = 0.;
            let mut fixed = sim_eval::FixedCtrl::new(drone, hz, false);
            let mut stop = None;
            let mut peak = 0.0_f64;
            simuler(
                &e,
                hz,
                &mut fixed,
                &Pilote::new(drone, Some(2.)),
                None,
                |t| {
                    if stop.is_none() {
                        for g in t.imu.gyro {
                            peak = peak.max(g.abs() * 1024.);
                        }
                        if t.sortie.mode == Mode::Arret {
                            stop = Some(t.t_us);
                        }
                    }
                },
            )
            .unwrap();
            println!("{} {hz} peak_counts={peak:.4} stop_us={stop:?}", drone.nom);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lost_and_missing_prop_regressions() {
        for d in [&GRAND_DRONE, &PETIT_DRONE] {
            let mut counts = [0; 2];
            for seed in 1_440_000..1_440_040 {
                let case = if d.nom == GRAND_DRONE.nom {
                    Case::Loss
                } else {
                    Case::Slow(PlantFault::MissingProp(0), 5_000_000)
                };
                let (t, _) = trial(d, case, seed);
                for (n, r) in counts.iter_mut().zip(both::<2000>(&t)) {
                    *n += usize::from(r.cut_us.is_some());
                }
            }
            let required = if d.nom == GRAND_DRONE.nom {
                [40, 34]
            } else {
                [15, 10]
            };
            assert!(
                counts.into_iter().zip(required).all(|(n, min)| n >= min),
                "{counts:?}"
            );
        }
    }
}

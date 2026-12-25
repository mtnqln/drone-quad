//! Issue 210. Assumed petit-drone dynamics. Crossfire hardware is unverified.
use fixed::{Command, Kernel, Mode, Sample, Settings};
use simu::{
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne::*},
    controleur::{Consigne, Controleur, Mesures, Mode as State, Sortie},
    effects::Gusts,
    modele::Etat,
    params_generes::{GRAVITE_M_S2, PETIT_DRONE},
    pilote::Pilote,
};

struct Board {
    kernel: Kernel,
    transfer_us: u64,
    split: Option<(fixed::Fast, fixed::Slow)>,
    accel: Option<Sample>,
}

impl Controleur for Board {
    fn pas(&mut self, m: &Mesures, pilot: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        assert!(m.regime.is_none());
        let imu = Sample {
            time_us: m.temps_us + self.transfer_us,
            imu_us: m.imu_us,
            gyro: m.gyro.map(|x| (x * 1024.).round() as i16),
            accel: m.accel.map(|x| (x * 200.).round() as i16),
            gyro_valid: m.gyro.into_iter().all(f64::is_finite),
            accel_valid: m.accel.into_iter().all(f64::is_finite),
            battery_mv: None,
        };
        let radio = pilot.map(|p| Command {
            age_us: p.age_us,
            enabled: p.active,
            axes: p.axes.map(|x| (x * 1000.).round() as i16),
            throttle: (p.gaz * 2000.).round() as u16,
        });
        let out = if let Some((fast, slow)) = &mut self.split {
            let mut raw = Sample {
                gyro: m.gyro.map(|x| (x * 939.7).round() as i16),
                accel: m.accel.map(|x| (x * 208.8).round() as i16),
                ..imu
            };
            if m.temps_us.is_multiple_of(2000) {
                self.accel = Some(raw);
            }
            let held = self.accel.unwrap();
            raw.accel = held.accel;
            raw.accel_valid = held.accel_valid;
            let (motors, job) = fast.fast(&raw.scale_raw(), held.imu_us, radio);
            let d = slow.slow(job).unwrap();
            let mut out = *d.output();
            out.motors = if fast.publish(d) { [0; 4] } else { motors };
            out
        } else {
            self.kernel.step(&imu, radio)
        };
        assert!(out.motors.iter().all(|&x| x <= 2000));
        assert_eq!(out.armed, matches!(out.mode, Mode::Pilot | Mode::Descent));
        if !out.armed {
            assert_eq!(out.motors, [0; 4]);
        }
        Sortie {
            moteurs: out.motors.map(|x| f64::from(x) / 2000.),
            angles: out
                .angles_urad
                .expect("upright flight")
                .map(|x| f64::from(x) * 1e-6),
            mode: match out.mode {
                Mode::Idle => State::Repos,
                Mode::Pilot => State::Pilote,
                Mode::Descent => State::Descente,
                Mode::Cut => State::Coupure,
                Mode::Stop => State::Arret,
            },
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

#[test]
fn timing_from_capture_can_make_a_held_sample_stale() {
    let drone = &PETIT_DRONE;
    let mut run = Essai::new(drone, Etat::default(), 3000, 210);
    run.imu_hz = 500;
    run.regime_perdu = Some((0, u64::MAX));
    let mut board = Board {
        kernel: Kernel::new(&Settings {
            hz: 1000,
            ..Settings::default()
        }),
        split: None,
        accel: None,
        transfer_us: (14 + 3) * 9 * 10, // 100 kHz I²C, 1530 µs before any hold.
    };
    let pilot = Pilote::new(drone, None);
    let mut modes = Vec::new();
    simuler(&run, 1000, &mut board, &pilot, None, |t| {
        modes.push(t.sortie.mode)
    })
    .unwrap();
    // 2530 µs on tick two exceeds the 2500 µs limit. Tick three stays stopped.
    assert_eq!(modes, [State::Pilote, State::Arret, State::Arret]);
}

#[test]
fn slow_bus_flights() {
    flights(&[500, 1000, 2000, 4000, 8000], false);
}

#[test]
fn split_gyro_every_tick_accel_every_fourth() {
    flights(&[2000], true);
}

fn flights(rates: &[u32], split: bool) {
    const FAULT: u64 = 3_000_000;
    let drone = &PETIT_DRONE;
    for &hz in rates {
        let mut peak_deg = 0_f64;
        let mut impact = 0_f64;
        let mut last_cut = 0;
        for grams in [300, 400, 500] {
            for (gust, fault, seconds) in [
                (false, None, 5),
                (true, None, 11),
                (false, Some(PerteRadio), 14),
                (false, Some(GyroFige), 4),
                (false, Some(AccelInvalide), 4),
            ] {
                let mut run = Essai::new(drone, Etat::default(), seconds * 1_000_000, 210);
                // 100 kHz full burst every 2 ms, or 400 kHz gyro every 500 µs.
                // Round transfer plus computation up to a whole tick of delay.
                run.imu_hz = if split { hz } else { 500 };
                run.retard = (hz / run.imu_hz) as usize;
                run.regime_perdu = Some((0, u64::MAX));
                run.gusts = gust.then_some(Gusts::STRONG);
                if let Some(f) = fault {
                    let end = if f == PerteRadio {
                        u64::MAX
                    } else {
                        FAULT + 200_000
                    };
                    run.injecteur = Injecteur::new(&[Panne::new(f, FAULT, end)]);
                }
                run.physique.poussee_max_moteur = f64::from(grams) * 0.001 * GRAVITE_M_S2;
                let mut pilot = Pilote::new(drone, Some(2.));
                pilot.equilibre = drone.poids_n() / (4. * run.physique.poussee_max_moteur);
                let cfg = Settings {
                    hz,
                    descent: (2000. * 0.744 * pilot.equilibre).round() as u16,
                    drag_milli: (1000. * run.physique.trainee / run.physique.masse).round() as u16,
                    ..Settings::default()
                };
                let mut board = Board {
                    kernel: Kernel::new(&cfg),
                    split: split.then(|| Kernel::split(&cfg)),
                    accel: None,
                    transfer_us: if split { 203 } else { 0 },
                };
                let mut off = None;
                let end = simuler(&run, hz, &mut board, &pilot, None, |t| {
                    let mode = t.sortie.mode;
                    if t.t_us < FAULT || fault.is_none() {
                        assert_eq!(mode, State::Pilote, "{hz} Hz, {grams} g, {} us", t.t_us);
                        if t.t_us >= 1_000_000 {
                            assert!(!t.apres.au_sol);
                        }
                        let tilt = t.apres.cos_inclinaison().acos().to_degrees();
                        assert!(tilt < 9., "{hz} Hz, {grams} g, tilt {tilt}");
                        for (a, b) in t.avant.angles().into_iter().zip(t.sortie.angles).take(2) {
                            assert!((a - b).abs().to_degrees() < 9.);
                        }
                        peak_deg = peak_deg.max(tilt);
                    } else if fault == Some(PerteRadio) {
                        if !t.avant.au_sol && t.apres.au_sol {
                            impact = impact.max(-t.avant.vitesse[2]);
                        }
                        if mode == State::Coupure || off.is_some() {
                            assert!(t.avant.au_sol);
                            assert_eq!(mode, State::Coupure);
                            off.get_or_insert(t.t_us - FAULT);
                        } else {
                            assert_eq!(mode, State::Descente);
                        }
                    } else if mode == State::Arret || off.is_some() {
                        assert_eq!(mode, State::Arret);
                        off.get_or_insert(t.t_us - FAULT);
                    } else {
                        assert_eq!(mode, State::Pilote);
                    }
                })
                .unwrap();
                if split {
                    assert_eq!(board.accel.unwrap().imu_us, run.duree_us - 2000);
                }
                match fault {
                    None => assert!((end.position[2] - 2.).abs() < 0.15),
                    Some(PerteRadio) => {
                        assert!(end.au_sol && (3_000_000..=10_000_000).contains(&off.unwrap()));
                        last_cut = last_cut.max(off.unwrap());
                    }
                    Some(GyroFige) => assert!((46_000..=50_000).contains(&off.unwrap())),
                    _ => assert_eq!(off, Some(0)),
                }
            }
        }
        assert!(impact > 0. && impact < 4.);
        println!("split={split} {hz} Hz: peak {peak_deg:.2} deg, impact {impact:.2} m/s, cut {last_cut} us");
    }
}

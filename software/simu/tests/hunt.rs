//! Interactions between radio loss, motor limits and the crash monitor (issue 200).
use simu::{
    alea::Alea,
    boucle::{simuler, Essai},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    faults::{run_fault, FaultTrial, PlantFault},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
};

fn step(kernel: &mut Noyau<400>, tick: u64, stamp: u64, active: bool, gaz: f64) -> Sortie {
    let t = tick * 2500;
    let m = Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [tick as f64 * 1e-5, 0., 0.],
        accel: [0., 0., 9.81],
        regime: None,
        aide_demandee: false,
    };
    let radio = Consigne {
        age_us: (t - stamp * 2500) as i64,
        active,
        axes: [0.; 3],
        gaz,
    };
    kernel.pas(&m, Some(radio), None)
}
fn frame(kernel: &mut Noyau<400>, tick: u64, stamp: u64, active: bool, gaz: f64) -> Mode {
    step(kernel, tick, stamp, active, gaz).mode
}

#[test]
fn held_frame_can_stop_but_cannot_restart() {
    let mut k = Noyau::new(ParamsDrone::par_nom("grand-drone").unwrap(), [0.; 3]).unwrap();
    assert_eq!(frame(&mut k, 0, 0, true, 0.02), Mode::Pilote);
    // The driver can report switch-off with a broken stick on the last good frame.
    assert_eq!(frame(&mut k, 1, 0, false, 0.02), Mode::Repos);
    assert_eq!(frame(&mut k, 2, 0, true, 0.02), Mode::Repos);
    assert_eq!(frame(&mut k, 3, 3, true, 0.02), Mode::Pilote);
}

#[test]
fn held_frame_cannot_raise_throttle() {
    let mut k = Noyau::new(ParamsDrone::par_nom("grand-drone").unwrap(), [0.; 3]).unwrap();
    frame(&mut k, 0, 0, true, 0.02);
    frame(&mut k, 1, 1, true, 0.3);
    assert_eq!(frame(&mut k, 2, 1, true, 0.3), Mode::Pilote);
    let mean = |s: Sortie| s.moteurs.iter().sum::<f64>() / 4.;
    let held = step(&mut k, 3, 1, true, 1.);
    assert_eq!(held.mode, Mode::Pilote);
    assert!((mean(held) - 0.3).abs() < 0.01, "{held:?}");
    let fresh = step(&mut k, 4, 4, true, 1.);
    assert!(mean(fresh) > 0.8, "{fresh:?}");
}

#[test]
fn recover_from_early_knocks() {
    for drone in TOUS {
        for hz in [400, 8000] {
            for seed in 1..=10 {
                let mut a = Alea::new(seed);
                let knock = PlantFault::Impact {
                    at_us: 500_000,
                    dv_world: [0.; 3],
                    domega_body: [14., 14., 8.].map(|v| a.entre(-v, v)),
                    duration_us: a.entre(1e4, 5e4) as u64,
                };
                let mut trial = FaultTrial::in_flight(drone, knock, seed);
                trial.start = Etat::stationnaire(drone, 20., [0.; 3]);
                trial.duration_us = 2_000_000;
                let r = run_fault(&trial, hz).unwrap();
                assert_eq!(
                    r.final_mode,
                    Mode::Pilote,
                    "{} {hz} {seed}: {r:?}",
                    drone.nom
                );
                assert!(r.end.cos_inclinaison() > 0.99 && r.end.position[2] > 18.);
            }
        }
    }
}

/// The small drone stays level and spins: it lands more slowly than after a cut (about 3.4 m/s, not 6.2).
#[test]
fn a_level_spin_in_flight_is_not_cut() {
    for hz in [400, 8000] {
        let fault = PlantFault::MidAirPropLoss {
            motor: 0,
            at_us: 2_000_000,
        };
        let petit = ParamsDrone::par_nom("petit-drone").unwrap();
        let r = run_fault(&FaultTrial::in_flight(petit, fault, 604), hz).unwrap();
        assert_eq!(r.final_mode, Mode::Pilote, "{hz}: {r:?}");
        assert!(r.end.cos_inclinaison() > 0.9);
    }
}

#[test]
fn braking_after_a_yaw_knock_is_not_a_crash() {
    for drone in TOUS {
        for hz in [400, 8000] {
            let knock = PlantFault::Impact {
                at_us: 2_000_000,
                dv_world: [0.; 3],
                domega_body: [0., 0., 10.],
                duration_us: 30_000,
            };
            let trial = FaultTrial::in_flight(drone, knock, 1);
            let r = run_fault(&trial, hz).unwrap();
            assert_eq!(r.final_mode, Mode::Pilote, "{r:?}");
            assert!(r.end.omega[2].abs() < 0.1 && r.end.position[2] > 2.);
        }
    }
}

struct Frozen(Noyau<400>, f64);
impl Controleur for Frozen {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut sample = *m;
        if m.temps_us >= 1_500_000 {
            sample.accel = [0., 0., self.1];
        }
        self.0.pas(&sample, radio, aide)
    }
}

#[test]
fn frozen_accelerometer_cannot_drive_a_climb_without_radio() {
    for drone in TOUS {
        for force in [0., 7.] {
            let mut e = Essai::new(drone, Etat::stationnaire(drone, 5., [0.; 3]), 6_000_000, 42);
            e.radio_muette = Some((1_000_000, u64::MAX));
            let pilot = Pilote::new(drone, Some(5.));
            let mut kernel = Frozen(Noyau::new(drone, [0.; 3]).unwrap(), force);
            let mut high = 0_f64;
            let end = simuler(&e, 400, &mut kernel, &pilot, None, |t| {
                if t.t_us >= 1_500_000 && !t.avant.au_sol {
                    assert_eq!(t.sortie.mode, Mode::Descente);
                }
                if t.sortie.mode == Mode::Descente {
                    high = high.max(t.apres.position[2]);
                }
            })
            .unwrap();
            assert!(
                high > 4.9 && high < 5.1 && end.au_sol,
                "{} {force}: {high} m",
                drone.nom
            );
        }
    }
}

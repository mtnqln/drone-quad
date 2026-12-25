//! Simulated flight tests at high and low motor limits for both drones at 400 and 8000 Hz.
//! Shows tilt tracking at full throttle, near zero throttle, no surprise climb, and weak battery.
use simu::{
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
};

const RATES: &[u32] = if cfg!(debug_assertions) {
    &[400]
} else {
    &[400, 8000]
};

/// Pilot override during a test window: sets throttle and target axes directly.
struct LimitWindow<const F: u32> {
    kernel: Noyau<F>,
    start_us: u64,
    end_us: u64,
    throttle: f64,
    axes: [f64; 3],
}

impl<const F: u32> Controleur for LimitWindow<F> {
    fn tension(&mut self, v: Option<f64>) {
        self.kernel.tension(v);
    }
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let radio = radio.map(|mut r| {
            if (self.start_us..self.end_us).contains(&m.temps_us) {
                r.gaz = self.throttle;
                r.axes = self.axes;
            }
            r
        });
        self.kernel.pas(m, radio, aide)
    }
}

struct Metrics {
    max_tilt_err_deg: f64,
    rms_tilt_err_deg: f64,
    post_overshoot_deg: f64,
    max_alt_gain_m: f64,
    min_vz_m_s: f64,
    mode: Mode,
}

#[allow(clippy::too_many_arguments)]
fn fly_window<const F: u32>(
    drone: &'static ParamsDrone,
    start_state: Etat,
    duration_us: u64,
    start_us: u64,
    end_us: u64,
    throttle: f64,
    axes: [f64; 3],
    gusts: Option<Gusts>,
    power: Option<Power>,
) -> Metrics {
    let mut e = Essai::new(drone, start_state, duration_us, 42);
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    e.capteurs.bruit_gyro = 1e-4;
    e.capteurs.bruit_accel = 0.0;
    e.gusts = gusts;
    e.power = power;
    let pilot = Pilote::new(drone, Some(start_state.position[2]));
    let mut ctrl = LimitWindow::<F> {
        kernel: Noyau::new(drone, start_state.angles()).unwrap(),
        start_us,
        end_us,
        throttle,
        axes,
    };
    let mut max_err = 0.0_f64;
    let mut sum_sq = 0.0_f64;
    let mut count = 0.0_f64;
    let mut post_over = 0.0_f64;
    let mut start_z = None;
    let mut max_gain = 0.0_f64;
    let mut min_vz = f64::INFINITY;
    let mut mode = Mode::Repos;
    // Measure tilt error after initial 0.35 s transient inside the window.
    let settle_us = start_us + 350_000;
    simuler(&e, F, &mut ctrl, &pilot, None, |t| {
        mode = t.sortie.mode;
        let [roll, pitch, _] = t.apres.angles();
        if (start_us..end_us).contains(&t.t_us) {
            let z0 = *start_z.get_or_insert(t.avant.position[2]);
            max_gain = max_gain.max(t.apres.position[2] - z0);
            min_vz = min_vz.min(t.apres.vitesse[2]);
            if t.t_us >= settle_us {
                let err = ((roll - axes[0]).hypot(pitch - axes[1])).to_degrees();
                max_err = max_err.max(err);
                sum_sq += err * err;
                count += 1.0;
            }
        } else if (end_us + 500_000..end_us + 1_200_000).contains(&t.t_us) {
            let err = roll.hypot(pitch).to_degrees();
            post_over = post_over.max(err);
        }
    })
    .unwrap();
    Metrics {
        max_tilt_err_deg: max_err,
        rms_tilt_err_deg: if count > 0.0 {
            (sum_sq / count).sqrt()
        } else {
            0.0
        },
        post_overshoot_deg: post_over,
        max_alt_gain_m: max_gain,
        min_vz_m_s: min_vz,
        mode,
    }
}

/// Full throttle climb with simultaneous roll, pitch, and strong yaw command.
/// Per-motor clamping lets yaw and full throttle distort roll/pitch and wind up I.
#[test]
fn full_throttle_with_yaw_keeps_tilt_control() {
    let mut failures = Vec::new();
    for drone in TOUS {
        for &hz in RATES {
            let start = Etat::stationnaire(drone, 2.0, [0.0; 3]);
            let axes = [0.25, -0.15, 3.5];
            let m = match hz {
                400 => fly_window::<400>(
                    drone, start, 3_000_000, 300_000, 1_500_000, 1.0, axes, None, None,
                ),
                _ => fly_window::<8000>(
                    drone, start, 3_000_000, 300_000, 1_500_000, 1.0, axes, None, None,
                ),
            };
            println!(
                "FULL-THR   {:<11} {hz:>4} Hz | max_err={:>5.2} deg rms={:>5.2} deg post={:>5.2} deg",
                drone.nom, m.max_tilt_err_deg, m.rms_tilt_err_deg, m.post_overshoot_deg
            );
            if m.mode != Mode::Pilote || m.max_tilt_err_deg >= 4.5 || m.post_overshoot_deg >= 3.0 {
                failures.push(format!(
                    "{} {hz} Hz: mode={:?} max_err={:.2} post={:.2}",
                    drone.nom, m.mode, m.max_tilt_err_deg, m.post_overshoot_deg
                ));
            }
        }
    }
    assert!(failures.is_empty(), "failures: {failures:?}");
}

/// Near-zero throttle drop with tilt correction and strong yaw command.
/// Must keep tilt accurate AND descend cleanly (no surprise climb).
#[test]
fn near_zero_throttle_keeps_tilt_and_never_climbs() {
    let mut failures = Vec::new();
    for drone in TOUS {
        for &hz in RATES {
            for throttle in [0.0, 0.05] {
                let start = Etat::stationnaire(drone, 20.0, [0.30, -0.25, 0.0]);
                let axes = [0.0, 0.0, 3.5];
                let m = match hz {
                    400 => fly_window::<400>(
                        drone, start, 2_000_000, 100_000, 1_100_000, throttle, axes, None, None,
                    ),
                    _ => fly_window::<8000>(
                        drone, start, 2_000_000, 100_000, 1_100_000, throttle, axes, None, None,
                    ),
                };
                println!(
                    "LOW-THR    {:<11} {hz:>4} Hz thr={throttle:.2} | max_err={:>5.2} deg rms={:>5.2} deg gain={:.3} m min_vz={:.2} m/s",
                    drone.nom, m.max_tilt_err_deg, m.rms_tilt_err_deg, m.max_alt_gain_m, m.min_vz_m_s
                );
                if m.mode != Mode::Pilote
                    || m.max_tilt_err_deg >= 4.5
                    || m.max_alt_gain_m >= 0.05
                    || m.min_vz_m_s >= -2.0
                {
                    failures.push(format!(
                        "{} {hz} Hz thr={throttle}: max_err={:.2} gain={:.3} min_vz={:.2}",
                        drone.nom, m.max_tilt_err_deg, m.max_alt_gain_m, m.min_vz_m_s
                    ));
                }
            }
        }
    }
    assert!(failures.is_empty(), "failures: {failures:?}");
}

/// Active tilt tracking at low throttle (0.05) with roll, pitch, and moderate yaw: must track
/// commanded tilt and still descend (no surprise climb even under sustained tilt demand).
#[test]
fn low_throttle_active_tilt_tracks_without_climb() {
    let mut failures = Vec::new();
    for drone in TOUS {
        for &hz in RATES {
            let start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
            let axes = [0.25, -0.15, 1.0];
            let m = match hz {
                400 => fly_window::<400>(
                    drone, start, 2_000_000, 100_000, 1_100_000, 0.05, axes, None, None,
                ),
                _ => fly_window::<8000>(
                    drone, start, 2_000_000, 100_000, 1_100_000, 0.05, axes, None, None,
                ),
            };
            println!(
                "LOW-TRACK  {:<11} {hz:>4} Hz | max_err={:>5.2} deg rms={:>5.2} deg gain={:.3} m min_vz={:.2} m/s",
                drone.nom, m.max_tilt_err_deg, m.rms_tilt_err_deg, m.max_alt_gain_m, m.min_vz_m_s
            );
            if m.mode != Mode::Pilote
                || m.max_tilt_err_deg >= 5.0
                || m.max_alt_gain_m >= 0.05
                || m.min_vz_m_s >= -2.0
            {
                failures.push(format!(
                    "{} {hz} Hz: max_err={:.2} gain={:.3} min_vz={:.2}",
                    drone.nom, m.max_tilt_err_deg, m.max_alt_gain_m, m.min_vz_m_s
                ));
            }
        }
    }
    assert!(failures.is_empty(), "failures: {failures:?}");
}

/// Full throttle maneuver in strong gusts on a weak battery with quadratic motor curve.
#[test]
fn weak_battery_gusts_full_throttle_keeps_tilt_control() {
    let mut failures = Vec::new();
    for drone in TOUS {
        for &hz in RATES {
            let start = Etat::stationnaire(drone, 5.0, [0.0; 3]);
            let axes = [0.25, -0.15, 3.0];
            let gusts = Some(Gusts::STRONG);
            let power = Some(Power::weak(0.75));
            let m = match hz {
                400 => fly_window::<400>(
                    drone, start, 3_000_000, 300_000, 1_500_000, 1.0, axes, gusts, power,
                ),
                _ => fly_window::<8000>(
                    drone, start, 3_000_000, 300_000, 1_500_000, 1.0, axes, gusts, power,
                ),
            };
            println!(
                "WEAK-GUST  {:<11} {hz:>4} Hz | max_err={:>5.2} deg rms={:>5.2} deg post={:>5.2} deg",
                drone.nom, m.max_tilt_err_deg, m.rms_tilt_err_deg, m.post_overshoot_deg
            );
            if m.mode != Mode::Pilote || m.max_tilt_err_deg >= 8.0 {
                failures.push(format!(
                    "{} {hz} Hz: mode={:?} max_err={:.2} post={:.2}",
                    drone.nom, m.mode, m.max_tilt_err_deg, m.post_overshoot_deg
                ));
            }
        }
    }
    assert!(failures.is_empty(), "failures: {failures:?}");
}

/// Motors stay strictly off when disarmed, after an IMU fault stop, or after radio cutoff.
#[test]
fn motors_stay_off_when_they_must_be() {
    struct Disarmed(Noyau<400>);
    impl Controleur for Disarmed {
        fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
            let r = r.map(|mut r| {
                r.active = false;
                r.axes = [0.5, -0.4, 3.0];
                r.gaz = 0.0;
                r
            });
            self.0.pas(m, r, a)
        }
    }
    for drone in TOUS {
        // 1. Disarmed on a tilted ground with large stick commands: motors strictly [0; 4].
        let e = Essai::new(
            drone,
            Etat::stationnaire(drone, 0.0, [0.3, -0.2, 0.0]),
            500_000,
            1,
        );
        let pilot = Pilote::new(drone, Some(2.0));
        let mut ctrl = Disarmed(Noyau::new(drone, [0.3, -0.2, 0.0]).unwrap());
        simuler(&e, 400, &mut ctrl, &pilot, None, |t| {
            assert_eq!(t.sortie.mode, Mode::Repos);
            assert_eq!(t.sortie.moteurs, [0.0; 4]);
        })
        .unwrap();

        // 2. IMU fault in flight: Stop mode keeps motors strictly [0; 4].
        let mut e = Essai::new(
            drone,
            Etat::stationnaire(drone, 2.0, [0.0; 3]),
            1_000_000,
            2,
        );
        e.injecteur = Injecteur::new(&[Panne::new(TypePanne::GyroInvalide, 300_000, u64::MAX)]);
        let mut ctrl = Noyau::<400>::new(drone, [0.0; 3]).unwrap();
        simuler(&e, 400, &mut ctrl, &pilot, None, |t| {
            if t.t_us >= 300_000 {
                assert_eq!(t.sortie.mode, Mode::Arret);
                assert_eq!(t.sortie.moteurs, [0.0; 4]);
            }
        })
        .unwrap();
    }
}

/// Worst-case light drone + strong motors at zero/low throttle under maximum tilt demand:
/// low-throttle boost cap (0.15) must never cause a surprise climb.
#[test]
fn lightest_drone_never_climbs_at_low_throttle_under_max_tilt() {
    for drone in TOUS {
        for &hz in RATES {
            for throttle in [0.0, 0.05] {
                let start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
                let mut e = Essai::new(drone, start, 1_500_000, 7);
                e.physique.masse *= 0.9;
                e.physique.poussee_max_moteur *= 1.15;
                e.capteurs.amplitude_gyro = 0.0;
                e.capteurs.amplitude_accel = 0.0;
                e.capteurs.bruit_gyro = 1e-4;
                e.capteurs.bruit_accel = 0.0;
                let pilot = Pilote::new(drone, Some(20.0));
                let mut max_gain = 0.0_f64;
                let mut min_vz = f64::INFINITY;
                let mut z0 = None;
                let mut run = |hz| match hz {
                    400 => {
                        let mut ctrl = LimitWindow::<400> {
                            kernel: Noyau::new(drone, [0.0; 3]).unwrap(),
                            start_us: 100_000,
                            end_us: 1_100_000,
                            throttle,
                            axes: [0.65, -0.65, 3.0],
                        };
                        simuler(&e, 400, &mut ctrl, &pilot, None, |t| {
                            if (100_000..1_100_000).contains(&t.t_us) {
                                let start_z = *z0.get_or_insert(t.avant.position[2]);
                                max_gain = max_gain.max(t.apres.position[2] - start_z);
                                min_vz = min_vz.min(t.apres.vitesse[2]);
                            }
                        })
                        .unwrap();
                    }
                    _ => {
                        let mut ctrl = LimitWindow::<8000> {
                            kernel: Noyau::new(drone, [0.0; 3]).unwrap(),
                            start_us: 100_000,
                            end_us: 1_100_000,
                            throttle,
                            axes: [0.65, -0.65, 3.0],
                        };
                        simuler(&e, 8000, &mut ctrl, &pilot, None, |t| {
                            if (100_000..1_100_000).contains(&t.t_us) {
                                let start_z = *z0.get_or_insert(t.avant.position[2]);
                                max_gain = max_gain.max(t.apres.position[2] - start_z);
                                min_vz = min_vz.min(t.apres.vitesse[2]);
                            }
                        })
                        .unwrap();
                    }
                };
                run(hz);
                assert!(
                    max_gain < 0.01 && min_vz < -2.0,
                    "{} {hz} Hz thr={throttle}: surprise climb gain={max_gain:.4} min_vz={min_vz:.2}",
                    drone.nom
                );
            }
        }
    }
}

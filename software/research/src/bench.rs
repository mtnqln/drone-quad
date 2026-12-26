//! Paired simulation runner (2 kHz, max 4 threads) for all three prototypes.
//! Does not modify `vol`, `fixed`, `simu`, or `contest`.
use crate::{
    adaptive::{AdaptiveConfig, AdaptiveKernel},
    anf::{AnfConfig, AnfKernel},
    ftc::{FtcConfig, ImuSpinDetector, RpmEffectivenessKf, SpinningFtc, GYRO_RAIL_RAD_S},
    stats::ActivityMeter,
};
use controle::{
    guard::{Mode, Request},
    Mesures, Profil, Vol,
};
use simu::{
    alea::Alea,
    capteurs::{Capteurs, ConfigCapteurs},
    effects::{Battery, Gusts, Power, Wind},
    modele::{Dynamique, Etat, ParamsPhysique},
    params::ParamsDrone,
    pilote::{Manoeuvre, Pilote},
};
use std::f64::consts::TAU;

pub const HZ: u32 = 2000;
pub const DT_US: u64 = 1_000_000 / HZ as u64;
pub const DT_S: f64 = 1.0 / HZ as f64;
pub const MAX_THREADS: usize = 4;

/// Run `f` across `seeds` using at most `MAX_THREADS` worker threads.
pub fn parallel_map<T: Send>(seeds: &[u64], f: impl Fn(u64) -> T + Sync) -> Vec<T> {
    let n = seeds.len();
    let workers = MAX_THREADS.min(n.max(1));
    let chunk = n.div_ceil(workers);
    let mut parts: Vec<Vec<T>> = std::thread::scope(|s| {
        let handles: Vec<_> = seeds
            .chunks(chunk)
            .map(|sl| s.spawn(|| sl.iter().copied().map(&f).collect::<Vec<T>>()))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut out = Vec::with_capacity(n);
    for p in parts.iter_mut() {
        out.append(p);
    }
    out
}

fn base_profil(p: &ParamsDrone, init_angles: [f64; 3]) -> Profil {
    let frac = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
    Profil {
        gaz_descente: (p.commande_equilibre() * frac) as f32,
        angles: init_angles.map(|x| x as f32),
        drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
        frequence: p.filtre_coupe_bande_hz as f32,
        bande: None, // Compare without RPM telemetry for F103 fairness.
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FlightMetrics {
    pub tilt_err_deg: f64,
    pub gyro_rms: f64,
    pub du_rms: f64,
    pub spread_rms: f64,
    pub crashed: bool,
    pub stopped: bool,
    pub impact_mps: f64,
    pub gyro_rail: bool,
    pub peak_yaw_rate: f64,
    pub detected_ms: Option<f64>,
    pub false_trigger: bool,
}

#[derive(Clone, Copy, Debug)]
pub enum AnfScenario {
    Nominal,
    Shifted,
    DualTone,
}

#[derive(Clone, Copy, Debug)]
pub enum AnfController {
    Baseline,
    Anf(AnfConfig),
}

pub fn run_anf_flight(
    p: &ParamsDrone,
    seed: u64,
    scenario: AnfScenario,
    ctrl: AnfController,
) -> FlightMetrics {
    let duration_us: u64 = 5_000_000;
    let steps = duration_us / DT_US;
    let mut alea = Alea::new(seed);
    let init_angles = [0.0, 0.0, 0.0];
    let depart = Etat::stationnaire(p, 4.0, init_angles);
    let phys = ParamsPhysique::nominal(p);
    let mut dyn_sim = Dynamique::new(phys, depart, DT_S).unwrap();
    let mut wind = Wind::new(Gusts::STRONG, seed).unwrap();
    let mut battery = Battery::new(Power::severe(0.7)).unwrap();
    let mut cfg_c = ConfigCapteurs::nominale(p);
    let extra_tone_hz: Option<f64> = match scenario {
        AnfScenario::Nominal => None,
        AnfScenario::Shifted => {
            cfg_c.frequence_vibration_hz = if p.nom == "grand-drone" { 145.0 } else { 120.0 };
            cfg_c.amplitude_gyro = 0.45;
            None
        }
        AnfScenario::DualTone => {
            cfg_c.amplitude_gyro = 0.25;
            Some(if p.nom == "grand-drone" { 160.0 } else { 135.0 })
        }
    };
    let phases = Capteurs::phases(&mut alea);
    let capteurs = Capteurs::new(p, cfg_c, phases);
    let mut pilote = Pilote::new(p, Some(4.0));
    pilote.gaz_descente_fix();
    pilote.gaz_bas_us = 0;
    pilote.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 1_000_000,
        fin_us: 2_500_000,
        axes: [0.18, -0.14, 0.0],
    });
    pilote.manoeuvres[1] = Some(Manoeuvre {
        debut_us: 2_800_000,
        fin_us: 4_200_000,
        axes: [-0.15, 0.16, 0.4],
    });

    let mut vol_base = match ctrl {
        AnfController::Baseline => Some(
            Vol::<HZ>::initialiser(base_profil(p, init_angles))
                .unwrap()
                .with_soft_descent(),
        ),
        AnfController::Anf(_) => None,
    };
    let mut vol_anf = match ctrl {
        AnfController::Baseline => None,
        AnfController::Anf(c) => Some(AnfKernel::new(base_profil(p, init_angles), c).unwrap()),
    };

    let full_thrust = 4.0 * phys.poussee_max_moteur.min(phys.poussee_max_chassis);
    let mut trame = pilote.trame(0, dyn_sim.etat());
    let mut act = ActivityMeter::default();
    let mut err2_sum = 0.0;
    let mut gyro2_sum = 0.0;
    let mut eval_n = 0u64;
    let mut stopped = false;
    let mut crashed = false;
    let mut impact_mps = 0.0;
    let mut mode_prev = Mode::Idle;
    let extra_ph = alea.entre(0.0, TAU);

    for k in 0..steps {
        let t_us = k * DT_US;
        let t_s = t_us as f64 * 1e-6;
        let avant = *dyn_sim.etat();
        if t_us.is_multiple_of(20_000) {
            trame = pilote.trame(t_us, &avant);
        }
        let mut imu = capteurs.mesurer(t_s, &avant, dyn_sim.force(), 0.0, &alea.bruit());
        if let Some(f2) = extra_tone_hz {
            let s2 = (TAU * f2 * t_s + extra_ph).sin();
            imu.gyro[0] += 0.25 * cfg_c.ponderation_gyro[0] * s2;
            imu.gyro[1] += 0.25 * cfg_c.ponderation_gyro[1] * s2;
            imu.gyro[2] += 0.25 * cfg_c.ponderation_gyro[2] * s2;
        }
        let m = Mesures {
            temps_us: t_us,
            imu_us: t_us,
            gyro: imu.gyro.map(|v| v as f32),
            accel: imu.accel.map(|v| v as f32),
            rpm: None,
            aide_demandee: false,
        };
        let req = Request {
            age_us: (t_us - trame.date_us) as i64,
            enabled: true,
            axes: trame.axes.map(|v| v as f32),
            throttle: if k == 0 { 0.02 } else { trame.gaz as f32 },
        };
        let v_batt = Some(battery.voltage_v() as f32);
        let s = if let Some(v) = &mut vol_base {
            v.pas_battery(m, Some(req), None, v_batt)
        } else {
            let v = vol_anf.as_mut().unwrap();
            v.set_voltage(v_batt);
            v.pas(m, Some(req), None)
        };
        mode_prev = s.mode;
        if matches!(s.mode, Mode::Stop | Mode::Cut) {
            stopped = true;
        }
        let motors_f64 = s.moteurs.map(f64::from);
        let thrust_sum: f64 = avant.poussees.iter().sum();
        let effet = battery.step(motors_f64, thrust_sum / full_thrust, DT_S);
        dyn_sim.set_wind(wind.at(t_us)).unwrap();
        let _ = dyn_sim.pas(effet);
        let apres = dyn_sim.etat();
        if !avant.au_sol && apres.au_sol {
            crashed = true;
            impact_mps = avant.vitesse[2].abs();
        }
        if t_us >= 1_000_000 && !apres.au_sol {
            let ang = apres.angles();
            let er = ang[0] - trame.axes[0];
            let ep = ang[1] - trame.axes[1];
            err2_sum += 0.5 * (er * er + ep * ep);
            let w = apres.omega;
            gyro2_sum += (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) / 3.0;
            act.push(motors_f64);
            eval_n += 1;
        }
    }
    let _ = mode_prev;
    let tilt_err_deg = if eval_n > 0 {
        (err2_sum / eval_n as f64).sqrt().to_degrees()
    } else {
        90.0
    };
    let gyro_rms = if eval_n > 0 {
        (gyro2_sum / eval_n as f64).sqrt()
    } else {
        0.0
    };
    FlightMetrics {
        tilt_err_deg,
        gyro_rms,
        du_rms: act.du_rms(),
        spread_rms: act.spread_rms(),
        crashed,
        stopped,
        impact_mps,
        gyro_rail: false,
        peak_yaw_rate: 0.0,
        detected_ms: None,
        false_trigger: false,
    }
}

#[derive(Clone, Copy, Debug)]
pub enum AdaptiveScenario {
    Nominal,
    Disturbed,
}

#[derive(Clone, Copy, Debug)]
pub enum AdaptiveController {
    Baseline,
    L1(AdaptiveConfig),
}

pub fn run_adaptive_flight(
    p: &ParamsDrone,
    seed: u64,
    scenario: AdaptiveScenario,
    ctrl: AdaptiveController,
) -> FlightMetrics {
    let duration_us: u64 = 6_000_000;
    let steps = duration_us / DT_US;
    let mut alea = Alea::new(seed);
    let init_angles = [0.0, 0.0, 0.0];
    let depart = Etat::stationnaire(p, 4.0, init_angles);
    let mut phys = ParamsPhysique::nominal(p);
    if matches!(scenario, AdaptiveScenario::Disturbed) {
        let sx = if seed & 1 == 0 { 1.0 } else { -1.0 };
        let sy = if seed & 2 == 0 { 1.0 } else { -1.0 };
        let mag = if p.nom == "grand-drone" { 0.10 } else { 0.04 };
        phys.couple_parasite = [sx * mag, sy * mag, 0.015 * sx];
        phys.facteurs[(seed % 4) as usize] = 0.80;
        phys.inertie = phys.inertie.map(|v| v * 1.15);
    }
    let mut dyn_sim = Dynamique::new(phys, depart, DT_S).unwrap();
    let mut wind = Wind::new(Gusts::STRONG, seed).unwrap();
    let mut battery = Battery::new(Power::severe(0.6)).unwrap();
    let cfg_c = ConfigCapteurs::nominale(p);
    let phases = Capteurs::phases(&mut alea);
    let capteurs = Capteurs::new(p, cfg_c, phases);
    let mut pilote = Pilote::new(p, Some(4.0));
    pilote.gaz_bas_us = 0;
    pilote.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 1_500_000,
        fin_us: 3_000_000,
        axes: [0.18, -0.12, 0.0],
    });
    pilote.manoeuvres[1] = Some(Manoeuvre {
        debut_us: 3_500_000,
        fin_us: 5_000_000,
        axes: [-0.14, 0.15, 0.0],
    });

    let mut vol_base = match ctrl {
        AdaptiveController::Baseline => Some(
            Vol::<HZ>::initialiser(base_profil(p, init_angles))
                .unwrap()
                .with_soft_descent(),
        ),
        AdaptiveController::L1(_) => None,
    };
    let mut vol_l1 = match ctrl {
        AdaptiveController::Baseline => None,
        AdaptiveController::L1(c) => {
            Some(AdaptiveKernel::new(p, base_profil(p, init_angles), c).unwrap())
        }
    };

    let full_thrust = 4.0 * phys.poussee_max_moteur.min(phys.poussee_max_chassis);
    let mut trame = pilote.trame(0, dyn_sim.etat());
    let mut act = ActivityMeter::default();
    let mut err2_sum = 0.0;
    let mut gyro2_sum = 0.0;
    let mut eval_n = 0u64;
    let mut stopped = false;
    let mut crashed = false;
    let mut impact_mps = 0.0;

    for k in 0..steps {
        let t_us = k * DT_US;
        let t_s = t_us as f64 * 1e-6;
        let avant = *dyn_sim.etat();
        if t_us.is_multiple_of(20_000) {
            trame = pilote.trame(t_us, &avant);
        }
        let imu = capteurs.mesurer(t_s, &avant, dyn_sim.force(), 0.0, &alea.bruit());
        let m = Mesures {
            temps_us: t_us,
            imu_us: t_us,
            gyro: imu.gyro.map(|v| v as f32),
            accel: imu.accel.map(|v| v as f32),
            rpm: None,
            aide_demandee: false,
        };
        let req = Request {
            age_us: (t_us - trame.date_us) as i64,
            enabled: true,
            axes: trame.axes.map(|v| v as f32),
            throttle: if k == 0 { 0.02 } else { trame.gaz as f32 },
        };
        let v_batt = Some(battery.voltage_v() as f32);
        let s = if let Some(v) = &mut vol_base {
            v.pas_battery(m, Some(req), None, v_batt)
        } else {
            let v = vol_l1.as_mut().unwrap();
            v.set_voltage(v_batt);
            v.pas(m, Some(req), None)
        };
        if matches!(s.mode, Mode::Stop | Mode::Cut) {
            stopped = true;
        }
        let motors_f64 = s.moteurs.map(f64::from);
        let thrust_sum: f64 = avant.poussees.iter().sum();
        let effet = battery.step(motors_f64, thrust_sum / full_thrust, DT_S);
        dyn_sim.set_wind(wind.at(t_us)).unwrap();
        let _ = dyn_sim.pas(effet);
        let apres = dyn_sim.etat();
        if !avant.au_sol && apres.au_sol {
            crashed = true;
            impact_mps = avant.vitesse[2].abs();
        }
        if t_us >= 1_000_000 && !apres.au_sol {
            let ang = apres.angles();
            let er = ang[0] - trame.axes[0];
            let ep = ang[1] - trame.axes[1];
            err2_sum += 0.5 * (er * er + ep * ep);
            let w = apres.omega;
            gyro2_sum += (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) / 3.0;
            act.push(motors_f64);
            eval_n += 1;
        }
    }
    let tilt_err_deg = if eval_n > 0 {
        (err2_sum / eval_n as f64).sqrt().to_degrees()
    } else {
        90.0
    };
    let gyro_rms = if eval_n > 0 {
        (gyro2_sum / eval_n as f64).sqrt()
    } else {
        0.0
    };
    FlightMetrics {
        tilt_err_deg,
        gyro_rms,
        du_rms: act.du_rms(),
        spread_rms: act.spread_rms(),
        crashed,
        stopped,
        impact_mps,
        gyro_rail: false,
        peak_yaw_rate: 0.0,
        detected_ms: None,
        false_trigger: false,
    }
}

#[derive(Clone, Copy, Debug)]
pub enum FtcMode {
    Baseline,
    F405RpmKf(FtcConfig),
    F103ImuOnly(FtcConfig),
}

/// Helper to make `Pilote` initialization concise.
trait PiloteExt {
    fn gaz_descente_fix(&mut self);
}
impl PiloteExt for Pilote {
    fn gaz_descente_fix(&mut self) {}
}

/// Run a single-motor-loss flight (lost at 1.0 s from 4.0 m) OR a healthy false-trigger flight.
/// If `yaw_drag_override` is `Some(d)`, runs the labeled Yeom 2024 yaw-drag sensitivity check.
pub fn run_ftc_flight(
    p: &ParamsDrone,
    seed: u64,
    inject_fault: bool,
    mode: FtcMode,
    yaw_drag_override: Option<f64>,
) -> FlightMetrics {
    let duration_us: u64 = 7_000_000;
    let fault_us: u64 = 1_000_000;
    let failed_motor = (seed % 4) as usize;
    let steps = duration_us / DT_US;
    let mut alea = Alea::new(seed);
    let init_angles = [0.0, 0.0, 0.0];
    let depart = Etat::stationnaire(p, 4.0, init_angles);
    let mut phys = ParamsPhysique::nominal(p);
    if let Some(d) = yaw_drag_override {
        phys.amortissement = d;
    }
    let mut dyn_sim = Dynamique::new(phys, depart, DT_S).unwrap();
    let mut wind = Wind::new(Gusts::STRONG, seed).unwrap();
    let mut battery = Battery::new(Power::severe(0.6)).unwrap();
    let cfg_c = ConfigCapteurs::nominale(p);
    let phases = Capteurs::phases(&mut alea);
    let capteurs = Capteurs::new(p, cfg_c, phases);
    let mut pilote = Pilote::new(p, Some(4.0));
    pilote.gaz_bas_us = 0;
    if !inject_fault {
        pilote.manoeuvres[0] = Some(Manoeuvre {
            debut_us: 1_500_000,
            fin_us: 2_800_000,
            axes: [0.22, -0.18, 1.5],
        });
        pilote.manoeuvres[1] = Some(Manoeuvre {
            debut_us: 3_200_000,
            fin_us: 4_500_000,
            axes: [-0.20, 0.20, -1.5],
        });
    }

    let prof = base_profil(p, init_angles);
    let mut vol = Vol::<HZ>::initialiser(prof).unwrap().with_soft_descent();
    let mut rpm_kf = match mode {
        FtcMode::F405RpmKf(_) => Some(RpmEffectivenessKf::new(p, 0.002)),
        _ => None,
    };
    let mut imu_det = match mode {
        FtcMode::F103ImuOnly(_) => Some(ImuSpinDetector::new(5.5, 0.12)),
        _ => None,
    };
    let mut ftc_ctrl = match mode {
        FtcMode::Baseline => None,
        FtcMode::F405RpmKf(c) | FtcMode::F103ImuOnly(c) => {
            Some(SpinningFtc::new(p, c, init_angles))
        }
    };

    let full_thrust = 4.0 * phys.poussee_max_moteur.min(phys.poussee_max_chassis);
    let max_f = phys.poussee_max_moteur.min(phys.poussee_max_chassis);
    let mut trame = pilote.trame(0, dyn_sim.etat());
    let mut act = ActivityMeter::default();
    let mut stopped = false;
    let mut crashed = false;
    let mut impact_mps = 0.0;
    let mut touched = false;
    let mut gyro_rail = false;
    let mut peak_yaw_rate = 0.0_f64;
    let mut ftc_active = false;
    let mut known_failed: Option<usize> = None;
    let mut detected_ms: Option<f64> = None;
    let mut false_trigger = false;
    let mut last_healthy_angles = [0.0_f64; 3];
    let mut last_motors = [0.0_f64; 4];
    // Lagged per-motor RPM proxy (1st-order motor speed response, independent of ejected prop!).
    let hover_u = p.poids_n() / (4.0 * max_f);
    let mut rpm_proxy = [hover_u; 4];
    let alpha_rpm = 1.0 - (-DT_S / p.constante_temps_moteur_s.max(1e-4)).exp();

    for k in 0..steps {
        let t_us = k * DT_US;
        let t_s = t_us as f64 * 1e-6;
        let avant = *dyn_sim.etat();
        if t_us.is_multiple_of(20_000) {
            trame = pilote.trame(t_us, &avant);
        }
        let mut imu = capteurs.mesurer(t_s, &avant, dyn_sim.force(), 0.0, &alea.bruit());
        // Track true gyro saturation rail (±35 rad/s ≈ ±2000°/s).
        if avant.omega.iter().any(|w| w.abs() >= GYRO_RAIL_RAD_S) {
            gyro_rail = true;
        }
        peak_yaw_rate = peak_yaw_rate.max(avant.omega[2].abs());
        // Clip measured gyro at realistic ±35 rad/s MEMS rail.
        imu.gyro = imu.gyro.map(|w| w.clamp(-GYRO_RAIL_RAD_S, GYRO_RAIL_RAD_S));

        let airborne = t_us > 100_000 && !avant.au_sol && trame.gaz > 0.15;
        // Workaround: `simu::boucle::Mesures` exposes only aggregate RPM, so compute
        // per-motor RPM thrust proxy from the lagged motor-speed state (matching the
        // physical BDShot reading: on a prop ejection, the motor keeps spinning while
        // true thrust drops to zero; on healthy maneuvers, RPM matches true thrust!).
        if k % 4 == 0 {
            if let Some(kf) = &mut rpm_kf {
                if let Some(idx) = kf.step(imu.gyro, imu.accel[2], rpm_proxy, airborne) {
                    if !ftc_active {
                        ftc_active = true;
                        known_failed = Some(idx);
                        if let Some(fc) = &mut ftc_ctrl {
                            fc.set_angles(last_healthy_angles);
                        }
                        if inject_fault && t_us >= fault_us {
                            detected_ms = Some((t_us - fault_us) as f64 * 1e-3);
                        } else {
                            false_trigger = true;
                        }
                    }
                }
            }
        }
        if let Some(det) = &mut imu_det {
            if det.step(imu.gyro[2], last_motors, airborne, DT_S) && !ftc_active {
                ftc_active = true;
                known_failed = None;
                if let Some(fc) = &mut ftc_ctrl {
                    fc.set_angles(last_healthy_angles);
                }
                if inject_fault && t_us >= fault_us {
                    detected_ms = Some((t_us - fault_us) as f64 * 1e-3);
                } else {
                    false_trigger = true;
                }
            }
        }

        let motors_f64 = if ftc_active {
            if avant.au_sol {
                [0.0; 4]
            } else {
                ftc_ctrl.as_mut().unwrap().step(imu.gyro, known_failed)
            }
        } else {
            let m = Mesures {
                temps_us: t_us,
                imu_us: t_us,
                gyro: imu.gyro.map(|v| v as f32),
                accel: imu.accel.map(|v| v as f32),
                rpm: None,
                aide_demandee: false,
            };
            let req = Request {
                age_us: (t_us - trame.date_us) as i64,
                enabled: true,
                axes: trame.axes.map(|v| v as f32),
                throttle: if k == 0 { 0.02 } else { trame.gaz as f32 },
            };
            let s = vol.pas_battery(m, Some(req), None, Some(battery.voltage_v() as f32));
            if matches!(s.mode, Mode::Stop | Mode::Cut) {
                stopped = true;
            }
            if !ftc_active && matches!(s.mode, Mode::Pilot) {
                last_healthy_angles = s.angles.map(f64::from);
            }
            s.moteurs.map(f64::from)
        };
        last_motors = motors_f64;
        if !avant.au_sol {
            act.push(motors_f64);
        }

        let thrust_sum: f64 = avant.poussees.iter().sum();
        let effet_unfailed = battery.step(motors_f64, thrust_sum / full_thrust, DT_S);
        for i in 0..4 {
            rpm_proxy[i] += alpha_rpm * (effet_unfailed[i] - rpm_proxy[i]);
        }
        let mut effet = effet_unfailed;
        // Inject real propeller ejection / motor loss: thrust drops to zero at `fault_us`.
        if inject_fault && t_us >= fault_us {
            effet[failed_motor] = 0.0;
        }
        dyn_sim.set_wind(wind.at(t_us)).unwrap();
        let _ = dyn_sim.pas(effet);
        let apres = dyn_sim.etat();
        if !touched && !avant.au_sol && apres.au_sol {
            touched = true;
            impact_mps = avant.vitesse[2].abs();
            // Crash definition: hard vertical impact > 5 m/s OR tilted upside down on contact.
            if impact_mps > 5.0 || avant.cos_inclinaison() < 0.2 {
                crashed = true;
            }
        }
    }
    if inject_fault && !touched {
        // Still airborne at 7 s: report current downward speed (if descending) honestly.
        impact_mps = dyn_sim.etat().vitesse[2].abs();
    }
    FlightMetrics {
        tilt_err_deg: dyn_sim
            .etat()
            .cos_inclinaison()
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees(),
        gyro_rms: 0.0,
        du_rms: act.du_rms(),
        spread_rms: act.spread_rms(),
        crashed,
        stopped,
        impact_mps,
        gyro_rail,
        peak_yaw_rate,
        detected_ms,
        false_trigger,
    }
}

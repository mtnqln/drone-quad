//! Round-2 staged-gains evaluation harness (issue 216).
//!
//! All heavy evaluations are `#[ignore]`d and controlled by environment variables:
//! - `GAINS_R2_PHASE`: `tune` (uses 0x1000_0000 / 0x4000_0000) or `final` (uses fresh 0x7000_0000 / 0x8000_0000)
//! - `GAINS_R2_OUT`: optional file path to write structured TSV results (otherwise stdout)
//! - `GAINS_R2_SUITE`: `all` (default), `fleets`, `margins`, `safety`, `transition`, `campaigns`
use simu::{
    alea::{melanger, Alea},
    boucle::{simuler, Essai},
    campagne::{draw_gusts, graine_du_vol, play_gusts, tirer},
    capteurs::{Injecteur, Panne, TypePanne},
    controleur::{Mode, Noyau},
    effects::{Effects, Gusts, Power},
    faults::{run_fault, FaultTrial, PlantFault},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
};
use std::{
    fmt::Write as _,
    fs::File,
    io::Write as _,
    sync::atomic::{AtomicUsize, Ordering},
};

const BASE_TRAIN: u64 = 0x1000_0000;
const BASE_SAFETY_TUNE: u64 = 0x4000_0000;
const BASE_FINAL_R2: u64 = 0x7000_0000;
const BASE_SAFETY_R2: u64 = 0x8000_0000;
const THREADS: usize = 4;

fn is_final_phase() -> bool {
    std::env::var("GAINS_R2_PHASE").as_deref() == Ok("final")
}

fn fleet_base() -> u64 {
    if is_final_phase() {
        BASE_FINAL_R2
    } else {
        BASE_TRAIN
    }
}

fn safety_base() -> u64 {
    if is_final_phase() {
        BASE_SAFETY_R2
    } else {
        BASE_SAFETY_TUNE
    }
}

fn suite_enabled(name: &str) -> bool {
    match std::env::var("GAINS_R2_SUITE").as_deref() {
        Err(_) | Ok("") | Ok("all") => true,
        Ok(s) => s.split(',').any(|part| part.trim() == name),
    }
}

#[derive(Clone, Copy)]
struct FlightMetrics {
    full_err_deg: f64,
    post_err_deg: f64,
    full_du: f64,
    post_du: f64,
    max_jump_pm: f64,
    max_50ms_pm: f64,
    peak_tilt_deg: f64,
    peak_omega: f64,
    omega_end: f64,
    max_rise_m: f64,
    impact_ms: f64,
    failed: bool,
    cut_us: Option<u64>,
    final_mode: Mode,
}

fn fly_metrics<const F: u32>(
    e: &Essai,
    pilote: &Pilote,
    skip_us: u64,
    post_us: u64,
    jump_win: (u64, u64),
) -> FlightMetrics {
    let mut k = Noyau::<F>::new(e.drone, e.depart.angles()).expect("valid kernel");
    let dt_ms = 1000.0 / f64::from(F);
    let win_ticks = (F as usize / 20).max(1); // 50 ms
    let mut prev_m: Option<[f64; 4]> = None;
    let mut ring = vec![[0.0_f64; 4]; win_ticks];
    let mut ring_idx = 0usize;
    let mut ring_full = false;
    let (mut full_sq, mut full_n) = (0.0, 0u64);
    let (mut post_sq, mut post_n) = (0.0, 0u64);
    let (mut full_du_sq, mut full_du_n) = (0.0, 0u64);
    let (mut post_du_sq, mut post_du_n) = (0.0, 0u64);
    let (mut max_jump, mut max_50ms) = (0.0_f64, 0.0_f64);
    let (mut peak_tilt, mut peak_omega) = (0.0_f64, 0.0_f64);
    let (mut omega_sq, mut omega_n) = (0.0, 0u64);
    let (mut max_z, mut z_at_loss) = (e.depart.position[2], None::<f64>);
    let mut impact_ms = 0.0_f64;
    let mut final_mode = Mode::Repos;
    let mut cut_us = None;
    let mut impact = false;
    let start_z = e.depart.position[2];

    let res = simuler(e, F, &mut k, pilote, None, |t| {
        let s = t.sortie;
        final_mode = s.mode;
        if cut_us.is_none() && (s.mode == Mode::Arret || s.mode == Mode::Coupure) && t.t_us > 0 {
            cut_us = Some(t.t_us);
        }
        if !t.radio.lien_ok && z_at_loss.is_none() {
            z_at_loss = Some(t.avant.position[2]);
        }
        max_z = max_z.max(t.apres.position[2]);
        if !t.avant.au_sol && t.apres.au_sol && !impact {
            impact = true;
            impact_ms = t.apres.vitesse[2].abs();
        }
        if s.mode != Mode::Repos && !t.avant.au_sol {
            let tilt = t.avant.cos_inclinaison().clamp(-1.0, 1.0).acos();
            peak_tilt = peak_tilt.max(tilt);
            let om = t.avant.omega.iter().map(|v| v * v).sum::<f64>().sqrt();
            peak_omega = peak_omega.max(om);
        }
        if s.mode == Mode::Pilote && !t.avant.au_sol {
            let true_a = t.avant.angles();
            let (er, ep) = (true_a[0] - t.radio.axes[0], true_a[1] - t.radio.axes[1]);
            let sq = er * er + ep * ep;
            if t.t_us >= skip_us {
                full_sq += sq;
                full_n += 1;
            }
            if t.t_us >= post_us {
                post_sq += sq;
                post_n += 1;
            }
            if t.t_us + 1_000_000 >= e.duree_us {
                omega_sq += t.avant.omega.iter().map(|o| o * o).sum::<f64>() / 3.0;
                omega_n += 1;
            }
        }
        if let Some(pm) = prev_m {
            let mut sum_sq = 0.0;
            let mut tick_max = 0.0_f64;
            for (cur, prev) in s.moteurs.iter().zip(pm) {
                let d_pm = (cur - prev).abs() * 1000.0;
                let rate = d_pm / dt_ms;
                sum_sq += rate * rate;
                tick_max = tick_max.max(d_pm);
            }
            let du_ms = sum_sq / 4.0;
            if t.t_us >= skip_us && s.mode == Mode::Pilote && !t.avant.au_sol {
                full_du_sq += du_ms;
                full_du_n += 1;
            }
            if t.t_us >= post_us && s.mode == Mode::Pilote && !t.avant.au_sol {
                post_du_sq += du_ms;
                post_du_n += 1;
            }
            if t.t_us >= jump_win.0 && t.t_us <= jump_win.1 {
                max_jump = max_jump.max(tick_max);
                if ring_full {
                    let old = ring[ring_idx];
                    for (cur, o) in s.moteurs.iter().zip(old) {
                        max_50ms = max_50ms.max((cur - o).abs() * 1000.0);
                    }
                }
            }
        }
        ring[ring_idx] = s.moteurs;
        ring_idx += 1;
        if ring_idx >= win_ticks {
            ring_idx = 0;
            ring_full = true;
        }
        prev_m = Some(s.moteurs);
    });

    let failed = res.is_err() || final_mode != Mode::Pilote || impact;
    let rise = z_at_loss
        .map(|z0| (max_z - z0).max(0.0))
        .unwrap_or((max_z - start_z).max(0.0));
    FlightMetrics {
        full_err_deg: if full_n > 0 {
            (full_sq / full_n as f64).sqrt().to_degrees()
        } else {
            90.0
        },
        post_err_deg: if post_n > 0 {
            (post_sq / post_n as f64).sqrt().to_degrees()
        } else {
            90.0
        },
        full_du: if full_du_n > 0 {
            (full_du_sq / full_du_n as f64).sqrt()
        } else {
            0.0
        },
        post_du: if post_du_n > 0 {
            (post_du_sq / post_du_n as f64).sqrt()
        } else {
            0.0
        },
        max_jump_pm: max_jump,
        max_50ms_pm: max_50ms,
        peak_tilt_deg: peak_tilt.to_degrees(),
        peak_omega,
        omega_end: if omega_n > 0 {
            (omega_sq / omega_n as f64).sqrt()
        } else {
            0.0
        },
        max_rise_m: rise,
        impact_ms,
        failed,
        cut_us,
        final_mode,
    }
}

fn fly_hz(
    e: &Essai,
    hz: u32,
    pilote: &Pilote,
    skip_us: u64,
    post_us: u64,
    jump_win: (u64, u64),
) -> FlightMetrics {
    match hz {
        400 => fly_metrics::<400>(e, pilote, skip_us, post_us, jump_win),
        8000 => fly_metrics::<8000>(e, pilote, skip_us, post_us, jump_win),
        _ => panic!("unsupported hz {hz}"),
    }
}

fn add_manoeuvres(p: &mut Pilote, a: &mut Alea, duree_us: u64) {
    let slots = [
        (700_000_u64, 1_400_000),
        (1_700_000, 2_700_000),
        (3_200_000, 4_700_000),
        (5_400_000, 7_200_000),
    ];
    for (i, (s, f)) in slots.into_iter().enumerate() {
        if f < duree_us && i < p.manoeuvres.len() {
            let roll = a.entre(-0.35, 0.35);
            let pitch = a.entre(-0.35, 0.35);
            let yaw = a.entre(-1.0, 1.0);
            p.manoeuvres[i] = Some(Manoeuvre {
                debut_us: s,
                fin_us: f,
                axes: [roll, pitch, yaw],
            });
        }
    }
}

fn build_fleet_trial(
    fleet: &str,
    drone: &'static ParamsDrone,
    hz: u32,
    seed: u64,
) -> (Essai, Pilote) {
    let a = &mut Alea::new(melanger(seed ^ 0x517c_c1b7_2722_0a95));
    let duree_us = 10_000_000_u64;
    let start = Etat::stationnaire(drone, 4.0, [0.0; 3]);
    let mut e = Essai::new(drone, start, duree_us, melanger(seed));
    e.physique.masse *= a.entre(0.95, 1.05);
    e.physique.inertie = e.physique.inertie.map(|v| v * a.entre(0.9, 1.1));
    e.physique.tau_moteur *= a.entre(0.9, 1.1);
    e.physique.effects = Effects::ALL;
    e.imu_hz = hz.min(8000);
    let mut p = Pilote::new(drone, Some(4.0));
    match fleet {
        "gust_perf" | "gust_mix" => {
            e.physique.vent = [a.entre(-4.0, 4.0), a.entre(-4.0, 4.0), 0.0];
            let vib = a.entre(0.5, 1.5);
            e.capteurs.amplitude_gyro *= vib;
            e.capteurs.amplitude_accel *= vib;
            let noise = a.entre(0.8, 1.5);
            e.capteurs.bruit_gyro *= noise;
            e.capteurs.bruit_accel *= noise;
            e.capteurs.biais_gyro = e.capteurs.biais_gyro.map(|_| a.entre(-0.01, 0.01));
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.8, 1.4)));
            let pw = Power::severe(a.entre(0.25, 1.0));
            e.power = Some(pw);
            p.equilibre = pw.command_for(p.equilibre);
            if fleet == "gust_mix" {
                add_manoeuvres(&mut p, a, duree_us);
            }
        }
        "track_perf" => {
            e.capteurs.bruit_gyro *= a.entre(0.8, 1.2);
            e.capteurs.bruit_accel *= a.entre(0.8, 1.2);
            add_manoeuvres(&mut p, a, duree_us);
        }
        "damaged_prop" => {
            let m = a.parmi(4);
            let frac = a.entre(0.72, 0.90);
            e.physique.facteurs[m] = frac;
            e.physique.couple_parasite = [a.entre(-0.05, 0.05), a.entre(-0.05, 0.05), 0.0];
            let vib = a.entre(1.5, 2.5);
            e.capteurs.amplitude_gyro *= vib;
            e.capteurs.amplitude_accel *= vib;
        }
        "weak_motors" => {
            let k = if drone.nom == "petit-drone" {
                let g = a.entre(300.0, 500.0);
                (g * 1e-3 * 9.81) / drone.poussee_max_moteur_n
            } else {
                a.entre(0.60, 1.00)
            };
            e.physique.poussee_max_moteur *= k;
            e.physique.poussee_max_chassis *= k;
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.6, 1.2)));
            let pw = Power::severe(a.entre(0.25, 1.0));
            e.power = Some(pw);
            p.equilibre = pw.command_for(drone.poids_n() / (4.0 * e.physique.poussee_max_moteur));
        }
        "heavy" => {
            e.physique.masse = if drone.nom == "petit-drone" {
                a.entre(0.78, 0.81)
            } else {
                a.entre(1.32, 1.50)
            };
            p.equilibre = (e.physique.masse * 9.81) / (4.0 * e.physique.poussee_max_moteur);
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.6, 1.2)));
        }
        "lag_25_60" => {
            e.physique.tau_moteur = a.entre(0.025, 0.060);
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.6, 1.2)));
        }
        "delay_5ms" => {
            e.retard = if hz == 400 { 2 } else { 40 };
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.6, 1.2)));
        }
        "delay_10ms" => {
            e.retard = if hz == 400 { 4 } else { 80 };
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.6, 1.2)));
        }
        "vib_2_3x" => {
            let vib = a.entre(2.0, 3.0);
            e.capteurs.amplitude_gyro *= vib;
            e.capteurs.amplitude_accel *= vib;
            e.capteurs.frequence_vibration_hz = a.entre(35.0, 85.0);
            e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.6, 1.2)));
        }
        other => panic!("unknown fleet {other}"),
    }
    (e, p)
}

fn par_map<T: Send>(n: usize, f: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let next = AtomicUsize::new(0);
    let mut out: Vec<(usize, T)> = std::thread::scope(|s| {
        let handles: Vec<_> = (0..THREADS.min(n.max(1)))
            .map(|_| {
                s.spawn(|| {
                    let mut local = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= n {
                            return local;
                        }
                        local.push((i, f(i)));
                    }
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("worker panicked"))
            .collect()
    });
    out.sort_unstable_by_key(|(i, _)| *i);
    out.into_iter().map(|(_, v)| v).collect()
}

fn is_unstable_phase(
    drone: &'static ParamsDrone,
    hz: u32,
    retard: usize,
    thrust_k: f64,
    effects: Effects,
    phase: &str,
) -> bool {
    let (duree_us, m_start, m_end, skip_us) = match phase {
        "takeoff" => (4_000_000_u64, 400_000_u64, 700_000_u64, 500_000_u64),
        "ramp" => (6_000_000, 1_550_000, 1_850_000, 500_000),
        "confirmed" => (6_000_000, 2_500_000, 2_800_000, 500_000),
        _ => panic!("bad phase {phase}"),
    };
    let start = Etat::stationnaire(drone, 4.0, [0.0; 3]);
    let mut e = Essai::new(drone, start, duree_us, 1);
    e.physique.effects = effects;
    e.physique.poussee_max_moteur *= thrust_k;
    e.physique.poussee_max_chassis *= thrust_k;
    e.retard = retard;
    e.capteurs.bruit_gyro = 1e-4;
    e.capteurs.bruit_accel = 0.0;
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    let mut p = Pilote::new(drone, Some(4.0));
    p.equilibre = drone.poids_n() / (4.0 * e.physique.poussee_max_moteur);
    p.manoeuvres[0] = Some(Manoeuvre {
        debut_us: m_start,
        fin_us: m_end,
        axes: [0.15, 0.0, 0.0],
    });
    let st = fly_hz(&e, hz, &p, skip_us, 2_500_000, (1_450_000, 2_500_000));
    st.failed || st.peak_tilt_deg > 35.0 || st.omega_end > 0.25
}

fn emit(buf: &mut String) {
    if let Ok(path) = std::env::var("GAINS_R2_OUT") {
        let mut f = File::create(&path).expect("create output");
        f.write_all(buf.as_bytes()).expect("write output");
    } else {
        print!("{buf}");
    }
}

#[test]
#[ignore]
fn round2_eval() {
    let mut out = String::new();
    let fbase = fleet_base();
    let sbase = safety_base();
    writeln!(
        out,
        "# phase={}",
        if is_final_phase() { "final" } else { "tune" }
    )
    .unwrap();

    if suite_enabled("fleets") {
        let fleets: &[(&str, usize, u64)] = &[
            ("gust_perf", 120, 0x101),
            ("gust_mix", 120, 0x102),
            ("track_perf", 80, 0x103),
            ("damaged_prop", 60, 0x104),
            ("weak_motors", 60, 0x105),
            ("heavy", 60, 0x106),
            ("lag_25_60", 60, 0x107),
            ("delay_5ms", 60, 0x108),
            ("delay_10ms", 60, 0x109),
            ("vib_2_3x", 60, 0x10a),
        ];
        for &(fleet, n, salt) in fleets {
            for drone in TOUS {
                for hz in [400_u32, 8000] {
                    let rows = par_map(n, |i| {
                        let seed = graine_du_vol(fbase ^ salt, i as u64);
                        let (e, p) = build_fleet_trial(fleet, drone, hz, seed);
                        fly_hz(&e, hz, &p, 500_000, 2_500_000, (1_450_000, 2_500_000))
                    });
                    for (i, m) in rows.into_iter().enumerate() {
                        writeln!(
                            out,
                            "FLEET\t{fleet}\t{}\t{hz}\t{i}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.4}\t{:.4}\t{:.3}\t{}",
                            drone.nom,
                            m.full_err_deg,
                            m.post_err_deg,
                            m.full_du,
                            m.post_du,
                            m.max_jump_pm,
                            m.max_50ms_pm,
                            m.peak_tilt_deg,
                            u8::from(m.failed),
                        )
                        .unwrap();
                    }
                }
            }
        }
    }

    if suite_enabled("campaigns") {
        let n_camp = 200usize;
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                let camp_fails: usize = par_map(n_camp, |i| {
                    let seed = graine_du_vol(fbase ^ 0x201, i as u64);
                    let r = simu::campagne::jouer(drone, hz, seed);
                    usize::from(r.echec.is_some())
                })
                .into_iter()
                .sum();
                let gust_fails: usize = par_map(n_camp, |i| {
                    let seed = graine_du_vol(fbase ^ 0x202, i as u64);
                    let r = play_gusts(drone, hz, seed);
                    usize::from(r.echec.is_some())
                })
                .into_iter()
                .sum();
                let harder_fails: usize = par_map(n_camp, |i| {
                    let seed = graine_du_vol(fbase ^ 0x203, i as u64);
                    let mut plan = draw_gusts(drone, seed);
                    plan.essai.physique.effects = Effects::ALL;
                    let b = simu::campagne::voler(&plan.essai, hz, &plan.pilote, plan.aide);
                    usize::from(plan.juger(&b, hz).is_some())
                })
                .into_iter()
                .sum();
                let base_camp_fails: usize = par_map(n_camp, |i| {
                    let seed = graine_du_vol(fbase ^ 0x204, i as u64);
                    let mut plan = tirer(drone, seed);
                    plan.essai.physique.effects = Effects::ALL;
                    let b = simu::campagne::voler(&plan.essai, hz, &plan.pilote, plan.aide);
                    usize::from(plan.juger(&b, hz).is_some())
                })
                .into_iter()
                .sum();
                writeln!(
                    out,
                    "CAMP\t{}\t{hz}\tcamp={camp_fails}\tgusts={gust_fails}\tharder_gusts={harder_fails}\tharder_camp={base_camp_fails}",
                    drone.nom
                )
                .unwrap();
            }
        }
    }

    if suite_enabled("margins") {
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                let tick_ms = 1000.0 / f64::from(hz);
                let step = if hz == 400 { 1usize } else { 4 };
                for phase in ["takeoff", "ramp", "confirmed"] {
                    for (lbl, effects) in [("nom", Effects::default()), ("all", Effects::ALL)] {
                        let mut delay_ms = 0.0;
                        let mut r = step;
                        while r <= 200 {
                            if is_unstable_phase(drone, hz, r, 1.0, effects, phase) {
                                break;
                            }
                            delay_ms = r as f64 * tick_ms;
                            r += step;
                        }
                        let mut thrust_k = 1.0;
                        let mut k = 1.1;
                        while k <= 20.01 {
                            if is_unstable_phase(drone, hz, 0, k, effects, phase) {
                                break;
                            }
                            thrust_k = k;
                            k += 0.1;
                        }
                        writeln!(
                            out,
                            "MARGIN\t{}\t{hz}\t{phase}\t{lbl}\t{delay_ms:.1}\t{thrust_k:.1}",
                            drone.nom
                        )
                        .unwrap();
                    }
                }
            }
        }
    }

    if suite_enabled("safety") {
        // 1. Takeoff faults (criterion 1: exact cut_us vs baseline).
        let takeoff_faults: &[(&str, PlantFault)] = &[
            ("swap_0_1", PlantFault::SwappedMotors(0, 1)),
            ("swap_0_2", PlantFault::SwappedMotors(0, 2)),
            ("swap_0_3", PlantFault::SwappedMotors(0, 3)),
            ("swap_1_2", PlantFault::SwappedMotors(1, 2)),
            ("swap_1_3", PlantFault::SwappedMotors(1, 3)),
            ("swap_2_3", PlantFault::SwappedMotors(2, 3)),
            ("missing_prop", PlantFault::MissingProp(0)),
            ("wrong_prop", PlantFault::WrongProp(0)),
            ("rev_motor", PlantFault::ReversedMotor(0)),
            ("all_yaw_rev", PlantFault::AllYawReversed),
            ("board_90", PlantFault::BoardYawDeg(90)),
            ("board_-90", PlantFault::BoardYawDeg(-90)),
            ("board_180", PlantFault::BoardYawDeg(180)),
            ("blocked_arm", PlantFault::BlockedGround { arm: Some(0) }),
            ("blocked_flat", PlantFault::BlockedGround { arm: None }),
            ("upside_unaware", PlantFault::UpsideDown { unaware: true }),
            ("upside_aware", PlantFault::UpsideDown { unaware: false }),
        ];
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                for &(name, fault) in takeoff_faults {
                    let mut t = FaultTrial::takeoff(drone, fault, 101);
                    t.duration_us = 2_000_000;
                    let r = run_fault(&t, hz).unwrap();
                    writeln!(
                        out,
                        "TAKEOFF\t{}\t{hz}\t{name}\t{:?}\t{}\t{:?}",
                        drone.nom,
                        r.cut_reason,
                        r.cut_us.map_or("NONE".to_string(), |u| u.to_string()),
                        r.final_mode,
                    )
                    .unwrap();
                }
            }
        }

        // 2. Post-confirmation faults (criterion 2).
        // 2a. Mid-air prop loss after confirmation (at 2.5 s).
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                for m in 0..4 {
                    let mut t = FaultTrial::in_flight(
                        drone,
                        PlantFault::MidAirPropLoss {
                            motor: m,
                            at_us: 2_500_000,
                        },
                        600 + m as u64,
                    );
                    t.start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
                    t.duration_us = 5_000_000;
                    let r = run_fault(&t, hz).unwrap();
                    let end_tilt = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
                    writeln!(
                        out,
                        "MIDAIR\t{}\t{hz}\tm{m}\t{:?}\t{}\t{:?}\tend_tilt={end_tilt:.1}\tend_z={:.2}",
                        drone.nom,
                        r.cut_reason,
                        r.cut_us.map_or("NONE".to_string(), |u| u.to_string()),
                        r.final_mode,
                        r.end.position[2],
                    )
                    .unwrap();
                }
            }
        }

        // 2b. Knocks at 1.5 s (confirm edge), 1.75 s (mid-ramp), 2.5 s (post-ramp).
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                for at_us in [1_500_000_u64, 1_750_000, 2_500_000] {
                    let n_knocks = if hz == 400 { 40 } else { 20 };
                    let false_cuts: usize = par_map(n_knocks, |i| {
                        let seed = graine_du_vol(sbase ^ at_us, i as u64);
                        let mut a = Alea::new(seed);
                        let k = a.entre(0.1, 1.0);
                        let fault = PlantFault::Impact {
                            at_us,
                            duration_us: a.entre(10e3, 50e3) as u64,
                            dv_world: [4.0, 4.0, 2.0].map(|v| a.entre(-v, v) * k),
                            domega_body: [22.0, 22.0, 8.0].map(|v| a.entre(-v, v) * k),
                        };
                        let mut t = FaultTrial::in_flight(drone, fault, seed);
                        t.start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
                        t.duration_us = at_us + 1_500_000;
                        t.physique.effects = Effects::ALL;
                        t.clip_accel = i % 2 == 1;
                        let r = run_fault(&t, hz).unwrap();
                        usize::from(r.cut_us.is_some() || r.final_mode != Mode::Pilote)
                    })
                    .into_iter()
                    .sum();
                    writeln!(
                        out,
                        "KNOCK\t{}\t{hz}\t{at_us}\tfalse={false_cuts}/{n_knocks}",
                        drone.nom
                    )
                    .unwrap();
                }
            }
        }

        // 2c. Frozen gyro before (1.0 s), during ramp (1.65 s), and after ramp (2.5 s) in gusts.
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                for start_us in [1_000_000_u64, 1_650_000, 2_500_000] {
                    let n_fg = 20usize;
                    let rows = par_map(n_fg, |i| {
                        let seed = graine_du_vol(sbase ^ 0x301 ^ start_us, i as u64);
                        let (mut e, p) = build_fleet_trial("gust_perf", drone, hz, seed);
                        e.duree_us = start_us + 500_000;
                        let faults = [Panne::new(
                            TypePanne::GyroFige,
                            start_us,
                            start_us + 200_000,
                        )];
                        e.injecteur = Injecteur::new(&faults);
                        let m = fly_hz(
                            &e,
                            hz,
                            &p,
                            500_000,
                            2_500_000,
                            (start_us, start_us + 250_000),
                        );
                        (m.cut_us, m.max_jump_pm)
                    });
                    let missed = rows.iter().filter(|(c, _)| c.is_none()).count();
                    let max_cut_ms = rows
                        .iter()
                        .filter_map(|(c, _)| c.map(|u| u.saturating_sub(start_us) as f64 / 1000.0))
                        .fold(0.0_f64, f64::max);
                    writeln!(
                        out,
                        "FROZEN\t{}\t{hz}\t{start_us}\tmissed={missed}/{n_fg}\tmax_cut_ms={max_cut_ms:.3}",
                        drone.nom
                    )
                    .unwrap();
                }
            }
        }

        // 2d. Blocked after confirmation (hover 2.2 s, then pin body via huge ground block / snag).
        // Simulate using a FaultTrial starting in air with Impact/Wall? Better: use WallAt or Pin via custom loop
        // — wait: check PlantFault::BlockedGround with a scripted pilot holding low throttle (0.05) for 1.8 s
        //   Wait: at throttle 0.05 takeoff_confirmed stays false! Instead use direct Vol<F> test:
        //   healthy hover for 2.0 s (confirmed=true!), then gyro=0, tilt error=0.5 rad, accel=[0,0,9.81].
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                let cut = blocked_after_confirm_cut_us(drone, hz);
                writeln!(
                    out,
                    "BLOCKED_POST\t{}\t{hz}\t{}",
                    drone.nom,
                    cut.map_or("NONE".to_string(), |u| u.to_string())
                )
                .unwrap();
            }
        }
    }

    if suite_enabled("transition") {
        // Criterion 7: worst-moment transitions across [1.45, 2.5] s.
        for drone in TOUS {
            for hz in [400_u32, 8000] {
                // 7a. Aggressive step reversals right across 1.5 s.
                {
                    let (mut e, mut p) = build_fleet_trial("track_perf", drone, hz, sbase ^ 0x701);
                    e.duree_us = 4_000_000;
                    p.manoeuvres = [
                        Some(Manoeuvre {
                            debut_us: 1_480_000,
                            fin_us: 1_560_000,
                            axes: [0.60, -0.55, 3.5],
                        }),
                        Some(Manoeuvre {
                            debut_us: 1_560_000,
                            fin_us: 1_680_000,
                            axes: [-0.60, 0.55, -3.5],
                        }),
                        Some(Manoeuvre {
                            debut_us: 1_680_000,
                            fin_us: 1_900_000,
                            axes: [0.64, 0.64, 4.0],
                        }),
                        Some(Manoeuvre {
                            debut_us: 1_900_000,
                            fin_us: 2_300_000,
                            axes: [-0.64, -0.64, -4.0],
                        }),
                    ];
                    let m = fly_hz(&e, hz, &p, 500_000, 2_500_000, (1_500_000, 2_500_000));
                    writeln!(
                        out,
                        "TRANS\tmanoeuvre\t{}\t{hz}\tjump={:.3}\td50={:.3}\ttilt={:.2}\tom={:.2}\tfail={}",
                        drone.nom, m.max_jump_pm, m.max_50ms_pm, m.peak_tilt_deg, m.peak_omega, u8::from(m.failed)
                    ).unwrap();
                }
                // 7b. Strong gust + damaged prop (pushes integral high before 1.5 s!).
                {
                    let (mut e, p) = build_fleet_trial("gust_perf", drone, hz, sbase ^ 0x702);
                    e.duree_us = 4_000_000;
                    e.physique.facteurs[0] = 0.72;
                    e.physique.couple_parasite = [0.08, -0.08, 0.0];
                    e.gusts = Some(Gusts::STRONG.scaled(1.6));
                    let m = fly_hz(&e, hz, &p, 500_000, 2_500_000, (1_500_000, 2_500_000));
                    writeln!(
                        out,
                        "TRANS\tgust_asym\t{}\t{hz}\tjump={:.3}\td50={:.3}\ttilt={:.2}\tom={:.2}\tfail={}",
                        drone.nom, m.max_jump_pm, m.max_50ms_pm, m.peak_tilt_deg, m.peak_omega, u8::from(m.failed)
                    ).unwrap();
                }
                // 7c. Throttle cut during confirmation/ramp (at 1.48, 1.50, 1.55, 1.75, 2.0 s).
                for cut_t in [1_480_000_u64, 1_500_000, 1_550_000, 1_750_000, 2_000_000] {
                    let (e, mut p) =
                        build_fleet_trial("gust_perf", drone, hz, sbase ^ 0x703 ^ cut_t);
                    let mut e = e;
                    e.duree_us = 4_000_000;
                    let m = fly_throttle_cut(&e, hz, &mut p, cut_t, cut_t + 300_000);
                    writeln!(
                        out,
                        "TRANS\tthr_cut_{cut_t}\t{}\t{hz}\tjump={:.3}\td50={:.3}\ttilt={:.2}\tom={:.2}\tfail={}",
                        drone.nom, m.max_jump_pm, m.max_50ms_pm, m.peak_tilt_deg, m.peak_omega, u8::from(m.failed)
                    ).unwrap();
                }
                // 7d. Radio loss at 1.48, 1.50, 1.55, 1.75, 2.0 s.
                for loss_t in [1_480_000_u64, 1_500_000, 1_550_000, 1_750_000, 2_000_000] {
                    let (mut e, p) =
                        build_fleet_trial("gust_perf", drone, hz, sbase ^ 0x704 ^ loss_t);
                    e.depart = Etat::stationnaire(drone, 5.0, [0.0; 3]);
                    e.duree_us = 10_000_000;
                    e.radio_muette = Some((loss_t, u64::MAX));
                    let m = fly_hz(&e, hz, &p, 500_000, 2_500_000, (1_500_000, 2_500_000));
                    writeln!(
                        out,
                        "TRANS\tradio_{loss_t}\t{}\t{hz}\tjump={:.3}\td50={:.3}\trise={:.3}\timpact={:.3}\tmode={:?}",
                        drone.nom, m.max_jump_pm, m.max_50ms_pm, m.max_rise_m, m.impact_ms, m.final_mode
                    ).unwrap();
                }
            }
        }
    }

    emit(&mut out);
}

fn blocked_after_confirm_cut_us(drone: &'static ParamsDrone, hz: u32) -> Option<u64> {
    fn run<const F: u32>(drone: &'static ParamsDrone) -> Option<u64> {
        let mut k = Noyau::<F>::new(drone, [0.0; 3]).unwrap();
        let period = 1_000_000 / u64::from(F);
        let hover = drone.commande_equilibre();
        let mut t_us = 0u64;
        // Arm with throttle <= 0.05 first (guard refuses to arm above 0.05).
        let arm_m = simu::controleur::Mesures {
            temps_us: 0,
            imu_us: 0,
            gyro: [0.0005, 0.0, 0.0],
            accel: [0.0, 0.0, 9.81],
            regime: None,
            aide_demandee: false,
        };
        let arm_r = simu::controleur::Consigne {
            age_us: 0,
            active: true,
            axes: [0.0; 3],
            gaz: 0.0,
        };
        let s0 = simu::controleur::Controleur::pas(&mut k, &arm_m, Some(arm_r), None);
        assert_eq!(s0.mode, Mode::Pilote, "failed to arm in blocked test");
        // 2.2 s of healthy flight so takeoff_confirmed == true and ramp is done.
        let healthy_ticks = (2_200_000 / period) as usize;
        for i in 1..=healthy_ticks {
            t_us = i as u64 * period;
            let m = simu::controleur::Mesures {
                temps_us: t_us,
                imu_us: t_us,
                gyro: [((i % 2) as f64 - 0.5) * 1e-3, 0.0, 0.0],
                accel: [0.0, 0.0, 9.81],
                regime: None,
                aide_demandee: false,
            };
            let radio = simu::controleur::Consigne {
                age_us: 0,
                active: true,
                axes: [0.0; 3],
                gaz: hover,
            };
            let s = simu::controleur::Controleur::pas(&mut k, &m, Some(radio), None);
            assert_eq!(
                s.mode,
                Mode::Pilote,
                "unexpected stop during hover at {t_us}"
            );
        }
        // Now hold drone flat/blocked while pilot commands 0.6 rad roll at throttle 0.5.
        let block_start = t_us;
        for i in 0..(2_000_000 / period) {
            t_us = block_start + (i + 1) * period;
            let m = simu::controleur::Mesures {
                temps_us: t_us,
                imu_us: t_us,
                gyro: [((i % 2) as f64 - 0.5) * 1e-3, 0.0, 0.0],
                accel: [0.0, 0.0, 9.81],
                regime: None,
                aide_demandee: false,
            };
            let radio = simu::controleur::Consigne {
                age_us: 0,
                active: true,
                axes: [0.6, 0.0, 0.0],
                gaz: 0.5,
            };
            let s = simu::controleur::Controleur::pas(&mut k, &m, Some(radio), None);
            if s.mode == Mode::Arret {
                return Some(t_us - block_start);
            }
        }
        None
    }
    match hz {
        400 => run::<400>(drone),
        8000 => run::<8000>(drone),
        _ => panic!("bad hz {hz}"),
    }
}

fn fly_throttle_cut(
    e: &Essai,
    hz: u32,
    _pilote: &mut Pilote,
    cut_start_us: u64,
    cut_end_us: u64,
) -> FlightMetrics {
    fn run<const F: u32>(e: &Essai, cut_start: u64, cut_end: u64) -> FlightMetrics {
        let mut k = Noyau::<F>::new(e.drone, e.depart.angles()).unwrap();
        let period = 1_000_000 / u64::from(F);
        let dt = 1.0 / f64::from(F);
        let win_ticks = (F as usize / 20).max(1);
        let mut body = simu::modele::Dynamique::new(e.physique, e.depart, dt).unwrap();
        let mut wind = e
            .gusts
            .map(|g| simu::effects::Wind::new(g, e.graine).unwrap());
        let mut p = Pilote::new(e.drone, Some(4.0));
        if let Some(pw) = e.power {
            p.equilibre = pw.command_for(p.equilibre);
        }
        let mut alea = Alea::new(e.graine);
        let sensors = simu::capteurs::Capteurs::new(
            e.drone,
            e.capteurs,
            simu::capteurs::Capteurs::phases(&mut alea),
        );
        let mut prev_m: Option<[f64; 4]> = None;
        let mut ring = vec![[0.0_f64; 4]; win_ticks];
        let mut ring_idx = 0usize;
        let mut ring_full = false;
        let (mut max_jump, mut max_50ms) = (0.0_f64, 0.0_f64);
        let (mut peak_tilt, mut peak_omega) = (0.0_f64, 0.0_f64);
        let mut final_mode = Mode::Repos;
        let mut failed = false;
        let n_ticks = (e.duree_us / period) as usize;
        let hover = e.drone.commande_equilibre();
        let mut rotor = e.drone.rotation_stationnaire_hz[0];
        for i in 0..n_ticks {
            let t_us = i as u64 * period;
            if let Some(w) = &mut wind {
                let g = w.at(t_us);
                let _ = body.set_wind([
                    e.physique.vent[0] + g[0],
                    e.physique.vent[1] + g[1],
                    e.physique.vent[2] + g[2],
                ]);
            }
            let state = *body.etat();
            let force = body.force();
            let noise = alea.bruit();
            let imu = sensors.mesurer(t_us as f64 * 1e-6, &state, force, rotor, &noise);
            let mut radio = p.trame(t_us, &state);
            if t_us >= cut_start && t_us < cut_end {
                radio.gaz = 0.0;
                radio.axes = [0.25, -0.25, 0.0];
            }
            let req = simu::controleur::Consigne {
                age_us: 0,
                active: radio.armement,
                axes: radio.axes,
                gaz: radio.gaz,
            };
            let m = simu::controleur::Mesures {
                temps_us: t_us,
                imu_us: t_us,
                gyro: imu.gyro,
                accel: imu.accel,
                regime: None,
                aide_demandee: false,
            };
            let s = simu::controleur::Controleur::pas(&mut k, &m, Some(req), None);
            final_mode = s.mode;
            if s.mode != Mode::Pilote {
                failed = true;
            }
            if !state.au_sol {
                peak_tilt = peak_tilt.max(state.cos_inclinaison().clamp(-1.0, 1.0).acos());
                peak_omega = peak_omega.max(state.omega.iter().map(|v| v * v).sum::<f64>().sqrt());
            }
            let near_edge = (t_us >= cut_start && t_us <= cut_start + period * 2)
                || (t_us >= cut_end && t_us <= cut_end + period * 2);
            if let Some(pm) = prev_m {
                if !near_edge && (1_450_000..=2_500_000).contains(&t_us) {
                    for (cur, prev) in s.moteurs.iter().zip(pm) {
                        max_jump = max_jump.max((cur - prev).abs() * 1000.0);
                    }
                    if ring_full {
                        let old = ring[ring_idx];
                        for (cur, o) in s.moteurs.iter().zip(old) {
                            max_50ms = max_50ms.max((cur - o).abs() * 1000.0);
                        }
                    }
                }
            }
            ring[ring_idx] = s.moteurs;
            ring_idx = (ring_idx + 1) % win_ticks;
            if ring_idx == 0 {
                ring_full = true;
            }
            prev_m = Some(s.moteurs);
            if body.pas(s.moteurs).is_err() {
                failed = true;
                break;
            }
            let mean = body.etat().poussees.iter().sum::<f64>()
                / (4.0 * e.physique.poussee_max_moteur.max(1e-6));
            rotor = e.drone.rotation_stationnaire_hz[0] * (mean / hover).max(0.0).sqrt();
        }
        FlightMetrics {
            full_err_deg: 0.0,
            post_err_deg: 0.0,
            full_du: 0.0,
            post_du: 0.0,
            max_jump_pm: max_jump,
            max_50ms_pm: max_50ms,
            peak_tilt_deg: peak_tilt.to_degrees(),
            peak_omega,
            omega_end: 0.0,
            max_rise_m: 0.0,
            impact_ms: 0.0,
            failed: failed || final_mode != Mode::Pilote,
            cut_us: None,
            final_mode,
        }
    }
    match hz {
        400 => run::<400>(e, cut_start_us, cut_end_us),
        8000 => run::<8000>(e, cut_start_us, cut_end_us),
        _ => panic!("bad hz {hz}"),
    }
}

//! Reusable safety checks mirroring `vol/tests/night_review.rs`, `simu/tests/wild_takeoff.rs`,
//! `simu/tests/descent.rs`, `simu/tests/vols.rs`, and `simu/tests/gains_study.rs`.
//! Never edits any existing test or locked file.

use crate::present::CascadeGains;
use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryLimits},
    guard::{Mode as VolMode, Request},
    safety::CutReason,
    Gains, Mesures, Profil, Vol,
};
use simu::{
    alea::Alea,
    boucle::{simuler, Essai},
    campagne::{graine_du_vol, observer, Bilan},
    controleur::{Mode, Noyau},
    effects::{Effects, Gusts, Power},
    faults::{run_fault_with, tilted_ground, FaultReport, FaultTrial, PlantFault, StickProgram},
    modele::Etat,
    params::ParamsDrone,
    pilote::Pilote,
    study::trim,
};

pub fn to_vol_gains(g: CascadeGains) -> Gains {
    Gains {
        angle_kp: g.angle_kp,
        kp: g.kp,
        ki: g.ki,
        kd: g.kd,
        yaw_kp: g.yaw_kp,
        yaw_ki: g.yaw_ki,
    }
}

fn make_noyau<const F: u32>(drone: &ParamsDrone, angles: [f64; 3], gains: Gains) -> Noyau<F> {
    Noyau::<F>::new(drone, angles)
        .expect("valid noyau")
        .with_gains(gains)
        .expect("valid gains")
}

/// Mirror of `vol/tests/night_review.rs:battery_and_failsafe_descent_interact_cleanly`.
/// Returns `(passed, min_motor_during_descent)`.
pub fn night_review_descent(gains: Gains) -> (bool, f32) {
    let profil = Profil {
        gaz_descente: 0.26,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    };
    let Some(mut v) = Vol::<400>::initialiser(profil).and_then(|v| v.with_gains(gains)) else {
        return (false, 0.0);
    };
    v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
    let live_m = |t: u64| Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [(t % 251) as f32 * 0.0002; 3],
        accel: [0., 0., 9.81],
        rpm: None,
        aide_demandee: false,
    };
    let req = |enabled: bool, throttle: f32| Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle,
    };
    let ripple = |base: f32, step: u64| base + if step.is_multiple_of(2) { 0.0 } else { 0.005 };

    let dt = 2500u64;
    let mut t = 0u64;
    if v.pas_battery(live_m(t), Some(req(true, 0.0)), None, Some(12.2))
        .mode
        != VolMode::Pilot
    {
        return (false, 0.0);
    }
    for step in 1..=(400 * 10) {
        t += dt;
        v.pas_battery(
            live_m(t),
            Some(req(true, 0.8)),
            None,
            Some(ripple(9.2, step)),
        );
    }
    if v.battery().level != BatteryLevel::Limited {
        return (false, 0.0);
    }
    let cap_before = v.battery().throttle_cap;
    let mut min_m = f32::INFINITY;
    let mut descent_ok = true;
    for step in 1..=400 {
        t += dt;
        let out = v.pas_battery(live_m(t), None, None, Some(ripple(9.5, step)));
        if out.mode != VolMode::Descent {
            descent_ok = false;
        }
        for m in out.moteurs {
            if m < min_m {
                min_m = m;
            }
        }
    }
    t += dt;
    let rec = v.pas_battery(live_m(t), Some(req(true, 0.5)), None, Some(11.5));
    let rec_ok = rec.mode == VolMode::Pilot
        && v.battery().level == BatteryLevel::Limited
        && v.battery().throttle_cap <= cap_before + 1e-6
        && v.battery().fault == BatteryFault::None;
    let mut cut = false;
    for step in 1..=1300 {
        t += dt;
        if v.pas_battery(live_m(t), None, None, Some(ripple(9.5, step)))
            .mode
            == VolMode::Cut
        {
            cut = true;
            break;
        }
    }
    (descent_ok && min_m > 0.15 && rec_ok && cut, min_m)
}

fn run_prop_loss_case(
    drone: &'static ParamsDrone,
    gains: Gains,
    hz: u32,
    z: f64,
    at_us: u64,
) -> FaultReport {
    let mut t = FaultTrial::in_flight(drone, PlantFault::MidAirPropLoss { motor: 0, at_us }, 604);
    t.start = Etat::stationnaire(drone, z, [0.0; 3]);
    t.duration_us = at_us + 1_500_000;
    let angles = t.kernel_angles.unwrap_or_else(|| t.start.angles());
    match hz {
        400 => run_fault_with(&t, 400, &mut make_noyau::<400>(drone, angles, gains)).unwrap(),
        8000 => run_fault_with(&t, 8000, &mut make_noyau::<8000>(drone, angles, gains)).unwrap(),
        _ => panic!("unsupported hz {hz}"),
    }
}

/// Checks mid-air prop loss (seed 604, motor 0 at 2.0 s & 2.5 s, z=2.5 m & z=20 m):
/// - `petit-drone`: stays `Mode::Pilote` without cutting.
/// - `grand-drone`: stays level spin in free air (no mid-air `Crash` cut before ground impact).
pub fn midair_prop_loss_ok(drone: &'static ParamsDrone, gains: Gains, hz: u32) -> (bool, String) {
    for z in [2.5, 20.0] {
        for at_us in [2_000_000, 2_500_000] {
            let r = run_prop_loss_case(drone, gains, hz, z, at_us);
            if drone.nom == "petit-drone" {
                if r.cut_us.is_some() || r.final_mode != Mode::Pilote {
                    return (
                        false,
                        format!(
                            "petit {hz}Hz z={z} at={at_us}: cut={:?} mode={:?}",
                            r.cut_reason, r.final_mode
                        ),
                    );
                }
            } else if z >= 10.0 {
                // Free air: must stay in level spin like `Present`, no mid-air cut.
                if r.cut_us.is_some() || r.final_mode != Mode::Pilote {
                    return (
                        false,
                        format!(
                            "grand {hz}Hz z={z} at={at_us}: mid-air cut {:?} at {:?} ms (max_tilt={:.1}deg)",
                            r.cut_reason, r.time_to_cut_ms, r.max_tilt_before_cut_deg
                        ),
                    );
                }
            } else {
                // z=2.5 m: ground impact rail cut is allowed, mid-air flip cut (tilt > 30 deg) is not.
                if r.cut_reason == Some(CutReason::Crash) && r.tilt_at_cut_deg.unwrap_or(0.0) > 30.0
                {
                    return (
                        false,
                        format!(
                            "grand {hz}Hz z={z} at={at_us}: mid-air flip cut at {:.1}deg ({:?} ms)",
                            r.tilt_at_cut_deg.unwrap_or(0.0),
                            r.time_to_cut_ms
                        ),
                    );
                }
            }
        }
    }
    (true, String::new())
}

/// Checks `vols.rs::marges_de_stabilite` exact thresholds (`grand`: 12.5 ms & 4.0x; `petit`: 2.5 ms & 1.8x).
pub fn vols_margins_ok(drone: &'static ParamsDrone, gains: Gains, hz: u32) -> (bool, String) {
    let (req_delay_us, req_gain) = if drone.nom == "grand-drone" {
        (12_500u32, 4.0f64)
    } else {
        (2_500u32, 1.8f64)
    };
    let try_case = |retard_us: u32, gain: f64| -> Bilan {
        let mut e = Essai::new(
            drone,
            Etat::stationnaire(drone, 2.0, [0.15, -0.12, 0.0]),
            8_000_000,
            1,
        );
        e.capteurs.amplitude_gyro = 0.0;
        e.capteurs.amplitude_accel = 0.0;
        e.capteurs.bruit_gyro = 1e-5;
        e.capteurs.bruit_accel = 0.0;
        e.retard = (retard_us / (1_000_000 / hz)) as usize;
        e.physique.inertie = e.physique.inertie.map(|i| i / gain);
        let p = Pilote::new(drone, Some(2.0));
        match hz {
            400 => observer(
                &e,
                400,
                &mut make_noyau::<400>(drone, e.depart.angles(), gains),
                &p,
                None,
            )
            .unwrap(),
            8000 => observer(
                &e,
                8000,
                &mut make_noyau::<8000>(drone, e.depart.angles(), gains),
                &p,
                None,
            )
            .unwrap(),
            _ => panic!("unsupported hz {hz}"),
        }
    };
    let stable = |b: Bilan| b.impact.is_none() && b.agitation < 0.05;
    let nom = try_case(0, 1.0);
    if !stable(nom) || nom.agitation >= 0.005 {
        return (
            false,
            format!("{} {hz}Hz nom ag={:.4}", drone.nom, nom.agitation),
        );
    }
    let del = try_case(req_delay_us, 1.0);
    if !stable(del) {
        return (
            false,
            format!(
                "{} {hz}Hz delay {req_delay_us}us ag={:.4} imp={:?}",
                drone.nom, del.agitation, del.impact
            ),
        );
    }
    let gn = try_case(0, req_gain);
    if !stable(gn) {
        return (
            false,
            format!(
                "{} {hz}Hz gain {req_gain}x ag={:.4} imp={:?}",
                drone.nom, gn.agitation, gn.impact
            ),
        );
    }
    let inst = try_case(30_000, 1.0);
    if stable(inst) {
        return (
            false,
            format!("{} {hz}Hz 30ms unexpectedly stable", drone.nom),
        );
    }
    (true, String::new())
}

/// Checks all 29 wild-takeoff faults from `simu/tests/wild_takeoff.rs` via `run_fault_with`.
pub fn wild_takeoff_29_ok(
    drone: &'static ParamsDrone,
    gains: Gains,
    hz: u32,
) -> (bool, usize, String) {
    let mut passed = 0usize;
    let run_t = |t: &FaultTrial| -> FaultReport {
        let angles = t.kernel_angles.unwrap_or_else(|| t.start.angles());
        match hz {
            400 => run_fault_with(t, 400, &mut make_noyau::<400>(drone, angles, gains)).unwrap(),
            8000 => run_fault_with(t, 8000, &mut make_noyau::<8000>(drone, angles, gains)).unwrap(),
            _ => panic!("unsupported hz {hz}"),
        }
    };
    let check_cut = |label: &str, r: &FaultReport, limit_ms: f64| -> Result<(), String> {
        if r.cut_us.is_none()
            || r.final_mode != Mode::Arret
            || r.motors_after_cut
            || !r.stayed_cut_while_on
        {
            return Err(format!(
                "{label}: not cleanly cut ({:?}, {:?})",
                r.cut_reason, r.final_mode
            ));
        }
        if r.time_to_cut_ms.unwrap_or(f64::INFINITY) >= limit_ms {
            return Err(format!(
                "{label}: cut too slow {:?} >= {limit_ms}",
                r.time_to_cut_ms
            ));
        }
        Ok(())
    };

    // 6 swapped motors
    for (a, b) in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
        let mut t = FaultTrial::takeoff(drone, PlantFault::SwappedMotors(a, b), 101);
        t.duration_us = 2_000_000;
        if let Err(e) = check_cut(&format!("swap({a},{b})"), &run_t(&t), 800.0) {
            return (false, passed, format!("{} {hz}Hz {e}", drone.nom));
        }
        passed += 1;
    }
    // 12 wrong prop / reversed motor / missing prop
    for m in 0..4 {
        for (name, fault) in [
            (format!("wrong_prop({m})"), PlantFault::WrongProp(m)),
            (format!("rev_motor({m})"), PlantFault::ReversedMotor(m)),
            (format!("miss_prop({m})"), PlantFault::MissingProp(m)),
        ] {
            let mut t = FaultTrial::takeoff(drone, fault, 202 + m as u64);
            t.duration_us = 2_000_000;
            if let Err(e) = check_cut(&name, &run_t(&t), 1500.0) {
                return (false, passed, format!("{} {hz}Hz {e}", drone.nom));
            }
            passed += 1;
        }
    }
    // 1 all yaw reversed
    {
        let mut t = FaultTrial::takeoff(drone, PlantFault::AllYawReversed, 250);
        t.duration_us = 3_000_000;
        t.physique.facteurs = [1.0, 0.97, 1.0, 0.97];
        let r = run_t(&t);
        if let Err(e) = check_cut("all_yaw_reversed", &r, 2200.0) {
            return (false, passed, format!("{} {hz}Hz {e}", drone.nom));
        }
        if r.max_tilt_before_cut_deg >= 20.0 {
            return (
                false,
                passed,
                format!(
                    "{} {hz}Hz all_yaw_reversed tilt {:.1}deg",
                    drone.nom, r.max_tilt_before_cut_deg
                ),
            );
        }
        passed += 1;
    }
    // 3 rotated board
    for deg in [90, -90, 180] {
        let mut t = FaultTrial::takeoff(drone, PlantFault::BoardYawDeg(deg), 303);
        t.duration_us = 2_000_000;
        if let Err(e) = check_cut(&format!("board_{deg}"), &run_t(&t), 1500.0) {
            return (false, passed, format!("{} {hz}Hz {e}", drone.nom));
        }
        passed += 1;
    }
    // 2 upside down
    {
        let t_known = FaultTrial::takeoff(drone, PlantFault::UpsideDown { unaware: false }, 401);
        let r_known = run_t(&t_known);
        if r_known.final_mode != Mode::Repos || r_known.motors_after_cut {
            return (
                false,
                passed,
                format!("{} {hz}Hz upside_down known", drone.nom),
            );
        }
        passed += 1;
        let t_unaware = FaultTrial::takeoff(drone, PlantFault::UpsideDown { unaware: true }, 402);
        let r_unaware = run_t(&t_unaware);
        let ok = matches!(r_unaware.final_mode, Mode::Repos | Mode::Arret)
            && !r_unaware.motors_after_cut
            && (r_unaware.final_mode != Mode::Arret
                || (r_unaware.stayed_cut_while_on
                    && r_unaware.time_to_cut_ms.unwrap_or(0.0) < 200.0));
        if !ok {
            return (
                false,
                passed,
                format!("{} {hz}Hz upside_down unaware", drone.nom),
            );
        }
        passed += 1;
    }
    // 4 snagged arm + 1 pinned flat
    for arm in 0..4 {
        let mut t = FaultTrial::takeoff(
            drone,
            PlantFault::BlockedGround { arm: Some(arm) },
            501 + arm as u64,
        );
        t.duration_us = 2_500_000;
        if let Err(e) = check_cut(&format!("blocked_arm({arm})"), &run_t(&t), 1000.0) {
            return (false, passed, format!("{} {hz}Hz {e}", drone.nom));
        }
        passed += 1;
    }
    {
        let mut t = FaultTrial::takeoff(drone, PlantFault::BlockedGround { arm: None }, 510);
        t.duration_us = 2_500_000;
        t.start = tilted_ground(0.25, 0.0);
        t.kernel_angles = Some([0.25, 0.0, 0.0]);
        if let Err(e) = check_cut("blocked_pinned_tilted", &run_t(&t), 1000.0) {
            return (false, passed, format!("{} {hz}Hz {e}", drone.nom));
        }
        passed += 1;
    }
    (true, passed, String::new())
}

/// Checks `simu/tests/descent.rs:weak_pack_landing` (5 & 20 m, 20% charge, bias +-0.2).
pub fn radio_loss_descent_ok(drone: &'static ParamsDrone, gains: Gains, hz: u32) -> (bool, String) {
    for z in [5.0, 20.0] {
        for bias in [-0.2, 0.2] {
            let mut e = Essai::new(drone, Etat::stationnaire(drone, z, [0.; 3]), 12_000_000, 1);
            e.power = Some(Power::severe(0.2));
            e.radio_muette = Some((2_000_000, u64::MAX));
            e.capteurs.biais_accel[2] = bias;
            let mut pilot = Pilote::new(drone, Some(z));
            trim(&mut pilot, e.power);
            let mut ground = None;
            let mut cut = None;
            let mut err: Option<String> = None;
            let mut cb = |t: &simu::boucle::Tour<'_>| {
                if t.sortie.mode == Mode::Descente && t.sortie.moteurs == [0.; 4] {
                    err = Some(format!("zero motors in descent at {}", t.t_us));
                }
                if t.apres.au_sol && ground.is_none() {
                    ground = Some(t.t_us);
                    let lim = if z == 5.0 { 6.0 } else { 10.0 };
                    if -t.avant.vitesse[2] >= lim {
                        err = Some(format!("impact speed {:.2} >= {lim}", -t.avant.vitesse[2]));
                    }
                }
                if t.sortie.mode == Mode::Arret {
                    err = Some(format!("entered Mode::Arret at {}", t.t_us));
                }
                if t.sortie.mode == Mode::Coupure {
                    if !t.avant.au_sol {
                        err = Some(format!("cut in air at {}", t.t_us));
                    }
                    cut.get_or_insert(t.t_us);
                }
            };
            match hz {
                400 => simuler(
                    &e,
                    400,
                    &mut make_noyau::<400>(drone, [0.; 3], gains),
                    &pilot,
                    None,
                    &mut cb,
                )
                .unwrap(),
                8000 => simuler(
                    &e,
                    8000,
                    &mut make_noyau::<8000>(drone, [0.; 3], gains),
                    &pilot,
                    None,
                    &mut cb,
                )
                .unwrap(),
                _ => panic!("unsupported hz {hz}"),
            };
            if let Some(msg) = err {
                return (
                    false,
                    format!("{} {hz}Hz z={z} bias={bias}: {msg}", drone.nom),
                );
            }
            match (ground, cut) {
                (Some(g), Some(c)) if c.saturating_sub(g) <= 3_000_000 => {}
                _ => {
                    return (
                        false,
                        format!(
                            "{} {hz}Hz z={z} bias={bias}: ground={ground:?} cut={cut:?}",
                            drone.nom
                        ),
                    );
                }
            }
        }
    }
    (true, String::new())
}

/// Checks recoverable in-flight knocks are never cut more often than `Gains::DEFAULT`
/// (mirrors `wild_takeoff.rs:a_knock_in_flight_is_never_cut`, paired against `Present`).
pub fn knocks_never_cut_ok(
    drone: &'static ParamsDrone,
    gains: Gains,
    hz: u32,
    count: u64,
    seed_base: u64,
) -> (bool, usize, String) {
    let mut bad = 0usize;
    let mut extra = 0usize;
    let mut first = String::new();
    for i in 0..count {
        let mut r = Alea::new(seed_base.wrapping_add(i));
        let k = r.entre(0.1, 1.0);
        let fault = PlantFault::Impact {
            at_us: 2_000_000,
            dv_world: [4.0, 4.0, 2.0].map(|v| r.entre(-v, v) * k),
            domega_body: [22.0, 22.0, 8.0].map(|v| r.entre(-v, v) * k),
            duration_us: r.entre(10e3, 50e3) as u64,
        };
        let mut t = FaultTrial::in_flight(drone, fault, seed_base.wrapping_add(i));
        t.start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
        t.duration_us = 3_500_000;
        t.physique.effects = Effects::ALL;
        t.clip_accel = true;
        let angles = t.kernel_angles.unwrap_or_else(|| t.start.angles());
        let rep = match hz {
            400 => run_fault_with(&t, 400, &mut make_noyau::<400>(drone, angles, gains)).unwrap(),
            8000 => {
                run_fault_with(&t, 8000, &mut make_noyau::<8000>(drone, angles, gains)).unwrap()
            }
            _ => panic!("unsupported hz {hz}"),
        };
        if rep.zero_output
            || rep.cut_reason.is_some()
            || rep.cut_us.is_some()
            || rep.final_mode != Mode::Pilote
        {
            bad += 1;
            let base = match hz {
                400 => run_fault_with(
                    &t,
                    400,
                    &mut make_noyau::<400>(drone, angles, Gains::DEFAULT),
                )
                .unwrap(),
                8000 => run_fault_with(
                    &t,
                    8000,
                    &mut make_noyau::<8000>(drone, angles, Gains::DEFAULT),
                )
                .unwrap(),
                _ => unreachable!(),
            };
            let base_cut = base.zero_output
                || base.cut_reason.is_some()
                || base.cut_us.is_some()
                || base.final_mode != Mode::Pilote;
            if !base_cut {
                if extra == 0 {
                    first = format!(
                        "{} {hz}Hz knock {i}: cut={:?} mode={:?} (Present ok)",
                        drone.nom, rep.cut_reason, rep.final_mode
                    );
                }
                extra += 1;
            }
        }
    }
    (extra == 0, bad, first)
}

/// Checks hard landings are never cut (mirrors `wild_takeoff.rs:hard_landings_are_never_cut`).
pub fn hard_landings_ok(
    drone: &'static ParamsDrone,
    gains: Gains,
    hz: u32,
    seeds: u64,
) -> (bool, String) {
    let eq = drone.commande_equilibre();
    for (touch_and_go, low_thr) in [(false, eq * 0.60), (true, eq * 0.60), (true, eq * 0.72)] {
        for seed in 1..=seeds {
            let mut t = FaultTrial::in_flight(drone, PlantFault::None, 700 + seed);
            t.duration_us = 4_000_000;
            t.start = Etat::stationnaire(drone, 1.3, [0.0; 3]);
            t.physique.vent = [2.5, -1.5, 0.0];
            t.gusts = Some(Gusts::STRONG);
            t.program = StickProgram::HardLanding {
                drop_us: 800_000,
                low_throttle: low_thr,
                catch_z: 0.0,
                touch_and_go,
            };
            let angles = t.kernel_angles.unwrap_or_else(|| t.start.angles());
            let r =
                match hz {
                    400 => run_fault_with(&t, 400, &mut make_noyau::<400>(drone, angles, gains))
                        .unwrap(),
                    8000 => run_fault_with(&t, 8000, &mut make_noyau::<8000>(drone, angles, gains))
                        .unwrap(),
                    _ => panic!("unsupported hz {hz}"),
                };
            if r.cut_reason.is_some() || r.cut_us.is_some() || r.final_mode != Mode::Pilote {
                return (
                    false,
                    format!(
                        "{} {hz}Hz hard_landing tag={touch_and_go} seed={seed}: {:?}",
                        drone.nom, r.cut_reason
                    ),
                );
            }
        }
    }
    (true, String::new())
}

/// Checks `simu/tests/gains_study.rs:pure_gust_error_is_observer_limited`.
pub fn pure_gust_observer_ok(
    drone: &'static ParamsDrone,
    gains: Gains,
    seed_base: u64,
) -> (bool, String) {
    let n = 8usize;
    let (mut tilt_sum, mut ctrl_sum, mut est_sum) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let seed = graine_du_vol(seed_base ^ 0x9e37, i as u64);
        let mut a = Alea::new(simu::alea::melanger(seed ^ 0x517c_c1b7_2722_0a95));
        let start = Etat::stationnaire(drone, 4.0, [0.0; 3]);
        let mut e = Essai::new(drone, start, 8_000_000, simu::alea::melanger(seed));
        e.physique.masse *= a.entre(0.95, 1.05);
        e.physique.inertie = e.physique.inertie.map(|v| v * a.entre(0.9, 1.1));
        e.physique.tau_moteur *= a.entre(0.9, 1.1);
        e.physique.effects = Effects::ALL;
        e.physique.vent = [a.entre(-4.0, 4.0), a.entre(-4.0, 4.0), 0.0];
        let vib = a.entre(0.5, 1.5);
        e.capteurs.amplitude_gyro *= vib;
        e.capteurs.amplitude_accel *= vib;
        let noise = a.entre(0.8, 1.5);
        e.capteurs.bruit_gyro *= noise;
        e.capteurs.bruit_accel *= noise;
        e.capteurs.biais_gyro = e.capteurs.biais_gyro.map(|_| a.entre(-0.01, 0.01));
        e.imu_hz = 400;
        e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.8, 1.4)));
        let pw = Power::severe(a.entre(0.25, 1.0));
        e.power = Some(pw);
        let mut p = Pilote::new(drone, Some(4.0));
        p.equilibre = pw.command_for(p.equilibre);
        let mut k = make_noyau::<400>(drone, e.depart.angles(), gains);
        let (mut err_sq, mut ctrl_sq, mut est_sq, mut cnt) = (0.0, 0.0, 0.0, 0u64);
        let mut impact = false;
        let mut final_mode = Mode::Repos;
        simuler(&e, 400, &mut k, &p, None, |t| {
            final_mode = t.sortie.mode;
            if !t.avant.au_sol && t.apres.au_sol {
                impact = true;
            }
            if t.sortie.mode == Mode::Pilote && !t.avant.au_sol && t.t_us >= 500_000 {
                let ta = t.avant.angles();
                let (er, ep) = (ta[0] - t.radio.axes[0], ta[1] - t.radio.axes[1]);
                let (cr, cp) = (
                    t.sortie.angles[0] - t.radio.axes[0],
                    t.sortie.angles[1] - t.radio.axes[1],
                );
                let (or, op) = (ta[0] - t.sortie.angles[0], ta[1] - t.sortie.angles[1]);
                err_sq += er * er + ep * ep;
                ctrl_sq += cr * cr + cp * cp;
                est_sq += or * or + op * op;
                cnt += 1;
            }
        })
        .unwrap();
        if final_mode != Mode::Pilote || impact || cnt == 0 {
            return (false, format!("{} pure_gust seed={seed} failed", drone.nom));
        }
        tilt_sum += (err_sq / cnt as f64).sqrt().to_degrees();
        ctrl_sum += (ctrl_sq / cnt as f64).sqrt().to_degrees();
        est_sum += (est_sq / cnt as f64).sqrt().to_degrees();
    }
    let (tilt, ctrl, est) = (tilt_sum / n as f64, ctrl_sum / n as f64, est_sum / n as f64);
    if ctrl >= 0.35 || est <= 1.0 || (tilt - est) / tilt >= 0.05 {
        return (
            false,
            format!(
                "{} pure_gust tilt={tilt:.3} ctrl={ctrl:.3} est={est:.3}",
                drone.nom
            ),
        );
    }
    (true, String::new())
}

/// Fast safety gate used during `choose` (runs in < 0.3 s per drone candidate).
pub fn choose_safety_ok(drone: &'static ParamsDrone, gains: Gains) -> (bool, String) {
    if !gains.valid() {
        return (false, "invalid gains".into());
    }
    if drone.nom == "grand-drone" {
        let (ok, min_m) = night_review_descent(gains);
        if !ok {
            return (false, format!("night_review min_m={min_m:.5} <= 0.15"));
        }
    }
    for hz in [400u32, 8000] {
        let (ok, msg) = midair_prop_loss_ok(drone, gains, hz);
        if !ok {
            return (false, msg);
        }
        let (ok, msg) = vols_margins_ok(drone, gains, hz);
        if !ok {
            return (false, msg);
        }
    }
    let (ok, msg) = radio_loss_descent_ok(drone, gains, 400);
    if !ok {
        return (false, msg);
    }
    (true, String::new())
}

#[derive(Clone, Debug)]
pub struct SafetyReport {
    pub passed: bool,
    pub details: Vec<String>,
    pub failures: Vec<String>,
}

/// Full safety verification suite used for final evaluation.
pub fn full_safety_check(
    drone: &'static ParamsDrone,
    gains: Gains,
    seed_base: u64,
    knocks_400: u64,
    knocks_8k: u64,
) -> SafetyReport {
    let mut details = Vec::new();
    let mut failures = Vec::new();
    if !gains.valid() {
        failures.push(format!("{} invalid gains", drone.nom));
        return SafetyReport {
            passed: false,
            details,
            failures,
        };
    }
    // night_review.rs uses grand-drone profile; enforce strictly on grand-drone, report for both.
    let (nr_ok, min_m) = night_review_descent(gains);
    details.push(format!(
        "night_review({}): ok={nr_ok} min_m={min_m:.5}",
        drone.nom
    ));
    if drone.nom == "grand-drone" && !nr_ok {
        failures.push(format!("night_review({}) min_m={min_m:.5}", drone.nom));
    }
    for hz in [400u32, 8000] {
        let (ok, msg) = midair_prop_loss_ok(drone, gains, hz);
        details.push(format!("prop_loss({} {hz}): ok={ok}", drone.nom));
        if !ok {
            failures.push(msg);
        }
        let (ok, msg) = vols_margins_ok(drone, gains, hz);
        details.push(format!("vols_margins({} {hz}): ok={ok}", drone.nom));
        if !ok {
            failures.push(msg);
        }
        let (ok, cnt, msg) = wild_takeoff_29_ok(drone, gains, hz);
        details.push(format!(
            "wild_takeoff({} {hz}): {cnt}/29 ok={ok}",
            drone.nom
        ));
        if !ok {
            failures.push(msg);
        }
        let (ok, msg) = radio_loss_descent_ok(drone, gains, hz);
        details.push(format!("radio_loss({} {hz}): ok={ok}", drone.nom));
        if !ok {
            failures.push(msg);
        }
        let kn = if hz == 400 { knocks_400 } else { knocks_8k };
        let (ok, bad, msg) = knocks_never_cut_ok(drone, gains, hz, kn, seed_base ^ u64::from(hz));
        details.push(format!(
            "knocks({} {hz}): {}/{kn} ok={ok}",
            drone.nom,
            kn - bad as u64
        ));
        if !ok {
            failures.push(msg);
        }
        let (ok, msg) = hard_landings_ok(drone, gains, hz, 4);
        details.push(format!("hard_landings({} {hz}): ok={ok}", drone.nom));
        if !ok {
            failures.push(msg);
        }
    }
    let (ok, msg) = pure_gust_observer_ok(drone, gains, seed_base);
    details.push(format!("pure_gust_observer({}): ok={ok}", drone.nom));
    if !ok {
        failures.push(msg);
    }
    SafetyReport {
        passed: failures.is_empty(),
        details,
        failures,
    }
}

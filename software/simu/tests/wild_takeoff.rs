//! Fault, crash, hard-landing, and fast-manoeuvre simulations for issue 181.
//!
//! Tests both drones at 400 and 8000 Hz. Faults must cut motors and stay cut until switch-off
//! then switch-on. Normal flights, gusts, hard landings and fast manoeuvres must never cut.
use simu::{
    alea::Alea,
    controleur::Mode,
    effects::{Effects, Gusts, Power},
    faults::{run_fault, tilted_ground, FaultReport, FaultTrial, PlantFault, StickProgram},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
};

const RATES: &[u32] = if cfg!(debug_assertions) {
    &[400]
} else {
    &[400, 8000]
};

fn assert_cut(label: &str, drone: &ParamsDrone, hz: u32, r: &FaultReport) {
    println!(
        "FAULT {:<24} {:<11} {:>4} Hz | reason={:?} cut_ms={:?} tilt_cut={:?} max_tilt={:.1}deg omega={:.1}",
        label,
        drone.nom,
        hz,
        r.cut_reason,
        r.time_to_cut_ms.map(|v| (v * 10.0).round() / 10.0),
        r.tilt_at_cut_deg.map(|v| (v * 10.0).round() / 10.0),
        r.max_tilt_before_cut_deg,
        r.max_omega_before_cut,
    );
    assert!(
        r.cut_us.is_some(),
        "{label} {} {hz} Hz was NOT cut: {r:?}",
        drone.nom
    );
    assert_eq!(
        r.final_mode,
        Mode::Arret,
        "{label} {} {hz} Hz expected Mode::Arret: {r:?}",
        drone.nom
    );
    assert!(
        !r.motors_after_cut,
        "{label} {} {hz} Hz drove motors after cut",
        drone.nom
    );
    assert!(
        r.stayed_cut_while_on,
        "{label} {} {hz} Hz restarted while switch stayed ON",
        drone.nom
    );
}

/// A crash may leave the drone upright and under control. Otherwise the motors must be cut.
fn assert_safe_end(label: &str, drone: &ParamsDrone, hz: u32, r: &FaultReport) {
    if r.cut_us.is_some() {
        assert_cut(label, drone, hz, r);
    } else {
        let tilt = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
        println!(
            "{label} {} {hz} Hz: not cut, ends at {tilt:.0} deg",
            drone.nom
        );
        assert!(tilt < 45.0, "{label} {} {hz} Hz: {r:?}", drone.nom);
    }
}

/// Knocks high in the air: the kernel brings the drone back from most of them.
/// A cut there makes the drone fall, so a drone that recovers must never be cut.
#[test]
fn a_knock_in_flight_is_never_cut() {
    let flights = if cfg!(debug_assertions) { 20 } else { 400 };
    for drone in TOUS {
        for &hz in RATES {
            let flights = if hz > 400 { flights / 4 } else { flights };
            for i in 0..flights {
                let mut r = Alea::new(77 + i);
                let k = r.entre(0.1, 1.0);
                let fault = PlantFault::Impact {
                    at_us: 2_000_000,
                    dv_world: [4.0, 4.0, 2.0].map(|v| r.entre(-v, v) * k),
                    domega_body: [22.0, 22.0, 8.0].map(|v| r.entre(-v, v) * k),
                    duration_us: r.entre(10e3, 50e3) as u64,
                };
                let mut t = FaultTrial::in_flight(drone, fault, i);
                t.start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
                t.duration_us = 3_500_000;
                for effects in [Effects::default(), Effects::ALL] {
                    t.physique.effects = effects;
                    for clipped in [false, true] {
                        t.clip_accel = clipped;
                        let r = run_fault(&t, hz).unwrap();
                        assert!(
                            !r.zero_output
                                && r.cut_reason.is_none()
                                && r.cut_us.is_none()
                                && r.final_mode == Mode::Pilote,
                            "{} {hz} Hz flight {i} {effects:?} clipped={clipped}: {r:?}",
                            drone.nom
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn swapped_motors_are_cut_on_takeoff() {
    let pairs = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
    for drone in TOUS {
        for &hz in RATES {
            for (a, b) in pairs {
                let mut t = FaultTrial::takeoff(drone, PlantFault::SwappedMotors(a, b), 101);
                t.duration_us = 2_000_000;
                let r = run_fault(&t, hz).unwrap();
                assert_cut(&format!("swap({a},{b})"), drone, hz, &r);
                assert!(
                    r.time_to_cut_ms.unwrap() < 800.0,
                    "swap({a},{b}) {} {hz} Hz too slow: {:?}",
                    drone.nom,
                    r.time_to_cut_ms
                );
            }
        }
    }
}

#[test]
fn wrong_propeller_or_direction_is_cut_on_takeoff() {
    for drone in TOUS {
        for &hz in RATES {
            for m in 0..4 {
                for (name, fault) in [
                    (format!("wrong_prop({m})"), PlantFault::WrongProp(m)),
                    (format!("rev_motor({m})"), PlantFault::ReversedMotor(m)),
                    (format!("miss_prop({m})"), PlantFault::MissingProp(m)),
                ] {
                    let mut t = FaultTrial::takeoff(drone, fault, 202 + m as u64);
                    t.duration_us = 2_000_000;
                    let r = run_fault(&t, hz).unwrap();
                    assert_cut(&name, drone, hz, &r);
                    assert!(
                        r.time_to_cut_ms.unwrap() < 1500.0,
                        "{name} {} {hz} Hz too slow: {:?}",
                        drone.nom,
                        r.time_to_cut_ms
                    );
                }
            }
            // All four motors reversed in yaw (props-in vs props-out): thrust is still UP,
            // only yaw reaction torque is inverted. Even a tiny 3% motor spread causes yaw runaway
            // (takes ~1.7 s on grand-drone because Iz is large and initial yaw imbalance is 0.17 rad/s^2).
            let mut t = FaultTrial::takeoff(drone, PlantFault::AllYawReversed, 250);
            t.duration_us = 3_000_000;
            t.physique.facteurs = [1.0, 0.97, 1.0, 0.97];
            let r = run_fault(&t, hz).unwrap();
            assert_cut("all_yaw_reversed", drone, hz, &r);
            assert!(
                r.time_to_cut_ms.unwrap() < 2200.0 && r.max_tilt_before_cut_deg < 20.0,
                "all_yaw_reversed {} {hz} Hz too slow or tilted: {:?} {:.1}deg",
                drone.nom,
                r.time_to_cut_ms,
                r.max_tilt_before_cut_deg
            );
        }
    }
}

#[test]
fn rotated_board_90_and_180_deg_is_cut_on_takeoff() {
    for drone in TOUS {
        for &hz in RATES {
            for deg in [90, -90, 180] {
                let mut t = FaultTrial::takeoff(drone, PlantFault::BoardYawDeg(deg), 303);
                t.duration_us = 2_000_000;
                let r = run_fault(&t, hz).unwrap();
                assert_cut(&format!("board_{deg}deg"), drone, hz, &r);
                assert!(
                    r.time_to_cut_ms.unwrap() < 1500.0,
                    "board_{deg}deg {} {hz} Hz too slow: {:?}",
                    drone.nom,
                    r.time_to_cut_ms
                );
            }
        }
    }
}

#[test]
fn upside_down_on_ground_never_flies_and_cuts_if_armed() {
    for drone in TOUS {
        for &hz in RATES {
            // Case 1: kernel knows it is upside down -> refuses arming completely (Mode::Repos).
            let t_known =
                FaultTrial::takeoff(drone, PlantFault::UpsideDown { unaware: false }, 401);
            let r_known = run_fault(&t_known, hz).unwrap();
            assert_eq!(r_known.final_mode, Mode::Repos);
            assert!(!r_known.motors_after_cut);

            // Case 2: board booted unaware (initial angles [0,0,0]) while drone is upside down ->
            // must either refuse arming or cut immediately without running motors.
            let t_unaware =
                FaultTrial::takeoff(drone, PlantFault::UpsideDown { unaware: true }, 402);
            let r_unaware = run_fault(&t_unaware, hz).unwrap();
            println!(
                "FAULT {:<24} {:<11} {:>4} Hz | mode={:?} cut_ms={:?} motors_bad={}",
                "upside_down_unaware",
                drone.nom,
                hz,
                r_unaware.final_mode,
                r_unaware.time_to_cut_ms,
                r_unaware.motors_after_cut
            );
            assert!(
                matches!(r_unaware.final_mode, Mode::Repos | Mode::Arret),
                "upside_down_unaware {} {hz} Hz kept running: {r_unaware:?}",
                drone.nom
            );
            assert!(!r_unaware.motors_after_cut);
            if r_unaware.final_mode == Mode::Arret {
                assert!(r_unaware.stayed_cut_while_on);
                assert!(r_unaware.time_to_cut_ms.unwrap_or(0.0) < 200.0);
            }
        }
    }
}

#[test]
fn blocked_on_ground_is_cut_on_takeoff() {
    for drone in TOUS {
        for &hz in RATES {
            // Case 1: one arm snagged/tangled on the ground while taking off.
            for arm in 0..4 {
                let mut t = FaultTrial::takeoff(
                    drone,
                    PlantFault::BlockedGround { arm: Some(arm) },
                    501 + arm as u64,
                );
                t.duration_us = 2_500_000;
                let r = run_fault(&t, hz).unwrap();
                assert_cut(&format!("blocked_arm({arm})"), drone, hz, &r);
                assert!(
                    r.time_to_cut_ms.unwrap() < 1000.0,
                    "blocked_arm({arm}) {} {hz} Hz too slow: {:?}",
                    drone.nom,
                    r.time_to_cut_ms
                );
            }

            // Case 2: drone pinned flat on the ground while pilot raises throttle and moves stick.
            let mut t = FaultTrial::takeoff(drone, PlantFault::BlockedGround { arm: None }, 510);
            t.duration_us = 2_500_000;
            t.start = tilted_ground(0.25, 0.0);
            t.kernel_angles = Some([0.25, 0.0, 0.0]);
            let r = run_fault(&t, hz).unwrap();
            assert_cut("blocked_pinned_tilted", drone, hz, &r);
            assert!(
                r.time_to_cut_ms.unwrap() < 1000.0,
                "blocked_pinned_tilted {} {hz} Hz too slow: {:?}",
                drone.nom,
                r.time_to_cut_ms
            );
        }
    }
}

#[test]
fn crashes_in_flight_end_safely() {
    for drone in TOUS {
        for &hz in RATES {
            // 1. Fly into a solid wall at x = 1.5 m (within ±16 g IMU range).
            let mut wall = FaultTrial::in_flight(drone, PlantFault::WallAt { x_m: 1.5 }, 601);
            wall.duration_us = 4_000_000;
            wall.program = StickProgram::FlyIntoWall { pitch_rad: 0.45 };
            let rw = run_fault(&wall, hz).unwrap();
            assert_safe_end("crash_wall", drone, hz, &rw);

            // 2. Dive tilted into the ground.
            let mut gcrash = FaultTrial::in_flight(drone, PlantFault::None, 602);
            gcrash.duration_us = 4_000_000;
            gcrash.start = Etat::stationnaire(drone, 1.8, [0.0; 3]);
            gcrash.program = StickProgram::GroundCrash {
                dive_us: 300_000,
                roll_rad: 0.65,
            };
            let rg = run_fault(&gcrash, hz).unwrap();
            assert_safe_end("crash_ground", drone, hz, &rg);

            // 3. Mid-air branch/obstacle collision causing impact (~10 g, < 160 m/s^2) + flip
            // (> 90 deg) after takeoff window has expired (at t = 2.0 s).
            let mut imp = FaultTrial::in_flight(
                drone,
                PlantFault::Impact {
                    at_us: 2_000_000,
                    duration_us: 50_000,
                    dv_world: [-3.5, 1.5, -2.0],
                    domega_body: [26.0, -14.0, 6.0],
                },
                603,
            );
            imp.duration_us = 3_500_000;
            let ri = run_fault(&imp, hz).unwrap();
            assert_safe_end("crash_midair_impact", drone, hz, &ri);

            // 4. Mid-air propeller / motor loss after takeoff window (at t = 2.0 s).
            let mut loss = FaultTrial::in_flight(
                drone,
                PlantFault::MidAirPropLoss {
                    motor: 0,
                    at_us: 2_000_000,
                },
                604,
            );
            loss.duration_us = 3_500_000;
            let rl = run_fault(&loss, hz).unwrap();
            assert_safe_end("crash_midair_prop_loss", drone, hz, &rl);
        }
    }
}

#[test]
fn hard_landings_are_never_cut() {
    for drone in TOUS {
        for &hz in RATES {
            let eq = drone.commande_equilibre();
            for (touch_and_go, low_thr) in
                [(false, eq * 0.60), (true, eq * 0.60), (true, eq * 0.72)]
            {
                for seed in 1..=8 {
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
                    let r = run_fault(&t, hz).unwrap();
                    assert!(
                        r.hardest_landing_m_s < -1.8,
                        "expected hard landing (<-1.8 m/s), got {:.2} m/s",
                        r.hardest_landing_m_s
                    );
                    assert_eq!(
                        r.final_mode,
                        Mode::Pilote,
                        "FALSE CUT on hard landing ({} {hz} Hz seed={seed} tag={touch_and_go} low={low_thr:.2} v={:.2} a={:.1}): {r:?}",
                        drone.nom,
                        r.hardest_landing_m_s,
                        r.max_accel_m_s2
                    );
                    assert!(r.cut_us.is_none());
                }
            }
        }
    }
}

#[test]
fn fast_manoeuvres_and_gusts_are_never_cut() {
    for drone in TOUS {
        for &hz in RATES {
            for seed in 1..=20 {
                // Start half on ground (aggressive takeoff + immediate manoeuvres) and half in air.
                let mut t = if seed % 2 == 0 {
                    FaultTrial::takeoff(drone, PlantFault::None, 800 + seed)
                } else {
                    FaultTrial::in_flight(drone, PlantFault::None, 800 + seed)
                };
                t.duration_us = 5_000_000;
                t.physique.vent = [4.0, -3.0, 0.0];
                t.gusts = Some(Gusts::STRONG.scaled(1.3));
                t.power = Some(Power::severe(0.35));
                t.program = StickProgram::FastManoeuvres { seed: 900 + seed };
                let r = run_fault(&t, hz).unwrap();
                assert_eq!(
                    r.final_mode,
                    Mode::Pilote,
                    "FALSE CUT on fast manoeuvre ({} {hz} Hz seed={seed} tilt={:.1}deg omega={:.1}): {r:?}",
                    drone.nom,
                    r.max_tilt_total_deg,
                    r.max_omega_before_cut
                );
                assert!(r.cut_us.is_none());
            }
        }
    }
}

#[test]
fn slow_takeoff_and_mild_slope_are_never_cut() {
    for drone in TOUS {
        for &hz in RATES {
            for slope in [0.0, 0.15, -0.25] {
                let mut t = FaultTrial::takeoff(drone, PlantFault::None, 950);
                t.start = tilted_ground(slope, 0.0);
                t.kernel_angles = Some([slope, 0.0, 0.0]);
                t.duration_us = 4_000_000;
                t.program = StickProgram::SlowTakeoff {
                    ramp_us: 2_000_000,
                    peak: drone.commande_equilibre() * 1.15,
                };
                let r = run_fault(&t, hz).unwrap();
                assert_eq!(
                    r.final_mode,
                    Mode::Pilote,
                    "FALSE CUT on slow takeoff slope={slope} ({} {hz} Hz): {r:?}",
                    drone.nom
                );
                assert!(r.cut_us.is_none());
            }
        }
    }
}

#[test]
fn slow_takeoff_faults_are_still_cut() {
    for drone in TOUS {
        for &hz in RATES {
            for (name, fault) in [
                ("slow_swap(0,3)", PlantFault::SwappedMotors(0, 3)),
                ("slow_wrong_prop(0)", PlantFault::WrongProp(0)),
                ("slow_board_180", PlantFault::BoardYawDeg(180)),
            ] {
                let mut t = FaultTrial::takeoff(drone, fault, 960);
                t.duration_us = 3_000_000;
                t.program = StickProgram::SlowTakeoff {
                    ramp_us: 1_500_000,
                    peak: drone.commande_equilibre() * 1.4,
                };
                let r = run_fault(&t, hz).unwrap();
                assert_cut(name, drone, hz, &r);
            }
        }
    }
}

#[test]
fn restart_requires_switch_off_then_on_in_simu() {
    for drone in TOUS {
        for &hz in RATES {
            // Held on the ground, so cut. The switch stays on for 1 s (must stay cut), then
            // goes off for 1.5 s and on again: the kernel restarts.
            let mut t = FaultTrial::takeoff(drone, PlantFault::BlockedGround { arm: None }, 970);
            t.start = tilted_ground(0.25, 0.0);
            t.kernel_angles = Some([0.25, 0.0, 0.0]);
            t.duration_us = 4_500_000;
            t.program = StickProgram::RestartCycle {
                disarm_us: 2_000_000,
                rearm_us: 3_500_000,
            };
            let r = run_fault(&t, hz).unwrap();
            assert!(r.cut_us.is_some(), "{} {hz} Hz did not cut", drone.nom);
            assert!(
                r.stayed_cut_while_on,
                "{} {hz} Hz restarted while switch was ON",
                drone.nom
            );
            assert!(
                !r.motors_after_cut,
                "{} {hz} Hz spun motors while stopped",
                drone.nom
            );
            assert!(
                r.restarted_after_cycle,
                "{} {hz} Hz did not restart after OFF->ON cycle: {r:?}",
                drone.nom
            );
        }
    }
}

/// Random campaign of hard landings and aggressive fast manoeuvres with gusts, battery sag,
/// motor curve, vibration and mass/inertia spread: zero false cuts allowed.
#[test]
fn stress_campaign_zero_false_cuts() {
    let flights: u64 = if cfg!(debug_assertions) { 16 } else { 500 };
    for drone in TOUS {
        for &hz in RATES {
            let eq = drone.commande_equilibre();
            let next = std::sync::atomic::AtomicU64::new(0);
            std::thread::scope(|s| {
                let workers: Vec<_> = (0..4)
                    .map(|_| {
                        s.spawn(|| {
                            loop {
                                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                                if i >= flights {
                                    break;
                                }
                                let seed = 10_000 + i * 7919 + u64::from(hz);
                                let mut rng = simu::alea::Alea::new(seed);
                                let power = Power::severe(rng.entre(0.25, 1.0));
                                let mut t = if i.is_multiple_of(2) {
                                    // Random hard landing in wind & gusts (touch-and-go or idle),
                                    // staying inside the ±16 g IMU range so safety logic is tested.
                                    let mut tr = FaultTrial::in_flight(drone, PlantFault::None, seed);
                                    tr.start = Etat::stationnaire(
                                        drone,
                                        rng.entre(0.8, 1.3),
                                        [rng.entre(-0.12, 0.12), rng.entre(-0.12, 0.12), 0.0],
                                    );
                                    tr.duration_us = 3_000_000;
                                    tr.program = StickProgram::HardLanding {
                                        drop_us: rng.entre(300e3, 700e3) as u64,
                                        low_throttle: power
                                            .command_for(eq * rng.entre(0.68, 0.85))
                                            .min(0.95),
                                        catch_z: 0.0,
                                        touch_and_go: i.is_multiple_of(4),
                                    };
                                    tr
                                } else {
                                    // Random fast manoeuvres from ground or air with gusts & battery.
                                    let mut tr = if i % 4 == 1 {
                                        FaultTrial::takeoff(drone, PlantFault::None, seed)
                                    } else {
                                        FaultTrial::in_flight(drone, PlantFault::None, seed)
                                    };
                                    tr.duration_us = 3_500_000;
                                    tr.program = StickProgram::FastManoeuvres { seed: seed ^ 0x55AA };
                                    tr
                                };
                                t.physique.masse *= rng.entre(0.92, 1.08);
                                t.physique.inertie = t.physique.inertie.map(|v| v * rng.entre(0.85, 1.2));
                                t.physique.tau_moteur *= rng.entre(0.7, 1.35);
                                t.physique.facteurs = t.physique.facteurs.map(|_| rng.entre(0.94, 1.0));
                                t.physique.vent = [rng.entre(-4.0, 4.0), rng.entre(-4.0, 4.0), 0.0];
                                t.gusts = Some(Gusts::STRONG.scaled(rng.entre(0.3, 1.3)));
                                t.power = Some(power);
                                let r = run_fault(&t, hz).unwrap();
                                assert!(
                                    r.cut_us.is_none() && r.final_mode == Mode::Pilote,
                                    "FALSE CUT in stress campaign ({} {hz} Hz i={i} seed={seed}): {r:?}",
                                    drone.nom
                                );
                            }
                        })
                    })
                    .collect();
                for w in workers {
                    w.join().unwrap();
                }
            });
            println!(
                "STRESS {:<11} {:>4} Hz | {flights} random hard-landing/fast-manoeuvre flights: 0 false cuts",
                drone.nom, hz
            );
        }
    }
}

#[test]
fn late_takeoff_faults() {
    let drone = TOUS[0];
    for hz in [400, 8000] {
        let landing = Effects {
            landing: true,
            ..Effects::default()
        };
        let brake = Effects {
            slow_brake: true,
            ..Effects::default()
        };
        for arm in 0..4 {
            for (fault, seed, effects, limit) in [
                (PlantFault::ReversedMotor(arm), 202, brake, 1500.),
                (
                    PlantFault::BlockedGround { arm: Some(arm) },
                    501,
                    landing,
                    1000.,
                ),
            ] {
                let mut t = FaultTrial::takeoff(drone, fault, seed + arm as u64);
                t.physique.effects = effects;
                let r = run_fault(&t, hz).unwrap();
                assert_cut("arm", drone, hz, &r);
                assert!(r.time_to_cut_ms.unwrap() < limit, "{r:?}");
            }
        }
        let mut t = FaultTrial::takeoff(drone, PlantFault::AllYawReversed, 250);
        t.physique.effects = landing;
        t.physique.facteurs = [1., 0.97, 1., 0.97];
        let r = run_fault(&t, hz).unwrap();
        assert_cut("yaw", drone, hz, &r);
        assert!(r.time_to_cut_ms.unwrap() < 2200. && r.max_tilt_before_cut_deg < 20.);
    }
}

#[test]
fn prop_loss_followed_by_a_clipped_ground_impact() {
    for hz in [400, 8000] {
        let drone = TOUS[0];
        let loss = PlantFault::MidAirPropLoss {
            motor: 0,
            at_us: 2_000_000,
        };
        let mut t = FaultTrial::in_flight(drone, loss, 604);
        t.duration_us = 3_500_000;
        t.clip_accel = true;
        let r = run_fault(&t, hz).unwrap();
        assert_cut("prop loss", drone, hz, &r);
        assert!(r.zero_output && r.hardest_landing_m_s < -4.);
    }
}

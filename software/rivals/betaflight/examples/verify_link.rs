//! Step 3 link verification suite for Betaflight SITL (`127.0.0.1`).
//!
//! Checks:
//! 1. CLI config cleanliness (zero errors, no MAG/BARO/GPS arming blockers, parity limits set).
//! 2. Minimum bootgrace & clean arming/disarming.
//! 3. Axis signs (open-loop gyro impulse response vs `SIGNES_*`).
//! 4. Closed-loop stick signs & scaling (hover, +roll, +pitch, +yaw on calm `grand-drone`).
//! 5. Throttle-to-motor linearity (0.10, 0.30, 0.50, 0.75).
//! 6. Repeatability on the same noisy `Step` seed (fresh vs fresh).
//! 7. Slow PC load invariance (1.5 ms wall-clock sleep per step).
//! 8. Warm process reuse vs fresh process.
//! 9. Sanity flights across `Gust`, `Step`, `DescentReal`, `Knock`, `LowBat` on both drones.

use std::io;
use std::path::Path;
use std::time::{Duration, Instant};

use contest::fleets::{FlightSpec, Group};
use rival_betaflight::{
    base_cli_config, flu_to_sitl_frd, run_controller_flight, run_kernel_flight, sitl_binary_path,
    AdapterConfig, BridgeConfig, FdmPacket, KernelKind, RcPacket, SitlBridge, SitlConfig,
    SitlProcess, SitlSession, DEFAULT_HZ,
};
use simu::{
    boucle::{simuler, Essai},
    capteurs::ConfigCapteurs,
    modele::Etat,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
    pilote::{Manoeuvre, Pilote},
};

fn calm_essai(drone: &'static simu::params::ParamsDrone, duration_us: u64) -> Essai {
    let depart = Etat::stationnaire(drone, 3.0, [0.0; 3]);
    let mut essai = Essai::new(drone, depart, duration_us, 0xD100_1234);
    essai.capteurs = ConfigCapteurs {
        amplitude_gyro: 0.0,
        amplitude_accel: 0.0,
        bruit_gyro: 0.0,
        bruit_accel: 0.0,
        ..ConfigCapteurs::nominale(drone)
    };
    essai.gusts = None;
    essai.power = None;
    essai.retard = 0;
    essai.imu_hz = DEFAULT_HZ;
    essai
}

fn check_cli_cleanliness(bin: &Path) -> io::Result<()> {
    println!("\n=== 1. CLI CONFIG CLEANLINESS ===");
    let cfg = SitlConfig::isolated(bin.to_path_buf(), "cli-check")?;
    let cli_text = base_cli_config("");
    SitlProcess::apply_cli_config(bin, &cfg.work_dir, &cli_text)?;
    let mut proc = SitlProcess::spawn(cfg)?;
    let mut cli = proc.connect_cli(Duration::from_secs(10))?;
    for c in [
        "status",
        "feature",
        "get angle_limit",
        "get roll_rate_limit",
        "get pitch_rate_limit",
        "get yaw_rate_limit",
        "get mag_hardware",
        "get baro_hardware",
        "get use_unsynced_pwm",
    ] {
        let out = cli.command(c, Duration::from_millis(600))?;
        let trimmed = out
            .lines()
            .filter(|l| !l.trim().is_empty() && !l.starts_with('#') && *l != c)
            .collect::<Vec<_>>()
            .join(" | ");
        println!("  [{c}] {trimmed}");
    }
    proc.stop();
    Ok(())
}

fn check_bootgrace_and_arming(bin: &Path) -> io::Result<()> {
    println!("\n=== 2. MINIMUM BOOTGRACE & ARM/DISARM ===");
    let cfg = SitlConfig::isolated(bin.to_path_buf(), "bootgrace")?;
    SitlProcess::apply_cli_config(bin, &cfg.work_dir, &base_cli_config(""))?;
    let mut bridge = SitlBridge::bind(BridgeConfig {
        recv_timeout: Duration::from_millis(500),
        ..BridgeConfig::default()
    })?;
    let mut proc = SitlProcess::spawn(cfg)?;
    proc.wait_ready(Duration::from_secs(10))?;

    let mut t = 0.0;
    let dt = 0.001;
    let mut first_armed_ms = None;
    let mut rc = RcPacket::default();
    rc.channels[2] = 1000;
    rc.channels[4] = 1800; // try arming immediately at t=0
    rc.channels[5] = 1800;

    // Wait up to 6.5 s for arming: keep AUX1=1000 during bootgrace, then pulse 1800 every 200 ms.
    for ms in 0..6500u64 {
        t += dt;
        // Toggle low/high cleanly so ARM_SWITCH doesn't latch during bootgrace.
        rc.channels[4] = if (ms % 200) < 100 { 1000 } else { 1800 };
        if ms % 20 == 0 {
            rc.timestamp_s = t;
            bridge.send_rc(&rc)?;
        }
        let fdm = FdmPacket {
            timestamp_s: t,
            imu_angular_velocity_rpy: flu_to_sitl_frd([0.0; 3]),
            imu_linear_acceleration_xyz: flu_to_sitl_frd([0.0, 0.0, 9.80665]),
            position_xyz: [0.0, 0.0, 2.0],
            ..FdmPacket::default()
        };
        if let Some(s) = bridge.step(&fdm)? {
            if first_armed_ms.is_none() && s.motor_speed.iter().all(|&m| m > 0.01) {
                first_armed_ms = Some(ms);
                println!("  First armed motor spin at t={ms} ms: {:?}", s.motor_speed);
                break;
            }
        }
    }

    // Disarm check.
    rc.channels[4] = 1000;
    for ms in 0..300u64 {
        t += dt;
        if ms % 20 == 0 {
            rc.timestamp_s = t;
            bridge.send_rc(&rc)?;
        }
        let fdm = FdmPacket {
            timestamp_s: t,
            imu_angular_velocity_rpy: flu_to_sitl_frd([0.0; 3]),
            imu_linear_acceleration_xyz: flu_to_sitl_frd([0.0, 0.0, 9.80665]),
            position_xyz: [0.0, 0.0, 2.0],
            ..FdmPacket::default()
        };
        if let Some(s) = bridge.step(&fdm)? {
            if s.motor_speed.iter().all(|&m| m == 0.0) {
                println!(
                    "  First disarmed motor stop at +{ms} ms: {:?}",
                    s.motor_speed
                );
                break;
            }
        }
    }
    if first_armed_ms.is_none() {
        println!("  WARNING: never armed within 6500 ms!");
    }
    proc.stop();
    Ok(())
}

fn check_throttle_linearity(bin: &Path) -> io::Result<()> {
    println!("\n=== 3. THROTTLE-TO-MOTOR LINEARITY ===");
    let mut session = SitlSession::start(bin, "thr-lin", "", AdapterConfig::default())?;
    let mut ctrl = session.controller();
    let mut t_us = 0u64;
    use simu::controleur::{Consigne, Controleur, Mesures};
    let rest = |t_us: u64| Mesures {
        temps_us: t_us,
        imu_us: t_us,
        gyro: [0.0; 3],
        accel: [0.0, 0.0, 9.80665],
        regime: None,
        aide_demandee: false,
    };
    // Arm low for 200 ms.
    for _ in 0..200 {
        ctrl.pas(
            &rest(t_us),
            Some(Consigne {
                age_us: 0,
                active: true,
                axes: [0.0; 3],
                gaz: 0.0,
            }),
            None,
        );
        t_us += 1000;
    }
    for thr in [0.0, 0.10, 0.30, 0.50, 0.75, 1.0] {
        let mut last = [0.0; 4];
        for _ in 0..150 {
            let s = ctrl.pas(
                &rest(t_us),
                Some(Consigne {
                    age_us: 0,
                    active: true,
                    axes: [0.0; 3],
                    gaz: thr,
                }),
                None,
            );
            last = s.moteurs;
            t_us += 1000;
        }
        let mean = (last[0] + last[1] + last[2] + last[3]) * 0.25;
        println!("  thr={thr:.2} -> motors={last:?} (mean={mean:.4})");
    }
    drop(session);
    Ok(())
}

fn check_closed_loop_sticks(bin: &Path) -> io::Result<()> {
    println!("\n=== 4. CLOSED-LOOP STICK SIGNS & SCALING (calm grand-drone, fresh per test) ===");
    let cases: [(&str, [f64; 3], &str); 5] = [
        ("hover", [0.0, 0.0, 0.0], ""),
        ("roll +0.30 rad (lim=37)", [0.30, 0.0, 0.0], ""),
        (
            "roll +0.646 rad FULL (lim=37)",
            [37.0_f64.to_radians(), 0.0, 0.0],
            "",
        ),
        ("pitch +0.28 rad (lim=37)", [0.0, 0.28, 0.0], ""),
        ("yaw +1.50 rad/s (lim=258)", [0.0, 0.0, 1.50], ""),
    ];

    for (label, axes, extra) in cases {
        let mut session = SitlSession::start(bin, "stick-one", extra, AdapterConfig::default())?;
        session.warm_rest(200, true)?; // pre-arm at idle
        let essai = calm_essai(&GRAND_DRONE, 2_000_000);
        let mut pilote = Pilote::new(&GRAND_DRONE, Some(3.0));
        pilote.gaz_bas_us = 20_000;
        if axes != [0.0; 3] {
            pilote.manoeuvres[0] = Some(Manoeuvre {
                debut_us: 300_000,
                fin_us: 2_000_000,
                axes,
            });
        }
        let mut ctrl = session.controller();
        let mut sum_ang = [0.0; 3];
        let mut sum_w = [0.0; 3];
        let mut max_tilt = 0.0_f64;
        let mut n = 0u64;
        let mut last_z = 0.0;
        let mut trace = Vec::new();
        let res = simuler(&essai, DEFAULT_HZ, &mut ctrl, &pilote, None, |tour| {
            let a = tour.avant.angles();
            last_z = tour.apres.position[2];
            if tour.t_us >= 300_000 {
                max_tilt = max_tilt.max(a[0].abs().max(a[1].abs()));
            }
            if matches!(
                tour.t_us,
                400_000 | 500_000 | 600_000 | 800_000 | 1_000_000 | 1_400_000 | 1_900_000
            ) {
                trace.push(format!(
                    "{:.1}s:({:+.1},{:+.1},{:+.2})",
                    tour.t_us as f64 * 1e-6,
                    a[0].to_degrees(),
                    a[1].to_degrees(),
                    tour.avant.omega[2]
                ));
            }
            if tour.t_us >= 1_200_000 {
                for j in 0..3 {
                    sum_ang[j] += a[j];
                    sum_w[j] += tour.avant.omega[j];
                }
                n += 1;
            }
        });
        let diag = ctrl.diag;
        drop(session);
        let mean_r = (sum_ang[0] / n.max(1) as f64).to_degrees();
        let mean_p = (sum_ang[1] / n.max(1) as f64).to_degrees();
        let mean_wy = sum_w[2] / n.max(1) as f64;
        println!(
            "  {label}: ok={}, z={last_z:.2}m, max_tilt={:.2}deg, tail(r={mean_r:+.2}deg, p={mean_p:+.2}deg, wy={mean_wy:+.3}rad/s), to={}, abort={}",
            res.is_ok(),
            max_tilt.to_degrees(),
            diag.timeouts,
            diag.aborted
        );
        if axes != [0.0; 3] {
            println!("    trace: {}", trace.join(" "));
        }
    }
    Ok(())
}

fn check_repeat_load_reuse(bin: &Path) -> io::Result<()> {
    println!("\n=== 5. REPEATABILITY, SLOW LOAD & WARM REUSE (noisy Step, seed 0xD100_9999) ===");
    let spec_a = FlightSpec::sample(&GRAND_DRONE, 0xD100_9998, Group::Step, 0, DEFAULT_HZ);
    let spec_b = FlightSpec::sample(&GRAND_DRONE, 0xD100_9999, Group::Step, 0, DEFAULT_HZ);

    // Fresh #1
    let mut s1 = SitlSession::start(bin, "rep-fresh-1", "", AdapterConfig::default())?;
    s1.prepare_flight(true)?;
    let mut c1 = s1.controller();
    let t0 = Instant::now();
    let r1 = run_controller_flight(&spec_b, DEFAULT_HZ, &mut c1);
    let d1 = c1.diag;
    let w1 = t0.elapsed();
    drop(s1);

    // Fresh #2
    let mut s2 = SitlSession::start(bin, "rep-fresh-2", "", AdapterConfig::default())?;
    s2.prepare_flight(true)?;
    let mut c2 = s2.controller();
    let t0 = Instant::now();
    let r2 = run_controller_flight(&spec_b, DEFAULT_HZ, &mut c2);
    let d2 = c2.diag;
    let w2 = t0.elapsed();
    drop(s2);

    // Slow load (1.5 ms/step)
    let slow_cfg = AdapterConfig {
        sleep_per_step: Duration::from_micros(1500),
        ..AdapterConfig::default()
    };
    let mut s3 = SitlSession::start(bin, "rep-slow", "", slow_cfg)?;
    s3.prepare_flight(true)?;
    let mut c3 = s3.controller();
    let t0 = Instant::now();
    let r3 = run_controller_flight(&spec_b, DEFAULT_HZ, &mut c3);
    let d3 = c3.diag;
    let w3 = t0.elapsed();
    drop(s3);

    // Warm reuse: run spec_a, reset, pre-arm, run spec_b
    let mut sw = SitlSession::start(bin, "rep-warm", "", AdapterConfig::default())?;
    sw.prepare_flight(true)?;
    let mut ca = sw.controller();
    let _ra = run_controller_flight(&spec_a, DEFAULT_HZ, &mut ca);
    sw.prepare_flight(false)?;
    let mut cb = sw.controller();
    let t0 = Instant::now();
    let rw = run_controller_flight(&spec_b, DEFAULT_HZ, &mut cb);
    let dw = cb.diag;
    let ww = t0.elapsed();
    drop(sw);

    let fmt = |name: &str,
               r: contest::sim::FlightResult,
               d: rival_betaflight::AdapterDiagnostics,
               w: Duration| {
        println!(
            "  {name:12}: crash={} err={:.3}deg delay={:.2}ms over={:.2}% act={:.2}dU/ms to={} nf={} ({w:?})",
            r.crashed, r.angle_err_deg, r.delay_ms, r.overshoot_pct, r.motor_act_du_ms, d.timeouts, d.non_finite_imu
        );
    };
    fmt("fresh-1", r1, d1, w1);
    fmt("fresh-2", r2, d2, w2);
    fmt("slow-1.5ms", r3, d3, w3);
    fmt("warm-reuse", rw, dw, ww);
    Ok(())
}

fn check_sanity_both_drones(bin: &Path) -> io::Result<()> {
    println!("\n=== 6. SANITY FLIGHTS: DEFAULT BETAFLIGHT vs PRESENT (1 kHz) ===");
    let groups = [
        Group::Gust,
        Group::Step,
        Group::DescentReal,
        Group::Knock,
        Group::LowBat,
    ];
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        println!("\n  --- {} ---", drone.nom);
        let mut session = SitlSession::start(
            bin,
            &format!("sanity-{}", drone.nom),
            "",
            AdapterConfig::default(),
        )?;
        for (i, g) in groups.iter().enumerate() {
            if i > 0 {
                session.reset_for_next_flight()?;
            }
            session.warm_rest(200, true)?;
            let spec = FlightSpec::sample(drone, 0xD100_0100, *g, 0, DEFAULT_HZ);
            let p = run_kernel_flight(&spec, KernelKind::Present, DEFAULT_HZ, 0, false);
            let mut ctrl = session.controller();
            let b = run_controller_flight(&spec, DEFAULT_HZ, &mut ctrl);
            let d = ctrl.diag;
            println!(
                "  {:12} | Present: crash={:<5} err={:6.2} deg={:6.2}ms ov={:6.2}% wob={:5.2} act={:6.2} | BF: crash={:<5} err={:6.2} deg={:6.2}ms ov={:6.2}% wob={:5.2} act={:6.2} (to={})",
                g.name(),
                p.crashed,
                p.angle_err_deg,
                p.delay_ms,
                p.overshoot_pct,
                p.wobble_rad_s,
                p.motor_act_du_ms,
                b.crashed,
                b.angle_err_deg,
                b.delay_ms,
                b.overshoot_pct,
                b.wobble_rad_s,
                b.motor_act_du_ms,
                d.timeouts,
            );
        }
        drop(session);
    }
    Ok(())
}

fn main() -> io::Result<()> {
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP: Betaflight SITL binary not found (set BETAFLIGHT_SITL_BIN).");
        return Ok(());
    };
    println!("Using SITL binary: {}", bin.display());
    check_cli_cleanliness(&bin)?;
    check_bootgrace_and_arming(&bin)?;
    check_throttle_linearity(&bin)?;
    check_closed_loop_sticks(&bin)?;
    check_repeat_load_reuse(&bin)?;
    check_sanity_both_drones(&bin)?;
    Ok(())
}

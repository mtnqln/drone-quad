//! Automated Step 3 integration tests verifying the external Betaflight SITL link.
//!
//! Skips cleanly with a visible message when the SITL binary is not installed.

use std::sync::Mutex;
use std::time::Duration;

static SITL_LOCK: Mutex<()> = Mutex::new(());

fn lock_sitl() -> std::sync::MutexGuard<'static, ()> {
    SITL_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

use contest::fleets::{FlightSpec, Group};
use rival_betaflight::{
    base_cli_config, run_controller_flight, sitl_binary_path, AdapterConfig, SitlConfig,
    SitlProcess, SitlSession, DEFAULT_HZ,
};
use simu::{
    boucle::{simuler, Essai},
    capteurs::ConfigCapteurs,
    modele::Etat,
    params_generes::GRAND_DRONE,
    pilote::{Manoeuvre, Pilote},
};

fn calm_essai(duration_us: u64) -> Essai {
    let depart = Etat::stationnaire(&GRAND_DRONE, 3.0, [0.0; 3]);
    let mut essai = Essai::new(&GRAND_DRONE, depart, duration_us, 0xD100_1234);
    essai.capteurs = ConfigCapteurs {
        amplitude_gyro: 0.0,
        amplitude_accel: 0.0,
        bruit_gyro: 0.0,
        bruit_accel: 0.0,
        ..ConfigCapteurs::nominale(&GRAND_DRONE)
    };
    essai.gusts = None;
    essai.power = None;
    essai.retard = 0;
    essai.imu_hz = DEFAULT_HZ;
    essai
}

#[test]
fn cli_base_config_has_no_errors_and_matches_limits() {
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP cli_base_config_has_no_errors_and_matches_limits: SITL binary not found.");
        return;
    };
    let _guard = lock_sitl();
    let cfg = SitlConfig::isolated(bin.clone(), "t-cli").expect("isolated dir");
    SitlProcess::apply_cli_config(&bin, &cfg.work_dir, &base_cli_config("")).expect("apply cli");
    let mut proc = SitlProcess::spawn(cfg).expect("spawn");
    let mut cli = proc.connect_cli(Duration::from_secs(10)).expect("cli");
    for (cmd, expected) in [
        ("get angle_limit", "angle_limit = 37"),
        ("get roll_rc_rate", "roll_rc_rate = 23"),
        ("get roll_srate", "roll_srate = 23"),
        ("get roll_rate_limit", "roll_rate_limit = 1998"),
        ("get pitch_rc_rate", "pitch_rc_rate = 23"),
        ("get pitch_srate", "pitch_srate = 23"),
        ("get pitch_rate_limit", "pitch_rate_limit = 1998"),
        ("get yaw_rc_rate", "yaw_rc_rate = 26"),
        ("get yaw_srate", "yaw_srate = 26"),
        ("get yaw_rate_limit", "yaw_rate_limit = 1998"),
        ("get mag_hardware", "mag_hardware = NONE"),
        ("get baro_hardware", "baro_hardware = NONE"),
        ("get use_unsynced_pwm", "use_unsynced_pwm = ON"),
    ] {
        let out = cli.command(cmd, Duration::from_millis(600)).expect(cmd);
        assert!(
            out.contains(expected),
            "command `{cmd}` did not contain `{expected}`; got: {out}"
        );
    }
    proc.stop();
}

#[test]
fn closed_loop_angle_and_yaw_stick_signs_and_scaling() {
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP closed_loop_angle_and_yaw_stick_signs_and_scaling: SITL binary not found.");
        return;
    };
    let _guard = lock_sitl();
    let mut session =
        SitlSession::start(&bin, "t-sticks", "", AdapterConfig::default()).expect("session");

    let run_step = |session: &mut SitlSession, first: bool, axes: [f64; 3]| {
        session.prepare_flight(first).expect("prepare");
        let essai = calm_essai(1_800_000);
        let mut pilote = Pilote::new(&GRAND_DRONE, Some(3.0));
        pilote.gaz_bas_us = 20_000;
        if axes != [0.0; 3] {
            pilote.manoeuvres[0] = Some(Manoeuvre {
                debut_us: 300_000,
                fin_us: 1_800_000,
                axes,
            });
        }
        let mut ctrl = session.controller();
        let mut sum_ang = [0.0; 3];
        let mut sum_w = [0.0; 3];
        let mut max_tilt = 0.0_f64;
        let mut n = 0u64;
        simuler(&essai, DEFAULT_HZ, &mut ctrl, &pilote, None, |tour| {
            let a = tour.avant.angles();
            if tour.t_us >= 300_000 {
                max_tilt = max_tilt.max(a[0].abs().max(a[1].abs()));
            }
            if tour.t_us >= 1_000_000 {
                for j in 0..3 {
                    sum_ang[j] += a[j];
                    sum_w[j] += tour.avant.omega[j];
                }
                n += 1;
            }
        })
        .expect("simuler");
        assert!(!ctrl.diag.aborted, "SITL bridge aborted");
        (
            sum_ang.map(|x| (x / n as f64).to_degrees()),
            sum_w.map(|x| x / n as f64),
            max_tilt.to_degrees(),
        )
    };

    let (_, _, hover_tilt) = run_step(&mut session, true, [0.0, 0.0, 0.0]);
    assert!(
        hover_tilt < 1.0,
        "hover max_tilt expected < 1.0 deg, got {hover_tilt:.2} deg"
    );

    let (ang_r, _, _) = run_step(&mut session, false, [0.30, 0.0, 0.0]);
    assert!(
        (14.0..=24.0).contains(&ang_r[0]),
        "roll step expected +14..+24 deg, got {:.2} deg",
        ang_r[0]
    );

    let (ang_p, _, _) = run_step(&mut session, false, [0.0, 0.28, 0.0]);
    assert!(
        (13.0..=23.0).contains(&ang_p[1]),
        "pitch step expected +13..+23 deg, got {:.2} deg",
        ang_p[1]
    );

    let (_, w_y, _) = run_step(&mut session, false, [0.0, 0.0, 1.50]);
    assert!(
        (1.2..=1.9).contains(&w_y[2]),
        "yaw step expected +1.2..+1.9 rad/s, got {:.3} rad/s",
        w_y[2]
    );

    drop(session);
}

#[test]
fn noisy_step_flight_repeatability() {
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP noisy_step_flight_repeatability: SITL binary not found.");
        return;
    };
    let _guard = lock_sitl();
    let spec = FlightSpec::sample(&GRAND_DRONE, 0xD100_9999, Group::Step, 0, DEFAULT_HZ);
    let mut s1 = SitlSession::start(&bin, "t-rep1", "", AdapterConfig::default()).expect("s1");
    s1.prepare_flight(true).expect("prep1");
    let mut c1 = s1.controller();
    let r1 = run_controller_flight(&spec, DEFAULT_HZ, &mut c1);
    drop(s1);

    let mut s2 = SitlSession::start(&bin, "t-rep2", "", AdapterConfig::default()).expect("s2");
    s2.prepare_flight(true).expect("prep2");
    let mut c2 = s2.controller();
    let r2 = run_controller_flight(&spec, DEFAULT_HZ, &mut c2);
    drop(s2);

    assert_eq!(r1.crashed, r2.crashed, "crash flag differed across repeats");
    let rel = (r1.angle_err_deg - r2.angle_err_deg).abs() / r1.angle_err_deg.max(1e-6);
    assert!(
        rel <= 0.05,
        "angle_err repeatability exceeded 5%: {:.3} vs {:.3} deg ({:.2}%)",
        r1.angle_err_deg,
        r2.angle_err_deg,
        rel * 100.0
    );
}

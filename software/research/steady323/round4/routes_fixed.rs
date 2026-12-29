use super::*;

#[test]
fn round4_fixed_paths_reject_held_samples_and_keep_invalid_stop() {
    for hz in [1000, 2000] {
        let cfg = Settings {
            hz,
            ..Settings::default()
        };
        let mut sync = Kernel::new(&cfg);
        let (mut fast, mut slow) = Kernel::split(&cfg);
        let dt = 1_000_000 / u64::from(hz);
        let mut latest = 0;
        for i in 1..=4 * u64::from(hz) {
            let time = i * dt;
            // Each fresh sample carries the positive excursion only. At the
            // other times the held sample must not buy additional evidence.
            if i % 2 == 1 {
                latest = time;
            }
            let sample = Sample {
                time_us: time,
                imu_us: time,
                gyro: [
                    if i > 5 {
                        -90 + (i % 3) as i16
                    } else {
                        i as i16 % 2
                    },
                    0,
                    0,
                ],
                accel: [0, 0, if i <= 2 { 1962 } else { 2200 }],
                gyro_valid: true,
                accel_valid: true,
                battery_mv: None,
            };
            let command = Some(Command {
                age_us: 0,
                enabled: true,
                axes: [-25, 0, 0],
                throttle: if i == 1 { 0 } else { 900 },
            });
            if i == 200 {
                sync.pid.round4_seed();
                fast.round4_seed();
            }
            let mut plan = Setpoint::default();
            let out = sync.run(&sample, latest, command, &mut plan);
            let (_, job) = fast.fast(&sample, latest, command);
            let decision = slow.slow(job).unwrap();
            assert_eq!(decision.output().mode, out.mode);
            assert!(!fast.publish(decision));
            assert_eq!(out.mode, Mode::Pilot);
            assert!(
                sync.pid.round4_effort() <= 0.008001,
                "synchronous held acceleration granted authority"
            );
            assert!(
                fast.round4_effort() <= 0.008001,
                "split held acceleration granted authority"
            );
        }
        let time = (4 * u64::from(hz) + 1) * dt;
        let invalid = Sample {
            time_us: time,
            imu_us: time,
            gyro: [0; 3],
            accel: [0; 3],
            gyro_valid: false,
            accel_valid: false,
            battery_mv: None,
        };
        let out = sync.step(&invalid, None);
        let (motors, job) = fast.fast(&invalid, time, None);
        assert_eq!((out.mode, out.motors, motors), (Mode::Stop, [0; 4], [0; 4]));
        assert!(fast.publish(slow.slow(job).unwrap()));
    }
}

#[test]
fn round4_fixed_radio_loss_with_stored_trim() {
    for hz in [1000, 2000] {
        for soft_descent in [false, true] {
            fixed_descent(hz, soft_descent);
        }
    }
}

fn fixed_descent(hz: u32, soft_descent: bool) {
    let cfg = Settings {
        hz,
        descent: 520,
        soft_descent,
        ..Settings::default()
    };
    let mut sync = Kernel::new(&cfg);
    let (mut fast, mut slow) = Kernel::split(&cfg);
    let mut i = 0;
    let mut angle = 0;
    let dt = 1_000_000 / u64::from(hz);
    let mut tick = |sync: &mut Kernel,
                    fast: &mut Fast,
                    slow: &mut Slow,
                    z: f32,
                    rate: f32,
                    request: Option<(bool, u16, i16)>| {
        i += 1;
        let time = i * dt;
        let sample = Sample {
            time_us: time,
            imu_us: time,
            gyro: [(1024. * rate).round() as i16, (i % 3) as i16 - 1, 0],
            accel: [0, 0, (200. * z).round() as i16],
            gyro_valid: true,
            accel_valid: true,
            battery_mv: Some(if i == 1 {
                12_200
            } else {
                9_200 + (i % 7) as u16
            }),
        };
        let request = request.map(|(enabled, throttle, roll)| Command {
            age_us: 0,
            enabled,
            throttle,
            axes: [roll, 0, 0],
        });
        let out = sync.step(&sample, request);
        let (motors, job) = fast.fast(&sample, time, request);
        let decision = slow.slow(job).unwrap();
        assert_eq!(decision.output().mode, out.mode);
        let motors = if fast.publish(decision) {
            [0; 4]
        } else {
            motors
        };
        (out, motors)
    };
    let (armed, _) = tick(
        &mut sync,
        &mut fast,
        &mut slow,
        9.81,
        0.,
        Some((true, 0, 0)),
    );
    assert_eq!(armed.mode, Mode::Pilot);
    for _ in 0..10 * hz {
        let (out, _) = tick(
            &mut sync,
            &mut fast,
            &mut slow,
            9.81,
            0.,
            Some((true, 1800, 0)),
        );
        assert_eq!(out.mode, Mode::Pilot);
        angle = out.angles_urad.unwrap()[0];
    }
    sync.pid.round4_seed();
    fast.round4_seed();
    for j in 0..hz * 9 / 20 {
        let phase = (j as f32 / hz as f32).min(0.3);
        let request = Some((
            true,
            (640. + 1000. * phase) as u16,
            (angle / 1000) as i16 - 50,
        ));
        let (out, _) = tick(
            &mut sync,
            &mut fast,
            &mut slow,
            10.15 + 6. * phase,
            -0.07 - 0.15 * phase,
            request,
        );
        assert_eq!(out.mode, Mode::Pilot);
        assert_eq!(out.level, Level::Limited);
        angle = out.angles_urad.unwrap()[0];
    }
    assert!(
        sync.pid.round4_effort() > 0.009,
        "synchronous path had no stored trim"
    );
    assert!(
        fast.round4_effort() > 0.009,
        "split path had no stored trim"
    );
    for j in 0..hz / 10 {
        let (out, motors) = tick(&mut sync, &mut fast, &mut slow, 11., -0.075, None);
        assert_eq!(out.mode, Mode::Descent);
        assert!(out.motors.iter().chain(&motors).all(|m| *m > 300));
        if j >= hz * 35 / 1000 {
            assert!(
                sync.pid.round4_effort() <= 0.008001,
                "synchronous path retained trim"
            );
            assert!(fast.round4_effort() <= 0.008001, "split path retained trim");
        }
    }
    let (out, _) = tick(
        &mut sync,
        &mut fast,
        &mut slow,
        9.81,
        0.,
        Some((true, 900, 0)),
    );
    assert_eq!(out.mode, Mode::Pilot);
    assert!(sync.pid.round4_effort() <= 0.008001);
    let mut cut = false;
    for _ in 0..11 * hz {
        let (out, motors) = tick(&mut sync, &mut fast, &mut slow, 9.81, 0., None);
        if out.mode == Mode::Cut {
            assert_eq!(out.motors, [0; 4]);
            assert_eq!(motors, [0; 4]);
            cut = true;
            break;
        }
    }
    assert!(cut);
    let (out, motors) = tick(
        &mut sync,
        &mut fast,
        &mut slow,
        9.81,
        0.,
        Some((false, 0, 0)),
    );
    assert_eq!(out.mode, Mode::Idle);
    assert_eq!(motors, [0; 4]);
    assert_eq!(sync.pid.round4_effort(), 0.);
    assert_eq!(fast.round4_effort(), 0.);
}

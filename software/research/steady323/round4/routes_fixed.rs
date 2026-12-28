use super::*;

#[test]
fn round4_fixed_paths_reject_held_samples_and_keep_invalid_stop() {
    for hz in [1000, 2000] {
        let cfg = Settings { hz, ..Settings::default() };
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
                time_us: time, imu_us: time,
                gyro: [if i > 5 { -90 + (i % 3) as i16 } else { i as i16 % 2 }, 0, 0],
                accel: [0, 0, if i <= 2 { 1962 } else { 2200 }],
                gyro_valid: true, accel_valid: true, battery_mv: None,
            };
            let command = Some(Command {
                age_us: 0, enabled: true, axes: [-25, 0, 0],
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
            assert!(sync.pid.round4_effort() <= 0.008001, "synchronous held acceleration granted authority");
            assert!(fast.round4_effort() <= 0.008001, "split held acceleration granted authority");
        }
        let time = (4 * u64::from(hz) + 1) * dt;
        let invalid = Sample {
            time_us: time, imu_us: time, gyro: [0; 3], accel: [0; 3],
            gyro_valid: false, accel_valid: false, battery_mv: None,
        };
        let out = sync.step(&invalid, None);
        let (motors, job) = fast.fast(&invalid, time, None);
        assert_eq!((out.mode, out.motors, motors), (Mode::Stop, [0; 4], [0; 4]));
        assert!(fast.publish(slow.slow(job).unwrap()));
    }
}

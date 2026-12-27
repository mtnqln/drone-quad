//! Synthetic 400 Hz samples, gyro in 1/1024 rad/s, acceleration in 1/200 m/s².
use fixed::{Command, Kernel, Mode, Sample, Settings};

fn kernel() -> Kernel {
    Kernel::new(&Settings {
        hz: 400,
        ..Settings::default()
    })
}

fn sample(i: u64, gyro: [i16; 3], accel: [i16; 3]) -> Sample {
    Sample {
        time_us: i * 2500,
        imu_us: i * 2500,
        gyro,
        accel,
        gyro_valid: true,
        accel_valid: true,
        battery_mv: None,
    }
}

#[test]
fn bank_projects_body_rotation_onto_pitch_with_the_correct_sign() {
    // Turn the disarmed frame by hand. Zero acceleration isolates gyro
    // integration. Let the filter settle before a single transverse pulse.
    let pitch = |roll_rate, pulse| {
        let mut k = kernel();
        for i in 0..140 {
            let roll = if i < 80 { roll_rate } else { 0 };
            k.step(&sample(i, [roll, 0, 0], [0; 3]), None);
        }
        let out = k.step(&sample(140, pulse, [0; 3]), None);
        assert_eq!(out.mode, Mode::Idle);
        out.angles_urad.unwrap()
    };
    let q = [0, i16::MAX, 0];
    let w = [0, 0, i16::MAX];
    let level = f64::from(pitch(0, q)[1]);
    // Around ±45° and beyond ±90°, a pitch pulse projects by cos(bank)
    // and a yaw pulse by -sin(bank). Allow rounding of two µrad readings.
    // Over 0.2 s, 8042 and 8043 counts straddle a quarter turn.
    for rate in [
        -12000, -8043, -8042, -4020, -1, 0, 1, 4020, 8042, 8043, 12000,
    ] {
        let bank = f64::from(pitch(rate, [0; 3])[0]) * 1e-6;
        for (pulse, projection) in [(q, bank.cos()), (w, -bank.sin())] {
            let error = f64::from(pitch(rate, pulse)[1]) - level * projection;
            assert!(error.abs() < 1.1, "bank {bank}, error {error} µrad");
        }
    }
}

#[test]
fn stationary_pitch_matches_gravity_in_both_directions() {
    for x in [-400, 400] {
        let mut k = kernel();
        let mut out = None;
        for i in 0..1600 {
            out = k.step(&sample(i, [0; 3], [x, 0, 1921]), None).angles_urad;
        }
        // After eight rest time constants, well within one accelerometer count.
        let expected = (-f64::from(x)).atan2(1921.);
        let pitch = f64::from(out.unwrap()[1]) * 1e-6;
        assert!((pitch - expected).abs() < 0.0005, "{pitch} vs {expected}");
    }
}

fn flying(k: &mut Kernel, m: Sample) -> [i32; 3] {
    let radio = Command {
        enabled: true,
        throttle: if m.time_us == 0 { 0 } else { 500 },
        axes: [0; 3],
        age_us: 0,
    };
    let out = k.step(&m, Some(radio));
    assert_eq!(out.mode, Mode::Pilot);
    out.angles_urad.unwrap()
}

#[test]
fn lateral_shock_saturates_without_reversing_pitch() {
    let pitch = |x| {
        let mut k = kernel();
        for i in 0..400 {
            flying(&mut k, sample(i, [0, 0, (i % 2) as i16], [0, 0, 1962]));
        }
        flying(&mut k, sample(400, [0; 3], [x, 0, 1962]))[1]
    };
    // 128 m/s² is outside the positive Q24 range, still below the IMU rail.
    for sign in [-1, 1] {
        let edge = pitch(sign * 25599);
        assert!(edge * i32::from(sign) < 0);
        assert!(pitch(sign * 25598).abs() <= edge.abs());
        assert_eq!(pitch(sign * 25600), edge);
        assert_eq!(pitch(sign * 25601), edge);
    }
}

#[test]
fn remembered_drag_keeps_roll_within_half_a_stick_count() {
    use controle::{guard::Request, Mesures, Profil, Vol};
    let mut k = kernel();
    let mut reference = Vol::<400>::initialiser(Profil {
        angles: [0.; 3],
        drag: 0.2,
        frequence: 120.,
        gaz_descente: 0.22,
        bande: None,
    })
    .unwrap();
    // Three 8 s banking cycles, level for the 200 s drag memory, then
    // bank again. Synthetic drag/mass 0.07/s is below both initial guesses.
    let mut roll = 0_f64;
    let mut drag = 0_f64;
    for i in 0..240 * 400 {
        let rate = if (24 * 400..224 * 400).contains(&i) {
            0
        } else {
            match i % 3200 {
                0..400 | 2800.. => 320,
                1200..2000 => -320,
                _ => 0,
            }
        };
        roll += f64::from(rate) / 1024. / 400.;
        drag += 0.07 * (9.81 * roll.sin() - drag) / 400.;
        let yaw = if i % 2 == 0 { 1 } else { -1 };
        let m = sample(i, [rate, 0, yaw], [0, (drag * 200.).round() as i16, 1962]);
        let measured = f64::from(flying(&mut k, m)[0]) * 1e-6;
        let out = reference.pas(
            Mesures {
                temps_us: m.time_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|g| f32::from(g) / 1024.),
                accel: m.accel.map(|a| f32::from(a) / 200.),
                rpm: None,
                aide_demandee: false,
            },
            Some(Request {
                age_us: 0,
                enabled: true,
                axes: [0.; 3],
                throttle: if i == 0 { 0. } else { 0.25 },
            }),
            None,
        );
        assert_eq!(out.mode, controle::guard::Mode::Pilot);
        // Same quantized IMU trace. A roll stick count represents 1 mrad.
        let error = measured - f64::from(out.angles[0]);
        assert!(
            error.abs() < 0.0005,
            "roll difference {error} rad at tick {i}"
        );
    }
}

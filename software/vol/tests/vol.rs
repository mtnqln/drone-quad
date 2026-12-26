use controle::{
    guard::{Mode, Request},
    *,
};
fn profil() -> Profil {
    Profil {
        gaz_descente: 0.25,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 45.,
        bande: Some([60., 90.]),
    }
}
fn m(t: u64) -> Mesures {
    Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [(t % 251) as f32 * 0.001; 3],
        accel: [0., 0., 9.81],
        rpm: Some((t, 4200.)),
        aide_demandee: true,
    }
}
fn r() -> Request {
    Request {
        enabled: true,
        axes: [0.; 3],
        age_us: 0,
        throttle: 0.,
    }
}
/// In flight: a radio loss descends and the assist is allowed.
fn raised() -> Request {
    Request {
        throttle: 0.4,
        ..r()
    }
}
#[test]
fn faults_latch_stop() {
    for k in 0..3 {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        assert_eq!(v.pas(m(0), Some(r()), None).mode, Mode::Pilot);
        let mut x = m(125);
        match k {
            0 => x = m(124),
            1 => x.imu_us = 0,
            _ => x.accel[1] = f32::NAN,
        }
        for y in [x, m(250)] {
            let s = v.pas(y, Some(r()), None);
            assert_eq!(s.mode, Mode::Stop);
            assert_eq!(s.moteurs, [0.; 4]);
        }
    }
}
#[test]
fn descent_and_frozen_gyro_timing() {
    assert!(Vol::<0>::initialiser(profil()).is_none());
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..=24002 {
        let radio = [r(), raised()].get(i as usize).copied();
        let s = v.pas(m(i * 125), radio, None);
        assert_eq!(
            s.mode,
            match i {
                0 | 1 => Mode::Pilot,
                2..=24001 => Mode::Descent,
                _ => Mode::Cut,
            }
        );
    }
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..400 {
        let mut x = m(i * 125);
        x.gyro = [0.; 3];
        assert_eq!(
            v.pas(x, Some(r()), None).mode,
            if i == 399 { Mode::Stop } else { Mode::Pilot }
        );
    }
}
#[test]
fn pilot_priority() {
    let mut v = Vol::<1000>::initialiser(profil()).unwrap();
    let a = Some(Request {
        throttle: 1.,
        ..r()
    });
    assert!(!v.pas(m(0), Some(r()), a).assisted);
    assert!(v.pas(m(1000), Some(raised()), a).assisted);
    assert!(
        !v.pas(
            m(2000),
            Some(Request {
                axes: [0.1; 3],
                ..raised()
            }),
            a
        )
        .assisted
    );
}
#[test]
fn inconsistent_radio_frame() {
    for age in [125, 126] {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        v.pas(m(0), Some(r()), None);
        v.pas(m(125), Some(raised()), None);
        let radio = Request {
            age_us: age,
            axes: [0.1; 3],
            ..r()
        };
        // Descend as on radio loss, then resume pilot control on a valid frame.
        assert_eq!(v.pas(m(250), Some(radio), None).mode, Mode::Descent);
        assert_eq!(v.pas(m(375), Some(r()), None).mode, Mode::Pilot);
    }
}
#[test]
fn rpm_filter_and_attitude() {
    for (b, hz) in [([60., 90.], 70.), ([180., 220.], 200.)] {
        let mut v = Vol::<8000>::initialiser(Profil {
            bande: Some(b),
            ..profil()
        })
        .unwrap();
        for i in 0..8000 {
            let mut x = m(i * 125);
            x.accel = [0.; 3];
            x.gyro = [
                (std::f32::consts::TAU * hz * (i % 8000) as f32 / 8000.).sin(),
                0.,
                0.2,
            ];
            x.rpm = Some((i * 125, hz * 60.));
            let s = v.pas(x, Some(r()), None);
            assert_eq!(s.mode, Mode::Pilot);
            if i > 6000 {
                assert!(s.gyro[0].abs() < 0.001);
            }
            if i == 7999 {
                assert!((s.angles[2] - 0.2).abs() < 0.005);
            }
        }
    }
}
#[test]
fn unavailable_rpm() {
    // If RPM is missing, out of band, stale or invalid, flight continues without the RPM filter.
    for rpm in [
        None,
        Some((12_500, 5401.)),
        Some((0, 4200.)),
        Some((12_500, f32::NAN)),
    ] {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        for i in 0..200 {
            let mut x = m(i * 125);
            x.gyro = [(i % 2) as f32 * 0.001; 3];
            if i == 100 {
                x.rpm = rpm;
            }
            let gaz = if i == 0 { 0. } else { 0.4 };
            let s = v.pas(
                x,
                Some(Request {
                    throttle: gaz,
                    ..r()
                }),
                None,
            );
            assert_eq!(s.mode, Mode::Pilot);
            assert_eq!(s.regime_suivi, i != 100);
            assert!(s.gyro.iter().all(|g| g.is_finite() && g.abs() < 0.002));
            assert!(i == 0 || s.moteurs.iter().all(|p| *p > 0.));
        }
    }
}
#[test]
fn slow_sensor_is_accepted() {
    // A gyro that updates every 4 ms must not be flagged as frozen.
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..2000 {
        let mut x = m(i * 125);
        x.gyro = [(i / 32 % 2) as f32 * 0.001; 3];
        assert_eq!(v.pas(x, Some(r()), None).mode, Mode::Pilot);
    }
}
fn at_rest<const F: u32>(start: f32, seconds: u64) -> f32 {
    let mut v = Vol::<F>::initialiser(Profil {
        angles: [start, 0., 0.],
        bande: None,
        ..profil()
    })
    .unwrap();
    let mut angle = 0.;
    for i in 0..u64::from(F) * seconds {
        let mut x = m(i * 1_000_000 / u64::from(F));
        x.gyro = [(i % 2) as f32 * 1e-6; 3];
        x.rpm = None;
        angle = v.pas(x, Some(r()), None).angles[0];
    }
    angle
}
#[test]
fn same_attitude_at_every_rate() {
    // A flat accelerometer slowly brings a wrong start angle back to zero.
    for start in [0.2, 0.05] {
        let expected = at_rest::<400>(start, 1);
        assert!(
            (0.3 * start..0.98 * start).contains(&expected),
            "{expected}"
        );
        for angle in [
            at_rest::<1000>(start, 1),
            at_rest::<2000>(start, 1),
            at_rest::<4000>(start, 1),
            at_rest::<8000>(start, 1),
        ] {
            assert!((angle - expected).abs() < 2e-4, "{angle} not {expected}");
        }
        let end = at_rest::<400>(start, 60);
        assert!(end.abs() < 2e-3, "{end}");
    }
}
/// Rest on the ground, constant bias. Gives the last output.
fn biased(bias: [f32; 3], armed: bool, seconds: u64) -> Sortie {
    let mut v = Vol::<400>::initialiser(Profil {
        bande: None,
        ..profil()
    })
    .unwrap();
    let mut radio = r();
    radio.enabled = armed;
    let mut last = None;
    for i in 0..400 * seconds {
        let mut x = m(i * 2500);
        x.gyro = bias.map(|b| b + (i % 2) as f32 * 1e-6);
        x.rpm = None;
        last = Some(v.pas(x, Some(radio), None));
    }
    last.unwrap()
}
#[test]
fn bias_learned_before_arming() {
    for armed in [false, true] {
        let s = biased([0.01, -0.008, 0.005], armed, 60);
        assert_eq!(s.mode, if armed { Mode::Pilot } else { Mode::Idle });
        assert!(s.gyro[0].abs() < 2e-4 && s.gyro[1].abs() < 2e-4);
        assert!(s.angles[0].abs() < 2e-3 && s.angles[1].abs() < 2e-3);
        // The yaw bias cannot be seen: it stays in the output.
        assert!((s.gyro[2] - 0.005).abs() < 1e-5);
    }
}
#[test]
fn learned_bias_is_bounded() {
    // 0.02 rad/s at most is learned, so the rest of a larger bias stays in the output.
    let s = biased([0.03, -0.03, 0.], true, 120);
    assert!((s.gyro[0] - 0.01).abs() < 1e-4, "{:?}", s.gyro);
    assert!((s.gyro[1] + 0.01).abs() < 1e-4, "{:?}", s.gyro);
}
#[test]
fn shock_barely_moves_the_estimate() {
    let mut v = Vol::<400>::initialiser(Profil {
        bande: None,
        ..profil()
    })
    .unwrap();
    let mut worst = 0_f32;
    for i in 0..4000 {
        let mut x = m(i * 2500);
        x.gyro = [(i % 2) as f32 * 1e-6; 3];
        x.rpm = None;
        if (400..408).contains(&i) {
            x.accel = [100., -100., 100.];
        }
        let a = v.pas(x, Some(r()), None).angles;
        worst = worst.max(a[0].abs()).max(a[1].abs());
    }
    assert!((1e-4..0.06).contains(&worst), "{worst}");
}
#[test]
fn held_measurement_counts_once() {
    // One acceleration out of two ticks, against a new one with half the time constant weight.
    let run = |held: bool| {
        let mut v = Vol::<400>::initialiser(Profil {
            bande: None,
            ..profil()
        })
        .unwrap();
        let mut a = 0.;
        for i in 0..40 {
            let mut x = m(i * 2500);
            x.rpm = None;
            x.gyro = [(i / 2 % 2) as f32 * 1e-6; 3];
            x.accel = [0., 0.05, 9.81];
            if held {
                x.imu_us = i / 2 * 5000;
            }
            a = v.pas(x, Some(r()), None).angles[0];
        }
        a
    };
    let (new, held) = (run(false), run(true));
    assert!(held > 0. && held < 0.8 * new, "{held} {new}");
}
#[test]
fn invalid_drag() {
    for drag in [0., -0.1, 1.1, f32::NAN, f32::INFINITY] {
        assert!(Vol::<400>::initialiser(Profil { drag, ..profil() }).is_none());
    }
}
#[test]
fn bad_imu_on_the_ground_does_not_lock() {
    // Disarmed, a bad sample that is held, then a missed tick, must not need a restart.
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    let mut off = r();
    off.enabled = false;
    for (t, date, bad) in [
        (0, 0, false),
        (125, 125, true),
        (250, 125, true),
        (625, 625, false),
        (750, 750, false),
    ] {
        let mut x = m(t);
        x.imu_us = date;
        if bad {
            x.gyro = [f32::NAN; 3];
        }
        assert_eq!(v.pas(x, Some(off), None).mode, Mode::Idle, "{t}");
    }
    assert_eq!(v.pas(m(875), Some(r()), None).mode, Mode::Pilot);
}
#[test]
fn rpm_loss_causes_no_spike() {
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..8000 {
        let mut x = m(i * 125);
        x.gyro = [0.5 + (i % 2) as f32 * 0.001; 3];
        if (6000..7000).contains(&i) {
            x.rpm = None;
        }
        let s = v.pas(x, Some(r()), None);
        if i > 5000 {
            assert!(
                s.gyro.iter().all(|g| (g - 0.5).abs() < 0.005),
                "{i} {:?}",
                s.gyro
            );
        }
    }
}
#[test]
fn delay_limits() {
    for (top, date, mode) in [
        (250, 200, Mode::Pilot),
        (2625, 125, Mode::Pilot),
        (2626, 2626, Mode::Stop),
        (2625, 124, Mode::Stop),
        (250, 251, Mode::Stop),
        (0, 0, Mode::Stop),
    ] {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        v.pas(m(0), Some(r()), None);
        let mut x = m(top);
        x.imu_us = date;
        assert_eq!(v.pas(x, Some(r()), None).mode, mode, "{top} {date}");
    }
}
#[test]
fn held_sample_keeps_its_timestamp() {
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..=21 {
        let mut x = m(0);
        x.temps_us = i * 125;
        assert_eq!(
            v.pas(x, Some(r()), None).mode,
            if i <= 20 { Mode::Pilot } else { Mode::Stop }
        );
    }
}
#[test]
fn missed_ticks() {
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..400 {
        let mut x = m(i * 2500);
        x.gyro = [0., 0., 1. + (i % 2) as f32 * 0.0001];
        x.rpm = None;
        let s = v.pas(x, Some(r()), None);
        assert_eq!(s.mode, Mode::Pilot);
        if i == 399 {
            assert!((s.angles[2] - 1.).abs() < 0.02);
        }
    }
}
#[test]
fn cutoff_uses_elapsed_time() {
    let mut v = Vol::<1000>::initialiser(profil()).unwrap();
    v.pas(m(0), Some(r()), None);
    v.pas(m(1000), Some(raised()), None);
    for i in 1..=1001 {
        let s = v.pas(m(1000 + i * 3000), None, None);
        assert_eq!(s.mode, if i == 1001 { Mode::Cut } else { Mode::Descent });
    }
}
#[test]
fn invalid_descent_throttle() {
    for gaz_descente in [0., 1., -0.1, f32::NAN, f32::INFINITY] {
        assert!(Vol::<400>::initialiser(Profil {
            gaz_descente,
            ..profil()
        })
        .is_none());
    }
}

#[test]
fn late_idle_requires_a_new_start() {
    let off = Request {
        enabled: false,
        ..r()
    };
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    assert_eq!(v.pas(m(0), Some(off), None).mode, Mode::Idle);
    for (t, req, mode) in [
        (2626, r(), Mode::Stop),
        (2751, r(), Mode::Stop),
        (2876, Request { age_us: 300, ..off }, Mode::Stop),
        (3001, off, Mode::Idle),
        (
            3126,
            Request {
                throttle: 0.06,
                ..r()
            },
            Mode::Idle,
        ),
        (3251, r(), Mode::Stop),
        (3376, off, Mode::Idle),
        (3501, Request { age_us: 125, ..r() }, Mode::Stop),
        (3626, off, Mode::Idle),
        (3751, r(), Mode::Pilot),
    ] {
        let s = v.pas(m(t), Some(req), None);
        assert_eq!(s.mode, mode, "{t}");
        if mode != Mode::Pilot {
            assert_eq!(s.moteurs, [0.; 4]);
        }
    }
}
#[test]
fn late_active_stays_stopped_even_after_off() {
    for descent in [false, true] {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        v.pas(m(0), Some(r()), None);
        v.pas(m(125), Some(raised()), None);
        let s = v.pas(m(250), (!descent).then(r), None);
        assert_eq!(s.mode == Mode::Descent, descent);
        for (t, enabled) in [(2876, false), (3001, false), (3126, true)] {
            assert_eq!(
                v.pas(m(t), Some(Request { enabled, ..r() }), None).mode,
                Mode::Stop
            );
        }
    }
}

#[test]
fn held_sample_checks_every_bit() {
    for axis in 0..6 {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        let mut sample = m(u64::MAX - 250);
        sample.gyro = [0.; 3];
        sample.accel = [0.; 3];
        assert_eq!(v.pas(sample, Some(r()), None).mode, Mode::Pilot);
        sample.temps_us += 125;
        assert_eq!(v.pas(sample, Some(r()), None).mode, Mode::Pilot);
        sample.temps_us += 125;
        if axis < 3 {
            sample.gyro[axis] = -0.;
        } else {
            sample.accel[axis - 3] = -0.;
        }
        assert_eq!(v.pas(sample, Some(r()), None).mode, Mode::Stop);
    }
}

/// Rest at this roll and pitch, switch off. Then switch on for one tick.
fn start_at<const F: u32>(gaz_descente: f32, angles: [f32; 3]) -> (Vol<F>, u64, Mode) {
    let mut v = Vol::<F>::initialiser(Profil {
        gaz_descente,
        angles,
        bande: None,
        ..profil()
    })
    .unwrap();
    let s = v.pas(m(0), Some(r()), None);
    (v, 1_000_000 / u64::from(F), s.mode)
}
fn tilt_limit<const F: u32>() {
    for descent in [0.2601675, 0.2] {
        for axis in 0..2 {
            for (tilt, mode) in [
                (START_TILT, Mode::Pilot),
                (START_TILT.next_up(), Mode::Idle),
                (3., Mode::Idle),
            ] {
                for sign in [-1., 1.] {
                    let mut angles = [0.; 3];
                    angles[axis] = sign * tilt;
                    let (_, _, seen) = start_at::<F>(descent, angles);
                    assert_eq!(seen, mode, "{angles:?}");
                }
            }
        }
        // The yaw is free.
        assert_eq!(start_at::<F>(descent, [0., 0., 3.]).2, Mode::Pilot);
    }
}
#[test]
fn start_needs_a_small_tilt() {
    tilt_limit::<400>();
    tilt_limit::<8000>();
}
#[test]
fn a_large_tilt_in_flight_does_not_cut() {
    let (mut v, step, _) = start_at::<8000>(0.25, [0.; 3]);
    let mut most = 0f32;
    for i in 1..16000 {
        let mut x = m(i * step);
        x.gyro = [1.5 + (i % 2) as f32 * 1e-4, 0., 0.];
        x.rpm = None;
        let s = v.pas(x, Some(raised()), None);
        assert_eq!(s.mode, Mode::Pilot);
        most = most.max(s.angles[0]);
    }
    assert!(most > 2.5, "{most}");
}
/// Motors off for `seconds`, with this gyro and this acceleration. Gives the last output.
fn motors_off(v: &mut Vol<400>, from_s: u64, seconds: u64, gyro: [f32; 3], a: [f32; 3]) -> Sortie {
    let mut off = r();
    off.enabled = false;
    let mut last = None;
    for i in from_s * 400..(from_s + seconds) * 400 {
        let mut x = m(i * 2500);
        x.gyro = gyro;
        x.accel = a;
        x.rpm = None;
        last = Some(v.pas(x, Some(off), None));
    }
    last.unwrap()
}
fn without_band() -> Vol<400> {
    let p = Profil {
        bande: None,
        ..profil()
    };
    Vol::initialiser(p).unwrap()
}
#[test]
fn three_seconds_of_rest_are_enough() {
    // On a slope of 0.1 rad in roll and -0.05 rad in pitch.
    let (roll, pitch) = (0.1_f32, -0.05_f32);
    let slope = [
        -9.81 * pitch.sin(),
        9.81 * roll.sin() * pitch.cos(),
        9.81 * roll.cos() * pitch.cos(),
    ];
    let s = motors_off(&mut without_band(), 0, 3, [0.015, -0.01, 0.], slope);
    assert_eq!(s.mode, Mode::Idle);
    assert!((s.angles[0] - roll).abs() < 2e-3, "{:?}", s.angles);
    assert!((s.angles[1] - pitch).abs() < 2e-3, "{:?}", s.angles);
    assert!(s.gyro[0].abs() < 2e-4 && s.gyro[1].abs() < 2e-4);
}
#[test]
fn a_movement_is_not_a_bias() {
    let mut v = without_band();
    let level = [0., 0., 9.81];
    motors_off(&mut v, 0, 3, [0.01, 0., 0.], level);
    // Carried by hand, then falling: the bias must stay.
    let turn = motors_off(&mut v, 3, 2, [0.3, 0., 0.], level);
    assert!((turn.gyro[0] - 0.29).abs() < 2e-4, "{:?}", turn.gyro);
    let before = turn.angles[0];
    let fall = motors_off(&mut v, 5, 1, [0.03, 0., 0.], [0.; 3]);
    assert!((fall.gyro[0] - 0.02).abs() < 2e-4, "{:?}", fall.gyro);
    // Falling, only the gyro moves the angles.
    assert!((fall.angles[0] - before - 0.02).abs() < 2e-3);
}
#[test]
fn one_hour_keeps_the_filter_sane() {
    // One hour of vibration with the motors on, then a tilted force: the observer still learns.
    let mut v = without_band();
    let mut s = None;
    let hour = 3600 * 400;
    for i in 0..hour + 120 * 400 {
        let mut x = m(i * 2500);
        let sign = if i % 2 == 0 { 1. } else { -1. };
        x.gyro = [0.005 + 0.05 * sign, -0.005, 0.02 * sign];
        x.accel = [sign, -sign, 9.81];
        if i >= hour {
            x.gyro[0] += 0.005;
        }
        x.rpm = None;
        let out = v.pas(x, Some(r()), None);
        assert!(
            out.angles[0].abs() < 0.03 && out.angles[1].abs() < 0.03,
            "{i}"
        );
        s = Some(out);
    }
    let gyro = s.unwrap().gyro;
    assert!(gyro[1].abs() < 5e-4, "{gyro:?}");
}

fn shock<const F: u32>() {
    let dt = 1_000_000 / u64::from(F);
    for peak in [157., -157., 181., -181., f32::MAX] {
        let mut v = Vol::<F>::initialiser(profil()).unwrap().with_soft_descent();
        v.pas(m(0), Some(r()), None);
        v.pas(m(dt), Some(raised()), None);
        for t in (2 * dt..150_000).step_by(dt as usize) {
            let mut sample = m(t);
            if !(30_000..100_000).contains(&t) {
                sample.accel[2] = peak;
            }
            let s = v.pas(sample, Some(raised()), None);
            if t < 150_000 - dt {
                assert_eq!(s.mode, Mode::Pilot, "{F} {t} {peak}");
                assert_ne!(s.moteurs, [0.; 4]);
            } else {
                assert_eq!(s.mode, Mode::Stop);
                assert_eq!(s.moteurs, [0.; 4]);
            }
        }
        assert_eq!(v.pas(m(150_000), Some(raised()), None).mode, Mode::Stop);
    }
}

#[test]
fn brief_accel_saturation_recovers_but_a_stuck_rail_stops() {
    shock::<400>();
    shock::<8000>();
}

#[test]
fn shock_does_not_mask_other_imu_faults() {
    for (gyro, accel) in [
        (35.01, 181.),
        (f32::NAN, 157.),
        (0., f32::INFINITY),
        (0., f32::NAN),
    ] {
        let mut v = Vol::<400>::initialiser(profil()).unwrap();
        v.pas(m(0), Some(r()), None);
        v.pas(m(2500), Some(raised()), None);
        let mut sample = m(5000);
        sample.gyro[1] = gyro;
        sample.accel = [181., accel, 9.81];
        let out = v.pas(sample, None, None);
        assert_eq!(out.mode, Mode::Stop);
        assert_eq!(out.moteurs, [0.; 4]);
    }
}

#[test]
fn a_stuck_rail_also_stops_at_arming_throttle() {
    let mut v = Vol::<400>::initialiser(profil()).unwrap();
    v.pas(m(0), Some(r()), None);
    for i in 1..=20 {
        let mut sample = m(i * 2500);
        sample.accel[2] = -157.;
        let out = v.pas(sample, Some(r()), None);
        if i == 20 {
            assert_eq!(out.mode, Mode::Stop);
            assert_eq!(out.moteurs, [0.; 4]);
        }
    }
}

#[test]
fn vol_gains_only_settable_at_start_and_survive_disarm() {
    use controle::Gains;
    let custom = Gains {
        angle_kp: 6.5,
        kp: 0.16,
        ki: 0.06,
        kd: 0.002,
        yaw_kp: 0.30,
        yaw_ki: 0.07,
    };
    let mut v = Vol::<400>::initialiser(profil())
        .unwrap()
        .with_gains(custom)
        .expect("custom gains accepted at start");
    assert_eq!(v.gains(), custom);

    // Invalid gains refused before first tick and leave existing gains intact.
    let bad = Gains {
        kp: f32::NAN,
        ..custom
    };
    assert!(v.set_gains(bad).is_none());
    assert_eq!(v.gains(), custom);
    assert!(Vol::<400>::initialiser(profil())
        .unwrap()
        .with_gains(bad)
        .is_none());

    // After first tick, set_gains is refused even while idle.
    v.pas(m(0), Some(r()), None);
    assert!(v.set_gains(Gains::DEFAULT).is_none());
    assert_eq!(v.gains(), custom);

    // Arm, disarm, re-arm: gains remain intact.
    let mut off = r();
    off.enabled = false;
    let mut arm = raised();
    arm.axes = [0.2, -0.1, 0.3];
    v.pas(m(2500), Some(arm), None);
    assert!(v.set_gains(Gains::DEFAULT).is_none());
    v.pas(m(5000), Some(off), None);
    assert_eq!(v.gains(), custom);
    v.pas(m(7500), Some(r()), None);
    let out_custom = v.pas(m(10000), Some(arm), None);

    // Bit-exact match between plain Vol and explicit Gains::DEFAULT.
    let mut a = Vol::<400>::initialiser(profil()).unwrap();
    let mut b = Vol::<400>::initialiser(profil())
        .unwrap()
        .with_gains(Gains::DEFAULT)
        .unwrap();
    let mut out_def = None;
    for (t, req) in [
        (0, r()),
        (2500, arm),
        (5000, off),
        (7500, r()),
        (10000, arm),
    ] {
        let sa = a.pas(m(t), Some(req), None);
        let sb = b.pas(m(t), Some(req), None);
        for i in 0..4 {
            assert_eq!(sa.moteurs[i].to_bits(), sb.moteurs[i].to_bits());
        }
        out_def = Some(sa);
    }
    assert_ne!(out_custom.moteurs, out_def.unwrap().moteurs);
}

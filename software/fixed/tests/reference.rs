use controle::{battery::BatteryLimits, guard::Request, Mesures, Profil, Vol};
use fixed::*;

fn sample(t: u64) -> Sample {
    Sample {
        time_us: t,
        imu_us: t,
        gyro: [(t % 7) as i16 - 3, 0, 0],
        accel: [0, 0, 1962],
        gyro_valid: true,
        accel_valid: true,
        battery_mv: Some(12000),
    }
}
fn pilot(throttle: u16) -> Command {
    Command {
        age_us: 0,
        enabled: true,
        axes: [0; 3],
        throttle,
    }
}

fn replay<const F: u32>(
    n: u64,
    mut input: impl FnMut(u64, &mut Sample, &mut Option<Command>),
) -> Output {
    let mut fixed = Kernel::new(&Settings {
        hz: F,
        ..Default::default()
    });
    let mut reference = Vol::<F>::initialiser(Profil {
        gaz_descente: 0.22,
        angles: [0.; 3],
        drag: 0.2,
        frequence: 120.,
        bande: None,
    })
    .unwrap()
    .with_soft_descent();
    reference.set_battery(BatteryLimits::PETIT_DRONE).unwrap();
    let mut last = None;
    let mut peak = 0f32;
    for i in 0..n {
        let mut m = sample(i * (1_000_000 / F) as u64);
        let mut c = Some(pilot(if i == 0 { 100 } else { 900 }));
        input(i, &mut m, &mut c);
        let out = fixed.step(&m, c);
        let f = reference.pas_battery(
            Mesures {
                temps_us: m.time_us,
                imu_us: m.imu_us,
                gyro: if m.gyro_valid {
                    m.gyro.map(|x| x as f32 / 1024.)
                } else {
                    [f32::NAN; 3]
                },
                accel: if m.accel_valid {
                    m.accel.map(|x| x as f32 / 200.)
                } else {
                    [f32::NAN; 3]
                },
                rpm: None,
                aide_demandee: false,
            },
            c.map(|r| Request {
                age_us: r.age_us,
                enabled: r.enabled,
                throttle: r.throttle as f32 / 2000.,
                axes: r.axes.map(|x| x as f32 / 1000.),
            }),
            None,
            m.battery_mv.map(|x| x as f32 / 1000.),
        );
        assert_eq!(
            format!("{:?}", out.mode),
            format!("{:?}", f.mode),
            "{F} tick {i}"
        );
        assert_eq!(
            out.armed,
            matches!(
                f.mode,
                controle::guard::Mode::Pilot | controle::guard::Mode::Descent
            )
        );
        assert_eq!(
            format!("{:?}", out.reason),
            format!("{:?}", reference.cut_reason()),
            "tick {i}"
        );
        assert_eq!(
            format!("{:?}", out.level),
            format!("{:?}", reference.battery().level),
            "tick {i}"
        );
        assert_eq!(
            format!("{:?}", out.fault),
            format!("{:?}", reference.battery().fault),
            "tick {i}"
        );
        if !out.armed {
            assert_eq!(out.motors, [0; 4]);
        }
        for (a, b) in out.motors.into_iter().zip(f.moteurs) {
            assert!(a <= 2000);
            let d = (a as f32 - b * 2000.).abs();
            peak = peak.max(d);
            assert!(d <= 6.0, "{F} tick {i}: {a} vs {}", b * 2000.);
        }
        // vol/attitude excludes vertical. Stopped diagnostics must explicitly
        // signal a lost reference after crossing it, and recover from gravity.
        let lost = !out.armed && f.angles[1].abs() >= core::f32::consts::FRAC_PI_2;
        assert_eq!(out.angles_urad.is_none(), lost, "attitude at {i}");
        if let Some(angles) = out.angles_urad {
            for (a, b) in angles.into_iter().zip(f.angles) {
                let d = (a as f32 * 1e-6 - b).abs();
                assert!(
                    d.min((d - core::f32::consts::TAU).abs()) < 0.003,
                    "{F} tick {i}: {a} vs {b}"
                );
            }
        }
        last = Some(out);
    }
    println!("{F} Hz {n} ticks peak {peak:.3}");
    last.unwrap()
}

#[test]
fn shared_rates() {
    fn run<const F: u32>() {
        let out = replay::<F>(F as u64 * 4, |_, m, c| {
            let t = m.time_us as f32 * 1e-6;
            m.gyro[0] += (180. * (t * 4.).sin()) as i16;
            m.gyro[1] = (140. * (t * 5.).cos()) as i16;
            m.gyro[2] = 250;
            m.accel[0] = (25. * (t * 2.).sin()) as i16;
            c.as_mut().unwrap().axes = [70, -80, 250];
        });
        assert!(out.armed);
    }
    run::<400>();
    run::<1000>();
    run::<2000>();
    run::<4000>();
    run::<8000>();
}

#[test]
fn radio_and_power() {
    for z in [1962, 1400] {
        let out = replay::<1000>(10500, |i, m, c| {
            if i >= 100 {
                *c = None;
                m.accel[2] = z + (i % 2) as i16;
            }
        });
        assert_eq!(out.mode, Mode::Cut);
    }
    assert_eq!(
        replay::<1000>(8000, |i, m, c| {
            if i > 0 {
                m.battery_mv = Some(9150 + (i % 2) as u16);
                c.as_mut().unwrap().throttle = 1900;
            }
        })
        .level,
        Level::Limited
    );
    assert_eq!(
        replay::<1000>(20, |_, m, _| m.battery_mv = Some(10799)).mode,
        Mode::Idle
    );
    replay::<1000>(650, |i, m, c| {
        if i > 5 {
            m.battery_mv = None;
        }
        if i == 10 {
            c.as_mut().unwrap().age_us = 1000;
        }
        if i == 11 {
            c.as_mut().unwrap().age_us = 2000;
            c.as_mut().unwrap().axes[0] = 1;
        }
        if i > 15 {
            c.as_mut().unwrap().age_us = 500001;
        }
    });
}

#[test]
fn faults_latch_and_restart() {
    for case in 0..9 {
        let out = replay::<1000>(850, |i, m, c| {
            if i > 0 {
                match case {
                    0..=2 => m.gyro[case] = (i.min(400) * 36) as i16,
                    3 => m.accel[2] = -1962,
                    4 => m.gyro = [1; 3],
                    5 => m.accel[0] = i16::MIN,
                    6 => c.as_mut().unwrap().axes[0] = 500,
                    7 => m.gyro_valid = i != 4,
                    _ => m.accel_valid = i != 4,
                }
            }
        });
        assert_eq!(out.mode, Mode::Stop, "case {case}");
    }
    let out = replay::<1000>(100, |i, m, c| {
        m.gyro_valid = i != 5;
        if i == 50 {
            c.as_mut().unwrap().enabled = false;
        }
        if i == 60 {
            *c = Some(pilot(0));
        }
    });
    assert!(out.armed);
}

#[test]
fn timing_and_limits() {
    for case in 0..5 {
        let out = replay::<1000>(8, |i, m, _| {
            if i >= 4 {
                match case {
                    0 => m.imu_us -= 2501,
                    1 => m.imu_us -= 1000,
                    2 => m.imu_us += 1,
                    3 => {
                        m.time_us += 2501;
                        m.imu_us = m.time_us;
                    }
                    _ => {
                        m.time_us -= 1;
                        m.imu_us = m.time_us;
                    }
                }
            }
        });
        assert_eq!(out.mode, Mode::Stop);
    }
    for hz in [0, 1, 999, u32::MAX] {
        let mut k = Kernel::new(&Settings {
            hz,
            ..Default::default()
        });
        assert_eq!(k.step(&sample(u64::MAX), Some(pilot(0))).mode, Mode::Stop);
    }
    for hz in [400, 500, 1000, 2000, 4000, 8000] {
        let mut k = Kernel::new(&Settings {
            hz,
            ..Default::default()
        });
        for i in 0..10000 {
            let mut s = sample(i * u64::from(1_000_000 / hz));
            let x = if i % 2 == 0 { i16::MIN } else { i16::MAX };
            s.gyro = [x; 3];
            s.accel = [x; 3];
            let out = k.step(
                &s,
                Some(Command {
                    axes: [x; 3],
                    ..pilot(if i == 0 { 0 } else { 2000 })
                }),
            );
            assert!(out.motors.iter().all(|&m| m <= 2000));
        }
    }
}

#[test]
fn switch_timing_and_held_data() {
    let out = replay::<1000>(100, |i, m, c| {
        if i >= 3 {
            m.time_us += 3000;
            m.imu_us = m.time_us;
        }
        *c = Some(pilot(0));
        c.as_mut().unwrap().enabled = (3..=4).contains(&i) || i >= 6;
    });
    assert_eq!(out.mode, Mode::Pilot);
    let out = replay::<1000>(80, |i, m, c| {
        if i > 0 {
            m.time_us += 2500;
            m.imu_us = m.time_us;
        }
        if i % 2 == 1 && i > 1 {
            m.imu_us -= 1000;
            m.gyro = sample((i - 1) * 1000).gyro;
        }
        if i >= 50 {
            *c = None;
        }
    });
    assert_eq!(out.mode, Mode::Descent);
    for throttle in [0, 100, 101, 2000, 2001] {
        let out = replay::<1000>(50, |i, _, c| {
            *c = (i < 2).then_some(pilot(throttle));
        });
        assert_eq!(
            out.mode,
            if throttle <= 100 {
                Mode::Cut
            } else {
                Mode::Idle
            }
        );
    }
    let out = replay::<1000>(5, |i, _, c| {
        *c = Some(Command {
            enabled: i > 0,
            age_us: 1000 * i as i64,
            ..pilot(0)
        });
    });
    assert_eq!(out.mode, Mode::Idle);
}

#[test]
fn crash_after_healthy_flight() {
    for axis in [0, 2] {
        let out = replay::<1000>(2100, |i, m, _| {
            if i >= 1600 {
                m.gyro[axis] = ((i - 1600).min(300) * 40) as i16;
            }
        });
        assert_eq!(out.reason, Some(CutReason::Crash));
        assert_eq!(out.mode, Mode::Stop);
    }
}

#[test]
fn ground_and_impact() {
    for level in [false, true] {
        let out = replay::<1000>(1500, |i, m, c| {
            if !level {
                m.accel = [0, 1962, 0];
            }
            if i < 1000 {
                c.as_mut().unwrap().enabled = false;
                m.accel = [0, 1962, 0];
            } else {
                *c = Some(pilot(50));
            }
        });
        assert_eq!(out.mode, if level { Mode::Pilot } else { Mode::Idle });
    }
    let out = replay::<1000>(400, |i, m, _| {
        if (150..199).contains(&i) {
            m.accel[2] = i16::MAX;
        }
    });
    assert!(out.armed);
}

#[test]
fn recover_gravity_after_pitch_tumble() {
    let out = replay::<1000>(1500, |i, m, c| {
        if i < 850 {
            m.gyro = [0, (i.min(400) * 36) as i16, 0];
        } else {
            *c = Some(Command {
                enabled: i > 1200,
                ..pilot(0)
            });
        }
    });
    assert!(out.armed);
    assert!(out.angles_urad.unwrap()[1].abs() < 3000);
}

#[test]
fn full_scale_when_armed_and_fixed_descent_timeout() {
    for hz in [400, 500, 1000, 2000, 4000, 8000] {
        let cfg = Settings {
            hz,
            soft_descent: false,
            ..Default::default()
        };
        let mut k = Kernel::new(&cfg);
        let dt = u64::from(1_000_000 / hz);
        assert!(k.step(&sample(0), Some(pilot(0))).armed);
        for i in 1..=64 {
            let mut s = sample(i * dt);
            let x = if i % 2 == 0 { i16::MIN } else { i16::MAX };
            s.gyro = [x; 3];
            let out = k.step(
                &s,
                Some(Command {
                    axes: [x; 3],
                    ..pilot(2000)
                }),
            );
            assert!(out.motors.iter().all(|&m| m <= 2000));
            if i == 1 {
                assert!(out.armed);
            }
        }
        let mut k = Kernel::new(&cfg);
        assert!(k.step(&sample(0), Some(pilot(0))).armed);
        assert!(k.step(&sample(dt), Some(pilot(101))).armed);
        for i in 0..=3 * u64::from(hz) {
            let out = k.step(&sample((i + 2) * dt), None);
            assert_eq!(
                out.mode,
                if i * dt < 3_000_000 {
                    Mode::Descent
                } else {
                    Mode::Cut
                }
            );
        }
    }
}

#[test]
fn invalid_profiles_and_clock_wrap_stop() {
    for (descent, drag_milli) in [
        (0, 200),
        (2000, 200),
        (440, 19),
        (440, 1001),
        (u16::MAX, u16::MAX),
    ] {
        let mut k = Kernel::new(&Settings {
            descent,
            drag_milli,
            ..Default::default()
        });
        assert_eq!(k.step(&sample(0), Some(pilot(0))).mode, Mode::Stop);
    }
    let mut k = Kernel::new(&Settings::default());
    assert!(k.step(&sample(u64::MAX), Some(pilot(0))).armed);
    assert_eq!(k.step(&sample(0), Some(pilot(0))).mode, Mode::Stop);
    assert_eq!(k.step(&sample(1000), Some(pilot(0))).mode, Mode::Stop);
}

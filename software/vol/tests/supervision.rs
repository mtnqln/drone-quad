use controle::{Fault, Frame, Loop};

fn frame() -> Frame {
    Frame {
        tick_ms: 100,
        radio_ms: 100,
        gyro_ms: 100,
        target: [0.5, 0., -0.5],
        gyro: [0.; 3],
        rpm: None,
    }
}

#[test]
fn refus_persistant_jusqua_nouvelle_simulation() {
    let mut control = Loop::default();
    let mut f = frame();
    assert!(control.step(f).unwrap()[0] > 0.);
    f.tick_ms += 1;
    f.gyro_ms += 1;
    f.radio_ms += 1;
    f.target[1] = f32::NAN;
    assert_eq!(control.step(f), Err(Fault::Signal));
    assert_eq!(control.step(frame()), Err(Fault::Signal));
}

#[test]
fn fraicheur_et_horloge() {
    for age in 0..=100 {
        let f = Frame {
            radio_ms: 100 - age,
            ..frame()
        };
        assert_eq!(Loop::default().step(f).is_ok(), age <= 50);
    }
    for (f, e) in [
        (
            Frame {
                gyro_ms: 99,
                ..frame()
            },
            Fault::Gyro,
        ),
        (
            Frame {
                gyro_ms: 101,
                ..frame()
            },
            Fault::Gyro,
        ),
        (
            Frame {
                radio_ms: 101,
                ..frame()
            },
            Fault::Radio,
        ),
        (
            Frame {
                rpm: Some((100, 0.)),
                ..frame()
            },
            Fault::Rpm,
        ),
        (
            Frame {
                gyro: [f32::INFINITY; 3],
                rpm: Some((100, 4200.)),
                ..frame()
            },
            Fault::Signal,
        ),
    ] {
        assert_eq!(Loop::default().step(f), Err(e));
    }
    for t in [0, 99, 100, 102, u64::MAX] {
        let mut c = Loop::default();
        c.step(frame()).unwrap();
        assert_eq!(
            c.step(Frame {
                tick_ms: t,
                ..frame()
            }),
            Err(Fault::Clock)
        );
    }
}

#[test]
fn pas_de_perte_silencieuse_de_telemetrie() {
    let mut c = Loop::default();
    c.step(Frame {
        rpm: Some((100, 4200.)),
        ..frame()
    })
    .unwrap();
    let f = Frame {
        tick_ms: 101,
        gyro_ms: 101,
        ..frame()
    };
    assert_eq!(c.step(f), Err(Fault::Rpm));
}

#[test]
fn trames_incoherentes_et_debordement() {
    let next = Frame {
        tick_ms: 101,
        gyro_ms: 101,
        ..frame()
    };
    for (f, cause) in [
        (
            Frame {
                radio_ms: 99,
                ..next
            },
            Fault::Radio,
        ),
        (
            Frame {
                target: [0.; 3],
                ..next
            },
            Fault::Radio,
        ),
        (
            Frame {
                rpm: Some((101, 4200.)),
                ..next
            },
            Fault::Rpm,
        ),
    ] {
        let mut c = Loop::default();
        c.step(frame()).unwrap();
        assert_eq!(c.step(f), Err(cause));
    }
    for stamp in [99, 101] {
        assert_eq!(
            Loop::default().step(Frame {
                rpm: Some((stamp, 4200.)),
                ..frame()
            }),
            Err(Fault::Rpm)
        );
    }
    let mut c = Loop::default();
    c.step(Frame {
        tick_ms: u64::MAX,
        gyro_ms: u64::MAX,
        radio_ms: u64::MAX,
        ..frame()
    })
    .unwrap();
    assert_eq!(
        c.step(Frame {
            tick_ms: 0,
            ..frame()
        }),
        Err(Fault::Clock)
    );
}

#[test]
fn invalid_bands_and_change_of_drone() {
    let mut f = Frame {
        rpm: Some((100, 4200.)),
        gyro: [1.; 3],
        ..frame()
    };
    for band in [
        [0., 90.],
        [70., 70.],
        [60., 500.],
        [f32::NAN, 90.],
        [60., f32::INFINITY],
    ] {
        assert_eq!(Loop::default().step_in_band(f, band), Err(Fault::Rpm));
    }
    let mut c = Loop::default();
    c.step(f).unwrap();
    // Bande synthétique distincte pour le second drone.
    let band = [190., 210.];
    f.tick_ms += 1;
    f.gyro_ms += 1;
    f.rpm = Some((101, 12000.));
    assert_eq!(c.step_in_band(f, band), Err(Fault::Rpm));
    assert!(Loop::default().step_in_band(f, band).is_ok());
}

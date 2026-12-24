use controle::{
    guard::{Mode, Request},
    *,
};
fn profil() -> Profil {
    Profil {
        gaz_descente: 0.25,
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
#[test]
fn pannes() {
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
fn temps() {
    assert!(Vol::<0>::initialiser(profil()).is_none());
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..=24001 {
        let s = v.pas(m(i * 125), (i == 0).then(r), None);
        assert_eq!(
            s.mode,
            match i {
                0 => Mode::Pilot,
                1..=24000 => Mode::Descent,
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
fn priorite() {
    let mut v = Vol::<1000>::initialiser(profil()).unwrap();
    let a = Some(Request {
        throttle: 1.,
        ..r()
    });
    assert!(!v.pas(m(0), Some(r()), a).assisted);
    assert!(v.pas(m(1000), Some(r()), a).assisted);
    assert!(
        !v.pas(
            m(2000),
            Some(Request {
                axes: [0.1; 3],
                ..r()
            }),
            a
        )
        .assisted
    );
}
#[test]
fn radio_incoherente() {
    for age in [125, 126] {
        let mut v = Vol::<8000>::initialiser(profil()).unwrap();
        v.pas(m(0), Some(r()), None);
        let radio = Request {
            age_us: age,
            axes: [0.1; 3],
            ..r()
        };
        // Descente comme pour une perte radio, puis reprise sur une trame saine.
        assert_eq!(v.pas(m(125), Some(radio), None).mode, Mode::Descent);
        assert_eq!(v.pas(m(250), Some(r()), None).mode, Mode::Pilot);
    }
}
#[test]
fn regime_et_attitude() {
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
fn regime_perdu() {
    // Absent, hors bande, périmé ou invalide : le vol continue sans le filtre de régime.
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
fn capteur_lent_accepte() {
    // Un gyro renouvelé toutes les 4 ms ne doit pas passer pour un capteur figé.
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    for i in 0..2000 {
        let mut x = m(i * 125);
        x.gyro = [(i / 32 % 2) as f32 * 0.001; 3];
        assert_eq!(v.pas(x, Some(r()), None).mode, Mode::Pilot);
    }
}
fn redressement<const F: u32>(depart: f32) -> f32 {
    let mut v = Vol::<F>::initialiser(Profil {
        angles: [depart, 0., 0.],
        bande: None,
        ..profil()
    })
    .unwrap();
    let mut angle = 0.;
    for i in 0..u64::from(F) {
        let mut x = m(i * 1_000_000 / u64::from(F));
        x.gyro = [(i % 2) as f32 * 1e-6; 3];
        x.rpm = None;
        angle = v.pas(x, Some(r()), None).angles[0];
    }
    angle
}
#[test]
fn attitude_identique_a_toute_cadence() {
    // L'accéléromètre corrige avec une constante de 30 s à faible inclinaison.
    for (depart, attendu) in [(0.2, 0.2), (0.05, 0.05 * (-1_f32 / 30.).exp())] {
        for angle in [
            redressement::<400>(depart),
            redressement::<1000>(depart),
            redressement::<2000>(depart),
            redressement::<4000>(depart),
            redressement::<8000>(depart),
        ] {
            assert!(
                (angle - attendu).abs() < 2e-4,
                "{angle} au lieu de {attendu}"
            );
        }
    }
}
#[test]
fn regime_perdu_sans_a_coup() {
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
fn retard_borne() {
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
fn maintien_sans_redater() {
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
fn pas_manques() {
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
fn coupure_sur_temps_ecoule() {
    let mut v = Vol::<1000>::initialiser(profil()).unwrap();
    v.pas(m(0), Some(r()), None);
    for i in 1..=1001 {
        let s = v.pas(m(i * 3000), None, None);
        assert_eq!(s.mode, if i == 1001 { Mode::Cut } else { Mode::Descent });
    }
}
#[test]
fn gaz_invalides() {
    for gaz_descente in [0., 1., -0.1, f32::NAN, f32::INFINITY] {
        assert!(Vol::<400>::initialiser(Profil {
            gaz_descente,
            ..profil()
        })
        .is_none());
    }
}

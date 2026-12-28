fn round4_hold_parity<const F: u32>() {
    let profile = || Profil {
        gaz_descente: 0.26,
        angles: [0.; 3],
        drag: 0.2,
        frequence: 120.,
        bande: None,
    };
    let mut a = Vol::<F>::initialiser(profile()).unwrap();
    let mut b = Shell::<F, _>::initialiser(profile(), present()).unwrap();
    let dt = 1_000_000 / u64::from(F);
    for i in 0..4 * u64::from(F) {
        let t_us = i * dt;
        let j = i / 2;
        let z = if i < 10 || i > 3 * u64::from(F) {
            9.81
        } else {
            11.
        };
        let m = Mesures {
            temps_us: t_us,
            imu_us: j * 2 * dt,
            gyro: [0.0005 * (j % 3) as f32, 0., 0.],
            accel: [0., 0., z],
            rpm: None,
            aide_demandee: false,
        };
        let radio = (i < 3 * u64::from(F)).then_some(Request {
            age_us: 0,
            enabled: true,
            axes: [-0.025, 0., 0.],
            throttle: if i == 0 { 0. } else { 0.45 },
        });
        let (v, s) = (a.pas(m, radio, None), b.pas(m, radio, None));
        assert_sortie_eq(&v, &s, "round 4 held z", t_us);
        if (2 * u64::from(F)..3 * u64::from(F)).contains(&i) {
            assert_eq!(v.mode, controle::guard::Mode::Pilot);
            let effort = (v.moteurs[2] + v.moteurs[3] - v.moteurs[0] - v.moteurs[1]) / 4.;
            let pd = 0.12 * (4.5 * (-0.025 - v.angles[0]) - v.gyro[0]);
            assert!(
                (effort - pd).abs() <= 0.009,
                "held z gave extra roll effort"
            );
        }
    }
}

#[test]
fn round4_hold_and_radio_copy() {
    round4_hold_parity::<1000>();
    round4_hold_parity::<2000>();
}

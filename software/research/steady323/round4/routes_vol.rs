use super::*;

fn radio(on: bool, roll: f32, throttle: f32) -> Request {
    Request {
        age_us: 0,
        enabled: on,
        axes: [roll, 0., 0.],
        throttle,
    }
}

fn descent<const F: u32>(soft: bool) {
    let mut v = Vol::<F>::initialiser(Profil {
        gaz_descente: 0.26,
        angles: [0.; 3],
        drag: 0.2,
        frequence: 120.,
        bande: None,
    })
    .unwrap();
    if soft {
        v = v.with_soft_descent();
    }
    v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
    let dt = 1_000_000 / u64::from(F);
    let mut t = 0;
    let mut tick = |v: &mut Vol<F>, z: f32, rate: f32, r, mv: f32| {
        t += dt;
        v.pas_battery(
            Mesures {
                temps_us: t,
                imu_us: t,
                gyro: [rate, 0.0005 * ((t / dt % 3) as f32), 0.],
                accel: [0., 0., z],
                rpm: None,
                aide_demandee: false,
            },
            r,
            None,
            Some(mv),
        )
    };
    let mut out = tick(&mut v, 9.81, 0., Some(radio(true, 0., 0.)), 12.2);
    assert_eq!(out.mode, Mode::Pilot);
    for _ in 0..10 * F {
        out = tick(&mut v, 9.81, 0., Some(radio(true, 0., 0.9)), 9.2);
        assert_eq!(out.mode, Mode::Pilot);
    }
    assert_eq!(v.battery().level, crate::battery::BatteryLevel::Limited);
    v.pid.round4_seed();
    for i in 0..F * 9 / 20 {
        let phase = (i as f32 / F as f32).min(0.3);
        out = tick(
            &mut v,
            10.15 + 6. * phase,
            -0.07 - 0.15 * phase,
            Some(radio(true, out.angles[0] - 0.05, 0.32 + 0.5 * phase)),
            9.2,
        );
        assert_eq!(out.mode, Mode::Pilot);
    }
    assert!(
        v.pid.round4_effort() > 0.009,
        "no stored trim before radio loss"
    );
    for i in 0..F / 10 {
        out = tick(&mut v, 11., -0.075, None, 9.2);
        assert_eq!(out.mode, Mode::Descent);
        assert!(out.moteurs.iter().all(|m| *m > 0.15));
        if i >= F * 35 / 1000 {
            assert!(
                v.pid.round4_effort() <= 0.008001,
                "descent retained lateral effort"
            );
        }
    }
    let recovered = tick(&mut v, 9.81, 0., Some(radio(true, 0., 0.45)), 9.2);
    assert_eq!(recovered.mode, Mode::Pilot);
    assert!(v.pid.round4_effort() <= 0.008001);
    for _ in 0..11 * F {
        out = tick(&mut v, 9.81, 0., None, 9.2);
        if out.mode == Mode::Cut {
            break;
        }
    }
    assert_eq!(out.mode, Mode::Cut);
    assert_eq!(out.moteurs, [0.; 4]);
    assert_eq!(v.pid.round4_effort(), 0.);
    let off = tick(&mut v, 9.81, 0., Some(radio(false, 0., 0.)), 11.8);
    assert_eq!(off.mode, Mode::Idle);
    assert_eq!(v.battery().throttle_cap, 1.);
}

#[test]
fn round4_vol_failsafe_with_proven_trim() {
    for soft in [false, true] {
        descent::<1000>(soft);
        descent::<2000>(soft);
    }
}

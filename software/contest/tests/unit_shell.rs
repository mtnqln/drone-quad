//! Bit-exact equivalence between `Shell<F, PresentLaw>` and `controle::Vol<F>`.

use contest::{present::present, shell::Shell};
use controle::{battery::BatteryLimits, guard::Request, Mesures, Profil, Sortie, Vol};
use simu::{
    alea::Alea,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
};

fn assert_sortie_eq(a: &Sortie, b: &Sortie, label: &str, t_us: u64) {
    assert_eq!(a.mode, b.mode, "{label} mode at {t_us}");
    assert_eq!(a.assisted, b.assisted, "{label} assisted at {t_us}");
    assert_eq!(a.regime_suivi, b.regime_suivi, "{label} rpm at {t_us}");
    for i in 0..4 {
        assert_eq!(
            a.moteurs[i].to_bits(),
            b.moteurs[i].to_bits(),
            "{label} motor[{i}] at {t_us}: {} vs {}",
            a.moteurs[i],
            b.moteurs[i]
        );
    }
    for i in 0..3 {
        assert_eq!(
            a.angles[i].to_bits(),
            b.angles[i].to_bits(),
            "{label} angle[{i}] at {t_us}: {} vs {}",
            a.angles[i],
            b.angles[i]
        );
        assert_eq!(
            a.gyro[i].to_bits(),
            b.gyro[i].to_bits(),
            "{label} gyro[{i}] at {t_us}: {} vs {}",
            a.gyro[i],
            b.gyro[i]
        );
    }
}

fn check_rate<const F: u32>(drone: &ParamsDrone, limits: BatteryLimits, label: &str, seed: u64) {
    let [ra, rb] = drone.rotation_stationnaire_hz;
    let eq = drone.commande_equilibre();
    let bande = [
        (ra * (0.15 / eq).sqrt()) as f32,
        (rb * (0.75 / eq).sqrt()) as f32,
    ];
    let bande = (bande[1] < F as f32 * 0.5).then_some(bande);
    let mk = || Profil {
        gaz_descente: (eq * 0.745) as f32,
        angles: [0.02, -0.01, 0.3],
        drag: (drone.trainee_lineaire_n_s_m / drone.masse_totale_kg) as f32,
        frequence: drone.filtre_coupe_bande_hz as f32,
        bande,
    };

    let mut vol = Vol::<F>::initialiser(mk()).unwrap().with_soft_descent();
    vol.set_battery(limits).unwrap();
    let mut shell = Shell::<F, _>::initialiser(mk(), present())
        .unwrap()
        .with_soft_descent();
    shell.set_battery(limits).unwrap();

    let period = 1_000_000 / u64::from(F);
    let mut rng = Alea::new(seed);
    let mut t_us = 0u64;
    let mut last_g = [0.0_f32; 3];
    let mut last_a = [0.0_f32; 3];
    let mut last_imu_us = 0u64;
    let total_ticks = (F as usize) * 3; // 3 s covers arm, maneuvers, low-bat, descent, late tick

    for k in 0..total_ticks {
        let phase = (k as f64) / f64::from(F);
        let [gn, an] = rng.bruit();

        // Inject a held IMU sample briefly around 1.2 s and a late gap inside 2.5 ms at 1.6 s.
        let hold_imu = (1.200..1.202).contains(&phase);
        if k == 0 || !hold_imu {
            last_g = [
                (gn[0] * 0.08 + (phase * 7.0).sin() * 0.3) as f32,
                (gn[1] * 0.08 + (phase * 5.0).cos() * 0.25) as f32,
                (gn[2] * 0.05) as f32,
            ];
            last_a = [
                (an[0] * 0.8 + (phase * 3.0).sin() * 2.0) as f32,
                (an[1] * 0.8 + (phase * 2.0).cos() * 2.0) as f32,
                (9.81 + an[2] * 1.2) as f32,
            ];
            last_imu_us = t_us;
        }
        // Inject a sharp finite shock exceeding 157 m/s^2 rail at 1.8 s.
        let accel = if (1.800..1.802).contains(&phase) {
            [180.0, -40.0, 12.0]
        } else {
            last_a
        };

        let rpm = bande.map(|b| (t_us, (0.5 * (b[0] + b[1]) * 60.0)));
        let m = Mesures {
            temps_us: t_us,
            imu_us: last_imu_us,
            gyro: last_g,
            accel,
            rpm,
            aide_demandee: false,
        };

        let radio = if (2.1..2.6).contains(&phase) {
            None // triggers soft descent
        } else if phase < 0.05 {
            Some(Request {
                age_us: 0,
                enabled: true,
                axes: [0.; 3],
                throttle: 0.02,
            })
        } else {
            Some(Request {
                age_us: 0,
                enabled: true,
                axes: [
                    0.25 * (phase * 4.0).sin() as f32,
                    -0.2 * (phase * 3.0).cos() as f32,
                    0.5 * (phase * 2.0).sin() as f32,
                ],
                throttle: if phase > 1.5 && phase < 2.1 {
                    0.88
                } else {
                    0.45
                },
            })
        };

        let v = Some((12.4 - 0.9 * phase) as f32);
        let s_vol = vol.pas_battery(m, radio, None, v);
        let s_sh = shell.pas_battery(m, radio, None, v);
        assert_sortie_eq(&s_sh, &s_vol, label, t_us);
        assert_eq!(shell.battery(), vol.battery(), "{label} battery at {t_us}");
        assert_eq!(
            shell.cut_reason(),
            vol.cut_reason(),
            "{label} cut_reason at {t_us}"
        );

        t_us += period;
        // Inject one delayed tick (within 2.5 ms limit) around 1.6 s.
        if (k as f64 / f64::from(F) - 1.6).abs() < 0.5 / f64::from(F) {
            t_us += period;
        }
    }
}

fn check_frozen_and_takeoff<const F: u32>(drone: &ParamsDrone, label: &str) {
    let eq = drone.commande_equilibre();
    let mk = || Profil {
        gaz_descente: (eq * 0.745) as f32,
        angles: [0.0; 3],
        drag: (drone.trainee_lineaire_n_s_m / drone.masse_totale_kg) as f32,
        frequence: drone.filtre_coupe_bande_hz as f32,
        bande: None,
    };

    // Frozen gyro cut
    let mut vol = Vol::<F>::initialiser(mk()).unwrap();
    let mut shell = Shell::<F, _>::initialiser(mk(), present()).unwrap();
    let period = 1_000_000 / u64::from(F);
    for k in 0..F {
        let t_us = u64::from(k) * period;
        let m = Mesures {
            temps_us: t_us,
            imu_us: t_us,
            gyro: [0.01, -0.02, 0.005],
            accel: [0.0, 0.0, 9.81],
            rpm: None,
            aide_demandee: false,
        };
        let radio = Some(Request {
            age_us: 0,
            enabled: true,
            axes: [0.0; 3],
            throttle: if k < F / 10 { 0.02 } else { 0.5 },
        });
        assert_sortie_eq(
            &shell.pas(m, radio, None),
            &vol.pas(m, radio, None),
            label,
            t_us,
        );
    }

    // Wild takeoff cut (opposing roll velocity)
    let mut vol = Vol::<F>::initialiser(mk()).unwrap();
    let mut shell = Shell::<F, _>::initialiser(mk(), present()).unwrap();
    for k in 0..F {
        let t_us = u64::from(k) * period;
        let phase = f64::from(k) / f64::from(F);
        let m = Mesures {
            temps_us: t_us,
            imu_us: t_us,
            gyro: [-(2.0 + 4.0 * phase) as f32, 0.001 * k as f32, 0.0],
            accel: [0.0, 2.0, 9.5],
            rpm: None,
            aide_demandee: false,
        };
        let radio = Some(Request {
            age_us: 0,
            enabled: true,
            axes: [0.3, 0.0, 0.0],
            throttle: if k < F / 20 { 0.02 } else { 0.55 },
        });
        assert_sortie_eq(
            &shell.pas(m, radio, None),
            &vol.pas(m, radio, None),
            label,
            t_us,
        );
        assert_eq!(
            shell.cut_reason(),
            vol.cut_reason(),
            "{label} wt cut_reason"
        );
    }
}

#[test]
fn shell_present_bit_exact_with_vol() {
    check_rate::<400>(&GRAND_DRONE, BatteryLimits::GRAND_DRONE, "grand-400", 11);
    check_rate::<2000>(&GRAND_DRONE, BatteryLimits::GRAND_DRONE, "grand-2000", 22);
    check_rate::<8000>(&GRAND_DRONE, BatteryLimits::GRAND_DRONE, "grand-8000", 33);
    check_rate::<400>(&PETIT_DRONE, BatteryLimits::PETIT_DRONE, "petit-400", 44);
    check_rate::<2000>(&PETIT_DRONE, BatteryLimits::PETIT_DRONE, "petit-2000", 55);
    check_rate::<8000>(&PETIT_DRONE, BatteryLimits::PETIT_DRONE, "petit-8000", 66);

    check_frozen_and_takeoff::<400>(&GRAND_DRONE, "fault-grand-400");
    check_frozen_and_takeoff::<2000>(&PETIT_DRONE, "fault-petit-2000");
    check_frozen_and_takeoff::<8000>(&GRAND_DRONE, "fault-grand-8000");
}

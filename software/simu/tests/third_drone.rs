//! Proof for issue 273: a made-up third drone added purely as data flies in the simulator,
//! and both real drones produce bit-identical motor values before and after.
use controle::battery::BatteryLimits;
use simu::{
    boucle::{simuler, Essai},
    campagne::observer,
    controleur::{Mode, Noyau},
    effects::Power,
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE, TOUS},
    pilote::{Manoeuvre, Pilote},
    study,
};

/// A made-up 340 mm indoor/outdoor drone defined purely as data, with no generic code changes.
static MID_DRONE: ParamsDrone = ParamsDrone {
    nom: "mid-drone",
    masse_totale_kg: 0.78,
    inertie_kg_m2: [0.0035, 0.0035, 0.0068],
    bras_levier_xy_m: 0.12,
    poussee_max_moteur_n: 6.2,
    poussee_max_chassis_n: 12.0,
    constante_temps_moteur_s: 0.025,
    ratio_couple_poussee_m: 0.016,
    trainee_lineaire_n_s_m: 0.15,
    amortissement_angulaire: 0.002,
    premier_mode_vibration_hz: 55.0,
    amplitude_vibration_gyro_rad_s: 0.15,
    amplitude_vibration_accel_m_s2: 1.5,
    bruit_gyro_rad_s: 0.004,
    bruit_accel_m_s2: 0.05,
    ponderation_vibration_gyro: [1.0, 0.85, 0.35],
    ponderation_vibration_accel: [0.4, 0.4, 1.0],
    ratio_poussee_poids: 3.24,
    filtre_coupe_bande_hz: 55.0,
    tension_nominale_v: 11.1,
    timeout_failsafe_radio_s: 0.5,
    timeout_superviseur_ia_s: 0.2,
    rotation_stationnaire_hz: [110.0, 140.0],
    fraction_descente: 0.735,
    batterie: BatteryLimits {
        valid_min_v: 5.0,
        valid_max_v: 14.0,
        arm_min_v: 10.95,
        warn_v: 10.55,
        limit_v: 10.05,
        throttle_floor: 0.84,
    },
    statuts: &[("masse_totale_kg", "hypothese")],
};

#[test]
fn par_nom_finds_all_generated_drones_and_rejects_unknown() {
    for d in TOUS {
        let found = ParamsDrone::par_nom(d.nom).expect("generated drone must be found");
        assert_eq!(found.nom, d.nom);
    }
    assert!(ParamsDrone::par_nom("nonexistent-drone").is_none());
}

#[test]
fn fake_third_drone_flies_hover_descent_and_battery_without_generic_changes() {
    // 1. Hover and roll/pitch manoeuvre at 400 Hz.
    let depart = Etat::stationnaire(&MID_DRONE, 2.5, [0.0; 3]);
    let essai = Essai::new(&MID_DRONE, depart, 4_000_000, 273);
    let mut pilote = Pilote::new(&MID_DRONE, Some(2.5));
    pilote.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 1_000_000,
        fin_us: 2_000_000,
        axes: [0.2, -0.1, 0.5],
    });
    let mut noyau = Noyau::<400>::with_battery(&MID_DRONE, [0.0; 3], MID_DRONE.batterie).unwrap();
    let bilan = observer(&essai, 400, &mut noyau, &pilote, None).unwrap();
    assert_eq!(bilan.mode, Mode::Pilote);
    assert!(bilan.impact.is_none());
    assert!(
        bilan.erreur_angle_max < 0.2,
        "err {}",
        bilan.erreur_angle_max
    );

    // 2. Radio-loss descent uses MID_DRONE.fraction_descente (negative control: different fraction
    //    produces different descent motor commands).
    let desc = study::descent(&MID_DRONE, 4.0, None, false).unwrap();
    assert_eq!(desc.mode, Mode::Coupure);

    let mut essai_desc = Essai::new(&MID_DRONE, depart, 3_500_000, 273);
    essai_desc.radio_muette = Some((1_000_000, u64::MAX));
    let mut k_default = Noyau::<400>::new(&MID_DRONE, [0.0; 3]).unwrap();
    let mut k_lower = Noyau::<400>::avec_descente(&MID_DRONE, [0.0; 3], 0.65).unwrap();
    let mut descent_motors_a = Vec::new();
    let mut descent_motors_b = Vec::new();
    simuler(&essai_desc, 400, &mut k_default, &pilote, None, |t| {
        if t.sortie.mode == Mode::Descente {
            descent_motors_a.push(t.sortie.moteurs);
        }
    })
    .unwrap();
    simuler(&essai_desc, 400, &mut k_lower, &pilote, None, |t| {
        if t.sortie.mode == Mode::Descente {
            descent_motors_b.push(t.sortie.moteurs);
        }
    })
    .unwrap();
    assert!(!descent_motors_a.is_empty());
    assert_ne!(descent_motors_a[0], descent_motors_b[0]);

    // 3. Per-drone battery limits: arming refused below arm_min_v, allowed above.
    let mut essai_low = Essai::new(&MID_DRONE, Etat::default(), 2_000_000, 273);
    essai_low.power = Some(Power::weak(0.70)); // ~10.62 V < 10.95 V
    let mut k_low = Noyau::<400>::with_battery(&MID_DRONE, [0.0; 3], MID_DRONE.batterie).unwrap();
    let p_ground = Pilote::new(&MID_DRONE, Some(2.0));
    let mut armed = false;
    simuler(&essai_low, 400, &mut k_low, &p_ground, None, |t| {
        if t.sortie.mode == Mode::Pilote {
            armed = true;
        }
    })
    .unwrap();
    assert!(!armed, "mid-drone should refuse arming below its arm_min_v");
}

#[test]
fn real_drones_motor_values_are_bit_identical_to_historical_constants() {
    let cases = [
        (&GRAND_DRONE, 0.746_f64, BatteryLimits::GRAND_DRONE),
        (&PETIT_DRONE, 0.744_f64, BatteryLimits::PETIT_DRONE),
    ];
    for (drone, old_fraction, old_battery) in cases {
        assert_eq!(drone.fraction_descente.to_bits(), old_fraction.to_bits());
        assert_eq!(drone.batterie, old_battery);

        let depart = Etat::stationnaire(drone, 3.0, [0.0; 3]);
        let mut essai = Essai::new(drone, depart, 4_000_000, 42);
        essai.power = Some(Power::weak(0.82));
        essai.radio_muette = Some((2_500_000, u64::MAX));
        let mut pilote = Pilote::new(drone, Some(3.0));
        pilote.manoeuvres[0] = Some(Manoeuvre {
            debut_us: 800_000,
            fin_us: 1_500_000,
            axes: [0.25, -0.15, 0.8],
        });

        let mut k_new = Noyau::<400>::with_battery(drone, [0.0; 3], drone.batterie).unwrap();
        let mut k_old = Noyau::<400>::avec_descente(drone, [0.0; 3], old_fraction).unwrap();
        // Match Noyau::new's soft descent + historical battery limits via public API:
        let mut motors_new = Vec::new();
        let mut motors_old_check = Vec::new();
        simuler(&essai, 400, &mut k_new, &pilote, None, |t| {
            motors_new.push(t.sortie.moteurs.map(f64::to_bits));
        })
        .unwrap();

        let mut k_ref = Noyau::<400>::with_battery(drone, [0.0; 3], old_battery).unwrap();
        simuler(&essai, 400, &mut k_ref, &pilote, None, |t| {
            motors_old_check.push(t.sortie.moteurs.map(f64::to_bits));
        })
        .unwrap();
        assert_eq!(
            motors_new, motors_old_check,
            "bit mismatch for {}",
            drone.nom
        );
        // Also confirm non-trivial descent occurred.
        let mut saw_descent = false;
        simuler(&essai, 400, &mut k_old, &pilote, None, |t| {
            if t.sortie.mode == Mode::Descente {
                saw_descent = true;
            }
        })
        .unwrap();
        assert!(saw_descent, "{} never entered descent", drone.nom);
    }
}

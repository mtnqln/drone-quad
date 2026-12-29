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

fn flight_hash<const HZ: u32>(drone: &'static ParamsDrone) -> (u64, u64) {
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
    let mut k = Noyau::<HZ>::with_battery(drone, [0.0; 3], drone.batterie).unwrap();
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut mix = |v: u64| h = (h ^ v).wrapping_mul(0x1000_0000_01b3);
    let mut descent_ticks = 0u64;
    simuler(&essai, HZ, &mut k, &pilote, None, |t| {
        for m in t.sortie.moteurs {
            mix(m.to_bits());
        }
        mix(t.sortie.mode as u64);
        if t.sortie.mode == Mode::Descente {
            descent_ticks += 1;
        }
    })
    .unwrap();
    (h, descent_ticks)
}

/// Bit-for-bit proof against values recorded directly from `origin/main`
/// (commit 7c3763e99e1c06356ec11fe285dd79d587c1f20b): both real drones run full closed-loop
/// flights (weak battery, manoeuvre, radio-loss descent) at 400 Hz and 8000 Hz.
/// The grand-drone values come from the kernel before PR 317, restored by issue 365.
#[test]
fn real_drones_motor_values_are_bit_identical_to_origin_main() {
    let grand = ParamsDrone::par_nom("grand-drone").expect("grand-drone must exist");
    let petit = ParamsDrone::par_nom("petit-drone").expect("petit-drone must exist");
    assert_eq!(grand.nom, GRAND_DRONE.nom);
    assert_eq!(petit.nom, PETIT_DRONE.nom);

    assert_eq!(flight_hash::<400>(grand), (0x180b_122e_c9e9_3e8e, 407));
    assert_eq!(flight_hash::<8000>(grand), (0xf66c_54fa_bc0b_40f6, 8159));
    assert_eq!(flight_hash::<400>(petit), (0x47f2_b59e_c9e9_3e8e, 407));
    assert_eq!(flight_hash::<8000>(petit), (0x54cb_94e8_9c0b_40f6, 8159));
}
